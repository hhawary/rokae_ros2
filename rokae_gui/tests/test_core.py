"""Tests for core.py. They run throwaway shell commands: no ROS, no robot, no display needed.

    python3 -m unittest discover -s rokae_gui/tests -v
"""
import json
import os
import sys
import tempfile
import threading
import time
import unittest
import xml.dom.minidom
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
tmp_config = tempfile.mkdtemp()
os.environ["ROKAE_GUI_CONFIG"] = tmp_config          # never touch the real config or state file

import core  # noqa: E402


def wait_for(cond, timeout=10.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.05)
    return cond()


def alive(pid):
    try:
        os.kill(pid, 0)
        return True
    except ProcessLookupError:
        return False


class SettingsTests(unittest.TestCase):
    def test_round_trip(self):
        p = Path(tmp_config) / "a.json"
        s = core.Settings(robot_ip="1.2.3.4", dof=7, rviz=False, dds_mode="unicast", peer_ips="5.6.7.8")
        core.save_settings(s, p)
        self.assertEqual(core.load_settings(p), s)

    def test_missing_and_damaged_files_give_defaults(self):
        self.assertEqual(core.load_settings(Path(tmp_config) / "nope.json"), core.Settings())
        bad = Path(tmp_config) / "bad.json"
        bad.write_text("{not json")
        self.assertEqual(core.load_settings(bad), core.Settings())
        bad.write_text("[1, 2]")
        self.assertEqual(core.load_settings(bad), core.Settings())

    def test_bad_single_values_fall_back_and_good_ones_stay(self):
        p = Path(tmp_config) / "mixed.json"
        p.write_text(json.dumps({"robot_ip": "9.9.9.9", "dof": "six", "dds_mode": "weird", "extra": 1}))
        s = core.load_settings(p)
        self.assertEqual(s.robot_ip, "9.9.9.9")
        self.assertEqual(s.dof, 6)
        self.assertEqual(s.dds_mode, "multicast")


class DdsTests(unittest.TestCase):
    def test_profile_is_valid_xml_with_all_peers(self):
        text = core.render_profile(["10.0.0.1", "10.0.0.2"])
        xml.dom.minidom.parseString(text)
        for ip in ("10.0.0.1", "10.0.0.2", "239.255.0.1", "127.0.0.1"):
            self.assertIn("<address>%s</address>" % ip, text)

    def test_profile_rejects_bad_addresses(self):
        for bad in ("", "abc", "1.2.3", "1.2.3.4; rm -rf", "<x/>"):
            with self.assertRaises(ValueError):
                core.render_profile([bad])

    def test_write_profile_is_atomic_and_validated(self):
        path = Path(tmp_config) / "sub" / "peers.xml"
        core.write_profile(path, core.render_profile(["10.0.0.9"]))
        self.assertIn("10.0.0.9", path.read_text())
        with self.assertRaises(Exception):
            core.write_profile(path, "<broken")
        self.assertIn("10.0.0.9", path.read_text())           # the good file was not replaced

    def test_env_follows_settings(self):
        base = {"FASTRTPS_DEFAULT_PROFILES_FILE": "/old.xml", "KEEP": "1"}
        multi = core.child_env(core.Settings(dds_mode="multicast", ros_domain_id=5), base)
        self.assertNotIn("FASTRTPS_DEFAULT_PROFILES_FILE", multi)
        self.assertEqual(multi["ROS_DOMAIN_ID"], "5")
        self.assertEqual(multi["KEEP"], "1")
        uni = core.child_env(core.Settings(dds_mode="unicast", profile_path="/tmp/p.xml"), base)
        self.assertEqual(uni["FASTRTPS_DEFAULT_PROFILES_FILE"], "/tmp/p.xml")
        self.assertEqual(uni["FASTDDS_DEFAULT_PROFILES_FILE"], "/tmp/p.xml")

    def test_best_local_address_prefers_the_peers_network(self):
        addrs = [("docker0", "172.17.0.1"), ("wlan", "10.20.74.208"), ("eth", "192.168.2.100")]
        self.assertEqual(core.best_local_address("10.20.73.164", addrs), ("wlan", "10.20.74.208"))
        self.assertEqual(core.best_local_address("192.168.2.160", addrs), ("eth", "192.168.2.100"))
        self.assertIsNone(core.best_local_address("nonsense", addrs))

    def test_local_addresses_works_here(self):
        for name, ip in core.local_ipv4_addresses():
            self.assertTrue(core.valid_ipv4(ip))
            self.assertFalse(ip.startswith("127."))

    def test_ros_command_skips_a_missing_workspace(self):
        s = core.Settings(ros_setup="/a/b", ws_setup="/does/not/exist")
        self.assertEqual(core.ros_command(s, ["x"])[-3:], ["/a/b", "", "x"])


class ParseTests(unittest.TestCase):
    def test_status_line(self):
        line = ("[robot_status_monitor-1] [INFO] [1.0] [robot_status_monitor]: power=on mode=auto "
                "state=rt-controlling | joints(rad)=[1]")
        self.assertEqual(core.parse_robot_status(line), {"power": "on", "mode": "auto", "state": "rt-controlling"})
        self.assertIsNone(core.parse_robot_status("nothing here"))
        self.assertEqual(core.parse_robot_status("power=E-STOP mode=manual state=idle")["power"], "E-STOP")


class RuleTests(unittest.TestCase):
    def setUp(self):
        d = tempfile.mkdtemp()
        self.setup = os.path.join(d, "setup.bash")
        Path(self.setup).write_text("true\n")
        self.s = core.Settings(ros_setup=self.setup, ws_setup=self.setup, fake_hardware=False)

    def test_moveit_and_mirror_exclude_each_other(self):
        self.assertTrue(core.check_start("moveit", {"mirror"}, self.s)[0])
        self.assertTrue(core.check_start("mirror", {"moveit"}, self.s)[0])
        self.assertFalse(core.check_start("mirror", {"relay"}, self.s)[0])

    def test_manual_blocked_while_moveit_runs(self):
        self.assertTrue(core.check_start("manual", {"moveit"}, self.s)[0])
        self.assertFalse(core.check_start("manual", {"mirror"}, self.s)[0])

    def test_same_task_twice_is_refused(self):
        self.assertTrue(core.check_start("relay", {"relay"}, self.s)[0])

    def test_relay_without_mirror_warns_but_allows(self):
        errors, warnings = core.check_start("relay", set(), self.s)
        self.assertFalse(errors)
        self.assertTrue(warnings)

    def test_bad_ips_are_errors(self):
        self.s.robot_ip = "300.1.1.1"
        self.assertTrue(core.check_start("mirror", set(), self.s)[0])
        self.s.robot_ip, self.s.local_ip = "192.168.2.160", "x"
        self.assertTrue(core.check_start("moveit", set(), self.s)[0])
        self.assertFalse(core.check_start("mirror", set(), self.s)[0])   # mirror does not need local_ip

    def test_unicast_needs_a_peer(self):
        self.s.dds_mode = "unicast"
        self.assertTrue(core.check_start("relay", {"mirror"}, self.s)[0])
        self.s.peer_ips = "10.0.0.1"
        self.s.profile_path = os.path.join(tmp_config, "peers_rule.xml")
        core.ensure_profile(self.s)
        self.assertFalse(core.check_start("relay", {"mirror"}, self.s)[0])

    def test_missing_ros_setup_is_an_error(self):
        self.s.ros_setup = "/nope"
        self.assertTrue(core.check_start("mirror", set(), self.s)[0])

    def test_preflight_catches_a_local_ip_that_is_not_ours(self):
        self.s.local_ip = "203.0.113.77"                    # documentation range, never assigned here
        errors, _ = core.preflight_network("moveit", self.s)
        self.assertTrue(any("not an address of this PC" in e for e in errors))
        self.assertFalse(core.preflight_network("mirror", self.s)[0])


class ProcessTests(unittest.TestCase):
    def run_mp(self, script, grace=(1.0, 1.0, 1.0), stop_after=None):
        lines, exits = [], []
        done = threading.Event()
        mp = core.ManagedProcess(["bash", "-c", script], dict(os.environ), lines.append,
                                 lambda rc, lvl: (exits.append((rc, lvl)), done.set()), grace)
        mp.start()
        if stop_after is not None:
            time.sleep(stop_after)
            mp.stop()
        self.assertTrue(done.wait(20), "process never reported its exit")
        return mp, lines, exits[0]

    def test_output_lines_and_exit_code(self):
        _, lines, (rc, level) = self.run_mp("echo one; echo two >&2; exit 3")
        self.assertEqual(lines, ["one", "two"])
        self.assertEqual(rc, 3)
        self.assertIsNone(level)

    def test_ansi_codes_are_removed(self):
        _, lines, _ = self.run_mp("printf '\\033[31mred\\033[0m\\n'")
        self.assertEqual(lines, ["red"])

    def test_graceful_stop_uses_sigint_only(self):
        mp, _, (rc, level) = self.run_mp("echo up; sleep 30", stop_after=0.5)
        self.assertEqual(level, 0)
        self.assertFalse(core.group_alive(mp.pgid))

    def test_ignoring_sigint_escalates_to_sigterm(self):
        mp, _, (rc, level) = self.run_mp("trap '' INT; echo up; sleep 30", stop_after=0.5,
                                         grace=(0.5, 3.0, 1.0))
        self.assertEqual(level, 1)
        self.assertFalse(core.group_alive(mp.pgid))

    def test_ignoring_sigint_and_sigterm_escalates_to_sigkill(self):
        mp, _, (rc, level) = self.run_mp("trap '' INT TERM; echo up; while true; do sleep 1; done",
                                         stop_after=0.5, grace=(0.4, 0.4, 3.0))
        self.assertEqual(level, 2)
        self.assertFalse(core.group_alive(mp.pgid))

    def test_children_of_the_child_are_stopped_too(self):
        pidfile = Path(tmp_config) / "grandchild.pid"
        pidfile.unlink(missing_ok=True)
        mp, _, _ = self.run_mp("sleep 60 & echo $! > %s; wait" % pidfile, stop_after=0.7)
        pid = int(pidfile.read_text())
        self.assertTrue(wait_for(lambda: not alive(pid), 5), "grandchild survived the stop")

    def test_a_child_that_dies_leaves_no_group_behind(self):
        pidfile = Path(tmp_config) / "orphan.pid"
        pidfile.unlink(missing_ok=True)
        mp, _, (rc, _) = self.run_mp("sleep 60 & echo $! > %s; exit 0" % pidfile)
        pid = int(pidfile.read_text())
        self.assertTrue(wait_for(lambda: not alive(pid), 5), "orphaned child kept running")

    def test_stop_twice_is_harmless(self):
        lines, exits = [], []
        done = threading.Event()
        mp = core.ManagedProcess(["bash", "-c", "sleep 30"], dict(os.environ), lines.append,
                                 lambda rc, lvl: (exits.append(rc), done.set()), (1.0, 1.0, 1.0))
        mp.start()
        time.sleep(0.3)
        mp.stop()
        mp.stop()
        self.assertTrue(done.wait(10))
        time.sleep(0.3)
        self.assertEqual(len(exits), 1)


class TaskTests(unittest.TestCase):
    def setUp(self):
        d = tempfile.mkdtemp()
        self.setup = os.path.join(d, "setup.bash")
        Path(self.setup).write_text("true\n")
        self.s = core.Settings(ros_setup=self.setup, ws_setup=self.setup)
        self.events = []

    def make(self, script, ready=r"READY", oneshot=False, hints=(), ready_timeout=0.5, grace=(1.0, 1.0, 1.0)):
        spec = core.TaskSpec("t", "Test", "d", lambda s: ["bash", "-c", script], ready, ready_timeout,
                             "slow start", grace=grace, oneshot=oneshot, hints=hints)
        return core.Task(spec, lambda *e: self.events.append(e))

    def test_start_ready_stop(self):
        t = self.make("echo booting; echo READY; sleep 30")
        t.start(self.s)
        self.assertTrue(wait_for(lambda: t.state == core.RUNNING))
        t.stop()
        self.assertTrue(wait_for(lambda: t.state == core.STOPPED))
        states = [e[2] for e in self.events if e[1] == "state"]
        self.assertEqual(states[:2], [core.STARTING, core.RUNNING])
        self.assertIn(core.STOPPING, states)

    def test_unexpected_exit_is_a_failure_with_the_matching_hint(self):
        t = self.make("echo 'Robot instantiation failed: network connection'; exit 1",
                      hints=((r"network connection", "check the cable"),))
        t.start(self.s)
        self.assertTrue(wait_for(lambda: t.state == core.FAILED))
        self.assertEqual(t.hint, "check the cable")

    def test_slow_start_is_flagged_but_not_killed(self):
        t = self.make("sleep 30", ready_timeout=0.2)
        t.start(self.s)
        time.sleep(0.4)
        t.poll_health()
        self.assertEqual(t.warning, "slow start")
        self.assertEqual(t.state, core.STARTING)
        t.stop()
        self.assertTrue(wait_for(lambda: t.state == core.STOPPED))

    def test_oneshot_success_and_failure(self):
        ok = self.make("echo Before; echo Done.", ready=r"Before", oneshot=True)
        ok.start(self.s)
        self.assertTrue(wait_for(lambda: ok.state == core.STOPPED))
        bad = self.make("echo nope; exit 1", ready=r"Before", oneshot=True)
        bad.start(self.s)
        self.assertTrue(wait_for(lambda: bad.state == core.FAILED))

    def test_cannot_start_twice(self):
        t = self.make("sleep 30")
        t.start(self.s)
        with self.assertRaises(RuntimeError):
            t.start(self.s)
        t.stop()
        self.assertTrue(wait_for(lambda: t.state == core.STOPPED))

    def test_can_start_again_after_stopping(self):
        t = self.make("echo READY; sleep 30")
        for _ in range(2):
            t.start(self.s)
            self.assertTrue(wait_for(lambda: t.state == core.RUNNING))
            t.stop()
            self.assertTrue(wait_for(lambda: t.state == core.STOPPED))

    def test_moveit_result_warns_when_it_had_to_be_killed(self):
        spec = core.TASKS["moveit"]
        t = core.Task(spec, lambda *e: None)
        self.assertIn("still be powered", t._result_text(-9, 2))
        self.assertNotIn("powered", core.Task(core.TASKS["mirror"], lambda *e: None)._result_text(-9, 2))

    def test_state_file_tracks_running_groups(self):
        t = self.make("echo READY; sleep 30")
        t.start(self.s)
        self.assertTrue(wait_for(lambda: t.state == core.RUNNING))
        self.assertIn("t", core._read_state())
        self.assertIn("t", core.find_leftovers())
        t.stop()
        self.assertTrue(wait_for(lambda: t.state == core.STOPPED))
        self.assertNotIn("t", core._read_state())


class FakeHardwareTests(unittest.TestCase):
    def setUp(self):
        d = tempfile.mkdtemp()
        self.setup = os.path.join(d, "setup.bash")
        Path(self.setup).write_text("true\n")

    def test_fake_hardware_is_the_default(self):
        self.assertTrue(core.Settings().fake_hardware)
        self.assertTrue(core.load_settings(Path(tempfile.mkdtemp()) / "none.json").fake_hardware)

    def test_fake_command_has_no_robot_address(self):
        cmd = core.TASKS["moveit"].build(core.Settings(rviz=False))
        self.assertIn("use_fake_hardware:=true", cmd)
        self.assertFalse([c for c in cmd if c.startswith(("robot_ip", "local_ip"))])

    def test_fake_moveit_ignores_robot_rules(self):
        s = core.Settings(ros_setup=self.setup, ws_setup=self.setup, robot_ip="bad", local_ip="bad")
        self.assertEqual(core.check_start("moveit", {"mirror"}, s), ([], []))
        self.assertEqual(core.preflight_network("moveit", s), ([], []))
        self.assertTrue(core.check_start("mirror", set(), s)[0])           # the mirror still needs a valid robot IP

    def test_fake_moveit_does_not_block_the_real_tasks(self):
        s = core.Settings(ros_setup=self.setup, ws_setup=self.setup)
        self.assertEqual(core.check_start("mirror", {"moveit"}, s)[0], [])
        self.assertEqual(core.check_start("manual", {"moveit"}, s)[0], [])


class RealTaskCommandTests(unittest.TestCase):
    def test_commands_match_the_ros_interface(self):
        s = core.Settings(robot_ip="192.168.2.160", local_ip="192.168.2.100", robot_type="CR12", dof=6, rviz=False,
                          fake_hardware=False)
        self.assertEqual(core.TASKS["mirror"].build(s),
                         ["ros2", "launch", "rokae_hardware", "real_robot_mirror.launch.py",
                          "robot_ip:=192.168.2.160", "robot_type:=CR12", "dof:=6", "rviz:=false"])
        self.assertEqual(core.TASKS["relay"].build(s), ["ros2", "run", "rokae_isaac_sim", "real_to_isaac_relay.py"])
        self.assertEqual(core.TASKS["manual"].build(s),
                         ["ros2", "run", "rokae_hardware", "robot_set_manual", "192.168.2.160", "192.168.2.100", "--yes"])
        moveit = core.TASKS["moveit"].build(s)
        for part in ("use_fake_hardware:=false", "robot_ip:=192.168.2.160", "local_ip:=192.168.2.100"):
            self.assertIn(part, moveit)


if __name__ == "__main__":
    unittest.main()
