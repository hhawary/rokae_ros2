"""GUI tests on Qt's offscreen platform, with dummy shell commands in place of ROS. The robot is never touched.

    QT_QPA_PLATFORM=offscreen python3 -m unittest discover -s rokae_gui/tests -p 'test_gui.py' -v
"""
import os
import sys
import tempfile
import unittest
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
tmp = tempfile.mkdtemp()
os.environ["ROKAE_GUI_CONFIG"] = tmp
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from PyQt5 import QtTest, QtWidgets  # noqa: E402

import core  # noqa: E402
import rokae_control_gui as gui  # noqa: E402

app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])


def pump(cond, timeout=10.0):
    waited = 0
    while waited < timeout * 1000:
        if cond():
            return True
        QtTest.QTest.qWait(50)
        waited += 50
    return cond()


class GuiTests(unittest.TestCase):
    def setUp(self):
        setup = Path(tmp) / "setup.bash"
        setup.write_text("true\n")
        self.settings = core.Settings(ros_setup=str(setup), ws_setup=str(setup), skip_preflight=True, fake_hardware=False,
                                      profile_path=str(Path(tmp) / "peers.xml"))
        self.saved = {k: s.build for k, s in core.TASKS.items()}
        core.TASKS["mirror"].build = lambda s: ["bash", "-c", "echo 'Connected: model=X'; echo 'power=on mode=auto "
                                                 "state=idle | joints'; exec sleep 60"]
        core.TASKS["relay"].build = lambda s: ["bash", "-c", "echo relaying; exec sleep 60"]
        core.TASKS["moveit"].build = lambda s: ["bash", "-c", "echo 'You can start planning now!'; exec sleep 60"]
        core.TASKS["manual"].build = lambda s: ["bash", "-c", "echo 'Before: power=on mode=auto'; echo 'After : "
                                                 "power=off mode=manual'; echo Done."]
        core.STATE_FILE.unlink(missing_ok=True)
        self._leftovers = gui.MainWindow.check_leftovers
        gui.MainWindow.check_leftovers = lambda self: None          # tested on its own below
        self.win = gui.MainWindow(self.settings)
        self.told, self.asked = [], []
        self.win.tell = lambda title, text, icon=None: self.told.append((title, text))
        self.answer = True
        self.win.ask = lambda title, text, detail=None, icon=None: (self.asked.append(title), self.answer)[1]
        self.win.show()

    def tearDown(self):
        for t in self.win.tasks.values():
            t.stop()
        pump(lambda: not self.win.active_keys(), 15)
        self.win.timer.stop()
        self.win.save_timer.stop()
        self.win.closing = True
        self.win.close()
        self.win.deleteLater()
        QtTest.QTest.qWait(20)
        for k, build in self.saved.items():
            core.TASKS[k].build = build
        gui.MainWindow.check_leftovers = self._leftovers

    def state(self, key):
        return self.win.tasks[key].state

    def test_fake_hardware_checkbox_starts_without_a_dialog_and_locks_while_running(self):
        self.assertFalse(self.win.w_fake.isChecked())              # these tests run with fake off
        self.win.w_fake.setChecked(True)
        self.assertTrue(self.settings.fake_hardware)
        self.answer = False
        self.win.start_task("moveit")
        self.assertTrue(pump(lambda: self.state("moveit") == core.RUNNING))
        self.assertEqual(self.asked, [], "no safety question for the simulated arm")
        self.assertFalse(self.win.danger.isVisibleTo(self.win))
        self.assertFalse(self.win.w_fake.isEnabled())
        self.win.stop_task("moveit")
        self.assertTrue(pump(lambda: self.state("moveit") == core.STOPPED))
        self.assertTrue(pump(lambda: self.win.w_fake.isEnabled()))

    def test_fake_hardware_is_on_in_a_fresh_window(self):
        win = gui.MainWindow(core.Settings(ros_setup=self.settings.ros_setup, ws_setup=self.settings.ws_setup))
        self.assertTrue(win.w_fake.isChecked())
        win.closing = True

    def test_application_icon_and_identity(self):
        gui.set_app_identity(app)
        self.assertFalse(app.windowIcon().isNull(), "application icon missing")
        self.assertEqual(app.desktopFileName(), "rokae-control-panel")
        self.assertEqual(app.applicationName(), "rokae-control-panel")

    def test_logos_are_in_the_window(self):
        self.assertFalse(self.win.windowIcon().isNull(), "window icon missing")
        pix = self.win.header_logo.pixmap()
        self.assertIsNotNone(pix)
        self.assertFalse(pix.isNull(), "header logo missing")
        self.assertEqual(pix.height(), 60)
        self.assertIs(self.win.tabs.window(), self.win)

    def test_mirror_start_shows_robot_state_and_stops(self):
        self.win.start_task("mirror")
        self.assertTrue(pump(lambda: self.state("mirror") == core.RUNNING))
        self.assertTrue(pump(lambda: "power=on" in self.win.robot_banner.text()))
        self.assertIn("Connected: model=X", self.win.log_views["mirror"].toPlainText())
        self.assertEqual(self.win.cards["mirror"].state.text(), "Running")
        self.assertFalse(self.win.cards["mirror"].start_btn.isEnabled())
        self.win.stop_task("mirror")
        self.assertTrue(pump(lambda: self.state("mirror") == core.STOPPED))
        self.assertTrue(pump(lambda: "unknown" in self.win.robot_banner.text()))
        self.assertTrue(pump(lambda: self.win.cards["mirror"].start_btn.isEnabled()))

    def test_moveit_is_refused_while_the_mirror_runs(self):
        self.win.start_task("mirror")
        self.assertTrue(pump(lambda: self.state("mirror") == core.RUNNING))
        self.win.start_task("moveit")
        self.assertTrue(self.told)
        self.assertEqual(self.state("moveit"), core.STOPPED)

    def test_moveit_needs_confirmation_and_shows_the_danger_bar(self):
        self.answer = False
        self.win.start_task("moveit")
        self.assertTrue(pump(lambda: bool(self.asked)))
        QtTest.QTest.qWait(200)
        self.assertEqual(self.state("moveit"), core.STOPPED)
        self.answer = True
        self.win.start_task("moveit")
        self.assertTrue(pump(lambda: self.state("moveit") == core.RUNNING))
        self.assertTrue(self.win.danger.isVisibleTo(self.win))
        self.win.stop_task("moveit")
        self.assertTrue(pump(lambda: self.state("moveit") == core.STOPPED))
        self.assertTrue(pump(lambda: not self.win.danger.isVisibleTo(self.win)))

    def test_manual_runs_to_completion_and_reports(self):
        self.win.start_task("manual")
        self.assertTrue(pump(lambda: self.state("manual") == core.STOPPED))
        self.assertIn("Last run", self.win.cards["manual"].note.text())
        self.assertIn("power=off mode=manual", self.win.cards["manual"].note.text())

    def test_manual_is_refused_while_moveit_runs(self):
        self.win.start_task("moveit")
        self.assertTrue(pump(lambda: self.state("moveit") == core.RUNNING))
        self.win.start_task("manual")
        self.assertTrue(self.told)
        self.assertEqual(self.state("manual"), core.STOPPED)

    def test_declining_the_manual_confirmation_does_nothing(self):
        self.answer = False
        self.win.start_task("manual")
        QtTest.QTest.qWait(300)
        self.assertEqual(self.state("manual"), core.STOPPED)

    def test_changing_a_setting_while_running_asks_for_a_restart(self):
        self.win.start_task("relay")
        self.assertTrue(pump(lambda: self.state("relay") == core.RUNNING))
        self.win.w_domain.setValue(7)
        self.assertTrue(pump(lambda: "restart" in self.win.cards["relay"].note.text().lower()))

    def test_stop_all_and_close_stop_everything(self):
        self.win.start_task("relay")
        self.win.start_task("mirror")
        self.assertTrue(pump(lambda: self.state("relay") == core.RUNNING and self.state("mirror") == core.RUNNING))
        self.win.close()
        self.assertTrue(pump(lambda: not self.win.active_keys(), 20))
        self.assertTrue(pump(lambda: not self.win.isVisible(), 5))

    def test_close_can_be_cancelled(self):
        self.win.start_task("relay")
        self.assertTrue(pump(lambda: self.state("relay") == core.RUNNING))
        self.answer = False
        self.win.close()
        QtTest.QTest.qWait(300)
        self.assertEqual(self.state("relay"), core.RUNNING)
        self.assertTrue(self.win.isVisible())

    def test_failed_start_is_reported_with_the_hint(self):
        core.TASKS["relay"].build = lambda s: ["bash", "-c", "echo 'Robot instantiation failed: network connection'; exit 1"]
        self.win.start_task("relay")
        self.assertTrue(pump(lambda: self.state("relay") == core.FAILED))
        self.assertTrue(pump(lambda: "unexpectedly" in self.win.cards["relay"].note.text()
                             or "Cannot connect" in self.win.cards["relay"].note.text()))

    def test_log_files_are_written(self):
        self.win.start_task("relay")
        self.assertTrue(pump(lambda: self.state("relay") == core.RUNNING))
        self.win.stop_task("relay")
        self.assertTrue(pump(lambda: self.state("relay") == core.STOPPED))
        files = sorted((core.CONFIG_DIR / "logs").glob("relay-*.log"))
        self.assertTrue(files)
        self.assertIn("relaying", files[-1].read_text())

    def test_leftovers_from_an_earlier_session_are_stopped_but_not_our_own(self):
        import subprocess
        orphan = subprocess.Popen(["bash", "-c", "exec sleep 60"], start_new_session=True)
        core.write_state("mirror", orphan.pid, core.proc_start_ticks(orphan.pid), ["a", "b", "c", "d", "e", "f", "x"])
        self.win.start_task("relay")                                  # our own process must be left alone
        self.assertTrue(pump(lambda: self.state("relay") == core.RUNNING))
        self._leftovers(self.win)
        self.assertTrue(pump(lambda: orphan.poll() is not None, 20), "the leftover was not stopped")
        self.assertEqual(self.state("relay"), core.RUNNING)
        self.assertTrue(pump(lambda: "mirror" not in core.find_leftovers()))

    # ---- Fast DDS tab
    def test_unicast_preview_and_isaac_profile(self):
        self.win.r_uni.setChecked(True)
        self.win.w_peers.setText("10.20.73.164")
        self.assertIn("<address>10.20.73.164</address>", self.win.preview.toPlainText())
        self.win.w_peers.setText("not-an-ip")
        self.assertEqual(self.win.preview.toPlainText(), "")
        self.win.w_peers.setText("10.20.73.164")
        best = self.win.best_address()
        if best:
            self.assertIn(best[1], self.win.isaac_profile_text())

    def test_apply_writes_the_profile_and_start_uses_it(self):
        self.win.r_uni.setChecked(True)
        self.win.w_peers.setText("10.20.73.164")
        orig = core.restart_daemon
        core.restart_daemon = lambda s: None
        try:
            self.win.net_apply()
        finally:
            core.restart_daemon = orig
        text = Path(self.settings.profile_path).read_text()
        self.assertIn("10.20.73.164", text)
        env = core.child_env(self.settings)
        self.assertEqual(env["FASTRTPS_DEFAULT_PROFILES_FILE"], self.settings.profile_path)

    def test_apply_without_a_peer_is_refused(self):
        self.win.r_uni.setChecked(True)
        self.win.w_peers.setText("")
        self.win.net_apply()
        self.assertTrue(self.told)

    def test_start_in_unicast_mode_writes_the_profile_itself(self):
        self.win.r_uni.setChecked(True)
        self.win.w_peers.setText("10.20.73.164")
        Path(self.settings.profile_path).unlink(missing_ok=True)
        self.win.start_task("relay")
        self.assertTrue(Path(self.settings.profile_path).is_file())
        self.assertTrue(pump(lambda: self.state("relay") == core.RUNNING))

    def test_check_results(self):
        s = core.Settings(dds_mode="unicast", peer_ips="10.20.73.164", ros_setup=self.settings.ros_setup,
                          ws_setup=self.settings.ws_setup, profile_path=self.settings.profile_path)
        core.ensure_profile(s)
        orig = (core.ping_host, core.discover_topics)
        try:
            core.ping_host = lambda ip, timeout=2: True
            core.discover_topics = lambda s, spin_time=4: (["/rosout", "/isaac_joint_states"], "")
            levels = [l for l, _ in gui.MainWindow.run_checks(s)]
            self.assertNotIn("fail", levels)
            core.discover_topics = lambda s, spin_time=4: (["/rosout"], "")
            results = gui.MainWindow.run_checks(s)
            self.assertEqual(results[-1][0], "fail")
            self.assertIn("firewall", results[-1][1])
            core.discover_topics = lambda s, spin_time=4: (None, "boom")
            self.assertEqual(gui.MainWindow.run_checks(s)[-1][0], "fail")
            Path(s.profile_path).unlink()
            self.assertTrue(any(l == "fail" and "missing" in t for l, t in gui.MainWindow.run_checks(s)))
        finally:
            core.ping_host, core.discover_topics = orig

    def test_invalid_settings_are_flagged(self):
        self.win.w_robot_ip.setText("999.1.1.1")
        self.assertIn("Robot IP", self.win.settings_msg.text())
        self.win.w_robot_ip.setText("192.168.2.160")
        self.assertNotIn("Robot IP", self.win.settings_msg.text())


if __name__ == "__main__":
    unittest.main()
