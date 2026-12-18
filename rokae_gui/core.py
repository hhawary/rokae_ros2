"""Logic for the Rokae control GUI. No Qt in here, so it can be tested without a display.

Parts:
  Settings          saved settings, tolerant of a damaged or old file
  Fast DDS helpers  profile text, this PC's addresses, ping and topic checks
  ManagedProcess    one child process in its own process group, stopped SIGINT -> SIGTERM -> SIGKILL
  Task / TaskSpec   what each button runs, when it counts as ready, and what its log lines mean
  check_start       rules that stop conflicting tasks being started together
"""
import collections
import ipaddress
import json
import os
import re
import signal
import socket
import struct
import subprocess
import threading
import time
from dataclasses import asdict, dataclass, fields
from pathlib import Path

CONFIG_DIR = Path(os.environ.get("ROKAE_GUI_CONFIG", str(Path.home() / ".config" / "rokae_gui")))
SETTINGS_FILE = CONFIG_DIR / "settings.json"
STATE_FILE = CONFIG_DIR / "running.json"

ROBOT_TYPES = ["CR7", "CR12", "CR18", "CR20", "CR35", "ER3", "ER7", "SR3", "SR4", "SR5",
               "Pro3", "Pro7", "AR5L", "AR5R"]
ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")


def default_ws_setup():
    # <ws>/src/rokae_ros2_fork/rokae_gui/core.py -> <ws>/install/setup.bash
    candidate = Path(__file__).resolve().parents[3] / "install" / "setup.bash"
    return str(candidate)


@dataclass
class Settings:
    robot_ip: str = "192.168.2.160"
    local_ip: str = "192.168.2.100"
    robot_type: str = "CR12"
    dof: int = 6
    rviz: bool = True
    fake_hardware: bool = True           # MoveIt on simulated hardware; off = MoveIt drives the real arm
    ros_domain_id: int = 0
    dds_mode: str = "multicast"          # "multicast" or "unicast"
    peer_ips: str = ""                   # comma separated, used when dds_mode == "unicast"
    profile_path: str = str(Path.home() / "fastdds_peers.xml")
    ros_setup: str = "/opt/ros/humble/setup.bash"
    ws_setup: str = ""
    skip_preflight: bool = False

    def __post_init__(self):
        if not self.ws_setup:
            self.ws_setup = default_ws_setup()

    def peers(self):
        return [p.strip() for p in re.split(r"[,\s;]+", self.peer_ips) if p.strip()]


def load_settings(path=None):
    """Read settings; a missing or damaged file gives defaults, bad single values fall back one by one."""
    path = Path(path or SETTINGS_FILE)
    settings = Settings()
    try:
        data = json.loads(path.read_text())
    except (OSError, ValueError):
        return settings
    if not isinstance(data, dict):
        return settings
    for f in fields(Settings):
        if f.name in data and isinstance(data[f.name], type(getattr(settings, f.name))):
            setattr(settings, f.name, data[f.name])
    if settings.dds_mode not in ("multicast", "unicast"):
        settings.dds_mode = "multicast"
    return settings


def save_settings(settings, path=None):
    path = Path(path or SETTINGS_FILE)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(asdict(settings), indent=2))
    os.replace(tmp, path)          # a crash mid-write cannot leave a half file


# --------------------------------------------------------------------------------------------
# Addresses and Fast DDS
# --------------------------------------------------------------------------------------------
def valid_ipv4(text):
    try:
        ipaddress.IPv4Address(text.strip())
        return True
    except ValueError:
        return False


def local_ipv4_addresses():
    """[(interface, address)] for this machine, loopback left out. Works without the `ip` tool."""
    import fcntl
    found = []
    for _, name in socket.if_nameindex():
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            packed = fcntl.ioctl(s.fileno(), 0x8915, struct.pack("256s", name[:15].encode()))
            ip = socket.inet_ntoa(packed[20:24])
        except OSError:
            continue
        finally:
            s.close()
        if not ip.startswith("127."):
            found.append((name, ip))
    return found


def best_local_address(peer, addresses):
    """The local address that shares the longest prefix with the peer (the one on its network)."""
    if not valid_ipv4(peer):
        return None
    peer_int = int(ipaddress.IPv4Address(peer))
    best, best_bits = None, -1
    for name, ip in addresses:
        diff = peer_int ^ int(ipaddress.IPv4Address(ip))
        bits = 32 - diff.bit_length()
        if bits > best_bits:
            best, best_bits = (name, ip), bits
    return best


def render_profile(peers, comment=""):
    """Fast DDS unicast profile, same layout as rokae_isaac_sim's template."""
    for p in peers:
        if not valid_ipv4(p):
            raise ValueError("not an IPv4 address: %r" % p)
    lines = "\n".join("          <locator><udpv4><address>%s</address></udpv4></locator>" % p.strip()
                      for p in peers)
    note = ("<!-- %s -->\n" % comment) if comment else ""
    return ('<?xml version="1.0" encoding="UTF-8" ?>\n' + note +
            '<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">\n'
            '  <participant profile_name="unicast_peers" is_default_profile="true">\n'
            '    <rtps>\n      <builtin>\n        <initialPeersList>\n'
            '          <!-- multicast and loopback keep processes on this machine finding each other -->\n'
            '          <locator><udpv4><address>239.255.0.1</address></udpv4></locator>\n'
            '          <locator><udpv4><address>127.0.0.1</address></udpv4></locator>\n'
            + lines + '\n'
            '        </initialPeersList>\n      </builtin>\n    </rtps>\n  </participant>\n</profiles>\n')


def write_profile(path, text):
    import xml.dom.minidom
    xml.dom.minidom.parseString(text)          # refuse to write a file Fast DDS cannot read
    path = Path(path).expanduser()
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(text)
    os.replace(tmp, path)
    return path


def ensure_profile(settings):
    """In unicast mode, (re)write the profile from the settings so file and settings always agree."""
    if settings.dds_mode != "unicast":
        return None
    return write_profile(settings.profile_path, render_profile(settings.peers()))


def child_env(settings, base=None):
    """Environment for every ROS child: domain and Fast DDS profile follow the settings exactly."""
    env = dict(os.environ if base is None else base)
    env["ROS_DOMAIN_ID"] = str(settings.ros_domain_id)
    env["PYTHONUNBUFFERED"] = "1"
    env["RCUTILS_LOGGING_BUFFERED_STREAM"] = "0"
    env["RCUTILS_COLORIZED_OUTPUT"] = "0"
    for var in ("FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE"):
        env.pop(var, None)
        if settings.dds_mode == "unicast":
            env[var] = str(Path(settings.profile_path).expanduser())
    return env


def ros_command(settings, argv):
    """Wrap a ROS command so it runs with ROS and the workspace sourced."""
    script = ('source "$1" || exit 90; if [ -n "$2" ]; then source "$2" || exit 91; fi; '
              'shift 2; exec "$@"')
    return ["bash", "-c", script, "_", settings.ros_setup, settings.ws_setup if os.path.isfile(settings.ws_setup) else ""] + argv


def ping_host(ip, timeout=2):
    try:
        return subprocess.run(["ping", "-c", "1", "-W", str(timeout), ip], stdout=subprocess.DEVNULL,
                              stderr=subprocess.DEVNULL, timeout=timeout + 3).returncode == 0
    except (OSError, subprocess.TimeoutExpired):
        return False


def discover_topics(settings, spin_time=4):
    """Topics this PC can see with the current DDS settings. Skips the ros2 daemon, which caches the graph."""
    cmd = ros_command(settings, ["ros2", "topic", "list", "--no-daemon", "--spin-time", str(spin_time)])
    try:
        out = subprocess.run(cmd, env=child_env(settings), capture_output=True, text=True,
                             timeout=spin_time + 25)
    except (OSError, subprocess.TimeoutExpired) as e:
        return None, str(e)
    if out.returncode != 0:
        return None, (out.stderr or out.stdout).strip()[-300:]
    return [t for t in out.stdout.split() if t.startswith("/")], ""


def restart_daemon(settings):
    """Stop the ros2 daemon so the next ros2 command starts one with the new settings."""
    cmd = ros_command(settings, ["ros2", "daemon", "stop"])
    try:
        subprocess.run(cmd, env=child_env(settings), capture_output=True, timeout=20)
    except (OSError, subprocess.TimeoutExpired):
        pass


# --------------------------------------------------------------------------------------------
# One child process
# --------------------------------------------------------------------------------------------
def group_alive(pgid):
    try:
        os.killpg(pgid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


def wait_group_gone(pgid, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if not group_alive(pgid):
            return True
        time.sleep(0.1)
    return not group_alive(pgid)


def proc_start_ticks(pid):
    """Start time of a process in clock ticks since boot, to tell it from a later process with the same id."""
    try:
        stat = Path("/proc/%d/stat" % pid).read_text()
        return int(stat[stat.rindex(")") + 2:].split()[19])
    except (OSError, ValueError, IndexError):
        return None


def stop_group(pgid, grace_int, grace_term=5.0, grace_kill=3.0):
    """SIGINT, then SIGTERM, then SIGKILL on a whole process group. Returns the level used (0, 1 or 2)
    or -1 if something is still alive afterwards."""
    for level, sig, wait in ((0, signal.SIGINT, grace_int), (1, signal.SIGTERM, grace_term),
                             (2, signal.SIGKILL, grace_kill)):
        try:
            os.killpg(pgid, sig)
        except ProcessLookupError:
            return level
        if wait_group_gone(pgid, wait):
            return level
    return -1


class ManagedProcess:
    """A child in its own session. Output lines go to on_line, the end to on_exit(returncode, kill_level)."""

    def __init__(self, argv, env, on_line, on_exit, grace=(10.0, 5.0, 3.0)):
        self.argv, self.env = argv, env
        self.on_line, self.on_exit = on_line, on_exit
        self.grace = grace
        self.proc = None
        self.pgid = None
        self.kill_level = None
        self.stopping = False
        self._lock = threading.Lock()
        self._stopper_done = threading.Event()

    def start(self):
        self.proc = subprocess.Popen(self.argv, env=self.env, stdin=subprocess.DEVNULL,
                                     stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                     errors="replace", bufsize=1, start_new_session=True)
        self.pgid = self.proc.pid
        self.start_ticks = proc_start_ticks(self.pgid)
        self._reader_thread = threading.Thread(target=self._reader, daemon=True)
        self._reader_thread.start()
        threading.Thread(target=self._waiter, daemon=True).start()

    def _reader(self):
        try:
            for line in self.proc.stdout:
                self.on_line(ANSI.sub("", line.rstrip("\n")))
        finally:
            self.proc.stdout.close()

    def _waiter(self):
        """Waits for the leader, not for the pipe: a child that outlives it keeps the pipe open."""
        rc = self.proc.wait()
        if self.stopping:              # the stopper thread owns the group; wait for it to finish
            self._stopper_done.wait(sum(self.grace) + 5)
        else:
            self.kill_level = None
            stop_group(self.pgid, 1.0, 1.0, 1.0)          # the leader died on its own: clean up its group
        self._reader_thread.join(3.0)                       # let the last lines through
        self.on_exit(rc, self.kill_level)

    @property
    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def stop(self):
        """Ask the group to stop and return at once; on_exit reports when it is gone."""
        with self._lock:
            if self.stopping or self.pgid is None:
                return
            self.stopping = True
        threading.Thread(target=self._stopper, daemon=True).start()

    def _stopper(self):
        try:
            self.kill_level = stop_group(self.pgid, *self.grace)
        finally:
            self._stopper_done.set()


# --------------------------------------------------------------------------------------------
# Tasks: what each button runs
# --------------------------------------------------------------------------------------------
STOPPED, STARTING, RUNNING, STOPPING, FAILED = "stopped", "starting", "running", "stopping", "failed"

STATUS_RE = re.compile(r"power=(\S+) mode=(\S+) state=(\S+)")


def parse_robot_status(line):
    m = STATUS_RE.search(line)
    return {"power": m.group(1), "mode": m.group(2), "state": m.group(3)} if m else None


@dataclass
class TaskSpec:
    key: str
    title: str
    description: str
    build: object                 # settings -> argv
    ready_re: str
    ready_timeout: float
    not_ready_text: str
    grace: tuple = (10.0, 5.0, 3.0)
    oneshot: bool = False
    hints: tuple = ()             # ((regex, message), ...) shown when a log line matches


def _mirror(s):
    argv = ["ros2", "launch", "rokae_hardware", "real_robot_mirror.launch.py", "robot_ip:=" + s.robot_ip,
            "robot_type:=" + s.robot_type, "dof:=%d" % s.dof, "rviz:=" + ("true" if s.rviz else "false")]
    return argv


def _moveit(s):
    rviz = "rviz:=" + ("true" if s.rviz else "false")
    if s.fake_hardware:       # simulated arm: nothing connects to the robot
        return ["ros2", "launch", "rokae_hardware", "rokae_moveit_launch.py", "robot_type:=" + s.robot_type,
                "use_fake_hardware:=true", rviz]
    return ["ros2", "launch", "rokae_hardware", "rokae_moveit_launch.py", "robot_type:=" + s.robot_type,
            "use_fake_hardware:=false", "robot_ip:=" + s.robot_ip, "local_ip:=" + s.local_ip, rviz]


def _relay(s):
    return ["ros2", "run", "rokae_isaac_sim", "real_to_isaac_relay.py"]


def _manual(s):
    return ["ros2", "run", "rokae_hardware", "robot_set_manual", s.robot_ip, s.local_ip, "--yes"]


NETWORK_HINT = (r"Robot instantiation failed|network connection|could not connect",
                "Cannot connect to the robot: check the cable, robot_ip and that local_ip is this PC's address on the robot network.")
ESTOP_HINT = (r"EStop|E-STOP|estop", "The robot is in emergency stop. Release it and clear it on the pendant, then start again.")

TASKS = {
    "mirror": TaskSpec("mirror", "Mirror (read-only)",
                       "Shows the real arm in RViz and publishes /real_joint_states. Sends no commands.",
                       _mirror, r"Connected: model=", 20.0,
                       "No answer from the robot. Check the cable and robot IP.",
                       hints=(NETWORK_HINT, ESTOP_HINT)),
    "relay": TaskSpec("relay", "Relay to Isaac Sim",
                      "Copies /real_joint_states to /isaac_joint_commands for the simulator.",
                      _relay, r"relaying", 15.0,
                      "No joint states yet. Start the mirror and check the Fast DDS tab.", grace=(5.0, 3.0, 2.0)),
    "moveit": TaskSpec("moveit", "MoveIt control (moves the arm)",
                       "Starts MoveIt and RViz. With fake hardware (default) the arm is simulated. With it off, CONTROLS the real arm: powers it on; on stop selects manual mode, then powers it off.",
                       _moveit, r"You can start planning now", 90.0,
                       "Still starting. If the log shows a network error, check the robot IP and local IP.",
                       grace=(25.0, 8.0, 3.0), hints=(NETWORK_HINT, ESTOP_HINT)),
    "manual": TaskSpec("manual", "Set manual mode and power off",
                       "Stops motion control, selects manual mode, then powers the drives off.",
                       _manual, r"Before:", 30.0, "No answer from the robot yet...", grace=(10.0, 5.0, 3.0), oneshot=True,
                       hints=(NETWORK_HINT,)),
}


class Task:
    """State of one button. Thread safe: lines and exits arrive from reader threads."""

    def __init__(self, spec, on_event):
        self.spec = spec
        self.on_event = on_event                  # (key, kind, payload); kind: line / state / status
        self.state = STOPPED
        self.mp = None
        self.started_at = 0.0
        self.warning = ""
        self.hint = ""
        self.last_result = ""
        self._ready = re.compile(spec.ready_re, re.M)
        self._hints = [(re.compile(rx, re.I), msg) for rx, msg in spec.hints]
        self._lock = threading.Lock()
        self.tail = collections.deque(maxlen=6)

    @property
    def active(self):
        return self.state in (STARTING, RUNNING, STOPPING)

    def start(self, settings):
        with self._lock:
            if self.active:
                raise RuntimeError("%s is already running" % self.spec.key)
            self.warning = self.hint = self.last_result = ""
            self.tail.clear()
            self.started_at = time.monotonic()
        argv = ros_command(settings, self.spec.build(settings))
        mp = ManagedProcess(argv, child_env(settings), self._line, self._exit, self.spec.grace)
        self.mp = mp
        self._set(STARTING)
        try:
            mp.start()
        except OSError as e:
            self.hint = "Could not start: %s" % e
            self._set(FAILED)
            return
        write_state(self.spec.key, mp.pgid, mp.start_ticks, argv)

    def stop(self):
        mp = self.mp
        if mp is None or not self.active:
            return
        self._set(STOPPING)
        mp.stop()

    def _line(self, line):
        self.on_event(self.spec.key, "line", line)
        if line.strip():
            self.tail.append(line)
        with self._lock:
            if self.state == STARTING and self._ready.search(line):
                self.warning = ""
                ready = True
            else:
                ready = False
            for rx, msg in self._hints:
                if rx.search(line):
                    self.hint = msg
                    break
        if ready:
            self._set(RUNNING)
        status = parse_robot_status(line)
        if status:
            self.on_event(self.spec.key, "status", status)

    def _exit(self, rc, kill_level):
        clear_state(self.spec.key)
        with self._lock:
            requested = self.state == STOPPING
        self.last_result = self._result_text(rc, kill_level)
        if kill_level == -1:
            ok = False                                  # something survived SIGKILL
        elif requested:
            ok = True                                   # we asked for it, however it ended
        elif self.spec.oneshot:
            ok = rc == 0
        else:
            ok = False                                  # a service must not end by itself
        if not ok and not self.hint:
            self.hint = "Ended unexpectedly (exit code %s)." % rc
        self._set(STOPPED if ok else FAILED)

    def _result_text(self, rc, kill_level):
        if kill_level in (1, 2):
            word = "SIGTERM" if kill_level == 1 else "SIGKILL"
            extra = " The arm may still be powered: use Set manual mode." if self.spec.key == "moveit" else ""
            return "Did not stop on its own, ended with %s.%s" % (word, extra)
        if kill_level == -1:
            return "Processes are still alive after SIGKILL."
        return "Exit code %s." % rc

    def poll_health(self):
        """Called about once a second from the GUI: flags a start that is taking too long."""
        with self._lock:
            if self.state == STARTING and time.monotonic() - self.started_at > self.spec.ready_timeout:
                if not self.warning:
                    self.warning = self.spec.not_ready_text
                    changed = True
                else:
                    changed = False
            else:
                changed = False
        if changed:
            self._set(self.state)

    def _set(self, state):
        with self._lock:
            self.state = state
        self.on_event(self.spec.key, "state", state)


# --------------------------------------------------------------------------------------------
# Rules before starting
# --------------------------------------------------------------------------------------------
def check_start(key, running, settings):
    """(errors, warnings) for starting `key` while the tasks in `running` are active. Pure, no network."""
    errors, warnings = [], []
    fake = key == "moveit" and settings.fake_hardware        # simulated MoveIt never touches the robot
    needs_robot = key in ("mirror", "moveit", "manual") and not fake
    if needs_robot and not valid_ipv4(settings.robot_ip):
        errors.append("Robot IP %r is not a valid IPv4 address." % settings.robot_ip)
    if key in ("moveit", "manual") and not fake and not valid_ipv4(settings.local_ip):
        errors.append("Local IP %r is not a valid IPv4 address." % settings.local_ip)
    if key in running:
        errors.append("%s is already running." % TASKS[key].title)
    if key == "moveit" and not fake and "mirror" in running:
        errors.append("Stop the mirror first: two programs would hold connections to the arm.")
    if key == "mirror" and "moveit" in running and not settings.fake_hardware:
        errors.append("Stop MoveIt first: two programs would hold connections to the arm.")
    if key == "manual" and "moveit" in running and not settings.fake_hardware:
        errors.append("Stop MoveIt first. It holds the real-time connection and would fight this.")
    if key == "relay" and "mirror" not in running:
        warnings.append("The mirror is not running, so /real_joint_states may have no publisher.")
    if key == "moveit" and "relay" in running and not fake:
        warnings.append("The relay is running but MoveIt does not publish /real_joint_states.")
    if settings.dds_mode == "unicast":
        if not settings.peers():
            errors.append("Fast DDS is set to unicast but no peer IP is entered (Fast DDS tab).")
        elif not Path(settings.profile_path).expanduser().is_file():
            errors.append("The Fast DDS profile file does not exist yet: press Apply on the Fast DDS tab.")
    for label, path in (("ROS setup", settings.ros_setup),):
        if not os.path.isfile(path):
            errors.append("%s file not found: %s" % (label, path))
    if not os.path.isfile(settings.ws_setup):
        warnings.append("Workspace setup not found (%s): rokae packages may not be found." % settings.ws_setup)
    return errors, warnings


def preflight_network(key, settings):
    """(errors, warnings) from quick network checks: this PC has local_ip, the robot answers a ping."""
    errors, warnings = [], []
    if key == "moveit" and settings.fake_hardware:
        return errors, warnings                              # nothing to reach
    if key in ("moveit", "manual"):
        mine = [ip for _, ip in local_ipv4_addresses()]
        if settings.local_ip not in mine:
            errors.append("Local IP %s is not an address of this PC (found: %s). This is the usual reason "
                          "the robot connection fails. Fix the cable or the Local IP setting."
                          % (settings.local_ip, ", ".join(mine) or "none"))
    if key in ("mirror", "moveit", "manual") and not ping_host(settings.robot_ip):
        warnings.append("The robot at %s does not answer a ping. It may be off, unplugged, or on another "
                        "network." % settings.robot_ip)
    return errors, warnings


# --------------------------------------------------------------------------------------------
# Leftovers from an earlier run of the GUI
# --------------------------------------------------------------------------------------------
def _read_state():
    try:
        return json.loads(STATE_FILE.read_text())
    except (OSError, ValueError):
        return {}


_state_lock = threading.Lock()


def write_state(key, pgid, start_ticks, argv):
    with _state_lock:
        data = _read_state()
        data[key] = {"pgid": pgid, "start": start_ticks, "cmd": " ".join(argv[6:])[:200]}
        STATE_FILE.parent.mkdir(parents=True, exist_ok=True)
        STATE_FILE.write_text(json.dumps(data))


def clear_state(key):
    with _state_lock:
        data = _read_state()
        if data.pop(key, None) is not None:
            STATE_FILE.write_text(json.dumps(data))


def find_leftovers():
    """Process groups recorded by an earlier GUI run that are still alive: {key: pgid}."""
    left = {}
    for key, info in _read_state().items():
        pgid = info.get("pgid")
        if isinstance(pgid, int) and pgid > 1 and group_alive(pgid):
            now = proc_start_ticks(pgid)
            # the leader may be gone while a child lives on; then only the group id is known
            if now is None or now == info.get("start"):        # a reused pid has a different start time
                left[key] = pgid
    return left
