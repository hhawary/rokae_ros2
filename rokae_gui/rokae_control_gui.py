#!/usr/bin/env python3
"""Rokae control panel: start and stop the mirror, the Isaac relay, MoveIt control and "set manual mode",
with a guided Fast DDS setup. The logic lives in core.py; this file is only the window.

    python3 rokae_gui/rokae_control_gui.py
"""
import datetime
import os
import signal
import sys
import threading
from pathlib import Path

from PyQt5 import QtCore, QtGui, QtWidgets

sys.path.insert(0, str(Path(__file__).resolve().parent))
import core  # noqa: E402

LED = {core.STOPPED: "#9e9e9e", core.STARTING: "#f5a623", core.RUNNING: "#2e9d3a",
       core.STOPPING: "#f5a623", core.FAILED: "#d32f2f"}
STATE_TEXT = {core.STOPPED: "Stopped", core.STARTING: "Starting...", core.RUNNING: "Running",
              core.STOPPING: "Stopping...", core.FAILED: "Failed"}
ISAAC_TOPICS = ("/isaac_joint_states", "/clock")
MAX_LOG_FILES = 10
ASSETS = Path(__file__).resolve().parent / "assets"
ICON_FILE = ASSETS / "utm_icon.png"      # window and taskbar icon: the UTM crest
HEADER_LOGO_FILE = ASSETS / "cairo_logo.png"  # shown in the window header: the CAIRO logo
MAROON = "#5d0020"
APP_ID = "rokae-control-panel"  # matches the launcher file written by install_launcher.sh


class Bridge(QtCore.QObject):
    """Carries results from worker threads to the GUI thread."""
    event = QtCore.pyqtSignal(str, str, object)       # task key, kind, payload
    call = QtCore.pyqtSignal(object, object)          # callback, result


class TaskCard(QtWidgets.QGroupBox):
    def __init__(self, spec, on_start, on_stop, on_show_log):
        super().__init__(spec.title)
        self.key = spec.key
        layout = QtWidgets.QVBoxLayout(self)
        desc = QtWidgets.QLabel(spec.description)
        desc.setWordWrap(True)
        layout.addWidget(desc)
        row = QtWidgets.QHBoxLayout()
        self.led = QtWidgets.QLabel()
        self.led.setFixedSize(16, 16)
        self.state = QtWidgets.QLabel()
        self.start_btn = QtWidgets.QPushButton("Run" if spec.oneshot else "Start")
        self.stop_btn = QtWidgets.QPushButton("Cancel" if spec.oneshot else "Stop")
        log_btn = QtWidgets.QPushButton("Log")
        row.addWidget(self.led)
        row.addWidget(self.state, 1)
        row.addWidget(self.start_btn)
        row.addWidget(self.stop_btn)
        row.addWidget(log_btn)
        layout.addLayout(row)
        self.note = QtWidgets.QLabel()
        self.note.setWordWrap(True)
        layout.addWidget(self.note)
        self.start_btn.clicked.connect(lambda: on_start(self.key))
        self.stop_btn.clicked.connect(lambda: on_stop(self.key))
        log_btn.clicked.connect(lambda: on_show_log(self.key))
        self.show_state(core.STOPPED, "", "")

    def show_state(self, state, note, restart_note):
        self.led.setStyleSheet("background:%s;border-radius:8px;" % LED[state])
        self.state.setText(STATE_TEXT[state])
        active = state in (core.STARTING, core.RUNNING, core.STOPPING)
        self.start_btn.setEnabled(not active)
        self.stop_btn.setEnabled(state in (core.STARTING, core.RUNNING))
        text = " ".join(t for t in (note, restart_note) if t)
        color = "#b71c1c" if state == core.FAILED else "#8a5a00"
        self.note.setStyleSheet("color:%s;" % color)
        self.note.setText(text)


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self, settings=None):
        super().__init__()
        self.setWindowTitle("Rokae control panel")
        self.resize(980, 760)
        self.settings = settings or core.load_settings()
        self.bridge = Bridge()
        self.bridge.event.connect(self.on_event)
        self.bridge.call.connect(lambda cb, result: cb(result))
        self.tasks = {k: core.Task(spec, self.bridge.event.emit) for k, spec in core.TASKS.items()}
        self.started_with = {}
        self.log_files = {}
        self.closing = False
        self.signalled = False
        self.robot_status_time = None

        if ICON_FILE.is_file():
            self.setWindowIcon(QtGui.QIcon(str(ICON_FILE)))
        self.tabs = QtWidgets.QTabWidget()
        body = QtWidgets.QWidget()
        body_layout = QtWidgets.QVBoxLayout(body)
        body_layout.setContentsMargins(0, 0, 0, 0)
        body_layout.setSpacing(0)
        body_layout.addWidget(self.build_header())
        body_layout.addWidget(self.tabs, 1)
        self.setCentralWidget(body)
        self.tabs.addTab(self.build_control_tab(), "Control")
        self.tabs.addTab(self.build_network_tab(), "Fast DDS")
        self.tabs.addTab(self.build_settings_tab(), "Settings")
        self.load_widgets_from_settings()

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(300)
        self.save_timer = QtCore.QTimer(self)
        self.save_timer.setSingleShot(True)
        self.save_timer.timeout.connect(lambda: core.save_settings(self.settings))
        QtCore.QTimer.singleShot(300, self.check_leftovers)

    def build_header(self):
        """White bar above the tabs: the CAIRO logo on the left, the panel title on the right."""
        header = QtWidgets.QFrame()
        header.setObjectName("header")
        header.setStyleSheet("#header{background:white;border-bottom:3px solid %s;}" % MAROON)
        row = QtWidgets.QHBoxLayout(header)
        row.setContentsMargins(14, 6, 14, 6)
        self.header_logo = QtWidgets.QLabel()
        pixmap = QtGui.QPixmap(str(HEADER_LOGO_FILE)) if HEADER_LOGO_FILE.is_file() else QtGui.QPixmap()
        if not pixmap.isNull():
            self.header_logo.setPixmap(pixmap.scaledToHeight(60, QtCore.Qt.SmoothTransformation))
            self.header_logo.setToolTip("CAIRO, Universiti Teknologi Malaysia")
            row.addWidget(self.header_logo)
        row.addStretch(1)
        title = QtWidgets.QLabel("Rokae control panel")
        title.setStyleSheet("color:%s;font-size:18px;font-weight:bold;" % MAROON)
        row.addWidget(title)
        return header

    # ---------------------------------------------------------------- dialogs (replaced in tests)
    def ask(self, title, text, detail=None, icon=QtWidgets.QMessageBox.Question):
        box = QtWidgets.QMessageBox(icon, title, text, QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No, self)
        if detail:
            box.setInformativeText(detail)
        box.setDefaultButton(QtWidgets.QMessageBox.No)
        return box.exec_() == QtWidgets.QMessageBox.Yes

    def tell(self, title, text, icon=QtWidgets.QMessageBox.Warning):
        QtWidgets.QMessageBox(icon, title, text, QtWidgets.QMessageBox.Ok, self).exec_()

    def run_async(self, fn, callback):
        """Run fn in a thread, then callback(result) in the GUI thread."""
        threading.Thread(target=lambda: self.bridge.call.emit(callback, fn()), daemon=True).start()

    # ---------------------------------------------------------------- Control tab
    def build_control_tab(self):
        page = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(page)
        self.danger = QtWidgets.QLabel("MoveIt is CONTROLLING THE ARM. Keep the emergency stop within reach.")
        self.danger.setStyleSheet("background:#b71c1c;color:white;padding:6px;font-weight:bold;")
        self.danger.hide()
        layout.addWidget(self.danger)
        self.robot_banner = QtWidgets.QLabel()
        self.robot_banner.setWordWrap(True)
        layout.addWidget(self.robot_banner)
        self.show_robot_status(None)
        self.w_fake = QtWidgets.QCheckBox("MoveIt on fake hardware (simulated arm, the real robot is not touched)")
        self.w_fake.setToolTip("On: MoveIt runs on a simulated arm. Off: MoveIt connects to the real robot, "
                               "powers it on and moves it. Locked while MoveIt is running.")
        self.w_fake.toggled.connect(self.settings_changed)
        layout.addWidget(self.w_fake)

        grid = QtWidgets.QGridLayout()
        self.cards = {}
        for i, key in enumerate(("mirror", "relay", "moveit", "manual")):
            card = TaskCard(core.TASKS[key], self.start_task, self.stop_task, self.show_log)
            self.cards[key] = card
            grid.addWidget(card, i // 2, i % 2)
        layout.addLayout(grid)

        bar = QtWidgets.QHBoxLayout()
        stop_all = QtWidgets.QPushButton("Stop all")
        stop_all.clicked.connect(self.stop_all)
        bar.addStretch(1)
        bar.addWidget(stop_all)
        layout.addLayout(bar)

        self.logs = QtWidgets.QTabWidget()
        self.log_views = {}
        for key in ("mirror", "relay", "moveit", "manual", "gui"):
            view = QtWidgets.QPlainTextEdit()
            view.setReadOnly(True)
            view.setMaximumBlockCount(6000)
            view.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.FixedFont))
            self.log_views[key] = view
            self.logs.addTab(view, {"mirror": "Mirror", "relay": "Relay", "moveit": "MoveIt",
                                    "manual": "Set manual", "gui": "Panel"}[key])
        layout.addWidget(self.logs, 1)
        return page

    def show_log(self, key):
        self.logs.setCurrentWidget(self.log_views[key])

    def log(self, key, text):
        self.log_views[key].appendPlainText(text)
        f = self.log_files.get(key)
        if f:
            f.write(text + "\n")
            f.flush()

    def note(self, text):
        self.log("gui", "%s  %s" % (datetime.datetime.now().strftime("%H:%M:%S"), text))

    def show_robot_status(self, status):
        if not status:
            self.robot_banner.setStyleSheet("padding:4px;color:#555;")
            self.robot_banner.setText("Robot state: unknown. Start the mirror to read it.")
            return
        estop = status["power"].lower() in ("e-stop", "estop")
        color = "#b71c1c" if estop else "#1b5e20"
        self.robot_banner.setStyleSheet("padding:4px;color:%s;font-weight:bold;" % color)
        extra = "   EMERGENCY STOP: release it and clear it on the pendant." if estop else ""
        self.robot_banner.setText("Robot state: power=%s  mode=%s  state=%s  (%s)%s" % (
            status["power"], status["mode"], status["state"], datetime.datetime.now().strftime("%H:%M:%S"), extra))

    # ---------------------------------------------------------------- starting and stopping
    def active_keys(self):
        return {k for k, t in self.tasks.items() if t.active}

    def start_task(self, key):
        self.sync_settings()
        try:
            core.ensure_profile(self.settings)
        except Exception as e:                                  # a bad peer list or an unwritable path
            self.tell("Fast DDS profile", "Could not write the Fast DDS profile:\n%s" % e)
            return
        errors, warnings = core.check_start(key, self.active_keys(), self.settings)
        if errors:
            self.tell("Cannot start", "\n\n".join(errors))
            return
        if self.settings.skip_preflight:
            self.after_preflight(key, warnings, ([], []))
        else:
            self.cards[key].start_btn.setEnabled(False)
            self.note("Checking the network before starting %s..." % key)
            self.run_async(lambda: core.preflight_network(key, self.settings),
                           lambda result: self.after_preflight(key, warnings, result))

    def after_preflight(self, key, warnings, result):
        self.cards[key].show_state(self.tasks[key].state, "", "")
        errors, net_warnings = result
        if errors:
            self.tell("Cannot start", "\n\n".join(errors))
            return
        problems = warnings + net_warnings
        if problems and not self.ask("Start anyway?", "\n\n".join(problems), "Start anyway?", QtWidgets.QMessageBox.Warning):
            return
        if key in self.active_keys():
            return                                              # started meanwhile
        if key == "moveit" and not self.settings.fake_hardware:
            if not self.ask("Take control of the arm?",
                            "MoveIt will POWER ON the arm and take over real-time control. On stop it selects manual "
                            "mode, then powers the arm off.",
                            "Be sure the workspace is clear, someone is watching, and the emergency stop is within "
                            "reach. Stop any HMI that is controlling the arm first.", QtWidgets.QMessageBox.Warning):
                return
        elif key == "manual":
            if not self.ask("Power off the arm?",
                            "This stops motion control, selects manual mode and then powers the drives off.",
                            "A powered arm may sag when the brakes close. Be sure nothing is in its way.",
                            QtWidgets.QMessageBox.Warning):
                return
        self.note("Starting %s: %s" % (key, " ".join(core.TASKS[key].build(self.settings))))
        self.started_with[key] = self.signature(key)
        self.tasks[key].start(self.settings)

    def stop_task(self, key):
        self.note("Stopping %s..." % key)
        self.tasks[key].stop()

    def stop_all(self):
        for key in ("relay", "mirror", "manual", "moveit"):
            if self.tasks[key].active:
                self.tasks[key].stop()

    def signature(self, key):
        s = self.settings
        return (tuple(core.TASKS[key].build(s)), s.ros_domain_id, s.dds_mode, tuple(s.peers()), s.profile_path)

    # ---------------------------------------------------------------- events from tasks
    def on_event(self, key, kind, payload):
        if kind == "line":
            self.log(key, payload)
        elif kind == "state":
            self.on_state(key, payload)
        elif kind == "status" and key == "mirror":
            self.show_robot_status(payload)
            self.robot_status_time = datetime.datetime.now()

    def on_state(self, key, state):
        task = self.tasks[key]
        if state == core.STARTING:
            self.open_log_file(key)
        if state in (core.STOPPED, core.FAILED):
            if task.last_result:
                self.log(key, "[panel] " + task.last_result)
            self.close_log_file(key)
            if key == "mirror":
                self.show_robot_status(None)
            if key == "moveit" and "still be powered" in task.last_result:
                self.tell("MoveIt did not shut down cleanly", task.last_result + "\n\nPress 'Run' on the manual-mode "
                          "card to power the arm off.")
            if key == "manual" and state == core.STOPPED:
                self.note("Set manual mode finished: the arm should be powered off in manual mode.")
            if key == "manual" and state == core.FAILED:
                self.tell("Set manual mode failed", "\n".join(task.tail) or task.hint)
            self.started_with.pop(key, None)
        self.refresh_card(key)
        moveit_active = self.tasks["moveit"].state in (core.STARTING, core.RUNNING, core.STOPPING)
        self.danger.setVisible(moveit_active and not self.settings.fake_hardware)
        self.w_fake.setEnabled(not moveit_active)      # the mode cannot change under a running MoveIt

    def refresh_card(self, key):
        task = self.tasks[key]
        note = task.hint or task.warning
        restart = ""
        if task.active and key in self.started_with and self.started_with[key] != self.signature(key):
            restart = "Settings changed since start: restart to apply."
        if task.state == core.STOPPED and key == "manual" and task.last_result and not task.hint:
            summary = next((l for l in reversed(task.tail) if "power=" in l), task.tail[-1] if task.tail else "")
            note = "Last run: " + (summary or task.last_result)
        self.cards[key].show_state(task.state, note, restart)

    def open_log_file(self, key):
        d = core.CONFIG_DIR / "logs"
        try:
            d.mkdir(parents=True, exist_ok=True)
            old = sorted(d.glob("%s-*.log" % key))
            for f in old[:-(MAX_LOG_FILES - 1)]:
                f.unlink(missing_ok=True)
            self.log_files[key] = open(d / ("%s-%s.log" % (key, datetime.datetime.now().strftime("%Y%m%d-%H%M%S"))),
                                       "a", encoding="utf-8")
        except OSError:
            self.log_files.pop(key, None)

    def close_log_file(self, key):
        f = self.log_files.pop(key, None)
        if f:
            f.close()

    def tick(self):
        for key, task in self.tasks.items():
            task.poll_health()
            self.refresh_card(key)
        if self.signalled and not self.closing:
            self.close()

    # ---------------------------------------------------------------- leftovers, closing
    def check_leftovers(self):
        own = {t.mp.pgid for t in self.tasks.values() if t.mp is not None and t.active}
        left = {k: pg for k, pg in core.find_leftovers().items() if pg not in own}   # never our own processes
        if not left:
            return
        names = ", ".join(left)
        if self.ask("Leftover processes", "An earlier session of this panel left these running: %s." % names,
                    "Stop them now?"):
            self.note("Stopping leftovers: %s" % names)
            for key, pgid in left.items():
                grace = core.TASKS[key].grace if key in core.TASKS else (10.0, 5.0, 3.0)
                self.run_async(lambda p=pgid, g=grace: core.stop_group(p, *g),
                               lambda level, k=key: (core.clear_state(k), self.note("Leftover %s stopped." % k)))

    def closeEvent(self, event):
        active = self.active_keys()
        if not active:
            self.finish_close()
            event.accept()
            return
        if not self.closing:
            if not self.signalled and not self.ask("Quit", "These are still running: %s.\n\nStop them and quit?"
                                                   % ", ".join(sorted(active)),
                                                   "MoveIt powers the arm off while stopping."):
                event.ignore()
                self.signalled = False
                return
            self.closing = True
            self.stop_all()
            self.note("Stopping everything before quitting...")
            self.wait_box = QtWidgets.QProgressDialog("Stopping %s..." % ", ".join(sorted(active)), "", 0, 0, self)
            self.wait_box.setWindowModality(QtCore.Qt.WindowModal)
            self.wait_box.setMinimumDuration(0)
            self.wait_box.setCancelButton(None)
            self.wait_box.show()
            QtCore.QTimer.singleShot(200, self.close_when_idle)
        event.ignore()

    def close_when_idle(self):
        if self.active_keys():
            QtCore.QTimer.singleShot(200, self.close_when_idle)
            return
        self.wait_box.close()
        self.close()

    def finish_close(self):
        core.save_settings(self.settings)
        for key in list(self.log_files):
            self.close_log_file(key)

    # ---------------------------------------------------------------- Settings tab
    def build_settings_tab(self):
        page = QtWidgets.QWidget()
        form = QtWidgets.QFormLayout(page)
        self.w_robot_ip = QtWidgets.QLineEdit()
        self.w_local_ip = QtWidgets.QComboBox()
        self.w_local_ip.setEditable(True)
        self.w_robot_type = QtWidgets.QComboBox()
        self.w_robot_type.addItems(core.ROBOT_TYPES)
        self.w_dof = QtWidgets.QComboBox()
        self.w_dof.addItems(["6", "7"])
        self.w_rviz = QtWidgets.QCheckBox("Open RViz")
        self.w_ros_setup = QtWidgets.QLineEdit()
        self.w_ws_setup = QtWidgets.QLineEdit()
        self.w_skip = QtWidgets.QCheckBox("Skip the network check before starting (ping and local address)")
        self.settings_msg = QtWidgets.QLabel()
        self.settings_msg.setWordWrap(True)
        refresh = QtWidgets.QPushButton("Refresh addresses")
        refresh.clicked.connect(self.refresh_local_addresses)
        form.addRow("Robot IP", self.w_robot_ip)
        form.addRow("Local IP (this PC on the robot network)", self.w_local_ip)
        form.addRow("", refresh)
        form.addRow("Robot type", self.w_robot_type)
        form.addRow("Axes (dof)", self.w_dof)
        form.addRow("", self.w_rviz)
        form.addRow("ROS setup file", self.w_ros_setup)
        form.addRow("Workspace setup file", self.w_ws_setup)
        form.addRow("", self.w_skip)
        form.addRow("", self.settings_msg)
        for w in (self.w_robot_ip, self.w_ros_setup, self.w_ws_setup):
            w.textChanged.connect(self.settings_changed)
        self.w_local_ip.editTextChanged.connect(self.settings_changed)
        self.w_robot_type.currentTextChanged.connect(self.settings_changed)
        self.w_dof.currentTextChanged.connect(self.settings_changed)
        self.w_rviz.toggled.connect(self.settings_changed)
        self.w_skip.toggled.connect(self.settings_changed)
        return page

    def refresh_local_addresses(self):
        current = self.w_local_ip.currentText()
        self.w_local_ip.blockSignals(True)
        self.w_local_ip.clear()
        for name, ip in core.local_ipv4_addresses():
            self.w_local_ip.addItem(ip, ip)
            self.w_local_ip.setItemData(self.w_local_ip.count() - 1, name, QtCore.Qt.ToolTipRole)
        self.w_local_ip.setEditText(current)
        self.w_local_ip.blockSignals(False)

    def load_widgets_from_settings(self):
        s = self.settings
        self.loading = True
        self.refresh_local_addresses()
        self.w_robot_ip.setText(s.robot_ip)
        self.w_local_ip.setEditText(s.local_ip)
        self.w_robot_type.setCurrentText(s.robot_type)
        self.w_dof.setCurrentText(str(s.dof))
        self.w_rviz.setChecked(s.rviz)
        self.w_fake.setChecked(s.fake_hardware)
        self.w_ros_setup.setText(s.ros_setup)
        self.w_ws_setup.setText(s.ws_setup)
        self.w_skip.setChecked(s.skip_preflight)
        self.net_load()
        self.loading = False
        self.validate_settings()

    def sync_settings(self):
        s = self.settings
        s.robot_ip = self.w_robot_ip.text().strip()
        s.local_ip = self.w_local_ip.currentText().strip()
        s.robot_type = self.w_robot_type.currentText()
        s.dof = int(self.w_dof.currentText())
        s.rviz = self.w_rviz.isChecked()
        s.fake_hardware = self.w_fake.isChecked()
        s.ros_setup = self.w_ros_setup.text().strip()
        s.ws_setup = self.w_ws_setup.text().strip()
        s.skip_preflight = self.w_skip.isChecked()
        self.net_sync()

    def settings_changed(self, *_):
        if getattr(self, "loading", True):
            return
        self.sync_settings()
        self.validate_settings()
        self.save_timer.start(400)

    def validate_settings(self):
        s, problems = self.settings, []
        bad = "border:1px solid #d32f2f;"
        self.w_robot_ip.setStyleSheet("" if core.valid_ipv4(s.robot_ip) else bad)
        if not core.valid_ipv4(s.robot_ip):
            problems.append("Robot IP is not a valid IPv4 address.")
        local_ok = core.valid_ipv4(s.local_ip)
        self.w_local_ip.setStyleSheet("" if local_ok else bad)
        if not local_ok:
            problems.append("Local IP is not a valid IPv4 address.")
        elif s.local_ip not in [ip for _, ip in core.local_ipv4_addresses()]:
            problems.append("Local IP %s is not assigned to this PC right now." % s.local_ip)
        for edit, path in ((self.w_ros_setup, s.ros_setup), (self.w_ws_setup, s.ws_setup)):
            edit.setStyleSheet("" if os.path.isfile(path) else bad)
        if not os.path.isfile(s.ros_setup):
            problems.append("ROS setup file not found.")
        if not os.path.isfile(s.ws_setup):
            problems.append("Workspace setup file not found (build the workspace first).")
        self.settings_msg.setStyleSheet("color:#b71c1c;")
        self.settings_msg.setText("\n".join(problems))

    # ---------------------------------------------------------------- Fast DDS tab
    def build_network_tab(self):
        page = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(page)
        intro = QtWidgets.QLabel(
            "ROS 2 finds other machines with multicast. When that is blocked (for example the Isaac Sim machine on "
            "another subnet), each side must list the other as a unicast peer. This tab writes that profile for "
            "this PC and gives you the matching file for the Isaac machine.")
        intro.setWordWrap(True)
        layout.addWidget(intro)

        mode_box = QtWidgets.QGroupBox("This PC")
        form = QtWidgets.QFormLayout(mode_box)
        self.r_multi = QtWidgets.QRadioButton("Multicast (default)")
        self.r_uni = QtWidgets.QRadioButton("Unicast peers: needed when topics from the other machine do not appear")
        self.w_peers = QtWidgets.QLineEdit()
        self.w_peers.setPlaceholderText("Isaac Sim machine IP, e.g. 10.20.73.164 (several: comma separated)")
        self.w_domain = QtWidgets.QSpinBox()
        self.w_domain.setRange(0, 232)
        self.w_profile = QtWidgets.QLineEdit()
        browse = QtWidgets.QPushButton("Browse...")
        browse.clicked.connect(self.browse_profile)
        prow = QtWidgets.QHBoxLayout()
        prow.addWidget(self.w_profile, 1)
        prow.addWidget(browse)
        form.addRow(self.r_multi)
        form.addRow(self.r_uni)
        form.addRow("Isaac machine IP", self.w_peers)
        form.addRow("ROS domain ID", self.w_domain)
        form.addRow("Profile file", prow)
        layout.addWidget(mode_box)

        mine_box = QtWidgets.QGroupBox("Addresses of this PC")
        mine = QtWidgets.QVBoxLayout(mine_box)
        self.mine_label = QtWidgets.QLabel()
        self.mine_label.setWordWrap(True)
        self.mine_label.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        mine.addWidget(self.mine_label)
        brow = QtWidgets.QHBoxLayout()
        copy_ip = QtWidgets.QPushButton("Copy the address Isaac should use")
        copy_ip.clicked.connect(self.copy_my_ip)
        copy_xml = QtWidgets.QPushButton("Copy profile for the Isaac machine")
        copy_xml.clicked.connect(self.copy_isaac_profile)
        save_xml = QtWidgets.QPushButton("Save it as a file...")
        save_xml.clicked.connect(self.save_isaac_profile)
        for b in (copy_ip, copy_xml, save_xml):
            brow.addWidget(b)
        mine.addLayout(brow)
        layout.addWidget(mine_box)

        self.preview = QtWidgets.QPlainTextEdit()
        self.preview.setReadOnly(True)
        self.preview.setMaximumHeight(130)
        self.preview.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.FixedFont))
        layout.addWidget(QtWidgets.QLabel("Profile written for this PC:"))
        layout.addWidget(self.preview)

        row = QtWidgets.QHBoxLayout()
        self.apply_btn = QtWidgets.QPushButton("Apply")
        self.apply_btn.clicked.connect(self.net_apply)
        self.check_btn = QtWidgets.QPushButton("Run checks")
        self.check_btn.clicked.connect(self.net_check)
        row.addWidget(self.apply_btn)
        row.addWidget(self.check_btn)
        row.addStretch(1)
        layout.addLayout(row)
        self.results = QtWidgets.QListWidget()
        layout.addWidget(self.results, 1)

        for w in (self.r_multi, self.r_uni):
            w.toggled.connect(self.net_changed)
        self.w_peers.textChanged.connect(self.net_changed)
        self.w_domain.valueChanged.connect(self.net_changed)
        self.w_profile.textChanged.connect(self.net_changed)
        return page

    def net_load(self):
        s = self.settings
        (self.r_uni if s.dds_mode == "unicast" else self.r_multi).setChecked(True)
        self.w_peers.setText(s.peer_ips)
        self.w_domain.setValue(s.ros_domain_id)
        self.w_profile.setText(s.profile_path)
        self.net_refresh_view()

    def net_sync(self):
        s = self.settings
        s.dds_mode = "unicast" if self.r_uni.isChecked() else "multicast"
        s.peer_ips = self.w_peers.text().strip()
        s.ros_domain_id = self.w_domain.value()
        s.profile_path = self.w_profile.text().strip() or s.profile_path

    def net_changed(self, *_):
        if getattr(self, "loading", True):
            return
        self.settings_changed()
        self.net_refresh_view()

    def net_refresh_view(self):
        s = self.settings
        unicast = self.r_uni.isChecked()
        self.w_peers.setEnabled(unicast)
        self.w_profile.setEnabled(unicast)
        addresses = core.local_ipv4_addresses()
        lines = ["%s  %s" % (ip, name) for name, ip in addresses] or ["no network addresses found"]
        best = self.best_address()
        text = "\n".join(lines)
        if best:
            text += "\n\nOn the Isaac machine, list %s as the peer (it is on the same network as %s)." % (best[1], s.peers()[0])
        self.mine_label.setText(text)
        try:
            peers = s.peers()
            self.preview.setPlainText(core.render_profile(peers) if peers else "(enter the Isaac machine IP)")
            self.w_peers.setStyleSheet("")
        except ValueError:
            self.preview.setPlainText("")
            self.w_peers.setStyleSheet("border:1px solid #d32f2f;" if unicast else "")

    def best_address(self):
        peers = self.settings.peers()
        if not peers:
            return None
        return core.best_local_address(peers[0], core.local_ipv4_addresses())

    def isaac_profile_text(self):
        best = self.best_address()
        if not best:
            raise ValueError("Enter a valid Isaac machine IP first.")
        return core.render_profile([best[1]], "Fast DDS peers for the Isaac Sim machine: the ROS PC is %s" % best[1])

    def copy_my_ip(self):
        best = self.best_address()
        if best:
            QtWidgets.QApplication.clipboard().setText(best[1])
            self.note("Copied %s" % best[1])
        else:
            self.tell("Address", "Enter a valid Isaac machine IP first.")

    def copy_isaac_profile(self):
        try:
            QtWidgets.QApplication.clipboard().setText(self.isaac_profile_text())
            self.note("Copied the profile for the Isaac machine. Save it there and set FASTRTPS_DEFAULT_PROFILES_FILE.")
        except ValueError as e:
            self.tell("Profile", str(e))

    def save_isaac_profile(self):
        try:
            text = self.isaac_profile_text()
        except ValueError as e:
            self.tell("Profile", str(e))
            return
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Save profile for the Isaac machine",
                                                        str(Path.home() / "fastdds_server.xml"), "XML (*.xml)")
        if path:
            core.write_profile(path, text)
            self.note("Saved %s. Copy it to the Isaac machine." % path)

    def browse_profile(self):
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Fast DDS profile for this PC", self.w_profile.text(),
                                                        "XML (*.xml)")
        if path:
            self.w_profile.setText(path)

    def net_apply(self):
        self.sync_settings()
        s = self.settings
        if s.dds_mode == "unicast":
            if not s.peers():
                self.tell("Fast DDS", "Enter the Isaac machine IP.")
                return
            try:
                path = core.ensure_profile(s)
            except Exception as e:
                self.tell("Fast DDS", "Could not write the profile:\n%s" % e)
                return
            self.note("Wrote %s" % path)
        core.save_settings(s)
        self.apply_btn.setEnabled(False)
        self.run_async(lambda: core.restart_daemon(s), lambda _: self.apply_btn.setEnabled(True))
        running = sorted(self.active_keys())
        msg = "Fast DDS settings applied."
        if running:
            msg += " Restart %s to use them." % ", ".join(running)
        self.note(msg)
        self.results.addItem(msg)

    def net_check(self):
        self.sync_settings()
        s = self.settings
        self.check_btn.setEnabled(False)
        self.results.clear()
        self.results.addItem("Checking... (about 10 seconds)")
        self.run_async(lambda: self.run_checks(s), self.show_checks)

    @staticmethod
    def run_checks(s):
        """List of (level, text); level is ok, warn or fail. Runs in a worker thread."""
        out = []
        unicast = s.dds_mode == "unicast"
        if unicast:
            peers = s.peers()
            if not peers:
                return [("fail", "No peer IP entered.")]
            for p in peers:
                if not core.valid_ipv4(p):
                    return [("fail", "%r is not a valid IPv4 address." % p)]
            for p in peers:
                out.append(("ok", "Peer %s answers a ping." % p) if core.ping_host(p) else
                           ("warn", "Peer %s does not answer a ping (it may only block ping)." % p))
            best = core.best_local_address(peers[0], core.local_ipv4_addresses())
            if best:
                out.append(("ok", "This PC reaches the peer's network as %s (%s)." % (best[1], best[0])))
            try:
                profile = Path(s.profile_path).expanduser().read_text()
                missing = [p for p in peers if "<address>%s</address>" % p not in profile]
                out.append(("fail", "The profile file lacks %s: press Apply." % ", ".join(missing)) if missing
                           else ("ok", "Profile file %s lists the peer." % s.profile_path))
            except OSError:
                out.append(("fail", "Profile file %s is missing: press Apply." % s.profile_path))
        else:
            out.append(("ok", "Multicast mode: no profile in use."))
        topics, error = core.discover_topics(s, spin_time=5)
        if topics is None:
            out.append(("fail", "Could not list topics: %s" % error))
            return out
        isaac = [t for t in ISAAC_TOPICS if t in topics]
        if isaac:
            out.append(("ok", "Isaac topics visible: %s (%d topics in all)." % (", ".join(isaac), len(topics))))
        else:
            best = core.best_local_address(s.peers()[0], core.local_ipv4_addresses()) if unicast and s.peers() else None
            hint = ("The Isaac machine must list %s as a peer in its profile and be restarted, and its firewall must "
                    "allow UDP 7400-7500 from this PC. Both sides need domain %d." % (best[1] if best else "this PC",
                                                                                    s.ros_domain_id))
            out.append(("fail", "No Isaac topics visible (%d topics in all). Is Isaac running? %s" % (len(topics), hint)))
        return out

    def show_checks(self, results):
        self.check_btn.setEnabled(True)
        self.results.clear()
        marks = {"ok": ("OK", "#1b5e20"), "warn": ("!", "#8a5a00"), "fail": ("FAIL", "#b71c1c")}
        for level, text in results:
            mark, color = marks[level]
            item = QtWidgets.QListWidgetItem("[%s] %s" % (mark, text))
            item.setForeground(QtGui.QColor(color))
            self.results.addItem(item)
        for level, text in results:
            self.note("DDS check: [%s] %s" % (level, text))


def set_app_identity(app):
    """Application icon (the UTM crest, also used by dialogs) and the name a launcher entry matches."""
    app.setApplicationName(APP_ID)
    app.setDesktopFileName(APP_ID)
    if ICON_FILE.is_file():
        app.setWindowIcon(QtGui.QIcon(str(ICON_FILE)))


def main():
    app = QtWidgets.QApplication(sys.argv)
    set_app_identity(app)
    win = MainWindow()
    win.show()
    signal.signal(signal.SIGINT, lambda *_: setattr(win, "signalled", True))
    signal.signal(signal.SIGTERM, lambda *_: setattr(win, "signalled", True))
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
