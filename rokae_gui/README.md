# Rokae control panel

A PyQt5 window to run the mirror, the Isaac relay, MoveIt control and "set manual mode" with buttons,
plus a guided Fast DDS setup.

    python3 rokae_gui/rokae_control_gui.py          # needs a display, e.g. DISPLAY=:0

Settings are kept in `~/.config/rokae_gui/settings.json`, logs of each run in `~/.config/rokae_gui/logs/`
(last 10 per task). `ROKAE_GUI_CONFIG` changes that folder.

## In Docker

    xhost +local:root && docker compose up gui      # from the repository root; rebuild the image once

See the main README. The Rust version of this panel is in `../rokae_gui_rs`.

## Logos

The UTM crest (`assets/utm_icon.png`) is the window and taskbar icon. The CAIRO logo (`assets/cairo_logo.png`) is in the
header bar above the tabs. Replace those two files to change them; the window still starts if they are missing.

### Application icon and menu entry

The UTM crest is the application icon (`assets/utm_icon.png`, 512 x 512). To add the panel to the application menu
and dock with that icon, run once on the PC that shows the window:

    sh rokae_gui/install_launcher.sh            # remove again with --remove

It writes `~/.local/share/applications/rokae-control-panel.desktop` and copies the icon; the entry starts
`run_panel.sh`, which sources ROS first. You can also start the panel with `rokae_gui/run_panel.sh`.

## Control tab

| Card | Runs | Ready when |
|---|---|---|
| Mirror | `ros2 launch rokae_hardware real_robot_mirror.launch.py` | log shows `Connected: model=` |
| Relay | `ros2 run rokae_isaac_sim real_to_isaac_relay.py` | log shows `relaying` |
| MoveIt | `ros2 launch rokae_hardware rokae_moveit_launch.py use_fake_hardware:=true` (default) or `:=false` (real arm) | `You can start planning now` |
| Set manual | `ros2 run rokae_hardware robot_set_manual ... --yes` | one-shot, shows `power=off mode=manual` |

The checkbox **MoveIt on fake hardware** (Control tab, on by default) runs MoveIt on a simulated arm: no robot IP or
local IP is needed, nothing connects to the robot, and there is no safety question. Untick it to control the real arm.
It is locked while MoveIt runs.

Rules enforced before a start:
- Mirror and MoveIt exclude each other (both own the robot connection).
- Set manual is refused while MoveIt runs.
- The relay without the mirror asks for confirmation (it would have nothing to relay).
- The robot IP and the local IP must be valid, and the local IP must exist on this PC.
- MoveIt and Set manual always ask for a safety confirmation (MoveIt powers the arm on and moves it).

Stopping sends SIGINT to the whole process group, then SIGTERM, then SIGKILL, with longer patience for MoveIt
so it can power the arm off. If MoveIt had to be killed the panel says the arm may still be powered: use Set manual.
Closing the window stops everything first. A banner shows the robot's power and mode (red on E-stop).

If the panel itself was killed, the next start offers to stop the leftovers (pidfile with start times, so a reused pid is
never touched).

## Fast DDS tab

1. Choose **Unicast peers** and enter the Isaac machine IP. The profile preview updates live.
2. **Apply** writes the profile (atomically, checked as XML) and restarts the ROS 2 daemon. Running tasks must be
   restarted; the cards say so.
3. On the Isaac machine, use **Copy profile for the Isaac machine** (it contains this PC's address on the peer's network)
   or **Save it as a file**.
4. **Run checks**: ping, address, profile content, and whether `/isaac_joint_states` or `/clock` are visible.
   When they are not, it tells you what to fix (peer listed on the Isaac side, ufw UDP 7400-7500, same domain ID).

## Tests

    python3 -m unittest discover -s rokae_gui/tests                                  # logic, 36 tests
    QT_QPA_PLATFORM=offscreen python3 -m unittest rokae_gui.tests.test_gui           # window, 18 tests
    python3 -m unittest discover -s rokae_gui/tests                                  # both, 54 tests

They use dummy shell commands and never contact the robot.
