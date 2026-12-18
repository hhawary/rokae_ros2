# rokae_ros2: xMate CR12 with MoveIt 2, Isaac Sim and a read-only real-arm mirror

ROKAE's ROS 2 stack for xMate arms, plus changes for the CR12: simulation in NVIDIA Isaac Sim, a
MoveIt kinematics fix, a monitor that mirrors a real arm without controlling it, and a control panel (a
window with buttons, in Python or Rust) to start and stop it all.

The vendor's original README is kept as [README.upstream.md](README.upstream.md) (Chinese).

## How it fits with `isaac_assets`

| Repository | Runs on | Contains |
| --- | --- | --- |
| `rokae_ros2` (this one) | ROS machine | drivers, robot description, MoveIt 2, ros2_control, monitor, relay |
| `isaac_assets` | GPU machine | Isaac Sim scripts, robot URDF/USD/meshes, scene, Docker files, simulator stub |

They share only ROS 2 topics. Neither imports code from the other.

## Architecture

### Components

```mermaid
flowchart TB
  subgraph ROS["ROS machine (this repo)"]
    MG[MoveIt 2 move_group]
    CM[controller_manager]
    MON[robot_status_monitor]
    REL[real_to_isaac_relay.py]
    RSP[robot_state_publisher]
  end
  subgraph GPU["GPU machine (isaac_assets)"]
    SIM[Isaac Sim]
  end
  ARM[Robot controller]
  MG --> CM
  CM <-->|DDS topics| SIM
  REL -->|DDS topic| SIM
  MON <-->|vendor SDK, queries only| ARM
  MON --> REL
  MON --> RSP
```

### Data flow

```mermaid
flowchart LR
  CM[TopicBasedSystem plugin] -->|/isaac_joint_commands| SIM[Isaac Sim or stub]
  SIM -->|/isaac_joint_states| CM
  SIM -->|/wrist_camera/*, /overview_camera/image_raw| TOOLS[RViz or your nodes]
  MON[robot_status_monitor] -->|/real_joint_states| RSP[robot_state_publisher]
  MON -->|/real_joint_states| REL[relay]
  REL -->|/isaac_joint_commands| SIM
```

All joint messages are `sensor_msgs/JointState`.

### Control path and mirroring path

```mermaid
flowchart TB
  subgraph Control["Control path: ROS decides how the robot moves"]
    direction LR
    A[Demo or RViz] --> B[MoveIt 2] --> C[Trajectory controller] --> D{Hardware plugin}
    D -->|use_fake_hardware| E[Mock system]
    D -->|use_isaac_sim| F[Isaac Sim]
    D -->|neither| G[Real arm, powered on by the driver]
  end
  subgraph Mirror["Mirroring path: ROS only watches"]
    direction LR
    H[Real arm, controlled elsewhere] -->|state queries| I[Monitor] --> J[RViz or Isaac Sim]
  end
```

Do not run both paths against Isaac at once: the relay and MoveIt would both publish
`/isaac_joint_commands`.

## Prerequisites

| Item | Version |
| --- | --- |
| OS | Ubuntu 22.04 |
| ROS 2 | Humble, with `rosdep` and `colcon` (desktop install for RViz) |
| Vendor SDK | xCore SDK C++ 0.7.1 (see `rokae_hardware/sdk/VERSION`) |
| Robot controller | v3.2.1 or later (real arm only) |
| Isaac Sim | 6.2.0, on the GPU machine (only for simulation in Isaac) |
| GPU, driver, Docker | needed only on the GPU machine; see the `isaac_assets` README |

## Install, build, run

### 1. Get the code

```bash
mkdir -p ~/cr12_ws/src && cd ~/cr12_ws/src
git clone <this repository URL> rokae_ros2
```

### 2. Add the vendor SDK libraries (not in git)

Download the Linux x86_64 package from the
[xCoreSDK-CPP v0.7.1 release](https://github.com/RokaeRobot/xCoreSDK-CPP/releases/tag/v0.7.1),
read its licence, and copy both static libraries **directly** into `sdk/lib/`:

```bash
cp <unpacked SDK>/lib/Linux/x86_64/libxCoreSDK.a  rokae_ros2/rokae_hardware/sdk/lib/
cp <unpacked SDK>/lib/Linux/x86_64/libxMateModel.a rokae_ros2/rokae_hardware/sdk/lib/
```

The SDK is needed to build, even if you only use simulation. `.gitignore` keeps `*.a` out of git.

### 3. Build

```bash
cd ~/cr12_ws
source /opt/ros/humble/setup.bash
sudo rosdep init   # once per machine
rosdep update
# warehouse_ros_mongo is listed by a vendor MoveIt config but has no Humble package; it is not used here
rosdep install --from-paths src --ignore-src -r -y --skip-keys warehouse_ros_mongo
colcon build --symlink-install
source install/setup.bash
```

## Run with Docker (Humble)

Needs Docker with Compose. Add the two SDK libraries first (step 2 above), then:

```bash
docker compose build
xhost +local:root                          # lets RViz in the container open a window
docker compose up moveit                   # MoveIt 2 + RViz on mock hardware
docker compose run --rm demo joint_s_line  # second terminal; also cartesian_s_line
```

| Service | What it runs |
| --- | --- |
| `moveit` | MoveIt 2, ros2_control with mock hardware, RViz |
| `demo <name>` | A `rokae_example` launch file, CR12 |
| `isaac` | MoveIt 2 driving Isaac Sim; start the `isaac_assets` container first |
| `gui` | The control panel window (Python), see [Control panel](#control-panel-gui) |
| `mirror`, `relay` | Read-only real-arm monitor (`ROBOT_IP` required) and the relay into Isaac Sim |

`RVIZ=false docker compose up moveit` starts the planner without RViz (also `rviz:=false` on `rokae_moveit_launch.py`).
`ROS_DOMAIN_ID`, `PEER_IP` and `RVIZ` can be set in a `.env` file. Without a display RViz exits and the rest keeps
running. Run `xhost -local:root` afterwards to remove the window permission.

**Control panel in Docker:** `docker compose up gui` opens the panel window, and the panel starts MoveIt, the mirror and
the relay itself, inside the same container. Its settings, logs and leftover list are kept in `~/.config/rokae_gui` on the
host. The image installs `python3-pyqt5` and `ping` for it, so **rebuild the image** (`docker compose build`) after
updating from a version without the `gui` service. Keep `moveit` and `gui` from running together: the panel starts its
own MoveIt.

## Control panel (GUI)

A window with buttons for the four things you normally start from terminals. There are two versions with the same
behaviour, the same settings file (`~/.config/rokae_gui/settings.json`) and the same logs, so you can use either.

| | Python (`rokae_gui/`) | Rust (`rokae_gui_rs/`) |
| --- | --- | --- |
| Toolkit | PyQt5 | egui, one self-contained binary |
| Start | `python3 rokae_gui/rokae_control_gui.py` | `cargo build --release`, then `rokae_gui_rs/target/release/rokae_gui_rs` |
| Docker | `docker compose up gui` | not in the image; build it on the host |
| Tests | 62 (logic and window, offscreen) | 25 (logic, processes, task life cycle) |
| Details | [rokae_gui/README.md](rokae_gui/README.md) | [rokae_gui_rs/README.md](rokae_gui_rs/README.md) |

**Control tab.** Four cards, each with Start/Stop and a log tab:

| Card | Runs | Notes |
| --- | --- | --- |
| Mirror (read-only) | `real_robot_mirror.launch.py` | Needs the robot address. Sends no commands. |
| Relay to Isaac Sim | `real_to_isaac_relay.py` | Warns when the mirror is not running. |
| MoveIt control | `rokae_moveit_launch.py` | See the fake-hardware box below. |
| Set manual mode and power off | `robot_set_manual` | One-shot; refused while MoveIt controls the real arm. |

**MoveIt on fake hardware** is a checkbox above the cards, ticked by default. Ticked: MoveIt runs on a simulated arm
(`use_fake_hardware:=true`), no robot or local IP is needed, nothing connects to a robot and there is no safety question.
Unticked: MoveIt connects to the real arm, **powers it on and moves it**, so the panel asks for confirmation and shows a red
bar while it runs. The box is locked while MoveIt runs.

**Rules the panel enforces.** Mirror and real MoveIt exclude each other (both hold the robot connection). The robot IP and
local IP must be valid and the local IP must belong to this PC. Stopping sends SIGINT to the whole process group, then
SIGTERM, then SIGKILL, with extra time for MoveIt so it can leave the arm safe. Closing the window stops everything first.
If the panel was killed, the next start offers to stop the leftover processes.

**Fast DDS tab.** Writes the unicast peer profile for this PC and gives the matching file for the Isaac machine, then checks
ping, the profile and whether `/isaac_joint_states` or `/clock` are visible.

**Look.** The UTM crest is the window and taskbar icon and the CAIRO logo is in a header bar (`rokae_gui/assets/`). To add the
Python panel to the application menu with that icon: `sh rokae_gui/install_launcher.sh` (remove with `--remove`).

### Leaving the arm safe

When MoveIt stops, the hardware plugin goes idle, **selects manual mode, then powers the drives off**
(`on_deactivate`). Set `<param name="power_off_on_shutdown">false</param>` in the ros2_control hardware block to keep the arm
powered. If the controller refuses manual mode while powered, the mode change is retried after power off. The same order is
used by `ros2 run rokae_hardware robot_set_manual <robot_ip> <local_ip>` (asks for `yes`, or pass `--yes`), the command
behind the "Set manual mode" card. This order has not been run on a robot yet: try the first stop with someone at the arm
and the emergency stop in reach.

## Run in simulation only (mock hardware)

No robot and no GPU needed.

```bash
# terminal 1
ros2 launch rokae_hardware rokae_moveit_launch.py robot_type:=CR12 use_fake_hardware:=true
# terminal 2, after "You can start planning now!"
ros2 launch rokae_example joint_s_line.launch.py robot_type:=CR12
ros2 launch rokae_example cartesian_s_line.launch.py robot_type:=CR12
```

To exercise the Isaac topic bridge without Isaac, run the stub from `isaac_assets`:

```bash
python3 <isaac_assets>/scripts/isaac_sim_stub.py                      # terminal 1
ros2 launch rokae_hardware rokae_moveit_launch.py robot_type:=CR12 use_isaac_sim:=true   # terminal 2
```

## Run with Isaac Sim on another machine

1. Use the same `ROS_DOMAIN_ID` on both machines: `export ROS_DOMAIN_ID=0`.
2. If `ros2 topic list` does not show the other machine's topics (multicast is blocked), give each
   side the other as a unicast peer:

```bash
ros2 run rokae_isaac_sim make_fastdds_profile.sh <GPU machine address> ~/fastdds_peers.xml
export FASTRTPS_DEFAULT_PROFILES_FILE=~/fastdds_peers.xml
ros2 daemon stop
```

   On the GPU machine set `PEER_IP=<ROS machine address>` in `isaac_assets/.env`.
3. Start Isaac (see `isaac_assets`), then:

```bash
ros2 topic echo --once /isaac_joint_states
ros2 launch rokae_hardware rokae_moveit_launch.py robot_type:=CR12 use_isaac_sim:=true
```

The profile lists the standard multicast discovery address and loopback as well as your peer. Keep
all three, or processes on the same machine stop finding each other.

No custom QoS profiles are used: the nodes added here use the default reliable, keep-last QoS.

## Mirror a real arm (read-only)

> Do this only with permission and supervision. The monitor sends no commands, but it opens a second
> network connection to a controller that may be in use. Whether a controller accepts two SDK clients
> while another program is moving the arm has not been confirmed.

```bash
ros2 launch rokae_hardware real_robot_mirror.launch.py robot_ip:=<controller address>
```

To mirror into Isaac Sim as well:

```bash
ros2 launch rokae_hardware real_robot_mirror.launch.py robot_ip:=<controller address> rviz:=false
ros2 run rokae_isaac_sim real_to_isaac_relay.py      # second terminal
```

> **Danger:** `rokae_moveit_launch.py` with `use_fake_hardware:=false`, and `rokae_driver`, are not
> read-only. They change the operating mode and **power the arm on** at startup.

## Configuration and parameters

### `rokae_moveit_launch.py`

| Argument | Meaning |
| --- | --- |
| `robot_type` | Model name; use `CR12` |
| `use_fake_hardware` | `true`: mock system that echoes commands |
| `rviz` | `true` (default): start RViz; `false` for the planner only |
| `use_isaac_sim` | `true`: topic bridge to Isaac Sim or the stub (CR12 only) |
| `robot_ip`, `local_ip` | Controller and local network card addresses; real arm only |

MoveIt's default speed and acceleration scaling are set to 0.01, so motions are slow. Raise the
sliders in RViz to go faster.

### `real_robot_mirror.launch.py`

| Argument | Default | Meaning |
| --- | --- | --- |
| `robot_ip` | none (required) | Controller address |
| `robot_type` | `CR12` | Model used for display |
| `dof` | `6` | 7 for seven-axis models |
| `rate_hz` | `10.0` | Polling rate |
| `rviz` | `true` | Start RViz |

### `real_to_isaac_relay.py`

ROS parameters `in_topic` (`/real_joint_states`) and `out_topic` (`/isaac_joint_commands`). It
forwards joint names and positions only.

### Isaac bridge

- Controllers: `rokae_hardware/config/xMateCR12_isaac_controllers.yaml` (100 Hz).
- `sum_wrapped_joint_states: true` lets joints report angles beyond one turn.
- Each CR12 position state has `initial_value` 0.0 in `xMateCR12.ros2_control.xacro`.

### Frames added to the CR12

| Frame | Offset from `xMateCR12_link6` | When |
| --- | --- | --- |
| `xMateCR12_flange` | z +0.0645 m | always |
| `wrist_camera_optical_frame` | z +0.02 m | `use_isaac_sim:=true` |

The offset matches the flange pose reported by one CR12 controller (checked in two poses). Verify it on
your own robot. MoveIt's planning tip is unchanged.

## Troubleshooting

| Symptom | Cause | Fix |
| --- | --- | --- |
| `No rule to make target .../sdk/lib/libxMateModel.a` | Libraries missing, or left in a subfolder | Copy both `.a` files directly into `sdk/lib/` |
| `rosdep` fails: `Unable to locate package ros-humble-warehouse-ros-mongo` | No Humble package exists | Add `--skip-keys warehouse_ros_mongo` |
| `rosdep` cannot resolve `orocos_kdl` or `rviz` | ROS 1 era key names | Fixed here (`orocos_kdl_vendor`, `rviz2`) |
| Demo cannot solve inverse kinematics | `kinematics.yaml` lacked `robot_description_kinematics`, and launch files passed it in the wrong shape | Fixed here for CR12 and the MoveIt demos |
| Simulated arm swings to its joint limits when MoveIt connects | No initial state, so undefined targets were sent | Fixed here with `initial_value` |
| `Unable to parse the value of parameter robot_description as yaml` | A colon followed by a space in a xacro comment; demo launches read the description as YAML | Remove `: ` from comments in the description files |
| Topics from the other machine are missing | Multicast blocked between the machines | Unicast profile on both sides, same domain ID |
| RViz says no planning library is loaded, after adding a profile | Peer list left out multicast, so local processes did not all find each other | Keep the multicast entry; run `ros2 daemon stop` |
| Monitor hangs at "Connecting" | Wrong or unreachable controller address | `ping` it first; check you are on its subnet |
| `sequence size exceeds remaining buffer` | Unknown; seen between a Humble machine and Isaac's bundled Jazzy | Check `/isaac_joint_states` is complete; see limitations |
| Panel in Docker: no window, or `could not connect to display` | The container may not use your display | Run `xhost +local:root` first and keep `DISPLAY` set; `xhost -local:root` afterwards |
| Panel: `Local IP ... is not an address of this PC` | The cable or network card is not on the robot network | Fix the connection or the Local IP setting; "fake hardware" needs neither |
| Panel's log area is empty (Rust version, older build) | The layout pushed it off the bottom of the window | Rebuild; fixed |
| `pkill -f <name>` kills your own shell | The pattern also matches the command that contains it | Find the process ID first, then `kill` it |

## Known limitations

- Isaac support and the flange frame exist for the CR12 only.
- A MoveIt-planned motion was tested against the stub, not against Isaac Sim itself. Real-arm mirroring
  into Isaac was tested.
- The `sequence size exceeds remaining buffer` warning is unexplained; one message arrived with an
  incomplete velocity list.
- `controll_movej.launch.py` and `real_moveit.launch.py` still load kinematics the old way, and the
  CR12 OMPL settings are not applied. Some other models lack the kinematics fix.
- The control panels have unit tests (Python 62, Rust 25) that use dummy commands; they never contact a robot. The rest of
  the repository has no unit tests or lint configuration.
- The `gui` Docker service, the Docker image changes for it and the Rust panel's full release build have not been run:
  only the Python panel, the Rust debug build and their tests were.
- Selecting manual mode before power off (see "Leaving the arm safe") has not been run against a real arm.
- Only the Python panel has a menu-entry installer; the Rust binary registers the same application name, so the entry
  can point at it.
- Upstream files contain the vendor's example network addresses as launch defaults and in the Chinese
  documentation. Always pass your own.

## Licence

Apache License 2.0, the same as upstream: see [LICENSE](LICENSE). Original work © ROKAE
(https://github.com/RokaeRobot/rokae_ros2). Changes are listed commit by commit in the git history. The
xCore SDK libraries are **not** part of this repository and have their own terms.
