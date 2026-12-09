# fr3-impedance-tracking

Cartesian impedance control and vision tracking for the **Franka Research 3
(FR3)** with a wrist-mounted **Intel RealSense D405**, on **ROS 2 Humble**.
A 1 kHz Cartesian impedance controller holds the arm compliantly; a vision
node estimates the pose of a marked part from the wrist camera; a tracking
node streams the controller's equilibrium so the arm follows the part; and a
PySide6 operator panel drives all of it, one button press per motion. A
Meta Quest 2 can also drive the arm by hand through the same controller
(teleoperation). The panel also runs against a mock cell, so you can try it
without a robot.

![The cell panel while tracking](docs/images/panel_tracking.png)

## Features

- **Cartesian impedance controller** (`fr3_mating_controllers`): a
  `franka_ros2` controller plugin at 1 kHz with tool-frame stiffness, live
  gain and speed changes, slew-limited setpoints, a float (gravity-
  compensated) mode, wrench and torque caps, torque-rate limiting and a
  joint-limit wall with a speed brake.
- **Vision tracking** (`fr3_tracking`): `tracking_node` follows the part at
  50 Hz by moving the controller's equilibrium. It holds by itself on stale
  vision, at the Z floor, at the workspace box, near joint limits or past
  its lead cap, and stops on wrist buzz or if the controller is switched out.
- **Perception** (`roscam`, `object_pose_cpp`): ArUco pose from in-process
  D405 capture (no image topics on the ROS graph), the marker distance
  taken from depth, a Kalman filter in the robot base frame, a part-pose
  contract (`/object/*`), and a depth-based part estimator in C++ that can
  run in shadow mode or check the marker.
- **Operator panel** (`fr3_cell`): status chips, a single fault banner,
  camera view, force and lead plots; position-mode ALIGN through MoveIt;
  the torque ladder PRE-FLIGHT, FLOAT, HOLD, SETPOINT, TRACK; GRIP and PLACE
  with the Franka Hand; gain presets; taught poses; rosbag recording; a
  STOP NOW that is always in the same place.
- **Quest 2 teleoperation** (`fr3_teleop`): a WebXR page in the Quest
  Browser streams the controllers to `xr_bridge`, and `teleop_node` (100 Hz)
  moves the controller's equilibrium while the grip is held. Position and
  orientation through a clutch, the Franka Hand on the trigger, five speeds
  and an elbow swivel on the right stick, small moves on the left stick, a
  push cap and contact vibration. It clamps to the workspace box and floor,
  and holds the arm on stale input and near the joint limits. The panel's
  TELEOP window shows the session and holds its settings.
- **Mock cell**: a fake robot, controller manager, MoveIt and vision on an
  isolated DDS domain, with fault injection, for trying the panel and for
  the tests.
- **Bring-up tooling**: a read-only preflight check of the RT kernel,
  network, DDS isolation and camera; a CycloneDDS profile that keeps ROS
  traffic off the robot's network link; hand-eye calibration.

## Safety

> [!WARNING]
> This software moves a real robot. Read [docs/operator_guide.md](docs/operator_guide.md)
> before you use it on an FR3.
>
> - **Nothing moves by itself.** Every motion starts from an operator button
>   press in the panel.
> - **STOP NOW is a software stop, not an emergency stop.** It halts MoveIt,
>   ends tracking and pins the equilibrium where the arm is. It has no
>   safety rating. Keep the Franka's external enabling/stop device in your
>   hand whenever the arm is powered.
> - **Tune gains with care.** Stiffness, damping and speed limits change
>   how hard and fast the arm moves. Start soft and slow, change one value
>   at a time, and stay clear of the workspace while you do.
> - The authors give no warranty (see [LICENSE](LICENSE)). You are
>   responsible for the risk assessment of your own cell.

**Status.** This is research code, run on one FR3 cell. The impedance
ladder (FLOAT, HOLD, SETPOINT), TRACK of a hand-moved marked cube, GRIP,
PLACE AT B and the controller's joint-limit wall have run on the arm. The
marker-free depth estimator runs in shadow (reporting) mode only. Quest 2
teleoperation of position and orientation, with the trigger gripper, has run
on the arm over USB. The newer teleop controls (speed levels, base-z moves,
the push cap, contact vibration, the TELEOP window's joint -/+) have been
tested against the mock cell and the test suites only.

## Architecture

```mermaid
flowchart LR
  subgraph T1["Terminal 1: franka_ros2 + MoveIt"]
    CM["ros2_control_node<br/>FCI hardware, fr3_arm_controller,<br/>franka_robot_state_broadcaster"]
    IMP["cartesian_impedance_stroke_controller<br/>1 kHz, loaded into T1's controller manager"]
    MG["move_group"]
    HAND["franka_gripper"]
  end
  subgraph T2["Terminal 2: fr3_cell.launch.py"]
    VIS["vision node<br/>cam_pub or vision_standalone<br/>D405 captured in-process"]
    TRK["tracking_node"]
    GRIP["grip_node"]
    PANEL["cell panel"]
  end
  CM -->|"/franka_robot_state_broadcaster/robot_state"| TRK
  CM -->|"robot_state (50 Hz relay)"| PANEL
  CM -->|"robot_state (50 Hz relay)"| GRIP
  VIS -->|"/object/pose, /object/pose_raw"| TRK
  VIS -->|"/object/pose_raw, /aruco/target_pose_raw"| GRIP
  VIS -->|"/aruco/pose_raw, /object/*, debug image"| PANEL
  TRK -->|"/cartesian_impedance_stroke_controller/equilibrium_pose"| IMP
  GRIP -->|"equilibrium_pose"| IMP
  PANEL -->|"equilibrium_pose (SETPOINT)"| IMP
  PANEL -->|"start / stop tracking"| TRK
  PANEL -->|"grip / place"| GRIP
  PANEL -->|"switch controllers, gains"| CM
  PANEL -->|"position moves"| MG
  MG --> CM
  GRIP -->|"move / grasp"| HAND
  IMP --- CM
```

Only one node writes the equilibrium at a time: the panel refuses its own
setpoints while TRACK or GRIP runs. More in
[docs/architecture.md](docs/architecture.md).

## Repository layout

| Path | What it is |
|---|---|
| [`fr3_mating_controllers/`](fr3_mating_controllers/) | The 1 kHz Cartesian impedance controller plugin for `franka_ros2` |
| [`fr3_tracking/`](fr3_tracking/) | `tracking_node` (vision tracking on the impedance controller) and `state_recorder` (1 kHz robot-state CSV) |
| [`roscam/`](roscam/) | Vision: `cam_pub`, `vision_standalone`, the part estimator, `depth_checked`, `handeye_calib` |
| [`object_pose_cpp/`](object_pose_cpp/) | The part estimator in C++, as a Python extension |
| [`fr3_teleop/`](fr3_teleop/) | Quest 2 teleoperation: the WebXR page, `xr_bridge`, `teleop_node` and `teleop_metrics` |
| [`fr3_cell/`](fr3_cell/) | The cell: launch file, parameters, DDS profile, hand-eye file, part files, the operator panel, mock cell, scripts, offline vision tools |
| [`hardware/camera_mount/`](hardware/camera_mount/) | The D405 wrist mount (STEP, CC BY 4.0, see below) |
| `docker/` | A container that runs the mock panel |
| [`docs/`](docs/) | Documentation (index below) |
| [`fr3_impedance_tracking.repos`](fr3_impedance_tracking.repos) | Source dependencies: `franka_ros2` v2.0.4, `franka_description` 1.0.1 |
| [`requirements.txt`](requirements.txt) | Python packages not available (or not new enough) as Humble debs |
| [`run_tests.sh`](run_tests.sh) | Build and run every test and linter |

## Quickstart: the panel without a robot (native)

Ubuntu 22.04 with ROS 2 Humble installed. Details and prerequisites are in
[docs/installation.md](docs/installation.md).

```bash
mkdir -p ~/fr3_ws/src && cd ~/fr3_ws/src
git clone https://github.com/knnurl/fr3-impedance-tracking.git
vcs import < fr3-impedance-tracking/fr3_impedance_tracking.repos
cd ~/fr3_ws
PKGS="fr3_cell franka_bringup franka_fr3_moveit_config franka_gripper"
rosdep install -y --ignore-src --from-paths $(colcon list --packages-up-to $PKGS --paths-only)
pip3 install -r src/fr3-impedance-tracking/requirements.txt
colcon build --symlink-install --packages-up-to $PKGS --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch fr3_cell fr3_cell.launch.py mock:=true      # the panel against a fake cell, no robot
```

The mock cell and the panel run on their own DDS domain (88, loopback
only), so they cannot see or command a real robot on the same network.

## Quickstart: Docker

```bash
cd fr3-impedance-tracking
docker build -t fr3-impedance-tracking -f docker/Dockerfile .
./docker/run_mock.sh
```

`run_mock.sh` opens the mock panel on your desktop through X11. The
container is for the mock only; for a real arm, build natively on a
real-time kernel.

## Running on a real FR3

You need a PREEMPT_RT kernel, a dedicated network port for the robot,
`libfranka` matching your robot's system version, the D405 on USB, the
camera mount, a hand-eye calibration and an end-effector profile in Desk.
See [docs/installation.md](docs/installation.md) and
[docs/setup_and_calibration.md](docs/setup_and_calibration.md).

Then, from `~/fr3_ws`, in two terminals:

```bash
# Terminal 1: checks, then the FCI driver and MoveIt
source src/fr3-impedance-tracking/fr3_cell/scripts/fr3_env.sh
fr3_preflight && ros2 launch franka_fr3_moveit_config moveit.launch.py robot_ip:=$FR3_ROBOT_IP

# Terminal 2: impedance controller (inactive), hand-eye TF, vision,
# tracking_node, grip_node and the panel
source src/fr3-impedance-tracking/fr3_cell/scripts/fr3_env.sh
ros2 launch fr3_cell fr3_cell.launch.py
```

`fr3_env.sh` pins DDS to CycloneDDS with the cell's interface isolation,
sets `FR3_ROBOT_IP` (default `172.16.0.2`) and `FR3_LOG_DIR`, sources the
workspace, and defines `fr3_preflight`. The panel tour, the commissioning
ladder and the stop semantics are in
[docs/operator_guide.md](docs/operator_guide.md).

## Teleoperation with a Quest 2

The Quest Browser opens a page that `xr_bridge` serves, over USB (`adb
reverse`) or over Wi-Fi with https. The panel's **TELEOP** button starts
`teleop_node`. A two-drag calibration lines the headset up with the robot,
then the arm follows the right controller while its grip is held. Setup,
controls and every limit are in [fr3_teleop/README.md](fr3_teleop/README.md).
The first session with the arm is in [docs/teleop_bringup.md](docs/teleop_bringup.md).

![The panel's TELEOP window: live numbers, contact force against the push cap, settings and joints](docs/images/teleop_window.png)

The TELEOP window opens with the session. It shows speed, lead, link and
contact force against the push cap, with 30 s plots. It also holds the
session and force settings (live during TELEOP), the joints with their room
to the limits (-/+ 2 deg steps in position mode), and a side bar with the
wrist D405 and cell ZED 2i views. STOP NOW and Esc work from either window.

![The Quest page while streaming](docs/images/teleop_page.png)

The Quest page while streaming: what is connected, the link rate and round
trip, the last event, and the steps to drive.

The panel screenshots here are rendered from fixed scenes by
[`fr3_cell/cell/visual.py`](fr3_cell/cell/visual.py), the panel's visual
regression test. The page screenshot is from `page_smoke.py` with a fake
headset.

## Tests

```bash
cd ~/fr3_ws
./src/fr3-impedance-tracking/run_tests.sh
```

It builds the packages, then runs the C++ unit tests (gtest), the Python
tests (pytest: panel logic, persistence, grip geometry, vision, estimator
parity, the teleop bridge's protocol), smoke tests of the real
`tracking_node` and `teleop_node` in fake cells and of the real `xr_bridge`
fed by a scripted page, and every linter. No robot or camera is touched; tests that start ROS nodes use
their own DDS domains.

## Documentation

| Document | Contents |
|---|---|
| [docs/installation.md](docs/installation.md) | Requirements, native build step by step, Docker, troubleshooting |
| [docs/operator_guide.md](docs/operator_guide.md) | Bring-up, panel tour, shortcuts, stops, safety rules, taught poses, logs |
| [docs/setup_and_calibration.md](docs/setup_and_calibration.md) | Network, RT and DDS, preflight, Desk, camera mount, hand-eye, markers, part files |
| [docs/controller.md](docs/controller.md) | The Cartesian impedance controller |
| [docs/tracking.md](docs/tracking.md) | `tracking_node`: the tracking law, holds and stops |
| [docs/perception.md](docs/perception.md) | Vision: capture, ArUco, filtering, the part estimator |
| [docs/teleop_bringup.md](docs/teleop_bringup.md) | First teleop session with a headset and the arm: the stages and what each must show |
| [fr3_teleop/README.md](fr3_teleop/README.md) | Quest 2 teleoperation: running it, the page, the bridge, `teleop_node`'s controls and limits |
| [docs/architecture.md](docs/architecture.md) | Nodes, topics, services and how they fit together |
| [CONTRIBUTING.md](CONTRIBUTING.md) | How to contribute |

## Licence and third-party material

This repository is licensed under the [Apache License 2.0](LICENSE),
copyright Kaan Ural.

The D405 camera mount in `hardware/camera_mount/franka_D405_camera_mount.step`
is "Realsense D405 Camera Mount for Franka Robot Arms" by **Lele Burger**,
from [MakerWorld](https://makerworld.com/en/models/1925363-realsense-d405-camera-mount-for-franka-robot-arms),
licensed under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)
and included unmodified. It is not covered by the Apache License. See
[NOTICE](NOTICE).

`franka_ros2` and `franka_description` are fetched from Franka Robotics'
repositories under their own licences.
