# CSCI 4551 Baby Bassinet

This ROS 2 project runs a TurtleBot3 Waffle and an OpenMANIPULATOR-X arm in a furnished nursery in Gazebo. Two scenes stage the baby's face visible or covered by a blanket. The arm is mounted on the crib's foot rail. A separate ROS demo generates synthetic radar measurements for a breathing estimator.

## ROS 2 architecture

The diagram shows the final sprint design. Dashed connections are planned.

![Baby Bassinet ROS 2 architecture showing sensors, alerts, manual controls, and arm pickup](docs/diagrams/bassinet_rqt.svg)

[Editable Excalidraw source](docs/diagrams/bassinet_rqt.excalidraw)

## Quick start

Use Ubuntu 24.04 (or WSL2 with Ubuntu 24.04) with ROS 2 Jazzy installed. Gazebo Harmonic, the TurtleBot packages and the arm's control packages can be installed with APT. The Git checkout is the ROS workspace, and it includes all of the nursery models and textures. The arm's source comes from a Git submodule, so clone with submodules:

```
git clone --recurse-submodules https://github.com/JustBryan64/CSCI4551-Robotics-Project-Baby-Bassinet-Project.git
cd CSCI4551-Robotics-Project-Baby-Bassinet-Project
```

If you already cloned without them, run `git submodule update --init` from the checkout.

From the checkout:

```
sudo apt install ros-dev-tools ros-jazzy-ros-gz ros-jazzy-turtlebot3-gazebo ros-jazzy-rviz2 ros-jazzy-rqt-graph \
  ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers ros-jazzy-gripper-controllers \
  ros-jazzy-position-controllers ros-jazzy-xacro
```

To bulid and run the project:
```
./scripts/bassinet build
./scripts/bassinet
```
Alternatively: 
```
./scripts/bassinet build
./scripts/bassinet run face-visible
```

They function the same. `run` starts Gazebo with the sensing and decision nodes (`demo:=true`), then the crib rocker, and last opens the control panel (Rock Baby, Alert Monitor, Drop Next Object, Stop Breathing, Clear Alert) once the arm controllers are active.

`./scripts/bassinet build` also builds the arm's description and bringup packages when the submodule is present.

## Choose a Gazebo test scene

Both scenes come with the repository. Stop the current launch with a single Ctrl+C before opening the other one, and wait for the prompt to return.

| Scene | What to expect | Command |
| --- | --- | --- |
| Face Visible | The blanket is at the foot of the mattress. | `./scripts/bassinet run face-visible arm:=true` |
| Face Covered | The blanket is positioned over the baby's face. | `./scripts/bassinet run face-covered arm:=true` |

Both use the same bedroom, crib, toys, robot, and sensors. Add `rviz:=true` to either launch for RViz or `gui:=false` to run the simulation server alone. In the 3D view, left-drag to pan, Shift + left-drag to orbit, and scroll to zoom.

## Robot arm

The OpenMANIPULATOR-X (4 joints plus a two-finger gripper, from [ROBOTIS-GIT/open_manipulator](https://github.com/ROBOTIS-GIT/open_manipulator), Apache 2.0) is mounted on the crib's foot rail and enlarged for the simulation. Add `arm:=true` to a scene to spawn it. Everything the arm does lives in the `/arm` namespace, so it does not clash with the TurtleBot's `/robot_description`.

Its placement, size and effort limits are defaults in `src/baby_bassinet_sim/launch/arm.launch.py` and can be overridden per launch:

| Option | Meaning |
| --- | --- |
| `arm_x`, `arm_y`, `arm_z` | Base position in meters (the crib is centered at `(2, 0)`) |
| `arm_yaw` | Direction the arm faces, in radians |
| `arm_scale` | Uniform size multiplier (lengths x s, mass x s^3, inertia x s^5) |
| `arm_effort`, `gripper_effort` | Joint effort limits written into the arm's description at launch |

Example: `./scripts/bassinet face-visible --engineering arm:=true arm_scale:=4 arm_effort:=475`

Larger scales need much more effort to hold the arm up, roughly the scale to the fourth power. Whether Gazebo enforces the effort limit as a hard cap has not been verified, so treat it as a configured value.

Check and move the arm from a second terminal:

```
source install/setup.bash
ros2 control list_controllers -c /arm/controller_manager
ros2 topic pub --once /arm/arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
  "{joint_names: [joint1, joint2, joint3, joint4], points: [{positions: [0.0, 1.0, 0.3, 0.0], time_from_start: {sec: 4}}]}"
```

The pose above is an example. Send all zeros to return the arm home. The gripper uses the `/arm/gripper_controller/gripper_cmd` action.

## Python programs

These programs are in `scripts/`. `./scripts/bassinet run` already starts the rocker and the control panel. Run the others from a second terminal after `source install/setup.bash`.

| Program | What it does | Run on its own |
| --- | --- | --- |
| `bassinet_controller.py` | Control panel with the buttons above | `python3 scripts/bassinet_controller.py` |
| `bassinet_rocker.py` | Rocks the crib slowly while the arm holds the side rail | `python3 scripts/bassinet_rocker.py` (add `--dry-run` to only plan), then `ros2 topic pub --once /bassinet/rock_cmd std_msgs/msg/String "{data: start}"` |
| `blanket_remover.py` | Lifts the blanket off the baby's face and tosses it to the floor | `python3 scripts/blanket_remover.py` (`--now` to run at once, `--dry-run` to only plan) |
| `face_clearer.py` | Finds out which object is on the face and clears it | `python3 scripts/face_clearer.py --detect` or `--dry-run` or `--once` |
| `arm_movement.py` | Keyboard jogging of the arm tip (w/a/s/d, r/f, q/e, o/c) | `python3 scripts/arm_movement.py` |
| `arm_kinematics.py` | Forward and inverse kinematics, with a self-test | `python3 scripts/arm_kinematics.py` |

## Run on a VM or lower-power machine

Use `--engineering` with either scene to turn off shadows and viewer anti-aliasing, start with a smaller viewer, and lower the RGB camera to 640 × 360 at 10 Hz. The robot, physics, LiDAR, IMU, and camera stay active. The profile is available to anyone who pulls the repo.

To create both Ubuntu desktop shortcuts, run `./scripts/install-desktop-shortcuts` and choose Allow Launching if Ubuntu prompts. The shortcuts use the engineering profile and point to this checkout. Run the installer again if you move the checkout.

## Check the project and run the radar demo

```
./scripts/bassinet check  # Validate the assets and both worlds
./scripts/bassinet radar  # Start the separate radar and estimator demo
./scripts/bassinet arm    # Start the arm alone in an empty world
./scripts/bassinet stop   # Stops the world
```

## Troubleshooting

If parts of the nursery are missing (room, crib, baby, toys), an earlier Gazebo run is usually still alive and serving meshes from a deleted temp folder. Clear it and relaunch:

```
./scripts/bassinet stop
```

Press Ctrl+C once when stopping a run and wait for the prompt. If the arm's controllers do not start on the first launch, stop everything and launch again.

The [testing guide](https://github.com/JustBryan64/CSCI4551-Robotics-Project-Baby-Bassinet-Project/blob/main/docs/TESTING.md) includes sensor commands, scene checks, radar inputs, and performance tips. See [asset credits and changes](https://github.com/JustBryan64/CSCI4551-Robotics-Project-Baby-Bassinet-Project/blob/main/ASSETS.md) for sources and licenses or the [nursery layout](https://github.com/JustBryan64/CSCI4551-Robotics-Project-Baby-Bassinet-Project/blob/main/src/baby_bassinet_sim/assets/README.md) for dimensions and collision behavior.

## Repository layout

| Path | Purpose |
| --- | --- |
| `scripts/` | Shared build, check, launch, stop, and desktop shortcut tools |
| `src/baby_bassinet_sim/` | Gazebo launch (nursery and arm), both worlds, models, and RViz config |
| `src/breathing_monitor/` | Radar simulator, breathing estimator, alert stub, and their ROS launch |
| `src/open_manipulator/` | OpenMANIPULATOR-X packages (Git submodule from ROBOTIS) |
| `docs/` | Testing guide |
