# CSCI 4551 Baby Bassinet

This ROS 2 project runs a TurtleBot3 Waffle in a furnished nursery in Gazebo.
Two scenes stage the baby's face visible or covered by a blanket. A separate
ROS demo generates synthetic radar measurements for a breathing estimator.

## Quick start

Use Ubuntu 24.04 with ROS 2 Jazzy installed. Gazebo Harmonic and the TurtleBot
packages can be installed with APT. The Git checkout is the ROS workspace, and
it includes all of the nursery models and textures.

From the checkout:

```bash
sudo apt install ros-dev-tools ros-jazzy-ros-gz ros-jazzy-turtlebot3-gazebo ros-jazzy-rviz2 ros-jazzy-rqt-graph
./scripts/bassinet build
./scripts/bassinet face-visible
```

## Choose a Gazebo test scene

Both scenes come with the repository. Stop the current launch with **Ctrl+C**
before opening the other one.

| Scene | What to expect | Command |
| --- | --- | --- |
| **Face Visible** | The blanket is at the foot of the mattress. | `./scripts/bassinet face-visible` |
| **Face Covered** | The blanket is positioned over the baby's face. | `./scripts/bassinet face-covered` |

Both use the same bedroom, crib, toys, robot, and sensors. Add `rviz:=true` to
either launch for RViz or `gui:=false` to run the simulation server alone.
In the 3D view, left-drag to pan, Shift + left-drag to orbit, and scroll to zoom.

## Run on a VM or lower-power machine

```bash
./scripts/bassinet face-covered --engineering
```

Use `--engineering` with either scene to turn off shadows and viewer
anti-aliasing, start with a smaller viewer, and lower the RGB camera to
640 × 360 at 10 Hz. The robot, physics, LiDAR, IMU, and camera stay active.
The profile is available to anyone who pulls the repo.

To create both Ubuntu desktop shortcuts, run
`./scripts/install-desktop-shortcuts` and choose **Allow Launching** if Ubuntu
prompts. The shortcuts use the engineering profile and point to this checkout.
Run the installer again if you move the checkout.

## Check the project and run the radar demo

```bash
./scripts/bassinet check  # Validate the assets and both worlds
./scripts/bassinet radar  # Start the separate radar and estimator demo
```

The [testing guide](docs/TESTING.md) includes sensor commands, scene checks,
radar inputs, and performance tips. See [asset credits and changes](ASSETS.md)
for sources and licenses or the [nursery layout](src/baby_bassinet_sim/assets/README.md)
for dimensions and collision behavior.

## Repository layout

| Path | Purpose |
| --- | --- |
| `scripts/` | Shared build, check, launch, and desktop shortcut tools |
| `src/baby_bassinet_sim/` | Gazebo launch, both worlds, models, and RViz config |
| `src/breathing_monitor/` | Radar simulator, breathing estimator, alert stub, and their ROS launch |
| `docs/` | Testing guide |
