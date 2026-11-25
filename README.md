# CSCI 4551 Baby Bassinet

This ROS 2 project runs a TurtleBot3 Waffle in a furnished nursery in Gazebo.
The two scenes stage a clear view of the baby's face and a blanket covering it.
A separate ROS demo generates simulated radar measurements for a breathing estimator.

## Run the project

Use Ubuntu 24.04, ROS 2 Jazzy, and Gazebo Harmonic. The Git checkout is the ROS
workspace. Model files and textures are included in the repository.

From the repository root, install the dependencies and build both packages:

```bash
sudo apt install ros-dev-tools ros-jazzy-ros-gz ros-jazzy-turtlebot3-gazebo ros-jazzy-rviz2 ros-jazzy-rqt-graph
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select baby_bassinet_sim breathing_monitor
source install/local_setup.bash
```

## Choose a Gazebo test scene

Both scenes are included when you pull the repository. Run one at a time from
the sourced workspace and press **Ctrl+C** to stop before switching.

### Face Visible

The blanket is at the foot of the mattress, leaving the baby's face visible.
This is the default scene.

```bash
ros2 launch baby_bassinet_sim project.launch.py world:=bassinet.sdf
```

### Face Covered

The blanket is positioned over the baby's face for the obstruction test.

```bash
ros2 launch baby_bassinet_sim project.launch.py world:=bassinet_obstructed.sdf
```

The bedroom, crib, toys, and robot setup are the same in both tests. Add
`rviz:=true` to open RViz or `gui:=false` for a server-only run. In the
Gazebo viewport, left-drag pans, Shift + left-drag orbits, and scrolling zooms.

## Project guides

- [Asset sources and change log](ASSETS.md) lists creators, licenses, triangle counts, and asset changes.
- [Nursery layout and model behavior](src/baby_bassinet_sim/assets/README.md) explains placement, geometry, and collisions.
- [Testing and VM performance](docs/TESTING.md) covers scene checks, robot topics, radar input modes, and the local engineering profile.
