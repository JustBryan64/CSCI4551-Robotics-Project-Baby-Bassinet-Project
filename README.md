# CSCI 4551 Baby Bassinet

Run the nursery demo on Ubuntu 24.04 with ROS 2 Jazzy, Gazebo Harmonic and the
TurtleBot3 Waffle. The Git checkout is the ROS workspace. The nursery assets and
textures ship with the package, so the demo needs no separate model downloads.

From the repository root, install the ROS dependencies and build the simulator:

```bash
source /opt/ros/jazzy/setup.bash
sudo apt install ros-dev-tools ros-jazzy-ros-gz ros-jazzy-turtlebot3-gazebo ros-jazzy-rviz2
colcon build --symlink-install --packages-select baby_bassinet_sim
source install/local_setup.bash
ros2 launch baby_bassinet_sim project.launch.py
```

The default scene leaves the baby's face visible. Stop the launch with
**Ctrl+C** before running the covered scene:

```bash
ros2 launch baby_bassinet_sim project.launch.py world:=bassinet_obstructed.sdf
```

Add `rviz:=true` to open RViz alongside Gazebo. To check the blanket placement,
right-click `baby` in the Entity Tree and choose **Move To**. Then open **View
Angle** from the three-dot plugin menu, choose **View from the top** and set
the camera X position to `2.05`.
See [asset sources and licenses](ASSETS.md) for credits and additional props.
The [asset guide](src/baby_bassinet_sim/assets/README.md) describes the layout.
`src/baby_bassinet_sim/worlds/`.
