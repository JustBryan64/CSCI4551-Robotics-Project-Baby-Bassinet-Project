# CSCI4551-Robotics-Project-Baby-Bassinet-Project

The SDF world includes a nursery scene with a crib, baby model, blanket, toys and obstacles. The launch file adds a TurtleBot3 Waffle and its ROS bridge.

See the [asset guide](assets/README.md) for model dimensions, physics behavior, scene placement and Sketchfab model credits. Local assets are installed with the package and loaded automatically by the launch file.

With the package in your Ubuntu ROS workspace's `src/` directory, run these commands from the workspace root.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select baby_bassinet_sim
source install/local_setup.bash
ros2 launch baby_bassinet_sim project.launch.py rviz:=true
```

For the face-obstruction demo, stop the default run and relaunch with
`world:=bassinet_obstructed.sdf`. Both setups use the same nursery layout.
