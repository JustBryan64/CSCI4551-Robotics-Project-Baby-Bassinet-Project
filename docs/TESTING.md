# Testing the nursery simulation

Build and source the workspace as described in the [main README](../README.md).
Run these commands from the repository root.

## Run the same scenes on another machine

Both world files, the furnished bedroom, the toys in the crib, and all model
meshes and textures are included in the repository. Teammates who pull the same
commit and rebuild can run either scene. From a checkout on `main` with the
[README dependencies](../README.md#run-the-project) installed:

```bash
git pull --ff-only origin main
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select baby_bassinet_sim breathing_monitor
source install/local_setup.bash
ros2 launch baby_bassinet_sim project.launch.py
```

The command above starts **Face Visible**. Stop it with **Ctrl+C** before
starting **Face Covered**:

```bash
ros2 launch baby_bassinet_sim project.launch.py world:=bassinet_obstructed.sdf
```

Both launches use the same bedroom, crib, toys, and robot setup. The world files
differ in the blanket placement. The UTM desktop shortcuts, reduced robot camera
resolution, shadow settings, and viewport settings are local to Ismail's VM.
Teammates use the regular ROS launch commands and their own display settings.

## Check the worlds and assets

```bash
python3 src/baby_bassinet_sim/scripts/check_assets.py
export SDF_PATH="$PWD/src/baby_bassinet_sim/assets:${SDF_PATH:-}"
gz sdf -k src/baby_bassinet_sim/worlds/bassinet.sdf
gz sdf -k src/baby_bassinet_sim/worlds/bassinet_obstructed.sdf
```

Run each world separately. In both, confirm that the TurtleBot spawns, the teddy
bear and second block settle on the mattress, and the first block stays on the
floor near the crib. In the Entity Tree, right-click **baby** and choose
**Move To**. Use the **View Angle** plugin for an overhead view and compare the
blanket position in the two scenes.

## Check the TurtleBot and sensors

While Gazebo is running, source ROS Jazzy and the workspace in a second terminal.
If you launched with this VM's desktop shortcut, set
`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` in that terminal as well.

```bash
ros2 topic echo /odom --once
ros2 topic echo /scan --once --field range_min
ros2 topic echo /imu --once --field angular_velocity
ros2 topic echo /camera/image_raw --once --field width
```

The simulator receives drive commands on `/cmd_vel` as
`geometry_msgs/msg/TwistStamped`. Camera resolution can differ between the
stock TurtleBot model and a local VM profile.

## Run the radar demo

With the workspace sourced, run:

```bash
ros2 launch src/launches/breathing_launch.py
```

Open a second sourced terminal to observe the estimator and switch the radar mode:

```bash
ros2 topic echo /breathing/status
```

```bash
ros2 topic pub --once /radar_sim/mode std_msgs/msg/String "{data: apnea}"
ros2 topic pub --once /radar_sim/mode std_msgs/msg/String "{data: normal}"
```

The radar simulator publishes synthetic chest displacement on
`/radar/chest_displacement`. The estimator needs a 30-sample window before
publishing a status and an apnea probability on `/breathing/apnea_probability`.
The alert node logs the resulting status. This software demo has no link to the
Gazebo blanket position; moving the blanket does not change the radar mode.

## Use the Ubuntu VM engineering profile

On Ismail's UTM VM, **Bassinet - Face Visible** and **Bassinet - Face Covered**
start the full simulation with local performance settings. They disable shadows
and viewer anti-aliasing and use the robot's RGB camera at 640 × 360 and 10 Hz.
Physics, the robot, LiDAR, and IMU still run. These shortcut and overlay settings
are specific to the VM. A plain ROS launch uses the repository worlds and the
installed TurtleBot package defaults.

Keep one Gazebo session open when testing. The **RTF** readout compares simulation
time to wall-clock time. A value of 100% means that the simulation clock advances
in real time. Viewport frame rate is a separate measure of how smoothly dragging
and zooming respond. The VM uses software rendering because the tested UTM
accelerated adapter failed to run the full Ogre 2 scene.
