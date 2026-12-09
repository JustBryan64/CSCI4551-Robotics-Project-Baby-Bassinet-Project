# Testing the nursery simulation

Install the dependencies as described in the [main README](../README.md#quick-start).
Run these commands from the repository root.

## Reproduce both test scenes

```bash
./scripts/bassinet build
./scripts/bassinet check
```

The [scene table](../README.md#choose-a-gazebo-test-scene) gives the command
for each test. The launcher uses the same world, assets, and robot setup from
the checkout. Only the blanket position differs between the two worlds.

## Check the scene and robot

Run each world separately. In both, confirm that the TurtleBot spawns, the teddy
bear and second block settle on the mattress, and the first block stays on the
floor near the crib. In the Entity Tree, right-click **baby** and choose
**Move To**. Use the **View Angle** plugin for an overhead view and compare the
blanket position in the two scenes.

## Check the TurtleBot and sensors

While Gazebo runs, open a second terminal from the checkout and load ROS:

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
ros2 topic echo /odom --once
ros2 topic echo /scan --once --field range_min
ros2 topic echo /imu --once --field angular_velocity
ros2 topic echo /camera/image_raw --once --field width
ros2 topic echo /crib_camera/image_raw --once --field width
```

The fixed overhead camera publishes on `/crib_camera/image_raw` and should
report a width of 640. Add `rviz:=true` to a scene and check that the baby's
face is centered in the **Crib Camera** panel.

The simulator receives drive commands on `/cmd_vel` as
`geometry_msgs/msg/TwistStamped`. Camera resolution can differ between the
stock TurtleBot model and a local VM profile.

## Run the radar demo

From the repository root, run:

```bash
./scripts/bassinet radar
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

## Run the shared sprint launch

```bash
./scripts/bassinet face-visible --engineering demo:=true
./scripts/bassinet face-covered --engineering demo:=true
```

Run one scene at a time. Both start Gazebo, the radar and estimator, the
existing alert stub, the overhead face detector, and the decision node.
In a second sourced terminal, check both camera topics above and use
`rqt_graph` to inspect live connections. The face detector uses
`/crib_camera/image_raw`, the fixed overhead feed.

Run `colcon test --packages-select breathing_monitor` and
`colcon test-result --verbose` in a sourced workspace for the automated
decision and radar-expiry checks. To test the decision node with terminal
publishers, run `ros2 run breathing_monitor bassinet_decision` on its own.

| Topic | Type | Values |
| --- | --- | --- |
| `/bassinet/face_covered` | `std_msgs/msg/String` | `visible`, `covered`, `unknown` |
| `/breathing/status` | `std_msgs/msg/String` | `breathing`, `possible apnea`, `apnea` |
| `/bassinet/alert` | `std_msgs/msg/String` | `covered face` or `apnea`, once per episode |
| `/bassinet/pickup_allowed` | `std_msgs/msg/Bool` | True only with fresh `visible` and `breathing` |

Face status expires after 2.0 seconds and breathing status after 2.5 seconds.
The estimator clears its sample window after a radar gap of 0.5 seconds and
resumes publishing once its window refills. Permission is sent at 5 Hz and
on changes. For each pickup request, use a reliable, volatile subscription
and require the last permission to be true and less than 0.75 seconds old
by local monotonic receive time. Missing or expired permission blocks pickup.

## Check performance

Run one Gazebo scene at a time. The **RTF** readout is the ratio of simulation
time to wall time. A value of 100% means the simulation advances in real time.
Viewport frame rate measures how smoothly dragging and zooming respond.

Use the [engineering profile](../README.md#run-on-a-vm-or-lower-power-machine)
if rendering is slow. The profile leaves the packaged models and worlds intact
on disk. It temporarily changes the RGB camera and rendering settings for that
session. Use the standard launch when testing full camera resolution.

On the project UTM VM, the tested accelerated adapter failed to render the
full Ogre 2 scene. The working adapter uses software rendering.
