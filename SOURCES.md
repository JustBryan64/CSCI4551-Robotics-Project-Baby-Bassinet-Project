# Sources, works cited and credits

CSCI 4551 Baby Bassinet project (Azzam Alharthi, Bryan Romero Rivera, David Mai, Ismail Yusuf).

This page lists where the code, algorithms, 3D assets, robot models and tools in this repository came from. 

## 1. AI assistance

An AI assistant (ChatGPT by OpenAI, GPT-6) was used during this project for the following purposes:

- **Comments and docstrings.** Assisted with writing and improving explanatory comments and docstrings in the source code.
- **Documentation and reporting.** Assisted with formatting, proofreading, and improving the grammar, spelling, organization, and clarity of project documents, including README.md, SOURCES.md, ASSETS.md, HOWTO.md, and the Project report.
- **Debugging** Helped investigate errors and suggest potential fixes during development.

## 2. Algorithms and the code that implements them

| File | What it does | Algorithm followed | Reference |
| --- | --- | --- | --- |
| `breathing_monitor/radar_sim_node.py` | Simulates chest movement and radar noise. | Sinusoidal breathing model with Gaussian noise. | [1], [11] |
| `breathing_monitor/breathing_estimator_node.py` | Estimates the probability of apnea from radar samples. | Two-state discrete Bayes filter. | [1] Ch. 2 |
| `breathing_monitor/face_detection_node.py` | Detects whether the baby's face is visible or covered. | Rule-based RGB skin-colour segmentation. | [1], [11] |
| `breathing_monitor/bassinet_decision_node.py` | Manages alerts and determines whether arm pickup is allowed. | Event latching and sensor freshness checks. | [2], [13] |
| `scripts/arm_kinematics.py` | Calculates arm positions and Cartesian paths. | Two-link inverse kinematics with joint limits and coordinate transforms. | [1], [8] |
| `scripts/arm_movement.py` | Allows keyboard control of the arm. | Incremental Cartesian jogging using inverse kinematics. | [1], [2], [8], [10] |
| `scripts/bassinet_controller.py` | Provides the Tkinter control panel. | Event-driven GUI with ROS 2 action clients. | [2], [9], [10] |
| `scripts/bassinet_rocker.py` | Rocks the crib while maintaining the arm's grip. | Sinusoidal motion, complementary filtering, and rigid-body rotation. | [1], [2], [3] |
| `scripts/blanket_remover.py` | Removes the blanket from the baby. | Cartesian waypoint planning and collision checks. | [1], [3] |
| `scripts/face_clearer.py` | Detects and removes objects from the baby's face. | Geometric object detection and planned arm sweeps. | [1], [8] |
| `src/baby_bassinet_sim/launch/arm.launch.py` | Spawns and configures the scaled arm. | Uniform model scaling with adjusted mass and inertia. | [3], [4], [5] |
| `src/baby_bassinet_sim/launch/project.launch.py` | Launches the simulation and project nodes. | ROS 2 launch composition. | [2], [3], [4], [6], [7] |
| `src/baby_bassinet_sim/scripts/check_assets.py` | Validates simulation model files. | Static SDF and OBJ validation. | [3], [5] |
| `scripts/prepare_engineering.py`, `scripts/bassinet`, `scripts/install-desktop-shortcuts` | Configure and launch the project environment. | Shell scripting and package configuration. | [2] |
| `docs/report/generate_results.py` | Generates report graphs and results. | Monte Carlo simulation and Matplotlib plotting. | [11], [12] |

The inverse kinematics implementation in `arm_kinematics.py` is independent but follows similar two-link geometry to the OpenMANIPULATOR-X examples from MOGI-ROS ([8], Apache 2.0).

## 3. Works Cited

1. J. Sattar, *CSci 4551: Introduction to Robotics*, Fall 2026. Department of Computer Science & Engineering, University of Minnesota, Twin Cities. Course lectures, lecture slides, supplementary handouts, and instructional materials distributed through Canvas. Topics referenced include robot sensing, motion planning, coordinate transformations, rigid motions, forward and inverse kinematics, localization, filtering, and state estimation.
2. Open Robotics, *ROS 2 Jazzy Documentation*. https://docs.ros.org/en/jazzy/ (Python nodes, publishers, subscribers, topics, QoS, launch files, actions, and `colcon`.)
3. Open Robotics, *Gazebo Harmonic Documentation*. https://gazebosim.org/docs/harmonic/ Additional references: [Resource Lookup Guide](https://gazebosim.org/api/sim/8/resources.html) and [SDF World Guide](https://gazebosim.org/docs/harmonic/sdf_worlds/). (Simulation configuration, model spawning, and world descriptions.)
4. `ros_gz` and `gz_ros2_control` projects. Gazebo and ROS 2 integration, communication bridge, and controller implementations. https://github.com/gazebosim/ros_gz and https://github.com/ros-controls/gz_ros2_control
5. Open Source Robotics Foundation, *SDFormat Specification and Implementation*. http://sdformat.org/spec and https://github.com/gazebosim/sdformat (SDF model descriptions, validation, and simulation formats.)
6. Open Robotics and ROBOTIS, *TurtleBot3 e-Manual and Source Code*. https://emanual.robotis.com/docs/en/platform/turtlebot3/overview/ and https://github.com/ROBOTIS-GIT/turtlebot3/tree/jazzy (Robot configuration, packages, and simulation.)
7. ROBOTIS, *TurtleBot3 Simulation Packages*. https://github.com/ROBOTIS-GIT/turtlebot3_simulations/tree/jazzy (Gazebo simulation models and environments.)
8. MOGI-ROS, *Week-11-12-Robot-arms* course repository. OpenMANIPULATOR-X inverse kinematics and robot arm control examples. Apache License 2.0. https://github.com/MOGI-ROS
9. Python Software Foundation, *Tkinter Documentation and Source Code*. https://docs.python.org/3/library/tkinter.html and https://github.com/python/cpython/tree/main/Lib/tkinter (Python GUI development.)
10. Open Robotics, *Writing an Action Client (Python)*, ROS 2 Jazzy Tutorials. https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Writing-an-Action-Server-Client/Py.html (Python action client implementation.)
11. NumPy Developers, *NumPy Documentation and Source Code*. https://numpy.org and https://github.com/numpy/numpy (Numerical computing and array operations.)
12. J. D. Hunter, "Matplotlib: A 2D Graphics Environment," *Computing in Science & Engineering*, vol. 9, no. 3, 2007. https://github.com/matplotlib/matplotlib (Plotting and graph generation.)
13. Open Robotics, *About Quality of Service Settings*, ROS 2 Jazzy Documentation. https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Quality-of-Service-Settings.html (QoS configuration and communication examples.)

## 4. Software and libraries

| Software | Used for | License |
| --- | --- | --- |
| ROS 2 Jazzy (`rclpy`, `launch`, `ros2_control`, `xacro`, `rqt_graph`, `rviz2`) | Nodes, topics, actions, launch, visualisation | Apache 2.0 and BSD (per package) |
| Gazebo Harmonic and `ros_gz` | Physics simulation, camera and IMU bridge | Apache 2.0 |
| `gz_ros2_control`, `ros2_controllers`, `gripper_controllers`, `position_controllers` | Arm and gripper controllers in simulation | Apache 2.0 |
| TurtleBot3 packages (`turtlebot3_gazebo`, Waffle model) | Mobile robot with LiDAR, IMU and RGB camera | Apache 2.0 |
| NumPy | Image arrays in the face detector and the offline results script | BSD 3-Clause |
| Matplotlib | Report graphs | Matplotlib license (BSD-style) |
| pytest | Unit tests for the decision node and estimator | MIT |
| Python `tkinter` | Control panel | Python Software Foundation License |
| Excalidraw | ROS 2 architecture diagram (`docs/diagrams/`) | MIT |

## 5. Robot models

| Item | Source and creator | License | Changes made here |
| --- | --- | --- | --- |
| OpenMANIPULATOR-X (4-joint arm with 2-finger gripper) | ROBOTIS, [ROBOTIS-GIT/open_manipulator](https://github.com/ROBOTIS-GIT/open_manipulator), `jazzy` branch. Included as the Git submodule `src/open_manipulator`. | Apache 2.0 | The submodule is not modified. At launch time `arm.launch.py` scales the arm, lowers its joint effort limits, and "mounts" it on the crib rail. |
| TurtleBot3 Waffle | ROBOTIS, installed with `ros-jazzy-turtlebot3-gazebo`. | Apache 2.0 | Not modified. Spawned by `project.launch.py`. |

## 6. 3D assets and images

The nursery models were converted to OBJ, then oriented and scaled for Gazebo. Each model folder under `src/baby_bassinet_sim/assets/` has its own `ATTRIBUTION.md`. The candidate models that were not imported are in [ASSETS.md](ASSETS.md).

| Asset (model folder) | Source and creator | License | What was changed |
| --- | --- | --- | --- |
| Baby (`nursery_baby`) | [Baby](https://sketchfab.com/3d-models/baby-452ee1d9783e49f2a480fca806014b91) by darksoundlab, Sketchfab | [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) | Adapted for Gazebo by Ismail Yusuf: axes, scale and origin changed, exported as a static OBJ. Reduced from 52,082 to 13,000 triangles. Original base color texture kept. |
| Crib (`nursery_crib`) | [Baby crib](https://sketchfab.com/3d-models/baby-crib-d02ba46d170143e58ec7f9e4c7edb09c) by amanduca, Sketchfab | CC BY 4.0 | Adapted for Gazebo by Ismail Yusuf. Reduced from 28,840 to 7,999 triangles for rendering. Collision uses the original mesh. Original texture kept. |
| Blanket (`nursery_blanket`) | [Blankets](https://poly.pizza/m/5CEwkJvkU9V) by Poly by Google, Poly Pizza | [CC BY 3.0](https://creativecommons.org/licenses/by/3.0/) | Converted to OBJ and scaled. Reduced from 19,274 to 1,800 triangles. Thin box collision. |
| Ball (`toy_ball`) | [Beach ball](https://poly.pizza/m/4IwPTeOmq6c) by the_ normalgamer, Poly Pizza | CC BY 3.0 | Converted to OBJ and scaled. Sphere collision. |
| Toy block (`toy_block`) | [Toy Block](https://poly.pizza/m/RtwMoLvuTl) by GreatGavino, Poly Pizza | CC BY 3.0 | Converted to OBJ and scaled. Box collision. |
| Teddy bear (`toy_teddy`) | [Bear](https://poly.pizza/m/3Eb9oLfZYIc) by jiang liu, Poly Pizza | CC BY 3.0 | Converted to OBJ and scaled. Compound collision. |
| Toy bin (`nursery_basket`) | [Box Open](https://poly.pizza/m/8pS7JRvUjp) by Kenney, Poly Pizza | [CC0 1.0](https://creativecommons.org/publicdomain/zero/1.0/) | Converted to OBJ and scaled. |
| Chair (`nursery_chair`) | [Lounge Chair](https://poly.pizza/m/PImRvMqW1O) by Kenney, Poly Pizza | CC0 1.0 | Converted to OBJ and scaled. |
| Room walls (`nursery_room`) | [Wall](https://poly.pizza/m/N8d0nkQGOn) by Kenney, Poly Pizza | CC0 1.0 | Converted to OBJ, tiled into wall panels. |
| Cardboard obstacle (`obstacle_box`) | [Cardboard Box Closed](https://poly.pizza/m/zv8NvYfT9B) by Kenney, Poly Pizza | CC0 1.0 | Converted to OBJ and scaled. Box collision. |

Images in `docs/`:

| Image | Where it came from |
| --- | --- |
| `docs/diagrams/bassinet_rqt.excalidraw` and `.svg` | Drawn by the team in Excalidraw. |
| `src/breathing_monitor/test_frames/*.npy` | Frames captured from the simulated overhead crib camera.