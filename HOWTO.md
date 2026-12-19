# Running the Baby Bassinet Project

## 1. Requirements

Use Ubuntu 24.04 with ROS 2 Jazzy installed. Gazebo and the control panel need a graphical session. On WSL2, use Ubuntu 24.04 with WSLg or another working graphical session.

## 2. Get the project

OpenMANIPULATOR-X is included in the project source.

If you are using the submission ZIP, extract it and open a terminal in the folder containing `Project Code/`. Copy the source to a workspace path without spaces:

```bash
mkdir -p ~/baby_bassinet_ws
cp -a 'Project Code/CSCI4551-Robotics-Project-Baby-Bassinet-Project-main/.' ~/baby_bassinet_ws/
cd ~/baby_bassinet_ws
```

If you are getting the code from GitHub, use a regular clone:

```bash
git clone https://github.com/JustBryan64/CSCI4551-Robotics-Project-Baby-Bassinet-Project.git
cd CSCI4551-Robotics-Project-Baby-Bassinet-Project
```

## 3. Install dependencies

```bash
sudo apt update
sudo apt install ros-dev-tools ros-jazzy-ros-gz ros-jazzy-turtlebot3-gazebo \
  ros-jazzy-rviz2 ros-jazzy-rqt-graph ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-controllers ros-jazzy-gripper-controllers \
  ros-jazzy-position-controllers ros-jazzy-xacro ros-jazzy-ros2controlcli \
  python3-tk python3-numpy
```

The launcher uses the ROS control CLI to check the arm controllers, Tk opens the control panel, and NumPy is used by the face detector.

## 4. Build and run

From the workspace, run:

```bash
source /opt/ros/jazzy/setup.bash
./scripts/bassinet build
./scripts/bassinet check
./scripts/bassinet run face-visible
```

The blanket starts away from the face. Wait for the control panel to open. To try the covered-face scene, stop the current run with **Ctrl+C**, wait for the terminal prompt, and run:

```bash
./scripts/bassinet run face-covered
```
