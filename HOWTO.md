# Running the Baby Bassinet Project

## 1. Requirements

Use Ubuntu 24.04 or WSL2 with Ubuntu 24.04 and ROS 2 Jazzy installed.

## 2. Clone the Repository

Clone the project with its submodules:

```
git clone --recurse-submodules https://github.com/JustBryan64/CSCI4551-Robotics-Project-Baby-Bassinet-Project.git
cd CSCI4551-Robotics-Project-Baby-Bassinet-Project
```

## 3. Install Dependencies

```
sudo apt install ros-dev-tools ros-jazzy-ros-gz ros-jazzy-turtlebot3-gazebo ros-jazzy-rviz2 ros-jazzy-rqt-graph \
  ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers ros-jazzy-gripper-controllers \
  ros-jazzy-position-controllers ros-jazzy-xacro
```

## 4. Build the Project

```
./scripts/bassinet build
```

## 5. Run the Project

There are two ways to run the project:

**Default launch:**

```
./scripts/bassinet
```

**Specific scene launch:**

```
./scripts/bassinet run face-visible
```


## 6. Test Scenes

The project includes two Gazebo scenes:

| Scene | Description | Command |
|---|---|---|
| Face Visible | Blanket is at the foot of the mattress. | `./scripts/bassinet run face-visible arm:=true` |
| Face Covered | Blanket is positioned over the baby's face. | `./scripts/bassinet run face-covered arm:=true` |

Stop the current simulation with **Ctrl+C** and wait for the terminal prompt before starting another scene.