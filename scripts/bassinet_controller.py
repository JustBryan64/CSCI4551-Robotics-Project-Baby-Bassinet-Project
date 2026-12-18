#!/usr/bin/env python3
"""
Baby Bassinet control panel.

Arm motion now uses inverse kinematics and forward kinematics.
See arm_kinematics.py.
"""

import argparse
import math
import subprocess
import threading
import time
import tkinter as tk
import os
import shlex
import shutil
import sys
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.action import ActionClient
from std_msgs.msg import String
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory, GripperCommand
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from arm_kinematics import OMX, HOME, base_to_world, world_to_base, cartesian_path
from blanket_remover import BLANKET_REST

# Arm Variables
parser = argparse.ArgumentParser()
parser.add_argument("--arm-scale", type=float, default=4.0)
parser.add_argument("--arm-x", type=float, default=1.32)
parser.add_argument("--arm-y", type=float, default=-0.0)
parser.add_argument("--arm-z", type=float, default=1.16)
parser.add_argument("--arm-yaw", type=float, default=0.0)

ARGS, _ = parser.parse_known_args()
ARM_BASE = (ARGS.arm_x, ARGS.arm_y, ARGS.arm_z)
ARM_YAW = ARGS.arm_yaw
arm = OMX(ARGS.arm_scale)
ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4"]

# ROS 2 Initialization
rclpy.init()
node = rclpy.create_node("bassinet_button_controls")

alert_publisher = node.create_publisher(
    String,
    "/bassinet/manual_alert",
    10
)

radar_mode_publisher = node.create_publisher(
    String,
    "/radar_sim/mode",
    10
)

rock_command_publisher = node.create_publisher(
    String,
    "/bassinet/rock_cmd",
    10
)

arm_client = ActionClient(
    node,
    FollowJointTrajectory,
    "/arm/arm_controller/follow_joint_trajectory"
)

gripper_client = ActionClient(
    node,
    GripperCommand,
    "/arm/gripper_controller/gripper_cmd"
)

# Latest joint angles, used for FK
joint_lock = threading.Lock()
joint_positions = {}

def on_joint_states(msg):
    with joint_lock:
        for name, position in zip(msg.name, msg.position):
            joint_positions[name] = position

rock_state = "idle"

def on_rock_state(msg):
    global rock_state
    rock_state = msg.data
    print(f"Rocking state: {rock_state}")

    if "root" in globals() and "rock_button" in globals():
        root.after(0, update_rock_button)

node.create_subscription(
    JointState,
    "/arm/joint_states",
    on_joint_states,
    10
)

node.create_subscription(
    String,
    "/bassinet/rock_state",
    on_rock_state,
    10
)

threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

# Face clearer
breathing_status = "unknown"
face_clearer_running = False
arm_busy = False
face_clearer_lock = threading.Lock()
visualization_process = None

def start_face_clearer():
    global face_clearer_running

    if arm_busy:
        print("Arm is busy. Face clearer won't start yet.")
        return

    with face_clearer_lock:
        if face_clearer_running:
            print("Face clearer is already running.")
            return

        face_clearer_running = True

    def run_clearer():
        global face_clearer_running

        try:
            script_path = os.path.join(
                os.path.dirname(os.path.abspath(__file__)),
                "face_clearer.py"
            )

            print("Checking baby's face...")
            status_async("Checking baby's face...", "red")

            result = subprocess.run(
                [sys.executable, script_path, "--once"],
                check=False,
                capture_output=True,
                text=True,
            )

            if result.stdout:
                print(result.stdout, end="")
            if result.stderr:
                print(result.stderr, end="", file=sys.stderr)

            if "Nothing is resting on the baby's face." in result.stdout:
                publish_attention_alert()
                return

            if result.returncode == 0:
                print("Face clearer check completed.")
                status_async("Face clearer check completed.", "green")
            else:
                print("Face clearer encountered an error.")
                status_async("Face clearer encountered an error.", "red")

        except Exception as error:
            print("Face clearer error:", error)
            status_async("Face clearer failed", "red")

        finally:
            with face_clearer_lock:
                face_clearer_running = False

    threading.Thread(
        target=run_clearer,
        daemon=True
    ).start()

def on_breathing_status(msg):
    global breathing_status
    breathing_status = msg.data
    print(f"Breathing status: {breathing_status}")

node.create_subscription(
    String,
    "/breathing/status",
    on_breathing_status,
    10
)

def wait_for(future, timeout=30.0):
    end = time.monotonic() + timeout

    while not future.done():
        if time.monotonic() > end:
            return None

        time.sleep(0.01)

    return future.result()

# Robot arm settings
RAIL_GRASP = (2.01, -0.50, 1.06)
RAIL_PITCH = 0.72
RAIL_HOVER = 0.15
ROCK_AMOUNT = 0.04
ROCK_SECONDS = 0.4
ROCK_CYCLES = 3
GRIP_OPEN = 0.01
GRIP_CLOSED = 0.0

# Kinematic helpers
def current_joints():
    with joint_lock:
        for name in ARM_JOINTS:
            if name not in joint_positions:
                return None

        positions = []

        for name in ARM_JOINTS:
            position = joint_positions[name]
            positions.append(position)

        return tuple(positions)

def current_tip_world():
    joints = current_joints()

    if joints is None:
        return None

    tip_position = arm.fk(*joints)[:3]
    world_position = base_to_world(tip_position, ARM_BASE, ARM_YAW)

    return world_position

def solve_world(point, pitch):
    q = arm.ik(*world_to_base(point, ARM_BASE, ARM_YAW), pitch)

    if q is None:
        rounded_point = []

        for value in point:
            rounded_value = round(value, 3)
            rounded_point.append(rounded_value)

        print(
            f"IK failed: {tuple(rounded_point)} "
            f"pitch {pitch:.2f} is out of reach or past a joint limit"
        )

    return q

def duration_msg(seconds):
    whole = int(seconds)
    nanos = round((seconds - whole) * 1_000_000_000)

    if nanos >= 1_000_000_000:
        whole += 1
        nanos -= 1_000_000_000

    return Duration(sec=whole, nanosec=nanos)

# Arm motion
def send_arm_trajectory(points):
    if not arm_client.wait_for_server(timeout_sec=3.0):
        print("Arm controller unavailable")
        return False

    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = list(ARM_JOINTS)

    for seconds, joints in points:
        point = JointTrajectoryPoint()
        joint_values = []

        for value in joints:
            joint_value = float(value)
            joint_values.append(joint_value)

        point.positions = joint_values
        point.time_from_start = duration_msg(seconds)
        goal.trajectory.points.append(point)

    handle = wait_for(arm_client.send_goal_async(goal), 10.0)

    if handle is None or not handle.accepted:
        print("Arm trajectory rejected!")
        return False

    result = wait_for(handle.get_result_async(), 60.0)

    if result is None:
        print("Arm trajectory timed out.")
        return False

    if result.result.error_code != 0:
        print(f"Arm trajectory failed with error code: {result.result.error_code}")
        return False

    if result.status != 4:
        print(f"Arm trajectory ended with status: {result.status}")
        return False

    print("Arm trajectory completed successfully.")
    return True

def move_arm(joints=HOME, seconds=2.0):
    return send_arm_trajectory([(seconds, joints)])

def move_to(point, pitch=RAIL_PITCH, seconds=1.5):
    q = solve_world(point, pitch)

    if q is None:
        return False

    return send_arm_trajectory([(seconds, q)])

def move_line(start, end, pitch=RAIL_PITCH, seconds=1.0, steps=10):
    p0 = world_to_base(start, ARM_BASE, ARM_YAW)
    p1 = world_to_base(end, ARM_BASE, ARM_YAW)
    path = cartesian_path(arm, p0, p1, pitch, steps)

    if path is None:
        print("IK failed on the straight-line path")
        return False

    points = []

    for i, q in enumerate(path):
        point_time = seconds * (i + 1) / steps
        points.append((point_time, q))

    return send_arm_trajectory(points)

def hover_point():
    return (
        RAIL_GRASP[0],
        RAIL_GRASP[1],
        RAIL_GRASP[2] + RAIL_HOVER
    )

def rock_waypoints():
    offsets = [ROCK_AMOUNT, 0.0, -ROCK_AMOUNT, 0.0]
    solved = {}

    for dy in offsets:
        if dy not in solved:
            point = (
                RAIL_GRASP[0],
                RAIL_GRASP[1] + dy,
                RAIL_GRASP[2]
            )

            solved[dy] = solve_world(point, RAIL_PITCH)

            if solved[dy] is None:
                return None

    points = []
    elapsed = 0.0

    for cycle in range(ROCK_CYCLES):
        for dy in offsets:
            elapsed += ROCK_SECONDS
            points.append((elapsed, solved[dy]))

    return points

def move_gripper(position):
    if not gripper_client.wait_for_server(timeout_sec=2.0):
        print("Gripper controller unavailable")
        return False

    goal = GripperCommand.Goal()
    goal.command.position = position
    goal.command.max_effort = 20.0

    handle = wait_for(gripper_client.send_goal_async(goal), 10.0)

    if handle is None or not handle.accepted:
        print("Gripper command rejected")
        return False

    result = wait_for(handle.get_result_async(), 30.0)

    if result is None:
        print("Gripper command timed out.")
        return False

    if result.status != 4:
        print(f"Gripper command ended with status: {result.status}")
        return False

    print("Gripper command completed successfully.")
    return True

# Gazebo Controls
def set_pose(name, x, y, z, angle=0):
    radians = math.radians(angle)

    request = (
        f'name: "{name}", '
        f'position: {{x: {x}, y: {y}, z: {z}}}, '
        'orientation: {'
        f'x: {math.sin(radians / 2)}, '
        'y: 0.0, '
        'z: 0.0, '
        f'w: {math.cos(radians / 2)}}}'
    )

    result = subprocess.run(
        [
            "gz", "service",
            "-s", "/world/empty/set_pose",
            "--reqtype", "gz.msgs.Pose",
            "--reptype", "gz.msgs.Boolean",
            "--timeout", "3000",
            "--req", request
        ],
        capture_output=True,
        text=True
    )

    return (
        result.returncode == 0
        and "data: true" in result.stdout
    )

def update_status(message, color="black"):
    status_label.config(text=message, fg=color)

def status_async(message, color="black"):
    root.after(
        0,
        lambda: update_status(message, color)
    )

# Rock baby
def update_rock_button():
    if rock_state == "idle":
        rock_button.config(text="Start Rocking", state="normal")
    elif rock_state == "rocking":
        rock_button.config(text="Stop Rocking", state="normal")
    else:
        rock_button.config(text=f"Rocking: {rock_state}", state="disabled")

def rock_baby():
    if face_clearer_running or arm_busy:
        print("Cannot rock: wait for the arm routine to finish.")
        update_status("Wait for the arm routine to finish before rocking.", "blue")
        return

    if rock_state == "idle":
        print("Sending command to start bassinet rocking.")
        rock_command_publisher.publish(String(data="start"))
        rock_button.config(text="Starting...", state="disabled")
        update_status("Starting smooth rocking...", "blue")

    elif rock_state == "rocking":
        print("Sending command to stop bassinet rocking.")
        rock_command_publisher.publish(String(data="stop"))
        rock_button.config(text="Settling...", state="disabled")
        update_status("Settling the bassinet...", "blue")

    else:
        print("Cannot restart rocking until the bassinet settles.")
        update_status("Wait for rocking to settle before restarting.", "blue")

# Alert
def publish_attention_alert():
    message = String()
    message.data = "Baby needs attention!"

    alert_publisher.publish(message)
    status_async("ALERT: Baby needs attention!", "red")
    print("ROS 2 alert published!")

def alert_monitor():
    publish_attention_alert()

def clear_alert():
    print("Alert cleared.")
    update_status("System Ready", "green")

def open_manual_arm():
    if face_clearer_running or arm_busy or rock_state != "idle":
        print("Cannot open manual arm control while another routine is active.")
        update_status("Wait for the arm routine and rocking to finish.", "blue")
        return

    if not shutil.which("wt.exe"):
        print("Windows Terminal (wt.exe) was not found.")
        update_status("Windows Terminal (wt.exe) was not found.", "red")
        return

    workspace = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    arm_script = os.path.join(workspace, "scripts", "arm_movement.py")
    wsl_distro = os.environ.get("WSL_DISTRO_NAME", "Ubuntu-24.04")

    shell_command = (
        "cd {workspace} && "
        "source /opt/ros/jazzy/setup.bash && "
        "source install/local_setup.bash && "
        "exec python3 {script} --arm-scale 4.0 --arm-x 1.32 "
        "--arm-y 0.0 --arm-z 1.16 --arm-yaw 0.0"
    ).format(
        workspace=shlex.quote(workspace),
        script=shlex.quote(arm_script)
    )

    try:
        subprocess.Popen([
            "wt.exe", "-w", "0", "new-tab",
            "--title", "Manual Arm Control",
            "wsl.exe", "--distribution", wsl_distro,
            "--cd", workspace,
            "--exec", "bash", "-lc", shell_command,
        ])

        print("Manual arm control opened in Windows Terminal.")
        update_status("Manual arm control opened in Windows Terminal.", "green")

    except OSError as error:
        print("Could not open manual arm control:", error)
        update_status("Could not open the manual arm terminal.", "red")

# Drop objects
objects = [
    ("yellow_block_2", 1.83, -0.25, 1.30),
    ("yellow_block", 1.65, 0.15, 1.30),
    ("red_ball", 2.15, -0.20, 1.30),
    ("teddy_bear", 2.30, 0.15, 1.30)
]

object_index = 0

def drop_sequence(index):
    global object_index

    name, x, y, z = objects[index]

    print(f"Dropping {name}...")

    success = set_pose(name, x, y, z)

    if success:
        object_index = index + 1

        def on_success():
            update_status(f"Dropped: {name}", "green")
            count_label.config(
                text=f"Objects: {object_index}/{len(objects)}"
            )

        root.after(0, on_success)
        print(f"{name} repositioned!")

    else:
        print(f"Failed to move {name}!")
        status_async(f"Failed: {name}", "red")

    root.after(
        0,
        lambda: drop_button.config(state="normal")
    )

def drop_object():
    if object_index >= len(objects):
        print("All objects have already been dropped.")
        update_status(
            "All objects dropped! Restart scene to reset.",
            "blue"
        )
        return

    drop_button.config(state="disabled")
    update_status("Dropping object...", "blue")

    threading.Thread(
        target=drop_sequence,
        args=(object_index,),
        daemon=True
    ).start()

# Objects intentionally dropped above the baby's face
FACE_DROP_OBJECTS = [
    ("yellow_block_2", 2.245, 0.000, 0.95),
    ("yellow_block", 2.220, 0.025, 0.95),
    ("red_ball", 2.270, 0.000, 0.95),
    ("teddy_bear", 2.245, -0.025, 0.95)
]

face_object_index = 0

# Drop objects above the baby's face
def face_drop_sequence(index):
    global face_object_index

    name, x, y, z = FACE_DROP_OBJECTS[index]

    print(f"Dropping {name} above the baby's face...")

    success = set_pose(name, x, y, z)

    if success:
        time.sleep(2.0)

        face_object_index = index + 1

        def on_success():
            update_status(f"Dropped {name} above baby's face", "green")
            face_count_label.config(
                text=f"Face drops: {face_object_index}/{len(FACE_DROP_OBJECTS)}"
            )

            if face_object_index >= len(FACE_DROP_OBJECTS):
                face_drop_button.config(state="disabled")
                update_status(
                    "All face-drop objects deployed. Restart scene to reset.",
                    "blue"
                )

        root.after(0, on_success)
        print(f"{name} dropped successfully!")

    else:
        print(f"Failed to drop {name}!")
        status_async(f"Failed to drop {name}", "red")

    root.after(
        0,
        lambda: face_drop_button.config(
            state="normal" if face_object_index < len(FACE_DROP_OBJECTS) else "disabled"
        )
    )

def drop_object_on_face():
    if arm_busy or face_clearer_running:
        print("Cannot drop an object: arm is busy.")
        update_status("Arm is busy; wait for the current routine to finish.", "blue")
        return

    if face_object_index >= len(FACE_DROP_OBJECTS):
        print("All face-drop objects have already been deployed.")
        update_status("All face-drop objects have been deployed.", "blue")
        return

    face_drop_button.config(state="disabled")
    update_status("Dropping object above baby's face...", "blue")

    threading.Thread(
        target=face_drop_sequence,
        args=(face_object_index,),
        daemon=True
    ).start()

def place_blanket_on_face():
    if arm_busy or face_clearer_running:
        print("Cannot move blanket: arm is busy.")
        update_status("Wait for the arm routine to finish before moving the blanket.", "blue")
        return

    if rock_state != "idle":
        print("Cannot move blanket: bassinet is still rocking.")
        update_status("Wait for rocking to settle before moving the blanket.", "blue")
        return

    blanket_button.config(state="disabled")
    update_status("Placing blanket over the baby's face...", "blue")

    def move_blanket():
        print("Moving blanket over the baby's face...")

        success = set_pose("blanket", *BLANKET_REST)

        if success:
            print("Blanket successfully placed over the baby's face.")
            status_async("Blanket placed over the baby's face.", "green")
        else:
            print("Failed to place blanket over the baby's face.")
            status_async("Could not move the blanket.", "red")

        root.after(
            0,
            lambda: blanket_button.config(state="normal")
        )

    threading.Thread(
        target=move_blanket,
        daemon=True
    ).start()

# Breathing controls
breathing_stopped = False

def toggle_breathing():
    global breathing_stopped

    breathing_stopped = not breathing_stopped

    message = String()
    message.data = "apnea" if breathing_stopped else "normal"
    radar_mode_publisher.publish(message)

    if breathing_stopped:
        print("Breathing simulation stopped. Sending apnea mode.")
        breathing_button.config(text="Resume Breathing")
        update_status("Breathing stopped", "red")
        start_face_clearer()

    else:
        print("Breathing simulation resumed. Sending normal mode.")
        breathing_button.config(text="Stop Breathing")
        update_status("Breathing resumed", "green")

def open_visualization():
    global visualization_process

    if visualization_process is not None and visualization_process.poll() is None:
        print("Visualization is already open.")
        status_async("Visualization is already open.", "blue")
        return

    try:
        rviz_config = os.path.join(
            get_package_share_directory("baby_bassinet_sim"),
            "rviz",
            "project.rviz",
        )

        visualization_process = subprocess.Popen(
            ["rviz2", "-d", rviz_config]
        )

        print("RViz opened with the crib camera and sensor displays.")
        status_async("RViz opened with the crib camera and sensor displays.", "green")

    except Exception as error:
        print("Could not open RViz:", error)
        status_async("Could not open RViz visualization.", "red")

# App
root = tk.Tk()
root.title("Baby Bassinet Controls")
root.geometry("460x760")

title = tk.Label(
    root,
    text="Baby Bassinet",
    font=("Arial", 20, "bold")
)
title.pack(pady=20)

rock_button = tk.Button(
    root,
    text="Start Rocking",
    font=("Arial", 14),
    width=24,
    command=rock_baby
)
rock_button.pack(pady=8)

manual_arm_button = tk.Button(
    root,
    text="Manual Arm Control",
    font=("Arial", 14),
    width=24,
    command=open_manual_arm
)
manual_arm_button.pack(pady=8)

alert_button = tk.Button(
    root,
    text="Alert Monitor",
    font=("Arial", 14),
    width=24,
    command=alert_monitor
)
alert_button.pack(pady=8)

drop_button = tk.Button(
    root,
    text="Drop Next Object",
    font=("Arial", 14),
    width=24,
    command=drop_object
)
drop_button.pack(pady=8)

face_drop_button = tk.Button(
    root,
    text="Drop Object on Baby's Face",
    font=("Arial", 14),
    width=24,
    command=drop_object_on_face
)
face_drop_button.pack(pady=8)

blanket_button = tk.Button(
    root,
    text="Place Blanket over Baby",
    font=("Arial", 14),
    width=24,
    command=place_blanket_on_face
)
blanket_button.pack(pady=8)

visualization_button = tk.Button(
    root,
    text="Open Visualization (RViz)",
    font=("Arial", 14),
    width=24,
    command=open_visualization
)
visualization_button.pack(pady=8)

face_count_label = tk.Label(
    root,
    text="Face drops: 0/4",
    font=("Arial", 12)
)
face_count_label.pack(pady=4)

breathing_button = tk.Button(
    root,
    text="Stop Breathing",
    font=("Arial", 14),
    width=24,
    command=toggle_breathing
)
breathing_button.pack(pady=8)

clear_button = tk.Button(
    root,
    text="Clear Alert",
    font=("Arial", 12),
    width=24,
    command=clear_alert
)
clear_button.pack(pady=8)

count_label = tk.Label(
    root,
    text="Objects: 0/4",
    font=("Arial", 12)
)
count_label.pack(pady=8)

tip_label = tk.Label(
    root,
    text="Tool tip (FK): waiting for joint states",
    font=("Arial", 11)
)
tip_label.pack(pady=4)

status_label = tk.Label(
    root,
    text="System Ready",
    font=("Arial", 12, "bold"),
    fg="green",
    wraplength=400
)
status_label.pack(pady=12)

def refresh_tip():
    tip = current_tip_world()

    if tip is None:
        tip_label.config(text="Tool tip (FK): waiting for joint states")
    else:
        tip_label.config(
            text=f"Tool tip (FK): x {tip[0]:.2f}  y {tip[1]:.2f}  z {tip[2]:.2f}"
        )

    root.after(250, refresh_tip)

def on_close():
    if visualization_process is not None and visualization_process.poll() is None:
        visualization_process.terminate()

    node.destroy_node()
    rclpy.shutdown()
    root.destroy()

root.protocol("WM_DELETE_WINDOW", on_close)
refresh_tip()
root.mainloop()
