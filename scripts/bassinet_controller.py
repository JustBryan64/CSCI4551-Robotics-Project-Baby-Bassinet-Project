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

import rclpy
from rclpy.action import ActionClient
from std_msgs.msg import String
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory, GripperCommand
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration

from arm_kinematics import OMX, HOME, base_to_world, world_to_base, cartesian_path

# Arm Variables
parser = argparse.ArgumentParser()
parser.add_argument("--arm-scale", type=float, default=4.0)
parser.add_argument("--arm-x", type=float, default=0.8)
parser.add_argument("--arm-y", type=float, default=-0.5)
parser.add_argument("--arm-z", type=float, default=1.16)
parser.add_argument("--arm-yaw", type=float, default=0.0)
ARGS, _ = parser.parse_known_args()

ARM_BASE = (ARGS.arm_x, ARGS.arm_y, ARGS.arm_z)
ARM_YAW = ARGS.arm_yaw
arm = OMX(ARGS.arm_scale)
ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4"]

# Ros 2 Initialization
rclpy.init()
node = rclpy.create_node("bassinet_button_controls")

alert_publisher = node.create_publisher(
    String, "/bassinet/manual_alert", 10
)

radar_mode_publisher = node.create_publisher(
    String, "/radar_sim/mode", 10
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


node.create_subscription(JointState, "/arm/joint_states", on_joint_states, 10)
threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()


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


# Kinematics Helpers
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
    q = current_joints()
    if q is None:
        return None
    return base_to_world(arm.fk(*q)[:3], ARM_BASE, ARM_YAW)


def solve_world(point, pitch):
    q = arm.ik(*world_to_base(point, ARM_BASE, ARM_YAW), pitch)
    if q is None:
        rounded_point = []
        for value in point:
            rounded_value = round(value, 3)
            rounded_point.append(rounded_value)
        print(f"IK failed: {tuple(rounded_point)} "
              f"pitch {pitch:.2f} is out of reach or past a joint limit")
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
        return False

    return (
        result.result.error_code == 0
        and result.status == 4
    )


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

    return send_arm_trajectory([
        (seconds * (i + 1) / steps, q) for i, q in enumerate(path)
    ])


def hover_point():
    return (RAIL_GRASP[0], RAIL_GRASP[1], RAIL_GRASP[2] + RAIL_HOVER)


def rock_waypoints():
    offsets = [ROCK_AMOUNT, 0.0, -ROCK_AMOUNT, 0.0]
    solved = {}

    for dy in offsets:
        if dy not in solved:
            point = (RAIL_GRASP[0], RAIL_GRASP[1] + dy, RAIL_GRASP[2])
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
    return result is not None and result.status == 4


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


# Rock Baby
def rock_sequence():
    success = False

    try:
        status_async("Planning arm path...", "blue")

        rock_points = rock_waypoints()
        if rock_points is None:
            status_async("Rail is out of the arm's reach!", "red")
            return

        status_async("Positioning robot arm...", "blue")

        # Hover above the rail, then descend in a straight line (IK each step)
        if not move_to(hover_point(), RAIL_PITCH, 2.0):
            status_async("Arm positioning failed!", "red")
            return

        if not move_line(hover_point(), RAIL_GRASP, RAIL_PITCH, 1.0):
            status_async("Arm approach failed!", "red")
            return

        status_async("Grabbing crib frame...", "blue")

        if not move_gripper(GRIP_CLOSED):
            print("Gripper did not confirm closing.")

        arm_result = {"success": False}

        def run_arm():
            arm_result["success"] = send_arm_trajectory(rock_points)

        status_async("Rocking baby with robot arm...", "blue")

        arm_thread = threading.Thread(
            target=run_arm,
            daemon=True
        )
        arm_thread.start()

        # Crib angles still follow the old scripted motion (changes in a later step)
        movements = [
            (3, ROCK_AMOUNT),
            (0, 0.0),
            (-3, -ROCK_AMOUNT),
            (0, 0.0)
        ]

        start = time.monotonic()
        crib_ok = True

        for cycle in range(ROCK_CYCLES):
            for step, (angle, _) in enumerate(movements):
                index = cycle * len(movements) + step

                if not set_pose("crib", 2.0, 0.0, 0.0, angle):
                    print("Crib movement failed!")
                    crib_ok = False
                    break

                next_time = start + (index + 1) * ROCK_SECONDS
                remaining = next_time - time.monotonic()

                if remaining > 0:
                    time.sleep(remaining)

            if not crib_ok:
                break

        arm_thread.join()

        if not crib_ok:
            status_async("Crib rocking failed!", "red")
            return

        if not arm_result["success"]:
            status_async("Arm rocking failed!", "red")
            return

        success = True
        print("Rocking completed!")

    except Exception as error:
        print("Rocking error:", error)
        status_async("Rocking error!", "red")

    finally:
        # Level the crib
        set_pose("crib", 2.0, 0.0, 0.0)

        # Open gripper to release railing
        status_async("Releasing crib...", "blue")
        move_gripper(GRIP_OPEN)

        # Lift straight up, then return to the home joint angles
        status_async("Raising robot arm...", "blue")
        move_line(RAIL_GRASP, hover_point(), RAIL_PITCH, 1.0)
        arm_reset = move_arm(HOME, 2.0)

        if not arm_reset:
            status_async("Arm reset failed!", "red")
        elif success:
            status_async("Rocking completed!", "green")
        else:
            status_async("Rocking stopped.", "red")

        root.after(
            0,
            lambda: rock_button.config(state="normal")
        )


def rock_baby():
    update_status("Starting rocking...", "blue")
    rock_button.config(state="disabled")

    threading.Thread(
        target=rock_sequence,
        daemon=True
    ).start()


# Alert
def alert_monitor():
    message = String()
    message.data = "Baby needs attention!"

    alert_publisher.publish(message)

    update_status(
        "ALERT: Baby needs attention!",
        "red"
    )

    print("ROS 2 alert published!")


def clear_alert():
    update_status("System Ready", "green")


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


# Breathing Controls
breathing_stopped = False


def toggle_breathing():
    global breathing_stopped
    breathing_stopped = not breathing_stopped

    message = String()
    message.data = "apnea" if breathing_stopped else "normal"
    radar_mode_publisher.publish(message)

    if breathing_stopped:
        breathing_button.config(text="Resume Breathing")
        update_status("Breathing stopped", "red")
    else:
        breathing_button.config(text="Stop Breathing")
        update_status("Breathing resumed", "green")


# App Window
root = tk.Tk()
root.title("Baby Bassinet Controls")
root.geometry("440x540")

title = tk.Label(
    root,
    text="Baby Bassinet",
    font=("Arial", 20, "bold")
)
title.pack(pady=20)

rock_button = tk.Button(
    root,
    text="Rock Baby",
    font=("Arial", 14),
    width=24,
    command=rock_baby
)
rock_button.pack(pady=8)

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
    """Show the forward-kinematics tool tip position (world frame)."""
    tip = current_tip_world()

    if tip is None:
        tip_label.config(text="Tool tip (FK): waiting for joint states")
    else:
        tip_label.config(
            text=f"Tool tip (FK): x {tip[0]:.2f}  y {tip[1]:.2f}  z {tip[2]:.2f}"
        )

    root.after(250, refresh_tip)


def on_close():
    node.destroy_node()
    rclpy.shutdown()
    root.destroy()


root.protocol("WM_DELETE_WINDOW", on_close)
refresh_tip()
root.mainloop()