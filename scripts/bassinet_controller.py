
import tkinter as tk
import subprocess
import threading
import time
import math

import rclpy
from rclpy.action import ActionClient
from std_msgs.msg import String
from control_msgs.action import FollowJointTrajectory, GripperCommand
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration


# ROS 2 INITIALIZATION
rclpy.init()
node = rclpy.create_node("bassinet_button_controls")

alert_publisher = node.create_publisher(
    String, "/bassinet/manual_alert", 10
)

radar_mode_publisher = node.create_publisher(
    String, "/radar_sim/mode", 10
)


# ROBOT ARM SETTINGS
ARM_APPROACH = 0.72
ROCK_AMOUNT = 0.03
ROCK_SECONDS = 0.4
ROCK_CYCLES = 3

GRIP_OPEN = 0.01
GRIP_CLOSED = 0.0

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


def duration_msg(seconds):
    whole = int(seconds)
    nanos = round((seconds - whole) * 1_000_000_000)

    if nanos >= 1_000_000_000:
        whole += 1
        nanos -= 1_000_000_000

    return Duration(sec=whole, nanosec=nanos)


def send_arm_trajectory(points):
    if not arm_client.wait_for_server(timeout_sec=3.0):
        print("Arm controller unavailable!")
        return False

    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = [
        "joint1", "joint2", "joint3", "joint4"
    ]

    for seconds, joint1, joint2 in points:
        point = JointTrajectoryPoint()
        point.positions = [joint1, joint2, 0.0, 0.0]
        point.time_from_start = duration_msg(seconds)
        goal.trajectory.points.append(point)

    future = arm_client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, future)

    handle = future.result()

    if handle is None or not handle.accepted:
        print("Arm trajectory rejected!")
        return False

    result_future = handle.get_result_async()
    rclpy.spin_until_future_complete(node, result_future)

    result = result_future.result()

    if result is None:
        return False

    return (
        result.result.error_code == 0
        and result.status == 4
    )


def move_arm(joint1=0.0, joint2=ARM_APPROACH, seconds=0.8):
    return send_arm_trajectory([
        (seconds, joint1, joint2)
    ])


def move_gripper(position):
    if not gripper_client.wait_for_server(timeout_sec=2.0):
        print("Gripper controller unavailable!")
        return False

    goal = GripperCommand.Goal()
    goal.command.position = position
    goal.command.max_effort = 20.0

    future = gripper_client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, future)

    handle = future.result()

    if handle is None or not handle.accepted:
        print("Gripper command rejected!")
        return False

    result_future = handle.get_result_async()
    rclpy.spin_until_future_complete(node, result_future)

    result = result_future.result()
    return result is not None and result.status == 4


# GAZEBO CONTROLS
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


# BUTTON 1: ROCK BABY
def rock_sequence():
    success = False

    try:
        status_async("Positioning robot arm...", "blue")

        # Lower arm to the crib
        if not move_arm(0.0, ARM_APPROACH, 0.8):
            status_async("Arm positioning failed!", "red")
            return

        status_async("Grabbing crib frame...", "blue")

        if not move_gripper(GRIP_CLOSED):
            print("Gripper did not confirm closing.")

        # Create a continuous rocking trajectory
        movements = [
            (3, ROCK_AMOUNT),
            (0, 0.0),
            (-3, -ROCK_AMOUNT),
            (0, 0.0)
        ]

        arm_points = []
        elapsed = 0.0

        for cycle in range(ROCK_CYCLES):
            for angle, joint1 in movements:
                elapsed += ROCK_SECONDS
                arm_points.append(
                    (elapsed, joint1, ARM_APPROACH)
                )

        arm_result = {"success": False}

        def run_arm():
            arm_result["success"] = send_arm_trajectory(arm_points)

        status_async("Rocking baby with robot arm...", "blue")

        arm_thread = threading.Thread(
            target=run_arm,
            daemon=True
        )
        arm_thread.start()

        start = time.monotonic()
        crib_ok = True

        for cycle in range(ROCK_CYCLES):
            for step, (angle, joint1) in enumerate(movements):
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

        # Raise arm back to its starting joint angles
        status_async("Raising robot arm...", "blue")
        arm_reset = move_arm(0.0, 0.0, 2.0)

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


# BUTTON 2: ALERT MONITOR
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


# BUTTON 3: DROP MULTIPLE OBJECTS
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


# BUTTON 4: BREATHING CONTROLS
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


# APPLICATION WINDOW
root = tk.Tk()
root.title("Baby Bassinet Controls")
root.geometry("440x500")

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

status_label = tk.Label(
    root,
    text="System Ready",
    font=("Arial", 12, "bold"),
    fg="green",
    wraplength=400
)
status_label.pack(pady=12)


def on_close():
    node.destroy_node()
    rclpy.shutdown()
    root.destroy()


root.protocol("WM_DELETE_WINDOW", on_close)
root.mainloop()
