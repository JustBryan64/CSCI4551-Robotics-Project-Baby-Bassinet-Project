
import tkinter as tk
import subprocess
import threading
import time
import math

import rclpy
from std_msgs.msg import String


# Initialize ROS 2
rclpy.init()
node = rclpy.create_node("bassinet_button_controls")

alert_publisher = node.create_publisher(
    String,
    "/bassinet/manual_alert",
    10
)


# Gazebo controls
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


# BUTTON 1: ROCK BABY
def rock_sequence():
    try:
        for i in range(3):
            for angle in [3, 0, -3, 0]:
                if not set_pose("crib", 2.0, 0.0, 0.0, angle):
                    print("Could not move crib!")
                    root.after(
                        0,
                        lambda: update_status(
                            "Rocking failed!", "red"
                        )
                    )
                    return

                time.sleep(0.5)

        print("Rocking completed!")

        root.after(
            0,
            lambda: update_status(
                "Rocking completed!", "green"
            )
        )

    finally:
        set_pose("crib", 2.0, 0.0, 0.0)
        root.after(
            0,
            lambda: rock_button.config(state="normal")
        )


def rock_baby():
    update_status("Rocking baby...", "blue")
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

# Each click moves the next toy above the mattress.
# Positions are approximate and may need adjustment.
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
            update_status(
                f"Dropped: {name}", "green"
            )
            count_label.config(
                text=f"Objects: {object_index}/{len(objects)}"
            )

        root.after(0, on_success)

        print(f"{name} repositioned!")
    else:
        print(f"Failed to move {name}!")
        root.after(
            0,
            lambda: update_status(
                f"Failed: {name}", "red"
            )
        )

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


radar_mode_publisher = node.create_publisher(String, "/radar_sim/mode", 10)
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
