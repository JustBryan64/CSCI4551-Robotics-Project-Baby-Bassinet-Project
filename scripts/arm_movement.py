#!/usr/bin/env python3
"""
movement control for the OpenMANIPULATOR-X.  Run it in its own terminal:

    source install/setup.bash
    python3 scripts/arm_movement.py

Controls:
>
  w / s   forward / back      (+x / -x)         arrows also work
  a / d   left / right        (+y / -y)         Up=w Down=s Left=a Right=d
  r / f   up / down           (+z / -z)
  q / e   tilt tool up / down (pitch)
  o / c   open / close gripper
  + / -   bigger / smaller step
  h       go home (joint angles 0,0,0,0)
  v       re-sync the target to where the arm actually is
  p       print arm status      ?  show this help      Ctrl-C  quit
>
"""
import argparse
import math
import os
import re
import select
import sys
import termios
import threading
import time
import tty

import rclpy
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from control_msgs.action import GripperCommand
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

from arm_kinematics import OMX, HOME, base_to_world, world_to_base

ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4"]

JOG = {
    "w": (1, 0, 0, 0), "s": (-1, 0, 0, 0),
    "a": (0, 1, 0, 0), "d": (0, -1, 0, 0),
    "r": (0, 0, 1, 0), "f": (0, 0, -1, 0),
    "q": (0, 0, 0, -1), "e": (0, 0, 0, 1),
}
ARROWS = {"A": "w", "B": "s", "C": "d", "D": "a"}
STEPS = [0.005, 0.01, 0.02, 0.05, 0.10] # metres per key press
TICK = 0.05 # seconds between control updates
MOVE_TIME = 0.25 # seconds allowed per commanded move
HOME_TIME = 3.0


def parse_keys(data):
    for letter, key in ARROWS.items():
        data = data.replace("\x1b[" + letter, key)

    data = re.sub(r"\x1b\[[0-9;]*[A-Za-z~]", "", data)

    keys = []
    for character in data:
        if character.isalpha():
            keys.append(character.lower())
        else:
            keys.append(character)

    return keys


class Jogger:

    def __init__(self, arm, base, yaw):
        self.arm = arm
        self.base = base
        self.yaw = yaw
        self.target = None # (x, y, z, pitch), world frame

    def sync(self, q):
        x, y, z, pitch = self.arm.fk(*q)
        world = base_to_world((x, y, z), self.base, self.yaw)
        self.target = (world[0], world[1], world[2], pitch)

    def jog(self, keys, step, pitch_step):
        delta = [0, 0, 0, 0]

        for key in set(keys):
            if key in JOG:
                for i in range(4):
                    delta[i] = delta[i] + JOG[key][i]

        moved = False
        for value in delta:
            if value != 0:
                moved = True

        if not moved:
            return None, None

        tx, ty, tz, tp = self.target
        candidate = (
            tx + delta[0] * step,
            ty + delta[1] * step,
            tz + delta[2] * step,
            tp + delta[3] * pitch_step,
        )

        base_point = world_to_base(candidate[:3], self.base, self.yaw)
        q = self.arm.ik(base_point[0], base_point[1], base_point[2], candidate[3])

        if q is None:
            return None, "limit: out of reach or past a joint limit"

        self.target = candidate
        return q, None


def main():
    parser = argparse.ArgumentParser()
    # must match the arm_* defaults in launch/arm.launch.py
    parser.add_argument("--arm-scale", type=float, default=4.0)
    parser.add_argument("--arm-x", type=float, default=0.8)
    parser.add_argument("--arm-y", type=float, default=-0.5)
    parser.add_argument("--arm-z", type=float, default=1.16)
    parser.add_argument("--arm-yaw", type=float, default=0.0)
    parser.add_argument("--pitch-step", type=float, default=0.05, help="radians per q/e press")
    parser.add_argument("--grip-open", type=float, default=None)
    parser.add_argument("--grip-close", type=float, default=None)
    args, _ = parser.parse_known_args()

    if not sys.stdin.isatty():
        sys.exit("arm_movement.py needs an interactive terminal.")

    scale = args.arm_scale

    if args.grip_open is None:
        grip_open = 0.019 * scale
    else:
        grip_open = args.grip_open

    if args.grip_close is None:
        grip_close = -0.010 * scale
    else:
        grip_close = args.grip_close

    arm = OMX(scale)
    base = (args.arm_x, args.arm_y, args.arm_z)
    jogger = Jogger(arm, base, args.arm_yaw)
    rclpy.init()
    node = rclpy.create_node("arm_movement")
    publisher = node.create_publisher(JointTrajectory, "/arm/arm_controller/joint_trajectory", 10)
    gripper = ActionClient(node, GripperCommand, "/arm/gripper_controller/gripper_cmd")

    lock = threading.Lock()
    joints = {}

    def on_joint_states(msg):
        with lock:
            for name, position in zip(msg.name, msg.position):
                joints[name] = position

    node.create_subscription(JointState, "/arm/joint_states", on_joint_states, 10)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    def current_q():
        with lock:
            for name in ARM_JOINTS:
                if name not in joints:
                    return None

            values = []
            for name in ARM_JOINTS:
                values.append(joints[name])
            return tuple(values)

    def send(q, seconds):
        positions = []
        for value in q:
            positions.append(float(value))

        point = JointTrajectoryPoint()
        point.positions = positions
        point.time_from_start = Duration(
            sec=int(seconds),
            nanosec=int((seconds % 1) * 1_000_000_000)
        )

        message = JointTrajectory()
        message.joint_names = list(ARM_JOINTS)
        message.points.append(point)
        publisher.publish(message)

    def send_gripper(position):
        if not gripper.server_is_ready():
            return False

        goal = GripperCommand.Goal()
        goal.command.position = float(position)
        goal.command.max_effort = 20.0
        gripper.send_goal_async(goal)
        return True

    def show_help():
        print(__doc__.split("Dont use")[0].rstrip())

    print("Waiting for /arm/joint_states ...")
    while current_q() is None:
        time.sleep(0.1)

    jogger.sync(current_q())
    show_help()

    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)

    step_index = 2
    grip_state = "?"
    message = ""
    message_until = 0.0
    busy_until = 0.0
    resync = False

    try:
        tty.setcbreak(fd)

        while True:
            now = time.monotonic()

            keys = []
            if select.select([fd], [], [], TICK)[0]:
                data = os.read(fd, 256).decode(errors="ignore")
                keys = parse_keys(data)

            if resync and now >= busy_until:
                jogger.sync(current_q())
                resync = False

            # one-shot commands
            for key in keys:
                if key == "+" or key == "=":
                    if step_index < len(STEPS) - 1:
                        step_index = step_index + 1

                elif key == "-" or key == "_":
                    if step_index > 0:
                        step_index = step_index - 1

                elif key == "o":
                    if send_gripper(grip_open):
                        grip_state = "open"
                    else:
                        grip_state = "no gripper controller"

                elif key == "c":
                    if send_gripper(grip_close):
                        grip_state = "closed"
                    else:
                        grip_state = "no gripper controller"

                elif key == "h":
                    send(HOME, HOME_TIME)
                    busy_until = now + HOME_TIME + 0.2
                    resync = True
                    message = "going home..."
                    message_until = now + HOME_TIME

                elif key == "v":
                    jogger.sync(current_q())
                    message = "target re-synced"
                    message_until = now + 2

                elif key == "p":
                    rounded = []
                    for value in current_q():
                        rounded.append(round(value, 3))
                    print("\njoints:", tuple(rounded))

                elif key == "?":
                    print()
                    show_help()

            # tool-tip movement
            pressed_move_key = False
            for key in keys:
                if key in JOG:
                    pressed_move_key = True

            if now >= busy_until:
                q, warning = jogger.jog(keys, STEPS[step_index], args.pitch_step)

                if q is not None:
                    send(q, MOVE_TIME)

                if warning is not None:
                    message = warning
                    message_until = now + 2

            elif pressed_move_key:
                message = "busy returning home"
                message_until = now + 1

            # status
            tx, ty, tz, tp = jogger.target
            actual = base_to_world(arm.fk(*current_q())[:3], base, args.arm_yaw)

            if now < message_until:
                shown_message = message
            else:
                shown_message = ""

            line = (
                f"target ({tx:5.2f},{ty:5.2f},{tz:5.2f}) pitch {math.degrees(tp):4.0f}d  "
                f"arm ({actual[0]:5.2f},{actual[1]:5.2f},{actual[2]:5.2f})  "
                f"step {STEPS[step_index] * 100:4.1f}cm  "
                f"grip {grip_state}  {shown_message}"
            )
            sys.stdout.write("\r\x1b[K" + line)
            sys.stdout.flush()

    except KeyboardInterrupt:
        pass

    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        print("\nbye")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()