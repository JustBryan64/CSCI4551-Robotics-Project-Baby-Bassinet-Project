#!/usr/bin/env python3
"""Blanket remover for the OpenMANIPULATOR-X.

When the face detector reports a covered face, the arm lifts the blanket off the
baby and tosses it onto the floor beside the crib.

    source install/setup.bash
    python3 scripts/blanket_remover.py              # wait for the covered-face alert
    python3 scripts/blanket_remover.py --now        # run the routine immediately
    python3 scripts/blanket_remover.py --dry-run    # plan + safety checks only, arm does not move

Run the world with the face covered first:   ./scripts/bassinet face-covered arm:=true

Trigger: /bassinet/alert == "covered face" (published once per covered episode by
bassinet_decision_node).  The routine only starts if /bassinet/face_covered still
reads "covered", so a stale alert never throws a blanket off a visible face.

How it works
    1. Every arm motion is planned with inverse kinematics (arm_kinematics.py) in
       world coordinates: hover over the blanket's foot-side edge, descend, grab,
       lift above the crib rails, swing out over the side, toss.
    2. The blanket model is STATIC in the world files, so physics cannot move it.
       The "grab" is simulated: while the gripper holds it, the blanket pose is
       updated to follow the tool tip (forward kinematics), and after release it
       is animated along a falling arc onto the floor.  The blanket is held just
       under the fingers so its collision box does not jam the gripper.
    3. Before moving, every planned path is checked so no arm link passes below
       the crib rail height while it is over a rail.

Do not run it while Rock Baby or arm_movement.py is moving the arm.
"""
import argparse
import math
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory, GripperCommand
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration

from arm_kinematics import OMX, HOME, base_to_world, world_to_base, cartesian_path

ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4"]

# World and crib dimensions.
# The blanket is at (2.25, 0, 0.606) in bassinet_obstructed.sdf.
# Its model origin is at the bottom centre.
BLANKET_NAME = "blanket"
BLANKET_REST = (2.25, 0.0, 0.606)
BLANKET_HALF_LENGTH = 0.21
BLANKET_TOP = 0.651

# The nursery crib is placed at (2, 0, 0).
# Its outline is x = 1.3 to 2.7 and y = -0.4 to 0.4.
# The rails reach 0.976 m and the corner posts reach 1.15 m.
CRIB_X = (1.30, 2.70)
CRIB_Y = (-0.40, 0.40)
RAIL_TOP = 0.976
RAIL_CLEAR = RAIL_TOP + 0.05
RAIL_BAND = 0.07

# Gripper geometry from the unscaled ROBOTIS meshes.
# arm.launch.py applies the arm_scale value to these dimensions.
FINGER_REACH = 0.0207
PALM_HALF = 0.029

# Motion settings.
EDGE_INSET = 0.04
GRASP_CLEARANCE = 0.015
HOVER_HEIGHT = 0.20
LIFT_Z = 1.40
SWING = (2.05, -0.80)
TOSS = (2.05, -1.05, 1.30)
LANDING = (2.15, -1.15, 0.0)
LANDING_YAW = 0.6
FLIGHT_TIME = 0.7
GRAVITY = 9.81
PITCH_CANDIDATES_DEG = [90, 85, 80, 75, 70, 65, 60, 55, 50, 45, 40, 35, 30, 25, 20]

T_HOVER = 2.0
T_DESCEND = 1.5
T_LIFT = 1.2
T_SWING = 1.5
T_TOSS = 0.6
T_HOME = 3.0
RELEASE_FRACTION = 0.65
PATH_STEPS = 10


# Planning functions.
def finger_drop(scale, pitch):
    reach = FINGER_REACH * scale
    half = PALM_HALF * scale

    return reach * math.sin(pitch) + half * math.cos(pitch)


def key_points(scale, pitch):
    drop = finger_drop(scale, pitch)
    grasp_z = BLANKET_TOP + drop + GRASP_CLEARANCE
    grasp_x = BLANKET_REST[0] - BLANKET_HALF_LENGTH + EDGE_INSET

    points = {}
    points["grasp"] = (grasp_x, 0.0, grasp_z)
    points["hover"] = (grasp_x, 0.0, grasp_z + HOVER_HEIGHT)
    points["lift"] = (grasp_x, 0.0, LIFT_Z)
    points["swing"] = (SWING[0], SWING[1], LIFT_Z)
    points["toss"] = TOSS

    # Keep the blanket at the same relative position when it is grabbed.
    points["carry_forward"] = BLANKET_REST[0] - grasp_x
    points["carry_dz"] = BLANKET_REST[2] - grasp_z

    return points


def sample_arm_points(arm, q, samples=8):
    q1, q2, q3, q4 = q

    p1 = arm.a1 + q2
    p2 = math.pi / 2 + q2 + q3
    p3 = p2 + q4

    # Store each joint as (radius from the joint1 axis, height).
    joints_rz = [(0.0, arm.z0)]

    shoulder_radius = arm.L1 * math.sin(p1)
    shoulder_height = arm.z0 + arm.L1 * math.cos(p1)
    joints_rz.append((shoulder_radius, shoulder_height))

    elbow = joints_rz[1]
    elbow_radius = elbow[0] + arm.L2 * math.sin(p2)
    elbow_height = elbow[1] + arm.L2 * math.cos(p2)
    joints_rz.append((elbow_radius, elbow_height))

    wrist = joints_rz[2]
    wrist_radius = wrist[0] + arm.L3 * math.sin(p3)
    wrist_height = wrist[1] + arm.L3 * math.cos(p3)
    joints_rz.append((wrist_radius, wrist_height))

    points = []

    for index in range(len(joints_rz) - 1):
        start = joints_rz[index]
        end = joints_rz[index + 1]

        for k in range(samples + 1):
            t = k / samples

            radius = start[0] + (end[0] - start[0]) * t
            z = start[1] + (end[1] - start[1]) * t

            x = arm.x0 + radius * math.cos(q1)
            y = radius * math.sin(q1)

            points.append((x, y, z))

    return points


def in_rail_band(x, y):
    outer = (
        CRIB_X[0] - RAIL_BAND <= x <= CRIB_X[1] + RAIL_BAND
        and CRIB_Y[0] - RAIL_BAND <= y <= CRIB_Y[1] + RAIL_BAND
    )

    inner = (
        CRIB_X[0] + RAIL_BAND < x < CRIB_X[1] - RAIL_BAND
        and CRIB_Y[0] + RAIL_BAND < y < CRIB_Y[1] - RAIL_BAND
    )

    return outer and not inner


def lowest_rail_conflict(arm, base, yaw, joint_path):
    worst = None

    for q in joint_path:
        arm_points = sample_arm_points(arm, q)

        for point in arm_points:
            world = base_to_world(point, base, yaw)

            if world[2] >= RAIL_CLEAR:
                continue

            if not in_rail_band(world[0], world[1]):
                continue

            if worst is None or world[2] < worst:
                worst = world[2]

    return worst


def joint_line(q_from, q_to, steps=PATH_STEPS):
    path = []

    for i in range(1, steps + 1):
        t = i / steps
        q = []

        for a, b in zip(q_from, q_to):
            value = a + (b - a) * t
            q.append(value)

        path.append(tuple(q))

    return path


def timed(path, seconds):
    points = []
    count = len(path)

    for i, q in enumerate(path):
        elapsed_time = seconds * (i + 1) / count
        points.append((elapsed_time, q))

    return points


def plan_routine(arm, base, yaw, q_start):
    last_problem = "no pitch candidates"

    for degrees in PITCH_CANDIDATES_DEG:
        pitch = math.radians(degrees)
        kp = key_points(arm.scale, pitch)

        base_pts = {}

        for name in ("grasp", "hover", "lift", "swing", "toss"):
            base_pts[name] = world_to_base(kp[name], base, yaw)

        hover_x = base_pts["hover"][0]
        hover_y = base_pts["hover"][1]
        hover_z = base_pts["hover"][2]

        q_hover = arm.ik(hover_x, hover_y, hover_z, pitch)

        if q_hover is None:
            last_problem = f"hover point unreachable at {degrees} deg"
            continue

        descend = cartesian_path(
            arm,
            base_pts["hover"],
            base_pts["grasp"],
            pitch,
            PATH_STEPS
        )

        lift = cartesian_path(
            arm,
            base_pts["grasp"],
            base_pts["lift"],
            pitch,
            PATH_STEPS
        )

        swing = cartesian_path(
            arm,
            base_pts["lift"],
            base_pts["swing"],
            pitch,
            PATH_STEPS
        )

        toss = cartesian_path(
            arm,
            base_pts["swing"],
            base_pts["toss"],
            pitch,
            PATH_STEPS
        )

        failed = None

        if descend is None:
            failed = "descend"
        elif lift is None:
            failed = "lift"
        elif swing is None:
            failed = "swing"
        elif toss is None:
            failed = "toss"

        if failed is not None:
            last_problem = f"{failed} path unreachable at {degrees} deg"
            continue

        to_hover = joint_line(q_start, q_hover)
        to_home = joint_line(toss[-1], HOME)

        segments = [
            ("to hover", to_hover),
            ("descend", descend),
            ("lift", lift),
            ("swing", swing),
            ("toss", toss),
            ("to home", to_home),
        ]

        conflict_text = None

        for name, path in segments:
            low = lowest_rail_conflict(arm, base, yaw, path)

            if low is not None:
                conflict_text = f"{name} drags a link over a rail at z={low:.2f} m"
                break

        if conflict_text is not None:
            last_problem = f"{conflict_text} (pitch {degrees} deg)"
            continue

        plan = {
            "pitch": pitch,
            "key_points": kp,
            "to_hover": timed(to_hover, T_HOVER),
            "descend": timed(descend, T_DESCEND),
            "lift": timed(lift, T_LIFT),
            "swing": timed(swing, T_SWING),
            "toss": timed(toss, T_TOSS),
            "to_home": timed(to_home, T_HOME),
        }

        return plan, None

    return None, last_problem


def describe_plan(plan, base, yaw, arm):
    lines = []

    pitch_degrees = math.degrees(plan["pitch"])
    lines.append(
        f"tool pitch: {pitch_degrees:.0f} deg (0 = horizontal, 90 = straight down)"
    )

    for name in ("hover", "grasp", "lift", "swing", "toss"):
        point = plan["key_points"][name]

        lines.append(
            f"  {name:<6} tip world "
            f"({point[0]:.2f}, {point[1]:.2f}, {point[2]:.2f})"
        )

    carry_forward = plan["key_points"]["carry_forward"]
    carry_below_tip = -plan["key_points"]["carry_dz"]

    lines.append(
        f"  blanket held {carry_forward:.2f} m ahead of and "
        f"{carry_below_tip:.2f} m below the tip"
    )

    for name in ("to_hover", "descend", "lift", "swing", "toss", "to_home"):
        last_q = plan[name][-1][1]
        last_time = plan[name][-1][0]

        tip_in_base = arm.fk(*last_q)[:3]
        tip = base_to_world(tip_in_base, base, yaw)

        rounded = []

        for value in last_q:
            rounded.append(round(value, 2))

        lines.append(
            f"  {name:<8} {last_time:.1f}s -> joints {tuple(rounded)}  "
            f"tip ({tip[0]:.2f}, {tip[1]:.2f}, {tip[2]:.2f})"
        )

    return lines


# Gazebo helper.
def set_model_pose(name, x, y, z, yaw=0.0):
    request = (
        f'name: "{name}", '
        f'position: {{x: {x}, y: {y}, z: {z}}}, '
        'orientation: {'
        'x: 0.0, y: 0.0, '
        f'z: {math.sin(yaw / 2)}, '
        f'w: {math.cos(yaw / 2)}}}'
    )

    result = subprocess.run(
        [
            "gz",
            "service",
            "-s",
            "/world/empty/set_pose",
            "--reqtype",
            "gz.msgs.Pose",
            "--reptype",
            "gz.msgs.Boolean",
            "--timeout",
            "2000",
            "--req",
            request
        ],
        capture_output=True,
        text=True
    )

    if result.returncode != 0:
        return False

    if "data: true" not in result.stdout:
        return False

    return True


# ROS node.
class BlanketRemover(Node):
    def __init__(self, arm, base, yaw, grip_open, grip_close, name="blanket_remover"):
        super().__init__(name)

        self.arm = arm
        self.base = base
        self.yaw = yaw
        self.grip_open = grip_open
        self.grip_close = grip_close

        self.lock = threading.Lock()
        self.joints = {}
        self.busy = False
        self.face_status = "unknown"

        self.arm_client = ActionClient(
            self,
            FollowJointTrajectory,
            "/arm/arm_controller/follow_joint_trajectory"
        )

        self.gripper_client = ActionClient(
            self,
            GripperCommand,
            "/arm/gripper_controller/gripper_cmd"
        )

        self.create_subscription(
            JointState,
            "/arm/joint_states",
            self.on_joint_states,
            10
        )

        self.create_subscription(
            String,
            "/bassinet/face_covered",
            self.on_face,
            10
        )

        self.create_subscription(
            String,
            "/bassinet/alert",
            self.on_alert,
            10
        )

        # The rocker holds the arm while it rocks the crib.
        self.rock_state = "unknown"
        self.rock_cmd_pub = self.create_publisher(
            String,
            "/bassinet/rock_cmd",
            10
        )

        self.create_subscription(
            String,
            "/bassinet/rock_state",
            self.on_rock_state,
            10
        )

        self.following = False
        self.carry_forward = 0.0
        self.carry_dz = 0.0
        self.last_blanket_pose = BLANKET_REST + (0.0,)

    def on_joint_states(self, msg):
        with self.lock:
            for name, position in zip(msg.name, msg.position):
                self.joints[name] = position

    def on_face(self, msg):
        self.face_status = msg.data

    def on_rock_state(self, msg):
        self.rock_state = msg.data

    def stop_rocking_first(self):
        if self.rock_state == "unknown" or self.rock_state == "idle":
            return True

        self.get_logger().info(
            "the rocker is active (%s): asking it to stop" % self.rock_state
        )

        self.rock_cmd_pub.publish(String(data="stop"))

        deadline = time.monotonic() + 45.0

        while time.monotonic() < deadline:
            if self.rock_state == "idle":
                return True

            time.sleep(0.2)

        return False

    def on_alert(self, msg):
        if msg.data != "covered face":
            return

        if self.busy:
            self.get_logger().info(
                "covered-face alert ignored: routine already running"
            )
            return

        if self.face_status != "covered":
            self.get_logger().warning(
                "covered-face alert ignored: face_covered reads '%s'"
                % self.face_status
            )
            return

        threading.Thread(
            target=self.run_routine,
            daemon=True
        ).start()

    def current_joints(self):
        with self.lock:
            for name in ARM_JOINTS:
                if name not in self.joints:
                    return None

            values = []

            for name in ARM_JOINTS:
                values.append(self.joints[name])

            return tuple(values)

    def wait_for(self, future, timeout):
        end = time.monotonic() + timeout

        while not future.done():
            if time.monotonic() > end:
                return None

            time.sleep(0.01)

        return future.result()

    def send_trajectory(self, timed_points, wait=True):
        if not self.arm_client.wait_for_server(timeout_sec=3.0):
            self.get_logger().error("arm controller unavailable")
            return None

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(ARM_JOINTS)

        for seconds, q in timed_points:
            point = JointTrajectoryPoint()

            values = []

            for value in q:
                values.append(float(value))

            point.positions = values

            whole = int(seconds)
            nanoseconds = int(round((seconds - whole) * 1_000_000_000))

            point.time_from_start = Duration(
                sec=whole,
                nanosec=nanoseconds
            )

            goal.trajectory.points.append(point)

        future = self.arm_client.send_goal_async(goal)
        handle = self.wait_for(future, 10.0)

        if handle is None or not handle.accepted:
            self.get_logger().error("arm trajectory rejected")
            return None

        if not wait:
            return handle

        result = self.wait_for(handle.get_result_async(), 60.0)

        if result is None:
            return None

        if result.result.error_code != 0 or result.status != 4:
            return None

        return handle

    def finish_trajectory(self, handle):
        result = self.wait_for(handle.get_result_async(), 60.0)

        if result is None:
            return False

        if result.result.error_code != 0 or result.status != 4:
            return False

        return True

    def send_gripper(self, position, wait=True):
        if not self.gripper_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().warning("gripper controller unavailable")
            return False

        goal = GripperCommand.Goal()
        goal.command.position = float(position)
        goal.command.max_effort = 20.0

        future = self.gripper_client.send_goal_async(goal)

        if not wait:
            return True

        handle = self.wait_for(future, 10.0)

        if handle is None or not handle.accepted:
            return False

        result = self.wait_for(handle.get_result_async(), 15.0)

        if result is None:
            return False

        return True

    # Update the blanket pose using the gripper's forward kinematics.
    def start_following(self, carry_forward, carry_dz):
        self.carry_forward = carry_forward
        self.carry_dz = carry_dz
        self.following = True

        threading.Thread(
            target=self.follow_loop,
            daemon=True
        ).start()

    def stop_following(self):
        self.following = False

    def follow_loop(self):
        while self.following:
            q = self.current_joints()

            if q is not None:
                tip_in_base = self.arm.fk(*q)[:3]
                tip = base_to_world(tip_in_base, self.base, self.yaw)

                heading = q[0] + self.yaw

                x = tip[0] + self.carry_forward * math.cos(heading)
                y = tip[1] + self.carry_forward * math.sin(heading)
                z = tip[2] + self.carry_dz

                self.last_blanket_pose = (x, y, z, heading)

                set_model_pose(
                    BLANKET_NAME,
                    x,
                    y,
                    z,
                    heading
                )

    def throw_blanket(self):
        x0, y0, z0, yaw0 = self.last_blanket_pose

        vz = (
            LANDING[2] - z0 + 0.5 * GRAVITY * FLIGHT_TIME ** 2
        ) / FLIGHT_TIME

        start = time.monotonic()

        while True:
            t = time.monotonic() - start

            if t >= FLIGHT_TIME:
                break

            f = t / FLIGHT_TIME

            x = x0 + (LANDING[0] - x0) * f
            y = y0 + (LANDING[1] - y0) * f
            z = z0 + vz * t - 0.5 * GRAVITY * t * t
            yaw = yaw0 + (LANDING_YAW - yaw0) * f

            set_model_pose(BLANKET_NAME, x, y, z, yaw)

        set_model_pose(
            BLANKET_NAME,
            LANDING[0],
            LANDING[1],
            LANDING[2],
            LANDING_YAW
        )

    def run_routine(self):
        self.busy = True

        try:
            self.get_logger().info("covered face: removing blanket")

            if not self.stop_rocking_first():
                self.get_logger().error(
                    "the rocker did not stop; not moving the arm"
                )
                return

            q_start = self.current_joints()

            if q_start is None:
                self.get_logger().error(
                    "no joint states; is joint_state_broadcaster active?"
                )
                return

            plan, problem = plan_routine(
                self.arm,
                self.base,
                self.yaw,
                q_start
            )

            if plan is None:
                self.get_logger().error(
                    "plan failed, arm not moved: %s" % problem
                )
                return

            plan_lines = describe_plan(
                plan,
                self.base,
                self.yaw,
                self.arm
            )

            for line in plan_lines:
                self.get_logger().info(line)

            kp = plan["key_points"]

            self.send_gripper(self.grip_open, wait=False)

            if self.send_trajectory(plan["to_hover"]) is None:
                self.get_logger().error("could not reach hover pose")
                return

            if self.send_trajectory(plan["descend"]) is None:
                self.get_logger().error("descend failed")
                return

            self.get_logger().info("grabbing blanket")

            self.send_gripper(self.grip_close, wait=True)

            self.start_following(
                kp["carry_forward"],
                kp["carry_dz"]
            )

            if self.send_trajectory(plan["lift"]) is None:
                self.stop_following()
                self.get_logger().error("lift failed")
                return

            if self.send_trajectory(plan["swing"]) is None:
                self.stop_following()
                self.get_logger().error("swing failed")
                return

            self.get_logger().info("tossing blanket aside")

            handle = self.send_trajectory(
                plan["toss"],
                wait=False
            )

            if handle is None:
                self.stop_following()
                self.get_logger().error("toss failed")
                return

            time.sleep(T_TOSS * RELEASE_FRACTION)

            self.stop_following()
            self.send_gripper(self.grip_open, wait=False)
            self.throw_blanket()
            self.finish_trajectory(handle)

            self.get_logger().info("returning home")
            self.send_trajectory(plan["to_home"])

            self.get_logger().info("done")

        except Exception as error:
            self.stop_following()
            self.get_logger().error("routine error: %s" % error)

        finally:
            self.busy = False


def main():
    parser = argparse.ArgumentParser()

    # These defaults must match the arm_* defaults in launch/arm.launch.py.
    parser.add_argument("--arm-scale", type=float, default=4.0)
    parser.add_argument("--arm-x", type=float, default=1.32)
    parser.add_argument("--arm-y", type=float, default=0.0)
    parser.add_argument("--arm-z", type=float, default=1.16)
    parser.add_argument("--arm-yaw", type=float, default=0.0)

    parser.add_argument(
        "--now",
        action="store_true",
        help="run the routine immediately"
    )

    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="plan and check only"
    )

    parser.add_argument("--grip-open", type=float, default=None)
    parser.add_argument("--grip-close", type=float, default=None)

    args, _ = parser.parse_known_args()

    arm = OMX(args.arm_scale)
    base = (args.arm_x, args.arm_y, args.arm_z)

    if args.dry_run:
        plan, problem = plan_routine(
            arm,
            base,
            args.arm_yaw,
            HOME
        )

        if plan is None:
            print("PLAN FAILED: " + problem)
            sys.exit(1)

        print("Plan OK (starting from the home pose)")

        plan_lines = describe_plan(
            plan,
            base,
            args.arm_yaw,
            arm
        )

        for line in plan_lines:
            print(line)

        return

    if args.grip_open is None:
        grip_open = 0.019 * args.arm_scale
    else:
        grip_open = args.grip_open

    if args.grip_close is None:
        grip_close = -0.010 * args.arm_scale
    else:
        grip_close = args.grip_close

    rclpy.init()

    node = BlanketRemover(
        arm,
        base,
        args.arm_yaw,
        grip_open,
        grip_close
    )

    threading.Thread(
        target=rclpy.spin,
        args=(node,),
        daemon=True
    ).start()

    try:
        if args.now:
            print("Waiting for /arm/joint_states ...")

            while node.current_joints() is None:
                time.sleep(0.1)

            node.run_routine()

        else:
            node.get_logger().info(
                "waiting for a 'covered face' alert on /bassinet/alert"
            )

            while True:
                time.sleep(0.5)

    except KeyboardInterrupt:
        pass

    finally:
        node.stop_following()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()