#!/usr/bin/env python3
"""Face clearer: find out WHAT is on the baby's face and have the arm remove it.

    source install/setup.bash
    python3 scripts/face_clearer.py --detect     # just report what is on the face (no arm, no ROS)
    python3 scripts/face_clearer.py --dry-run    # plan the removal of every known object (no sim needed)
    python3 scripts/face_clearer.py              # watch the nursery and clear the face automatically
    python3 scripts/face_clearer.py --once       # check once, clear if needed, then exit
    python3 scripts/face_clearer.py --force red_ball   # test the arm: push this toy from wherever it is

How it decides
    The camera check (face_detection_node) only measures skin-coloured pixels in a box,
    so it can say "covered" but not by what, and a warm-coloured toy such as the tan
    teddy bear can look like skin and slip past it.  This node therefore asks Gazebo
    where every known object is (the /world/empty/pose/info topic) and tests whether
    one is resting on the baby's head:
        * its footprint overlaps the face, and
        * its underside is at head height (it sits on the head, it is not falling
          past it or lying elsewhere in the crib), and
        * it has not moved for a moment (a toy dropped from above is ignored until
          it comes to rest).
    The camera result (/bassinet/face_covered) is logged as a second opinion.  Use
    --require-vision to act only when the camera agrees as well.

How it removes
    blanket  static model, physics cannot move it: lifted off, carried over the crib
             side and tossed on the floor (the routine from blanket_remover.py).
    toys     real physics bodies: the closed gripper is lowered beside the toy and
             swept sideways along the mattress, pushing it off the face.  Afterwards
             the position is checked again and the sweep repeated if it is still there.
    Everything the arm does is planned with inverse kinematics and checked so no link
    passes low over a crib rail.

Do not run it while arm_movement.py or the rocker is moving the arm; this node asks
the rocker (if running) to stop first.
"""
import argparse
import math
import re
import subprocess
import sys
import threading
import time

import rclpy

from arm_kinematics import OMX, HOME, base_to_world, world_to_base, cartesian_path
from blanket_remover import (
    BlanketRemover,
    plan_routine,
    describe_plan,
    finger_drop,
    lowest_rail_conflict,
    joint_line,
    timed,
    BLANKET_REST,
    PITCH_CANDIDATES_DEG,
    PATH_STEPS,
)

# World and crib facts.
# The baby's head sphere has radius 0.06 m and is centred at (2.245, 0, 0.541).
FACE = (2.245, 0.0, 0.541)
FACE_RADIUS = 0.06
HEAD_TOP = FACE[2] + FACE_RADIUS
WORLD_NAME = "empty"

# Collision dimensions measured from each model's SDF.
# bottom = lowest collision point relative to the model origin.
# height = total collision height.
# radius = horizontal reach of the shape.
CATALOG = {
    "blanket": {
        "kind": "sheet",
        "bottom": 0.0,
        "height": 0.045,
        "radius": 0.31,
        "half_x": 0.21,
        "half_y": 0.31,
    },
    "red_ball": {
        "kind": "toy",
        "bottom": -0.070,
        "height": 0.140,
        "radius": 0.070,
    },
    "yellow_block": {
        "kind": "toy",
        "bottom": -0.040,
        "height": 0.080,
        "radius": 0.057,
    },
    "yellow_block_2": {
        "kind": "toy",
        "bottom": -0.040,
        "height": 0.080,
        "radius": 0.057,
    },
    "teddy_bear": {
        "kind": "toy",
        "bottom": 0.000,
        "height": 0.310,
        "radius": 0.115,
    },
}

# Detection settings.
OVERLAP_MARGIN = 0.03
BOTTOM_BELOW_HEAD = 0.04
BOTTOM_ABOVE_HEAD = 0.10
SETTLED_MOVE = 0.01
POLLS_NEEDED = 2
POLL_PERIOD = 1.5
MAX_ATTEMPTS = 3

# Toy-sweep settings.
PADDLE_HALF = 0.06
START_GAP = 0.04
FACE_CLEAR_MARGIN = 0.08
MAX_SIDE = 0.30
PUSH_HEIGHT_FRACTION = 0.35
HEAD_CLEARANCE = 0.02
NEAR_HEAD = 0.35
SWEEP_HOVER = 0.25
T_HOVER = 2.0
T_DESCEND = 1.5
T_SWEEP = 2.5
T_LIFT = 1.2
T_HOME = 3.0


# Read model poses from Gazebo.
def parse_pose_info(text):
    poses = {}
    block = None
    depth = 0

    for raw in text.splitlines():
        line = raw.strip()

        if block is None:
            if line == "pose {":
                block = []
                depth = 1

            continue

        if line.endswith("{"):
            depth = depth + 1

        if line == "}":
            depth = depth - 1

            if depth == 0:
                entry = _parse_pose_block(block)

                if entry is not None:
                    poses[entry["name"]] = entry

                block = None
                continue

        block.append(line)

    return poses


def _parse_pose_block(lines):
    name = None
    values = {
        "position": {},
        "orientation": {},
    }
    section = None

    for line in lines:
        match = re.match(r'name:\s*"([^"]*)"', line)

        if match is not None:
            name = match.group(1)
            continue

        if line == "position {":
            section = "position"
            continue

        if line == "orientation {":
            section = "orientation"
            continue

        if line == "}":
            section = None
            continue

        match = re.match(r"([xyzw]):\s*(\S+)", line)

        if match is not None and section is not None:
            key = match.group(1)
            value = float(match.group(2))
            values[section][key] = value

    if name is None or "::" in name:
        return None

    position = values["position"]
    orientation = values["orientation"]

    qx = orientation.get("x", 0.0)
    qy = orientation.get("y", 0.0)
    qz = orientation.get("z", 0.0)
    qw = orientation.get("w", 0.0)

    if qx == 0.0 and qy == 0.0 and qz == 0.0 and qw == 0.0:
        qw = 1.0

    yaw = math.atan2(
        2.0 * (qw * qz + qx * qy),
        1.0 - 2.0 * (qy * qy + qz * qz)
    )

    return {
        "name": name,
        "x": position.get("x", 0.0),
        "y": position.get("y", 0.0),
        "z": position.get("z", 0.0),
        "yaw": yaw,
    }


def snapshot_poses(timeout=8.0):
    try:
        result = subprocess.run(
            [
                "gz",
                "topic",
                "-e",
                "-t",
                "/world/%s/pose/info" % WORLD_NAME,
                "-n",
                "1",
            ],
            capture_output=True,
            text=True,
            timeout=timeout
        )

    except subprocess.TimeoutExpired:
        return None, (
            "timed out waiting for /world/%s/pose/info "
            "(is the simulation running?)" % WORLD_NAME
        )

    except FileNotFoundError:
        return None, (
            "the 'gz' command was not found "
            "(source the Gazebo/ROS environment)"
        )

    if result.returncode != 0 or "pose" not in result.stdout:
        error_text = result.stderr.strip()[:120]
        return None, "no pose data received: " + error_text

    poses = parse_pose_info(result.stdout)

    if len(poses) == 0:
        return None, "pose message contained no models"

    return poses, None


# Determine whether an object is resting on the baby's face.
def horizontal_gap(spec, pose):
    dx = FACE[0] - pose["x"]
    dy = FACE[1] - pose["y"]

    if spec["kind"] == "sheet":
        # Rotate the face position into the blanket's local coordinate system.
        cosine = math.cos(-pose["yaw"])
        sine = math.sin(-pose["yaw"])

        local_x = dx * cosine - dy * sine
        local_y = dx * sine + dy * cosine

        over_x = abs(local_x) - spec["half_x"]
        over_y = abs(local_y) - spec["half_y"]

        if over_x < 0.0:
            over_x = 0.0

        if over_y < 0.0:
            over_y = 0.0

        return math.hypot(over_x, over_y)

    gap = math.hypot(dx, dy) - spec["radius"]

    if gap < 0.0:
        gap = 0.0

    return gap


def on_face(spec, pose):
    if horizontal_gap(spec, pose) > FACE_RADIUS - OVERLAP_MARGIN:
        return False

    underside = pose["z"] + spec["bottom"]

    if underside < HEAD_TOP - BOTTOM_BELOW_HEAD:
        return False

    if underside > HEAD_TOP + BOTTOM_ABOVE_HEAD:
        return False

    return True


def objects_on_face(poses):
    found = []

    for name, spec in CATALOG.items():
        if name not in poses:
            continue

        pose = poses[name]

        if on_face(spec, pose):
            distance = math.hypot(
                pose["x"] - FACE[0],
                pose["y"] - FACE[1]
            )

            found.append((distance, name, pose))

    found.sort(key=_first)

    result = []

    for distance, name, pose in found:
        result.append((name, pose))

    return result


def _first(item):
    return item[0]


def describe_poses(poses):
    lines = []

    for name, spec in CATALOG.items():
        if name not in poses:
            lines.append(f"  {name:<15} not found in the simulation")
            continue

        pose = poses[name]

        if on_face(spec, pose):
            verdict = "ON THE FACE"
        else:
            verdict = "no"

        lines.append(
            f"  {name:<15} at "
            f"({pose['x']:.2f}, {pose['y']:.2f}, {pose['z']:.3f})"
            f"   on face: {verdict}"
        )

    return lines


# Plan the sideways sweep used to move toys off the face.
def sweep_geometry(arm_scale, pitch, name, pose):
    spec = CATALOG[name]

    # Push away from the face centre.
    # The default direction is -y, toward the blanket's side.
    side = -1.0

    if pose["y"] - FACE[1] > 0.02:
        side = 1.0

    bottom = pose["z"] + spec["bottom"]
    paddle_bottom = bottom + PUSH_HEIGHT_FRACTION * spec["height"]

    distance_to_face = math.hypot(
        pose["x"] - FACE[0],
        pose["y"] - FACE[1]
    )

    if (
        distance_to_face < NEAR_HEAD
        and paddle_bottom < HEAD_TOP + HEAD_CLEARANCE
    ):
        paddle_bottom = HEAD_TOP + HEAD_CLEARANCE

    tip_z = paddle_bottom + finger_drop(arm_scale, pitch)

    # Calculate where the toy must end up to clear the baby's head.
    final_offset = FACE_RADIUS + spec["radius"] + FACE_CLEAR_MARGIN
    final_y = FACE[1] + side * final_offset

    if abs(final_y) > MAX_SIDE:
        final_y = side * MAX_SIDE

    behind = spec["radius"] + PADDLE_HALF
    start_y = pose["y"] - side * (behind + START_GAP)
    end_y = final_y - side * (behind + 0.005)

    # Ensure the paddle moves forward rather than backward.
    if (end_y - start_y) * side < 0.05:
        end_y = start_y + side * 0.05

    points = {}
    points["side"] = side
    points["start"] = (pose["x"], start_y, tip_z)
    points["end"] = (pose["x"], end_y, tip_z)
    points["hover"] = (pose["x"], start_y, tip_z + SWEEP_HOVER)
    points["hover_end"] = (pose["x"], end_y, tip_z + SWEEP_HOVER)
    points["final_y"] = final_y

    return points


def plan_sweep(arm, base, yaw, q_start, name, pose):
    last_problem = "no pitch candidates"

    for degrees in PITCH_CANDIDATES_DEG:
        pitch = math.radians(degrees)
        geometry = sweep_geometry(arm.scale, pitch, name, pose)

        b_hover = world_to_base(geometry["hover"], base, yaw)
        b_start = world_to_base(geometry["start"], base, yaw)
        b_end = world_to_base(geometry["end"], base, yaw)
        b_hover_end = world_to_base(geometry["hover_end"], base, yaw)

        q_hover = arm.ik(
            b_hover[0],
            b_hover[1],
            b_hover[2],
            pitch
        )

        if q_hover is None:
            last_problem = f"hover unreachable at {degrees} deg"
            continue

        descend = cartesian_path(
            arm,
            b_hover,
            b_start,
            pitch,
            PATH_STEPS
        )

        sweep = cartesian_path(
            arm,
            b_start,
            b_end,
            pitch,
            PATH_STEPS
        )

        lift = cartesian_path(
            arm,
            b_end,
            b_hover_end,
            pitch,
            PATH_STEPS
        )

        failed = None

        if descend is None:
            failed = "descend"
        elif sweep is None:
            failed = "sweep"
        elif lift is None:
            failed = "lift"

        if failed is not None:
            last_problem = f"{failed} unreachable at {degrees} deg"
            continue

        to_hover = joint_line(q_start, q_hover)
        to_home = joint_line(lift[-1], HOME)

        segments = [
            ("approach", to_hover),
            ("descent", descend),
            ("sweep", sweep),
            ("lift", lift),
            ("return home", to_home),
        ]

        conflict = None

        for label, path in segments:
            low = lowest_rail_conflict(arm, base, yaw, path)

            if low is not None:
                conflict = (
                    f"{label} drags a link over a rail "
                    f"at z={low:.2f} m"
                )
                break

        if conflict is not None:
            last_problem = f"{conflict} (pitch {degrees} deg)"
            continue

        plan = {
            "pitch": pitch,
            "geometry": geometry,
            "to_hover": timed(to_hover, T_HOVER),
            "descend": timed(descend, T_DESCEND),
            "sweep": timed(sweep, T_SWEEP),
            "lift": timed(lift, T_LIFT),
            "to_home": timed(to_home, T_HOME),
        }

        return plan, None

    return None, last_problem


def describe_sweep(plan):
    geometry = plan["geometry"]

    if geometry["side"] < 0:
        direction = "-y"
    else:
        direction = "+y"

    lines = [
        "sweep toward %s at tool pitch %.0f deg"
        % (direction, math.degrees(plan["pitch"])),
        "  paddle starts at (%.2f, %.2f, %.2f) and ends at (%.2f, %.2f, %.2f)"
        % (
            geometry["start"][0],
            geometry["start"][1],
            geometry["start"][2],
            geometry["end"][0],
            geometry["end"][1],
            geometry["end"][2],
        ),
        "  toy ends up around y = %.2f (face is at y = %.2f)"
        % (geometry["final_y"], FACE[1]),
    ]

    return lines


# ROS node for detecting and clearing objects from the baby's face.
class FaceClearer(BlanketRemover):
    def __init__(self, arm, base, yaw, grip_open, grip_close, require_vision):
        super().__init__(
            arm,
            base,
            yaw,
            grip_open,
            grip_close,
            name="face_clearer"
        )

        self.require_vision = require_vision
        self.still_counts = {}
        self.last_seen = {}
        self.watching = True

    def on_alert(self, msg):
        # The geometry watcher decides what to do; the alert is only logged.
        self.get_logger().info(
            "alert '%s' (camera face state: %s)"
            % (msg.data, self.face_status)
        )

    # Detection.
    def check_face(self):
        poses, problem = snapshot_poses()

        if poses is None:
            self.get_logger().warning(
                "cannot read object poses: %s" % problem
            )
            return []

        candidates = objects_on_face(poses)
        ready = []
        seen_now = {}

        for name, pose in candidates:
            seen_now[name] = pose
            previous = self.last_seen.get(name)
            still = False

            if previous is not None:
                current_position = (
                    pose["x"],
                    pose["y"],
                    pose["z"]
                )

                previous_position = (
                    previous["x"],
                    previous["y"],
                    previous["z"]
                )

                moved = math.dist(current_position, previous_position)
                still = moved < SETTLED_MOVE

            if still:
                self.still_counts[name] = self.still_counts.get(name, 0) + 1
            else:
                self.still_counts[name] = 0

            if self.still_counts[name] >= POLLS_NEEDED - 1:
                ready.append((name, pose))

        for name in list(self.still_counts.keys()):
            if name not in seen_now:
                self.still_counts[name] = 0

        self.last_seen = seen_now

        return ready

    def vision_agrees(self):
        return self.face_status == "covered"

    # Watch for objects resting on the baby's face.
    def watch_loop(self):
        self.get_logger().info(
            "watching for an object on the baby's face "
            "(poll every %.1f s)" % POLL_PERIOD
        )

        while self.watching:
            if not self.busy:
                ready = self.check_face()

                if len(ready) > 0:
                    name, pose = ready[0]
                    self.handle_object(name, pose)

            time.sleep(POLL_PERIOD)

    def handle_object(self, name, pose):
        self.get_logger().info(
            "'%s' is on the baby's face at (%.2f, %.2f, %.3f); camera says: %s"
            % (name, pose["x"], pose["y"], pose["z"], self.face_status)
        )

        if self.require_vision and not self.vision_agrees():
            self.get_logger().warning(
                "camera does not report a covered face; waiting (--require-vision)"
            )
            return

        for attempt in range(1, MAX_ATTEMPTS + 1):
            self.get_logger().info(
                "removal attempt %d of %d" % (attempt, MAX_ATTEMPTS)
            )

            if name == "blanket":
                self.remove_blanket(pose)
            else:
                self.remove_toy(name, pose)

            time.sleep(2.0)

            poses, problem = snapshot_poses()

            if poses is None:
                self.get_logger().warning(
                    "cannot verify the result: %s" % problem
                )
                return

            remaining = objects_on_face(poses)
            still_there = None

            for other_name, other_pose in remaining:
                if other_name == name:
                    still_there = other_pose

            if still_there is None:
                self.get_logger().info(
                    "'%s' is off the baby's face (camera now says: %s)"
                    % (name, self.face_status)
                )

                self.last_seen = {}
                self.still_counts = {}

                return

            pose = still_there

        self.get_logger().error(
            "'%s' is still on the face after %d attempts"
            % (name, MAX_ATTEMPTS)
        )

    def force_remove(self, name):
        if name not in CATALOG:
            known_names = ", ".join(CATALOG.keys())

            self.get_logger().error(
                "unknown object '%s'; known: %s" % (name, known_names)
            )
            return

        poses, problem = snapshot_poses()

        if poses is None:
            self.get_logger().error(
                "cannot read object poses: %s" % problem
            )
            return

        if name not in poses:
            self.get_logger().error(
                "'%s' was not found in the simulation" % name
            )
            return

        pose = poses[name]

        self.get_logger().info(
            "forcing removal of '%s' from (%.2f, %.2f, %.3f)"
            % (name, pose["x"], pose["y"], pose["z"])
        )

        if name == "blanket":
            self.remove_blanket(pose)
        else:
            self.remove_toy(name, pose)

    # Removal strategies.
    def remove_blanket(self, pose):
        offset = math.dist(
            (pose["x"], pose["y"], pose["z"]),
            BLANKET_REST
        )

        if offset > 0.04:
            self.get_logger().error(
                "the blanket is %.0f cm from the pose its routine was planned for; "
                "not moving the arm "
                "(restart the scene or adjust BLANKET_REST in blanket_remover.py)"
                % (offset * 100.0)
            )
            return

        self.run_routine()

    def remove_toy(self, name, pose):
        self.busy = True

        try:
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

            plan, problem = plan_sweep(
                self.arm,
                self.base,
                self.yaw,
                q_start,
                name,
                pose
            )

            if plan is None:
                self.get_logger().error(
                    "sweep plan failed, arm not moved: %s" % problem
                )
                return

            for line in describe_sweep(plan):
                self.get_logger().info(line)

            self.send_gripper(self.grip_close, wait=True)

            for step in ("to_hover", "descend", "sweep", "lift", "to_home"):
                if self.send_trajectory(plan[step]) is None:
                    self.get_logger().error(
                        "%s failed; stopping" % step
                    )
                    return

            self.send_gripper(self.grip_open, wait=False)
            self.get_logger().info("sweep finished")

        except Exception as error:
            self.get_logger().error("sweep error: %s" % error)

        finally:
            self.busy = False


# Command-line functions.
def run_detect():
    poses, problem = snapshot_poses()

    if poses is None:
        print("Could not read poses: " + problem)
        sys.exit(1)

    print("Objects (from /world/%s/pose/info):" % WORLD_NAME)

    for line in describe_poses(poses):
        print(line)

    missing = 0

    for name in CATALOG:
        if name not in poses:
            missing = missing + 1

    if missing == len(CATALOG):
        print("\nNone of the known names appeared. Models seen in the message:")

        names = sorted(poses.keys())
        print("  " + ", ".join(names[:25]))

    covering = objects_on_face(poses)

    if len(covering) == 0:
        print("\nNothing is on the baby's face.")

    else:
        names = []

        for name, pose in covering:
            names.append(name)

        print("\nOn the baby's face: " + ", ".join(names))


def typical_resting_poses():
    poses = {}

    poses["blanket"] = {
        "name": "blanket",
        "x": BLANKET_REST[0],
        "y": BLANKET_REST[1],
        "z": BLANKET_REST[2],
        "yaw": 0.0,
    }

    for name in ("red_ball", "yellow_block", "yellow_block_2", "teddy_bear"):
        spec = CATALOG[name]

        poses[name] = {
            "name": name,
            "x": FACE[0],
            "y": FACE[1] + 0.02,
            "z": HEAD_TOP - spec["bottom"],
            "yaw": 0.0,
        }

    return poses


def run_dry(arm, base, yaw):
    print(
        "Detection check "
        "(each object placed on the baby's head should be flagged):"
    )

    resting = typical_resting_poses()

    for line in describe_poses(resting):
        print(line)

    print("\nRemoval plans from the home pose:")

    failures = 0

    for name in CATALOG:
        pose = resting[name]

        if name == "blanket":
            plan, problem = plan_routine(arm, base, yaw, HOME)

            if plan is None:
                print("  %-15s PLAN FAILED: %s" % (name, problem))
                failures = failures + 1

            else:
                lines = describe_plan(plan, base, yaw, arm)

                print(
                    "  %-15s carry-and-toss OK, tool pitch %.0f deg"
                    % (name, math.degrees(plan["pitch"]))
                )

        else:
            plan, problem = plan_sweep(
                arm,
                base,
                yaw,
                HOME,
                name,
                pose
            )

            if plan is None:
                print("  %-15s PLAN FAILED: %s" % (name, problem))
                failures = failures + 1

            else:
                lines = describe_sweep(plan)

                print(
                    "  %-15s sweep OK, %s" % (name, lines[0])
                )

                print("                  %s" % lines[1].strip())

    if failures > 0:
        sys.exit(1)


def main():
    parser = argparse.ArgumentParser()

    # These defaults must match the arm_* defaults in launch/arm.launch.py.
    parser.add_argument("--arm-scale", type=float, default=4.0)
    parser.add_argument("--arm-x", type=float, default=1.32)
    parser.add_argument("--arm-y", type=float, default=0.0)
    parser.add_argument("--arm-z", type=float, default=1.16)
    parser.add_argument("--arm-yaw", type=float, default=0.0)

    parser.add_argument(
        "--detect",
        action="store_true",
        help="report what is on the face and exit"
    )

    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="plan every removal, no simulation needed"
    )

    parser.add_argument(
        "--once",
        action="store_true",
        help="check once, clear if needed, exit"
    )

    parser.add_argument(
        "--force",
        metavar="NAME",
        default=None,
        help="skip detection and remove this object from wherever it is (arm motion test)"
    )

    parser.add_argument(
        "--require-vision",
        action="store_true",
        help="only act when the camera also reports a covered face"
    )

    parser.add_argument("--grip-open", type=float, default=None)
    parser.add_argument("--grip-close", type=float, default=None)

    args, _ = parser.parse_known_args()

    if args.detect:
        run_detect()
        return

    arm = OMX(args.arm_scale)
    base = (args.arm_x, args.arm_y, args.arm_z)

    if args.dry_run:
        run_dry(arm, base, args.arm_yaw)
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

    node = FaceClearer(
        arm,
        base,
        args.arm_yaw,
        grip_open,
        grip_close,
        args.require_vision
    )

    threading.Thread(
        target=rclpy.spin,
        args=(node,),
        daemon=True
    ).start()

    try:
        print("Waiting for /arm/joint_states ...")

        while node.current_joints() is None:
            time.sleep(0.1)

        if args.force is not None:
            node.force_remove(args.force)

        elif args.once:
            ready = []

            for _ in range(POLLS_NEEDED + 1):
                ready = node.check_face()

                if len(ready) > 0:
                    break

                time.sleep(POLL_PERIOD)

            if len(ready) == 0:
                print("Nothing is resting on the baby's face.")

            else:
                node.handle_object(ready[0][0], ready[0][1])

        else:
            node.watch_loop()

    except KeyboardInterrupt:
        pass

    finally:
        node.watching = False
        node.stop_following()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()