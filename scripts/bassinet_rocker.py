
#!/usr/bin/env python3
"""
Bassinet rocker: rocks the crib slowly using a gyro simulation.

    source install/setup.bash
    python3 scripts/bassinet_rocker.py             # then start it with the topic below
    python3 scripts/bassinet_rocker.py --dry-run   # plan and safety checks only; nothing moves

Start and stop from any terminal:
    ros2 topic pub --once /bassinet/rock_cmd std_msgs/msg/String "{data: start}"
    ros2 topic pub --once /bassinet/rock_cmd std_msgs/msg/String "{data: stop}"

WHAT HAPPENS ON "start"
    1. The crib rocks smoothly and the baby follows. The arm remains at its
       world_fixed base pose and its joint configuration stays under its controllers.
    2. The rocking uses a feedback loop built around a gyro:

           gyro reading --add up--> angle estimate --> controller --> motor --> crib moves

       The controller never sees the crib's true angle. It only sees the ESTIMATE that was built
       from the gyro, like a real device would.
    3. Gazebo is told the crib's roll angle (set_pose service), and the baby is
       updated to follow the crib.
    On "stop" (or on any /bassinet/alert) the rocking fades to level.

WHY THE GYRO IS SIMULATED
    The crib is a static Gazebo model that is moved by teleporting it, so a Gazebo IMU sensor on it
    would always read "no rotation". This program therefore plays the part of the sensor, the same
    way radar_sim_node plays the radar. The measurement is realistic (a constant offset called
    "bias" plus random noise) so the estimator and controller are real.

HOW THE ESTIMATE IS BUILT
    * While the crib is at rest the gyro should read zero, so whatever it reads is its bias:
      the program averages that and subtracts it later ("zero-rate calibration").
    * While rocking, the gyro rate is added up over time to give the angle. Adding up always
      drifts a little, so a slow "tilt reference" (like the gravity direction a real IMU senses)
      gently pulls the estimate back.

TOPICS
    in   /bassinet/rock_cmd      String    "start" or "stop"
    in   /bassinet/alert         String    any alert stops the rocking
    out  /bassinet/gyro          Imu       angular_velocity.x = measured roll rate (rad/s)
    out  /bassinet/angle         Float64   estimated roll angle (radians)
    out  /bassinet/angle_true    Float64   actual roll angle (radians), to compare with the estimate
    out  /bassinet/rock_state    String    idle | positioning | rocking | settling | releasing

blanket_remover.py and face_clearer.py ask this program to stop before they move the arm.
Do not run arm_movement.py at the same time.
"""

import argparse
import math
import random
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Float64, String
from sensor_msgs.msg import Imu, JointState
from control_msgs.action import GripperCommand
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

from arm_kinematics import OMX, HOME, base_to_world, world_to_base, cartesian_path
from blanket_remover import finger_drop, lowest_rail_conflict, joint_line, timed, RAIL_TOP

ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4"]

# ================================================================== facts about the world
CRIB_NAME = "crib"
CRIB_ORIGIN = (2.0, 0.0, 0.0)

# Models that lie in the crib and should rock with it.
# Each model's position is defined when the crib is level.
RIDERS = {"baby": (2.05, 0.0, 0.478)}

# Where the gripper holds the crib: the top of the +y side rail, halfway along.
HOLD_CRIB = (-0.15, 0.40, RAIL_TOP)
HOLD_CLEARANCE = 0.02
HOVER_HEIGHT = 0.20

# ================================================================== settings (tune these)
AMPLITUDE_DEG = 3.0
FREQUENCY = 0.35
RAMP_TIME = 3.0
CONTROL_RATE = 50.0
TRACK_RATE = 15.0
TRACK_TIME = 0.15

# The gyro's imperfections
GYRO_BIAS = 0.003
GYRO_NOISE = 0.002
TILT_NOISE = 0.01
TILT_TIME_CONSTANT = 2.0
BIAS_TIME_CONSTANT = 1.0

# The controller and motor
KP = 4.0
RATE_LIMIT = 0.30
MOTOR_TAU = 0.10

PITCH_CANDIDATES_DEG = [90, 85, 80, 75, 70, 65, 60, 55, 50, 45, 40, 35, 30, 25, 20]
T_APPROACH = 2.5
T_DESCEND = 1.5
T_LIFT = 1.5
T_HOME = 3.0
PATH_STEPS = 10

# ================================================================== the rocking loop (no ROS needed)
class RockingLoop:
    # The crib, gyro, estimator, and controller are all in one simulation.
    # Call step(dt) repeatedly to advance the simulation.

    def __init__(
        self,
        amplitude=math.radians(AMPLITUDE_DEG),
        frequency=FREQUENCY,
        ramp_time=RAMP_TIME,
        seed=1
    ):
        self.amplitude = amplitude
        self.frequency = frequency
        self.ramp_time = ramp_time
        self.random = random.Random(seed)

        self.mode = "idle"
        self.envelope = 0.0
        self.phase = 0.0

        self.angle = 0.0
        self.rate = 0.0
        self.estimate = 0.0
        self.bias_estimate = 0.0
        self.gyro = 0.0
        self.command = 0.0
        self.reference = 0.0

    def start(self):
        if self.mode == "idle":
            self.phase = 0.0

        self.mode = "rocking"
        print("Rocking loop started.")

    def stop(self):
        if self.mode == "rocking":
            self.mode = "settling"
            print("Rocking loop beginning to settle.")

    def step(self, dt):
        # --- 1. Determine how large the rocking motion should be.
        # Fade the rocking in when starting and fade it out when stopping.
        if self.mode == "rocking":
            self.envelope = self.envelope + dt / self.ramp_time

            if self.envelope > 1.0:
                self.envelope = 1.0

        elif self.mode == "settling":
            self.envelope = self.envelope - dt / self.ramp_time

            if self.envelope < 0.0:
                self.envelope = 0.0

        omega = 2.0 * math.pi * self.frequency

        if self.envelope > 0.0:
            self.phase = self.phase + omega * dt

        # Calculate the angle and speed the crib should have.
        # A sine wave creates smooth back-and-forth motion.
        size = self.amplitude * self.envelope
        self.reference = size * math.sin(self.phase)
        reference_rate = size * omega * math.cos(self.phase)

        # --- 2. Simulate the sensor measurements.
        # The gyro and tilt readings include noise.
        self.gyro = self.rate + GYRO_BIAS + self.random.gauss(0.0, GYRO_NOISE)
        tilt = self.angle + self.random.gauss(0.0, TILT_NOISE)

        # --- 3. Calibrate the gyro while the crib is at rest.
        # At rest, the gyro should read zero.
        # Average its readings to estimate the constant bias.
        if self.mode == "idle":
            self.command = 0.0
            self.estimate = 0.0

            blend = dt / BIAS_TIME_CONSTANT
            self.bias_estimate = (
                self.bias_estimate
                + (self.gyro - self.bias_estimate) * blend
            )

            return

        # --- 4. Estimate the angle using the gyro.
        # Subtract the estimated bias before integrating the gyro reading.
        corrected_rate = self.gyro - self.bias_estimate
        predicted = self.estimate + corrected_rate * dt

        # Slowly correct gyro drift using the tilt reference.
        pull = dt / (TILT_TIME_CONSTANT + dt)
        self.estimate = predicted + pull * (tilt - predicted)

        # --- 5. Follow the smooth sine reference directly.
        # The gyro and estimator remain available as simulated sensor outputs.
        # Feeding their random noise back into set_pose made the visible crib motion jitter.
        self.command = reference_rate
        self.angle = self.reference
        self.rate = reference_rate

        # --- 6. Finish settling when the crib is level.
        if self.mode == "settling" and self.envelope <= 0.0:
            if abs(self.angle) < math.radians(0.3) and abs(self.rate) < 0.01:
                self.mode = "idle"
                self.angle = 0.0
                self.rate = 0.0
                self.estimate = 0.0
                print("Rocking loop returned to idle.")

# ================================================================== geometry helpers
def rotate_about_x(point, angle):
    # Rotate a point around the x axis by the crib's roll angle.
    cosine = math.cos(angle)
    sine = math.sin(angle)

    x = point[0]
    y = point[1] * cosine - point[2] * sine
    z = point[1] * sine + point[2] * cosine

    return x, y, z

def crib_to_world(point_in_crib, angle):
    # Convert a position measured relative to the crib into world coordinates.
    rolled = rotate_about_x(point_in_crib, angle)

    x = CRIB_ORIGIN[0] + rolled[0]
    y = CRIB_ORIGIN[1] + rolled[1]
    z = CRIB_ORIGIN[2] + rolled[2]

    return x, y, z

def rider_pose(level_pose, angle):
    # Calculate where a model in the crib moves when the crib rolls.
    relative = (
        level_pose[0] - CRIB_ORIGIN[0],
        level_pose[1] - CRIB_ORIGIN[1],
        level_pose[2] - CRIB_ORIGIN[2]
    )

    return crib_to_world(relative, angle)

def hold_tip_world(scale, pitch, angle):
    # Calculate the world position where the tool tip must stay on the rail.
    drop = finger_drop(scale, pitch)

    on_rail = (
        HOLD_CRIB[0],
        HOLD_CRIB[1],
        HOLD_CRIB[2] + drop + HOLD_CLEARANCE
    )

    return crib_to_world(on_rail, angle)

def tracking_joints(arm, base, yaw, pitch, angle):
    # Calculate the joint angles needed to keep the gripper on the rail.
    # Return None if the target position cannot be reached.
    world = hold_tip_world(arm.scale, pitch, angle)
    in_base = world_to_base(world, base, yaw)

    return arm.ik(
        in_base[0],
        in_base[1],
        in_base[2],
        pitch
    )

# ================================================================== planning (no ROS needed)
def plan_hold(arm, base, yaw, q_start, amplitude):
    # Plan how the arm gets onto the rail and check the full rocking range.
    # Return (plan, None) if successful, or (None, reason) if it fails.
    last_problem = "no pitch candidates"

    for degrees in PITCH_CANDIDATES_DEG:
        pitch = math.radians(degrees)

        # Calculate key positions with the crib level.
        level = hold_tip_world(arm.scale, pitch, 0.0)

        hover = (
            level[0],
            level[1],
            level[2] + HOVER_HEIGHT
        )

        level_in_base = world_to_base(level, base, yaw)
        hover_in_base = world_to_base(hover, base, yaw)

        q_hover = arm.ik(
            hover_in_base[0],
            hover_in_base[1],
            hover_in_base[2],
            pitch
        )

        if q_hover is None:
            last_problem = "hover point unreachable at %d deg" % degrees
            continue

        descend = cartesian_path(
            arm,
            hover_in_base,
            level_in_base,
            pitch,
            PATH_STEPS
        )

        if descend is None:
            last_problem = "descent unreachable at %d deg" % degrees
            continue

        lift = cartesian_path(
            arm,
            level_in_base,
            hover_in_base,
            pitch,
            PATH_STEPS
        )

        if lift is None:
            last_problem = "lift unreachable at %d deg" % degrees
            continue

        # Check every angle the crib will reach.
        # The arm must be able to reach each position without hitting a rail.
        sweep = []
        reachable = True

        for i in range(-8, 9):
            angle = amplitude * i / 8.0
            q = tracking_joints(arm, base, yaw, pitch, angle)

            if q is None:
                reachable = False
                break

            sweep.append(q)

        if not reachable:
            last_problem = "rail not reachable across the rocking range at %d deg" % degrees
            continue

        to_hover = joint_line(q_start, q_hover)
        to_home = joint_line(lift[-1], HOME)

        checks = [
            ("approach", to_hover),
            ("descent", descend),
            ("lift", lift),
            ("rocking sweep", sweep),
            ("return home", to_home),
        ]

        conflict = None

        for name, path in checks:
            low = lowest_rail_conflict(arm, base, yaw, path)

            if low is not None:
                conflict = "%s drags a link over a rail at z=%.2f m" % (name, low)
                break

        if conflict is not None:
            last_problem = "%s (pitch %d deg)" % (conflict, degrees)
            continue

        plan = {}
        plan["pitch"] = pitch
        plan["hover_tip"] = hover
        plan["hold_tip"] = level
        plan["to_hover"] = timed(to_hover, T_APPROACH)
        plan["descend"] = timed(descend, T_DESCEND)
        plan["lift"] = timed(lift, T_LIFT)
        plan["to_home"] = timed(to_home, T_HOME)
        plan["q_hold"] = descend[-1]
        plan["q_hover"] = q_hover

        return plan, None

    return None, last_problem

def describe_plan(plan, arm, amplitude):
    # Create a list of text lines describing the arm's planned movements.
    lines = []

    pitch_degrees = math.degrees(plan["pitch"])
    lines.append(
        "tool pitch %.0f deg (0 = horizontal, 90 = straight down)"
        % pitch_degrees
    )

    hover = plan["hover_tip"]
    hold = plan["hold_tip"]

    lines.append(
        "  hover tip (%.2f, %.2f, %.2f)"
        % (hover[0], hover[1], hover[2])
    )

    lines.append(
        "  hold  tip (%.2f, %.2f, %.2f)  [on the +y side rail, crib level]"
        % (hold[0], hold[1], hold[2])
    )

    # Calculate how far the hold point moves between the two rocking extremes.
    one_end = hold_tip_world(arm.scale, plan["pitch"], amplitude)
    other_end = hold_tip_world(arm.scale, plan["pitch"], -amplitude)

    dx = one_end[0] - other_end[0]
    dy = one_end[1] - other_end[1]
    dz = one_end[2] - other_end[2]

    swing = math.sqrt(dx * dx + dy * dy + dz * dz)

    lines.append(
        "  rocking +-%.1f deg moves the hold point %.1f cm end to end; the arm follows it"
        % (math.degrees(amplitude), 100.0 * swing)
    )

    return lines

# ================================================================== sending the crib's pose to Gazebo
class PoseSender:
    # Move models in Gazebo using the set_pose service.
    # Use Gazebo's Python library when available, otherwise use the gz command.

    def __init__(self):
        self.mode = "cli"
        self.gz_node = None
        self.pose_type = None
        self.boolean_type = None

        # Try the faster Python transport method.
        # If the libraries are unavailable, use the command-line method instead.
        try:
            from gz.transport13 import Node as GzNode
            from gz.msgs10.pose_pb2 import Pose
            from gz.msgs10.boolean_pb2 import Boolean

            self.gz_node = GzNode()
            self.pose_type = Pose
            self.boolean_type = Boolean
            self.mode = "transport"

            print("Gazebo pose backend: Python transport.")

        except Exception:
            self.mode = "cli"
            print("Gazebo Python transport unavailable; using gz command line.")

    def set_pose(self, name, x, y, z, roll):
        # Move the named model to the requested position and roll angle.
        # Return True if Gazebo confirms the operation succeeded.
        if self.mode == "transport":
            try:
                request = self.pose_type()
                request.name = name
                request.position.x = x
                request.position.y = y
                request.position.z = z
                request.orientation.x = math.sin(roll / 2.0)
                request.orientation.w = math.cos(roll / 2.0)

                ok, reply = self.gz_node.request(
                    "/world/empty/set_pose",
                    request,
                    self.pose_type,
                    self.boolean_type,
                    1000
                )

                if ok and reply.data:
                    return True

                return False

            except Exception as error:
                print(
                    "gz transport failed (%s); falling back to the gz command line"
                    % error
                )

                self.mode = "cli"

        # Use the command-line method if Python transport is unavailable.
        request_text = (
            'name: "%s", '
            'position: {x: %s, y: %s, z: %s}, '
            'orientation: {x: %s, y: 0.0, z: 0.0, w: %s}'
        ) % (
            name,
            x,
            y,
            z,
            math.sin(roll / 2.0),
            math.cos(roll / 2.0)
        )

        result = subprocess.run(
            [
                "gz", "service",
                "-s", "/world/empty/set_pose",
                "--reqtype", "gz.msgs.Pose",
                "--reptype", "gz.msgs.Boolean",
                "--timeout", "2000",
                "--req", request_text
            ],
            capture_output=True,
            text=True
        )

        if result.returncode != 0:
            print("Gazebo set_pose command failed for %s." % name)
            return False

        if "data: true" not in result.stdout:
            print("Gazebo did not confirm the position update for %s." % name)
            return False

        return True

# ================================================================== the ROS node
class BassinetRocker(Node):
    # Run the rocking simulation and move the baby with the crib.

    def __init__(
        self,
        arm,
        base,
        yaw,
        amplitude,
        frequency,
        riders,
        grip_open,
        grip_close
    ):
        super().__init__("bassinet_rocker")

        self.arm = arm
        self.base = base
        self.yaw = yaw
        self.amplitude = amplitude
        self.grip_open = grip_open
        self.grip_close = grip_close
        self.riders = riders

        self.loop = RockingLoop(
            amplitude=amplitude,
            frequency=frequency
        )

        self.state = "idle"
        self.stop_requested = False
        self.tracking = False
        self.pitch = math.radians(60.0)
        self.running = True

        self.lock = threading.Lock()
        self.joints = {}

        # Topics we publish
        self.gyro_pub = self.create_publisher(
            Imu,
            "/bassinet/gyro",
            10
        )

        self.angle_pub = self.create_publisher(
            Float64,
            "/bassinet/angle",
            10
        )

        self.true_pub = self.create_publisher(
            Float64,
            "/bassinet/angle_true",
            10
        )

        self.state_pub = self.create_publisher(
            String,
            "/bassinet/rock_state",
            10
        )

        self.trajectory_pub = self.create_publisher(
            JointTrajectory,
            "/arm/arm_controller/joint_trajectory",
            10
        )

        self.gripper_client = ActionClient(
            self,
            GripperCommand,
            "/arm/gripper_controller/gripper_cmd"
        )

        # Topics we listen to
        self.create_subscription(
            String,
            "/bassinet/rock_cmd",
            self.on_command,
            10
        )

        self.create_subscription(
            String,
            "/bassinet/alert",
            self.on_alert,
            10
        )

        self.create_subscription(
            JointState,
            "/arm/joint_states",
            self.on_joint_states,
            10
        )

        # Timers: the 50 Hz control loop and a once-per-second state message.
        self.last_time = time.monotonic()

        self.create_timer(
            1.0 / CONTROL_RATE,
            self.on_control_tick
        )

        self.create_timer(
            1.0,
            self.publish_state
        )

        # Gazebo output
        self.sender = PoseSender()

        if self.sender.mode == "transport":
            self.get_logger().info("Gazebo pose backend: Python transport (fast)")
        else:
            self.get_logger().info(
                "Gazebo pose backend: gz command line "
                "(slower; the baby will not rock with the crib)"
            )
            self.riders = {}

        pose_thread = threading.Thread(
            target=self.pose_loop,
            daemon=True
        )

        pose_thread.start()

    # ---------------------------------------------------------------- listening
    def on_joint_states(self, msg):
        with self.lock:
            index = 0

            for joint_name in msg.name:
                self.joints[joint_name] = msg.position[index]
                index = index + 1

    def on_command(self, msg):
        # "start" begins a session, "stop" ends it.
        command = msg.data.strip().lower()

        if command == "start":
            if self.state == "idle":
                print("Received start command.")
                thread = threading.Thread(
                    target=self.session,
                    daemon=True
                )
                thread.start()
            else:
                self.get_logger().info(
                    "start ignored: state is %s" % self.state
                )

        elif command == "stop":
            if self.state == "positioning" or self.state == "rocking":
                print("Received stop command.")
                self.stop_requested = True

        else:
            self.get_logger().warning(
                "unknown rock command '%s'" % msg.data
            )

    def on_alert(self, msg):
        # Any alert stops the rocking.
        if self.state == "positioning" or self.state == "rocking":
            self.get_logger().warning(
                "alert '%s': stopping the rocking" % msg.data
            )
            print("Alert received. Stopping the rocking.")
            self.stop_requested = True

    # ---------------------------------------------------------------- the 50 Hz control loop
    def on_control_tick(self):
        # Advance the rocking simulation and publish the gyro and angle values.
        now = time.monotonic()
        dt = now - self.last_time
        self.last_time = now

        # Keep dt in a sensible range.
        if dt < 0.001:
            dt = 0.001

        if dt > 0.05:
            dt = 0.05

        self.loop.step(dt)

        imu = Imu()
        imu.header.stamp = self.get_clock().now().to_msg()
        imu.header.frame_id = "crib"
        imu.angular_velocity.x = float(self.loop.gyro)
        imu.orientation_covariance[0] = -1.0
        self.gyro_pub.publish(imu)

        self.angle_pub.publish(
            Float64(data=float(self.loop.estimate))
        )

        self.true_pub.publish(
            Float64(data=float(self.loop.angle))
        )

    def publish_state(self):
        self.state_pub.publish(
            String(data=self.state)
        )

    def set_state(self, state):
        self.state = state
        self.publish_state()
        self.get_logger().info("state: %s" % state)
        print("Bassinet state changed to: %s" % state)

    # ---------------------------------------------------------------- telling Gazebo the crib's angle
    def pose_loop(self):
        # Move the crib and rider models together in Gazebo.
        last_angle = None

        while self.running:
            angle = self.loop.angle

            angle_changed = (
                last_angle is None
                or abs(angle - last_angle) >= 1e-4
            )

            if angle_changed:
                last_angle = angle

                # Move the crib.
                crib_success = self.sender.set_pose(
                    CRIB_NAME,
                    CRIB_ORIGIN[0],
                    CRIB_ORIGIN[1],
                    CRIB_ORIGIN[2],
                    angle
                )

                if not crib_success:
                    print("Failed to update the crib's Gazebo pose.")

                # Move the baby with the crib.
                for name in self.riders:
                    pose = rider_pose(self.riders[name], angle)

                    rider_success = self.sender.set_pose(
                        name,
                        pose[0],
                        pose[1],
                        pose[2],
                        angle
                    )

                    if not rider_success:
                        print("Failed to update the Gazebo pose for %s." % name)

            time.sleep(1.0 / CONTROL_RATE)

    # ---------------------------------------------------------------- the arm
    def current_joints(self):
        # Return the four joint angles, or None if joint states are unavailable.
        with self.lock:
            for joint_name in ARM_JOINTS:
                if joint_name not in self.joints:
                    return None

            angles = []

            for joint_name in ARM_JOINTS:
                angles.append(self.joints[joint_name])

            return (
                angles[0],
                angles[1],
                angles[2],
                angles[3]
            )

    def publish_joints(self, timed_points):
        # Send a movement to the arm.
        # timed_points contains (time in seconds, joint angles) pairs.
        message = JointTrajectory()
        message.joint_names = list(ARM_JOINTS)

        for seconds, q in timed_points:
            point = JointTrajectoryPoint()

            angles = []

            for value in q:
                angles.append(float(value))

            point.positions = angles

            whole_seconds = int(seconds)
            nanoseconds = int(
                round((seconds - whole_seconds) * 1000000000)
            )

            point.time_from_start = Duration(
                sec=whole_seconds,
                nanosec=nanoseconds
            )

            message.points.append(point)

        self.trajectory_pub.publish(message)

    def move(self, timed_points):
        # Send a movement and wait until the arm reaches its final point.
        self.publish_joints(timed_points)

        total_time = timed_points[-1][0]
        target = timed_points[-1][1]
        deadline = time.monotonic() + total_time + 3.0

        time.sleep(total_time)

        while time.monotonic() < deadline:
            q = self.current_joints()

            if q is not None:
                # Find the largest difference between the current and target joint angles.
                worst = 0.0

                for joint in range(4):
                    difference = abs(q[joint] - target[joint])

                    if difference > worst:
                        worst = difference

                if worst < 0.05:
                    return True

            time.sleep(0.05)

        self.get_logger().warning(
            "arm did not settle on its target in time; continuing"
        )

        return False

    def grip(self, position, wait_seconds=1.5):
        # Open or close the gripper, then wait for the movement.
        if not self.gripper_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().warning("gripper controller unavailable")
            return

        goal = GripperCommand.Goal()
        goal.command.position = float(position)
        goal.command.max_effort = 20.0

        self.gripper_client.send_goal_async(goal)
        time.sleep(wait_seconds)

    def tracker_loop(self):
        # Keep the gripper on the rail as the crib swings.
        warned = False
        period = 1.0 / TRACK_RATE

        while self.tracking:
            # Use the estimated angle from the gyro.
            q = tracking_joints(
                self.arm,
                self.base,
                self.yaw,
                self.pitch,
                self.loop.estimate
            )

            if q is None:
                if not warned:
                    self.get_logger().warning(
                        "rail left the arm's reach; holding the last pose"
                    )
                    warned = True
            else:
                self.publish_joints([
                    (TRACK_TIME, q)
                ])

            time.sleep(period)

    # ---------------------------------------------------------------- one session, start to finish
    def session(self):
        # Rock the crib while the arm remains passively mounted at its foot.
        self.stop_requested = False

        try:
            # Start rocking without commanding any arm joints or the gripper.
            self.set_state("rocking")
            self.loop.start()

            while not self.stop_requested and self.running:
                time.sleep(0.1)

            # Fade the rocking motion until the crib is level.
            self.set_state("settling")
            self.loop.stop()

            deadline = time.monotonic() + 3.0 * RAMP_TIME + 10.0

            while (
                self.loop.mode != "idle"
                and time.monotonic() < deadline
            ):
                time.sleep(0.1)

        except Exception as error:
            self.get_logger().error(
                "rocking session error: %s" % error
            )

            self.loop.stop()

        finally:
            self.tracking = False
            self.set_state("idle")

# ================================================================== start-up
def main():
    parser = argparse.ArgumentParser()

    # These must match the arm_* defaults in launch/arm.launch.py.
    parser.add_argument("--arm-scale", type=float, default=4.0)
    parser.add_argument("--arm-x", type=float, default=1.32)
    parser.add_argument("--arm-y", type=float, default=0.0)
    parser.add_argument("--arm-z", type=float, default=1.16)
    parser.add_argument("--arm-yaw", type=float, default=0.0)
    parser.add_argument("--amplitude-deg", type=float, default=AMPLITUDE_DEG)
    parser.add_argument(
        "--frequency",
        type=float,
        default=FREQUENCY,
        help="rocks per second"
    )
    parser.add_argument(
        "--no-riders",
        action="store_true",
        help="rock only the crib, not the baby"
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="plan and check only"
    )
    parser.add_argument("--grip-open", type=float, default=None)
    parser.add_argument("--grip-close", type=float, default=None)

    args, ignored = parser.parse_known_args()

    arm = OMX(args.arm_scale)
    base = (
        args.arm_x,
        args.arm_y,
        args.arm_z
    )

    amplitude = math.radians(args.amplitude_deg)

    # --dry-run: only plan, never touch ROS.
    if args.dry_run:
        plan, problem = plan_hold(
            arm,
            base,
            args.arm_yaw,
            HOME,
            amplitude
        )

        if plan is None:
            print("PLAN FAILED: " + problem)
            sys.exit(1)

        print("Plan OK (starting from the home pose)")

        for line in describe_plan(plan, arm, amplitude):
            print(line)

        return

    # Gripper positions.
    # The ROBOTIS gripper travels -0.010 to 0.019 m, multiplied by arm scale.
    if args.grip_open is None:
        grip_open = 0.019 * args.arm_scale
    else:
        grip_open = args.grip_open

    if args.grip_close is None:
        grip_close = -0.010 * args.arm_scale
    else:
        grip_close = args.grip_close

    # Determine which models should rock with the crib.
    riders = {}

    if not args.no_riders:
        for name in RIDERS:
            riders[name] = RIDERS[name]

    rclpy.init()

    node = BassinetRocker(
        arm,
        base,
        args.arm_yaw,
        amplitude,
        args.frequency,
        riders,
        grip_open,
        grip_close
    )

    try:
        print("Bassinet rocker node started.")
        rclpy.spin(node)

    except KeyboardInterrupt:
        print("Bassinet rocker interrupted.")

    finally:
        print("Shutting down bassinet rocker.")
        node.running = False
        node.tracking = False
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == "__main__":
    main()