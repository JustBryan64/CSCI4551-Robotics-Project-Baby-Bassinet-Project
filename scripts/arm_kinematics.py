"""
Forward and inverse kinematics for the OpenMANIPULATOR-X (joints 1-4).

The two-link solution here follows the same geometry as published
OpenMANIPULATOR-X IK examples (MOGI-ROS Week-11-12-Robot-arms, Apache 2.0),
but is an independent implementation that handles the scale factor, joint
limits and world to base transforms used by this project.
"""
import math

LIMITS = {
    1: (-math.pi, math.pi),
    2: (-1.5, 1.5),
    3: (-1.5, 1.4),
    4: (-1.7, 1.97),
}
HOME = (0.0, 0.0, 0.0, 0.0)


class OMX:
    def __init__(self, scale=4.0):
        s = scale
        self.scale = s
        self.x0 = 0.012 * s # joint1 axis offset from the base origin (fixed, does not rotate)
        self.z0 = 0.0595 * s # shoulder height above the base
        self.L1 = math.hypot(0.024, 0.128) * s # upper arm (joint2 -> joint3)
        self.a1 = math.atan2(0.024, 0.128) # upper arm tilt from vertical at q2=0
        self.L2 = 0.124 * s # forearm (joint3 -> joint4)
        self.L3 = 0.126 * s # joint4 -> tool tip
        self.max_reach = self.L1 + self.L2 + self.L3

    # Forward Kinematics
    def fk(self, q1, q2, q3, q4):
        p1 = self.a1 + q2 # upper arm angle from vertical
        p2 = math.pi / 2 + q2 + q3 # forearm angle from vertical
        p3 = p2 + q4 # tool angle from vertical

        r = self.L1 * math.sin(p1) + self.L2 * math.sin(p2) + self.L3 * math.sin(p3)
        z = self.z0 + self.L1 * math.cos(p1) + self.L2 * math.cos(p2) + self.L3 * math.cos(p3)
        
        return self.x0 + r * math.cos(q1), r * math.sin(q1), z, q2 + q3 + q4

    # Inverse Kinematics
    def ik(self, x, y, z, pitch, elbow_up=True):

        x -= self.x0
        q1 = math.atan2(y, x)
        r = math.hypot(x, y)

        rw = r - self.L3 * math.cos(pitch)
        zw = z + self.L3 * math.sin(pitch) - self.z0

        c = (rw * rw + zw * zw - self.L1 ** 2 - self.L2 ** 2) / (2 * self.L1 * self.L2)
        
        if abs(c) > 1.0:
            return None

        if elbow_up:
            direction = 1
        else:
            direction = -1

        delta = math.acos(c) * direction
        phi = math.atan2(rw, zw) 
        p1 = phi - math.atan2(self.L2 * math.sin(delta), self.L1 + self.L2 * math.cos(delta))
        p2 = p1 + delta

        q2 = p1 - self.a1
        q3 = p2 - math.pi / 2 - q2
        q4 = pitch - q2 - q3
        q = (q1, q2, q3, q4)
        
        for i, v in enumerate(q, start=1):
            lo, hi = LIMITS[i]
            if not lo - 1e-9 <= v <= hi + 1e-9:
                return None
            
        return q

    def ik_any_pitch(self, x, y, z, preferred=math.pi / 2, span=math.radians(90), step=math.radians(5)):
        n = int(span / step)

        for k in range(n + 1):
            if k == 0:
                signs = (1,)
            else:
                signs = (1, -1)

            for sign in signs:
                pitch = preferred + sign * k * step
                q = self.ik(x, y, z, pitch)
                if q is not None:
                    return q, pitch
    
        return None, None

# Frames
def world_to_base(pt, base_xyz, base_yaw):
    dx, dy, dz = pt[0] - base_xyz[0], pt[1] - base_xyz[1], pt[2] - base_xyz[2]
    c, s = math.cos(-base_yaw), math.sin(-base_yaw)

    return dx * c - dy * s, dx * s + dy * c, dz

def base_to_world(pt, base_xyz, base_yaw):
    c, s = math.cos(base_yaw), math.sin(base_yaw)

    return (base_xyz[0] + pt[0] * c - pt[1] * s,
            base_xyz[1] + pt[0] * s + pt[1] * c,
            base_xyz[2] + pt[2])

# Path planning
def cartesian_path(arm, p0, p1, pitch, steps=10):
    out = []

    for i in range(1, steps + 1):
        t = i / steps
        pt = []
        for a, b in zip(p0, p1):
            pt.append(a + (b - a) * t)
        pt = tuple(pt)

        q = arm.ik(*pt, pitch)

        if q is None:
            return None
        out.append(q)

    return out

def unwrap_joint1(q_prev, q_new):
    d = (q_new[0] - q_prev[0] + math.pi) % (2 * math.pi) - math.pi

    return (q_prev[0] + d,) + tuple(q_new[1:])

# Tests
def _chain_fk(q, s):
    def T(x, y, z):
        return [[1, 0, 0, x], [0, 1, 0, y], [0, 0, 1, z], [0, 0, 0, 1]]

    def Rz(a):
        c, si = math.cos(a), math.sin(a)

        return [[c, -si, 0, 0], [si, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]

    def Ry(a):
        c, si = math.cos(a), math.sin(a)

        return [[c, 0, si, 0], [0, 1, 0, 0], [-si, 0, c, 0], [0, 0, 0, 1]]

    def mul(A, B):
        result = []

        for i in range(4):
            row = []
            for j in range(4):
                total = 0
                for k in range(4):
                    total += A[i][k] * B[k][j]
                row.append(total)
            result.append(row)
        return result

    M = T(0.012 * s, 0, 0)

    for step in (Rz(q[0]), T(0, 0, 0.0595 * s), Ry(q[1]), T(0.024 * s, 0, 0.128 * s),
                 Ry(q[2]), T(0.124 * s, 0, 0), Ry(q[3]), T(0.126 * s, 0, 0)):
        M = mul(M, step)

    return M[0][3], M[1][3], M[2][3]

if __name__ == '__main__':
    import random
    random.seed(1)

    for scale in (1.0, 4.0):
        arm = OMX(scale)
        worst_fk = 0.0
        worst_ik = 0.0
        solved = 0

        for test_number in range(3000):
            q_values = []

            for joint_number in range(1, 5):
                lower_limit = LIMITS[joint_number][0]
                upper_limit = LIMITS[joint_number][1]

                if joint_number > 1:
                    minimum_angle = lower_limit * 0.8
                    maximum_angle = upper_limit * 0.8

                    random_angle = random.uniform(minimum_angle, maximum_angle)

                else:
                    random_angle = random.uniform(-3, 3)

                q_values.append(random_angle)

            q = tuple(q_values)
            x, y, z, psi = arm.fk(*q)
            chain_position = _chain_fk(q, scale)
            fk_position = (x, y, z)
            fk_error = math.dist(fk_position, chain_position)

            if fk_error > worst_fk:
                worst_fk = fk_error

            solution = arm.ik(x, y, z, psi)

            if solution is None:
                solution = arm.ik(x, y, z, psi, elbow_up=False)

            if solution is None:
                continue

            solved = solved + 1
            calculated_position = arm.fk(*solution)
            ik_position = (
                calculated_position[0],
                calculated_position[1],
                calculated_position[2]
            )

            ik_error = math.dist(fk_position, ik_position)

            if ik_error > worst_ik:
                worst_ik = ik_error

        print(
            f"Scale {scale}: "
            f"Closed-form FK vs URDF transform chain: {worst_fk:.1e} m | "
            f"IK round trip ({solved} solved): {worst_ik:.1e} m"
        )

    arm = OMX(4.0)
    base = (0.8, -0.5, 1.16)
    yaw = 0.0
    home_position = arm.fk(*HOME)
    home_xyz = (
        home_position[0],
        home_position[1],
        home_position[2]
    )

    world_home_position = base_to_world(home_xyz, base, yaw)
    rounded_home_position = []

    for value in world_home_position:
        rounded_value = round(value, 3)
        rounded_home_position.append(rounded_value)

    print('Home tip (world):', tuple(rounded_home_position))
    target_positions = {
        'old rail pose': (2.01, -0.5, 1.06),
        'mattress item': (1.7, 0.0, 0.55),
        'floor block': (1.15, -0.72, 0.13),
        'floor ball': (1.0, -1.05, 0.15)
    }

    for name, position in target_positions.items():
        base_position = world_to_base(position, base, yaw)
        q, pitch = arm.ik_any_pitch(
            base_position[0],
            base_position[1],
            base_position[2]
        )

        if q is None:
            print(f'{name:14s} {position} -> None')

        else:
            rounded_angles = []

            for angle in q:
                rounded_angle = round(angle, 2)
                rounded_angles.append(rounded_angle)

            pitch_degrees = math.degrees(pitch)
            rounded_pitch = round(pitch_degrees)

            print(
                f'{name:14s} {position} -> '
                f'q={tuple(rounded_angles)} '
                f'pitch={rounded_pitch} deg'
            )
