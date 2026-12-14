"""
Mecanum wheel maths, free of ROS so it can be tested anywhere (see test/).

Wheel order everywhere: [front_left, front_right, rear_left, rear_right].
Robot frame (REP 103): x forward, y left, z up; wz positive = turning left.
Rollers form an X seen from above (the standard mecanum layout).
"""

import math

WHEELS = ["front_left", "front_right", "rear_left", "rear_right"]
WHEEL_JOINTS = [f"{wheel}_wheel_joint" for wheel in WHEELS]  # urdf/rover_core.xacro


def ideal_matrix(radius, lever):
    """
    The ideal motion matrix: robot motion (vx, vy, wz) per wheel speed (rad/s).

    3 rows (vx m/s, vy m/s, wz rad/s) by 4 columns (wheels), as nested lists.

    :param radius: wheel radius (m).
    :param lever: half wheelbase + half track width (m).
    """
    r, k = radius / 4, radius / (4 * lever)
    return [
        [r, r, r, r],
        [-r, r, r, -r],
        [-k, k, -k, k],
    ]


def mecanum_inverse_kinematics(vx, vy, wz, radius, lever):
    """Wheel speeds (rad/s) for a robot motion, with the ideal mecanum maths."""
    return [
        (vx - vy - lever * wz) / radius,
        (vx + vy + lever * wz) / radius,
        (vx + vy - lever * wz) / radius,
        (vx - vy + lever * wz) / radius,
    ]


def mecanum_forward_kinematics(wheels, radius, lever):
    """Robot motion (vx, vy, wz) from wheel speeds (rad/s): the inverse of the above."""
    return tuple(
        sum(m * w for m, w in zip(row, wheels)) for row in ideal_matrix(radius, lever)
    )


class Kinematics:
    """
    Wheel speeds <-> robot motion: ideal mecanum maths, or a measured motion matrix.

    The motion matrix (from `ros2 run rover motion_calibration`) holds how far the
    robot really moves per wheel turn on a given floor, slip included: 3 rows
    (vx m/s, vy m/s, wz rad/s) by 4 columns (wheels, rad/s). The wheel speeds for a
    wanted motion come from its pseudo-inverse: the smallest wheel speeds that come
    closest to it. A motion the floor barely allows (tiny singular value) would ask
    for huge wheel speeds, so those are capped at MAX_BOOST times the easiest one.
    """

    MAX_BOOST = 4.0

    def __init__(self, radius, lever, matrix=None):
        self.radius, self.lever = radius, lever
        self.matrix = self.inverse = None
        if matrix is not None and any(matrix):
            import numpy as np  # only needed for a measured matrix

            if len(matrix) != 12:
                raise ValueError(f"motion_matrix needs 12 numbers, got {len(matrix)}")
            self.matrix = np.array(matrix, dtype=float).reshape(3, 4)
            # Compare like with like: turn wz into the speed at the wheels (m/s).
            weight = np.diag([1.0, 1.0, lever])
            u, s, vt = np.linalg.svd(weight @ self.matrix, full_matrices=False)
            s = np.maximum(s, s.max() / self.MAX_BOOST)
            self.inverse = vt.T @ np.diag(1 / s) @ u.T @ weight

    @property
    def calibrated(self):
        """True when driving with a measured motion matrix."""
        return self.matrix is not None

    def wheels(self, vx, vy, wz):
        """Wheel speeds (rad/s) for a robot motion."""
        if self.matrix is None:
            return mecanum_inverse_kinematics(vx, vy, wz, self.radius, self.lever)
        return [float(w) for w in self.inverse @ (vx, vy, wz)]

    def motion(self, wheels):
        """Robot motion (vx, vy, wz) from wheel speeds; also works on angles."""
        if self.matrix is None:
            return mecanum_forward_kinematics(wheels, self.radius, self.lever)
        return tuple(float(v) for v in self.matrix @ wheels)


class WheelOdometry:
    """Integrates wheel rotations into a planar pose and body velocity."""

    def __init__(self):
        self.x = self.y = self.yaw = 0.0
        self.angles = [0.0] * 4  # rad, per wheel
        self.speeds = [0.0] * 4  # rad/s, per wheel
        self.twist = (0.0, 0.0, 0.0)  # vx, vy, wz in the robot frame

    def update(self, turned, dt, kinematics):
        """
        Add one step.

        :param turned: how far each wheel turned (rad), in wheel order.
        :param dt: duration of the step (s), > 0.
        :param kinematics: a Kinematics, to turn wheel rotations into motion.
        """
        self.angles = [a + t for a, t in zip(self.angles, turned)]
        self.speeds = [t / dt for t in turned]
        dx, dy, dyaw = kinematics.motion(turned)
        heading = self.yaw + dyaw / 2  # midpoint: exact enough for small steps
        self.x += dx * math.cos(heading) - dy * math.sin(heading)
        self.y += dx * math.sin(heading) + dy * math.cos(heading)
        self.yaw = math.atan2(math.sin(self.yaw + dyaw), math.cos(self.yaw + dyaw))
        self.twist = (dx / dt, dy / dt, dyaw / dt)


def normalise(wheels, max_speed):
    """
    Wheel speeds (rad/s) as outputs in [-1, 1] of max_speed.

    If any wheel would need more than max_speed, all are scaled down together, so
    the robot still moves in the commanded direction, only slower. Scaling them
    one by one would bend a strafe into a curve.
    """
    scale = max(max_speed, max(abs(w) for w in wheels))
    return [w / scale for w in wheels]
