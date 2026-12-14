#!/usr/bin/env python3
"""
Measure how the robot really moves on this floor, and calibrate the driving for it.

Drives four wheel patterns, each both ways, for a few seconds: forward, sideways,
rotate, and the "twist" pattern that ideally goes nowhere. For each run it compares
  - the wheel speeds from the encoders,
  - the motion the wheel odometry would report (ideal mecanum maths), and
  - the motion the LiDAR odometry sees (the truth, slip included).
From the eight runs it fits the motion matrix (robot motion per wheel speed on this
floor), shows how much better it explains the LiDAR than the ideal maths, and can
write it to motor_driver_config.yaml. The motor driver then drives with it and uses
it for the wheel odometry. Afterwards it can check the result by driving with it.

Run on the Jetson with the robot on the floor to calibrate, ~0.7 m free all round,
the hardware launch running (LiDAR odometry) and the motor driver pane stopped:
    ros2 run rover motion_calibration
"""

import math
import sys
import time

import numpy as np

WHEEL_SPEED = 3.5  # rad/s per wheel in a calibration run (~0.17 m/s forward)
RUN_S = 3.0  # length of one run
SETTLE_S = 0.8  # start of each run left out: the wheels are still speeding up
PAUSE_S = 1.0  # standing still between runs
PATTERNS = [  # [front_left, front_right, rear_left, rear_right]
    ("forward", [1, 1, 1, 1]),
    ("left", [-1, 1, 1, -1]),
    ("turn left", [-1, 1, -1, 1]),
    ("twist", [1, 1, -1, -1]),  # ideally no motion: shows what the floor does
]
CHECKS = [  # (name, vx m/s, vy m/s, wz rad/s), driven with the new matrix
    ("forward", 0.15, 0.0, 0.0),
    ("back", -0.15, 0.0, 0.0),
    ("left", 0.0, 0.15, 0.0),
    ("right", 0.0, -0.15, 0.0),
    ("turn left", 0.0, 0.0, 0.6),
    ("turn right", 0.0, 0.0, -0.6),
]
AXES = ["vx", "vy", "wz"]


def fmt(values, width=6, digits=2):
    """Numbers in fixed-width columns."""
    return " ".join(f"{v:+{width}.{digits}f}" for v in values)


class Recorder:
    """Collects encoder reports and LiDAR odometry, stamped on one clock."""

    def __init__(self, params):
        self.params = params
        self.encoders = []  # (arrival, uno stamp, session, wheel angles rad)
        self.laser = []  # (arrival, x, y, yaw)
        per_count = 2 * math.pi / params["encoder_counts_per_rev"]
        self.scale = [
            per_count * e * w
            for e, w in zip(params["encoder_sign"], params["wheel_sign"])
        ]

    def on_encoders(self, counts, status, session, stamp):
        mine = [counts[m - 1] for m in self.params["uno_motors"]]
        angles = [c * s for c, s in zip(mine, self.scale)]
        self.encoders.append((time.monotonic(), stamp, session, angles))

    def on_laser(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        p = msg.pose.pose.position
        self.laser.append((time.monotonic(), p.x, p.y, yaw))

    def wheel_speeds(self, start, end):
        """Mean wheel speeds (rad/s) between two arrival times, or None."""
        window = [e for e in self.encoders if start <= e[0] <= end]
        if len(window) < 3 or window[0][2] != window[-1][2]:
            return None
        dt = window[-1][1] - window[0][1]
        if dt <= 0:
            return None
        return np.subtract(window[-1][3], window[0][3]) / dt

    def body_motion(self, start, end):
        """Mean (vx, vy, wz) in the robot's own frame from the LiDAR, or None."""
        window = [s for s in self.laser if start <= s[0] <= end]
        if len(window) < 5:
            return None
        dx = dy = dyaw = 0.0
        for (_, x0, y0, a0), (_, x1, y1, a1) in zip(window, window[1:]):
            step = math.atan2(math.sin(a1 - a0), math.cos(a1 - a0))
            heading = a0 + step / 2
            ex, ey = x1 - x0, y1 - y0
            dx += ex * math.cos(heading) + ey * math.sin(heading)
            dy += -ex * math.sin(heading) + ey * math.cos(heading)
            dyaw += step
        dt = window[-1][0] - window[0][0]
        return np.array([dx, dy, dyaw]) / dt


def load_params():
    """motor_driver_config.yaml values, plus the defaults this tool needs."""
    import yaml

    from rover.wheel_calibration import config_path

    path = config_path()
    params = yaml.safe_load(open(path))["/**"]["ros__parameters"]
    params.setdefault("encoder_counts_per_rev", 1980.0)
    params.setdefault("encoder_sign", [1, 1, 1, 1])
    params.setdefault("wheel_sign", [1, 1, 1, 1])
    return path, params


def main():
    """Entry point."""
    import rclpy
    from nav_msgs.msg import Odometry

    from rover.mecanum import Kinematics, ideal_matrix, normalise
    from rover.uno_link import UnoLink
    from rover.wheel_calibration import Log, ask, write_config

    topic = sys.argv[1] if len(sys.argv) > 1 else "/odom_rf2o"
    path, params = load_params()
    top = params["max_wheel_speed"]
    lever = params["half_wheelbase"] + params["half_track"]
    ideal = np.array(ideal_matrix(params["wheel_radius"], lever))

    rclpy.init()
    node = rclpy.create_node("motion_calibration")
    rec = Recorder(params)
    node.create_subscription(Odometry, topic, rec.on_laser, 20)
    uno = UnoLink(params["uno_port"], Log(), rec.on_encoders)

    def drive(wheels, seconds):
        """Send wheel speeds (rad/s, driver order) for a while, recording."""
        motors = [0.0] * 4
        for speed, sign, motor in zip(wheels, params["wheel_sign"], params["uno_motors"]):
            motors[motor - 1] = max(-1.0, min(1.0, speed / top)) * sign
        end = time.monotonic() + seconds
        next_send = 0.0
        while time.monotonic() < end:
            now = time.monotonic()
            if now >= next_send:
                uno.send(motors)
                next_send = now + 0.05
            rclpy.spin_once(node, timeout_sec=0.01)

    def measure(wheels):
        """Drive one run; return (wheel speeds, LiDAR motion) of its steady part."""
        start = time.monotonic()
        drive(wheels, RUN_S)
        end = time.monotonic()
        drive([0.0] * 4, PAUSE_S)
        return (
            rec.wheel_speeds(start + SETTLE_S, end),
            rec.body_motion(start + SETTLE_S, end),
        )

    print(__doc__.split("Run on")[0])
    print(f"LiDAR odometry from {topic}, settings from {path}\n")
    try:
        input("Robot on the floor, ~0.7 m free all round? Press Enter to start. ")
        print("Connecting to the UNO and waiting for LiDAR odometry ...")
        drive([0.0] * 4, 3.0)
        if not uno.ready:
            print("The UNO does not answer. Is the motor driver still running? Stop it first.")
            return 1
        if len(rec.laser) < 10:
            print(f"No LiDAR odometry on {topic}. Is hardware.launch.py running?")
            return 1

        wheel_rows, laser_rows, names = [], [], []
        print(
            f"\n{'run':<16} {'wheels FL FR RL RR (rad/s)':<28}"
            f"{'wheel odom vx vy wz':<22}{'LiDAR vx vy wz':<22}"
        )
        for name, pattern in PATTERNS:
            for way, label in ((1, ""), (-1, " (back)")):
                wheels, laser = measure([way * WHEEL_SPEED * p for p in pattern])
                if wheels is None or laser is None:
                    print(f"{name + label:<16} no data (encoders or LiDAR silent)")
                    continue
                wheel_odom = ideal @ wheels
                print(
                    f"{name + label:<16} {fmt(wheels, 5, 1):<28}"
                    f"{fmt(wheel_odom):<22}{fmt(laser):<22}"
                )
                wheel_rows.append(wheels)
                laser_rows.append(laser)
                names.append(name + label)
    except KeyboardInterrupt:
        print("\nStopped.")
        return 1
    finally:
        drive([0.0] * 4, 0.3)

    if len(wheel_rows) < 8:
        print("\nSome runs have no data, so nothing was fitted. Try again.")
        return 1

    W, V = np.array(wheel_rows), np.array(laser_rows)
    fitted = np.linalg.lstsq(W, V, rcond=None)[0].T  # 3 x 4: V = W @ fitted.T

    # How well do the wheel odometry models explain what the LiDAR saw?
    weight = np.array([1.0, 1.0, lever])  # wz as speed at the wheels (m/s)

    def error(matrix):
        return np.sqrt(np.mean(((W @ matrix.T - V) * weight) ** 2, axis=0))

    print("\nWheel odometry error against the LiDAR (RMS, m/s at the wheels):")
    print(f"  {'':14} {'vx':>6} {'vy':>6} {'wz':>6}")
    print(f"  {'ideal maths':14} {fmt(error(ideal), 6, 3)}")
    print(f"  {'calibrated':14} {fmt(error(fitted), 6, 3)}")

    print("\nHow much of the ideal motion this floor gives:")
    for row, axis, label in ((0, "vx", "forward"), (1, "vy", "sideways"), (2, "wz", "turning")):
        pattern = np.array(PATTERNS[row][1], dtype=float)
        share = (fitted[row] @ pattern) / (ideal[row] @ pattern)
        print(f"  {label:<9} {share:5.0%}")
        if row == 1 and share < 0.4:
            print(
                "     Sideways is weak: on carpet the rollers may not grip, or the\n"
                "     wheels are swapped (seen from above, the rollers touching the\n"
                "     floor must form an X; mirror them left <-> right if they form an O)."
            )
    forward = V[0]
    drift = math.degrees(math.atan2(forward[1], forward[0]))
    if abs(drift) > 10:
        print(
            f"\n  Note: 'forward' went {drift:+.0f} deg off straight according to the LiDAR."
            "\n  If the robot really drove straight, the LiDAR mounting yaw is off."
        )

    values = [f"{v:.5f}" for v in fitted.flatten()]
    print("\nmotion_matrix (rows vx, vy, wz; columns FL, FR, RL, RR):")
    for row, axis in enumerate(AXES):
        print(f"  {axis}: {fmt(fitted[row], 8, 5)}   ideal {fmt(ideal[row], 8, 5)}")

    if ask(f"\nWrite motion_matrix to {path}? (y/n) ", ["y", "n"]) != "y":
        return 0
    write_config(path, {"motion_matrix": values})
    print("Written. Restart the motor driver to use it.")

    if ask("\nCheck it now by driving with the new calibration? (y/n) ", ["y", "n"]) != "y":
        return 0
    kinematics = Kinematics(params["wheel_radius"], lever, [float(v) for v in values])
    print(f"\n{'check':<12}{'wanted vx vy wz':<22}{'LiDAR vx vy wz':<22}{'calibrated wheel odom'}")
    try:
        for name, *want in CHECKS:
            outputs = normalise(kinematics.wheels(*want), top)
            wheels, laser = measure([o * top for o in outputs])
            if wheels is None or laser is None:
                print(f"{name:<12}no data")
                continue
            print(f"{name:<12}{fmt(want):<22}{fmt(laser):<22}{fmt(kinematics.motion(wheels))}")
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        drive([0.0] * 4, 0.3)
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
