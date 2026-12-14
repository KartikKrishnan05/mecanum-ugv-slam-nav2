#!/usr/bin/env python3
"""
Drive a fixed set of short moves and report how well the robot follows them.

For each move (forward, back, strafe left/right, diagonals, turns) it publishes a
velocity on cmd_vel, the teleop input of twist_mux, for a few seconds, and measures
from odometry
  - speed:   how much of the commanded speed the robot reached,
  - heading: how far a straight move direction was off (deg). A strafe that
             drifts forward or back shows here,
  - turned:  how much the robot rotated during a straight move (deg per metre). A
             strafe that swings round shows here: the classic sign of uneven wheel
             loads, e.g. a heavy battery off-centre.

It drives through the whole normal chain (twist_mux, then the motor driver or the
simulated controller), so it tests what Nav2 and teleop use.

Odometry: in simulation /odom is Gazebo's ground truth. On the robot use
/odom_rf2o (LiDAR only, sees wheel slip) rather than /odom (fused with the
wheels, which cannot see slip):
    ros2 run rover drive_test                              # simulation
    ros2 run rover drive_test --ros-args -p odom_topic:=/odom_rf2o   # robot

Give it about 1 m of free space all round. Ctrl-C stops the robot.
Parameters: speed (m/s, default 0.15), turn_speed (rad/s, 0.6), move_time (s, 3).
"""

import math
import sys
import time

TOLERANCE = {  # pass limits for the summary
    "speed": 0.75,  # reached at least this share of the commanded speed
    "heading": 10.0,  # deg off the commanded direction, at most
    "turned": 15.0,  # deg of rotation per metre of straight move, at most
}
SETTLE_S = 0.7  # start of each move left out: the wheels are speeding up


def moves(speed, turn_speed):
    """The test moves: (name, vx, vy, wz)."""
    diagonal = speed / math.sqrt(2)
    return [
        ("forward", speed, 0.0, 0.0),
        ("back", -speed, 0.0, 0.0),
        ("strafe left", 0.0, speed, 0.0),
        ("strafe right", 0.0, -speed, 0.0),
        ("diagonal fwd-left", diagonal, diagonal, 0.0),
        ("diagonal back-right", -diagonal, -diagonal, 0.0),
        ("turn left", 0.0, 0.0, turn_speed),
        ("turn right", 0.0, 0.0, -turn_speed),
    ]


def wrap(angle):
    """Angle in (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def analyse(start, end, command):
    """
    Compare a move with its command.

    :param start: (t, x, y, yaw) from odometry at the start of the steady part.
    :param end: the same at its end.
    :param command: (vx, vy, wz) commanded, in the robot frame.
    :return: dict with the measured robot-frame velocity "v" (vx, vy, wz) and
        "speed" (share reached), plus "heading" (deg off) and "turned"
        (deg per m) for straight moves.
    """
    t0, x0, y0, yaw0 = start
    t1, x1, y1, yaw1 = end
    dt = t1 - t0
    turned = wrap(yaw1 - yaw0)
    # Displacement in the robot frame at the start of the move.
    dx, dy = x1 - x0, y1 - y0
    fx = dx * math.cos(yaw0) + dy * math.sin(yaw0)
    fy = -dx * math.sin(yaw0) + dy * math.cos(yaw0)
    result = {"v": (fx / dt, fy / dt, turned / dt)}

    vx, vy, wz = command
    linear = math.hypot(vx, vy)
    if linear > 0:
        distance = math.hypot(fx, fy)
        result["speed"] = distance / dt / linear
        result["heading"] = (
            math.degrees(wrap(math.atan2(fy, fx) - math.atan2(vy, vx)))
            if distance > 0.01
            else float("nan")
        )
        result["turned"] = math.degrees(turned) / max(distance, 0.05)
    else:
        result["speed"] = (turned / dt) / wz
    return result


def verdict(result):
    """Names of the checks a move failed."""
    failed = []
    if not result["speed"] >= TOLERANCE["speed"]:  # also catches nan
        failed.append("speed")
    if "heading" in result:
        if not abs(result["heading"]) <= TOLERANCE["heading"]:
            failed.append("heading")
        if not abs(result["turned"]) <= TOLERANCE["turned"]:
            failed.append("turned")
    return failed


def main():
    """Entry point."""
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry

    rclpy.init()
    node = rclpy.create_node("drive_test")
    speed = node.declare_parameter("speed", 0.15).value
    turn_speed = node.declare_parameter("turn_speed", 0.6).value
    move_time = node.declare_parameter("move_time", 3.0).value
    topic = node.declare_parameter("odom_topic", "/odom").value

    poses = []  # (stamp s, x, y, yaw)

    def on_odom(msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        poses.append((stamp, msg.pose.pose.position.x, msg.pose.pose.position.y, yaw))

    node.create_subscription(Odometry, topic, on_odom, 50)
    pub = node.create_publisher(Twist, "cmd_vel", 10)

    def drive(vx, vy, wz, seconds):
        """Publish a velocity at 20 Hz for a while (wall-clock seconds)."""
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = vx, vy, wz
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.05)

    def spin_for(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

    print(__doc__.split("Odometry:")[0])
    deadline = time.monotonic() + 10.0  # discovery can take a few seconds
    while len(poses) < 5 and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    spin_for(0.5)  # and let the publishers find twist_mux
    if len(poses) < 5:
        print(f"No odometry on {topic}. Is the robot (or simulation) running?")
        return 1

    results = []
    header = f"{'move':<20}{'speed':>7}{'heading':>9}{'turned':>9}   measured vx vy wz"
    try:
        print(header)
        for name, vx, vy, wz in moves(speed, turn_speed):
            drive(vx, vy, wz, SETTLE_S)
            first = len(poses)
            drive(vx, vy, wz, move_time - SETTLE_S)
            window = poses[first:]
            drive(0.0, 0.0, 0.0, 0.3)
            spin_for(1.0)  # let it stop before the next move
            if len(window) < 3 or window[-1][0] <= window[0][0]:
                print(f"{name:<20}no odometry during the move")
                continue
            result = analyse(window[0], window[-1], (vx, vy, wz))
            failed = verdict(result)
            heading = result.get("heading")
            turned = result.get("turned")
            print(
                f"{name:<20}{result['speed']:>6.0%} "
                + (f"{heading:>7.1f}° " if heading is not None else " " * 9)
                + (f"{turned:>6.1f}°/m" if turned is not None else " " * 8)
                + "   "
                + " ".join(f"{v:+.3f}" for v in result["v"])
                + ("   <- " + ", ".join(failed) if failed else "")
            )
            results.append((name, failed))
    except KeyboardInterrupt:
        print("\nStopped.")
        return 1
    finally:
        stop = Twist()
        for _ in range(5):
            pub.publish(stop)
            time.sleep(0.02)
        node.destroy_node()
        rclpy.try_shutdown()

    bad = [(name, failed) for name, failed in results if failed]
    print(
        f"\nLimits: speed >= {TOLERANCE['speed']:.0%}, heading within "
        f"{TOLERANCE['heading']:.0f}°, turned within {TOLERANCE['turned']:.0f}°/m"
    )
    if not bad and len(results) == len(moves(speed, turn_speed)):
        print("PASS: every move went where it was told.")
        return 0
    print("FAIL: " + "; ".join(f"{n} ({', '.join(f)})" for n, f in bad))
    print(
        "Strafes that turn: wheel loads are uneven (centre the battery) or a wheel\n"
        "is mounted the wrong hand. Every move slow: max_wheel_speed too high.\n"
        "Moves in the wrong direction: run wheel_calibration."
    )
    return 2


if __name__ == "__main__":
    sys.exit(main())
