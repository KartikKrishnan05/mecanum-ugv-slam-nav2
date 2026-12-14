#!/usr/bin/env python3
"""
Measure which way the LiDAR faces on the robot (the yaw in config/lidar_mount.yaml).

Needs no driving, so wheel slip cannot fool it. Stand the robot with its front
(where `w` drives) squarely facing a flat wall, 0.3 to 1.5 m away, with nothing
else that close. The wall is then straight ahead of base_link, so the direction in
which the LiDAR sees the wall's nearest point is base_link's forward, as the LiDAR
sees it. The tool fits a line to the wall, averages a few seconds of scans, and
prints (and can write) the yaw.

Square the robot up carefully: every degree it stands askew is a degree of error.
Measuring against two different walls is a good check.

Run on the robot with the LiDAR running (e.g. ./rover.sh idle, or
`ros2 launch rover hardware.launch.py`) and the robot standing still:
    ros2 run rover lidar_alignment
"""

import math
import re
import sys

import numpy as np

WINDOW = math.radians(25)  # each side of the nearest point: the part fitted as wall
MIN_RANGE = 0.15  # m: ignore returns from the robot itself
MAX_WALL_RANGE = 2.0  # m
SCANS = 30


def wall_direction(ranges, angle_min, angle_increment):
    """
    Direction of the nearest flat wall, in the scan's frame.

    Fits a line to the returns within WINDOW of the nearest one and returns
    (angle of the wall's normal, pointing from the LiDAR to the wall, in rad;
    perpendicular distance to the wall, m; RMS distance of the points from the
    fitted line, m), or None if there is no usable wall.
    """
    ranges = np.asarray(ranges, dtype=float)
    angles = angle_min + angle_increment * np.arange(len(ranges))
    ok = np.isfinite(ranges) & (ranges > MIN_RANGE)
    if ok.sum() < 10:
        return None
    ranges, angles = ranges[ok], angles[ok]
    nearest = np.argmin(ranges)
    if ranges[nearest] > MAX_WALL_RANGE:
        return None
    off = np.angle(np.exp(1j * (angles - angles[nearest])))  # wrapped to [-pi, pi]
    near = np.abs(off) < WINDOW
    if near.sum() < 8:
        return None
    points = np.column_stack(
        (ranges[near] * np.cos(angles[near]), ranges[near] * np.sin(angles[near]))
    )
    centre = points.mean(axis=0)
    # Least-squares line: the normal is the direction of least spread.
    _, _, vt = np.linalg.svd(points - centre)
    normal = vt[1]
    if normal @ centre < 0:
        normal = -normal  # point from the LiDAR towards the wall
    distance = float(normal @ centre)
    residual = float(np.sqrt(np.mean(((points - centre) @ normal) ** 2)))
    return math.atan2(normal[1], normal[0]), distance, residual


def lidar_yaw(normal_angle):
    """
    The base_link -> laser yaw, given the wall normal in the laser frame.

    The wall normal is base_link's +x. Seen from a LiDAR turned by yaw, base +x
    lies at -yaw.
    """
    return math.atan2(math.sin(-normal_angle), math.cos(-normal_angle))


def circular_mean(angles):
    """Mean of angles (rad), safe across +-pi."""
    return math.atan2(
        sum(math.sin(a) for a in angles), sum(math.cos(a) for a in angles)
    )


def write_yaw(path, yaw):
    """Replace the `yaw:` line in lidar_mount.yaml, keeping the comments."""
    with open(path) as file:
        text = file.read()
    text, count = re.subn(r"^yaw:.*$", f"yaw: {yaw:.3f}", text, flags=re.M)
    if count != 1:
        raise RuntimeError(f"found {count} 'yaw:' lines in {path}")
    with open(path, "w") as file:
        file.write(text)


def main():
    """Entry point."""
    import rclpy
    import yaml
    from sensor_msgs.msg import LaserScan

    from rover.wheel_calibration import ask, config_path

    path = config_path("lidar_mount.yaml")
    with open(path) as file:
        current = yaml.safe_load(file)["yaw"]

    print(__doc__.split("Run on")[0])
    input("Robot squared up to a wall, 0.3-1.5 m away? Press Enter to measure. ")

    rclpy.init()
    node = rclpy.create_node("lidar_alignment")
    found = []

    def on_scan(msg):
        result = wall_direction(msg.ranges, msg.angle_min, msg.angle_increment)
        if result is not None:
            found.append(result)

    node.create_subscription(LaserScan, "scan", on_scan, 10)
    seen = 0
    try:
        while len(found) < SCANS and seen < 200:  # 200 * 0.1 s
            rclpy.spin_once(node, timeout_sec=0.1)
            seen += 1
    except KeyboardInterrupt:
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    if len(found) < 5:
        print(
            "No wall found on /scan. Is the LiDAR running, and the wall within "
            f"{MAX_WALL_RANGE} m and the nearest thing to the LiDAR?"
        )
        return 1

    yaws = [lidar_yaw(normal) for normal, _, _ in found]
    yaw = circular_mean(yaws)
    spread = math.degrees(np.std([math.remainder(y - yaw, math.tau) for y in yaws]))
    distance = float(np.mean([d for _, d, _ in found]))
    flatness = float(np.mean([r for _, _, r in found]))

    print(f"\nScans used:     {len(found)}")
    print(f"Wall distance:  {distance:.3f} m from the LiDAR")
    print(f"Wall flatness:  {flatness * 1000:.0f} mm RMS (above ~15 mm: not a flat wall?)")
    print(f"Spread:         {spread:.2f} deg between scans")
    print(f"\nLiDAR yaw:      {yaw:+.3f} rad ({math.degrees(yaw):+.1f} deg)")
    print(f"Configured:     {current:+.3f} rad ({math.degrees(current):+.1f} deg)")
    change = math.degrees(math.remainder(yaw - current, math.tau))
    print(f"Difference:     {change:+.1f} deg")
    print(
        "\nCheck x too: tape the distance from the wheel centres' midpoint to the "
        f"wall;\nthe LiDAR's x is that minus {distance:.3f} m."
    )

    if abs(change) < 1.0:
        print("\nThe configured yaw is right.")
        return 0
    if ask(f"\nWrite yaw {yaw:.3f} to {path}? (y/n) ", ["y", "n"]) == "y":
        write_yaw(path, yaw)
        print("Written. Restart hardware.launch.py (or ./rover.sh) to use it.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
