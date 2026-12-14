"""UNO protocol, LiDAR alignment, drive test scoring and config files. No ROS needed."""

import math
import os
import re

import numpy as np
import pytest
import yaml

from rover import drive_test, lidar_alignment

CONFIG = os.path.join(os.path.dirname(__file__), "..", "config")


# --- UNO serial protocol (firmware/uno_motor_controller) -------------------


@pytest.fixture
def uno_link():
    pytest.importorskip("serial")
    from rover import uno_link

    return uno_link


def test_frame_checksum(uno_link):
    line = uno_link.frame("V 100 -200 0 1000")
    text, checksum = line.decode().strip().split("*")
    expected = 0
    for byte in text.encode():
        expected ^= byte
    assert int(checksum, 16) == expected


def test_parse_report_with_clock(uno_link):
    line = uno_link.frame("E 10 -20 30 -40 5 123456").strip()
    assert uno_link.parse(line) == ([10, -20, 30, -40], 5, 123456)


def test_parse_report_from_old_firmware(uno_link):
    line = uno_link.frame("E 1 2 3 4 0").strip()
    assert uno_link.parse(line) == ([1, 2, 3, 4], 0, None)


@pytest.mark.parametrize(
    "line",
    [b"E 1 2 3 4 0*00", b"E 1 2 3 4 0", b"garbage", b"", b"E 1 2 x 4 0*"],
)
def test_parse_rejects_bad_lines(uno_link, line):
    assert uno_link.parse(line) is None


def test_parse_rejects_corruption(uno_link):
    line = bytearray(uno_link.frame("E 10 20 30 40 0 99").strip())
    line[3] = ord("9")
    assert uno_link.parse(bytes(line)) is None


# --- LiDAR alignment ------------------------------------------------------


def wall_scan(yaw, distance=0.8, n=720, noise=0.0, seed=0):
    """A scan, in the laser frame, of a wall `distance` ahead of base_link."""
    angles = -math.pi + 2 * math.pi * np.arange(n) / n
    # Base +x lies at -yaw in the laser frame; the wall is perpendicular to it.
    normal = -yaw
    cos = np.cos(angles - normal)
    ranges = np.where(cos > 0.05, distance / np.maximum(cos, 1e-9), np.inf)
    ranges = np.where(ranges < 12, ranges, np.inf)
    rng = np.random.default_rng(seed)
    return ranges + noise * rng.standard_normal(n), angles[0], angles[1] - angles[0]


@pytest.mark.parametrize("yaw", [0.0, 0.305, 1.066, -2.0, math.pi - 0.01])
def test_lidar_yaw_recovered(yaw):
    ranges, angle_min, step = wall_scan(yaw, noise=0.005)
    normal, distance, residual = lidar_alignment.wall_direction(ranges, angle_min, step)
    assert lidar_alignment.lidar_yaw(normal) == pytest.approx(
        math.atan2(math.sin(yaw), math.cos(yaw)), abs=math.radians(0.5)
    )
    assert distance == pytest.approx(0.8, abs=0.01)
    assert residual < 0.01


def test_no_wall_nearby():
    ranges = np.full(720, 5.0)
    assert lidar_alignment.wall_direction(ranges, -math.pi, 2 * math.pi / 720) is None


def test_circular_mean_across_pi():
    assert abs(lidar_alignment.circular_mean([math.pi - 0.1, -math.pi + 0.1])) == (
        pytest.approx(math.pi)
    )


def test_write_yaw(tmp_path):
    path = tmp_path / "lidar_mount.yaml"
    path.write_text(open(os.path.join(CONFIG, "lidar_mount.yaml")).read())
    lidar_alignment.write_yaw(path, 0.1234)
    mount = yaml.safe_load(path.read_text())
    assert mount["yaw"] == pytest.approx(0.123)
    assert {"x", "y", "z"} <= mount.keys()


# --- drive_test scoring -----------------------------------------------------


def test_perfect_strafe_passes():
    result = drive_test.analyse((0, 1, 2, 0.5), (2, 1 - 0.3 * math.sin(0.5),
                                2 + 0.3 * math.cos(0.5), 0.5), (0, 0.15, 0))
    assert result["speed"] == pytest.approx(1.0)
    assert result["heading"] == pytest.approx(0.0, abs=1e-6)
    assert result["turned"] == pytest.approx(0.0)
    assert drive_test.verdict(result) == []


def test_strafe_that_swings_round_fails():
    # 0.3 m left, turning 20 deg on the way: uneven wheel loads
    result = drive_test.analyse((0, 0, 0, 0), (2, 0, 0.3, math.radians(20)), (0, 0.15, 0))
    assert result["turned"] == pytest.approx(20 / 0.3)
    assert "turned" in drive_test.verdict(result)


def test_crabbing_forward_fails():
    # Told to go forward, went 45 deg to the left: one diagonal pair slipping
    result = drive_test.analyse((0, 0, 0, 0), (2, 0.2, 0.2, 0), (0.15, 0, 0))
    assert result["heading"] == pytest.approx(45.0)
    assert "heading" in drive_test.verdict(result)


def test_turn_scored_on_rate():
    result = drive_test.analyse((0, 0, 0, 0), (2, 0, 0, 1.0), (0, 0, 0.6))
    assert result["speed"] == pytest.approx(1.0 / 2 / 0.6)
    assert "heading" not in result


# --- config files agree with each other ---------------------------------------


def load(name):
    with open(os.path.join(CONFIG, name)) as file:
        return yaml.safe_load(file)


def test_motor_config_lists():
    p = load("motor_driver_config.yaml")["/**"]["ros__parameters"]
    for key in ("wheel_sign", "encoder_sign", "in1_channels", "in2_channels"):
        assert len(p[key]) == 4, key
    assert sorted(p["uno_motors"]) == [1, 2, 3, 4]
    assert all(s in (1, -1) for s in p["wheel_sign"] + p["encoder_sign"] + p["axis_sign"])
    assert len(p["motion_matrix"]) == 12


def test_calibration_tools_can_rewrite_motor_config():
    """wheel_calibration / motion_calibration rewrite these lines with a regex."""
    text = open(os.path.join(CONFIG, "motor_driver_config.yaml")).read()
    for key in ("uno_motors", "wheel_sign", "encoder_sign", "axis_sign", "motion_matrix"):
        assert len(re.findall(rf"^(\s*){key}:\s*\[[^\]]*\]", text, flags=re.M)) == 1, key


def test_geometry_matches_simulation():
    motor = load("motor_driver_config.yaml")["/**"]["ros__parameters"]
    sim = load("ros2_controllers.yaml")["mecanum_drive_controller"]["ros__parameters"]
    assert sim["kinematics"]["wheels_radius"] == motor["wheel_radius"]
    assert sim["kinematics"]["sum_of_robot_center_projection_on_X_Y_axis"] == (
        pytest.approx(motor["half_wheelbase"] + motor["half_track"])
    )
    urdf = open(os.path.join(CONFIG, "..", "urdf", "rover_core.xacro")).read()
    for name in ("wheel_radius", "half_wheelbase", "half_track"):
        value = re.search(rf'name="{name}" value="([\d.]+)"', urdf).group(1)
        assert float(value) == motor[name], name


@pytest.mark.parametrize("name", ["nav2_hardware.yaml", "nav2_slam_hardware.yaml"])
def test_hardware_nav2_strafes(name):
    """Strafing works since the battery was centred: Nav2 must plan with it."""
    follow = load(name)["controller_server"]["ros__parameters"]["FollowPath"]
    assert follow["motion_model"] == "Omni"
    assert "PreferForwardCritic" not in follow["critics"]
    assert follow["vy_max"] > 0
    for critic in follow["critics"]:
        assert critic in follow, f"{critic} has no settings"


@pytest.mark.parametrize("name", ["nav2_hardware.yaml", "nav2_slam_hardware.yaml", "nav2_sim.yaml"])
def test_velocity_limits_consistent(name):
    """The velocity smoother must not cut what the controller plans."""
    config = load(name)
    follow = config["controller_server"]["ros__parameters"]["FollowPath"]
    smoother = config["velocity_smoother"]["ros__parameters"]
    assert smoother["max_velocity"][0] >= follow["vx_max"]
    assert smoother["max_velocity"][1] >= follow["vy_max"]
    assert smoother["max_velocity"][2] >= follow["wz_max"]
    period = 1 / config["controller_server"]["ros__parameters"]["controller_frequency"]
    assert follow["model_dt"] >= period - 1e-9
