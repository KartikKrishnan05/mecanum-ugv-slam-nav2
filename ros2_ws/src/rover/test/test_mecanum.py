"""Mecanum maths: kinematics, calibration matrix, odometry. Runs without ROS."""

import math

import numpy as np
import pytest

from rover.mecanum import (
    Kinematics,
    WheelOdometry,
    ideal_matrix,
    mecanum_forward_kinematics,
    mecanum_inverse_kinematics,
    normalise,
)

R, L = 0.0485, 0.138 + 0.118  # config/motor_driver_config.yaml
FL, FR, RL, RR = range(4)


@pytest.mark.parametrize(
    "motion",
    [(0.2, 0, 0), (0, 0.2, 0), (0, 0, 1.0), (0.1, -0.15, 0.4), (-0.3, 0.1, -0.7)],
)
def test_forward_undoes_inverse(motion):
    wheels = mecanum_inverse_kinematics(*motion, R, L)
    assert mecanum_forward_kinematics(wheels, R, L) == pytest.approx(motion)


def test_wheel_patterns():
    """The textbook X-roller patterns, in REP 103 axes."""
    forward = mecanum_inverse_kinematics(0.2, 0, 0, R, L)
    assert all(w > 0 for w in forward)

    left = mecanum_inverse_kinematics(0, 0.2, 0, R, L)
    assert left[FL] < 0 and left[FR] > 0 and left[RL] > 0 and left[RR] < 0
    assert all(abs(w) == pytest.approx(abs(left[0])) for w in left)

    turn_left = mecanum_inverse_kinematics(0, 0, 1.0, R, L)
    assert turn_left[FL] < 0 and turn_left[RL] < 0  # left side backwards
    assert turn_left[FR] > 0 and turn_left[RR] > 0


def test_ideal_matrix_matches_kinematics():
    wheels = [3.0, -1.0, 2.0, 0.5]
    assert list(np.array(ideal_matrix(R, L)) @ wheels) == pytest.approx(
        mecanum_forward_kinematics(wheels, R, L)
    )


def test_uncalibrated_kinematics_is_ideal():
    for matrix in (None, [0.0] * 12):
        k = Kinematics(R, L, matrix)
        assert not k.calibrated
        assert k.wheels(0.1, 0.2, 0.3) == pytest.approx(
            mecanum_inverse_kinematics(0.1, 0.2, 0.3, R, L)
        )


def test_calibrated_with_ideal_matrix_matches_ideal():
    flat = [v for row in ideal_matrix(R, L) for v in row]
    k = Kinematics(R, L, flat)
    assert k.calibrated
    for motion in [(0.2, 0, 0), (0, 0.2, 0), (0, 0, 0.8), (0.1, 0.1, -0.3)]:
        assert k.wheels(*motion) == pytest.approx(
            mecanum_inverse_kinematics(*motion, R, L), abs=1e-9
        )
        assert k.motion(k.wheels(*motion)) == pytest.approx(motion, abs=1e-9)


def test_calibration_compensates_weak_strafe():
    """A floor where strafing gives only half: the wheels must spin twice as fast."""
    matrix = np.array(ideal_matrix(R, L))
    matrix[1] *= 0.5
    k = Kinematics(R, L, list(matrix.flatten()))
    wheels = k.wheels(0, 0.2, 0)
    assert k.motion(wheels) == pytest.approx((0, 0.2, 0), abs=1e-9)
    ideal = mecanum_inverse_kinematics(0, 0.2, 0, R, L)
    assert np.linalg.norm(wheels) == pytest.approx(2 * np.linalg.norm(ideal))


def test_calibration_caps_impossible_motion():
    """A floor that allows almost no strafing must not ask for runaway wheels."""
    matrix = np.array(ideal_matrix(R, L))
    matrix[1] *= 0.01
    k = Kinematics(R, L, list(matrix.flatten()))
    wheels = k.wheels(0, 0.2, 0)
    ideal = mecanum_inverse_kinematics(0, 0.2, 0, R, L)
    assert np.linalg.norm(wheels) <= Kinematics.MAX_BOOST * np.linalg.norm(ideal) + 1e-9


def test_bad_matrix_size():
    with pytest.raises(ValueError):
        Kinematics(R, L, [1.0] * 11)


def test_normalise_keeps_direction():
    wheels = mecanum_inverse_kinematics(0.6, 0.4, 0, R, L)  # beyond full speed
    out = normalise(wheels, 11.5)
    assert max(abs(o) for o in out) == pytest.approx(1.0)
    ratios = [o / w for o, w in zip(out, wheels) if abs(w) > 1e-9]
    assert ratios == pytest.approx([ratios[0]] * len(ratios))


def test_normalise_below_full_speed_is_linear():
    assert normalise([5.75, -5.75, 0, 1.15], 11.5) == pytest.approx([0.5, -0.5, 0, 0.1])


def drive(odometry, kinematics, motion, seconds, dt=0.1):
    wheels = mecanum_inverse_kinematics(*motion, R, L)
    for _ in range(round(seconds / dt)):
        odometry.update([w * dt for w in wheels], dt, kinematics)


def test_odometry_strafe():
    odom, k = WheelOdometry(), Kinematics(R, L)
    drive(odom, k, (0, 0.2, 0), 2.0)
    assert (odom.x, odom.y, odom.yaw) == pytest.approx((0, 0.4, 0), abs=1e-9)
    assert odom.twist == pytest.approx((0, 0.2, 0))


def test_odometry_turn_then_forward():
    odom, k = WheelOdometry(), Kinematics(R, L)
    drive(odom, k, (0, 0, math.pi / 4), 2.0)  # quarter turn left
    assert odom.yaw == pytest.approx(math.pi / 2)
    drive(odom, k, (0.25, 0, 0), 2.0)  # now facing +y
    assert (odom.x, odom.y) == pytest.approx((0, 0.5), abs=1e-9)


def test_odometry_circle_closes():
    """Strafe while turning: a circle. Midpoint integration must close it."""
    odom, k = WheelOdometry(), Kinematics(R, L)
    drive(odom, k, (0.0, 0.2, 2 * math.pi / 10), 10.0, dt=0.05)
    assert math.hypot(odom.x, odom.y) < 0.01
