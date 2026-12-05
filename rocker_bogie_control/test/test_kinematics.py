"""Unit tests for pure rocker-bogie inverse/forward kinematics and odometry."""

import math

import pytest

from rocker_bogie_control.kinematics import (
    OdometryState,
    RockerBogieKinematics,
    RoverGeometry,
    SteeringAngles,
    WheelVelocities,
)


@pytest.fixture
def geom() -> RoverGeometry:
    return RoverGeometry()


@pytest.fixture
def kin(geom: RoverGeometry) -> RockerBogieKinematics:
    return RockerBogieKinematics(geom)


@pytest.mark.parametrize('speed', [0.5, -0.4])
def test_straight_drive_rep103_signs(
    kin: RockerBogieKinematics, geom: RoverGeometry, speed: float
):
    out = kin.twist_to_commands(speed, 0.0)
    expected_omega = speed / geom.wheel_radius
    assert out.mode == 'straight'
    assert out.steering == SteeringAngles()
    for wheel_vel in out.wheels.as_tuple():
        assert wheel_vel == pytest.approx(expected_omega)


def test_ackermann_left_turn_uses_asymmetric_d2_d3(
    kin: RockerBogieKinematics, geom: RoverGeometry
):
    radius = 1.0
    linear_x = 0.5
    angular_z = linear_x / radius
    out = kin.twist_to_commands(linear_x, angular_z)

    assert out.mode == 'ackermann'
    assert out.steering.left_front == pytest.approx(math.atan2(geom.d3, radius - geom.d1))
    assert out.steering.right_front == pytest.approx(math.atan2(geom.d3, radius + geom.d1))
    assert out.steering.left_back == pytest.approx(-math.atan2(geom.d2, radius - geom.d1))
    assert out.steering.right_back == pytest.approx(-math.atan2(geom.d2, radius + geom.d1))
    # Rear wheelbase d2 differs from front d3, so front and rear steering magnitudes differ.
    assert abs(out.steering.left_back) > abs(out.steering.left_front)

    # Inner (left) wheels roll slower than outer (right) wheels.
    assert 0.0 < out.wheels.left_middle < out.wheels.right_middle
    assert 0.0 < out.wheels.left_front < out.wheels.right_front
    assert 0.0 < out.wheels.left_back < out.wheels.right_back


@pytest.mark.parametrize(
    'linear_x, angular_z, expected_fl_sign, expected_wheel_sign',
    [
        (0.4, 0.4, 1.0, 1.0),     # forward + left
        (0.4, -0.4, -1.0, 1.0),   # forward + right
        (-0.4, 0.4, -1.0, -1.0),  # reverse + CCW
        (-0.4, -0.4, 1.0, -1.0),  # reverse + CW
    ],
)
def test_ackermann_four_quadrants(
    kin: RockerBogieKinematics,
    linear_x: float,
    angular_z: float,
    expected_fl_sign: float,
    expected_wheel_sign: float,
):
    out = kin.twist_to_commands(linear_x, angular_z)
    assert out.mode == 'ackermann'
    assert math.copysign(1.0, out.steering.left_front) == expected_fl_sign
    assert math.copysign(1.0, out.steering.left_back) == -expected_fl_sign
    for w in out.wheels.as_tuple():
        assert math.copysign(1.0, w) == expected_wheel_sign


@pytest.mark.parametrize('radius', [0.45, 0.8, 2.0, -0.45, -1.2])
def test_ackermann_caps_outer_wheel_at_max_vel(
    kin: RockerBogieKinematics, geom: RoverGeometry, radius: float
):
    angular_z = 10.0 / radius
    out = kin.twist_to_commands(10.0, angular_z)
    peak = max(abs(w) for w in out.wheels.as_tuple())
    assert peak == pytest.approx(geom.max_wheel_angular_vel)


def test_steering_limit_enforced_when_tight():
    tight_geom = RoverGeometry(max_steering_angle=0.7)
    tight_kin = RockerBogieKinematics(tight_geom)
    out = tight_kin.twist_to_commands(0.3, 2.0)
    assert max(abs(a) for a in out.steering.as_tuple()) <= 0.7 + 1e-9


@pytest.mark.parametrize('angular_z', [0.6, -0.6])
def test_point_turn_on_angular_z(
    kin: RockerBogieKinematics, geom: RoverGeometry, angular_z: float
):
    out = kin.twist_to_commands(0.0, angular_z)
    assert out.mode == 'point_turn'

    expected_front = math.atan2(geom.d3, geom.d1)
    expected_back = math.atan2(geom.d2, geom.d1)
    assert out.steering.left_front == pytest.approx(-expected_front)
    assert out.steering.right_front == pytest.approx(expected_front)
    assert out.steering.left_back == pytest.approx(expected_back)
    assert out.steering.right_back == pytest.approx(-expected_back)

    # For +angular_z (CCW), left wheels push backward (-) and right wheels forward (+).
    sign = 1.0 if angular_z > 0 else -1.0
    assert out.wheels.left_front * sign < 0.0
    assert out.wheels.left_middle * sign < 0.0
    assert out.wheels.left_back * sign < 0.0
    assert out.wheels.right_front * sign > 0.0
    assert out.wheels.right_middle * sign > 0.0
    assert out.wheels.right_back * sign > 0.0


def test_stop_holds_or_centers_steering(kin: RockerBogieKinematics):
    held = SteeringAngles(0.3, -0.35, 0.25, -0.28)
    stop_hold = kin.twist_to_commands(0.0, 0.0, last_steering=held, center_on_stop=False)
    assert stop_hold.mode == 'stop'
    assert stop_hold.wheels == WheelVelocities()
    assert stop_hold.steering == held

    stop_center = kin.twist_to_commands(0.0, 0.0, last_steering=held, center_on_stop=True)
    assert stop_center.steering == SteeringAngles()


def test_steering_guard_hold_ramp_and_passthrough(kin: RockerBogieKinematics):
    target_wheels = WheelVelocities(2.0, 2.0, 2.0, 4.0, 4.0, 4.0)
    target_steer = SteeringAngles(0.5, -0.5, 0.4, -0.4)

    # Large error -> hold at zero
    held_wheels, scale = kin.apply_steering_guard(
        target_wheels, target_steer, SteeringAngles(), full_speed_tol=0.1, hold_tol=0.3
    )
    assert scale == 0.0
    assert held_wheels == WheelVelocities()

    # Mid-range error (max_err = 0.2 -> halfway between 0.1 and 0.3 -> scale = 0.5)
    measured_mid = SteeringAngles(0.3, -0.5, 0.4, -0.4)
    mid_wheels, scale = kin.apply_steering_guard(
        target_wheels, target_steer, measured_mid, full_speed_tol=0.1, hold_tol=0.3
    )
    assert scale == pytest.approx(0.5)
    assert mid_wheels.as_tuple() == pytest.approx((1.0, 1.0, 1.0, 2.0, 2.0, 2.0))

    # Aligned -> full speed
    full_wheels, scale = kin.apply_steering_guard(
        target_wheels, target_steer, target_steer, full_speed_tol=0.1, hold_tol=0.3
    )
    assert scale == 1.0
    assert full_wheels == target_wheels


def test_rate_limit_wheels_preserves_ratio(kin: RockerBogieKinematics):
    target = WheelVelocities(4.0, 4.0, 4.0, 8.0, 8.0, 8.0)
    prev = WheelVelocities()
    ramped = kin.rate_limit_wheels(target, prev, max_accel_rad_s2=20.0, dt=0.1)
    # Peak delta allowed is 2.0 -> scales fastest wheel (8.0) to 2.0, slower (4.0) to 1.0
    assert ramped.as_tuple() == pytest.approx((1.0, 1.0, 1.0, 2.0, 2.0, 2.0))


@pytest.mark.parametrize(
    'linear_x, angular_z',
    [
        (0.5, 0.0),
        (-0.3, 0.0),
        (0.6, 0.5),
        (0.6, -0.5),
        (-0.5, 0.4),
        (-0.5, -0.4),
        (0.0, 0.8),
        (0.0, -0.8),
    ],
)
def test_forward_kinematics_roundtrip(
    kin: RockerBogieKinematics, linear_x: float, angular_z: float
):
    cmd = kin.twist_to_commands(linear_x, angular_z)
    recovered_vx, recovered_wz = kin.compute_body_twist(cmd.wheels, cmd.steering)
    assert recovered_vx == pytest.approx(linear_x, abs=1e-9)
    assert recovered_wz == pytest.approx(angular_z, abs=1e-9)


def test_odometry_rk2_semicircle():
    odom = OdometryState()
    steps = 400
    dt = (2.0 * math.pi) / steps
    for _ in range(steps):
        odom.step(linear_x=0.5, angular_z=0.5, dt=dt)

    # Circle of radius R = v/w = 1.0 m: after pi rad (2*pi s at 0.5 rad/s), pose is (0.0, 2.0, pi)
    assert odom.x == pytest.approx(0.0, abs=1e-3)
    assert odom.y == pytest.approx(2.0, abs=1e-3)
    assert abs(odom.yaw) == pytest.approx(math.pi, abs=1e-6)
