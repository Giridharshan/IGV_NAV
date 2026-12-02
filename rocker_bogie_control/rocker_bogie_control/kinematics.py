"""Pure ROS-agnostic rocker-bogie kinematics, steering guard, and odometry math.

All quantities follow ROS REP-103 conventions in the rover body frame:
  +X forward, +Y left, +Z up.
  Positive wheel angular velocity rolls the rover forward (+X).
  Positive steering angle turns the wheel left (CCW about +Z).

Wheel coordinates relative to the middle-axle center (0, 0):
  d1: lateral half-track [m] from centerline to corner steering pivots
  d2: longitudinal distance [m] from middle axle to rear corner pivots
  d3: longitudinal distance [m] from middle axle to front corner pivots
  d4: lateral half-track [m] from centerline to middle wheels
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence, Tuple


def _clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def _normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True)
class RoverGeometry:
    """Physical geometry and kinematic limits of a 6-drive / 4-steer rover."""

    d1: float = 0.177
    d2: float = 0.310
    d3: float = 0.274
    d4: float = 0.253
    wheel_radius: float = 0.075
    min_turning_radius: float = 0.45
    max_turning_radius: float = 25.0
    max_steering_angle: float = 1.15
    max_wheel_angular_vel: float = 23.35  # ~223 RPM default OSR drive motor
    linear_deadband: float = 1e-3
    angular_deadband: float = 1e-3

    def __post_init__(self) -> None:
        for name in ('d1', 'd2', 'd3', 'd4', 'wheel_radius', 'max_wheel_angular_vel'):
            if getattr(self, name) <= 0.0:
                raise ValueError(f'{name} must be positive, got {getattr(self, name)}')
        if self.min_turning_radius <= self.d1:
            raise ValueError(
                f'min_turning_radius ({self.min_turning_radius}) must exceed d1 ({self.d1})'
            )
        if self.max_turning_radius <= self.min_turning_radius:
            raise ValueError(
                f'max_turning_radius ({self.max_turning_radius}) must exceed '
                f'min_turning_radius ({self.min_turning_radius})'
            )
        if not (0.0 < self.max_steering_angle <= math.pi / 2.0):
            raise ValueError(
                f'max_steering_angle must be in (0, pi/2], got {self.max_steering_angle}'
            )
        if self.linear_deadband < 0.0 or self.angular_deadband < 0.0:
            raise ValueError('deadbands must be non-negative')

    @property
    def max_wheel_linear_vel(self) -> float:
        return self.wheel_radius * self.max_wheel_angular_vel

    @property
    def effective_min_turning_radius(self) -> float:
        """Smallest Ackermann radius respecting both min_turning_radius and max_steering_angle."""
        if self.max_steering_angle >= math.pi / 2.0:
            return self.min_turning_radius
        steering_limit_radius = self.d1 + max(self.d2, self.d3) / math.tan(
            self.max_steering_angle
        )
        return max(self.min_turning_radius, steering_limit_radius)


@dataclass(frozen=True)
class WheelVelocities:
    """Target or measured angular velocities [rad/s] for the 6 drive wheels."""

    left_front: float = 0.0
    left_middle: float = 0.0
    left_back: float = 0.0
    right_front: float = 0.0
    right_middle: float = 0.0
    right_back: float = 0.0

    def as_tuple(self) -> Tuple[float, float, float, float, float, float]:
        return (
            self.left_front,
            self.left_middle,
            self.left_back,
            self.right_front,
            self.right_middle,
            self.right_back,
        )

    @classmethod
    def from_sequence(cls, values: Sequence[float]) -> 'WheelVelocities':
        if len(values) != 6:
            raise ValueError(f'Expected 6 wheel velocities, got {len(values)}')
        return cls(*[float(v) for v in values])


@dataclass(frozen=True)
class SteeringAngles:
    """Target or measured steering angles [rad] for the 4 corner servos."""

    left_front: float = 0.0
    left_back: float = 0.0
    right_front: float = 0.0
    right_back: float = 0.0

    def as_tuple(self) -> Tuple[float, float, float, float]:
        return (
            self.left_front,
            self.left_back,
            self.right_front,
            self.right_back,
        )

    @classmethod
    def from_sequence(cls, values: Sequence[float]) -> 'SteeringAngles':
        if len(values) != 4:
            raise ValueError(f'Expected 4 steering angles, got {len(values)}')
        return cls(*[float(v) for v in values])


@dataclass(frozen=True)
class KinematicsOutput:
    """Complete inverse-kinematics command output."""

    wheels: WheelVelocities
    steering: SteeringAngles
    mode: str


@dataclass
class OdometryState:
    """Planar rover pose [m, m, rad] integrated via RK2 midpoint rule."""

    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0

    def step(self, linear_x: float, angular_z: float, dt: float) -> None:
        if dt <= 0.0:
            return
        yaw_mid = self.yaw + 0.5 * angular_z * dt
        self.x += linear_x * math.cos(yaw_mid) * dt
        self.y += linear_x * math.sin(yaw_mid) * dt
        self.yaw = _normalize_angle(self.yaw + angular_z * dt)


class RockerBogieKinematics:
    """Inverse and forward kinematics for a 6-wheel, 4-wheel-steered rocker-bogie rover."""

    def __init__(self, geometry: RoverGeometry):
        self.geometry = geometry
        # Canonical wheel layout: (wheel_attr, x [m], y [m], steering_attr_or_None)
        self._wheel_layout: Tuple[Tuple[str, float, float, Optional[str]], ...] = (
            ('left_front', geometry.d3, geometry.d1, 'left_front'),
            ('left_middle', 0.0, geometry.d4, None),
            ('left_back', -geometry.d2, geometry.d1, 'left_back'),
            ('right_front', geometry.d3, -geometry.d1, 'right_front'),
            ('right_middle', 0.0, -geometry.d4, None),
            ('right_back', -geometry.d2, -geometry.d1, 'right_back'),
        )

    def twist_to_commands(
        self,
        linear_x: float,
        angular_z: float,
        last_steering: Optional[SteeringAngles] = None,
        center_on_stop: bool = False,
    ) -> KinematicsOutput:
        """Convert body twist (linear_x [m/s], angular_z [rad/s]) to wheel & servo commands."""
        if not (math.isfinite(linear_x) and math.isfinite(angular_z)):
            raise ValueError(f'Twist components must be finite: ({linear_x}, {angular_z})')

        g = self.geometry
        has_linear = abs(linear_x) >= g.linear_deadband
        has_angular = abs(angular_z) >= g.angular_deadband

        if not has_linear and not has_angular:
            held_steering = (
                SteeringAngles()
                if (center_on_stop or last_steering is None)
                else last_steering
            )
            return KinematicsOutput(WheelVelocities(), held_steering, 'stop')

        if not has_linear and has_angular:
            return self._compute_point_turn(angular_z)

        if has_linear and not has_angular:
            return self._compute_straight(linear_x)

        radius = linear_x / angular_z
        if abs(radius) >= g.max_turning_radius:
            return self._compute_straight(linear_x)

        return self._compute_ackermann(linear_x, radius)

    def _compute_straight(self, linear_x: float) -> KinematicsOutput:
        g = self.geometry
        speed = _clamp(linear_x, -g.max_wheel_linear_vel, g.max_wheel_linear_vel)
        wheel_omega = speed / g.wheel_radius
        return KinematicsOutput(
            wheels=WheelVelocities(*([wheel_omega] * 6)),
            steering=SteeringAngles(),
            mode='straight',
        )

    def _compute_point_turn(self, angular_z: float) -> KinematicsOutput:
        g = self.geometry
        max_radius = max(
            math.hypot(g.d3, g.d1),
            math.hypot(g.d2, g.d1),
            g.d4,
        )
        max_yaw_rate = g.max_wheel_linear_vel / max_radius
        yaw_rate = _clamp(angular_z, -max_yaw_rate, max_yaw_rate)

        steering_map = {}
        wheel_vels = []
        for _, x, y, steer_attr in self._wheel_layout:
            # Left wheels (y > 0) push backward (-) and right wheels (y < 0) push forward (+)
            # for positive CCW angular_z.
            side_sign = -1.0 if y > 0.0 else 1.0
            wheel_vels.append(side_sign * yaw_rate * math.hypot(x, y) / g.wheel_radius)
            if steer_attr is not None:
                # Angle wheel axis perpendicular to spoke (x, y) while staying within [-pi/2, pi/2]
                angle = -math.copysign(1.0, y) * math.atan2(x, abs(y))
                steering_map[steer_attr] = _clamp(
                    angle, -g.max_steering_angle, g.max_steering_angle
                )

        return KinematicsOutput(
            wheels=WheelVelocities.from_sequence(wheel_vels),
            steering=SteeringAngles(**steering_map),
            mode='point_turn',
        )

    def _compute_ackermann(self, linear_x: float, signed_radius: float) -> KinematicsOutput:
        g = self.geometry
        r_abs = _clamp(
            abs(signed_radius),
            g.effective_min_turning_radius,
            g.max_turning_radius,
        )
        turn_sign = 1.0 if signed_radius > 0.0 else -1.0
        dir_sign = 1.0 if linear_x >= 0.0 else -1.0

        # Scale body angular speed so even the outermost wheel stays within motor limits
        outermost_r = max(
            r_abs + g.d4,
            math.hypot(r_abs + g.d1, g.d3),
            math.hypot(r_abs + g.d1, g.d2),
        )
        body_omega_mag = min(abs(linear_x) / r_abs, g.max_wheel_linear_vel / outermost_r)

        steering_map = {}
        wheel_vels = []
        for _, x, y, steer_attr in self._wheel_layout:
            lateral_offset = r_abs - turn_sign * y
            wheel_dist = math.hypot(x, lateral_offset)
            wheel_vels.append(dir_sign * body_omega_mag * wheel_dist / g.wheel_radius)
            if steer_attr is not None:
                angle = turn_sign * math.atan2(x, lateral_offset)
                steering_map[steer_attr] = _clamp(
                    angle, -g.max_steering_angle, g.max_steering_angle
                )

        return KinematicsOutput(
            wheels=WheelVelocities.from_sequence(wheel_vels),
            steering=SteeringAngles(**steering_map),
            mode='ackermann',
        )

    @staticmethod
    def apply_steering_guard(
        target_wheels: WheelVelocities,
        target_steering: SteeringAngles,
        measured_steering: SteeringAngles,
        full_speed_tol: float,
        hold_tol: float,
    ) -> Tuple[WheelVelocities, float]:
        """Scale or hold wheel velocities while steering servos slew toward target angles."""
        if full_speed_tol < 0.0 or hold_tol < full_speed_tol:
            raise ValueError(
                f'Expected 0 <= full_speed_tol ({full_speed_tol}) <= hold_tol ({hold_tol})'
            )

        max_err = max(
            abs(target - measured)
            for target, measured in zip(
                target_steering.as_tuple(), measured_steering.as_tuple()
            )
        )
        if max_err >= hold_tol:
            scale = 0.0
        elif max_err <= full_speed_tol:
            scale = 1.0
        else:
            scale = (hold_tol - max_err) / (hold_tol - full_speed_tol)

        if scale == 1.0:
            return target_wheels, 1.0
        if scale == 0.0:
            return WheelVelocities(), 0.0
        return WheelVelocities.from_sequence([v * scale for v in target_wheels.as_tuple()]), scale

    @staticmethod
    def rate_limit_wheels(
        target: WheelVelocities,
        previous: WheelVelocities,
        max_accel_rad_s2: float,
        dt: float,
    ) -> WheelVelocities:
        """Proportionally limit wheel acceleration so left/right speed ratios stay intact."""
        if max_accel_rad_s2 <= 0.0 or dt <= 0.0:
            return target

        max_step = max_accel_rad_s2 * dt
        deltas = [t - p for t, p in zip(target.as_tuple(), previous.as_tuple())]
        peak_delta = max(abs(d) for d in deltas)
        if peak_delta <= max_step:
            return target

        ratio = max_step / peak_delta
        limited = [p + d * ratio for p, d in zip(previous.as_tuple(), deltas)]
        return WheelVelocities.from_sequence(limited)

    def compute_body_twist(
        self,
        measured_wheels: WheelVelocities,
        measured_steering: SteeringAngles,
    ) -> Tuple[float, float]:
        """Estimate (linear_x [m/s], angular_z [rad/s]) via 6-wheel least squares."""
        r_w = self.geometry.wheel_radius
        s00 = 0.0
        s01 = 0.0
        s11 = 0.0
        b0 = 0.0
        b1 = 0.0

        for wheel_omega, (_, x, y, steer_attr) in zip(
            measured_wheels.as_tuple(), self._wheel_layout
        ):
            delta = getattr(measured_steering, steer_attr) if steer_attr is not None else 0.0
            c = math.cos(delta)
            s = math.sin(delta)
            a0 = c
            a1 = x * s - y * c
            u = r_w * wheel_omega

            s00 += a0 * a0
            s01 += a0 * a1
            s11 += a1 * a1
            b0 += a0 * u
            b1 += a1 * u

        det = s00 * s11 - s01 * s01
        if abs(det) < 1e-12:
            return 0.0, 0.0

        linear_x = (s11 * b0 - s01 * b1) / det
        angular_z = (s00 * b1 - s01 * b0) / det
        return linear_x, angular_z
