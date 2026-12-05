"""ROS 2 Jazzy controller node converting /cmd_vel into 6 wheel + 4 steering commands."""

from __future__ import annotations

import math
from typing import List, Optional, Sequence, Tuple

from geometry_msgs.msg import TransformStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rocker_bogie_control.kinematics import (
    OdometryState,
    RockerBogieKinematics,
    RoverGeometry,
    SteeringAngles,
    WheelVelocities,
)
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
import tf2_ros


_DEFAULT_WHEEL_JOINTS = [
    'front_wheel_joint_left',
    'middle_wheel_joint_left',
    'rear_wheel_joint_left',
    'front_wheel_joint_right',
    'middle_wheel_joint_right',
    'rear_wheel_joint_right',
]
_DEFAULT_STEERING_JOINTS = [
    'front_steer_joint_left',
    'rear_steer_joint_left',
    'front_steer_joint_right',
    'rear_steer_joint_right',
]
_DEFAULT_POSE_COV_DIAG = [0.01, 0.01, 1e6, 1e6, 1e6, 0.03]
_DEFAULT_TWIST_COV_DIAG = [0.01, 1e6, 1e6, 1e6, 1e6, 0.03]


def _make_diagonal_covariance(diagonal: Sequence[float]) -> List[float]:
    if len(diagonal) != 6:
        raise ValueError(f'Expected 6 diagonal covariance entries, got {len(diagonal)}')
    cov = [0.0] * 36
    for idx, val in enumerate(diagonal):
        cov[idx * 6 + idx] = float(val)
    return cov


def _ns_to_stamp(stamp_ns: int, msg_cls):
    stamp = msg_cls()
    stamp.sec = int(stamp_ns // 1_000_000_000)
    stamp.nanosec = int(stamp_ns % 1_000_000_000)
    return stamp


class RockerBogieControllerNode(Node):
    """Bridges /cmd_vel and /joint_states to ros2_control arrays and /odom."""

    def __init__(self, **kwargs):
        super().__init__('rocker_bogie_controller', **kwargs)
        self._declare_node_parameters()
        self._load_parameters()

        self.kin = RockerBogieKinematics(self.geometry)
        self._odom_state = OdometryState()
        self._last_steering = SteeringAngles()
        self._last_wheels = WheelVelocities()
        self._measured_steering: Optional[SteeringAngles] = None

        self._cmd_linear_x = 0.0
        self._cmd_angular_z = 0.0
        self._last_cmd_time_ns: Optional[int] = None
        self._last_control_time_ns: Optional[int] = None
        self._last_odom_time_ns: Optional[int] = None

        self.wheel_pub = self.create_publisher(
            Float64MultiArray, self.wheel_commands_topic, 10
        )
        self.steering_pub = self.create_publisher(
            Float64MultiArray, self.steering_commands_topic, 10
        )

        self.odom_pub = None
        self.tf_broadcaster = None
        if self.enable_odometry:
            self.odom_pub = self.create_publisher(Odometry, self.odom_topic, 10)
            if self.publish_tf:
                self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        if self.use_stamped_vel:
            self.cmd_sub = self.create_subscription(
                TwistStamped, self.cmd_vel_topic, self._cmd_stamped_cb, 10
            )
        else:
            self.cmd_sub = self.create_subscription(
                Twist, self.cmd_vel_topic, self._cmd_cb, 10
            )

        self.joint_state_sub = self.create_subscription(
            JointState, self.joint_states_topic, self._joint_state_cb, 10
        )
        self.control_timer = self.create_timer(
            1.0 / self.control_rate_hz, self._control_timer_cb
        )

        self.get_logger().info(
            f'rocker_bogie_controller ready: cmd_vel={self.cmd_vel_topic} '
            f'({"TwistStamped" if self.use_stamped_vel else "Twist"}), '
            f'wheels={self.wheel_commands_topic}, steering={self.steering_commands_topic}'
        )

    def _declare_node_parameters(self) -> None:
        self.declare_parameters(
            namespace='',
            parameters=[
                ('rover.d1', 0.177),
                ('rover.d2', 0.310),
                ('rover.d3', 0.274),
                ('rover.d4', 0.253),
                ('rover.wheel_radius', 0.075),
                ('rover.min_turning_radius', 0.45),
                ('rover.max_turning_radius', 25.0),
                ('rover.max_steering_angle', 1.15),
                ('rover.max_wheel_angular_vel', 23.35),
                ('rover.linear_deadband', 1e-3),
                ('rover.angular_deadband', 1e-3),
                ('cmd_vel_topic', '/cmd_vel'),
                ('use_stamped_vel', False),
                ('wheel_commands_topic', '/wheel_controller/commands'),
                ('steering_commands_topic', '/steering_controller/commands'),
                ('joint_states_topic', '/joint_states'),
                ('odom_topic', '/odom'),
                ('wheel_joints', _DEFAULT_WHEEL_JOINTS),
                ('steering_joints', _DEFAULT_STEERING_JOINTS),
                ('wheel_direction_signs', [1.0] * 6),
                ('steering_direction_signs', [1.0] * 4),
                ('control_rate_hz', 50.0),
                ('cmd_vel_timeout', 0.5),
                ('center_steering_on_stop', False),
                ('max_wheel_accel', 0.0),
                ('steering_guard_enabled', True),
                ('steering_align_full_speed_tol', 0.08),
                ('steering_align_hold_tol', 0.30),
                ('require_joint_states_for_drive', False),
                ('enable_odometry', True),
                ('publish_tf', True),
                ('odom_frame_id', 'odom'),
                ('base_frame_id', 'base_footprint'),
                ('max_odom_dt', 0.5),
                ('pose_covariance_diagonal', _DEFAULT_POSE_COV_DIAG),
                ('twist_covariance_diagonal', _DEFAULT_TWIST_COV_DIAG),
            ],
        )

    def _load_parameters(self) -> None:
        self.geometry = RoverGeometry(
            d1=float(self.get_parameter('rover.d1').value),
            d2=float(self.get_parameter('rover.d2').value),
            d3=float(self.get_parameter('rover.d3').value),
            d4=float(self.get_parameter('rover.d4').value),
            wheel_radius=float(self.get_parameter('rover.wheel_radius').value),
            min_turning_radius=float(self.get_parameter('rover.min_turning_radius').value),
            max_turning_radius=float(self.get_parameter('rover.max_turning_radius').value),
            max_steering_angle=float(self.get_parameter('rover.max_steering_angle').value),
            max_wheel_angular_vel=float(
                self.get_parameter('rover.max_wheel_angular_vel').value
            ),
            linear_deadband=float(self.get_parameter('rover.linear_deadband').value),
            angular_deadband=float(self.get_parameter('rover.angular_deadband').value),
        )

        self.cmd_vel_topic = str(self.get_parameter('cmd_vel_topic').value)
        self.use_stamped_vel = bool(self.get_parameter('use_stamped_vel').value)
        self.wheel_commands_topic = str(self.get_parameter('wheel_commands_topic').value)
        self.steering_commands_topic = str(
            self.get_parameter('steering_commands_topic').value
        )
        self.joint_states_topic = str(self.get_parameter('joint_states_topic').value)
        self.odom_topic = str(self.get_parameter('odom_topic').value)

        self.wheel_joints = [str(n) for n in self.get_parameter('wheel_joints').value]
        self.steering_joints = [str(n) for n in self.get_parameter('steering_joints').value]
        self.wheel_direction_signs = [
            float(v) for v in self.get_parameter('wheel_direction_signs').value
        ]
        self.steering_direction_signs = [
            float(v) for v in self.get_parameter('steering_direction_signs').value
        ]
        if len(self.wheel_joints) != 6 or len(self.wheel_direction_signs) != 6:
            raise ValueError('wheel_joints and wheel_direction_signs must each have 6 items')
        if len(self.steering_joints) != 4 or len(self.steering_direction_signs) != 4:
            raise ValueError('steering_joints and steering_direction_signs must each have 4 items')

        self.control_rate_hz = float(self.get_parameter('control_rate_hz').value)
        if self.control_rate_hz <= 0.0:
            raise ValueError('control_rate_hz must be positive')
        self.cmd_vel_timeout = float(self.get_parameter('cmd_vel_timeout').value)
        self._cmd_vel_timeout_ns = int(max(0.0, self.cmd_vel_timeout) * 1e9)
        self.center_steering_on_stop = bool(
            self.get_parameter('center_steering_on_stop').value
        )
        self.max_wheel_accel = float(self.get_parameter('max_wheel_accel').value)

        self.steering_guard_enabled = bool(
            self.get_parameter('steering_guard_enabled').value
        )
        self.steering_align_full_speed_tol = float(
            self.get_parameter('steering_align_full_speed_tol').value
        )
        self.steering_align_hold_tol = float(
            self.get_parameter('steering_align_hold_tol').value
        )
        self.require_joint_states_for_drive = bool(
            self.get_parameter('require_joint_states_for_drive').value
        )

        self.enable_odometry = bool(self.get_parameter('enable_odometry').value)
        self.publish_tf = bool(self.get_parameter('publish_tf').value)
        self.odom_frame_id = str(self.get_parameter('odom_frame_id').value)
        self.base_frame_id = str(self.get_parameter('base_frame_id').value)
        self.max_odom_dt = float(self.get_parameter('max_odom_dt').value)
        self._pose_cov = _make_diagonal_covariance(
            self.get_parameter('pose_covariance_diagonal').value
        )
        self._twist_cov = _make_diagonal_covariance(
            self.get_parameter('twist_covariance_diagonal').value
        )

    def _record_twist(self, twist: Twist, now_ns: int) -> None:
        lx = float(twist.linear.x)
        az = float(twist.angular.z)
        if not (math.isfinite(lx) and math.isfinite(az)):
            self.get_logger().warn(
                'Ignoring non-finite Twist command', throttle_duration_sec=2.0
            )
            return
        self._cmd_linear_x = lx
        self._cmd_angular_z = az
        self._last_cmd_time_ns = now_ns

    def _cmd_cb(self, msg: Twist) -> None:
        self._record_twist(msg, self.get_clock().now().nanoseconds)

    def _cmd_stamped_cb(self, msg: TwistStamped) -> None:
        self._record_twist(msg.twist, self.get_clock().now().nanoseconds)

    def _control_timer_cb(self) -> None:
        self.process_control_step(self.get_clock().now().nanoseconds)

    def process_control_step(self, now_ns: int) -> Tuple[List[float], List[float]]:
        """Compute and publish one 6-wheel + 4-servo command frame."""
        dt = 0.0
        if self._last_control_time_ns is not None and now_ns >= self._last_control_time_ns:
            dt = (now_ns - self._last_control_time_ns) / 1e9
        self._last_control_time_ns = now_ns

        active = False
        if self._last_cmd_time_ns is not None and now_ns >= self._last_cmd_time_ns:
            active = (now_ns - self._last_cmd_time_ns) <= self._cmd_vel_timeout_ns
        elif self._last_cmd_time_ns is not None:
            # Simulation clock reset detected; drop active command safely.
            self._last_cmd_time_ns = None

        linear_x = self._cmd_linear_x if active else 0.0
        angular_z = self._cmd_angular_z if active else 0.0

        kin_out = self.kin.twist_to_commands(
            linear_x,
            angular_z,
            last_steering=self._last_steering,
            center_on_stop=self.center_steering_on_stop,
        )
        self._last_steering = kin_out.steering

        target_wheels = kin_out.wheels
        if self.steering_guard_enabled and kin_out.mode != 'stop':
            if self._measured_steering is not None:
                target_wheels, _ = self.kin.apply_steering_guard(
                    target_wheels,
                    kin_out.steering,
                    self._measured_steering,
                    self.steering_align_full_speed_tol,
                    self.steering_align_hold_tol,
                )
            elif self.require_joint_states_for_drive:
                target_wheels = WheelVelocities()

        ramped_wheels = self.kin.rate_limit_wheels(
            target_wheels, self._last_wheels, self.max_wheel_accel, dt
        )
        self._last_wheels = ramped_wheels

        wheel_data = [
            val * sign
            for val, sign in zip(ramped_wheels.as_tuple(), self.wheel_direction_signs)
        ]
        steering_data = [
            val * sign
            for val, sign in zip(kin_out.steering.as_tuple(), self.steering_direction_signs)
        ]

        wheel_msg = Float64MultiArray()
        wheel_msg.data = wheel_data
        self.wheel_pub.publish(wheel_msg)

        steering_msg = Float64MultiArray()
        steering_msg.data = steering_data
        self.steering_pub.publish(steering_msg)

        return wheel_data, steering_data

    def _extract_joint_feedback(
        self, msg: JointState
    ) -> Tuple[Optional[SteeringAngles], Optional[WheelVelocities]]:
        pos_map = {}
        vel_map = {}
        num_pos = len(msg.position)
        num_vel = len(msg.velocity)
        for idx, name in enumerate(msg.name):
            if idx < num_pos:
                pos_map[name] = float(msg.position[idx])
            if idx < num_vel:
                vel_map[name] = float(msg.velocity[idx])

        steering = None
        if all(name in pos_map for name in self.steering_joints):
            steering = SteeringAngles.from_sequence(
                [
                    pos_map[name] * sign
                    for name, sign in zip(
                        self.steering_joints, self.steering_direction_signs
                    )
                ]
            )

        wheels = None
        if all(name in vel_map for name in self.wheel_joints):
            wheels = WheelVelocities.from_sequence(
                [
                    vel_map[name] * sign
                    for name, sign in zip(self.wheel_joints, self.wheel_direction_signs)
                ]
            )

        return steering, wheels

    def _joint_state_cb(self, msg: JointState) -> None:
        self.process_joint_state(msg, self.get_clock().now().nanoseconds)

    def process_joint_state(
        self, msg: JointState, now_ns: int
    ) -> Optional[Odometry]:
        """Update steering feedback and publish wheel odometry if enabled."""
        steering, wheels = self._extract_joint_feedback(msg)
        if steering is not None:
            self._measured_steering = steering

        if not self.enable_odometry or wheels is None:
            return None

        # Fall back to straight (0.0 rad) steering when running in drive-only mode.
        steering_for_odom = steering if steering is not None else SteeringAngles()

        msg_stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        stamp_ns = msg_stamp_ns if msg_stamp_ns > 0 else now_ns

        dt = 0.0
        if self._last_odom_time_ns is not None:
            raw_dt = (stamp_ns - self._last_odom_time_ns) / 1e9
            if 0.0 <= raw_dt <= self.max_odom_dt:
                dt = raw_dt
        self._last_odom_time_ns = stamp_ns

        linear_x, angular_z = self.kin.compute_body_twist(wheels, steering_for_odom)
        self._odom_state.step(linear_x, angular_z, dt)

        qz = math.sin(0.5 * self._odom_state.yaw)
        qw = math.cos(0.5 * self._odom_state.yaw)
        stamp_msg = _ns_to_stamp(stamp_ns, type(msg.header.stamp))

        odom = Odometry()
        odom.header.stamp = stamp_msg
        odom.header.frame_id = self.odom_frame_id
        odom.child_frame_id = self.base_frame_id
        odom.pose.pose.position.x = self._odom_state.x
        odom.pose.pose.position.y = self._odom_state.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.pose.covariance = list(self._pose_cov)
        odom.twist.twist.linear.x = linear_x
        odom.twist.twist.angular.z = angular_z
        odom.twist.covariance = list(self._twist_cov)

        if self.odom_pub is not None:
            self.odom_pub.publish(odom)

        if self.tf_broadcaster is not None:
            tf_msg = TransformStamped()
            tf_msg.header.stamp = stamp_msg
            tf_msg.header.frame_id = self.odom_frame_id
            tf_msg.child_frame_id = self.base_frame_id
            tf_msg.transform.translation.x = self._odom_state.x
            tf_msg.transform.translation.y = self._odom_state.y
            tf_msg.transform.rotation.z = qz
            tf_msg.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf_msg)

        return odom


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RockerBogieControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
