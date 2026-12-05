"""ROS 2 node and interface tests for RockerBogieControllerNode."""

import math
import time

from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.parameter import Parameter
from rocker_bogie_control.controller_node import RockerBogieControllerNode
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


@pytest.fixture(scope='module', autouse=True)
def ros_context():
    rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()


def _spin_until(executor, predicate, timeout_sec: float = 2.0) -> bool:
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.02)
        if predicate():
            return True
    return False


def _make_joint_state(wheel_map, steer_map, sec: int, nanosec: int = 0) -> JointState:
    msg = JointState()
    msg.header.stamp.sec = sec
    msg.header.stamp.nanosec = nanosec
    for name, val in steer_map.items():
        msg.name.append(name)
        msg.position.append(float(val))
        msg.velocity.append(0.0)
    for name, val in wheel_map.items():
        msg.name.append(name)
        msg.position.append(0.0)
        msg.velocity.append(float(val))
    return msg


def test_cmd_vel_publishes_6_wheel_and_4_steering_arrays():
    node = RockerBogieControllerNode(
        parameter_overrides=[
            Parameter('cmd_vel_topic', value='/cmd_vel_pub_sub_test'),
            Parameter('wheel_commands_topic', value='/wheel_pub_sub_test'),
            Parameter('steering_commands_topic', value='/steer_pub_sub_test'),
        ]
    )
    probe = rclpy.create_node('test_probe_pub_sub')
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(probe)

    received_wheels = []
    received_steer = []
    probe.create_subscription(
        Float64MultiArray, '/wheel_pub_sub_test', received_wheels.append, 10
    )
    probe.create_subscription(
        Float64MultiArray, '/steer_pub_sub_test', received_steer.append, 10
    )
    cmd_pub = probe.create_publisher(Twist, '/cmd_vel_pub_sub_test', 10)

    try:
        twist = Twist()
        twist.linear.x = 0.6
        twist.angular.z = 0.3

        def got_both_non_zero():
            cmd_pub.publish(twist)
            has_wheels = any(any(abs(v) > 1e-3 for v in m.data) for m in received_wheels)
            has_steer = any(any(abs(v) > 1e-3 for v in m.data) for m in received_steer)
            return has_wheels and has_steer

        assert _spin_until(executor, got_both_non_zero, timeout_sec=2.0)
        latest_wheels = received_wheels[-1].data
        latest_steer = received_steer[-1].data
        assert len(latest_wheels) == 6
        assert len(latest_steer) == 4

        expected = node.kin.twist_to_commands(0.6, 0.3)
        assert list(latest_wheels) == pytest.approx(expected.wheels.as_tuple())
        assert list(latest_steer) == pytest.approx(expected.steering.as_tuple())
    finally:
        executor.shutdown()
        probe.destroy_node()
        node.destroy_node()


def test_watchdog_stops_wheels_and_preserves_steering():
    node = RockerBogieControllerNode()
    try:
        twist = Twist()
        twist.linear.x = 0.4
        twist.angular.z = 0.4
        node._record_twist(twist, now_ns=1_000_000_000)

        wheels_active, steer_active = node.process_control_step(now_ns=1_100_000_000)
        assert all(w > 0.0 for w in wheels_active)
        assert steer_active[0] != 0.0

        # Exceed 0.5 s cmd_vel_timeout -> wheels drop to zero, steering stays held
        wheels_idle, steer_idle = node.process_control_step(now_ns=1_700_000_000)
        assert wheels_idle == pytest.approx([0.0] * 6)
        assert steer_idle == pytest.approx(steer_active)
    finally:
        node.destroy_node()


def test_steering_guard_holds_until_shuffled_joint_states_align():
    node = RockerBogieControllerNode()
    try:
        twist = Twist()
        twist.linear.x = 0.0
        twist.angular.z = 0.5
        node._record_twist(twist, now_ns=1_000_000_000)

        # Servos currently at 0.0 rad -> far from point-turn angles -> wheels held at 0
        zero_steer = {name: 0.0 for name in node.steering_joints}
        zero_wheels = {name: 0.0 for name in node.wheel_joints}
        node.process_joint_state(
            _make_joint_state(zero_wheels, zero_steer, sec=1), now_ns=1_000_000_000
        )
        wheels_held, steer_target = node.process_control_step(now_ns=1_020_000_000)
        assert wheels_held == pytest.approx([0.0] * 6)

        # Feed joint states in reverse order matching target steering angles -> wheels drive
        aligned_steer = dict(
            zip(reversed(node.steering_joints), reversed(steer_target))
        )
        node.process_joint_state(
            _make_joint_state(zero_wheels, aligned_steer, sec=1, nanosec=50_000_000),
            now_ns=1_050_000_000,
        )
        wheels_go, _ = node.process_control_step(now_ns=1_060_000_000)
        assert max(abs(w) for w in wheels_go) > 0.5
    finally:
        node.destroy_node()


def test_direction_signs_and_odom_integration():
    node = RockerBogieControllerNode(
        parameter_overrides=[
            Parameter('wheel_direction_signs', value=[-1.0, -1.0, -1.0, 1.0, 1.0, 1.0]),
            Parameter('steering_direction_signs', value=[-1.0, -1.0, 1.0, 1.0]),
        ]
    )
    try:
        twist = Twist()
        twist.linear.x = 0.5
        twist.angular.z = 0.25
        node._record_twist(twist, now_ns=1_000_000_000)
        wheels_cmd, steer_cmd = node.process_control_step(now_ns=1_010_000_000)

        # Left wheels & left servos should have inverted sign relative to REP-103 positive turn
        assert all(w < 0.0 for w in wheels_cmd[:3])
        assert all(w > 0.0 for w in wheels_cmd[3:])
        assert steer_cmd[0] < 0.0

        # Simulate hardware feedback echoing the signed commands at t=1.0s and t=2.0s (2 steps)
        steer_fb = dict(zip(node.steering_joints, steer_cmd))
        wheel_fb = dict(zip(node.wheel_joints, wheels_cmd))
        odom0 = node.process_joint_state(
            _make_joint_state(wheel_fb, steer_fb, sec=1), now_ns=1_000_000_000
        )
        assert isinstance(odom0, Odometry)
        assert odom0.twist.twist.linear.x == pytest.approx(0.5, abs=1e-6)
        assert odom0.twist.twist.angular.z == pytest.approx(0.25, abs=1e-6)
        assert odom0.pose.covariance[0] > 0.0
        assert odom0.twist.covariance[0] > 0.0

        for step in range(1, 5):
            odom = node.process_joint_state(
                _make_joint_state(
                    wheel_fb, steer_fb, sec=1, nanosec=step * 250_000_000
                ),
                now_ns=1_000_000_000 + step * 250_000_000,
            )
        # Over 1.0 second at v=0.5, w=0.25: moved forward & slightly left
        assert odom.pose.pose.position.x > 0.45
        assert odom.pose.pose.position.y > 0.05
        yaw = 2.0 * math.atan2(
            odom.pose.pose.orientation.z, odom.pose.pose.orientation.w
        )
        assert yaw == pytest.approx(0.25, abs=1e-6)

        # Timestamp jump backward (simulation reset) must not produce negative/NaN pose
        prev_x = odom.pose.pose.position.x
        odom_reset = node.process_joint_state(
            _make_joint_state(wheel_fb, steer_fb, sec=0, nanosec=100_000_000),
            now_ns=100_000_000,
        )
        assert odom_reset.pose.pose.position.x == pytest.approx(prev_x)
    finally:
        node.destroy_node()


def test_stamped_twist_mode():
    node = RockerBogieControllerNode(
        parameter_overrides=[
            Parameter('use_stamped_vel', value=True),
            Parameter('cmd_vel_topic', value='/cmd_vel_stamped_test'),
            Parameter('wheel_commands_topic', value='/wheel_stamped_test'),
            Parameter('steering_commands_topic', value='/steer_stamped_test'),
        ]
    )
    probe = rclpy.create_node('test_probe_stamped')
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(probe)

    received_wheels = []
    probe.create_subscription(
        Float64MultiArray, '/wheel_stamped_test', received_wheels.append, 10
    )
    cmd_pub = probe.create_publisher(TwistStamped, '/cmd_vel_stamped_test', 10)
    try:
        stamped = TwistStamped()
        stamped.twist.linear.x = 0.3
        stamped.twist.angular.z = 0.0

        def got_straight():
            cmd_pub.publish(stamped)
            return any(any(abs(v) > 1e-3 for v in m.data) for m in received_wheels)

        assert _spin_until(executor, got_straight, timeout_sec=2.0)
        assert list(received_wheels[-1].data) == pytest.approx([0.3 / 0.075] * 6)
    finally:
        executor.shutdown()
        probe.destroy_node()
        node.destroy_node()


def test_odom_publishes_without_steering_joints():
    node = RockerBogieControllerNode(
        parameter_overrides=[
            Parameter('odom_topic', value='/odom_no_steer_test'),
            Parameter('publish_tf', value=False),
        ]
    )
    try:
        wheel_fb = {name: 0.3 / 0.075 for name in node.wheel_joints}
        odom0 = node.process_joint_state(
            _make_joint_state(wheel_fb, {}, sec=1), now_ns=1_000_000_000
        )
        odom1 = node.process_joint_state(
            _make_joint_state(wheel_fb, {}, sec=1, nanosec=200_000_000),
            now_ns=1_200_000_000,
        )
        assert odom0 is not None and odom1 is not None
        assert odom1.twist.twist.linear.x == pytest.approx(0.3, abs=1e-4)
        assert odom1.pose.pose.position.x == pytest.approx(0.06, abs=1e-4)
    finally:
        node.destroy_node()
