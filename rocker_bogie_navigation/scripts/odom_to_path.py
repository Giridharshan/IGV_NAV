#!/usr/bin/env python3
"""Converts Odometry messages into a continuous 3D nav_msgs/Path for RViz/Foxglove."""

import math

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.node import Node


class OdomToPathNode(Node):
    """Accumulates 3D odometry poses into a Path when motion exceeds min_dist."""

    def __init__(self):
        super().__init__('odom_to_path')
        self.declare_parameter('min_dist', 0.02)
        self.declare_parameter('max_poses', 2000)
        self._min_dist = float(self.get_parameter('min_dist').value)
        self._max_poses = int(self.get_parameter('max_poses').value)

        self._path = Path()
        self._last_xyz = None

        self._pub = self.create_publisher(Path, 'trajectory', 10)
        self.create_subscription(Odometry, 'odom', self._on_odom, 20)

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        if self._last_xyz is not None:
            dx = p.x - self._last_xyz[0]
            dy = p.y - self._last_xyz[1]
            dz = p.z - self._last_xyz[2]
            if math.sqrt(dx * dx + dy * dy + dz * dz) < self._min_dist:
                return

        self._last_xyz = (p.x, p.y, p.z)
        ps = PoseStamped()
        ps.header = msg.header
        ps.pose = msg.pose.pose

        self._path.header = msg.header
        self._path.poses.append(ps)
        if len(self._path.poses) > self._max_poses:
            self._path.poses.pop(0)
        self._pub.publish(self._path)


def main(args=None):
    rclpy.init(args=args)
    node = OdomToPathNode()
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
