#!/usr/bin/env python3
"""Live/bag odometry evaluator: prints Hz, path length, and start-to-end closure error."""

import math
import signal
import sys

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node


class OdomEvalNode(Node):
    """Tracks /odom metrics for closed-loop return-to-start ground-truth checks."""

    def __init__(self):
        super().__init__('odom_eval')
        self.start_xyz = None
        self.last_xyz = None
        self.path_len = 0.0
        self.count = 0
        self.lost_count = 0
        self.t0 = None
        self.create_subscription(Odometry, '/odom', self._on_odom, 50)

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        if any(math.isnan(v) for v in (p.x, p.y, p.z)) or msg.pose.covariance[0] > 9000.0:
            self.lost_count += 1
            return

        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = now
        self.count += 1

        xyz = (p.x, p.y, p.z)
        if self.start_xyz is None:
            self.start_xyz = xyz
        if self.last_xyz is not None:
            dx = xyz[0] - self.last_xyz[0]
            dy = xyz[1] - self.last_xyz[1]
            dz = xyz[2] - self.last_xyz[2]
            self.path_len += math.sqrt(dx * dx + dy * dy + dz * dz)
        self.last_xyz = xyz

    def report(self) -> None:
        if self.start_xyz is None or self.last_xyz is None or self.t0 is None:
            print('No valid /odom messages received.')
            return
        dt = max(1e-3, self.get_clock().now().nanoseconds * 1e-9 - self.t0)
        dx = self.last_xyz[0] - self.start_xyz[0]
        dy = self.last_xyz[1] - self.start_xyz[1]
        dz = self.last_xyz[2] - self.start_xyz[2]
        closure_err = math.sqrt(dx * dx + dy * dy + dz * dz)
        drift_pct = (100.0 * closure_err / self.path_len) if self.path_len > 0.05 else 0.0
        print(
            f'\n--- Odom Evaluation ---\n'
            f'Samples: {self.count} ({self.count / dt:.1f} Hz), Lost frames: {self.lost_count}\n'
            f'Path length: {self.path_len:.3f} m\n'
            f'Final pos: ({self.last_xyz[0]:.3f}, {self.last_xyz[1]:.3f}, {self.last_xyz[2]:.3f}) m\n'
            f'Return-to-start closure error: {closure_err:.3f} m ({drift_pct:.1f}% of path)\n'
        )


def main():
    rclpy.init()
    node = OdomEvalNode()
    signal.signal(signal.SIGINT, lambda *_: sys.exit(0))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.report()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
