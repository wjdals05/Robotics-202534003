"""Obstacle avoidance with a 30-degree turn measured by odometry."""

import math

from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data

if __package__:
    from .scan_sectors import (
        ScanAvoider, choose_turn, run_node, scan_sectors, yaw_from_orientation,
    )
else:
    from scan_sectors import (
        ScanAvoider, choose_turn, run_node, scan_sectors, yaw_from_orientation,
    )


class SimpleYawObstacleAvoider(ScanAvoider):
    """Hold a turn target until the current yaw reaches its tolerance."""

    def __init__(self):
        super().__init__('simple_yaw_obstacle_avoider')
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, qos_profile_sensor_data,
        )
        self.current_yaw = None
        self.odom_time = None
        self.target_yaw = None
        self.rotation_angle = math.pi / 6
        self.yaw_tolerance = 0.05

    def odom_callback(self, msg):
        """Read the current orientation from /odom."""
        self.current_yaw = yaw_from_orientation(msg.pose.pose.orientation)
        self.odom_time = self.get_clock().now()

    def motion_from_scan(self, scan, now):
        """Use MOVE when there is no target and TURN while a target is set."""
        if self.current_yaw is None or not 0 <= (now - self.odom_time).nanoseconds < 1_000_000_000:
            return 0.0, 0.0

        left, right, _ = scan_sectors(scan)
        if not (left and right):
            return 0.0, 0.0

        # 처음 막힌 순간의 yaw에 30°를 더하거나 뺀다. 회전 도중 목표를 계속 갱신하면 끝나지 않는다.
        if self.target_yaw is None:
            if min(left + right) > self.front_threshold:
                return self.linear_speed, 0.0
            self.target_yaw = self.current_yaw + choose_turn(left, right) * self.rotation_angle

        # 179°에서 -179°로 갈 때 필요한 최단 회전은 +2°다. ±π 경계를 넘는 차이를 보정한다.
        error = math.remainder(self.target_yaw - self.current_yaw, math.tau)
        if abs(error) <= self.yaw_tolerance:
            self.target_yaw = None
            return 0.0, 0.0
        ratio = max(-1.0, min(1.0, error / self.rotation_angle))
        return 0.0, self.angular_speed * ratio


def main(args=None):
    """Start the yaw-based avoidance example."""
    run_node(SimpleYawObstacleAvoider, args)


if __name__ == '__main__':
    main()
