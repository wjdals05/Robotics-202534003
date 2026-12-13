"""Recovery motion for repeated avoidance turns near the same position."""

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


class SimpleEscape(ScanAvoider):
    """Use yaw turns and add a reverse maneuver after repeated blockage."""

    def __init__(self):
        super().__init__('simple_escape')
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, qos_profile_sensor_data,
        )
        self.state = 'MOVE'
        self.current_yaw = None
        self.current_position = None
        self.odom_time = None
        self.target_yaw = None
        self.rotation_angle = math.pi / 6
        self.yaw_tolerance = 0.05

        self.turn_count = 0
        self.turn_position = None
        self.escape_start = None
        self.escape_time = 1.0
        # 평소 30° 대신 탈출할 때는 150°를 돌아 같은 장애물을 다시 향할 가능성을 줄인다.
        self.escape_rotation_angle = 5 * math.pi / 6

    def odom_callback(self, msg):
        """Store the robot's latest position and yaw."""
        pose = msg.pose.pose
        self.current_yaw = yaw_from_orientation(pose.orientation)
        self.current_position = (pose.position.x, pose.position.y)
        self.odom_time = self.get_clock().now()

    def motion_from_scan(self, scan, now):
        """Choose the current command for MOVE, TURN, or ESCAPE."""
        if self.current_yaw is None or not all(map(math.isfinite, self.current_position)):
            return 0.0, 0.0
        if not 0 <= (now - self.odom_time).nanoseconds < 1_000_000_000:
            return 0.0, 0.0

        left, right, rear = scan_sectors(scan)
        if not (left and right):
            return 0.0, 0.0

        if self.state == 'TURN':
            error = math.remainder(self.target_yaw - self.current_yaw, math.tau)
            if abs(error) <= self.yaw_tolerance:
                self.state = 'MOVE'
                return 0.0, 0.0
            ratio = max(-1.0, min(1.0, error / self.rotation_angle))
            return 0.0, self.angular_speed * ratio

        # 같은 위치에서 회전을 반복하면 코너에 갇혔다고 본다. 뒤가 확인된 동안만 최대 1초 후진한다.
        if self.state == 'ESCAPE':
            elapsed = (now - self.escape_start).nanoseconds / 1_000_000_000
            rear_clear = rear and all(
                distance is not None and distance > self.front_threshold for distance in rear
            )
            if 0.0 <= elapsed < self.escape_time and rear_clear:
                return -self.linear_speed / 2, 0.0
            direction = choose_turn(left, right)
            self.target_yaw = self.current_yaw + direction * self.escape_rotation_angle
            self.state = 'TURN'
            return 0.0, 0.0

        if min(left + right) > self.front_threshold:
            return self.linear_speed, 0.0

        # Count avoidance turns while the robot remains near the same position.
        if (
            self.turn_position is None
            or math.dist(self.turn_position, self.current_position) >= 0.10
        ):
            self.turn_position = self.current_position
            self.turn_count = 0

        # 10 cm 이상 이동하면 앞에서 횟수를 초기화한다. 같은 자리에서 두 번 돌고 다시 막힐 때 탈출한다.
        if self.turn_count >= 2:
            self.state = 'ESCAPE'
            self.escape_start = now
            self.turn_count = 0
            self.turn_position = None
            return 0.0, 0.0

        self.turn_count += 1
        self.state = 'TURN'
        direction = choose_turn(left, right)
        self.target_yaw = self.current_yaw + direction * self.rotation_angle
        return 0.0, direction * self.angular_speed


def main(args=None):
    """Start the avoidance example with an escape state."""
    run_node(SimpleEscape, args)


if __name__ == '__main__':
    main()
