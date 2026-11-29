import math

from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf_transformations import euler_from_quaternion


class SimpleYawObstacleAvoider(Node):
    def __init__(self):
        super().__init__('simple_yaw_obstacle_avoider')

        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, qos_profile_sensor_data)

        self.state = "MOVE"

        self.front_threshold = 0.25
        self.linear_speed = 0.2
        self.angular_speed = 0.5

        self.current_yaw = 0.0
        self.target_yaw = 0.0
        self.yaw_tolerance = 0.05
        self.rotation_angle = math.pi / 6
        self.current_position = None
        self.odom_time = None

        self.turn_count = 0
        self.turn_position = None
        self.escape_start = None
        self.escape_time = 1.0
        self.escape_rotation_angle = 5 * math.pi / 6

    def odom_callback(self, msg: Odometry):
        q = msg.pose.pose.orientation
        quat = [q.x, q.y, q.z, q.w]
        _, _, self.current_yaw = euler_from_quaternion(quat)
        position = msg.pose.pose.position
        self.current_position = (position.x, position.y)
        self.odom_time = self.get_clock().now()

    def scan_callback(self, scan: LaserScan):
        ts = TwistStamped()
        now = self.get_clock().now()
        ts.header.stamp = now.to_msg()

        if self.odom_time is None or (now - self.odom_time).nanoseconds > 1_000_000_000:
            self.cmd_pub.publish(ts)
            return

        # The class scan starts at 0 degrees and covers 360 degrees in 360 samples.
        if len(scan.ranges) != 360 or abs(scan.angle_min) > 0.01 or abs(scan.angle_max - math.tau) > 0.03:
            self.cmd_pub.publish(ts)
            return

        left_ranges = scan.ranges[:31]
        left_vals = [distance for distance in left_ranges if math.isfinite(distance)]
        left_avg = sum(left_vals) / len(left_vals) if left_vals else 0.0

        right_ranges = scan.ranges[-30:]
        right_vals = [distance for distance in right_ranges if math.isfinite(distance)]
        right_avg = sum(right_vals) / len(right_vals) if right_vals else 0.0

        front_vals = [distance for distance in left_ranges + right_ranges if not math.isnan(distance)]
        front_min = min(front_vals) if front_vals else 0.0

        if self.state == "TURN":
            angle_diff = self.normalize_angle(self.target_yaw - self.current_yaw)

            if abs(angle_diff) > self.yaw_tolerance:
                turn_ratio = max(-1.0, min(1.0, angle_diff / self.rotation_angle))
                ts.twist.angular.z = self.angular_speed * turn_ratio
            else:
                self.state = "MOVE"

        elif self.state == "ESCAPE":
            rear_vals = scan.ranges[150:211]
            elapsed = (now - self.escape_start).nanoseconds / 1_000_000_000

            if 0.0 <= elapsed < self.escape_time and all(distance > self.front_threshold for distance in rear_vals):
                ts.twist.linear.x = -self.linear_speed / 2
            else:
                turn_dir = 1 if left_avg > right_avg else -1
                self.target_yaw = self.normalize_angle(self.current_yaw + turn_dir * self.escape_rotation_angle)
                self.state = "TURN"

        else:
            if front_min > self.front_threshold:
                ts.twist.linear.x = self.linear_speed
                ts.twist.angular.z = 0.0
            else:
                # Count turns near the same position, even if the front briefly clears.
                if self.turn_position is None or math.dist(self.current_position, self.turn_position) >= 0.10:
                    self.turn_position = self.current_position
                    self.turn_count = 0

                if self.turn_count >= 2:
                    self.state = "ESCAPE"
                    self.escape_start = now
                    self.turn_count = 0
                    self.turn_position = None
                else:
                    self.state = "TURN"
                    self.turn_count += 1

                    turn_dir = 1 if left_avg > right_avg else -1
                    self.target_yaw = self.normalize_angle(self.current_yaw + turn_dir * self.rotation_angle)

                    ts.twist.linear.x = 0.0
                    ts.twist.angular.z = self.angular_speed * turn_dir

        self.cmd_pub.publish(ts)

    def normalize_angle(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))


def main():
    rclpy.init()
    node = SimpleYawObstacleAvoider()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
