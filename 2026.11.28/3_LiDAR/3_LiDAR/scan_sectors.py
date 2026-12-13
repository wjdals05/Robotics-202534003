"""LiDAR sectors and shared ROS 2 I/O for the avoidance examples."""

import math

from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def scan_sectors(scan):
    """Read the left/right front sectors and the rear 60-degree sector."""
    left, right, rear = [], [], []
    step = abs(scan.angle_increment)
    if not math.isfinite(scan.angle_min) or not math.isfinite(step) or step == 0.0:
        return left, right, rear
    if not 0.0 <= scan.range_min < scan.range_max < math.inf:
        return left, right, rear

    # 정면 0°를 기준으로 좌우 30°씩 나눈다. 인덱스를 각도로 바꿔 360점과 720점 스캔을 같은 방식으로 읽는다.
    half_width = math.pi / 6 + step * 0.01
    full_scan = step <= math.pi / 6 and step * len(scan.ranges) >= math.tau - step * 0.01

    for i, distance in enumerate(scan.ranges):
        # 각도를 ±π 안으로 옮기면 350°는 -10°가 되어 오른쪽 전방으로 분류된다.
        angle = math.remainder(scan.angle_min + i * scan.angle_increment, math.tau)
        # 이 실습에서는 +∞를 최대 거리, -∞를 너무 가까운 물체로 처리한다. NaN은 후진 허가에 쓰지 않는다.
        if distance == math.inf:
            distance = scan.range_max
        elif distance == -math.inf:
            distance = 0.0
        elif not scan.range_min <= distance <= scan.range_max:
            distance = None

        if 0.0 <= angle <= half_width and distance is not None:
            left.append(distance)
        elif -half_width <= angle < 0.0 and distance is not None:
            right.append(distance)
        elif full_scan and abs(angle) >= math.pi - half_width:
            # Unknown rear measurements must prevent reverse motion.
            rear.append(distance)
    return left, right, rear


def choose_turn(left, right):
    """Return +1 for left or -1 for right using the average clearance."""
    return 1 if sum(left) / len(left) > sum(right) / len(right) else -1


def yaw_from_orientation(q):
    """Extract yaw from a finite, nonzero quaternion."""
    norm_sq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w
    if not math.isfinite(norm_sq) or norm_sq < 1.0e-12:
        return None
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        norm_sq - 2.0 * (q.y * q.y + q.z * q.z),
    )


class ScanAvoider(Node):
    """Publish a motion decision on scan reception and stop if scans cease."""

    def __init__(self, name):
        super().__init__(name)
        self.front_threshold = 0.25
        self.linear_speed = 0.2
        self.angular_speed = 0.5
        self.last_scan_time = None

        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data,
        )
        # 센서가 끊기면 콜백 자체가 오지 않으므로 별도 타이머에서 마지막 수신 시각을 확인한다.
        self.scan_timer = self.create_timer(0.1, self.check_scan_timeout)

    def scan_callback(self, scan):
        """Use the new scan to publish a stamped velocity command."""
        now = self.get_clock().now()
        self.last_scan_time = now
        linear, angular = self.motion_from_scan(scan, now)
        self.publish_velocity(now, linear, angular)

    def check_scan_timeout(self):
        """Send a stop once after 0.5 seconds without a scan."""
        if self.last_scan_time is None:
            return
        now = self.get_clock().now()
        if not 0 <= (now - self.last_scan_time).nanoseconds < 500_000_000:
            self.publish_velocity(now, 0.0, 0.0)
            self.last_scan_time = None

    def publish_velocity(self, now, linear, angular):
        """Send a TwistStamped command to the classroom simulator."""
        cmd = TwistStamped()
        cmd.header.stamp = now.to_msg()
        # 차동 구동에서 x는 전진 속도(m/s), z는 회전 속도(rad/s)다. 양의 z는 좌회전이다.
        cmd.twist.linear.x = linear
        cmd.twist.angular.z = angular
        self.cmd_pub.publish(cmd)


def run_node(node_type, args=None):
    """Run one of the three avoidance nodes."""
    rclpy.init(args=args)
    node = node_type()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
