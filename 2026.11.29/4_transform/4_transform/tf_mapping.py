"""Transform LaserScan returns into a common TF frame for the mapping lab."""

from collections import deque
import math

from geometry_msgs.msg import Point, PointStamped
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_geometry_msgs import do_transform_point
import tf2_ros
from visualization_msgs.msg import Marker, MarkerArray


def scan_points(msg: LaserScan, transform):
    if not math.isfinite(msg.angle_min) or not math.isfinite(msg.angle_increment):
        return

    point = PointStamped()
    point.header = msg.header

    for i, distance in enumerate(msg.ranges):
        if not math.isfinite(distance) or not msg.range_min <= distance <= msg.range_max:
            continue

        # 극좌표 (r, θ)를 센서 기준의 (r cos θ, r sin θ)로 바꾼 뒤 같은 시각의 TF로 옮긴다.
        angle = msg.angle_min + i * msg.angle_increment
        point.point.x = distance * math.cos(angle)
        point.point.y = distance * math.sin(angle)
        point.point.z = 0.0
        mapped = do_transform_point(point, transform).point
        yield i, mapped


class TFMapping(Node):
    """Print transformed scan points and optionally accumulate them for RViz."""

    def __init__(self):
        super().__init__('tf_mapping')
        self.target_frame = self.declare_parameter('target_frame', 'hello_odom').value
        self.log_points = self.declare_parameter('log_points', True).value
        show_markers = self.declare_parameter('publish_markers', True).value

        self.tf_buffer = tf2_ros.Buffer(node=self)
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        # 최근 2,000개 점만 남겨 메모리 사용량을 제한한다. RViz의 점 흔적은 점유 확률을 갱신한 격자 지도와 다르다.
        self.points = deque(maxlen=2000)
        self.marker_pub = None
        if show_markers:
            self.marker_pub = self.create_publisher(MarkerArray, '/lidar_points', 10)
        self.sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data
        )

    def scan_callback(self, msg: LaserScan):
        """Use one transform for the scan and keep the original beam indices."""
        if not msg.header.frame_id:
            self.get_logger().warning('/scan has no frame_id', throttle_duration_sec=2.0)
            return

        try:
            transform = self.tf_buffer.lookup_transform(
                self.target_frame,
                msg.header.frame_id,
                Time.from_msg(msg.header.stamp),
                timeout=Duration(seconds=0.1),
            )
        except tf2_ros.TransformException as exc:
            self.get_logger().warning(f'TF not ready: {exc}', throttle_duration_sec=2.0)
            return

        coordinates = []
        valid_points = 0
        for i, mapped in scan_points(msg, transform):
            valid_points += 1

            if self.log_points:
                coordinates.append(f'[{i}] ({mapped.x:.2f}, {mapped.y:.2f}, {mapped.z:.2f})')
            if self.marker_pub is not None:
                # RViz shows a 2D footprint while the log keeps the transformed z.
                self.points.append(Point(x=mapped.x, y=mapped.y, z=0.0))

        if self.log_points:
            self.get_logger().info(
                f'{msg.header.frame_id} -> {self.target_frame}: '
                f'{valid_points}/{len(msg.ranges)} points (m)\n' + '\n'.join(coordinates),
                throttle_duration_sec=2.0,
            )
        if self.marker_pub is not None and valid_points:
            self.publish_markers(transform.header.stamp)

    def publish_markers(self, stamp):
        """Replace the current sphere list with the latest 2,000 endpoints."""
        marker = Marker()
        marker.header.frame_id = self.target_frame
        marker.header.stamp = stamp
        marker.ns = 'lidar_points'
        marker.id = 0
        marker.type = Marker.SPHERE_LIST
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.05
        marker.scale.y = 0.05
        marker.scale.z = 0.05
        marker.color.r = 1.0
        marker.color.g = 0.2
        marker.color.b = 0.2
        marker.color.a = 1.0
        marker.points = list(self.points)
        self.marker_pub.publish(MarkerArray(markers=[marker]))


def main(args=None):
    """Receive TF messages even while a scan waits for its transform."""
    rclpy.init(args=args)
    node = TFMapping()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
