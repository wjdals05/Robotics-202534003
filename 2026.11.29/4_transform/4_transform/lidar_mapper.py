from collections import deque

import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
import tf2_ros
from visualization_msgs.msg import Marker, MarkerArray

if __package__:
    from .tf_mapping import scan_points
else:
    from tf_mapping import scan_points


class LidarMapper(Node):
    def __init__(self):
        super().__init__('lidar_mapper')

        self.sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data
        )
        self.marker_pub = self.create_publisher(MarkerArray, '/lidar_points', 10)

        self.tf_buffer = tf2_ros.Buffer(node=self)
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.points = deque(maxlen=2000)

    def scan_callback(self, msg: LaserScan):
        if not msg.header.frame_id:
            self.get_logger().warning('/scan has no frame_id', throttle_duration_sec=2.0)
            return

        try:
            # 로봇이 이동 중이면 가장 최근 TF를 쓸 때 벽이 겹쳐 보인다. 스캔 시각의 센서 → odom 변환을 요청한다.
            transform = self.tf_buffer.lookup_transform(
                'odom', msg.header.frame_id, Time.from_msg(msg.header.stamp),
                timeout=Duration(seconds=0.1)
            )
        except tf2_ros.TransformException as e:
            self.get_logger().warning(f'TF not ready: {e}', throttle_duration_sec=2.0)
            return

        points = [p for _, p in scan_points(msg, transform)]
        if points:
            self.points.extend(points)
            self.publish_markers(transform.header.stamp)

    def publish_markers(self, stamp):
        marker_array = MarkerArray()

        for i, p in enumerate(self.points):

            marker = Marker()
            marker.header.frame_id = 'odom'
            marker.header.stamp = stamp
            marker.ns = 'lidar_points'
            marker.id = i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD

            marker.pose.position.x = p.x
            marker.pose.position.y = p.y
            marker.pose.position.z = 0.0
            marker.pose.orientation.w = 1.0

            marker.scale.x = 0.05
            marker.scale.y = 0.05
            marker.scale.z = 0.05

            marker.color.a = 1.0
            marker.color.r = 1.0
            marker.color.g = 0.2
            marker.color.b = 0.2

            marker_array.markers.append(marker)

        self.marker_pub.publish(marker_array)


def main():
    rclpy.init()
    node = LidarMapper()
    # 스캔 콜백이 TF를 기다리는 동안 다른 스레드에서 변환 메시지를 수신할 수 있게 한다.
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
