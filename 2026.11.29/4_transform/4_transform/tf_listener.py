from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_point
import tf2_ros


class TFListener(Node):
    def __init__(self):
        super().__init__('tf_listener')

        self.tf_buffer = tf2_ros.Buffer(node=self)
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.timer = self.create_timer(0.5, self.lookup_tf)

    def lookup_tf(self):
        point = PointStamped()
        point.header.frame_id = 'hello_base_link'
        stamp = Time()
        point.header.stamp = stamp.to_msg()
        point.point.x = 0.0
        point.point.y = 0.0
        point.point.z = 0.0

        try:
            # lookup_transform의 첫 인자는 목표 좌표계다. 차체 원점을 라이다에서 보면 (-0.2, -0.3, -1.0) m다.
            transform = self.tf_buffer.lookup_transform(
                'hello_laser', point.header.frame_id, stamp,
            )
            transformed = do_transform_point(point, transform)

            self.get_logger().info(
                f'TF point: x={transformed.point.x:.2f}, '
                f'y={transformed.point.y:.2f}, z={transformed.point.z:.2f}',
            )

        except tf2_ros.TransformException as e:
            self.get_logger().warning(f'TF not ready: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = TFListener()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
