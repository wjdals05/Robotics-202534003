import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PointStamped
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
        # point.header.frame_id = 'hello_laser'
        # point.header.frame_id = 'hello_base_link'
        stamp = Time()
        point.header.stamp = stamp.to_msg()
        point.point.x = 0.0
        point.point.y = 0.0
        point.point.z = 0.0

        try:
            transform = self.tf_buffer.lookup_transform('hello_laser', point.header.frame_id, stamp)
            transformed = do_transform_point(point, transform)

            self.get_logger().info(f"TF point: x={transformed.point.x:.2f}, y={transformed.point.y:.2f}, z={transformed.point.z:.2f}")

        except tf2_ros.TransformException as e:
            self.get_logger().warn(f"TF not ready: {e}")

def main():
    rclpy.init()
    node = TFListener()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
