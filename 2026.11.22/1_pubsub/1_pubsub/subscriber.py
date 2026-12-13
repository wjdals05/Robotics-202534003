"""Show the coordinates received on /location."""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Int16MultiArray


class Subscribe(Node):
    """Subscribe to the location messages."""

    def __init__(self):
        """Create the coordinate subscription."""
        super().__init__('subscriber')
        self.subscription_ = self.create_subscription(
            Int16MultiArray, '/location', self.callback, 10
        )

    def callback(self, msg):
        """Display a message containing x and y."""
        # /location은 [x, y] 순서의 Int16 배열이다. 두 값이 모두 있을 때만 좌표로 해석한다.
        if len(msg.data) == 2:
            x, y = msg.data
            self.get_logger().info(f'Robot location: ({x}, {y})')


def main():
    """Run the subscriber until ROS shuts down."""
    rclpy.init()
    node = Subscribe()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
