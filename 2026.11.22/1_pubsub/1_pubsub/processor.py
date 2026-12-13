"""Turn direction messages into coordinates."""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Int16MultiArray, String


class Processor(Node):
    """Accumulate position and publish it on /location."""

    # 한 번의 키 입력은 한 칸의 변위다. 원점에서 w, w, d를 차례로 받으면 (1, 2)가 된다.
    DIRECTIONS = {'w': (0, 1), 's': (0, -1), 'a': (-1, 0), 'd': (1, 0)}

    def __init__(self):
        """Start at the origin and connect the ROS topics."""
        super().__init__('processor')
        self.x = 0
        self.y = 0
        self.publisher_ = self.create_publisher(Int16MultiArray, '/location', 10)
        self.subscription_ = self.create_subscription(String, '/direction', self.callback, 10)
        # 좌표는 입력마다 갱신하지만 발행은 0.5초마다 한다. 멈춰 있어도 새 구독자가 현재 위치를 받는다.
        self.timer = self.create_timer(0.5, self.publish_message)

    def callback(self, msg):
        """Apply one direction to the current position."""
        step = self.DIRECTIONS.get(msg.data.strip().lower())
        if step is None:
            return

        x = self.x + step[0]
        y = self.y + step[1]
        # 두 좌표 모두 Int16 범위에 들어올 때만 함께 반영해 잘못된 위치가 저장되지 않도록 한다.
        if not (-32768 <= x <= 32767 and -32768 <= y <= 32767):
            self.get_logger().warning('Position exceeds Int16 range.')
            return

        self.x, self.y = x, y

    def publish_message(self):
        """Publish the current x and y coordinates."""
        msg = Int16MultiArray()
        msg.data = [self.x, self.y]
        self.publisher_.publish(msg)


def main():
    """Run the processor until ROS shuts down."""
    rclpy.init()
    node = Processor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
