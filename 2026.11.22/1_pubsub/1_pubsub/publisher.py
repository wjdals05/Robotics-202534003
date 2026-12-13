"""Send keyboard directions on /direction."""

import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class DirectionPublish(Node):
    """Publish a direction from the terminal."""

    def __init__(self):
        """Create the direction publisher."""
        super().__init__('publisher')
        self.publisher_ = self.create_publisher(String, '/direction', 10)

    def publish_message(self, text):
        """Check the input and send it when a subscriber is ready."""
        # 키보드 문자열을 정리한 뒤 네 방향만 발행한다. 한 줄에 여러 키가 들어오면 무시한다.
        direction = text.strip().lower()
        if direction not in ('w', 'a', 's', 'd'):
            self.get_logger().warning('Use w, a, s or d.')
            return

        # 시작 직후 DDS가 구독자를 찾기 전에 첫 입력을 보내면 유실될 수 있다. 최대 2초만 기다린다.
        deadline = time.monotonic() + 2.0
        while rclpy.ok() and self.publisher_.get_subscription_count() == 0:
            if time.monotonic() >= deadline:
                self.get_logger().warning(
                    'No direction subscriber. Start the processor and retry.'
                )
                return
            time.sleep(0.05)

        if not rclpy.ok():
            return

        msg = String()
        msg.data = direction
        self.publisher_.publish(msg)


def main():
    """Read keyboard input until the terminal or ROS closes."""
    rclpy.init()
    node = DirectionPublish()
    try:
        while rclpy.ok():
            node.publish_message(input('Input [w, a, s, d]: '))
    except (EOFError, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
