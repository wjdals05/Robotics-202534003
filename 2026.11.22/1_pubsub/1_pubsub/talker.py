"""Publish a short message once per second."""

import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


class Talker(Node):
    """Publish the elapsed time on /demo_topic."""

    def __init__(self):
        """Create the publisher and timer."""
        super().__init__('talker')
        # 구독자와 토픽 이름, 메시지 타입, QoS가 호환되어야 한다. 마지막 10은 보관할 메시지 수다.
        self.publisher_ = self.create_publisher(String, '/demo_topic', 10)
        self.start_time = time.monotonic()
        self.timer = self.create_timer(1.0, self.publish_message)

    def publish_message(self):
        """Send one message and log what was sent."""
        # 1초 타이머가 실행될 때 경과 시간을 계산한다. 시스템 시각을 조정해도 단조 시계는 뒤로 가지 않는다.
        elapsed = int(time.monotonic() - self.start_time)
        msg = String()
        msg.data = f'Hello ROS2: {elapsed}'
        self.publisher_.publish(msg)
        self.get_logger().info(f'Publishing: "{msg.data}"')


def main():
    """Run the talker until ROS shuts down."""
    rclpy.init()
    node = Talker()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
