import random

from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class RandomMotion(Node):
    def __init__(self):
        super().__init__('random_motion')
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        # 0.2초 간격으로 속도를 갱신한다. 자동 회피와 동시에 실행하면 두 제어기가 같은 토픽에 명령을 보낸다.
        self.timer = self.create_timer(0.2, self.update)

    def update(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()

        # 전진 속도(m/s)는 고정하고 각속도(rad/s)만 바꿔 직선과 곡선에서 지도가 어떻게 쌓이는지 비교한다.
        msg.twist.linear.x = 0.3
        msg.twist.angular.z = random.uniform(-2.5, 1.8)

        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = RandomMotion()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        if rclpy.ok():
            stop = TwistStamped()
            stop.header.stamp = node.get_clock().now().to_msg()
            node.pub.publish(stop)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
