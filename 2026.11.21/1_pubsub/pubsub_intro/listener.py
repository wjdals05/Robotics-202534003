import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


class Listener(Node):
    def __init__(self):
        super().__init__('listener')
        # 발행 주기를 몰라도 도착한 String마다 callback이 호출된다. 구독 객체는 노드가 유지한다.
        self.subscription_ = self.create_subscription(String, '/demo_topic', self.callback, 10)

    def callback(self, msg):
        self.get_logger().info(f'Received: "{msg.data}"')


def main(args=None):
    rclpy.init(args=args)
    node = Listener()
    try:
        # spin이 실행 중인 동안 수신 이벤트를 기다렸다가 msg.data에 담긴 문자열을 출력한다.
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
