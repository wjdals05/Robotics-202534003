import argparse

from custom_interfaces.srv import AddTwoInts
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.utilities import remove_ros_args


class AddTwoIntsClient(Node):
    def __init__(self):
        super().__init__('add_two_ints_client')
        self.cli = self.create_client(AddTwoInts, '/add_two_ints')

    def send_request(self, a, b):
        # 서비스는 요청 하나에 응답 하나를 돌려준다. 서버가 발견되기 전에는 요청을 보내지 않는다.
        while not self.cli.wait_for_service(timeout_sec=1.0):
            if not rclpy.ok():
                return None
            self.get_logger().info('Waiting for service...')

        request = AddTwoInts.Request()
        request.a.my_num = a
        request.b.my_num = b
        # 비동기 요청 뒤 spin으로 응답 콜백을 처리한다. 제한 시간이 지나면 대기 중인 요청을 정리한다.
        future = self.cli.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if not future.done():
            self.cli.remove_pending_request(future)
            return None
        return future.result()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('a', type=int)
    parser.add_argument('b', type=int)
    # ROS가 사용하는 리매핑 인자를 먼저 제거해야 숫자 인자와 섞이지 않는다.
    args = parser.parse_args(remove_ros_args()[1:])
    if not all(-(1 << 63) <= number < (1 << 63) for number in (args.a, args.b, args.a + args.b)):
        parser.error('The inputs and their sum must fit in signed int64.')
    rclpy.init()
    client = AddTwoIntsClient()
    try:
        response = client.send_request(args.a, args.b)
        if response is None:
            client.get_logger().error('No service response.')
            return 1
        client.get_logger().info(f'Sum: {response.sum.my_num}')
    except (KeyboardInterrupt, ExternalShutdownException):
        return 130
    finally:
        client.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
