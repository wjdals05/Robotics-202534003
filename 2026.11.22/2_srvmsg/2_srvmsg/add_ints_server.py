from custom_interfaces.srv import AddTwoInts
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class AddTwoIntsServer(Node):
    def __init__(self):
        super().__init__('add_ints_server')

        self.srv = self.create_service(AddTwoInts, '/add_two_ints', self.srv_callback)
        self.get_logger().info('Srv Server Ready.')

    def srv_callback(self, request, response):
        # Num은 my_num 필드가 하나인 메시지다. Python의 정수 합이 응답의 int64 범위를 넘을 수 있다.
        total = request.a.my_num + request.b.my_num
        response.sum.my_num = min((1 << 63) - 1, max(-(1 << 63), total))
        if total != response.sum.my_num:
            self.get_logger().warning('Sum exceeded the signed int64 response range.')
        return response


def main():
    rclpy.init()
    node = AddTwoIntsServer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
