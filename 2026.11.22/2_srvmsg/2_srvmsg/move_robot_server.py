import math

from custom_interfaces.srv import MoveRobot
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class MoveRobotServer(Node):
    def __init__(self):
        super().__init__('move_robot_server')
        self.srv = self.create_service(MoveRobot, '/move_robot', self.srv_callback)
        self.get_logger().info('Move robot service ready.')

    def srv_callback(self, request, response):
        x = request.current_pose.x
        y = request.current_pose.y
        theta = request.current_pose.theta
        distance = request.distance

        if not all(math.isfinite(value) for value in (x, y, theta, distance)):
            response.success = False
            return response

        # theta는 +x축에서 반시계로 잰 라디안이다. 거리 d를 (d cos θ, d sin θ)로 분해한다.
        # 예를 들어 (1, 2)에서 π/2 방향으로 2 m 이동한 결과는 (1, 4)다. 방향은 유지한다.
        next_x = x + distance * math.cos(theta)
        next_y = y + distance * math.sin(theta)
        response.success = math.isfinite(next_x) and math.isfinite(next_y)
        if response.success:
            response.result_pose.x = next_x
            response.result_pose.y = next_y
            response.result_pose.theta = theta
        return response


def main():
    rclpy.init()
    node = MoveRobotServer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
