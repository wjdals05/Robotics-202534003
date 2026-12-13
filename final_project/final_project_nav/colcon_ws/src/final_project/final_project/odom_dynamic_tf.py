"""Publish encoder odometry and its matching odom-to-base transform."""

from math import cos, pi, sin
from time import monotonic

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Int32MultiArray
from tf2_ros import TransformBroadcaster

from final_project.encoder_odometry import (
    ODOM_DEFAULTS, integrate_pose, signed_tick_delta, validate_odom_parameters,
)


def covariance(diagonal):
    matrix = [0.0] * 36
    # 6×6 공분산 행렬을 행 우선으로 펼치면 주대각 원소는 0, 7, 14, 21, 28, 35번에 있다.
    matrix[::7] = diagonal
    return matrix


# Initial estimates for x, y, z, roll, pitch, yaw. High variance for unobserved axes.
POSE_COVARIANCE = covariance([0.04, 0.04, 1e6, 1e6, 1e6, 0.09])
TWIST_COVARIANCE = covariance([0.04, 1e6, 1e6, 1e6, 1e6, 0.09])


class OdomDynamicTf(Node):
    def __init__(self):
        super().__init__('odom_dynamic_tf')
        parameters = self.declare_parameters('', list(ODOM_DEFAULTS.items()))
        self.settings = {parameter.name: parameter.value for parameter in parameters}
        try:
            validate_odom_parameters(self.settings)
        except ValueError:
            self.destroy_node()
            raise
        self.distance_per_tick = 2.0 * pi * self.settings['wheel_radius']
        self.distance_per_tick /= self.settings['ticks_per_rev']
        self.pose = (0.0, 0.0, 0.0)
        self.last_counts = None
        self.last_stamp = None
        self.last_receipt = monotonic()
        # 각 바퀴의 속도 상한(m/s)은 최대 틱률과 한 틱의 이동 거리를 곱한 값이다.
        max_speed = self.settings['max_tick_rate'] * self.distance_per_tick
        if max_speed < 0.10:
            self.get_logger().warning(
                f'Encoder rate allows only {max_speed:.3f} m/s per wheel. '
                'Check measured ticks and rate before using the 0.10 m/s Nav2 profile.'
            )
        self.stale = False
        self.publisher = self.create_publisher(Odometry, '/odom', 10)
        self.broadcaster = TransformBroadcaster(self)
        self.subscription = self.create_subscription(
            Int32MultiArray, '/wheel_ticks', self.encoder_callback, qos_profile_sensor_data,
        )
        self.stale_timer = self.create_timer(
            self.settings['encoder_timeout'] / 2.0, self.check_encoder_timeout,
        )

    def check_encoder_timeout(self):
        if not self.stale and monotonic() - self.last_receipt > self.settings['encoder_timeout']:
            self.stale = True
            self.last_counts = None
            self.get_logger().warning('/wheel_ticks stale. Stop the robot and check the MCU link.')

    def encoder_callback(self, message):
        if len(message.data) != 2:
            self.get_logger().warning('Expected /wheel_ticks as [left, right]', throttle_duration_sec=2)
            self.last_counts = None
            return

        stamp = self.get_clock().now()
        receipt = monotonic()
        # 통신 간격은 단조 시계로 확인한다. odom과 TF에는 다른 ROS 노드와 공유하는 시각을 쓴다.
        gap = receipt - self.last_receipt
        self.last_receipt = receipt
        if self.stale:
            self.get_logger().info('/wheel_ticks resumed. Re-establishing the encoder baseline.')
            self.stale = False

        counts = tuple(message.data)
        # 첫 카운트는 기준점이다. 누적 틱 자체를 이동량으로 쓰면 노드를 다시 켰을 때 위치가 튄다.
        previous_counts, previous_stamp = self.last_counts, self.last_stamp
        self.last_counts, self.last_stamp = counts, stamp
        linear = angular = 0.0
        if previous_counts is not None:
            dt = (stamp - previous_stamp).nanoseconds / 1e9
            left = signed_tick_delta(counts[0], previous_counts[0])
            right = signed_tick_delta(counts[1], previous_counts[1])
            limit = self.settings['max_tick_rate'] * gap + 1.0
            timeout = self.settings['encoder_timeout']
            if gap <= timeout and 0.0 < dt <= timeout and max(abs(left), abs(right)) <= limit:
                self.pose, distance, turn = integrate_pose(
                    self.pose,
                    left * self.settings['left_sign'] * self.distance_per_tick,
                    right * self.settings['right_sign'] * self.distance_per_tick,
                    self.settings['wheel_separation'],
                )
                linear, angular = distance / dt, turn / dt
            else:
                self.get_logger().warning(
                    'Rejected encoder interval or jump. Reset the count baseline.',
                    throttle_duration_sec=2,
                )
                return

        header_stamp = stamp.to_msg()
        # 평면에서는 z축 회전만 있으므로 쿼터니언은 (0, 0, sin(yaw/2), cos(yaw/2))다.
        qz, qw = sin(self.pose[2] / 2.0), cos(self.pose[2] / 2.0)
        self.publish_odom(header_stamp, qz, qw, linear, angular)
        self.publish_tf(header_stamp, qz, qw)

    def publish_odom(self, stamp, qz, qw, linear, angular):
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_footprint'
        msg.pose.pose.position.x, msg.pose.pose.position.y = self.pose[:2]
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.pose.covariance = POSE_COVARIANCE
        msg.twist.twist.linear.x = linear
        msg.twist.twist.angular.z = angular
        msg.twist.covariance = TWIST_COVARIANCE
        self.publisher.publish(msg)

    def publish_tf(self, stamp, qz, qw):
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = 'odom'
        transform.child_frame_id = 'base_footprint'
        transform.transform.translation.x, transform.transform.translation.y = self.pose[:2]
        transform.transform.rotation.z = qz
        transform.transform.rotation.w = qw
        self.broadcaster.sendTransform(transform)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = OdomDynamicTf()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except ValueError as exc:
        rclpy.logging.get_logger('odom_dynamic_tf').error(str(exc))
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return 0
