"""Differential-drive geometry and encoder input checks."""

from math import atan2, cos, isfinite, sin


ODOM_DEFAULTS = {
    'wheel_radius': -1.0,
    'wheel_separation': -1.0,
    'ticks_per_rev': -1,
    'left_sign': 1,
    'right_sign': 1,
    'max_tick_rate': -1.0,
    'encoder_timeout': 0.5,
}


def validate_odom_parameters(params):
    for name, default in ODOM_DEFAULTS.items():
        value = params.get(name)
        if type(value) is not type(default) or not isfinite(value):
            raise ValueError(f'{name}: expected a finite {type(default).__name__}')
        if name in ('left_sign', 'right_sign'):
            if value not in (-1, 1):
                raise ValueError(f'{name}: use 1 or -1')
        elif value <= 0:
            raise ValueError(f'{name}: enter a positive measured value in odom_params.yaml')
    if params['encoder_timeout'] * params['max_tick_rate'] >= 2**31 - 1:
        raise ValueError('Encoder timeout and rate must allow unambiguous signed tick deltas')


def signed_tick_delta(current, previous):
    """Convert a difference across the signed 32-bit counter boundary."""
    # 예를 들어 2³¹−1 다음에 −2³¹이 들어와도 바퀴는 정방향으로 한 틱만 이동했다.
    return (current - previous + 2**31) % 2**32 - 2**31


def integrate_pose(pose, left_distance, right_distance, wheel_separation):
    x, y, yaw = pose
    # 차동 구동에서 양쪽 이동 거리의 평균은 차체 중심의 이동량(m)이다. 차이를 바퀴 간격으로 나누면 회전량(rad)이다.
    distance = (right_distance + left_distance) / 2.0
    turn = (right_distance - left_distance) / wheel_separation
    # 짧은 구간의 중간 방향으로 거리를 투영한다. 오른쪽 바퀴가 더 멀리 가면 yaw가 증가한다.
    heading = yaw + turn / 2.0
    x += distance * cos(heading)
    y += distance * sin(heading)
    new_yaw = atan2(sin(yaw + turn), cos(yaw + turn))
    return (x, y, new_yaw), distance, turn
