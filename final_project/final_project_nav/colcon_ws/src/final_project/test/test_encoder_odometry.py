from math import pi

import pytest

from final_project.encoder_odometry import (
    ODOM_DEFAULTS, integrate_pose, signed_tick_delta, validate_odom_parameters,
)


@pytest.mark.parametrize(('ticks', 'motion'), [
    ((0, 0), (0, 0, 0)),
    ((100, 100), (1, 0, 0)),
    ((-100, -100), (-1, 0, 0)),
    ((-100, 100), (0, 0, 1)),
    ((100, -100), (0, 0, -1)),
    ((0, 100), (1, 1, 1)),
])
def test_motion(ticks, motion):
    # Synthetic dimensions only.
    # 실물 치수와 별개로 반지름 3.5 cm, 회전당 360틱을 가정해 이동 방향과 회전 부호를 검산한다.
    metres_per_tick = 2.0 * pi * 0.035 / 360
    left, right = (tick * metres_per_tick for tick in ticks)
    pose, distance, turn = integrate_pose((0.0, 0.0, 0.0), left, right, 0.15)
    assert distance == pytest.approx((left + right) / 2)
    assert turn == pytest.approx((right - left) / 0.15)
    for value, direction in zip(pose, motion):
        if direction == 0:
            assert value == pytest.approx(0.0)
        else:
            assert value * direction > 0


def test_counter_wrap_in_both_directions():
    assert signed_tick_delta(-2**31, 2**31 - 1) == 1
    assert signed_tick_delta(2**31 - 1, -2**31) == -1


def test_configuration_requires_measured_dimensions():
    with pytest.raises(ValueError, match='wheel_radius'):
        validate_odom_parameters(ODOM_DEFAULTS)
    settings = {
        **ODOM_DEFAULTS, 'wheel_radius': 0.035, 'wheel_separation': 0.15,
        'ticks_per_rev': 360, 'max_tick_rate': 1000.0,
    }
    validate_odom_parameters(settings)
    with pytest.raises(ValueError, match='right_sign'):
        validate_odom_parameters({**settings, 'right_sign': 0})
