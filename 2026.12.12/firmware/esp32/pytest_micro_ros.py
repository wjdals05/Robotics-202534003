# SPDX-FileCopyrightText: 2022-2025 Espressif Systems (Shanghai) CO LTD
# SPDX-License-Identifier: CC0-1.0

"""ESP32를 연결하고 Agent를 먼저 실행한 상태에서 초기화 로그를 확인한다."""

import pytest
from pytest_embedded_idf.dut import IdfDut


@pytest.mark.generic
@pytest.mark.parametrize('target', ['esp32'], indirect=True)
def test_micro_ros_startup(dut: IdfDut) -> None:
    # 로그는 객체 생성까지만 증명한다. PC의 실제 수신은 ros2 topic echo로 따로 확인한다.
    dut.expect_exact('micro-ROS Node Initialized', timeout=90)
    dut.expect_exact('Publishing: /esp32_int32')
    dut.expect_exact('Subscribing: /esp32/cmd')
