"""Nav2를 실행하기 전에 XML의 복구 조건과 YAML의 플러그인 구성을 함께 확인한다."""

from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


PACKAGE = Path(__file__).resolve().parents[1]
EDIT = PACKAGE / 'behavior_trees/edit'
TREE = ET.parse(EDIT / 'nav_to.xml')
PARAMS = yaml.safe_load((PACKAGE / 'config/nav2_params.yaml').read_text(encoding='utf-8'))


def test_pose_reset_only_for_start_errors():
    """위치 재추정은 시작점이 지도 밖이거나 점유된 경우에만 한 번 허용한다."""
    root = TREE.find('BehaviorTree')[0]
    assert root.tag == 'RecoveryNode'
    assert root.get('number_of_retries') == '1'
    assert not root[0].findall('.//ReinitializeGlobalLocalization')
    assert len(root[1].findall('.//ReinitializeGlobalLocalization')) == 1
    guard = root[1].find(".//Fallback[@name='StartOutsideOrOccupied']")
    assert guard is not None
    codes = set()
    for condition in guard:
        assert condition.tag == 'AreErrorCodesPresent'
        assert condition.get('error_code') == '{compute_path_error_code}'
        codes.update(condition.get('error_codes_to_check').split(';'))
    assert codes == {'203', '205'}


def test_plugins_and_frames():
    """트리에서 선택한 플러그인이 등록되어 있고 두 지도의 좌표계와 차체 크기가 맞는지 확인한다."""
    planner = TREE.find('.//PlannerSelector').get('default_planner')
    controller = TREE.find('.//ControllerSelector').get('default_controller')
    assert planner in PARAMS['planner_server']['ros__parameters']['planner_plugins']
    assert controller in PARAMS['controller_server']['ros__parameters']['controller_plugins']
    plugins = PARAMS['behavior_server']['ros__parameters']['behavior_plugins']
    assert {'spin', 'wait', 'backup'} <= set(plugins)
    local = PARAMS['local_costmap']['local_costmap']['ros__parameters']
    global_map = PARAMS['global_costmap']['global_costmap']['ros__parameters']
    assert local['global_frame'] == 'odom'
    assert global_map['global_frame'] == 'map'
    assert local['robot_radius'] == global_map['robot_radius'] > 0


def test_recovery_children_and_retries():
    """각 RecoveryNode의 첫 자식은 수행할 동작이고 둘째 자식은 실패 시의 복구 동작이다."""
    expected = {
        'RetryAfterPoseRecovery': 1, 'RetryAfterObstacleRecovery': 3,
        'RetryGlobalPlan': 1, 'RetryTracking': 1,
    }
    branches = TREE.findall('.//RecoveryNode')
    assert len(branches) == len(expected)
    assert all(len(branch) == 2 for branch in branches)
    assert {b.get('name'): int(b.get('number_of_retries')) for b in branches} == expected
