"""좁은 통로 주행에 쓰이는 설정과 복구 트리를 확인한다."""

from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


ROOT = Path(__file__).resolve().parents[1]


def load(path):
    return yaml.safe_load((ROOT / path).read_text(encoding='utf-8'))


def test_map_and_model():
    image = load('maps/narrow_map.yaml')['image']
    assert (ROOT / 'maps' / image).read_bytes().startswith((b'P5', b'P2'))
    assert ET.parse(ROOT / 'worlds/narrow_world.world').find('world') is not None
    assert ET.parse(ROOT / 'models/turtlebot3_burger/model.sdf').find('model') is not None


def test_bridge_types():
    # 매핑용 속도에는 시각 정보가 있고 Nav2 주행용에는 없다.
    for name, kind in [('narrow_bridge', 'Twist'), ('turtlebot3_burger_bridge', 'TwistStamped')]:
        topics = load(f'config/{name}.yaml')
        cmd, = [t for t in topics if t['ros_topic_name'].strip('/') == 'cmd_vel']
        assert cmd['ros_type_name'] == 'geometry_msgs/msg/' + kind


def test_gate_footprint():
    params = load('config/narrow_gate_footprint.yaml')
    local = params['local_costmap']['local_costmap']['ros__parameters']
    global_map = params['global_costmap']['global_costmap']['ros__parameters']
    assert local['footprint'] == global_map['footprint']
    assert local['resolution'] == 0.025
    assert global_map['resolution'] == 0.05
    follow = params['controller_server']['ros__parameters']['FollowPath']
    assert follow['CostCritic']['consider_footprint']


def test_relocalization():
    tree = ET.parse(ROOT / 'behavior_trees/nav_to.xml')
    guard = tree.find(".//AreErrorCodesPresent[@name='InvalidStartPose']")
    assert set(guard.get('error_codes_to_check').split(';')) == {'203', '205'}
    branch = tree.find(".//RoundRobin/Sequence[@name='RelocalizationRecovery']")
    assert [node.tag for node in branch] == [
        'ReinitializeGlobalLocalization', 'Spin', 'Wait', 'ClearEntireCostmap', 'ClearEntireCostmap',
    ]
    assert [node.get('service_name').split('/')[0] for node in branch[3:]] == [
        'local_costmap', 'global_costmap',
    ]
    through = ET.parse(ROOT / 'behavior_trees/nav_thru.xml')
    assert through.find('.//ComputePathThroughPoses') is not None
