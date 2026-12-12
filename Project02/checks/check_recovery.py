"""Exercise the first recovery choice from nav_to.xml using simulated BT statuses."""
from pathlib import Path
import xml.etree.ElementTree as ET

TREE = Path(__file__).resolve().parents[1] / 'colcon_ws/src/11_bt/behavior_trees/edit/nav_to.xml'
ROOT = ET.parse(TREE).find('BehaviorTree')[0]


def simulate(plan_code, controller_help=False, new_goal=False, failed_action=None):
    """Assume navigation failed. Test one visit to each applicable recovery branch."""
    actions = []

    def tick(node):
        tag = node.tag
        if tag == 'GoalUpdated':
            return new_goal
        if tag == 'WouldAPlannerRecoveryHelp':
            return plan_code in (200, 207, 208)
        if tag == 'WouldAControllerRecoveryHelp':
            return controller_help
        if tag == 'AreErrorCodesPresent':
            assert node.get('error_code') == '{compute_path_error_code}'
            return str(plan_code) in node.get('error_codes_to_check').split(';')
        if tag == 'Sequence':
            return all(tick(child) for child in node)
        if tag in ('Fallback', 'ReactiveFallback', 'RoundRobin'):
            # A fresh RoundRobin starts at the first child in each independent case.
            return any(tick(child) for child in node)
        if tag == 'ClearEntireCostmap':
            action = 'Clear ' + node.get('service_name').split('_')[0]
        elif tag in ('Wait', 'Spin', 'BackUp', 'ReinitializeGlobalLocalization'):
            action = tag
        else:
            raise ValueError(tag)
        actions.append(action)
        return action != failed_action

    success = tick(ROOT[0][1]) or tick(ROOT[1])
    return success, actions


if __name__ == '__main__':
    reset = ['ReinitializeGlobalLocalization', 'Spin', 'Wait', 'Clear local', 'Clear global']
    cases = [
        ((203,), True, reset),
        ((205,), True, reset),
        ((203, True), True, reset),
        ((204, True), False, []),
        ((206, True), False, []),
        ((201,), False, []),
        ((202,), False, []),
        ((208,), True, ['Wait']),
        ((207, True), True, ['Wait']),
        ((200,), True, ['Wait']),
        ((0, True), True, ['BackUp']),
        ((0, False), False, []),
        ((203, False, True), True, []),
        ((208, False, True), True, []),
        ((0, True, False, 'BackUp'), True, ['BackUp', 'Spin']),
        ((203, False, False, 'Spin'), False, reset[:2]),
        ((203, False, False, 'ReinitializeGlobalLocalization'), False, reset[:1]),
    ]
    for inputs, status, expected in cases:
        actual = simulate(*inputs)
        if actual != (status, expected):
            raise AssertionError((inputs, actual, status, expected))
        print('PASS', inputs, 'SUCCESS' if status else 'FAILURE', ' -> '.join(expected))
    print(f'{len(cases)} recovery branch checks passed.')

