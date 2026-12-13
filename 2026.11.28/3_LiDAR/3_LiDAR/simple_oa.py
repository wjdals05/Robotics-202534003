"""Reactive obstacle avoidance using the left and right front sectors."""

if __package__:
    from .scan_sectors import ScanAvoider, choose_turn, run_node, scan_sectors
else:
    from scan_sectors import ScanAvoider, choose_turn, run_node, scan_sectors


class SimpleObstacleAvoider(ScanAvoider):
    """Turn toward the sector with more space when the front is blocked."""

    def __init__(self):
        super().__init__('simple_obstacle_avoider')

    def motion_from_scan(self, scan, now):
        """Choose forward, rotation, or a stop for the current scan."""
        left, right, _ = scan_sectors(scan)
        if not (left and right):
            return 0.0, 0.0
        # 가장 가까운 점으로 직진 여부를 판단하고 좌우 평균 거리로 회전 방향을 고른다.
        if min(left + right) > self.front_threshold:
            return self.linear_speed, 0.0
        return 0.0, self.angular_speed * choose_turn(left, right)


def main(args=None):
    """Start the reactive avoidance example."""
    run_node(SimpleObstacleAvoider, args)


if __name__ == '__main__':
    main()
