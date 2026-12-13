#!/usr/bin/env bash
set -eo pipefail
scripts=$(cd -- "$(dirname -- "$0")" && pwd)
workspace=$(cd "$scripts/../colcon_ws" && pwd)
runtime="${XDG_DATA_HOME:-$HOME/.local/share}/robotics-item2"
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    if [[ ! -x "$runtime/jazzy" ]]; then
        echo 'ROS 2 Jazzy 환경이 필요합니다. README의 설치 방법을 확인하세요.' >&2
        exit 1
    fi
    exec "$runtime/jazzy" "$workspace" "$@"
fi

cd "$workspace"
source /opt/ros/jazzy/setup.bash
# 모든 터미널이 같은 도메인을 써야 시작·정지 서비스와 스캔을 찾는다. 실기와 분리해 로컬에서만 통신한다.
export ROS_DOMAIN_ID="${ITEM2_DOMAIN:-82}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="item2-$ROS_DOMAIN_ID"
export GZ_IP=127.0.0.1
export PYTHONDONTWRITEBYTECODE=1
case "${1:-run}" in
    run|prepare)
        colcon build --packages-select final_project --symlink-install
        source install/setup.bash
        # prepare는 센서와 지도를 먼저 확인하도록 주행을 보류한다. start 명령이 /set_driving을 호출한다.
        auto=true
        if [[ "${1:-run}" == prepare ]]; then auto=false; fi
        if (( $# )); then shift; fi
        exec ros2 launch final_project mapping.launch.py drive_on_start:="$auto" "$@"
        ;;
    start|stop)
        value=false
        if [[ "$1" == start ]]; then value=true; fi
        exec ros2 service call /set_driving std_srvs/srv/SetBool "{data: $value}"
        ;;
    inspect)
        ros2 node list
        for topic in /cmd_vel /scan /odom /clock /map; do
            ros2 topic info "$topic" --verbose
        done
        ;;
    save)
        mkdir -p map
        exec ros2 run nav2_map_server map_saver_cli -t /map -f "map/${2:-custom_map}" \
            --fmt pgm --ros-args -p save_map_timeout:=10.0
        ;;
    *)
        echo '사용법: mapping.sh [run|prepare|start|stop|inspect|save]' >&2
        exit 2
        ;;
esac
