#!/usr/bin/env bash
# 리허설: 가짜 리그(run_fake_rig.sh) 위에 진짜 상위 제어기를 띄운다. 손목 서보는 열지 않는다 (--no-servo, 창은 시뮬).
#   ./run_fake_upper.sh right [upper_teleop 옵션...]
ARM="${1:-right}"; shift || true
HERE="$(dirname "$(readlink -f "$0")")"
source "$HERE/session_env.sh"
source /opt/ros/humble/setup.bash
source ~/Rosota-FR3-Control/ros2_ws/install/setup.bash
cd "$HERE"
export ROS_DOMAIN_ID=77 ENDOWRIST_ARM="$ARM"
exec /usr/bin/python3 upper_teleop.py --no-servo --no-park --shm "fake_touch_$ARM" "$@"
