#!/usr/bin/env bash
# FR3 양팔 + 관절속도 제어기 (구멍 15 cm). 팔마다 따로 띄우려면 run_fr3_left_15cm.sh / run_fr3_right_15cm.sh.
# 띄우기 전에: 두 기구 모두 집게 끝을 구멍에서 15 cm 넣고 손목을 곧게 편다. 각 제어기는 켜지는 순간의
# 자기 팁 + 15 cm 를 구멍(RCM) 으로 잡는다. 두 팔 모두 min joint margin >= 0.35, CRAMPED 경고가 없어야 한다.
HERE="$(dirname "$(readlink -f "$0")")"
source "$HERE/session_env.sh"
log_console_to_session fr3_both
source /opt/ros/humble/setup.bash
source ~/Rosota-FR3-Control/ros2_ws/install/setup.bash
exec ros2 launch laparo_twist_controller laparo_dual.launch.py \
    arms:=left,right teleop:=false jaws:=false controllers_yaml:="$HERE/config/laparo_joint_teleop_15cm.yaml" "$@"
