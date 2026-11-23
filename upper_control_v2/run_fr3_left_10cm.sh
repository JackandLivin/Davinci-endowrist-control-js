#!/usr/bin/env bash
# FR3 왼팔 (172.16.0.3) + 관절속도 제어기 (구멍 10 cm).
#   config/laparo_joint_teleop_10cm.yaml = 원본 laparo_joint_teleop.yaml 에서 trocar_depth 0.10 -> 0.15.
# 띄우기 전에: 집게 끝을 구멍에서 10 cm 넣고 손목을 곧게 편다 (Pitch / Yaw 0). 제어기는 켜지는 순간의
# 팁 + 10 cm 를 구멍(RCM) 으로 잡는다. 로그의 min joint margin >= 0.35 확인, CRAMPED 경고가 없어야 한다.
# 세션이 열려 있으면 (session_env.sh) 콘솔 출력이 세션 폴더의 fr3_left_<시각>.log 에도 남는다.
HERE="$(dirname "$(readlink -f "$0")")"
source "$HERE/session_env.sh"
log_console_to_session fr3_left_10cm
source /opt/ros/humble/setup.bash
source ~/Rosota-FR3-Control/ros2_ws/install/setup.bash
exec ros2 launch laparo_twist_controller laparo_dual.launch.py \
    arms:=left teleop:=false jaws:=false controllers_yaml:="$HERE/config/laparo_joint_teleop_10cm.yaml" "$@"
