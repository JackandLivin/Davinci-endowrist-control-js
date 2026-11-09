#!/usr/bin/env bash
# FR3 오른팔 + 관절속도 제어기 (이번 세션: 구멍 15 cm). ../Endowrist/run_fr3_right.sh 와 같고 설정 파일만 다르다:
#   config/laparo_joint_teleop_15cm.yaml = 원본 laparo_joint_teleop.yaml 에서 trocar_depth 0.10 -> 0.15.
# 띄우기 전에: 집게 끝을 구멍에서 15 cm 넣고 손목을 곧게 편다 (Pitch / Yaw 0). 제어기는 켜지는 순간의
# 팁 + 15 cm 를 구멍(RCM) 으로 잡는다. 로그의 min joint margin >= 0.35 확인.
source /opt/ros/humble/setup.bash
source ~/Rosota-FR3-Control/ros2_ws/install/setup.bash
YAML="$(dirname "$(readlink -f "$0")")/config/laparo_joint_teleop_15cm.yaml"
exec ros2 launch laparo_twist_controller laparo_dual.launch.py \
    arms:=right teleop:=false jaws:=false controllers_yaml:="$YAML" "$@"
