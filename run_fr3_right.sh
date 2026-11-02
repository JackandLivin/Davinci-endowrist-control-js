#!/usr/bin/env bash
# FR3 오른팔 + 관절속도 제어기만 띄운다 (텔레옵, 기존 집게 노드 없이).
# 텔레옵은 run_teleop_right.sh 로 따로 띄운다 (펜 비틀림 -> FR3 회전을 끄려고).
#
#   ./run_fr3_right.sh                       기본: src 의 laparo_joint_teleop.yaml 을 직접 읽는다
#   ./run_fr3_right.sh controllers_yaml:=... 다른 설정 파일
#
# src 설정 파일을 직접 쓰므로 ne_t_ee_z 를 고친 뒤 colcon build 없이 바로 반영된다.
source /opt/ros/humble/setup.bash
source ~/Rosota-FR3-Control/ros2_ws/install/setup.bash
YAML=~/Rosota-FR3-Control/ros2_ws/src/laparo_twist_controller/config/laparo_joint_teleop.yaml
exec ros2 launch laparo_twist_controller laparo_dual.launch.py \
    arms:=right teleop:=false jaws:=false controllers_yaml:="$YAML" "$@"
