#!/usr/bin/env bash
# Touch 펜 위치 -> FR3 오른팔 팁 위치. 펜 비틀림 -> FR3 회전은 끈다 (--roll-scale 0).
# 셰프트 회전은 엔도리스트 모터(ID2)가 fr3_endowrist.py 에서 맡는다.
#
# Ctrl-C 하면 이 노드가 먼저 팔을 시작 자세로 되돌린(park) 뒤 끝난다. 끝날 때까지 기다릴 것.
# conda 의 python 이 잡히지 않게 /usr/bin/python3 로 직접 실행한다 (rclpy 는 시스템 python 에 있다).
source /opt/ros/humble/setup.bash
source ~/Rosota-FR3-Control/ros2_ws/install/setup.bash
exec /usr/bin/python3 \
    ~/Rosota-FR3-Control/ros2_ws/install/laparo_twist_controller/lib/laparo_twist_controller/touch_teleop_node.py \
    --arm right --roll-scale 0 "$@"
