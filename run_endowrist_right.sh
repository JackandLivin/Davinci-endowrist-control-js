#!/usr/bin/env bash
# Touch 펜 하나 -> FR3 오른팔 + 엔도리스트 손목 (fr3_endowrist_teleop.py, 노드 하나).
# run_teleop_right.sh + fr3_endowrist.py 를 대신한다. 둘 중 하나라도 켜져 있으면 끄고 띄울 것.
# FR3 제어기(run_fr3_right.sh)는 먼저 따로 띄워 둔다.
#
#   ./run_endowrist_right.sh                  기본
#   ./run_endowrist_right.sh --mount-roll 90  장착각 바꾸기
#   ./run_endowrist_right.sh --help           옵션 전부
#
# 종료: 창 닫기 또는 Ctrl-C 한 번 -> FR3 복귀(park) 가 끝날 때까지 기다린다.
source /opt/ros/humble/setup.bash
source ~/Rosota-FR3-Control/ros2_ws/install/setup.bash
cd "$(dirname "$(readlink -f "$0")")"
exec /usr/bin/python3 fr3_endowrist_teleop.py "$@"
