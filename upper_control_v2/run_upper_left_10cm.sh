#!/usr/bin/env bash
# 10 cm 판 (임시): --trocar-depth 0.10, 뒤로 빼기 3 cm (깊이 7 ~ 20 cm. 2026-11-24: 0 일 때 위로 가려다 깊이 하한에 막혔다). FR3 는 run_fr3_left_10cm.sh 로.
# 상위 제어기: Touch 펜 하나 / 외부 목표(정책) -> FR3 왼팔 + 엔도리스트 손목 (upper_teleop.py, 노드 하나).
# FR3 제어기(./run_fr3_left_15cm.sh 또는 ./run_fr3_both_15cm.sh)는 먼저 따로 띄워 둔다.
# 예전 노드(../run_endowrist_right.sh, ../run_teleop_right.sh, ../fr3_endowrist.py)가 켜져 있으면 끄고 띄울 것.
#
#   ./run_upper_left.sh                     기본 (회전 중심 = 집게 끝, 롤 나눔 켬)
#   ./run_upper_left.sh --no-roll-share     셰프트 롤을 손목 혼자
#   ./run_upper_left.sh --help              옵션 전부
#
# 창: [현재 자리에서 토크 ON] -> [펜 제어 켜기 (F2)] -> 앞 버튼 = Touch 추종
#     [외부 목표 제어 켜기 (F3)] = 정책(Gr00t-H)에 넘기기, 그동안 앞 버튼 = 정지
# 세션이 열려 있으면 (session_env.sh) 기록 CSV 가 세션 폴더에 남는다.
# 종료: 창 닫기 또는 Ctrl-C 한 번 -> FR3 복귀(park) 가 끝날 때까지 기다린다. pkill 금지.
HERE="$(dirname "$(readlink -f "$0")")"
source "$HERE/session_env.sh"
source /opt/ros/humble/setup.bash
source ~/Rosota-FR3-Control/ros2_ws/install/setup.bash
cd "$HERE"
exec /usr/bin/python3 upper_teleop.py --arm left --trocar-depth 0.10 --retreat 0.03 "$@"
