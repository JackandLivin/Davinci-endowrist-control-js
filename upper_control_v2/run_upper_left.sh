#!/usr/bin/env bash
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
# 2026-11-29 기본값: 배율 1.0 (펜 = 집게 끝 1:1), 깊이 8 ~ 28 cm (시작 15 cm 에서 뒤로 7 cm, 앞으로 13 cm. 관 10 cm 기준으로 8 cm 아래는 Pitch 관절이 관 안에 들어간다).
# 1:1 안전장치: --pen-v-max 0.04 = 집게 끝 목표 4 cm/s 까지만 (넘는 손 이동은 버린다, 나중에 따라가지 않는다),
#   --stop-pen-speed 0.5 = 펜이 0.5 m/s 를 넘으면 (떨어뜨림 / 튐) 정지 (기본 1.0).
# --no-roll-share: 왼팔은 어댑터를 기구 축 둘레로 돌려 세운 자세 (J5 약 +1.5) 로 쓴다. 롤 나눔을 켜면 FR3 가
#   그 각도를 되돌리다 관절 한계에 걸린다 (17:25 실행: 3 초 만에 여유 1.27 -> 0.01 rad).
# --stop-margin 0.6 --fr3-clutch follow = FR3 관절 여유가 0.6 rad 아래로 줄어들면 정지 (FR3 제어기가 0.35 아래에서 급가속한 적이 있다:
#   2026-11-29 18:36 왼팔, joint_reflex). 걸리면 온 방향으로 되돌아가거나 팔을 다시 세운다.
# --grip-min -15 --grip-closed -15: 왼팔만 집게를 더 꽉 닫는다 (기본 -10). 카테터를 잡고 밀 때 미끄러져서 (2026-11-29).
# 손목: --load-abort 500 = 순간 부하 차단을 토크 상한 (500) 과 같게 (기본 420: 물체를 물 때 456 ~ 464 가 찍혀 꺼졌다).
#   지속 부하 차단 (340 이 2 초) 과 토크 상한은 그대로다.
# --require-speed-guard: 실측 팁 속도 감시가 있는 FR3 제어기 (run_fr3_*_new.sh) 로만 켠다. 예전 판에는 감시가 없다.
# 뒤에 같은 옵션을 다시 주면 그 값이 쓰인다 (예: ./run_upper_left.sh --scale 0.5).
exec /usr/bin/python3 upper_teleop.py --arm left --no-roll-share --scale 1.0 --pen-v-max 0.04 --stop-pen-speed 0.5 --stop-margin 0.6 --require-speed-guard --fr3-clutch follow --grip-min -15 --grip-closed -15 --load-abort 500 --retreat 0.07 --depth-max 0.28 "$@"
