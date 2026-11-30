#!/usr/bin/env bash
# [새 제어기 판] FR3 왼팔 (172.16.0.3) + 관절속도 제어기 (구멍 15 cm).
#   예전 제어기로 돌아가려면 이름에 _new 가 없는 스크립트를 쓴다 (그쪽은 아무것도 바뀌지 않았다).
#   config/laparo_joint_teleop_15cm_rollfree.yaml = laparo_joint_teleop_15cm.yaml + 롤 자유 / 배리어 0.9 / 추종 중에만 자세 운동.
#   config/laparo_joint_teleop_15cm.yaml = 원본 laparo_joint_teleop.yaml 에서 trocar_depth 0.10 -> 0.15.
# 띄우기 전에: 집게 끝을 구멍에서 15 cm 넣고 손목을 곧게 편다 (Pitch / Yaw 0). 제어기는 켜지는 순간의
# 팁 + 15 cm 를 구멍(RCM) 으로 잡는다. 로그의 min joint margin >= 0.35 확인, CRAMPED 경고가 없어야 한다.
# 세션이 열려 있으면 (session_env.sh) 콘솔 출력이 세션 폴더의 fr3_left_<시각>.log 에도 남는다.
HERE="$(dirname "$(readlink -f "$0")")"
source "$HERE/session_env.sh"
log_console_to_session fr3_left
source /opt/ros/humble/setup.bash
source ~/Rosota-FR3-Control/ros2_ws/install/setup.bash
source "$HERE/../fr3_overlay_ws/install/setup.bash"    # 새 제어기 (upstream 1aff3b9 + 셰프트 롤 자유). 없으면 fr3_overlay_ws/README.md
# 실측 팁 속도 감시가 없는 빌드로는 띄우지 않는다 (overlay 를 안 얹었거나 다시 빌드하지 않은 경우)
LIB="$(ros2 pkg prefix laparo_twist_controller 2>/dev/null)/lib/liblaparo_twist_controller.so"
case "$(readlink -f "$LIB")" in
    "$(readlink -f "$HERE/../fr3_overlay_ws")"/*) ;;
    *) echo "[정지] fr3_overlay_ws 의 제어기가 아닙니다: $LIB - fr3_overlay_ws/README.md 대로 빌드하세요" >&2; exit 1 ;;
esac
if ! grep -q max_measured_tip_speed "$LIB"; then
    echo "[정지] 이 빌드에는 실측 팁 속도 감시가 없습니다 - fr3_overlay_ws 를 다시 빌드하세요" >&2; exit 1
fi
exec ros2 launch laparo_twist_controller laparo_dual.launch.py \
    arms:=left pin_cores:=7 teleop:=false jaws:=false controllers_yaml:="$HERE/config/laparo_joint_teleop_15cm_rollfree.yaml" "$@"
