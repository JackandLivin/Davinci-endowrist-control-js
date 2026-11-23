#!/usr/bin/env bash
# 복구: 펜 제어를 처음 켜기 전 자리로 (손목 곧게 + FR3 팁 자리 + FR3 롤). 어느 터미널에서든.
#   ./restore.sh            양팔
#   ./restore.sh right      한 팔
# 제어기 창 (run_upper_<팔>.sh) 이 떠 있어야 한다. 창의 [복구 (F4)], Gr00t-H 콘솔의 F9 와 같은 일이다.
# 20 mm/s, 30 도/s 로 돌아가고 다 가면 꺼진다. 가는 중에 멈추려면 Touch 앞(검은) 버튼.
cd "$(dirname "$(readlink -f "$0")")"
exec /usr/bin/python3 ext_link.py send restore "$@"
