#!/usr/bin/env bash
# 좌표 고정: 콘솔의 F5 와 같은 일. 어느 터미널에서든.  ./lock.sh [left|right]
cd "$(dirname "$(readlink -f "$0")")"
exec /usr/bin/python3 ext_link.py send lock "$@"
