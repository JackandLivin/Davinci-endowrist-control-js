#!/usr/bin/env bash
# 고정 해제: 콘솔의 F6 와 같은 일. 어느 터미널에서든.  ./unlock.sh [left|right]
cd "$(dirname "$(readlink -f "$0")")"
exec /usr/bin/python3 ext_link.py send unlock "$@"
