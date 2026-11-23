"""어느 팔인지 고르고, 그 팔의 포트 / 캘리브레이션 값을 내준다.

    py -3 new_axis_calib.py --arm left      (명령줄)
    set ENDOWRIST_ARM=left                  (환경 변수, Linux 는 export ENDOWRIST_ARM=left)

둘 다 없으면 right. --arm 은 여기서 읽고 sys.argv 에서 빼므로 각 스크립트의 argparse 는
몰라도 된다. 값은 arm_right.py / arm_left.py 에 있다 (코드는 양팔 공통).
"""
from __future__ import annotations

import importlib
import os
import sys

ARMS = ("right", "left")


def _pick_arm() -> str:
    arm = os.environ.get("ENDOWRIST_ARM", "right")
    argv = sys.argv
    for i, a in enumerate(list(argv)):
        if a == "--arm" and i + 1 < len(argv):
            arm = argv[i + 1]
            del argv[i:i + 2]
            break
        if a.startswith("--arm="):
            arm = a.split("=", 1)[1]
            del argv[i]
            break
    arm = arm.strip().lower()
    if arm not in ARMS:
        raise SystemExit(f"--arm / ENDOWRIST_ARM 은 right 또는 left 여야 합니다 (받은 값: {arm!r})")
    os.environ["ENDOWRIST_ARM"] = arm      # 하위 프로세스 / 재실행도 같은 팔
    return arm


ARM = _pick_arm()
_DIR = os.path.dirname(os.path.abspath(__file__))
ARM_FILE = os.path.join(_DIR, f"arm_{ARM}.py")             # new_axis_calib.py 가 고쳐 쓰는 파일
CALIB_FILE = os.path.join(_DIR, f"calib_axis_{ARM}.json")  # new_axis_calib.py 원자료

_m = importlib.import_module(f"arm_{ARM}")
if os.name == "nt":
    PORT = _m.PORT_WINDOWS
else:
    PORT = _m.PORT_LINUX or f"(arm_{ARM}.py 의 PORT_LINUX 미설정 - --port 로 지정)"
ORIGINS = list(_m.ORIGINS)
MATRIX = [list(r) for r in _m.MATRIX]
MOTOR_LIMIT = list(_m.MOTOR_LIMIT)
