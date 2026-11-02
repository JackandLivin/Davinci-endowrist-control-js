"""calib.py  -  원점(home)과 (선택) 행렬의 저장/읽기.

calib.json
    motor_ids   저장할 때의 모터 구성. 다르면 파일 전체를 버린다.
    home        원점 step (tip 이 중립인 자리)
    matrix      (선택) motion.AXES 를 덮어쓸 행. 없으면 motion.py 의 값.

없으면 config.HOME_DEFAULT (= 180도 정렬) 를 쓴다.
"""
from __future__ import annotations

import json
import time
from pathlib import Path

import config as cfg
import motion

PATH = Path(__file__).with_name(cfg.CALIB_FILE)


def load(path: Path = PATH) -> dict:
    d = {"home": list(cfg.HOME_DEFAULT), "matrix": {}, "from_file": False}
    try:
        raw = json.loads(Path(path).read_text(encoding="utf-8"))
    except Exception:
        return d
    if raw.get("motor_ids") != list(cfg.MOTOR_IDS):
        return d
    h = raw.get("home")
    if (isinstance(h, list) and len(h) == cfg.MOTOR_COUNT
            and all(isinstance(v, (int, float)) for v in h)):
        d["home"] = [int(v) for v in h]
        d["from_file"] = True
    mat = raw.get("matrix")
    if isinstance(mat, dict):
        d["matrix"] = mat
    return d


def save(home: list[int], path: Path = PATH) -> None:
    d = load(path)
    out = {
        "created": time.strftime("%Y-%m-%d %H:%M:%S"),
        "motor_ids": list(cfg.MOTOR_IDS),
        "home": [int(v) for v in home],
        "matrix": d["matrix"],
    }
    Path(path).write_text(json.dumps(out, ensure_ascii=False, indent=2),
                          encoding="utf-8")


def apply(d: dict) -> list[str]:
    """calib 의 행렬을 motion.AXES 에 반영. **load() 직후에 부를 것.**"""
    if not d.get("matrix"):
        return []
    return motion.set_axes(d["matrix"])
