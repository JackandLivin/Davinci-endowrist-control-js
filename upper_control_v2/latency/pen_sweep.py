#!/usr/bin/env python3
"""pen_sweep.py  -  가짜 Touch 펜으로 상위 제어기 전체(FR3 + 손목)를 사인 가진 -> 끝단(집게 끝) 레이턴시

    /usr/bin/python3 pen_sweep.py --dry-run            프로그램만 (진폭, 시간)
    /usr/bin/python3 pen_sweep.py                      /dev/shm/touch_sweep_right 에 쓰기 시작 (Enter 를 기다린다)
    /usr/bin/python3 pen_sweep.py --axes px py pz      위치만 / rx ry rz = 펜 몸통 축 회전만

touch_bridge 와 같은 공유 메모리 블록(240 바이트, seqlock)을 다른 이름으로 1 kHz 로 쓴다. upper_teleop 은
--shm 이름만 바꾸면 이것을 진짜 펜으로 읽는다 (코드 그대로). 버튼도 여기서 누른다.

순서
    1) 이것을 띄운다. 기준 자세 = 지금 진짜 펜(touch_bridge_right, 거치대에 꽂힌 것)의 위치/자세를 한 번 복사
       (--base-shm none 이면 원점 / 단위 회전). 그 자세로 가만히 쓴다, 버튼 안 누름.
    2) 상위 제어기를 이 이름으로: ./run_upper_right.sh --shm touch_sweep_right --no-align-start
       창: [현재 자리에서 토크 ON] -> [펜 제어 켜기]
    3) 여기서 Enter -> 앞 버튼 한 번 (추종 시작, 원점 묶음) -> 2 s 정지 -> 구간들 -> 2 s 정지
    4) 끝나면 Enter = 앞 버튼 한 번 더 (= 종료: 손목 0 -> FR3 복귀). 아니면 창/터미널에서 Ctrl-C.
    5) e2e_analyze.py 가 상위 제어기 기록(logs/coord_*.csv + _servo.csv)과 이 프로그램(results/pen_*.json)으로 분석.

진폭 규칙 (기존 FR3 스윕과 같은 생각: 속도 상한과 구멍 제한 안)
    위치  집게 끝 A(f) = min(--pos-amp 8 mm, --max-speed 20 mm/s / w)  (펜 = A / 배율)
          -> 구멍 15 cm 에서 기울기 최대 3 도, 깊이 +-8 mm (후퇴 한계 15 mm 안)
    회전  펜 몸통 축 th(f) = min(--rot-amp 12 도, --max-rot-rate 0.6 rad/s / w)
          -> 레버 보상(집게 끝 고정)으로 FR3 가 30 mm x th 만큼 움직인다: 최대 18 mm/s. 롤 12 도 < 롤 나눔 데드밴드 20 도
    FR3 제어기 max_linear_velocity 50 mm/s, 상위 제어기 펜 속도 정지 1 m/s / 튐 15 mm 에서 멀다.

안전
    - 실제 touch_bridge 이름(touch_bridge_right / touch_bridge)에는 절대 쓰지 않는다
    - Ctrl-C 한 번 = 가진 중이면 1 s 동안 기준 자세로 서서히 돌아가 가만히 쓴다 (상위 제어기는 그 자리 추종).
      두 번 = 쓰기를 멈추고 끝낸다 -> 상위 제어기가 '펜 데이터 끊김 0.1 s' 로 그 자리에 선다 (안전 정지)
    - 버튼은 Enter 로만 누른다
"""
from __future__ import annotations

import argparse
import math
import mmap
import os
import signal
import struct
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
for p in (str(HERE),):
    if p not in sys.path:
        sys.path.insert(0, p)

import numpy as np                                    # noqa: E402

from sweeplib import Segment, cycles_for, save_json   # noqa: E402

SHM_MAGIC = 0x54424147
OFF_MAGIC, OFF_SEQ, OFF_BUTTONS = 0, 8, 12
OFF_POS, OFF_TF, OFF_GIMBAL, OFF_STAMP = 16, 40, 168, 192
SHM_SIZE = 240
BTN_FRONT = 0x1
REAL_NAMES = ("touch_bridge", "touch_bridge_right")
# coordinator.BASE_MAP: 펜(Touch) 이동 d -> 베이스 = BASE_MAP @ d  (-z -> +x, +x -> -y, +y -> +z)
BASE_MAP = np.array([[0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
AXES = ("px", "py", "pz", "rx", "ry", "rz")
OUT_DIR = HERE / "results"


def rot_axis(axis: int, ang: float) -> np.ndarray:
    c, s = math.cos(ang), math.sin(ang)
    if axis == 0:
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    if axis == 1:
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def read_block(name: str):
    """진짜 touch_bridge 블록을 한 번 읽는다 (읽기만). (pos mm, R, gimbal) 또는 None."""
    path = "/dev/shm/" + name
    try:
        with open(path, "rb") as fh:
            mm = mmap.mmap(fh.fileno(), SHM_SIZE, access=mmap.ACCESS_READ)
            if struct.unpack_from("<I", mm, OFF_MAGIC)[0] != SHM_MAGIC:
                return None
            for _ in range(64):
                s0 = struct.unpack_from("<I", mm, OFF_SEQ)[0]
                if s0 & 1:
                    continue
                pos = struct.unpack_from("<3d", mm, OFF_POS)
                tf = struct.unpack_from("<16d", mm, OFF_TF)
                gim = struct.unpack_from("<3d", mm, OFF_GIMBAL)
                stamp = struct.unpack_from("<Q", mm, OFF_STAMP)[0]
                if struct.unpack_from("<I", mm, OFF_SEQ)[0] == s0:
                    break
            else:
                return None
            mm.close()
    except (FileNotFoundError, ValueError):
        return None
    if stamp == 0 or time.time() - stamp * 1e-6 > 1.0:
        return None
    R = np.array([[tf[0], tf[4], tf[8]], [tf[1], tf[5], tf[9]], [tf[2], tf[6], tf[10]]])
    return np.array(pos, float), R, np.array(gim, float)


class Writer:
    def __init__(self, name: str):
        if name in REAL_NAMES:
            raise SystemExit(f"{name} 는 진짜 touch_bridge 이름입니다. 다른 이름을 쓰세요 (기본 touch_sweep_right).")
        self.path = "/dev/shm/" + name
        old = read_block(name)
        if old is not None:
            raise SystemExit(f"{self.path} 에 누가 벌써 쓰고 있습니다 (다른 pen_sweep?). 그것을 끄고 다시.")
        fd = os.open(self.path, os.O_RDWR | os.O_CREAT, 0o666)
        os.ftruncate(fd, SHM_SIZE)
        self.mm = mmap.mmap(fd, SHM_SIZE)
        os.close(fd)
        self.seq = struct.unpack_from("<I", self.mm, OFF_SEQ)[0] & ~1
        struct.pack_into("<I", self.mm, OFF_MAGIC, SHM_MAGIC)

    def write(self, pos_mm: np.ndarray, R: np.ndarray, buttons: int, gimbal: np.ndarray) -> None:
        self.seq += 1
        struct.pack_into("<I", self.mm, OFF_SEQ, self.seq & 0xFFFFFFFF)          # 홀수 = 쓰는 중
        struct.pack_into("<I", self.mm, OFF_BUTTONS, buttons)
        struct.pack_into("<3d", self.mm, OFF_POS, *[float(x) for x in pos_mm])
        tf = [R[0, 0], R[1, 0], R[2, 0], 0.0, R[0, 1], R[1, 1], R[2, 1], 0.0,
              R[0, 2], R[1, 2], R[2, 2], 0.0, pos_mm[0], pos_mm[1], pos_mm[2], 1.0]
        struct.pack_into("<16d", self.mm, OFF_TF, *[float(x) for x in tf])
        struct.pack_into("<3d", self.mm, OFF_GIMBAL, *[float(x) for x in gimbal])
        struct.pack_into("<Q", self.mm, OFF_STAMP, int(time.time() * 1e6))
        self.seq += 1
        struct.pack_into("<I", self.mm, OFF_SEQ, self.seq & 0xFFFFFFFF)

    def close(self) -> None:
        try:
            self.mm.close()
        except Exception:
            pass


def build_program(args) -> list[Segment]:
    segs = []
    for ax in args.axes:
        for f in args.freqs:
            w = 2.0 * math.pi * f
            if ax[0] == "p":
                amp = min(args.pos_amp, args.max_speed / w)          # 집게 끝 [m]
            else:
                amp = min(math.radians(args.rot_amp), args.max_rot_rate / w)   # 펜 회전 [rad]
            segs.append(Segment("pos" if ax[0] == "p" else "rot", ax, f, amp,
                                cycles_for(f, args.dwell, args.min_cycles, args.max_cycles), args.settle))
    return segs


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--shm", default="touch_sweep_right", help="쓸 공유 메모리 이름 (상위 제어기 --shm 과 같게)")
    ap.add_argument("--base-shm", default="touch_bridge_right",
                    help="기준 자세를 복사할 진짜 펜 (거치대에 꽂아 둘 것). none = 원점/단위 회전")
    ap.add_argument("--scale", type=float, default=1.0 / 3.0, help="상위 제어기 --scale 과 같게 (기본 1/3)")
    ap.add_argument("--axes", nargs="+", default=list(AXES), choices=AXES,
                    help="px/py/pz = 집게 끝 베이스 x/y/z 이동, rx/ry/rz = 펜 몸통 축 회전")
    ap.add_argument("--freqs", type=float, nargs="+", default=[0.2, 0.4, 0.7, 1.1, 1.8])
    ap.add_argument("--pos-amp", type=float, default=0.008, help="집게 끝 최대 진폭 [m]")
    ap.add_argument("--max-speed", type=float, default=0.020, help="집게 끝 최고 속도 [m/s]")
    ap.add_argument("--rot-amp", type=float, default=12.0, help="회전 최대 진폭 [도]")
    ap.add_argument("--max-rot-rate", type=float, default=0.6, help="회전 최고 속도 [rad/s]")
    ap.add_argument("--dwell", type=float, default=8.0)
    ap.add_argument("--min-cycles", type=int, default=3)
    ap.add_argument("--max-cycles", type=int, default=30)
    ap.add_argument("--settle", type=float, default=1.0)
    ap.add_argument("--hold", type=float, default=2.0, help="버튼 누른 뒤 / 끝난 뒤 정지 [s]")
    ap.add_argument("--rate", type=float, default=1000.0, help="쓰기 주기 [Hz]")
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()

    segs = build_program(args)
    total = sum(s.duration for s in segs) + 2 * args.hold
    print(f"끝단 스윕: {len(segs)} 구간, 약 {total / 60:.1f} 분, 배율 {args.scale:.3f}")
    for s in segs:
        w = 2 * math.pi * s.freq
        if s.kind == "pos":
            print(f"  {s.axis}  {s.freq:4.2f} Hz  집게 끝 {s.amp * 1e3:5.2f} mm (펜 {s.amp / args.scale * 1e3:5.1f} mm)"
                  f"  최고 {s.amp * w * 1e3:5.1f} mm/s  {s.cycles:2d} 주기 {s.duration:5.1f} s")
        else:
            print(f"  {s.axis}  {s.freq:4.2f} Hz  회전 {math.degrees(s.amp):5.2f}도  최고 {math.degrees(s.amp * w):5.1f}도/s"
                  f"  (레버 30 mm -> FR3 {0.03 * s.amp * w * 1e3:4.1f} mm/s)  {s.cycles:2d} 주기 {s.duration:5.1f} s")
    if args.dry_run:
        return

    base = None if args.base_shm == "none" else read_block(args.base_shm)
    if base is None:
        if args.base_shm != "none":
            print(f"[알림] {args.base_shm} 를 못 읽어서 원점 / 단위 회전을 기준으로 씁니다")
        p0, R0, g0 = np.zeros(3), np.eye(3), np.zeros(3)
    else:
        p0, R0, g0 = base
        print(f"기준 자세 = {args.base_shm} 지금 값: 위치 {np.round(p0, 1).tolist()} mm, 펜 z 축 {np.round(R0[:, 2], 3).tolist()}")

    wr = Writer(args.shm)
    state = {"phase": "idle", "front": 0, "stop": 0, "enter": 0}
    lock = threading.Lock()

    def on_sigint(_s, _f):
        state["stop"] += 1

    signal.signal(signal.SIGINT, on_sigint)
    signal.signal(signal.SIGTERM, on_sigint)

    def stdin_reader():
        for _line in sys.stdin:
            with lock:
                state["enter"] += 1

    threading.Thread(target=stdin_reader, daemon=True).start()

    out = args.out or OUT_DIR / time.strftime("pen_%Y%m%d_%H%M%S")
    out.parent.mkdir(parents=True, exist_ok=True)
    presses: list[float] = []
    period = 1.0 / args.rate
    offset_p, offset_R = np.zeros(3), np.eye(3)     # 지금 내는 변위 (Ctrl-C 때 서서히 0 으로)
    fade_from = None
    press_until = 0.0
    seg_i, seg_t0 = -1, 0.0
    hold_until = 0.0
    print(f"\n{wr.path} 에 쓰는 중 (기준 자세, 버튼 안 누름).")
    print(f"상위 제어기: ./run_upper_right.sh --shm {args.shm} --no-align-start   "
          f"-> 창에서 [토크 ON] -> [펜 제어 켜기] -> 여기서 Enter")
    enter_seen = 0
    t_next = time.monotonic()
    try:
        while True:
            now = time.monotonic()
            if state["stop"] >= 2:
                print("Ctrl-C 두 번 - 쓰기를 멈춥니다 (상위 제어기는 펜 끊김으로 그 자리에 섭니다)")
                break
            with lock:
                enters = state["enter"]
            new_enter = enters > enter_seen
            enter_seen = enters

            ph = state["phase"]
            if state["stop"] == 1 and ph in ("hold0", "sweep"):
                print("Ctrl-C - 1 s 동안 기준 자세로 돌아갑니다 (한 번 더 = 쓰기 멈춤)")
                fade_from = (now, offset_p.copy(), offset_R.copy())
                state["phase"] = ph = "fade"
                state["stop"] = 0
                if seg_i >= 0 and segs[seg_i].t_start is not None and segs[seg_i].t_end is None:
                    segs[seg_i].t_end = None
                    segs[seg_i].t_start = None           # 덜 끝난 구간은 분석에서 뺀다
            elif state["stop"] == 1:
                print("Ctrl-C - 끝냅니다 (상위 제어기는 펜 끊김으로 그 자리에 섭니다)")
                break

            if ph == "idle" and new_enter:
                press_until = now + 0.15
                presses.append(now)
                print("앞 버튼 (추종 시작)")
                state["phase"] = ph = "hold0"
                hold_until = now + args.hold
            elif ph == "hold0" and now >= hold_until:
                seg_i, seg_t0 = 0, now
                segs[0].t_start = now
                state["phase"] = ph = "sweep"
                print(f"  구간 1/{len(segs)}: {segs[0].axis} {segs[0].freq:.2f} Hz")
            elif ph == "sweep":
                s = segs[seg_i]
                if now - seg_t0 >= s.duration:
                    s.t_end = now
                    seg_i += 1
                    if seg_i >= len(segs):
                        state["phase"] = ph = "hold1"
                        hold_until = now + args.hold
                        offset_p, offset_R = np.zeros(3), np.eye(3)
                    else:
                        seg_t0 = now
                        segs[seg_i].t_start = now
                        print(f"  구간 {seg_i + 1}/{len(segs)}: {segs[seg_i].axis} {segs[seg_i].freq:.2f} Hz")
            elif ph == "fade" and now - fade_from[0] >= 1.0:
                offset_p, offset_R = np.zeros(3), np.eye(3)
                state["phase"] = ph = "done"
                print("기준 자세. Enter = 앞 버튼 (종료: 손목 0 -> FR3 복귀), Ctrl-C = 쓰기 멈춤")
            elif ph == "hold1" and now >= hold_until:
                state["phase"] = ph = "done"
                save_json(out.with_suffix(".json"), dict(
                    kind="pen_sweep", shm=args.shm, scale=args.scale, base_pos_mm=p0, base_R=R0,
                    base_map=BASE_MAP, presses=presses, segments=[x.to_json() for x in segs],
                    created=time.strftime("%Y-%m-%d %H:%M:%S")))
                print(f"가진 끝. 프로그램: {out.with_suffix('.json')}")
                print("Enter = 앞 버튼 (종료: 손목 0 -> FR3 복귀), Ctrl-C = 쓰기 멈춤")
            elif ph == "done" and new_enter:
                press_until = now + 0.15
                presses.append(now)
                print("앞 버튼 (종료) - 상위 제어기가 손목 0 -> FR3 복귀 후 끝납니다. 끝나면 Ctrl-C 로 이것도 끄세요")
                state["phase"] = ph = "quit"

            if ph == "sweep":
                s = segs[seg_i]
                v = s.value(now - seg_t0)
                k = "xyz".index(s.axis[1])
                if s.kind == "pos":
                    e = np.zeros(3)
                    e[k] = v
                    offset_p = (BASE_MAP.T @ e) / args.scale * 1e3       # 집게 끝 [m] -> 펜 [mm]
                    offset_R = np.eye(3)
                else:
                    offset_p = np.zeros(3)
                    offset_R = rot_axis(k, v)
            elif ph == "fade":
                u = min(1.0, (now - fade_from[0]) / 1.0)
                u = u * u * (3 - 2 * u)
                offset_p = (1 - u) * fade_from[1]
                # 회전은 축각으로 줄인다
                Rf = fade_from[2]
                ang = math.acos(max(-1.0, min(1.0, (np.trace(Rf) - 1) / 2)))
                if ang > 1e-9:
                    axv = np.array([Rf[2, 1] - Rf[1, 2], Rf[0, 2] - Rf[2, 0], Rf[1, 0] - Rf[0, 1]]) / (2 * math.sin(ang))
                    a = (1 - u) * ang
                    K = np.array([[0, -axv[2], axv[1]], [axv[2], 0, -axv[0]], [-axv[1], axv[0], 0]])
                    offset_R = np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K
                else:
                    offset_R = np.eye(3)

            buttons = BTN_FRONT if now < press_until else 0
            wr.write(p0 + offset_p, R0 @ offset_R, buttons, g0)

            t_next += period
            slack = t_next - time.monotonic()
            if slack > 0:
                time.sleep(slack)
            elif slack < -0.05:
                t_next = time.monotonic()
    finally:
        if state["phase"] in ("fade", "sweep", "hold0", "hold1", "done", "quit") and not out.with_suffix(".json").exists():
            save_json(out.with_suffix(".json"), dict(
                kind="pen_sweep", shm=args.shm, scale=args.scale, base_pos_mm=p0, base_R=R0, base_map=BASE_MAP,
                presses=presses, segments=[x.to_json() for x in segs], aborted=True,
                created=time.strftime("%Y-%m-%d %H:%M:%S")))
            print(f"프로그램 (중단됨): {out.with_suffix('.json')}")
        wr.close()


if __name__ == "__main__":
    main()
