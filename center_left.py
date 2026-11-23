"""[왼팔용 COM4] center.py  -  조립 기준점. 모터 4개를 180도(step 2048)에 정렬한다.

왜 필요한가
-----------
와이어를 감기 전에 모든 서보를 가운데에 세워 둬야 한다. 그래야 양쪽으로
같은 거리를 쓸 수 있다. 한 축이라도 치우친 채로 감으면 그 방향의
가동범위만 먼저 끝나고, motion.py 의 대칭 변위표가 성립하지 않는다.

    step 2048 = 180도    (4096 step / 360도)

이 단계는 1_tune.bat 보다 **앞**이다. 원점(home)은 여기서 감고 난 뒤
tip 이 중립으로 서는 자리를 찾는 것이고, 여기는 그 이전의 기계적 기준이다.

쓰는 법
-------
    py -3 center_left.py                 현재 위치만 읽는다 (안전, 안 움직임)
    py -3 center_left.py --free          토크를 풀어 손으로 돌릴 수 있게 한다
    py -3 center_left.py --go            한 축씩 확인받으며 2048 로 보낸다
    py -3 center_left.py --go --all      네 축을 동시에 (와이어가 없을 때만)
    py -3 center_left.py --go --to 170   2048 대신 다른 각도로

주의
----
**와이어가 걸린 채로 --go 를 하면 당긴다.** 감기 전이거나 풀어 둔
상태에서만 쓸 것. 부하가 기준을 넘으면 즉시 멈추고 토크를 푼다.
"""
from __future__ import annotations

import os as _os
_os.environ["ENDOWRIST_ARM"] = "left"   # 왼팔용 고정 (COM4, arm_left.py / calib_axis_left.json)

import argparse
import sys
import time

import config as cfg
from sts3215 import STS3215, REG_PRESENT_TEMP, available_ports

CENTER_STEP = 2048          # 180도
STEP_PER_DEG = cfg.STEPS_PER_REV / 360.0

# 정렬은 손으로 붙잡을 수 있어야 한다. 튜닝용 SPEED 보다도 느리게 간다.
CENTER_SPEED = 100          # step/s
CENTER_ACC = 5              # 100 step/s^2 단위
CENTER_TORQUE = 200         # 0~1000. 걸리면 못 이기고 서도록 낮게.
CENTER_LOAD_ABORT = 160


def deg(step):
    return "?" if step is None else f"{step / STEP_PER_DEG:7.2f}도"


def read_all(bus):
    out = []
    for mid in cfg.MOTOR_IDS:
        r = bus.read_pos_and_load(mid)
        out.append(None if r is None else r[0])
    return out


def show(bus, target):
    pos = read_all(bus)
    print(f"\n  {'와이어':>6} {'ID':>3}  {'현재 step':>10} {'현재 각도':>10} "
          f"{'목표까지':>10}  {'온도':>5}")
    print("  " + "-" * 58)
    for i, mid in enumerate(cfg.MOTOR_IDS):
        p = pos[i]
        t = bus.read_reg(mid, REG_PRESENT_TEMP, 1)
        gap = "-" if p is None else f"{(target - p) / STEP_PER_DEG:+7.2f}도"
        shown = "응답없음" if p is None else str(p)
        temp = "?" if t is None else f"{t}C"
        print(f"  {cfg.MOTOR_LABELS[i]:>6} {mid:>3}  "
              f"{shown:>10} {deg(p):>10} {gap:>10}  {temp:>5}")
    return pos


def move_one(bus, mid, target, timeout=12.0):
    """한 축을 target 으로. 부하가 기준을 넘으면 멈추고 False."""
    bus.set_torque_limit(mid, CENTER_TORQUE)
    bus.set_torque(mid, True)
    bus.move_to(mid, target, CENTER_SPEED, CENTER_ACC)

    t0 = time.perf_counter()
    while time.perf_counter() - t0 < timeout:
        time.sleep(0.05)
        r = bus.read_pos_and_load(mid)
        if r is None:
            continue
        pos, load = r
        if abs(load) > CENTER_LOAD_ABORT:
            bus.set_torque(mid, False)
            print(f"      부하 {load} > {CENTER_LOAD_ABORT} — 멈췄습니다. "
                  f"step {pos} ({deg(pos)})")
            print("      와이어가 걸렸거나 기구가 끝단을 때렸습니다.")
            return False
        if abs(pos - target) <= 2:
            print(f"      도착. step {pos} ({deg(pos)})")
            return True

    r = bus.read_pos_and_load(mid)
    pos = "?" if r is None else r[0]
    print(f"      {timeout:.0f}초 안에 못 갔습니다. 지금 step {pos}")
    return False


def move_all(bus, ids, target, timeout=15.0):
    for mid in ids:
        bus.set_torque_limit(mid, CENTER_TORQUE)
        bus.set_torque(mid, True)
    bus.sync_move(ids, [target] * len(ids), CENTER_SPEED, CENTER_ACC)
    print(f"\n  {len(ids)}축 동시 이동 중...")

    t0 = time.perf_counter()
    while time.perf_counter() - t0 < timeout:
        time.sleep(0.1)
        arrived = True
        for mid in ids:
            r = bus.read_pos_and_load(mid)
            if r is None:
                arrived = False
                continue
            pos, load = r
            if abs(load) > CENTER_LOAD_ABORT:
                for m in ids:
                    bus.set_torque(m, False)
                print(f"  ID {mid} 부하 {load} > {CENTER_LOAD_ABORT} "
                      f"— 전 축 정지")
                return False
            if abs(pos - target) > 2:
                arrived = False
        if arrived:
            return True
    print(f"  {timeout:.0f}초 안에 다 도착하지 못했습니다.")
    return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=cfg.COM_PORT)
    ap.add_argument("--go", action="store_true", help="실제로 움직인다")
    ap.add_argument("--all", action="store_true", help="네 축 동시에")
    ap.add_argument("--free", action="store_true", help="토크를 풀고 끝낸다")
    ap.add_argument("--to", type=float, default=180.0, metavar="DEG",
                    help="목표 각도 (기본 180)")
    args = ap.parse_args()

    target = int(round(args.to * STEP_PER_DEG))
    if not (cfg.POSITION_MIN <= target <= cfg.POSITION_MAX):
        print(f"  {args.to}도 = step {target} 는 범위 밖입니다.")
        return 1

    try:
        bus = STS3215(args.port, cfg.BAUDRATE)
    except Exception as exc:
        print()
        print(f"  포트 {args.port} 를 열지 못했습니다: {exc}")
        ports = available_ports()
        if ports:
            print()
            print("  지금 쓸 수 있는 포트:")
            for line in ports:
                print(f"      {line}")
            print()
            print("  config.py 의 COM_PORT 를 고치거나 --port 로 넘기세요.")
        else:
            print()
            print("  시리얼 포트가 하나도 없습니다. USB 연결을 확인하세요.")
        return 1

    print(f"\n  포트 {args.port}   목표 {args.to}도 = step {target}")

    alive = [bus.ping(mid) for mid in cfg.MOTOR_IDS]
    if not any(alive):
        print("\n  응답하는 서보가 없습니다. ID / 배선 / 전원을 확인하세요.")
        bus.close()
        return 1
    if not all(alive):
        missing = [m for m, a in zip(cfg.MOTOR_IDS, alive) if not a]
        print(f"\n  ⚠ 응답 없는 ID: {missing}   (기대 {cfg.MOTOR_IDS})")

    show(bus, target)

    # ---- 손으로 돌리기 ----
    if args.free:
        for mid, a in zip(cfg.MOTOR_IDS, alive):
            if a:
                bus.set_torque(mid, False)
        print("\n  토크를 풀었습니다. 손으로 돌리세요.")
        print("  다 맞추면 이 창을 다시 열어 위치를 확인하면 됩니다.")
        bus.close()
        return 0

    # ---- 읽기만 ----
    if not args.go:
        print("\n  읽기만 했습니다. 실제로 움직이려면 --go 를 붙이세요.")
        print("  손으로 맞추려면 --free.")
        bus.close()
        return 0

    # ---- 움직인다 ----
    print("\n  " + "=" * 58)
    print("  와이어가 걸려 있으면 당깁니다. 감기 전이거나 풀어 둔")
    print("  상태인지 확인하세요.")
    print("  " + "=" * 58)
    if input("\n  진행할까요? (yes 를 입력) > ").strip().lower() != "yes":
        print("  취소했습니다.")
        bus.close()
        return 0

    ok = True
    if args.all:
        ok = move_all(bus, [m for m, a in zip(cfg.MOTOR_IDS, alive) if a],
                      target)
    else:
        for i, mid in enumerate(cfg.MOTOR_IDS):
            if not alive[i]:
                continue
            print(f"\n  [{cfg.MOTOR_LABELS[i]}] ID {mid} 를 "
                  f"{args.to}도로 보냅니다.")
            if input("      엔터로 진행, s 로 건너뛰기 > ").strip().lower() == "s":
                print("      건너뜀.")
                continue
            if not move_one(bus, mid, target):
                ok = False

    print("\n  ---- 결과 ----")
    pos = show(bus, target)
    bad = [cfg.MOTOR_LABELS[i] for i, p in enumerate(pos)
           if alive[i] and (p is None or abs(p - target) > 5)]
    if bad:
        print(f"\n  ⚠ 아직 안 맞은 축: {', '.join(bad)}")
        ok = False
    else:
        print(f"\n  ✓ 응답한 축이 모두 {args.to}도에 있습니다.")

    print("\n  토크는 켜 둔 채로 둡니다. 이 자리에서 와이어를 거세요.")
    print("  풀려면: py -3 center_left.py --free")
    bus.close()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
