#!/usr/bin/env python3
"""wrist_sweep.py  -  엔도리스트 손목 4축(Roll / Pitch / Yaw / Grip) 사인 스윕 (서보 직접 구동, ROS 없음)

    /usr/bin/python3 wrist_sweep.py --dry-run              프로그램(주파수, 진폭, 시간)만 보여준다
    /usr/bin/python3 wrist_sweep.py --sim                  가짜 서보로 (장치 없이) 끝까지
    /usr/bin/python3 wrist_sweep.py                        실기. 끝나면 wrist_analyze.py 를 바로 돌린다
    /usr/bin/python3 wrist_sweep.py --axes Pitch Yaw       일부 축만

무엇을 재나
    상위 제어기(upper_teleop.py)에서 손목 경로는
        상위 제어기 손목 목표 (200 Hz) -> 창 틱 (20 ms) 궤적 속도 상한 -> sync_move -> 서보 -> 실제 각
    이 스크립트는 그 뒤쪽을 창과 **같은 방식**으로 돈다: 20 ms 틱마다 연속 사인 목표를 읽고, 같은 궤적 속도
    상한(--max-step-s, 기본 1000 step/s = upper_teleop --wrist-speed 기본)을 거쳐, 같은 패킷(sync_move,
    SERVO_SPEED, ACC 0)으로 보낸다. 다른 점은 실측 읽기뿐이다: 창은 틱마다 모터 2 개를 돌려 읽어서
    (모터마다 25 Hz) 실측이 평균 수십 ms 묵는데, 여기서는 틱 사이 남는 시간 내내 스윕하는 축의 모터만
    읽고 **읽은 시각을 하나하나** 남긴다. 그래서 '실측이 늦게 도착한 것' 이 레이턴시에 섞이지 않는다.

    결과 (wrist_analyze.py):
        경로   연속 목표 -> 실제 각   = 상위 제어기 출력에서 손목까지 (--wrist-delay / --pivot-lead 의 기준)
        서보   보낸 계단 명령 -> 실제 각 = 서보 자체 (창 틱의 계단 지연을 뺀 것)
    축마다, 모터마다.

진폭 규칙
    A(f) = min(축 최대 진폭, rate_frac * max_step_s / (2 pi f * 가장 많이 도는 모터의 계수 * step/도))
    = 창 궤적의 속도 상한에 절대 안 닿게 (닿으면 그 구간은 속도 제한기를 잰 것이 된다). 닿은 틱 비율을 기록.
    축 가운데: Roll / Pitch / Yaw 0, Grip 35 (닫힘 쪽 한계를 피해서). 다른 축은 그 자리에 둔다.

안전
    - 다른 프로그램(upper_teleop, 슬라이더)이 포트를 잡고 있으면 시작하지 않는다 (배타적으로 연다)
    - 4 개 모터가 다 응답해야 토크를 켠다. 현재 자리에서 켜고, 0 자세까지 천천히(--approach-deg-s) 간다
    - 슬라이더와 같은 부하/온도 정지 (LOAD_ABORT, LOAD_SUSTAIN, TEMP_ABORT_C) -> 전 모터 토크 OFF
    - 모든 목표는 new_axis_slider.resolve 로 한계 안에 푼 뒤에 보낸다
    - Ctrl-C 한 번 = 스윕 중단 -> 0 자세로 천천히 -> 토크 OFF. 두 번 = 바로 토크 OFF
    - FR3 는 건드리지 않는다. 기구는 구멍 밖이든 안이든 되지만, 안이면 집게 끝이 ±1.5 cm 쯤 쓸린다
"""
from __future__ import annotations

import argparse
import fcntl
import json
import math
import os
import random
import signal
import subprocess
import sys
import time
from collections import deque
from pathlib import Path

HERE = Path(__file__).resolve().parent
WRIST_DIR = HERE.parent.parent                       # Endowrist/Endowrist (new_axis_slider.py)
for p in (str(HERE), str(WRIST_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

import numpy as np                                    # noqa: E402

import new_axis_slider as base                        # noqa: E402  (읽기만: 행렬, 한계, 프로토콜)
from new_axis_slider import AXES, MATRIX, MOTOR_IDS, STEP_PER_DEG, motor_deg, resolve, step_of  # noqa: E402
from sweeplib import Segment, cycles_for, save_json   # noqa: E402

# 축별: 가운데, 최대 진폭 [도], 이 축이 움직이는 모터 (0 부터, MATRIX 행)
AXIS_CFG = {
    "Roll":  dict(center=0.0, amp_max=30.0),
    "Pitch": dict(center=0.0, amp_max=25.0),
    "Yaw":   dict(center=0.0, amp_max=30.0),
    "Grip":  dict(center=35.0, amp_max=25.0),
}
OUT_DIR = HERE / "results"


def axis_motors(a: str) -> list[int]:
    j = AXES.index(a)
    return [i for i in range(4) if abs(MATRIX[i][j]) > 1e-6]


def kmax(a: str) -> float:
    j = AXES.index(a)
    return max(abs(MATRIX[i][j]) for i in range(4))


def build_program(args) -> list[Segment]:
    segs = []
    for a in args.axes:
        cfg = AXIS_CFG[a]
        for f in args.freqs:
            w = 2.0 * math.pi * f
            amp_rate = args.rate_frac * args.max_step_s / (w * kmax(a) * STEP_PER_DEG)
            amp = min(cfg["amp_max"] * args.amp_scale, amp_rate)
            segs.append(Segment("wrist", a, f, amp, cycles_for(f, args.dwell, args.min_cycles, args.max_cycles),
                                args.settle, center=cfg["center"]))
    return segs


# ---- 버스 ---------------------------------------------------------------------
class ExclusiveBus(base.Bus):
    """new_axis_slider.Bus 와 같고, 포트를 배타적으로 연다 (다른 프로그램이 잡고 있으면 실패)."""

    def __init__(self, port: str, baud: int):
        import serial
        self.ser = serial.Serial(port, baud, timeout=0.01, write_timeout=0.05, exclusive=True)
        try:
            self.ser.set_low_latency_mode(True)          # 창(PenApp._low_latency)과 같게
        except Exception:
            pass


class FakeBus:
    """가짜 서보 4 개: 명령 -> 순수 지연 L -> 1 차 지체 T -> SERVO_SPEED 상한, 실측은 정수 step.
    통신 한 번에 실제처럼 시간이 걸린다 (time.sleep)."""

    def __init__(self, L: float, T: float, txrx_s: float = 0.0012, noise_step: float = 0.4):
        self.L, self.T, self.txrx, self.noise = L, T, txrx_s, noise_step
        self.cmd = deque()                                # (t, [step x4])
        self.x = [float(o) for o in base.ORIGINS]
        self.tgt = list(self.x)
        self.t = time.monotonic()
        self.torque = [False] * 4

    class _Ser:
        def set_low_latency_mode(self, on):
            pass

    ser = _Ser()

    def _advance(self, now: float) -> None:
        while self.t < now:
            dt = min(0.0005, now - self.t)
            self.t += dt
            while self.cmd and self.cmd[0][0] <= self.t - self.L:
                self.tgt = self.cmd.popleft()[1]
            a = 1.0 if self.T <= 0 else 1.0 - math.exp(-dt / self.T)
            for i in range(4):
                if not self.torque[i]:
                    continue
                dx = a * (self.tgt[i] - self.x[i])
                cap = base.SERVO_SPEED * dt
                self.x[i] += max(-cap, min(cap, dx))

    def _io(self) -> float:
        time.sleep(self.txrx * random.uniform(0.8, 1.2))
        now = time.monotonic()
        self._advance(now)
        return now

    def close(self): pass
    def ping(self, mid): self._io(); return True
    def set_limit(self, mid, v): self._io(); return True
    def temp(self, mid): self._io(); return 35
    def torque_reg(self, mid): self._io(); return int(self.torque[mid - 1])

    def set_torque(self, mid, on):
        self._io()
        self.torque[mid - 1] = bool(on)
        return True

    def pos_load(self, mid):
        self._io()
        x = self.x[mid - 1] + random.gauss(0.0, self.noise)
        return int(round(x)), 20

    def move(self, mid, pos, speed, acc):
        now = self._io()
        tgt = list(self.cmd[-1][1]) if self.cmd else list(self.tgt)
        tgt[mid - 1] = float(pos)
        self.cmd.append((now, tgt))
        return True

    def sync_move(self, ids, positions, speed, acc):
        now = self._io()
        tgt = list(self.cmd[-1][1]) if self.cmd else list(self.tgt)
        for mid, p in zip(ids, positions):
            tgt[mid - 1] = float(p)
        self.cmd.append((now, tgt))


# ---- 스윕 ---------------------------------------------------------------------
class Abort(Exception):
    pass


class Sweeper:
    def __init__(self, bus, args):
        self.bus, self.args = bus, args
        self.q = {a: 0.0 for a in AXES}                   # 궤적이 내는 값 (창의 App.q)
        self.goal = {a: 0.0 for a in AXES}
        self.sent: list[int] | None = None
        self.t_last = time.perf_counter()
        self.stop = 0                                     # Ctrl-C 횟수
        self.watch = list(range(4))
        self.poll_k = 0
        self.over_since = [None] * 4
        self.temp_t = [0.0] * 4
        self.last_pos: list[int | None] = [None] * 4
        # 기록
        self.tick_t, self.tick_ref, self.tick_q, self.tick_cmd, self.tick_sent, self.tick_lim = [], [], [], [], [], []
        self.poll = []                                    # (t0, t1, 모터 0..3, pos, load)
        self.notes: list[str] = []

    # -- 서보 --
    def read_pos(self, i: int):
        for _ in range(3):
            r = self.bus.pos_load(MOTOR_IDS[i])
            if r is not None:
                return r[0]
        return None

    def torque_all(self, on: bool) -> list[str]:
        bad = []
        for mid in MOTOR_IDS:
            for _ in range(5):
                try:
                    self.bus.set_torque(mid, on)
                    if self.bus.torque_reg(mid) == int(on):
                        break
                except Exception:
                    pass
            else:
                bad.append(str(mid))
        return bad

    def start(self) -> None:
        for mid in MOTOR_IDS:
            if not self.bus.ping(mid):
                raise SystemExit(f"모터 ID {mid} 가 응답하지 않습니다 - 전원 / 케이블 확인. 토크를 켜지 않았습니다.")
        for mid in MOTOR_IDS:
            self.bus.set_limit(mid, base.TORQUE_LIMIT)
        pos = [self.read_pos(i) for i in range(4)]
        if any(p is None for p in pos):
            raise SystemExit("위치를 읽지 못했습니다. 토크를 켜지 않았습니다.")
        for mid, p in zip(MOTOR_IDS, pos):               # 지금 자리를 목표로 먼저 (슬라이더 torque_on_here 와 같게)
            self.bus.move(mid, p, 200, 5)
        bad = self.torque_all(True)
        if bad:
            self.torque_all(False)
            raise SystemExit(f"ID {', '.join(bad)} 토크를 켰는지 확인 못 함 - 전부 끄고 멈춥니다.")
        ax = base.axes_from_motors([base.deg_of(i, p) for i, p in enumerate(pos)])
        self.q = dict(zip(AXES, ax))
        self.goal = dict(self.q)
        self.sent = list(pos)
        self.last_pos = list(pos)
        self.t_last = time.perf_counter()
        print("토크 ON (현재 자리): " + "  ".join(f"{a} {self.q[a]:+.1f}" for a in AXES))

    def finish(self) -> None:
        bad = self.torque_all(False)
        print("토크 OFF" + (f"  [경고] ID {', '.join(bad)} 꺼졌는지 확인 못 함 - 전원 확인" if bad else ""))

    # -- 한 틱 --
    def _trajectory(self, max_step_s: float) -> bool:
        """new_axis_slider.App._trajectory 와 같다 (직선, 가장 많이 도는 모터가 상한). 깎였으면 True."""
        now = time.perf_counter()
        dt = max(0.0, min(base.DT_MAX, now - self.t_last))
        self.t_last = now
        e = [self.goal[a] - self.q[a] for a in AXES]
        far = max(abs(x) * STEP_PER_DEG for x in motor_deg(e))
        if far < 0.3:
            self.q = dict(self.goal)
            return False
        s = min(1.0, max_step_s * dt / far)
        for j, a in enumerate(AXES):
            self.q[a] += s * e[j]
        return s < 1.0 - 1e-9

    def _send(self) -> bool:
        m = motor_deg([self.q[a] for a in AXES])
        if any(abs(x) > 180.0 for x in m):
            raise Abort("모터 각도가 +-180 을 넘는 목표")
        cmd = [step_of(i, x) for i, x in enumerate(m)]
        if any(c < 0 or c > 4095 for c in cmd):
            raise Abort("목표 step 이 0~4095 밖")
        if cmd != self.sent:
            self.bus.sync_move(MOTOR_IDS, cmd, base.SERVO_SPEED, base.SERVO_ACC)
            self.sent = cmd
            return True
        return False

    def _poll_one(self, i: int) -> None:
        t0 = time.monotonic()
        r = self.bus.pos_load(MOTOR_IDS[i])
        t1 = time.monotonic()
        if r is None:
            return
        pos, load = r
        self.last_pos[i] = pos
        self.poll.append((t0, t1, i, pos, load))
        if load > base.LOAD_ABORT:
            raise Abort(f"모터 ID {MOTOR_IDS[i]} 부하 {load} > {base.LOAD_ABORT}")
        if load > base.LOAD_SUSTAIN:
            if self.over_since[i] is None:
                self.over_since[i] = t1
            elif t1 - self.over_since[i] >= base.LOAD_SUSTAIN_S:
                raise Abort(f"모터 ID {MOTOR_IDS[i]} 부하 {load} > {base.LOAD_SUSTAIN} 가 {base.LOAD_SUSTAIN_S:g}초 지속")
        else:
            self.over_since[i] = None
        if t1 - self.temp_t[i] > 2.0:
            self.temp_t[i] = t1
            tc = self.bus.temp(MOTOR_IDS[i])
            if tc is not None and tc >= base.TEMP_ABORT_C:
                raise Abort(f"모터 ID {MOTOR_IDS[i]} 온도 {tc}C")

    def tick(self, ref: dict, max_step_s: float, deadline: float) -> None:
        resolved, notes = resolve(ref)
        if notes:
            raise Abort("스윕 목표가 한계에 걸림: " + "; ".join(notes))
        self.goal = resolved
        lim = self._trajectory(max_step_s)
        t_send = time.monotonic()
        sent = self._send()
        self.tick_t.append(t_send)
        self.tick_ref.append([ref[a] for a in AXES])
        self.tick_q.append([self.q[a] for a in AXES])
        self.tick_cmd.append(list(self.sent))
        self.tick_sent.append(sent)
        self.tick_lim.append(lim)
        # 틱 사이: 스윕하는 축의 모터를 돌려 읽는다. 8 번에 한 번은 나머지 모터 (부하 감시)
        others = [i for i in range(4) if i not in self.watch]
        while time.monotonic() < deadline - 0.0015:
            self.poll_k += 1
            if others and self.poll_k % 8 == 0:
                i = others[(self.poll_k // 8) % len(others)]
            else:
                i = self.watch[self.poll_k % len(self.watch)]
            self._poll_one(i)

    # -- 동작 --
    def run_ref(self, ref_fn, duration: float, max_step_s: float) -> None:
        """duration 초 동안 매 틱 ref_fn(t) 을 목표로."""
        period = self.args.tick_ms / 1000.0
        t0 = time.monotonic()
        k = 0
        while True:
            if self.stop:
                raise KeyboardInterrupt
            now = time.monotonic()
            if now - t0 >= duration:
                return
            k += 1
            deadline = t0 + k * period
            self.tick(ref_fn(now - t0), max_step_s, deadline)
            slack = deadline - time.monotonic()
            if slack > 0:
                time.sleep(slack)

    def approach(self, target: dict, speed_deg_s: float, hold: float = 0.5) -> None:
        """target 까지 천천히 (가장 많이 도는 모터 speed_deg_s), 닿은 뒤 hold 초."""
        step_s = speed_deg_s * STEP_PER_DEG
        far = max(abs(x) * STEP_PER_DEG for x in motor_deg([target[a] - self.q[a] for a in AXES]))
        dur = far / step_s + hold + 0.1
        self.run_ref(lambda _t: dict(target), dur, step_s)

    def segment(self, seg: Segment, rest: dict) -> None:
        a = seg.axis
        self.watch = axis_motors(a)
        c = seg.extra["center"]

        def ref(t):
            r = dict(rest)
            r[a] = c + seg.value(t)
            return r

        seg.t_start = time.monotonic()
        self.run_ref(ref, seg.duration, self.args.max_step_s)
        seg.t_end = time.monotonic()
        lim = np.array(self.tick_lim[-int(seg.duration / (self.args.tick_ms / 1000.0)):], bool)
        n_poll = sum(1 for p in self.poll if p[0] >= seg.t_start)
        print(f"  {a:<5} {seg.freq:5.2f} Hz  진폭 {seg.amp:5.2f}도  {seg.cycles:2d} 주기  "
              f"폴링 {n_poll / seg.duration:5.0f}/s  속도 상한 걸린 틱 {100 * lim.mean():4.1f} %")

    def save(self, out: Path, segs: list[Segment], meta: dict) -> None:
        P = np.array(self.poll, float).reshape(-1, 5)
        np.savez_compressed(
            out.with_suffix(".npz"),
            tick_t=np.array(self.tick_t), tick_ref=np.array(self.tick_ref).reshape(-1, 4),
            tick_q=np.array(self.tick_q).reshape(-1, 4), tick_cmd=np.array(self.tick_cmd).reshape(-1, 4),
            tick_sent=np.array(self.tick_sent, bool), tick_lim=np.array(self.tick_lim, bool),
            poll_t0=P[:, 0], poll_t1=P[:, 1], poll_motor=P[:, 2].astype(int),
            poll_pos=P[:, 3], poll_load=P[:, 4])
        meta = dict(meta)
        meta["segments"] = [s.to_json() for s in segs]
        meta["notes"] = self.notes
        save_json(out.with_suffix(".json"), meta)


def port_in_use(port: str) -> str:
    """다른 프로세스가 이 포트를 열었으면 그 설명. fuser 가 없으면 빈 문자열."""
    try:
        r = subprocess.run(["fuser", "-v", os.path.realpath(port)], capture_output=True, text=True, timeout=3)
        return (r.stdout + r.stderr).strip() if r.returncode == 0 else ""
    except Exception:
        return ""


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=base.LINUX_PORT)
    ap.add_argument("--axes", nargs="+", default=list(AXES), choices=list(AXES))
    ap.add_argument("--freqs", type=float, nargs="+", default=[0.3, 0.6, 1.0, 2.0, 3.0, 5.0, 8.0])
    ap.add_argument("--dwell", type=float, default=5.0, help="구간마다 대략 몇 초 (주기 수 = dwell x f)")
    ap.add_argument("--min-cycles", type=int, default=3)
    ap.add_argument("--max-cycles", type=int, default=30)
    ap.add_argument("--settle", type=float, default=0.5, help="구간 앞 정지 [s]")
    ap.add_argument("--amp-scale", type=float, default=1.0, help="축 최대 진폭에 곱한다 (처음엔 0.5 로 작게 해 봐도 된다)")
    ap.add_argument("--rate-frac", type=float, default=0.6, help="궤적 속도 상한의 이 몫까지만 쓰는 진폭")
    ap.add_argument("--max-step-s", type=float, default=float(base.MAX_STEP_S_HARD),
                    help="창 궤적 속도 상한 [step/s] (upper_teleop --wrist-speed 와 같게, 기본 1000)")
    ap.add_argument("--tick-ms", type=float, default=float(base.TICK_MS), help="명령 주기 (창과 같게 20)")
    ap.add_argument("--approach-deg-s", type=float, default=30.0, help="구간 사이 / 시작 / 끝 이동 속도 (모터 도/s)")
    ap.add_argument("--out", type=Path, default=None, help="결과 경로 (확장자 없이). 기본 results/wrist_날짜_시각")
    ap.add_argument("--sim", action="store_true", help="가짜 서보 (장치 없이)")
    ap.add_argument("--sim-delay", type=float, default=0.012, help="가짜 서보 순수 지연 [s]")
    ap.add_argument("--sim-tau", type=float, default=0.015, help="가짜 서보 1차 지체 [s]")
    ap.add_argument("--keep-torque", action="store_true", help="끝나고 토크를 켠 채 둔다 (0 자세 유지)")
    ap.add_argument("--no-analyze", action="store_true")
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()

    segs = build_program(args)
    total = sum(s.duration for s in segs) + 3.0 * len(args.axes) + 4.0
    print(f"손목 스윕: 축 {' '.join(args.axes)}, 구간 {len(segs)} 개, 약 {total / 60:.1f} 분. "
          f"틱 {args.tick_ms:g} ms, 궤적 상한 {args.max_step_s:.0f} step/s (진폭은 그 {args.rate_frac:.0%} 안)")
    for s in segs:
        m = max(abs(x) for x in motor_deg([s.amp if a == s.axis else 0.0 for a in AXES]))
        peak = s.amp * 2 * math.pi * s.freq
        print(f"  {s.axis:<5} {s.freq:5.2f} Hz  가운데 {s.extra['center']:+5.1f}  진폭 {s.amp:5.2f}도 "
              f"(모터 최대 {m:5.2f}도 = {m * STEP_PER_DEG:5.1f} step)  최고 {peak:5.1f}도/s  "
              f"{s.cycles:2d} 주기 {s.duration:5.1f} s")
    if args.dry_run:
        return

    if args.sim:
        bus = FakeBus(args.sim_delay, args.sim_tau)
        port = "sim"
    else:
        user = port_in_use(args.port)
        if user:
            raise SystemExit(f"서보 포트를 다른 프로그램이 쓰고 있습니다 (upper_teleop / 슬라이더?). 끄고 다시:\n{user}")
        try:
            bus = ExclusiveBus(args.port, base.BAUD)
        except Exception as exc:
            raise SystemExit(f"{args.port} 를 열지 못했습니다: {exc}")
        port = args.port

    out = args.out or OUT_DIR / time.strftime(f"wrist{'_sim' if args.sim else ''}_%Y%m%d_%H%M%S")
    out.parent.mkdir(parents=True, exist_ok=True)
    sw = Sweeper(bus, args)

    def on_sigint(_s, _f):
        sw.stop += 1
        if sw.stop >= 2:
            raise KeyboardInterrupt

    signal.signal(signal.SIGINT, on_sigint)
    signal.signal(signal.SIGTERM, on_sigint)
    zero = {a: 0.0 for a in AXES}
    aborted = ""
    torque_on = False
    try:
        sw.start()
        torque_on = True
        sw.watch = list(range(4))
        sw.approach(zero, args.approach_deg_s, hold=1.0)
        for a in args.axes:
            rest = dict(zero)
            rest[a] = AXIS_CFG[a]["center"]
            sw.watch = axis_motors(a)
            sw.approach(rest, args.approach_deg_s, hold=1.0)
            for s in [s for s in segs if s.axis == a]:
                sw.segment(s, rest)
        sw.watch = list(range(4))
        sw.approach(zero, args.approach_deg_s, hold=0.5)
    except Abort as exc:
        aborted = str(exc)
        print(f"[중단] {aborted} - 전 모터 토크 OFF")
        sw.notes.append("abort: " + aborted)
    except KeyboardInterrupt:
        aborted = "Ctrl-C"
        sw.notes.append("Ctrl-C")
        if sw.stop < 2 and torque_on:
            print("Ctrl-C - 0 자세로 천천히 간 뒤 토크 OFF (한 번 더 누르면 바로 OFF)")
            sw.stop = 0
            try:
                sw.watch = list(range(4))
                sw.approach(zero, args.approach_deg_s, hold=0.3)
            except (KeyboardInterrupt, Abort):
                pass
    finally:
        if torque_on and not (args.keep_torque and not aborted):
            sw.finish()
        try:
            bus.close()
        except Exception:
            pass

    meta = dict(kind="wrist_sweep", port=port, sim=args.sim, tick_ms=args.tick_ms, max_step_s=args.max_step_s,
                rate_frac=args.rate_frac, matrix=MATRIX, origins=base.ORIGINS, axes=args.axes,
                sim_delay=args.sim_delay if args.sim else None, sim_tau=args.sim_tau if args.sim else None,
                aborted=aborted, created=time.strftime("%Y-%m-%d %H:%M:%S"))
    sw.save(out, segs, meta)
    print(f"기록: {out.with_suffix('.npz')}  /  {out.with_suffix('.json')}")
    done = [s for s in segs if s.t_end is not None]
    if not args.no_analyze and len(done) >= 3:
        subprocess.run([sys.executable, str(HERE / "wrist_analyze.py"), str(out.with_suffix(".npz")),
                        "--plot", str(out.with_suffix(".png"))])


if __name__ == "__main__":
    main()
