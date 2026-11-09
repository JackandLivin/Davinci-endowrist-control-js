"""sweeplib.py  -  손목 / 끝단 사인 스윕에 같이 쓰는 것 (ROS 없음, numpy 만)

FR3 레이턴시 도구(~/Rosota-FR3-Control/.../latency_analyze.py)와 같은 방법을 쓴다:
    - 한 구간 = 한 주파수. 처음과 끝 한 주기는 raised-cosine 으로 서서히 (명령과 그 미분이 이어지게)
    - 구간마다 정합 필터: 신호를 그 주파수의 sin / cos / 상수에 최소제곱으로 투영 -> 복소 진폭
    - 이득 = |실측/명령|, 위상 -> 레이턴시(f) = -위상 / (2 pi f)
    - 전체 곡선에 H(jw) = exp(-jwL) / (1 + jwT) 적합 = latency_analyze.fit_delay_lag 를 그대로 가져다 쓴다
투영은 샘플 시각이 고르지 않아도 된다 (서보 폴링 시각을 그대로 쓴다). 고르게 다시 뽑지 않는다.
"""
from __future__ import annotations

import json
import math
import os
import sys
from pathlib import Path

import numpy as np

# FR3 쪽 분석기의 적합 함수를 그대로 쓴다 (읽기만, 고치지 않음)
FR3_SCRIPTS = os.path.expanduser("~/Rosota-FR3-Control/ros2_ws/src/laparo_twist_controller/scripts")
if FR3_SCRIPTS not in sys.path:
    sys.path.insert(0, FR3_SCRIPTS)
import latency_analyze as la            # noqa: E402  (ROS import 없음)

fit_delay_lag = la.fit_delay_lag

# 오른팔 엔도리스트 장착 FR3 실측 (2026-11-04, sweep_right_20261104_214856_results.json)
FR3_TIP_L, FR3_TIP_T = 0.0805, 0.2100
FR3_ROLL_L, FR3_ROLL_T = 0.1020, 0.1225


class Segment:
    """한 주파수 구간. latency_excite.Segment 와 같은 모양 (settle 뒤 cycles 주기, 앞뒤 한 주기 페이드)."""

    def __init__(self, kind: str, axis, freq: float, amp: float, cycles: int, settle: float, **extra):
        self.kind, self.axis, self.freq, self.amp = kind, axis, float(freq), float(amp)
        self.cycles, self.settle = int(cycles), float(settle)
        self.duration = self.settle + self.cycles / self.freq
        self.extra = extra
        self.t_start = None
        self.t_end = None

    def value(self, t_in: float) -> float:
        t = t_in - self.settle
        if t <= 0.0:
            return 0.0
        period = 1.0 / self.freq
        total = self.cycles * period
        if t >= total:
            return 0.0
        fade = min(period, total * 0.25)
        env = 1.0
        if t < fade:
            env = 0.5 * (1.0 - math.cos(math.pi * t / fade))
        elif t > total - fade:
            env = 0.5 * (1.0 - math.cos(math.pi * (total - t) / fade))
        return self.amp * env * math.sin(2.0 * math.pi * self.freq * t)

    def window(self) -> tuple[float, float]:
        """분석 창 (settle 과 페이드 뺀 곳). t_start 기준 절대 시각."""
        fade = min(1.0 / self.freq, (self.duration - self.settle) * 0.25)
        return self.t_start + self.settle + fade, self.t_end - fade

    def to_json(self) -> dict:
        d = dict(kind=self.kind, axis=self.axis, freq=self.freq, amp=self.amp, cycles=self.cycles,
                 settle=self.settle, duration=self.duration, t_start=self.t_start, t_end=self.t_end)
        d.update(self.extra)
        return d


def cycles_for(freq: float, dwell: float, min_cycles: int, max_cycles: int) -> int:
    return int(max(min_cycles, min(max_cycles, round(dwell * freq))))


# ---- 정합 필터 ----------------------------------------------------------------
def phasor(t: np.ndarray, y: np.ndarray, freq: float, t0: float, t1: float, min_n: int = 20):
    """[t0, t1] 안 샘플을 sin/cos/1 에 투영. (복소 진폭 sin + j cos, 상수, 샘플 수, 잔차 비).
    샘플 시각은 고르지 않아도 된다. 샘플이 모자라면 None."""
    t = np.asarray(t, float)
    y = np.asarray(y, float)
    m = (t >= t0) & (t <= t1) & np.isfinite(y)
    n = int(m.sum())
    if n < min_n or (t1 - t0) * freq < 0.99:
        return None
    w = 2.0 * np.pi * freq
    ph = w * (t[m] - t0)
    B = np.column_stack([np.sin(ph), np.cos(ph), np.ones(n)])
    coef, *_ = np.linalg.lstsq(B, y[m], rcond=None)
    c = complex(coef[0], coef[1])
    resid = y[m] - B @ coef
    thd = float(np.std(resid) / max(abs(c) / math.sqrt(2.0), 1e-12))
    return c, float(coef[2]), n, thd


def staircase(t_ev: np.ndarray, v_ev: np.ndarray, t0: float, t1: float, rate: float = 2000.0):
    """보낸 명령(계단, 다음 명령까지 유지)을 고른 격자 위로. (t, y)."""
    g = np.arange(t0, t1, 1.0 / rate)
    idx = np.searchsorted(t_ev, g, side="right") - 1
    ok = idx >= 0
    return g[ok], np.asarray(v_ev, float)[idx[ok]]


def point(kind: str, freq: float, cmd: complex, meas: complex, **extra) -> dict | None:
    """명령/실측 복소 진폭 -> fit_delay_lag 가 받는 점 하나 (latency_analyze.sweep 과 같은 위상 풀기)."""
    if cmd is None or meas is None or abs(cmd) < 1e-12:
        return None
    ratio = meas / cmd
    phase = float(np.angle(ratio))
    while phase > 0.5:                   # 지연은 음의 위상. 0.5 rad 넘게 앞서면 한 바퀴 돈 것
        phase -= 2.0 * np.pi
    d = dict(kind=kind, freq=float(freq), gain=float(abs(ratio)), phase=phase,
             latency=-phase / (2.0 * np.pi * freq), amp_cmd=float(abs(cmd)), amp_meas=float(abs(meas)))
    d.update(extra)
    return d


def unwrap_series(points: list[dict]) -> list[dict]:
    """주파수 순으로 위상을 이어 붙인다 (높은 주파수에서 -pi 를 넘으면 한 바퀴 더)."""
    pts = sorted(points, key=lambda p: p["freq"])
    prev = None
    for p in pts:
        if prev is not None:
            while p["phase"] > prev + np.pi:
                p["phase"] -= 2.0 * np.pi
            while p["phase"] < prev - np.pi:
                p["phase"] += 2.0 * np.pi
            p["latency"] = -p["phase"] / (2.0 * np.pi * p["freq"])
        prev = p["phase"]
    return pts


def fit(points: list[dict], kind: str) -> dict | None:
    pts = [p for p in points if p["kind"] == kind]
    return fit_delay_lag(pts, kinds=(kind,)) if len(pts) >= 3 else None


def H(f, L: float, T: float):
    w = 2.0 * np.pi * np.asarray(f, float)
    return np.exp(-1j * w * L) / (1.0 + 1j * w * T)


def latency_of(f, L: float, T: float):
    """모델의 주파수별 레이턴시 = -위상/w = L + atan(wT)/w."""
    w = 2.0 * np.pi * np.asarray(f, float)
    return L + np.arctan(w * T) / w


def match_lag(Lw: float, Tw: float, Lf: float, Tf: float, f_lo: float = 0.1, f_hi: float = 3.0,
              ref_points: list[dict] | None = None):
    """손목 경로 (Lw, Tw) 앞에 지연 d + 1차 지체 tau 를 더해서 FR3 (Lf, Tf) 와 같게 만드는 (d, tau).
    |H(d,tau) H_w - H_f|^2 을 f_lo~f_hi (로그 간격) 에서 최소화. ref_points 를 주면 FR3 모델 대신 그 실측 점들에 맞춘다."""
    if ref_points:
        f = np.array([p["freq"] for p in ref_points])
        target = np.array([p["gain"] * np.exp(1j * p["phase"]) for p in ref_points])
    else:
        f = np.geomspace(f_lo, f_hi, 40)
        target = H(f, Lf, Tf)
    Hw = H(f, Lw, Tw)
    best = None
    for tau in np.arange(0.0, 0.4001, 0.0025):
        for d in np.arange(0.0, 0.3001, 0.0025):
            e = H(f, d, tau) * Hw - target
            c = float(np.sum(np.abs(e) ** 2))
            if best is None or c < best[2]:
                best = (float(d), float(tau), c)
    d, tau, c = best
    got = H(f, d, tau) * Hw
    return dict(delay=d, tau=tau, rms_phase_deg=float(np.degrees(np.sqrt(np.mean(np.angle(got / target) ** 2)))),
                rms_gain=float(np.sqrt(np.mean((np.abs(got) - np.abs(target)) ** 2))))


def fit_line(fr: dict | None, name: str) -> str:
    if fr is None:
        return f"  {name:<26} 점이 모자라 적합 못 함"
    s = (f"  {name:<26} L {fr['delay'] * 1e3:6.1f} ms + T {fr['tau'] * 1e3:6.1f} ms   "
         f"(위상 잔차 {fr['rms_phase_deg']:.1f}도, 이득 잔차 {fr['rms_gain']:.3f}, 점 {fr['n']})")
    if not fr.get("identifiable", True):
        s += (f"\n  {'':<26} 이득이 거의 안 떨어짐 (폭 {fr['gain_span']:.3f}) -> L/T 를 못 가른다. "
              f"군지연 {fr['group_delay'] * 1e3:.1f} ms 를 쓸 것")
    return s


def save_json(path: Path, obj) -> None:
    def conv(o):
        if isinstance(o, (np.floating,)):
            return float(o)
        if isinstance(o, (np.integer,)):
            return int(o)
        if isinstance(o, np.ndarray):
            return o.tolist()
        if isinstance(o, complex):
            return [o.real, o.imag]
        raise TypeError(type(o))
    Path(path).write_text(json.dumps(obj, indent=1, ensure_ascii=False, default=conv))
