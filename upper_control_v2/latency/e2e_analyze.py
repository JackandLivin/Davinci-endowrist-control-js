#!/usr/bin/env python3
"""e2e_analyze.py  -  상위 제어기 기록으로 끝단(집게 끝) 레이턴시: 펜 -> 집게 끝 위치 / 자세

    /usr/bin/python3 e2e_analyze.py ../logs/coord_....csv --program results/pen_....json    pen_sweep 가진
    /usr/bin/python3 e2e_analyze.py ../logs/coord_....csv                                   손으로 움직인 기록 (상호상관)

실측 집게 = FR3 실측 팁(tip_*) x 손목 실측 각. 손목 각은 _servo.csv (폴링 시각 그대로) 를 쓴다. 없으면 meas_*
(창 틱에 넘긴 값, 수십 ms 묵음 - 경고). 기하는 coordinator.Geometry 기본값 (--mount-roll 등으로 바꿈).

가진 구간마다 (pen_sweep):
    pos  집게 끝 목표 cp_* -> 실측 집게 끝            (끝단 위치)   + FR3 만: cmd_* -> tip_*
    rot  집게 목표 자세 W_des -> 실측 집게 자세       (끝단 방향)   + 상위 제어기 지연: W_des -> W_cmd
                                                                 + 손목 경로: out_* -> 서보 실측
    섞임 위치 구간의 방향 흔들림 (피벗 보상 잔차), 회전 구간의 끝 위치 흔들림 (레버 보상 잔차)
그리고 끝단 위치와 방향이 같은 때 나오게 하는 --wrist-delay / --wrist-tau.
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
import math
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
UC = HERE.parent
for p in (str(HERE), str(UC)):
    if p not in sys.path:
        sys.path.insert(0, p)

import numpy as np                                    # noqa: E402

import coordinator as co                              # noqa: E402  (Geometry, 손목 FK)
from fr3_endowrist import Rot                         # noqa: E402
from new_axis_slider import MATRIX, ORIGINS           # noqa: E402
from sweeplib import (fit, fit_line, la, latency_of, phasor, point, save_json, unwrap_series, H)  # noqa: E402

AX4 = ("Roll", "Pitch", "Yaw", "Grip")
# pen_sweep 축 -> 6 자유도 이름 (위치는 FR3 베이스 기준, 회전은 펜 몸통 축)
DOF = (("px", "앞뒤 (베이스 x)"), ("py", "좌우 (베이스 y)"), ("pz", "상하 (베이스 z)"),
       ("rx", "방향 1 (펜 x)"), ("ry", "방향 2 (펜 y)"), ("rz", "롤 (펜 축)"))


def load_csv(path: Path) -> dict:
    with open(path) as fh:
        r = csv.reader(fh)
        head = next(r)
        rows = list(r)
    out = {}
    for j, k in enumerate(head):
        if k == "trip":
            continue
        col = np.full(len(rows), np.nan)
        for i, row in enumerate(rows):
            if j < len(row) and row[j] not in ("", None):
                try:
                    col[i] = float(row[j])
                except ValueError:
                    pass
        out[k] = col
    return out


def load_servo(path: Path):
    """_servo.csv -> {모터 0..3: (t, 도)}."""
    if not path.exists():
        return None
    per = {i: ([], []) for i in range(4)}
    with open(path) as fh:
        next(fh)
        for line in fh:
            f = line.rstrip("\n").split(",")
            if f[0] != "P":
                continue
            i = int(f[3]) - 1
            per[i][0].append(0.5 * (float(f[1]) + float(f[2])))
            per[i][1].append((float(f[4]) - ORIGINS[i]) * 360.0 / 4096)
    return {i: (np.array(t), np.array(d)) for i, (t, d) in per.items()}


def quat_m(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def reconstruct(C: dict, servo, geom: co.Geometry):
    """행마다 실측 손목 각 q, 실측 집게 자세 W_meas, 실측 집게 끝 p_meas."""
    t = C["t"]
    n = len(t)
    if servo is not None:
        mdeg = np.column_stack([np.interp(t, *servo[i]) if len(servo[i][0]) > 2 else np.full(n, np.nan)
                                for i in range(4)])
        Minv = np.linalg.inv(np.array(MATRIX))
        q = mdeg @ Minv.T
        src = "_servo.csv (폴링 시각)"
    else:
        q = np.column_stack([C[f"meas_{a.lower()}"] for a in AX4])
        src = "meas_* (창 값, 수십 ms 묵음 - 레이턴시가 그만큼 크게 나온다)"
    W = np.full((n, 3, 3), np.nan)
    P = np.full((n, 3), np.nan)
    tipq = np.column_stack([C[f"tip_q{a}"] for a in "xyzw"])
    tip = np.column_stack([C[f"tip_{a}"] for a in "xyz"])
    for i in range(n):
        if not (np.all(np.isfinite(tipq[i])) and np.all(np.isfinite(q[i]))):
            continue
        R = quat_m(tipq[i])
        Wm = geom.jaw(R, dict(zip(AX4, q[i])))
        W[i] = Wm.m
        P[i] = tip[i] + geom.offset(Wm, R, 1.0)
    return q, W, P, src


def rotvecs(W0: np.ndarray, W: np.ndarray) -> np.ndarray:
    out = np.full((len(W), 3), np.nan)
    for i in range(len(W)):
        if np.all(np.isfinite(W[i])):
            out[i] = Rot(W0.T @ W[i]).as_rotvec()
    return out


def sweep_mode(C, q, W, P, prog, args):
    t = C["t"]
    clutch = C["clutch"] > 0.5
    cp = np.column_stack([C[f"cp_{a}"] for a in "xyz"])
    cmd = np.column_stack([C[f"cmd_{a}"] for a in "xyz"])
    tip = np.column_stack([C[f"tip_{a}"] for a in "xyz"])
    Wdes = np.array([quat_m(x) if np.all(np.isfinite(x)) else np.full((3, 3), np.nan)
                     for x in np.column_stack([C[f"wdes_q{a}"] for a in "xyzw"])])
    Wcmd = np.array([quat_m(x) if np.all(np.isfinite(x)) else np.full((3, 3), np.nan)
                     for x in np.column_stack([C[f"wcmd_q{a}"] for a in "xyzw"])])
    out_ax = np.column_stack([C[f"out_{a.lower()}"] for a in AX4])
    pts, cross = [], []
    for seg in prog["segments"]:
        if seg.get("t_start") is None or seg.get("t_end") is None:
            continue
        f = float(seg["freq"])
        fade = min(1.0 / f, (seg["duration"] - seg["settle"]) * 0.25)
        t0, t1 = seg["t_start"] + seg["settle"] + fade, seg["t_end"] - fade
        m = (t >= t0) & (t <= t1) & clutch
        if m.sum() < 50:
            continue
        tm = t[m]
        ok = lambda y: y[m]  # noqa: E731
        ax = seg["axis"]
        if seg["kind"] == "pos":
            k = "xyz".index(ax[1])
            r = phasor(tm, ok(cp[:, k]), f, t0, t1)
            e = phasor(tm, ok(P[:, k]), f, t0, t1)
            pts.append(point("pos", f, r and r[0], e and e[0], axis=ax))
            pts.append(point("fr3", f, (phasor(tm, ok(cmd[:, k]), f, t0, t1) or [None])[0],
                             (phasor(tm, ok(tip[:, k]), f, t0, t1) or [None])[0], axis=ax))
            # 방향 흔들림 (피벗 보상 잔차): 실측 자세의 f 성분 크기 [도] / 끝 위치 진폭 [mm]
            i0 = np.flatnonzero(m)[0]
            dv = rotvecs(Wdes[i0], W[m])
            amp = math.sqrt(sum(abs((phasor(tm, dv[:, c], f, t0, t1) or [0j])[0]) ** 2 for c in range(3)))
            cross.append((ax, f, "방향 흔들림", math.degrees(amp), abs(r[0]) * 1e3 if r else float("nan")))
        else:
            i0 = np.flatnonzero(m)[0]
            dref = rotvecs(Wdes[i0], Wdes[m])
            dmeas = rotvecs(Wdes[i0], W[m])
            dcmd = rotvecs(Wdes[i0], Wcmd[m])
            good = np.all(np.isfinite(dref), 1)
            u = np.linalg.svd(dref[good] - dref[good].mean(0))[2][0]
            r = phasor(tm, dref @ u, f, t0, t1)
            pts.append(point("rot", f, r and r[0], (phasor(tm, dmeas @ u, f, t0, t1) or [None])[0], axis=ax))
            pts.append(point("lag", f, r and r[0], (phasor(tm, dcmd @ u, f, t0, t1) or [None])[0], axis=ax))
            # 손목 경로: 가장 크게 움직인 축의 out -> 실측
            amps = [abs((phasor(tm, ok(out_ax[:, j]), f, t0, t1) or [0j])[0]) for j in range(3)]
            j = int(np.argmax(amps))
            pts.append(point("wrist", f, (phasor(tm, ok(out_ax[:, j]), f, t0, t1) or [None])[0],
                             (phasor(tm, ok(q[:, j]), f, t0, t1) or [None])[0], axis=f"{ax}:{AX4[j]}"))
            amp = math.sqrt(sum(abs((phasor(tm, ok(P[:, c]), f, t0, t1) or [0j])[0]) ** 2 for c in range(3)))
            cross.append((ax, f, "끝 위치 흔들림", amp * 1e3, math.degrees(abs(r[0])) if r else float("nan")))
    pts = [p for p in pts if p is not None]
    allp = []
    for k in sorted({p["kind"] for p in pts}):
        for a in sorted({p["axis"] for p in pts if p["kind"] == k}):
            allp += unwrap_series([p for p in pts if p["kind"] == k and p["axis"] == a])
    return allp, cross


def report_sweep(pts, cross, args) -> list[str]:
    names = {"pos": "끝단 위치 (cp -> 집게 끝)", "fr3": "FR3 만 (cmd -> tip)", "rot": "끝단 방향 (W_des -> 집게)",
             "lag": "상위 제어기 손목 지연", "wrist": "손목 경로 (out -> 서보)"}
    out = ["\n== 끝단 6 자유도 (축마다 따로 적합, H = e^-sL / (1+sT))",
           "   축              L ms    T ms   레이턴시 0.2 / 0.7 / 1.8 Hz      FR3 기준(2026-11-04) 팁 L 80.5 / T 210.0"]
    for ax, label in DOF:
        kind = "pos" if ax[0] == "p" else "rot"
        kp = [p for p in pts if p["kind"] == kind and p["axis"] == ax]
        fr = fit(kp, kind) if len(kp) >= 3 else None
        if fr is None:
            out.append(f"   {label:<14}  (점 {len(kp)} 개 - 모자람)")
            continue
        lat = {round(p["freq"], 2): p["latency"] for p in kp}
        s = " / ".join(f"{lat[f] * 1e3:5.0f}" if f in lat else "    -" for f in (0.2, 0.7, 1.8))
        out.append(f"   {label:<14} {fr['delay'] * 1e3:6.1f}  {fr['tau'] * 1e3:6.1f}   {s} ms"
                   + ("" if fr.get("identifiable", True) else f"   (L/T 못 가름, 군지연 {fr['group_delay'] * 1e3:.0f} ms)"))
    for k in ("pos", "fr3", "rot", "lag", "wrist"):
        kp = [p for p in pts if p["kind"] == k]
        if not kp:
            continue
        out.append(f"\n-- {names[k]}")
        for p in sorted(kp, key=lambda p: (p["axis"], p["freq"])):
            out.append(f"   {p['axis']:<9} {p['freq']:4.2f} Hz  이득 {p['gain']:5.3f}  레이턴시 {p['latency'] * 1e3:6.1f} ms")
        out.append(fit_line(fit(kp, k), "적합"))
    if cross:
        out.append("\n-- 섞임 (작을수록 보상이 잘 됨)")
        for ax, f, what, v, base in cross:
            unit = "도 / 끝 위치 %.1f mm" % base if what == "방향 흔들림" else "mm / 회전 %.1f도" % base
            out.append(f"   {ax} {f:4.2f} Hz  {what} {v:5.2f} {unit}")
    # 위치와 방향을 같은 때로: H(d,tau) * (H_rot / H_lag) ~= H_pos, 주파수별 평균
    fs = sorted({p["freq"] for p in pts if p["kind"] == "pos"} & {p["freq"] for p in pts if p["kind"] == "rot"})

    def avg(kind, f):
        v = [p["gain"] * np.exp(1j * p["phase"]) for p in pts if p["kind"] == kind and p["freq"] == f]
        return np.mean(v) if v else None

    rows = []
    for f in fs:
        hp, hr, hl = avg("pos", f), avg("rot", f), avg("lag", f)
        if hp is None or hr is None or hl is None or abs(hl) < 1e-6:
            continue
        rows.append((f, hp, hr / hl, hr))
    if len(rows) >= 2:
        out.append("\n-- 위치 vs 방향 (같으면 손으로 옮긴 것과 돌린 것이 같은 때에 끝단에 나온다)")
        for f, hp, hw, hr in rows:
            lp = -np.angle(hp) / (2 * np.pi * f)
            lr = -np.angle(hr) / (2 * np.pi * f)
            out.append(f"   {f:4.2f} Hz  위치 {lp * 1e3:6.1f} ms   방향 {lr * 1e3:6.1f} ms   (방향 - 위치 {(lr - lp) * 1e3:+6.1f} ms)")
        best = None
        for tau in np.arange(0.0, 0.4001, 0.0025):
            for d in np.arange(0.0, 0.3001, 0.0025):
                c = sum(abs(H(f, d, tau) * hw - hp) ** 2 for f, hp, hw, _ in rows)
                if best is None or c < best[2]:
                    best = (d, tau, c)
        out.append(f"   -> 맞추려면 --wrist-delay {best[0]:.3f} --wrist-tau {best[1]:.3f} "
                   f"(이 기록은 {args.wrist_delay:.3f} / {args.wrist_tau:.3f} 로 돌았다고 봄)")
    return out


def hand_mode(C, q, W, P, args) -> list[str]:
    """가진 없이 손으로 움직인 기록: 상호상관 (위치 3 축 묶음, 손목 축별, FR3)."""
    t = C["t"]
    dt = 0.005
    g = np.arange(t[0], t[-1], dt)
    cl = np.interp(g, t, C["clutch"]) > 0.999
    out = ["\n-- 손으로 움직인 기록: 상호상관 (주파수 섞임, 참고값. 정확한 건 pen_sweep 가진)"]

    def one(name, a, b, gate):
        ok = np.all(np.isfinite(np.atleast_2d(a.T).T), 1) & np.all(np.isfinite(np.atleast_2d(b.T).T), 1)
        if ok.sum() < 500:
            return
        ag, bg = la.resample(t[ok], a[ok], g), la.resample(t[ok], b[ok], g)
        v = la.derivative(ag, dt, 5)
        sp = np.abs(v) if v.ndim == 1 else np.linalg.norm(v, axis=1)
        valid = cl & la.dilate(sp > gate, 10, 60)
        if valid.sum() < 400:
            return
        A = la.align(name, ag, bg, dt, valid, -0.05, 0.6)
        A.first_order = la.fit_first_order(ag, bg, dt, valid, -0.02, 0.4, 0.4)
        out.append(A.line())

    cp = np.column_stack([C[f"cp_{a}"] for a in "xyz"])
    one("끝단 위치 cp->집게끝", cp, P, 0.003)
    one("FR3 cmd->tip", np.column_stack([C[f"cmd_{a}"] for a in "xyz"]),
        np.column_stack([C[f"tip_{a}"] for a in "xyz"]), 0.003)
    for j, a in enumerate(AX4):
        one(f"손목 {a} out->실측", C[f"out_{a.lower()}"], q[:, j], 5.0)
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="?", type=Path, help="logs/coord_*.csv (안 주면 가장 최근)")
    ap.add_argument("--program", type=Path, default=None, help="pen_sweep 의 results/pen_*.json (안 주면 시각이 겹치는 것)")
    ap.add_argument("--wrist-delay", type=float, default=co.Split.wrist_delay, help="그 기록을 돌릴 때 값")
    ap.add_argument("--wrist-tau", type=float, default=co.Split.wrist_tau)
    gd = co.Geometry()
    ap.add_argument("--mount-roll", type=float, default=gd.mount_roll)
    ap.add_argument("--pitch-to-yaw", type=float, default=gd.pitch_to_yaw)
    ap.add_argument("--yaw-to-jaw", type=float, default=gd.yaw_to_jaw)
    ap.add_argument("--json", type=Path, default=None)
    args = ap.parse_args()

    path = args.csv
    if path is None:
        c = [x for x in sorted(glob.glob(str(UC / "logs" / "coord_*.csv")), key=os.path.getmtime)
             if not x.endswith("_servo.csv")]
        if not c:
            raise SystemExit("logs/ 에 coord_*.csv 가 없습니다")
        path = Path(c[-1])
    C = load_csv(path)
    servo = load_servo(path.with_name(path.stem + "_servo.csv"))
    geom = co.Geometry(mount_roll=args.mount_roll, pitch_to_yaw=args.pitch_to_yaw, yaw_to_jaw=args.yaw_to_jaw)
    q, W, P, src = reconstruct(C, servo, geom)
    lines = [f"== 끝단 {path}", f"   손목 실측: {src}"]

    prog = None
    if args.program:
        prog = json.loads(args.program.read_text())
    else:
        for pj in sorted(glob.glob(str(HERE / "results" / "pen_*.json")), key=os.path.getmtime, reverse=True):
            d = json.loads(Path(pj).read_text())
            ts = [s["t_start"] for s in d["segments"] if s.get("t_start")]
            if ts and C["t"][0] <= min(ts) <= C["t"][-1]:
                prog, args.program = d, Path(pj)
                break
    res = {"file": str(path)}
    if prog is not None:
        lines.append(f"   가진 프로그램: {args.program}")
        pts, cross = sweep_mode(C, q, W, P, prog, args)
        lines += report_sweep(pts, cross, args)
        res.update(points=pts, cross=cross)
    else:
        lines += hand_mode(C, q, W, P, args)
    print("\n".join(lines))
    js = args.json or path.with_name(path.stem + "_e2e.json")
    save_json(js, res)
    print(f"결과: {js}")


if __name__ == "__main__":
    main()
