#!/usr/bin/env python3
"""wrist_analyze.py  -  wrist_sweep.py 기록 -> 손목 축별 이득/위상/레이턴시 + L/T 적합 + --wrist-delay/tau 권장값

    /usr/bin/python3 wrist_analyze.py results/wrist_20261110_....npz
    /usr/bin/python3 wrist_analyze.py results/wrist_....npz --plot out.png
    /usr/bin/python3 wrist_analyze.py results/wrist_....npz --fr3-results <latency_session 의 _results.json>
    /usr/bin/python3 wrist_analyze.py --selftest      가짜 서보(지연 12 ms + 지체 15 ms)로 스윕하고 되찾는지 본다

두 경로를 따로 낸다
    경로 (chan)   상위 제어기 손목 목표(연속) -> 실제 각.  창 20 ms 틱의 계단(평균 ~10 ms) + 서보.
                  upper_teleop 에서 coordinator 출력 out_* 이 손목에 닿기까지와 같다.
    서보 (servo)  실제로 보낸 계단 명령 -> 실제 각.     서보 자체.
    모터별        보낸 모터 각 -> 그 모터 실측           (같은 축이라도 모터마다 다를 수 있다)
실측 시각 = 폴링 요청과 응답의 가운데. 응답 시간(중앙값)을 같이 보여준다 = 시각 불확실성.

권장값 (FR3 와 맞추기)
    상위 제어기는 손목 자세 목표에 지연 d + 1차 지체 tau 를 더한다 (RotLag). 손목 경로 H_w 에 그것을 곱한 것이
    FR3 팁 H_f 와 같으면, 손으로 돌린 방향과 옮긴 위치가 같은 때에 끝단에 나온다:
        H(d, tau) * H_w  ~=  H_f        (0.1 ~ 3 Hz 에서 최소제곱, FR3 실측 점이 있으면 그 점들에)
    --pivot-lead (피벗 보상에 쓸 FR3 자세 예측) 은 손목이 명령을 실제로 내기까지 = 경로 레이턴시 (~1 Hz).
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import os
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
WRIST_DIR = HERE.parent.parent
for p in (str(HERE), str(WRIST_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

import numpy as np                                    # noqa: E402

from sweeplib import (FR3_TIP_L, FR3_TIP_T, H, fit, fit_line, latency_of, match_lag, phasor,  # noqa: E402
                      point, save_json, staircase, unwrap_series)

AXES = ["Roll", "Pitch", "Yaw", "Grip"]
FR3_DEFAULT_RESULTS = os.path.expanduser(
    "~/Rosota-FR3-Control/sim_validation/latency/sweep_right_20261104_214856_results.json")
CURRENT_DELAY, CURRENT_TAU = 0.02, 0.08              # coordinator.Split 기본 (2026-11-10)


def load_fr3(path: str | None):
    """latency_session 결과 json -> (L, T, 팁 실측 점들). 없으면 기본값."""
    if path and os.path.exists(path):
        d = json.loads(Path(path).read_text())
        if len(d) == 1 and isinstance(next(iter(d.values())), dict) and "sweep" in next(iter(d.values())):
            d = next(iter(d.values()))
        fr = d.get("sweep_fit") or {}
        pts = [p for p in d.get("sweep", []) if p.get("kind") == "pose"]
        return float(fr.get("delay", FR3_TIP_L)), float(fr.get("tau", FR3_TIP_T)), pts, path
    return FR3_TIP_L, FR3_TIP_T, [], "기본값 (2026-11-04)"


def axis_from_motors(M: np.ndarray, m: list, j: int):
    """모터 복소 진폭 -> 축 j 복소 진폭. 행렬이 선형이라 진폭끼리 그대로 푼다."""
    if j == 0:
        return None if m[1] is None else m[1] / M[1][0]
    if j == 1:
        return None if m[0] is None else m[0] / M[0][1]
    if m[2] is None or m[3] is None:
        return None
    P = 0.0 if m[0] is None else m[0] / M[0][1]
    r = np.array([m[2] - M[2][1] * P, m[3] - M[3][1] * P])
    yg = np.linalg.solve(np.array([[M[2][2], M[2][3]], [M[3][2], M[3][3]]]), r)
    return complex(yg[0] if j == 2 else yg[1])


def analyze(npz: Path, args) -> dict:
    D = np.load(npz)
    meta = json.loads(npz.with_suffix(".json").read_text())
    M = np.array(meta["matrix"], float)
    origins = np.array(meta["origins"], float)
    deg_per_step = 360.0 / 4096
    tt, ref, q = D["tick_t"], D["tick_ref"], D["tick_q"]
    lim = D["tick_lim"]
    pt = 0.5 * (D["poll_t0"] + D["poll_t1"])
    rtt = D["poll_t1"] - D["poll_t0"]
    pm, pdeg = D["poll_motor"], (D["poll_pos"] - origins[D["poll_motor"]]) * deg_per_step

    points, rows = [], []
    for seg in meta["segments"]:
        if seg.get("t_end") is None:
            continue
        a, f = seg["axis"], float(seg["freq"])
        j = AXES.index(a)
        fade = min(1.0 / f, (seg["duration"] - seg["settle"]) * 0.25)
        t0, t1 = seg["t_start"] + seg["settle"] + fade, seg["t_end"] - fade
        pr = phasor(tt, ref[:, j], f, t0, t1)
        gs, ys = staircase(tt, q[:, j], t0, t1)
        ps = phasor(gs, ys, f, t0, t1)
        mot, thd, rate = [], [], []
        for i in range(4):
            sel = pm == i
            r = phasor(pt[sel], pdeg[sel], f, t0, t1, min_n=30)
            if r is not None and abs(M[i][j]) > 1e-6:
                mot.append(r[0])
                thd.append(r[3])
                n_in = int(((pt[sel] >= t0) & (pt[sel] <= t1)).sum())
                rate.append(n_in / (t1 - t0))
            else:
                mot.append(None if abs(M[i][j]) > 1e-6 or r is None else r[0])
        meas = axis_from_motors(M, mot, j)
        in_win = (tt >= t0) & (tt <= t1)
        lim_frac = float(lim[in_win].mean()) if in_win.any() else float("nan")
        win_rtt = rtt[(pt >= t0) & (pt <= t1)]
        extra = dict(axis=a, lim_frac=lim_frac, thd=max(thd) if thd else float("nan"),
                     poll_hz=min(rate) if rate else 0.0, rtt_ms=float(np.median(win_rtt) * 1e3) if len(win_rtt) else 0.0)
        pc = point(f"chan_{a}", f, None if pr is None else pr[0], meas, **extra)
        ps_ = point(f"servo_{a}", f, None if ps is None else ps[0], meas, **extra)
        for p in (pc, ps_):
            if p is not None:
                points.append(p)
        for i in range(4):
            if abs(M[i][j]) > 1e-6 and mot[i] is not None and ps is not None:
                p = point(f"motor{i + 1}_{a}", f, M[i][j] * ps[0], mot[i], **extra)
                if p is not None:
                    points.append(p)
        rows.append((a, f, seg["amp"], pc, ps_, extra))

    # 위상 이어 붙이기 (종류별로)
    kinds = sorted({p["kind"] for p in points})
    allp = []
    for k in kinds:
        allp += unwrap_series([p for p in points if p["kind"] == k])
    points = allp
    fits = {k: fit(points, k) for k in kinds}
    # 방향 3 축을 하나로 (Grip 은 따로)
    rot = [dict(p, kind="chan_rot") for p in points if p["kind"] in ("chan_Roll", "chan_Pitch", "chan_Yaw")]
    rot_servo = [dict(p, kind="servo_rot") for p in points if p["kind"] in ("servo_Roll", "servo_Pitch", "servo_Yaw")]
    fits["chan_rot"] = fit(rot, "chan_rot")
    fits["servo_rot"] = fit(rot_servo, "servo_rot")
    return dict(file=str(npz), meta=meta, points=points, fits=fits, rows=rows)


def report(res: dict, args) -> str:
    meta, fits, pts = res["meta"], res["fits"], res["points"]
    out = [f"== 손목 스윕 {res['file']}",
           f"   {'가짜 서보 (지연 %.0f ms + 지체 %.0f ms)' % (meta['sim_delay'] * 1e3, meta['sim_tau'] * 1e3) if meta['sim'] else '실기 ' + meta['port']}"
           f", 틱 {meta['tick_ms']:g} ms, 궤적 상한 {meta['max_step_s']:.0f} step/s"
           + (f"   [중단됨: {meta['aborted']}]" if meta.get("aborted") else "")]
    for a in AXES:
        ch = [p for p in pts if p["kind"] == f"chan_{a}"]
        if not ch:
            continue
        sv = {p["freq"]: p for p in pts if p["kind"] == f"servo_{a}"}
        out.append(f"\n-- {a}")
        out.append("     f Hz   진폭    경로: 이득  레이턴시     서보: 이득  레이턴시   속도상한  잔차   폴링/s  응답")
        for p in ch:
            s = sv.get(p["freq"])
            warn = ""
            if p["lim_frac"] > 0.01:
                warn += "  <- 속도 상한에 걸림, 이 점은 쓰지 말 것"
            if p["thd"] > 0.3:
                warn += "  <- 잔차 큼"
            out.append(f"   {p['freq']:6.2f}  {p['amp_cmd']:5.2f}도   {p['gain']:6.3f} {p['latency'] * 1e3:7.1f} ms"
                       f"   {s['gain'] if s else float('nan'):6.3f} {s['latency'] * 1e3 if s else float('nan'):7.1f} ms"
                       f"   {100 * p['lim_frac']:5.1f}%  {p['thd']:5.2f}  {p['poll_hz']:6.0f}  {p['rtt_ms']:4.1f} ms{warn}")
        out.append(fit_line(fits.get(f"chan_{a}"), "경로 (목표 -> 실제)"))
        out.append(fit_line(fits.get(f"servo_{a}"), "서보 (보낸 명령 -> 실제)"))
        for i in range(4):
            fr = fits.get(f"motor{i + 1}_{a}")
            if fr is not None:
                out.append(fit_line(fr, f"  모터{i + 1} (ID{i + 1})"))

    out.append("\n== 방향 3 축 (Roll/Pitch/Yaw) 합쳐서")
    out.append(fit_line(fits.get("chan_rot"), "경로"))
    out.append(fit_line(fits.get("servo_rot"), "서보"))
    if meta["sim"]:
        out.append(f"  (가짜 서보 정답: 서보 L {meta['sim_delay'] * 1e3:.1f} + 통신/틱, T {meta['sim_tau'] * 1e3:.1f} ms)")

    fr = fits.get("chan_rot")
    if fr is not None:
        Lf, Tf, fpts, src = load_fr3(args.fr3_results)
        Lw, Tw = fr["delay"], fr["tau"]
        m_model = match_lag(Lw, Tw, Lf, Tf)
        m_pts = match_lag(Lw, Tw, Lf, Tf, ref_points=[p for p in fpts if p["freq"] <= 3.01]) if fpts else None
        lead = float(latency_of(1.0, Lw, Tw))
        out.append("\n== FR3 와 맞추기")
        out.append(f"  FR3 팁 ({src}): L {Lf * 1e3:.1f} + T {Tf * 1e3:.1f} ms"
                   f"  -> 레이턴시 0.25 Hz {latency_of(0.25, Lf, Tf) * 1e3:.0f} / 1 Hz {latency_of(1.0, Lf, Tf) * 1e3:.0f} ms")
        out.append(f"  손목 경로: L {Lw * 1e3:.1f} + T {Tw * 1e3:.1f} ms"
                   f"  -> 0.25 Hz {latency_of(0.25, Lw, Tw) * 1e3:.0f} / 1 Hz {lead * 1e3:.0f} ms")
        for name, m in (("FR3 모델에 맞춤", m_model), ("FR3 실측 점에 맞춤", m_pts)):
            if m is None:
                continue
            out.append(f"  {name:<16} --wrist-delay {m['delay']:.3f} --wrist-tau {m['tau']:.3f}"
                       f"   (남는 위상차 {m['rms_phase_deg']:.1f}도, 이득차 {m['rms_gain']:.3f})")
        cur = latency_of(1.0, CURRENT_DELAY, CURRENT_TAU) + lead
        out.append(f"  지금 기본 {CURRENT_DELAY * 1e3:.0f}+{CURRENT_TAU * 1e3:.0f} ms 이면 끝단 방향이 1 Hz 에서 "
                   f"{cur * 1e3:.0f} ms (FR3 위치 {latency_of(1.0, Lf, Tf) * 1e3:.0f} ms 보다 "
                   f"{(latency_of(1.0, Lf, Tf) - cur) * 1e3:+.0f} ms 일찍)")
        out.append(f"  --pivot-lead {lead:.3f}   (손목이 명령을 실제로 내기까지, 1 Hz. 지금 기본 0.040)"
                   f"\n  이건 측정 기준 시각(FR3 tip_pose 도착)이 늦는 몫은 안 넣은 값이다 (FR3 l_obs 중앙값 ~0.15 ms 라 무시해도 됨)")
        res["recommend"] = dict(model=m_model, points=m_pts, pivot_lead=lead, fr3=(Lf, Tf), wrist=(Lw, Tw))
    return "\n".join(out)


def plot(res: dict, path: Path, args) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    pts = res["points"]
    fig, ax = plt.subplots(2, 1, figsize=(8, 7), sharex=True)
    cols = {"Roll": "#1f77b4", "Pitch": "#d62728", "Yaw": "#2ca02c", "Grip": "#9467bd"}
    fgrid = np.geomspace(0.1, 10, 200)
    for a, c in cols.items():
        ch = [p for p in pts if p["kind"] == f"chan_{a}"]
        if not ch:
            continue
        f = [p["freq"] for p in ch]
        ax[0].semilogx(f, [p["gain"] for p in ch], "o", color=c, label=f"{a} 경로")
        ax[1].semilogx(f, [p["latency"] * 1e3 for p in ch], "o", color=c)
        sv = [p for p in pts if p["kind"] == f"servo_{a}"]
        ax[1].semilogx([p["freq"] for p in sv], [p["latency"] * 1e3 for p in sv], "x", color=c, alpha=0.6)
        fr = res["fits"].get(f"chan_{a}")
        if fr:
            ax[0].semilogx(fgrid, np.abs(H(fgrid, fr["delay"], fr["tau"])), "-", color=c, alpha=0.5)
            ax[1].semilogx(fgrid, latency_of(fgrid, fr["delay"], fr["tau"]) * 1e3, "-", color=c, alpha=0.5)
    rec = res.get("recommend")
    if rec:
        Lf, Tf = rec["fr3"]
        Lw, Tw = rec["wrist"]
        m = rec["points"] or rec["model"]
        ax[1].semilogx(fgrid, latency_of(fgrid, Lf, Tf) * 1e3, "k--", label="FR3 팁")
        tot = H(fgrid, m["delay"], m["tau"]) * H(fgrid, Lw, Tw)
        ax[1].semilogx(fgrid, -np.unwrap(np.angle(tot)) / (2 * np.pi * fgrid) * 1e3, "k:",
                       label=f"손목 + 권장 {m['delay'] * 1e3:.0f}+{m['tau'] * 1e3:.0f} ms")
        ax[0].semilogx(fgrid, np.abs(H(fgrid, Lf, Tf)), "k--")
    ax[0].set_ylabel("이득")
    ax[1].set_ylabel("레이턴시 [ms]  (o 경로, x 서보)")
    ax[1].set_xlabel("주파수 [Hz]")
    ax[0].legend(fontsize=8)
    ax[1].legend(fontsize=8)
    for a_ in ax:
        a_.grid(True, which="both", alpha=0.3)
    try:
        plt.rcParams["font.family"] = ["NanumGothic", "Noto Sans CJK KR", "DejaVu Sans"]
    except Exception:
        pass
    fig.suptitle(Path(res["file"]).name)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    print(f"그림: {path}")


def selftest() -> int:
    """가짜 서보(지연 12 ms, 지체 15 ms)로 짧게 스윕 -> 서보 L/T 를 되찾는지, 경로가 서보보다 틱 계단만큼 늦는지."""
    tmpdir = tempfile.TemporaryDirectory(prefix="wrist_selftest_")
    out = Path(tmpdir.name) / "wrist_sim"
    cmd = [sys.executable, str(HERE / "wrist_sweep.py"), "--sim", "--axes", "Pitch", "Yaw",
           "--freqs", "0.5", "1", "2", "4", "8", "--dwell", "2", "--min-cycles", "3",
           "--settle", "0.3", "--no-analyze", "--out", str(out)]
    print("$ " + " ".join(cmd))
    if subprocess.run(cmd).returncode != 0:
        print("FAIL: 스윕이 실패했습니다")
        return 1
    ns = argparse.Namespace(fr3_results=FR3_DEFAULT_RESULTS)
    res = analyze(out.with_suffix(".npz"), ns)
    print(report(res, ns))
    ok = True
    sv, ch = res["fits"]["servo_rot"], res["fits"]["chan_rot"]
    checks = [
        ("서보 L 이 12 ms 근처 (통신 왕복 포함 +-6 ms)", sv is not None and abs(sv["delay"] - 0.012) < 0.006),
        ("서보 T 가 15 ms 근처 (+-6 ms)", sv is not None and abs(sv["tau"] - 0.015) < 0.006),
        ("경로 - 서보 = 틱 계단 ~10 ms (5~15)", sv is not None and ch is not None
         and 0.005 < latency_of(1.0, ch["delay"], ch["tau"]) - latency_of(1.0, sv["delay"], sv["tau"]) < 0.015),
        ("속도 상한 안 걸림", all(p["lim_frac"] < 0.01 for p in res["points"] if p["kind"].startswith("chan_"))),
    ]
    for name, good in checks:
        print(f"  {'PASS' if good else 'FAIL'}  {name}")
        ok &= bool(good)
    return 0 if ok else 1


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("npz", nargs="?", type=Path, help="wrist_sweep.py 가 쓴 .npz (안 주면 results/ 의 가장 최근 것)")
    ap.add_argument("--fr3-results", default=FR3_DEFAULT_RESULTS,
                    help="latency_session.sh 의 _results.json (FR3 팁 실측 점). 기본: 2026-11-04 오른팔")
    ap.add_argument("--plot", type=Path, default=None)
    ap.add_argument("--json", type=Path, default=None)
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()
    if args.selftest:
        sys.exit(selftest())
    npz = args.npz
    if npz is None:
        c = sorted(glob.glob(str(HERE / "results" / "wrist_*.npz")), key=os.path.getmtime)
        if not c:
            raise SystemExit("results/ 에 wrist_*.npz 가 없습니다")
        npz = Path(c[-1])
    res = analyze(npz, args)
    print(report(res, args))
    if args.plot:
        plot(res, args.plot, args)
    js = args.json or npz.with_name(npz.stem + "_results.json")
    save_json(js, dict(file=res["file"], points=res["points"], fits=res["fits"], recommend=res.get("recommend")))
    print(f"결과: {js}")


if __name__ == "__main__":
    main()
