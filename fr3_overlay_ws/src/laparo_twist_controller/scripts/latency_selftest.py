#!/usr/bin/env python3
"""Prove latency_analyze.py recovers a latency it was never told.

    ros2 run laparo_twist_controller latency_selftest.py
    ros2 run laparo_twist_controller latency_selftest.py --keep /tmp/synth.npz

Builds a synthetic recording in latency_logger's exact .npz format, out of a
plant whose delays are KNOWN, runs the analyser on it, and checks every channel
came back.  Nothing here touches ROS or the robot.

Why this exists: a cross-correlation always returns something.  The first
version of the analyser returned r = 0.9996 on a signal whose peak was in fact
so flat that its position moved 14 ms between halves of the same record -- a
confident, reproducible, wrong answer.  The block-spread error bar was added
because of that, and this file is what keeps it honest.

The plant is deliberately NOT a pure delay:

    tip = first_order( delay(target, L_EXEC), TAU_EXEC )

because the real one is not either -- `position_gain` 6 1/s is a time constant,
not a delay.  So the two estimators are expected to DISAGREE, and the test
checks each against what it should say rather than against each other:

  * cross-correlation (UMI A4) recovers the GROUP DELAY, ~L_EXEC + TAU_EXEC.
    That is the right answer to "how far ahead do I send this?".
  * the first-order fit recovers L_EXEC and TAU_EXEC separately, which is the
    right answer to "will sending it ahead actually cancel the error?".

The pen motion is five tones in the 0.35-2.5 Hz band, which is what the
logger's instructions ask the operator for.  Making it smoother is not a
gentler test, it is a test the estimator cannot pass: sub-1 Hz motion does not
contain the frequencies a tens-of-milliseconds delay lives in.

The roll channel is built rotating about the tool's -z, because that is the
axis touch_teleop_node accumulates `roll_command` about.  Negate `tip_qz` in
the .npz and the analyser should still return the same number, flagged as
anti-correlated -- that is the guard against the sign error recorded in
APPENDECTOMY_TASK.md section 7.
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

rng = np.random.default_rng(7)

DUR = 120.0
SCALE = 1.0 / 3.0
L_TELEOP = 0.008      # pen -> target pure delay
L_EXEC = 0.060        # target -> tip pure delay
TAU_EXEC = 0.150      # target -> tip first-order time constant
L_ROLL = 0.090
TAU_ROLL = 0.020
L_JAW = 0.120
TAU_JAW = 0.030


def smooth_noise(n, dt, seed):
    """A hand doing what the logger's instructions ask for: strokes at roughly
    0.35-2.5 Hz, with the harmonics a real reversal has.  Not white noise -- a
    hand cannot make that -- and not a single tone, which would make the
    correlation periodic and the lag ambiguous by whole cycles."""
    r = np.random.default_rng(seed)
    t = np.arange(n) * dt
    x = np.zeros(n)
    for f in (0.35, 0.7, 1.1, 1.7, 2.5):
        x += (1.0 / f) * np.sin(2 * np.pi * f * t + r.uniform(0, 2 * np.pi))
    x += 0.05 * r.standard_normal(n)
    return x / (np.std(x) + 1e-12)


def first_order(x, dt, tau):
    a = 1.0 if tau <= 0 else min(1.0, dt / tau)
    y = np.empty_like(x)
    y[0] = x[0]
    for i in range(1, len(x)):
        y[i] = y[i - 1] + a * (x[i] - y[i - 1])
    return y


def delay(x, dt, L):
    k = int(round(L / dt))
    if k <= 0:
        return x.copy()
    lead = np.repeat(x[:1], k, 0) if x.ndim > 1 else np.full(k, x[0])
    return np.concatenate([lead, x[:-k]])


def build(tau_exec=TAU_EXEC) -> dict:
    """One synthetic recording, in latency_logger's .npz layout.

    `tau_exec` = 0 makes the arm a PURE DELAY, which is the only case where the
    cross-correlation has one unambiguous right answer.  See CASES below."""
    t0 = 1_700_000_000.0
    dt = 1e-3
    t = np.arange(0.0, DUR, dt)
    n = len(t)

    # pen: ~10 mm strokes, so the tip stays well under max_linear_velocity
    pen = np.column_stack([0.010 * smooth_noise(n, dt, s) for s in (1, 2, 3)])
    pen += np.array([0.0, 0.0, 0.10])

    # clutch released three times, as it would be while re-ratcheting
    clutch = np.ones(n, bool)
    for start in (18.0, 47.0, 88.0):
        clutch[(t > start) & (t < start + 4.0)] = False

    theta = 0.7                                     # some pen->tool rotation
    A = np.array([[np.cos(theta), -np.sin(theta), 0.0],
                  [np.sin(theta), np.cos(theta), 0.0],
                  [0.0, 0.0, 1.0]])
    pen_d = delay(pen, dt, L_TELEOP)

    target = np.zeros((n, 3))
    tip = np.zeros((n, 3))
    anchor_cmd = np.array([0.4, 0.0, 0.3])
    anchor_touch = pen_d[0].copy()

    # Run the plant CAUSALLY rather than filtering the whole array, so the
    # released stretches (where the teleop sets target := tip) are
    # self-consistent the way they are on the rig. Filtering afterwards would
    # make those stretches correlate at a lag the plant never had.
    alpha = 1.0 if tau_exec <= 0 else min(1.0, dt / tau_exec)
    kd = int(round(L_EXEC / dt))
    tip_state = anchor_cmd.copy()
    hist = [anchor_cmd.copy()] * (kd + 1)
    for i in range(n):
        if i > 0 and clutch[i] and not clutch[i - 1]:        # press: re-anchor
            anchor_cmd = tip_state.copy()
            anchor_touch = pen_d[i].copy()
        target[i] = (anchor_cmd + SCALE * (A @ (pen_d[i] - anchor_touch))
                     if clutch[i] else tip_state)
        hist.append(target[i].copy())
        tip_state = tip_state + alpha * (hist[-(kd + 1)] - tip_state)
        tip[i] = tip_state

    # roll
    roll_cmd = 0.9 * smooth_noise(n, dt, 11)
    roll_meas = first_order(delay(roll_cmd, dt, L_ROLL), dt, TAU_ROLL)
    roll_cmd = np.where(clutch, roll_cmd, 0.0)
    q_tip = np.zeros((n, 4))
    half = -roll_meas / 2.0            # positive command = about the tool's -z
    q_tip[:, 2] = np.sin(half)
    q_tip[:, 3] = np.cos(half)

    # jaws: the node's own travel ramp, then the servo
    jaw_cmd_full = first_order(285.0 + 16.0 * np.sign(np.sin(2 * np.pi * 0.4 * t)),
                               dt, 0.10)
    jaw_meas_full = first_order(delay(jaw_cmd_full, dt, L_JAW), dt, TAU_JAW)

    def sub(rate):
        return np.arange(0, n, max(1, int(round(1.0 / (rate * dt)))))

    i1k, i200, i50, i15 = sub(1000), sub(200), sub(50), sub(15)

    def jitter(k, ms):
        return rng.uniform(0.0, ms * 1e-3, len(k))

    out = {}
    out["pen_t"] = t0 + t[i1k]
    out["pen_t_poll"] = out["pen_t"] + rng.uniform(0.0, 0.001, len(i1k))
    for j, ax in enumerate("xyz"):
        out[f"pen_p{ax}"] = pen[i1k, j]
    for j, c in enumerate("xyzw"):
        out[f"pen_q{c}"] = np.full(len(i1k), [0.0, 0.0, 0.0, 1.0][j])
    out["pen_buttons"] = clutch[i1k].astype(float)
    for j in range(3):
        out[f"pen_g{j}"] = np.zeros(len(i1k))

    for name, arr in (("target", target), ("tip", tip)):
        out[f"{name}_t_hdr"] = t0 + t[i200]
        out[f"{name}_t_recv"] = out[f"{name}_t_hdr"] + 0.0012 + jitter(i200, 0.6)
        for j, ax in enumerate("xyz"):
            out[f"{name}_p{ax}"] = arr[i200, j]
        for j, c in enumerate("xyzw"):
            out[f"{name}_q{c}"] = (q_tip[i200, j] if name == "tip"
                                   else np.full(len(i200), [0.0, 0.0, 0.0, 1.0][j]))

    out["roll_t_hdr"] = t0 + t[i200]
    out["roll_t_recv"] = out["roll_t_hdr"] + 0.0012 + jitter(i200, 0.6)
    out["roll_twist"] = roll_cmd[i200]
    out["roll_clutch"] = clutch[i200].astype(float)

    out["joints_t_hdr"] = t0 + t[i1k]
    out["joints_t_recv"] = out["joints_t_hdr"] + 0.0008
    for j in range(7):
        out[f"joints_q{j}"] = np.zeros(len(i1k))
        out[f"joints_dq{j}"] = np.zeros(len(i1k))

    out["jaw_cmd_t_recv"] = t0 + t[i50]
    out["jaw_cmd_deg"] = jaw_cmd_full[i50]
    out["jaw_meas_t_servo"] = t0 + t[i15]
    out["jaw_meas_t_recv"] = out["jaw_meas_t_servo"] + 0.004
    out["jaw_meas_deg"] = jaw_meas_full[i15]
    out["jaw_meas_load"] = np.zeros(len(i15))
    out["jaw_meas_current"] = np.zeros(len(i15))

    out["meta_json"] = np.array(json.dumps(dict(
        arm="left", source="synthetic", scale=SCALE,
        note=(f"GROUND TRUTH: teleop {L_TELEOP * 1e3:.0f} ms, exec "
              f"{L_EXEC * 1e3:.0f} ms + tau {tau_exec * 1e3:.0f} ms, roll "
              f"{L_ROLL * 1e3:.0f}+{TAU_ROLL * 1e3:.0f} ms, jaw "
              f"{L_JAW * 1e3:.0f}+{TAU_JAW * 1e3:.0f} ms"))))
    return out


# --------------------------------------------------------------------------
# what the two estimators SHOULD say
# --------------------------------------------------------------------------
# THE PURE-DELAY CASE IS THE REAL TEST. A cross-correlation lag is only a
# well-defined quantity when the plant IS a delay; then the answer is that
# delay, exactly, and any error is the estimator's fault.
#
# Add a first-order lag and the phase is no longer proportional to frequency,
# so the best single time shift depends on WHICH FREQUENCIES the operator put
# in. For tau = 150 ms and the 0.35-2.5 Hz hand motion above, the group delay
# ranges from 135 ms at the bottom of the band to 23 ms at the top, and the
# power-weighted compromise lands near 90 ms -- so l_e2e comes out around
# 60 + 90 = 150, not 60 + 150 = 210. Move slower and the same plant reports a
# LARGER l_e2e.
#
# That is not a defect in the estimator, it is a property of the plant, and it
# is the single most important caveat on this whole measurement: on a
# lag-dominated arm there is no one true latency to match. Hence the bracket
# rather than a point value below, and hence the first-order fit -- which does
# have a unique answer -- being the one asserted tightly.
CASES = [
    dict(name="pure delay (tau = 0)", tau=0.0,
         exact=dict(pen_target=(L_TELEOP, 0.010),
                    target_tip=(L_EXEC, 0.015),
                    pen_tip=(L_TELEOP + L_EXEC, 0.020)),
         bracket={}),
    dict(name=f"delay + lag (tau = {TAU_EXEC * 1e3:.0f} ms)", tau=TAU_EXEC,
         exact=dict(pen_target=(L_TELEOP, 0.010),
                    roll=(L_ROLL + TAU_ROLL, 0.025),
                    jaw=(L_JAW + TAU_JAW, 0.030)),
         # excitation-dependent: must sit between the pure delay and delay+tau
         bracket=dict(target_tip=(L_EXEC, L_EXEC + TAU_EXEC),
                      pen_tip=(L_TELEOP + L_EXEC, L_TELEOP + L_EXEC + TAU_EXEC))),
]


def build_sweep(tau_exec=TAU_EXEC, freqs=(0.15, 0.3, 0.6, 1.2, 2.4),
                axes=(0, 1, 2), roll_freqs=(0.3, 1.2), jaw_freqs=(0.2, 0.5, 1.0),
                dwell=6.0, amplitude=0.04, max_speed=0.025, settle=0.6,
                jaw_center=0.5, jaw_amplitude=0.35, jaw_settle=1.5):
    """A swept-sine recording plus the programme JSON latency_excite.py writes.

    Generated the same way the node generates it -- same amplitude rule, same
    raised-cosine envelope -- so this exercises the analyser's segment fitting
    against a plant whose (L, T) is known.
    """
    t0 = 1_700_000_000.0
    dt = 1e-3

    segments = []
    clock = 0.0
    for kind, flist in (("pose", freqs), ("jaw", jaw_freqs), ("roll", roll_freqs)):
        for axis in (axes if kind == "pose" else (None,)):
            for f in flist:
                if kind == "pose":
                    amp = min(amplitude, max_speed / (2 * np.pi * f))
                elif kind == "roll":
                    amp = min(np.radians(25.0), 0.6 / (2 * np.pi * f))
                else:
                    amp = min(jaw_amplitude, 1.0 / (0.4 * 2 * np.pi * f))
                cycles = int(max(3, min(40, round(dwell * f))))
                seg_settle = jaw_settle if kind == "jaw" else settle
                duration = seg_settle + cycles / f
                segments.append(dict(kind=kind, axis=axis, freq=f, amp=amp,
                                     cycles=cycles, settle=seg_settle, duration=duration,
                                     t_start=t0 + clock, t_end=t0 + clock + duration))
                clock += duration

    n = int(clock / dt)
    t = np.arange(n) * dt
    p0 = np.array([0.4, 0.0, 0.30])
    target = np.tile(p0, (n, 1))
    roll_cmd = np.zeros(n)
    jaw_frac = np.zeros(n)
    jaw_prev = 0.0

    for seg in segments:
        lo = int((seg["t_start"] - t0) / dt)
        hi = min(n, int((seg["t_end"] - t0) / dt))
        local = t[lo:hi] - t[lo] - seg["settle"]
        period = 1.0 / seg["freq"]
        total = seg["cycles"] * period
        fade = min(period, total * 0.25)
        env = np.ones_like(local)
        env[local < fade] = 0.5 * (1 - np.cos(np.pi * local[local < fade] / fade))
        tail = local > total - fade
        env[tail] = 0.5 * (1 - np.cos(np.pi * (total - local[tail]) / fade))
        env[(local <= 0) | (local >= total)] = 0.0
        wave = seg["amp"] * env * np.sin(2 * np.pi * seg["freq"] * np.maximum(local, 0.0))
        if seg["kind"] == "pose":
            target[lo:hi, seg["axis"]] += wave
        elif seg["kind"] == "roll":
            roll_cmd[lo:hi] = wave
        else:
            # the node slides to the centre through the settle, then sines
            ramp = np.clip((local + seg["settle"]) / max(seg["settle"], 1e-3), 0.0, 1.0)
            ease = 0.5 * (1 - np.cos(np.pi * ramp))
            centre = jaw_prev + (jaw_center - jaw_prev) * ease
            jaw_frac[lo:hi] = np.clip(centre + wave, 0.0, 1.0)
            jaw_frac[hi:] = jaw_frac[hi - 1]
            jaw_prev = float(jaw_frac[hi - 1])

    tip = first_order(delay(target, dt, L_EXEC), dt, tau_exec)
    roll_meas = first_order(delay(roll_cmd, dt, L_ROLL), dt, TAU_ROLL)
    # jaw: the node's own travel ramp, then the servo's delay + lag
    open_deg, close_deg = 269.1, 301.5           # the left gripper's real travel
    jaw_cmd_deg = close_deg + jaw_frac * (open_deg - close_deg)
    jaw_cmd_deg = first_order(jaw_cmd_deg, dt, 0.4 / 3.0)
    jaw_meas_deg = first_order(delay(jaw_cmd_deg, dt, L_JAW), dt, TAU_JAW)

    q_tip = np.zeros((n, 4))
    half = -roll_meas / 2.0            # positive command = about the tool's -z
    q_tip[:, 2] = np.sin(half)
    q_tip[:, 3] = np.cos(half)

    step = 5                            # 200 Hz, the controller's publish_rate
    idx = np.arange(0, n, step)
    out = {}
    for name, arr in (("target", target), ("tip", tip)):
        out[f"{name}_t_hdr"] = t0 + t[idx]
        out[f"{name}_t_recv"] = out[f"{name}_t_hdr"] + 0.0012
        for j, ax in enumerate("xyz"):
            out[f"{name}_p{ax}"] = arr[idx, j]
        for j, c in enumerate("xyzw"):
            out[f"{name}_q{c}"] = (q_tip[idx, j] if name == "tip"
                                   else np.full(len(idx), [0.0, 0.0, 0.0, 1.0][j]))
    out["roll_t_hdr"] = t0 + t[idx]
    out["roll_t_recv"] = out["roll_t_hdr"] + 0.0012
    out["roll_twist"] = roll_cmd[idx]
    out["roll_clutch"] = np.ones(len(idx))
    out["joints_t_hdr"] = t0 + t[idx]
    out["joints_t_recv"] = out["joints_t_hdr"] + 0.0008
    for j in range(7):
        out[f"joints_q{j}"] = np.zeros(len(idx))
        out[f"joints_dq{j}"] = np.zeros(len(idx))
    j50 = np.arange(0, n, int(round(1.0 / (50.0 * dt))))
    j40 = np.arange(0, n, int(round(1.0 / (40.0 * dt))))    # --feedback-rate 40
    out["jaw_cmd_t_recv"] = t0 + t[j50]
    out["jaw_cmd_deg"] = jaw_cmd_deg[j50]
    out["jaw_meas_t_servo"] = t0 + t[j40]
    out["jaw_meas_t_recv"] = out["jaw_meas_t_servo"] + 0.004
    out["jaw_meas_deg"] = jaw_meas_deg[j40]
    out["jaw_meas_load"] = np.zeros(len(j40))
    out["jaw_meas_current"] = np.zeros(len(j40))
    out["meta_json"] = np.array(json.dumps(dict(
        arm="left", source="synthetic-sweep",
        note=f"GROUND TRUTH: exec {L_EXEC * 1e3:.0f} ms + tau {tau_exec * 1e3:.0f} ms")))

    programme = dict(arm="left", source="excite", p0=p0.tolist(),
                     amplitude=amplitude, max_speed=max_speed, rate=200.0,
                     aborted=None, segments=segments)
    return out, programme


def analyse(path: Path, verbose: bool, programme: Path | None = None) -> dict:
    tool = Path(__file__).resolve().parent / "latency_analyze.py"
    js = path.with_name(path.stem + "_results.json")
    # --min-speed 0: this plant has no brake clamp, so the speed gate would only
    # throw away good data. On the real rig it stays on.
    cmd = [sys.executable, str(tool), str(path), "--json", str(js), "--min-speed", "0"]
    if programme is not None:
        cmd += ["--program", str(programme)]
    proc = subprocess.run(cmd, capture_output=True, text=True)
    if proc.returncode != 0:
        print(proc.stdout)
        print(proc.stderr, file=sys.stderr)
        raise SystemExit("latency_analyze.py failed to run")
    if verbose:
        print(proc.stdout)
    return json.loads(js.read_text())[str(path)]


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--keep", type=Path, default=None,
                    help="also write the delay+lag synthetic .npz here, to poke at")
    ap.add_argument("--verbose", action="store_true",
                    help="print the analyser's full report as well as the verdict")
    args = ap.parse_args()

    tmpdir = Path(tempfile.mkdtemp())
    bad = []
    for case in CASES:
        out = build(tau_exec=case["tau"])
        path = tmpdir / f"selftest_{case['tau'] * 1e3:.0f}.npz"
        np.savez_compressed(path, **out)
        if args.keep and case["tau"] > 0:
            args.keep.parent.mkdir(parents=True, exist_ok=True)
            np.savez_compressed(args.keep, **out)
            print(f"synthetic recording -> {args.keep}")

        res = analyse(path, args.verbose)
        got = res["latency_ms"]
        fo = res.get("first_order", {})

        print()
        print(f"--- {case['name']} " + "-" * (54 - len(case['name'])))
        print(f"{'channel':<14} {'expected':>15} {'measured':>18} {'err':>9}  verdict")
        for key, (want, tol) in case["exact"].items():
            m = got.get(key, {})
            lag, spread = m.get("lag", float("nan")) * 1e-3, m.get("spread", float("nan"))
            ok = abs(lag - want) <= tol and m.get("ok", False)
            print(f"{key:<14} {want * 1e3:12.1f} ms {lag * 1e3:12.1f} +-{spread:4.1f} ms "
                  f"{(lag - want) * 1e3:+8.1f}  {'ok' if ok else 'FAIL'}")
            if not ok:
                bad.append(f"{case['name']}:{key}")
        for key, (lo, hi) in case["bracket"].items():
            m = got.get(key, {})
            lag, spread = m.get("lag", float("nan")) * 1e-3, m.get("spread", float("nan"))
            ok = lo - 0.015 <= lag <= hi + 0.015 and m.get("ok", False)
            print(f"{key:<14} {lo * 1e3:6.0f}..{hi * 1e3:<6.0f} ms "
                  f"{lag * 1e3:12.1f} +-{spread:4.1f} ms {'':>8}  "
                  f"{'ok (excitation-dependent)' if ok else 'FAIL'}")
            if not ok:
                bad.append(f"{case['name']}:{key}")

        d_got, t_got = fo.get("delay_ms", float("nan")), fo.get("tau_ms", float("nan"))
        d_ok = abs(d_got - L_EXEC * 1e3) <= 15.0 and abs(t_got - case["tau"] * 1e3) <= 25.0
        print(f"{'first-order':<14} {L_EXEC * 1e3:6.0f}+{case['tau'] * 1e3:<8.0f}ms "
              f"{d_got:11.1f}+{t_got:<6.1f}ms {'':>8}  {'ok' if d_ok else 'FAIL'}")
        if not d_ok:
            bad.append(f"{case['name']}:first_order")

    # ---- the swept sine, which is the measurement latency_excite.py makes ---
    for tau in (0.0, TAU_EXEC):
        data, programme = build_sweep(tau_exec=tau)
        npz = tmpdir / f"sweep_{tau * 1e3:.0f}.npz"
        js = tmpdir / f"sweep_{tau * 1e3:.0f}_programme.json"
        np.savez_compressed(npz, **data)
        js.write_text(json.dumps(programme, indent=2))
        res = analyse(npz, args.verbose, programme=js)

        name = f"swept sine, tau = {tau * 1e3:.0f} ms"
        print()
        print(f"--- {name} " + "-" * max(0, 54 - len(name)))
        fit = res.get("sweep_fit")
        if not fit:
            print("  no fit returned")
            bad.append(f"{name}:fit")
            continue
        pose = [p for p in res["sweep"] if p["kind"] == "pose"]
        print(f"  {len(pose)} pose segments, "
              f"{min(p['freq'] for p in pose):.2f}-{max(p['freq'] for p in pose):.2f} Hz")
        print(f"  {'latency at':<14} " + "  ".join(
            f"{p['freq']:.2f}Hz={p['latency'] * 1e3:5.1f}ms"
            for p in pose[:len(pose) // 3]))
        d_ok = abs(fit["delay"] - L_EXEC) <= 0.015
        t_ok = abs(fit["tau"] - tau) <= 0.025
        print(f"  {'fit':<14} {L_EXEC * 1e3:5.0f}+{tau * 1e3:<5.0f}ms expected   "
              f"{fit['delay'] * 1e3:5.1f}+{fit['tau'] * 1e3:<5.1f}ms measured   "
              f"(resid {fit['rms_phase_deg']:.1f} deg, {fit['rms_gain']:.3f} gain)   "
              f"{'ok' if d_ok and t_ok else 'FAIL'}")
        if not (d_ok and t_ok):
            bad.append(f"{name}:fit")
        roll = res.get("sweep")
        rolls = [p for p in roll if p["kind"] == "roll"] if roll else []
        for kind, want in (("roll", L_ROLL + TAU_ROLL), ("jaw", L_JAW + TAU_JAW)):
            subs = [p for p in (roll or []) if p["kind"] == kind]
            if not subs:
                continue
            lowest = subs[0]["latency"]
            ok = abs(lowest - want) <= 0.030
            print(f"  {kind:<4} segments: " + "  ".join(
                f"{p['freq']:.2f}Hz gain={p['gain']:.2f} lat={p['latency'] * 1e3:.0f}ms"
                for p in subs)
                + f"   (expect ~{want * 1e3:.0f} ms at the bottom)  "
                + ("ok" if ok else "FAIL"))
            if not ok:
                bad.append(f"{name}:{kind}")

    print()
    if bad:
        print(f"FAILED: {', '.join(bad)}")
        print("Run with --verbose, or --keep a.npz then "
              "'latency_analyze.py a.npz --plot a.png' to see the correlation curves.")
        return 1
    print("all channels recovered within tolerance, in both plants, "
          "and the swept-sine fit separates delay from lag")
    return 0


if __name__ == "__main__":
    sys.exit(main())
