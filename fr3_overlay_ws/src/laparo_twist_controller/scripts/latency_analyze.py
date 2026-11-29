#!/usr/bin/env python3
"""Turn a latency_logger .npz into the numbers UMI's appendix A asks for.

    Universal Manipulation Interface (Chi et al., RSS 2024)
      A2  l_obs    = t_recv - t_sender                     observation latency
      A4  l_e2e    = optimal alignment between the DESIRED and the MEASURED
                     end-effector pose sequences
      A3  l_action = l_e2e - l_obs                         what to send early by

    ros2 run laparo_twist_controller latency_analyze.py real_left.npz
    ros2 run laparo_twist_controller latency_analyze.py real_left.npz --plot out.png
    ros2 run laparo_twist_controller latency_analyze.py a.npz b.npz --json out.json

Pure numpy + argparse; matplotlib only if --plot is given.  It has no ROS
imports at all, so it also runs on a laptop with the file copied off the rig,
and on the .npz the simulator harness writes (same key names, on purpose --
that is what makes "is the simulator as laggy as the robot?" a single command).

WHAT IT MEASURES
----------------
Four separate latencies, because they are four separate numbers:

  pen -> target   the teleop node.  Shared-memory read, mapping, publish.
  target -> tip   THE ONE UMI A4 DEFINES.  Desired EE pose vs measured EE pose.
  pen -> tip      what the operator's hand actually feels.  Should be the sum.
  roll            the shaft roll channel, on its own.  UMI compensates arm
                  (100 ms) and gripper (120 ms) separately; our roll goes
                  through joint 7 alone and has no reason to match the tip.
  jaw             jaw command vs the servo's own measured angle.

`pen -> tip` is cross-correlated on SPEED, |dp/dt|, not on the axes.  The
pen->tool map A is a rotation frozen at each clutch press, and |A d| = |d| for
any rotation, so speed sidesteps having to reconstruct which map was live at
which instant.  `target -> tip` is done per axis AND on the 3-vector, because
there both signals are already in the same base frame; if the three axes
disagree, something is wrong with the arm rather than with the timing.

TWO MODELS, BOTH REPORTED, BECAUSE THEY DISAGREE ON PURPOSE
-----------------------------------------------------------
Cross-correlation answers "what pure time shift best lines these up?".  That is
UMI's question and it is the right one for scheduling commands early.  But this
controller is not a delay line -- it is a first-order servo behind a brake
clamp, and a first-order lag of time constant T best-aligns at a shift of very
roughly T while never actually being a delay.  So a second fit is run:

    tip(t) = first_order(target(t - L), T)

and both (L, T) come out.  If L is small and T large, sending commands early by
the cross-correlation lag OVER-compensates on the fast parts and under-
compensates on the slow ones.  If T is small and L large, the plant really is a
delay line and UMI's compensation is exact.  You cannot tell which you have
from the cross-correlation alone, which is why both are here.

WHAT INVALIDATES A MEASUREMENT (all of it is checked and reported)
------------------------------------------------------------------
  * clutch released -- touch_teleop_node sets p_cmd = tip_position there, so
    desired and actual are the SAME SIGNAL and correlate at exactly zero lag.
    Cut out, plus a guard band after every transition (the anchor steps).
  * velocity saturation -- `max_linear_velocity` and the v^2/2a + v*lag brake
    make the plant nonlinear above a threshold; a lag measured through a
    saturated clamp is a rate limit, not a latency.
  * the peak landing on the edge of the search window.  This bit this project
    once already: sim_validation/README.md records a 120.8 ms result that was
    really a 120 ms search bound clipping a 211-269 ms answer.  A boundary peak
    is reported as a BOUND, never as a measurement.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np


# ==========================================================================
# small numerics
# ==========================================================================
def quat_to_matrix(q: np.ndarray) -> np.ndarray:
    """(N,4) xyzw -> (N,3,3)."""
    q = np.asarray(q, float)
    n = np.linalg.norm(q, axis=1, keepdims=True)
    x, y, z, w = (q / np.where(n > 0, n, 1.0)).T
    m = np.empty((len(q), 3, 3))
    m[:, 0, 0] = 1 - 2 * (y * y + z * z)
    m[:, 0, 1] = 2 * (x * y - z * w)
    m[:, 0, 2] = 2 * (x * z + y * w)
    m[:, 1, 0] = 2 * (x * y + z * w)
    m[:, 1, 1] = 1 - 2 * (x * x + z * z)
    m[:, 1, 2] = 2 * (y * z - x * w)
    m[:, 2, 0] = 2 * (x * z - y * w)
    m[:, 2, 1] = 2 * (y * z + x * w)
    m[:, 2, 2] = 1 - 2 * (x * x + y * y)
    return m


def resample(t_src: np.ndarray, y_src: np.ndarray, t_dst: np.ndarray) -> np.ndarray:
    """Linear interpolation onto a common grid -- PD1.1's own words: 'use the
    capture timestamp of each image to linearly interpolate gripper and robot
    proprioception streams'.  Held flat outside the source's span; the validity
    mask is what keeps those regions out of the correlation."""
    y_src = np.asarray(y_src, float)
    if y_src.ndim == 1:
        return np.interp(t_dst, t_src, y_src)
    return np.column_stack([np.interp(t_dst, t_src, c) for c in y_src.T])


def smooth(y: np.ndarray, n: int) -> np.ndarray:
    """Centred moving average, edges held.  n samples, odd."""
    if n < 2:
        return y
    n = int(n) | 1
    kernel = np.ones(n) / n
    if y.ndim == 1:
        pad = np.r_[np.full(n // 2, y[0]), y, np.full(n // 2, y[-1])]
        return np.convolve(pad, kernel, mode="valid")
    return np.column_stack([smooth(c, n) for c in y.T])


def derivative(y: np.ndarray, dt: float, smooth_n: int) -> np.ndarray:
    return smooth(np.gradient(y, dt, axis=0), smooth_n)


def dilate(mask: np.ndarray, before: int, after: int) -> np.ndarray:
    """Grow a mask in time.  An 'is it moving?' gate built from the COMMAND
    alone excludes the response it is supposed to be compared against: the
    measurement is late by exactly the quantity being estimated, so the gate
    must be opened at least that far past every command transition or the
    correlator is scored on a window the answer has already left."""
    if before <= 0 and after <= 0:
        return mask
    out = mask.copy()
    n = len(mask)
    for shift in range(1, after + 1):
        out[shift:] |= mask[:n - shift]
    for shift in range(1, before + 1):
        out[:n - shift] |= mask[shift:]
    return out


def deglitch(mask: np.ndarray, n: int) -> np.ndarray:
    """Delete runs shorter than `n` samples, in both states.

    Must run BEFORE erode(), and the order is not cosmetic.  erode() drops a
    guard band around every transition because a real clutch press re-anchors
    the map; a handful of single-sample dropouts therefore costs 0.3 s each and
    can take out the whole recording -- measured, on a 52 s hold that came out
    with 1.0 s usable.  A human cannot press and release a button inside 50 ms,
    so anything that short is a dropped sample, not a clutch event.
    """
    if n <= 1 or len(mask) == 0:
        return mask
    out = mask.copy()
    edges = np.r_[0, np.flatnonzero(np.diff(out)) + 1, len(out)]
    for lo, hi in zip(edges[:-1], edges[1:]):
        if hi - lo < n:
            # flip the short run to match its left neighbour (the first run has
            # no left neighbour, so it takes its right one)
            out[lo:hi] = out[lo - 1] if lo > 0 else out[hi] if hi < len(out) else out[lo]
    return out


def erode(mask: np.ndarray, n: int) -> np.ndarray:
    """Drop `n` samples after every rising AND falling edge.  A clutch press
    re-anchors the map, which puts a step in the command that is a genuine
    discontinuity rather than a tracked motion."""
    if n <= 0:
        return mask
    out = mask.copy()
    edges = np.flatnonzero(np.diff(mask.astype(np.int8)) != 0)
    for e in edges:
        out[max(0, e - 1):min(len(out), e + n + 1)] = False
    out[:n] = False
    out[len(out) - n:] = False
    return out


# ==========================================================================
# the estimator
# ==========================================================================
class Alignment:
    """One (a -> b) latency estimate and everything needed to judge it."""

    def __init__(self, name, lag, peak, lags, corr, bounded, n,
                 spread=float("nan"), blocks=(), polarity=1, note=""):
        self.name, self.lag, self.peak = name, lag, peak
        self.lags, self.corr = lags, corr
        self.bounded, self.n, self.note = bounded, n, note
        self.spread = spread             # std of the per-block lags [s]
        self.blocks = list(blocks)
        self.polarity = polarity         # -1 = the two signals are anti-correlated
        self.first_order = None          # (L, T, rms) if fitted

    @property
    def ok(self) -> bool:
        """A peak is only a measurement if it is inside the window, strong, and
        REPRODUCIBLE.  The last one is the load-bearing test: on a smooth,
        low-bandwidth stretch the correlation runs to r = 0.999 while the peak
        is so flat that its position wanders tens of milliseconds between
        blocks of the same recording.  r alone cannot see that; the block
        spread can, and it is what a slow, gentle hand actually produces."""
        return (not self.bounded and abs(self.peak) >= 0.5 and self.n > 200
                and (np.isnan(self.spread) or self.spread <= 0.020))

    def line(self) -> str:
        if self.n <= 200:
            return f"  {self.name:<22} no usable data ({self.n} samples)"
        flag = ""
        if self.bounded:
            flag = "  <- AT THE SEARCH EDGE: a BOUND, not a measurement. Widen --lag-max"
        elif abs(self.peak) < 0.5:
            flag = "  <- weak peak, drive it harder"
        elif not np.isnan(self.spread) and self.spread > 0.020:
            flag = "  <- UNSTABLE across the record: the peak is too flat to locate"
        spread = ("      " if np.isnan(self.spread)
                  else f" +-{self.spread * 1e3:4.1f}")
        text = (f"  {self.name:<22} {self.lag * 1e3:7.1f}{spread} ms   "
                f"r={self.peak:5.2f}  n={self.n}{flag}")
        if self.polarity < 0:
            text += (f"\n  {'':<22} the two signals are ANTI-correlated; the lag above is "
                     f"for the sign-flipped\n  {'':<22} pair. A sign convention "
                     f"disagrees somewhere -- see the channel's note.")
        if self.first_order is not None:
            L, T, rms = self.first_order
            text += (f"\n  {'':<22} first-order fit: delay {L * 1e3:5.1f} ms + "
                     f"time constant {T * 1e3:5.1f} ms   (residual {rms:.4g})")
        if self.note:
            text += f"\n  {'':<22} {self.note}"
        return text


def _corr_curve(a, b, dt, valid, k_lo, k_hi):
    """Normalised cross-correlation over integer shifts k in [k_lo, k_hi].
    Positive k tests 'b lags a'."""
    lags = np.arange(k_lo, k_hi + 1) * dt
    corr = np.zeros(len(lags))
    n_used = 0
    for j, k in enumerate(range(k_lo, k_hi + 1)):
        if k >= 0:
            m = valid[:len(valid) - k] & valid[k:]
            aa, bb = a[:len(a) - k][m], b[k:][m]
        else:
            m = valid[-k:] & valid[:len(valid) + k]
            aa, bb = a[-k:][m], b[:len(b) + k][m]
        if m.sum() < 50:
            continue
        n_used = max(n_used, int(m.sum()))
        aa = aa - aa.mean(axis=0)
        bb = bb - bb.mean(axis=0)
        denom = np.sqrt((aa * aa).sum() * (bb * bb).sum())
        if denom > 0:
            corr[j] = float((aa * bb).sum() / denom)
    return lags, corr, n_used


def _peak(lags, corr, dt):
    """argmax refined by a parabola through the peak and its neighbours."""
    i = int(np.argmax(corr))
    bounded = i in (0, len(corr) - 1)
    lag = lags[i]
    if 0 < i < len(corr) - 1:
        y0, y1, y2 = corr[i - 1], corr[i], corr[i + 1]
        denom = y0 - 2 * y1 + y2
        if abs(denom) > 1e-12:
            lag = lags[i] - 0.5 * dt * (y2 - y0) / denom
    return float(lag), float(corr[i]), bounded


def align(name, a, b, dt, valid, lag_min, lag_max, blocks=8, signed=False):
    """UMI A4's 'optimal alignment', with an uncertainty attached.

    `a` and `b` may be (N,) or (N,C); a multi-column pair is correlated as one
    vector signal (numerator and both norms summed over columns), which is what
    makes the 3-axis answer a single number rather than three that have to be
    reconciled.

    `blocks` splits the usable stretch into that many contiguous pieces and
    re-runs the estimate on each.  Their spread is the error bar, and it is the
    only honest one available here: the correlation coefficient saturates near
    1 for any smooth signal pair regardless of how well the peak is located.

    `signed` also tries the anti-correlated hypothesis and keeps whichever is
    stronger.  Roll and jaw get this because their sign conventions have gone
    wrong on this project before (APPENDECTOMY_TASK.md 7: 'the command turns
    about the tool frame +z but the angle was measured about the tip direction
    -z', which cost a debugging session).  Translation does not: there, an
    inverted correlation is not a convention, it is a broken axis, and it
    should be shouted about rather than quietly absorbed.
    """
    a = np.atleast_2d(np.asarray(a, float).T).T
    b = np.atleast_2d(np.asarray(b, float).T).T
    k_lo, k_hi = int(np.floor(lag_min / dt)), int(np.ceil(lag_max / dt))
    lags, corr, n_used = _corr_curve(a, b, dt, valid, k_lo, k_hi)

    polarity = 1
    if signed and corr.max() < -corr.min():
        polarity = -1
        b = -b
        corr = -corr
    lag, peak, bounded = _peak(lags, corr, dt)

    per_block = []
    idx = np.flatnonzero(valid)
    if blocks > 1 and len(idx) > 400 * blocks:
        edges = np.linspace(idx[0], idx[-1] + 1, blocks + 1).astype(int)
        for lo, hi in zip(edges[:-1], edges[1:]):
            m = np.zeros_like(valid)
            m[lo:hi] = valid[lo:hi]
            if m.sum() < 400:
                continue
            bl, bc, bn = _corr_curve(a, b, dt, m, k_lo, k_hi)
            bp, _, bbound = _peak(bl, bc, dt)
            if not bbound:
                per_block.append(bp)
    spread = float(np.std(per_block)) if len(per_block) >= 3 else float("nan")
    return Alignment(name, lag, peak, lags, corr, bounded, n_used,
                     spread=spread, blocks=per_block, polarity=polarity)


def _one_pole(a, alpha):
    """y[i] = y[i-1] + alpha (a[i] - y[i-1]), as a matrix power series.

    The obvious Python loop over 60 000 samples, run once per candidate time
    constant, was the single slowest thing in this file by two orders of
    magnitude (78 s of an 80 s analysis).  Unrolling the recursion gives

        y[i] = (1-alpha)^i a[0] + alpha * sum_{j=0..i-1} (1-alpha)^j a[i-j]

    which is a convolution with a geometrically decaying kernel, so truncating
    it where it falls below 1e-6 makes it a short FIR.  Padding the signal with
    `n` copies of a[0] supplies the leading (1-alpha)^i a[0] term exactly --
    alpha * sum_{j>=i} (1-alpha)^j a[0] telescopes to it -- so it must NOT also
    be added back afterwards.  Doing both is a 0.13 error on a unit signal and
    moved a 60/150 ms fit to 82/118.
    """
    if alpha >= 1.0:
        return a.copy()
    n = min(len(a), int(np.ceil(np.log(1e-6) / np.log(1.0 - alpha))) + 1)
    kernel = alpha * (1.0 - alpha) ** np.arange(n)
    out = np.empty_like(a)
    for c in range(a.shape[1]):
        padded = np.r_[np.full(n, a[0, c]), a[:, c]]
        out[:, c] = np.convolve(padded, kernel, mode="full")[n:n + len(a)]
    return out


def fit_first_order(a, b, dt, valid, lag_min, lag_max, max_tau, refine=True):
    """Best (pure delay L, first-order time constant T) for b = LPF(a(t-L), T).

    Run on POSITION, not velocity: a first-order lag is a statement about how
    the output approaches the input, and differentiating both sides throws away
    the steady-state part that distinguishes it from a delay.

    Two passes.  The coarse one decimates to ~100 Hz and steps L and T by 10 ms,
    which is enough to find the right basin; the fine one re-searches a +-25 ms
    box around it at full rate.  A single fine sweep costs 80 s for an answer
    that is identical to three significant figures.
    """
    a = np.asarray(a, float)
    b = np.asarray(b, float)
    if a.ndim == 1:
        a, b = a[:, None], b[:, None]

    def sweep(step, taus, k_lo, k_hi):
        aa, bb, vv = a[::step], b[::step], valid[::step]
        sdt = dt * step
        best = None
        for T in taus:
            y = _one_pole(aa, 1.0 if T <= 0 else min(1.0, sdt / T))
            for k in range(k_lo, k_hi + 1):
                if k >= 0:
                    m = vv[:len(vv) - k] & vv[k:]
                    pred, meas = y[:len(y) - k][m], bb[k:][m]
                else:
                    m = vv[-k:] & vv[:len(vv) + k]
                    pred, meas = y[-k:][m], bb[:len(bb) + k][m]
                if m.sum() < 50:
                    continue
                resid = (meas - meas.mean(axis=0)) - (pred - pred.mean(axis=0))
                rms = float(np.sqrt((resid * resid).mean()))
                if best is None or rms < best[2]:
                    best = (k * sdt, float(T), rms)
        return best

    coarse_step = max(1, int(round(0.010 / dt)))
    coarse = sweep(coarse_step,
                   np.arange(0.0, max_tau + 1e-9, 0.010),
                   int(np.floor(lag_min / (dt * coarse_step))),
                   int(np.ceil(lag_max / (dt * coarse_step))))
    if coarse is None or not refine:
        return coarse
    L0, T0, _ = coarse
    fine = sweep(1,
                 np.clip(np.arange(T0 - 0.025, T0 + 0.025 + 1e-9, 0.0025), 0.0, max_tau),
                 int(round(max(lag_min, L0 - 0.025) / dt)),
                 int(round(min(lag_max, L0 + 0.025) / dt)))
    return fine or coarse


def fit_delay_lag(points, kinds=("pose",)):
    """Least squares (L, T) for  H(jw) = exp(-jwL) / (1 + jwT)  over a set of
    swept-sine measurements.

    Fitted on PHASE and GAIN together, weighted so neither dominates:

        phase(w) = -( w L + arctan(w T) )        gain(w) = 1 / sqrt(1 + (w T)^2)

    Phase alone cannot separate them well at the bottom of the sweep, where
    w L and arctan(w T) are both nearly linear in w and trade off against each
    other one-for-one.  The gain does not contain L at all, so it pins T, and
    the phase then pins L.  That is the whole reason for sweeping a band wide
    enough for the gain to actually fall.
    """
    pts = [p for p in points if p["kind"] in kinds]
    if len(pts) < 3:
        return None
    w = np.array([2.0 * np.pi * p["freq"] for p in pts])
    phase = np.array([p["phase"] for p in pts])
    gain = np.array([p["gain"] for p in pts])

    # If the gain never falls, T is unidentifiable: exp(-jwL)/(1+jwT) with
    # T small is indistinguishable from a slightly larger L over the band, and
    # the fit splits the total between them arbitrarily. That is exactly what a
    # FAST channel looks like when swept at slow frequencies -- the jaw came
    # back "delay 12.8 + T 12.5 ms" from three points whose gains were 0.989,
    # 0.993 and 0.999. Report the group delay instead, and say so.
    gain_span = float(gain.max() - gain.min())
    identifiable = gain_span >= 0.15
    # group delay from a straight line through phase(w), forced through 0
    group_delay = float(-np.sum(w * phase) / max(np.sum(w * w), 1e-12))

    best = None
    for T in np.arange(0.0, 0.6001, 0.0025):
        predicted_gain = 1.0 / np.sqrt(1.0 + (w * T) ** 2)
        # with T fixed the phase model is linear in L, so L is closed form
        residual_phase = phase + np.arctan(w * T)
        L = float(-np.sum(w * residual_phase) / max(np.sum(w * w), 1e-12))
        if L < -0.02:
            continue
        err_phase = phase + (w * L + np.arctan(w * T))
        err_gain = gain - predicted_gain
        # 1 rad of phase and 1 of gain are both O(1) over this sweep
        cost = float(np.sum(err_phase ** 2) + np.sum(err_gain ** 2))
        if best is None or cost < best["cost"]:
            best = dict(delay=L, tau=float(T), cost=cost,
                        rms_phase_deg=float(np.degrees(np.sqrt(np.mean(err_phase ** 2)))),
                        rms_gain=float(np.sqrt(np.mean(err_gain ** 2))),
                        n=len(pts))
    if best is not None:
        best["identifiable"] = identifiable
        best["gain_span"] = gain_span
        best["group_delay"] = group_delay
    return best


# ==========================================================================
# the record
# ==========================================================================
class Record:
    def __init__(self, path: Path, args):
        self.path = path
        self.d = np.load(path, allow_pickle=True)
        self.meta = json.loads(str(self.d["meta_json"])) if "meta_json" in self.d else {}
        self.args = args
        self.results: dict = {}
        self.notes: list[str] = []

    def has(self, prefix: str) -> bool:
        return f"{prefix}_t_recv" in self.d and len(self.d[f"{prefix}_t_recv"]) > 10 \
            or f"{prefix}_t" in self.d and len(self.d[f"{prefix}_t"]) > 10

    def col(self, prefix: str, *names) -> np.ndarray:
        return np.column_stack([self.d[f"{prefix}_{n}"] for n in names])

    # -- the grid ---------------------------------------------------------
    def build_grid(self):
        a = self.args
        spans = []
        for prefix, tname in (("pen", "t"), ("target", "t_hdr"),
                              ("tip", "t_hdr"), ("roll", "t_hdr")):
            # a missing stream simply does not constrain the overlap window
            key = f"{prefix}_{tname}"
            if key in self.d and len(self.d[key]) > 10:
                spans.append((self.d[key][0], self.d[key][-1]))
        if not spans:
            raise SystemExit(f"{self.path}: no usable streams in this file")
        t_lo = max(s[0] for s in spans)
        t_hi = min(s[1] for s in spans)
        if t_hi - t_lo < 5.0:
            raise SystemExit(
                f"{self.path}: the streams only overlap for {t_hi - t_lo:.1f} s. "
                f"Was everything running at the same time?")
        self.dt = 1.0 / a.grid_hz
        self.t = np.arange(t_lo, t_hi, self.dt)
        self.smooth_n = max(1, int(round(a.smooth * a.grid_hz)))

        stamp = "t_recv" if a.clock == "recv" else "t_hdr"
        self.p_tip = resample(self.d[f"tip_{stamp}"], self.col("tip", "px", "py", "pz"), self.t)
        self.q_tip = resample(self.d[f"tip_{stamp}"],
                              self.col("tip", "qx", "qy", "qz", "qw"), self.t)
        self.p_tgt = resample(self.d[f"target_{stamp}"],
                              self.col("target", "px", "py", "pz"), self.t)
        self.has_pen = "pen_t" in self.d and len(self.d["pen_t"]) > 10
        self.p_pen = (resample(self.d["pen_t"], self.col("pen", "px", "py", "pz"), self.t)
                      if self.has_pen else np.zeros((len(self.t), 3)))

        # clutch: a binary flag, so a zero-order hold, not an interpolation
        t_roll = self.d[f"roll_{stamp}"]
        idx = np.clip(np.searchsorted(t_roll, self.t, side="right") - 1, 0, len(t_roll) - 1)
        self.clutch = self.d["roll_clutch"][idx] > 0.5
        self.roll_cmd = self.d["roll_twist"][idx]

        # jaw, on the same grid, for the swept-sine fit. Its own cross-
        # correlation still runs on the native (slower) jaw grid in jaw().
        self.has_jaw = ("jaw_cmd_deg" in self.d and len(self.d["jaw_cmd_deg"]) > 10
                        and "jaw_meas_deg" in self.d and len(self.d["jaw_meas_deg"]) > 10)
        if self.has_jaw:
            self.jaw_cmd = resample(self.d["jaw_cmd_t_recv"], self.d["jaw_cmd_deg"], self.t)
            self.jaw_meas = resample(self.d["jaw_meas_t_servo"], self.d["jaw_meas_deg"],
                                     self.t)
        else:
            self.jaw_cmd = self.jaw_meas = np.zeros(len(self.t))

        self.v_tip = derivative(self.p_tip, self.dt, self.smooth_n)
        self.v_tgt = derivative(self.p_tgt, self.dt, self.smooth_n)
        self.v_pen = derivative(self.p_pen, self.dt, self.smooth_n)

        # Measured shaft roll. The controller parallel-transports its roll
        # reference along the shaft, so there is no absolute datum to compare
        # `roll_command` against -- but the RATE is well defined (the component
        # of the tip's angular velocity along the shaft), and integrating it
        # gives an angle that differs from the command by a constant. Every
        # consumer here either differentiates again or fits with a DC term, so
        # that constant never matters.
        R = quat_to_matrix(self.q_tip)
        shaft = -R[:, :, 2]
        omega = np.zeros((len(R), 3))
        dR = (R[2:] - R[:-2]) / (2 * self.dt)
        W = np.einsum("nij,nkj->nik", dR, R[1:-1])          # dR R^T, skew
        omega[1:-1] = np.column_stack([W[:, 2, 1], W[:, 0, 2], W[:, 1, 0]])
        self.roll_rate_meas = smooth(np.einsum("ni,ni->n", omega, shaft), self.smooth_n)
        self.roll_meas_abs = np.cumsum(self.roll_rate_meas) * self.dt

        self.clutch = deglitch(self.clutch, int(round(a.deglitch * a.grid_hz)))
        guard = int(round(a.guard * a.grid_hz))
        self.valid = erode(self.clutch, guard)
        if a.min_speed > 0.0:
            # Still stretches inside a hold carry no timing information and
            # dilute the correlation. Kept generous: this is not a filter on
            # what the answer may be, only on where it is looked for.
            moving = np.linalg.norm(self.v_tgt, axis=1) > a.min_speed
            self.valid &= dilate(moving, self.smooth_n, int(round(a.lag_max / self.dt)))
        self.held_s = float(self.clutch.sum() * self.dt)
        self.valid_s = float(self.valid.sum() * self.dt)

    # -- diagnostics ------------------------------------------------------
    def observation_latency(self):
        """A2: l_obs = t_recv - t_sender, per stream."""
        out = {}
        for prefix in ("target", "tip", "roll", "joints", "posture"):
            k_hdr, k_recv = f"{prefix}_t_hdr", f"{prefix}_t_recv"
            if k_hdr not in self.d or len(self.d[k_hdr]) < 10:
                continue
            hdr, recv = self.d[k_hdr], self.d[k_recv]
            if not np.any(hdr > 0):
                continue
            d = (recv - hdr) * 1e3
            out[prefix] = dict(median=float(np.median(d)), p95=float(np.percentile(d, 95)),
                               n=int(len(d)))
        if "jaw_meas_t_servo" in self.d and len(self.d["jaw_meas_t_servo"]) > 10:
            d = (self.d["jaw_meas_t_recv"] - self.d["jaw_meas_t_servo"]) * 1e3
            out["jaw_meas"] = dict(median=float(np.median(d)),
                                   p95=float(np.percentile(d, 95)), n=int(len(d)))
        # the pen's own transport: how stale the block was when it was polled
        if "pen_t" in self.d and len(self.d["pen_t"]) > 10:
            d = (self.d["pen_t_poll"] - self.d["pen_t"]) * 1e3
            out["pen"] = dict(median=float(np.median(d)),
                              p95=float(np.percentile(d, 95)), n=int(len(d)))
        self.results["l_obs_ms"] = out
        return out

    def saturation(self):
        """How much of the valid stretch was pushing the clamps.  A lag measured
        through a saturated rate limiter is a rate limit wearing a latency's
        clothes."""
        a = self.args
        speed_cmd = np.linalg.norm(self.v_tgt, axis=1)[self.valid]
        speed_tip = np.linalg.norm(self.v_tip, axis=1)[self.valid]
        if len(speed_cmd) == 0:
            return {}
        out = dict(
            cmd_speed_p50=float(np.percentile(speed_cmd, 50)),
            cmd_speed_p95=float(np.percentile(speed_cmd, 95)),
            tip_speed_p95=float(np.percentile(speed_tip, 95)),
            frac_cmd_over_vmax=float(np.mean(speed_cmd > a.max_linear_velocity)),
            frac_tip_over_vmax=float(np.mean(speed_tip > a.max_linear_velocity)),
        )
        self.results["saturation"] = out
        return out

    # -- the frequency sweep ----------------------------------------------
    def sweep(self, programme: dict):
        """Gain and phase per segment, then (delay, time constant) from the
        phase curve.  This is the measurement UMI A3 describes -- sinusoidal
        commands, aligned against the response -- done one frequency at a time
        so the answer is a curve rather than a single compromise.

        Each segment is fitted by projecting both signals onto sin/cos at the
        KNOWN drive frequency.  That is a matched filter: everything the arm
        did at any other frequency, including the brake clamp's harmonics and
        the neighbouring axes' residual motion, is rejected rather than averaged
        in.  A cross-correlation over the same data cannot do that, which is
        why the sweep is worth the five minutes it costs.
        """
        out = []
        for seg in programme.get("segments", []):
            if seg.get("t_start") is None or seg.get("t_end") is None:
                continue
            f = float(seg["freq"])
            # skip the settle, and one fade at each end: the raised-cosine
            # envelope is not a sinusoid and would bias both gain and phase
            fade = min(1.0 / f, (seg["duration"] - seg["settle"]) * 0.25)
            t0 = seg["t_start"] + seg["settle"] + fade
            t1 = seg["t_end"] - fade
            if t1 - t0 < 1.0 / f:
                continue
            m = (self.t >= t0) & (self.t <= t1)
            if m.sum() < 50:
                continue

            w = 2.0 * np.pi * f
            phase_ref = w * (self.t[m] - t0)
            basis = np.column_stack([np.sin(phase_ref), np.cos(phase_ref),
                                     np.ones(m.sum())])

            def project(sig):
                coef, *_ = np.linalg.lstsq(basis, sig[m], rcond=None)
                return complex(coef[0], coef[1]), coef[2]

            if seg["kind"] == "pose":
                axis = int(seg["axis"])
                cmd, _ = project(self.p_tgt[:, axis])
                meas, _ = project(self.p_tip[:, axis])
                label = f"{'xyz'[axis]} {f:6.3f} Hz"
            elif seg["kind"] == "roll":
                cmd, _ = project(self.roll_cmd)
                meas, _ = project(self.roll_meas_abs)
                label = f"roll {f:6.3f} Hz"
            else:
                if not self.has_jaw:
                    continue
                cmd, _ = project(self.jaw_cmd)
                meas, _ = project(self.jaw_meas)
                label = f"jaw  {f:6.3f} Hz"
            if abs(cmd) < 1e-9:
                continue
            ratio = meas / cmd
            phase = float(np.angle(ratio))
            # A lag is a NEGATIVE phase. A fit that lands slightly positive at
            # low frequency is noise about zero, but one that wraps past -pi
            # would come back as positive and read as a lead, so unwrap towards
            # the negative side using the previous point as the anchor.
            if out and phase > out[-1]["phase"] + np.pi:
                phase -= 2.0 * np.pi
            while phase > 0.5:
                phase -= 2.0 * np.pi
            # residual: how much of the response is NOT at the drive frequency
            sig = ({"pose": (self.p_tip[:, int(seg["axis"])]
                             if seg["kind"] == "pose" else None),
                    "roll": self.roll_meas_abs,
                    "jaw": self.jaw_meas}[seg["kind"]])[m]
            fitted = (np.real(meas) * np.sin(phase_ref) + np.imag(meas) * np.cos(phase_ref))
            thd = float(np.std(sig - sig.mean() - fitted) / max(abs(meas), 1e-12))

            out.append(dict(kind=seg["kind"], axis=seg.get("axis"), freq=f,
                            amp_cmd=float(abs(cmd)), amp_meas=float(abs(meas)),
                            gain=float(abs(ratio)), phase=phase,
                            latency=-phase / w, thd=thd, label=label,
                            n=int(m.sum())))
        self.results["sweep"] = out
        self.results["sweep_fit"] = fit_delay_lag(out) if len(out) >= 3 else None
        return out

    def posture_health(self):
        """Did the joint-limit governor stay out of the way?

        `~/posture` carries the governor scale at index 4 (1.0 = unrestricted)
        and the smallest joint margin at index 3.  If the governor bit during
        the sweep it was scaling the commanded twist, so the arm did not track
        the sine it was given -- and a gain and phase measured through a varying
        gain are not a gain and phase.  This is the single most likely way for a
        run to look fine and mean nothing, and it is much more likely on the
        RIGHT arm, whose usable pivot is about 25 deg against the left's 35
        (LAPARO_CONTROL_HANDOFF.md section 19), and which lands in a bad IK
        branch if it was not parked mirrored (section 16).
        """
        if "posture_d4" not in self.d or len(self.d["posture_d4"]) < 10:
            return {}
        t = self.d["posture_t_recv"]
        window = (t >= self.t[0]) & (t <= self.t[-1])
        if window.sum() < 10:
            return {}
        scale = self.d["posture_d4"][window]
        margin = self.d["posture_d3"][window]
        out = dict(governor_min=float(np.min(scale)),
                   governor_frac_active=float(np.mean(scale < 0.999)),
                   min_joint_margin=float(np.min(margin)),
                   n=int(window.sum()))
        self.results["posture"] = out
        return out

    def bandwidth(self):
        """The power-weighted mean frequency of the commanded motion.

        This is not decoration.  A cross-correlation lag is a single number
        only if the plant is a pure delay; for a first-order lag the phase is
        arctan(w T) rather than proportional to w, so the best single shift is
        whatever the SPECTRUM OF THE INPUT makes it.  Without knowing the band
        the operator excited, `l_e2e = 152 ms` is not reproducible -- the same
        arm gives a different number to a slower hand.
        """
        v = self.v_tgt[self.valid]
        if len(v) < 512:
            return {}
        v = v - v.mean(axis=0)
        n = len(v)
        freq = np.fft.rfftfreq(n, self.dt)
        power = (np.abs(np.fft.rfft(v, axis=0)) ** 2).sum(axis=1)
        band = (freq > 0.05) & (freq < 20.0)
        freq, power = freq[band], power[band]
        if power.sum() <= 0:
            return {}
        mean_f = float((freq * power).sum() / power.sum())
        order = np.argsort(freq)
        cum = np.cumsum(power[order]) / power.sum()
        out = dict(mean_hz=mean_f,
                   p50_hz=float(freq[order][np.searchsorted(cum, 0.50)]),
                   p90_hz=float(freq[order][np.searchsorted(cum, 0.90)]))
        self.results["excitation"] = out
        return out

    # -- the alignments ---------------------------------------------------
    def run(self):
        a = self.args
        res = {}

        # --- A4 proper: desired vs measured EE pose, same frame, per axis ---
        for i, axis in enumerate("xyz"):
            res[f"target_tip_{axis}"] = align(
                f"target->tip  {axis}", self.v_tgt[:, i], self.v_tip[:, i],
                self.dt, self.valid, a.lag_min, a.lag_max)
        main = align("target->tip (l_e2e)", self.v_tgt, self.v_tip,
                     self.dt, self.valid, a.lag_min, a.lag_max)
        main.first_order = fit_first_order(
            self.p_tgt, self.p_tip, self.dt, self.valid, a.lag_min, a.lag_max, a.max_tau)
        res["target_tip"] = main

        # --- the teleop node, and the whole chain -------------------------
        # On SPEED: the pen->tool map is a rotation frozen per clutch press and
        # |A d| = |d|, so speed is comparable without reconstructing the map.
        sp_pen = np.linalg.norm(self.v_pen, axis=1) * float(self.meta.get("scale", 1 / 3))
        sp_tgt = np.linalg.norm(self.v_tgt, axis=1)
        sp_tip = np.linalg.norm(self.v_tip, axis=1)
        if self.has_pen:
            res["pen_target"] = align("pen->target", sp_pen, sp_tgt,
                                      self.dt, self.valid, a.lag_min, a.lag_max)
            res["pen_tip"] = align("pen->tip  (felt)", sp_pen, sp_tip,
                                   self.dt, self.valid, a.lag_min, a.lag_max)
        else:
            for key, name in (("pen_target", "pen->target"), ("pen_tip", "pen->tip  (felt)")):
                res[key] = Alignment(name, 0.0, 0.0, np.array([]), np.array([]),
                                     False, 0, note="no stylus in this recording "
                                                    "(swept-sine run, or --no-pen)")

        # --- roll, on its own -------------------------------------------
        # The commanded roll is an INCREMENT the controller parallel-transports,
        # so its datum is not the measured tool roll's datum and the absolute
        # angles are not comparable. The RATES are: compare d(roll_cmd)/dt with
        # the component of the tip's angular velocity along the shaft.
        roll_rate_meas = self.roll_rate_meas
        roll_rate_cmd = derivative(self.roll_cmd, self.dt, self.smooth_n)
        rolling = dilate(np.abs(roll_rate_cmd) > a.min_roll_rate,
                         self.smooth_n, int(round(a.lag_max / self.dt)))
        res["roll"] = align("roll cmd->tip roll", roll_rate_cmd, roll_rate_meas,
                            self.dt, self.valid & rolling, a.lag_min, a.lag_max,
                            signed=True)
        res["roll"].note = (
            f"{float((self.valid & rolling).sum()) * self.dt:.1f} s of twisting. "
            f"Measured about the tool's POINTING axis (-z, = the shaft), which is the "
            f"axis roll_command is\n  {'':<22} accumulated about in touch_teleop_node. "
            f"Roll reaches the tip through joint 7 alone, so it has no reason to match "
            f"the tip's number -- UMI\n  {'':<22} compensates arm and gripper separately "
            f"for exactly this (A3: 100 vs 120 ms).")

        # --- jaws, on their own grid ------------------------------------
        res["jaw"] = self.jaw()

        self.alignments = res
        self.results["latency_ms"] = {
            k: dict(lag=v.lag * 1e3, spread=v.spread * 1e3, r=v.peak,
                    bounded=bool(v.bounded), polarity=int(v.polarity),
                    n=int(v.n), ok=bool(v.ok))
            for k, v in res.items() if v is not None}
        if main.first_order:
            self.results["first_order"] = dict(delay_ms=main.first_order[0] * 1e3,
                                               tau_ms=main.first_order[1] * 1e3,
                                               rms=main.first_order[2])
        # consistency: the chain should add up
        if res["pen_target"].ok and res["target_tip"].ok and res["pen_tip"].ok:
            gap = res["pen_tip"].lag - (res["pen_target"].lag + res["target_tip"].lag)
            self.results["chain_residual_ms"] = gap * 1e3
            if abs(gap) > 0.030:
                self.notes.append(
                    f"pen->tip ({res['pen_tip'].lag * 1e3:.0f} ms) is "
                    f"{gap * 1e3:+.0f} ms away from pen->target + target->tip. "
                    f"More than ~30 ms of disagreement means one of the three peaks "
                    f"is not measuring a delay -- look at the correlation curves "
                    f"(--plot) before trusting any of them.")
        return res

    def jaw(self):
        a = self.args
        if ("jaw_meas_t_servo" not in self.d or len(self.d["jaw_meas_t_servo"]) < 30
                or "jaw_cmd_t_recv" not in self.d or len(self.d["jaw_cmd_t_recv"]) < 30):
            return Alignment("jaw cmd->measured", 0.0, 0.0, np.array([]), np.array([]),
                             False, 0,
                             note="no jaw feedback in this file (is jaw_touch_node "
                                  "running, and rebuilt with ~/jaw_measured?)")
        t_lo = max(self.d["jaw_cmd_t_recv"][0], self.d["jaw_meas_t_servo"][0])
        t_hi = min(self.d["jaw_cmd_t_recv"][-1], self.d["jaw_meas_t_servo"][-1])
        if t_hi - t_lo < 3.0:
            return Alignment("jaw cmd->measured", 0.0, 0.0, np.array([]), np.array([]),
                             False, 0, note="jaw streams barely overlap")
        # The measured stream is the slow one (feedback_rate, 15 Hz by default),
        # so the grid follows it rather than the 50 Hz command: resampling the
        # slow signal up cannot create information, and gridding above Nyquist
        # only invents ripple for the correlator to lock onto.
        dt = 1.0 / a.jaw_grid_hz
        t = np.arange(t_lo, t_hi, dt)
        n_s = max(1, int(round(a.smooth * a.jaw_grid_hz)))
        cmd = smooth(np.gradient(resample(self.d["jaw_cmd_t_recv"],
                                          self.d["jaw_cmd_deg"], t), dt), n_s)
        meas = smooth(np.gradient(resample(self.d["jaw_meas_t_servo"],
                                           self.d["jaw_meas_deg"], t), dt), n_s)
        moving = dilate(np.abs(cmd) > a.min_jaw_rate, n_s, int(round(a.lag_max / dt)))
        out = align("jaw cmd->measured", cmd, meas, dt, moving, a.lag_min, a.lag_max,
                    signed=True)
        out.note = (f"{float(moving.sum()) * dt:.1f} s of jaw motion, sampled at "
                    f"{a.jaw_grid_hz:.0f} Hz -- the servo feedback poll is the limit, so "
                    f"raise jaw_touch_node's\n  {'':<22} --feedback-rate to about 40 Hz "
                    f"for a latency session. UMI measures this channel separately from "
                    f"the arm (A3).")
        return out

    # -- report -----------------------------------------------------------
    def report(self) -> str:
        a = self.args
        L = []
        L.append("=" * 78)
        L.append(f"{self.path.name}    [{self.meta.get('source', '?')}] "
                 f"arm={self.meta.get('arm', '?')}  {self.meta.get('note', '')}")
        L.append("=" * 78)
        L.append(f"record {self.t[-1] - self.t[0]:.1f} s   clutch held {self.held_s:.1f} s   "
                 f"usable after guard/idle {self.valid_s:.1f} s   "
                 f"grid {a.grid_hz:.0f} Hz   clock '{a.clock}'")
        if self.valid_s < 10.0:
            L.append("  ** under 10 s of usable motion. Every number below is noise. **")

        L.append("")
        L.append("A2  observation latency  (t_recv - t_sender)")
        for name, v in self.results.get("l_obs_ms", {}).items():
            L.append(f"  {name:<22} median {v['median']:6.2f} ms   "
                     f"p95 {v['p95']:6.2f} ms   n={v['n']}")

        L.append("")
        L.append("A4  optimal alignment  (positive = the second signal lags the first)")
        for key in ("pen_target", "target_tip", "pen_tip"):
            L.append(self.alignments[key].line())
        L.append("      per axis: " + "   ".join(
            f"{ax}={self.alignments[f'target_tip_{ax}'].lag * 1e3:6.1f} ms"
            f"(r={self.alignments[f'target_tip_{ax}'].peak:.2f})" for ax in "xyz"))
        L.append("")
        L.append(self.alignments["roll"].line())
        L.append(self.alignments["jaw"].line())

        sat = self.results.get("saturation", {})
        exc = self.results.get("excitation", {})
        if sat:
            L.append("")
            L.append("validity of the excitation")
            if exc:
                L.append(f"  motion spectrum: mean {exc['mean_hz']:.2f} Hz, "
                         f"median {exc['p50_hz']:.2f} Hz, 90 % below {exc['p90_hz']:.2f} Hz")
                if exc["mean_hz"] > 5.0:
                    L.append(f"  ** the commanded motion averages {exc['mean_hz']:.1f} Hz, "
                             f"and a hand does not move at {exc['mean_hz']:.0f} Hz. That is "
                             f"sampling noise\n     (encoder grid, 200 Hz publish jitter) "
                             f"dominating the derivative, and the alignment above is "
                             f"weighted\n     towards it -- where a first-order lag "
                             f"contributes almost NO group delay, so l_e2e reads too "
                             f"SMALL.\n     Re-run with --smooth 0.05 (or more) and watch "
                             f"the number move; if it does, the lag is\n     "
                             f"excitation-dependent and the first-order fit is the "
                             f"reproducible answer, not this one. **")
            L.append(f"  commanded tip speed  p50 {sat['cmd_speed_p50'] * 1e3:5.1f} mm/s   "
                     f"p95 {sat['cmd_speed_p95'] * 1e3:5.1f} mm/s")
            L.append(f"  above max_linear_velocity ({a.max_linear_velocity * 1e3:.0f} mm/s): "
                     f"command {sat['frac_cmd_over_vmax'] * 100:.1f} %   "
                     f"tip {sat['frac_tip_over_vmax'] * 100:.1f} %")
            if sat["frac_cmd_over_vmax"] > 0.10:
                L.append("  ** the command saturates more than 10 % of the time. Above the "
                         "clamp the\n     plant is a rate limiter, not a linear system, and "
                         "the alignment above is\n     measuring the rate limit. Move the pen "
                         "SLOWER (smaller strokes, same rate). **")
            if sat["cmd_speed_p95"] < 0.004:
                L.append("  ** barely moving (p95 under 4 mm/s). The peak will be broad and "
                         "the answer\n     poorly determined. Move FASTER. **")

        post = self.results.get("posture", {})
        if post:
            L.append("")
            L.append("was the arm free to track?  (~/posture)")
            L.append(f"  joint-limit governor: minimum scale {post['governor_min']:.3f}, "
                     f"active on {post['governor_frac_active'] * 100:.1f} % of samples")
            L.append(f"  smallest joint margin during the run: "
                     f"{post['min_joint_margin']:.3f} rad")
            if post["governor_frac_active"] > 0.01:
                L.append(
                    "  ** THE GOVERNOR BIT. It scales the commanded twist as joints\n"
                    "     approach their stops, so the arm was not tracking the command\n"
                    "     it was given, and every gain and phase below is measured\n"
                    "     through a varying gain. Re-park the arm -- on the right arm\n"
                    "     that usually means the mirrored IK branch (HANDOFF 16) -- "
                    "and/or\n     lower --max-tilt-deg, then re-run. Do not tune "
                    "anything on these\n     numbers. **")
            elif post["min_joint_margin"] < 0.35:
                L.append(
                    "  (margin inside the 0.35 rad barrier but the governor never "
                    "engaged --\n   usable, though there is less room than there should "
                    "be; see the\n   activation warning in the launch log)")

        sweep = self.results.get("sweep")
        if sweep:
            L.append("")
            L.append("A3  swept sine: gain and phase, one frequency at a time")
            L.append(f"  {'segment':<16} {'cmd':>8} {'meas':>8} {'gain':>7} "
                     f"{'phase':>9} {'latency':>10} {'resid':>7}")
            for p in sweep:
                unit = {"pose": 1e3, "roll": 180.0 / np.pi, "jaw": 1.0}[p["kind"]]
                L.append(f"  {p['label']:<16} {p['amp_cmd'] * unit:7.2f}  "
                         f"{p['amp_meas'] * unit:7.2f}  {p['gain']:6.3f}  "
                         f"{np.degrees(p['phase']):7.1f} deg {p['latency'] * 1e3:7.1f} ms "
                         f"{p['thd'] * 100:6.1f} %")
            bad = [p for p in sweep if p["thd"] > 0.25]
            if bad:
                L.append(f"  ** {len(bad)} segment(s) have more than 25 % of the response "
                         f"off the drive frequency.\n     That is the brake clamp "
                         f"distorting the sine, not a measurement. Lower --max-speed "
                         f"on the\n     next sweep; their gain and phase are not "
                         f"trustworthy. **")
            fit = self.results.get("sweep_fit")
            if fit:
                L.append("")
                L.append(f"  fit  H(jw) = exp(-jwL) / (1 + jwT)   over {fit['n']} "
                         f"pose segments")
                L.append(f"       delay L        = {fit['delay'] * 1e3:6.1f} ms")
                L.append(f"       time constant T= {fit['tau'] * 1e3:6.1f} ms")
                L.append(f"       residual        {fit['rms_phase_deg']:.1f} deg phase, "
                         f"{fit['rms_gain']:.3f} gain")
                lo = [p for p in sweep if p["kind"] == "pose"]
                if lo:
                    fmin, fmax = min(p["freq"] for p in lo), max(p["freq"] for p in lo)
                    L.append(f"       latency at {fmin:.2f} Hz "
                             f"{(fit['delay'] + fit['tau'] / (1 + (2 * np.pi * fmin * fit['tau']) ** 2)) * 1e3:5.1f} ms"
                             f"   ...   at {fmax:.2f} Hz "
                             f"{(fit['delay'] + fit['tau'] / (1 + (2 * np.pi * fmax * fit['tau']) ** 2)) * 1e3:5.1f} ms")
                    L.append(f"       -- one arm, one model, and the latency still "
                             f"changes by that much across the sweep.")
                for kind, what in (("roll", "roll channel"), ("jaw", "jaw channel")):
                    sub = fit_delay_lag(sweep, kinds=(kind,))
                    if sub and sub.get("identifiable", True):
                        L.append(f"  {what}, fitted separately: delay "
                                 f"{sub['delay'] * 1e3:.1f} ms + T "
                                 f"{sub['tau'] * 1e3:.1f} ms ({sub['n']} segments)")
                    elif sub:
                        L.append(f"  {what}: total delay "
                                 f"{sub['group_delay'] * 1e3:.1f} ms "
                                 f"({sub['n']} segments), essentially a PURE DELAY")
                        L.append(f"     The gain only moved {sub['gain_span']:.3f} across "
                                 f"this sweep, so L and T cannot be separated -- this\n"
                                 f"     channel is far faster than the band it was driven "
                                 f"at. A pure delay is the GOOD case:\n"
                                 f"     sending commands ahead cancels it exactly (A3). "
                                 f"To split it anyway, sweep this\n"
                                 f"     channel where its gain actually falls.")
                if any(p["kind"] in ("roll", "jaw") for p in sweep):
                    L.append("       UMI compensates arm and gripper separately (A3, "
                             "100 vs 120 ms); these are the same split, and they are\n"
                             "       the numbers to use if the three channels ever have "
                             "to be scheduled against each other.")

        main = self.alignments["target_tip"]
        L.append("")
        L.append("what this means for UMI_LATENCY_MATCHING.md")
        if main.ok:
            L.append(f"  l_e2e            = {main.lag * 1e3:.0f} ms   (A4; this is the "
                     f"number Step 0 was for)")
            obs = self.results.get("l_obs_ms", {}).get("tip", {}).get("median", 0.0)
            L.append(f"  l_obs (tip)      = {obs:.1f} ms")
            L.append(f"  l_action         = {main.lag * 1e3 - obs:.0f} ms   "
                     f"(A3; send commands this far ahead)")
            assumed = a.command_smoothing_time + a.brake_lag_margin
            L.append(f"  the controller ASSUMES command_smoothing_time + brake_lag_margin "
                     f"= {assumed * 1e3:.0f} ms")
            delta = main.lag - assumed
            L.append(f"  measured - assumed = {delta * 1e3:+.0f} ms"
                     + ("   -- the assumption holds" if abs(delta) < 0.030 else
                        "   -- the brake model is off by more than 30 ms; "
                        "brake_lag_margin is the knob"))
            if main.first_order:
                Lo, T, _ = main.first_order
                exc = self.results.get("excitation", {})
                if T > 0.5 * max(Lo, 1e-6):
                    L.append(f"  the fit says this is mostly a FIRST-ORDER LAG "
                             f"(tau {T * 1e3:.0f} ms) on top of {Lo * 1e3:.0f} ms of true "
                             f"delay.")
                    L.append(f"  ** l_e2e is therefore NOT a property of the arm alone -- "
                             f"it depends on how fast you moved. **")
                    if exc:
                        f0 = exc["mean_hz"]
                        gd = T / (1.0 + (2 * np.pi * f0 * T) ** 2)
                        L.append(f"     This record's motion averaged {f0:.2f} Hz "
                                 f"(90 % of its power below {exc['p90_hz']:.2f} Hz), where a "
                                 f"tau = {T * 1e3:.0f} ms lag\n     contributes "
                                 f"{gd * 1e3:.0f} ms of group delay -- which is why l_e2e "
                                 f"came out near {(Lo + gd) * 1e3:.0f} and not "
                                 f"{(Lo + T) * 1e3:.0f} ms.")
                        slow = T / (1.0 + (np.pi * f0 * T) ** 2)
                        L.append(f"     At half that speed the SAME arm would report about "
                                 f"{(Lo + slow) * 1e3:.0f} ms.")
                    L.append(f"     So: compensate the {Lo * 1e3:.0f} ms delay by sending "
                             f"ahead (UMI A3 -- that part is exact), and treat the tau as a "
                             f"BANDWIDTH\n     limit to be fixed in the controller "
                             f"(position_gain, command_smoothing_time, brake_lag_margin), "
                             f"not as a delay to schedule around.\n     Scheduling around a "
                             f"lag over-corrects the fast motions and under-corrects the "
                             f"slow ones.")
                else:
                    L.append(f"  the fit says this really is close to a pure DELAY "
                             f"({Lo * 1e3:.0f} ms, tau {T * 1e3:.0f} ms).\n     "
                             f"Sending commands ahead by l_action should cancel it almost "
                             f"exactly, and l_e2e is a\n     property of the arm rather "
                             f"than of how it was driven.")
        elif self.results.get("sweep_fit"):
            # The cross-correlation being "unstable" across a SWEPT recording is
            # not a failure, it is the finding: the lag genuinely differs from
            # segment to segment because the plant is a lag rather than a delay.
            # The sweep fit is the answer in that case, and saying "not
            # determined" here while a clean fit sits ten lines above is how a
            # reader ends up thinking the run failed.
            fit = self.results["sweep_fit"]
            assumed = a.command_smoothing_time + a.brake_lag_margin
            L.append(f"  the single-number l_e2e is not well defined for this arm -- it "
                     f"ranges over the sweep.\n  Use the fit instead:")
            L.append(f"  L (true delay)   = {fit['delay'] * 1e3:.0f} ms   "
                     f"-- send commands this far ahead (A3). This part cancels exactly.")
            L.append(f"  T (time constant)= {fit['tau'] * 1e3:.0f} ms   "
                     f"-- a BANDWIDTH limit. Scheduling cannot remove it; only "
                     f"command_smoothing_time,\n  {'':<21}brake_lag_margin and then "
                     f"position_gain can.")
            L.append(f"  the controller ASSUMES command_smoothing_time + brake_lag_margin "
                     f"= {assumed * 1e3:.0f} ms")
            delta = fit["tau"] - assumed
            L.append(f"  measured T - assumed = {delta * 1e3:+.0f} ms"
                     + ("   -- the model holds" if abs(delta) < 0.030 else
                        "   -- more than 30 ms out; brake_lag_margin is the knob"))
            obs = self.results.get("l_obs_ms", {}).get("tip", {}).get("median", 0.0)
            L.append(f"  l_obs (tip) = {obs:.2f} ms, so l_action = L - l_obs = "
                     f"{fit['delay'] * 1e3 - obs:.0f} ms")
        else:
            L.append("  l_e2e is NOT determined by this record -- see the flags above.")
        for note in self.notes:
            L.append(f"  ! {note}")
        return "\n".join(L)

    def plot(self, path: Path):
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        fig, ax = plt.subplots(3, 1, figsize=(11, 11))
        for key, label in (("pen_target", "pen -> target"),
                           ("target_tip", "target -> tip (l_e2e)"),
                           ("pen_tip", "pen -> tip"),
                           ("roll", "roll"), ("jaw", "jaw")):
            al = self.alignments.get(key)
            if al is None or len(al.lags) == 0:
                continue
            ax[0].plot(al.lags * 1e3, al.corr, label=f"{label}  ({al.lag * 1e3:.0f} ms)")
            ax[0].axvline(al.lag * 1e3, ls=":", lw=0.8, color=ax[0].lines[-1].get_color())
        ax[0].set_xlabel("lag [ms]")
        ax[0].set_ylabel("normalised cross-correlation")
        ax[0].set_title(f"{self.path.name}: optimal alignment (UMI A4)")
        ax[0].legend(fontsize=8)
        ax[0].grid(alpha=0.3)

        t = self.t - self.t[0]
        keep = self.valid
        lag = self.alignments["target_tip"].lag
        for i, axis in enumerate("xyz"):
            ax[1].plot(t, self.p_tgt[:, i] * 1e3, lw=0.8,
                       label=f"target {axis}" if i == 0 else None, color=f"C{i}", alpha=0.5)
            ax[1].plot(t, self.p_tip[:, i] * 1e3, lw=0.8, ls="--",
                       label=f"tip {axis}" if i == 0 else None, color=f"C{i}")
        ax[1].fill_between(t, *ax[1].get_ylim(), where=~keep, color="k", alpha=0.06,
                           step="mid", label="excluded (clutch/guard/idle)")
        ax[1].set_ylabel("position [mm]")
        ax[1].set_xlabel("t [s]")
        ax[1].legend(fontsize=8, ncol=3)
        ax[1].grid(alpha=0.3)

        sp_tgt = np.linalg.norm(self.v_tgt, axis=1) * 1e3
        sp_tip = np.linalg.norm(self.v_tip, axis=1) * 1e3
        ax[2].plot(t, sp_tgt, lw=0.8, label="|v| target")
        ax[2].plot(t, sp_tip, lw=0.8, label="|v| tip")
        ax[2].plot(t - lag, sp_tip, lw=0.8, ls="--",
                   label=f"|v| tip advanced by {lag * 1e3:.0f} ms")
        ax[2].axhline(self.args.max_linear_velocity * 1e3, color="r", ls=":",
                      label="max_linear_velocity")
        ax[2].set_ylabel("speed [mm/s]")
        ax[2].set_xlabel("t [s]")
        ax[2].legend(fontsize=8)
        ax[2].grid(alpha=0.3)
        ax[2].set_xlim(t[0], min(t[-1], t[0] + 30.0))

        fig.tight_layout()
        path.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(path, dpi=120)
        return path


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("files", nargs="+", type=Path, help="latency_logger .npz files")
    ap.add_argument("--grid-hz", type=float, default=500.0,
                    help="common resampling grid. Above the slowest stream (200 Hz "
                         "tip_pose) this only refines the parabolic peak fit")
    ap.add_argument("--jaw-grid-hz", type=float, default=60.0)
    ap.add_argument("--clock", choices=("hdr", "recv"), default="hdr",
                    help="'hdr' aligns on header.stamp and measures the CONTROLLER; "
                         "'recv' aligns on arrival here and measures what a policy "
                         "would see. Both are logged; this picks which to report")
    ap.add_argument("--lag-min", type=float, default=-0.050)
    ap.add_argument("--lag-max", type=float, default=0.600,
                    help="widen this if a result comes back flagged as a BOUND")
    ap.add_argument("--max-tau", type=float, default=0.500,
                    help="largest first-order time constant tried in the model fit")
    ap.add_argument("--deglitch", type=float, default=0.05,
                    help="clutch runs shorter than this are treated as dropped "
                         "samples, not clutch events, and removed before the guard "
                         "band is applied. A hand cannot press and release faster")
    ap.add_argument("--guard", type=float, default=0.30,
                    help="seconds dropped after every clutch transition; the anchor "
                         "re-capture puts a genuine step in the command there")
    ap.add_argument("--smooth", type=float, default=0.010,
                    help="seconds of moving average on every derivative")
    ap.add_argument("--min-speed", type=float, default=0.001,
                    help="m/s of commanded tip speed below which a sample carries no "
                         "timing information (0 disables)")
    ap.add_argument("--min-roll-rate", type=float, default=0.05, help="rad/s")
    ap.add_argument("--min-jaw-rate", type=float, default=2.0, help="deg/s")
    # the controller's own numbers, for the "measured vs assumed" line
    ap.add_argument("--max-linear-velocity", type=float, default=0.05)
    ap.add_argument("--command-smoothing-time", type=float, default=0.10)
    ap.add_argument("--brake-lag-margin", type=float, default=0.10)
    ap.add_argument("--plot", type=Path, default=None,
                    help="write a PNG; with several files, a numbered PNG each")
    ap.add_argument("--program", type=Path, nargs="*", default=None,
                    help="the .json latency_excite.py wrote. Turns on the per-frequency "
                         "gain/phase analysis and the (delay, time constant) fit, which "
                         "is the only way to tell a delay from a lag. With several .npz "
                         "files give one programme each, in the same order; a single "
                         "programme is applied to all of them (only correct if they "
                         "really were driven by the same sweep). '-' skips one file.")
    ap.add_argument("--json", type=Path, default=None, help="write the results as JSON")
    args = ap.parse_args()

    everything = {}
    for n, path in enumerate(args.files):
        if not path.exists():
            raise SystemExit(f"{path}: no such file")
        rec = Record(path, args)
        rec.build_grid()
        rec.observation_latency()
        rec.saturation()
        rec.bandwidth()
        rec.posture_health()
        if args.program:
            prog = (args.program[n] if len(args.program) > 1 else args.program[0])
            if str(prog) != "-":
                if not Path(prog).exists():
                    raise SystemExit(f"{prog}: no such file")
                rec.sweep(json.loads(Path(prog).read_text()))
        rec.run()
        print(rec.report())
        print()
        if args.plot:
            out = args.plot if len(args.files) == 1 else \
                args.plot.with_name(f"{args.plot.stem}_{n}{args.plot.suffix}")
            try:
                print(f"  plot -> {rec.plot(out)}")
            except Exception as exc:                       # noqa: BLE001
                # The numbers are already printed and the .npz is already
                # written; a broken matplotlib must not make a completed
                # measurement look like a failed one. On this workstation the
                # system matplotlib is built against numpy 1.x while numpy is
                # 2.x, so `import matplotlib` raises -- which said "Traceback"
                # right after a perfectly good analysis.
                print(f"  plot SKIPPED ({type(exc).__name__}: "
                      f"{str(exc).splitlines()[0]})")
                print(f"  Everything above is valid -- only the PNG is missing. "
                      f"To get it:  pip install --user -U matplotlib")
        everything[str(path)] = rec.results

    if len(args.files) > 1:
        print("=" * 78)
        print("side by side")
        print("=" * 78)
        print(f"  {'file':<34} {'xcorr':>9}   {'swept-sine fit':>22}")
        for name, res in everything.items():
            e2e = res.get("latency_ms", {}).get("target_tip", {})
            sw = res.get("sweep_fit")
            fo = res.get("first_order", {})
            fit = (f"L {sw['delay'] * 1e3:5.1f} + T {sw['tau'] * 1e3:5.1f} ms" if sw
                   else f"(1st-order {fo.get('delay_ms', float('nan')):.0f}+"
                        f"{fo.get('tau_ms', float('nan')):.0f})")
            print(f"  {Path(name).name:<34} {e2e.get('lag', float('nan')):6.1f} ms   {fit:>22}")
        fits = [r.get("sweep_fit") for r in everything.values()]
        if len(fits) == 2 and all(fits):
            dL = (fits[1]["delay"] - fits[0]["delay"]) * 1e3
            dT = (fits[1]["tau"] - fits[0]["tau"]) * 1e3
            print(f"\n  difference (second minus first):  delay {dL:+.1f} ms   "
                  f"time constant {dT:+.1f} ms")
            print("  The TIME CONSTANT is the controller and should match: it is set by\n"
                  "  command_smoothing_time + brake_lag_margin, which both sides share.\n"
                  "  The DELAY is where a simulation is allowed to differ -- it has no\n"
                  "  network, no firmware and no bus, so the real arm's L should be the\n"
                  "  larger of the two, and that gap is what UMI's send-ahead cancels.")

    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps(everything, indent=2))
        print(f"\njson -> {args.json}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
