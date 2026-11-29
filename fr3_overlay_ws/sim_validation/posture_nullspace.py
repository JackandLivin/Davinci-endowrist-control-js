"""Offline check of the nullspace posture optimiser in LaparoJointVelocityController.

Answers the questions the hardware cannot be used to answer safely:

  1. Does the posture term buy manipulability / elbow height / joint margin over
     what the arm does today?
  2. Does it disturb the tip? (It must not -- it is a nullspace motion.)
  3. Do the joint velocity / acceleration / jerk commands stay inside FR3's
     limits, now that the firmware is no longer solving the IK for us?

Three redundancy resolutions are compared over the SAME task twist stream:

  frozen  : joint 3 held fixed. This is what the arm does TODAY -- in Cartesian
            velocity mode the firmware pins the elbow at its start value
            (HANDOFF 6b), and elbow[0] IS joint 3.
  minnorm : q̇ = J⁺ξ. The naive joint-velocity controller, no posture term.
  posture : q̇ = J⁺ξ + n(n·(−k∇C)). What this change implements.

All three run behind the SAME joint-limit governor and the SAME libfranka rate
limiter, so the comparison is about redundancy resolution and nothing else.

Run:  python3 posture_nullspace.py
"""

import numpy as np

import fr3_kinematics as fr3

CONTROL_PERIOD = 1e-3

# ---- posture cost weights: these are the controller's defaults ---------------
MANIPULABILITY_GAIN = 1.0
JOINT_LIMIT_GAIN = 5.0
ELBOW_UP_GAIN = 0.0        # off: hardware showed elbow direction is irrelevant (HANDOFF 17)
LIMIT_ACTIVATION = 0.9         # rad; widened from 0.35 -- joint limits are the priority now
NULLSPACE_GAIN = 5.0
MAX_NULLSPACE_VELOCITY = 0.3   # rad/s
NULLSPACE_SMOOTHING = 0.2      # s
GRADIENT_STEP = 1e-4           # rad, central difference
POSTURE_DIVISOR = 10           # gradient recomputed every N ticks

# ---- joint-side ceilings (controller defaults) ------------------------------
MAX_JOINT_ACCELERATION = 8.0   # rad/s^2, FR3 allows 10
MAX_JOINT_JERK = 4000.0        # rad/s^3, FR3 allows 5000

# ---- governor (unchanged from the Cartesian controller) ---------------------
GOVERNOR_ACTIVATION = 0.35

UP_AXIS = np.array([0.0, 0.0, 1.0])


# =============================================================================
# posture cost
# =============================================================================
def posture_cost(q, tip):
    jac = fr3.zero_jacobian(q, tip)
    cost = -MANIPULABILITY_GAIN * np.log(max(fr3.manipulability(jac), 1e-12))
    deficit = np.maximum(0.0, (LIMIT_ACTIVATION - fr3.joint_margins(q)) / LIMIT_ACTIVATION)
    cost += JOINT_LIMIT_GAIN * float(np.sum(deficit ** 2))
    cost -= ELBOW_UP_GAIN * fr3.elbow_up(q, UP_AXIS)
    return cost


def posture_gradient(q, tip):
    grad = np.zeros(7)
    for i in range(7):
        step = np.zeros(7)
        step[i] = GRADIENT_STEP
        grad[i] = (posture_cost(q + step, tip) - posture_cost(q - step, tip)) / (2.0 * GRADIENT_STEP)
    return grad


def nullspace_vector(jac):
    """Unit vector spanning null(J). Sign is arbitrary; every use is a projection
    (n·x)n, which is sign invariant -- the fix for the SVD sign-flip hazard."""
    return np.linalg.svd(jac)[2][6]


# =============================================================================
# governor -- transcribed from jointLimitScale()
# =============================================================================
def governor_scale(jac, twist, q):
    dq = jac.T @ np.linalg.solve(jac @ jac.T + 1e-4 * np.eye(6), twist)
    scale = 1.0
    for i in range(7):
        if dq[i] > 1e-9:
            margin = fr3.Q_UPPER[i] - q[i]
        elif dq[i] < -1e-9:
            margin = q[i] - fr3.Q_LOWER[i]
        else:
            continue
        if margin < GOVERNOR_ACTIVATION:
            scale = min(scale, float(np.clip(margin / GOVERNOR_ACTIVATION, 0.0, 1.0)))
    return scale


# =============================================================================
# redundancy resolutions
# =============================================================================
def resolve(mode, jac, twist, gradient):
    dq_task = jac.T @ np.linalg.solve(jac @ jac.T + 1e-4 * np.eye(6), twist)
    if mode == "frozen":
        # Joint 3 pinned: a faithful model of Cartesian velocity mode, where the
        # firmware holds elbow[0] = q3 at whatever it was when control started.
        constrained = np.vstack([jac, np.eye(7)[2]])
        rhs = np.concatenate([twist, [0.0]])
        dq = constrained.T @ np.linalg.solve(
            constrained @ constrained.T + 1e-8 * np.eye(7), rhs)
        return dq, np.zeros(7)
    if mode == "minnorm":
        return dq_task, np.zeros(7)
    null = nullspace_vector(jac)
    dq_null = -NULLSPACE_GAIN * float(null @ gradient) * null
    norm = np.linalg.norm(dq_null)
    if norm > MAX_NULLSPACE_VELOCITY:
        dq_null *= MAX_NULLSPACE_VELOCITY / norm
    return dq_task, dq_null


# =============================================================================
# the RCM servo, transcribed from rcmServo()
# =============================================================================
class RcmServo:
    POSITION_GAIN = 6.0
    RCM_GAIN = 8.0
    MAX_LINEAR_VELOCITY = 0.05
    MAX_ANGULAR_VELOCITY = 2.0
    MAX_LINEAR_ACCELERATION = 0.25
    MAX_ANGULAR_ACCELERATION = 1.0
    MAX_TOTAL_ANGULAR_VELOCITY = 2.0
    SMOOTHING = 0.1
    BRAKE_LAG_MARGIN = 0.10
    MIN_DEPTH, MAX_DEPTH = 0.01, 0.30

    def __init__(self, p_trocar):
        self.p_trocar = p_trocar
        self.applied_linear = np.zeros(3)
        self.applied_angular = np.zeros(3)

    def __call__(self, base_t_tip, p_target, dt):
        p_tip = base_t_tip[:3, 3]
        r = p_tip - self.p_trocar
        depth = np.linalg.norm(r)
        if depth < 1e-3:
            return np.zeros(6)
        u = r / depth
        shaft = -base_t_tip[:3, 2]

        to_target = p_target - self.p_trocar
        target_depth = np.linalg.norm(to_target)
        if target_depth < 1e-6 or to_target @ u <= 0.0:
            to_target, target_depth = u, self.MIN_DEPTH
        clamped = self.p_trocar + to_target / np.linalg.norm(to_target) * np.clip(
            target_depth, self.MIN_DEPTH, self.MAX_DEPTH)

        error = clamped - p_tip
        v = self.POSITION_GAIN * error
        lag = self.SMOOTHING + self.BRAKE_LAG_MARGIN
        brake = (-self.MAX_LINEAR_ACCELERATION * lag
                 + np.sqrt((self.MAX_LINEAR_ACCELERATION * lag) ** 2
                           + 2.0 * self.MAX_LINEAR_ACCELERATION * np.linalg.norm(error)))
        if np.linalg.norm(v) > brake > 0.0:
            v *= brake / np.linalg.norm(v)

        w = np.cross(u, v) / depth + self.RCM_GAIN * np.cross(shaft, u)

        scale = 1.0
        if np.linalg.norm(v) > self.MAX_LINEAR_VELOCITY:
            scale = min(scale, self.MAX_LINEAR_VELOCITY / np.linalg.norm(v))
        if np.linalg.norm(w) > self.MAX_ANGULAR_VELOCITY:
            scale = min(scale, self.MAX_ANGULAR_VELOCITY / np.linalg.norm(w))
        return v * scale, w * scale

    def smooth(self, v, w, dt):
        alpha = min(1.0, dt / self.SMOOTHING)
        self.applied_linear = _slew(self.applied_linear,
                                    self.applied_linear + alpha * (v - self.applied_linear),
                                    self.MAX_LINEAR_ACCELERATION * dt)
        self.applied_angular = _slew(self.applied_angular,
                                     self.applied_angular + alpha * (w - self.applied_angular),
                                     self.MAX_ANGULAR_ACCELERATION * dt)
        norm = np.linalg.norm(self.applied_angular)
        if norm > self.MAX_TOTAL_ANGULAR_VELOCITY:
            self.applied_angular *= self.MAX_TOTAL_ANGULAR_VELOCITY / norm
        return np.concatenate([self.applied_linear, self.applied_angular])


def _slew(current, target, max_step):
    delta = target - current
    norm = np.linalg.norm(delta)
    if norm <= max_step or norm < 1e-12:
        return target.copy()
    return current + delta * (max_step / norm)


# =============================================================================
# joint-side safety, transcribed from libfranka's limitRate
# =============================================================================
def limit_rate(commanded, last_velocity, last_acceleration, lower, upper,
               max_acceleration=MAX_JOINT_ACCELERATION, max_jerk=MAX_JOINT_JERK,
               dt=CONTROL_PERIOD):
    """libfranka's limitRate for joint velocities.

    The last line is `max(min(a, hi), lo)`, NOT a clip, and the difference is
    not cosmetic. Once a joint is already outside its velocity envelope,
    `safe_min` EXCEEDS `safe_max` -- the bound has stopped being a permission
    and become a mandatory retreat. libfranka writes

        std::max(std::min(safe_acceleration, safe_max_acceleration),
                 safe_min_acceleration)

    which yields safe_min in that crossed case. `np.clip(a, lo, hi)` with
    lo > hi returns hi instead, i.e. it commands the joint to keep going the
    way it should not.

    This was a real bug here, found on 2026-08-16 by comparing this file
    against the second, independent transcription in
    Rosota-Simulator/isaac/laparo_joint_velocity.py. Over 2000 random states
    the two agreed on every joint EXCEPT the 274 that were in the crossed case,
    and disagreed on all of them -- so the escape behaviour this file was being
    used to validate was the one thing it was getting wrong.
    """
    jerk = ((commanded - last_velocity) / dt - last_acceleration) / dt
    acceleration = last_acceleration + np.clip(jerk, -max_jerk, max_jerk) * dt
    safe_max = np.minimum((max_jerk / max_acceleration) * (upper - last_velocity), max_acceleration)
    safe_min = np.maximum((max_jerk / max_acceleration) * (lower - last_velocity), -max_acceleration)
    return last_velocity + np.maximum(np.minimum(acceleration, safe_max), safe_min) * dt


# =============================================================================
# poses
# =============================================================================
def tip_pose(x, y, z, roll_about_shaft=0.6):
    """A tip pose with the shaft vertical: tip +z points back at the flange, so
    'shaft into the trocar, straight down' means the EE z axis is world up."""
    target = np.eye(4)
    target[:3, :3] = fr3.rpy(0.0, 0.0, roll_about_shaft)
    target[:3, 3] = (x, y, z)
    return target


# A workable laparoscopic tip pose in the LEFT arm's base frame: 0.44 m out,
# 5 cm above the table, shaft vertical. See the reach study in main() for why the
# distance matters so much -- the tool is a 0.516 m lever through the trocar, so
# the flange has to swing about four times as far as the tip does.
SCENE = (0.30, -0.32, 0.05)


def seed_start(x=SCENE[0], y=SCENE[1], z=SCENE[2]):
    """Whatever IK happens to hand back. Deliberately NOT posture-optimised --
    this is the 'arm was parked by hand' case."""
    tip = fr3.f_t_ee()
    return fr3.ik(tip_pose(x, y, z), np.array([0.0, 0.3, 0.0, -1.8, 0.0, 2.1, 0.8]), tip), tip


def optimised_start(x=SCENE[0], y=SCENE[1], z=SCENE[2], iterations=8000):
    """The same tip pose, with the posture optimiser run to convergence first."""
    q, tip = seed_start(x, y, z)
    for _ in range(iterations):
        null = nullspace_vector(fr3.zero_jacobian(q, tip))
        step = -0.002 * float(null @ posture_gradient(q, tip)) * null
        norm = np.linalg.norm(step)
        if norm < 1e-9:
            break
        if norm > 0.002:
            step *= 0.002 / norm
        q = q + step
    return q, tip


def trajectory(t):
    """30 mm circle at 0.1 Hz plus a 40 mm insertion sweep at 0.05 Hz.

    The circle is deliberately CONICAL rather than planar. A planar sweep through
    the trocar axis is the easy case; sweeping the shaft round a cone is what
    actually loads the arm, because the flange has to travel the full swing while
    the tip barely moves.
    """
    return np.array([0.030 * np.cos(2 * np.pi * 0.1 * t) - 0.030,
                     0.030 * np.sin(2 * np.pi * 0.1 * t),
                     -0.020 * np.sin(2 * np.pi * 0.05 * t)])


def hold_still(_t):
    return np.zeros(3)


# =============================================================================
# the loop
# =============================================================================
def run(mode, q, tip, duration=40.0, target_of=trajectory):
    base_t_tip = fr3.fk(q, tip)
    p_start = base_t_tip[:3, 3].copy()
    p_trocar = (base_t_tip @ np.array([0.0, 0.0, 0.10, 1.0]))[:3]
    servo = RcmServo(p_trocar)

    dq_last = np.zeros(7)
    ddq_last = np.zeros(7)
    dq_null_filtered = np.zeros(7)
    gradient = np.zeros(7)
    log = {k: [] for k in ("manip", "smin", "elbow", "margin", "tip_error", "rcm_error",
                           "dq", "ddq", "dddq", "governor", "envelope")}

    for step in range(int(duration / CONTROL_PERIOD)):
        t = step * CONTROL_PERIOD
        base_t_tip = fr3.fk(q, tip)
        jac = fr3.zero_jacobian(q, tip)
        target = p_start + target_of(t)

        v, w = servo(base_t_tip, target, CONTROL_PERIOD)
        scale = governor_scale(jac, np.concatenate([v, w]), q)
        twist = servo.smooth(v * scale, w * scale, CONTROL_PERIOD)

        if mode == "posture" and step % POSTURE_DIVISOR == 0:
            gradient = posture_gradient(q, tip)
        dq_task, dq_null = resolve(mode, jac, twist, gradient)
        beta = min(1.0, CONTROL_PERIOD / NULLSPACE_SMOOTHING)
        dq_null_filtered += beta * (dq_null - dq_null_filtered)
        # Projected again after the filter, as the controller does since
        # 2026-11-22: the filter state lags the turning null direction, and sent
        # as it was about 3% of it landed in the task (release_drift.py, HISTORY 23).
        # This file never saw it because its target is fixed or scripted, so the
        # position loop was always there to hide it.
        if mode == "posture":
            null = nullspace_vector(jac)
            dq_desired = dq_task + null * float(null @ dq_null_filtered)
        else:
            dq_desired = dq_task

        lower, upper = fr3.joint_velocity_envelope(q)
        envelope = float(np.max(np.where(dq_desired >= 0,
                                         dq_desired / np.maximum(upper, 1e-9),
                                         dq_desired / np.minimum(lower, -1e-9))))
        dq_command = limit_rate(dq_desired, dq_last, ddq_last, lower, upper)
        ddq = (dq_command - dq_last) / CONTROL_PERIOD
        log["dddq"].append(float(np.abs((ddq - ddq_last) / CONTROL_PERIOD).max()))
        ddq_last, dq_last = ddq, dq_command
        q = q + dq_command * CONTROL_PERIOD

        measured = fr3.fk(q, tip)
        p_tip = measured[:3, 3]
        shaft = -measured[:3, 2]
        to_tip = p_tip - p_trocar
        jac_now = fr3.zero_jacobian(q, tip)
        log["manip"].append(fr3.manipulability(jac_now))
        log["smin"].append(float(np.linalg.svd(jac_now, compute_uv=False)[-1]))
        log["elbow"].append(fr3.elbow_up(q, UP_AXIS))
        log["margin"].append(float(fr3.joint_margins(q).min()))
        log["tip_error"].append(float(np.linalg.norm(p_tip - target)))
        log["rcm_error"].append(float(np.linalg.norm(to_tip - (to_tip @ shaft) * shaft)))
        log["dq"].append(float(np.abs(dq_command).max()))
        log["ddq"].append(float(np.abs(ddq).max()))
        log["governor"].append(scale)
        log["envelope"].append(envelope)

    return {k: np.asarray(v) for k, v in log.items()}, q


MODES = ("frozen", "minnorm", "posture")


def compare(title, note, q, tip, duration=30.0, target_of=trajectory):
    print("=" * 84)
    print(title)
    print("=" * 84)
    print(f"  {note}")
    jac = fr3.zero_jacobian(q, tip)
    print(f"  start:  manip {fr3.manipulability(jac):.5f}   "
          f"smin {np.linalg.svd(jac, compute_uv=False)[-1]:.4f}   "
          f"elbow_up {fr3.elbow_up(q, UP_AXIS):+.3f}   "
          f"min margin {fr3.joint_margins(q).min():.3f} rad")
    print()
    results = {m: run(m, q.copy(), tip, duration, target_of)[0] for m in MODES}
    print(f"{'':<28}{'frozen (today)':>18}{'min-norm':>18}{'posture (new)':>18}")
    print("-" * 84)

    def row(label, fn, fmt="{:>18.5f}"):
        print(f"{label:<28}" + "".join(fmt.format(fn(results[m])) for m in MODES))

    row("manipulability    final", lambda r: r["manip"][-1])
    row("manipulability    worst", lambda r: r["manip"].min())
    row("sigma_min         worst", lambda r: r["smin"].min())
    row("elbow_up           mean", lambda r: r["elbow"].mean())
    row("elbow_up          final", lambda r: r["elbow"][-1])
    row("joint margin      worst", lambda r: r["margin"].min())
    print("-" * 84)
    row("tip error    mean [mm]", lambda r: r["tip_error"].mean() * 1e3)
    row("tip error     max [mm]", lambda r: r["tip_error"].max() * 1e3)
    row("RCM error     max [mm]", lambda r: r["rcm_error"].max() * 1e3)
    print("-" * 84)
    row("max |dq|     [rad/s]", lambda r: r["dq"].max())
    row("envelope use  (1 = cap)", lambda r: r["envelope"].max())
    row("max |ddq|    [rad/s2]", lambda r: r["ddq"].max())
    row("max |dddq|   [rad/s3]", lambda r: r["dddq"].max(), "{:>18.1f}")
    row("governor     min scale", lambda r: r["governor"].min())
    print()
    return results


def walk_nullspace(q, tip, score, steps=3000):
    """Walk the nullspace to the point where `score(q)` is smallest, tip
    untouched. Used to manufacture the bad postures the recovery tests start
    from -- postures the arm really can be driven into, not invented ones."""
    best, best_score = q.copy(), score(q)
    for direction in (+1.0, -1.0):
        walker = q.copy()
        for _ in range(steps):
            null = nullspace_vector(fr3.zero_jacobian(walker, tip))
            if null[0] < 0:
                null = -null
            step = walker + direction * null * 1e-3
            if np.any(step < fr3.Q_LOWER) or np.any(step > fr3.Q_UPPER):
                break
            walker = step
            if score(walker) < best_score:
                best, best_score = walker.copy(), score(walker)
    return best


def recovery(title, note, q_bad, tip, duration=15.0):
    print("=" * 84)
    print(title)
    print("=" * 84)
    print(f"  {note}")
    jac = fr3.zero_jacobian(q_bad, tip)
    print(f"  parked at:  manip {fr3.manipulability(jac):.5f}   "
          f"elbow_up {fr3.elbow_up(q_bad, UP_AXIS):+.3f}   "
          f"min margin {fr3.joint_margins(q_bad).min():.3f} rad")
    print()
    print(f"{'':<28}{'frozen (today)':>18}{'min-norm':>18}{'posture (new)':>18}")
    print("-" * 84)
    out = {}
    for mode in MODES:
        log, q_end = run(mode, q_bad.copy(), tip, duration, hold_still)
        jac_end = fr3.zero_jacobian(q_end, tip)
        out[mode] = (fr3.manipulability(jac_end), fr3.elbow_up(q_end, UP_AXIS),
                     fr3.joint_margins(q_end).min(), log["tip_error"][-1] * 1e3)
    for i, label in enumerate(("manipulability      end", "elbow_up            end",
                               "joint margin        end", "tip drift      end [mm]")):
        print(f"{label:<28}" + "".join(f"{out[m][i]:>18.5f}" for m in MODES))
    print()


def elbow_gain_study(q_bad, tip, duration=15.0):
    """The user-facing knob: how much manipulability does elbow-up cost?"""
    global ELBOW_UP_GAIN
    print("=" * 84)
    print("D. elbow_up_gain SWEEP -- same elbow-down start, tip held still, 15 s")
    print("=" * 84)
    print(f"{'elbow_up_gain':>16}{'elbow_up end':>16}{'manip end':>14}{'margin end':>14}"
          f"{'tip drift [mm]':>17}")
    print("-" * 84)
    original = ELBOW_UP_GAIN
    try:
        for gain in (0.0, 0.25, 0.5, 1.0, 2.0):
            ELBOW_UP_GAIN = gain
            log, q_end = run("posture", q_bad.copy(), tip, duration, hold_still)
            print(f"{gain:>16.2f}{fr3.elbow_up(q_end, UP_AXIS):>+16.3f}"
                  f"{fr3.manipulability(fr3.zero_jacobian(q_end, tip)):>14.5f}"
                  f"{fr3.joint_margins(q_end).min():>14.3f}"
                  f"{log['tip_error'][-1] * 1e3:>17.5f}")
    finally:
        ELBOW_UP_GAIN = original
    print()


def reach_study():
    """Where the trocar may sit. The instrument is a 0.516 m lever through the
    fulcrum, so the FLANGE swings ~4x further than the tip does; put the trocar
    too far out and a small conical sweep runs the arm to full extension. This is
    a property of the geometry, not of the controller -- it bites `frozen` just
    as hard."""
    print("=" * 84)
    print("E. REACH STUDY -- how far out the trocar may sit (conical sweep, 20 s)")
    print("=" * 84)
    print(f"{'tip xyz (base frame)':>24}{'flange reach':>14}{'mode':>10}"
          f"{'sigma_min worst':>17}{'tip error mean':>17}")
    print("-" * 84)
    for scene in ((0.25, -0.25, 0.08), (0.30, -0.32, 0.05), (0.35, -0.36, 0.03),
                  (0.393, -0.40, 0.02)):
        try:
            q, tip = optimised_start(*scene, iterations=4000)
        except Exception:  # noqa: BLE001 - a bad seed is a scene result, not a crash
            continue
        if np.linalg.norm(fr3.fk(q, tip)[:3, 3] - np.asarray(scene)) > 1e-3:
            print(f"{str(scene):>24}   IK did not converge -- unreachable")
            continue
        reach = np.linalg.norm(fr3.link_frames(q, tip)[7][:3, 3] - np.array([0.0, 0.0, 0.333]))
        for i, mode in enumerate(("frozen", "posture")):
            log, _ = run(mode, q.copy(), tip, 20.0, trajectory)
            prefix = f"{str(scene):>24}{reach:>14.3f}" if i == 0 else " " * 38
            print(f"{prefix}{mode:>10}{log['smin'].min():>17.5f}"
                  f"{log['tip_error'].mean() * 1e3:>14.2f} mm")
    print()


def main():
    q_opt, tip = optimised_start()
    q_seed, _ = seed_start()
    print(f"scene: tool tip at {SCENE} in the arm's base frame, shaft vertical,\n"
          f"       trocar 0.10 m up the shaft, tool length 0.516 m (gripper arm)\n")

    compare("A. TELEOP FROM WHATEVER IK HANDED BACK",
            "the arm was parked by hand and nobody optimised the posture first",
            q_seed, tip)
    compare("B. TELEOP FROM A POSTURE-OPTIMISED START",
            "the best posture this tip pose allows; the posture term should now idle",
            q_opt, tip)

    corner = walk_nullspace(q_opt, tip, lambda q: fr3.joint_margins(q).min())
    recovery("C. RECOVERY FROM A JOINT-LIMIT CORNER (tip held still, 15 s)",
             "HANDOFF 6b: the governor prevents this but cannot undo it. This can.",
             corner, tip)

    elbow_down = walk_nullspace(q_opt, tip, lambda q: fr3.elbow_up(q, UP_AXIS))
    recovery("D0. RECOVERY FROM AN ELBOW-DOWN POSTURE (tip held still, 15 s)",
             "the elbow was swung out sideways/under the arm along the nullspace",
             elbow_down, tip)
    elbow_gain_study(elbow_down, tip)
    reach_study()

    print("=" * 84)
    print("FR3 ceilings for reference")
    print("=" * 84)
    print("  |dq|   joints 1-4 <= 2.62,  joints 5,7 <= 5.26,  joint 6 <= 4.18 rad/s")
    print("         plus the position-dependent envelope, which is much tighter near a stop")
    print(f"  |ddq|  <= 10 rad/s^2       controller ceiling {MAX_JOINT_ACCELERATION:.1f}")
    print(f"  |dddq| <= 5000 rad/s^3     controller ceiling {MAX_JOINT_JERK:.1f}")


if __name__ == "__main__":
    main()
