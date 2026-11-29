"""Does the tool stay where it was left when the clutch is released?

On 2026-11-19 the right tip went 32 mm in 6 s with the pen lying on the desk, and
the teleop logs show the same thing on both arms for months (LAPARO_CONTROL_HISTORY
23). This file holds the reproduction and the check of the fix.

What ran until 2026-11-22 (`BEFORE`):
  * the posture velocity was low-pass filtered AFTER the nullspace projection and
    sent as filtered, so about 3% of it landed in the task;
  * the posture term ran whenever the target stream was live, and the teleop
    streams for as long as it runs, clutch held or not;
  * the released target was the measured tip, every tick, so the position loop
    had no error to act on and the tip went with the leak.

What runs now (`AFTER`): the filtered posture velocity is projected again, the
posture term needs the clutch, and the teleop holds the point the tip stopped at
(`StationHold`, which is IMPORTED from touch_teleop_node.py -- the class checked
here is the one that flies the arm, not a copy). A third column, `UNGATED`, is
AFTER with `posture_requires_clutch: false`, there to show what the gate costs.

The controller is a transcription of laparo_joint_velocity_controller.cpp, tick
for tick, on fr3_kinematics.py. It is checked two ways before anything is read
off it: the postures below reproduce the three numbers the controller logged at
activation (sigma_min, elbow_up, smallest joint margin), and the `BEFORE` model
replays the recorded 32 mm event -- 36.6 mm, the same direction, the same speed
profile to 2.2 mm rms, stopping at the same moment -- when the recording is on
this machine.

The plant is the firmware idealised: q_d integrates the commanded joint velocity
and the measured q follows it, optionally with a lag. No dynamics, no gravity, no
contact. So this says what the control law does; it does not say how the arm
feels. It is the right tool here because the fault is in the control law.

Run:  python3 release_drift.py            # everything, 2.5 min on 6 cores
      python3 release_drift.py --list
      python3 release_drift.py --only ratchet_right park
Exit code 1 if any AFTER check fails.
"""
import sys

sys.dont_write_bytecode = True      # this folder's .pyc files are tracked

import argparse
import importlib.util
import multiprocessing
import os
import time
import types

import numpy as np

import fr3_kinematics as fr3

HERE = os.path.dirname(os.path.abspath(__file__))
TELEOP = os.path.join(HERE, "..", "ros2_ws", "src", "laparo_twist_controller", "scripts",
                      "touch_teleop_node.py")
DT = 1e-3
UP = np.array([0.0, 0.0, 1.0])

# ---- laparo_joint_teleop.yaml ------------------------------------------------
BASE = dict(
    trocar_depth=0.10, command_timeout=0.3,
    max_linear_velocity=0.05, max_angular_velocity=2.0,
    max_linear_acceleration=0.25, max_angular_acceleration=1.0,
    command_smoothing_time=0.1, position_gain=6.0, rcm_gain=8.0, roll_gain=6.0,
    max_roll_velocity=1.8, max_roll_acceleration=3.5, max_total_angular_acceleration=1.5,
    brake_lag_margin=0.10, min_depth=0.01, max_depth=0.30, max_total_angular_velocity=2.0,
    joint_limit_governor=True, governor_activation=0.35,
    homing_speed=0.02, homing_gain=2.0, homing_timeout=30.0, homing_position_tolerance=0.002,
    homing_roll_tolerance=0.035, homing_restore_posture=True, homing_posture_tolerance=0.05,
    task_damping=1e-4, posture_optimization=True, nullspace_gain=5.0,
    manipulability_gain=1.0, joint_limit_gain=5.0, elbow_up_gain=1.0,
    posture_limit_activation=0.35, max_nullspace_velocity=0.3, nullspace_smoothing_time=0.2,
    posture_update_divisor=10, gradient_step=1e-4, posture_when_idle=False,
    max_joint_acceleration=8.0, max_joint_jerk=4000.0, velocity_envelope_scale=0.95,
    publish_rate=200.0,
    # the two things this file is about
    posture_requires_clutch=True,
    reproject_nullspace=True,     # not a parameter in the C++: False = the code before the fix
)
ARM = dict(left=dict(), right=dict(posture_limit_activation=0.9, elbow_up_gain=0.3))

# Teleop arguments: --release-settle, --release-hold-radius.
SETTLE = 0.7
CONFIGS = dict(
    BEFORE=dict(controller=dict(posture_requires_clutch=False, reproject_nullspace=False),
                teleop=dict(settle=-1.0, radius=0.005, heeds_homing=False)),
    AFTER=dict(controller=dict(), teleop=dict(settle=SETTLE, radius=0.005)),
    # AFTER with `posture_requires_clutch: false`: the tip is fixed either way, but
    # here the posture term goes on working while the clutch is released. Shown
    # beside AFTER so the price of the gate -- less time for the posture to
    # improve -- can be read off; nothing is checked against it.
    UNGATED=dict(controller=dict(posture_requires_clutch=False), teleop=dict(settle=SETTLE, radius=0.005)),
)
COLUMNS = ("BEFORE", "AFTER", "UNGATED")

# The postures both arms were ACTIVATED in on 2026-11-20, solved from the tip and
# trocar the controller logged and placed on the self-motion manifold where the
# model gives the logged numbers:
#            sigma_min        elbow_up         smallest margin (joint 4)
#   right    0.0920 / 0.0919  +0.365 / +0.365  1.095 / 1.095      logged / model
#   left     0.1189 / 0.1189  +0.636 / +0.637  1.230 / 1.228
# Joint 7 is a pure roll about the shaft and changes none of the three, so its
# value here is a guess (the two arms mirrored).
ACTIVATION = dict(
    right=np.array([0.3646, 0.5216, -0.1981, -1.2120, 0.6765, 2.1167, -1.8490]),
    left=np.array([0.1675, 0.1696, -0.5019, -1.8491, -0.3234, 2.6481, 1.8490]),
)

# The recorded event (git-ignored, on the robot PC only).
RECORDING = os.path.join(HERE, "..", "rollout", "sessions", "20261119_215748_suture_phantom",
                         "robot.npz")
# Right-arm clutch log of that session, seconds from the start of the recording.
RECORDED_CLUTCH = [(34.07, True), (37.73, False), (38.21, True), (39.78, False),
                   (41.96, True), (42.12, False), (51.23, True)]


def load_station_hold():
    """StationHold out of the real teleop node. The node imports ROS at module
    level; where ROS is not sourced, empty stand-ins are enough to get at a class
    that uses none of it."""
    try:
        import rclpy  # noqa: F401
    except ImportError:
        for name, attrs in (("rclpy", ()), ("rclpy.node", ("Node",)),
                            ("rclpy.qos", ("QoSDurabilityPolicy", "QoSProfile",
                                           "qos_profile_sensor_data")),
                            ("geometry_msgs", ()), ("geometry_msgs.msg", ("PoseStamped", "Vector3Stamped")),
                            ("std_msgs", ()), ("std_msgs.msg", ("Bool",)),
                            ("std_srvs", ()), ("std_srvs.srv", ("Trigger",))):
            module = types.ModuleType(name)
            for attr in attrs:
                setattr(module, attr, type(attr, (), {}))
            sys.modules[name] = module
    spec = importlib.util.spec_from_file_location("touch_teleop_node", TELEOP)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.StationHold


StationHold = load_station_hold()


# =============================================================================
# posture cost
# =============================================================================
def elbow_from_frames(frames):
    sh, el, wr = frames[1][:3, 3], frames[3][:3, 3], frames[5][:3, 3]
    arm = el - sh
    reach = np.linalg.norm(arm)
    chord = wr - sh
    chord_norm = np.linalg.norm(chord)
    if reach < 1e-9 or chord_norm < 1e-9:
        return 0.0
    chord = chord / chord_norm
    return float((arm - (arm @ chord) * chord) @ UP / reach)


def posture_cost(q, tip, p):
    frames = fr3.link_frames(q, tip)
    jac = fr3.jacobian_from_frames(frames)
    cost = -p["manipulability_gain"] * 0.5 * np.log(max(np.linalg.det(jac @ jac.T), 1e-24))
    margin = np.minimum(q - fr3.Q_LOWER, fr3.Q_UPPER - q)
    d0 = p["posture_limit_activation"]
    cost += p["joint_limit_gain"] * float(np.sum(np.maximum(0.0, (d0 - margin) / d0) ** 2))
    if p["elbow_up_gain"] != 0.0:
        cost -= p["elbow_up_gain"] * elbow_from_frames(frames)
    return cost


def posture_gradient(q, tip, p):
    grad = np.zeros(7)
    h = p["gradient_step"]
    for i in range(7):
        step = np.zeros(7)
        step[i] = h
        grad[i] = (posture_cost(q + step, tip, p) - posture_cost(q - step, tip, p)) / (2.0 * h)
    return grad


def optimise_posture(q, tip, p, iterations=6000, step=0.002):
    """Slide along the self-motion manifold to the posture cost's local optimum:
    where an arm that has been teleoperated for a while is."""
    target = fr3.fk(q, tip)
    for it in range(iterations):
        null = np.linalg.svd(fr3.zero_jacobian(q, tip))[2][6]
        move = -step * 50.0 * float(null @ posture_gradient(q, tip, p)) * null
        norm = np.linalg.norm(move)
        if norm < 1e-7:
            break
        if norm > step:
            move *= step / norm
        q = q + move
        if it % 20 == 0:
            q = fr3.ik(target, q, tip, iterations=5, tolerance=1e-10)
    return fr3.ik(target, q, tip, iterations=50, tolerance=1e-10)


def _slew(current, target, max_step):
    delta = target - current
    norm = np.linalg.norm(delta)
    if norm <= max_step or norm < 1e-12:
        return target.copy()
    return current + delta * (max_step / norm)


def _rotate(axis, angle, v):
    axis = axis / np.linalg.norm(axis)
    return (v * np.cos(angle) + np.cross(axis, v) * np.sin(angle)
            + axis * (axis @ v) * (1.0 - np.cos(angle)))


# =============================================================================
# LaparoJointVelocityController, pose input mode
# =============================================================================
class Controller:
    def __init__(self, p, q0, tip, p_trocar=None):
        self.p, self.tip = p, tip
        T = fr3.fk(q0, tip)
        self.p_trocar = ((T @ np.array([0.0, 0.0, p["trocar_depth"], 1.0]))[:3]
                         if p_trocar is None else np.asarray(p_trocar, float))
        self.home_tip = T[:3, 3].copy()
        self.home_tool_x = T[:3, 0].copy()
        self.home_q = np.array(q0, float)
        self.homing = False
        self.homing_request = False
        self.homing_elapsed = 0.0
        self.applied_lin = np.zeros(3)
        self.applied_ang = np.zeros(3)
        self.last_cmd_ang = np.zeros(3)
        self.roll_anchored = False
        self.roll_ref = np.zeros(3)
        self.roll_twist_prev = 0.0
        self.roll_rate_applied = 0.0
        self.dq_cmd = np.zeros(7)
        self.ddq_cmd = np.zeros(7)
        self.dq_null = np.zeros(7)
        self.grad = np.zeros(7)
        self.countdown = 0
        self.fresh = False
        self.engaged = False
        self.d = {}

    # ---- rollCorrection --------------------------------------------------------
    def roll_correction(self, T, shaft, roll_twist, clutch):
        actual = T[:3, 0] - (T[:3, 0] @ shaft) * shaft
        if np.linalg.norm(actual) < 1e-6:
            return 0.0
        actual = actual / np.linalg.norm(actual)
        if not clutch or not self.roll_anchored:
            self.roll_ref = actual
            self.roll_twist_prev = roll_twist
            self.roll_anchored = True
            return 0.0
        ref = self.roll_ref - (self.roll_ref @ shaft) * shaft
        if np.linalg.norm(ref) < 1e-6:
            self.roll_ref = actual
            return 0.0
        ref = ref / np.linalg.norm(ref)
        increment = roll_twist - self.roll_twist_prev
        self.roll_twist_prev = roll_twist
        ref = _rotate(shaft, increment, ref)
        ref = ref - (ref @ shaft) * shaft
        self.roll_ref = ref / np.linalg.norm(ref)
        return float(np.arctan2(np.cross(actual, self.roll_ref) @ shaft, actual @ self.roll_ref))

    def _roll_rate(self, roll_error):
        p = self.p
        rate = p["roll_gain"] * roll_error
        acc = p["max_roll_acceleration"]
        lag = max(p["command_smoothing_time"], 0.0)
        brake = -acc * lag + np.sqrt((acc * lag) ** 2 + 2.0 * acc * abs(roll_error))
        rate = float(np.clip(rate, -brake, brake))
        rate = float(np.clip(rate, -p["max_roll_velocity"], p["max_roll_velocity"]))
        alpha = min(1.0, DT / p["command_smoothing_time"]) if p["command_smoothing_time"] > 0 else 1.0
        smoothed = self.roll_rate_applied + alpha * (rate - self.roll_rate_applied)
        step = acc * DT
        self.roll_rate_applied += float(np.clip(smoothed - self.roll_rate_applied, -step, step))

    def _brake(self, error_norm):
        p = self.p
        acc = p["max_linear_acceleration"]
        lag = max(p["command_smoothing_time"], 0.0) + max(p["brake_lag_margin"], 0.0)
        return -acc * lag + np.sqrt((acc * lag) ** 2 + 2.0 * acc * error_norm)

    # ---- rcmServo --------------------------------------------------------------
    def rcm_servo(self, T, target, roll_twist, clutch):
        p = self.p
        p_tip = T[:3, 3]
        r = p_tip - self.p_trocar
        depth = np.linalg.norm(r)
        if depth < 1e-3:
            return np.zeros(3), np.zeros(3)
        u = r / depth
        shaft = -T[:3, 2]
        to_target = target - self.p_trocar
        target_depth = np.linalg.norm(to_target)
        if target_depth < 1e-6 or to_target @ u <= 0.0:
            to_target, target_depth = u, p["min_depth"]
        p_target = self.p_trocar + to_target / np.linalg.norm(to_target) * np.clip(
            target_depth, p["min_depth"], p["max_depth"])
        v = p["position_gain"] * (p_target - p_tip)
        brake = self._brake(np.linalg.norm(p_target - p_tip))
        speed = np.linalg.norm(v)
        if speed > brake and speed > 1e-12:
            v = v * (brake / speed)
        w = np.cross(u, v) / depth + p["rcm_gain"] * np.cross(shaft, u)
        self._roll_rate(self.roll_correction(T, shaft, roll_twist, clutch))
        return v, w

    # ---- homingTwist -----------------------------------------------------------
    def homing_twist(self, T, q):
        p = self.p
        p_tip = T[:3, 3]
        r = p_tip - self.p_trocar
        depth = np.linalg.norm(r)
        if depth < 1e-3:
            return np.zeros(3), np.zeros(3), True
        u = r / depth
        shaft = -T[:3, 2]
        error = self.home_tip - p_tip
        error_norm = np.linalg.norm(error)
        v = p["homing_gain"] * error
        cap = min(p["homing_speed"], self._brake(error_norm))
        speed = np.linalg.norm(v)
        if speed > cap and speed > 1e-12:
            v = v * (cap / speed)
        w = np.cross(u, v) / depth + p["rcm_gain"] * np.cross(shaft, u)
        target = self.home_tool_x - (self.home_tool_x @ shaft) * shaft
        actual = T[:3, 0] - (T[:3, 0] @ shaft) * shaft
        roll_error = 0.0
        if np.linalg.norm(target) > 1e-6 and np.linalg.norm(actual) > 1e-6:
            target = target / np.linalg.norm(target)
            actual = actual / np.linalg.norm(actual)
            roll_error = float(np.arctan2(np.cross(actual, target) @ shaft, actual @ target))
        self._roll_rate(roll_error)
        posture_home = True
        if p["homing_restore_posture"]:
            posture_home = np.abs(q - self.home_q).max() <= p["homing_posture_tolerance"]
        arrived = (error_norm <= p["homing_position_tolerance"]
                   and abs(roll_error) <= p["homing_roll_tolerance"] and posture_home)
        return v, w, arrived

    # ---- jointLimitScale -------------------------------------------------------
    def governor(self, twist, J, q):
        p = self.p
        if not p["joint_limit_governor"]:
            return 1.0
        dq = J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), twist)
        scale = 1.0
        for i in range(7):
            if dq[i] > 1e-9:
                margin = fr3.Q_UPPER[i] - q[i]
            elif dq[i] < -1e-9:
                margin = q[i] - fr3.Q_LOWER[i]
            else:
                continue
            if margin < p["governor_activation"]:
                scale = min(scale, float(np.clip(margin / p["governor_activation"], 0.0, 1.0)))
        return scale

    # ---- update ----------------------------------------------------------------
    def update(self, q, target, roll_twist, clutch, fresh):
        """`clutch` and `fresh` are what the two streams say this tick: the flag on
        ~/roll_command and whether ~/target_pose is younger than command_timeout."""
        p = self.p
        frames = fr3.link_frames(q, self.tip)
        T = frames[8]
        J = fr3.jacobian_from_frames(frames)
        lin = np.zeros(3)
        ang = np.zeros(3)

        if self.homing_request and not self.homing:
            self.homing = True
            self.homing_elapsed = 0.0
        self.homing_request = False

        if self.homing:
            self.engaged = False
            self.homing_elapsed += DT
            lin, ang, arrived = self.homing_twist(T, q)
            if arrived or self.homing_elapsed > p["homing_timeout"]:
                self.homing = False
                lin = np.zeros(3)
                ang = np.zeros(3)
        else:
            self.fresh = fresh
            engaged = fresh
            if fresh and p["posture_requires_clutch"]:
                engaged = bool(clutch)
            self.engaged = engaged
            if fresh:
                lin, ang = self.rcm_servo(T, target, roll_twist, clutch)
            else:
                alpha = min(1.0, DT / p["command_smoothing_time"])
                step = p["max_roll_acceleration"] * DT
                decayed = self.roll_rate_applied * (1.0 - alpha)
                self.roll_rate_applied += float(np.clip(decayed - self.roll_rate_applied, -step, step))

        g = self.governor(np.concatenate([lin, ang]), J, q)
        if g < 1.0:
            lin, ang = lin * g, ang * g
        scale = 1.0
        if np.linalg.norm(lin) > p["max_linear_velocity"]:
            scale = min(scale, p["max_linear_velocity"] / np.linalg.norm(lin))
        if np.linalg.norm(ang) > p["max_angular_velocity"]:
            scale = min(scale, p["max_angular_velocity"] / np.linalg.norm(ang))
        lin, ang = lin * scale, ang * scale

        alpha = min(1.0, DT / p["command_smoothing_time"]) if p["command_smoothing_time"] > 0 else 1.0
        self.applied_lin = _slew(self.applied_lin, self.applied_lin + alpha * (lin - self.applied_lin),
                                 p["max_linear_acceleration"] * DT)
        self.applied_ang = _slew(self.applied_ang, self.applied_ang + alpha * (ang - self.applied_ang),
                                 p["max_angular_acceleration"] * DT)
        applied_ang = self.applied_ang.copy()

        shaft = -T[:3, 2] / np.linalg.norm(T[:3, 2])
        roll = self.roll_rate_applied
        pivot = np.linalg.norm(applied_ang)
        ceiling = p["max_total_angular_velocity"]
        if pivot > ceiling:
            applied_ang *= ceiling / pivot
            roll = 0.0
        else:
            budget = np.sqrt(max(0.0, ceiling * ceiling - pivot * pivot))
            roll = float(np.clip(roll, -budget, budget))
        self.roll_rate_applied = roll
        applied_ang = applied_ang + roll * shaft

        delta = applied_ang - self.last_cmd_ang
        along = float(delta @ shaft)
        perpendicular = delta - along * shaft
        along = float(np.clip(along, -p["max_roll_acceleration"] * DT, p["max_roll_acceleration"] * DT))
        step = p["max_total_angular_acceleration"] * DT
        if np.linalg.norm(perpendicular) > step:
            perpendicular = perpendicular * (step / np.linalg.norm(perpendicular))
        applied_ang = self.last_cmd_ang + along * shaft + perpendicular
        self.last_cmd_ang = applied_ang

        self.d.update(T=T, governor=g)
        return self.write_joint_velocities(np.concatenate([self.applied_lin, applied_ang]), q, J)

    # ---- writeJointVelocities ----------------------------------------------------
    def write_joint_velocities(self, twist, q, J):
        p = self.p
        U, S, Vt = np.linalg.svd(J, full_matrices=True)
        dq_task = np.zeros(7)
        for i in range(6):
            dq_task += S[i] / (S[i] * S[i] + p["task_damping"]) * Vt[i] * (U[:, i] @ twist)

        active = p["posture_optimization"] and (self.homing or self.engaged or p["posture_when_idle"])
        desired = np.zeros(7)
        if not active:
            self.countdown = 0
        if active:
            if self.homing and p["homing_restore_posture"]:
                desired = -p["homing_gain"] * (q - self.home_q)
            else:
                self.countdown -= 1
                if self.countdown <= 0:
                    self.grad = posture_gradient(q, self.tip, p)
                    self.countdown = max(1, p["posture_update_divisor"])
                desired = -p["nullspace_gain"] * self.grad
        null = Vt[6]
        dq_null = null * (null @ desired)
        norm = np.linalg.norm(dq_null)
        if norm > p["max_nullspace_velocity"]:
            dq_null *= p["max_nullspace_velocity"] / norm
        beta = min(1.0, DT / p["nullspace_smoothing_time"]) if p["nullspace_smoothing_time"] > 0 else 1.0
        self.dq_null += beta * (dq_null - self.dq_null)

        dq_posture = null * (null @ self.dq_null) if p["reproject_nullspace"] else self.dq_null
        dq_desired = dq_task + dq_posture

        lower, upper = fr3.joint_velocity_envelope(q)
        k = p["velocity_envelope_scale"]
        upper = np.where(upper > 0.0, upper * k, upper)
        lower = np.where(lower < 0.0, lower * k, lower)
        scale = 1.0
        for i in range(7):
            if dq_desired[i] > 1e-12:
                allowed = max(upper[i], 0.0)
                if dq_desired[i] > allowed:
                    scale = min(scale, allowed / dq_desired[i])
            elif dq_desired[i] < -1e-12:
                allowed = min(lower[i], 0.0)
                if dq_desired[i] < allowed:
                    scale = min(scale, allowed / dq_desired[i])
        if scale < 1.0:
            dq_desired = dq_desired * max(scale, 0.0)

        jerk_max, acc_max = p["max_joint_jerk"], p["max_joint_acceleration"]
        jerk = ((dq_desired - self.dq_cmd) / DT - self.ddq_cmd) / DT
        acc = self.ddq_cmd + np.clip(jerk, -jerk_max, jerk_max) * DT
        safe_max = np.minimum((jerk_max / acc_max) * (upper - self.dq_cmd), acc_max)
        safe_min = np.maximum((jerk_max / acc_max) * (lower - self.dq_cmd), -acc_max)
        dq_next = self.dq_cmd + np.maximum(np.minimum(acc, safe_max), safe_min) * DT
        ddq_next = (dq_next - self.dq_cmd) / DT
        self.d.update(
            sigma_min=S[5], envelope_scale=scale, dq_null=float(np.linalg.norm(dq_posture)),
            off_null=float(np.linalg.norm(dq_posture - null * (null @ dq_posture))),
            limited=bool(np.abs(dq_next - dq_desired).max() > 1e-9),
            jerk=float(np.abs((ddq_next - self.ddq_cmd) / DT).max()),
            acc=float(np.abs(ddq_next).max()), wanted_acc=float(np.abs((dq_desired - self.dq_cmd) / DT).max()))
        self.ddq_cmd = ddq_next
        self.dq_cmd = dq_next
        return self.dq_cmd


# =============================================================================
# touch_teleop_node._tick, around the real StationHold
# =============================================================================
class Teleop:
    """`pen` is the hand's displacement already mapped and scaled into the base
    frame [m] -- the node's `scale * a_map @ position`."""

    def __init__(self, settle, radius, heeds_homing=True):
        self.hold = StationHold(settle, radius)
        self.heeds_homing = heeds_homing      # False: the node as it was before the fix
        self.clutch = False
        self.p_cmd = None
        self.anchor_pen = np.zeros(3)
        self.anchor_cmd = np.zeros(3)
        self.let_go = []

    def unblock(self):
        """_watch_for_conflicts, when this node is the sole publisher again."""
        self.clutch = False
        self.hold.restart()

    def tick(self, now, tip, homing_active, pressed, pen):
        if homing_active and self.heeds_homing:
            pressed = False
            self.hold.restart()
        if pressed and not self.clutch:
            self.anchor_pen = pen.copy()
            self.anchor_cmd = (self.p_cmd if self.p_cmd is not None else tip).copy()
        elif not pressed and self.clutch:
            self.p_cmd = tip.copy()
            self.hold.restart()
        self.clutch = pressed
        if self.clutch:
            self.p_cmd = self.anchor_cmd + (pen - self.anchor_pen)
        else:
            self.p_cmd, let_go = self.hold.update(now, tip)
            if let_go is not None:
                self.let_go.append((now, let_go))
        return self.p_cmd.copy(), self.clutch


# =============================================================================
# the rig: controller + teleop + idealised firmware
# =============================================================================
def pushed(q, tip, p_trocar, shove, offset=None):
    """Joints of the arm with its tool shoved sideways by `shove` [m] at the tip,
    and how far short of that pose the solve stopped [m]. `offset` is the last
    tick's (pushed - unpushed) joints, to start the solve from.

    The tool is in a port, so a shove pivots it there: the tip goes sideways and
    the shaft turns with it about the trocar. The pushed pose is solved for from
    q, a few Newton steps, rather than linearised: for a 15 mm shove a first-order
    step through J+ lands a stretched-out arm metres away.
    """
    T = fr3.fk(q, tip)
    r = T[:3, 3] - p_trocar
    axis = np.cross(r, shove)
    if np.linalg.norm(axis) < 1e-12:
        return q, 0.0
    angle = np.linalg.norm(shove) / np.linalg.norm(r)
    target = np.eye(4)
    target[:3, :3] = np.column_stack([_rotate(axis, angle, T[:3, i]) for i in range(3)])
    target[:3, 3] = p_trocar + _rotate(axis, angle, r)
    seed = q if offset is None else q + offset
    solved = fr3.ik(target, seed, tip, iterations=40, tolerance=1e-10)
    return solved, float(np.linalg.norm(fr3.fk(solved, tip)[:3, 3] - target[:3, 3]))


def roomy_side(arm, size, deeper):
    """Unit vector across the shaft, on the side where a pivot of `size` at the tip
    leaves the arm the most sigma_min, with the tool `deeper` [m] further in than
    at activation. A shove the other way asks the flange to go out past the arm's
    reach, and then the test is about reach, not about the hold."""
    tip = fr3.f_t_ee()
    q0 = ACTIVATION[arm]
    T0 = fr3.fk(q0, tip)
    p_trocar = (T0 @ np.array([0.0, 0.0, BASE["trocar_depth"], 1.0]))[:3]
    there = T0.copy()
    there[:3, 3] = T0[:3, 3] - T0[:3, 2] * deeper
    q_there = fr3.ik(there, q0, tip, iterations=400, tolerance=1e-9)
    best = None
    for direction in (T0[:3, 0], -T0[:3, 0], T0[:3, 1], -T0[:3, 1]):
        q, residual = pushed(q_there, tip, p_trocar, direction * size)
        sigma = np.linalg.svd(fr3.zero_jacobian(q, tip), compute_uv=False)[5]
        if residual < 1e-6 and (best is None or sigma > best[0]):
            best = (sigma, direction.copy())
    if best is None:
        raise RuntimeError(f"{arm}: no side has room for a {size * 1e3:.0f} mm shove")
    return best[1]


def run(arm, config, q0, duration, pressed_of, pen_of, *, p_trocar=None, plant_lag=0.0,
        park_at=None, homing_heard=True, blocked_of=None, other_of=None, push_of=None,
        controller_over=None, teleop_over=None, log_every=10):
    """One run. Returns arrays sampled every `log_every` ticks plus per-tick extremes.

    push_of(t) -> tip displacement [m] somebody is forcing on the arm; it is added
    to the measured joints, so the controller sees a tool that is not where it
    commanded it. park_at: time park_arms.py calls ~/return_home, teleop still up.
    blocked_of(t) -> this teleop has stopped publishing (another node showed up on
    its topic); other_of(t) -> the target that other node sends meanwhile.
    """
    tip = fr3.f_t_ee()
    p = dict(BASE)
    p.update(ARM[arm])
    p.update(CONFIGS[config]["controller"])
    p.update(controller_over or {})
    tel_args = dict(CONFIGS[config]["teleop"])
    tel_args.update(teleop_over or {})
    ctl = Controller(p, q0, tip, p_trocar)
    tel = Teleop(**tel_args)

    q_d = np.array(q0, float)          # what the firmware has integrated
    q_lag = q_d.copy()                 # where the joints are without the push
    q = q_d.copy()                     # measured
    tip_heard = fr3.fk(q, tip)[:3, 3].copy()
    homing_seen = False
    target = tip_heard.copy()
    target_stamp = -1.0
    clutch_flag = False
    was_blocked = False
    push_offset = None
    publish_every = int(round(1.0 / (p["publish_rate"] * DT)))

    keys = ("t", "tip", "q", "q_d", "target", "pressed", "rcm", "sigma_min", "dq_null", "off_null",
            "governor", "homing", "engaged", "dq")
    log = {k: [] for k in keys}
    peak = dict(acc=0.0, jerk=0.0, wanted_acc=0.0, limited=0, envelope=0, ticks=0, nan=False)

    for k in range(int(round(duration / DT))):
        t = k * DT
        if k % publish_every == 0:                      # ~/tip_pose, ~/homing_active
            tip_heard = fr3.fk(q, tip)[:3, 3].copy()
            homing_seen = ctl.homing and homing_heard
        if k % publish_every == 3:                      # the teleop's 200 Hz timer
            blocked = bool(blocked_of(t)) if blocked_of else False
            if was_blocked and not blocked:
                tel.unblock()
            was_blocked = blocked
            if not blocked:
                target, clutch_flag = tel.tick(t, tip_heard, homing_seen, bool(pressed_of(t)),
                                               np.asarray(pen_of(t), float))
                target_stamp = t
            elif other_of is not None:
                target, clutch_flag, target_stamp = np.asarray(other_of(t), float), True, t
        if park_at is not None and abs(t - park_at) < 0.5 * DT:
            ctl.homing_request = True

        fresh = target_stamp >= 0.0 and (t - target_stamp) <= p["command_timeout"]
        dq = ctl.update(q, target, 0.0, clutch_flag, fresh)
        if not np.all(np.isfinite(dq)):
            peak["nan"] = True
            break
        q_d = q_d + dq * DT
        q_lag = q_lag + (q_d - q_lag) * min(1.0, DT / plant_lag) if plant_lag > 0.0 else q_d.copy()
        q = q_lag
        if push_of is not None:
            shove = np.asarray(push_of(t), float)
            if np.any(shove != 0.0):
                q, residual = pushed(q_lag, tip, ctl.p_trocar, shove, push_offset)
                push_offset = q - q_lag
                if residual > 1e-5:
                    raise RuntimeError(f"t={t:.3f}: the pushed pose is out of the arm's reach "
                                       f"({residual * 1e3:.2f} mm short); the scenario is asking "
                                       f"for a shove the arm cannot be given")

        d = ctl.d
        peak["ticks"] += 1
        peak["acc"] = max(peak["acc"], d["acc"])
        peak["jerk"] = max(peak["jerk"], d["jerk"])
        peak["wanted_acc"] = max(peak["wanted_acc"], d["wanted_acc"])
        peak["limited"] += int(d["limited"])
        peak["envelope"] += int(d["envelope_scale"] < 1.0)
        if k % log_every == 0:
            T = d["T"]
            r = T[:3, 3] - ctl.p_trocar
            shaft = -T[:3, 2]
            log["t"].append(t)
            log["tip"].append(T[:3, 3].copy())
            log["q"].append(q.copy())
            log["q_d"].append(q_d.copy())
            log["target"].append(target.copy())
            log["pressed"].append(clutch_flag)
            log["rcm"].append(np.linalg.norm(r - (r @ shaft) * shaft))
            log["sigma_min"].append(d["sigma_min"])
            log["dq_null"].append(d["dq_null"])
            log["off_null"].append(d["off_null"])
            log["governor"].append(d["governor"])
            log["homing"].append(ctl.homing)
            log["engaged"].append(ctl.engaged)
            log["dq"].append(dq.copy())
    out = {k: np.asarray(v) for k, v in log.items()}
    out["peak"] = peak
    out["let_go"] = tel.let_go
    out["home_tip"] = ctl.home_tip
    out["p_trocar"] = ctl.p_trocar
    return out


# =============================================================================
# measures
# =============================================================================
def released_intervals(out, settle=SETTLE):
    """(t_release, t_press, drift from release, drift after the settle window,
    joint travel after the settle window) for each stretch with the clutch off."""
    t, pressed, tip, q = out["t"], out["pressed"].astype(bool), out["tip"], out["q"]
    rows = []
    edges = np.flatnonzero(np.diff(pressed.astype(int)))
    starts = [i + 1 for i in edges if pressed[i] and not pressed[i + 1]]
    for a in starts:
        later = [i + 1 for i in edges if i + 1 > a and pressed[i + 1]]
        b = later[0] if later else len(t) - 1
        if t[b] - t[a] < 0.05:
            continue
        s = min(np.searchsorted(t, t[a] + settle), b)
        after = np.linalg.norm(tip[s:b + 1] - tip[s], axis=1).max() if b > s else 0.0
        travel = np.abs(q[s:b + 1] - q[s]).max() if b > s else 0.0
        rows.append((t[a], t[b], float(np.linalg.norm(tip[b] - tip[a])), float(after), float(travel)))
    return rows


def summary(out, settle=SETTLE):
    pressed = out["pressed"].astype(bool)
    error = np.linalg.norm(out["tip"] - out["target"], axis=1)
    rel = released_intervals(out, settle)
    peak = out["peak"]
    held = pressed & ~out["homing"].astype(bool)
    return dict(
        releases=len(rel),
        drift_release_mm=max((r[2] for r in rel), default=0.0) * 1e3,
        drift_settled_mm=max((r[3] for r in rel), default=0.0) * 1e3,
        travel_settled_rad=max((r[4] for r in rel), default=0.0),
        held_err_mean_mm=float(error[held].mean() * 1e3) if held.any() else 0.0,
        held_err_max_mm=float(error[held].max() * 1e3) if held.any() else 0.0,
        rcm_max_mm=float(out["rcm"].max() * 1e3),
        rcm_held_max_mm=float(out["rcm"][held].max() * 1e3) if held.any() else 0.0,
        sigma_min=float(out["sigma_min"].min()),
        sigma_min_p5=float(np.percentile(out["sigma_min"], 5)),
        margin_min_rad=float(np.minimum(out["q"] - fr3.Q_LOWER, fr3.Q_UPPER - out["q"]).min()),
        governor_pct=float(100.0 * np.mean(out["governor"] < 1.0)),
        governor_min=float(out["governor"].min()),
        off_null_max=float(out["off_null"].max()),
        acc_max=peak["acc"], jerk_max=peak["jerk"], wanted_acc_max=peak["wanted_acc"],
        limited_pct=100.0 * peak["limited"] / max(peak["ticks"], 1),
        envelope_pct=100.0 * peak["envelope"] / max(peak["ticks"], 1),
        let_go=len(out["let_go"]), nan=peak["nan"],
        min_margin=float(fr3.joint_margins(out["q"][-1]).min()),
    )


# =============================================================================
# hand motion
# =============================================================================
def _turn(a, b):
    """The smallest rotation taking unit vector a onto unit vector b."""
    axis = np.cross(a, b)
    sine, cosine = np.linalg.norm(axis), float(a @ b)
    if sine < 1e-12:
        return np.eye(3)
    k = axis / sine
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + sine * K + (1.0 - cosine) * (K @ K)


def comfortable_points(arm, count, seed, depth=(0.100, 0.185), cone_deg=10.0, sigma_floor=0.07,
                       margin_floor=0.5):
    """Tip positions the arm can serve without being pushed against the edge of
    its reach, as offsets from the activation tip.

    Drawn in trocar coordinates over what the recorded sessions cover (depth
    95-188 mm, the shaft within about 10 deg of its mean direction) and kept only
    where the arm, solved from the activation posture, has sigma_min above
    `sigma_floor` and every joint `margin_floor` from a stop -- at the point and
    half way to it from the previous one. Both arms were activated ~0.77 m out,
    close to where the arm runs out of reach, and a stroke drawn blindly in a box
    there walks it straight through the stretched-out singularity: that is the
    reach limit (HANDOFF 7), a different subject from this file's.
    """
    rng = np.random.default_rng(seed)
    tip = fr3.f_t_ee()
    q0 = ACTIVATION[arm]
    T0 = fr3.fk(q0, tip)
    p_trocar = (T0 @ np.array([0.0, 0.0, BASE["trocar_depth"], 1.0]))[:3]
    axis = -T0[:3, 2]
    side = T0[:3, 0]

    def served(point, seed_q):
        direction = (point - p_trocar) / np.linalg.norm(point - p_trocar)
        target = np.eye(4)
        target[:3, :3] = _turn(axis, direction) @ T0[:3, :3]
        target[:3, 3] = point
        q = fr3.ik(target, seed_q, tip, iterations=400, tolerance=1e-7)
        if np.linalg.norm(fr3.fk(q, tip)[:3, 3] - point) > 1e-4:
            return None
        sigma = np.linalg.svd(fr3.zero_jacobian(q, tip), compute_uv=False)[5]
        return q if sigma >= sigma_floor and fr3.joint_margins(q).min() >= margin_floor else None

    points, tried = [], 0
    previous, q_previous = T0[:3, 3].copy(), q0
    while len(points) < count and tried < 400 * count:
        tried += 1
        angle = np.radians(cone_deg) * np.sqrt(rng.uniform())
        direction = _rotate(axis, rng.uniform(0.0, 2.0 * np.pi), _rotate(np.cross(axis, side), angle, axis))
        point = p_trocar + rng.uniform(*depth) * direction
        q = served(point, q_previous)
        if q is None or served(0.5 * (point + previous), q_previous) is None:
            continue
        points.append(point - T0[:3, 3])
        previous, q_previous = point, q
    if len(points) < count:
        raise RuntimeError(f"{arm}: only {len(points)} comfortable points in {tried} draws")
    return points, len(points) / tried


def ratchet(arm, seed, duration, speed=0.030, releases=(0.2, 0.4, 0.8, 1.5, 3.0, 6.0, 9.0)):
    """A session of strokes: press, move, release, wait. Returns pressed_of, pen_of.

    Strokes run between `comfortable_points`, minimum-jerk, peaking under `speed`
    (the recorded sessions' p99 tip speed is 13-35 mm/s). The pen stays put while
    released; where it is does not matter then.
    """
    rng = np.random.default_rng(seed + 1000)
    points, _rate = comfortable_points(arm, 40, seed)
    t = 0.5
    here = np.zeros(3)
    segments = []                       # (t0, t1, p0, p1, t_release) while pressed
    for there in points:
        if t > duration - 1.0:
            break
        length = np.linalg.norm(there - here)
        # min-jerk peaks at 1.875x the mean, so this keeps the peak under `speed`
        move = max(0.6, 1.875 * length / speed) * rng.uniform(1.0, 1.6)
        dwell = rng.uniform(0.0, 0.5)   # hand still, clutch still held
        segments.append((t, t + move, here.copy(), there.copy(), t + move + dwell))
        t += move + dwell + rng.choice(releases)
        here = there

    def pressed_of(now):
        return any(a <= now < e for a, _b, _p0, _p1, e in segments)

    def pen_of(now):
        last = np.zeros(3)
        for a, b, p0, p1, _e in segments:
            if now < a:
                return last
            if now < b:
                s = (now - a) / (b - a)
                return p0 + (p1 - p0) * (10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5)
            last = p1
        return last

    return pressed_of, pen_of


def tool_axes(q, tip):
    """(across, across, along the shaft into the body) at posture q, base frame."""
    T = fr3.fk(q, tip)
    return T[:3, 0].copy(), T[:3, 1].copy(), -T[:3, 2].copy()


# =============================================================================
# scenarios -- each returns (rows, checks)
# =============================================================================
def start_posture(arm):
    return ACTIVATION[arm].copy()


def sc_ratchet(arm, config, plant_lag=0.0, seed=7, duration=60.0):
    q0 = start_posture(arm)
    pressed_of, pen_of = ratchet(arm, seed, duration)
    out = run(arm, config, q0, duration, pressed_of, pen_of, plant_lag=plant_lag)
    s = summary(out)
    s["held_pct"] = float(100.0 * out["pressed"].mean())
    return s


def sc_taps(arm, config):
    """Clutch tapped at 4 Hz for 10 s while the hand creeps across at 5 mm/s."""
    q0 = start_posture(arm)
    lat1, _lat2, _along = tool_axes(q0, fr3.f_t_ee())
    out = run(arm, config, q0, 14.0, lambda t: 1.0 < t < 11.0 and (t % 0.25) < 0.125,
              lambda t: lat1 * 0.005 * min(max(t - 1.0, 0.0), 10.0))
    s = summary(out)
    tail = out["t"] > 11.0 + SETTLE + 0.1          # after the last release has settled
    s["tail_drift_mm"] = float(np.linalg.norm(out["tip"][tail] - out["tip"][tail][0], axis=1).max() * 1e3)
    return s


def sc_fast_release(arm, config):
    """Let go in the middle of a stroke at the 5 cm/s speed limit."""
    q0 = start_posture(arm)
    _lat1, lat2, along = tool_axes(q0, fr3.f_t_ee())
    direction = (lat2 + along) / np.sqrt(2.0)
    out = run(arm, config, q0, 8.0, lambda t: 0.5 < t < 1.5,
              lambda t: direction * 0.08 * min(max(t - 0.5, 0.0), 1.0))
    t, tip = out["t"], out["tip"]
    k_rel = np.searchsorted(t, 1.5)
    k_set = np.searchsorted(t, 1.5 + SETTLE)
    speed = np.linalg.norm(np.gradient(tip, t, axis=0), axis=1)
    s = summary(out)
    s["speed_at_release_mm_s"] = float(speed[k_rel] * 1e3)
    s["coast_mm"] = float(np.linalg.norm(tip[-1] - tip[k_rel]) * 1e3)
    # After the hold freezes: does the tip get pulled anywhere?
    s["after_freeze_mm"] = float(np.linalg.norm(tip[k_set:] - tip[k_set], axis=1).max() * 1e3)
    path = np.linalg.norm(np.diff(tip[k_rel:], axis=0), axis=1).sum()
    s["path_over_net"] = float(path / max(np.linalg.norm(tip[-1] - tip[k_rel]), 1e-9))
    return s


def sc_park(arm, config, homing_heard=True, button_down=False, teleop_over=None):
    """The documented shutdown: park_arms.py calls return_home with the teleop up.

    A stroke takes the tool 45 mm from where it was activated, the clutch is
    released, the hold freezes, and then the controller is told to go home. What
    matters is what the arm does once it is home and listens to the teleop again.
    """
    q0 = start_posture(arm)
    lat1, _lat2, along = tool_axes(q0, fr3.f_t_ee())
    goal = 0.030 * lat1 + 0.035 * along

    def pressed_of(t):
        return 0.5 < t < 3.5 or (button_down and t > 6.0)

    def pen_of(t):
        s = min(max((t - 0.5) / 2.5, 0.0), 1.0)
        base = goal * (10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5)
        if button_down and t > 6.0:        # the hand keeps moving during the return
            base = base + lat1 * 0.004 * min(t - 6.0, 6.0)
        return base

    out = run(arm, config, q0, 40.0, pressed_of, pen_of, park_at=5.5, homing_heard=homing_heard,
              teleop_over=teleop_over)
    t, tip, homing = out["t"], out["tip"], out["homing"].astype(bool)
    s = summary(out)
    if not homing.any():
        s.update(homing_s=0.0, away_before_mm=0.0, back_out_mm=float("nan"), final_from_home_mm=float("nan"))
        return s
    k_end = np.flatnonzero(homing)[-1] + 1
    k_end = min(k_end, len(t) - 1)
    home = out["home_tip"]
    k_park = np.searchsorted(t, 5.5)
    s["homing_s"] = float(t[k_end] - 5.5)
    s["away_before_mm"] = float(np.linalg.norm(tip[k_park] - home) * 1e3)
    s["at_arrival_mm"] = float(np.linalg.norm(tip[k_end] - home) * 1e3)
    window = (t >= t[k_end]) & (t <= t[k_end] + 8.0)
    if button_down:
        # the hand goes on moving after the return, so the tool rightly follows it;
        # what must not happen is a JUMP: the 0.6 s after arrival is the measure
        window = (t >= t[k_end]) & (t <= t[k_end] + 0.6)
    s["back_out_mm"] = float(np.linalg.norm(tip[window] - tip[k_end], axis=1).max() * 1e3)
    s["final_from_home_mm"] = float(np.linalg.norm(tip[window][-1] - home) * 1e3)
    return s


def sc_push(arm, config, size):
    """Somebody shoves the tool sideways by `size` m while it is being held, clutch
    released: up over 0.3 s, there for 4 s, gone over 0.3 s.

    The tool is first taken 60 mm deeper, to the 160 mm the recorded sessions
    work at. At the 100 mm of activation the flange swings four times as far as
    the tip, and a 10 mm shove there is out of the right arm's reach on every side.
    """
    q0 = start_posture(arm)
    _lat1, _lat2, along = tool_axes(q0, fr3.f_t_ee())
    side = roomy_side(arm, 1.2 * size, 0.060)

    def pen_of(t):
        ramp = min(max((t - 0.5) / 2.5, 0.0), 1.0)
        return along * 0.060 * (10 * ramp ** 3 - 15 * ramp ** 4 + 6 * ramp ** 5)

    def push_of(t):
        ramp = min(max((t - 5.0) / 0.3, 0.0), 1.0) - min(max((t - 9.3) / 0.3, 0.0), 1.0)
        return side * size * ramp

    out = run(arm, config, q0, 14.0, lambda t: 0.5 < t < 3.2, pen_of, push_of=push_of)
    t, tip = out["t"], out["tip"]
    tipless = fr3.f_t_ee()
    commanded = np.array([fr3.fk(qd, tipless)[:3, 3] for qd in out["q_d"]])   # where the ROBOT put it
    k0 = np.searchsorted(t, 4.9)
    during = (t > 5.4) & (t < 9.2)
    s = summary(out)
    s["displaced_mm"] = float(np.linalg.norm(tip[during] - tip[k0], axis=1).max() * 1e3)
    s["robot_moved_mm"] = float(np.linalg.norm(commanded - commanded[k0], axis=1)[t > 4.9].max() * 1e3)
    s["end_from_start_mm"] = float(np.linalg.norm(tip[-1] - tip[k0]) * 1e3)
    k1 = np.searchsorted(t, 9.0)
    s["held_back_mm"] = float(np.linalg.norm(tip[k1] - tip[k0]) * 1e3)
    # the 4 s the shove stays on: is the tip going back and forth under it?
    steady = (t > 6.5) & (t < 9.2)
    s["ripple_mm"] = float(np.linalg.norm(tip[steady] - tip[steady].mean(axis=0), axis=1).max() * 1e3)
    return s


def sc_blocked(arm, config):
    """Another node takes the arm (this one sees it on its topic and stops
    publishing), moves the tool 20 mm deeper and leaves. When this node drives
    again the tool is not where it was being held: the old point must not pull."""
    tip = fr3.f_t_ee()
    q0 = start_posture(arm)
    lat1, _lat2, along = tool_axes(q0, tip)
    start = fr3.fk(q0, tip)[:3, 3]
    nudge = lat1 * 0.004 * 0.7              # where this node's own stroke leaves the tool

    def other_of(t):
        ramp = min(max((t - 3.5) / 2.0, 0.0), 1.0)
        return start + nudge + along * 0.020 * (10 * ramp ** 3 - 15 * ramp ** 4 + 6 * ramp ** 5)

    out = run(arm, config, q0, 12.0, lambda t: 0.5 < t < 1.2,
              lambda t: lat1 * 0.004 * min(max(t - 0.5, 0.0), 0.7),
              blocked_of=lambda t: 3.0 < t < 7.0, other_of=other_of)
    t, tip_path = out["t"], out["tip"]
    k = np.searchsorted(t, 7.05)
    s = summary(out)
    s["moved_while_away_mm"] = float(np.linalg.norm(tip_path[k] - tip_path[np.searchsorted(t, 2.9)]) * 1e3)
    s["after_unblock_mm"] = float(np.linalg.norm(tip_path[k:] - tip_path[k], axis=1).max() * 1e3)
    return s


def sc_stretched(arm, config):
    """Work at the far end of the reach: 85 mm deeper than at activation and
    45 mm across, where sigma_min is at its lowest, then let go."""
    q0 = start_posture(arm)
    lat1, lat2, along = tool_axes(q0, fr3.f_t_ee())
    out_pt = 0.085 * along + 0.045 * lat1

    def pen_of(t):
        s = min(max((t - 0.5) / 5.0, 0.0), 1.0)
        base = out_pt * (10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5)
        # a 15 mm circle out there, 0.2 Hz
        if t > 5.5:
            base = base + 0.015 * (lat1 * (np.cos(2 * np.pi * 0.2 * (t - 5.5)) - 1.0)
                                   + lat2 * np.sin(2 * np.pi * 0.2 * (t - 5.5)))
        return base

    out = run(arm, config, q0, 26.0, lambda t: 0.5 < t < 16.0, pen_of)
    return summary(out)


def sc_hold_still(arm, config):
    """Clutch HELD, hand still, posture far from its optimum: the posture term has
    a long way to go and the tip is supposed not to notice."""
    tip = fr3.f_t_ee()
    q0 = start_posture(arm)
    # walk 0.5 rad along the self-motion manifold, away from where the cost wants it
    p = dict(BASE)
    p.update(ARM[arm])
    target = fr3.fk(q0, tip)
    null0 = np.linalg.svd(fr3.zero_jacobian(q0, tip))[2][6]
    sign = 1.0 if null0 @ posture_gradient(q0, tip, p) > 0 else -1.0     # uphill
    q = q0.copy()
    for i in range(250):
        null = np.linalg.svd(fr3.zero_jacobian(q, tip))[2][6]
        if null @ null0 < 0:
            null = -null
        null0 = null
        q = q + 0.002 * sign * null
        if i % 10 == 0:
            q = fr3.ik(target, q, tip, iterations=5, tolerance=1e-10)
    q = fr3.ik(target, q, tip, iterations=50, tolerance=1e-10)
    out = run(arm, config, q, 14.0, lambda t: 0.5 < t < 12.0, lambda t: np.zeros(3))
    s = summary(out)
    held = out["pressed"].astype(bool)
    s["tip_wander_mm"] = float(np.linalg.norm(out["tip"][held] - out["tip"][held][0], axis=1).max() * 1e3)
    s["joint_travel_rad"] = float(np.abs(out["q"][-1] - out["q"][0]).max())
    return s


def sc_recorded(arm, config):
    """Replay the right arm's recorded stretch of 2026-11-19: the clutch log as it
    was, the recorded tip path as the hand's motion while the clutch was held."""
    if not os.path.exists(RECORDING):
        return None
    z = np.load(RECORDING, allow_pickle=True)
    t = z["right_t"] - z["right_t"][0]
    P = z["right_T_world_tip"][:, :3, 3]
    T0, T1 = 33.5, 51.2
    tip = fr3.f_t_ee()
    p = dict(BASE)
    p.update(ARM["right"])
    k0 = np.searchsorted(t, T0)
    q0 = fr3.ik(z["right_T_world_tip"][k0], ACTIVATION["right"], tip, iterations=3000, tolerance=1e-9)
    q0 = optimise_posture(q0, tip, p)

    def pressed_of(ts):
        held = False
        for when, state in RECORDED_CLUTCH:
            if when <= ts + T0:
                held = state
        return held

    def pen_of(ts):
        return P[min(np.searchsorted(t, ts + T0), len(t) - 1)]

    out = run("right", config, q0, T1 - T0, pressed_of, pen_of, p_trocar=z["right_p_trocar"])
    ts = out["t"] + T0
    a, b = np.searchsorted(ts, 42.12), np.searchsorted(ts, 51.0)
    ra, rb = np.searchsorted(t, 42.12), np.searchsorted(t, 51.0)
    s = summary(out)
    s["event_drift_mm"] = float(np.linalg.norm(out["tip"][b] - out["tip"][a]) * 1e3)
    s["event_vector_mm"] = np.round((out["tip"][b] - out["tip"][a]) * 1e3, 1).tolist()
    s["recorded_drift_mm"] = float(np.linalg.norm(P[rb] - P[ra]) * 1e3)
    s["recorded_vector_mm"] = np.round((P[rb] - P[ra]) * 1e3, 1).tolist()
    s["event_joint_travel_rad"] = float(np.abs(out["q"][b] - out["q"][a]).max())
    # speed profile, model against recording, every 0.5 s through the event
    marks = np.arange(42.5, 48.6, 0.5)
    sim_d = [np.linalg.norm(out["tip"][np.searchsorted(ts, m)] - out["tip"][a]) * 1e3 for m in marks]
    rec_d = [np.linalg.norm(P[np.searchsorted(t, m)] - P[ra]) * 1e3 for m in marks]
    s["profile_rms_mm"] = float(np.sqrt(np.mean((np.array(sim_d) - np.array(rec_d)) ** 2)))
    return s


# =============================================================================
# what has to hold
# =============================================================================
# Checks are (key, comparison, limit, why) and apply to AFTER.
SMOOTH = [("nan", "==", False, "no non-finite command"),
          ("acc_max", "<=", 8.0 + 1e-6, "inside max_joint_acceleration"),
          ("jerk_max", "<=", 4000.0 + 1e-3, "inside max_joint_jerk")]
STAYS = [("drift_settled_mm", "<=", 0.3, "tip stays where it stopped, clutch released"),
         ("travel_settled_rad", "<=", 0.02, "arm does not re-posture with the clutch released")]
NO_LET_GO = [("let_go", "==", 0, "the hold never lets go in ordinary use")]

SCENARIOS = {}


def scenario(name, function, kwargs, checks, same_motion=True):
    """same_motion: BEFORE and AFTER are asked for the same tool motion, so AFTER
    is also held to "not worse than BEFORE" on tracking and smoothness."""
    SCENARIOS[name] = dict(function=function, kwargs=kwargs, checks=checks, same_motion=same_motion)


for _arm in ("right", "left"):
    scenario(f"ratchet_{_arm}", sc_ratchet, dict(arm=_arm), STAYS + SMOOTH + NO_LET_GO + [
        ("rcm_max_mm", "<=", 1.5, "shaft stays on the trocar")])
    scenario(f"ratchet_{_arm}_lag30ms", sc_ratchet, dict(arm=_arm, plant_lag=0.030),
             STAYS + SMOOTH + NO_LET_GO)
    scenario(f"ratchet_{_arm}_seed2", sc_ratchet, dict(arm=_arm, seed=23), STAYS + SMOOTH + NO_LET_GO)
    scenario(f"taps_{_arm}", sc_taps, dict(arm=_arm), SMOOTH + NO_LET_GO + [
        ("tail_drift_mm", "<=", 0.3, "still after a burst of taps")])
    scenario(f"fast_release_{_arm}", sc_fast_release, dict(arm=_arm), SMOOTH + NO_LET_GO + [
        ("after_freeze_mm", "<=", 0.3, "freezing the target moves nothing"),
        ("path_over_net", "<=", 1.05, "the stop is a straight coast, no pull-back")])
    scenario(f"stretched_{_arm}", sc_stretched, dict(arm=_arm), STAYS + SMOOTH + NO_LET_GO)
    scenario(f"hold_still_{_arm}", sc_hold_still, dict(arm=_arm), SMOOTH + [
        ("tip_wander_mm", "<=", 0.2, "posture motion does not move the tip, clutch held"),
        ("rcm_held_max_mm", "<=", 0.1, "nor the shaft off the trocar")])
    scenario(f"park_{_arm}", sc_park, dict(arm=_arm), SMOOTH + [
        ("back_out_mm", "<=", 1.0, "home stays home after the return"),
        ("final_from_home_mm", "<=", 3.0, "ends at the activation pose")], same_motion=False)
    scenario(f"park_unheard_{_arm}", sc_park, dict(arm=_arm, homing_heard=False), SMOOTH + [
        ("back_out_mm", "<=", 6.0, "without ~/homing_active the pull-back is bounded by the hold radius")],
             same_motion=False)
    scenario(f"park_button_down_{_arm}", sc_park, dict(arm=_arm, button_down=True), SMOOTH + [
        ("back_out_mm", "<=", 4.0, "a button held through the return anchors afresh, no jump")],
             same_motion=False)
    scenario(f"push_small_{_arm}", sc_push, dict(arm=_arm, size=0.002), SMOOTH + NO_LET_GO + [
        ("held_back_mm", "<=", 0.3, "a 2 mm shove is held against: the tip is brought back"),
        ("ripple_mm", "<=", 0.1, "and sits still under it, no hunting"),
        ("end_from_start_mm", "<=", 0.3, "ends where it was held")], same_motion=False)
    scenario(f"push_large_{_arm}", sc_push, dict(arm=_arm, size=0.010), SMOOTH + [
        ("let_go", ">=", 1, "a 10 mm displacement makes the hold let go"),
        ("robot_moved_mm", "<=", 8.0, "the robot goes no further against it than about the hold radius")],
             same_motion=False)
    scenario(f"blocked_{_arm}", sc_blocked, dict(arm=_arm), SMOOTH + [
        ("after_unblock_mm", "<=", 0.5, "coming back from blocked, the old held point does not pull")],
             same_motion=False)
scenario("recorded_event", sc_recorded, dict(arm="right"), [
    ("event_drift_mm", "<=", 1.0, "the recorded 32 mm event does not happen"),
    ("event_joint_travel_rad", "<=", 0.02, "and the arm stays as it was left")])

# AFTER must not be worse than BEFORE on these, beyond (absolute, relative) slack.
NOT_WORSE = [("held_err_mean_mm", 0.05, 0.03), ("rcm_held_max_mm", 0.05, 0.10),
             ("acc_max", 0.3, 0.10), ("limited_pct", 0.2, 0.0), ("envelope_pct", 0.2, 0.0)]

SHOW = ["drift_release_mm", "drift_settled_mm", "travel_settled_rad", "held_err_mean_mm",
        "rcm_held_max_mm", "rcm_max_mm", "sigma_min", "sigma_min_p5", "margin_min_rad", "governor_pct",
        "acc_max", "jerk_max", "limited_pct", "let_go"]
HIDE = ("releases", "governor_min", "off_null_max", "wanted_acc_max", "envelope_pct", "min_margin",
        "held_err_max_mm", "nan")


def _job(task):
    name, config = task
    entry = SCENARIOS[name]
    started = time.time()
    try:
        result = entry["function"](config=config, **entry["kwargs"])
    except RuntimeError as error:       # a scenario the arm cannot be put through
        result = dict(error=str(error))
    return name, config, result, time.time() - started


def compare(value, op, limit):
    return {"<=": value <= limit, ">=": value >= limit, "==": value == limit}[op]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--only", nargs="*", default=None, help="scenario names, or prefixes of them")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--jobs", type=int, default=6)
    args = ap.parse_args()
    names = list(SCENARIOS)
    if args.only:
        names = [n for n in names if any(n.startswith(o) for o in args.only)]
    if args.list:
        print("\n".join(names))
        return 0
    tasks = [(n, c) for n in names for c in COLUMNS]
    print(f"{len(tasks)} runs on {args.jobs} processes; StationHold from "
          f"{os.path.relpath(TELEOP, HERE)}")
    results = {}
    with multiprocessing.Pool(args.jobs) as pool:
        for name, config, result, took in pool.imap_unordered(_job, tasks):
            results[(name, config)] = result
            print(f"  done {name:28s} {config:8s} {took:5.0f} s", flush=True)

    failures = 0
    for name in names:
        before, after = results[(name, "BEFORE")], results[(name, "AFTER")]
        cells = [results[(name, c)] for c in COLUMNS]
        print("\n" + "=" * 96)
        print(name)
        if after is None:
            print("  skipped: the recording is not on this machine")
            continue
        for column, cell in zip(COLUMNS, cells):
            if "error" in cell:
                print(f"  {column} did not run: {cell['error']}")
        if "error" in after:
            failures += 1
            print("  FAIL  AFTER could not be run")
            continue
        extra = [k for k in after if k not in SHOW and k not in HIDE
                 and not isinstance(after[k], (list, bool))]
        print(f"  {'':26s} " + " ".join(f"{c:>12s}" for c in COLUMNS))
        for key in SHOW + extra:
            if key in after:
                print(f"  {key:26s} " + " ".join(f"{cell[key]:12.3f}" if key in cell else f"{'-':>12s}"
                                                 for cell in cells))
        for key in after:
            if isinstance(after[key], list):
                print(f"  {key:26s} " + "  ".join(f"{c} {cell.get(key, '-')}" for c, cell in zip(COLUMNS, cells)))
        entry = SCENARIOS[name]
        for key, op, limit, why in entry["checks"]:
            ok = compare(after[key], op, limit)
            failures += not ok
            shown = f"{after[key]}" if isinstance(after[key], bool) else f"{after[key]:.3f} {op} {limit:g}"
            print(f"  {'PASS' if ok else 'FAIL'}  {key} = {shown}   ({why})")
        if entry["same_motion"] and "error" not in before:
            for key, absolute, relative in NOT_WORSE:
                ok = after[key] <= before[key] * (1.0 + relative) + absolute
                failures += not ok
                print(f"  {'PASS' if ok else 'FAIL'}  {key}: {after[key]:.3f} against {before[key]:.3f} "
                      f"before   (not worse than before)")
    print("\n" + ("ALL CHECKS PASS" if failures == 0 else f"{failures} CHECK(S) FAILED"))
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
