"""coord_sim.py  -  상위 제어기(coordinator.py)를 가짜 FR3 + 가짜 손목으로 닫힌 고리로 돌린다

    /usr/bin/python3 coord_sim.py               점검 + 시나리오 전부, 표로 요약
    /usr/bin/python3 coord_sim.py --selftest    점검만 (부호, 기하, FR3 모델 지연, 외부 목표 추종 / 정지)
    /usr/bin/python3 coord_sim.py --csv out.csv 시나리오 표를 CSV 로도

ROS, 서보, 펜 없이 돈다. 실기 전에 분담 설정(--rot-center, 롤 넘김)이 무엇을 바꾸는지 숫자로 본다.

가짜 FR3 (1 kHz): laparo_joint_velocity_controller 의 태스크 층을 옮긴 것
    위치  v = Kp(p* - p), 제동 제약, |v| <= 0.05 m/s, 1차 필터 0.1 s, 가속도 0.25 m/s²
    RCM   셰프트는 늘 트로카를 지난다 (완벽한 RCM, 자세는 평행 이동)
    롤    roll_command 누적각을 셰프트 둘레로 옮긴 기준을 따라간다 (게인 6, 1.8 rad/s, 3.5 rad/s²)
    J7    셰프트 둘레 롤 = J7 (J7_PER_ROLL)
    --selftest 가 사인 스윕으로 이 모델의 L / T 를 재서 실측(오른팔 80.5 / 210 ms)과 비교한다.
가짜 손목: 창 50 Hz 가 상위 제어기 명령을 집어 resolve -> 가장 많이 도는 모터 800 step/s 직선 궤적
    -> 서보 지연 30 ms (집게 채널 실측 25~29 ms).

표의 뜻
    집게끝 경로   집게 끝이 움직인 길이. FR3 몫 = 팁 이동 + 셰프트 기울기로 생긴 것, 손목 몫 = 손목 각으로 생긴 것
                  (둘이 반대로 움직이면 각자 경로는 늘고 합은 안 는다 - 롤 넘김이 그렇다)
    자세 경로     집게 자세가 돈 각도. FR3 몫 / 손목 몫 같은 뜻
    위치/자세 오차 손이 정한 목표를 가장 잘 맞는 지연만큼 늦춘 것과의 RMS. 지연이 둘 다 비슷하면 '같이 늦다'
"""
from __future__ import annotations

import argparse
import csv
import math
import sys
from collections import deque
from dataclasses import replace

import numpy as np

import coordinator as co
import fr3_endowrist as fe
import new_axis_slider as base
from fr3_endowrist import Rot, tip_angles, tip_rot
from new_axis_slider import AXES, motor_deg, resolve

DT = 0.001          # FR3 제어 주기
TICK = 0.005        # 상위 제어기 (노드 200 Hz)
GUI = 0.020         # 손목 창 50 Hz
SERVO_DELAY = 0.030
HOME_J7 = -2.138    # 오른팔 시작 자세 J7 (LAPARO_CONTROL_HANDOFF.md)


def rotvec(v) -> np.ndarray:
    return Rot.from_rotvec(np.asarray(v, dtype=float)).m


def rot_between(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """a 를 b 로 보내는 최소 회전 (평행 이동)."""
    c = np.cross(a, b)
    s = np.linalg.norm(c)
    if s < 1e-12:
        return np.eye(3)
    return rotvec(c / s * math.atan2(s, float(np.dot(a, b))))


def ang_deg(R: np.ndarray) -> float:
    return math.degrees(float(np.linalg.norm(Rot(R).as_rotvec())))


# ---- 가짜 FR3 -----------------------------------------------------------------
class Fr3Sim:
    KP, VMAX, AMAX, SMOOTH, BRAKE_LAG = 6.0, 0.05, 0.25, 0.1, 0.1
    KROLL, WRMAX, ARMAX = 6.0, 1.8, 3.5

    def __init__(self, p0: np.ndarray, R0: np.ndarray, j7: float = HOME_J7, depth: float = 0.15):
        self.p, self.R = p0.astype(float).copy(), R0.astype(float).copy()
        self.p_rcm = self.p + depth * self.R[:, 2]        # 팁 + 15 cm, 플랜지 쪽 (이번 세션 trocar_depth)
        self.v = np.zeros(3)
        self.w = 0.0
        self.j7 = j7
        self.target, self.twist, self.hold = self.p.copy(), 0.0, False
        self.ref = None
        self.twist_prev = 0.0

    def command(self, p: np.ndarray, twist: float, hold: bool) -> None:
        self.target, self.twist, self.hold = p.copy(), twist, hold

    def _roll_error(self, shaft: np.ndarray) -> float:
        actual = self.R[:, 0] - self.R[:, 0].dot(shaft) * shaft
        actual /= np.linalg.norm(actual)
        if not self.hold or self.ref is None:
            self.ref, self.twist_prev = actual, self.twist
            return 0.0
        ref = self.ref - self.ref.dot(shaft) * shaft
        ref /= np.linalg.norm(ref)
        inc, self.twist_prev = self.twist - self.twist_prev, self.twist
        ref = rotvec(shaft * inc) @ ref
        ref -= ref.dot(shaft) * shaft
        self.ref = ref / np.linalg.norm(ref)
        return math.atan2(float(np.cross(actual, self.ref).dot(shaft)), float(actual.dot(self.ref)))

    def step(self) -> None:
        e = self.target - self.p
        en = float(np.linalg.norm(e))
        v = self.KP * e
        lag = self.SMOOTH + self.BRAKE_LAG
        brake = -self.AMAX * lag + math.sqrt((self.AMAX * lag) ** 2 + 2.0 * self.AMAX * en)
        vn = float(np.linalg.norm(v))
        if vn > brake and vn > 1e-12:
            v *= brake / vn
        vn = float(np.linalg.norm(v))
        if vn > self.VMAX:
            v *= self.VMAX / vn
        a = min(1.0, DT / self.SMOOTH)
        dv = a * (v - self.v)
        n = float(np.linalg.norm(dv))
        if n > self.AMAX * DT:
            dv *= self.AMAX * DT / n
        self.v += dv
        p_new = self.p + self.v * DT
        self.R = rot_between(-self.R[:, 2], (p_new - self.p_rcm) / np.linalg.norm(p_new - self.p_rcm)) @ self.R
        self.p = p_new

        shaft = -self.R[:, 2]
        err = self._roll_error(shaft)
        rate = self.KROLL * err
        brake = -self.ARMAX * self.SMOOTH + math.sqrt((self.ARMAX * self.SMOOTH) ** 2 + 2 * self.ARMAX * abs(err))
        rate = max(-brake, min(brake, rate))
        rate = max(-self.WRMAX, min(self.WRMAX, rate))
        sm = self.w + a * (rate - self.w)
        self.w += max(-self.ARMAX * DT, min(self.ARMAX * DT, sm - self.w))
        self.R = rotvec(shaft * self.w * DT) @ self.R
        self.j7 += co.J7_PER_ROLL * self.w * DT


# ---- 가짜 손목 ----------------------------------------------------------------
class WristSim:
    def __init__(self, q0: dict, step_s: float = fe.FOLLOW_STEP_S):
        self.req, self.goal, self.q = dict(q0), dict(q0), dict(q0)
        self.step_s = step_s
        self.hist: deque[tuple[float, dict]] = deque([(-1.0, dict(q0))])

    def gui_tick(self, cmd: dict | None) -> None:
        """창 한 틱: 명령을 req 로 받아 resolve -> goal (TeleopApp._pen_drive + App._update_goal)."""
        if cmd is not None:
            self.req = dict(cmd)
            self.goal, _ = resolve(self.req)

    def step(self, t: float, dt: float) -> None:
        e = [self.goal[a] - self.q[a] for a in AXES]
        far = max(abs(x) * base.STEP_PER_DEG for x in motor_deg(e))
        if far < 0.3:
            self.q = dict(self.goal)
        else:
            s = min(1.0, self.step_s * dt / far)
            for j, a in enumerate(AXES):
                self.q[a] += s * e[j]
        self.hist.append((t, dict(self.q)))
        while len(self.hist) > 2 and self.hist[1][0] <= t - SERVO_DELAY - 0.05:
            self.hist.popleft()

    def actual(self, t: float) -> dict:
        tt = t - SERVO_DELAY
        out = self.hist[0][1]
        for ts, q in self.hist:
            if ts > tt:
                break
            out = q
        return out


# ---- 펜 시나리오 (펜 좌표계, 누른 순간 펜 자세 = 단위) ---------------------------------
def _smooth(x: float) -> float:
    x = max(0.0, min(1.0, x))
    return x * x * (3.0 - 2.0 * x)


def scenario(name: str):
    """t -> (펜 위치 [m], 펜 자세, 앞 버튼, 뒤 버튼), 길이 [s]."""
    if name == "pitch_wave":            # 펜을 Pitch 로만 ±40도 0.5 Hz 흔든다 (위치는 그대로)
        def f(t):
            th = math.radians(40.0) * math.sin(2 * math.pi * 0.5 * max(0.0, t - 0.5))
            return np.zeros(3), fe._rx(math.degrees(th)), t > 0.2, False
        return f, 6.5
    if name == "roll_ratchet":          # 봉합처럼: 누르고 +150도 비틀고, 놓고 되돌리기 x2 (집게 롤 +300도)
        def f(t):
            k, u = divmod(t, 4.0)
            if k >= 2:
                return np.zeros(3), np.eye(3), False, False
            if u < 0.2:
                return np.zeros(3), np.eye(3), False, False
            if u < 2.6:                 # 누른 채 1.5 초에 +150도, 0.9 초 유지
                return np.zeros(3), fe._rz(150.0 * _smooth((u - 0.2) / 1.5)), True, False
            return np.zeros(3), fe._rz(150.0 * (1.0 - _smooth((u - 2.6) / 1.0))), False, False
        return f, 12.0
    if name == "circle":                # 자세 그대로 원 (펜 30 mm -> 집게 10 mm), 0.3 Hz
        def f(t):
            u = max(0.0, t - 0.5)
            r = 0.030 * _smooth(u / 1.0)
            ph = 2 * math.pi * 0.3 * u
            return np.array([r * math.cos(ph) - r, r * math.sin(ph), 0.0]), np.eye(3), t > 0.2, False
        return f, 8.0
    if name == "suture_arc":            # 바늘 걸기: 1.2 초에 롤 +120도 + Pitch 20도 + 옆으로 15 mm (펜)
        def f(t):
            s = _smooth((t - 0.5) / 1.2)
            R = fe._rz(120.0 * s) @ fe._rx(20.0 * s)
            return np.array([0.015 * s, 0.0, 0.0]), R, t > 0.2, False
        return f, 4.0
    raise ValueError(name)


SCENARIOS = ("pitch_wave", "roll_ratchet", "circle", "suture_arc")


# ---- 닫힌 고리 한 번 ------------------------------------------------------------
def start_pose() -> tuple[np.ndarray, np.ndarray]:
    """셰프트가 아래로 30도 기운 팁 (z 가 플랜지 쪽 = 위)."""
    R = fe._rx(150.0) @ fe._rz(20.0)
    return np.array([0.30, -0.43, 0.06]), R


class OmegaEst:
    """tip_pose 두 개의 차분 -> 팁 각속도 (세계), 1차 필터. 노드의 _on_tip 과 같은 계산."""

    def __init__(self, tau: float = 0.02):
        self.tau, self.R, self.t, self.w = tau, None, None, np.zeros(3)

    def update(self, t: float, R: np.ndarray) -> np.ndarray:
        if self.R is not None and t > self.t:
            dt = t - self.t
            raw = Rot(R @ self.R.T).as_rotvec() / dt
            self.w += min(1.0, dt / self.tau) * (raw - self.w)
        self.R, self.t = R.copy(), t
        return self.w.copy()


def run(name: str, geom: co.Geometry, split: co.Split, q0: dict | None = None,
        wrist_speed: float = fe.FOLLOW_STEP_S) -> dict:
    pen, T = scenario(name)
    p0, R0 = start_pose()
    fr3 = Fr3Sim(p0, R0)
    q0 = q0 or {"Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0, "Grip": 0.0}
    wrist = WristSim(q0, wrist_speed)
    coord = co.Coordinator(geom, replace(split, follow="hold"))   # 시나리오는 누르는 동안만 추종
    coord.enable(dict(q0))
    west = OmegaEst()
    rows = []
    cmd = None
    n_tick, n_gui = round(TICK / DT), round(GUI / DT)
    for k in range(int(T / DT)):
        t = k * DT
        if k % n_tick == 0:
            pos, Rp, front, back = pen(t)
            st = co.Fr3State(p=fr3.p.copy(), R=fr3.R.copy(), age=0.001, j7=fr3.j7, governor=1.0,
                             w=west.update(t, fr3.R), trocar=fr3.p_rcm)
            cmd = coord.step(t, pos, Rp, front, back, st, wrist.req, wrist_speed)
            fr3.command(cmd.p_cmd, cmd.roll_twist, cmd.roll_hold)
            qa = wrist.actual(t)
            W_act = geom.jaw(fr3.R, qa)
            p_jaw = fr3.p + geom.offset(W_act, fr3.R, 1.0)
            # 손(펜)이 정한 집게 끝 / 집게 자세 - 손목 한계나 속도로 깎기 전 (그래야 깎은 손해도 오차에 들어간다)
            p_tgt = None
            if coord.p_cp is not None and coord.W_pen is not None:
                p_tgt = coord.p_cp + (1.0 - split.rot_center) * geom.lever(coord.W_pen, fr3.R)
            rows.append(dict(t=t, p=fr3.p.copy(), R=fr3.R.copy(), q=dict(qa), W=W_act.m, p_jaw=p_jaw,
                             p_tgt=p_tgt, W_tgt=None if coord.W_pen is None else coord.W_pen.m,
                             clutch=cmd.clutch, j7=fr3.j7, req=cmd.info["req"], over=cmd.info["over"]))
        if k % n_gui == 0 and cmd is not None:
            wrist.gui_tick(cmd.wrist)
        wrist.step(t, DT)
        fr3.step()
    return summarize(name, rows, geom, split)


def summarize(name: str, rows: list[dict], geom: co.Geometry, split: co.Split) -> dict:
    path_f = path_w = path_j = 0.0
    rot_f = rot_w = rot_j = 0.0
    tip_travel = 0.0
    for a, b in zip(rows, rows[1:]):
        def jaw_tip(p, R, q):
            return p + geom.offset(geom.jaw(R, q), R, 1.0)
        j00 = jaw_tip(a["p"], a["R"], a["q"])
        j10 = jaw_tip(b["p"], b["R"], a["q"])
        j11 = jaw_tip(b["p"], b["R"], b["q"])
        path_f += float(np.linalg.norm(j10 - j00))
        path_w += float(np.linalg.norm(j11 - j10))
        path_j += float(np.linalg.norm(j11 - j00))
        tip_travel += float(np.linalg.norm(b["p"] - a["p"]))
        W00, W10, W11 = a["W"], geom.jaw(b["R"], a["q"]).m, b["W"]
        rot_f += ang_deg(W10 @ W00.T)
        rot_w += ang_deg(W11 @ W10.T)
        rot_j += ang_deg(W11 @ W00.T)

    # 손 목표를 d 만큼 늦춘 것과 비교 (가장 잘 맞는 d)
    idx = [i for i, r in enumerate(rows) if r["p_tgt"] is not None]
    best = {}
    for key in ("pos", "ori"):
        errs = []
        for d in range(0, 141):                          # 0 ~ 700 ms, 5 ms 간격
            e = []
            for i in idx:
                j = i - d
                if j < 0 or rows[j]["p_tgt"] is None:
                    continue
                if key == "pos":
                    e.append(float(np.linalg.norm(rows[i]["p_jaw"] - rows[j]["p_tgt"])) * 1e3)
                else:
                    e.append(ang_deg(rows[i]["W"] @ rows[j]["W_tgt"].T))
            if len(e) > 20:
                errs.append((math.sqrt(sum(x * x for x in e) / len(e)), d * TICK * 1e3))
        best[key] = min(errs) if errs else (float("nan"), float("nan"))
    rolls = [r["q"]["Roll"] for r in rows]
    req_rolls = [r["req"]["Roll"] for r in rows if r["req"] is not None]
    return {
        "scenario": name, "rot_center": split.rot_center, "roll_share": split.roll_share,
        "rate_margin": split.rate_margin, "pivot_lead": split.pivot_lead,
        "jaw_path_mm": path_j * 1e3, "jaw_fr3_mm": path_f * 1e3, "jaw_wrist_mm": path_w * 1e3,
        "fr3_tip_mm": tip_travel * 1e3,
        "rot_deg": rot_j, "rot_fr3_deg": rot_f, "rot_wrist_deg": rot_w,
        "pos_err_mm": best["pos"][0], "pos_delay_ms": best["pos"][1],
        "ori_err_deg": best["ori"][0], "ori_delay_ms": best["ori"][1],
        "wrist_roll_max": max(rolls, key=abs), "roll_req_max": max(req_rolls, key=abs) if req_rolls else 0.0,
        "j7_moved_deg": math.degrees(rows[-1]["j7"] - HOME_J7),
        "clipped": sum(1 for r in rows if r["over"]),
    }


# ---- 점검 ----------------------------------------------------------------------
def selftest(verbose: bool = True) -> bool:
    ok = True

    def check(name: str, cond: bool, detail: str) -> None:
        nonlocal ok
        ok &= cond
        if verbose:
            print(f"  [{'OK ' if cond else 'BAD'}] {name}: {detail}")

    rng = np.random.default_rng(0)
    geom = co.Geometry(mount_roll=0.0)
    p0, R0 = start_pose()
    q = {"Roll": 30.0, "Pitch": -25.0, "Yaw": 40.0, "Grip": 0.0}
    W = geom.jaw(R0, q)

    # 1) FR3 가 셰프트 둘레로 +φ 돌면 손목 Roll 은 ROLL_SIGN·φ
    phi = 10.0
    shaft = -R0[:, 2]
    R1 = rotvec(shaft * math.radians(phi)) @ R0
    a0, a1 = tip_angles(geom.wrist_rot(W, R0)), tip_angles(geom.wrist_rot(W, R1))
    check("롤 부호", abs((a1["Roll"] - a0["Roll"]) - co.ROLL_SIGN * phi) < 1e-6
          and abs(a1["Pitch"] - a0["Pitch"]) < 1e-6 and abs(a1["Yaw"] - a0["Yaw"]) < 1e-6,
          f"FR3 +{phi:.0f}도 -> 손목 Roll {a1['Roll'] - a0['Roll']:+.3f}도 (ROLL_SIGN {co.ROLL_SIGN:+.0f}), "
          f"Pitch/Yaw 그대로")

    # 2) 영공간: FR3 롤 + 손목 역회전 -> 집게 자세 / 집게 끝 그대로
    for mount in (0.0, 90.0, -90.0, 180.0):
        g = co.Geometry(mount_roll=mount)
        Wm = g.jaw(R0, q)
        q1 = tip_angles(g.wrist_rot(Wm, R1))
        q1["Grip"] = 0.0
        dW = ang_deg(g.jaw(R1, q1).m @ Wm.m.T)
        dp = np.linalg.norm(g.offset(g.jaw(R1, q1), R1) - g.offset(Wm, R0)) * 1e3
        check(f"영공간 (장착각 {mount:+.0f})", dW < 1e-6 and dp < 1e-9,
              f"집게 자세 차 {dW:.1e}도, 집게 끝 차 {dp:.1e} mm")

    # 3) offset == 사슬로 직접 계산한 집게 끝
    g = co.Geometry(mount_roll=30.0, tip_to_pitch=0.004)
    worst = 0.0
    for _ in range(50):
        qq = {"Roll": rng.uniform(-170, 170), "Pitch": rng.uniform(-65, 65), "Yaw": rng.uniform(-85, 85), "Grip": 0}
        s = fe.ANGLE_SIGN
        Rz, Rx, Ry = fe._rz(s["Roll"] * qq["Roll"]), fe._rx(s["Pitch"] * qq["Pitch"]), fe._ry(s["Yaw"] * qq["Yaw"])
        F = R0 @ g.mount.m
        chain = (-g.tip_to_pitch * R0[:, 2] + F @ (Rz @ Rx @ [0, 0, -g.pitch_to_yaw])
                 + F @ (Rz @ Rx @ Ry @ [0, 0, -g.yaw_to_jaw]))
        worst = max(worst, float(np.linalg.norm(g.offset(g.jaw(R0, qq), R0) - chain)))
    check("집게 끝 기하", worst < 1e-9, f"사슬 계산과 최대 차 {worst:.1e} m (50 자세)")

    # 4) 가짜 FR3 의 L / T (실측 오른팔 80.5 / 210 ms 와 비슷해야 시나리오 숫자를 믿는다)
    L, T, res = fr3_sweep()
    check("가짜 FR3 지연", abs(L * 1e3 - 80.5) < 25 and abs(T * 1e3 - 210) < 40,
          f"L {L * 1e3:.1f} ms, T {T * 1e3:.1f} ms (실측 80.5 / 210.0), 위상 잔차 {res:.1f}도")

    # 5) 롤 넘김 고리: 손목 Roll 100도에서 멈춰 있으면 FR3 가 데드밴드까지 가져가고 진동 없이 선다
    split = co.Split()
    fr3 = Fr3Sim(p0, R0)
    coord = co.Coordinator(geom, replace(split, follow="hold"))
    q0 = {"Roll": 100.0, "Pitch": 0.0, "Yaw": 0.0, "Grip": 0.0}
    coord.enable(q0)
    wrist = WristSim(q0)
    west = OmegaEst()
    trace = []
    c = None
    for k in range(int(12.0 / DT)):
        t = k * DT
        if k % 5 == 0:
            st = co.Fr3State(p=fr3.p.copy(), R=fr3.R.copy(), age=0.0, j7=fr3.j7, governor=1.0,
                             w=west.update(t, fr3.R), trocar=fr3.p_rcm)
            c = coord.step(t, np.zeros(3), np.eye(3), 0.1 < t < 0.3, False, st, wrist.req)
            fr3.command(c.p_cmd, c.roll_twist, c.roll_hold)
            qa = wrist.actual(t)                          # 서보 지연까지 들어간 실제 손목
            trace.append((t, qa["Roll"], fr3.j7, ang_deg(geom.jaw(fr3.R, qa).m @ geom.jaw(R0, q0).m.T)))
        if k % 20 == 0 and c is not None:
            wrist.gui_tick(c.wrist)
        wrist.step(t, DT)
        fr3.step()
    final = trace[-1]
    overshoot = min(r for _, r, _, _ in trace)
    wobble = max(e for *_, e in trace)
    check("롤 넘김 고리", abs(final[1] - split.roll_deadband) < 1.5 and overshoot > split.roll_deadband - 3.0
          and wobble < 1.0,
          f"손목 Roll 100 -> {final[1]:.1f}도 (최저 {overshoot:.1f}), J7 {math.degrees(final[2] - HOME_J7):+.1f}도, "
          f"그동안 집게 자세 최대 흔들림 {wobble:.2f}도 (서보 지연 30 ms 포함)")

    # FR3 실측 팁 속도 감시 (posture[15]): 걸리면 / 감시가 없으면 추종, 방향 맞춤, 복구를 가리지 않고 끊는다
    def guard_run(mode: str, require: bool, stop_at: float, value):
        fr3 = Fr3Sim(p0, R0)
        q0 = {"Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0, "Grip": 0.0}
        coord = co.Coordinator(co.Geometry(), replace(
            co.Split(), follow="button" if mode == "align" else "hold", require_speed_guard=require))
        coord.enable(dict(q0))
        before, c = None, None
        for k in range(200):
            t = k * 0.005
            if mode == "restore" and k == 20:
                coord.disable()
                fr3.p = fr3.p + np.array([0.01, 0.0, 0.0])
                coord.enable(dict(q0))
                coord.restore()
            st = co.Fr3State(p=fr3.p.copy(), R=fr3.R.copy(), governor=1.0, trocar=fr3.p_rcm,
                             speed_stop=value if t >= stop_at else False)
            if t < stop_at:
                before = (coord.clutch, coord.aligning, coord.restoring, coord.enabled)
            c = coord.step(t, np.zeros(3), np.eye(3), mode == "follow" and t > 0.1, False, st, dict(q0))
        off = not (coord.enabled or coord.clutch or coord.aligning or coord.restoring)
        return before, off, c.info["trip"], float(np.linalg.norm(c.p_cmd - fr3.p)) * 1e3

    res = {m: guard_run(m, True, 0.2, True) for m in ("follow", "align", "restore")}
    check("FR3 속도 감시 정지", all(b[i] and off and "속도 감시 정지" in trip and err < 1e-6
                              for i, (b, off, trip, err) in enumerate(res.values())),
          "추종 / 방향 맞춤 / 복구 중 어느 때 걸려도 꺼지고 그 자리에 선다 "
          f"(직전 상태 {[b[i] for i, (b, *_) in enumerate(res.values())]})")
    lost, none = guard_run("follow", True, 0.2, None), guard_run("follow", True, 0.0, None)
    free = guard_run("follow", False, 0.0, None)
    check("FR3 속도 감시 없음", lost[1] and "안 들어옴" in lost[2] and none[1] and "안 들어옴" in none[2]
          and not free[1] and not free[2],
          "상태가 끊기면 추종을 끊고, 처음부터 없으면 켜지지 않는다 (--no-require-speed-guard 면 예전대로)")

    # 6~10) 외부 목표 (source "ext"): 바깥 프로그램이 준 집게 끝 목표를 따라간다
    geom = co.Geometry()
    split = co.Split()

    def ext_run(target, T: float, front=lambda t: False, source=lambda t: "ext", restore_at=None, reenable_at=None):
        """target(t, p_jaw0, W0) -> ExtTarget | None. (기록, 제어기). 기록 = 틱마다 dict."""
        fr3 = Fr3Sim(p0, R0)
        q0 = {"Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0, "Grip": 0.0}
        wrist = WristSim(q0)
        coord = co.Coordinator(geom, split)
        coord.set_source(source(0.0))
        coord.enable(dict(q0))
        west = OmegaEst()
        W0 = geom.jaw(R0, q0)
        pj0 = p0 + geom.offset(W0, R0, 1.0)
        rows, c = [], None
        for k in range(int(T / DT)):
            t = k * DT
            if k % 5 == 0:
                coord.set_source(source(t))
                if reenable_at is not None and abs(t - reenable_at) < 1e-9:
                    coord.enable(dict(wrist.req))                 # 안전 정지 뒤 창이 다시 켜는 것
                if restore_at is not None and abs(t - restore_at) < 1e-9:
                    coord.restore()
                st = co.Fr3State(p=fr3.p.copy(), R=fr3.R.copy(), age=0.0, j7=fr3.j7, governor=1.0,
                                 w=west.update(t, fr3.R), trocar=fr3.p_rcm)
                c = coord.step(t, np.zeros(3), np.eye(3), front(t), False, st, wrist.req, ext=target(t, pj0, W0))
                fr3.command(c.p_cmd, c.roll_twist, c.roll_hold)
                qa = wrist.actual(t)
                Wa = geom.jaw(fr3.R, qa)
                rows.append(dict(t=t, p_jaw=fr3.p + geom.offset(Wa, fr3.R, 1.0), W=Wa.m, grip=qa["Grip"],
                                 cp=None if coord.p_cp is None else coord.p_cp.copy(), clutch=c.clutch,
                                 trip=c.info["trip"], note=c.info["ext_note"], p_tip=fr3.p.copy(),
                                 enabled=coord.enabled, q=dict(qa), j7=fr3.j7, restoring=c.info["restoring"],
                                 restored=c.info["restored"]))
            if k % 20 == 0 and c is not None:
                wrist.gui_tick(c.wrist)
            wrist.step(t, DT)
            fr3.step()
        return rows, coord, pj0, W0

    def cp_speed(rows) -> float:
        cps = [(r["t"], r["cp"]) for r in rows if r["cp"] is not None]
        return max((float(np.linalg.norm(b[1] - a[1])) / (b[0] - a[0]) for a, b in zip(cps, cps[1:])), default=0.0)

    # 6) 목표가 12 mm 옮겨 가고 20도 돌고 Grip 40 -> 집게 끝이 그리로 간다 (속도 상한 안에서, 정지 없이)
    d_goal = np.array([0.006, -0.008, 0.006])
    dW = Rot.from_rotvec(np.radians([0.0, 20.0, 0.0]))

    def tgt_move(t, pj0, W0):
        u = _smooth(min(1.0, max(0.0, (t - 0.5) / 2.0)))
        return co.ExtTarget(p=pj0 + u * d_goal, W=(W0 * Rot.from_rotvec(u * dW.as_rotvec())).m, grip=40.0 * u, age=0.01)

    rows, coord, pj0, W0 = ext_run(tgt_move, 6.0)
    end = rows[-1]
    e_pos = float(np.linalg.norm(end["p_jaw"] - (pj0 + d_goal))) * 1e3
    e_rot = ang_deg(end["W"] @ (W0 * dW).m.T)
    check("외부 목표 추종", end["clutch"] and not end["trip"] and e_pos < 1.5 and e_rot < 2.0
          and abs(end["grip"] - 40.0) < 2.0 and cp_speed(rows) <= split.ext_v_max * 1.02,
          f"끝 오차 {e_pos:.2f} mm / {e_rot:.2f}도, Grip {end['grip']:.1f}, 제어점 최고 속도 "
          f"{cp_speed(rows) * 1e3:.1f} mm/s (상한 {split.ext_v_max * 1e3:.0f})")

    # 7) 따라가던 중 목표가 한 번에 10 mm 튄다 -> 제어점은 속도 상한으로만 가고 정지하지 않는다
    def tgt_jump(t, pj0, W0):
        return co.ExtTarget(p=pj0 + (np.array([0.0, 0.010, 0.0]) if t > 1.0 else 0.0), W=W0.m, grip=0.0, age=0.01)

    rows, coord, pj0, W0 = ext_run(tgt_jump, 4.0)
    v_tip = max(float(np.linalg.norm(b["p_tip"] - a["p_tip"])) / (b["t"] - a["t"]) for a, b in zip(rows, rows[1:]))
    end = rows[-1]
    e_pos = float(np.linalg.norm(end["p_jaw"] - (pj0 + [0.0, 0.010, 0.0]))) * 1e3
    check("외부 목표 튐", not any(r["trip"] for r in rows) and cp_speed(rows) <= split.ext_v_max * 1.02
          and v_tip <= Fr3Sim.VMAX * 1.05 and e_pos < 1.5,
          f"10 mm 튐 -> 제어점 {cp_speed(rows) * 1e3:.1f} mm/s, FR3 팁 최고 {v_tip * 1e3:.1f} mm/s, 끝 오차 {e_pos:.2f} mm, 정지 없음")

    # 8) 처음부터 멀리 있는 목표는 받지 않는다 (팔은 그 자리)
    def tgt_far(t, pj0, W0):
        return co.ExtTarget(p=pj0 + np.array([0.05, 0.0, 0.0]), W=W0.m, grip=0.0, age=0.01)

    rows, coord, pj0, W0 = ext_run(tgt_far, 2.0)
    moved = max(float(np.linalg.norm(r["p_jaw"] - pj0)) for r in rows) * 1e3
    check("먼 목표 거부", not any(r["clutch"] for r in rows) and moved < 0.2 and "받지 않음" in rows[-1]["note"],
          f"50 mm 떨어진 목표 -> 추종 안 함, 팔 이동 {moved:.2f} mm ({rows[-1]['note'][:28]}...)")

    # 9) 목표가 끊기면 (오래된 값) 그 자리에 서고 안전 정지, 앞 버튼도 정지
    def tgt_stale(t, pj0, W0):
        u = min(1.0, t / 2.0)
        return co.ExtTarget(p=pj0 + u * np.array([0.0, 0.0, 0.02]), W=W0.m, grip=0.0,
                            age=0.01 if t < 1.0 else t - 1.0)

    rows, coord, pj0, W0 = ext_run(tgt_stale, 3.0)
    t_trip = next((r["t"] for r in rows if r["trip"]), None)
    after = [r for r in rows if t_trip is not None and r["t"] > t_trip + 0.8]
    drift = max((float(np.linalg.norm(r["p_tip"] - after[0]["p_tip"])) for r in after), default=1.0) * 1e3
    ok_stale = t_trip is not None and abs(t_trip - (1.0 + split.ext_stale)) < 0.05 and "끊김" in rows[-1]["trip"] \
        and drift < 0.3 and not rows[-1]["enabled"]
    rows2, coord2, _, _ = ext_run(tgt_move, 3.0, front=lambda t: 1.5 < t < 1.7)
    t_op = next((r["t"] for r in rows2 if r["trip"]), None)
    after2 = [r for r in rows2 if t_op is not None and r["t"] > t_op + 0.8]
    drift2 = max((float(np.linalg.norm(r["p_tip"] - after2[0]["p_tip"])) for r in after2), default=1.0) * 1e3
    check("목표 끊김 / 작업자 정지", ok_stale and t_op is not None and "작업자" in rows2[-1]["trip"] and drift2 < 0.3
          and not coord2.quit,
          f"끊긴 뒤 {(t_trip or 0) - 1.0:.2f} 초에 정지 ('{rows[-1]['trip']}'), 그 뒤 팁 이동 {drift:.2f} mm; "
          f"앞 버튼 -> '{rows2[-1]['trip']}' (종료 아님), 그 뒤 {drift2:.2f} mm")

    # 10) 따라가던 중 펜으로 되돌리면 그 자리에 서고, 펜은 앞 버튼을 눌러야 다시 따라간다
    rows, coord, pj0, W0 = ext_run(tgt_move, 4.0, source=lambda t: "ext" if t < 1.5 else "pen")
    k = next(i for i, r in enumerate(rows) if r["t"] >= 1.5)
    after = [r for r in rows if r["t"] > 2.5]
    drift = max(float(np.linalg.norm(r["p_tip"] - after[0]["p_tip"])) for r in after) * 1e3
    check("펜으로 되돌리기", rows[k - 1]["clutch"] and not any(r["clutch"] for r in rows[k + 1:]) and drift < 0.3
          and not any(r["trip"] for r in rows) and rows[-1]["enabled"],
          f"바꾼 뒤 추종 끊김, 정지 없음, 켜진 채로 대기, 그 뒤 팁 이동 {drift:.2f} mm")

    # 11) 복구: 외부 목표로 12 mm + 20 도 + Grip 40 간 뒤 restore -> 처음 켠 자리 (팁, 손목 각, Grip, J7) 로 돌아가 꺼진다
    def v_tip_max(rows):
        return max(float(np.linalg.norm(b["p_tip"] - a["p_tip"])) / (b["t"] - a["t"]) for a, b in zip(rows, rows[1:]))

    rows, coord, pj0, W0 = ext_run(tgt_move, 9.0, restore_at=4.0)
    mid = next(r for r in rows if r["t"] >= 3.99)
    end = rows[-1]
    t_done = next((r["t"] for r in rows if r["restored"]), None)
    e_tip = float(np.linalg.norm(end["p_tip"] - p0)) * 1e3
    e_q = max(abs(end["q"][a]) for a in ("Roll", "Pitch", "Yaw", "Grip"))
    away = float(np.linalg.norm(mid["p_tip"] - p0)) * 1e3
    after = [r for r in rows if t_done is not None and r["t"] > t_done + 0.8]
    drift = max((float(np.linalg.norm(r["p_tip"] - after[-1]["p_tip"])) for r in after), default=1.0) * 1e3
    check("복구", t_done is not None and not end["enabled"] and not end["trip"] and e_tip < 0.5 and e_q < 0.5
          and abs(end["j7"] - HOME_J7) < math.radians(0.5) and v_tip_max([r for r in rows if r["t"] > 4.0]) <= split.restore_v * 1.3
          and drift < 0.3 and away > 3.0,
          f"팁이 {away:.1f} mm 떨어진 자리에서 {(t_done or 0) - 4.0:.1f} 초에 복구, 끝 오차 팁 {e_tip:.2f} mm / 손목 {e_q:.2f}도, "
          f"복구 중 팁 최고 {v_tip_max([r for r in rows if r['t'] > 4.0]) * 1e3:.1f} mm/s, 끝난 뒤 꺼짐, 그 뒤 이동 {drift:.2f} mm")

    # 12) 안전 정지 (목표 끊김) 로 꺼진 뒤에도 복구된다 (다시 켠 뒤 restore), 복구 중 앞 버튼 = 정지
    rows, coord, pj0, W0 = ext_run(tgt_stale, 8.0, reenable_at=2.5, restore_at=2.505)
    end = rows[-1]
    t_done = next((r["t"] for r in rows if r["restored"]), None)
    e_tip = float(np.linalg.norm(end["p_tip"] - p0)) * 1e3
    rows2, coord2, _, _ = ext_run(tgt_move, 7.0, restore_at=4.0, front=lambda t: 4.3 < t < 4.5)
    t_op = next((r["t"] for r in rows2 if "복구 중 앞 버튼" in r["trip"]), None)
    after2 = [r for r in rows2 if t_op is not None and r["t"] > t_op + 0.8]
    drift2 = max((float(np.linalg.norm(r["p_tip"] - after2[-1]["p_tip"])) for r in after2), default=1.0) * 1e3
    check("정지 뒤 복구 / 복구 중 정지", any(r["trip"] for r in rows if r["t"] < 2.5) and t_done is not None and e_tip < 0.5
          and not end["enabled"] and t_op is not None and drift2 < 0.3 and not rows2[-1]["restored"],
          f"안전 정지 뒤 다시 켜고 복구 -> 팁 오차 {e_tip:.2f} mm; 복구 중 앞 버튼 -> 그 자리 (그 뒤 {drift2:.2f} mm)")

    # 13) 한 번도 켠 적이 없으면 복구할 자리가 없다
    check("복구할 자리 없음", co.Coordinator(geom, split).restore() is False, "켜기 전 restore() -> False")
    return ok


def fr3_sweep() -> tuple[float, float, float]:
    """latency_excite 와 같은 사인 (A = min(40 mm, 25 mm/s / ω)) 으로 x 축 이득/위상 -> L, T 적합."""
    p0, R0 = start_pose()
    freqs = (0.1, 0.25, 0.4, 0.7, 1.1, 1.8, 3.0)
    gains, phases = [], []
    for f in freqs:
        w = 2 * math.pi * f
        A = min(0.04, 0.025 / w)
        fr3 = Fr3Sim(p0, R0)
        cyc = 3 if f < 0.2 else 5
        T_run = cyc / f + 1.0 / f
        xs, ts = [], []
        for k in range(int(T_run / DT)):
            t = k * DT
            fr3.command(p0 + np.array([A * math.sin(w * t), 0, 0]), 0.0, False)
            fr3.step()
            if t >= 1.0 / f:                            # 첫 주기는 버린다
                xs.append(fr3.p[0] - p0[0])
                ts.append(t + DT)
        ts, xs = np.array(ts), np.array(xs)
        s, c = np.sin(w * ts), np.cos(w * ts)
        a = 2 * np.mean(xs * s)
        b = 2 * np.mean(xs * c)
        gains.append(math.hypot(a, b) / A)
        phases.append(math.atan2(b, a))
    best = (1e9, 0.0, 0.0)
    for T in np.arange(0.05, 0.40, 0.0025):
        for L in np.arange(0.0, 0.20, 0.0025):
            r = 0.0
            for f, g, ph in zip(freqs, gains, phases):
                w = 2 * math.pi * f
                r += (ph + w * L + math.atan(w * T)) ** 2 + (5.0 * (g - 1 / math.sqrt(1 + (w * T) ** 2))) ** 2
            if r < best[0]:
                best = (r, L, T)
    _, L, T = best
    res = math.degrees(math.sqrt(sum((ph + 2 * math.pi * f * L + math.atan(2 * math.pi * f * T)) ** 2
                                     for f, ph in zip(freqs, phases)) / len(freqs)))
    return L, T, res


# ---- main ------------------------------------------------------------------------
def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--selftest", action="store_true", help="점검만")
    ap.add_argument("--csv", default=None, help="시나리오 표를 CSV 로도 쓴다")
    ap.add_argument("--only", default=None, help=f"시나리오 하나만 ({', '.join(SCENARIOS)})")
    args = ap.parse_args()

    print("== 점검 ==")
    ok = selftest()
    if args.selftest:
        sys.exit(0 if ok else 1)

    old = dict(roll_share=False, rate_margin=1e6, pivot_lead=0.0)
    configs = [("기본: λ=1, 롤 넘김, 깎기, 예측", co.Split(), fe.FOLLOW_STEP_S),
               ("지난 버전 (넘김/깎기/예측 없음)", co.Split(**old), fe.FOLLOW_STEP_S),
               ("λ=0 (Pitch 축 고정)", co.Split(rot_center=0.0), fe.FOLLOW_STEP_S),
               ("기본 + 손목 1500 step/s", co.Split(), 1500.0),
               ("지난 버전 + 손목 1500", co.Split(**old), 1500.0)]
    print("\n== 시나리오 (가짜 FR3 + 가짜 손목, Maryland 420172, 손목 길이 10.7 / 19.5 mm, 구멍 15 cm) ==")
    hdr = (f"{'시나리오':<13}{'설정':<34}{'집게끝 경로 mm':>16}{'FR3/손목':>14}{'FR3 팁 이동':>11}"
           f"{'자세 경로 도':>13}{'FR3/손목':>12}{'위치오차 mm@ms':>16}{'자세오차 도@ms':>15}"
           f"{'손목Roll 최대':>13}{'J7 이동':>9}{'한계틱':>7}")
    print(hdr)
    out = []
    for name in ([args.only] if args.only else SCENARIOS):
        for label, split, speed in configs:
            r = run(name, co.Geometry(), split, wrist_speed=speed)
            r["config"] = label
            out.append(r)
            print(f"{name:<13}{label:<34}{r['jaw_path_mm']:>16.1f}"
                  f"{r['jaw_fr3_mm']:>7.1f}/{r['jaw_wrist_mm']:<6.1f}{r['fr3_tip_mm']:>11.1f}"
                  f"{r['rot_deg']:>13.1f}{r['rot_fr3_deg']:>6.0f}/{r['rot_wrist_deg']:<5.0f}"
                  f"{r['pos_err_mm']:>9.2f}@{r['pos_delay_ms']:<5.0f}{r['ori_err_deg']:>9.2f}@{r['ori_delay_ms']:<5.0f}"
                  f"{r['wrist_roll_max']:>+13.1f}{r['j7_moved_deg']:>+9.1f}{r['clipped']:>7d}")
    if args.csv:
        with open(args.csv, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(out[0].keys()))
            w.writeheader()
            w.writerows(out)
        print(f"\nCSV: {args.csv}")
    if not ok:
        sys.exit(1)


if __name__ == "__main__":
    main()
