"""trajectory.py  -  v2(control2) 궤적 생성기. 시리얼과 무관한 순수 계산.

5wire/trajectory.py 와 같은 방식이다. 바뀐 것은 단위와 축뿐이다.
    q 가 u(무차원) 가 아니라 **축 각도 [도]**,  B 는 [모터 step / 도],
    축은 Roll/Pitch/Yaw/Grip, 프리텐션은 없다 (널공간이 없다).

아이디어
========
4개 서보가 똑같은 선형 시스템이면 지연이 있어도 모터끼리의 비율이
유지된다. 그래서 서보에는 전 모터 같은 설정(ACC 0)을 주고, 부드러움은
여기서 만든다. 단 어떤 모터도 포화되면 안 되므로 한계를 **모터마다** 건다.
(Yaw 와 Grip 이 JawR/JawL 한 모터에 같이 얹히므로 특히 그렇다.)

    q   축 각도[도]            v   축 각속도[도/s]
    m = home + B q              B: 축 x 모터 [step/도]
    |B v|_i     <= V    모터 속도
    |B dv/dt|_i <= A    모터 가속   <- 매 주기 정확히 지켜진다

한 주기
=======
1. v_ref = k (goal - q).  k 는 omega(=1/tau), V/최대모터오차,
   sqrt(2 A BRAKE / 최대모터오차), 축별 도/초 상한 중 가장 작은 값
2. v 를 v_ref 쪽으로 바꾸되 모터 가속이 A*dt 를 넘으면 **벡터 전체를 같은
   비율로** 줄인다 -> 방향(모터 비율)은 그대로
3. q += v dt
4. 보낼 목표 = home + B q + B v * LEAD + 시작 offset
"""
from __future__ import annotations

import math

import config as cfg
import motion

N = cfg.MOTOR_COUNT


class Trajectory:
    def __init__(self):
        self.axes = list(motion.AXIS_NAMES)
        k = len(self.axes)
        self.q = [0.0] * k
        self.v = [0.0] * k
        self.goal = [0.0] * k
        self.rate = [cfg.AXIS_DPS_DEFAULT] * k       # 축별 도/초 상한 (0 = 없음)

        self.v_max = float(cfg.WIRE_V_DEFAULT)
        self.a_max = float(cfg.WIRE_A_DEFAULT)
        self.omega = 1.0 / cfg.FOLLOW_TAU

        self.offset0 = [0.0] * N       # 시작할 때의 실측-계산 차이 [step]
        self.fade_t = 0.0
        self.B = motion.B()

    # ---- 설정 --------------------------------------------------------
    def set_v_max(self, v: float) -> float:
        self.v_max = max(1.0, min(float(cfg.WIRE_V_HARD), float(v)))
        return self.v_max

    def set_a_max(self, a: float) -> float:
        self.a_max = max(1.0, min(float(cfg.WIRE_A_HARD), float(a)))
        return self.a_max

    def set_tau(self, tau: float) -> None:
        self.omega = 1.0 / max(0.01, float(tau))

    def set_rate(self, dps) -> None:
        """dps: 모든 축 공통 숫자, 또는 {축: 도/초}."""
        if isinstance(dps, dict):
            self.rate = [abs(float(dps.get(a, 0.0))) for a in self.axes]
        else:
            self.rate = [abs(float(dps))] * len(self.axes)

    def set_goal(self, goal: dict) -> None:
        for j, a in enumerate(self.axes):
            if a in goal and goal[a] is not None:
                self.goal[j] = float(goal[a])

    def q_dict(self) -> dict:
        return {a: self.q[j] for j, a in enumerate(self.axes)}

    def goal_dict(self) -> dict:
        return {a: self.goal[j] for j, a in enumerate(self.axes)}

    # ---- 계산 --------------------------------------------------------
    def motors(self, x: list[float]) -> list[float]:
        """축 벡터 -> 모터 step 벡터."""
        return [sum(self.B[j][i] * x[j] for j in range(len(x)))
                for i in range(N)]

    def reset(self, q: dict, pos: list[int], home: list[int]) -> float:
        """실측 자리에서 시작한다. 속도 0.

        home + B q 로 설명 안 되는 나머지(장력/늘어남)는 offset 으로 잡고
        ENGAGE_S 동안 0 으로 줄인다. 돌려주는 값은 그 최대 크기 [step].
        """
        self.B = motion.B()
        self.q = [float(q.get(a, 0.0)) for a in self.axes]
        self.v = [0.0] * len(self.axes)
        self.goal = list(self.q)                 # 시작하자마자 가지 않는다
        m = self.motors(self.q)
        self.offset0 = [float(pos[i]) - (home[i] + m[i]) for i in range(N)]
        self.fade_t = 0.0
        return max(abs(o) for o in self.offset0)

    def step(self, dt: float) -> None:
        dt = max(0.0, min(cfg.DT_MAX, dt))
        if dt <= 0.0:
            return
        k_ax = len(self.axes)

        e = [self.goal[j] - self.q[j] for j in range(k_ax)]
        e_far = max(abs(x) for x in self.motors(e))
        v_far = max(abs(x) for x in self.motors(self.v))

        if e_far < cfg.SNAP_STEP and v_far < cfg.SNAP_V:
            self.q = list(self.goal)
            self.v = [0.0] * k_ax
        else:
            # (1) 목표 방향 속도의 크기
            k = self.omega
            if e_far > 1e-9:
                k = min(k, self.v_max / e_far,
                        math.sqrt(2.0 * self.a_max * cfg.BRAKE_FRAC / e_far))
            for j in range(k_ax):
                if self.rate[j] > 0 and abs(e[j]) > 1e-12:
                    k = min(k, self.rate[j] / abs(e[j]))
            v_ref = [k * x for x in e]

            # (2) 가속 한계 - 모터마다, 벡터 전체를 같은 비율로
            dv = [v_ref[j] - self.v[j] for j in range(k_ax)]
            dv_far = max(abs(x) for x in self.motors(dv))
            lim = self.a_max * dt
            s = lim / dv_far if dv_far > lim else 1.0
            self.v = [self.v[j] + s * dv[j] for j in range(k_ax)]

            # (3) 적분
            self.q = [self.q[j] + self.v[j] * dt for j in range(k_ax)]

        self.fade_t += dt

    def fade(self) -> float:
        """시작 offset 의 남은 비율. 1 -> 0, 양 끝 기울기 0 (smoothstep)."""
        T = cfg.ENGAGE_S
        if T <= 0 or self.fade_t >= T:
            return 0.0
        x = self.fade_t / T
        return 1.0 - x * x * (3.0 - 2.0 * x)

    def command(self, home: list[int], lead_s: float) -> list[int]:
        """절대 목표 step. 리드와 시작 offset 을 포함한다."""
        m = self.motors(self.q)
        mv = self.motors(self.v)
        f = self.fade()
        return [round(home[i] + m[i] + mv[i] * lead_s + self.offset0[i] * f)
                for i in range(N)]

    def speed_now(self) -> float:
        """지금 가장 빠른 모터의 속도 [step/s]."""
        return max(abs(x) for x in self.motors(self.v))
