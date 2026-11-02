"""motion.py  -  축(Roll/Pitch/Yaw/Grip) <-> 모터 4개 변환.

5wire 와 무엇이 다른가
---------------------
5wire 는 축 3개로 와이어 5개를 움직였다 (식 5개, 미지수 3개 -> 최소자승,
프리텐션 널공간). 여기는 **축 4개로 모터 4개**라서 행렬이 정사각이다.
역산은 정확히 풀리고, 널공간이 없으니 프리텐션 방향도 없다.

    모터 1  Shaft   셰프트 회전. 다른 모터와 독립.
    모터 2  Pitch
    모터 3  JawR    오른쪽 Jaw
    모터 4  JawL    왼쪽 Jaw

Jaw 두 개는 각자 독립으로 움직이지만, 우리가 원하는 동작은 둘의 조합이다.

    Yaw   두 Jaw 가 **같이** 한 방향으로 돈 각도
    Grip  두 Jaw 가 **서로 벌어진** 각도 (0 = 닫힘)

    theta_R = Yaw + Grip/2
    theta_L = Yaw - Grip/2

행렬
----
AXES[축] = 그 축이 **1도** 움직일 때 모터 1~4 가 몇 **도** 도는가.
(풀리 반지름이나 감속이 1:1 이면 1.0. 반대로 돌면 부호를 뒤집는다.)

    눈대중으로 쓰기 쉽게 모터 각도[도] 단위로 둔다. step 으로 바꾸는 것은
    아래 B() 가 한다 (4096 step / 360도).

★ 아래 값은 **자리표시자**다. 부호와 비율을 실제 기구에 맞게 고칠 것.
  특히 확인할 것:
    - 각 축의 + 방향이 모터의 어느 쪽 회전인가 (부호)
    - JawR/JawL 부호. 한쪽 Jaw 를 당기는 방향이 step 증가인지 감소인지
    - 풀리 비가 1:1 이 아닌 곳
"""
from __future__ import annotations

import config as cfg

AXIS_NAMES = ["Roll", "Pitch", "Yaw", "Grip"]

#                  Shaft  Pitch  JawR   JawL      (모터 도 / 축 1도)
AXES = {
    "Roll":  [ 1.0,   0.0,   0.0,   0.0],
    "Pitch": [ 0.0,   1.0,   0.0,   0.0],
    "Yaw":   [ 0.0,   0.0,   1.0,   1.0],
    "Grip":  [ 0.0,   0.0,   0.5,  -0.5],
}

STEP_PER_DEG = cfg.STEPS_PER_REV / 360.0


def set_axes(rows: dict) -> list[str]:
    """행렬을 갈아끼운다. 문제가 있으면 설명을 돌려주고 안 바꾼다."""
    bad, clean = [], {}
    for axis, row in rows.items():
        if axis not in AXES:
            bad.append(f"모르는 축: {axis}")
            continue
        try:
            vals = [float(v) for v in row]
        except (TypeError, ValueError):
            bad.append(f"{axis}: 숫자가 아닌 값이 있습니다")
            continue
        if len(vals) != cfg.MOTOR_COUNT:
            bad.append(f"{axis}: 값이 {cfg.MOTOR_COUNT} 개가 아닙니다")
            continue
        clean[axis] = vals
    if bad:
        return bad
    trial = {k: list(v) for k, v in AXES.items()}
    trial.update(clean)
    if _solve(_B(trial), [0.0] * len(AXIS_NAMES)) is None:
        return ["행렬이 특이합니다 (축끼리 독립이 아님) - 바꾸지 않았습니다"]
    for axis, row in clean.items():
        AXES[axis] = row
    return []


def _B(rows: dict | None = None) -> list[list[float]]:
    """축 x 모터 [step/도]."""
    rows = rows or AXES
    return [[v * STEP_PER_DEG for v in rows[a]] for a in AXIS_NAMES]


def B() -> list[list[float]]:
    return _B()


# ---- 축 -> 모터 ------------------------------------------------------
def steps_f(q: dict[str, float]) -> list[float]:
    """축 각도[도] -> 모터별 step 변화량 (실수)."""
    out = [0.0] * cfg.MOTOR_COUNT
    for axis, deg in q.items():
        if not deg or axis not in AXES:
            continue
        row = AXES[axis]
        for i in range(cfg.MOTOR_COUNT):
            out[i] += row[i] * deg * STEP_PER_DEG
    return out


def targets(home: list[int], q: dict[str, float]) -> list[int]:
    """원점 + 축 = 절대 목표 step."""
    d = steps_f(q)
    return [round(home[i] + d[i]) for i in range(cfg.MOTOR_COUNT)]


def out_of_range(steps: list[int]) -> list[str]:
    """서보 물리 범위를 벗어난 모터 설명. 없으면 빈 리스트.

    클램프해서 몰래 줄이지 않는다. 한 모터만 잘리면 비율이 깨져 tip 이
    다른 자세로 간다.
    """
    return [f"{cfg.MOTOR_LABELS[i]} step {s} 가 "
            f"{cfg.POSITION_MIN}~{cfg.POSITION_MAX} 밖"
            for i, s in enumerate(steps)
            if not (cfg.POSITION_MIN <= s <= cfg.POSITION_MAX)]


def clamp_goal(goal: dict[str, float]) -> dict[str, float]:
    """축 한계 안으로 자른다 (config.AXIS_LIMITS_DEG)."""
    out = {}
    for a, v in goal.items():
        if v is None or a not in AXES:
            continue
        lo, hi = cfg.AXIS_LIMITS_DEG[a]
        out[a] = max(lo, min(hi, float(v)))
    return out


# ---- 모터 -> 축 (정확히 푼다) -----------------------------------------
def _solve(Bm: list[list[float]], d: list[float]) -> list[float] | None:
    """x 에 대해  sum_r x[r] * Bm[r][k] = d[k]  (정사각 연립) 을 푼다.

    Bm 은 (축) x (모터). 전치해서 가우스 소거. 특이하면 None.
    """
    n = len(Bm)
    A = [[Bm[r][k] for r in range(n)] + [d[k]] for k in range(n)]
    for i in range(n):
        p = max(range(i, n), key=lambda r: abs(A[r][i]))
        if abs(A[p][i]) < 1e-9:
            return None
        A[i], A[p] = A[p], A[i]
        for r in range(i + 1, n):
            f = A[r][i] / A[i][i]
            for c in range(i, n + 1):
                A[r][c] -= f * A[i][c]
    x = [0.0] * n
    for i in range(n - 1, -1, -1):
        x[i] = (A[i][n] - sum(A[i][c] * x[c] for c in range(i + 1, n))) / A[i][i]
    return x


def estimate_axes(home: list[int], pos: list[int]) -> dict[str, float]:
    """읽은 모터 step 이 어느 축 자세인지 [도]. 시작할 때 실측에서 출발하는 데 쓴다."""
    d = [float(pos[i] - home[i]) for i in range(cfg.MOTOR_COUNT)]
    x = _solve(_B(), d)
    if x is None:
        return {a: 0.0 for a in AXIS_NAMES}
    return {a: x[j] for j, a in enumerate(AXIS_NAMES)}


def jaw_angles(q: dict[str, float]) -> tuple[float, float]:
    """(theta_R, theta_L) - 표시용. Yaw 와 Grip 이 어떻게 섞였는지 눈으로 확인."""
    yaw, grip = q.get("Yaw", 0.0), q.get("Grip", 0.0)
    return yaw + grip / 2.0, yaw - grip / 2.0
