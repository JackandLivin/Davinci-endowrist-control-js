"""[NEW] new_axis_calib.py  -  축 슬라이더 기반 캘리브레이션 도구 (단독 실행)

    py -3 new_axis_calib.py

new_axis_slider.py 위에 캘리브레이션 기능을 얹은 것. 역구동이 안 되므로 모터를
슬라이더로 구동하면서 자세를 만들고, 그 자세를 한계로 기록한다.

기능
  1. 각 모터 돌리기     - '모터 직접' 슬라이더 (원점 기준 도)
  2. 각 움직임 조절     - Roll / Pitch / Yaw / Grip 슬라이더 (현재 행렬로 모터 4개 계산)
  3. 한계 지정          - 축 한 줄의 [＋ 한계 지정] [－ 한계 지정]
                          '한계 값'(그 한계의 실제 팁 각도)을 적고 누르면, 그때 4개 모터의
                          원점 기준 변위를 기록한다. 기록으로 행렬 열을 분석한다.
  4. 원점 설정          - [현재 자리를 원점으로]
  5. 토크 풀기          - [토크 OFF (역구동)]

분석: 한 축의 한계 점들에서 모터 변위 = 비율 x 축 값 (원점을 지나는 직선)으로 놓고
최소제곱으로 비율을 구한다. 그 비율이 행렬의 그 축 열이다. 분석 결과는 창 아래에
보이고, [분석 행렬 적용]을 눌러야 슬라이더에 쓰인다.

기록은 calib_axis.json 에 자동 저장되고 다음 실행 때 읽는다 (원점, 한계 기록, 적용한 행렬).
부하 > LOAD_ABORT, 부하 > LOAD_SUSTAIN 이 LOAD_SUSTAIN_S 초 지속, 온도 >= TEMP_ABORT_C
이면 전 모터 토크를 끈다.
"""
from __future__ import annotations

import os
import sys

try:                                    # tkinter 가 없는 파이썬(conda 등)으로 실행되면 시스템 파이썬으로 다시 실행
    import tkinter  # noqa: F401
except ImportError:
    if os.name != "nt" and os.path.realpath(sys.executable) != "/usr/bin/python3.10" \
            and os.path.exists("/usr/bin/python3") and not os.environ.get("_ENDOWRIST_REEXEC"):
        os.environ["_ENDOWRIST_REEXEC"] = "1"
        os.execv("/usr/bin/python3", ["/usr/bin/python3", *sys.argv])
    raise

import json
import os
import time
import tkinter as tk
from tkinter import ttk

from serial.tools import list_ports

from new_axis_slider import (AXES, BAUD, DEG_PER_STEP, DT_MAX, LOAD_ABORT, LOAD_SUSTAIN,
                         LOAD_SUSTAIN_S, MAX_STEP_S, MAX_STEP_S_HARD, MOTOR_IDS,
                         MOTOR_NAMES, PORT, POLLS_PER_TICK, SERVO_ACC, SERVO_SPEED,
                         STEP_PER_DEG, TEMP_ABORT_C, TEMP_EVERY, TICK_MS, TORQUE_LIMIT,
                         Bus)
from new_axis_slider import MATRIX as DEFAULT_MATRIX
from new_axis_slider import ORIGINS as DEFAULT_ORIGINS

CALIB_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "calib_axis.json")

# 캘리브레이션용 슬라이더 범위 (한계를 찾는 도구라 넉넉하게)
AXIS_UI = {"Roll": (-180.0, 180.0), "Pitch": (-100.0, 100.0),
           "Yaw": (-120.0, 120.0), "Grip": (-30.0, 180.0)}
NOMINAL = {"Roll": 180.0, "Pitch": 70.0, "Yaw": 90.0, "Grip": 90.0}   # 한계 값 칸의 처음 값
DEAD_RATIO = 0.05              # 비율 절댓값이 이보다 작으면 0 으로 본다
ASYM_RATIO = 0.05              # + / - 한계의 비율이 이만큼 다르면 비대칭으로 알린다


# ---- 계산 ------------------------------------------------------------------
def motor_deg(matrix, q):
    return [sum(matrix[i][j] * q[j] for j in range(4)) for i in range(4)]


def axes_from_motors(matrix, m):
    """모터 각도 -> 축 (행렬을 거꾸로 푼다). 특이하면 None."""
    A = [list(matrix[i]) + [m[i]] for i in range(4)]
    for c in range(4):
        p = max(range(c, 4), key=lambda r: abs(A[r][c]))
        if abs(A[p][c]) < 1e-9:
            return None
        A[c], A[p] = A[p], A[c]
        for r in range(c + 1, 4):
            f = A[r][c] / A[c][c]
            for k in range(c, 5):
                A[r][k] -= f * A[c][k]
    x = [0.0] * 4
    for c in range(3, -1, -1):
        x[c] = (A[c][4] - sum(A[c][k] * x[k] for k in range(c + 1, 4))) / A[c][c]
    return x


def analyze(limits, origins, current):
    """한계 기록 -> (새 행렬, 설명 줄들). 기록 없는 축은 현재 열을 그대로 둔다."""
    new = [list(r) for r in current]
    lines = ["모터 순서: " + " | ".join(f"ID{MOTOR_IDS[i]} {MOTOR_NAMES[i]}" for i in range(4)), ""]
    for j, a in enumerate(AXES):
        pts = limits.get(a) or {}
        if not pts:
            lines.append(f"{a:<5} 한계 미지정 - 현재 열 유지")
            continue
        sxy = [0.0] * 4
        sxx = 0.0
        ratios = {}
        for side in ("+", "-"):
            s = pts.get(side)
            if not s:
                continue
            v = s["axis_value"]
            dev = [(st - origins[i]) * DEG_PER_STEP for i, st in enumerate(s["motor_step"])]
            lines.append(f"{a:<5} {side} 한계 {v:+7.1f}도   모터 변위 "
                         + " ".join(f"{d:+7.1f}" for d in dev))
            for i in range(4):
                sxy[i] += dev[i] * v
            sxx += v * v
            if abs(v) > 1e-9:
                ratios[side] = [d / v for d in dev]
        if sxx < 1e-9:
            lines.append("      한계 값이 0 이라 비율을 구할 수 없음 - 현재 열 유지")
            continue
        col = [x / sxx for x in sxy]
        col = [0.0 if abs(c) < DEAD_RATIO else c for c in col]
        for i in range(4):
            new[i][j] = col[i]
        lines.append("      비율      " + " ".join(f"{c:+7.3f}" for c in col)
                     + "   (현재 " + " ".join(f"{current[i][j]:+.3f}" for i in range(4)) + ")")
        if "+" in ratios and "-" in ratios:
            gap = max(abs(p - n) for p, n in zip(ratios["+"], ratios["-"]))
            if gap > ASYM_RATIO:
                lines.append(f"      ! + / - 비율이 다름 (최대 차 {gap:.3f}) - 비선형이거나 원점이 어긋났을 수 있음")
    lines += ["", "MATRIX = ["]
    for i in range(4):
        lines.append("    [" + ", ".join(f"{new[i][j]:+.4f}" for j in range(4)) + "],"
                     f"   # 모터{MOTOR_IDS[i]} {MOTOR_NAMES[i]}")
    lines.append("]")
    for a in AXES:
        pts = limits.get(a) or {}
        vals = [s["axis_value"] for s in pts.values()]
        if vals:
            lines.append(f"{a} 한계: {min(vals):+.1f} ~ {max(vals):+.1f} 도")
    return new, lines


# ---- 슬라이더 코드에 반영 -------------------------------------------------------
_DIR = os.path.dirname(os.path.abspath(__file__))
_MOTOR_COMMENT = ["모터1 Pitch", "모터2 셰프트", "모터3 왼쪽 Jaw", "모터4 오른쪽 Jaw"]


def slider_limits(matrix, origins, limits, current):
    """한계 점 기록 -> 모터별 (최소, 최대) 변위. 모터는 자기 몫이 가장 큰 축(Roll/Pitch/Yaw)의 한계 점에서 읽는다.
    그 축의 + / - 점이 둘 다 없으면 current 를 그대로 둔다."""
    out = [tuple(x) for x in current]
    for i in range(4):
        j = max(range(3), key=lambda k: abs(matrix[i][k]))
        pts = limits.get(AXES[j]) or {}
        devs = [(s["motor_step"][i] - origins[i]) * DEG_PER_STEP for s in pts.values()]
        if len(devs) == 2:
            out[i] = (round(min(devs), 1), round(max(devs), 1))
    return out


def sync_to_slider(origins, matrix, limits) -> str:
    """new_axis_slider.py 와 new_motor_slider.py 의 ORIGINS / MATRIX / MOTOR_LIMIT 줄을 고쳐 쓴다."""
    import re
    done = []
    path = os.path.join(_DIR, "new_axis_slider.py")
    with open(path, encoding="utf-8") as f:
        src = f.read()
    sec = src.split("MOTOR_LIMIT = ")[1].split("LIMIT_MARGIN_DEG")[0]
    cur_limit = [(float(x), float(y)) for x, y in re.findall(r"\((-?[\d.]+), (-?[\d.]+)\)", sec)]
    lim = slider_limits(matrix, origins, limits, cur_limit)

    matrix = [[0.0 if abs(c) < DEAD_RATIO else c for c in r] for r in matrix]
    new_origins = "ORIGINS = [" + ", ".join(str(int(o)) for o in origins) + "]"
    src2, n1 = re.subn(r"^ORIGINS = \[[^\]]*\]", new_origins, src, count=1, flags=re.M)

    rows = []
    for i in range(4):
        body = ", ".join(f"{matrix[i][j]:+8.4f}" for j in range(4))
        rows.append(("MATRIX = [[" if i == 0 else "          [") + body + ("]]" if i == 3 else "],")
                    + f"     # {_MOTOR_COMMENT[i]}")
    src2, n2 = re.subn(r"^MATRIX = \[\[.*?\]\]     # [^\n]*", "\n".join(rows), src2, count=1, flags=re.M | re.S)

    why = ["Pitch +-70 한계 점", "Roll +-180 한계 점", "Yaw +-95 한계 점", "Yaw +-95 한계 점"]
    lrows = []
    for i in range(4):
        lrows.append(("MOTOR_LIMIT = [" if i == 0 else "               ") + f"({lim[i][0]}, {lim[i][1]})"
                     + ("]" if i == 3 else ",") + f"     # {_MOTOR_COMMENT[i]} <- {why[i]}")
    src2, n3 = re.subn(r"^MOTOR_LIMIT = \[.*?\]     # [^\n]*", "\n".join(lrows), src2, count=1, flags=re.M | re.S)
    if (n1, n2, n3) != (1, 1, 1):
        return f"[슬라이더 반영 실패] 줄을 못 찾음 (ORIGINS {n1}, MATRIX {n2}, MOTOR_LIMIT {n3}) - 슬라이더 파일은 그대로"
    compile(src2, path, "exec")                      # 문법이 깨졌으면 쓰지 않는다
    with open(path, "w", encoding="utf-8") as f:
        f.write(src2)
    done.append("new_axis_slider.py")

    mpath = os.path.join(_DIR, "new_motor_slider.py")
    with open(mpath, encoding="utf-8") as f:
        msrc = f.read()
    msrc2, n = re.subn(r"^ORIGINS = \[[^\]]*\]", new_origins, msrc, count=1, flags=re.M)
    if n == 1:
        compile(msrc2, mpath, "exec")
        with open(mpath, "w", encoding="utf-8") as f:
            f.write(msrc2)
        done.append("new_motor_slider.py")
    return "슬라이더 코드에 반영: " + ", ".join(done)


# ---- 창 --------------------------------------------------------------------
class App:
    def __init__(self, root: tk.Tk):
        self.root = root
        root.title("[NEW] 축 캘리브레이션")
        self.bus: Bus | None = None
        self.alive = [False] * 4
        self.torque = [False] * 4
        self.pos = [None] * 4
        self.load = [0] * 4
        self.temp = [None] * 4
        self.poll_i = 0
        self.round = 0
        self.over_since = [None] * 4

        self.origins = list(DEFAULT_ORIGINS)
        self.matrix = [list(r) for r in DEFAULT_MATRIX]
        self.limits: dict = {}
        self.sync_note = ""
        self._load()

        self.goal = [0.0] * 4                  # 모터 목표 (원점 기준 도)
        self.q = [0.0] * 4                     # 궤적이 지금 내는 값
        self.max_step_s = MAX_STEP_S
        self.t_last = time.perf_counter()
        self.sent = None
        self._lock = False                     # 프로그램이 슬라이더를 만질 때 콜백 차단

        self.mrows = []
        self.arows = {}
        self.proposed = [list(r) for r in self.matrix]
        self._build()
        self._refresh_analysis()
        self._connect()
        root.protocol("WM_DELETE_WINDOW", self._close)
        root.after(TICK_MS, self._tick)

    # -- 저장 --
    def _load(self) -> None:
        try:
            with open(CALIB_FILE, encoding="utf-8") as f:
                d = json.load(f)
            if len(d.get("origins", [])) == 4:
                self.origins = [int(x) for x in d["origins"]]
            if d.get("matrix") and len(d["matrix"]) == 4:
                self.matrix = [[float(x) for x in r] for r in d["matrix"]]
            self.limits = d.get("limits", {})
        except FileNotFoundError:
            pass
        except Exception as exc:
            print(f"{CALIB_FILE} 을 읽지 못했습니다: {exc}")

    def _save(self) -> None:
        try:
            with open(CALIB_FILE, "w", encoding="utf-8") as f:
                json.dump({"origins": self.origins, "matrix": self.matrix,
                           "limits": self.limits}, f, ensure_ascii=False, indent=2)
        except Exception as exc:
            self.status.set(f"[저장 실패] {exc}")
            return
        try:
            self.sync_note = sync_to_slider(self.origins, self.matrix, self.limits)
        except Exception as exc:
            self.sync_note = f"[슬라이더 반영 실패] {exc}"

    # -- UI --
    def _build(self) -> None:
        tk.Label(self.root, text="[NEW]  캘리브레이션 도구 - 결과는 calib_axis.json, 정리는 CALIBRATION.md",
                 bg="#ffe9a8", fg="#6a4b00").pack(fill="x")
        top = ttk.Frame(self.root, padding=8)
        top.pack(fill="x")
        ttk.Button(top, text="현재 자리에서 토크 ON", command=self.torque_on_here).pack(side="left")
        ttk.Button(top, text="전 축 0 (원점으로)", command=lambda: self._apply_goal([0.0] * 4)
                   ).pack(side="left", padx=6)
        ttk.Button(top, text="토크 OFF (역구동)",
                   command=lambda: self.torque_off("토크 OFF - 손으로 돌릴 수 있습니다")
                   ).pack(side="left")
        ttk.Button(top, text="현재 자리를 원점으로", command=self.set_origin).pack(side="left", padx=6)
        self.status = tk.StringVar(value="")
        ttk.Label(self.root, textvariable=self.status, padding=(8, 0), foreground="#555",
                  wraplength=700).pack(fill="x")

        mf = ttk.LabelFrame(self.root, text="모터 직접 (원점 기준 도)", padding=6)
        mf.pack(fill="x", padx=8, pady=4)
        for i in range(4):
            f = ttk.Frame(mf)
            f.pack(fill="x")
            ttk.Label(f, text=f"ID{MOTOR_IDS[i]} {MOTOR_NAMES[i]}", width=14).grid(row=0, column=0)
            var = tk.DoubleVar(value=0.0)
            sc = tk.Scale(f, from_=-180, to=180, resolution=0.5, orient="horizontal", length=420,
                          variable=var, showvalue=False, command=lambda _v, k=i: self._moved_motor(k))
            sc.grid(row=0, column=1)
            ent = ttk.Entry(f, width=7, justify="right")
            ent.insert(0, "0")
            ent.grid(row=0, column=2, padx=4)
            ent.bind("<Return>", lambda _e, k=i: self._typed_motor(k))
            ttk.Button(f, text="0", width=3, command=lambda k=i: self._set_motor(k, 0.0)).grid(row=0, column=3)
            info = tk.StringVar(value="-")
            ttk.Label(f, textvariable=info, font=("Consolas", 9), width=46).grid(row=0, column=4, padx=6)
            self.mrows.append({"var": var, "scale": sc, "entry": ent, "info": info})

        af = ttk.LabelFrame(self.root, text="움직임 (현재 행렬로 모터 4개 계산)", padding=6)
        af.pack(fill="x", padx=8, pady=4)
        for a in AXES:
            lo, hi = AXIS_UI[a]
            f = ttk.Frame(af)
            f.pack(fill="x", pady=2)
            ttk.Label(f, text=a, width=6).grid(row=0, column=0)
            var = tk.DoubleVar(value=0.0)
            sc = tk.Scale(f, from_=lo, to=hi, resolution=0.5, orient="horizontal", length=380,
                          variable=var, showvalue=False, command=lambda _v, ax=a: self._moved_axis(ax))
            sc.grid(row=0, column=1, columnspan=4)
            ent = ttk.Entry(f, width=7, justify="right")
            ent.insert(0, "0")
            ent.grid(row=0, column=5, padx=4)
            ent.bind("<Return>", lambda _e, ax=a: self._typed_axis(ax))
            ttk.Button(f, text="0", width=3, command=lambda ax=a: self._set_axis(ax, 0.0)).grid(row=0, column=6)
            ttk.Label(f, text="한계 값").grid(row=1, column=1, sticky="e")
            lim = ttk.Entry(f, width=7, justify="right")
            lim.insert(0, f"{NOMINAL[a]:g}")
            lim.grid(row=1, column=2, sticky="w")
            ttk.Button(f, text="＋ 한계 지정", command=lambda ax=a: self.mark_limit(ax, "+")).grid(row=1, column=3)
            ttk.Button(f, text="－ 한계 지정", command=lambda ax=a: self.mark_limit(ax, "-")).grid(row=1, column=4)
            note = tk.StringVar(value="")
            ttk.Label(f, textvariable=note, foreground="#777").grid(row=1, column=5, columnspan=3, sticky="w")
            self.arows[a] = {"var": var, "scale": sc, "entry": ent, "limit": lim, "note": note}

        sp = ttk.Frame(self.root, padding=(8, 0))
        sp.pack(fill="x")
        ttk.Label(sp, text="속도 상한 [step/s]").pack(side="left")
        self.speed_var = tk.DoubleVar(value=MAX_STEP_S)
        tk.Scale(sp, from_=50, to=MAX_STEP_S_HARD, resolution=10, orient="horizontal", length=360,
                 variable=self.speed_var,
                 command=lambda _v: setattr(self, "max_step_s", float(self.speed_var.get()))
                 ).pack(side="left", padx=8)

        rf = ttk.LabelFrame(self.root, text="분석 (한계 기록 -> 행렬)", padding=6)
        rf.pack(fill="both", expand=True, padx=8, pady=6)
        bt = ttk.Frame(rf)
        bt.pack(fill="x")
        ttk.Button(bt, text="분석 행렬 적용", command=self.apply_matrix).pack(side="left")
        ttk.Button(bt, text="한계 기록 전부 지우기", command=self.clear_limits).pack(side="left", padx=6)
        self.txt = tk.Text(rf, height=17, width=96, font=("Consolas", 9))
        self.txt.pack(fill="both", expand=True, pady=(4, 0))
        self._notes()

    def _notes(self) -> None:
        for a in AXES:
            pts = self.limits.get(a) or {}
            parts = [f"{s} {pts[s]['axis_value']:+g}도 기록됨" for s in ("+", "-") if s in pts]
            self.arows[a]["note"].set(" / ".join(parts))

    def _refresh_analysis(self) -> None:
        self.proposed, lines = analyze(self.limits, self.origins, self.matrix)
        lines.insert(0, "원점 ORIGINS = " + str(self.origins))
        self.txt.delete("1.0", "end")
        self.txt.insert("1.0", "\n".join(lines))
        self._notes()

    # -- 목표 / 슬라이더 --
    def _reach(self, i: int):
        return ((0 - self.origins[i]) * DEG_PER_STEP, (4095 - self.origins[i]) * DEG_PER_STEP)

    def _apply_goal(self, m, src_axis: str | None = None) -> None:
        """모터 목표 m(원점 기준 도)를 정하고 슬라이더/입력칸/축 표시를 맞춘다."""
        goal = []
        clipped = False
        for i, x in enumerate(m):
            lo, hi = self._reach(i)
            v = max(lo, min(hi, x))
            clipped = clipped or abs(v - x) > 1e-6
            goal.append(v)
        self.goal = goal
        self._lock = True
        try:
            for i in range(4):
                r = self.mrows[i]
                r["var"].set(goal[i])
                r["entry"].delete(0, "end")
                r["entry"].insert(0, f"{goal[i]:g}")
            axes = axes_from_motors(self.matrix, goal)
            if axes is not None:
                for a, v in zip(AXES, axes):
                    if a == src_axis:
                        continue
                    lo, hi = AXIS_UI[a]
                    r = self.arows[a]
                    r["var"].set(max(lo, min(hi, v)))
                    r["entry"].delete(0, "end")
                    r["entry"].insert(0, f"{v:.1f}")
        finally:
            self._lock = False
        if clipped:
            self.status.set("모터 step 범위(0~4095)를 넘는 목표라 잘랐습니다")

    def _moved_motor(self, i: int) -> None:
        if self._lock:
            return
        m = list(self.goal)
        m[i] = float(self.mrows[i]["var"].get())
        self._apply_goal(m)

    def _set_motor(self, i: int, deg: float) -> None:
        m = list(self.goal)
        m[i] = deg
        self._apply_goal(m)

    def _typed_motor(self, i: int) -> None:
        try:
            self._set_motor(i, float(self.mrows[i]["entry"].get()))
        except ValueError:
            self._apply_goal(self.goal)

    def _moved_axis(self, a: str) -> None:
        if self._lock:
            return
        q = [float(self.arows[x]["var"].get()) for x in AXES]
        self._apply_goal(motor_deg(self.matrix, q), src_axis=a)

    def _set_axis(self, a: str, value: float) -> None:
        r = self.arows[a]
        lo, hi = AXIS_UI[a]
        self._lock = True
        try:
            r["var"].set(max(lo, min(hi, value)))
        finally:
            self._lock = False
        q = [float(self.arows[x]["var"].get()) for x in AXES]
        q[AXES.index(a)] = value
        self._apply_goal(motor_deg(self.matrix, q))

    def _typed_axis(self, a: str) -> None:
        try:
            self._set_axis(a, float(self.arows[a]["entry"].get()))
        except ValueError:
            self._apply_goal(self.goal)

    # -- 연결 --
    def _connect(self) -> None:
        try:
            self.bus = Bus(PORT, BAUD)
        except Exception as exc:
            ports = ", ".join(p.device for p in list_ports.comports()) or "없음"
            self.status.set(f"연결 없음 - 계산만 보여줍니다 (시뮬). {PORT} 안 열림: {exc}   보이는 포트: {ports}")
            self.bus = None
            return
        for i, mid in enumerate(MOTOR_IDS):
            self.alive[i] = bool(self.bus.ping(mid))
            if self.alive[i]:
                self.bus.set_limit(mid, TORQUE_LIMIT)           # 토크 켜기 전에
                self.bus.set_torque(mid, False)
        missing = [str(MOTOR_IDS[i]) for i in range(4) if not self.alive[i]]
        if not any(self.alive):
            self.status.set(f"{PORT} 는 열렸지만 응답하는 모터가 없습니다 (시뮬로 동작).")
        elif missing:
            self.status.set(f"연결됨. 응답 없는 ID: {', '.join(missing)} - 토크/원점/한계 기록은 4개 전부 응답해야 합니다.")
        else:
            self.status.set("연결됨. 토크 OFF.")

    # -- 읽기 --
    def _read_pos(self, mid: int):
        for _ in range(3):
            r = self.bus.pos_load(mid)
            if r is not None:
                return r[0]
        return None

    def _read_all(self):
        if not self.bus or not all(self.alive):
            self.status.set("연결이 없거나 4개 모터가 전부 응답하지 않습니다.")
            return None
        pos = [self._read_pos(mid) for mid in MOTOR_IDS]
        if any(p is None for p in pos):
            self.status.set("위치를 읽지 못했습니다.")
            return None
        return pos

    # -- 토크 --
    def torque_on_here(self) -> None:
        pos = self._read_all()
        if pos is None:
            return
        for mid, p in zip(MOTOR_IDS, pos):          # 지금 자리를 목표로 먼저
            self.bus.move(mid, p, 200, 5)
        for i, mid in enumerate(MOTOR_IDS):
            self.bus.set_torque(mid, True)
            self.torque[i] = True
        self.pos = list(pos)
        m = [(p - self.origins[i]) * DEG_PER_STEP for i, p in enumerate(pos)]
        self._apply_goal(m)
        self.q = list(self.goal)                    # 궤적은 실측에서 출발
        self.sent = list(pos)
        self.t_last = time.perf_counter()
        self.status.set("토크 ON (현재 자리 유지)")

    def torque_off(self, why: str) -> None:
        still_on = []
        if self.bus:
            for i, mid in enumerate(MOTOR_IDS):
                if not self.alive[i]:
                    continue
                for _ in range(5):                  # 끄고 다시 읽어 확인, 안 꺼졌으면 재시도
                    try:
                        self.bus.set_torque(mid, False)
                        if self.bus.torque_reg(mid) == 0:
                            break
                    except Exception:
                        pass
                else:
                    still_on.append(str(mid))
        self.torque = [False] * 4
        self.over_since = [None] * 4
        self.sent = None
        if still_on:
            why += f"  [경고] ID {', '.join(still_on)} 토크가 꺼졌는지 확인 못 함 - 전원을 확인하세요"
        self.status.set(why)

    # -- 캘리브레이션 --
    def set_origin(self) -> None:
        pos = self._read_all()
        if pos is None:
            return
        self.origins = list(pos)
        self.q = [0.0] * 4
        if self.torque[0] and all(self.torque):
            self.sent = list(pos)                   # 지금 자리가 곧 0 도 -> 명령은 그대로
        self._apply_goal([0.0] * 4)
        self._save()
        self._refresh_analysis()
        self.status.set(f"원점 설정: ORIGINS = {self.origins}  (한계 기록은 step 으로 저장돼 새 원점 기준으로 다시 분석됨)" + "  |  " + self.sync_note)

    def mark_limit(self, a: str, side: str) -> None:
        pos = self._read_all()
        if pos is None:
            return
        try:
            mag = abs(float(self.arows[a]["limit"].get()))
        except ValueError:
            self.status.set(f"{a} 한계 값 칸에 숫자를 넣으세요")
            return
        v = mag if side == "+" else -mag
        self.limits.setdefault(a, {})[side] = {"axis_value": v, "motor_step": pos}
        self._save()
        self._refresh_analysis()
        self.status.set(f"{a} {side} 한계 {v:+g}도 기록: step {pos}" + "  |  " + self.sync_note)

    def apply_matrix(self) -> None:
        self.matrix = [list(r) for r in self.proposed]
        self._save()
        self._apply_goal(self.goal)                 # 모터는 그대로, 축 표시만 새 행렬로
        self._refresh_analysis()
        self.status.set("분석 행렬을 적용했습니다 (calib_axis.json 에 저장)" + "  |  " + self.sync_note)

    def clear_limits(self) -> None:
        self.limits = {}
        self._save()
        self._refresh_analysis()
        self.status.set("한계 기록을 지웠습니다")

    # -- 주기 --
    def _tick(self) -> None:
        try:
            self._trajectory()
            if self.bus:
                self._comm()
            self._show()
        except Exception as exc:
            self.torque_off(f"[오류] {exc} - 토크 OFF")
            if self.bus:
                self.bus.close()
            self.bus = None
        self.root.after(TICK_MS, self._tick)

    def _trajectory(self) -> None:
        """q 를 goal 쪽으로 직선으로. 가장 많이 도는 모터가 속도 상한을 안 넘게."""
        now = time.perf_counter()
        dt = max(0.0, min(DT_MAX, now - self.t_last))
        self.t_last = now
        e = [self.goal[i] - self.q[i] for i in range(4)]
        far = max(abs(x) for x in e) * STEP_PER_DEG
        if far < 0.3:
            self.q = list(self.goal)
            return
        s = min(1.0, self.max_step_s * dt / far)
        self.q = [self.q[i] + s * e[i] for i in range(4)]

    def _comm(self) -> None:
        if all(self.torque):
            cmd = [round(self.origins[i] + self.q[i] * STEP_PER_DEG) for i in range(4)]
            if any(c < 0 or c > 4095 for c in cmd):
                self.torque_off("[중단] 목표 step 이 0~4095 밖 - 토크 OFF")
                return
            if cmd != self.sent:
                self.bus.sync_move(MOTOR_IDS, cmd, SERVO_SPEED, SERVO_ACC)
                self.sent = cmd

        for _ in range(POLLS_PER_TICK):                  # 모터 둘씩 돌려 읽기
            i = self.poll_i
            self.poll_i = (self.poll_i + 1) % 4
            if self.poll_i == 0:
                self.round += 1
            if not self.alive[i]:
                continue
            r = self.bus.pos_load(MOTOR_IDS[i])
            if r is None:
                continue
            self.pos[i], self.load[i] = r
            if self.load[i] > LOAD_ABORT:
                self.torque_off(f"[중단] {MOTOR_NAMES[i]}(ID {MOTOR_IDS[i]}) 부하 "
                                f"{self.load[i]} > {LOAD_ABORT} - 전 모터 토크 OFF (역구동 가능)")
                return
            if self.torque[i] and self.load[i] > LOAD_SUSTAIN:
                now = time.perf_counter()
                if self.over_since[i] is None:
                    self.over_since[i] = now
                elif now - self.over_since[i] >= LOAD_SUSTAIN_S:
                    self.torque_off(f"[중단] {MOTOR_NAMES[i]}(ID {MOTOR_IDS[i]}) 부하 "
                                    f"{self.load[i]} > {LOAD_SUSTAIN} 가 {LOAD_SUSTAIN_S:g}초 지속 - "
                                    f"전 모터 토크 OFF (역구동 가능)")
                    return
            else:
                self.over_since[i] = None
            if self.poll_i == 0 and self.round % TEMP_EVERY == 0:
                self.temp[i] = self.bus.temp(MOTOR_IDS[i])
                if self.temp[i] is not None and self.temp[i] >= TEMP_ABORT_C:
                    self.torque_off(f"[중단] {MOTOR_NAMES[i]} 온도 {self.temp[i]}C - 전 모터 토크 OFF")
                    return

    def _show(self) -> None:
        for i in range(4):
            if self.bus and self.alive[i] and self.pos[i] is not None:
                t = self.temp[i]
                self.mrows[i]["info"].set(
                    f"실측 {(self.pos[i] - self.origins[i]) * DEG_PER_STEP:+7.1f}도 (step {self.pos[i]})"
                    f" 부하 {self.load[i]:3d} {'-' if t is None else str(t) + 'C'}"
                    f" {'ON' if self.torque[i] else 'OFF'}")
            else:
                self.mrows[i]["info"].set("-" if not self.bus else "응답 없음")

    def _close(self) -> None:
        try:
            self.torque_off("종료")
            if self.bus:
                self.bus.close()
        finally:
            self.root.destroy()


def main() -> None:
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
