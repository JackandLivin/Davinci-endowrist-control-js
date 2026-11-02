"""[NEW] new_for_fr3.py  -  Touch X 펜으로 엔도리스트 구동 (FR3 연동 준비 1단계)

    py -3 new_for_fr3.py          Touch X 로 (없으면 펜 시뮬 슬라이더로)
    py -3 new_for_fr3.py --sim    Touch X 가 있어도 시뮬로

new_axis_slider.py 의 창(App)에 **펜 입력**을 얹은 것이다. 모터 통신, 행렬, 한계 처리(resolve),
토크/부하/온도 안전, 궤적은 전부 new_axis_slider.py 것을 그대로 쓴다 (그 파일이 같은 폴더에 있어야 한다).
슬라이더는 그대로 남아 있고, 펜 제어 중에는 펜이 정한 값을 따라간다.

이번 단계에서 하는 것
    - 펜의 **회전**이 팁 자세(Roll / Pitch / Yaw)가 된다.
    - 펜 버튼 2개로 Grip 을 열고 닫는다 (누르고 있는 동안 변하고, 떼면 그 자리 유지).
    - 한계를 넘는 입력이 와도 모터가 한계를 과하게 쓰지 않는다 (아래 '한계').
    FR3 는 아직 없다. 펜 **위치**는 읽어서 보여주기만 한다 (다음 단계에서 FR3 로 보낸다).

회전 매핑
    팁 자세 = Rz(Roll) Rx(Pitch) Ry(Yaw)  (셰프트 회전 -> 손목 Pitch -> Jaw Yaw 순서).
    제어를 시작하는 순간의 펜 자세를 기준으로 삼고, 그때 팁 자세에 펜이 돌아간 만큼을 곱한다.
        목표 자세 = (시작할 때 팁 자세) x (기준 펜 자세)^-1 x (지금 펜 자세)
    그래서 시작할 때 튀지 않고, 펜을 다시 쥐어도(클러치) 이어서 움직인다.
    펜 좌표축과 팁 축이 어떻게 대응하는지는 아래 PEN_TO_TIP, ANGLE_SIGN 으로 맞춘다.

제어 시작 / 정지 (클러치)
    - [펜 제어 시작/정지] 버튼, F2, 또는 **펜 버튼 두 개를 0.7초 누르고 있기**.
    - 시작하려면 토크가 켜져 있어야 한다 (연결이 있을 때). [현재 자리에서 토크 ON] 먼저.
    - 토크 OFF, 시퀀스, 전 축 0 은 펜 제어를 멈춘다 (안전 중단 때도 마찬가지).

한계
    1) 부드러운 한계: 각 축은 한계 SOFT_ZONE_DEG 안쪽부터 서서히 눌려서(tanh) 한계에 점근한다.
       펜이 아무리 멀리 가도 한계를 못 넘고, 한계 근처에서 모터가 급하게 박히지 않는다.
       Yaw 한계는 그 순간의 Grip 에서 두 Jaw 가 허용하는 범위를 쓴다.
    2) Grip 은 버튼으로 적분하므로 GRIP_MIN ~ GRIP_USER_MAX 에서 멈춘다 (더 눌러도 쌓이지 않는다).
    3) 마지막 그물은 new_axis_slider.resolve (Jaw 두 개 한계, 벌림 우선) 와 궤적 속도 상한,
       부하/온도 차단이다.
    4) 펜 신호가 끊기거나 읽기에 실패하면 펜 제어를 멈추고 그 자리에 선다.
    5) Pitch 가 +-GIMBAL_DEG 를 넘으면 Roll/Yaw 분해가 불안정해지므로 Roll/Yaw 는 직전 값을 유지한다.

Touch X 읽기
    OpenHaptics 의 hd.dll (Touch Device Driver / OpenHaptics 설치 시 들어옴) 을 ctypes 로 부른다.
    pip 패키지가 필요 없다. 아래 HD_* 상수는 hdDefines.h 에서 가져온 값이지만 이 PC 에
    OpenHaptics 가 없어서 실기로 확인하지 못했다. 값이 이상하면 [펜] 칸에 오류가 뜬다.
    확인 위치: OpenHaptics 설치 폴더의 Developer/<버전>/include/HD/hdDefines.h
"""
from __future__ import annotations

import argparse
import ctypes
import math
import time
import tkinter as tk
from dataclasses import dataclass
from tkinter import ttk

import numpy as np
from scipy.spatial.transform import Rotation as Rot

import new_axis_slider as base
from new_axis_slider import AXES, GRIP_MAX, GRIP_MIN, RANGE, yaw_interval

# ---- 펜 매핑 (실기로 맞춰 갈 값) -----------------------------------------------
# 펜 좌표계의 벡터를 팁 좌표계(z = 셰프트 축, x = Pitch 축, y = Yaw 축)로 보내는 회전.
# 항등이면 펜의 z 축 회전이 Roll, x 축 회전이 Pitch, y 축 회전이 Yaw.
# Touch X 의 HD 좌표는 x 오른쪽, y 위, z 사용자 쪽이다. 펜이 가리키는 축에 맞춰 바꿀 것.
PEN_TO_TIP = Rot.from_matrix(np.eye(3))
ANGLE_SIGN = {"Roll": 1.0, "Pitch": 1.0, "Yaw": 1.0}    # 방향이 반대면 -1
ANGLE_GAIN = 1.0               # 펜 회전 -> 팁 회전 배율 (회전 벡터 크기에 곱한다)

BTN_CLOSE = 1                  # 이 펜 버튼을 누르면 Grip 이 닫힌다 (1 또는 2)
BTN_OPEN = 2                   # 이 펜 버튼을 누르면 Grip 이 열린다
GRIP_RATE = 60.0               # 버튼을 누르고 있을 때 Grip 이 변하는 속도 [도/초]
GRIP_USER_MAX = 90.0           # 펜으로 벌릴 수 있는 Grip 상한 (GRIP_MAX 180 보다 작게)

SOFT_ZONE_DEG = 10.0           # 한계 안쪽 이 폭부터 서서히 누른다
OVER_WARN_DEG = 15.0           # 펜 요청이 한계를 이만큼 넘으면 경고를 띄운다
GIMBAL_DEG = 80.0              # Pitch 가 이걸 넘으면 Roll/Yaw 는 직전 값 유지
CLUTCH_HOLD_S = 0.7            # 펜 버튼 두 개를 이만큼 누르고 있으면 제어 시작/정지
PEN_DT_MAX = 0.1

# ---- OpenHaptics HD API (hdDefines.h) ------------------------------------------
HD_SUCCESS = 0
HD_CALLBACK_DONE = 0
HD_INVALID_HANDLE = 0xFFFFFFFF
HD_CURRENT_BUTTONS = 0x2000
HD_CURRENT_TRANSFORM = 0x2052            # 4x4, 열 우선. 이동은 [12..14] (mm)
HD_DEFAULT_SCHEDULER_PRIORITY = 32767
HD_BUTTON_BIT = {1: 1 << 0, 2: 1 << 1}


@dataclass
class PenState:
    rot: Rot
    pos: tuple[float, float, float]     # mm
    b1: bool
    b2: bool


def soft_clip(x: float, lo: float, hi: float, zone: float) -> float:
    """[lo, hi] 안은 그대로, 양끝 zone 안쪽부터 tanh 로 눌러서 lo / hi 에 점근한다 (넘지 않는다)."""
    zone = max(1e-6, min(zone, (hi - lo) / 2.0))
    a, b = lo + zone, hi - zone
    if x > b:
        return b + zone * math.tanh((x - b) / zone)
    if x < a:
        return a - zone * math.tanh((a - x) / zone)
    return x


def tip_rot(q: dict) -> Rot:
    return Rot.from_euler("ZXY", [ANGLE_SIGN["Roll"] * q["Roll"],
                                  ANGLE_SIGN["Pitch"] * q["Pitch"],
                                  ANGLE_SIGN["Yaw"] * q["Yaw"]], degrees=True)


def tip_angles(rot: Rot) -> dict:
    e = rot.as_euler("ZXY", degrees=True)
    return {"Roll": ANGLE_SIGN["Roll"] * e[0],
            "Pitch": ANGLE_SIGN["Pitch"] * e[1],
            "Yaw": ANGLE_SIGN["Yaw"] * e[2]}


# ---- 펜 장치 -----------------------------------------------------------------
class SimPen:
    """장치 없이 시험하는 펜. 창의 시뮬 슬라이더 / 버튼이 값을 정한다."""
    name = "펜 시뮬"
    simulated = True

    def __init__(self) -> None:
        self.ang = [0.0, 0.0, 0.0]      # 펜 좌표계에서 Rz Rx Ry [도]
        self.btn = [False, False]

    def read(self) -> PenState:
        rot = Rot.from_euler("ZXY", self.ang, degrees=True)
        return PenState(rot, (0.0, 0.0, 0.0), self.btn[0], self.btn[1])

    def close(self) -> None:
        pass


class TouchX:
    """3D Systems Touch X (OpenHaptics HD API, ctypes). 읽기만 한다 (힘 출력 없음)."""
    name = "Touch X"
    simulated = False

    class _ErrorInfo(ctypes.Structure):
        _fields_ = [("errorCode", ctypes.c_uint), ("hHD", ctypes.c_uint),
                    ("internalErrorCode", ctypes.c_int)]

    def __init__(self) -> None:
        loader = getattr(ctypes, "WinDLL", ctypes.CDLL)
        self.hd = None
        errs = []
        for dll in ("hd.dll", "hd", "libHD.so"):
            try:
                self.hd = loader(dll)
                break
            except OSError as exc:
                errs.append(f"{dll}: {exc}")
        if self.hd is None:
            raise RuntimeError("hd.dll 을 못 찾았습니다 (OpenHaptics / Touch 드라이버 설치 필요). "
                               + "; ".join(errs))
        hd = self.hd
        hd.hdInitDevice.argtypes = [ctypes.c_char_p]
        hd.hdInitDevice.restype = ctypes.c_uint
        hd.hdGetError.restype = self._ErrorInfo
        hd.hdGetErrorString.argtypes = [ctypes.c_uint]
        hd.hdGetErrorString.restype = ctypes.c_char_p
        hd.hdStartScheduler.restype = None
        hd.hdStopScheduler.restype = None
        hd.hdDisableDevice.argtypes = [ctypes.c_uint]
        hd.hdBeginFrame.argtypes = [ctypes.c_uint]
        hd.hdEndFrame.argtypes = [ctypes.c_uint]
        hd.hdGetDoublev.argtypes = [ctypes.c_uint, ctypes.POINTER(ctypes.c_double)]
        hd.hdGetIntegerv.argtypes = [ctypes.c_uint, ctypes.POINTER(ctypes.c_int)]
        self._cb_type = ctypes.CFUNCTYPE(ctypes.c_uint, ctypes.c_void_p)
        hd.hdScheduleSynchronous.argtypes = [self._cb_type, ctypes.c_void_p, ctypes.c_ushort]
        hd.hdScheduleSynchronous.restype = ctypes.c_ulong

        self.h = hd.hdInitDevice(None)
        self._check("hdInitDevice")
        if self.h == HD_INVALID_HANDLE:
            raise RuntimeError("Touch X 를 열지 못했습니다 (연결 / Touch Setup 확인)")
        hd.hdStartScheduler()
        self._check("hdStartScheduler")

        self._m = (ctypes.c_double * 16)()
        self._b = ctypes.c_int(0)
        self._cb = self._cb_type(self._servo)       # 참조를 들고 있어야 한다
        self.read()                                 # 값이 말이 되는지 한 번 확인

    def _check(self, where: str) -> None:
        err = self.hd.hdGetError()
        if err.errorCode != HD_SUCCESS:
            msg = self.hd.hdGetErrorString(err.errorCode)
            raise RuntimeError(f"{where}: {msg.decode(errors='replace') if msg else err.errorCode}")

    def _servo(self, _data) -> int:
        """서보 스레드에서 도는 콜백. 현재 변환과 버튼을 복사해 둔다."""
        hd = self.hd
        hd.hdBeginFrame(self.h)
        hd.hdGetDoublev(HD_CURRENT_TRANSFORM, self._m)
        hd.hdGetIntegerv(HD_CURRENT_BUTTONS, ctypes.byref(self._b))
        hd.hdEndFrame(self.h)
        return HD_CALLBACK_DONE

    def read(self) -> PenState:
        self.hd.hdScheduleSynchronous(self._cb, None, HD_DEFAULT_SCHEDULER_PRIORITY)
        self._check("읽기")
        m = np.array(self._m, dtype=float)
        R = np.array([[m[j * 4 + i] for j in range(3)] for i in range(3)])
        if not np.allclose(R @ R.T, np.eye(3), atol=1e-2) or not 0.99 < np.linalg.det(R) < 1.01:
            raise RuntimeError("펜 회전 행렬이 정상이 아닙니다 (HD_CURRENT_TRANSFORM 상수 확인)")
        b = self._b.value
        return PenState(Rot.from_matrix(R), (m[12], m[13], m[14]),
                        bool(b & HD_BUTTON_BIT[1]), bool(b & HD_BUTTON_BIT[2]))

    def close(self) -> None:
        try:
            self.hd.hdStopScheduler()
            self.hd.hdDisableDevice(self.h)
        except Exception:
            pass


# ---- 창 --------------------------------------------------------------------
class PenApp(base.App):
    def __init__(self, root: tk.Tk, pen, pen_note: str = ""):
        self.pen = pen
        self.pen_note = pen_note
        self.pen_engaged = False
        self.pen_ref = Rot.identity()          # 시작할 때의 펜 자세
        self.pen_R0 = Rot.identity()           # 시작할 때의 팁 자세
        self.pen_grip = 0.0                    # 버튼으로 적분하는 Grip
        self.pen_last = {"Roll": 0.0, "Yaw": 0.0}      # 직전 분해값 (Roll 풀기 / 짐벌 대비)
        self.pen_t = time.perf_counter()
        self.both_since = None
        self.both_fired = False
        self.pen_line = tk.StringVar(master=root, value="")
        self.pen_rel = tk.StringVar(master=root, value="")
        self.pen_warn = tk.StringVar(master=root, value="")
        super().__init__(root)
        root.title("[NEW] Touch X -> 엔도리스트 (FR3 연동 준비)")
        root.bind("<F2>", lambda _e: self.pen_toggle())

    # -- UI --
    def _build(self) -> None:
        super()._build()
        f = ttk.LabelFrame(self.root, text=f"펜: {self.pen.name}", padding=6)
        f.pack(fill="x", padx=8, pady=4, before=self.root.winfo_children()[0])
        top = ttk.Frame(f)
        top.pack(fill="x")
        self.pen_btn = ttk.Button(top, text="펜 제어 시작 (F2)", command=self.pen_toggle)
        self.pen_btn.pack(side="left")
        ttk.Label(top, text=f"   또는 펜 버튼 두 개를 {CLUTCH_HOLD_S:g}초 누르기   "
                  f"[버튼{BTN_CLOSE}=닫기  버튼{BTN_OPEN}=열기]", foreground="#555").pack(side="left")
        if self.pen_note:
            ttk.Label(f, text=self.pen_note, foreground="#a33", wraplength=620).pack(anchor="w")
        ttk.Label(f, textvariable=self.pen_line, font=("Consolas", 9)).pack(anchor="w", pady=(4, 0))
        ttk.Label(f, textvariable=self.pen_rel, font=("Consolas", 9), foreground="#555").pack(anchor="w")
        ttk.Label(f, textvariable=self.pen_warn, foreground="#a33", wraplength=620).pack(anchor="w")
        if self.pen.simulated:
            sim = ttk.LabelFrame(f, text="펜 시뮬 (펜 좌표계 회전 [도])", padding=4)
            sim.pack(fill="x", pady=(6, 0))
            for k, (name, lo, hi) in enumerate((("z축", -180, 180), ("x축", -90, 90), ("y축", -90, 90))):
                tk.Scale(sim, from_=lo, to=hi, resolution=1, orient="horizontal", length=420,
                         label=name, command=lambda v, k=k: self.pen.ang.__setitem__(k, float(v))
                         ).pack(anchor="w")
            bt = ttk.Frame(sim)
            bt.pack(anchor="w", pady=(4, 0))
            for k in (0, 1):
                b = ttk.Button(bt, text=f"펜 버튼 {k + 1} (누르고 있기)")
                b.pack(side="left", padx=(0, 6))
                b.bind("<ButtonPress-1>", lambda _e, k=k: self.pen.btn.__setitem__(k, True))
                b.bind("<ButtonRelease-1>", lambda _e, k=k: self.pen.btn.__setitem__(k, False))

    # -- 펜 제어 시작 / 정지 --
    def pen_toggle(self) -> None:
        if self.pen_engaged:
            self._pen_stop()
            self.status.set("펜 제어 정지 - 그 자리에 섭니다")
        else:
            self._pen_start()

    def _pen_start(self) -> None:
        if self.bus and not all(self.torque):
            self.status.set("토크가 꺼져 있어 펜 제어를 시작하지 않았습니다 ([현재 자리에서 토크 ON] 먼저)")
            return
        s = self.pen.read()
        self.cancel_sequence()
        self.live.set(True)
        self.pen_ref = s.rot
        self.pen_R0 = tip_rot(self.q)
        self.pen_grip = max(GRIP_MIN, min(GRIP_USER_MAX, self.q["Grip"]))
        self.pen_last = {"Roll": self.q["Roll"], "Yaw": self.q["Yaw"]}
        self.pen_t = time.perf_counter()
        self.pen_engaged = True
        self.pen_btn.config(text="펜 제어 정지 (F2)")
        self.status.set("펜 제어 시작" + ("" if self.bus else " (시뮬)"))

    def _pen_stop(self) -> None:
        if not self.pen_engaged:
            return
        self.pen_engaged = False
        self.pen_btn.config(text="펜 제어 시작 (F2)")
        for a in AXES:                              # 지금 궤적이 있는 자리에서 선다
            self._put(a, self.q[a])
        self._update_goal(force=True)
        self.pen_warn.set("")

    # -- 기존 동작과 겹치는 것은 펜 제어를 먼저 멈춘다 --
    def _user_set(self, a: str, value: float) -> None:
        if self.pen_engaged:
            return                                  # 펜 제어 중에는 슬라이더 입력을 받지 않는다
        super()._user_set(a, value)

    def torque_on_here(self) -> None:
        self._pen_stop()
        super().torque_on_here()

    def torque_off(self, why: str) -> None:
        self._pen_stop()
        super().torque_off(why)

    def zero_all(self) -> None:
        self._pen_stop()
        super().zero_all()

    def run_sequence(self) -> None:
        self._pen_stop()
        super().run_sequence()

    # -- 주기 --
    def _tick(self) -> None:
        try:
            self._pen_tick()
        except Exception as exc:
            self._pen_stop()
            self.pen_line.set(f"펜 오류: {exc}")
            self.status.set(f"[펜 오류] {exc} - 펜 제어 중지, 그 자리 유지")
        super()._tick()

    def _pen_tick(self) -> None:
        s = self.pen.read()
        now = time.perf_counter()
        self._pen_clutch(s, now)
        if self.pen_engaged:
            self._pen_drive(s, now)
        self.pen_t = now
        self._pen_show(s)

    def _pen_clutch(self, s: PenState, now: float) -> None:
        """펜 버튼 두 개를 CLUTCH_HOLD_S 동안 누르고 있으면 제어 시작/정지를 뒤집는다."""
        if s.b1 and s.b2:
            if self.both_since is None:
                self.both_since = now
            elif not self.both_fired and now - self.both_since >= CLUTCH_HOLD_S:
                self.both_fired = True
                self.pen_toggle()
        else:
            self.both_since = None
            self.both_fired = False

    def _pen_drive(self, s: PenState, now: float) -> None:
        dt = max(0.0, min(PEN_DT_MAX, now - self.pen_t))

        # 회전: 시작 때 팁 자세 x 펜이 돌아간 만큼
        rel_pen = self.pen_ref.inv() * s.rot
        rel_tip = PEN_TO_TIP * rel_pen * PEN_TO_TIP.inv()
        rel_tip = Rot.from_rotvec(rel_tip.as_rotvec() * ANGLE_GAIN)
        ang = tip_angles(self.pen_R0 * rel_tip)
        if abs(ang["Pitch"]) > GIMBAL_DEG:          # 분해가 불안정한 자리 - Roll / Yaw 유지
            ang["Roll"], ang["Yaw"] = self.pen_last["Roll"], self.pen_last["Yaw"]
        else:                                       # Roll 은 직전 값에 가까운 쪽(+-360)으로 푼다
            ang["Roll"] += 360.0 * round((self.pen_last["Roll"] - ang["Roll"]) / 360.0)
        self.pen_last = {"Roll": ang["Roll"], "Yaw": ang["Yaw"]}

        # Grip: 버튼으로 적분. 한계에서 멈추고 쌓이지 않는다
        d = (1.0 if self._btn(s, BTN_OPEN) else 0.0) - (1.0 if self._btn(s, BTN_CLOSE) else 0.0)
        self.pen_grip = max(GRIP_MIN, min(min(GRIP_MAX, GRIP_USER_MAX), self.pen_grip + d * GRIP_RATE * dt))

        # 부드러운 한계
        req = {"Roll": ang["Roll"], "Pitch": ang["Pitch"], "Yaw": ang["Yaw"], "Grip": self.pen_grip}
        out = dict(req)
        for a in ("Roll", "Pitch"):
            out[a] = soft_clip(req[a], *RANGE[a], SOFT_ZONE_DEG)
        lo, hi = yaw_interval(out["Grip"])
        if lo > hi:
            lo, hi = RANGE["Yaw"]
        out["Yaw"] = soft_clip(req["Yaw"], lo, hi, SOFT_ZONE_DEG)

        over = []
        for a, (l, h) in (("Roll", RANGE["Roll"]), ("Pitch", RANGE["Pitch"]), ("Yaw", (lo, hi))):
            if req[a] > h + OVER_WARN_DEG or req[a] < l - OVER_WARN_DEG:
                over.append(f"{a} 펜 {req[a]:+.0f}도 -> {out[a]:+.1f}도")
        self.pen_warn.set("한계 밖 - " + " / ".join(over) + "  (펜을 되돌리거나 다시 잡으세요)" if over else "")

        for a in AXES:
            self._put(a, out[a])
        self._update_goal()

    @staticmethod
    def _btn(s: PenState, n: int) -> bool:
        return s.b1 if n == 1 else s.b2

    def _pen_show(self, s: PenState) -> None:
        on = "제어 중" if self.pen_engaged else "대기"
        self.pen_line.set(f"[{on}]  위치 x{s.pos[0]:+7.1f} y{s.pos[1]:+7.1f} z{s.pos[2]:+7.1f} mm"
                          f"   버튼 {int(s.b1)}{int(s.b2)}   Grip {self.pen_grip:5.1f}")
        rel = tip_angles(PEN_TO_TIP * (self.pen_ref.inv() * s.rot) * PEN_TO_TIP.inv())
        raw = tip_angles(PEN_TO_TIP * s.rot * PEN_TO_TIP.inv())
        src = rel if self.pen_engaged else raw
        label = "시작 대비 회전" if self.pen_engaged else "펜 자세(좌표계 기준)"
        self.pen_rel.set(f"{label}: Roll {src['Roll']:+7.1f}  Pitch {src['Pitch']:+7.1f}  Yaw {src['Yaw']:+7.1f}")

    def _close(self) -> None:
        try:
            self.pen.close()
        finally:
            super()._close()


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", action="store_true", help="Touch X 대신 시뮬 펜")
    args = ap.parse_args()
    note = ""
    if args.sim:
        pen = SimPen()
    else:
        try:
            pen = TouchX()
        except Exception as exc:
            pen, note = SimPen(), f"Touch X 를 못 열어 시뮬로 시작합니다: {exc}"
    root = tk.Tk()
    PenApp(root, pen, note)
    root.mainloop()


if __name__ == "__main__":
    main()
