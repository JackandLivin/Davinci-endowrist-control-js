"""fr3_endowrist.py  -  Linux: Touch X 펜 -> 엔도리스트 손목 (FR3 와 같이 구동)

    python3 fr3_endowrist.py                   touch_bridge 공유 메모리 + 서보 포트 자동 찾기
    python3 fr3_endowrist.py --port /dev/ttyUSB0
    python3 fr3_endowrist.py --sim             펜 시뮬 (touch_bridge 없이)
    python3 fr3_endowrist.py --check           창 없이 포트 / 펜 / 모터 상태만 확인

new_for_fr3.py (Windows) 를 이 PC 에 맞게 옮긴 것이다. 모터 통신, 행렬, 한계(resolve), 토크/부하/온도
안전, 궤적은 new_axis_slider.py 를 그대로 쓰고, 펜 회전 계산도 new_for_fr3.py 와 같다.
원본 두 파일은 Windows 용으로 그대로 둔다.

Windows 판과 다른 것
    1) 펜: hd.dll 을 직접 열지 않고 touch_bridge 의 공유 메모리(/dev/shm/touch_bridge_right)를 읽는다.
       Touch 는 한 프로그램만 열 수 있는데, FR3 텔레옵(touch_teleop_node)이 같은 블록을 읽기 때문이다.
       회전은 같은 HD_CURRENT_TRANSFORM 이라 PEN_TO_TIP / ANGLE_SIGN 은 Windows 값 그대로다.
    2) scipy 를 쓰지 않는다 (이 PC 는 ~/.local 의 numpy 2.2 와 시스템 scipy 1.8 이 안 맞아 import 가 깨진다).
       필요한 회전 계산만 아래 Rot 에 numpy 로 옮겼다.
    3) 포트: COM3 대신 --port, 안 주면 USB 시리얼이 정확히 하나일 때만 그걸 쓴다.
    4) 버튼을 FR3 텔레옵과 맞췄다.
           앞(검은) 버튼 누르는 동안  손목이 펜 회전을 따라간다. FR3 도 같은 버튼으로 팁 위치를 따라간다.
                                     놓으면 그 자리에 서고, 다시 누르면 그 자세에서 이어서 (래칫).
           뒤(흰) 버튼 누르는 동안    Grip 이 열린다 (GRIP_RATE). 놓으면 GRIP_CLOSED 로 닫힌다.
       Windows 판의 '두 버튼 0.7 초 = 시작/정지' 는 없앴다 (앞 버튼이 클러치라서 겹친다).
       대신 창의 [펜 제어 켜기] (F2) 로 켜야 버튼이 먹는다. 켜기 전에는 펜을 만져도 손목이 안 움직인다.

셰프트 회전(Roll)은 엔도리스트 모터(ID2)가 맡는다. FR3 쪽 텔레옵은 --roll-scale 0 으로 띄워서
펜 비틀림이 FR3 7축으로 가지 않게 한다 (RUN_FR3_LINUX.md).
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

import argparse
import glob
import math
import mmap
import os
import struct
import time
import tkinter as tk
from dataclasses import dataclass
from tkinter import ttk

import numpy as np
from serial.tools import list_ports

import new_axis_slider as base
from new_axis_slider import AXES, GRIP_MAX, GRIP_MIN, MOTOR_IDS, RANGE, yaw_interval


# ---- 회전 (scipy Rotation 에서 쓰던 것만) ----------------------------------------
def _rx(d: float) -> np.ndarray:
    c, s = math.cos(math.radians(d)), math.sin(math.radians(d))
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def _ry(d: float) -> np.ndarray:
    c, s = math.cos(math.radians(d)), math.sin(math.radians(d))
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def _rz(d: float) -> np.ndarray:
    c, s = math.cos(math.radians(d)), math.sin(math.radians(d))
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


class Rot:
    """3x3 회전 행렬. scipy 의 Rotation 과 같은 뜻으로 쓴다 (a * b = a 다음 b, 내재 회전)."""

    def __init__(self, m: np.ndarray):
        self.m = np.asarray(m, dtype=float)

    @classmethod
    def identity(cls) -> "Rot":
        return cls(np.eye(3))

    @classmethod
    def from_matrix(cls, m) -> "Rot":
        # 수치 오차를 SVD 로 가장 가까운 회전 행렬에 붙인다
        u, _s, vt = np.linalg.svd(np.asarray(m, dtype=float))
        r = u @ vt
        if np.linalg.det(r) < 0:
            u[:, -1] *= -1
            r = u @ vt
        return cls(r)

    @classmethod
    def from_euler_zxy(cls, z: float, x: float, y: float) -> "Rot":
        """scipy from_euler('ZXY', [z, x, y], degrees=True) 와 같다: Rz(z) Rx(x) Ry(y)."""
        return cls(_rz(z) @ _rx(x) @ _ry(y))

    def as_euler_zxy(self) -> tuple[float, float, float]:
        """scipy as_euler('ZXY', degrees=True). 가운데(x)는 -90 ~ 90."""
        m = self.m
        x = math.asin(max(-1.0, min(1.0, m[2, 1])))
        if abs(m[2, 1]) < 1.0 - 1e-9:
            z = math.atan2(-m[0, 1], m[1, 1])
            y = math.atan2(-m[2, 0], m[2, 2])
        else:                                   # 짐벌 락: scipy 처럼 셋째 각을 0 으로
            z = math.atan2(m[1, 0], m[0, 0])
            y = 0.0
        return math.degrees(z), math.degrees(x), math.degrees(y)

    @classmethod
    def from_rotvec(cls, v) -> "Rot":
        v = np.asarray(v, dtype=float)
        th = float(np.linalg.norm(v))
        if th < 1e-12:
            return cls.identity()
        k = v / th
        K = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
        return cls(np.eye(3) + math.sin(th) * K + (1.0 - math.cos(th)) * (K @ K))

    def as_rotvec(self) -> np.ndarray:
        m = self.m
        c = max(-1.0, min(1.0, (np.trace(m) - 1.0) / 2.0))
        th = math.acos(c)
        if th < 1e-9:
            return np.zeros(3)
        if th > math.pi - 1e-6:                 # 180 도 근처: 대칭부에서 축을 구한다
            k = np.sqrt(np.maximum(0.0, (np.diag(m) + 1.0) / 2.0))
            i = int(np.argmax(k))
            if k[i] > 1e-9:
                for j in range(3):
                    if j != i:
                        k[j] = math.copysign(k[j], m[i, j] + m[j, i])
            return k / np.linalg.norm(k) * th
        w = np.array([m[2, 1] - m[1, 2], m[0, 2] - m[2, 0], m[1, 0] - m[0, 1]])
        return w / (2.0 * math.sin(th)) * th

    def inv(self) -> "Rot":
        return Rot(self.m.T)

    def __mul__(self, other: "Rot") -> "Rot":
        return Rot(self.m @ other.m)


# ---- 펜 매핑 (new_for_fr3.py 와 같은 값) -------------------------------------------
# 펜 좌표계의 벡터를 팁 좌표계(z = 셰프트 축, x = Pitch 축, y = Yaw 축)로 보내는 회전.
PEN_TO_TIP = Rot.identity()
ANGLE_SIGN = {"Roll": -1.0, "Pitch": 1.0, "Yaw": -1.0}   # 방향이 반대면 -1 (실기: Roll, Yaw 가 반대여서 -1)
FOLLOW_STEP_S = 800.0          # 가장 많이 도는 모터의 속도 상한 [step/s]. 슬라이더 기본 400 은 펜을 못 따라간다 (창에서 조절 가능, 최대 1000)
ANGLE_GAIN = 1.0               # 펜 회전 -> 팁 회전 배율

GRIP_RATE = 60.0               # 흰 버튼을 누르고 있을 때 Grip 이 변하는 속도 [도/초]
GRIP_USER_MAX = 90.0           # 펜으로 벌릴 수 있는 Grip 상한 (GRIP_MAX 180 보다 작게)
GRIP_CLOSED = -10.0            # 흰 버튼을 놓으면 돌아가는 Grip (0 = 닫힘, 음수 = 더 꽉). 2026-11-29: 0 -> -5 -> -10 (양팔, 카테터를 밀 때 미끄러져서. GRIP_MIN 과 같다)

SOFT_ZONE_DEG = 10.0           # 한계 안쪽 이 폭부터 서서히 누른다
OVER_WARN_DEG = 15.0           # 펜 요청이 한계를 이만큼 넘으면 경고
GIMBAL_DEG = 80.0              # Pitch 가 이걸 넘으면 Roll/Yaw 는 직전 값 유지
PEN_DT_MAX = 0.1

# ---- touch_bridge 공유 메모리 (Rosota-Simulator/touch_bridge.c) ----------------------
SHM_MAGIC = 0x54424147
OFF_MAGIC, OFF_SEQ, OFF_BUTTONS = 0, 8, 12
OFF_POS, OFF_TF, OFF_STAMP = 16, 40, 192
SHM_SIZE = 240
SHM_STALE_S = 0.25             # 이보다 오래된 펜 값은 끊긴 것으로 본다
BTN_FRONT, BTN_BACK = 0x1, 0x2  # 앞(검은) = 클러치, 뒤(흰) = Grip  (touch_teleop_node 와 같은 비트)


@dataclass
class PenState:
    rot: Rot
    pos: tuple[float, float, float]     # mm
    front: bool
    back: bool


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
    return Rot.from_euler_zxy(ANGLE_SIGN["Roll"] * q["Roll"],
                              ANGLE_SIGN["Pitch"] * q["Pitch"],
                              ANGLE_SIGN["Yaw"] * q["Yaw"])


def tip_angles(rot: Rot) -> dict:
    e = rot.as_euler_zxy()
    return {"Roll": ANGLE_SIGN["Roll"] * e[0],
            "Pitch": ANGLE_SIGN["Pitch"] * e[1],
            "Yaw": ANGLE_SIGN["Yaw"] * e[2]}


# ---- 펜 ---------------------------------------------------------------------
class SimPen:
    """장치 없이 시험하는 펜. 창의 시뮬 슬라이더 / 버튼이 값을 정한다."""
    name = "펜 시뮬"
    simulated = True

    def __init__(self) -> None:
        self.ang = [0.0, 0.0, 0.0]      # 펜 좌표계에서 Rz Rx Ry [도]
        self.btn = [False, False]       # 앞, 뒤

    def read(self) -> PenState:
        return PenState(Rot.from_euler_zxy(*self.ang), (0.0, 0.0, 0.0), self.btn[0], self.btn[1])

    def close(self) -> None:
        pass


class ShmPen:
    """touch_bridge 가 1 kHz 로 쓰는 공유 메모리 블록을 읽는다 (읽기만, 힘 출력 없음)."""
    simulated = False

    def __init__(self, shm: str):
        if os.path.isabs(shm) and os.path.isfile(shm):
            path = shm                           # 시험용 파일 경로
        else:
            path = shm if shm.startswith("/dev/shm/") else "/dev/shm/" + shm.lstrip("/")
        self.name = f"Touch X ({path})"
        try:
            self._file = open(path, "rb")
        except FileNotFoundError:
            raise RuntimeError(f"{path} 이 없습니다. touch_bridge 를 먼저 띄우세요: "
                               f"~/Rosota-Simulator/touch_bridge --shm {os.path.basename(path)}") from None
        self.mm = mmap.mmap(self._file.fileno(), SHM_SIZE, access=mmap.ACCESS_READ)
        if struct.unpack_from("<I", self.mm, OFF_MAGIC)[0] != SHM_MAGIC:
            raise RuntimeError(f"{path}: touch_bridge 블록이 아닙니다 (magic 다름)")
        self._last: PenState | None = None
        self.read()

    def read(self) -> PenState:
        for _ in range(64):
            s0 = struct.unpack_from("<I", self.mm, OFF_SEQ)[0]
            if s0 & 1:
                continue
            btn = struct.unpack_from("<I", self.mm, OFF_BUTTONS)[0]
            pos = struct.unpack_from("<3d", self.mm, OFF_POS)
            tf = struct.unpack_from("<16d", self.mm, OFF_TF)
            stamp = struct.unpack_from("<Q", self.mm, OFF_STAMP)[0]
            if struct.unpack_from("<I", self.mm, OFF_SEQ)[0] == s0:
                break
        else:
            if self._last is None:
                raise RuntimeError("펜 값을 일관되게 읽지 못했습니다")
            return self._last                    # 한 번 건너뛴다 (20 ms 한 틱)
        age = time.time() - stamp * 1e-6
        if stamp == 0 or age > SHM_STALE_S:
            raise RuntimeError(f"touch_bridge 가 멈췄습니다 (마지막 값 {age:.1f} 초 전)")
        # 열 우선 (OpenGL): tf[0:3] / [4:7] / [8:11] = x / y / z 축
        R = np.array([[tf[0], tf[4], tf[8]],
                      [tf[1], tf[5], tf[9]],
                      [tf[2], tf[6], tf[10]]])
        if not np.allclose(R @ R.T, np.eye(3), atol=1e-2) or not 0.99 < np.linalg.det(R) < 1.01:
            raise RuntimeError("펜 회전 행렬이 정상이 아닙니다 (Touch 짐벌 캘리브레이션 확인)")
        self._last = PenState(Rot.from_matrix(R), tuple(pos), bool(btn & BTN_FRONT), bool(btn & BTN_BACK))
        return self._last

    def close(self) -> None:
        try:
            self.mm.close()
            self._file.close()
        except Exception:
            pass


# ---- 서보 포트 ----------------------------------------------------------------
def serial_candidates() -> list[tuple[str, str]]:
    """(by-id 경로 또는 장치, 설명) 목록. USB 시리얼만."""
    by_id = {os.path.realpath(p): p for p in glob.glob("/dev/serial/by-id/*")}
    out = []
    for p in list_ports.comports():
        if not ("ttyUSB" in p.device or "ttyACM" in p.device):
            continue
        out.append((by_id.get(os.path.realpath(p.device), p.device),
                    f"{p.device}  {p.description}  {p.hwid}"))
    return out


def pick_port(given: str | None, auto: bool = True) -> tuple[str | None, str]:
    """auto=False: 고정 경로가 없을 때 '하나뿐인 포트' 를 잡지 않는다 (보드가 둘일 때 남의 팔 보드를 잡지 않게)."""
    if given:
        return given, ""
    if base.LINUX_PORT and os.path.exists(base.LINUX_PORT):   # 엔도리스트 보드 (시리얼 번호 고정)
        return base.LINUX_PORT, ""
    if not auto:
        return None, (f"{base.LINUX_PORT or '이 팔 보드 경로(PORT_LINUX)'} 가 없습니다 "
                      "(이 팔 보드 USB 확인, 다른 경로면 --port). 시뮬로 동작. "
                      "보이는 포트: " + (" / ".join(d for d, _ in serial_candidates()) or "없음"))
    c = serial_candidates()
    if len(c) == 1:
        return c[0][0], ""
    if not c:
        return None, "USB 시리얼 포트가 없습니다 (서보 보드 USB 확인)."
    return None, ("USB 시리얼이 여러 개라 고르지 않았습니다. --port 로 지정하세요: "
                  + " / ".join(d for d, _ in c))


# ---- 창 --------------------------------------------------------------------
class PenApp(base.App):
    def __init__(self, root: tk.Tk, pen, pen_note: str = ""):
        self.pen = pen
        self.pen_note = pen_note
        self.armed = False                      # [펜 제어 켜기] 상태. 꺼져 있으면 버튼이 안 먹는다
        self.clutch = False                     # 앞 버튼을 누르고 있는 중 (손목이 따라가는 중)
        self.pen_ref = Rot.identity()           # 앞 버튼을 누른 순간의 펜 자세
        self.pen_R0 = Rot.identity()            # 그 순간의 팁 자세
        self.pen_grip = 0.0
        self.pen_last = {"Roll": 0.0, "Yaw": 0.0}
        self.pen_t = time.perf_counter()
        self.pen_line = tk.StringVar(master=root, value="")
        self.pen_rel = tk.StringVar(master=root, value="")
        self.pen_warn = tk.StringVar(master=root, value="")
        super().__init__(root)
        root.title("Touch X -> 엔도리스트 (FR3 연동, Linux)")
        root.bind("<F2>", lambda _e: self.pen_toggle())
        self._low_latency()

    def _low_latency(self) -> None:
        """FTDI 류 USB 시리얼은 기본 16 ms 지연이 있다. 줄일 수 있으면 줄인다 (안 되면 그대로)."""
        if self.bus:
            try:
                self.bus.ser.set_low_latency_mode(True)
            except Exception:
                pass

    # -- UI --
    def _build(self) -> None:
        super()._build()
        f = ttk.LabelFrame(self.root, text=f"펜: {self.pen.name}", padding=6)
        f.pack(fill="x", padx=8, pady=4, before=self.root.winfo_children()[0])
        top = ttk.Frame(f)
        top.pack(fill="x")
        self.pen_btn = ttk.Button(top, text="펜 제어 켜기 (F2)", command=self.pen_toggle)
        self.pen_btn.pack(side="left")
        ttk.Label(top, text="   앞(검은) 버튼 누르는 동안 = 손목 따라감    뒤(흰) 버튼 = Grip 열기",
                  foreground="#555").pack(side="left")
        if self.pen_note:
            ttk.Label(f, text=self.pen_note, foreground="#a33", wraplength=620).pack(anchor="w")
        ttk.Label(f, textvariable=self.pen_line, font=("Monospace", 9)).pack(anchor="w", pady=(4, 0))
        ttk.Label(f, textvariable=self.pen_rel, font=("Monospace", 9), foreground="#555").pack(anchor="w")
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
            for k, label in ((0, "앞 버튼 (클러치)"), (1, "뒤 버튼 (Grip)")):
                b = ttk.Button(bt, text=f"{label} 누르고 있기")
                b.pack(side="left", padx=(0, 6))
                b.bind("<ButtonPress-1>", lambda _e, k=k: self.pen.btn.__setitem__(k, True))
                b.bind("<ButtonRelease-1>", lambda _e, k=k: self.pen.btn.__setitem__(k, False))

    # -- 켜기 / 끄기 --
    def pen_toggle(self) -> None:
        if self.armed:
            self._pen_stop()
            self.status.set("펜 제어 끔 - 그 자리에 섭니다")
        else:
            self._pen_arm()

    def _pen_arm(self) -> None:
        if self.bus and not all(self.torque):
            self.status.set("토크가 꺼져 있어 펜 제어를 켜지 않았습니다 ([현재 자리에서 토크 ON] 먼저)")
            return
        s = self.pen.read()
        self.cancel_sequence()
        self.live.set(True)
        self.pen_grip = max(GRIP_MIN, min(GRIP_USER_MAX, self.q["Grip"]))
        self.pen_last = {"Roll": self.q["Roll"], "Yaw": self.q["Yaw"]}
        self.pen_t = time.perf_counter()
        self.clutch = False
        if s.front:                              # 이미 누르고 있으면 지금부터 따라간다
            self._clutch_in(s)
        self.armed = True
        self.pen_btn.config(text="펜 제어 끄기 (F2)")
        self.status.set("펜 제어 켜짐 - 앞 버튼을 누르는 동안 손목이 따라갑니다" + ("" if self.bus else " (시뮬)"))

    def _clutch_in(self, s: PenState) -> None:
        self.pen_ref = s.rot
        self.pen_R0 = tip_rot(self.req)         # 아직 따라가는 중이어도 목표에서 이어서 (움직임이 사라지지 않게)
        self.pen_last = {"Roll": self.req["Roll"], "Yaw": self.req["Yaw"]}
        self.clutch = True

    def _hold_here(self) -> None:
        for a in AXES:                           # 지금 궤적이 있는 자리에서 선다
            self._put(a, self.q[a])
        self._update_goal(force=True)

    def _pen_stop(self) -> None:
        if not self.armed:
            return
        self.armed = False
        self.clutch = False
        self.pen_btn.config(text="펜 제어 켜기 (F2)")
        self._hold_here()
        self.pen_warn.set("")

    # -- 기존 동작과 겹치는 것은 펜 제어를 먼저 끈다 --
    def _user_set(self, a: str, value: float) -> None:
        if self.armed:
            return                               # 펜 제어 중에는 슬라이더 입력을 받지 않는다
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
            self.status.set(f"[펜 오류] {exc} - 펜 제어 끔, 그 자리 유지")
        super()._tick()

    def _pen_tick(self) -> None:
        s = self.pen.read()
        now = time.perf_counter()
        if self.armed:
            self._pen_drive(s, now)
        self.pen_t = now
        self._pen_show(s)

    def _pen_drive(self, s: PenState, now: float) -> None:
        dt = max(0.0, min(PEN_DT_MAX, now - self.pen_t))

        # 클러치: 누르는 순간 기준을 잡고, 놓으면 그 자리에 선다
        if s.front and not self.clutch:
            self._clutch_in(s)
        elif not s.front and self.clutch:
            self.clutch = False                      # 목표(req)는 그대로 - 가던 움직임은 끝까지 간다

        # Grip: 흰 버튼 누르는 동안 열리고, 놓으면 GRIP_CLOSED 로 닫힌다 (클러치와 무관)
        g_hi = min(GRIP_MAX, GRIP_USER_MAX)
        target = g_hi if s.back else GRIP_CLOSED
        step = GRIP_RATE * dt
        self.pen_grip += max(-step, min(step, target - self.pen_grip))
        self.pen_grip = max(GRIP_MIN, min(g_hi, self.pen_grip))

        if self.clutch:
            rel_pen = self.pen_ref.inv() * s.rot
            rel_tip = PEN_TO_TIP * rel_pen * PEN_TO_TIP.inv()
            rel_tip = Rot.from_rotvec(rel_tip.as_rotvec() * ANGLE_GAIN)
            ang = tip_angles(self.pen_R0 * rel_tip)
            if abs(ang["Pitch"]) > GIMBAL_DEG:       # 분해가 불안정한 자리 - Roll / Yaw 유지
                ang["Roll"], ang["Yaw"] = self.pen_last["Roll"], self.pen_last["Yaw"]
            else:                                    # Roll 은 직전 값에 가까운 쪽(+-360)으로 푼다
                ang["Roll"] += 360.0 * round((self.pen_last["Roll"] - ang["Roll"]) / 360.0)
            self.pen_last = {"Roll": ang["Roll"], "Yaw": ang["Yaw"]}

            # 부드러운 한계 (펜이 낸 값에만. 이미 눌린 값에 다시 걸면 매 틱 안쪽으로 밀려 저절로 움직인다)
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
            self.pen_warn.set("한계 밖 - " + " / ".join(over) + "  (펜을 되돌리거나 다시 잡으세요)"
                              if over else "")
        else:
            # 손목은 그 자리. Grip 만 바뀐다 (Yaw 허용폭은 resolve 가 다시 맞춘다)
            out = {"Roll": self.req["Roll"], "Pitch": self.req["Pitch"], "Yaw": self.req["Yaw"],
                   "Grip": self.pen_grip}
            self.pen_warn.set("")

        if any(abs(out[a] - self.req[a]) > 1e-6 for a in AXES):
            for a in AXES:
                self._put(a, out[a])
            self._update_goal()

    def _pen_show(self, s: PenState) -> None:
        state = ("따라가는 중" if self.clutch else "켜짐 (앞 버튼 대기)") if self.armed else "꺼짐"
        self.pen_line.set(f"[{state}]  위치 x{s.pos[0]:+7.1f} y{s.pos[1]:+7.1f} z{s.pos[2]:+7.1f} mm"
                          f"   버튼 앞{int(s.front)} 뒤{int(s.back)}   Grip {self.pen_grip:5.1f}"
                          f"   남은 오차 {max(abs(self.goal[a] - self.q[a]) for a in AXES):4.1f}도")
        if self.clutch:
            src, label = tip_angles(PEN_TO_TIP * (self.pen_ref.inv() * s.rot) * PEN_TO_TIP.inv()), "누른 뒤 회전"
        else:
            src, label = tip_angles(PEN_TO_TIP * s.rot * PEN_TO_TIP.inv()), "펜 자세(좌표계 기준)"
        self.pen_rel.set(f"{label}: Roll {src['Roll']:+7.1f}  Pitch {src['Pitch']:+7.1f}  Yaw {src['Yaw']:+7.1f}")

    def _close(self) -> None:
        try:
            self.pen.close()
        finally:
            super()._close()


# ---- 점검 (창 없이) --------------------------------------------------------------
def check(args) -> None:
    print("== 서보 포트 ==")
    c = serial_candidates()
    for dev, desc in c:
        print(f"  {dev}\n      {desc}")
    if not c:
        print("  없음 (서보 보드 USB 확인)")
    port, why = pick_port(args.port)
    print(f"  -> 쓸 포트: {port or '없음'}  {why}")
    print("== 펜 ==")
    try:
        pen = ShmPen(args.shm)
        s = pen.read()
        a = tip_angles(s.rot)
        print(f"  {pen.name}: 위치 {s.pos[0]:+.1f} {s.pos[1]:+.1f} {s.pos[2]:+.1f} mm, "
              f"자세 Roll {a['Roll']:+.1f} Pitch {a['Pitch']:+.1f} Yaw {a['Yaw']:+.1f}, "
              f"버튼 앞{int(s.front)} 뒤{int(s.back)}")
        pen.close()
    except Exception as exc:
        print(f"  안 됨: {exc}")
    print("== 모터 ==")
    if not port:
        print("  포트가 없어 건너뜀")
        return
    try:
        bus = base.Bus(port, base.BAUD)
    except Exception as exc:
        print(f"  {port} 안 열림: {exc}")
        return
    try:
        for i, mid in enumerate(MOTOR_IDS):
            r = bus.pos_load(mid) if bus.ping(mid) else None
            if r is None:
                print(f"  ID {mid} {base.MOTOR_NAMES[i]:<6}: 응답 없음")
            else:
                print(f"  ID {mid} {base.MOTOR_NAMES[i]:<6}: step {r[0]} ({base.deg_of(i, r[0]):+.1f}도), "
                      f"부하 {r[1]}, 온도 {bus.temp(mid)}C, 토크 {bus.torque_reg(mid)}")
    finally:
        bus.close()            # 읽기만 했다 - 토크 설정은 바꾸지 않는다


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=None, help="서보 시리얼 포트 (예: /dev/ttyUSB0). 없으면 하나일 때 자동")
    ap.add_argument("--shm", default="touch_bridge_right",
                    help="touch_bridge 공유 메모리 이름 (오른팔 = touch_bridge_right, 왼팔 = touch_bridge)")
    ap.add_argument("--sim", action="store_true", help="touch_bridge 대신 펜 시뮬")
    ap.add_argument("--check", action="store_true", help="창 없이 포트 / 펜 / 모터 상태만 출력")
    args = ap.parse_args()

    if args.check:
        check(args)
        return

    port, why = pick_port(args.port)
    base.PORT = port or "(포트 없음)"
    notes = [why] if why else []
    if args.sim:
        pen = SimPen()
    else:
        try:
            pen = ShmPen(args.shm)
        except Exception as exc:
            pen = SimPen()
            notes.append(f"펜을 못 열어 시뮬로 시작합니다: {exc}")
    base.MAX_STEP_S = FOLLOW_STEP_S
    root = tk.Tk()
    PenApp(root, pen, "  ".join(notes))
    root.mainloop()


if __name__ == "__main__":
    main()
