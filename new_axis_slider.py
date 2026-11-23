"""[오른팔용 COM3] [NEW] new_axis_slider.py  -  Roll / Pitch / Yaw / Grip 슬라이더 (단독 실행, 파일 하나)

    py -3 new_axis_slider.py

축 4개를 슬라이더로 주면 아래 행렬로 모터 4개 각도를 자동 계산한다.
여러 축을 한꺼번에 줘도 되고, 모터마다 한계를 지켜 준다 (아래 '한계').
**모터가 연결 안 돼도 열린다** - 그때는 계산된 모터 각도만 보여준다 (시뮬).

행렬 (모터 각도[도] = MATRIX x [Roll, Pitch, Yaw, Grip])  - 원점 기준
    모터1  Pitch      = -1.06 x Pitch
    모터2  셰프트     = -0.63 x Roll
    모터3  왼쪽 Jaw   = 1.24 x Yaw - 0.55 x Grip - 0.66 x Pitch
    모터4  오른쪽 Jaw = 1.25 x Yaw + 0.55 x Grip - 0.71 x Pitch
(위 숫자는 오른팔 값.) 원점 / 행렬 / 한계는 팔별로 arm_right.py / arm_left.py 에 있고
new_axis_calib.py --arm <팔> 가 그 파일을 고쳐 쓴다. 근거와 원자료는 CALIBRATION.md.
    py -3 new_axis_slider.py --arm left      (기본은 right)

한계 (resolve)
    Roll, Pitch  자기 모터 한계 안으로 자른다.
    Yaw, Grip    두 Jaw 가 각자 한계를 넘지 않게 푼다. 벌림(Grip)을 지키고 Yaw 를 옮긴다.
                 예) 오른쪽 Yaw 한계에서 Grip 을 벌리라고 하면, 오른쪽 Jaw 는 한계에 두고
                     왼쪽 Jaw 가 더 왼쪽으로 가서 벌어진다 (오른쪽 Jaw 를 더 오른쪽으로 안 보낸다).
                     Grip 이 한계 폭보다 크면 그때만 Grip 을 줄인다.
    한 모터만 몰래 자르지 않고 **축 값을 먼저 풀어서** 그 값으로 모터를 계산하므로
    모터끼리의 비율(= 팁의 자세)이 깨지지 않는다. Jaw 한계는 Yaw/Grip 몫에만 걸고
    Pitch 보간 몫은 따로 둔다.

움직임: 슬라이더는 **목표**만 정한다. 실제 값은 그 목표를 향해 직선으로,
        가장 많이 도는 모터가 MAX_STEP_S 를 넘지 않게 간다. 서보에는 전 모터
        같은 설정(ACC 0)으로 4개를 한 패킷에 보낸다 (5wire v2 방식).
        한 한계 영역은 볼록하므로 목표 둘 사이 직선도 한계 안에 있다.

여러 동작:
    - 슬라이더 여러 개를 동시에 움직이면 축들이 같이 간다.
    - [슬라이더 즉시 적용] 을 끄면 값만 정해 두고 [실행] 으로 한꺼번에 보낸다.
    - [동작 목록] 에 한 줄에 한 동작을 쓰고 [시퀀스 실행] 하면 순서대로 간다.
          Roll=30 Pitch=-20 Yaw=40 Grip=60 t=1.0      (t = 도착 뒤 대기 초, 안 쓴 축은 그대로)

토크는 꺼진 채로 시작한다.
    [현재 자리에서 토크 ON]  지금 자리를 유지한 채 켠다 (슬라이더가 실측에 맞춰짐)
    [전 축 0 (정렬)]         Roll/Pitch/Yaw/Grip 을 0 으로 -> 모터 전부 원점
    [토크 OFF (역구동)]
부하 > LOAD_ABORT, 부하 > LOAD_SUSTAIN 이 LOAD_SUSTAIN_S 초 지속, 온도 >= TEMP_ABORT_C
이면 전 모터 토크를 끈다.
"""
from __future__ import annotations

import json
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

import time
import tkinter as tk
from tkinter import ttk

import serial
from serial.tools import list_ports

# ---- 통신 / 모터 (5wire 와 같은 값) --------------------------------------
# 팔(--arm right|left, 기본 right)별 포트 / ORIGINS / MATRIX / MOTOR_LIMIT 은 arm_right.py, arm_left.py.
import arm_config
ARM = arm_config.ARM
PORT = arm_config.PORT             # 오른팔 COM3, 왼팔 COM4 (Windows). 다른 파일이 import 해도 같은 값을 쓴다
# Linux 에서 이 팔 보드의 고정 경로 (arm_<팔>.py 의 PORT_LINUX). 미정이면 빈 문자열 -> fr3_endowrist.pick_port 가
# 포트를 열지 않는다. (2026-11-23: 팔 나눔 때 이 이름이 빠져 Linux 쪽 fr3_endowrist / upper_teleop 가 시작에서 죽었다)
LINUX_PORT = getattr(arm_config._m, "PORT_LINUX", None) or ""
BAUD = 1000000
MOTOR_IDS = [1, 2, 3, 4]           # 양팔 같음
MOTOR_NAMES = ["Pitch", "셰프트", "왼쪽 Jaw", "오른쪽 Jaw"]

ORIGINS = arm_config.ORIGINS       # 모터 0도 자리 [step]
DEG_PER_STEP = 360.0 / 4096
STEP_PER_DEG = 4096 / 360.0

TORQUE_LIMIT = 375             # 0~1000. 모터 최대 허용 토크
LOAD_ABORT = 300               # 순간 부하가 이걸 넘으면 전 모터 토크 OFF (역구동 가능)
LOAD_SUSTAIN = 240             # 이 부하가 LOAD_SUSTAIN_S 초 이어져도 전 모터 토크 OFF
LOAD_SUSTAIN_S = 2.0
TEMP_ABORT_C = 65
TEMP_EVERY = 20

SERVO_SPEED = 1500             # 전 모터 동일, 최후의 속도 그물 [step/s]
SERVO_ACC = 0                  # 0 = 서보 가속 제한 없음 (PC 가 궤적을 만든다)
MAX_STEP_S = 400.0             # 가장 많이 도는 모터의 속도 상한 [step/s] (~35도/s)
MAX_STEP_S_HARD = 1000.0
DT_MAX = 0.05

TICK_MS = 20
POLLS_PER_TICK = 2

# ---- 축 / 행렬 / 한계 ------------------------------------------------------
AXES = ["Roll", "Pitch", "Yaw", "Grip"]

# new_axis_calib.py 로 잰 값 (calib_axis_<arm>.json -> arm_<arm>.py). 모터 각도[도] = MATRIX x 축.
MATRIX = arm_config.MATRIX

# 한계 점에서 잰 모터 변위 [도, 원점 기준] (최소, 최대).
# 모터 3, 4 는 Pitch 보간 몫을 뺀 Yaw/Grip 몫이다 (Pitch 0 에서 잰 값).
MOTOR_LIMIT = arm_config.MOTOR_LIMIT
LIMIT_MARGIN_DEG = 2.0         # 한계 점 그 자리(기구 끝)는 밀지 않게 이만큼 안쪽을 쓴다
GRIP_MAX = 180.0               # Grip 한계 점 (0 = 닫힘)
GRIP_MIN = -10.0               # 0 아래로 더 닫는 양 (집게를 꽉 닫을 때)
ROLL_MAX = 180.0


LIMIT = [(lo + LIMIT_MARGIN_DEG, hi - LIMIT_MARGIN_DEG) for lo, hi in MOTOR_LIMIT]


def motor_deg(q: list[float]) -> list[float]:
    """축 [Roll, Pitch, Yaw, Grip] -> 모터 4개 각도 [도]."""
    return [sum(MATRIX[i][j] * q[j] for j in range(4)) for i in range(4)]


def axes_from_motors(m: list[float]) -> list[float] | None:
    """모터 각도 -> 축 (행렬을 거꾸로 푼다). 특이하면 None."""
    A = [list(MATRIX[i]) + [m[i]] for i in range(4)]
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


def _span(i: int, j: int) -> tuple[float, float]:
    """모터 i 한계에서 나오는 축 j 의 범위."""
    a = MATRIX[i][j]
    lo, hi = LIMIT[i]
    return tuple(sorted((lo / a, hi / a)))


def yaw_interval(grip: float) -> tuple[float, float]:
    """이 Grip 에서 두 Jaw 가 모두 한계 안인 Yaw 범위. 비어 있으면 lo > hi."""
    lo, hi = -1e9, 1e9
    for i in (2, 3):
        a, b = MATRIX[i][2], MATRIX[i][3]
        l, h = LIMIT[i]
        u = ((l - b * grip) / a, (h - b * grip) / a)
        lo = max(lo, min(u))
        hi = min(hi, max(u))
    return lo, hi


def resolve(req: dict) -> tuple[dict, list[str]]:
    """요청한 축 값 -> 한계를 지키는 실제 축 값 (+ 바뀐 것 설명).

    Roll, Pitch 는 자기 범위로 자른다. Yaw / Grip 은 Grip(벌림)을 지키고 Yaw 를
    옮긴다. Grip 자체가 두 Jaw 한계 폭에 안 들어가면 그만큼만 줄인다.
    Grip 은 GRIP_MIN(-10) ~ GRIP_MAX(180). 음수는 0(닫힘)에서 더 닫는 양이다.
    """
    notes = []
    out = {}
    for a in ("Roll", "Pitch"):
        lo, hi = RANGE[a]
        out[a] = max(lo, min(hi, req[a]))
        if abs(out[a] - req[a]) > 0.05:
            notes.append(f"{a} {req[a]:+.1f} -> {out[a]:+.1f} (한계)")

    g = max(GRIP_MIN, min(GRIP_MAX, req["Grip"]))
    if abs(g - req["Grip"]) > 0.05:
        notes.append(f"Grip {req['Grip']:.1f} -> {g:.1f} (범위)")
    g_in = g
    lo, hi = yaw_interval(g)
    if lo > hi:                       # 이 벌림이 한계 폭을 넘는다 -> 0 쪽으로 줄인다
        gl, gh = 0.0, g
        for _ in range(40):
            mid = (gl + gh) / 2
            a, b = yaw_interval(mid)
            if a <= b:
                gl = mid
            else:
                gh = mid
        g = gl
        lo, hi = yaw_interval(g)
    yaw = max(lo, min(hi, req["Yaw"]))
    if abs(g - g_in) > 0.05:
        notes.append(f"Grip {g_in:.1f} -> {g:.1f} (두 Jaw 한계 폭)")
    if abs(yaw - req["Yaw"]) > 0.05:
        why = "Jaw 한계, Grip 유지하며 Yaw 이동" if g > 0.05 else "Jaw 한계"
        notes.append(f"Yaw {req['Yaw']:+.1f} -> {yaw:+.1f} ({why})")
    out["Yaw"], out["Grip"] = yaw, g
    return out, notes


def _build_range() -> dict:
    roll = _span(1, 0)
    pitch = _span(0, 1)
    yaw = yaw_interval(0.0)
    return {"Roll": (max(-ROLL_MAX, roll[0]), min(ROLL_MAX, roll[1])),
            "Pitch": pitch, "Yaw": yaw, "Grip": (GRIP_MIN, GRIP_MAX)}


RANGE = _build_range()


# ---- 팔별 보드 / calib -------------------------------------------------------
# 팔은 arm_config 가 고른다 (--arm / ENDOWRIST_ARM, 기본 right) - 위 상수는 이미 그 팔의 arm_<팔>.py 값이다.
# Linux 로봇 PC 에서만 다른 값을 쓰고 싶으면 arm_<팔>.json 을 둔다 (git 에 넣지 않는 덮어쓰기):
#   {"port": "/dev/serial/by-id/...", "origins": [4], "matrix": [[4]x4], "motor_limit": [[lo, hi]x4]}
# 다른 모듈이 `from new_axis_slider import RANGE` 로 이미 잡아간 객체도 바뀌도록 제자리에서 고친다.
ARM_DIR = os.path.dirname(os.path.abspath(__file__))


def arm_file(arm: str) -> str:
    return os.path.join(ARM_DIR, f"arm_{arm}.json")


def load_arm(arm: str) -> tuple[bool, str]:
    """이 팔의 서보를 몰아도 되는가, 그리고 설명. arm_<팔>.json 이 있으면 그 값으로 덮어쓴다.

    몰지 않는 경우 (호출한 쪽이 포트를 열지 않는다 - 남의 팔 값으로 기구를 몰지 않게):
      - arm 이 arm_config 가 고른 팔과 다르다 (상수가 다른 팔 것이다)
      - 이 팔의 Linux 보드 경로가 없다 (arm_<팔>.py 의 PORT_LINUX 도, arm_<팔>.json 의 port 도 없음)
    """
    global LINUX_PORT, PORT
    if arm != ARM:
        return False, (f"요청한 팔 {arm} 과 불러온 값의 팔 {ARM} 이 다릅니다 (--arm / ENDOWRIST_ARM 확인) - "
                       "서보를 열지 않습니다 (시뮬).")
    path = arm_file(arm)
    note = ""
    if os.path.exists(path):
        with open(path, encoding="utf-8") as f:
            d = json.load(f)
        origins, matrix, limit = d["origins"], d["matrix"], d["motor_limit"]
        if len(origins) != 4 or len(matrix) != 4 or any(len(r) != 4 for r in matrix) or len(limit) != 4:
            raise ValueError(f"{path}: origins 4개, matrix 4x4, motor_limit 4쌍이어야 합니다")
        ORIGINS[:] = [int(v) for v in origins]
        for i in range(4):
            MATRIX[i][:] = [float(v) for v in matrix[i]]
        MOTOR_LIMIT[:] = [(float(lo), float(hi)) for lo, hi in limit]
        LIMIT[:] = [(lo + LIMIT_MARGIN_DEG, hi - LIMIT_MARGIN_DEG) for lo, hi in MOTOR_LIMIT]
        RANGE.clear()
        RANGE.update(_build_range())
        if d.get("port"):
            LINUX_PORT = d["port"]
            if os.name != "nt":
                PORT = LINUX_PORT
        note = f"{os.path.basename(path)} 적용"
    if os.name != "nt" and not LINUX_PORT:
        return False, (f"{arm} 팔 보드 경로가 없습니다 (arm_{arm}.py 의 PORT_LINUX 또는 arm_{arm}.json 의 port) - "
                       "서보를 열지 않습니다 (시뮬).")
    return True, note


def parse_sequence(text: str) -> list[tuple[dict, float]]:
    """'Roll=30 Yaw=40 t=1' 한 줄 = 한 동작. -> [({축: 값}, 대기초), ...]"""
    steps = []
    for n, raw in enumerate(text.splitlines(), 1):
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        axes, hold = {}, 0.5
        for tok in line.replace(",", " ").split():
            if "=" not in tok:
                raise ValueError(f"{n}번째 줄: '{tok}' 은 이름=값 형식이 아닙니다")
            k, v = tok.split("=", 1)
            try:
                val = float(v)
            except ValueError:
                raise ValueError(f"{n}번째 줄: '{tok}' 의 값이 숫자가 아닙니다") from None
            k = k.strip().lower()
            if k in ("t", "wait"):
                hold = max(0.0, val)
                continue
            name = next((a for a in AXES if a.lower() == k), None)
            if name is None:
                raise ValueError(f"{n}번째 줄: 모르는 이름 '{tok}' (Roll Pitch Yaw Grip t)")
            axes[name] = val
        steps.append((axes, hold))
    if not steps:
        raise ValueError("동작이 없습니다")
    return steps


def step_of(i: int, deg: float) -> int:
    return round(ORIGINS[i] + deg * STEP_PER_DEG)


def deg_of(i: int, step: int) -> float:
    return (step - ORIGINS[i]) * DEG_PER_STEP


# ---- STS3215 최소 프로토콜 ---------------------------------------------------
class Bus:
    def __init__(self, port: str, baud: int):
        self.ser = serial.Serial(port, baud, timeout=0.01, write_timeout=0.05)

    def close(self) -> None:
        if self.ser.is_open:
            self.ser.close()

    def _txrx(self, mid: int, inst: int, params: bytes = b"", reply: bool = True):
        body = bytes([mid, len(params) + 2, inst]) + params
        self.ser.reset_input_buffer()
        self.ser.write(b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF]))
        if not reply:
            return b""
        prev = None
        for _ in range(64):
            b = self.ser.read(1)
            if not b:
                return None
            if prev == 0xFF and b[0] == 0xFF:
                break
            prev = b[0]
        else:
            return None
        head = self.ser.read(2)
        if len(head) != 2 or not (2 <= head[1] <= 32):
            return None
        rid, length = head
        rest = self.ser.read(length)
        if len(rest) != length or rid != mid:
            return None
        if (~(rid + length + sum(rest[:-1]))) & 0xFF != rest[-1]:
            return None
        return rest[1:-1]

    def ping(self, mid): return self._txrx(mid, 0x01) is not None

    def pos_load(self, mid):
        rep = self._txrx(mid, 0x02, bytes([56, 6]))
        if rep is None or len(rep) < 6:
            return None
        return rep[0] | (rep[1] << 8), (rep[4] | (rep[5] << 8)) & 0x3FF

    def temp(self, mid):
        rep = self._txrx(mid, 0x02, bytes([63, 1]))
        return None if rep is None or not rep else rep[0]

    def set_torque(self, mid, on):
        return self._txrx(mid, 0x03, bytes([40, 1 if on else 0])) is not None

    def torque_reg(self, mid):
        rep = self._txrx(mid, 0x02, bytes([40, 1]))
        return None if rep is None or not rep else rep[0]

    def set_limit(self, mid, v):
        return self._txrx(mid, 0x03, bytes([48, v & 0xFF, v >> 8])) is not None

    def move(self, mid, pos, speed, acc):
        pos = max(0, min(4095, pos))
        p = bytes([41, acc, pos & 0xFF, pos >> 8, 0, 0, speed & 0xFF, speed >> 8])
        return self._txrx(mid, 0x03, p) is not None

    def sync_move(self, ids, positions, speed, acc):
        """전 모터 같은 speed/acc 를 한 패킷으로. 응답 없음."""
        p = bytearray([41, 7])
        for mid, pos in zip(ids, positions):
            pos = max(0, min(4095, int(pos)))
            p += bytes([mid, acc, pos & 0xFF, pos >> 8, 0, 0,
                        speed & 0xFF, speed >> 8])
        self._txrx(0xFE, 0x83, bytes(p), reply=False)


SEQ_EXAMPLE = """# 한 줄 = 한 동작 (줄 안의 축들은 동시에 움직임). t = 도착 뒤 대기 초
# 쓰지 않은 축은 그대로 둔다.
Yaw=60 Grip=40 t=0.5
Yaw=-60 Grip=40 t=0.5
Roll=90 Pitch=30 Yaw=0 Grip=0 t=0.5
Roll=0 Pitch=0 Yaw=0 Grip=0
"""


# ---- 창 --------------------------------------------------------------------
class App:
    def __init__(self, root: tk.Tk):
        self.root = root
        root.title(f"[NEW] 축 슬라이더 (Roll / Pitch / Yaw / Grip) - {ARM} arm, {PORT}")
        self.bus: Bus | None = None
        self.alive = [False] * 4
        self.torque = [False] * 4
        self.pos = [None] * 4
        self.load = [0] * 4
        self.temp = [None] * 4
        self.poll_i = 0
        self.round = 0
        self.over_since = [None] * 4             # 부하가 LOAD_SUSTAIN 을 넘기 시작한 시각

        self.req = {a: 0.0 for a in AXES}        # 슬라이더가 요청한 값
        self.goal = {a: 0.0 for a in AXES}       # 한계를 지키도록 푼 실제 목표
        self.q = {a: 0.0 for a in AXES}          # 궤적이 지금 내는 값
        self.resolved = dict(self.goal)
        self.max_step_s = MAX_STEP_S
        self.t_last = time.perf_counter()
        self.sent = None
        self.seq = None                          # 실행 중인 시퀀스

        self.rows = {}
        self.motor_vars = []
        self._build()
        self._connect()
        root.protocol("WM_DELETE_WINDOW", self._close)
        root.after(TICK_MS, self._tick)

    # -- UI --
    def _build(self) -> None:
        tk.Label(self.root, text="[NEW]  행렬 / 한계 = new_axis_calib.py 로 잰 값 (CALIBRATION.md)",
                 bg="#ffe9a8", fg="#6a4b00").pack(fill="x")
        top = ttk.Frame(self.root, padding=8)
        top.pack(fill="x")
        ttk.Button(top, text="현재 자리에서 토크 ON", command=self.torque_on_here).pack(side="left")
        ttk.Button(top, text="전 축 0 (정렬)", command=self.zero_all).pack(side="left", padx=6)
        ttk.Button(top, text="토크 OFF (역구동)",
                   command=lambda: self.torque_off("토크 OFF - 손으로 돌릴 수 있습니다")).pack(side="left")
        self.live = tk.BooleanVar(value=True)
        ttk.Checkbutton(top, text="슬라이더 즉시 적용", variable=self.live,
                        command=self._live_changed).pack(side="left", padx=(14, 4))
        ttk.Button(top, text="실행", command=self.execute).pack(side="left")
        self.status = tk.StringVar(value="")
        ttk.Label(self.root, textvariable=self.status, padding=(8, 0), foreground="#555",
                  wraplength=620).pack(fill="x")

        body = ttk.Frame(self.root, padding=8)
        body.pack(fill="x")
        for a in AXES:
            lo, hi = RANGE[a]
            f = ttk.LabelFrame(body, text=f"{a}   ({lo:.1f} ~ {hi:.1f}도)", padding=6)
            f.pack(fill="x", pady=3)
            var = tk.DoubleVar(value=0.0)
            sc = tk.Scale(f, from_=lo, to=hi, resolution=0.5, orient="horizontal",
                          length=560, variable=var, showvalue=False,
                          command=lambda _v, ax=a: self._moved(ax))
            sc.grid(row=0, column=0, columnspan=4, sticky="we")
            ent = ttk.Entry(f, width=8, justify="right")
            ent.insert(0, "0")
            ent.grid(row=1, column=0, sticky="w")
            ent.bind("<Return>", lambda _e, ax=a: self._typed(ax))
            ttk.Label(f, text="도").grid(row=1, column=1, sticky="w")
            ttk.Button(f, text="0", width=4,
                       command=lambda ax=a: self._user_set(ax, 0.0)).grid(row=1, column=2, padx=6)
            note = tk.StringVar(value="")
            ttk.Label(f, textvariable=note, foreground="#777").grid(row=1, column=3, sticky="e")
            self.rows[a] = {"var": var, "scale": sc, "entry": ent, "note": note}

        sp = ttk.Frame(self.root, padding=(8, 0))
        sp.pack(fill="x")
        ttk.Label(sp, text="속도 상한 [step/s]").pack(side="left")
        self.speed_var = tk.DoubleVar(value=MAX_STEP_S)
        tk.Scale(sp, from_=50, to=MAX_STEP_S_HARD, resolution=10, orient="horizontal",
                 length=360, variable=self.speed_var,
                 command=lambda _v: setattr(self, "max_step_s", float(self.speed_var.get()))
                 ).pack(side="left", padx=8)

        mt = ttk.LabelFrame(self.root, text="모터 (행렬로 계산된 값)", padding=6)
        mt.pack(fill="x", padx=8, pady=8)
        for i in range(4):
            v = tk.StringVar(value="")
            ttk.Label(mt, textvariable=v, font=("Consolas", 10)).pack(anchor="w")
            self.motor_vars.append(v)
        self.jaw_var = tk.StringVar(value="")
        ttk.Label(mt, textvariable=self.jaw_var, foreground="#555").pack(anchor="w", pady=(4, 0))
        self.resolve_var = tk.StringVar(value="")
        ttk.Label(mt, textvariable=self.resolve_var, foreground="#a33", wraplength=600).pack(anchor="w")

        sq = ttk.LabelFrame(self.root, text="동작 목록 (여러 동작을 차례로)", padding=6)
        sq.pack(fill="x", padx=8, pady=(0, 8))
        self.seq_text = tk.Text(sq, height=6, width=70, font=("Consolas", 9))
        self.seq_text.insert("1.0", SEQ_EXAMPLE)
        self.seq_text.pack(fill="x")
        bt = ttk.Frame(sq)
        bt.pack(fill="x", pady=(4, 0))
        ttk.Button(bt, text="시퀀스 실행", command=self.run_sequence).pack(side="left")
        ttk.Button(bt, text="시퀀스 정지", command=self.stop_sequence).pack(side="left", padx=6)
        self._update_goal()

    # -- 목표 --
    def _update_goal(self, force: bool = False) -> None:
        """req 를 한계를 지키도록 풀어 resolved 로 두고, 즉시 적용이면 goal 로 보낸다."""
        self.resolved, notes = resolve(self.req)
        if self.live.get() or force:
            self.goal = dict(self.resolved)
        self.resolve_var.set("한계 조정: " + " / ".join(notes) if notes else "")
        self._notes()

    def _live_changed(self) -> None:
        if self.live.get():
            self.cancel_sequence()
            self._update_goal()
            self.status.set("슬라이더 즉시 적용")
        else:
            self.status.set("값을 정한 뒤 [실행] 으로 한꺼번에 보냅니다")

    def execute(self) -> None:
        self.cancel_sequence()
        self._update_goal(force=True)
        self.status.set("실행" + ("" if self.bus else " (시뮬)"))

    def _refresh_entry(self, a: str) -> None:
        e = self.rows[a]["entry"]
        e.delete(0, "end")
        e.insert(0, f"{self.req[a]:g}")

    def _put(self, a: str, value: float) -> None:
        """req 와 슬라이더/입력칸만 맞춘다 (목표는 건드리지 않는다)."""
        lo, hi = RANGE[a]
        v = max(lo, min(hi, float(value)))
        self.req[a] = v
        self.rows[a]["var"].set(v)
        self._refresh_entry(a)

    def _user_set(self, a: str, value: float) -> None:
        self.cancel_sequence()
        self._put(a, value)
        self._update_goal()

    def _moved(self, a: str) -> None:
        v = float(self.rows[a]["var"].get())
        if abs(v - self.req[a]) < 0.26:
            return        # 프로그램이 맞춘 값 (슬라이더 눈금 0.5 에 반올림된 차이까지)
        self._user_set(a, v)

    def _typed(self, a: str) -> None:
        try:
            self._user_set(a, float(self.rows[a]["entry"].get()))
        except ValueError:
            self._refresh_entry(a)

    def _notes(self) -> None:
        """Yaw / Grip 이 서로 줄이는 허용폭과 실제 값을 보여준다."""
        r = self.resolved
        lo, hi = yaw_interval(r["Grip"])
        self.rows["Yaw"]["note"].set(f"실제 {r['Yaw']:+.1f}   허용 {lo:+.1f} ~ {hi:+.1f} (이 Grip)")
        self.rows["Grip"]["note"].set(f"실제 {r['Grip']:.1f}   허용 {GRIP_MIN:g} ~ {GRIP_MAX:g}")
        self.rows["Roll"]["note"].set(f"실제 {r['Roll']:+.1f}")
        self.rows["Pitch"]["note"].set(f"실제 {r['Pitch']:+.1f}")

    def zero_all(self) -> None:
        self.cancel_sequence()
        for a in AXES:
            self._put(a, 0.0)
        self._update_goal(force=True)
        self.status.set("전 축 0 으로 이동" + ("" if self.bus else " (시뮬)"))

    # -- 시퀀스 --
    def cancel_sequence(self) -> None:
        self.seq = None

    def run_sequence(self) -> None:
        try:
            steps = parse_sequence(self.seq_text.get("1.0", "end"))
        except ValueError as exc:
            self.status.set(f"[동작 목록 오류] {exc}")
            return
        if self.bus and not all(self.torque):
            self.status.set("토크가 꺼져 있어 시퀀스를 시작하지 않았습니다 ([현재 자리에서 토크 ON] 먼저)")
            return
        self.seq = {"steps": steps, "i": 0, "phase": "go", "until": 0.0}
        self.status.set(f"시퀀스 시작 (0/{len(steps)})")

    def stop_sequence(self) -> None:
        if self.seq:
            self.seq = None
            self.goal = dict(self.q)                 # 그 자리에서 선다
            self.status.set("시퀀스 정지")

    def _seq_tick(self) -> None:
        s = self.seq
        if not s:
            return
        n = len(s["steps"])
        if s["phase"] == "go":
            axes, _hold = s["steps"][s["i"]]
            for a, v in axes.items():
                self._put(a, v)
            self.resolved, notes = resolve(self.req)
            self.goal = dict(self.resolved)
            self.resolve_var.set("한계 조정: " + " / ".join(notes) if notes else "")
            self._notes()
            s["phase"] = "move"
            self.status.set(f"시퀀스 {s['i'] + 1}/{n}")
        elif s["phase"] == "move":
            if all(abs(self.q[a] - self.goal[a]) < 1e-9 for a in AXES):
                s["phase"] = "hold"
                s["until"] = time.perf_counter() + s["steps"][s["i"]][1]
        elif s["phase"] == "hold" and time.perf_counter() >= s["until"]:
            s["i"] += 1
            if s["i"] >= n:
                self.seq = None
                self.status.set("시퀀스 끝")
            else:
                s["phase"] = "go"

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
                self.bus.set_limit(mid, TORQUE_LIMIT)       # 토크 켜기 전에
                self.bus.set_torque(mid, False)
        missing = [str(MOTOR_IDS[i]) for i in range(4) if not self.alive[i]]
        if not any(self.alive):
            self.status.set(f"{PORT} 는 열렸지만 응답하는 모터가 없습니다 (시뮬로 동작).")
        elif missing:
            self.status.set(f"연결됨. 응답 없는 ID: {', '.join(missing)} - 토크는 4개 전부 응답해야 켤 수 있습니다.")
        else:
            self.status.set("연결됨. 토크 OFF - 손으로 돌릴 수 있습니다.")

    # -- 토크 --
    def _read_pos(self, mid: int):
        for _ in range(3):
            r = self.bus.pos_load(mid)
            if r is not None:
                return r[0]
        return None

    def torque_on_here(self) -> None:
        if not self.bus or not all(self.alive):
            self.status.set("연결이 없거나 4개 모터가 전부 응답하지 않아 토크를 켤 수 없습니다.")
            return
        pos = [self._read_pos(mid) for mid in MOTOR_IDS]
        if any(p is None for p in pos):
            self.status.set("위치를 읽지 못해 토크를 켜지 않았습니다.")
            return
        for mid, p in zip(MOTOR_IDS, pos):          # 지금 자리를 목표로 먼저
            self.bus.move(mid, p, 200, 5)
        for i, mid in enumerate(MOTOR_IDS):
            self.bus.set_torque(mid, True)
            self.torque[i] = True
        self.cancel_sequence()
        self.pos = list(pos)
        axes = axes_from_motors([deg_of(i, p) for i, p in enumerate(pos)])
        msg = "토크 ON (현재 자리 유지)"
        if axes is not None:
            for a, v in zip(AXES, axes):
                self.q[a] = v                       # 궤적은 실측에서 출발
                self.goal[a] = v                    # 켜자마자 움직이지 않는다
                self._put(a, v)
                if abs(v - self.req[a]) > 1.0:
                    msg += f" - {a} 실측 {v:+.1f} 도가 범위 밖이라 슬라이더만 잘라 표시"
            self.resolved, _n = resolve(self.req)
            self._notes()
        self.sent = list(pos)
        self.t_last = time.perf_counter()
        self.status.set(msg)

    def torque_off(self, why: str) -> None:
        self.cancel_sequence()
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

    # -- 주기 --
    def _tick(self) -> None:
        try:
            self._seq_tick()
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
        """q 를 goal 쪽으로 **직선**으로 보낸다. 가장 많이 도는 모터가 상한을 안 넘게."""
        now = time.perf_counter()
        dt = max(0.0, min(DT_MAX, now - self.t_last))
        self.t_last = now
        e = [self.goal[a] - self.q[a] for a in AXES]
        me = [abs(x) * STEP_PER_DEG for x in motor_deg(e)]       # 모터별 남은 step
        far = max(me)
        if far < 0.3:
            self.q = dict(self.goal)
            return
        s = min(1.0, self.max_step_s * dt / far)
        for j, a in enumerate(AXES):
            self.q[a] += s * e[j]

    def _comm(self) -> None:
        engaged = all(self.torque)
        if engaged:
            m = motor_deg([self.q[a] for a in AXES])
            if any(abs(x) > 180.0 for x in m):
                self.torque_off("[중단] 모터 각도가 +-180 을 넘는 목표 - 보내지 않고 토크 OFF")
                return
            cmd = [step_of(i, x) for i, x in enumerate(m)]
            if any(c < 0 or c > 4095 for c in cmd):
                self.torque_off("[중단] 목표 step 이 0~4095 밖 - 보내지 않고 토크 OFF")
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
        m = motor_deg([self.q[a] for a in AXES])
        mg = motor_deg([self.goal[a] for a in AXES])
        for i in range(4):
            act = ""
            if self.bus and self.alive[i] and self.pos[i] is not None:
                act = (f"  | 실측 {deg_of(i, self.pos[i]):+7.1f}도"
                       f"  부하 {self.load[i]:3d}"
                       f"  {'-' if self.temp[i] is None else str(self.temp[i]) + 'C'}"
                       f"  {'ON' if self.torque[i] else 'OFF'}")
            self.motor_vars[i].set(
                f"모터{i + 1} {MOTOR_NAMES[i]:<6}  목표 {mg[i]:+7.1f}도"
                f"  현재 {m[i]:+7.1f}도 (step {step_of(i, m[i])}){act}")
        yaw, grip = self.q["Yaw"], self.q["Grip"]
        uL = MATRIX[2][2] * yaw + MATRIX[2][3] * grip        # Pitch 보간 몫을 뺀 Jaw 변위
        uR = MATRIX[3][2] * yaw + MATRIX[3][3] * grip
        self.jaw_var.set(f"Jaw 변위(Yaw/Grip 몫): 왼쪽 {uL:+.1f} [{LIMIT[2][0]:+.1f}~{LIMIT[2][1]:+.1f}]"
                         f"   오른쪽 {uR:+.1f} [{LIMIT[3][0]:+.1f}~{LIMIT[3][1]:+.1f}]")

    def _close(self) -> None:
        try:
            self.torque_off("종료")
            if self.bus:
                self.bus.close()
        finally:
            self.root.destroy()


def main() -> None:
    """py -3 new_axis_slider.py                 (오른팔, Windows COM3)
    py -3 new_axis_slider.py --arm left      (왼팔, Windows COM4)
    python3 new_axis_slider.py --port /dev/ttyUSB0   (Linux)"""
    global PORT
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=PORT, help=f"서보 시리얼 포트 (기본 {PORT})")
    PORT = ap.parse_args().port
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
