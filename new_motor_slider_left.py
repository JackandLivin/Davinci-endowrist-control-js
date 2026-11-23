"""[왼팔용 COM4] [NEW] new_motor_slider.py  -  모터별 각도 슬라이더 (단독 실행, 파일 하나)

    py -3 new_motor_slider_left.py               (오른팔, COM3)
    py -3 new_motor_slider_left.py --arm left    (왼팔, COM4)

- 슬라이더 -180 ~ +180 도.  0 도 = 180도 정렬 자리 (step 2048).
- 켜면 토크는 꺼진 채로 시작한다. 와이어가 걸려 있어도 튀지 않는다.
    [현재 자리에서 토크 ON]  지금 자리를 유지한 채 토크를 켠다 (슬라이더가 실측으로 맞춰짐)
    [180도 정렬]             전 모터를 0도(step 2048)로 천천히 보낸다
- 슬라이더를 움직이면 그 모터가 그 각도로 간다 (토크가 켜져 있을 때).
- 숫자 칸에 값을 치고 Enter 도 된다.
- 부하가 LOAD_ABORT 를 넘거나 온도가 TEMP_ABORT_C 를 넘으면 전 모터 토크를 끈다.

-180 / +180 은 step 0 / 4096 인데 서보 범위가 0~4095 라 +180 은 4095 로 잘린다.
"""
from __future__ import annotations

import os as _os
_os.environ["ENDOWRIST_ARM"] = "left"   # 왼팔용 고정 (COM4, arm_left.py / calib_axis_left.json)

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

# ---- 설정 (5wire 와 같은 값) -------------------------------------------
import arm_config                     # --arm right|left (기본 right). 값은 arm_right.py / arm_left.py
ARM = arm_config.ARM
PORT = arm_config.PORT                # 오른팔 COM3, 왼팔 COM4 (Windows)
BAUD = 1000000
MOTORS = [(1, "Pitch"), (2, "셰프트 회전"), (3, "왼쪽 Jaw"), (4, "오른쪽 Jaw")]

CENTER = 2048                  # 180도 정렬 = 슬라이더 0도
STEPS_PER_REV = 4096
SPEED = 600                    # step/s  (슬라이더로 움직일 때)
ACC = 10                       # 100 step/s^2
ALIGN_SPEED = 200              # 정렬은 더 천천히
ALIGN_ACC = 5

TORQUE_LIMIT = 375             # 0~1000
LOAD_ABORT = 300               # 넘으면 전 모터 토크 OFF (역구동 가능)
LOAD_SUSTAIN = 240             # 이 부하가 LOAD_SUSTAIN_S 초 이어져도 전 모터 토크 OFF
LOAD_SUSTAIN_S = 2.0
TEMP_ABORT_C = 65
TEMP_EVERY = 20                # 읽기 한 바퀴마다 온도 1번

TICK_MS = 25
POLLS_PER_TICK = 2

R_ACC, R_TORQUE, R_LIMIT, R_POS, R_TEMP = 41, 40, 48, 56, 63
DEG_PER_STEP = 360.0 / STEPS_PER_REV


ORIGINS = arm_config.ORIGINS          # MOTORS 순서대로 0도 자리 (new_axis_slider.py 와 같은 값)


def deg_to_step(i: int, deg: float) -> int:
    return max(0, min(4095, round(ORIGINS[i] + deg / DEG_PER_STEP)))


def step_to_deg(i: int, step: int) -> float:
    return (step - ORIGINS[i]) * DEG_PER_STEP


# ---- STS3215 최소 프로토콜 ----------------------------------------------
class Bus:
    def __init__(self, port: str, baud: int):
        self.ser = serial.Serial(port, baud, timeout=0.01, write_timeout=0.05)

    def close(self) -> None:
        if self.ser.is_open:
            self.ser.close()

    def _txrx(self, mid: int, inst: int, params: bytes = b""):
        body = bytes([mid, len(params) + 2, inst]) + params
        self.ser.reset_input_buffer()
        self.ser.write(b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF]))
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

    def read(self, mid, addr, size):
        rep = self._txrx(mid, 0x02, bytes([addr, size]))
        return None if rep is None or len(rep) < size else rep

    def pos_load(self, mid):
        rep = self.read(mid, R_POS, 6)
        if rep is None:
            return None
        return rep[0] | (rep[1] << 8), (rep[4] | (rep[5] << 8)) & 0x3FF

    def temp(self, mid):
        rep = self.read(mid, R_TEMP, 1)
        return None if rep is None else rep[0]

    def set_torque(self, mid, on):
        return self._txrx(mid, 0x03, bytes([R_TORQUE, 1 if on else 0])) is not None

    def set_limit(self, mid, v):
        return self._txrx(mid, 0x03, bytes([R_LIMIT, v & 0xFF, v >> 8])) is not None

    def move(self, mid, pos, speed, acc):
        pos = max(0, min(4095, pos))
        p = bytes([R_ACC, acc, pos & 0xFF, pos >> 8, 0, 0, speed & 0xFF, speed >> 8])
        return self._txrx(mid, 0x03, p) is not None


# ---- 창 ----------------------------------------------------------------
class App:
    def __init__(self, root: tk.Tk):
        self.root = root
        root.title(f"[NEW] 모터 슬라이더 - {ARM} arm, {PORT}")
        n = len(MOTORS)
        self.bus: Bus | None = None
        self.alive = [False] * n
        self.torque = [False] * n
        self.pos = [None] * n
        self.load = [0] * n
        self.temp = [None] * n
        self.goal = [deg_to_step(k, 0) for k in range(n)]   # 슬라이더가 원하는 step
        self.sent = [None] * n                # 마지막으로 보낸 step
        self.speed = [(SPEED, ACC)] * n       # 마지막 보낸 이동의 (속도, 가속)
        self.poll_i = 0
        self.round = 0
        self.over_since = [None] * n          # 부하가 LOAD_SUSTAIN 을 넘기 시작한 시각
        self.rows = []

        self._build()
        self._connect()
        self.root.protocol("WM_DELETE_WINDOW", self._close)
        self.root.after(TICK_MS, self._tick)

    # -- UI --
    def _build(self) -> None:
        tk.Label(self.root, text="[NEW]  원점 = new_axis_calib.py 로 잰 값 (CALIBRATION.md)",
                 bg="#ffe9a8", fg="#6a4b00").pack(fill="x")
        top = ttk.Frame(self.root, padding=8)
        top.pack(fill="x")
        ttk.Button(top, text="현재 자리에서 토크 ON", command=self.torque_on_here).pack(side="left")
        ttk.Button(top, text="180도 정렬", command=self.align).pack(side="left", padx=6)
        ttk.Button(top, text="토크 OFF (역구동)",
                   command=lambda: self.torque_off("토크 OFF - 손으로 돌릴 수 있습니다")).pack(side="left")
        self.status = tk.StringVar(value="")
        ttk.Label(self.root, textvariable=self.status, padding=(8, 0)).pack(fill="x")

        body = ttk.Frame(self.root, padding=8)
        body.pack(fill="both", expand=True)
        for i, (mid, name) in enumerate(MOTORS):
            f = ttk.LabelFrame(body, text=f"ID {mid}  {name}", padding=6)
            f.pack(fill="x", pady=4)
            var = tk.DoubleVar(value=0.0)
            sc = tk.Scale(f, from_=-180, to=180, resolution=0.5, orient="horizontal",
                          length=560, variable=var, showvalue=False,
                          command=lambda _v, k=i: self._moved(k))
            sc.grid(row=0, column=0, columnspan=4, sticky="we")
            ent = ttk.Entry(f, width=8, justify="right")
            ent.insert(0, "0")
            ent.grid(row=1, column=0, sticky="w")
            ent.bind("<Return>", lambda _e, k=i: self._typed(k))
            ttk.Label(f, text="도").grid(row=1, column=1, sticky="w")
            ttk.Button(f, text="0 (정렬)", width=8,
                       command=lambda k=i: self._set_deg(k, 0.0)).grid(row=1, column=2, padx=6)
            info = tk.StringVar(value="-")
            ttk.Label(f, textvariable=info, width=44).grid(row=1, column=3, sticky="e")
            self.rows.append({"var": var, "scale": sc, "entry": ent, "info": info})

    def _set_deg(self, i: int, deg: float) -> None:
        deg = max(-180.0, min(180.0, deg))
        self.rows[i]["var"].set(deg)
        self._moved(i)

    def _moved(self, i: int) -> None:
        deg = float(self.rows[i]["var"].get())
        e = self.rows[i]["entry"]
        e.delete(0, "end")
        e.insert(0, f"{deg:g}")
        self.goal[i] = deg_to_step(i, deg)
        self.speed[i] = (SPEED, ACC)

    def _typed(self, i: int) -> None:
        try:
            self._set_deg(i, float(self.rows[i]["entry"].get()))
        except ValueError:
            self._moved(i)

    # -- 연결 --
    def _connect(self) -> None:
        try:
            self.bus = Bus(PORT, BAUD)
        except Exception as exc:
            ports = ", ".join(f"{p.device}" for p in list_ports.comports()) or "없음"
            self.status.set(f"[연결 실패] {PORT}: {exc}   지금 보이는 포트: {ports}")
            return
        for i, (mid, name) in enumerate(MOTORS):
            self.alive[i] = bool(self.bus.ping(mid))
            if self.alive[i]:
                self.bus.set_limit(mid, TORQUE_LIMIT)     # 토크 켜기 전에
                self.bus.set_torque(mid, False)
            else:
                self.rows[i]["scale"].configure(state="disabled")
        missing = [str(MOTORS[i][0]) for i, a in enumerate(self.alive) if not a]
        if not any(self.alive):
            self.status.set(f"{PORT} 연결됨, 그러나 응답하는 모터가 없습니다. 전원/ID 확인")
        elif missing:
            self.status.set(f"연결됨. 응답 없는 ID: {', '.join(missing)}  (토크 OFF)")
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
        """지금 자리를 목표로 먼저 쓰고 토크를 켠다 (튀지 않게). 슬라이더는 실측에 맞춘다."""
        if not self.bus:
            return
        for i, (mid, _n) in enumerate(MOTORS):
            if not self.alive[i]:
                continue
            p = self._read_pos(mid)
            if p is None:
                self.status.set(f"ID {mid} 위치를 읽지 못해 토크를 켜지 않았습니다")
                return
        for i, (mid, _n) in enumerate(MOTORS):
            if not self.alive[i]:
                continue
            p = self._read_pos(mid)
            self.bus.move(mid, p, ALIGN_SPEED, ALIGN_ACC)
            self.bus.set_torque(mid, True)
            self.torque[i] = True
            self.sent[i] = p
            self.goal[i] = p
            deg = max(-180.0, min(180.0, round(step_to_deg(i, p) * 2) / 2))
            self.rows[i]["var"].set(deg)
            e = self.rows[i]["entry"]
            e.delete(0, "end")
            e.insert(0, f"{deg:g}")
        self.status.set("토크 ON (현재 자리 유지)")

    def align(self) -> None:
        if not self.bus:
            return
        if not all(self.torque[i] for i in range(len(MOTORS)) if self.alive[i]):
            self.torque_on_here()
        for i in range(len(MOTORS)):
            if self.alive[i] and self.torque[i]:
                self._set_deg(i, 0.0)
                self.speed[i] = (ALIGN_SPEED, ALIGN_ACC)
        self.status.set("180도 정렬 중 (천천히)")

    def torque_off(self, why: str) -> None:
        still_on = []
        if self.bus:
            for i, (mid, _n) in enumerate(MOTORS):
                if self.alive[i]:
                    for _ in range(5):              # 끄고 다시 읽어 확인, 안 꺼졌으면 재시도
                        try:
                            self.bus.set_torque(mid, False)
                            r = self.bus.read(mid, R_TORQUE, 1)
                            if r is not None and r[0] == 0:
                                break
                        except Exception:
                            pass
                    else:
                        still_on.append(str(mid))
                self.torque[i] = False
                self.sent[i] = None
                self.over_since[i] = None
        if still_on:
            why += f"  [경고] ID {', '.join(still_on)} 토크가 꺼졌는지 확인 못 함 - 전원을 확인하세요"
        self.status.set(why)

    # -- 주기 --
    def _tick(self) -> None:
        if self.bus:
            try:
                self._step()
            except Exception as exc:
                self.torque_off(f"[통신 오류] {exc} - 토크 OFF")
                self.bus = None
        self.root.after(TICK_MS, self._tick)

    def _step(self) -> None:
        for i, (mid, _n) in enumerate(MOTORS):               # 바뀐 목표만 보낸다
            if self.alive[i] and self.torque[i] and self.goal[i] != self.sent[i]:
                sp, ac = self.speed[i]
                self.bus.move(mid, self.goal[i], sp, ac)
                self.sent[i] = self.goal[i]

        n = len(MOTORS)
        for _ in range(POLLS_PER_TICK):                      # 모터 둘씩 돌려 읽기
            i = self.poll_i
            self.poll_i = (self.poll_i + 1) % n
            if self.poll_i == 0:
                self.round += 1
            if not self.alive[i]:
                continue
            mid = MOTORS[i][0]
            r = self.bus.pos_load(mid)
            if r is None:
                continue
            self.pos[i], self.load[i] = r
            if self.load[i] > LOAD_ABORT:
                self.torque_off(f"[중단] ID {mid} 부하 {self.load[i]} > {LOAD_ABORT} - 전 모터 토크 OFF (역구동 가능)")
                return
            if self.torque[i] and self.load[i] > LOAD_SUSTAIN:
                now = time.perf_counter()
                if self.over_since[i] is None:
                    self.over_since[i] = now
                elif now - self.over_since[i] >= LOAD_SUSTAIN_S:
                    self.torque_off(f"[중단] ID {mid} 부하 {self.load[i]} > {LOAD_SUSTAIN} 가 "
                                    f"{LOAD_SUSTAIN_S:g}초 지속 - 전 모터 토크 OFF (역구동 가능)")
                    return
            else:
                self.over_since[i] = None
            if self.poll_i == 0 and self.round % TEMP_EVERY == 0:
                self.temp[i] = self.bus.temp(mid)
                if self.temp[i] is not None and self.temp[i] >= TEMP_ABORT_C:
                    self.torque_off(f"[중단] ID {mid} 온도 {self.temp[i]}C - 전 모터 토크 OFF")
                    return

        for i in range(n):
            if not self.alive[i]:
                self.rows[i]["info"].set("응답 없음")
                continue
            p = self.pos[i]
            t = self.temp[i]
            self.rows[i]["info"].set(
                f"실측 {'-' if p is None else f'{step_to_deg(i, p):+7.1f}도 (step {p})'}"
                f"   부하 {self.load[i]}"
                f"   {'-' if t is None else f'{t}C'}"
                f"   {'ON' if self.torque[i] else 'OFF'}")

    def _close(self) -> None:
        self.torque_off("종료")
        if self.bus:
            self.bus.close()
        self.root.destroy()


def main() -> None:
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
