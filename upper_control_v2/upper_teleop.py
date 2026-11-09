"""upper_teleop.py  -  Touch X 펜 하나 -> 상위 제어기 -> FR3 오른팔 + 엔도리스트 손목 (노드 하나)

    ./run_upper_right.sh                          ROS 환경을 잡고 이 파일을 띄운다
    ./run_upper_right.sh --scale 1                위치 1:1 (기본 1/3)
    ./run_upper_right.sh --retreat 0.015          시작 깊이에서 뒤로 뺄 수 있는 양 (기본 1.5 cm)
    ./run_upper_right.sh --mount-roll 90          장착각
    ./run_upper_right.sh --rot-center 0           펜만 돌릴 때 손목 Pitch 축을 고정 (FR3 는 회전에 안 움직임)
    ./run_upper_right.sh --no-roll-share          셰프트 롤을 손목 혼자 맡는다 (FR3 J7 안 씀)
    ./run_upper_right.sh --help                   옵션 전부

구조 (2026-11-09)
    펜 -> 상위 제어기 (coordinator.py, 계산만) -+-> FR3 제어기  target_pose (팁 위치) + roll_command (셰프트 롤)
                                               +-> 손목 창     Roll / Pitch / Yaw / Grip 목표 (50 Hz 서보 루프)
    상위 제어기가 집게 목표 하나를 정하고 FR3 와 손목에 나눈다. 분담표와 이유는 coordinator.py 맨 위.
    이 파일은 입출력만 한다: 펜, FR3 실측(tip_pose, joint_states, posture)을 모아 넘기고, 나온 명령을 보낸다.
    FR3 제어기와 touch_teleop_node.py 는 고치지 않았다. TouchTeleop 을 상속해서 충돌 감시 /
    종료 복귀(park) 는 그대로 쓴다.

조작 (--follow button, 기본)
    [펜 제어 켜기] -> 앞(검은) 버튼을 한 번 누른다 -> 그 순간 펜 위치/자세 = 집게 끝 위치/자세 (원점).
    그 뒤로는 버튼과 상관없이 펜의 상대 움직임을 계속 따라간다. 뒤(흰) 버튼 누르는 동안 Jaw 벌림.
    앞 버튼을 한 번 더 누르면 종료 (Ctrl-C 와 같다: 손목 원점 -> FR3 복귀 -> 끝남).
    위치는 FR3 베이스(지면) 고정 기준: Touch -z(손 앞) = 베이스 +x, +y(위) = +z, +x(오른쪽) = -y.
    회전은 누른 순간 펜 자세 = 집게 자세에서 펜이 돈 만큼 (상대).
    안전 정지가 걸리면 그 자리에 서고 펜 제어가 꺼진다 -> 원인을 보고 다시 켠 뒤 앞 버튼.

시작 조건 (FR3 제어기를 띄우기 전에)
    집게 끝을 구멍에서 15 cm 넣고, 손목은 곧게 편다 (Pitch / Yaw 0). 제어기는 ./run_fr3_right_15cm.sh 로
    (trocar_depth 0.15). 창에 '시작 깊이' 가 15 cm 로 나오는지 볼 것.

run_teleop_right.sh(touch_teleop_node), fr3_endowrist.py, ../Endowrist/run_endowrist_right.sh 와 같이 띄우지 말 것
(띄우면 시작할 때 '다른 노드가 이미 이 팔을 몬다' 로 거부한다).

기록
    매 틱(200 Hz) 펜 / 집게 목표 / FR3 명령과 실측 / 손목 명령과 실측 / 롤 나눔을 CSV 로 남긴다
    (기본 logs/coord_날짜_시각.csv, --log none 이면 안 남김). 분담 확인과 끝단 포함 레이턴시 분석에 쓴다.

종료
    창을 닫거나 터미널에서 Ctrl-C (또는 앞 버튼 두 번째): 펜 제어 끔 -> 손목 원점 -> FR3 시작 자세로 복귀(park, 관절 형상까지 = J7 롤도 되돌림,
    기다릴 것) -> 손목 토크 OFF. 복귀 중 Ctrl-C 한 번 더 = 복귀 기다리지 않고 나간다
    (팔은 제어기 타임아웃으로 선다). pkill 금지 (SIGTERM 도 복귀 명령이 나간다).
"""
from __future__ import annotations

import os as _os
import sys as _sys
# 손목 제어기 (Endowrist 저장소) 의 모듈을 쓴다: fr3_endowrist, new_axis_slider.
# 이 폴더는 Endowrist 저장소 안 upper_control/ 이고, ~/Endowrist/Rosota-Upper-Control 은 그 바로가기다.
_HERE = _os.path.dirname(_os.path.realpath(__file__))
for _c in (_os.path.join(_HERE, ".."), _os.path.join(_HERE, "..", "Endowrist")):
    if _os.path.exists(_os.path.join(_c, "fr3_endowrist.py")):
        if _os.path.normpath(_c) not in _sys.path:
            _sys.path.insert(0, _os.path.normpath(_c))
        break
import fr3_endowrist as fe              # tkinter 가 없으면 여기서 시스템 파이썬으로 다시 실행된다

import argparse
import csv
import importlib.util
import math
import os
import signal
import struct
import threading
import time
import tkinter as tk
from types import SimpleNamespace

import numpy as np

import new_axis_slider as base
from coordinator import Command, Coordinator, Fr3State, Geometry, Split
from fr3_endowrist import BTN_BACK, PenApp, Rot, ShmPen
from new_axis_slider import AXES

TT_PATH = os.path.expanduser("~/Rosota-FR3-Control/ros2_ws/install/laparo_twist_controller/"
                             "lib/laparo_twist_controller/touch_teleop_node.py")
ARM = "right"
CONTROLLER = "laparo_joint_velocity_controller"
TIP_STALE_S = 0.2              # 이보다 오래된 tip_pose 는 끊긴 것으로 보고 손목을 세운다
J7_STALE_S = 0.2               # 이보다 오래된 joint_states 는 모르는 것으로 (롤 넘김 멈춤)
POSTURE_STALE_S = 0.5
OMEGA_TAU_S = 0.02             # 팁 각속도 추정 필터
V_WARN = 0.045                 # FR3 팁 명령 속도가 이걸 넘으면 경고 (제어기 상한 0.05 m/s)
DEPTH_WARN = 0.01              # 시작 깊이가 --trocar-depth 와 이만큼 넘게 다르면 경고 [m]
LOG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")


def _load_touch_teleop():
    """touch_teleop_node.py 를 고치지 않고 모듈로 불러온다 (설치본 = src 와 같은 파일)."""
    spec = importlib.util.spec_from_file_location("touch_teleop_node", TT_PATH)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


tt = _load_touch_teleop()
import rclpy                                                    # noqa: E402  (tt 가 이미 불렀다)
from rclpy.executors import SingleThreadedExecutor             # noqa: E402
from geometry_msgs.msg import PoseStamped                      # noqa: E402
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import JointState                         # noqa: E402
from std_msgs.msg import Float64MultiArray                     # noqa: E402


# ---- 기록 --------------------------------------------------------------------
def _q(R) -> list:
    return list(tt.quat_from_matrix(R)) if R is not None else [""] * 4


def _v(x, n: int = 3) -> list:
    return [float(a) for a in x] if x is not None else [""] * n


def _ax(d, keys=("Roll", "Pitch", "Yaw", "Grip")) -> list:
    return [float(d[k]) for k in keys] if d is not None else [""] * len(keys)


class CsvLog:
    """매 틱 한 줄. 시각은 time.monotonic() (펜 공유 메모리 stamp 와 맞추려면 wall 열을 쓴다)."""
    COLS = (["t", "wall", "enabled", "clutch", "front", "back"]
            + [f"pen_{a}" for a in "xyz"] + [f"pen_q{a}" for a in "xyzw"]
            + [f"cp_{a}" for a in "xyz"] + [f"cmd_{a}" for a in "xyz"]
            + [f"tip_{a}" for a in "xyz"] + [f"tip_q{a}" for a in "xyzw"]
            + [f"wpen_q{a}" for a in "xyzw"] + [f"wdes_q{a}" for a in "xyzw"] + [f"wcmd_q{a}" for a in "xyzw"]
            + [f"raw_{a}" for a in ("roll", "pitch", "yaw")]
            + [f"out_{a}" for a in ("roll", "pitch", "yaw", "grip")]
            + [f"gui_{a}" for a in ("roll", "pitch", "yaw", "grip")]
            + [f"meas_{a}" for a in ("roll", "pitch", "yaw", "grip")]
            + ["roll_twist", "roll_rate", "roll_hold", "j7", "governor", "margin",
               "fr3_err", "v_cmd", "rate_limited", "wrist_speed", "tip_age",
               "pen_age", "v_pen", "pivot_req", "depth_req", "ws_limited", "tip_pivot", "tip_depth", "trip"])

    def __init__(self, path: str):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        self.path = path
        self.fh = open(path, "w", newline="", buffering=1 << 16)
        self.w = csv.writer(self.fh)
        self.w.writerow(self.COLS)

    def row(self, values: list) -> None:
        # 시각(t, wall)은 전체 자릿수, 나머지는 유효숫자 7 자리 (6 자리면 wall 시각이 초 단위로 뭉개진다)
        self.w.writerow([repr(x) if i < 2 else (f"{x:.7g}" if isinstance(x, float) else x)
                         for i, x in enumerate(values)])

    def close(self) -> None:
        try:
            self.fh.close()
        except Exception:
            pass


class ServoLog:
    """서보 통신 기록 (CSV 옆 _servo.csv). 폴링 한 번 = 'P' 줄 (요청/응답 시각, 모터 ID, 위치 step, 부하),
    sync_move 한 번 = 'M' 줄 (보낸 시각, step x4). 시각은 time.monotonic() - CSV 의 t 와 같은 기준.
    창의 meas_* 열은 모터마다 25 Hz 로 읽은 값을 창 틱에 넘긴 것이라 수십 ms 묵는다. 레이턴시는 이걸로 본다."""

    def __init__(self, path: str):
        self.path = path
        self.fh = open(path, "w", buffering=1 << 16)
        self.fh.write("kind,t0,t1,id,a,b,c,d\n")

    def wrap(self, bus) -> None:
        pos_load, sync_move, fh = bus.pos_load, bus.sync_move, self.fh

        def logged_pos_load(mid):
            t0 = time.monotonic()
            r = pos_load(mid)
            t1 = time.monotonic()
            if r is not None and not fh.closed:
                fh.write(f"P,{t0!r},{t1!r},{mid},{r[0]},{r[1]},,\n")
            return r

        def logged_sync_move(ids, positions, speed, acc):
            t0 = time.monotonic()
            sync_move(ids, positions, speed, acc)
            if not fh.closed:
                fh.write(f"M,{t0!r},{time.monotonic()!r},," + ",".join(str(int(p)) for p in positions) + "\n")

        bus.pos_load, bus.sync_move = logged_pos_load, logged_sync_move

    def close(self) -> None:
        try:
            self.fh.close()
        except Exception:
            pass


# ---- ROS 노드: 입출력 + 상위 제어기 ------------------------------------------------
class EndowristTeleop(tt.TouchTeleop):
    """매 틱: 펜 + FR3 실측 -> Coordinator.step() -> FR3 토픽 발행, 손목 명령은 창이 가져간다."""

    def __init__(self, args, opt, coord: Coordinator, log: CsvLog | None):
        self.opt = opt
        self.coord = coord
        self.log = log
        self.lock = threading.Lock()
        self.enabled = False                     # 창의 [펜 제어 켜기]
        self.session = 0                         # 켤 때마다 +1. 지난 세션의 손목 명령을 창이 쓰지 않게
        self.want_enable: dict | None = None     # 켤 때 창이 넣는 손목 지금 목표
        self.wrist_q = {a: 0.0 for a in AXES}    # 창이 매 틱 넣는다: 손목 지금 목표 (req)
        self.wrist_meas: dict | None = None      # 창이 매 틱 넣는다: 서보 실측 (축)
        self.wrist_speed = fe.FOLLOW_STEP_S      # 창의 궤적 속도 상한 [step/s]
        self.cmd: Command | None = None
        self.cmd_session = -1
        self.tip_t = -math.inf
        self.tip_w = np.zeros(3)                 # 팁 각속도 (세계) [rad/s]
        self._tip_prev: tuple[float, np.ndarray] | None = None
        self.j7: float | None = None
        self.j7_t = -math.inf
        self.j7_index: int | None = None
        self.governor: float | None = None
        self.margin: float | None = None
        self.posture_t = -math.inf
        self.trocar: np.ndarray | None = None    # 제어기 trocar_pose (래치)
        self.trip_logged = ""
        super().__init__(args)
        self.create_subscription(PoseStamped, f"/{ARM}/{CONTROLLER}/trocar_pose", self._on_trocar,
                                 QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
        ns = f"/{ARM}/{CONTROLLER}"
        if opt.roll_share:
            self.create_subscription(JointState, f"/{ARM}/joint_states", self._on_joints,
                                     qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray, f"{ns}/posture", self._on_posture,
                                 qos_profile_sensor_data)

    # -- FR3 실측 --
    def _on_tip(self, msg) -> None:
        super()._on_tip(msg)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        R = self.tip_rotation
        if self._tip_prev is not None:
            dt = stamp - self._tip_prev[0]
            if 1e-4 < dt < 0.1:
                raw = Rot(R @ self._tip_prev[1].T).as_rotvec() / dt
                self.tip_w += min(1.0, dt / OMEGA_TAU_S) * (raw - self.tip_w)
            elif dt >= 0.1:
                self.tip_w[:] = 0.0
        self._tip_prev = (stamp, R.copy())
        self.tip_t = time.monotonic()

    def _on_joints(self, msg) -> None:
        if self.j7_index is None:
            names = [n for n in msg.name]
            hits = [i for i, n in enumerate(names) if n.endswith("joint7")]
            if not hits:
                return
            self.j7_index = hits[0]
            self.get_logger().info(f"J7 = joint_states[{self.j7_index}] ({names[self.j7_index]})")
        if self.j7_index < len(msg.position):
            self.j7 = float(msg.position[self.j7_index])
            self.j7_t = time.monotonic()

    def _on_trocar(self, msg) -> None:
        p = msg.pose.position
        first = self.trocar is None
        self.trocar = np.array([p.x, p.y, p.z])
        if first:
            self.get_logger().info(f"trocar_pose {np.round(self.trocar, 4).tolist()}")

    def _pen_age(self) -> float:
        """touch_bridge 가 마지막으로 쓴 지 몇 초 (공유 메모리 stamp, gettimeofday 기준)."""
        stamp = struct.unpack_from("<Q", self.touch.mm, tt.OFF_STAMP)[0]
        return time.time() - stamp * 1e-6

    def _on_posture(self, msg) -> None:
        d = msg.data
        if len(d) >= 5:
            self.margin, self.governor = float(d[3]), float(d[4])
            self.posture_t = time.monotonic()

    # -- 창과 주고받기 (창 스레드에서 부른다) --
    def request_enable(self, wrist_q: dict) -> None:
        with self.lock:
            self.session += 1
            self.want_enable = dict(wrist_q)
            self.enabled = True
            self.cmd = None

    def request_disable(self) -> None:
        with self.lock:
            self.enabled = False
            self.want_enable = None

    def put_wrist_state(self, req: dict, meas: dict | None, speed: float) -> None:
        with self.lock:
            self.wrist_q, self.wrist_meas, self.wrist_speed = dict(req), meas, speed

    def wrist_command(self) -> Command | None:
        """지금 세션의 마지막 명령. 없으면 None."""
        with self.lock:
            return self.cmd if self.cmd_session == self.session else None

    # -- 한 틱 (200 Hz) --
    def _tick(self):
        if self.tip_position is None or self.parking or self.blocked:
            return
        sample = self.touch.read()
        if sample is None:                       # writer mid-update; hold for one tick
            return
        position, rotation, buttons, _gimbal = sample
        now = time.monotonic()
        with self.lock:
            want, self.want_enable = self.want_enable, None
            enabled, session = self.enabled, self.session
            wrist_q, meas, speed = dict(self.wrist_q), self.wrist_meas, self.wrist_speed
        if want is not None:
            self.coord.enable(want)
        if not enabled and self.coord.enabled:
            self.coord.disable()

        fr3 = Fr3State(p=self.tip_position.copy(), R=self.tip_rotation.copy(), age=now - self.tip_t,
                       j7=self.j7 if now - self.j7_t < J7_STALE_S else None,
                       governor=self.governor if now - self.posture_t < POSTURE_STALE_S else None,
                       w=self.tip_w.copy(), trocar=self.trocar)
        front, back = bool(buttons & self.clutch_mask), bool(buttons & BTN_BACK)
        pen_age = self._pen_age()
        was = self.coord.clutch
        cmd = self.coord.step(now, position, rotation, front, back, fr3, wrist_q, speed, pen_age)

        if cmd.clutch and not was:
            self.get_logger().info(
                f"추종 시작 (원점 묶음)  제어점 {np.round(self.coord.anchor_cp, 4).tolist()}  "
                f"펜 -z -> {np.round(self.coord.a_map @ [0, 0, -1.0], 3).tolist()}  "
                f"구멍 {cmd.info['rcm_src']}, 시작 깊이 {cmd.info['depth_start'] * 100:.1f} cm")
        elif was and not cmd.clutch:
            self.get_logger().info(f"추종 끝 - 팁 그 자리 {np.round(cmd.p_cmd, 4).tolist()}")
        if cmd.info["trip"] and cmd.info["trip"] != self.trip_logged:
            self.get_logger().error(f"안전 정지: {cmd.info['trip']} - 그 자리에 섭니다. 창에서 다시 켜야 합니다")
        self.trip_logged = cmd.info["trip"]

        self.p_cmd = cmd.p_cmd
        self.roll_twist = cmd.roll_twist
        self.clutch = cmd.clutch
        with self.lock:
            self.cmd, self.cmd_session = cmd, session
        self._publish(-self.tip_rotation[:, 2], cmd.roll_hold)
        if self.log is not None:
            self._log(now, cmd, fr3, position, rotation, front, back, wrist_q, meas, speed, pen_age)

    def _log(self, now, cmd: Command, fr3: Fr3State, pos, rot, front, back, gui, meas, speed, pen_age) -> None:
        c, i = self.coord, cmd.info
        raw = i["req_raw"]
        self.log.row(
            [now, time.time(), int(c.enabled), int(cmd.clutch), int(front), int(back)]
            + _v(pos) + _q(rot) + _v(i["p_cp"]) + _v(cmd.p_cmd) + _v(fr3.p) + _q(fr3.R)
            + _q(None if c.W_pen is None else c.W_pen.m) + _q(None if c.W_des is None else c.W_des.m)
            + _q(None if c.W_cmd is None else c.W_cmd.m)
            + _ax(raw, ("Roll", "Pitch", "Yaw")) + _ax(cmd.wrist) + _ax(gui) + _ax(meas)
            + [cmd.roll_twist, i["roll_rate"], int(cmd.roll_hold),
               "" if fr3.j7 is None else fr3.j7, "" if fr3.governor is None else fr3.governor,
               "" if self.margin is None else self.margin, i["fr3_err"], i["v_cmd"],
               int(i["rate_limited"]), float(speed), fr3.age,
               pen_age, i["v_pen"], i["pivot_req"], i["depth_req"], int(i["ws_limited"]),
               i["tip_pivot"], i["tip_depth"], i["trip"]])


# ---- 창 (손목 서보 루프 + 표시) ------------------------------------------------------
class TeleopApp(PenApp):
    def __init__(self, root: tk.Tk, pen, node: EndowristTeleop, stop_flag: dict, pen_note: str = ""):
        self.node = node
        self.stop_flag = stop_flag
        self.closing = False
        self.info: dict = {}
        super().__init__(root, pen, pen_note)
        root.title("Touch X -> 상위 제어기 -> FR3 + 엔도리스트 (Linux)")

    def _connect(self) -> None:
        super()._connect()
        slog = getattr(self.node, "servo_log", None)
        if self.bus is not None and slog is not None:
            slog.wrap(self.bus)                  # 폴링 / 명령을 시각과 함께 남긴다 (동작은 그대로)

    # -- 켜기 / 끄기: FR3 도 같이 --
    def _pen_arm(self) -> None:
        super()._pen_arm()
        if self.armed:
            self.node.request_enable(self.req)
            self.status.set("펜 제어 켜짐 - 앞 버튼 한 번 = 그 순간부터 계속 추종, 한 번 더 = 종료 (Ctrl-C 와 같음)"
                            if self.node.opt.follow == "button" else
                            "펜 제어 켜짐 - 앞 버튼을 누르는 동안 FR3 와 손목이 같이 따라갑니다")

    def _pen_stop(self) -> None:
        self.node.request_disable()              # FR3 는 다음 틱에 놓은 것으로 보고 그 자리에 선다
        super()._pen_stop()

    # -- 주기 --
    def _tick(self) -> None:
        if self.stop_flag["now"] and not self.closing:
            self._close()
            return
        super()._tick()

    def _measured(self) -> dict | None:
        """서보 실측 -> 축 (행렬을 거꾸로). 모터 하나라도 모르면 None."""
        if not self.bus or any(p is None for p in self.pos):
            return None
        ax = base.axes_from_motors([base.deg_of(i, p) for i, p in enumerate(self.pos)])
        return None if ax is None else dict(zip(AXES, ax))

    def _pen_drive(self, s, now: float) -> None:
        self.node.put_wrist_state(self.req, self._measured(), self.max_step_s)
        cmd = self.node.wrist_command()
        if cmd is not None and cmd.info["quit"]:
            self.status.set("앞 버튼 두 번째 - 종료합니다 (Ctrl-C 와 같음). 손목 원점 -> FR3 시작 자세로 복귀.")
            self.stop_flag["now"] = True         # 다음 창 틱에서 _close -> main 이 복귀(park) 후 종료
            return
        if cmd is not None and cmd.info["trip"]:
            self.info = cmd.info
            self._pen_stop()                     # 상위 제어기가 이미 끊었다 - 창도 끈다
            self.status.set(f"[안전 정지] {cmd.info['trip']} - 그 자리에 섰습니다. 원인 확인 후 다시 켜고 앞 버튼")
            self.pen_warn.set(f"안전 정지: {cmd.info['trip']}")
            return
        if cmd is None or cmd.wrist is None:
            return
        self.clutch = cmd.clutch
        self.info = cmd.info
        self.pen_grip = cmd.wrist["Grip"]
        warn = []
        if cmd.info["aligning"]:
            warn.append(f"거치대 방향 맞추는 중 - FR3 는 고정, 손목만 돕니다 (기준: {cmd.info['dock_src']})")
        elif cmd.info["ramping"]:
            warn.append("팁이 펜 자세로 천천히 가는 중 - FR3 레버 보정 잠시 끔")
        if cmd.info["align_resid"] == cmd.info["align_resid"] and cmd.info["align_resid"] > 3.0:
            warn.append(f"손목 한계 때문에 거치대 방향과 {cmd.info['align_resid']:.0f}도 덜 맞았습니다")
        if cmd.info["over"]:
            warn.append("손목 한계 밖 - " + " / ".join(cmd.info["over"]) + " (펜을 되돌리거나 다시 잡으세요)")
        if cmd.info["rate_limited"]:
            warn.append("손목 속도 상한 - 회전을 늦춰 따라갑니다")
        if cmd.info["v_cmd"] > V_WARN:
            warn.append(f"FR3 팁 명령 {cmd.info['v_cmd'] * 1e3:.0f} mm/s - 제어기 상한(50) 근처, 손을 늦추세요")
        if cmd.info["ws_limited"]:
            warn.append(f"구멍 기준 한계에서 잘림 (피벗 요청 {cmd.info['pivot_req']:.0f}도, "
                        f"깊이 요청 {cmd.info['depth_req'] * 100:.1f} cm)")
        if abs(cmd.info["depth_start"] - self.node.opt.trocar_depth) > DEPTH_WARN:
            warn.append(f"시작 깊이 {cmd.info['depth_start'] * 100:.1f} cm 가 설정 "
                        f"{self.node.opt.trocar_depth * 100:.1f} cm 와 다름 - 제어기 trocar_depth 확인")
        self.pen_warn.set("   ".join(warn))
        if any(abs(cmd.wrist[a] - self.req[a]) > 1e-6 for a in AXES):
            for a in AXES:
                self._put(a, cmd.wrist[a])
            self._update_goal()

    def _pen_show(self, s) -> None:
        state = ("추종 중" if self.clutch else "켜짐 (앞 버튼 = 시작)") if self.armed else "꺼짐"
        self.pen_line.set(f"[{state}]  펜 x{s.pos[0]:+7.1f} y{s.pos[1]:+7.1f} z{s.pos[2]:+7.1f} mm"
                          f"   버튼 앞{int(s.front)} 뒤{int(s.back)}   Grip {self.pen_grip:5.1f}"
                          f"   손목 남은 오차 {max(abs(self.goal[a] - self.q[a]) for a in AXES):4.1f}도")
        i, n = self.info, self.node
        if not i or not self.armed:
            self.pen_rel.set(self._split_text())
            return
        j7 = i.get("j7_moved")
        j7s = "J7 모름" if j7 is None else f"J7 {math.degrees(j7):+5.1f}도"
        gov = "" if n.governor is None or n.governor >= 0.999 else f"   governor {n.governor:.2f}"
        self.pen_rel.set(
            f"[{i['state']}]  구멍 기준: 깊이 {i['tip_depth'] * 100:4.1f} cm (시작 {i['depth_start'] * 100:.1f}), "
            f"기울기 {i['tip_pivot']:4.1f}/{n.opt.pivot_max:g}도   "
            f"FR3 명령 {i['v_cmd'] * 1e3:4.0f} mm/s, 추종 오차 {i['fr3_err'] * 1e3:4.1f} mm{gov}\n"
            f"롤 나눔: {j7s} ({math.degrees(i['roll_rate']):+5.1f}도/s, {i['roll_why']})   "
            + self._split_text())

    def _split_text(self) -> str:
        o, g = self.node.opt, self.node.coord.geom
        return (f"배율 {o.scale:.2f}   회전 중심 λ={o.rot_center:g}   장착각 {o.mount_roll:+.0f}도   "
                f"손목 지연 {o.wrist_delay * 1e3:.0f}+{o.wrist_tau * 1e3:.0f} ms   손목 속도 {self.max_step_s:.0f} step/s   "
                f"손목 길이 {g.tip_to_pitch * 1e3:+.1f}/{g.pitch_to_yaw * 1e3:.1f}/{g.yaw_to_jaw * 1e3:.1f} mm")

    def _close(self) -> None:
        """창 닫기 / Ctrl-C: 펜 제어만 끄고 창 루프를 끝낸다. 복귀(park)와 토크 OFF 는 main 이 한다."""
        if self.closing:
            return
        self.closing = True
        self._pen_stop()
        self.status.set("종료 중 - FR3 시작 자세로 복귀합니다. 팔 주변을 비우세요.")
        self.root.quit()


def home_wrist(app: TeleopApp, root: tk.Tk, timeout: float = 6.0) -> bool:
    """끝낼 때 손목을 원점(Roll/Pitch/Yaw/Grip 0)으로. 토크가 켜져 있을 때만. 창 루프를 직접 돌린다."""
    if not app.bus or not all(app.torque):
        return False
    # 창 주기(_tick)는 종료하면서 이미 멈췄다 (_close 가 다음 틱을 예약하지 않는다). 그래서 궤적 + 서보
    # 통신을 여기서 직접 돈다 - 창 틱에 맡기면 목표만 0 이 되고 서보에는 아무것도 안 나간다.
    app.zero_all()
    app.status.set("종료 중 - 손목을 원점으로 돌립니다")
    end = time.time() + timeout
    settle = None
    while time.time() < end and app.bus and all(app.torque):
        app._trajectory()
        app._comm()
        root.update()
        if settle is None and max(abs(app.goal[a] - app.q[a]) for a in AXES) < 0.3:
            settle = time.time() + 0.4           # 궤적이 끝난 뒤 서보가 실제로 닿을 시간
        if settle is not None and time.time() >= settle:
            return True
        time.sleep(base.TICK_MS / 1000.0)
    return False


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=None, help="서보 시리얼 포트. 없으면 엔도리스트 보드 고정 경로 / 하나일 때 자동")
    ap.add_argument("--shm", default="touch_bridge_right", help="touch_bridge 공유 메모리 이름")
    ap.add_argument("--scale", type=float, default=1.0 / 3.0, help="펜 -> 집게 끝 이동 배율 (기본 1/3, 모든 방향)")
    ap.add_argument("--no-align-start", dest="align_start", action="store_false",
                    help="거치대 기준을 끈다 (누른 순간 자세에서 바로 상대 추종, v1 과 같음)")
    ap.add_argument("--align-time", type=float, default=2.5, help="켤 때 거치대 방향 맞추는 최소 시간 [s]")
    ap.add_argument("--follow-ref", choices=("press", "dock"), default="press",
                    help="누른 뒤 방향 기준. press = 누른 순간 자세에서 펜이 돈 만큼 (v1, 기본), dock = 펜이 거치대에서 돈 만큼")
    ap.add_argument("--dock-open", choices=("y", "z", "none"), default="y",
                    help="켤 때 집게가 벌어지는 방향 (베이스 축). y = 좌우 (기본), z = 위아래, none = 롤은 그대로")
    ap.add_argument("--map-roll", type=float, default=0.0,
                    help="손 좌우/위아래 -> 기구 축을 셰프트 둘레로 돌리는 각 [도] (화면 좌우가 안 맞을 때 90 / -90 / 180)")
    ap.add_argument("--map-frame", choices=("base", "device", "jaw", "shaft"), default="base",
                    help="펜 위치 매핑 기준. base = FR3 베이스(지면) 고정 (Touch -z = 베이스 +x, +y = +z, +x = -y, 기본), "
                         "device = 누른 순간 셰프트 기준, jaw / shaft = 펜 몸통 기준 (예전)")
    gd = Geometry()
    g = ap.add_argument_group("기하 (da Vinci S Maryland Bipolar Forceps 420172)")
    g.add_argument("--mount-roll", type=float, default=gd.mount_roll, help="FR3 팁 좌표계 -> 손목 좌표계, 셰프트 축 둘레 각 [도] (기본 180)")
    g.add_argument("--pitch-to-yaw", type=float, default=gd.pitch_to_yaw, help="Pitch 축 -> Yaw 축 [m] (dVRK 420172)")
    g.add_argument("--yaw-to-jaw", type=float, default=gd.yaw_to_jaw, help="Yaw 축(앞쪽 핀) -> 집게 끝 [m] (실측 약 19.5 mm)")
    g.add_argument("--tip-to-pitch", type=float, default=None,
                   help="FR3 팁 -> Pitch 축 [m]. 안 주면 -(pitch-to-yaw + yaw-to-jaw) (FR3 팁 = 펴진 집게 끝)")
    d = Split()
    w = ap.add_argument_group("추종 / 구멍 / 안전 정지")
    w.add_argument("--follow", choices=("button", "hold"), default=d.follow,
                   help="button = 앞 버튼 한 번 누르면 그때부터 계속 추종, hold = 누르는 동안만 (래칫)")
    w.add_argument("--trocar-depth", type=float, default=d.trocar_depth,
                   help="시작할 때 구멍 -> 집게 끝 [m]. 제어기 trocar_depth 와 같아야 한다")
    w.add_argument("--pivot-max", type=float, default=d.pivot_max, help="시작 셰프트 축에서 기울 수 있는 각 [도]")
    w.add_argument("--cannula", type=float, default=d.cannula, help="캐뉼라가 구멍에서 안쪽으로 나온 길이 [m]")
    w.add_argument("--retreat", type=float, default=d.retreat_max, help="시작 깊이에서 뒤로 뺄 수 있는 양 [m] (기본 1.5 cm)")
    w.add_argument("--depth-min", type=float, default=None,
                   help="구멍 -> 집게 끝 하한 [m]. 안 주면 시작 깊이 - --retreat")
    w.add_argument("--depth-max", type=float, default=d.depth_max, help="구멍 -> 집게 끝 상한 [m]")
    w.add_argument("--stop-pen-jump", type=float, default=d.stop_pen_jump, help="한 틱 펜 이동이 넘으면 정지 [m]")
    w.add_argument("--stop-pen-speed", type=float, default=d.stop_pen_speed, help="펜 속도가 넘으면 정지 [m/s]")
    w.add_argument("--stop-fr3-err", type=float, default=d.stop_fr3_err, help="FR3 명령-실측 차가 넘으면 정지 [m]")
    s = ap.add_argument_group("분담 (coordinator.py 맨 위 표)")
    s.add_argument("--rot-center", type=float, default=d.rot_center,
                   help="펜만 돌렸을 때 제자리인 점. 1 = 집게 끝 (FR3 가 손목 레버 보상), 0 = 손목 Pitch 축 "
                        "(FR3 는 회전에 안 움직임), 사이 값 = 그 사이 점")
    s.add_argument("--no-roll-share", dest="roll_share", action="store_false",
                   help="셰프트 롤을 손목 혼자 맡는다 (FR3 J7 을 안 쓴다, 지난 버전)")
    s.add_argument("--roll-deadband", type=float, default=d.roll_deadband, help="손목 Roll 이 가운데에서 이만큼은 혼자 [도]")
    s.add_argument("--roll-tau", type=float, default=d.roll_tau, help="FR3 가 넘겨받는 시정수 [s]")
    s.add_argument("--roll-rate", type=float, default=d.roll_rate, help="FR3 가 넘겨받는 속도 상한 [도/s]")
    s.add_argument("--roll-fr3-max", type=float, default=d.roll_fr3_max,
                   help="노드가 뜬 뒤 J7 이 돌아도 되는 양 [도] (손목 케이블 감김)")
    s.add_argument("--j7-margin", type=float, default=d.j7_margin, help="J7 한계까지 이만큼 남으면 그 쪽으로 안 넘김 [rad]")
    s.add_argument("--wrist-delay", type=float, default=d.wrist_delay, help="손목 자세 목표 지연 [s]")
    s.add_argument("--wrist-tau", type=float, default=d.wrist_tau, help="손목 자세 목표 1차 지체 [s]")
    s.add_argument("--rate-margin", type=float, default=d.rate_margin,
                   help="집게 자세 목표를 손목 궤적 속도의 이 몫까지만 (아주 크게 = 안 깎음)")
    s.add_argument("--pivot-lead", type=float, default=d.pivot_lead,
                   help="피벗 보상에 쓸 FR3 자세를 이만큼 앞당겨 예측 [s] (0 = 예측 안 함)")
    s.add_argument("--wrist-speed", type=float, default=float(base.MAX_STEP_S_HARD),
                   help=f"손목 궤적 속도 상한 [step/s] (가장 많이 도는 모터). 기본 {base.MAX_STEP_S_HARD:.0f} (창 슬라이더 최대), "
                        f"최대 {base.SERVO_SPEED} (서보 속도 그물). 창 슬라이더로도 바꿀 수 있다")
    ap.add_argument("--log", default="auto", help="CSV 기록 경로. auto = logs/coord_날짜_시각.csv, none = 안 남김")
    ap.add_argument("--no-park", dest="park", action="store_false", help="종료할 때 FR3 를 시작 자세로 되돌리지 않는다")
    ap.add_argument("--park-timeout", type=float, default=40.0)
    opt = ap.parse_args()

    geom = Geometry(mount_roll=opt.mount_roll, tip_to_pitch=opt.tip_to_pitch,
                    pitch_to_yaw=opt.pitch_to_yaw, yaw_to_jaw=opt.yaw_to_jaw)
    split = Split(rot_center=opt.rot_center, roll_share=opt.roll_share, roll_deadband=opt.roll_deadband,
                  roll_tau=opt.roll_tau, roll_rate=opt.roll_rate, roll_fr3_max=opt.roll_fr3_max,
                  j7_margin=opt.j7_margin, wrist_delay=opt.wrist_delay, wrist_tau=opt.wrist_tau,
                  rate_margin=opt.rate_margin, pivot_lead=opt.pivot_lead, follow=opt.follow,
                  trocar_depth=opt.trocar_depth, pivot_max=opt.pivot_max, depth_min=opt.depth_min, cannula=opt.cannula, retreat_max=opt.retreat,
                  depth_max=opt.depth_max, stop_pen_jump=opt.stop_pen_jump, stop_pen_speed=opt.stop_pen_speed,
                  stop_fr3_err=opt.stop_fr3_err, map_roll=opt.map_roll,
                  align_start=opt.align_start, align_time=opt.align_time,
                  dock_open="" if opt.dock_open == "none" else opt.dock_open, follow_ref=opt.follow_ref)
    coord = Coordinator(geom, split, scale=opt.scale, map_frame=opt.map_frame, tip_stale=TIP_STALE_S)
    log = None
    if opt.log != "none":
        path = (os.path.join(LOG_DIR, time.strftime("coord_%Y%m%d_%H%M%S.csv")) if opt.log == "auto"
                else os.path.expanduser(opt.log))
        log = CsvLog(path)
    servo_log = ServoLog(log.path[:-4] + "_servo.csv") if log is not None else None

    ns = f"/{ARM}/{CONTROLLER}"
    targs = SimpleNamespace(                     # touch_teleop_node --arm right --roll-scale 0 과 같은 값
        arm=ARM, shm=opt.shm, controller=CONTROLLER, scale=opt.scale, roll_scale=0.0,
        clutch_button="front", map_roll_offset=0.0, map_reference="tool", rate=200.0,
        vla=False, vla_rate=10.0, vla_action_steps=8, vla_anchor_source="tip", vla_clutch_pulse=False,
        base_frame=f"{ARM}_fr3_link0", tip_topic=f"{ns}/tip_pose", target_topic=f"{ns}/target_pose",
        roll_topic=f"{ns}/roll_command", homing_topic=f"{ns}/homing_active",
        return_home_service=f"{ns}/return_home", allow_shared_target=False,
        park=opt.park, park_timeout=opt.park_timeout)

    rclpy.init()
    node = EndowristTeleop(targs, opt, coord, log)
    node.servo_log = servo_log
    stop = {"now": False}

    def on_signal(_signum, _frame):
        if stop["now"]:
            raise KeyboardInterrupt
        stop["now"] = True

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    # 다른 노드(run_teleop_right.sh 등)가 이미 이 팔을 몰고 있으면 시작하지 않는다
    settle = time.time() + 1.5
    while rclpy.ok() and time.time() < settle and not stop["now"]:
        rclpy.spin_once(node, timeout_sec=0.05)
    conflicts = node.conflicting_publishers()
    if conflicts or stop["now"]:
        if conflicts:
            node.get_logger().fatal(
                "다른 노드가 이미 이 팔을 몰고 있습니다: "
                + ", ".join(f"{t} (+{n})" for t, n in conflicts)
                + "  -> run_teleop_right.sh 를 먼저 끄세요 (Ctrl-C, park 끝까지). 시작하지 않습니다.")
        node.destroy_node()
        rclpy.shutdown()
        if log is not None:
            log.close()
        if servo_log is not None:
            servo_log.close()
        return
    node.blocked = False
    node.get_logger().info(
        f"sole publisher for this arm - driving (손목 포함, [펜 제어 켜기] 후 앞 버튼). "
        f"추종 {split.follow}, 배율 {opt.scale:.2f}, 구멍 {split.trocar_depth * 100:g} cm / "
        f"피벗 {split.pivot_max:g}도 / 깊이 시작-{split.retreat_max * 100:g} cm ~ {split.depth_max * 100:g} cm, "
        f"손목 길이 {geom.tip_to_pitch * 1e3:+.1f}/{geom.pitch_to_yaw * 1e3:.1f}/{geom.yaw_to_jaw * 1e3:.1f} mm. "
        f"분담: 회전 중심 λ={split.rot_center:g}, 롤 나눔 {'켬' if split.roll_share else '끔'}"
        f"{f' (데드밴드 {split.roll_deadband:g}도, J7 최대 {split.roll_fr3_max:g}도)' if split.roll_share else ''}, "
        f"손목 지연 {split.wrist_delay * 1e3:.0f}+{split.wrist_tau * 1e3:.0f} ms, 예측 {split.pivot_lead * 1e3:.0f} ms"
        + (f", 기록 {log.path}" if log else ""))

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinning = threading.Event()
    spinning.set()

    def spin():
        while spinning.is_set() and rclpy.ok():
            executor.spin_once(timeout_sec=0.05)

    spinner = threading.Thread(target=spin, daemon=True)
    spinner.start()

    port, why = fe.pick_port(opt.port)
    base.PORT = port or "(포트 없음)"
    speed = max(50.0, min(float(base.SERVO_SPEED), opt.wrist_speed))
    base.MAX_STEP_S = speed
    base.MAX_STEP_S_HARD = max(base.MAX_STEP_S_HARD, speed)
    root = tk.Tk()
    app = TeleopApp(root, ShmPen(opt.shm), node, stop, why)
    try:
        root.mainloop()
    except KeyboardInterrupt:
        stop["now"] = True
    finally:
        node.request_disable()
        try:
            ok = home_wrist(app, root)           # 손목 원점 (FR3 는 그동안 그 자리를 쥐고 있다)
            node.get_logger().info("손목 원점 복귀 " + ("완료" if ok else "안 함 (토크 꺼짐 / 포트 없음 / 시간 초과)"))
        except Exception as exc:
            node.get_logger().warning(f"손목 원점 복귀 실패: {exc}")
        spinning.clear()
        spinner.join(timeout=1.0)
        executor.remove_node(node)
        executor.shutdown()
        try:
            if opt.park and rclpy.ok():
                root.update()                    # '복귀 중' 상태를 창에 보여 준다
                node.park(opt.park_timeout)
        except KeyboardInterrupt:
            node.get_logger().warning("interrupted - leaving the arm where it is")
        finally:
            PenApp._close(app)                   # 펜 닫기, 손목 토크 OFF, 포트 닫기, 창 닫기
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            if log is not None:
                log.close()
                print(f"기록: {log.path}")
            if servo_log is not None:
                servo_log.close()
                print(f"서보 기록: {servo_log.path}")


if __name__ == "__main__":
    main()
