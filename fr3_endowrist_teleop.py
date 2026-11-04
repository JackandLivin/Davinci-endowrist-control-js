"""fr3_endowrist_teleop.py  -  Touch X 펜 하나 -> FR3 오른팔 + 엔도리스트 손목 (노드 하나)

    ./run_endowrist_right.sh                          ROS 환경을 잡고 이 파일을 띄운다
    ./run_endowrist_right.sh --mount-roll 90          장착각
    ./run_endowrist_right.sh --map-frame shaft        펜 위치 매핑을 예전처럼 셰프트 기준으로

run_teleop_right.sh(touch_teleop_node) + fr3_endowrist.py 두 개를 대신한다. 같이 띄우지 말 것
(띄우면 시작할 때 '다른 노드가 이미 이 팔을 몬다' 로 거부한다).
FR3 제어기와 touch_teleop_node.py 는 고치지 않았다. TouchTeleop 을 상속해서 클러치/앵커/
충돌 감시/종료 복귀(park)는 그대로 쓰고, 한 틱의 계산만 바꿨다.

바꾼 것
    1) 셰프트 피벗 보상
       FR3 는 RCM 이라 팁을 옮기면 셰프트가 기운다. 집게의 세계 자세 W = R_tip · C · tip_rot(q)
       (R_tip = FR3 팁 자세 실측, C = 장착각 --mount-roll) 를 펜이 정한 목표로 두고, 손목 각은
       tip_rot(q) = Cᵀ · R_tipᵀ · W 로 푼다. 셰프트가 기운 만큼 손목이 되돌린다.
       클러치를 놓은 동안에도 마지막 자세를 공간에서 유지한다.
    2) 위치 기준 = 집게 앞 끝
       FR3 의 '팁' 은 직선 셰프트 끝(0.515 m 점)이다. 집게 끝은 거기서 손목 링크만큼 더 나가 있다.
           집게 끝 = FR3 팁 + d0·셰프트 + W·(Ry(yaw)ᵀ·(0,0,-l1) + (0,0,-l2))
       펜 위치는 집게 끝 목표가 되고, FR3 에는 거기서 손목 오프셋을 뺀 점을 보낸다.
       d0 = --tip-to-pitch, l1 = --pitch-to-yaw, l2 = --yaw-to-jaw  (**실측해서 넣을 것**)
    3) 노드 하나
       펜은 한 곳에서 한 번 읽고, 클러치를 누른 그 틱에 FR3 앵커와 손목 기준을 같이 잡는다.
       펜 -> 위치 매핑과 펜 -> 회전 매핑이 같은 기준(누른 순간의 집게 자세)을 쓴다 (--map-frame jaw).
       [펜 제어 켜기] 가 FR3 와 손목을 같이 켠다. 토크가 꺼지면 FR3 도 그 자리에 선다.
    4) 레이턴시를 느린 쪽(FR3)으로
       손목 자세 목표에 FR3 팁과 같은 모양의 지연을 건다: --wrist-delay 초 지연 뒤 --wrist-tau 1차 지체.
       FR3 팁 실측 L 84.8 ms, T 202.5 ms (LAPARO_CONTROL_HANDOFF.md §5) 에서 서보 자체 지연
       (~30 ms, 집게 채널 실측 28.8 ms) 을 뺀 값이 기본이다. 3번(레이턴시 측정) 뒤 다시 맞출 것.
       피벗 보상은 지연시키지 않는다 (실측 셰프트 자세로 바로 되돌린다).

종료
    창을 닫거나 터미널에서 Ctrl-C: 펜 제어 끔 -> FR3 시작 자세로 복귀(park, 기다릴 것) -> 손목 토크 OFF.
    복귀 중 Ctrl-C 한 번 더 = 복귀 기다리지 않고 나간다 (팔은 제어기 타임아웃으로 선다).
    pkill 금지 (SIGTERM 도 복귀 명령이 나간다).
"""
from __future__ import annotations

import fr3_endowrist as fe              # tkinter 가 없으면 여기서 시스템 파이썬으로 다시 실행된다

import argparse
import importlib.util
import math
import os
import signal
import threading
import time
import tkinter as tk
from collections import deque
from types import SimpleNamespace

import numpy as np

import new_axis_slider as base
from fr3_endowrist import (GIMBAL_DEG, GRIP_CLOSED, GRIP_RATE, GRIP_USER_MAX, OVER_WARN_DEG,
                           PEN_DT_MAX, SOFT_ZONE_DEG, PenApp, Rot, ShmPen, soft_clip, tip_angles, tip_rot)
from new_axis_slider import AXES, GRIP_MAX, GRIP_MIN, RANGE, yaw_interval

TT_PATH = os.path.expanduser("~/Rosota-FR3-Control/ros2_ws/install/laparo_twist_controller/"
                             "lib/laparo_twist_controller/touch_teleop_node.py")
ARM = "right"
CONTROLLER = "laparo_joint_velocity_controller"

WRIST_DELAY_S = 0.055          # FR3 팁 L 84.8 ms - 서보 자체 ~30 ms
WRIST_TAU_S = 0.20             # FR3 팁 T 202.5 ms
TIP_TO_PITCH_M = 0.0           # FR3 팁(0.515 m 점) -> 손목 Pitch 축, 셰프트 따라 앞으로 [m]
PITCH_TO_YAW_M = 0.0091        # Pitch 축 -> Yaw 축 [m]   (dVRK 바늘 집게 값, 실측해서 바꿀 것)
YAW_TO_JAW_M = 0.0102          # Yaw 축 -> 집게 끝 [m]    (dVRK 바늘 집게 값, 실측해서 바꿀 것)
TIP_STALE_S = 0.2              # 이보다 오래된 tip_pose 는 끊긴 것으로 보고 손목을 세운다


def _load_touch_teleop():
    """touch_teleop_node.py 를 고치지 않고 모듈로 불러온다 (설치본 = src 와 같은 파일)."""
    spec = importlib.util.spec_from_file_location("touch_teleop_node", TT_PATH)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


tt = _load_touch_teleop()
import rclpy                                                    # noqa: E402  (tt 가 이미 불렀다)
from rclpy.executors import SingleThreadedExecutor             # noqa: E402


# ---- 계산 ---------------------------------------------------------------------
class RotLag:
    """회전 신호에 e^{-sL} / (1 + sT): L 초 지연 뒤 1차 지체 (측지선 위에서)."""

    def __init__(self, delay: float, tau: float):
        self.delay, self.tau = max(0.0, delay), max(0.0, tau)
        self.buf: deque[tuple[float, Rot]] = deque()
        self.R: Rot | None = None
        self.t = 0.0

    def reset(self, R: Rot, t: float) -> None:
        self.buf.clear()
        self.buf.append((t, R))
        self.R, self.t = R, t

    def step(self, t: float, R_in: Rot) -> Rot:
        self.buf.append((t, R_in))
        while len(self.buf) > 1 and self.buf[1][0] <= t - self.delay:
            self.buf.popleft()
        target = self.buf[0][1]                  # delay 초 이상 지난 것 중 가장 최근 (없으면 가장 오래된 것)
        dt, self.t = max(0.0, t - self.t), t
        a = 1.0 if self.tau <= 0.0 else 1.0 - math.exp(-dt / self.tau)
        self.R = Rot.from_matrix((self.R * Rot.from_rotvec(a * (self.R.inv() * target).as_rotvec())).m)
        return self.R


def jaw_offset(W: Rot, R_tip: np.ndarray, mount: Rot, d0: float, l1: float, l2: float) -> np.ndarray:
    """FR3 팁 -> 집게 끝 (세계 좌표). 손목 좌표계는 z 가 플랜지 쪽이라 앞(먼 쪽)은 -z."""
    yaw = (mount.inv() * Rot(R_tip.T @ W.m)).as_euler_zxy()[2]          # 기하학적 Yaw [도]
    return (-d0 * R_tip[:, 2]
            + W.m @ (fe._ry(yaw).T @ np.array([0.0, 0.0, -l1]) + np.array([0.0, 0.0, -l2])))


# ---- ROS 노드: touch_teleop_node 의 TouchTeleop + 손목 ----------------------------
class EndowristTeleop(tt.TouchTeleop):
    """FR3 target_pose 와 손목 목표 자세를 한 틱에서 같이 만든다. 손목 각도 풀이는 창(PenApp)이 한다."""

    def __init__(self, args, opt):
        self.opt = opt
        self.mount = Rot(fe._rz(opt.mount_roll))
        self.lock = threading.Lock()
        self.enabled = False                     # 창의 [펜 제어 켜기]
        self.wrist_rot = Rot.identity()          # 창이 매 틱 넣는다: 손목 지금 목표 (tip_rot(req))
        self.W0: Rot | None = None               # 누른 순간의 집게 세계 자세
        self.W_des: Rot | None = None            # 펜이 정한 집게 세계 자세 (지연 전)
        self.W_cmd: Rot | None = None            # 손목에 줄 집게 세계 자세 (지연 후)
        self.tip_R0 = np.eye(3)                  # 누른 순간의 FR3 팁 자세 (창의 '피벗' 표시용)
        self.pen0 = np.eye(3)
        self.anchor_jaw = np.zeros(3)
        self.tip_t = -math.inf
        self.lag = RotLag(opt.wrist_delay, opt.wrist_tau)
        super().__init__(args)

    def _on_tip(self, msg) -> None:
        super()._on_tip(msg)
        self.tip_t = time.monotonic()

    def _offset(self, W: Rot) -> np.ndarray:
        o = self.opt
        return jaw_offset(W, self.tip_rotation, self.mount, o.tip_to_pitch, o.pitch_to_yaw, o.yaw_to_jaw)

    def _tick(self):
        if self.tip_position is None or self.parking or self.blocked:
            return
        sample = self.touch.read()
        if sample is None:                       # writer mid-update; hold for one tick
            return
        position, rotation, buttons, _gimbal = sample
        now = time.monotonic()
        pressed = bool(buttons & self.clutch_mask) and self.enabled
        shaft = -self.tip_rotation[:, 2]

        if pressed and not self.clutch:
            # 누름: FR3 앵커와 손목 기준을 같은 순간에 잡는다. 앵커는 (touch_teleop 처럼) 실측이 아니라
            # 직전 명령 위에. 집게 자세는 손목의 지금 목표에서 이어간다.
            self.W0 = Rot(self.tip_rotation) * self.mount * self.wrist_rot
            self.tip_R0 = self.tip_rotation.copy()
            self.pen0 = rotation.copy()
            self.anchor_touch = position.copy()
            base_cmd = (self.p_cmd if self.p_cmd is not None else self.tip_position).copy()
            self.anchor_jaw = base_cmd + self._offset(self.W0)
            self.a_map = (self.W0.m @ rotation.T if self.opt.map_frame == "jaw"
                          else tt.anchor_map(self.tip_rotation, rotation, "tool", 0.0))
            self.W_des = self.W0
            self.lag.reset(self.W0, now)
            self.get_logger().info(
                f"clutch ENGAGED  jaw {np.round(self.anchor_jaw, 4).tolist()}  "
                f"pen -z(point) -> {np.round(self.a_map @ [0, 0, -1.0], 3).tolist()}")
        elif not pressed and self.clutch:
            # 놓음: FR3 는 팁이 실제로 있는 자리에 선다. 손목도 지금 내고 있는 자세에서 선다
            # (지연 버퍼에 남은 움직임을 버린다 - FR3 와 같은 규칙).
            self.p_cmd = self.tip_position.copy()
            if self.lag.R is not None:
                self.W_des = self.lag.R
                self.lag.reset(self.W_des, now)
            self.get_logger().info(f"clutch RELEASED tip STOPPED at {np.round(self.p_cmd, 4).tolist()}")
        self.clutch = pressed

        if not self.enabled:
            self.W_des = None                    # 꺼져 있으면 손목은 관절 그대로 (보상도 안 함)
        if self.clutch:
            rel = fe.PEN_TO_TIP * Rot(self.pen0.T @ rotation) * fe.PEN_TO_TIP.inv()
            if fe.ANGLE_GAIN != 1.0:
                rel = Rot.from_rotvec(rel.as_rotvec() * fe.ANGLE_GAIN)
            self.W_des = self.W0 * rel
            p_jaw = self.anchor_jaw + self.args.scale * (self.a_map @ (position - self.anchor_touch))
            # 집게 끝 목표에서 손목 오프셋을 뺀다. 오프셋은 지연 전 자세로: FR3 가 이 명령을
            # 자기 지연만큼 늦게 따라가고, 손목도 같은 만큼 늦게 그 자세에 가므로 끝점이 맞는다.
            self.p_cmd = p_jaw - self._offset(self.W_des)
        else:
            self.p_cmd = self.tip_position.copy()
        self.roll_twist = 0.0                    # 셰프트 롤은 손목 Roll 모터가 맡는다

        W_cmd = None if self.W_des is None else self.lag.step(now, self.W_des)
        with self.lock:
            self.W_cmd = W_cmd
        self._publish(shaft, self.clutch)

    def wrist_target(self) -> tuple[Rot, np.ndarray, float] | None:
        """(손목에 줄 집게 세계 자세, FR3 팁 자세 실측, tip_pose 나이 [s]). 줄 것 없으면 None."""
        with self.lock:
            W, R, t = self.W_cmd, self.tip_rotation, self.tip_t
        if W is None or R is None:
            return None
        return W, R, time.monotonic() - t


# ---- 창 --------------------------------------------------------------------
class TeleopApp(PenApp):
    def __init__(self, root: tk.Tk, pen, node: EndowristTeleop, stop_flag: dict, pen_note: str = ""):
        self.node = node
        self.stop_flag = stop_flag
        self.closing = False
        self.pivot_deg = 0.0
        self.comp_state = ""
        super().__init__(root, pen, pen_note)
        root.title("Touch X -> FR3 + 엔도리스트 (노드 하나, Linux)")

    # -- 켜기 / 끄기: FR3 도 같이 --
    def _pen_arm(self) -> None:
        super()._pen_arm()
        if self.armed:
            self.node.enabled = True
            self.status.set("펜 제어 켜짐 - 앞 버튼을 누르는 동안 FR3 와 손목이 같이 따라갑니다")

    def _pen_stop(self) -> None:
        self.node.enabled = False                # FR3 는 다음 틱에 놓은 것으로 보고 그 자리에 선다
        super()._pen_stop()

    # -- 주기 --
    def _tick(self) -> None:
        if self.stop_flag["now"] and not self.closing:
            self._close()
            return
        super()._tick()

    def _pen_drive(self, s, now: float) -> None:
        dt = max(0.0, min(PEN_DT_MAX, now - self.pen_t))
        self.clutch = self.node.clutch
        self.node.wrist_rot = tip_rot(self.req)  # 다음 클러치에서 노드가 여기서 이어간다

        # Grip: 흰 버튼 누르는 동안 열리고, 놓으면 GRIP_CLOSED 로 닫힌다 (클러치와 무관)
        g_hi = min(GRIP_MAX, GRIP_USER_MAX)
        target = g_hi if s.back else GRIP_CLOSED
        step = GRIP_RATE * dt
        self.pen_grip += max(-step, min(step, target - self.pen_grip))
        self.pen_grip = max(GRIP_MIN, min(g_hi, self.pen_grip))

        out = {"Roll": self.req["Roll"], "Pitch": self.req["Pitch"], "Yaw": self.req["Yaw"],
               "Grip": self.pen_grip}
        tgt = self.node.wrist_target()
        if tgt is None:
            self.comp_state = "손목 관절 유지 (앞 버튼 대기)"
            self.pivot_deg = 0.0
            self.pen_warn.set("")
        elif tgt[2] > TIP_STALE_S:
            self.comp_state = f"tip_pose 끊김 ({tgt[2]:.1f} 초) - 손목 정지"
        else:
            W, R_tip, _age = tgt
            ang = tip_angles(self.node.mount.inv() * Rot(R_tip.T @ W.m))
            if abs(ang["Pitch"]) > GIMBAL_DEG:       # 분해가 불안정한 자리 - Roll / Yaw 유지
                ang["Roll"], ang["Yaw"] = self.pen_last["Roll"], self.pen_last["Yaw"]
            else:                                    # Roll 은 직전 값에 가까운 쪽(+-360)으로 푼다
                ang["Roll"] += 360.0 * round((self.pen_last["Roll"] - ang["Roll"]) / 360.0)
            self.pen_last = {"Roll": ang["Roll"], "Yaw": ang["Yaw"]}
            out.update(self._soft_limits(ang))
            self.pivot_deg = math.degrees(float(np.linalg.norm(Rot(R_tip.T @ self.node.tip_R0).as_rotvec())))
            self.comp_state = "따라가는 중" if self.clutch else "공간 자세 유지 중"

        if any(abs(out[a] - self.req[a]) > 1e-6 for a in AXES):
            for a in AXES:
                self._put(a, out[a])
            self._update_goal()

    def _soft_limits(self, ang: dict) -> dict:
        """fr3_endowrist.py 와 같은 부드러운 한계 (펜이 낸 값에만 건다)."""
        req = {"Roll": ang["Roll"], "Pitch": ang["Pitch"], "Yaw": ang["Yaw"]}
        out = dict(req)
        for a in ("Roll", "Pitch"):
            out[a] = soft_clip(req[a], *RANGE[a], SOFT_ZONE_DEG)
        lo, hi = yaw_interval(self.pen_grip)
        if lo > hi:
            lo, hi = RANGE["Yaw"]
        out["Yaw"] = soft_clip(req["Yaw"], lo, hi, SOFT_ZONE_DEG)
        over = []
        for a, (l, h) in (("Roll", RANGE["Roll"]), ("Pitch", RANGE["Pitch"]), ("Yaw", (lo, hi))):
            if req[a] > h + OVER_WARN_DEG or req[a] < l - OVER_WARN_DEG:
                over.append(f"{a} 요청 {req[a]:+.0f}도 -> {out[a]:+.1f}도")
        self.pen_warn.set("손목 한계 밖 - " + " / ".join(over) + "  (펜을 되돌리거나 다시 잡으세요)"
                          if over else "")
        return out

    def _pen_show(self, s) -> None:
        state = ("따라가는 중" if self.clutch else "켜짐 (앞 버튼 대기)") if self.armed else "꺼짐"
        self.pen_line.set(f"[{state}]  펜 x{s.pos[0]:+7.1f} y{s.pos[1]:+7.1f} z{s.pos[2]:+7.1f} mm"
                          f"   버튼 앞{int(s.front)} 뒤{int(s.back)}   Grip {self.pen_grip:5.1f}"
                          f"   손목 남은 오차 {max(abs(self.goal[a] - self.q[a]) for a in AXES):4.1f}도")
        o = self.node.opt
        self.pen_rel.set(f"피벗 {self.pivot_deg:4.1f}도  [{self.comp_state}]   장착각 {o.mount_roll:+.0f}도   "
                         f"손목 지연 {o.wrist_delay * 1e3:.0f} ms + {o.wrist_tau * 1e3:.0f} ms   "
                         f"집게 끝 오프셋 {o.tip_to_pitch * 1e3:.1f}/{o.pitch_to_yaw * 1e3:.1f}/"
                         f"{o.yaw_to_jaw * 1e3:.1f} mm   매핑 {o.map_frame}")

    def _close(self) -> None:
        """창 닫기 / Ctrl-C: 펜 제어만 끄고 창 루프를 끝낸다. 복귀(park)와 토크 OFF 는 main 이 한다."""
        if self.closing:
            return
        self.closing = True
        self._pen_stop()
        self.status.set("종료 중 - FR3 시작 자세로 복귀합니다. 팔 주변을 비우세요.")
        self.root.quit()


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=None, help="서보 시리얼 포트. 없으면 엔도리스트 보드 고정 경로 / 하나일 때 자동")
    ap.add_argument("--shm", default="touch_bridge_right", help="touch_bridge 공유 메모리 이름")
    ap.add_argument("--scale", type=float, default=1.0 / 3.0, help="펜 -> 집게 끝 이동 배율 (touch_teleop 기본과 같다)")
    ap.add_argument("--map-frame", choices=("jaw", "shaft"), default="jaw",
                    help="펜 위치 매핑 기준. jaw = 누른 순간의 집게 자세 (회전 매핑과 같은 기준), "
                         "shaft = 예전 touch_teleop (FR3 팁 자세)")
    ap.add_argument("--mount-roll", type=float, default=0.0,
                    help="FR3 팁 좌표계 -> 손목 좌표계, 셰프트 축 둘레 각 [도]")
    ap.add_argument("--wrist-delay", type=float, default=WRIST_DELAY_S, help="손목 자세 목표 지연 [s]")
    ap.add_argument("--wrist-tau", type=float, default=WRIST_TAU_S, help="손목 자세 목표 1차 지체 [s]")
    ap.add_argument("--tip-to-pitch", type=float, default=TIP_TO_PITCH_M, help="FR3 팁 -> Pitch 축 [m]")
    ap.add_argument("--pitch-to-yaw", type=float, default=PITCH_TO_YAW_M, help="Pitch 축 -> Yaw 축 [m]")
    ap.add_argument("--yaw-to-jaw", type=float, default=YAW_TO_JAW_M, help="Yaw 축 -> 집게 끝 [m] (0 = 손목 중심 기준)")
    ap.add_argument("--no-park", dest="park", action="store_false", help="종료할 때 FR3 를 시작 자세로 되돌리지 않는다")
    ap.add_argument("--park-timeout", type=float, default=40.0)
    opt = ap.parse_args()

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
    node = EndowristTeleop(targs, opt)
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
        return
    node.blocked = False
    node.get_logger().info("sole publisher for this arm - driving (손목 포함, [펜 제어 켜기] 후 앞 버튼)")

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
    base.MAX_STEP_S = fe.FOLLOW_STEP_S
    root = tk.Tk()
    app = TeleopApp(root, ShmPen(opt.shm), node, stop, why)
    try:
        root.mainloop()
    except KeyboardInterrupt:
        stop["now"] = True
    finally:
        node.enabled = False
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


if __name__ == "__main__":
    main()
