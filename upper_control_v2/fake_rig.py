"""fake_rig.py  -  로봇 없이 상위 제어기(upper_teleop.py)를 끝까지 돌려 보기 위한 가짜 리그

    ROS_DOMAIN_ID=77 /usr/bin/python3 fake_rig.py --arm right        (run_fake_rig.sh 가 이렇게 띄운다)

한 팔에 대해 두 가지를 흉내 낸다. 실제 장치가 떠 있을 때는 절대 같이 띄우지 말 것 (그래서 ROS_DOMAIN_ID 를
따로 쓴다 - 0 이면 거부한다. 공유 메모리 이름은 실제와 같아서, 진짜 touch_bridge 가 떠 있으면 거부한다).

  가짜 touch_bridge   /dev/shm/<shm 이름> 에 거치대에 꽂힌 펜 자세를 200 Hz 로 쓴다 (버튼 안 눌림).
                      --press 1.5 처럼 주면 그 시각[s]에 앞 버튼을 0.2 초 누른다 (펜 추종 시험용).
  가짜 FR3 제어기     laparo_joint_velocity_controller 의 토픽을 낸다 (coord_sim.Fr3Sim 을 1 kHz 로 돌린다):
                      tip_pose, trocar_pose(래치), posture, homing_active(래치), /<팔>/joint_states,
                      return_home 서비스. target_pose / roll_command 를 받아 따라간다.
                      명령이 command_timeout 넘게 끊기면 그 자리에 선다 (실제 제어기와 같은 규칙).

손목 서보는 흉내 내지 않는다: upper_teleop.py 를 포트 없이 띄우면 창이 시뮬 모드로 돈다 (--port 로 없는 경로).
"""
from __future__ import annotations

import argparse
import math
import mmap
import os
import signal
import struct
import threading
import time

import numpy as np

import coordinator as co
from coord_sim import DT, Fr3Sim, start_pose
import fr3_endowrist as fe

import rclpy
from geometry_msgs.msg import PoseStamped, Vector3Stamped
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray
from std_srvs.srv import Trigger

CONTROLLER = "laparo_joint_velocity_controller"
# 가짜 펜은 진짜 touch_bridge 와 **다른** 이름을 쓴다: 리허설 중에 누가 진짜 touch_bridge 를 띄워도 같은 블록에
# 둘이 쓰는 일이 없게 (2026-11-23). run_fake_upper.sh 가 --shm 으로 이 이름을 준다.
SHM = {"left": "fake_touch_left", "right": "fake_touch_right"}
COMMAND_TIMEOUT = 0.3


def quat(R) -> tuple:
    import ext_link
    return tuple(ext_link.quat_from_matrix(R))


class FakeTouch(threading.Thread):
    """touch_bridge 블록 (Rosota-Simulator/touch_bridge.c 와 같은 배치) 을 쓴다."""

    def __init__(self, name: str, press: list[float]):
        super().__init__(daemon=True, name="fake-touch")
        self.path = "/dev/shm/" + name
        if os.path.exists(self.path):
            with open(self.path, "rb") as f:
                raw = f.read(fe.SHM_SIZE)
            if len(raw) >= fe.SHM_SIZE:
                stamp = struct.unpack_from("<Q", raw, fe.OFF_STAMP)[0]
                if time.time() - stamp * 1e-6 < 1.0:
                    raise SystemExit(f"{self.path} 에 누가 쓰고 있습니다 (진짜 touch_bridge?). 가짜 리그를 띄우지 않습니다.")
        fd = os.open(self.path, os.O_RDWR | os.O_CREAT, 0o666)
        os.ftruncate(fd, fe.SHM_SIZE)
        self.mm = mmap.mmap(fd, fe.SHM_SIZE)
        os.close(fd)
        struct.pack_into("<I", self.mm, fe.OFF_MAGIC, fe.SHM_MAGIC)
        self.press = press
        self.stop_flag = threading.Event()
        z = -co.DOCK_DIR                                   # 펜 -z 가 거치대 방향
        x = np.array([1.0, 0.0, 0.0]) - z * z[0]
        x /= np.linalg.norm(x)
        self.R = np.column_stack([x, np.cross(z, x), z])
        self.seq = 0
        self._write(0)

    def _write(self, buttons: int) -> None:
        R = self.R
        tf = [R[0, 0], R[1, 0], R[2, 0], 0.0, R[0, 1], R[1, 1], R[2, 1], 0.0,
              R[0, 2], R[1, 2], R[2, 2], 0.0, 0.0, 0.0, 0.0, 1.0]            # 열 우선
        self.seq += 1
        struct.pack_into("<I", self.mm, fe.OFF_SEQ, self.seq)
        struct.pack_into("<I", self.mm, fe.OFF_BUTTONS, buttons)
        struct.pack_into("<3d", self.mm, fe.OFF_POS, 0.0, 0.0, 0.0)
        struct.pack_into("<16d", self.mm, fe.OFF_TF, *tf)
        struct.pack_into("<Q", self.mm, fe.OFF_STAMP, int(time.time() * 1e6))
        self.seq += 1
        struct.pack_into("<I", self.mm, fe.OFF_SEQ, self.seq)

    def run(self) -> None:
        t0 = time.monotonic()
        while not self.stop_flag.is_set():
            t = time.monotonic() - t0
            self._write(fe.BTN_FRONT if any(p <= t < p + 0.2 for p in self.press) else 0)
            time.sleep(0.005)

    def close(self) -> None:
        self.stop_flag.set()
        self.join(timeout=1.0)
        try:
            self.mm.close()
            os.remove(self.path)
        except OSError:
            pass


class FakeFr3(Node):
    def __init__(self, arm: str, depth: float):
        super().__init__(f"fake_fr3_{arm}")
        self.arm = arm
        p0, R0 = start_pose()
        if arm == "left":                                   # 왼팔은 거울 자리에서 시작
            p0 = p0 * np.array([1.0, -1.0, 1.0])
            R0 = np.diag([1.0, -1.0, 1.0]) @ R0 @ np.diag([1.0, -1.0, 1.0])
        self.sim = Fr3Sim(p0, R0, depth=depth)
        self.home_p = p0.copy()
        self.lock = threading.Lock()
        self.t_cmd = -math.inf
        self.homing = False
        ns = f"/{arm}/{CONTROLLER}"
        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_tip = self.create_publisher(PoseStamped, f"{ns}/tip_pose", qos_profile_sensor_data)
        self.pub_trocar = self.create_publisher(PoseStamped, f"{ns}/trocar_pose", latched)
        self.pub_posture = self.create_publisher(Float64MultiArray, f"{ns}/posture", qos_profile_sensor_data)
        self.pub_homing = self.create_publisher(Bool, f"{ns}/homing_active", latched)
        self.pub_joints = self.create_publisher(JointState, f"/{arm}/joint_states", qos_profile_sensor_data)
        self.create_subscription(PoseStamped, f"{ns}/target_pose", self._on_target, qos_profile_sensor_data)
        self.create_subscription(Vector3Stamped, f"{ns}/roll_command", self._on_roll, qos_profile_sensor_data)
        self.create_service(Trigger, f"{ns}/return_home", self._on_home)
        self.target = p0.copy()
        self.twist, self.hold = 0.0, False
        tr = PoseStamped()
        tr.header.frame_id = f"{arm}_fr3_link0"
        tr.pose.position.x, tr.pose.position.y, tr.pose.position.z = self.sim.p_rcm
        tr.pose.orientation.w = 1.0
        self.pub_trocar.publish(tr)
        self.pub_homing.publish(Bool(data=False))
        self.create_timer(0.005, self._publish)
        self.runner = threading.Thread(target=self._run, daemon=True)
        self.alive = True
        self.runner.start()
        self.get_logger().info(f"가짜 FR3 {arm}: 팁 {np.round(p0, 3).tolist()}, 구멍 {np.round(self.sim.p_rcm, 3).tolist()} "
                               f"(깊이 {depth * 100:.0f} cm). 실제 로봇이 아닙니다.")

    def _on_target(self, msg) -> None:
        with self.lock:
            self.target = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
            self.t_cmd = time.monotonic()

    def _on_roll(self, msg) -> None:
        with self.lock:
            self.twist, self.hold = float(msg.vector.x), msg.vector.y > 0.5

    def _on_home(self, _req, res):
        with self.lock:
            self.homing = True
        self.pub_homing.publish(Bool(data=True))
        res.success, res.message = True, "fake homing"
        return res

    def _run(self) -> None:
        nxt = time.monotonic()
        while self.alive:
            with self.lock:
                if self.homing:
                    self.sim.command(self.home_p, self.sim.twist, False)
                    if np.linalg.norm(self.sim.p - self.home_p) < 2e-4:
                        self.homing = False
                        self.pub_homing.publish(Bool(data=False))
                elif time.monotonic() - self.t_cmd > COMMAND_TIMEOUT:
                    self.sim.command(self.sim.p, self.sim.twist, self.hold)      # 명령 끊김 -> 그 자리
                else:
                    self.sim.command(self.target, self.twist, self.hold)
                self.sim.step()
            nxt += DT
            d = nxt - time.monotonic()
            if d > 0:
                time.sleep(d)
            else:
                nxt = time.monotonic()

    def _publish(self) -> None:
        with self.lock:
            p, R, j7 = self.sim.p.copy(), self.sim.R.copy(), self.sim.j7
        now = self.get_clock().now().to_msg()
        m = PoseStamped()
        m.header.stamp, m.header.frame_id = now, f"{self.arm}_fr3_link0"
        m.pose.position.x, m.pose.position.y, m.pose.position.z = p
        (m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w) = quat(R)
        self.pub_tip.publish(m)
        self.pub_posture.publish(Float64MultiArray(data=[0.0, 0.0, 0.0, 1.0, 1.0] + [0.0] * 11))   # [.., margin, governor, .., [15] 속도 감시 0 = 정상]
        js = JointState()
        js.header.stamp = now
        js.name = [f"{self.arm}_fr3_joint{i}" for i in range(1, 8)]
        js.position = [0.0] * 6 + [float(j7)]
        self.pub_joints.publish(js)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--arm", choices=("left", "right"), default=os.environ.get("ENDOWRIST_ARM", "right"))
    ap.add_argument("--depth", type=float, default=0.15, help="구멍 -> 팁 [m]")
    ap.add_argument("--press", type=float, nargs="*", default=[], help="이 시각[s]들에 앞 버튼을 0.2 초 누른다")
    ap.add_argument("--no-touch", action="store_true", help="가짜 펜을 쓰지 않는다 (진짜 touch_bridge 와 같이)")
    a = ap.parse_args()
    if os.environ.get("ROS_DOMAIN_ID", "0") == "0":
        raise SystemExit("ROS_DOMAIN_ID 가 0 (기본) 입니다. 가짜 리그는 실제 로봇과 다른 도메인에서만 띄웁니다: "
                         "ROS_DOMAIN_ID=77 (run_fake_rig.sh 를 쓰세요)")
    touch = None if a.no_touch else FakeTouch(SHM[a.arm], a.press)
    if touch is not None:
        touch.start()
    rclpy.init()
    node = FakeFr3(a.arm, a.depth)
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):      # 백그라운드로 띄우면 SIGINT 가 무시된 채 물려받는다 -> 직접 건다
        signal.signal(sig, lambda *_: stop.set())
    try:
        while rclpy.ok() and not stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.alive = False
        if touch is not None:
            touch.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
