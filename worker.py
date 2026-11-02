"""worker.py  -  시리얼을 혼자 쓰는 워커 스레드 + v2(control2) 추종.

5wire 의 bus_worker.py(통신/안전) 와 bus_worker2.py(v2 추종) 를 한 파일로
합친 것이다. 조그/저역통과(v1) 경로는 뺐다.

**창이든 CLI 든 시리얼을 직접 만지지 않는다.** 통신은 이 스레드만 하고,
바깥은 send() 로 명령을 넣고 snapshot() 으로 상태를 읽는다. STS3215 는
half-duplex 라 두 곳에서 동시에 쓰면 응답이 섞인다.

명령 (send)
    ("torque", on)         전 축 토크. 켤 때는 지금 자리를 목표로 먼저 쓴다
    ("home", [step]*N)     원점 지정 + 추종 시작 (실측 자리에서 출발)
    ("goal", {축: 도})     목표. 축 한계 안으로 잘라 받는다
    ("rate", 도/초 | {축: 도/초})
    ("speed", step/s)      모터 속도 상한 (WIRE_V_HARD 에서 잘림)
    ("acc", step/s^2)      모터 가속 상한 (WIRE_A_HARD 에서 잘림)
    ("tau", 초)            추종 민첩도
    ("stop",)              추종 정지 + 전 축 토크 해제
    ("clear",)             fault 지우기
    ("quit",)

안전 (5wire 와 같은 기준)
    토크 상한 TORQUE_LIMIT / 순간 차단 LOAD_ABORT / 지속 차단 LOAD_SUSTAIN
    x LOAD_SUSTAIN_S / 온도 TEMP_ABORT_C / 모터 범위 밖이면 보내지 않음 /
    명령 도약 감시. 하나라도 걸리면 전 축 토크를 끊는다 (한 축만 끄면
    나머지가 그 축을 끌고 간다).
"""
from __future__ import annotations

import queue
import threading
import time

import config as cfg
import motion
from sts3215 import STS3215, REG_PRESENT_TEMP
from trajectory import Trajectory


class Worker(threading.Thread):
    def __init__(self, log=print):
        super().__init__(daemon=True)
        self.log = log
        self.q: queue.Queue = queue.Queue()
        self.lock = threading.Lock()
        self._running = True
        self.bus = None

        n = cfg.MOTOR_COUNT
        self.state = {
            "connected": False,
            "fault": None,
            "engaged": False,           # 추종 중인가
            "torque": [False] * n,
            "pos": [None] * n,
            "load": [0] * n,
            "temp": [None] * n,
            "hot": None,
            "alive": [False] * n,
            "q": {},                    # 궤적이 지금 내고 있는 축 각도 [도]
            "goal": {},
            "sent": None,               # 마지막으로 보낸 모터 step
            "period_ms": None,
            "period_max_ms": None,
        }

        self.traj = Trajectory()
        self.home: list[int] | None = None
        self.follow = False
        self._engaged = False
        self._pending_goal: dict = {}
        self._last_sent: list[int] | None = None
        self._t_follow = None
        self._t_send = None
        self._engage_fail = 0
        self._cap_last: dict = {}

        self._poll_i = 0
        self._poll_round = 0
        self._over_since = [None] * n
        self._per_sum = 0.0
        self._per_max = 0.0
        self._per_n = 0

    # ---- 바깥에서 부르는 것 -------------------------------------------
    def send(self, *cmd) -> None:
        self.q.put(cmd)

    def snapshot(self) -> dict:
        with self.lock:
            s = self.state
            return {
                "connected": s["connected"], "fault": s["fault"],
                "engaged": s["engaged"],
                "torque": list(s["torque"]), "pos": list(s["pos"]),
                "load": list(s["load"]), "temp": list(s["temp"]),
                "hot": s["hot"], "alive": list(s["alive"]),
                "q": dict(s["q"]), "goal": dict(s["goal"]),
                "sent": None if s["sent"] is None else list(s["sent"]),
                "period_ms": s["period_ms"],
                "period_max_ms": s["period_max_ms"],
            }

    def shutdown(self) -> None:
        self._running = False

    # ---- 내부: 오류 / 토크 ---------------------------------------------
    def _fault(self, msg: str) -> None:
        self.log(f"[중단] {msg}")
        with self.lock:
            self.state["fault"] = msg
            self.state["connected"] = False
            self.state["engaged"] = False

    def _cut(self, msg: str) -> None:
        """안전장치가 걸렸을 때: 전 축 토크 차단 + 추종 정지 + fault."""
        self._torque_all(False)
        self.follow = False
        self._engaged = False
        self._fault(msg)

    def _read_pos(self, mid):
        for _ in range(3):
            p = self.bus.read_position(mid)
            if p is not None:
                return p
        return None

    def _torque_all(self, on: bool) -> None:
        """전 축 토크. **켤 때는 지금 자리를 목표로 먼저 써 넣는다.**

        서보는 토크를 켜는 순간 마지막 GOAL_POSITION 으로 간다. 손으로
        자세를 잡아 놓고 그냥 켜면 예전 목표로 튀면서 와이어를 챈다.
        """
        if on:
            for i, mid in enumerate(cfg.MOTOR_IDS):
                if self.state["torque"][i] or not self.state["alive"][i]:
                    continue
                try:
                    p = self._read_pos(mid)
                    if p is not None:
                        self.bus.move_to(mid, p, cfg.SPEED, cfg.ACC)
                except Exception:
                    pass
        for i, mid in enumerate(cfg.MOTOR_IDS):
            try:
                self.bus.set_torque(mid, on)
                with self.lock:
                    self.state["torque"][i] = on
            except Exception:
                pass

    # ---- 스레드 ---------------------------------------------------------
    def run(self) -> None:
        try:
            self.bus = STS3215(cfg.COM_PORT, cfg.BAUDRATE,
                               timeout=cfg.SERIAL_TIMEOUT_S)
        except Exception as exc:
            self._fault(f"{cfg.COM_PORT} 를 열지 못했습니다: {exc}")
            return

        for i, mid in enumerate(cfg.MOTOR_IDS):
            alive = bool(self.bus.ping(mid))
            with self.lock:
                self.state["alive"][i] = alive
            if not alive:
                self.log(f"[경고] ID {mid} ({cfg.MOTOR_LABELS[i]}) 응답 없음")
            # 토크 상한은 토크를 켜기 **전에** 걸어야 의미가 있다.
            try:
                self.bus.set_torque_limit(mid, cfg.TORQUE_LIMIT_PER[i])
            except Exception:
                pass

        if not any(self.state["alive"]):
            self._fault("응답하는 모터가 없습니다. 전원과 배선을 확인하세요.")
            self.bus.close()
            return

        self._torque_all(False)
        with self.lock:
            self.state["connected"] = True
        self.log("연결됨 - 토크는 꺼진 상태로 시작합니다.")

        try:
            self._loop()
        finally:
            try:
                self._torque_all(False)
                self.bus.close()
            except Exception:
                pass
            self.log("시리얼을 닫았습니다. 토크 해제됨.")

    def _loop(self) -> None:
        t_last = time.perf_counter()
        while self._running:
            t0 = time.perf_counter()
            self._measure(t0 - t_last)
            t_last = t0

            while True:                              # 명령은 전부 비운다
                try:
                    cmd = self.q.get_nowait()
                except queue.Empty:
                    break
                if cmd[0] == "quit":
                    return
                try:
                    self._handle(cmd)
                except Exception as exc:
                    self.log(f"[오류] {cmd[0]}: {exc}")

            if self.follow:
                self._follow_step()

            self._poll_step()
            time.sleep(max(0.0, cfg.POLL_S - (time.perf_counter() - t0)))

    def _measure(self, dt: float) -> None:
        """루프 주기 실측. Windows 에서 time.sleep 분해능이 나쁘면 POLL_S 가
        안 지켜지고, 그러면 추종이 이유 없이 굼떠진다."""
        if dt <= 0 or dt > 1.0:
            return
        self._per_sum += dt
        self._per_max = max(self._per_max, dt)
        self._per_n += 1
        if self._per_n < 125:
            return
        mean = self._per_sum / self._per_n
        with self.lock:
            self.state["period_ms"] = mean * 1000.0
            self.state["period_max_ms"] = self._per_max * 1000.0
        if mean > cfg.POLL_S * 1.5:
            self.log(f"[주의] 루프 주기 실측 {mean*1000:.1f}ms "
                     f"(최대 {self._per_max*1000:.1f}ms) - 목표 "
                     f"{cfg.POLL_S*1000:.0f}ms")
        self._per_sum = self._per_max = 0.0
        self._per_n = 0

    # ---- 명령 -------------------------------------------------------------
    def _handle(self, cmd) -> None:
        name = cmd[0]

        if name == "torque":
            self._torque_all(bool(cmd[1]))
            if not cmd[1]:
                self.follow = False
                self._engaged = False
                with self.lock:
                    self.state["engaged"] = False

        elif name == "home":                    # 추종 시작
            self.home = [int(v) for v in cmd[1]]
            self.follow = True
            self._engaged = False               # 실측 자리에서 다시 출발
            self._t_follow = None
            self.log("추종 시작 (v2: 모터 기준 궤적, 전 모터 "
                     f"ACC {cfg.SERVO_ACC} / SPEED {cfg.SERVO_SPEED}).")

        elif name == "goal":
            goal = motion.clamp_goal(cmd[1])
            if self._engaged:
                self.traj.set_goal(goal)
                with self.lock:
                    self.state["goal"] = self.traj.goal_dict()
            else:
                self._pending_goal.update(goal)  # 출발하면 적용

        elif name == "rate":
            self.traj.set_rate(cmd[1])

        elif name == "speed":
            want = float(cmd[1])
            got = self.traj.set_v_max(want)
            if got < want:
                self._cap_note("speed", f"모터 속도 {want:.0f} -> "
                               f"{got:.0f} step/s 로 제한 (HARD)")

        elif name == "acc":
            want = float(cmd[1])
            got = self.traj.set_a_max(want)
            if got < want:
                self._cap_note("acc", f"모터 가속 {want:.0f} -> "
                               f"{got:.0f} step/s^2 로 제한 (HARD)")

        elif name == "tau":
            self.traj.set_tau(float(cmd[1]))

        elif name == "stop":
            self.follow = False
            self._engaged = False
            self._torque_all(False)
            self._last_sent = None
            with self.lock:
                self.state["engaged"] = False
            self.log("토크 해제 (전 축). 추종을 멈춥니다.")

        elif name == "clear":
            with self.lock:
                self.state["fault"] = None
                self.state["connected"] = True

    def _cap_note(self, key: str, msg: str) -> None:
        now = time.perf_counter()
        if now - self._cap_last.get(key, 0.0) > 2.0:
            self._cap_last[key] = now
            self.log(f"[제한] {msg}")

    # ---- v2 추종 -----------------------------------------------------------
    def _engage(self) -> bool:
        """실측 자리를 읽고 궤적을 거기서 시작한다. 성공하면 True."""
        if not all(self.state["alive"]):
            self.follow = False
            self._fault("v2 는 모터 전부가 응답해야 합니다 - 추종 안 함")
            return False
        if self.home is None:
            return False

        if not all(self.state["torque"]):
            self._torque_all(True)

        pos = []
        for mid in cfg.MOTOR_IDS:
            p = self._read_pos(mid)
            if p is None:
                self._engage_fail += 1
                if self._engage_fail == 25:
                    self.log("위치를 읽지 못해 시작을 기다립니다.")
                return False
            pos.append(int(p))
        self._engage_fail = 0

        with self.lock:
            self.state["pos"] = list(pos)

        q = motion.estimate_axes(self.home, pos)
        off = self.traj.reset(q, pos, self.home)
        if self._pending_goal:
            self.traj.set_goal(self._pending_goal)
            self._pending_goal = {}
        self._last_sent = list(pos)
        self._t_send = self._t_follow = time.perf_counter()
        self._engaged = True
        with self.lock:
            self.state["engaged"] = True
            self.state["q"] = self.traj.q_dict()
            self.state["goal"] = self.traj.goal_dict()
        self.log(f"실측 자리에서 출발 "
                 f"({', '.join(f'{a} {v:+.1f}' for a, v in q.items())} 도). "
                 f"계산과의 차이 최대 {off:.0f} step 을 "
                 f"{cfg.ENGAGE_S:.1f}초 동안 흡수.")
        return True

    def _follow_step(self) -> None:
        if not self._engaged:
            self._engage()
            return

        now = time.perf_counter()
        dt = now - (self._t_follow or now)
        self._t_follow = now
        if dt <= 0.0:
            return

        tr = self.traj
        tr.step(dt)
        with self.lock:
            self.state["q"] = tr.q_dict()

        cmd = tr.command(self.home, cfg.LEAD_S)

        bad = motion.out_of_range(cmd)
        if bad:
            # 일부만 보내면 비율이 깨진다. 전부 보내지 않는다.
            self.follow = False
            self._engaged = False
            self._fault(bad[0] + " - 추종을 멈췄습니다")
            return

        if cmd == self._last_sent:
            return

        # ---- 도약 감시 (추가 그물) ----
        if self._last_sent is not None:
            el = max(cfg.POLL_S, now - (self._t_send or now))
            fade_rate = (2.0 * max(abs(o) for o in tr.offset0)
                         / max(1e-3, cfg.ENGAGE_S))
            allow = ((cfg.WIRE_V_HARD + fade_rate) * el * cfg.JUMP_FACTOR
                     + cfg.JUMP_SLACK
                     + cfg.WIRE_A_HARD * el * cfg.LEAD_S)
            jump = max(abs(cmd[i] - self._last_sent[i])
                       for i in range(cfg.MOTOR_COUNT))
            if jump > allow:
                self.follow = False
                self._engaged = False
                self._fault(f"명령 도약 {jump} step > 허용 {allow:.0f} "
                            f"- 보내지 않고 추종을 멈췄습니다")
                return

        if not all(self.state["torque"]):
            self._engaged = False        # 켜져야 하면 실측에서 다시 시작
            return

        self.bus.sync_move_exact(cfg.MOTOR_IDS, cmd,
                                 cfg.SERVO_SPEED, cfg.SERVO_ACC)
        self._last_sent = cmd
        self._t_send = now
        with self.lock:
            self.state["sent"] = list(cmd)

    # ---- 상태 읽기 / 차단 -------------------------------------------------------
    def _poll_step(self) -> None:
        """모터 **하나**만 읽는다. 주기마다 다음 모터로 넘어간다.

        몰아 읽으면 그 주기만 송신이 늦고, 그 지연이 주기적으로 반복돼
        움직임에 결이 생긴다.
        """
        n = cfg.MOTOR_COUNT
        i = None
        for _ in range(n):
            k = self._poll_i
            self._poll_i += 1
            if self._poll_i >= n:
                self._poll_i = 0
                self._poll_round += 1
            if self.state["alive"][k]:
                i = k
                break
        if i is None:
            return

        mid = cfg.MOTOR_IDS[i]
        r = self.bus.read_pos_and_load(mid)
        if r is None:
            return
        pos, load = r
        with self.lock:
            self.state["pos"][i] = pos
            self.state["load"][i] = load

        if abs(load) > cfg.LOAD_ABORT_PER[i]:
            self._cut(f"{cfg.MOTOR_LABELS[i]} (ID {mid}) 부하 {load} > "
                      f"{cfg.LOAD_ABORT_PER[i]} - 전 축 토크 차단 (순간)")
            return

        now = time.perf_counter()
        if abs(load) > cfg.LOAD_SUSTAIN_PER[i]:
            if self._over_since[i] is None:
                self._over_since[i] = now
            elif now - self._over_since[i] >= cfg.LOAD_SUSTAIN_S:
                self._over_since[i] = None
                self._cut(f"{cfg.MOTOR_LABELS[i]} (ID {mid}) 부하 {load} > "
                          f"{cfg.LOAD_SUSTAIN_PER[i]} 가 "
                          f"{cfg.LOAD_SUSTAIN_S:.1f}초 넘게 지속 - "
                          f"전 축 토크 차단 (지속)")
                return
        else:
            self._over_since[i] = None

        if self._poll_round % cfg.TEMP_EVERY:
            return

        temp = self.bus.read_reg(mid, REG_PRESENT_TEMP, 1)
        if temp is None:
            return
        with self.lock:
            self.state["temp"][i] = temp
        if temp >= cfg.TEMP_ABORT_C:
            self._cut(f"{cfg.MOTOR_LABELS[i]} (ID {mid}) 온도 {temp}C > "
                      f"{cfg.TEMP_ABORT_C}C - 전 축 토크 차단. 식을 때까지 두세요.")
            return
        with self.lock:
            warm = [(cfg.MOTOR_IDS[k], v)
                    for k, v in enumerate(self.state["temp"])
                    if v is not None and v >= cfg.TEMP_WARN_C]
            self.state["hot"] = (
                "뜨거움 " + ", ".join(f"ID{m} {v}C" for m, v in warm)
                if warm else None)
