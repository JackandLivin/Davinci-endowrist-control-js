"""ext_link.py  -  상위 제어기 <-> 바깥 프로그램(정책 등) 사이의 공유 메모리 두 블록

    목표  (바깥 -> 제어기)   /dev/shm/endowrist_ext_target_<팔>   집게 끝 목표 하나 (위치, 자세, Grip)
    상태  (제어기 -> 바깥)   /dev/shm/endowrist_ext_state_<팔>    집게 끝 실측 / 명령, FR3 팁, 구멍 한계, 정지 이유
    명령  (바깥 -> 제어기)   /dev/shm/endowrist_ext_cmd_<팔>      한 번짜리 명령: 좌표 고정 / 고정 해제 / 복구 (아래 CMD_*)

터미널에서 바로 보내기 (제어기 창이 떠 있어야 한다):
    python3 ext_link.py send restore            양팔 복구 (펜 제어를 처음 켜기 전 자리로)  = ./restore.sh
    python3 ext_link.py send lock left right    좌표 고정 (펜 추종을 끊고 그 자리에 서서 외부 목표를 기다린다)
    python3 ext_link.py send unlock right       고정 해제 (펜으로 - 앞 버튼을 누르면 그 자리에서 다시 추종)

펜(touch_bridge) 블록과 같은 방식이다: 쓰는 쪽 하나, 읽는 쪽 여럿, 순번(seq)이 홀수면 쓰는 중.
표준 라이브러리 + numpy 만 쓴다 - 제어기(시스템 파이썬, ROS)와 정책(자기 venv)이 같은 파일을 불러 쓴다.

좌표 (둘 다)
    위치    그 팔 FR3 베이스 좌표 (<팔>_fr3_link0) [m]. '집게 끝' = 손목을 꺾은 뒤의 실제 집게 끝.
    자세    집게 세계 자세 W 의 쿼터니언 (x, y, z, w). W 의 열: x = 집게가 벌어지는 방향,
            y = Yaw 핀 축, z = 플랜지 쪽 (가리키는 방향은 -z). coordinator.Geometry.jaw() 와 같은 것.
    Grip    [도], 0 = 닫힘 (new_axis_slider 의 Grip 축).
    시각    stamp = time.time() (펜 블록 stamp 와 같은 기준).

제어기는 목표를 그대로 따라가지 않는다: 속도 상한(ext_v_max, ext_w_max), 구멍 기준 한계, 손목 한계,
안전 정지를 거친다 (coordinator.py). 그래서 여기에 무엇을 쓰든 팔은 그 한계 안에서만 움직인다.
"""
from __future__ import annotations

import mmap
import os
import struct
import time
from dataclasses import dataclass, field

import numpy as np

MAGIC = 0x45585431                       # "EXT1"
SHM_DIR = "/dev/shm"
TRIP_LEN = 120


def target_path(arm: str) -> str:
    return os.path.join(SHM_DIR, f"endowrist_ext_target_{arm}")


def state_path(arm: str) -> str:
    return os.path.join(SHM_DIR, f"endowrist_ext_state_{arm}")


# ---- 값 ----------------------------------------------------------------------
@dataclass
class Target:
    """바깥이 쓰는 집게 끝 목표."""
    stamp: float = 0.0                   # 쓴 시각 time.time()
    active: bool = False                 # True = 바깥이 몰고 싶다. False = 놓는다 (제어기는 그 자리에 선다)
    counter: int = 0                     # 바깥이 매기는 번호 (기록 대조용, 제어기는 뜻을 모른다)
    p: np.ndarray = field(default_factory=lambda: np.zeros(3))            # 집게 끝 [m]
    q: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 0.0, 1.0]))   # 집게 자세 xyzw
    grip: float = 0.0                    # [도]


# 상태 플래그
F_ENABLED, F_FOLLOWING, F_SOURCE_EXT, F_TRIPPED, F_WRIST_MEAS, F_SERVO = 1, 2, 4, 8, 16, 32
F_RESTORING, F_HOME, F_RESTORED = 64, 128, 256      # 복구 중 / 복구할 자리를 기억하고 있다 / 복구가 끝났다

# 명령 (한 번짜리). 제어기 창이 받아서 한다 - 창의 버튼 / 키와 같은 일이다.
CMD_LOCK, CMD_UNLOCK, CMD_RESTORE = 1, 2, 3
CMD_NAMES = {"lock": CMD_LOCK, "unlock": CMD_UNLOCK, "restore": CMD_RESTORE}
CMD_MAX_AGE = 2.0                        # 이보다 오래된 명령은 버린다 (제어기를 늦게 띄웠을 때 옛 명령을 하지 않게)


def cmd_path(arm: str) -> str:
    return os.path.join(SHM_DIR, f"endowrist_ext_cmd_{arm}")


@dataclass
class State:
    """제어기가 쓰는 상태. *_p 는 [m] (베이스), *_q 는 xyzw."""
    stamp: float = 0.0
    flags: int = 0                       # F_* 의 합
    tick: int = 0                        # 제어기 틱 번호
    jaw_p: np.ndarray = field(default_factory=lambda: np.zeros(3))     # 집게 끝 실측 (FR3 팁 실측 + 손목 각)
    jaw_q: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 0.0, 1.0]))
    grip: float = 0.0                    # Grip [도] (서보 실측이 있으면 실측, 없으면 명령)
    cmd_p: np.ndarray = field(default_factory=lambda: np.zeros(3))     # 집게 끝 명령 (속도 상한을 거친 목표)
    cmd_q: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 0.0, 1.0]))
    tip_p: np.ndarray = field(default_factory=lambda: np.zeros(3))     # FR3 팁 실측 (펴진 집게 끝)
    tip_q: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 0.0, 1.0]))
    trocar: np.ndarray = field(default_factory=lambda: np.zeros(3))    # 구멍
    axis0: np.ndarray = field(default_factory=lambda: np.zeros(3))     # 시작 셰프트 축 (구멍 -> 팁, 단위)
    depth: float = 0.0                   # 구멍 -> FR3 팁 [m]
    pivot: float = 0.0                   # 시작 축에서 기운 각 [도]
    depth_min: float = 0.0               # 한계 (넘으면 잘리고, 크게 넘으면 정지)
    depth_max: float = 0.0
    pivot_max: float = 0.0
    governor: float = 1.0
    fr3_err: float = 0.0                 # FR3 팁 명령 - 실측 [m]
    wrist: np.ndarray = field(default_factory=lambda: np.zeros(4))        # 손목 명령 Roll Pitch Yaw Grip [도]
    wrist_meas: np.ndarray = field(default_factory=lambda: np.zeros(4))   # 서보 실측 (F_WRIST_MEAS 일 때만 뜻이 있다)
    trip: str = ""                       # 정지 이유 / 넘겨받기를 거부한 이유

    @property
    def enabled(self) -> bool:
        return bool(self.flags & F_ENABLED)

    @property
    def following(self) -> bool:
        return bool(self.flags & F_FOLLOWING)

    @property
    def source_ext(self) -> bool:
        return bool(self.flags & F_SOURCE_EXT)

    @property
    def tripped(self) -> bool:
        return bool(self.flags & F_TRIPPED)

    @property
    def restoring(self) -> bool:
        return bool(self.flags & F_RESTORING)

    @property
    def locked(self) -> bool:
        """좌표 고정: 켜져 있고, 외부 목표를 기다리며 그 자리에 서 있다."""
        return self.enabled and self.source_ext and not self.following and not self.restoring


_T_FMT = "<IIdII3d4dd"                   # magic, seq, stamp, active, counter, p, q, grip
_S_HEAD = "<IIdIQ"                       # magic, seq, stamp, flags, tick
_S_BODY = "<3d4dd3d4d3d4d3d3d" + "7d" + "4d4d"
_T_SIZE = struct.calcsize(_T_FMT)
_S_OFF = struct.calcsize(_S_HEAD)
_S_SIZE = _S_OFF + struct.calcsize(_S_BODY) + TRIP_LEN
_SEQ_OFF = 4


class _Block:
    def __init__(self, path: str, size: int, write: bool):
        self.path, self.size, self.write = path, size, write
        if write:
            fd = os.open(path, os.O_RDWR | os.O_CREAT, 0o666)
            try:
                os.ftruncate(fd, size)
                self.mm = mmap.mmap(fd, size)
            finally:
                os.close(fd)
            struct.pack_into("<I", self.mm, 0, MAGIC)
            self.seq = struct.unpack_from("<I", self.mm, _SEQ_OFF)[0] & ~1
        else:
            fd = os.open(path, os.O_RDONLY)
            try:
                if os.fstat(fd).st_size < size:
                    raise RuntimeError(f"{path}: 크기가 다릅니다 (다른 판의 ext_link 가 만든 블록)")
                self.mm = mmap.mmap(fd, size, access=mmap.ACCESS_READ)
            finally:
                os.close(fd)
            if struct.unpack_from("<I", self.mm, 0)[0] != MAGIC:
                raise RuntimeError(f"{path}: ext_link 블록이 아닙니다 (magic 다름)")

    def _begin(self) -> None:
        self.seq = (self.seq + 1) & 0xFFFFFFFF          # 홀수 = 쓰는 중
        struct.pack_into("<I", self.mm, _SEQ_OFF, self.seq)

    def _end(self) -> None:
        self.seq = (self.seq + 1) & 0xFFFFFFFF
        struct.pack_into("<I", self.mm, _SEQ_OFF, self.seq)

    def _snapshot(self) -> bytes | None:
        for _ in range(64):
            s0 = struct.unpack_from("<I", self.mm, _SEQ_OFF)[0]
            if s0 & 1:
                continue
            raw = bytes(self.mm[:self.size])
            if struct.unpack_from("<I", self.mm, _SEQ_OFF)[0] == s0:
                return raw
        return None

    def close(self) -> None:
        try:
            self.mm.close()
        except Exception:
            pass


class TargetWriter(_Block):
    """바깥(정책) 쪽. 닫을 때 active 를 끈다."""

    def __init__(self, arm: str):
        super().__init__(target_path(arm), _T_SIZE, write=True)

    def put(self, t: Target) -> None:
        self._begin()
        struct.pack_into(_T_FMT, self.mm, 0, MAGIC, self.seq, float(t.stamp or time.time()), int(bool(t.active)),
                         int(t.counter) & 0xFFFFFFFF, *map(float, t.p), *map(float, t.q), float(t.grip))
        self._end()

    def release(self) -> None:
        self._begin()
        struct.pack_into("<I", self.mm, struct.calcsize("<IId"), 0)       # active = 0
        self._end()

    def close(self) -> None:
        try:
            self.release()
        finally:
            super().close()


class TargetReader(_Block):
    """제어기 쪽. 블록이 아직 없으면 None 을 돌려주고, 생기면 그때 연다."""

    def __init__(self, arm: str):
        self.arm = arm
        self.mm = None
        self._last: Target | None = None

    def read(self) -> Target | None:
        if self.mm is None:
            if not os.path.exists(target_path(self.arm)):
                return None
            try:
                super().__init__(target_path(self.arm), _T_SIZE, write=False)
            except (OSError, RuntimeError):
                self.mm = None
                return None
        raw = self._snapshot()
        if raw is None:
            return self._last
        v = struct.unpack_from(_T_FMT, raw, 0)
        self._last = Target(stamp=v[2], active=bool(v[3]), counter=v[4], p=np.array(v[5:8]),
                            q=np.array(v[8:12]), grip=v[12])
        return self._last

    def close(self) -> None:
        if self.mm is not None:
            super().close()


class StateWriter(_Block):
    def __init__(self, arm: str):
        super().__init__(state_path(arm), _S_SIZE, write=True)

    def put(self, s: State) -> None:
        trip = s.trip.encode("utf-8")[:TRIP_LEN - 1]
        self._begin()
        struct.pack_into(_S_HEAD, self.mm, 0, MAGIC, self.seq, float(s.stamp or time.time()), int(s.flags), int(s.tick))
        struct.pack_into(_S_BODY, self.mm, _S_OFF,
                         *map(float, s.jaw_p), *map(float, s.jaw_q), float(s.grip),
                         *map(float, s.cmd_p), *map(float, s.cmd_q),
                         *map(float, s.tip_p), *map(float, s.tip_q),
                         *map(float, s.trocar), *map(float, s.axis0),
                         float(s.depth), float(s.pivot), float(s.depth_min), float(s.depth_max),
                         float(s.pivot_max), float(s.governor), float(s.fr3_err),
                         *map(float, s.wrist), *map(float, s.wrist_meas))
        off = _S_OFF + struct.calcsize(_S_BODY)
        self.mm[off:off + TRIP_LEN] = trip + b"\0" * (TRIP_LEN - len(trip))
        self._end()

    def close(self) -> None:
        try:                                 # 꺼졌다는 것을 읽는 쪽이 알게 플래그를 지운다
            self._begin()
            struct.pack_into("<I", self.mm, struct.calcsize("<IId"), 0)
            self._end()
        finally:
            super().close()


class StateReader(_Block):
    def __init__(self, arm: str):
        if not os.path.exists(state_path(arm)):
            raise RuntimeError(f"{state_path(arm)} 이 없습니다. 상위 제어기(run_upper_{arm}.sh)를 먼저 띄우세요")
        super().__init__(state_path(arm), _S_SIZE, write=False)
        self._last: State | None = None

    def read(self) -> State | None:
        raw = self._snapshot()
        if raw is None:
            return self._last
        h = struct.unpack_from(_S_HEAD, raw, 0)
        b = struct.unpack_from(_S_BODY, raw, _S_OFF)
        off = _S_OFF + struct.calcsize(_S_BODY)
        trip = raw[off:off + TRIP_LEN].split(b"\0", 1)[0].decode("utf-8", "replace")
        a = np.array(b)
        self._last = State(stamp=h[2], flags=h[3], tick=h[4],
                           jaw_p=a[0:3], jaw_q=a[3:7], grip=float(a[7]), cmd_p=a[8:11], cmd_q=a[11:15],
                           tip_p=a[15:18], tip_q=a[18:22], trocar=a[22:25], axis0=a[25:28],
                           depth=float(a[28]), pivot=float(a[29]), depth_min=float(a[30]), depth_max=float(a[31]),
                           pivot_max=float(a[32]), governor=float(a[33]), fr3_err=float(a[34]),
                           wrist=a[35:39], wrist_meas=a[39:43], trip=trip)
        return self._last


_C_FMT = "<IIdII"                        # magic, seq, stamp, code, counter
_C_SIZE = struct.calcsize(_C_FMT)


class CmdWriter(_Block):
    """바깥 쪽: 한 번짜리 명령을 보낸다."""

    def __init__(self, arm: str):
        super().__init__(cmd_path(arm), _C_SIZE, write=True)
        self.counter = struct.unpack_from(_C_FMT, self.mm, 0)[4]

    def send(self, code: int) -> None:
        self.counter = (self.counter + 1) & 0xFFFFFFFF
        self._begin()
        struct.pack_into(_C_FMT, self.mm, 0, MAGIC, self.seq, time.time(), int(code), self.counter)
        self._end()


class CmdReader(_Block):
    """제어기 쪽: 새 명령이 있으면 그 코드를, 없으면 None. 열 때 이미 있던 명령과 오래된 명령은 하지 않는다."""

    def __init__(self, arm: str):
        self.arm = arm
        self.mm = None
        self.seen: int | None = None

    def poll(self) -> int | None:
        if self.mm is None:
            if not os.path.exists(cmd_path(self.arm)):
                self.seen = 0                    # 블록이 없었다 = 나중에 생기는 첫 명령은 새 명령이다
                return None
            try:
                super().__init__(cmd_path(self.arm), _C_SIZE, write=False)
            except (OSError, RuntimeError):
                self.mm = None
                return None
            if self.seen is None:                # 제어기를 띄울 때 이미 있던 것은 옛 명령
                raw = self._snapshot()
                self.seen = struct.unpack_from(_C_FMT, raw, 0)[4] if raw else 0
                return None
        raw = self._snapshot()
        if raw is None:
            return None
        _m, _s, stamp, code, counter = struct.unpack_from(_C_FMT, raw, 0)
        if counter == self.seen:
            return None
        self.seen = counter
        return int(code) if time.time() - stamp <= CMD_MAX_AGE else None

    def close(self) -> None:
        if self.mm is not None:
            super().close()


def send_command(name: str, arms=("left", "right")) -> list[str]:
    """명령을 보낸다. -> 제어기가 떠 있어 (상태 블록이 최근 것) 받았을 팔들."""
    code = CMD_NAMES[name]
    got = []
    for arm in arms:
        CmdWriter(arm).send(code)
        try:
            s = StateReader(arm).read()
            if s is not None and time.time() - s.stamp < 0.5:
                got.append(arm)
        except RuntimeError:
            pass
    return got


# ---- 쿼터니언 (xyzw) <-> 회전 행렬 --------------------------------------------------
def quat_from_matrix(R) -> np.ndarray:
    R = np.asarray(R, dtype=float)
    t = float(np.trace(R))
    if t > 0.0:
        s = 2.0 * np.sqrt(1.0 + t)
        q = np.array([(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s])
    else:
        i = int(np.argmax(np.diag(R)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2.0 * np.sqrt(max(1e-12, 1.0 + R[i, i] - R[j, j] - R[k, k]))
        q = np.zeros(4)
        q[i] = 0.25 * s
        q[j] = (R[j, i] + R[i, j]) / s
        q[k] = (R[k, i] + R[i, k]) / s
        q[3] = (R[k, j] - R[j, k]) / s
    return q / np.linalg.norm(q)


def matrix_from_quat(q) -> np.ndarray:
    x, y, z, w = np.asarray(q, dtype=float) / max(1e-12, float(np.linalg.norm(q)))
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


if __name__ == "__main__" and len(__import__("sys").argv) > 1:      # 명령 보내기: send <lock|unlock|restore> [팔 ...]
    import sys
    if len(sys.argv) < 3 or sys.argv[1] != "send" or sys.argv[2] not in CMD_NAMES:
        raise SystemExit("쓰는 법: python3 ext_link.py send <lock|unlock|restore> [left] [right]   (팔을 안 주면 양팔)")
    _arms = [a for a in sys.argv[3:] if a in ("left", "right")] or ["left", "right"]
    _got = send_command(sys.argv[2], _arms)
    print(f"{sys.argv[2]} -> {', '.join(_arms)}   (제어기가 떠 있는 팔: {', '.join(_got) or '없음'})")
    if not _got:
        raise SystemExit("제어기 창(run_upper_<팔>.sh)이 떠 있지 않아 아무 일도 일어나지 않습니다.")
elif __name__ == "__main__":             # 점검: 쓰고 읽어서 같은지
    import tempfile
    SHM_DIR = tempfile.mkdtemp()
    w, r = TargetWriter("test"), TargetReader("test")
    t = Target(stamp=123.5, active=True, counter=7, p=np.array([0.1, -0.2, 0.3]),
               q=quat_from_matrix(matrix_from_quat([0.1, 0.2, 0.3, 0.9])), grip=42.0)
    w.put(t)
    g = r.read()
    assert g.active and g.counter == 7 and np.allclose(g.p, t.p) and np.allclose(g.q, t.q) and g.grip == 42.0
    w.release()
    assert not r.read().active
    sw = StateWriter("test")
    s = State(stamp=5.0, flags=F_ENABLED | F_SOURCE_EXT, tick=9, jaw_p=np.array([1.0, 2, 3]), depth=0.15,
              wrist=np.array([1.0, 2, 3, 4]), wrist_meas=np.array([5.0, 6, 7, 8]), trip="정지: 시험 " * 20)
    sw.put(s)
    g = StateReader("test").read()
    assert g.enabled and g.source_ext and not g.following and g.tick == 9 and np.allclose(g.jaw_p, [1, 2, 3])
    assert g.depth == 0.15 and np.allclose(g.wrist_meas, [5, 6, 7, 8]) and g.trip.startswith("정지: 시험")
    cr = CmdReader("test")
    assert cr.poll() is None                       # 블록 없음
    cw = CmdWriter("test")
    cw.send(CMD_RESTORE)
    assert cr.poll() == CMD_RESTORE and cr.poll() is None      # 한 번만
    cw.send(CMD_LOCK)
    assert CmdReader("test").poll() is None        # 늦게 뜬 제어기는 이미 있던 명령을 하지 않는다
    assert cr.poll() == CMD_LOCK
    assert State(flags=F_ENABLED | F_SOURCE_EXT).locked and not State(flags=F_ENABLED | F_SOURCE_EXT | F_FOLLOWING).locked
    R = matrix_from_quat(quat_from_matrix(np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.0]])))
    assert np.allclose(R, [[0, -1, 0], [1, 0, 0], [0, 0, 1]])
    print(f"ext_link 점검 통과 (목표 {_T_SIZE} 바이트, 상태 {_S_SIZE} 바이트)")
