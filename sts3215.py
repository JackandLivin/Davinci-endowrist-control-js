# ---------------------------------------------------------------------
# sts3215.py  -  시리얼 통신과 서보 명령만 담당.
#
# 프로토콜
#   보낼 때: FF FF  ID  LEN  INST  PARAM...  CHK   (LEN = 파라미터수 + 2)
#   받을 때: FF FF  ID  LEN  ERR   PARAM...  CHK
#   CHK = ~(ID + LEN + INST + PARAM 전부) & 0xFF
#   2바이트 값은 리틀엔디안. 음수는 부호+크기(bit15).
# ---------------------------------------------------------------------
import serial


def available_ports() -> list[str]:
    """지금 꽂혀 있는 시리얼 포트 설명 목록. 포트를 못 열었을 때 쓴다.

    포트 번호는 USB 를 다른 자리에 꽂으면 바뀐다. "COM3 없음" 만 띄우면
    어디로 옮겨갔는지 알 길이 없어서, 후보를 같이 보여준다.
    """
    try:
        from serial.tools import list_ports
    except Exception:
        return []
    return [f"{p.device}  {p.description}" for p in list_ports.comports()]

# ---- 레지스터 주소 ----
REG_TORQUE_ENABLE = 40
REG_ACC = 41            # ACC(41) ~ GOAL_SPEED(47) 연속
REG_GOAL_POSITION = 42
REG_TORQUE_LIMIT = 48
REG_PRESENT_POS = 56    # POS(56) SPEED(58) LOAD(60) 연속
REG_PRESENT_LOAD = 60
REG_PRESENT_VOLT = 62
REG_PRESENT_TEMP = 63

# ---- 명령 코드 ----
INST_PING = 0x01
INST_READ = 0x02
INST_WRITE = 0x03
INST_SYNC_WRITE = 0x83

BROADCAST_ID = 0xFE


def to_signed_load(raw):
    """PRESENT_LOAD 는 부호 비트가 bit10. 크기만 반환(0~1000)."""
    return (raw & 0x3FF)


class STS3215:
    def __init__(self, port, baud, timeout=0.03):
        self.ser = serial.Serial(port, baud, timeout=timeout, write_timeout=0.05)

    def close(self):
        if self.ser and self.ser.is_open:
            self.ser.close()

    def is_open(self):
        return self.ser is not None and self.ser.is_open

    # ---- 패킷 송수신 -------------------------------------------------
    def _txrx(self, motor_id, inst, params=b"", expect_reply=True):
        body = bytes([motor_id, len(params) + 2, inst]) + bytes(params)
        chk = (~sum(body)) & 0xFF
        self.ser.reset_input_buffer()
        self.ser.write(b"\xff\xff" + body + bytes([chk]))

        if not expect_reply or motor_id == BROADCAST_ID:
            return b""

        prev = None
        for _ in range(64):                          # 헤더(FF FF) 찾기
            b = self.ser.read(1)
            if not b:
                return None
            if prev == 0xFF and b[0] == 0xFF:
                break
            prev = b[0]
        else:
            return None

        head = self.ser.read(2)
        if len(head) != 2:
            return None
        rid, length = head[0], head[1]
        if not (2 <= length <= 32):
            return None

        rest = self.ser.read(length)
        if len(rest) != length:
            return None
        if (~(rid + length + sum(rest[:-1]))) & 0xFF != rest[-1]:
            return None
        if rid != motor_id:
            return None
        return rest[1:-1]

    # ---- 기본 명령 ---------------------------------------------------
    def ping(self, motor_id):
        return self._txrx(motor_id, INST_PING) is not None

    def _write_byte(self, motor_id, addr, value):
        return self._txrx(motor_id, INST_WRITE, bytes([addr, value])) is not None

    def read_reg(self, motor_id, addr, size):
        rep = self._txrx(motor_id, INST_READ, bytes([addr, size]))
        if rep is None or len(rep) < size:
            return None
        return rep[0] if size == 1 else rep[0] | (rep[1] << 8)

    def set_torque(self, motor_id, on):
        return self._write_byte(motor_id, REG_TORQUE_ENABLE, 1 if on else 0)

    def set_torque_limit(self, motor_id, limit):
        limit = max(0, min(1000, limit))
        p = bytes([REG_TORQUE_LIMIT, limit & 0xFF, limit >> 8])
        return self._txrx(motor_id, INST_WRITE, p) is not None

    # ---- 위치 --------------------------------------------------------
    def read_position(self, motor_id):
        return self.read_reg(motor_id, REG_PRESENT_POS, 2)

    def read_pos_and_load(self, motor_id):
        """POS~LOAD 6바이트를 한 번에. 반환 (pos, load) 또는 None.
        따로 읽으면 왕복이 2배가 된다."""
        rep = self._txrx(motor_id, INST_READ, bytes([REG_PRESENT_POS, 6]))
        if rep is None or len(rep) < 6:
            return None
        pos = rep[0] | (rep[1] << 8)
        load = to_signed_load(rep[4] | (rep[5] << 8))
        return pos, load

    def move_to(self, motor_id, pos, speed, acc):
        """ACC(41)부터 7바이트를 한 번에."""
        pos = max(0, min(4095, pos))
        p = bytes([REG_ACC, acc,
                   pos & 0xFF, pos >> 8,
                   0, 0,
                   speed & 0xFF, speed >> 8])
        return self._txrx(motor_id, INST_WRITE, p) is not None

    def sync_move(self, ids, positions, speed, acc):
        """여러 서보를 패킷 하나로 동시에. 응답 없음.

        speed / acc 는 스칼라(전부 같은 값) 또는 모터별 리스트.
        리스트를 주면 도착 시각을 맞추는 속도 배분을 할 수 있다.
        speed 0 은 서보가 "최고속"으로 해석하므로 절대 보내지 않는다.
        """
        n = len(ids)
        speeds = list(speed) if isinstance(speed, (list, tuple)) else [speed] * n
        accs = list(acc) if isinstance(acc, (list, tuple)) else [acc] * n

        p = bytearray([REG_ACC, 7])
        for motor_id, pos, sp, ac in zip(ids, positions, speeds, accs):
            pos = max(0, min(4095, pos))
            sp = max(1, min(4095, int(sp)))      # 0 = 최고속. 반드시 1 이상.
            ac = max(1, min(255, int(ac)))
            p += bytes([motor_id, ac,
                        pos & 0xFF, pos >> 8,
                        0, 0,
                        sp & 0xFF, sp >> 8])
        return self._txrx(BROADCAST_ID, INST_SYNC_WRITE, bytes(p),
                          expect_reply=False) is not None

    def sync_move_exact(self, ids, positions, speed, acc):
        """sync_move 와 같지만 전 모터 같은 speed/acc 이고 **acc 0 을 허용**.

        control2 전용. acc 0 = 서보 가속 제한 없음(순수 위치 추종).
        그 대신 PC 쪽 궤적이 가속을 책임진다 (trajectory.py).
        speed 는 여전히 1 이상 - 0 은 "최고속" 이라 그물이 사라진다.
        """
        sp = max(1, min(4095, int(speed)))
        ac = max(0, min(255, int(acc)))
        p = bytearray([REG_ACC, 7])
        for motor_id, pos in zip(ids, positions):
            pos = max(0, min(4095, int(pos)))
            p += bytes([motor_id, ac,
                        pos & 0xFF, pos >> 8,
                        0, 0,
                        sp & 0xFF, sp >> 8])
        return self._txrx(BROADCAST_ID, INST_SYNC_WRITE, bytes(p),
                          expect_reply=False) is not None
