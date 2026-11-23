# ---------------------------------------------------------------------
# config.py  -  si 프로젝트 설정
#
#   5wire 의 config.py 에서 가져온 것: 통신, 안전장치, control2(v2) 값.
#   달라진 것: 모터 4개, 축 4개(Roll/Pitch/Yaw/Grip). 축 정의(행렬)는
#   motion.py 에 있다.
# ---------------------------------------------------------------------

# ---- 통신 ----
# 팔별 포트는 arm_right.py (COM3) / arm_left.py (COM4). --arm left 또는 ENDOWRIST_ARM=left 로 고른다.
import arm_config
ARM = arm_config.ARM
COM_PORT = arm_config.PORT
BAUDRATE = 1000000

# ---- 모터 (양팔 같음, CALIBRATION.md 1절) ----
#     ID 1 -> Pitch
#     ID 2 -> 셰프트 회전 (Roll, 다른 모터와 독립)
#     ID 3 -> 왼쪽 Jaw
#     ID 4 -> 오른쪽 Jaw
# (처음 설계는 1 셰프트 / 2 Pitch / 3 오른쪽 Jaw / 4 왼쪽 Jaw 였는데 끼운 순서가 달라 1<->2, 3<->4 로 바뀜.
#  motion.py 의 옛 행렬은 아직 처음 설계 기준이다 - 새 기준은 new_axis_slider.py / arm_*.py)
MOTOR_IDS = [1, 2, 3, 4]
MOTOR_COUNT = len(MOTOR_IDS)
MOTOR_LABELS = ["Pitch", "Shaft", "JawL", "JawR"]

# ---- 기구 ----
STEPS_PER_REV = 4096                 # 1바퀴(360도)당 step

# 조립 기준점. center.py 로 모터를 이 값에 세우고 와이어를 건다.
CENTER_STEP = 2048                   # 180도

# 원점(tip 중립 자세)의 모터 step. 처음에는 조립 기준점과 같다고 본다.
# 와이어를 건 뒤 run.py 에서 `sethome` 으로 현재 자리를 저장하면 calib.json 이
# 이 값을 덮어쓴다 (calib.py).
HOME_DEFAULT = [CENTER_STEP] * MOTOR_COUNT
CALIB_FILE = "calib.json"

# ---- 축 한계 [도] ----
# 목표가 이 밖이면 이 안으로 잘라서 받는다 (모터 범위 검사와 별개의 1차 그물).
# 눈대중이다. 기구를 보면서 좁혀 갈 것.
AXIS_LIMITS_DEG = {
    "Roll":  (-180.0, 180.0),
    "Pitch": (-90.0, 90.0),
    "Yaw":   (-90.0, 90.0),
    "Grip":  (0.0, 60.0),      # 두 Jaw 사이 벌어진 각도. 0 = 닫힘
}

# ---- 안전 (5wire 와 같음) ----
POSITION_MIN = 0
POSITION_MAX = 4095

TORQUE_LIMIT = 375                       # 0~1000
LOAD_ABORT = int(TORQUE_LIMIT * 0.8)     # 300. 순간 차단
LOAD_SUSTAIN = 240                       # 지속 차단 기준
LOAD_SUSTAIN_S = 2.0

TORQUE_LIMIT_PER = [TORQUE_LIMIT] * MOTOR_COUNT
LOAD_ABORT_PER = [LOAD_ABORT] * MOTOR_COUNT
LOAD_SUSTAIN_PER = [LOAD_SUSTAIN] * MOTOR_COUNT

TEMP_WARN_C = 55
TEMP_ABORT_C = 65
TEMP_EVERY = 20                          # 읽기 한 바퀴마다 온도 1번

# ---- 워커 루프 (5wire 와 같음) ----
POLL_S = 0.008                           # 125Hz. Python 3.11+ 필요
SERIAL_TIMEOUT_S = 0.006

# ---- 추종 (control2 = v2: 와이어 기준 궤적) ----
# 서보는 전 모터 같은 설정. 부드러움은 trajectory.py 가 만든다.
SERVO_ACC = 0                            # 0 = 서보 가속 제한 없음
SERVO_SPEED = 1500                       # step/s. 최후의 그물

# 모터마다(= 와이어마다) 거는 한계. 4개 중 가장 많이 가는 모터 기준으로
# 전체가 같은 비율로 느려진다. 5wire 실측 출발값이다.
#
# Jaw 는 Yaw 와 Grip 의 합이라 두 몫이 겹치면 한 모터가 병목이 된다.
# 이건 설계상 그렇고, 한계 안에서 자동으로 처리된다.
WIRE_V_DEFAULT = 600                     # step/s
WIRE_A_DEFAULT = 3000                    # step/s^2
WIRE_V_HARD = 1000
WIRE_A_HARD = 8000

FOLLOW_TAU = 0.12                        # 추종 민첩도 omega = 1/tau [초]
AXIS_DPS_DEFAULT = 30.0                  # 축별 속도 상한 [도/초]

BRAKE_FRAC = 0.5                         # 감속 여유
LEAD_S = 0.012                           # 리드 [초]
ENGAGE_S = 1.0                           # 시작할 때 실측-계산 차이를 흡수하는 시간
DT_MAX = 0.03                            # 적분 dt 상한
JUMP_FACTOR = 1.5                        # 명령 도약 감시
JUMP_SLACK = 3
SNAP_STEP = 0.3                          # 도착 판정
SNAP_V = 5.0

# ---- 구동 (center / 토크 켤 때 쓰는 느린 이동) ----
SPEED = 200                              # step/s
ACC = 5                                  # 100 step/s^2 단위
