"""coordinator.py  -  상위 제어기: 손 명령 하나 -> 집게 목표 하나 -> FR3 / 엔도리스트 분담

계산만 한다 (ROS, 창, 서보 없음). upper_teleop.py 가 200 Hz 로 부르고,
coord_sim.py 가 가짜 FR3 + 가짜 손목으로 시험한다.

추종 방식 (--follow button, 기본)
    [펜 제어 켜기] 뒤 앞 버튼을 한 번 누르면 그 순간의 펜 위치/자세와 집게 끝 위치/자세를 원점으로 묶고,
    그때부터 버튼과 상관없이 펜의 상대 움직임(위치 x 배율, 자세 1:1)을 계속 따라간다. 뒤 버튼 = Jaw 벌림.
    앞 버튼을 한 번 더 누르면 종료 (Ctrl-C 와 같다).
    위치는 FR3 베이스(지면) 고정 기준 (map_frame base): 누른 순간 펜 위치 = 집게 끝 위치 (원점), 그 뒤
    Touch 이동을 베이스 축으로 그대로 옮긴다 - Touch -z(손 앞) = 베이스 +x, +y(위) = +z, +x(오른쪽) = -y.
    엔드이펙터 자세, 펜 쥔 방향과 무관.
    거치대 기준 (align_start): [펜 제어 켜기] 하면 FR3 는 그 자리, 손목만 천천히 돌려 팁이 '거치대 펜 방향'
    (BASE_MAP: 펜 -z -> +x, +y -> +z, +x -> -y 로 옮긴 것) 을 보고, 집게는 베이스 y 방향(좌우)으로 벌어지게 (dock_open). 기준 펜 자세는 켤 때
    거치대에서 잰다 (롤 포함). 앞 버튼을 누르면 v1 과 같다: 누른 순간 펜 위치/자세 = 그때 팁 위치/자세 (원점),
    그 뒤 위치는 베이스 고정, 방향은 펜이 돈 만큼 (follow_ref press). follow_ref dock = 펜이 거치대에서 돈 만큼. 누를 때 펜이 이미 돌아가 있으면 팁이 align_rate 이하로 천천히 그 자세로 가고,
    그동안 FR3 는 레버 보정을 하지 않는다 (셰프트를 끌고 다니지 않게). 손목 한계 밖은 한계에서 잘린다.
    (--follow hold = 예전처럼 앞 버튼 누르는 동안만, 래칫)

트로카 (구멍) 기준 제한 - FR3 팁 명령에 건다
    구멍 = 제어기 trocar_pose (없으면 시작 팁 + --trocar-depth). FR3 팁 = 펴진 집게 끝.
    가볍게 넘으면 자른다: 시작 셰프트 축에서 --pivot-max 이내, 깊이 --depth-min ~ --depth-max.
안전 정지 - 크게 넘으면 추종을 끊고 그 자리에 선다 (창에서 다시 켜고 앞 버튼으로 새로 묶어야 한다)
    펜 튐 / 펜 과속 / 펜 데이터 끊김 / FR3 가 명령을 못 따라감 / 피벗·깊이 한계를 크게 넘는 요청 /
    FR3 governor 강하게 걸림 / tip_pose 끊김.

한 틱의 흐름
    펜 (위치, 자세, 버튼)
     -> 기준   클러치 / 앵커 / 배율 -> 집게 목표 하나: 제어점 위치 p*, 집게 세계 자세 W*, Grip g*
     -> 분담   FR3   팁 위치  = p* - (FR3 팁 -> 제어점)                       위치 3
                     셰프트 롤 = 손목 Roll 의 느린 성분을 넘겨받는다              롤 1 (나눔)
               손목  자세 = Cᵀ · R_tipᵀ · W_cmd  (R_tip 은 실측, 피벗 보상)     Roll / Pitch / Yaw
                     Grip = g*
     -> 시간   손목 자세 목표에 FR3 팁과 같은 모양의 지연: W_cmd = 지연(W*)
     -> 한계   손목 부드러운 한계, 롤 넘김의 J7 / 케이블 / governor 정지

외부 목표 (source = "ext", 2026-11-23) - 펜 대신 바깥 프로그램(정책)이 집게 끝 목표를 준다
    목표 = 집게 끝 위치(베이스) + 집게 세계 자세 + Grip, 절대값 (ext_link.py 의 목표 블록, upper_teleop 가 읽어 넘긴다).
    넘겨받는 순간의 집게 끝 / 자세에서 출발해 목표 쪽으로 ext_v_max / ext_w_max 이하로만 간다. 그 뒤는 펜과
    같은 길이다: 손목 한계와 속도로 깎고, FR3 가 레버를 보상하고(집게 끝 기준, λ=1), 구멍 한계와 안전 정지를 거친다.
    펜 검사(튐, 과속, 끊김) 대신 목표 끊김(ext_stale)을 본다. 넘겨받을 때 목표가 지금 자리에서 멀면 받지 않는다
    (ext_engage_pos / ext_engage_rot). 그동안 앞 버튼을 누르면 '작업자 정지' 로 그 자리에 선다 (종료 아님).
    뒤 버튼은 쓰지 않는다 (Grip 도 목표가 준다). 켤 때 거치대 방향 맞춤은 하지 않는다.

복구 (restore, 2026-11-23) - 펜 제어를 처음 켜기 전 상태로 되돌린다
    처음 enable() 한 순간의 FR3 팁 자리와 손목 각 (= 삽입해 둔 상태: 15 cm, 손목 곧게) 을 기억해 둔다 (home).
    restore() 를 부르면 펜 / 외부 목표 추종을 끊고, FR3 팁은 home 자리로 직선으로 (restore_v 이하), 손목 각은 home 각으로
    (restore_w 이하), FR3 롤 누적각은 0 으로 천천히 되돌린다. 다 가면 꺼진다 (enabled False, info["restored"]).
    펜과 외부 목표는 보지 않는다. 그동안 앞 버튼 = 작업자 정지. 구멍 한계와 FR3 / tip_pose 정지는 그대로 건다.
    안전 정지로 꺼진 뒤에도 쓸 수 있다 (호출한 쪽이 enable() 을 먼저 부른다).

무엇을 나눌 수 있나
    손: 위치 3 + 자세 3 + Grip.   FR3 (RCM): 팁 위치 3 + 셰프트 롤 1.   손목: Roll / Pitch / Yaw + Grip.
    셰프트 기울기는 팁 위치가 정한다 (트로카를 지나야 하므로). 손목은 평행 이동을 못 하고, 돌면
    집게 끝이 손목 레버(Pitch 축 -> 집게 끝, 10.7 + 19.5 = 약 30 mm)만큼 쓸릴 뿐이다. 그래서

    성분             FR3                              손목                          손잡이
    위치 3           전부 + 손목 레버를 λ 만큼 보상      레버의 (1-λ) 만큼                --rot-center λ
    기울기 2         팁 위치가 정한 셰프트 기울기         나머지 전부 (피벗 보상)            없음 (기하)
    셰프트 롤 1      느린 성분 (넘겨받기)                빠른 성분 + 넘기기 전 전부         --roll-share ...
    Grip             -                                전부
    시간             기준 (팁 L 80 + T 210 ms)          FR3 만큼 늦춰서 맞춘다            --wrist-delay / --wrist-tau

    λ (--rot-center): 펜을 돌리기만 했을 때 제자리에 있는 점.
        1 = 집게 끝 (dVRK 방식). 손목이 돈 만큼 FR3 가 레버를 보상해서 집게 끝이 안 움직인다.
        0 = 손목 Pitch 축. FR3 는 회전에 안 움직이고, 집게 끝은 손목 레버만큼 쓸린다 (사람 손목처럼).
    롤: 손목 Roll 은 빠르고 범위가 넓지만(약 ±177도) 래칫으로 같은 쪽으로 계속 돌리면 끝에 닿는다.
        FR3 J7 은 같은 축이다. 손목 Roll 이 가운데에서 --roll-deadband 넘게 벗어나면 FR3 가
        천천히 그만큼 돌고(--roll-tau, --roll-rate), 손목은 실측 R_tip 으로 그만큼 거꾸로 돈다.
        같은 축 둘이 반대로 도는 것이라 집게의 공간 자세와 집게 끝 위치는 그대로다 (영공간 운동).
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field

import numpy as np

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
import fr3_endowrist as fe
from fr3_endowrist import (GIMBAL_DEG, GRIP_CLOSED, GRIP_RATE, GRIP_USER_MAX, OVER_WARN_DEG,
                           SOFT_ZONE_DEG, Rot, soft_clip, tip_angles, tip_rot)
from new_axis_slider import AXES, GRIP_MAX, GRIP_MIN, RANGE, STEP_PER_DEG, motor_deg, yaw_interval

# FR3 J7 한계 (franka_description joint_limits.yaml, 제어기 k_joint_lower/upper 와 같은 값) [rad]
J7_LOWER, J7_UPPER = -3.0508, 3.0508
# roll_command 를 +1 rad 늘리면 J7 이 몇 rad 도나. 공구가 플랜지 z 축을 따라 곧게 붙어 있어서
# (tool_tip rpy(180,0,135), 셰프트 = 플랜지 +z = J7 축) 셰프트 둘레 롤이 곧 J7 이다.
J7_PER_ROLL = 1.0
# FR3 가 셰프트 둘레로 +φ 돌면 손목 Roll 축 값은 ROLL_SIGN·φ 만큼 바뀐다 (실측 R_tip 으로 풀기 때문).
# coord_sim.py --selftest 가 확인한다.
ROLL_SIGN = fe.ANGLE_SIGN["Roll"]
# 시작 직후 FR3 roll_command 를 '놓음'(clutch 0) 으로 보내는 틱 수. 제어기가 그동안 지금 롤에 기준을 다시 잡는다.
ROLL_ANCHOR_TICKS = 40          # 200 Hz 로 0.2 s
TOGGLE_MIN_S = 0.3              # 앞 버튼 시작/멈춤 사이 최소 간격 [s] (버튼 떨림으로 두 번 바뀌지 않게)


# ---- 설정 -------------------------------------------------------------------
@dataclass
class Geometry:
    """FR3 팁 -> 손목 -> 집게 끝. 기구 = da Vinci S Maryland Bipolar Forceps 420172.

    FR3 제어기의 팁(ne_t_ee_z 로 잡은 점)은 손목을 폈을 때의 집게 끝이다. 그래서 Pitch 축은 FR3 팁보다
    (Pitch->Yaw + Yaw->집게 끝) 만큼 뒤에 있다: tip_to_pitch = -(pitch_to_yaw + yaw_to_jaw) (None 이면 이 값).
    """
    mount_roll: float = 180.0        # FR3 팁 좌표계 -> 손목 좌표계, 셰프트 둘레 [도] (실기 2026-11-10: 180 이 맞음)
    tip_to_pitch: float | None = None  # FR3 팁 -> Pitch 축, 셰프트 따라 앞으로 [m] (음수 = 뒤)
    pitch_to_yaw: float = 0.0107     # Pitch 축 -> Yaw 축 [m] (dVRK MARYLAND_BIPOLAR_FORCEPS_420172)
    yaw_to_jaw: float = 0.0195       # Yaw 축(앞쪽 핀) -> 집게 끝 [m] (실측 약 19.5 mm, 2026-11-09)
    mount: Rot = field(init=False, repr=False)

    def __post_init__(self) -> None:
        self.mount = Rot(fe._rz(self.mount_roll))
        if self.tip_to_pitch is None:
            self.tip_to_pitch = -(self.pitch_to_yaw + self.yaw_to_jaw)

    def wrist_rot(self, W: Rot, R_tip: np.ndarray) -> Rot:
        """집게 세계 자세 W 를 내려면 손목이 낼 회전 (tip_rot 좌표). 손목 각은 tip_angles(이것)."""
        return self.mount.inv() * Rot(R_tip.T @ W.m)

    def jaw(self, R_tip: np.ndarray, q: dict) -> Rot:
        """손목 각 q 에서 집게 세계 자세."""
        return Rot(R_tip) * self.mount * tip_rot(q)

    def lever(self, W: Rot, R_tip: np.ndarray) -> np.ndarray:
        """Pitch 축 -> 집게 끝 (세계). 손목 좌표계는 z 가 플랜지 쪽이라 앞(먼 쪽)은 -z."""
        yaw = self.wrist_rot(W, R_tip).as_euler_zxy()[2]            # 기하학적 Yaw [도]
        return W.m @ (fe._ry(yaw).T @ np.array([0.0, 0.0, -self.pitch_to_yaw])
                      + np.array([0.0, 0.0, -self.yaw_to_jaw]))

    def offset(self, W: Rot, R_tip: np.ndarray, lam: float = 1.0) -> np.ndarray:
        """FR3 팁 -> 제어점 (세계). lam = 1 이면 집게 끝, 0 이면 Pitch 축."""
        return -self.tip_to_pitch * R_tip[:, 2] + lam * self.lever(W, R_tip)


@dataclass
class Split:
    """FR3 / 손목 분담 설정."""
    rot_center: float = 1.0          # λ: 1 = 집게 끝 고정 (FR3 가 레버 보상), 0 = Pitch 축 고정
    roll_share: bool = True          # 손목 Roll 의 느린 성분을 FR3 J7 이 넘겨받는다
    roll_center: float = 0.0         # 손목 Roll 이 돌아가 있을 자리 [도]
    roll_deadband: float = 20.0      # 가운데에서 이만큼은 손목 혼자 맡는다 [도]
    roll_tau: float = 2.0            # 넘기는 시정수 [s] (FR3 가 맡는 대역 ~ 1/(2π·tau) Hz 아래)
    roll_rate: float = 20.0          # FR3 가 넘겨받는 속도 상한 [도/s]
    roll_acc: float = 40.0           # 그 가속도 상한 [도/s²]
    roll_fr3_max: float = 90.0       # 노드가 뜬 뒤 J7 이 돌아도 되는 양 [도] (손목 케이블 감김)
    j7_margin: float = 0.6           # J7 한계까지 이만큼 남으면 그 쪽으로는 안 넘긴다 [rad]
    governor_min: float = 0.98       # FR3 governor 가 이 아래면 넘기기를 멈춘다
    wrist_delay: float = 0.02        # 손목 자세 목표 지연 [s]. FR3 팁에 완전히 맞추면 0.055 (L 80.5 ms - 서보 ~30 ms)
    wrist_tau: float = 0.08          # 손목 자세 목표 1차 지체 [s]. 완전히 맞추면 0.20 (T 210 ms)
                                     # 실기 2026-11-09: 0.055/0.20 은 각도가 늦게 느껴져 줄였다 (방향이 위치보다 먼저 온다)
    rate_margin: float = 1.0         # 집게 자세 목표를 손목 궤적 속도의 이 몫까지만 (지연 필터는 속도를 늘리지 않는다)
    pivot_lead: float = 0.04         # 피벗 보상에 쓸 FR3 자세를 이만큼 앞당겨 예측 [s] (손목 서보 + 창 틱)
    # 추종 방식
    follow: str = "button"           # button = 앞 버튼 한 번 -> 계속 추종, hold = 누르는 동안만 (래칫)
    # 거치대 기준 (button 모드): 켜면 FR3 는 그 자리, 손목만 돌려 팁이 '거치대 펜 방향'(BASE_MAP 으로 옮긴 것)을 본다.
    # 누르면 방향 기준 = 거치대 펜 자세 - 펜이 거치대에서 돈 만큼 팁도 그 기준 자세에서 돈다. 위치는 누른 자리가 원점.
    align_start: bool = True
    align_time: float = 2.5          # 켤 때 맞추는 최소 시간 [s]
    align_rate: float = 40.0         # 손목이 기준을 따라 돌 때 속도 상한 [도/s] (켤 때, 누를 때 둘 다)
    align_settle: float = 0.3        # 다 돌린 뒤 서보가 닿을 시간 [s]
    ramp_min: float = 1.5            # 누를 때 팁이 펜 자세로 가는 최소 시간 [s] (그동안 FR3 는 레버 보정 안 함)
    dock_open: str = "y"             # 켤 때 집게가 벌어지는 방향 (베이스 축): "y" = 좌우, "z" = 위아래, "" = 롤은 그대로
    follow_ref: str = "press"        # 누른 뒤 방향 기준. press = 누른 순간 펜 자세 = 그때 팁 자세, 펜이 돈 만큼 (v1, 기본)
                                     # dock = 펜이 거치대에서 공간적으로 돈 만큼 (실기에서 추종이 이상해 기본에서 뺌)
    insert_flip: bool = False        # (map_frame jaw/shaft 에서만) 펜 축 방향 이동을 뒤집는다
    map_roll: float = 0.0            # (map_frame device) 손 좌우/위아래 -> 기구 쪽 축을 셰프트 둘레로 돌리는 각 [도]
    # 트로카 기준 작업공간 (FR3 팁 = 펴진 집게 끝 에 건다)
    trocar_depth: float = 0.15       # 시작할 때 구멍 -> 집게 끝 [m]. trocar_pose 가 없을 때 구멍을 이걸로 잡는다
    pivot_max: float = 25.0          # 시작 셰프트 축에서 기울 수 있는 각 [도]
    cannula: float = 0.10            # 캐뉼라(트로카 관)가 구멍에서 안쪽으로 나온 길이 [m] (실측 약 10 cm)
    cannula_margin: float = 0.005    # Pitch 관절이 관 끝에서 더 나와 있어야 할 여유 [m]
    depth_min: float | None = None   # 구멍 -> 집게 끝 하한 [m]. None = 시작 깊이 - retreat_max
    retreat_max: float = 0.015       # 시작 깊이에서 뒤로 뺄 수 있는 양 [m] (2026-11-09: 1.5 cm)
    depth_max: float = 0.20          # 상한 [m]
    # 안전 정지 (넘으면 추종을 끊고 그 자리에 선다)
    pen_v_max: float = 0.0           # 펜 추종: 제어점 목표 속도 상한 [m/s]. 0 = 끔. 넘는 몫은 버린다 (원점을 그만큼 옮긴다)
                                     #   -> 손을 빨리 움직여도 집게 끝은 이 속도까지만 가고, 손이 서면 바로 선다 (뒤늦게 따라가지 않는다).
                                     #   FR3 제어기 상한 (max_linear_velocity 0.05) 보다 작게 둘 것. 2026-11-29: 배율 1.0 용
    # 물체를 물 때 (펜 추종, 뒤 버튼을 놓아 닫는 동안): Jaw 모터 부하가 오르면 더 닫지 않는다. 0 = 끔.
    #   부하 >= grip_hold_load: 닫기 멈춤.  >= grip_hold_load + grip_hold_band: 천천히 푼다 (grip_ease_rate).
    #   한 번 닿은 뒤로는 뒤 버튼을 다시 누를 때까지 grip_slow_rate 로만 닫는다 (물었다 풀었다 떨지 않게).
    #   지속 부하 차단 (LOAD_SUSTAIN, 2 초) 보다 낮게 둘 것. 2026-11-29: 오른팔이 물체를 물다 순간 부하 차단으로 꺼져서 넣음
    grip_hold_load: float = 0.0      # [서보 부하 단위 0~1000]
    grip_hold_band: float = 25.0
    grip_ease_rate: float = 20.0     # [도/s]
    grip_slow_rate: float = 10.0     # [도/s]
    stop_pen_jump: float = 0.015     # 한 틱(5 ms) 펜 이동 [m] - 떨어뜨림 / 튐
    stop_pen_speed: float = 1.0      # 펜 속도 [m/s] (20 ms 거른 값)
    stop_pen_stale: float = 0.1      # 펜 데이터 나이 [s] (touch_bridge 끊김)
    stop_fr3_err: float = 0.030      # FR3 팁 명령 - 실측 [m] (못 따라감 / 막힘)
    stop_over_pivot: float = 10.0    # 피벗 한계를 이만큼 넘는 요청 [도]
    stop_over_depth: float = 0.03    # 깊이 한계를 이만큼 넘는 요청 [m]
    stop_governor: float = 0.5       # FR3 governor 가 이 아래 (관절 한계에 강하게 걸림)
    stop_margin: float = 0.0         # FR3 관절 여유가 이 아래로 '줄어들면' 정지 [rad]. 0 = 끔.
                                     #   FR3 제어기는 여유 0.35 rad 아래에서 배리어 / governor 가 깨어난다. 2026-11-29 18:36 왼팔:
                                     #   0.35 를 지난 직후 팁이 명령과 무관하게 25 cm/s 까지 가속해 박았다 (joint_reflex).
                                     #   그 구역에 들어가기 전에 세운다. 묶은 순간보다 0.03 rad 넘게 나빠졌을 때만 건다
                                     #   (여유가 적은 자리에서 다시 묶어 빠져나올 수 있게).
    require_speed_guard: bool = False  # True = FR3 의 실측 팁 속도 감시 상태가 안 들어오면 켜지 않는다 / 추종을 끊는다
    # 외부 목표 (source "ext"): 바깥 프로그램이 준 집게 끝 목표를 따라갈 때
    ext_v_max: float = 0.030         # 집게 끝 목표가 움직이는 속도 상한 [m/s] (제어기 상한 0.05 에서 레버 보상 몫을 남긴다)
    ext_w_max: float = 30.0          # 집게 자세 목표가 도는 속도 상한 [도/s] (레버 30 mm x 30도/s = 16 mm/s 가 FR3 몫)
    ext_grip_rate: float = 120.0     # Grip 목표 속도 상한 [도/s]
    ext_stale: float = 0.3           # 목표가 이보다 오래되면 끊긴 것으로 보고 선다 [s]
    ext_engage_pos: float = 0.020    # 넘겨받을 때 목표가 지금 집게 끝에서 이보다 멀면 받지 않는다 [m]
    ext_engage_rot: float = 30.0     # 같은 뜻, 자세 [도]
    # 복구 (restore): 펜 제어를 처음 켜기 전 자리로
    restore_v: float = 0.020         # FR3 팁이 돌아가는 속도 상한 [m/s]
    restore_w: float = 30.0          # 손목 각 (축마다) / Grip 이 돌아가는 속도 상한 [도/s]


@dataclass
class Fr3State:
    """FR3 실측 (제어기 토픽에서)."""
    p: np.ndarray                    # 팁 위치 [m]
    R: np.ndarray                    # 팁 자세 (z = 플랜지 쪽)
    age: float = 0.0                 # tip_pose 나이 [s]
    j7: float | None = None          # J7 [rad] (joint_states). 모르면 None -> 롤 안 넘김
    governor: float | None = None    # posture[4]. 1.0 = 안 깎임
    margin: float | None = None      # posture[3]. 한계에 가장 가까운 관절의 남은 각 [rad]
    speed_stop: bool | None = None   # posture[15]. True = FR3 가 실측 팁 속도 감시로 섰다, None = 감시가 없거나 상태가 끊김
    w: np.ndarray | None = None      # 팁 각속도 (세계) [rad/s]. tip_pose 차분. 피벗 보상 예측용
    trocar: np.ndarray | None = None # 구멍 위치 (제어기 trocar_pose). 없으면 시작 팁 + trocar_depth


@dataclass
class ExtTarget:
    """바깥 프로그램이 준 집게 끝 목표 (ext_link.Target 을 풀어 놓은 것)."""
    p: np.ndarray                    # 집게 끝 [m] (베이스)
    W: np.ndarray                    # 집게 세계 자세 (3x3, Geometry.jaw 와 같은 좌표)
    grip: float                      # [도]
    age: float = 0.0                 # 쓴 지 몇 초
    active: bool = True              # False = 놓음


@dataclass
class Command:
    """한 틱의 출력."""
    p_cmd: np.ndarray                # FR3 target_pose (팁 위치)
    roll_twist: float                # FR3 roll_command.x [rad]
    roll_hold: bool                  # FR3 roll_command.y (True = 롤 기준 유지/추종)
    wrist: dict | None               # 손목 축 목표 {Roll, Pitch, Yaw, Grip}. None = 손목 건드리지 않음
    clutch: bool
    info: dict


# ---- 부품 -------------------------------------------------------------------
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


class WristSolver:
    """집게 세계 자세 -> 손목 각. Roll 은 직전 값 쪽(±360)으로 풀고, 부드러운 한계를 건다."""

    def __init__(self, geom: Geometry):
        self.geom = geom
        self.last = {"Roll": 0.0, "Yaw": 0.0}

    def reset(self, q: dict) -> None:
        self.last = {"Roll": q["Roll"], "Yaw": q["Yaw"]}

    def solve(self, W: Rot, R_tip: np.ndarray, grip: float) -> tuple[dict, dict, list[str]]:
        """(요청 각 - 한계 전, 낼 각 - 한계 후, 한계 밖 경고)."""
        ang = tip_angles(self.geom.wrist_rot(W, R_tip))
        if abs(ang["Pitch"]) > GIMBAL_DEG:          # 분해가 불안정한 자리 - Roll / Yaw 유지
            ang["Roll"], ang["Yaw"] = self.last["Roll"], self.last["Yaw"]
        else:
            ang["Roll"] += 360.0 * round((self.last["Roll"] - ang["Roll"]) / 360.0)
        self.last = {"Roll": ang["Roll"], "Yaw": ang["Yaw"]}

        out = dict(ang)
        for a in ("Roll", "Pitch"):
            out[a] = soft_clip(ang[a], *RANGE[a], SOFT_ZONE_DEG)
        lo, hi = yaw_interval(grip)
        if lo > hi:
            lo, hi = RANGE["Yaw"]
        out["Yaw"] = soft_clip(ang["Yaw"], lo, hi, SOFT_ZONE_DEG)
        over = [f"{a} 요청 {ang[a]:+.0f}도 -> {out[a]:+.1f}도"
                for a, (l, h) in (("Roll", RANGE["Roll"]), ("Pitch", RANGE["Pitch"]), ("Yaw", (lo, hi)))
                if ang[a] > h + OVER_WARN_DEG or ang[a] < l - OVER_WARN_DEG]
        return ang, out, over


class WristRate:
    """손목 각 목표의 속도 상한. 창의 궤적(App._trajectory)과 같은 척도 - 가장 많이 도는 모터의 step/s.

    손목이 못 따라갈 회전을 집게 목표에서 미리 깎는다. 그래야 FR3 가 손목이 실제로 갈 자세의
    레버만 보상한다 (깎지 않으면 손목은 늦고 FR3 는 제때 와서 집게 끝이 그 차이만큼 쓸린다).
    """

    def __init__(self):
        self.q: dict | None = None

    def reset(self, q: dict) -> None:
        self.q = {a: q[a] for a in ("Roll", "Pitch", "Yaw")}

    def step(self, q_des: dict, dt: float, step_s: float) -> tuple[dict, bool]:
        """(깎은 각, 깎였나)."""
        if self.q is None:
            self.reset(q_des)
        e = [q_des[a] - self.q[a] for a in ("Roll", "Pitch", "Yaw")] + [0.0]
        far = max(abs(x) * STEP_PER_DEG for x in motor_deg(e))
        lim = step_s * dt
        if far <= lim:
            self.q = {a: q_des[a] for a in ("Roll", "Pitch", "Yaw")}
            return dict(self.q), False
        s = lim / far
        self.q = {a: self.q[a] + s * e[j] for j, a in enumerate(("Roll", "Pitch", "Yaw"))}
        return dict(self.q), True


class RollShare:
    """셰프트 롤 나눔 (macro-micro). 손목 Roll 이 먼저 전부 맡고, 가운데에서 벗어난 만큼을
    FR3 J7 이 천천히 넘겨받는다. 손목은 실측 R_tip 으로 풀므로 FR3 가 돈 만큼 저절로 되돌아간다.

    넘기는 속도 = -(손목 Roll - 가운데, 데드밴드 밖 부분) / tau / ROLL_SIGN, 상한 rate / acc.
    닫힌 고리 (FR3 롤 -> 실측 R_tip -> 손목 Roll -> 넘기는 속도) 의 교차 주파수는 1/(2π·tau)
    (기본 0.08 Hz) 로 FR3 롤 지연(L 102 + T 125 ms) 보다 훨씬 느리다 -> 위상 여유 80도 이상.
    """

    def __init__(self, split: Split):
        self.split = split
        self.twist = 0.0                         # roll_command.x [rad] (켠 뒤 누적)
        self.rate = 0.0                          # 지금 넘기는 속도 [rad/s]
        self.why = ""                            # 넘기지 않는 이유 (표시용)

    def reset(self) -> None:
        self.twist = 0.0
        self.rate = 0.0

    def step(self, dt: float, psi: float | None, j7: float | None, j7_ref: float | None,
             block: str = "") -> float:
        s = self.split
        want = 0.0
        if block:
            self.why = block
        elif psi is None or j7 is None or j7_ref is None:
            self.why = "J7 모름" if j7 is None else "손목 목표 없음"
        else:
            e = psi - s.roll_center
            ex = math.copysign(max(0.0, abs(e) - s.roll_deadband), e)
            want = math.radians(-ex / max(1e-3, s.roll_tau) / ROLL_SIGN)
            vmax = math.radians(s.roll_rate)
            want = max(-vmax, min(vmax, want))
            dj = want * J7_PER_ROLL                      # J7 이 가는 쪽
            self.why = "넘기는 중" if want else "가운데 (손목 혼자)"
            if (dj > 0 and J7_UPPER - j7 < s.j7_margin) or (dj < 0 and j7 - J7_LOWER < s.j7_margin):
                want, self.why = 0.0, "J7 한계 근처 - 멈춤"
            elif dj * (j7 - j7_ref) > 0 and abs(j7 - j7_ref) > math.radians(s.roll_fr3_max):
                want, self.why = 0.0, f"J7 이 시작에서 {s.roll_fr3_max:.0f}도 - 멈춤 (케이블)"
        step = math.radians(s.roll_acc) * dt
        self.rate += max(-step, min(step, want - self.rate))
        self.twist += self.rate * dt
        return self.twist




# Touch 장치 축 -> FR3 베이스 축 (고정). 열 = Touch x(오른쪽), y(위), z(사용자 쪽) 가 가는 베이스 방향.
# Touch -z (손 앞) = 베이스 +x, Touch +y (위) = 베이스 +z, Touch +x (오른쪽) = 베이스 -y. (2026-11-09 요청)
# 거치대(inkwell)에 꽂힌 Touch 펜이 가리키는 방향 (Touch 좌표, 펜 -z). 실기 기록 7 번에서 0.3 도 안으로 같았다.
# 롤(펜 축 둘레)은 꽂을 때마다 달라서 (-23 ~ +51 도) 켤 때 실제 값을 잰다.
DOCK_DIR = np.array([0.0, -0.411, -0.911]) / np.linalg.norm([0.0, -0.411, -0.911])
DOCK_TOL_DEG = 10.0             # 켤 때 펜 방향이 이 안이면 거치대에 꽂혀 있는 것으로 보고 그 자세(롤 포함)를 기준으로

BASE_MAP = np.array([[0.0, 0.0, -1.0],
                     [-1.0, 0.0, 0.0],
                     [0.0, 1.0, 0.0]])


def device_map(R_tip: np.ndarray, roll_deg: float = 0.0) -> np.ndarray:
    """Touch 장치 좌표의 이동 -> 세계(FR3 base) 이동. 장치 축: x = 오른쪽, y = 위, z = 사용자 쪽.
    기구 쪽: z = 셰프트 뒤쪽(플랜지 쪽, = R_tip z) 이라 손을 앞으로 밀면(-z) 넣기,
    y = 세계 위(base z)를 셰프트에 수직으로 내린 것, x = y × z (오른쪽). 사람이 셰프트를 따라 앞을 보는 셈.
    roll_deg 는 좌우/위아래를 셰프트 둘레로 돌린다 (화면과 안 맞을 때)."""
    z = R_tip[:, 2] / np.linalg.norm(R_tip[:, 2])
    up = np.array([0.0, 0.0, 1.0])
    y = up - z * float(up @ z)
    if np.linalg.norm(y) < 1e-3:                 # 셰프트가 거의 수직이면 base y 를 위로
        y = np.array([0.0, 1.0, 0.0]) - z * z[1]
    y /= np.linalg.norm(y)
    x = np.cross(y, z)
    return np.column_stack([x, y, z]) @ fe._rz(roll_deg)


# ---- 상위 제어기 --------------------------------------------------------------
class Coordinator:
    """펜 -> 집게 목표 하나 -> FR3 명령 + 손목 명령. ROS 노드(또는 시뮬)가 매 틱 step() 을 부른다."""

    def __init__(self, geom: Geometry, split: Split, scale: float = 1.0 / 3.0,
                 map_frame: str = "base", tip_stale: float = 0.2):
        self.geom, self.split = geom, split
        self.scale, self.map_frame, self.tip_stale = scale, map_frame, tip_stale
        self.lag = RotLag(split.wrist_delay, split.wrist_tau)
        self.ref_solver = WristSolver(geom)      # 펜이 정한 자세 -> 손목 각 (지연 전, 한계/속도 깎기용)
        self.solver = WristSolver(geom)          # 지연 뒤 자세 -> 손목에 줄 각
        self.rate = WristRate()
        self.roll = RollShare(split)
        self.enabled = False
        self.clutch = False                      # 지금 추종 중 (button 모드에서는 시작 버튼 뒤 계속 True)
        self.front_prev = False
        self.t_toggle = -math.inf                # 마지막으로 앞 버튼이 시작/종료를 바꾼 시각
        self.quit = False                        # 앞 버튼 두 번째 = 종료 요청
        self.need_align = False                  # 켠 뒤 거치대 방향 맞춤을 아직 안 했다
        self.aligning = False                    # 켤 때 거치대 방향 맞추는 중 (FR3 고정, 손목만)
        self.t_align0 = 0.0
        self.align_dur = 0.0
        self.W_align0: Rot | None = None         # 맞추기 시작한 집게 자세
        self.W_dock_to: Rot | None = None        # 거치대 방향을 보는 집게 자세 (손목 한계 안)
        self.align_resid = float("nan")          # 손목 한계 때문에 못 맞춘 차이 [도]
        self.W_ref: Rot | None = None            # 기준 집게 자세 (거치대 방향으로 맞춘 것)
        self.R_dock: np.ndarray | None = None    # 기준 펜 자세 (켤 때 거치대에서 잰 것, 롤 포함)
        self.dock_src = ""
        self.ref_world = False                   # 거치대 기준이면 회전을 공간(Touch -> 베이스) 축으로 옮긴다
        self.ramping = False                     # 누른 뒤 팁이 펜 자세로 천천히 가는 중
        self.t_ramp0 = 0.0
        self.ramp_dur = 0.0
        self.W_ramp0: Rot | None = None
        self.off_frozen = np.zeros(3)            # 그동안 쓰는 (FR3 팁 -> 제어점) - 레버 보정 안 함
        self.trip = ""                           # 안전 정지 이유 (켜면 지워진다)
        self.source = "pen"                      # 집게 목표를 누가 주나: "pen" (Touch) / "ext" (바깥 프로그램)
        self.src_changed = False                 # 바뀐 직후 한 틱: 추종을 끊고 그 자리에서 새로 시작한다
        self.ext_p: np.ndarray | None = None     # 외부 목표를 속도 상한으로 따라간 집게 끝 (= 제어점 목표)
        self.ext_W: Rot | None = None            # 같은 뜻, 집게 자세
        self.ext_note = ""                       # 외부 목표를 받지 않는 이유 (표시 / 상태 블록)
        self.home_p: np.ndarray | None = None    # 처음 켠 순간의 FR3 팁 자리 (복구할 곳)
        self.home_q: dict | None = None          # 그때 손목 각 {Roll, Pitch, Yaw, Grip}
        self.restoring = False                   # 복구하는 중
        self.restored = False                    # 복구가 끝났다 (다시 켜면 지워진다)
        self.W0: Rot | None = None               # 묶은 순간의 집게 세계 자세
        self.W_pen: Rot | None = None            # 펜이 정한 집게 세계 자세 (깎기 전)
        self.W_des: Rot | None = None            # 집게 목표 = 손목이 낼 수 있게 깎은 것 (지연 전). FR3 레버 보상도 이것
        self.W_cmd: Rot | None = None            # 손목에 줄 집게 세계 자세 (지연 후)
        self.R_tip0 = np.eye(3)                  # 묶은 순간의 FR3 팁 자세 (피벗 표시용)
        self.pen0 = np.eye(3)
        self.anchor_touch = np.zeros(3)
        self.anchor_cp = np.zeros(3)             # 묶은 순간의 제어점
        self.a_map = np.eye(3)
        self.p_cp: np.ndarray | None = None      # 제어점 목표 (펜이 정한 것)
        self.p_cmd: np.ndarray | None = None     # FR3 에 보낸 팁 목표
        self.p_hold: np.ndarray | None = None    # 추종 안 할 때 붙잡는 팁 자리 (한 번 잡고 고정 - 자세 최적화로 밀려도 되돌린다)
        self.n_ticks = 0                         # 시작 뒤 틱 수 (처음 ROLL_ANCHOR_TICKS 동안 FR3 롤 기준을 새로 잡게 한다)
        self.grip = 0.0
        self.wrist_out: dict | None = None       # 마지막 손목 명령
        self.j7_ref: float | None = None         # 처음 받은 J7 (케이블 상한 기준)
        self.t_prev: float | None = None
        self.v_cmd = 0.0                         # FR3 팁 명령 속도 (거른 값) [m/s]
        self.p_cp_last: np.ndarray | None = None # 펜 추종 중 직전 틱의 제어점 목표 (pen_v_max 용)
        self.slip = 0.0                          # pen_v_max 가 버린 펜 이동의 누적 [m]
        self.margin_ref: float | None = None     # 추종을 시작한 순간의 FR3 관절 여유 [rad]
        self.jaw_load = 0.0                      # Jaw 모터 두 개 부하 중 큰 값 (창이 매 틱 넣는다). grip_hold_load 용
        self.grip_contact = False                # 닫다가 물체에 닿았다 (뒤 버튼을 누르면 풀린다)
        self.pen_prev: np.ndarray | None = None
        self.v_pen = 0.0                         # 펜 속도 (거른 값) [m/s]
        # 구멍
        self.p_tip_start: np.ndarray | None = None
        self.p_rcm: np.ndarray | None = None
        self.rcm_src = ""
        self.u_start: np.ndarray | None = None   # 시작 셰프트 축 (구멍 -> 팁)
        self.depth_start = float("nan")
        # 깊이 하한: 시작 깊이에서 retreat_max 까지만 뺀다 (시작 깊이를 알면 _trocar 에서 정한다).
        # 참고: Pitch 관절(가장 뒤 손목 관절)은 FR3 팁보다 -tip_to_pitch 만큼 뒤 -> 관 끝과의 거리 표시용
        self.depth_min = split.depth_min if split.depth_min is not None else float("nan")
        self.cannula_floor = split.cannula - geom.tip_to_pitch   # 이보다 얕으면 Pitch 관절이 관 안

    # -- 켜기 / 끄기 (창의 [펜 제어 켜기]) --
    def enable(self, wrist_q: dict) -> None:
        """wrist_q = 손목의 지금 목표 {Roll, Pitch, Yaw, Grip}. 여기서 이어간다."""
        self.enabled = True
        self.trip = ""
        self.restored = False
        if self.home_q is None:                  # 처음 켤 때의 손목 각 = 복구할 각 (팁 자리는 다음 step 에서 잡는다)
            self.home_q = {a: float(wrist_q[a]) for a in AXES}
        self.grip = max(GRIP_MIN, min(GRIP_USER_MAX, wrist_q["Grip"]))
        self.solver.reset(wrist_q)
        self.ref_solver.reset(wrist_q)
        self.rate.reset(wrist_q)
        self.wrist_out = {a: wrist_q[a] for a in AXES}
        self.need_align = (self.split.follow == "button" and self.split.align_start
                           and self.source == "pen")   # 외부 목표는 지금 자세에서 이어간다 (거치대 맞춤 없음)
        self.W_ref, self.R_dock, self.aligning, self.ramping = None, None, False, False
        # 롤 누적각은 지우지 않는다: FR3 롤 기준을 계속 쥐고 있어서, 0 으로 되돌리면 그만큼 거꾸로 돈다

    def disable(self) -> None:
        self.enabled = False                     # 다음 step 에서 추종을 끊고 그 자리에 선다

    def restore(self) -> bool:
        """복구 시작. 기억해 둔 자리가 없으면 (한 번도 켠 적 없음) False."""
        if self.home_p is None or self.home_q is None:
            return False
        self.restoring = True
        self.restored = False
        return True

    def set_source(self, source: str) -> None:
        """집게 목표를 주는 쪽을 바꾼다. 따라가던 중이면 다음 step 에서 그 자리에 서고 새로 시작한다
        (pen: 앞 버튼을 눌러 새 원점, ext: 목표가 가까이 오면 넘겨받는다)."""
        if source not in ("pen", "ext"):
            raise ValueError(f"source 는 pen / ext 여야 합니다 (받은 값 {source!r})")
        if source != self.source:
            self.source = source
            self.src_changed = True
            self.ext_note = ""

    # -- 구멍 --
    def _trocar(self, fr3: Fr3State) -> None:
        """구멍 위치와 시작 셰프트 축. 제어기 trocar_pose 가 오면 그걸 쓴다."""
        if self.p_tip_start is None:
            self.p_tip_start = fr3.p.copy()
            R0 = fr3.R
            self.p_rcm = fr3.p + self.split.trocar_depth * R0[:, 2]        # 팁 z = 플랜지 쪽
            self.rcm_src = f"추정 (시작 팁 + {self.split.trocar_depth * 100:.1f} cm)"
        if fr3.trocar is not None and self.rcm_src != "trocar_pose":
            self.p_rcm = np.asarray(fr3.trocar, dtype=float).copy()
            self.rcm_src = "trocar_pose"
        r = self.p_tip_start - self.p_rcm
        self.depth_start = float(np.linalg.norm(r))
        self.u_start = r / max(1e-9, self.depth_start)
        if self.split.depth_min is None:
            self.depth_min = self.depth_start - self.split.retreat_max

    def _guard(self, p: np.ndarray) -> tuple[np.ndarray, float, float, bool, str]:
        """FR3 팁 명령을 구멍 기준 원뿔 + 깊이 안으로. (자른 명령, 요청 피벗 각, 요청 깊이, 잘렸나, 크게 넘은 이유)."""
        s = self.split
        r = p - self.p_rcm
        depth = float(np.linalg.norm(r))
        u = r / max(1e-9, depth)
        ang = math.degrees(math.acos(max(-1.0, min(1.0, float(u @ self.u_start)))))
        gross = ""
        if ang > s.pivot_max + s.stop_over_pivot:
            gross = f"피벗 요청 {ang:.0f}도 (한계 {s.pivot_max:g})"
        elif depth < self.depth_min - s.stop_over_depth or depth > s.depth_max + s.stop_over_depth:
            gross = f"깊이 요청 {depth * 100:.1f} cm (한계 {self.depth_min * 100:.1f}~{s.depth_max * 100:g})"
        limited = False
        if ang > s.pivot_max:
            axis = np.cross(self.u_start, u)
            n = float(np.linalg.norm(axis))
            if n > 1e-9:
                u = Rot.from_rotvec(axis / n * math.radians(s.pivot_max)).m @ self.u_start
            limited = True
        dc = max(self.depth_min, min(s.depth_max, depth))
        limited |= dc != depth
        return self.p_rcm + u * dc, ang, depth, limited, gross

    # -- 한 틱 --
    def step(self, now: float, pen_pos: np.ndarray, pen_rot: np.ndarray, front: bool, back: bool,
             fr3: Fr3State, wrist_q: dict, wrist_speed: float = fe.FOLLOW_STEP_S,
             pen_age: float = 0.0, ext: ExtTarget | None = None) -> Command:
        """wrist_q = 손목 창의 지금 목표, wrist_speed = 창 궤적 속도 상한 [step/s], pen_age = 펜 데이터 나이 [s],
        ext = 바깥 프로그램의 집게 끝 목표 (source "ext" 일 때만 쓴다)."""
        s = self.split
        dt = 0.0 if self.t_prev is None else max(0.0, min(0.1, now - self.t_prev))
        self.t_prev = now
        R_tip = fr3.R
        fresh = fr3.age <= self.tip_stale
        if fr3.j7 is not None and self.j7_ref is None:
            self.j7_ref = fr3.j7
        self._trocar(fr3)

        # 펜 속도 / 튐
        jump = 0.0
        if self.pen_prev is not None and dt > 0.0:
            jump = float(np.linalg.norm(pen_pos - self.pen_prev))
            self.v_pen += min(1.0, dt / 0.02) * (jump / dt - self.v_pen)
        self.pen_prev = np.array(pen_pos, dtype=float).copy()

        # 추종 시작 / 끝
        edge = bool(front) and not self.front_prev
        self.front_prev = bool(front)
        if self.enabled and self.home_p is None and fresh:      # 처음 켠 순간의 팁 자리 (복구할 곳)
            self.home_p = (self.p_cmd if self.p_cmd is not None else fr3.p).copy()
        if self.restoring and (not self.enabled or self.home_p is None):
            self.restoring = False
        if self.src_changed:                     # 주는 쪽이 바뀌었다: 그 자리에 서고 새로 시작한다
            self.src_changed = False
            self.aligning = self.need_align = False
            if self.clutch:
                self._release(now)
                self.clutch = False
        use_ext = self.source == "ext"
        if self.restoring:                       # 복구 중: 펜도 외부 목표도 보지 않는다. 앞 버튼 = 작업자 정지
            pressed = False
            if edge:
                self.trip = "작업자 정지 (복구 중 앞 버튼)"
                self.enabled = False
                self.restoring = False
        elif use_ext:
            pressed = self._ext_wanted(edge, ext, fr3, wrist_q)
        elif s.follow == "hold":
            pressed = bool(front) and self.enabled
        elif not self.enabled:
            pressed = False
        elif edge and now - self.t_toggle >= TOGGLE_MIN_S:
            # 앞 버튼 한 번 = 시작, 다시 한 번 = 종료 (Ctrl-C 와 같다: 그 자리에 서고 노드가 복귀 후 끝낸다)
            if self.clutch:
                self.quit = True
                self.enabled = False
                pressed = False
            else:
                if self.aligning:                # 맞추는 중에 누르면 그 자리까지를 기준으로 삼고 시작
                    self.aligning = False
                    self.W_ref = self.W_des
                pressed = True
            self.t_toggle = now
        else:
            pressed = self.clutch
        if pressed and not self.clutch and use_ext:
            self._engage_ext(now, fr3, wrist_q)
        elif pressed and not self.clutch:
            self.v_pen = 0.0
            self._engage(now, pen_pos, pen_rot, fr3, wrist_q)
        elif not pressed and self.clutch:
            self._release(now)
        self.clutch = pressed

        # Grip: 뒤 버튼 누르는 동안 열리고, 놓으면 GRIP_CLOSED 로 닫힌다
        if self.enabled:
            g_hi = min(GRIP_MAX, GRIP_USER_MAX)
            if self.restoring:                   # 복구 중: 처음 켤 때의 Grip 으로
                target, step = max(GRIP_MIN, min(g_hi, self.home_q["Grip"])), s.restore_w * dt
            elif use_ext:                        # 외부 목표: 따라가는 동안만 목표의 Grip 으로, 아니면 그대로
                target = max(GRIP_MIN, min(g_hi, ext.grip)) if self.clutch and ext is not None else self.grip
                step = s.ext_grip_rate * dt
            else:
                target = g_hi if back else GRIP_CLOSED
                step = GRIP_RATE * dt
                if back:
                    self.grip_contact = False
                elif s.grip_hold_load > 0.0:
                    if self.jaw_load >= s.grip_hold_load:
                        self.grip_contact = True
                    if self.grip_contact:
                        if self.jaw_load >= s.grip_hold_load + s.grip_hold_band:
                            target, step = g_hi, s.grip_ease_rate * dt       # 너무 세게 물었다: 천천히 푼다
                        elif self.jaw_load >= s.grip_hold_load:
                            target = max(target, self.grip)                  # 물었다: 더 닫지 않는다
                        else:
                            step = s.grip_slow_rate * dt                     # 닿은 뒤로는 천천히만 닫는다
            self.grip += max(-step, min(step, target - self.grip))
            self.grip = max(GRIP_MIN, min(g_hi, self.grip))
        else:
            self.W_des = self.W_pen = None       # 꺼져 있으면 손목은 관절 그대로 (보상도 안 함)

        # 켤 때 거치대 방향 맞춤: FR3 는 p_hold 에 그대로 (아래 else 가지), 손목만 돌려 팁이 거치대 펜 방향을 보게.
        if not self.enabled:
            self.aligning = self.need_align = False
        if self.need_align and not self.clutch and fresh:
            self._dock_begin(now, pen_rot, fr3, wrist_q)
        if self.aligning:
            u = min(1.0, (now - self.t_align0) / max(1e-3, self.align_dur))
            u = u * u * (3.0 - 2.0 * u)
            self.W_des = self.W_pen = (self.W_dock_to if u >= 1.0 else self.W_align0 * Rot.from_rotvec(
                u * (self.W_align0.inv() * self.W_dock_to).as_rotvec()))
            if now - self.t_align0 >= self.align_dur + s.align_settle:
                self.aligning = False                       # 다 맞췄다 -> 이 자세로 버튼을 기다린다
                self.W_ref = self.W_dock_to

        # 기준: 펜 -> 집게 목표. 자세는 손목이 낼 수 있는 만큼(한계, 속도)으로 먼저 깎는다
        p_prev = self.p_cmd
        req_raw, over, limited = None, [], False
        ang_req, depth_req, ws_limited, gross = float("nan"), float("nan"), False, ""
        if self.clutch and use_ext:
            # 외부 목표: 넘겨받은 자리에서 목표 쪽으로 속도 상한 안에서만 간다. 그 뒤는 펜과 같다.
            if ext is not None and ext.age <= s.ext_stale:      # 끊겼으면 가던 자리에 둔다 (아래에서 정지)
                dp = np.asarray(ext.p, dtype=float) - self.ext_p
                n_dp, lim = float(np.linalg.norm(dp)), s.ext_v_max * dt
                self.ext_p = self.ext_p + (dp if n_dp <= lim else dp * (lim / n_dp))
                rv = (self.ext_W.inv() * Rot.from_matrix(ext.W)).as_rotvec()
                a_rv, lim = float(np.linalg.norm(rv)), math.radians(s.ext_w_max) * dt
                self.ext_W = Rot.from_matrix(
                    (self.ext_W * Rot.from_rotvec(rv if a_rv <= lim else rv * (lim / a_rv))).m)
            self.W_pen = self.ext_W
            req_raw, q_ref, over = self.ref_solver.solve(self.W_pen, R_tip, self.grip)
            q_ref, limited = self.rate.step(q_ref, dt, s.rate_margin * wrist_speed)
            self.W_des = self.geom.jaw(R_tip, q_ref)
            self.p_cp = self.ext_p.copy()
            p_want = self.p_cp - self.geom.offset(self.W_des, R_tip, 1.0)    # 목표는 늘 집게 끝 (λ=1)
            self.p_cmd, ang_req, depth_req, ws_limited, gross = self._guard(p_want)
            self.p_hold = None
        elif self.clutch:
            if self.ref_world:
                # 거치대 기준: 펜이 거치대 자세에서 Touch 좌표계로 돈 회전을 같은 대응으로 베이스 축 회전으로 옮겨
                # 기준 자세에 곱한다 (펜을 수평으로 돌리면 팁도 베이스 수직축 둘레로). 팁과 펜의 몸통 롤이 달라도 맞다.
                d_rot = np.asarray(pen_rot) @ self.pen0.T
                W_follow = Rot.from_matrix(BASE_MAP @ d_rot @ BASE_MAP.T) * self.W0
            else:
                rel = fe.PEN_TO_TIP * Rot(self.pen0.T @ pen_rot) * fe.PEN_TO_TIP.inv()
                if fe.ANGLE_GAIN != 1.0:
                    rel = Rot.from_rotvec(rel.as_rotvec() * fe.ANGLE_GAIN)
                W_follow = self.W0 * rel
            u = 1.0
            if self.ramping:                     # 누른 뒤: 지금 팁 자세 -> 펜이 정한 자세 로 천천히
                u = min(1.0, (now - self.t_ramp0) / max(1e-3, self.ramp_dur))
                u = u * u * (3.0 - 2.0 * u)
                W_follow = self.W_ramp0 * Rot.from_rotvec(u * (self.W_ramp0.inv() * W_follow).as_rotvec())
            self.W_pen = W_follow
            req_raw, q_ref, over = self.ref_solver.solve(self.W_pen, R_tip, self.grip)
            q_ref, limited = self.rate.step(q_ref, dt, s.rate_margin * wrist_speed)
            self.W_des = self.geom.jaw(R_tip, q_ref)
            d = np.asarray(pen_pos, dtype=float) - self.anchor_touch
            if s.insert_flip and self.map_frame != "device":   # 펜 축(묶은 순간) 방향 성분만 뒤집는다
                ax = self.pen0[:, 2]
                d = d - 2.0 * float(d @ ax) * ax
            self.p_cp = self.anchor_cp + self.scale * (self.a_map @ d)
            if s.pen_v_max > 0.0 and self.p_cp_last is not None and dt > 0.0:
                step_cp = self.p_cp - self.p_cp_last
                n_cp, lim = float(np.linalg.norm(step_cp)), s.pen_v_max * dt
                if n_cp > lim:                   # 속도 상한: 넘는 몫은 버린다 (원점을 옮겨서 나중에 따라가지 않게)
                    cut = step_cp * (1.0 - lim / n_cp)
                    self.anchor_cp = self.anchor_cp - cut
                    self.p_cp = self.p_cp - cut
                    self.slip += float(np.linalg.norm(cut))
            # 제어점 목표에서 (FR3 팁 -> 제어점) 을 뺀다. 오프셋은 지연 전 자세로: FR3 가 이 명령을
            # 자기 지연만큼 늦게 따라가고, 손목도 같은 만큼 늦게 그 자세에 가므로 끝점이 맞는다.
            off = self.geom.offset(self.W_des, R_tip, s.rot_center)
            if self.ramping:
                if u >= 1.0:                     # 다 갔다: 레버 보정을 다시 켜되 FR3 명령이 안 튀게 원점을 옮긴다
                    self.ramping = False
                    shift = off - self.off_frozen
                    self.anchor_cp = self.anchor_cp + shift
                    self.p_cp = self.p_cp + shift
                else:
                    off = self.off_frozen        # 손목이 크게 도는 동안 FR3 는 손 위치만 따라간다
            self.p_cp_last = self.p_cp.copy()
            p_want = self.p_cp - off
            self.p_cmd, ang_req, depth_req, ws_limited, gross = self._guard(p_want)
            self.p_hold = None                   # 추종이 끝나면 그때 실제 자리를 새로 잡는다 (옛 자리로 돌아가지 않게)
        else:
            # 추종 안 하면 팁이 그때 있던 자리에 선다. 매 틱 실측을 다시 목표로 삼으면 제어기의 자세 최적화
            # (널스페이스) 로 밀린 만큼이 그대로 굳어서 기구가 조금씩 흘러간다 (2026-11-09 실기: 4 초에 3.7 mm).
            self.p_cp = None
            if self.p_hold is None:
                self.p_hold = fr3.p.copy()
            if self.restoring:                   # 붙잡은 자리를 처음 켠 자리 쪽으로 직선으로 옮긴다 (구멍 한계 안에서)
                d_home = self.home_p - self.p_hold
                n_home, lim = float(np.linalg.norm(d_home)), s.restore_v * dt
                self.p_hold = self.p_hold + (d_home if n_home <= lim else d_home * (lim / n_home))
                self.p_hold = self._guard(self.p_hold)[0]
                self.W_des = self.W_pen = None   # 손목은 아래에서 각으로 직접 되돌린다 (자세 보상 없음)
            self.p_cmd = self.p_hold.copy()
        if p_prev is not None and dt > 0.0:
            v = float(np.linalg.norm(self.p_cmd - p_prev)) / dt
            self.v_cmd += min(1.0, dt / 0.1) * (v - self.v_cmd)

        # FR3 의 실측 팁 속도 감시: 켜져 있으면 추종 / 복구 / 방향 맞춤을 가리지 않고 끊는다 (손목도 선다)
        guard = ""
        if fr3.speed_stop:
            guard = "FR3 팁 속도 감시 정지 - 팔을 다시 세우고 FR3 제어기를 다시 켜야 풀린다"
        elif s.require_speed_guard and fr3.speed_stop is None:
            guard = "FR3 팁 속도 감시 상태가 안 들어옴 (감시가 없는 FR3 제어기이거나 posture 끊김)"
        if guard and self.enabled:
            self.trip = guard
            self.enabled = self.aligning = self.restoring = False
            if self.clutch:
                self._release(now)
                self.clutch = False
            self.p_hold = fr3.p.copy()
            self.p_cmd = self.p_hold.copy()
            self.W_des = self.W_pen = None

        # 안전 정지: 크게 넘으면 추종을 끊는다 (이번 틱부터 그 자리에 선다)
        if self.aligning:
            why = f"tip_pose 끊김 ({fr3.age:.2f} 초)" if not fresh else ""
            if why:
                self.trip = "방향 맞추는 중 " + why
                self.enabled = False
                self.aligning = False
                self.W_des = self.W_pen = None
        if self.restoring:
            why = ""
            if not fresh:
                why = f"tip_pose 끊김 ({fr3.age:.2f} 초)"
            elif p_prev is not None and float(np.linalg.norm(p_prev - fr3.p)) > s.stop_fr3_err:
                why = f"FR3 가 명령을 못 따라감 ({np.linalg.norm(p_prev - fr3.p) * 1e3:.0f} mm)"
            elif fr3.governor is not None and fr3.governor < s.stop_governor:
                why = f"FR3 관절 한계 governor {fr3.governor:.2f}"
            if why:
                self.trip = "복구 중 " + why
                self.enabled = False
                self.restoring = False
                self.p_hold = fr3.p.copy()
                self.p_cmd = self.p_hold.copy()
        if self.clutch:
            why = ""
            if use_ext and (ext is None or ext.age > s.ext_stale):
                why = "외부 목표 끊김" + ("" if ext is None else f" ({ext.age:.2f} 초)")
            elif not use_ext and pen_age > s.stop_pen_stale:
                why = f"펜 데이터 끊김 ({pen_age:.2f} 초)"
            elif not use_ext and jump > s.stop_pen_jump:
                why = f"펜이 한 틱에 {jump * 1e3:.0f} mm 튐"
            elif not use_ext and self.v_pen > s.stop_pen_speed:
                why = f"펜 속도 {self.v_pen:.2f} m/s"
            elif not fresh:
                why = f"tip_pose 끊김 ({fr3.age:.2f} 초)"
            elif float(np.linalg.norm(p_prev - fr3.p)) > s.stop_fr3_err if p_prev is not None else False:
                why = f"FR3 가 명령을 못 따라감 ({np.linalg.norm(p_prev - fr3.p) * 1e3:.0f} mm)"
            elif gross:
                why = gross
            elif fr3.governor is not None and fr3.governor < s.stop_governor:
                why = f"FR3 관절 한계 governor {fr3.governor:.2f}"
            elif (not use_ext and s.stop_margin > 0.0 and fr3.margin is not None and fr3.margin < s.stop_margin
                  and (self.margin_ref is None or fr3.margin < self.margin_ref - 0.03)):
                why = f"FR3 관절 여유 {fr3.margin:.2f} rad (하한 {s.stop_margin:g}) - 온 방향으로 되돌아갈 것"
            if why:
                self.trip = why
                self.enabled = False
                self._release(now)
                self.clutch = False
                self.p_hold = fr3.p.copy()
                self.p_cmd = self.p_hold.copy()
                self.W_des = self.W_pen = None

        # 시간 맞춤 -> 손목. 피벗 보상은 지연시키지 않고, 손목이 늦는 만큼 FR3 자세를 앞당겨 본다
        self.W_cmd = None if self.W_des is None else self.lag.step(now, self.W_des)
        R_use = R_tip
        if fr3.w is not None and s.pivot_lead > 0.0:
            R_use = Rot.from_rotvec(np.asarray(fr3.w) * s.pivot_lead).m @ R_tip
        wrist, req = None, None
        if not self.enabled:
            state = f"안전 정지: {self.trip}" if self.trip else "꺼짐"
        else:
            hold = self.wrist_out or wrist_q
            if self.restoring:                   # 손목 각을 처음 켤 때의 각으로, 축마다 restore_w 이하로
                lim = s.restore_w * dt
                wrist = {a: hold[a] + max(-lim, min(lim, self.home_q[a] - hold[a])) for a in ("Roll", "Pitch", "Yaw")}
                self.solver.reset(wrist)
                self.ref_solver.reset(wrist)
                self.rate.reset(wrist)
                state = "복구 중 - 펜 제어를 처음 켜기 전 자리로 돌아갑니다 (앞 버튼 = 정지)"
            elif self.W_cmd is None:
                state = ("외부 목표 대기" + (f" - {self.ext_note}" if self.ext_note else "") if use_ext else
                         "시작 대기 - 앞 버튼을 누르면 그 순간부터 계속 추종" if s.follow == "button"
                         else "손목 관절 유지 (앞 버튼 대기)")
                wrist = {"Roll": hold["Roll"], "Pitch": hold["Pitch"], "Yaw": hold["Yaw"]}
            elif not fresh:
                state = f"tip_pose 끊김 ({fr3.age:.1f} 초) - 손목 정지"
                wrist = {"Roll": hold["Roll"], "Pitch": hold["Pitch"], "Yaw": hold["Yaw"]}
            else:
                state = ("켤 때 거치대 방향 맞추는 중 - FR3 고정, 손목만" if self.aligning else
                         "누른 뒤 팁이 펜 자세로 천천히 가는 중 (FR3 레버 보정 잠시 끔)" if self.ramping else
                         "외부 목표 추종 중" if self.clutch and use_ext else
                         "추종 중" if self.clutch else
                         "외부 목표 대기" + (f" - {self.ext_note}" if self.ext_note else "") if use_ext else
                         "거치대 방향 맞춤 완료 - 앞 버튼을 누르면 추종" if self.W_ref is not None else
                         "멈춤 - 앞 버튼을 누르면 그 순간을 새 원점으로 다시 추종" if s.follow == "button" else
                         "공간 자세 유지 중")
                req, wrist, _ = self.solver.solve(self.W_cmd, R_use, self.grip)
            wrist["Grip"] = self.grip
            self.wrist_out = dict(wrist)

        # 셰프트 롤 나눔 -> FR3 롤. 입력은 손목 Roll 요청 (한계 전 - 한계에 닿아도 FR3 가 넘겨받게)
        # FR3 롤 기준은 처음부터 계속 쥔다 (추종 안 할 때도 롤이 흘러가지 않게). 시작 직후 몇 틱은 놓아서
        # 제어기가 지금 롤에서 기준을 새로 잡게 한다 - 지난 실행이 남긴 누적각과 이번 0 의 차이만큼 돌지 않도록.
        self.n_ticks += 1
        psi = (req_raw or req or {}).get("Roll")
        block = ""
        if not s.roll_share:
            block = "꺼짐"
        elif not self.enabled:
            block = "펜 제어 꺼짐"
        elif not fresh:
            block = "tip_pose 끊김"
        elif self.aligning:
            block = "방향 맞추는 중"
        elif fr3.governor is not None and fr3.governor < s.governor_min:
            block = f"governor {fr3.governor:.2f} - 멈춤"
        if self.n_ticks <= ROLL_ANCHOR_TICKS:
            self.roll.reset()
            twist, hold_roll = 0.0, False
        elif self.restoring:                     # FR3 가 넘겨받은 롤 (누적각) 도 0 으로 천천히 되돌린다
            lim = math.radians(s.roll_rate) * dt
            self.roll.twist -= max(-lim, min(lim, self.roll.twist))
            self.roll.rate, self.roll.why = 0.0, "복구 중"
            twist, hold_roll = self.roll.twist, True
            done_w = all(abs(self.home_q[a] - wrist[a]) < 0.05 for a in ("Roll", "Pitch", "Yaw")) \
                and abs(self.grip - max(GRIP_MIN, min(GRIP_USER_MAX, self.home_q["Grip"]))) < 0.05
            if (done_w and abs(self.roll.twist) < 1e-4 and float(np.linalg.norm(self.home_p - self.p_hold)) < 1e-5
                    and float(np.linalg.norm(self.home_p - fr3.p)) < 0.002):
                self.restoring = False           # 다 돌아왔다: 꺼진다 (펜 제어를 켜기 전 상태)
                self.restored = True
                self.enabled = False
        else:
            twist, hold_roll = self.roll.step(dt, psi, fr3.j7, self.j7_ref, block), True

        tip_depth = float(np.linalg.norm(fr3.p - self.p_rcm))
        tip_ang = math.degrees(math.acos(max(-1.0, min(1.0, float(
            (fr3.p - self.p_rcm) @ self.u_start) / max(1e-9, tip_depth)))))
        info = {
            "state": state, "trip": self.trip, "quit": self.quit, "aligning": self.aligning,
            "ramping": self.ramping, "align_resid": self.align_resid, "dock_src": self.dock_src, "req": req, "req_raw": req_raw, "over": over,
            "rate_limited": limited, "p_cp": self.p_cp,
            "pivot_deg": math.degrees(float(np.linalg.norm(Rot(R_tip.T @ self.R_tip0).as_rotvec()))),
            "roll_rate": self.roll.rate, "roll_why": self.roll.why,
            "j7_moved": None if fr3.j7 is None or self.j7_ref is None else fr3.j7 - self.j7_ref,
            "fr3_err": float(np.linalg.norm(self.p_cmd - fr3.p)), "v_cmd": self.v_cmd, "v_pen": self.v_pen,
            "ws_limited": ws_limited, "pivot_req": ang_req, "depth_req": depth_req,
            "tip_depth": tip_depth, "tip_pivot": tip_ang, "depth_start": self.depth_start, "rcm_src": self.rcm_src,
            "source": self.source, "ext_note": self.ext_note,
            "restoring": self.restoring, "restored": self.restored, "has_home": self.home_p is not None,
        }
        return Command(self.p_cmd.copy(), twist, hold_roll, wrist, self.clutch, info)

    def _dock_begin(self, now: float, pen_rot, fr3: Fr3State, wrist_q: dict) -> None:
        """켤 때: 기준 펜 자세를 잡고 (거치대에 꽂혀 있으면 그 자세, 롤 포함), 손목만으로 팁이 거치대 펜 방향을 보게
        가장 짧은 회전으로 맞추기 시작한다. FR3 는 추종 안 하는 상태라 그 자리를 붙잡는다."""
        self.need_align = False
        pen_rot = np.asarray(pen_rot, dtype=float)
        if math.degrees(math.acos(max(-1.0, min(1.0, float(-pen_rot[:, 2] @ DOCK_DIR))))) <= DOCK_TOL_DEG:
            self.R_dock, self.dock_src = pen_rot.copy(), "켤 때 거치대에서 잰 자세"
        else:                                    # 이미 뽑혀 있다: 방향은 거치대 값, 롤은 펜 x 축 = Touch 오른쪽 쪽
            z = -DOCK_DIR
            x = np.array([1.0, 0.0, 0.0]) - z * z[0]
            x /= np.linalg.norm(x)
            self.R_dock, self.dock_src = np.column_stack([x, np.cross(z, x), z]), "표준 (켤 때 펜이 거치대 밖)"
        q = self.wrist_out or wrist_q
        self.W_align0 = self.geom.jaw(fr3.R, q)
        j_dir = -self.W_align0.m[:, 2]
        p_dir = -(BASE_MAP @ self.R_dock[:, 2])
        open_ax = {"y": np.array([0.0, 1.0, 0.0]), "z": np.array([0.0, 0.0, 1.0])}.get(self.split.dock_open)
        z_j = -p_dir / np.linalg.norm(p_dir)
        x_j = None
        if open_ax is not None:
            # 집게는 Yaw 핀(집게 y 축) 둘레로 벌어진다 -> 벌어지는 방향 = 집게 x 축. 이걸 베이스 축에 맞춘다.
            x_j = open_ax - z_j * float(open_ax @ z_j)
            if float(np.linalg.norm(x_j)) < 1e-3:
                x_j = None                       # 가리키는 방향이 그 축과 나란하면 롤은 그대로
            else:
                x_j /= np.linalg.norm(x_j)
                if float(x_j @ self.W_align0.m[:, 0]) < 0.0:
                    x_j = -x_j                   # +/- 중 지금 롤에서 덜 도는 쪽 (벌어지는 방향은 같다)
        if x_j is not None:
            W_goal = Rot.from_matrix(np.column_stack([x_j, np.cross(z_j, x_j), z_j]))
        else:
            ax = np.cross(j_dir, p_dir)
            sn = float(np.linalg.norm(ax))
            swing = Rot.from_rotvec(ax / sn * math.atan2(sn, float(j_dir @ p_dir))) if sn > 1e-9 else Rot.identity()
            W_goal = Rot.from_matrix((swing * self.W_align0).m)
        self.ref_solver.reset(q)
        _r, q_to, _o = self.ref_solver.solve(W_goal, fr3.R, self.grip)       # 손목 한계 안으로 자른 것
        self.W_dock_to = self.geom.jaw(fr3.R, q_to)
        self.align_resid = math.degrees(float(np.linalg.norm((self.W_dock_to.inv() * W_goal).as_rotvec())))
        turn = math.degrees(float(np.linalg.norm((self.W_align0.inv() * self.W_dock_to).as_rotvec())))
        self.align_dur = max(self.split.align_time, turn / max(1e-3, self.split.align_rate))
        self.lag.reset(self.W_align0, now)
        self.t_align0 = now
        self.aligning = True
        self.trip = ""

    def _engage(self, now: float, pen_pos, pen_rot, fr3: Fr3State, wrist_q: dict) -> None:
        """묶기: 이 순간의 펜 위치/자세 = 이 순간의 집게 끝 위치/자세 (둘 다 원점). FR3 앵커는
        (touch_teleop 처럼) 실측이 아니라 직전 명령 위에. 집게 자세는 손목의 지금 목표에서 이어간다."""
        q = self.wrist_out or wrist_q
        W_now = self.geom.jaw(fr3.R, q)
        self.R_tip0 = fr3.R.copy()
        self.anchor_touch = np.array(pen_pos, dtype=float).copy()
        base = (self.p_cmd if self.p_cmd is not None else fr3.p).copy()
        self.off_frozen = self.geom.offset(W_now, fr3.R, self.split.rot_center)
        self.anchor_cp = base + self.off_frozen
        self.margin_ref = fr3.margin             # 묶은 순간의 FR3 관절 여유 (stop_margin 용)
        self.p_cp_last = None                    # 속도 상한 (pen_v_max) 의 직전 제어점: 묶을 때마다 새로
        if self.split.follow_ref == "dock" and self.W_ref is not None and self.R_dock is not None:
            # 방향 기준 = 거치대: 펜이 거치대 자세에서 (공간에서) 돈 만큼 팁도 기준 자세에서 돈다
            self.W0, self.pen0, self.ref_world = self.W_ref, self.R_dock.copy(), True
            d_rot = np.asarray(pen_rot, dtype=float) @ self.pen0.T
            target = Rot.from_matrix(BASE_MAP @ d_rot @ BASE_MAP.T) * self.W0
        else:
            self.W0, self.pen0, self.ref_world = W_now, np.array(pen_rot, dtype=float).copy(), False
            target = self.W0 * Rot(self.pen0.T @ np.asarray(pen_rot, dtype=float))
        turn = math.degrees(float(np.linalg.norm((W_now.inv() * target).as_rotvec())))
        self.ramping = turn > 0.5
        self.W_ramp0, self.t_ramp0 = W_now, now
        self.ramp_dur = max(self.split.ramp_min, turn / max(1e-3, self.split.align_rate))
        if self.map_frame == "base":             # 베이스(지면) 고정: 엔드이펙터 자세와 무관
            self.a_map = BASE_MAP.copy()
        elif self.map_frame == "device":         # 누른 순간 셰프트 기준 (이전 기본)
            self.a_map = device_map(fr3.R, self.split.map_roll)
        else:                                    # 예전: 펜 몸통 기준 (펜을 어떻게 쥐었는지에 따라 바뀐다)
            self.a_map = self.W0.m @ self.pen0.T if self.map_frame == "jaw" else fr3.R @ self.pen0.T
        self.W_des = self.W_pen = W_now
        self.ref_solver.reset(q)
        self.rate.reset(q)
        self.lag.reset(W_now, now)

    def _ext_wanted(self, edge: bool, ext: ExtTarget | None, fr3: Fr3State, wrist_q: dict) -> bool:
        """외부 목표를 따라갈 것인가. 따라가던 중 끊긴 것은 안전 정지 쪽에서 본다 (여기서는 계속 True)."""
        s = self.split
        if not self.enabled:
            return False
        if edge:                                 # 앞 버튼 = 작업자 정지 (종료가 아니라 그 자리에 선다)
            self.trip = "작업자 정지 (앞 버튼)"
            self.enabled = False
            return False
        if self.clutch:
            if ext is not None and not ext.active:
                self.ext_note = "바깥에서 놓음"
                return False
            return True
        if ext is None or not ext.active:
            self.ext_note = "목표 없음 (바깥 프로그램이 아직 몰지 않는다)"
            return False
        if ext.age > s.ext_stale:
            self.ext_note = f"목표가 {ext.age:.1f} 초 전 것"
            return False
        if fr3.age > self.tip_stale:
            self.ext_note = "tip_pose 끊김"
            return False
        q = self.wrist_out or wrist_q
        W_now = self.geom.jaw(fr3.R, q)
        base = self.p_cmd if self.p_cmd is not None else fr3.p
        p_now = base + self.geom.offset(W_now, fr3.R, 1.0)
        d_pos = float(np.linalg.norm(np.asarray(ext.p, dtype=float) - p_now))
        d_rot = math.degrees(float(np.linalg.norm((W_now.inv() * Rot.from_matrix(ext.W)).as_rotvec())))
        if d_pos > s.ext_engage_pos or d_rot > s.ext_engage_rot:
            self.ext_note = (f"목표가 지금 자리에서 {d_pos * 1e3:.0f} mm / {d_rot:.0f}도 떨어져 있어 받지 않음 "
                             f"(허용 {s.ext_engage_pos * 1e3:.0f} mm / {s.ext_engage_rot:.0f}도)")
            return False
        self.ext_note = ""
        return True

    def _engage_ext(self, now: float, fr3: Fr3State, wrist_q: dict) -> None:
        """외부 목표로 넘겨받기: 이 순간의 집게 끝 / 집게 자세에서 출발한다 (FR3 명령이 안 튄다)."""
        q = self.wrist_out or wrist_q
        W_now = self.geom.jaw(fr3.R, q)
        self.R_tip0 = fr3.R.copy()
        base = (self.p_cmd if self.p_cmd is not None else fr3.p).copy()
        self.ext_p = base + self.geom.offset(W_now, fr3.R, 1.0)
        self.ext_W = W_now
        self.ramping = False
        self.W_des = self.W_pen = W_now
        self.ref_solver.reset(q)
        self.rate.reset(q)
        self.lag.reset(W_now, now)

    def _release(self, now: float) -> None:
        """끊기: 손목도 지금 내고 있는 자세에서 선다 (지연 버퍼에 남은 움직임을 버린다 - FR3 와 같은 규칙)."""
        if self.W_des is not None and self.lag.R is not None:
            self.W_des = self.W_pen = self.lag.R
            self.lag.reset(self.W_des, now)
