# DaVinci-Endowrist-Control — 제어기

FR3 + da Vinci 엔도리스트(STS3215 서보 4 개) 를 움직이는 **제어기만** 모은 저장소. 연구 방향 기록, 모델(GR00T-H),
데이터셋 자료는 상위 저장소 `Rosota-4DoF-to-Endowrist` 의 `docs/`, `Gr00t-H/` 에 있다 (2026-11-23 에 나눴다).

| 층 | 어디 | 하는 일 |
|---|---|---|
| 손목 제어기 (엔도리스트) | 이 폴더: `new_axis_slider.py` `new_motor_slider.py` `new_axis_calib.py`, `arm_config.py` `arm_right.py` `arm_left.py`, `fr3_endowrist.py` | 서보 4 개 ↔ Roll / Pitch / Yaw / Grip, 캘리브레이션, 안전 차단. 값은 [CALIBRATION.md](CALIBRATION.md) |
| FR3 제어기 (RCM, 관절속도) | 별도 저장소 `~/Rosota-FR3-Control` (고치지 않는다). 여기에는 실행 설정만: `upper_control_v2/run_fr3_*_15cm.sh`, `config/laparo_joint_teleop_15cm.yaml` | 구멍(트로카) 을 지나며 팁 위치 + 셰프트 롤 |
| 상위 제어기 | [`upper_control_v2/`](upper_control_v2/README.md) (`upper_control/` = v1, 실기 확인본, 그대로 둔다) | 집게 목표 하나 → FR3(위치) + 손목(방향) 분담, 구멍 한계, 안전 정지. 목표는 **Touch 펜** 또는 **외부 프로그램(정책)** 이 준다 |

실행 (양팔, 구멍 15 cm) — 자세한 것은 [`upper_control_v2/README.md`](upper_control_v2/README.md)

```bash
~/Rosota-Simulator/touch_bridge --shm touch_bridge_right        # 펜 (왼팔: --shm touch_bridge)
upper_control_v2/run_fr3_both_15cm.sh                           # FR3 제어기 (한 팔: run_fr3_right_15cm.sh / _left_)
upper_control_v2/run_upper_right.sh                             # 상위 제어기, 팔마다 하나
upper_control_v2/run_upper_left.sh
```

팔은 `--arm right|left` (또는 `ENDOWRIST_ARM`) 로 고른다. 왼팔 (2026-11-23): 손목 보드 경로 / 원점 / Grip 은 `arm_left.py` 에 들어 있고, FR3 왼팔 블록의 팁 길이도 엔도리스트 값 (`ne_t_ee_z -0.265`) 으로 맞췄다.
**왼팔은 실제 로봇에서 아직 돌려 보지 않았다** — 처음 켜기 전에 볼 것은 [`upper_control_v2/README.md`](upper_control_v2/README.md) '왼팔'.

작업 기록: `PROGRESS_2026-11-02.md`, `PROGRESS_2026-11-04.md`, `upper_control*/PROGRESS_2026-11-09.md`,
`upper_control_v2/HANDOFF_2026-11-10.md`, [`PROGRESS_2026-11-23.md`](PROGRESS_2026-11-23.md) (외부 목표, 양팔, 고친 것).

아래는 처음 만든 슬라이더 설명이다 (일부 옛 값 — 최신 값은 CALIBRATION.md).

---

# si - 엔도리스트 4모터 슬라이더

STS3215 서보 4개로 구동하는 엔도리스트의 구동 확인용 슬라이더 두 개.
통신 설정(COM3, 1Mbps)과 안전 기준은 `5wire` 프로젝트에서 가져왔다.

| 파일 | 하는 일 |
|---|---|
| `new_motor_slider.py` | 모터 **하나씩** 각도 슬라이더. 행렬 측정용 |
| `new_axis_slider.py` | **Roll / Pitch / Yaw / Grip** 슬라이더. 행렬로 모터 4개를 자동 계산 |
| `new_for_fr3.py` | `new_axis_slider.py` 위에 **Touch X 펜 입력**을 얹은 것 (FR3 연동 준비). 펜 회전 -> 팁 자세, 펜 버튼 -> Grip |

> **최신 값은 [CALIBRATION.md](CALIBRATION.md) 를 볼 것.** 모터 ID 순서(1 Pitch, 2 셰프트,
> 3 왼쪽 Jaw, 4 오른쪽 Jaw), 원점, 행렬, 모터 한계는 캘리브레이션으로 바뀌었고, 아래 표와
> 행렬 설명은 일부 옛 값이다. `new_axis_calib.py` 는 캘리브레이션 도구다.

둘 다 파일 하나로 단독 실행되며, `pyserial` 과 `tkinter` 만 쓴다.

```
py -3 new_motor_slider.py
py -3 new_axis_slider.py
```

> COM3 은 한 번에 한 프로그램만 열 수 있다. 두 창을 동시에 켜거나 다른 시리얼
> 프로그램이 열려 있으면 "액세스가 거부되었습니다" 로 연결이 안 된다.

## 모터

| ID | 역할 |
|---|---|
| 1 | 셰프트 회전 (Roll) |
| 2 | Pitch |
| 3 | 오른쪽 Jaw |
| 4 | 왼쪽 Jaw |

모터 각도 **0° = 180° 정렬 자리 (step 2048)**. 범위는 -180 ~ +180° 이다
(+180° 는 step 4096 인데 서보 범위가 0~4095 라 4095 로 잘린다).

## new_motor_slider.py

ID 1~4 모터마다 -180 ~ +180° 슬라이더 하나. 슬라이더를 움직이면 그 모터가 그
각도로 간다. 숫자 칸에 값을 치고 Enter 도 된다. 실측 각도, 부하, 온도, 토크
상태가 표시된다.

- 토크는 **꺼진 채로 시작**한다 (와이어가 걸려 있어도 튀지 않게).
- **현재 자리에서 토크 ON** - 지금 자리를 목표로 먼저 쓰고 켠다. 슬라이더가 실측에 맞춰진다.
- **180도 정렬** - 전 모터를 0°(step 2048)로 천천히 보낸다 (200 step/s).
- **토크 OFF**

## new_axis_slider.py

축 4개를 슬라이더로 주면 행렬로 모터 4개 각도를 계산해 보낸다.
**연결이 없어도 열린다.** 그때는 계산된 모터 각도만 보여주는 시뮬 모드다.

| 축 | 범위 |
|---|---|
| Roll | -180 ~ 180° |
| Pitch | -70 ~ 70° |
| Yaw | -90 ~ 90° |
| Grip | 0 ~ 180° (0 = 닫힘) |

### 행렬

`모터 각도[도] = MATRIX x [Roll, Pitch, Yaw, Grip]`

```
모터1 (셰프트)     = -2/3  x Roll
모터2 (Pitch)      = -0.9  x Pitch
모터3 (오른쪽 Jaw) = Yaw + Grip/2 + JAW_COMP x Pitch
모터4 (왼쪽 Jaw)   = Yaw - Grip/2 + JAW_COMP x Pitch
JAW_COMP = -48/70  (= -0.686)
```

측정값 (실제 팁 각도 -> new_motor_slider 값):

| 모터 | 실제 | 슬라이더 |
|---|---|---|
| 1 | 오른쪽 180° | -120° |
| 2 | 위 70° | -63° |
| 3 | 오른쪽 90° | +90° |
| 4 | 왼쪽 90° | -90° |

- Yaw 는 3, 4번이 같은 방향·같은 양, Grip 은 서로 반대로 돈다.
- `JAW_COMP` 는 Pitch 할 때의 와이어 보간이다. Pitch 70° 일 때 모터 3, 4 가
  약 -48° 라는 **눈대중** 한 점이다. 선형인지 확인되지 않았다.
- **calibration 하면 파일 위쪽 `MATRIX` (와 `ROLL_RATIO`, `PITCH_RATIO`, `JAW_COMP`) 만 고치면 된다.**
- 부호 가정: 오른쪽 · 위 · 오른쪽 Jaw 의 오른쪽 회전이 +.

### 제한

- 두 Jaw 각도(`Yaw ± Grip/2`)는 각각 -90 ~ 90° 로 제한한다.
  Yaw 를 크게 주면 Grip 이 열릴 수 있는 폭이 줄고, 그 반대도 같다 (슬라이더 옆에 허용폭 표시).
- 모든 극단 조합에서 모터 각도 최대는 138° 로 ±180° 안이다.
  ±180° 를 넘는 목표는 보내지 않고 토크를 끈다.

### 움직임 (5wire v2 방식)

슬라이더는 **목표**만 정한다. 실제 값은 목표를 향해 직선으로 가고, 가장 많이 도는
모터가 속도 상한(기본 400 step/s, 창에서 조절, 최대 1000)을 넘지 않는다.
서보에는 전 모터 같은 설정(ACC 0, SPEED 1500)으로 4개를 한 패킷에 보내서
모터끼리의 비율이 가는 내내 유지된다.

### 버튼

- **현재 자리에서 토크 ON** - 지금 자리를 유지한 채 켠다. 궤적이 실측에서 출발하고 슬라이더가 맞춰진다.
- **전 축 0 (정렬)** - Roll/Pitch/Yaw/Grip 을 0 으로 -> 모터 전부 180° 정렬 자리.
  눈대중 행렬이라 와이어가 없거나 느슨할 때 쓸 것.
- **토크 OFF**

## 안전 (5wire 와 같은 기준)

| | 값 |
|---|---|
| 토크 상한 | 375 (0~1000) |
| 순간 부하 차단 | 300 초과 -> 전 모터 토크 OFF |
| 온도 차단 | 65°C 이상 -> 전 모터 토크 OFF |
| 켜기 | 지금 자리를 목표로 먼저 쓰고 토크 ON (튐 방지) |

한 모터에서 걸려도 **전 모터**를 끈다. 한 축만 끄면 나머지가 그 축을 끌고 간다.
`new_axis_slider.py` 는 4개 모터가 모두 응답해야 토크를 켠다.

## 아직 안 된 것

- 실제 모터에 연결해서 동작 확인을 하지 못했다 (계산, 범위 제한, 궤적 모양은 시뮬로 검증).
- 행렬은 눈대중 한 점씩이라 calibration 이 필요하다. 특히 `JAW_COMP` 의 선형성.
- 원점(step 2048)이 팁의 실제 중립 자세와 같은지는 확인하지 않았다.
- 5wire 의 부하 지속 차단(240 x 2초)은 넣지 않았다. 순간 차단만 있다.

## 참고용 파일

`center.py`, `set_id.py`, `sts3215.py` 는 5wire 에서 그대로 복사한 것이고,
`config.py`, `motion.py`, `calib.py`, `trajectory.py`, `worker.py` 는
5wire 구조를 4모터용으로 옮겨 본 초안이다. 위 두 슬라이더는 이 파일들을 쓰지 않는다.
