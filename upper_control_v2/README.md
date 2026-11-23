# Rosota-Upper-Control v2 — 상위 제어기 (작업용 복사본)

v1 (`../upper_control`, 태그 `upper-control-v1-20261109`) 을 2026-11-09 에 복사해서 시작했다. v1 은 실기에서 동작 확인된 상태로 그대로 둔다. 실제 파일은 Endowrist 저장소 `upper_control_v2/`, `~/Endowrist/Rosota-Upper-Control-v2` 는 그 바로가기.

Touch X 펜 하나 → **집게 목표 하나** → FR3 한 팔(위치) + 엔도리스트 손목(방향)으로 나눠 보낸다. 팔마다 제어기를 하나씩 띄운다
(오른팔 `run_upper_right.sh`, 왼팔 `run_upper_left.sh` — 아래 '왼팔').
하위 제어기 코드(`~/Rosota-FR3-Control`, 손목 제어기 `../Endowrist`)는 고치지 않는다.
기구: da Vinci S **Maryland Bipolar Forceps 420172**.

```
펜 -> coordinator.py (상위 제어기, 계산만) -+-> FR3 제어기   target_pose (팁 위치) + roll_command (셰프트 롤)
                                           +-> 손목 서보 창  Roll / Pitch / Yaw / Grip (50 Hz)
```

| 파일 | 역할 |
|---|---|
| `coordinator.py` | 상위 제어기 본체: 기준 → 분담 → 시간 맞춤 → 구멍 제한 → 안전 정지 (ROS/창/서보 없음) |
| `upper_teleop.py` | ROS 노드 + 손목 창. 입출력만. 매 틱 CSV 기록 (`logs/`) |
| `coord_sim.py` | 가짜 FR3 + 가짜 손목 시뮬. `--selftest` 점검 8 개 |
| `run_upper_right.sh`, `run_upper_left.sh` | 상위 제어기 실행 (같은 `upper_teleop.py`, 왼팔은 `--arm left`) |
| `run_fr3_right_15cm.sh`, `run_fr3_left_15cm.sh`, `run_fr3_both_15cm.sh`, `config/laparo_joint_teleop_15cm.yaml` | FR3 제어기 실행 (원본 설정에서 `trocar_depth` 0.10 → 0.15, 왼팔 `ne_t_ee_z` −0.317 → −0.265) |
| `PROGRESS_2026-11-09.md` | 오늘 작업 기록과 겪은 문제 |

위치: 실제 파일은 Endowrist 저장소 안 `upper_control/` (GitHub Rosota-Research/Endowrist). `~/Endowrist/Rosota-Upper-Control` 은 그 폴더의 바로가기(심볼릭 링크)라 어느 경로로 실행해도 같다.

## 실행

시작 전: Desk 정지 해제 → Activate FCI. 팔은 권장 자세 근처 (J5 ≈ 0, J7 ≈ −2.1). 집게 끝을 구멍에서 **15 cm**,
손목은 **곧게** (Pitch / Yaw 0). 예전 노드(`run_teleop_right.sh`, `run_endowrist_right.sh`)는 끈다.

```bash
# 터미널 1 — Touch X
~/Rosota-Simulator/touch_bridge --shm touch_bridge_right
# 터미널 2 — FR3 제어기 (구멍 15 cm). min joint margin >= 0.35, CRAMPED 경고 없어야 함
~/Endowrist/Rosota-Upper-Control-v2/run_fr3_right_15cm.sh 2>&1 | tee ~/fr3_log.txt
# 터미널 3 — 상위 제어기
~/Endowrist/Rosota-Upper-Control-v2/run_upper_right.sh
```

창에서: [현재 자리에서 토크 ON] → [펜 제어 켜기 (F2)] → '시작 깊이 15.0 cm' 확인.

| 조작 | 동작 |
|---|---|
| [펜 제어 켜기] | **거치대 방향 맞춤**: FR3 는 그 자리, 손목만 천천히(2.5 s 이상, 40°/s 이하) 돌려 팁이 거치대 펜 방향(베이스 +x 에서 24° 아래)을 보고, 집게는 베이스 y(좌우)로 벌어지게 롤도 맞춘다 (`--dock-open y|z|none`). 기준 펜 자세(롤 포함)는 켤 때 거치대에서 잰다 — 펜을 꽂은 채로 켤 것 |
| 앞(검은) 버튼 첫 번째 | 추종 시작 — v1 과 같다: 누른 순간 펜 위치/자세 = 그때 팁 위치/자세 (원점), 위치는 베이스 고정, 방향은 펜이 돈 만큼. (`--follow-ref dock` = 펜이 거치대에서 돈 만큼) |
| 뒤(흰) 버튼 누르는 동안 | Jaw 벌림 |
| 앞 버튼 두 번째 (맞추는 중 포함) | 종료: 추종 정지 → 손목 전 축 0 → FR3 시작 자세로 복귀 → 프로그램 끝 (Ctrl-C / 창 닫기도 같음) |
| [펜 제어 끄기] | 추종만 끄고 그 자리에 선다 |

다시 쓰려면 터미널 3 만 다시 띄운다. 끝낼 때는 터미널 3 → 터미널 2 Ctrl-C → 터미널 1 Ctrl-C. pkill 금지.

## 왼팔 — 2026-11-23

오른팔과 같은 코드, 같은 조작, 같은 옵션이다. 팔 이름만 바뀐다.

```bash
~/Rosota-Simulator/touch_bridge --device "Left Device" --shm touch_bridge     # 터미널 1 — 왼손 펜
./run_fr3_left_15cm.sh                                                       # 터미널 2 — FR3 왼팔 (양팔이면 run_fr3_both_15cm.sh)
./run_upper_left.sh                                                          # 터미널 3 — 상위 제어기 왼팔
```

| | 오른팔 | 왼팔 |
|---|---|---|
| FR3 | 172.16.0.2, `/right/laparo_joint_velocity_controller/...` | 172.16.0.3, `/left/...` |
| 펜 블록 | `touch_bridge_right` | `touch_bridge` |
| 손목 보드 / 값 | `../arm_right.py` (`...5B3D048071`) | `../arm_left.py` (`...5B90149023`) |
| 외부 목표 / 상태 블록, 기록 | `..._right`, `coord_right_*.csv` | `..._left`, `coord_left_*.csv` |

두 제어기는 서로 다른 팔을 몰므로 같이 띄워도 된다. 켜질 때 터미널 첫 줄이 `[left] shm touch_bridge, 보드 /dev/serial/by-id/...5B90149023...`
인지 볼 것 (보드가 `-` 이면 손목은 시뮬이다).

**왼팔은 실제 로봇에서 아직 돌려 보지 않았다.** 처음 켜기 전에:

1. **Desk (172.16.0.3) 의 엔드이펙터 값이 오른팔 Desk (172.16.0.2) 와 같은가** — flange to TCP 위치 (0.1078, −0.2457, 0.064) m 와
   회전, 무게 0.592 kg (`../FR3_SETUP.md` 4절). `config/laparo_joint_teleop_15cm.yaml` 의 `/left` 블록은 이 값을 전제로 `ne_t_ee_z: -0.265` 다.
   다르면 제어기가 아는 집게 끝과 구멍 자리가 실제와 어긋난다 (예전 그리퍼 값 −0.317 이면 5 cm). FR3 제어기 로그의
   `NE_T_EE set to z = -0.265000 m` 와, 기구를 15 cm 넣었을 때 창의 '시작 깊이 15.0 cm' 를 같이 확인한다.
   원본 (`~/Rosota-FR3-Control/.../laparo_joint_teleop.yaml`) 의 `/left` 는 아직 −0.317 이다 (여기서 고치지 않는다).
2. **장착각** — 기본 `--mount-roll 180` 은 오른팔에서 확인한 값이다. 왼팔 기구가 같은 방향으로 달려 있으면 그대로다.
   펜을 기울였는데 Pitch / Yaw 가 바뀌거나 반대로 가면 `./run_upper_left.sh --mount-roll 90 | -90 | 0`.
3. **손목 한계** — `../arm_left.py` 의 원점과 Grip 은 왼팔에서 잰 값이지만, 한계 점은 오른팔 기록을 옮긴 것이다
   (Roll −180 ~ +168.6, Pitch −66.2 ~ +70, Yaw −90.1 ~ +91.4 로 계산된다). `new_axis_calib.py --arm left` 로
   왼팔 한계 점을 재기 전에는 축 끝 근처를 천천히 볼 것.
4. **팔 자세** — 오른팔 권장 자세 (J5 ≈ 0, J7 ≈ −2.1) 에 해당하는 왼팔 자세는 엔도리스트를 단 상태로 정한 적이 없다.
   두 베이스는 평행 (둘 다 yaw +90°) 이고 구멍은 반대쪽이라 관절 배치가 오른팔과 다르다. FR3 제어기 로그의
   `min joint margin >= 0.35`, CRAMPED 경고 없음으로 판단하고, 롤 나눔이 'J7 한계 근처 - 멈춤' 을 내면 시작 J7 을 가운데 쪽으로 옮긴다.

로봇 없이: `./run_fake_rig.sh left` + `./run_fake_upper.sh left` (2026-11-23 확인: `/left/...` 토픽, 펜 `touch_bridge`, 상태 블록 `_left`).

## 매핑

- **위치 = FR3 베이스(지면) 고정 기준**: 버튼을 누른 순간 펜 위치 = 집게 끝 위치 (원점). 그 뒤 Touch 이동을 베이스 축으로
  그대로 옮긴다 (배율 1/3). 엔드이펙터 자세나 펜 쥔 방향과 무관하다.

  | Touch 손 방향 | FR3 베이스 |
  |---|---|
  | 앞 (−z, 장치 반대쪽) | +x |
  | 위 (+y) | +z |
  | 오른쪽 (+x) | −y |

  이전 방식(누른 순간 셰프트 기준)은 `--map-frame device`.
- **방향 = 거치대 기준**: 펜이 거치대 자세에서 Touch 좌표계로 돈 회전을 같은 대응(−z → +x, +y → +z, +x → −y)으로
  베이스 축 회전으로 옮겨 팁 기준 자세에 곱한다. 펜을 수평으로 돌리면 팁도 베이스 수직축 둘레로 돈다.
  손목 한계 밖은 한계에서 잘린다. 장착각 기본 180° (실기에서 확인).
- 매 틱(5 ms) 원점 기준으로 다시 계산하므로 이동/회전 순서와 상관없이 최종 자세가 같다.

## 분담 — FR3 는 위치, 엔도리스트는 방향

FR3(RCM)는 팁 위치 3 + 셰프트 롤 1, 셰프트 기울기는 위치가 정한다. 손목은 평행 이동을 못 한다.
둘을 맞추는 보상 네 가지:

1. **기울기 보상** — FR3 가 셰프트를 기울인 만큼 손목이 되돌려 끝단 방향 유지 (FR3 자세 40 ms 앞당겨 예측).
2. **레버 보상** — 손목 사슬 Pitch 축 →10.7 mm→ Yaw 축 →19.5 mm→ 집게 끝 을 그대로 계산해서, 손목을 꺾어도 집게 끝이
   손이 정한 자리에 오도록 FR3 가 셰프트를 옮긴다 (`--rot-center 1`, 기본). 그래서 방향만 틀어도 FR3 는 반대쪽으로
   기울며 조금 더 넣는다 (예: Pitch 30° → 4 mm, 60° → 15 mm). `--rot-center 0` 이면 FR3 는 회전에 안 움직이고
   집게 끝이 레버만큼 쓸린다.
3. **시간 맞춤** — 손목 목표에 지연 20 + 80 ms (FR3 팁은 L 80 + T 210 ms). 각도 반응을 우선해 방향이 위치보다 조금 먼저 온다.
   완전히 맞추려면 `--wrist-delay 0.055 --wrist-tau 0.20`.
4. **속도 맞춤** — 손목 궤적 상한(1000 step/s)을 넘는 회전은 목표에서 미리 깎아 FR3 가 헛보상하지 않게.

셰프트 롤: 손목 Roll 이 먼저, 가운데에서 20° 넘게 벗어나면 FR3 J7 이 천천히 넘겨받는다 (J7 최대 90°, 케이블).

## 구멍 제한과 안전 정지

구멍 = 제어기 `trocar_pose`. FR3 팁 = 손목을 폈을 때의 집게 끝.

| 단계 | 조건 | 동작 |
|---|---|---|
| 자름 | 시작 셰프트 축에서 25° 넘음, 깊이 (시작 − 1.5 cm) ~ 20 cm 밖 | 한계 위로 잘라서 계속 추종 |
| 정지 | 피벗 요청 35° 넘음 / 깊이 한계 3 cm 넘게 밖 / 펜 한 틱 15 mm 튐 / 펜 1 m/s / 펜 데이터 0.1 s 끊김 / FR3 가 30 mm 넘게 못 따라감 / governor < 0.5 / tip_pose 끊김 | 그 자리에 서고 펜 제어 꺼짐 (창에서 다시 켜고 앞 버튼) |

후퇴 1.5 cm: 15 cm 에서 시작하면 13.5 cm 까지 → Pitch 관절 약 10.5 cm (캐뉼라 약 10 cm 끝보다 0.5 cm 앞).
추종하지 않을 때는 그 순간 자리를 한 번 잡아 고정한다 (자세 최적화로 밀려도 되돌린다).

## 자주 쓰는 옵션 (터미널 3)

| 옵션 | 뜻 (기본) |
|---|---|
| `--scale` | 위치 배율 (1/3) |
| `--rot-center` | 회전 중심. 1 = 집게 끝 고정, 0 = Pitch 축 고정 (1) |
| `--retreat` / `--depth-max` / `--pivot-max` | 후퇴 1.5 cm / 깊이 상한 20 cm / 기울기 25° |
| `--wrist-delay` / `--wrist-tau` / `--wrist-speed` | 손목 지연 0.02 s / 0.08 s, 속도 1000 step/s |
| `--mount-roll` | 펜을 기울일 때 Pitch/Yaw 가 바뀌거나 반대면 90 / −90 / 180 (0) |
| `--no-roll-share` | 셰프트 롤을 손목 혼자 |
| `--pitch-to-yaw` / `--yaw-to-jaw` | 손목 길이 10.7 mm (dVRK 420172) / 19.5 mm (실측) |

## 외부 목표 (정책) — 2026-11-23

펜 대신 바깥 프로그램이 집게 끝 목표를 줄 수 있다 (`Rosota-4DoF-to-Endowrist/Gr00t-H` 의 GR00T-H 실행기가 쓴다).

```
바깥 프로그램 --(목표: 집게 끝 위치 / 자세 / Grip)--> /dev/shm/endowrist_ext_target_<팔> --> upper_teleop.py --> coordinator.py
바깥 프로그램 <--(상태: 집게 끝 실측, 구멍 한계, 정지 이유)-- /dev/shm/endowrist_ext_state_<팔> <-- upper_teleop.py (늘 나간다)
```

| 파일 | 역할 |
|---|---|
| `ext_link.py` | 두 공유 메모리 블록의 형식 (표준 라이브러리 + numpy 만. 바깥 프로그램도 이 파일을 불러 쓴다). `python3 ext_link.py` = 점검 |
| `coordinator.py` | `set_source("pen" / "ext")`, `step(..., ext=ExtTarget)`. 설정 `Split.ext_*` |
| `upper_teleop.py` | 창의 [외부 목표 제어 켜기 (F3)], 블록 읽기 / 쓰기, CSV 끝에 `source` `ext_*` `jaw_*` 열. `--no-ext` 로 끔 |
| `fake_rig.py`, `run_fake_rig.sh`, `run_fake_upper.sh` | 로봇 없이 리허설: 가짜 FR3 (ROS 노드) + 가짜 펜, `ROS_DOMAIN_ID=77`, 손목 서보는 열지 않는다 |
| `session_env.sh` | 세션 폴더가 열려 있으면 (`/dev/shm/endowrist_session_dir`) 기록을 그 폴더에 남긴다 |
| `run_fr3_both_15cm.sh`, `run_fr3_left_15cm.sh`, `run_upper_left.sh` | 양팔 / 왼팔 실행 |

좌표: 위치 = 그 팔 FR3 베이스 [m], '집게 끝' = 손목을 꺾은 뒤의 실제 집게 끝. 자세 = 집게 세계 자세 (x = 벌어지는 방향,
y = Yaw 핀 축, z = 플랜지 쪽) 의 쿼터니언 xyzw. Grip [도].

조작
- [외부 목표 제어 켜기 (F3)]: 거치대 방향 맞춤 **없이** 지금 자세에서 이어간다. 펜으로 몰던 중에 눌러도 된다 (그 자리에 선다).
- 목표가 오면 넘겨받는다. 처음 목표가 지금 집게 끝에서 20 mm / 30도 넘게 떨어져 있으면 받지 않는다 (창과 상태 블록에 이유).
- 그동안 앞(검은) 버튼 = **작업자 정지** (그 자리에 선다. 펜 모드의 '두 번째 = 종료' 와 다르다). 뒤 버튼은 쓰지 않는다.
- 바깥이 놓으면 (active = 0) 그 자리에 서서 기다린다. [F3] 를 다시 누르면 꺼지고 펜으로 돌아간다.

목표를 그대로 따르지 않는다 — 펜과 같은 길 (손목 한계 / 속도, 레버 보상, 구멍 한계, 안전 정지) 에 더해:

| | 값 (옵션) |
|---|---|
| 집게 끝 목표 속도 상한 | 30 mm/s (`--ext-v-max`) |
| 집게 자세 목표 속도 상한 | 30 도/s (`--ext-w-max`) |
| Grip 속도 상한 | 120 도/s (`--ext-grip-rate`) |
| 목표 끊김 → 안전 정지 | 0.3 초 (`--ext-stale`) |
| 넘겨받기 허용 거리 | 20 mm / 30 도 (`--ext-engage-pos` / `--ext-engage-rot`) |

30 mm/s + 30 도/s 인 이유: 제어기 팁 상한이 50 mm/s 이고, 자세가 30 도/s 로 돌 때 FR3 가 레버 (30 mm) 를 보상하느라
16 mm/s 를 더 쓴다. 목표가 튀어도 (정책이 엉뚱한 값을 내도) 제어점은 이 속도로만 간다.

점검: `/usr/bin/python3 coord_sim.py --selftest` (13 개 — 외부 목표 추종, 튐, 먼 목표 거부, 끊김 / 작업자 정지, 펜으로 되돌리기 포함).
펜 경로는 바꾸지 않았다: 시나리오 표 20 줄이 바꾸기 전과 글자까지 같다.
**실제 로봇에서는 아직 돌려 보지 않았다** (시뮬과 가짜 리그에서만).
