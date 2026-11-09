# Rosota-Upper-Control v2 — 상위 제어기 (작업용 복사본)

v1 (`../upper_control`, 태그 `upper-control-v1-20261109`) 을 2026-11-09 에 복사해서 시작했다. v1 은 실기에서 동작 확인된 상태로 그대로 둔다. 실제 파일은 Endowrist 저장소 `upper_control_v2/`, `~/Endowrist/Rosota-Upper-Control-v2` 는 그 바로가기.

Touch X 펜 하나 → **집게 목표 하나** → FR3 오른팔(위치) + 엔도리스트 손목(방향)으로 나눠 보낸다.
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
| `run_upper_right.sh` | 상위 제어기 실행 |
| `run_fr3_right_15cm.sh`, `config/laparo_joint_teleop_15cm.yaml` | FR3 제어기 실행 (원본 설정에서 `trocar_depth` 만 0.10 → 0.15) |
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
