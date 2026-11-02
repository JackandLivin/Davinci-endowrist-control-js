# FR3 + 엔도리스트 같이 구동 (Linux, 오른팔)

Touch X 펜 하나로 FR3 오른팔(172.16.0.2)과 엔도리스트 손목을 같이 움직인다.

```
touch_bridge (1 kHz, /dev/shm/touch_bridge_right)
 ├─ run_teleop_right.sh   펜 위치   -> FR3 팁 위치 (RCM 유지). 펜 비틀림 -> FR3 회전은 끔
 └─ fr3_endowrist.py      펜 회전   -> Roll / Pitch / Yaw (엔도리스트 모터 4개)
                          흰 버튼   -> Grip
```

| 버튼 | FR3 | 엔도리스트 |
|---|---|---|
| **앞(검은)** 누르는 동안 | 팁이 펜 위치를 따라감 | 손목이 펜 회전을 따라감 |
| 앞 버튼 놓기 | 그 자리 정지, 다음에 누르면 이어서 | 같음 |
| **뒤(흰)** 누르는 동안 | - | Grip 열림 (60 도/초, 최대 90 도). 놓으면 닫힘 |

엔도리스트는 창에서 **[펜 제어 켜기] (F2)** 를 눌러야 버튼이 먹는다. 켜기 전에는 펜을 움직여도
손목이 안 움직이고, 그때 앞 버튼을 누르면 FR3 만 움직인다.

---

## 0. 처음 한 번 - 측정값 넣기

값의 근거는 [FR3_SETUP.md](FR3_SETUP.md) 4절.

FR3 제어기(`laparo_joint_velocity_controller`)는 **팁 좌표계 +z 가 플랜지 쪽**이라고 가정한다
(샤프트 방향 = −z, 트로카 = 팁에서 +z 로 `trocar_depth`). 그래서 Desk TCP 의 z 도 플랜지 쪽을 향해야 한다.

| 어디 | 무엇 | 값 |
|---|---|---|
| Desk -> End-Effector | 질량 / 무게중심 / 관성 | FR3_SETUP.md 4절 그대로 (0.592 kg ...) |
| Desk -> flange to TCP 위치 | 그대로 | (0.1078, −0.2457, 0.0640) m |
| Desk -> flange to TCP 회전 | **roll = −90**, pitch = 0, yaw = 45 | FR3_SETUP.md 의 roll = 90 이면 z 가 팁 쪽이라 **반대** |
| `~/Rosota-FR3-Control/ros2_ws/src/laparo_twist_controller/config/laparo_joint_teleop.yaml` `/right/` 블록 `ne_t_ee_z` | **−0.265** (넣어 둠) | Desk TCP 에서 샤프트를 따라 0.265 m = 실제 팁 |

- roll = 90 그대로 띄우면 RCM 고정점이 팁 너머 허공에 잡히고 샤프트 방향이 뒤집힌다. **반드시 −90.**
- 검산: 팁 = 플랜지 기준 (0.2952, −0.4331, 0.064) m = FR3_SETUP.md 의 팁 구 중심.
- `run_fr3_right.sh` 는 src 의 yaml 을 직접 읽으므로 `colcon build` 가 필요 없다.
- 띄운 뒤 로그에 `NE_T_EE set to z = -0.265` 가 찍히는지 본다.
- 오른팔에 커터를 다시 달면 `ne_t_ee_z` 를 −0.317 로, Desk 를 원래 값으로 되돌린다.
- 팁 좌표계의 x/y 가 예전 기구와 달라서 펜 위치 방향이 돌아가 보일 수 있다. 그러면
  `run_teleop_right.sh --map-roll-offset 90` (또는 −90, 180) 으로 맞춘다.

## 1. 실행 - 터미널 4개

> 시작 전에 기구를 트로카에 ~10 cm 넣어 둘 것. 제어기가 켜지는 순간의 팁 위치로 트로카 위치가 정해진다.
> 처음에는 트로카 없이 허공에서 해 본다.

**터미널 1 - Touch**
```bash
~/Rosota-Simulator/touch_bridge --shm touch_bridge_right
```
`f` = 힘 피드백 끄기/켜기, `q` = 종료.
**`calibration: OK` 또는 `updated` 가 떠야 한다.** `NEEDS MANUAL INPUT` 이면 펜을 거치대(inkwell)에
꽂아 두고 풀릴 때까지 기다린다. 이게 안 풀리면 펜 위치는 맞아도 **펜 회전이 틀리고**, 엔도리스트 손목은
펜 회전만으로 움직이므로 엉뚱하게 간다.

**터미널 2 - 엔도리스트 (먼저 점검)**
```bash
cd ~/Endowrist/Endowrist
./endowrist.sh --check      # 포트 / 펜 / 모터 4개 응답 확인 (토크는 안 건드림)
./endowrist.sh                  # 창
```
창에서 **[현재 자리에서 토크 ON]** -> **[펜 제어 켜기] (F2)**.
여기서 앞 버튼을 누르고 펜을 돌려 손목만 먼저 확인한다 (FR3 는 아직 안 띄움).

**터미널 3 - FR3**
```bash
~/Endowrist/Endowrist/run_fr3_right.sh
```
로그에서 `Trocar frame captured` 블록의 `min joint margin` 을 본다. `CRAMPED posture` 경고가 뜨면
팔을 다시 세운다 (오른팔 자세는 `LAPARO_CONTROL_HANDOFF.md` 1절 표).

**터미널 4 - FR3 텔레옵**
```bash
~/Endowrist/Endowrist/run_teleop_right.sh
```
`sole publisher for this arm - driving` 이 뜨면 준비 끝. 이제 앞 버튼으로 FR3 와 손목이 같이 움직인다.

## 2. 종료 - 이 순서대로

1. 엔도리스트 창 **[펜 제어 끄기] (F2)**. 손목을 펴려면 **[전 축 0 (정렬)]**.
2. **터미널 4 에서 Ctrl-C** -> 텔레옵이 팔을 시작 자세로 되돌린다(park). 끝날 때까지 기다린다.
3. 터미널 3 Ctrl-C (FR3).
4. 엔도리스트 창 닫기 (닫을 때 토크 OFF).
5. 터미널 1 `q`.

`pkill -f` 로 노드를 죽이지 말 것 (park 명령이 실기에 나간다). 끝난 뒤 `ps -ef | grep touch_teleop` 로 남은 게 없는지 본다.

## 3. 안 될 때

| 증상 | 볼 것 |
|---|---|
| 엔도리스트 창이 "시뮬" | `--check`. 포트 없음 -> USB. 응답 없는 ID -> 서보 전원 |
| `[펜 오류] touch_bridge 가 멈췄습니다` | 터미널 1 이 살아 있는지. 펜 제어가 꺼지고 손목은 그 자리에 선다 |
| 펜을 돌린 방향과 손목이 반대 | `fr3_endowrist.py` 위쪽 `ANGLE_SIGN` 의 그 축을 -1 |
| 축이 뒤바뀜 (펜 x 회전이 Yaw 로 감) | `PEN_TO_TIP` (펜 좌표계 -> 팁 좌표계 회전) |
| FR3 가 펜 비틀림에 같이 돈다 | 텔레옵을 `run_teleop_right.sh` 로 띄웠는지 (`--roll-scale 0`) |
| 텔레옵이 `another node is already driving this arm` | 다른 텔레옵이 떠 있음. `ps -ef \| grep touch_teleop` |
| 부하 / 온도로 토크 OFF | 창 상태줄에 모터와 값이 나온다. 와이어 걸림 확인 후 다시 토크 ON |

## 파일

| 파일 | |
|---|---|
| `fr3_endowrist.py` | 이 PC 용. `new_for_fr3.py` 를 옮긴 것 (펜 = 공유 메모리, scipy 없음, 버튼 = FR3 와 같음) |
| `run_fr3_right.sh` | FR3 오른팔 + 제어기 (텔레옵 / 기존 집게 노드 없이) |
| `run_teleop_right.sh` | 펜 위치 -> FR3, `--roll-scale 0` |
| `new_for_fr3.py`, `new_axis_slider.py` | Windows 원본. `new_axis_slider.py` 는 `fr3_endowrist.py` 가 그대로 가져다 쓴다 |
