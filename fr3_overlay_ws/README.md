# fr3_overlay_ws — FR3 제어기 (laparo_twist_controller) 의 엔도리스트용 판

`~/Rosota-FR3-Control` 의 설치본은 건드리지 않는다. 이 폴더에서 패키지 하나만 따로 빌드해 그 위에 얹는다 (overlay).

- 바탕: `Rosota-Research/Rosota-FR3-Control` 의 `origin/force-policy-rollout` (커밋은 `UPSTREAM_COMMIT`).
  로봇 PC 의 설치본보다 새 것으로, 2026-11-22 의 안정성 수정 (1aff3b9) 이 들어 있다:
  자세 (널스페이스) 속도를 필터 뒤에 한 번 더 투영, 자세 운동은 clutch 깃발이 올라가 있을 때만.
- 여기서 더한 것 (2026-11-29): `free_shaft_roll` — 셰프트 롤을 태스크에서 빼서 널스페이스를 2 차원으로.
  `src/laparo_twist_controller/src/laparo_joint_velocity_controller.cpp`, 같은 이름의 `.hpp`. 기본값 false.

- 실측 팁 속도 감시 (2026-11-30): `tip_speed_guard.hpp`. 아래 절.

## 실측 팁 속도 감시

`max_linear_velocity` 는 IK 를 풀기 전의 명령에만 걸린다. 특이점 근처에서는 감쇠 풀이가 명령의 일부를 버려서 팁이
명령보다 빨라진다. 2026-11-29 18:36 의 폭주가 이것이다. 기록된 명령을 다시 넣으면 1aff3b9, 롤 자유, 배리어 0.9 를
모두 켜도, 자세 최적화를 꺼도 같은 폭주가 난다.

- 매 틱 실측 관절 속도 x 자코비안으로 팁 속도를 구한다. `max_measured_tip_speed` (0.06 m/s) 를 10 ms 넘으면 건다.
- 걸리면 끝 움직임, 자세 운동, 복귀 (return_home) 를 모두 끊는다. 관절 속도의 비율을 지키며 0 까지 줄인다.
- **제어기를 다시 켜야 풀린다.** 그때까지 목표도 return_home 도 받지 않는다. 팔을 다시 세우고 켤 것.
- 끌 수 없다. `max_linear_velocity` 보다 크고 0.10 이하가 아니면 제어기가 켜지지 않는다.
- `~/posture` 는 16 개: [14] 실측 팁 속도, [15] 걸림. 상위 제어기는 `--require-speed-guard` 로 [15] 가 없는 FR3 제어기를
  거부한다 (`run_upper_*.sh` 기본값). **예전 판 (`run_fr3_*_15cm.sh`, `run_fr3_both_15cm.sh`) 에는 감시가 없다.**
- 여기서 팁은 FR3 의 팁 좌표계다. 손목 서보가 집게를 돌리는 속도는 이 제어기가 볼 수 없다.
- **이것만으로는 부족하다.** 18:36 명령에서는 걸렸을 때 이미 구멍에서 11 mm 벗어나 있고, 서기까지 14 mm 가 된다.
  특이점에 들어가지 않게 하는 것 (시작 자세, `--stop-margin 0.6`) 이 먼저다.

시험: `test/tip_speed_guard_test.cpp` (ROS 없이 g++ 로 빌드, 명령은 파일 맨 위).

## 빌드

**2026-11-30 이후로는 반드시 다시 빌드해야 한다.** 감시가 없는 빌드면 `run_fr3_*_new.sh` 가 띄우지 않고 멈춘다.


```bash
cd fr3_overlay_ws
source /opt/ros/humble/setup.bash && source ~/Rosota-FR3-Control/ros2_ws/install/setup.bash
colcon build --packages-select laparo_twist_controller --cmake-args -DCMAKE_BUILD_TYPE=Release
```

## 쓰기 / 되돌리기

| | FR3 제어기 스크립트 | 설정 |
|---|---|---|
| 새 판 | `upper_control_v2/run_fr3_right_15cm_new.sh`, `run_fr3_left_15cm_new.sh` | `config/laparo_joint_teleop_15cm_rollfree.yaml` |
| 예전 판 | `upper_control_v2/run_fr3_right_15cm.sh`, `run_fr3_left_15cm.sh` | `config/laparo_joint_teleop_15cm.yaml` |

상위 제어기 (`run_upper_*.sh`) 는 새 판에만 쓴다. 예전 판에는 속도 감시가 없어서 `--require-speed-guard` 가 거부한다.

## 검증한 것 / 안 한 것 (2026-11-29)

- 빌드됨. 5 행 태스크의 해와 널스페이스는 따로 떼어 수치로 확인 (팁 / 셰프트 방향 오차 1e-9, 널스페이스가 팁을 움직이는 양 1e-15).
- 파이썬 기구학 모델 (실측 팁 / 구멍 좌표와 0.1 mm 일치) 로 양팔을 같은 경로에 돌려 비교: 왼팔 최소 여유 0.32 -> 0.79 rad.
- **실제 로봇에서는 한 번도 돌리지 않았다.** `sim_validation/` 의 upstream 시뮬은 이 변경을 반영하지 않았다.
