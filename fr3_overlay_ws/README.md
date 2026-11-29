# fr3_overlay_ws — FR3 제어기 (laparo_twist_controller) 의 엔도리스트용 판

`~/Rosota-FR3-Control` 의 설치본은 건드리지 않는다. 이 폴더에서 패키지 하나만 따로 빌드해 그 위에 얹는다 (overlay).

- 바탕: `Rosota-Research/Rosota-FR3-Control` 의 `origin/force-policy-rollout` (커밋은 `UPSTREAM_COMMIT`).
  로봇 PC 의 설치본보다 새 것으로, 2026-11-22 의 안정성 수정 (1aff3b9) 이 들어 있다:
  자세 (널스페이스) 속도를 필터 뒤에 한 번 더 투영, 자세 운동은 clutch 깃발이 올라가 있을 때만.
- 여기서 더한 것 (2026-11-29): `free_shaft_roll` — 셰프트 롤을 태스크에서 빼서 널스페이스를 2 차원으로.
  `src/laparo_twist_controller/src/laparo_joint_velocity_controller.cpp`, 같은 이름의 `.hpp`. 기본값 false.

## 빌드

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

상위 제어기 (`run_upper_*.sh`) 는 두 판에 같이 쓴다 (`--no-roll-share --fr3-clutch follow`).

## 검증한 것 / 안 한 것 (2026-11-29)

- 빌드됨. 5 행 태스크의 해와 널스페이스는 따로 떼어 수치로 확인 (팁 / 셰프트 방향 오차 1e-9, 널스페이스가 팁을 움직이는 양 1e-15).
- 파이썬 기구학 모델 (실측 팁 / 구멍 좌표와 0.1 mm 일치) 로 양팔을 같은 경로에 돌려 비교: 왼팔 최소 여유 0.32 -> 0.79 rad.
- **실제 로봇에서는 한 번도 돌리지 않았다.** `sim_validation/` 의 upstream 시뮬은 이 변경을 반영하지 않았다.
