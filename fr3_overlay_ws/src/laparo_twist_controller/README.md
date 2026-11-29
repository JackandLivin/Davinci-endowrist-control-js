# laparo_twist_controller

복강경 기구 **tip**을 움직이는 FR3용 ros2_control 컨트롤러. 패키지 안에 제어기가 **둘** 있다.

| 제어기 | 출력 | 여유자유도 | |
|---|---|---|---|
| **`LaparoJointVelocityController`** | 관절속도 7개 (IK 를 우리가 푼다) | **조종 가능** — 관절한계 회피 우선, manipulability 보조 | **기본값 (2026-08-15~)**, §14 |
| `LaparoTwistController` | 카테시안 속도 (IK 는 펌웨어가) | 펌웨어가 시작값으로 고정 | 롤백 경로, §1–§13 |

**태스크 제어법칙은 둘이 동일하다** — RCM 서보, 게인, 필터, 제동, 롤 예산, 최종 각속도
게이트, 관절한계 governor 까지 같은 코드·같은 값이다 (공유 키 37개가 값까지 일치한다).
다른 것은 마지막 한 걸음뿐이다. §1–§13 은 두 제어기 모두에 적용된다.

```bash
ros2 launch laparo_twist_controller laparo_dual.launch.py        # 양팔, 관절속도 (기본)
ros2 launch laparo_twist_controller laparo_cartesian.launch.py   # 롤백
```

**팔마다 다른 값은 세 가지뿐이다** (프레임 이름 제외):

| | 왼팔 | 오른팔 | 왜 |
|---|---|---|---|
| `ne_t_ee_z` | −0.317 | −0.317 | 물리량. 2026-09-03 기구 교체로 **두 값이 같아졌다** |
| `elbow_up_gain` | **1.0** | **0.3** | §14. 0.2 넘으면 포화 |
| `posture_limit_activation` | **0.35** | **0.9** | §14. 왼팔은 0.9 에서 자세가 밀렸다 |

**왼팔 값은 실기 최적으로 확정됐다 — 건드리지 말 것.** 두 팔은 거울상이 아니라 평행이라
자세 튜닝이 달라야 하는 것이 정상이다. 공유해야 하는 것은 제어법칙이지 자세 목표가 아니다.

> 파라미터·실행·한계 전체 요약은 `LAPARO_CONTROL_HANDOFF.md` **§19** 한 절에 모여 있다.

트로카 좌표계 기준 twist 를 받는 모드(`input_mode: twist`)에서는 RCM 제약을 걸지 않는다 —
입력 twist 를 그대로 tip 운동으로 실현한다. 텔레옵 기본값은 `input_mode: pose` 이고,
그쪽은 RCM 4 DoF 서보가 돈다 (§8).

---

## 1. 좌표계

| 프레임 | 정의 |
|---|---|
| `tool_tip` | URDF `tool_tip`. 플랜지에서 (9.3e-05, -8.5e-05, 0.517) m, rpy (180°, 0, 135°). **+z가 플랜지 쪽을 향한다.** |
| `trocar` | 컨트롤러 **활성화 순간** `base_T_tip · Translation(0, 0, +trocar_depth)` 로 캡쳐. 회전은 tip과 동일. |

tip의 +z가 플랜지를 향하므로 `+trocar_depth` 이동은 트로카를 **tip과 플랜지 사이**에 놓는다.
즉 `trocar_depth`는 시작 시점의 **삽입 깊이**(기본 0.10 m)다.

한 번 캡쳐된 뒤 `trocar`는 base 프레임에 고정되며 팔이 움직여도 따라가지 않는다.

### tip을 로봇 EE로 만들기

Desk에는 `F_T_NE`(z = 0.2 m, rpy 180/0/135)까지만 들어간다 (Desk의 축당 ±0.3 m 한계 때문).
컨트롤러가 `on_configure`에서 `set_tcp_frame` 서비스로 `NE_T_EE = trans(0, 0, -0.317)`를
밀어 넣어 나머지 317 mm를 채운다. 결과 `F_T_EE`는 URDF `tool_tip`과 정확히 일치한다
(수치 검증 완료: 위치 오차 0, 회전 오차 3.2e-06 — URDF의 `3.14159` 반올림 때문).

그 덕에 로봇이 보고하는 `O_T_EE`가 곧 `base_T_tip`이고, Cartesian velocity 명령이 곧 tip twist다.

---

## 2. libfranka / pinocchio 이력 (2026-08-05 해결됨)

`ros-humble-pinocchio`가 3.9.0 → 4.0.0으로 apt 업그레이드되면서, 그 이전에 빌드된
**시스템 libfranka 0.21.2가 깨졌었다** — `libpinocchio_parsers.so.3.9.0 => not found`.
pinocchio 3.9.0은 apt 저장소에도 캐시에도 없어 다운그레이드가 불가능했다.

libfranka 0.21.3을 pinocchio 4.0.0에 맞춰 재빌드해 deb으로 교체하여 해결했다.
현재 `/usr/lib/libfranka.so.0.21.3`은 pinocchio 4.0.0에 정상 링크된다.

**앞으로 `ros-humble-pinocchio`가 다시 올라가면 같은 증상이 재발한다.** franka 관련
라이브러리가 로드되지 않으면 (`Failed to load library ... libpinocchio_*.so.X => not found`)
아래를 다시 돌린다.

```bash
cd /home/rosota/Rosota-FR3-Control/libfranka
git submodule update --init --recursive      # common/ 서브모듈 (네트워크 필요)
mkdir -p build && cd build
cmake -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=OFF -DBUILD_EXAMPLES=OFF ..
cmake --build . -j$(nproc)
cpack -G DEB
sudo dpkg -i libfranka_*.deb
```

그 다음 워크스페이스를 **전체 재빌드**해야 한다 (`rm -rf build install log` 후 §3).

---

## 3. 빌드

```bash
source /opt/ros/humble/setup.bash
cd /home/rosota/Rosota-FR3-Control/ros2_ws
colcon build --packages-up-to laparo_twist_controller franka_bringup \
             --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

`src/`의 `franka_ros2`(v2.5.1, 프로젝트 내 사본)와 `franka_description`(2.8.0)은 심볼릭 링크다.

> `~/.bashrc`가 아직 `~/franka/ros2_ws/install/setup.bash`를 source 한다. 그 워크스페이스도
> 같은 pinocchio 문제로 깨져 있으므로, 이 워크스페이스를 **나중에** source 해서 덮어쓰거나
> `.bashrc`에서 옛 줄을 지우는 편이 헷갈리지 않는다.

---

## 4. 실행

**기구를 트로카에 10 cm 삽입한 상태에서** 실행할 것. 활성화 순간의 자세가 그대로 트로카가 된다.

```bash
ros2 launch laparo_twist_controller laparo_twist.launch.py robot_ip:=172.16.0.3
```

활성화되면 캡쳐된 좌표를 로그로 찍는다:

```
[laparo_twist_controller]: Trocar frame captured in 'fr3_link0'.
  tip    xyz = [ 0.4821,  0.0133,  0.1042]
  trocar xyz = [ 0.4013,  0.0119,  0.1631]  (tip + 0.100 m along tip +z)
```

### twist 보내기

다른 터미널에서 — 토픽은 `geometry_msgs/msg/Twist`, **성분은 트로카 좌표계 기준**이다.

```bash
# 트로카 z축 방향으로 1 cm/s (기구를 축방향으로 밀고/당기기)
ros2 topic pub -r 20 /laparo_twist_controller/twist_cmd geometry_msgs/msg/Twist \
  '{linear: {x: 0.0, y: 0.0, z: 0.01}, angular: {x: 0.0, y: 0.0, z: 0.0}}'

# 트로카 x축 둘레로 0.1 rad/s 회전
ros2 topic pub -r 20 /laparo_twist_controller/twist_cmd geometry_msgs/msg/Twist \
  '{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.1, y: 0.0, z: 0.0}}'
```

`-r 20`처럼 **계속 보내야** 한다. Ctrl-C로 발행을 멈추면 `command_timeout`(기본 0.3 s) 뒤에
명령이 0으로 감속되어 팔이 선다. `ros2 topic pub` 기본 주기는 1 Hz라 타임아웃보다 느리므로
반드시 `-r`을 준다.

RViz에서 `trocar` / `tool_tip` 프레임이 TF로 나오고, `~/trocar_pose`(latched)에도 발행된다.

### 첫 구동 시 확인 순서

Desk에서 **브레이크 해제 + FCI 활성화**가 먼저 되어 있어야 한다. 활성화 시점에
`cartesian_velocity`를 claim하면서 franka의 motion generator가 돌기 시작하므로,
그 순간부터 팔은 능동 제어 상태다 (명령이 0이라 제자리 유지).

1. **런치 로그에 서비스 두 개가 성공했는지**
   `Default collision behavior set.` / `NE_T_EE set to z = -0.317 m; ...`
   실패하면 `set_tcp_frame: false`로 두고 원인부터 볼 것 — EE가 tip이 아니면
   trocar 캡쳐가 통째로 틀어진다.

2. **캡쳐된 tip 좌표가 실제와 맞는지**
   `Trocar frame captured in 'fr3_link0'` 로그의 `tip xyz`를 자로 잰 실제 팁 위치와 비교.
   `franka_gripper_setup.md` §5.2의 TCP 검증(팁을 고정점에 대고 자세만 바꿔보기)을
   아직 안 했다면 여기서 같이 하는 게 좋다. 5 mm 이내면 양호.

3. **정지 상태 확인** — twist를 안 보내는 동안 팔이 미동도 없어야 한다.

4. **가장 느린 축부터** — `linear.z` 0.005 m/s 정도로 시작해 방향이 의도와 맞는지 본다.
   트로카 z축은 tip의 +z와 같으므로 **+z가 기구를 빼는 방향**이다 (플랜지 쪽).

5. **정지 동작 확인** — `ros2 topic pub`을 Ctrl-C 했을 때 0.3 s 안에 부드럽게 서는지.

---

## 5. 파라미터

`config/laparo_controllers.yaml`.

| 이름 | 기본값 | 의미 |
|---|---|---|
| `trocar_depth` | `0.10` | tip에서 tip +z 방향으로의 거리 = 시작 삽입 깊이 [m] |
| `set_tcp_frame` | `true` | 시작 시 `NE_T_EE`를 로봇에 밀어 넣을지 |
| `ne_t_ee_z` | `-0.317` | `NE_T_EE`의 z [m]. NE가 roll 180°로 뒤집혀 있어 음수 |
| `set_default_collision_behavior` | `true` | franka 예제 컨트롤러와 동일한 충돌 임계값으로 완화 |
| `twist_reference_point` | `"trocar"` | 아래 §7 참고. `tip`으로 두면 순수 회전이 tip을 제자리에 두고 돌린다 |
| `command_timeout` | `0.3` | 이 시간 동안 메시지가 없으면 정지 [s] |
| `max_linear_velocity` | `0.05` | tip 선속도 상한 [m/s] |
| `max_angular_velocity` | `0.5` | 각속도 상한 [rad/s] |
| `max_linear_acceleration` | `0.25` | 선가속도 상한 [m/s²] |
| `max_angular_acceleration` | `1.0` | 각가속도 상한 [rad/s²] |
| `command_smoothing_time` | `0.1` | 명령 twist 1차 저역통과 시정수 [s]. 아래 참고 |
| `arm_prefix` | `""` | launch의 `arm_prefix`와 반드시 일치 |
| `base_frame` | `"fr3_link0"` | TF 부모 프레임 |

선/각 속도 중 하나라도 상한을 넘으면 **twist 전체를 균일하게 축소**해 방향을 보존한다.

### command_smoothing_time 이 왜 필요한가

가속도 상한**만** 쓰면 가속도가 1 ms 만에 0 → 상한으로 계단처럼 올라간다. 저크가 무한대고,
그 크기가 **명령 크기와 무관**하다 — 0.005 rad/s 명령도 0.05 rad/s 명령과 똑같이 세게
가속한다. FR3의 관절 저크 한계는 **5000 rad/s³**(`libfranka/rate_limiting.h`)인데, 실측
자세에서 tip x축 회전 시 joint 4가 **5396 rad/s³ (한계의 108%)**에 도달해
`cartesian_motion_generator_joint_acceleration_discontinuity` 리플렉스로 abort됐다.

방향에 따라 갈리는 이유는 어느 관절에 부하가 몰리느냐가 다르기 때문이다. 517 mm 툴을
tip 중심으로 기울이면 joint 4가 크게 휘둘러야 해서 x축 회전이 먼저 터졌다. y축은 76~86%로
간신히 통과했을 뿐, 자세가 조금만 달라지면 똑같이 터진다. linear이 멀쩡했던 건
`max_linear_acceleration`이 10배 작아 저크가 한계의 19%에 그쳤기 때문이다.

1차 저역통과를 먼저 태우면 초기 가속도가 명령 크기에 비례하므로 작은 명령은 부드럽게 간다.
같은 자세에서 5396 → 1079 rad/s³ (0.05 명령), 108 rad/s³ (0.005 명령)로 떨어진다.
가속도 상한은 큰 명령에 대한 하드 실링으로 그대로 남는다.

시정수를 키우면 더 안전하지만 반응이 느려진다 (0.1 s면 목표 속도의 95%까지 약 0.3 s).
명령이 끊겼을 때 정지도 같은 시정수로 지수 감쇠한다.

---

## 7. trocar 모드에서 각 성분의 의미

`twist_reference_point: "trocar"`(기본값)에서 입력 twist는 **트로카 원점 기준 spatial
twist**다. 즉 `linear`는 tip의 속도가 아니라 **"지금 트로카 자리에 있는 기구 위의 점"의
속도**다. 축은 트로카 프레임 = 캡쳐 시점의 tip 프레임이고, `+z`가 플랜지 쪽을 향한다.

| 성분 | 물리적 의미 | RCM |
|---|---|---|
| `angular.x` | 샤프트가 트로카를 중심으로 피벗 | **만족** (각도 무관) |
| `angular.y` | 직교 평면에서 피벗 | **만족** (각도 무관) |
| `angular.z` | 캡쳐 시점 샤프트 축 둘레 회전 (초기엔 롤) | **만족** (각도 무관) |
| `linear.z` | 캡쳐 시점 샤프트 축 방향 슬라이드. `+` = 빼기, `−` = 넣기 | **캡쳐 자세에서만** |
| `linear.x` | 샤프트에 수직으로 기구 전체 평행이동 | **위반** |
| `linear.y` | 직교 방향 평행이동 | **위반** |

`angular`가 각도와 무관하게 만족하는 이유: 트로카 점을 중심으로 한 **순수 회전**은 그 점을
정지시키고, 그 점은 기구 위의 물질점이므로 샤프트 축 위에 영원히 남는다. 회전축이 무엇이든
상관없다.

### 축이 기구를 따라가지 않는다 — 중요

트로카 프레임은 **활성화 순간에 캡쳐되어 base에 고정**된다. 기구가 피벗하면 기구는 돌아가지만
명령 축은 그대로다. 그래서 크게 기울인 뒤에는:

- `angular.z`가 더 이상 순수 롤이 아니다 (샤프트 축과 트로카 z축이 어긋남).
- **`linear.z`가 더 이상 삽입이 아니다.** 옆으로 미는 성분이 생겨 RCM을 깬다.

측정치 — 순수 회전으로 22.9° 기울인 뒤 `linear.z = 0.01 m/s`를 3초 주면:

```
트로카 z축(고정) 기준  -> RCM 오차 11.68 mm
현재 샤프트 축 기준    -> RCM 오차  0.00 mm
```

즉 **삽입/후퇴는 캡쳐 자세 근처에서만 안전하다.** 많이 기울인 상태에서 넣고 빼려면 명령축을
현재 샤프트 축에 붙여야 하는데, 지금 구현은 그렇게 하지 않는다.

### 이건 RCM 제약이 아니다

`trocar` 모드는 **명령 좌표계를 바꾸는 것**이지 제약을 거는 게 아니다. 위반하는 명령
(`linear.x/y`, 기울어진 상태의 `linear.z`)이 들어오면 그대로 실행한다. 막거나 순응적으로
흡수하는 장치가 없다. 트로카 위치도 활성화 시 한 번 캡쳐하고 끝이라, 캡쳐 오차나 팬텀
이동을 보정할 피드백이 없다. 실제 트로카 반력도 보지 않는다
(`robot_state`의 `k_f_ext_hat_k`로 관측은 가능).

진짜 RCM은 토크 레벨(τ_task + τ_rcm + τ_null)로 내려가야 한다.

---

## 8. Touch 텔레옵 (RCM 4 DoF 위치제어)

`input_mode: pose`로 띄우면 목표 **tip 위치 + 샤프트 롤**을 받아 1 kHz 루프에서 RCM
서보를 돈다. 각속도를 전부 위치·롤·RCM에서 유도하므로 명령 자유도가 정확히 4개다.

```
r = p_tip − p_rcm,  L = |r|,  u = r/L        트로카→팁 = 샤프트가 향해야 할 방향
a = −R_tip.col(2)                            실제 샤프트 방향

v      = Kp · (p_target − p_tip)             위치 3 DoF (명령)
w_ff   = (u × v) / L                         RCM 피드포워드
w_rcm  = Krcm · (a × u)                      잔여 RCM 오차 보정
w_roll = Kroll · roll_err · a                롤 1 DoF (명령)
```

`w_ff`가 핵심이다. 팁이 움직이면서 샤프트가 트로카에 물려 있으려면 *반드시* 그만큼의
각속도가 필요한데, 이걸 미리 주지 않으면 RCM 오차가 추종지연만큼 항상 남고 P 게인을
올려 메우려다 진동이 난다. 폐루프 시뮬레이션 (`rcmServo` + 스무딩 + 클램프를 그대로 적분):

| 시나리오 | w_ff 있음 | w_ff 없음 |
|---|---|---|
| 20 mm 스텝 | RCM 3.9 mm | 9.8 mm |
| 30 mm 원, 0.25 Hz | **RCM 0.79 mm** | **16.8 mm** |
| 60 mm 삽입 | RCM 0.000 mm | — |

오차 부호 반전 0회 = 진동 없음. 텔레옵과 비슷한 연속 원운동에서 21배 차이가 난다.

**깊이 클램프.** 목표는 트로카 중심 반경으로 `min_depth`~`max_depth`에 갇힌다. 목표가
트로카 **반대편**으로 넘어가면 방향을 보존한 채 크기만 키우는 건 샤프트를 포트에 관통시키라는
명령이 되므로, 그 경우엔 현재 샤프트 방향으로 `min_depth`에 고정한다.

### 실행

```bash
# 1) 브리지 (기기 없으면 fake_touch_bridge.py)
~/Rosota-Simulator/touch_bridge --device "Left Device" --shm touch_bridge

# 2) 팔 — 텔레옵용 config
ros2 launch laparo_twist_controller laparo_twist.launch.py robot_ip:=172.16.0.3 \
  controllers_yaml:=$(ros2 pkg prefix laparo_twist_controller)/share/laparo_twist_controller/config/laparo_teleop.yaml

# 3) 텔레옵
ros2 run laparo_twist_controller touch_teleop_node.py
```

**앞(어두운) 버튼**을 누른 채 움직이면 팁이 따라오고, 떼면 그 자리에 서고 다음 press에서
재앵커된다 (마우스처럼 ratchet). 뗀 뒤 `--release-settle`(0.7 s) 동안은 측정 팁을 따라가며
세우고, 그 다음부터는 **멈춘 그 점을 붙잡는다** (`StationHold`; 팁이 그 점에서
`--release-hold-radius` 5 mm 넘게 벗어나면 놓아주고 그 자리에서 다시 잡는다 — §14 끝,
HISTORY §23). 매핑은 Rosota-Simulator의 텔레옵과 동일하다:
`A_map = tool_frame(a) · R_stylusᵀ`, `p_cmd = anchor_cmd + scale · A_map · (pos − anchor_touch)`.
펜을 미는 방향 = 샤프트 삽입 방향. 펜을 축 둘레로 비틀면 샤프트가 1:1로 롤한다.
`--scale` 기본 1/3, `--roll-scale` 기본 1.0.

**아직 없는 것**: 햅틱 피드백(추종오차 스프링), 그리퍼(뒤 버튼 → STS3215).

---

## 8-1. VLA 출력 모방 모드 (`--vla`)

VLA 정책은 이 노드가 이미 publish하는 것과 **같은 양**(절대 tip target + 롤 증분)을 내놓지만,
스케줄이 다르다. 컨트롤러(C++)는 손대지 않고 입력단만 그 스케줄로 바꿔서, 지금 컨트롤러가
텔레옵이 아니라 정책 출력에도 부드럽게 도는지 본다.

```bash
ros2 run laparo_twist_controller touch_teleop_node.py --vla
```

바뀌는 두 가지:

1. **10 Hz 다운샘플.** 타이머가 `--vla-rate`(기본 10 Hz)로 돌고, 스타일러스도 그 틱에서만
   읽는다. 200 Hz 움직임이 몰래 새어나가지 않게 sample-and-hold 그대로다. 컨트롤러는
   메시지 사이 0.1 s 동안 마지막 target을 잡고 있으므로 ZOH가 된다.
2. **action step마다 앵커 리셋.** `--vla-action-steps`(기본 8, = 0.8 s)마다 클러치를 한 번
   탭한 것과 동일하게 `anchor_touch / anchor_cmd / A_map`을 현재 자세로 다시 잡는다.
   정책이 청크 경계에서 로봇을 다시 관측하고 그 관측 기준으로 델타를 내는 것과 같다.

| 플래그 | 기본 | 뜻 |
| --- | --- | --- |
| `--vla-rate` | 10.0 | action 주파수 [Hz]. 컨트롤러 `command_timeout`(0.3 s)보다 느리면 거부한다 |
| `--vla-action-steps` | 8 | 청크당 action 수. 앵커 리셋 주기 = steps / rate |
| `--vla-anchor-source` | `tip` | `tip` = **측정된** 팁에 재앵커(정책이 보는 값), `cmd` = 마지막 명령에 재앵커 |
| `--vla-clutch-pulse` | off | 롤 기준까지 청크마다 재앵커(클러치 플래그를 한 스텝 0으로) |

### 볼 것: 재앵커 스텝

팁은 명령을 지연 추종하므로, **측정된 팁**에 재앵커하면 그 지연만큼 target이 청크마다
한 번 뒤로 튄다. 노드가 경계마다 그 크기를 찍는다:

```
VLA chunk RE-ANCHOR  tip [0.42, -0.01, 0.31]  target step 1.87 mm
```

이 값이 크면 0.8 s 주기로 감속-재가속이 보인다. `--vla-anchor-source cmd`로 A/B 하면
스텝은 사라지지만 추종 지연이 영영 흡수되지 않는다 (지금 텔레옵의 press 동작과 같다).
실제 정책은 관측 기준이므로 `tip`이 정직한 쪽이고, 이 스텝을 컨트롤러가 삼킬 수 있는지가
이 테스트의 핵심이다.

### 롤은 기본적으로 재앵커하지 않는다

컨트롤러의 롤 채널은 이미 **증분**이고 기준을 샤프트를 따라 parallel transport 한다(§8).
누적값을 0으로 되돌리면 컨트롤러는 그걸 "반대로 그만큼 굴려라"로 읽으므로, 기본은 청크를
넘어 계속 누적하고 클러치 플래그를 1로 유지한다. 진짜 클러치 탭 거동을 보고 싶으면
`--vla-clutch-pulse` — 대신 경계마다 한 action step(0.1 s)의 롤을 버린다.

---

## 9. 안전

- `franka_gripper_setup.md` §4.1: Desk의 TCP가 z = 0.2 m이므로 **Watchman의 속도 감시는
  실제 팁을 반영하지 않는다.** 팁 속도 ≈ 감시값 × 2.59 (517/200, 두 팔 같다).
  `setEE()`는 FCI 쪽 EE만 바꾸며 안전 감시 범위를 바꾸지 않는다. Watchman 한계를
  목표치의 1/2.59로 낮춰 둘 것.
- `set_default_collision_behavior: true`는 공장 임계값을 **완화**한다 (torque 25–35 Nm,
  force 30–40 N). 원치 않으면 `false`로 두고 로봇에 이미 설정된 값을 쓴다.
- 활성화 시 `O_T_EE`가 유효한 자세인지(직교 회전행렬, 원점 아님) 검사하고, 아니면
  활성화를 거부한다.
- 500 mm급 툴은 Franka 일반 사용 범위 밖이다 (같은 문서 §4.3).

---

## 10. 양팔 (bimanual)

왼팔·오른팔이 **같은 제어기, 같은 파라미터**로 돈다. 팔마다 다른 것은 딱 네 가지다:
로봇 IP, 기구의 TCP 길이, 어느 Touch 블록을 읽는지, 어느 서보 보드를 잡는지.

| | 왼팔 | 오른팔 |
|---|---|---|
| FR3 | `172.16.0.3` | `172.16.0.2` |
| 기구 | 그리퍼 | 커터 |
| 플랜지→팁 | 517 mm | 517 mm (2026-09-03 교체 후 동일) |
| `ne_t_ee_z` | −0.317 | −0.317 |
| namespace / arm_prefix | `left` | `right` |
| Touch 블록 | `/dev/shm/touch_bridge` | `/dev/shm/touch_bridge_right` |
| 서보 가동범위 (2026-09-03 실측) | 243.1–276.9° | 201.1–239.5° |
| Watchman 속도 배율 | ×2.59 | ×2.59 |

### 실행

```bash
# 1) 브리지 두 개 (팔마다 하나)
~/Rosota-Simulator/touch_bridge --device "Left Device"  --shm touch_bridge &
~/Rosota-Simulator/touch_bridge --device "Right Device" --shm touch_bridge_right &

# 2) 양팔 전부 — 두 기구 모두 트로카에 10 cm 넣은 상태에서
ros2 launch laparo_twist_controller laparo_dual.launch.py

# 한쪽만
ros2 launch laparo_twist_controller laparo_dual.launch.py arms:=left
# 팔만 (텔레옵·집게 노드 없이)
ros2 launch laparo_twist_controller laparo_dual.launch.py teleop:=false jaws:=false
```

`laparo_dual.launch.py`가 팔마다 띄우는 것: `franka.launch.py`(자기 namespace) →
**`laparo_joint_velocity_controller`** → `world→<arm>_fr3_link0` static TF →
`touch_teleop_node.py` → `jaw_touch_node.py`.

> **2026-08-15**: 기본 제어기가 `laparo_joint_velocity_controller` 로 바뀌었다 (§14).
> 이 절의 나머지 내용(namespace 규칙, franka_ros2 패치, 흰 버튼)은 두 제어기에 똑같이
> 적용된다. 카테시안으로 돌아가려면 `laparo_cartesian.launch.py`.

### 왜 namespace 와 arm_prefix 가 같은 문자열이어야 하나

`arm_prefix` 는 **이름**을 가른다 (`left_fr3_link0`, `left_vx/cartesian_velocity`,
`left_fr3/robot_model`). namespace 는 **노드·토픽·서비스**를 가른다. 둘이 같아야 하는
이유는 제어기가 로봇 파라미터 서비스를 **상대 이름** `service_server/set_tcp_frame` 으로
부르기 때문이다 — 자기 namespace 안에서 풀리는데, franka_hardware 는 그 서버를 arm
prefix 이름의 namespace 에 놓는다.

어긋나면 `on_configure` 가 "service unavailable" 로 5초 만에 죽는다. 죽은 로봇처럼
보이지만 설정 실수다. 그래서 제어기가 시작할 때 직접 대조하고, 어긋나면 무엇을 어떻게
맞추라고 말하고 멈춘다. `laparo_dual.launch.py` 는 한 값을 둘 다에 넘기므로 어긋날 수 없다.

### franka_ros2 로컬 패치 — 업스트림과 갈라진 지점

**`franka_hardware/src/franka_hardware_interface.cpp` 를 고쳤다.** 업스트림은 파라미터
서비스 노드와 액션 노드를 `rclcpp::NodeOptions()` 로 만들어 **항상 `/service_server`,
`/action_server`** 에 고정한다. 팔이 하나면 문제가 없지만 둘이면:

- 두 하드웨어가 **같은 서비스 이름**을 광고한다. `set_tcp_frame` 호출이 먼저 응답한
  쪽으로 간다 — 지금은 두 기구의 TCP 가 같아 져도 값이 우연히 맞지만, 한쪽만
  갈아 끼우는 순간 500 mm 기구에 그 차이만큼의 오차가 조용히 박힌다
- 애초에 겨냥할 수도 없다. namespace `/left` 의 제어기는 상대 이름을
  `/left/service_server/...` 로 푸는데 업스트림은 그걸 만들지 않는다

패치는 arm prefix 로 namespace 를 만든다 (`left_` → `/left`). **prefix 가 비면 업스트림과
글자 그대로 같은 이름**이 나오므로 단일 팔 구성은 전혀 영향받지 않는다.

> `franka_ros2` 를 다시 받으면 이 패치가 사라진다. 증상은 양팔에서만, `on_configure`
> 타임아웃으로 나타난다. `git log -p franka_hardware/src/franka_hardware_interface.cpp`
> 에서 "LOCAL PATCH (Rosota)" 를 찾으면 된다.

### 파라미터는 한 파일에 있다

`config/laparo_teleop.yaml` 하나가 두 팔을 다 먹인다. `/**:` 블록이 **공유되는 제어
법칙**이고, 밑의 `/left/laparo_twist_controller:` / `/right/...` 블록이 팔마다 다른
네 값만 덮어쓴다. namespace 지정 키가 와일드카드를 이긴다 (확인함).

튜닝값을 두 파일에 복사하지 않은 이유는 단순하다 — 그러면 언젠가 갈라지고, 갈라진
쪽이 어느 쪽인지 아무도 모른다.

### 흰 버튼 → 집게/커터 open

시뮬레이터와 같은 바인딩이다: **흰(back) 버튼을 누르고 있으면 열리고, 놓으면 닫힌다.**
앞(어두운) 버튼은 그대로 텔레옵 클러치다.

`jaw_touch_node.py` 가 팔마다 따로 돌면서 손잡이의 STS3215 서보를 몬다. 팔을 모는
노드와 **다른 프로세스**인 이유는, 이쪽은 1 Mbps 시리얼 버스에 블로킹 읽기를 하기
때문이다 — 로봇을 조종하는 루프와 한 몸일 이유가 없다.

가동범위·보드 식별·스톨/과열 판정은 전부 `Actuated_Laparo/servo_control` 것을 그대로 쓴다
(`devices.json`, `servo_calib_*.json`). 다시 구현하면 안전 동작이 두 벌이 되고 갈라진다.

**조가 실제로 도달하는 각도는 `servo_calib_<기구>.json` 의 실측 양 끝**이다 (2026-09-03 재측정).
GUI 에서 `[가동 범위 측정]` 을 다시 하면 다음 노드 시작에 그대로 반영된다 — 맞춰야 할
두 번째 숫자가 없다. `devices.json` 의 `open_deg`/`close_deg` 는 **어느 쪽이 열림인지
방향만** 결정한다. 끝을 더 물리고 싶으면 `--jaw-margin`(도 단위)을 올린다.

```bash
ros2 run laparo_twist_controller jaw_touch_node.py --arm right
ros2 run laparo_twist_controller jaw_touch_node.py --arm left --dry-run   # 서보 안 건드림
```

| 동작 | 이유 |
|---|---|
| 등록된 보드가 없으면 **연결 거부** | 옆 보드는 다른 기구다. 두 가동범위의 중심이 40° 떨어져 있어서, 커터에 그리퍼 리밋을 걸면 하드 스톱을 37° 밀어붙인다 |
| 서보 현재 위치가 그 기구의 실측 범위 밖이면 **거부** | 좌우 보드가 바뀐 것이다. `--force` 로 넘길 수 있지만 그 숫자를 먼저 읽을 것 |
| 시작 시 **현재 위치를 잡고 정지** | 열지도 닫지도 않는다. 첫 press 전까지 움직이지 않는다 — 시작 순간 조직을 물고 있을 수 있다 |
| 스톨 시 **토크를 끊지 않고 그 방향만 리밋** | 롤아웃 중 토크를 끊으면 물고 있던 조직을 놓치고 에피소드가 끝난다. 걸린 각도에서 `--jaw-backoff`(기본 1°) 물러나 그 방향을 막고, **반대 방향과 토크는 그대로** 둔다. 잼의 대가가 에피소드가 아니라 개구량이 된다 |
| 조가 조직을 문 채 과부하면 **닫힘만** 막는다 | 여는 것은 어떤 상황에서도 가능해야 한다. 이 경우엔 후퇴하지 않는다 — 물러나면 그립이 풀린다 |
| 리밋은 **다음 press 에서 해제** | 조작자가 기구를 확인하고 다시 시도하는 것이다. 토픽으로 도는 롤아웃엔 press 가 없으므로 노드가 살아 있는 동안 유지된다 |
| **과열만** 여전히 토크 해제 (그 팔만) | 여기선 서보 자신이 위험하고, 위치를 잡고 있는 것이 계속 열을 만든다. 2초 지속돼야 발동하므로 온도 스파이크로는 안 끊긴다 |
| `--travel-time` 은 시간이지 deg/s 가 아니다 | 두 기구의 실측 가동폭이 34.7° / 35.9° 로 달라서, 같은 deg/s 를 주면 손끝 감각이 달라진다 |

### 팔이 좌우 바뀌어 나오면

케이블도 USB 포트도 기기 이름도 아니다. **어느 `/dev/shm` 블록을 읽느냐**가 전부다.

```bash
python3 ~/Rosota-Simulator/tools/which_touch.py     # 펜 하나만 움직여 본다
cd ~/Rosota-FR3-Control/Actuated_Laparo/servo_control && python devices.py probe
```

### 오른팔 Desk 설정 — 왼팔에서 복사하면 안 된다

이건 코드가 아니라 **로봇에 직접 넣는 값**이라 여기서 해줄 수 없다.
`motorized_laparo_urdf/franka_cutter_setup.md` 를 그대로 따를 것. 특히:

- **COM x, y 의 부호가 왼팔과 반대다** (−0.008485, +0.008485, 0.096). 오른팔 좌표계가
  Z축으로 180° 돌아 있어서다. 관성 텐서는 오히려 **완전히 같다** (ixy 부호까지)
- Watchman 속도 한계는 목표치의 **1/2.59** — 517 mm 로 같아진 지금은 두 팔이 같다
- safe sphere 는 하우징 구의 x, y 부호가 반대다. 커터 문서의 구 z 값은 옛 494 mm
  기구 기준이라, 517 mm 인 지금은 팁 구(z 440, r 95)가 535 mm 까지 덮어 **여유가
  18 mm 로 줄었다** — 덮기는 덮는다

같은 문서 §5 의 검증 5단계를 **오른팔에서 다시** 할 것. 왼팔에서 했어도 소용없다 —
부호가 바뀐 항목이 있어서, 복사 실수는 정확히 거기서 드러난다.

---

## 11. 롤이 빨라지면 끊기던 문제 (2026-08-05)

원인은 가속도가 아니라 **속도**였고, 관절이 아니라 **카테시안 한계**였다.

`franka::kMaxRotationalVelocity = 2.5 rad/s`. 넘으면 펌웨어가 모션을 abort 한다.
이걸 잘라줄 `libfranka::limitRate` 는 franka_hardware 에서 **기본으로 꺼져 있다**
(`robot.hpp`: `cartesian_velocity_command_rate_limit_active_{false}`, 소스 주석도
"Rate limiter is default deactivated"). 즉 우리 명령이 그대로 펌웨어까지 갔다.

예전 값이 어땠나:

| | 값 | franka 한계 대비 |
|---|---|---|
| `max_roll_velocity` | 3.0 | **120 %** |
| `max_angular_velocity` | 4.5 | **180 %** |
| 롤은 공유 상한 *뒤에* 더해지므로 합 | 최대 7.5 | **300 %** |

시뮬레이션(이상 플랜트, 제어기 코드를 그대로 옮긴 것):

```
롤 + 피벗 동시    예전  peak |w| 3.13 rad/s (125 %)   4000 틱 중 3309 틱이 한계 초과
                  지금  peak |w| 2.01 rad/s ( 80 %)   초과 0 틱
순수 빠른 롤      예전  peak |w| 3.00 rad/s (120 %)   3000 틱 중 2286 틱 초과
                  지금  peak |w| 1.80 rad/s ( 72 %)   초과 0 틱
```

**관절 쪽은 원인이 아니었다.** pinocchio 로 그럴듯한 자세 4000 개를 뽑아 확인:

| | 최악 자세 | 지금 값 |
|---|---|---|
| 관절 속도 한계가 허용하는 롤 | 5.26 rad/s | 1.8 |
| 관절 저크 한계가 허용하는 롤 가속 | 5.00 rad/s² | 3.5 |

롤은 사실상 joint 7 혼자 감당한다 (k₇ ≈ 1.00, 나머지 관절 합 0.1 미만). 그래서
`max_roll_acceleration` 은 **3.5 그대로 둔다** — 최악 기준 70 %, 카테시안 회전저크
한계의 41 %. 여기를 낮추면 원인과 무관하게 반응만 둔해진다.

### 바뀐 것

```yaml
max_roll_velocity: 1.8          # 3.0 에서
max_angular_velocity: 2.0       # 4.5 에서
max_total_angular_velocity: 2.0 # 신규 — 최종 게이트
```

`max_total_angular_velocity` 는 롤까지 더한 **합성 각속도 크기**에 걸리는 마지막
관문이다. 이게 없어서 롤이 공유 상한을 지난 뒤 자유롭게 더해지고 있었다.

> **회귀 주의 (2026-08-05, 실기에서 잡힘).** 이 게이트의 첫 버전은 합성 벡터를
> 샤프트 방향으로 분해해서, 그 성분 전체를 매 틱 `roll_rate_applied_` 에 되썼다
> (와인드업 방지 목적). 두 가지가 틀렸다: 피벗 항도 **자기 샤프트 성분을 가진다**
> (평활화된 w 는 지연되므로 *현재* 샤프트에 수직이 아니다), 그리고 되쓰기가
> 클립이 걸렸을 때만이 아니라 매 틱 실행됐다. 결과는 와인드업 방지가 아니라
> **적분기**였다 — 롤을 전혀 주지 않고 팁으로 원을 그리기만 해도
> `roll_rate_applied_` 가 2 초 만에 상한 1.9 rad/s 까지 감기고 방향을 뒤집었다.
> 없는 롤을 만들어내는 것이고, 그게 고주파음과 뒤이은
> `cartesian_motion_generator_joint_acceleration_discontinuity` 였다.
>
> 지금은 피벗과 롤을 **분해하지 않고 끝까지 따로 들고 간다.** 되쓰기는 롤만
> 건드리고, 클립이 없으면 구조적으로 no-op 다. 회귀 테스트: 롤 0 을 준 채 원을
> 그렸을 때 `roll_rate_applied_` 가 0.0000 을 유지해야 한다.

예산이 모자라면 **롤이 양보한다**:

```
수직 성분 = w_ff + w_rcm  : 팁이 움직이는 동안 샤프트를 트로카에 붙들어 두는 데
                            물리적으로 필요한 양. 깎으면 샤프트가 포트를 벗어난다
샤프트 성분 = 롤          : 명령 DoF. 늦춰도 안전하다

roll_budget = sqrt(max_total² − |수직|²)
```

둘 다 균일하게 줄이는 게 언뜻 자연스러워 보이지만, 그건 **안전 제약(RCM)을 조작감과
맞바꾸는** 짓이다.

### 느려진 만큼

| | 예전 | 지금 |
|---|---|---|
| 90° 롤 | 1.20 s | 1.25 s |
| 180° 롤 | 1.75 s | 2.12 s |
| 90° 롤 + 피벗 동시 | 1.20 s | 1.24 s |

90° 는 가속도가 지배해서 애초에 3.0 까지 올라가지도 않는다 — 그래서 4 % 차이뿐이다.
속도 상한이 실제로 무는 건 180° 같은 큰 롤이고, 거기서 21 % 느려진다.
정확히 **"롤을 많이 줄 때"** 만 끊기던 것과 같은 구간이다.

컨트롤러가 시작할 때 `max_total_angular_velocity` 가 2.5 이상이면 거부한다.
아무도 대신 잘라주지 않는 값이라 조용히 지나가게 두면 안 된다.

---

## 12. 종료 시 시작 자세로 복귀

활성화 순간의 팁 자세로 **RCM 을 지키면서** 천천히 되돌아간 뒤 종료한다.

```bash
# 텔레옵을 자기 터미널에서 돌리는 경우 (README §8 단일 팔 구성)
#   -> Ctrl-C 하면 알아서 복귀하고 나간다. --no-park 로 끌 수 있다

# 런치로 돌리는 경우 -> 먼저 park, 끝난 걸 보고 Ctrl-C
ros2 run laparo_twist_controller park_arms.py
ros2 run laparo_twist_controller park_arms.py --arms left
```

**런치에서 Ctrl-C 는 복귀를 해주지 못한다.** `ros2 launch` 는 모든 프로세스에 동시에
신호를 보내므로, 복귀를 *수행하는* 제어기가 요청이 도착하는 바로 그 순간 같이
내려간다. 그래서 `park_arms.py` 가 따로 있다. 끝날 때까지 기다렸다가 전부 도착했을
때만 exit 0 이라, 이렇게 이어 쓸 수 있다:

```bash
ros2 run laparo_twist_controller park_arms.py && echo "이제 Ctrl-C 해도 된다"
```

직접 부를 수도 있다:

```bash
ros2 service call /left/laparo_twist_controller/return_home std_srvs/srv/Trigger
ros2 topic echo /left/laparo_twist_controller/homing_active     # 끝나면 false
```

### 관절 형상은 똑같이 못 돌린다

**팁 자세는 정확히 복원된다. 관절 형상은 보장할 수 없다.** Cartesian velocity
모드에는 여유자유도를 지정할 수단이 없기 때문이다 (HANDOFF §6b — elbow 명령은
이 하드웨어에서 abort 한다). 도착하면 관절별 차이를 로그로 찍어주니, 실제로 얼마나
가까이 왔는지는 숫자로 볼 수 있다.

돌아오는 경로는 팁 공간의 직선이고 그 동안 RCM 이 유지되므로, 나갈 때와 비슷한
경로를 되짚는다. 실측은 아니지만 시뮬레이션에서 복귀 중 최악 RCM 오차는 0.045 mm 였다.

| 시작 위치 | 도달 시간 | 최종 오차 | 복귀 중 최악 RCM 오차 |
|---|---|---|---|
| 36 mm / 45° 벗어남 | 2.04 s | 0.00 mm | 0.045 mm |
| 82 mm / 120° 벗어남 | 4.36 s | 0.00 mm | 0.039 mm |

### 안전

- 복귀 중에는 텔레옵 입력을 **무시한다.** 섞으면 돌아오는 내내 서로 싸운다
- `homing_speed: 0.02` m/s — 텔레옵(0.05)보다 느리다
- `homing_timeout: 30` s 안에 못 가면 포기하고 **정지**한다. 계속 밀지 않는다
- 복귀도 governor·속도상한·평활화·가속가드를 전부 똑같이 통과한다
- 텔레옵 종료 중 Ctrl-C 를 한 번 더 누르면 즉시 나간다. 나가고 싶은 사람이 갇히지 않는다

---

## 13. 한 팔에 입력원은 하나

`touch_teleop_node.py` 는 자기 `target_pose` / `roll_command` 토픽에 **다른
퍼블리셔가 있으면 뜨지 않는다.**

```bash
ros2 run laparo_twist_controller touch_teleop_node.py --arm left
# [FATAL] another node is already driving this arm:
#   /left/laparo_twist_controller/target_pose: 1 other publisher(s)
#   ...
#   Find it:  ros2 topic info /left/laparo_twist_controller/target_pose --verbose
#             ps -ef | grep touch_teleop
```

### 왜 섞이지 않고 번갈아 나가는가

제어기는 `~/target_pose` 의 **마지막 메시지**를 쓴다. 평균을 내지 않는다. 그래서
퍼블리셔가 둘이면 두 목표가 초당 수백 번 교대로 적용된다.

텔레옵 노드는 **클러치를 놓고 있는 동안에도 목표를 계속 쏜다** — 놓은 직후 0.7 s 는
"지금 팁 위치", 그 뒤로는 멈춘 그 점 (그 자리에 서 있으라는 뜻). 그러니 방치된 두 번째 노드는 조용한 게 아니라 200 Hz 로
"제자리로 돌아와"를 외치고 있는 것이다. 실제 증상:

- 앞으로 밀면 **제자리로 끌려온다**
- **잉 하는 고주파음** — 그 뒤집힘 자체
- 그 팔에서만

실제로 겪었다. 원인을 찾는 데 한 세션이 걸렸는데, 설정은 완벽히 정상이었고 팔에도
아무 문제가 없었기 때문이다. 말을 거는 쪽이 셋이었을 뿐이다.
(자세한 사고 기록: `LAPARO_CONTROL_HANDOFF.md` §13)

### 동작

| 시점 | 동작 |
|---|---|
| 기동 시 발견 | 거부하고 종료. 찾는 명령까지 출력 |
| 기동 검사 중 (1.5 s) | 아무것도 publish 하지 않는다 (blocked 로 시작) |
| 실행 중 새로 등장 | publish 중단 + 에러. `command_timeout` 이 팔을 세운다 |
| 사라지면 | 재개하되 클러치를 풀어 다시 앵커하게 한다 |
| `--allow-shared-target` | 해제. 정책(VLA)에 팔을 넘길 때만 |

**싸우느니 놓는다.** 우리가 멈추면 제어기는 남은 하나만 보고, 아무도 안 쏘면
`command_timeout` 이 팔을 세운다.

### 유령 노드 만들지 않기

`ros2 run` 은 파이썬 자식 프로세스를 감싼다. 터미널에서 Ctrl-C 하면 프로세스 그룹
전체에 신호가 가서 괜찮지만, 스크립트에서 `kill -INT <ros2 run PID>` 로 보내면
**래퍼만 죽고 노드는 살아남는다.** 이번 사고가 정확히 그것이었다.

```bash
ps -ef | grep -E "touch_teleop|jaw_touch"       # 남아 있는지
ros2 topic info /left/laparo_twist_controller/target_pose --verbose
```

`ros2 node list` 가 비어 있어도 안심하면 안 된다 — 데몬 캐시가 오래된 목록을 들고
있을 수 있다. `ros2 daemon stop && ros2 daemon start` 후 다시 볼 것.

---

## 14. 관절속도 제어기 (`LaparoJointVelocityController`) — **기본 제어기**

**같은 제어법칙, 다른 출구.** 태스크 층(RCM 서보·게인·필터·제동·롤 예산·최종 각속도
게이트·관절한계 governor)은 `LaparoTwistController` 에서 **한 줄도 바꾸지 않고** 옮겼고
파라미터 값도 같다. 달라지는 것은 마지막 한 걸음뿐이다.

```
                       ...(동일한 태스크 층)...
                                 ↓  ξ = [applied_linear; applied_angular]
  Cartesian:   franka 에 ξ 를 넘긴다        → 펌웨어가 IK 를 푼다
  Joint:       q̇ = J⁺ξ + n(n·(−k∇C(q)))    → IK 가 우리 것이 된다
```

### 왜

카테시안 속도 모드에서는 **elbow 를 명령하지 않으면 펌웨어가 시작 시점 값으로 붙잡는다**
(§6b). 팁이 작업공간을 돌아다니는 동안 여유자유도가 고정된 채 끌려다니니 관절이 점점
나쁜 배치로 몰리고, 결국 governor 가 명령을 죽이거나 펌웨어가 모션을 abort 한다.
elbow 를 되돌리는 길은 막혀 있다 — `CartesianVelocity` + elbow 는 이 하드웨어에서
abort 한다 (§6b, 계측까지 마친 결론).

관절속도로 내보내면 그 문제 자체가 사라진다. 7 자유도 팔의 6 자유도 태스크에서
여유자유도는 정확히 1 이고, `J` 의 널스페이스가 그 전부다. elbow 인터페이스를 아예
claim 하지 않으므로 §6b 의 abort 경로에 들어갈 방법이 없다.

### 비용함수

```
C(q) = −manipulability_gain · log√det(JJᵀ)          특이점에서 멀어진다
     + joint_limit_gain · Σ max(0,(d₀−여유ᵢ)/d₀)²    한계 배리어 — d₀ = 0.9 rad
     − elbow_up_gain · elbow_up(q)                   팔꿈치 방향 (기본 0 = 끔)
```

**자세 튜닝은 팔마다 다르다** (2026-08-15, 실기).

| | `elbow_up_gain` | `posture_limit_activation` | 근거 |
|---|---|---|---|
| **왼팔** (`/**:` 기본) | **1.0** | **0.35** | 실기 최적. **건드리지 말 것** |
| **오른팔** (`/right:`) | **0.3** | **0.9** | 넓은 문턱이 유리, 팔꿈치는 들어올림 |

두 팔은 거울상이 아니라 평행이라 (아래 IK 분지 절) 같은 작업이 두 팔에 다른 관절 배치를
요구한다. 태스크 제어법칙은 여전히 두 팔이 공유하지만, **자세 목표는 팔마다 달라도 된다.**

`elbow_up_gain` 은 **0.2 만 넘으면 즉시 포화한다**:

| gain | elbow_up | 팔꿈치 월드 x | 최소여유 | manip |
|---|---|---|---|---|
| 0.0 | +0.338 | +0.788 | 0.786 | 0.0754 |
| **0.3** (오른팔) | **+0.704** | +0.261 | 0.724 | 0.0620 |
| 1.0 (왼팔) | +0.698 | +0.181 | 0.734 | 0.0636 |

> **한 번 헛디딘 기록.** `elbow_up_gain` 0 + 문턱 0.9 로 바꿨더니 *정적 자세 측정*에서는
> 두 팔 다 좋아 보였는데 (최소여유 +15%/+8%) 실기에서 왼팔이 나빠졌다 — 자세가 조금씩
> 밀리다 governor 에 물려 팔이 느려지고 멈췄다. 문턱이 넓으면 배리어가 늘 깨어 있어
> 자세를 계속 밀고, 그건 §6b 가 이미 기록한 실패다. **수렴한 정적 자세 하나만 비교하면
> 안 잡힌다 — 궤적을 타야 나온다.** 자세 게인을 만질 때는 반드시 궤적 시나리오로 최소여유의
> *시간 추이*를 볼 것. (HANDOFF §17→§18)

**팔꿈치를 들어도 오른팔 팔꿈치는 여전히 오른쪽이다** (월드 x +0.261). 왼쪽으로 보내려면
`elbow_up_axis` 를 base +y 쪽으로 기울인다 (base +y = 월드 −x), 예 `[0.0, 0.5, 0.866]`.

**이것이 J4 작업공간 한계를 넓히지는 않는다.** 피벗 가능 각도는 네 설정 모두 왼팔 35°,
오른팔 25° 로 **동일**하다. 널스페이스가 J4 에 대해 가진 권한은 4.4° 뿐이고, 그 한계는
기하(지렛대 반전)가 정한다.

`elbow_up(q)` 는 (기본값 0 이라 쓰이지 않지만) 어깨(J2)→손목(J6) 선에 수직인 팔꿈치(J4) 성분을 base +z 에 투영하고
어깨→팔꿈치 거리로 나눈 값이다. −1(팔 밑) ~ 0(옆) ~ +1(수직). 길이가 아니라 코사인이라
자세와 무관하게 게인 하나로 통한다. FR3 는 어떤 자세에서도 어깨→팔꿈치가 0.36 m 근처라
분모가 0 이 되는 특이점이 없다.

**배리어는 반드시 휴면이어야 한다.** 항상 켜져 있는 중심화 항으로 넣으면 여유가 41°나
있는 자세에서도 작동하면서 manipulability 와 정반대로 당긴다 — §6b 가 널스페이스 지형을
뜯어보고 잡은 실패다. 관절한계는 매일의 목표가 아니라 가드다.

경사는 중심차분(모델 호출 14회)이라 매 틱 돌리지 않고 `posture_update_divisor` (기본 10,
= 100 Hz) 마다 갱신한다. **투영은 매 틱 한다** — 자세는 천천히 변해도 되지만 널스페이스는
q 를 따라 즉시 변한다.

### 널스페이스를 SVD 로 뽑는 이유

`n` = `V` 의 마지막 열 (6×7 이 rank 6 이면 널스페이스는 1차원). 감쇠 투영자
`I − J⁺_λJ` 를 쓰면 자세 운동이 태스크로 **샌다**: σ = 0.1 인 자세에서 누설이 자세속도의
약 1%, 즉 환자 안에 들어가 있는 팁이 mm/s 단위로 흐른다. SVD 는 정확하다 (시뮬 측정
팁 이동 0.0005 mm).

SVD 널벡터의 부호는 정의되지 않아 틱마다 뒤집힐 수 있는데 (§6b 가 따로 막아야 했던 것),
투영을 `(n·x)n` 로 쓰면 `n` 이 두 번 나오므로 부호가 상쇄된다. 별도 방어가 필요 없다.

**투영은 필터 뒤에 한 번 더 한다 (2026-11-22).** 위의 "정확하다" 는 투영 직후까지만 참이었다.
그 뒤에 `nullspace_smoothing_time` 필터가 벡터째로 붙어 있었고, 필터 상태는 지난 0.2 s 의
널 방향들을 섞은 것이라 이번 틱의 널스페이스 밖으로 3% 가 삐져나왔다 (0.3 rad/s 에서 팁
8 mm/s). 위의 0.0005 mm 는 목표를 고정한 시뮬에서 잰 값이라 위치 루프가 그걸 가렸고,
클러치를 놓으면 — 목표가 팁을 따라가므로 — 그대로 팁이 흘렀다: 6 초에 32 mm. 지금은
`dq_task + n(n·dq_filtered)` 를 내보낸다. 경위와 측정은 HISTORY §23,
검증은 `sim_validation/release_drift.py`.

### 관절 쪽 최종 방어선 — 새로 생긴 위험

카테시안 모드에서는 펌웨어가 IK 를 풀면서 관절 한계도 자기가 지켰다. 여기서는 나쁜 `q̇`
이 그대로 나간다. 게다가 **libfranka 의 rate limiter 는 franka_hardware 에서 꺼져 있다**
(`robot.hpp` `velocity_command_rate_limit_active_{false}`). 그래서 컨트롤러가 직접 재현한다:

| 층 | 무엇 |
|---|---|
| 위치의존 속도 봉투 | `min(v_max, max(0, −offset + √(2·decel·여유)))` — FR3 자신의 공식 |
| 방향보존 균일 스케일 | 관절 하나만 자르면 팁이 딴 데로 간다. 전체를 같은 비율로 줄인다 |
| `limitRate` | libfranka 의 가속도·저크 제한을 그대로 옮김 |

`max_joint_acceleration` 8.0 / `max_joint_jerk` 4000 은 FR3 한계(10 / 5000)의 **천장**이지
응답을 만드는 값이 아니다. 태스크 twist 는 여기 오기 전에 이미 필터와 가속도 캡을 거쳐
매끄럽다. 시뮬 실측 사용량은 `|ddq|` 1.9 / 8.0, `|dddq|` 1082 / 4000, 봉투 17% 다.

### 종료 복귀가 관절 형상까지 되돌린다

§12 는 "관절 형상은 복원되지 않는다 — 구조적 한계" 라고 적어두었다. 그건 카테시안 속도
모드 이야기다. 여기서는 복귀 중 널스페이스를 활성화 시점 `q` 쪽으로 겨눈다
(`homing_restore_posture`, 기본 true). 팁 자세와 관절 형상이 같이 돌아온다.

### 실행 — 2026-08-15부터 이것이 기본 제어기다

```bash
source /opt/ros/humble/setup.bash
source /home/rosota/Rosota-FR3-Control/ros2_ws/install/setup.bash   # 구 워크스페이스보다 나중에

# 1) Touch 브리지 — 팔마다 하나, 각자 다른 shm 블록
~/Rosota-Simulator/touch_bridge --device "Left Device"  --shm touch_bridge
~/Rosota-Simulator/touch_bridge --device "Right Device" --shm touch_bridge_right

# 2) 양팔 — 두 기구 모두 트로카에 10 cm 넣은 상태에서
ros2 launch laparo_twist_controller laparo_dual.launch.py

# 3) 종료 — park 먼저, 그 다음 Ctrl-C
ros2 run laparo_twist_controller park_arms.py --arms left,right
```

| 하고 싶은 것 | 명령 |
|---|---|
| 양팔, 관절속도 (기본) | `laparo_dual.launch.py` |
| 한 팔만 | `laparo_dual.launch.py arms:=left` |
| 한 팔, 컨트롤러 명시 | `laparo_joint.launch.py` (arms 기본 left) |
| **카테시안으로 롤백** | `laparo_cartesian.launch.py` |
| 팔만 (텔레옵·집게 없이) | `laparo_dual.launch.py teleop:=false jaws:=false` |

런치가 텔레옵까지 띄우므로 따로 실행할 필요가 없다. 손으로 붙일 때만 컨트롤러 이름을
넘긴다 — 스크립트 기본값도 2026-08-15부터 관절속도 쪽이라, **카테시안으로 롤백할 때
오히려 명시가 필요하다**:

```bash
ros2 run laparo_twist_controller touch_teleop_node.py --arm left \
    --controller laparo_twist_controller       # 롤백할 때만
ros2 run laparo_twist_controller park_arms.py --arms left \
    --controller laparo_twist_controller
```

두 컨트롤러는 서로 다른 command 인터페이스를 claim 하므로 **동시에 뜰 수 없다** —
ros2_control 이 리소스 충돌로 거절한다. 그게 안전장치다.

**`controller` 와 `controllers_yaml` 은 짝이다.** 하나만 바꾸면 스포너는 멀쩡히
활성화하고 튜닝값 전부가 조용히 C++ 기본값으로 떨어진다 — 에러가 아니라 *다르게
튜닝된 팔*이 된다. `laparo_dual.launch.py` 가 기동 전에 확인하고 거부한다.

`use_fake_hardware` 는 관절속도 모드에서 **지원하지 않는다.** IK 에
`robot_model`/`robot_state` 인터페이스가 필요한데 mock 은 내보내지 않는다.

### 양팔에서 새로 생기는 위험 — 자세항이 팔꿈치를 움직인다

카테시안 모드에서는 여유자유도가 얼어 있어 팔꿈치가 제자리였다. 여기서는 자세항이
팔꿈치를 **적극적으로 옮긴다.** 팁에는 안 보이지만 링크는 움직이고, 이 코드에는
자기충돌 회피가 없으며 (§9) 반대쪽 팔의 존재를 전혀 모른다.

`elbow_up` 항 자체는 대체로 도움이 된다 — 팔꿈치를 세우면 두 팔이 만나는 작업공간
가운데에서 멀어진다. 그래도 처음 양팔로 돌릴 때는 **기구를 트로카에서 뺀 채**
`teleop:=false jaws:=false` 로 띄워 `~/posture` 부터 볼 것.

### 팔꿈치 방향은 `elbow_up_axis` 가 아니라 **IK 분지**로 정해진다

오른팔만 J6 이 이상하고 팔꿈치가 왼팔 쪽으로 눕는 증상을 겪었다. 원인은 파라미터가 아니다.

두 베이스의 `base_rpy` 가 **둘 다** `0 0 1.5707963` 이다 — 두 팔은 거울상이 아니라
**평행**이다. 그런데 트로카는 각 팔의 base frame 에서 y 부호가 반대로 보인다
(좌 `(0.30,−0.32,0.05)` / 우 `(0.30,+0.32,0.05)`). 오른팔을 왼팔과 같은 모양으로 세워두면
**잘못된 IK 분지**에 들어가고, 거기서 J6 이 하한(0.4398)에 눌린다 — J6 은 7개 관절 중
**유일하게 범위가 0 을 지나지 않아서** 반대쪽으로 넘어가 풀 수가 없다.

`elbow_up_axis` 를 `[0,0,1]`→`[0,−1,0]` 까지 90° 돌려도 팔꿈치 방향이 −0.552 에서
**꿈쩍도 안 했다.** 자세항은 self-motion 다양체(1차원) 위를 미끄러질 뿐이라 분지를 못
건넌다. 그래서 팔별 `elbow_up_axis` 오버라이드는 넣지 않는다.

**해법: 오른팔을 거울상 자세로 세워둘 것 — 왼팔 자세에서 J1, J7 부호만 뒤집는다.**

| | J1 | J2 | J3 | J4 | J5 | J6 | J7 |
|---|---|---|---|---|---|---|---|
| 왼팔 | **−0.82** | −0.38 | 0.00 | −2.13 | 0.00 | 1.74 | **+2.51** |
| 오른팔 | **+0.82** | −0.38 | 0.00 | −2.13 | 0.00 | 1.74 | **−2.14** |

| | 잘못된 분지 | **거울상 분지** |
|---|---|---|
| 팔꿈치 월드 x | −0.552 (왼쪽) | **+0.407 (오른쪽)** |
| J6 / 여유 | 0.762 / 0.322 | **1.742 / 1.302** |
| 최소 관절여유 | −0.044 (한계 밖) | **+0.913** |
| 30 s 원뿔 스윕 팁오차 | 16.88 mm | **7.68 mm** |

활성화 시 최소 관절여유가 0.35 rad 아래면 컨트롤러가 경고를 찍는다
(`Activated in a CRAMPED posture: joint N has only ... rad of room`).
**그 경고가 뜨면 다시 세울 것** — 자세항은 분지를 못 바꾸므로 저절로 풀리지 않는다.
자세한 것은 `LAPARO_CONTROL_HANDOFF.md` §16.

### 진단 토픽

`~/posture` (`Float64MultiArray`, 14개):

| 인덱스 | 값 |
|---|---|
| 0 | manipulability `√det(JJᵀ)` |
| 1 | `σ_min` — 특이점까지의 거리 |
| 2 | `elbow_up` −1(아래) ~ +1(수직) |
| 3 | 최소 관절 여유 [rad] |
| 4 | governor scale (1.0 = 무제한) |
| 5 | `|dq_null|` 자세항이 지금 얼마나 미는가 [rad/s] |
| 6 | 속도 봉투 사용률 (1.0 = 한계) |
| 7..13 | 명령 관절속도 7개 [rad/s] |

```bash
ros2 topic echo /left/laparo_joint_velocity_controller/posture
```

### 검증 (`sim_validation/posture_nullspace.py`)

FR3 기구학은 `franka_description` 의 `kinematics.yaml` 그대로 (ready 자세 플랜지
[0.307, 0, 0.590] 로 대조 확인). **아래 표는 기구학 시뮬이다 — 실기 측정이 아니다.**
제어기 자체는 2026-08-15 에 양팔 실기 동작이 확인됐지만, 시뮬이 통과시킨 것을 실기가
두 번 잡았다 (IK 분지 §16, 늘 켜진 배리어가 자세를 미는 것 §18). **이 표를 근거로
자세 게인을 바꾸지 말 것** — 정적 수렴 자세 비교로는 §18 이 안 잡힌다.
비교 대상 셋은 같은 태스크 twist, 같은 governor, 같은 rate limiter 를 지난다.
`frozen` = q3 고정 = 지금 카테시안 모드가 하는 일.

**A. 손으로 세팅한 자세에서 30 mm 원뿔 스윕 + 40 mm 삽입, 30 초**

| | frozen (현행) | min-norm | **posture (신규)** |
|---|---|---|---|
| 최소 관절여유 | 0.154 | 0.162 | **0.254** rad |
| elbow_up 최종 | 0.556 | 0.187 | **0.578** |
| governor 최소 scale | 0.443 | 0.462 | **0.726** |
| 팁 오차 최대 | 10.18 | 9.82 | **6.42** mm |
| `|ddq|` / `|dddq|` | 1.51 / 1347 | 1.51 / 1570 | 1.93 / 1082 |

자세항이 관절을 한계에서 떼어놓으니 **governor 가 덜 문다 → 팁 추종이 오히려 좋아진다**
(최대 오차 10.2 → 6.4 mm). 이게 사용자가 겪던 "한계 근처에서 무거워지고 에러 난다" 의
정확한 반대편이다.

**B. 이미 최적인 자세에서 출발** — 셋이 사실상 동일 (팁 오차 4.6~4.7 mm).
자세항이 할 일이 없으면 **아무것도 하지 않는다**. 이게 중요한 null 결과다.

**C. 관절 한계 구석에 몰아넣고 팁 정지 (15 초)**

| | frozen | min-norm | **posture** |
|---|---|---|---|
| 최소 관절여유 | 0.006 → 0.006 | 0.006 | **0.000 → 0.541** rad |
| elbow_up | 0.365 | 0.365 | **0.575** |
| 팁 이동 | 0.000 | 0.000 | **0.000 mm** |

§6b 가 "**예방이지 회복이 아니다.** 이미 나쁜 배치로 몰린 팔은 되돌리지 못한다" 라고
적어둔 구멍이 이것으로 메워진다. 클러치를 떼고 팔을 다시 잡을 필요가 없다.

**D. 팔꿈치를 아래로 내려놓고 회복** — `elbow_up` −0.081 → **+0.575** (gain 1.0),
관절여유 0.253 → 0.556, 팁 이동 0.000 mm.

**E. 트로카를 얼마나 멀리 둘 수 있나** — 이건 제어기가 아니라 **기하의 한계**이고
`frozen` 도 똑같이 당한다. 기구가 트로카를 지렛대 삼는 0.516 m 막대라, 팁이 30 mm 움직이면
**플랜지는 약 4배**를 휘두른다.

| 팁 위치 (base) | 플랜지 도달거리 | σ_min 최악 (frozen / posture) | 팁 오차 평균 (frozen / posture) |
|---|---|---|---|
| (0.25, −0.25, 0.08) | 0.441 m | 0.115 / 0.114 | 4.9 / 4.7 mm |
| (0.30, −0.32, 0.05) | 0.497 m | 0.045 / 0.045 | 4.7 / 4.7 mm |
| (0.35, −0.36, 0.03) | 0.545 m | **0.00005 / 0.00000** | **100 / 88 mm** |
| (0.393, −0.40, 0.02) | 0.596 m | **0.00009 / 0.00001** | **169 / 254 mm** |

**플랜지 도달거리 0.50 m 안쪽에 들어오게 트로카를 놓을 것.** 0.545 m 부터는 30 mm 원뿔
스윕이 팔을 완전히 편 특이점으로 밀어넣고, 거기서는 자세항도 도움이 안 된다 (오히려
`frozen` 보다 나쁘다 — 특이점에서는 널스페이스 자체가 무의미해진다).

### 부수적으로 확인된 것: 원뿔 경로는 joint 7 을 감는다

명령 각속도에 샤프트 축 성분이 없으므로 (RCM 항 둘 다 축에 수직) 공구 프레임은 샤프트를
따라 **평행이동**한다. 닫힌 원뿔을 돌면 홀로노미가 남아 joint 7 이 한 방향으로 감긴다.
측정: 30 mm 원 3바퀴에 −0.173 rad, 같은 크기 평면 스윕은 +0.010 rad.

**두 컨트롤러 모두 해당된다** — 태스크가 그렇게 정의돼 있어서지 IK 때문이 아니다.
여유자유도로도 못 고친다 (joint 7 은 태스크가 결정한다). 한 방향으로 계속 원을 그리면
joint 7 여유를 확인할 것. `~/posture` 의 인덱스 3 이 그것이다.

### 계산 비용

1 kHz 루프에서 Eigen 부분: IK 코어(SVD + 태스크 해 + 널스페이스) 3.55 µs, governor
0.14 µs, 자세 경사 0.17 µs (10틱 분할 상환) — 합쳐 1 ms 예산의 0.4%. franka 모델 호출이
따로 붙는다 (틱당 zeroJacobian 1회, 10틱마다 jacobian 14 + pose 42회).

**RT 안전**: `JacobiSVD` 를 멤버로 들고 `on_activate` 에서 미리 크기를 잡는다.
`EIGEN_RUNTIME_NO_MALLOC` 으로 5000 틱을 돌려 **힙 할당 0** 을 확인했다.

### 손대기 전에 알아야 할 것

- `brake_lag_margin` 0.10 은 franka **카테시안 모션 제너레이터의 추종 지연**을 덮으려고
  넣은 값이다. 관절속도 모드에는 그 제너레이터가 없으므로 이 값은 이제 감속을 조금
  **일찍** 시작시킨다 (늦게가 아니라). 응답이 굼뜨면 여기부터 볼 것.
- 자세 운동은 팁에 안 보이지만 **링크는 움직인다.** 양팔이나 환자와의 간섭은 이 코드가
  모른다. `max_nullspace_velocity` (기본 0.3 rad/s) 가 그 속도를 정한다.
- `posture_when_idle` 은 기본 false 다. 아무도 안 잡고 있는데 팔이 혼자 자세를 바꾸는 건
  환자 옆에서 공짜가 아니다.
- **`posture_requires_clutch` (기본 true, 2026-11-22) — 클러치를 뗀 동안에는 자세항이 안 돈다.**
  이 자리에는 원래 "클러치를 떼도 텔레옵이 계속 publish 하므로 클러치 아웃 중에 자세가
  회복되는 것은 그대로 된다 — 그게 §6b 가 아쉬워하던 회복 기회다" 라고 적혀 있었고, 그건
  의도한 동작이었다. 뒤집었다: 그 회복이 곧 "손을 뗐는데 팔이 1 rad 움직인다" 였고, 회복
  기회는 **클러치를 잡고 손을 가만히 두는 것**으로 그대로 남으며, 60 s 래칫 세션에서 잰
  σ_min·관절여유는 게이트가 있으나 없으나 같았다 (HISTORY §23 의 표). 예전 동작이 필요하면
  YAML 에서 `posture_requires_clutch: false` — 재투영과 `StationHold` 덕에 그래도 팁은 안
  움직이고, 팔꿈치만 움직인다.
- `elbow_up_axis` 는 **로봇 base frame** 기준이다. 이 셀은 base 가 테이블 위에 yaw 만 돌아
  앉아 있어 base +z 가 곧 월드 +z 다. 베이스를 기울여 달면 고쳐야 한다.
- 태스크 층 값을 고칠 일이 있으면 `laparo_teleop.yaml` 과 `laparo_joint_teleop.yaml` 을
  **반드시 같이** 고칠 것. 두 파일이 같아야 한다는 것이 이 설계의 전제다.
