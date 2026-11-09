# 끝단 6 자유도 레이턴시 (2026-11-10)

방법은 기존 FR3 도구(`~/Rosota-FR3-Control/.../latency_analyze.py`)와 같다: 한 구간 = 한 주파수 사인,
정합 필터로 이득/위상, `H = e^{-sL}/(1+sT)` 적합 (`fit_delay_lag` 를 그대로 가져다 씀). 기준값은 기존
오른팔 결과 `sweep_right_20261104_214856_results.json` (FR3 팁 L 80.5 / T 210.0 ms).

가짜 펜(`pen_sweep.py`)이 touch_bridge 와 같은 공유 메모리를 다른 이름으로 써서 상위 제어기 전체를 가진한다.
축 6 개: `px` 앞뒤 / `py` 좌우 / `pz` 상하 (집게 끝, FR3 베이스) · `rx` `ry` 방향 · `rz` 롤 (펜 몸통 축).
주파수 0.2 / 0.4 / 0.7 / 1.1 / 1.8 Hz, 약 5 분. 진폭: 위치 ≤ 8 mm·20 mm/s, 회전 ≤ 12°·0.6 rad/s (`--dry-run` 으로 확인).

## 실행

시작 전: 평소처럼 (집게 끝 구멍 15 cm, 손목 곧게, CRAMPED 없음). 진짜 펜은 거치대에 꽂아 둔다 (기준 자세를 복사).

```bash
# 터미널 1, 2 = 평소대로 (touch_bridge, run_fr3_right_15cm.sh)
# 터미널 4 — 가짜 펜 (Enter 를 기다림)
cd ~/Endowrist/Rosota-Upper-Control-v2/latency && /usr/bin/python3 pen_sweep.py
# 터미널 3 — 상위 제어기를 가짜 펜 이름으로
~/Endowrist/Rosota-Upper-Control-v2/run_upper_right.sh --shm touch_sweep_right --no-align-start
```

창: [현재 자리에서 토크 ON] → [펜 제어 켜기] → 터미널 4 에서 Enter (= 앞 버튼, 추종 시작) → 5 분 가진 →
끝나면 터미널 4 에서 Enter (= 앞 버튼 두 번째: 손목 0 → FR3 복귀) → 터미널 4 Ctrl-C.
중간에 멈추기: 터미널 4 Ctrl-C 한 번 = 1 s 동안 기준 자세로 돌아감, 두 번 = 쓰기 멈춤 → 상위 제어기가 펜 끊김으로 그 자리에 섬.
축 일부만: `pen_sweep.py --axes px py pz` / `--axes rx ry rz`.

## 분석

```bash
/usr/bin/python3 e2e_analyze.py            # 가장 최근 logs/coord_*.csv + 시각이 겹치는 results/pen_*.json
```

나오는 것: 6 자유도 축별 L/T 와 주파수별 레이턴시, FR3 만(cmd→tip), 손목 경로(out→서보), 섞임(위치 가진 때
방향 흔들림 = 피벗 보상 잔차, 회전 가진 때 끝 위치 흔들림 = 레버 보상 잔차), 위치 vs 방향 차이와 그것을 맞추는
`--wrist-delay / --wrist-tau`. 가진 프로그램 없이 손으로 움직인 기록을 주면 상호상관 참고값만 낸다.

손목 실측 시각은 `upper_teleop.py` 가 새로 남기는 `logs/coord_*_servo.csv` (폴링 시각 그대로)를 쓴다.
그 파일이 없는 예전 기록은 창 값 `meas_*` 를 쓰는데, 수십 ms 묵어서 손목이 그만큼 늦게 나온다.

## 파일

| 파일 | |
|---|---|
| `pen_sweep.py` | 가짜 펜 가진 (6 축) |
| `e2e_analyze.py` | 끝단 6 자유도 분석 |
| `sweeplib.py` | 구간, 정합 필터, 적합 (기존 latency_analyze 사용) |
| `wrist_sweep.py`, `wrist_analyze.py` | (보조) 손목 4 축만 서보 직접 스윕. `wrist_analyze.py --selftest` |
