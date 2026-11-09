# 측정 기록 (2026-11-10, 실기 오른팔, 구멍 15 cm, 손목 지연 20+80 ms)

| 파일 | 내용 | 가진 프로그램 |
|---|---|---|
| `coord_20261110_010739*` | **6 자유도 전체** (앞뒤/좌우/상하/방향 2/롤, 0.2~1.8 Hz) | `../results/pen_20261110_010731.json` |
| `coord_20261110_010452*` | 첫 시험: 앞뒤만, 진폭 절반 | `../results/pen_20261110_010448.json` |
| `coord_20261110_010739_e2e.json` | 6 자유도 분석 결과 (e2e_analyze.py 출력) | |

`coord_*.csv` = upper_teleop 매 틱 기록, `*_servo.csv` = 서보 폴링/명령 (시각 그대로). 다시 분석하려면:

```bash
gunzip -k coord_20261110_010739.csv.gz coord_20261110_010739_servo.csv.gz
/usr/bin/python3 ../e2e_analyze.py coord_20261110_010739.csv --program ../results/pen_20261110_010731.json
```
