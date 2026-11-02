"""align_origin.py  -  모터를 '원점 자세'(스크린샷 상태)로 천천히 정렬하고 끝낸다.

    py -3 align_origin.py

new_motor_slider.py 의 Bus / 설정을 그대로 쓴다.
"""
import time

from new_motor_slider import ALIGN_ACC, ALIGN_SPEED, BAUD, PORT, TORQUE_LIMIT, Bus

# ID -> 원점 step (슬라이더 화면의 실측값)
ORIGIN = {1: 2026, 2: 2113, 3: 2096, 4: 2090}


def main() -> None:
    bus = Bus(PORT, BAUD)
    try:
        for mid, step in ORIGIN.items():
            if not bus.ping(mid):
                print(f"ID {mid} 응답 없음 - 건너뜀")
                continue
            bus.set_limit(mid, TORQUE_LIMIT)
            bus.move(mid, step, ALIGN_SPEED, ALIGN_ACC)   # 목표 먼저
            bus.set_torque(mid, True)                      # 그 다음 토크 ON
            print(f"ID {mid} -> step {step}")
        time.sleep(3)
        for mid in ORIGIN:
            r = bus.pos_load(mid)
            print(f"ID {mid} 실측 {'-' if r is None else r[0]}")
    finally:
        bus.close()


if __name__ == "__main__":
    main()
