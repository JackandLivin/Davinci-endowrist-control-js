"""왼팔 엔도리스트 - 포트와 캘리브레이션 값.

new_axis_calib.py --arm left 가 [분석 행렬 적용] 때 아래 ORIGINS / MATRIX / MOTOR_LIMIT 줄을
자동으로 고쳐 쓴다 (줄 형식을 바꾸지 말 것). 원자료는 calib_axis_left.json.

2026-11-23 상태: 원점(ORIGINS) 과 Grip 열은 왼팔에서 잰 값이다. Roll / Pitch / Yaw 열은 오른팔 값 그대로이고,
한계 점(calib_axis_left.json 의 limits) 은 오른팔 기록을 옮긴 것이라 MOTOR_LIMIT 은 왼팔 기구에서 직접 잰
한계가 아니다 - 왼팔 한계 점을 재기 전에는 축 끝(Roll +-180, Pitch +-70, Yaw +-95) 근처를 조심할 것.

모터 ID (양팔 같음): 1 Pitch, 2 셰프트(Roll), 3 왼쪽 Jaw, 4 오른쪽 Jaw
"""

PORT_WINDOWS = "COM4"
PORT_LINUX = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B90149023-if00"   # 보드 시리얼 번호 고정

ORIGINS = [2050, 2010, 2003, 2047]   # 모터 0도 자리 [step]

#            Roll      Pitch     Yaw       Grip
MATRIX = [[ +0.0000,  -1.0428,  +0.0000,  +0.0000],     # 모터1 Pitch
          [ -0.6345,  +0.0000,  +0.0000,  +0.0000],     # 모터2 셰프트
          [ +0.0000,  -0.6887,  +1.2360,  -0.4480],     # 모터3 왼쪽 Jaw
          [ +0.0000,  -0.7169,  +1.2527,  +0.4254]]     # 모터4 오른쪽 Jaw

# 한계 점에서 잰 모터 변위 [도, 원점 기준] (최소, 최대).
MOTOR_LIMIT = [(-75.0, 71.0),     # 모터1 Pitch <- Pitch +-70 한계 점
               (-109.0, 119.4),     # 모터2 셰프트 <- Roll +-180 한계 점
               (-113.4, 121.5),     # 모터3 왼쪽 Jaw <- Yaw +-95 한계 점
               (-121.6, 116.5)]     # 모터4 오른쪽 Jaw <- Yaw +-95 한계 점
