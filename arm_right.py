"""오른팔 엔도리스트 - 포트와 캘리브레이션 값.

new_axis_calib.py --arm right 가 [분석 행렬 적용] 때 아래 ORIGINS / MATRIX / MOTOR_LIMIT 줄을
자동으로 고쳐 쓴다 (줄 형식을 바꾸지 말 것). 원자료는 calib_axis_right.json.

모터 ID (양팔 같음): 1 Pitch, 2 셰프트(Roll), 3 왼쪽 Jaw, 4 오른쪽 Jaw
"""

PORT_WINDOWS = "COM3"
PORT_LINUX = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B3D048071-if00"   # 보드 시리얼 번호 고정

ORIGINS = [2025, 2075, 2124, 2126]   # 모터 0도 자리 [step]

#            Roll      Pitch     Yaw       Grip
MATRIX = [[ +0.0000,  -1.0428,  +0.0000,  +0.0000],     # 모터1 Pitch
          [ -0.6345,  +0.0000,  +0.0000,  +0.0000],     # 모터2 셰프트
          [ +0.0000,  -0.6887,  +1.2360,  -0.4568],     # 모터3 왼쪽 Jaw
          [ +0.0000,  -0.7169,  +1.2527,  +0.4252]]     # 모터4 오른쪽 Jaw

# 한계 점에서 잰 모터 변위 [도, 원점 기준] (최소, 최대).
MOTOR_LIMIT = [(-74.8, 71.2),     # 모터1 Pitch <- Pitch +-70 한계 점
               (-112.3, 116.1),     # 모터2 셰프트 <- Roll +-180 한계 점
               (-117.3, 117.5),     # 모터3 왼쪽 Jaw <- Yaw +-95 한계 점
               (-121.6, 116.4)]     # 모터4 오른쪽 Jaw <- Yaw +-95 한계 점
