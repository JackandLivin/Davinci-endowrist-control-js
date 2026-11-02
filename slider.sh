#!/usr/bin/env bash
# 엔도리스트 슬라이더 (단독). conda 와 상관없이 시스템 python, 엔도리스트 보드 자동 지정.
cd "$(dirname "$0")"
exec /usr/bin/python3 new_axis_slider.py --port /dev/serial/by-id/usb-1a86_USB_Single_Serial_5B3D048071-if00 "$@"
