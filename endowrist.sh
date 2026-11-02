#!/usr/bin/env bash
# Touch 펜 -> 엔도리스트 (FR3 와 같이 쓸 때). 인자는 fr3_endowrist.py 와 같음 (--check, --sim ...)
cd "$(dirname "$0")"
exec /usr/bin/python3 fr3_endowrist.py --port /dev/serial/by-id/usb-1a86_USB_Single_Serial_5B3D048071-if00 "$@"
