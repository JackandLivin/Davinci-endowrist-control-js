"""set_id.py  -  서보의 ID 를 정한다. 제일 먼저 하는 일.

왜 먼저인가
-----------
공장 출하 서보는 전부 같은 ID(보통 1)를 갖고 있다. 그 상태로 네 개를
한 버스에 물리면 **하나를 부르면 넷이 동시에 대답한다.** 패킷이 겹쳐서
통신 자체가 깨지고, 그게 cmd 창에 오류로 나타난다.

그래서 ID 를 나눠 주기 전에는 아무것도 할 수 없다. 정렬(center180)도,
캘리브레이션도 그다음이다.

    이 프로젝트가 기대하는 ID:  config.py 의 MOTOR_IDS


핵심 규칙
---------
**--set 은 서보를 하나만 연결한 채로 한다.** 여러 개가 같은 ID 로 붙어
있으면 어느 놈에게 쓰는지 알 수 없고, 넷이 한꺼번에 같은 새 ID 를
받아버린다. 하나 꽂고 -> 번호 주고 -> 빼고 -> 다음 것, 이 순서다.

쓰는 법
-------
    py -3 set_id.py                  버스를 훑어 누가 있는지 본다.
                                     하나만 붙어 있으면 그 번호를 알려주고
                                     바로 새 번호를 물어본다 (Enter = 그대로)
    py -3 set_id.py --scan-all       0~253 전부 (느리지만 확실)
    py -3 set_id.py --baud-scan      통신속도까지 바꿔 가며 찾는다
    py -3 set_id.py --set 4          지금 붙은 서보 하나를 4번으로
    py -3 set_id.py --from 1 --to 2  현재 1번인 것을 2번으로 (명시)
    py -3 set_id.py --no-prompt      물어보지 않고 스캔 결과만 본다

ID 는 EEPROM 이라 전원을 껐다 켜도 남는다.
"""
from __future__ import annotations

import argparse
import sys

import config as cfg
from sts3215 import STS3215, available_ports

# ---- EEPROM 주소 (STS3215) ----
REG_ID = 5
REG_LOCK = 55        # 0 = EEPROM 쓰기 허용, 1 = 잠금

# 서보가 쓸 수 있는 ID. 254 는 브로드캐스트라 못 쓴다.
ID_MIN, ID_MAX = 0, 253

# 빠른 스캔 범위. 공장 기본이 1 이라 대개 여기서 다 나온다.
QUICK_MAX = 30

# STS3215 가 낼 수 있는 통신속도. --baud-scan 이 위에서부터 훑는다.
BAUDS = [1000000, 500000, 250000, 128000, 115200, 76800, 57600, 38400]


def open_bus(port, baud):
    try:
        return STS3215(port, baud)
    except Exception as exc:
        print()
        print(f"  포트 {port} 를 열지 못했습니다: {exc}")
        ports = available_ports()
        if ports:
            print()
            print("  지금 쓸 수 있는 포트:")
            for line in ports:
                print(f"      {line}")
            print()
            print("  config.py 의 COM_PORT 를 고치거나 --port 로 넘기세요.")
        else:
            print()
            print("  시리얼 포트가 하나도 없습니다. USB 연결을 확인하세요.")
        return None


def scan(bus, hi):
    """0..hi 를 ping 해서 대답한 ID 목록."""
    found = []
    for mid in range(ID_MIN, hi + 1):
        if bus.ping(mid):
            found.append(mid)
    return found


def show(found):
    want = list(cfg.MOTOR_IDS)
    print(f"\n  응답한 ID: {found if found else '없음'}")
    print(f"  기대하는 ID (config.MOTOR_IDS): {want}")

    if not found:
        print("\n  아무도 대답하지 않았습니다. 확인할 것:")
        print("    - 서보 전원 (신호선만으로는 대답 못 합니다)")
        print("    - 통신속도. --baud-scan 으로 다른 속도를 훑어보세요")
        print("    - 배선 방향, 커넥터 접촉")
        return False

    if found == want:
        print("\n  ✓ 그대로 쓰면 됩니다. 다음: 0_center180.bat")
        return True

    missing = [m for m in want if m not in found]
    extra = [m for m in found if m not in want]
    if missing:
        print(f"\n  ⚠ 없는 ID: {missing}")
    if extra:
        print(f"  ⚠ 예상 밖 ID: {extra}")

    if len(found) == 1:
        print(f"\n  하나만 붙어 있습니다 (ID {found[0]}).")
        print(f"  번호를 주려면:  py -3 set_id.py --set <번호>")
        print(f"  줄 번호 후보: {want}")
    elif len(found) < len(want):
        print("\n  일부만 대답합니다. 나머지는 아직 같은 ID 로 겹쳐 있거나")
        print("  연결이 안 된 것입니다. 하나씩 꽂아 번호를 주세요.")
    return False


def ask_new_id(old, want):
    """지금 붙은 서보의 번호를 보여 주고 새 번호를 묻는다.

    Enter 만 치면 그대로 두고 끝낸다. 번호가 아닌 걸 치면 다시 묻는다.
    파이프로 돌려서 입력이 없으면(EOF) 건드리지 않는다.
    """
    print()
    print(f"  지금 붙어 있는 서보의 번호: ID {old}")
    print(f"  이 프로젝트가 기대하는 번호: {want}")
    while True:
        try:
            raw = input(f"  새 번호 ({ID_MIN}~{ID_MAX}, Enter = 그대로 {old}): ").strip()
        except EOFError:
            print()
            return None
        if not raw:
            return None
        try:
            new = int(raw)
        except ValueError:
            print("    숫자를 넣으세요.")
            continue
        if not (ID_MIN <= new <= ID_MAX):
            print(f"    ID 는 {ID_MIN}~{ID_MAX} 입니다. 254 는 브로드캐스트라 못 씁니다.")
            continue
        return new


def write_id(bus, old, new):
    """old 번 서보의 ID 를 new 로. EEPROM 이라 락을 풀고 쓴다."""
    if not bus.ping(old):
        print(f"  ID {old} 이 대답하지 않습니다.")
        return False
    if old == new:
        print(f"  이미 {new} 번입니다.")
        return True

    if bus.ping(new):
        print(f"  ⚠ ID {new} 을 이미 다른 서보가 쓰고 있습니다. 중복은 안 됩니다.")
        return False

    ok = (bus._write_byte(old, REG_LOCK, 0)        # 락 해제
          and bus._write_byte(old, REG_ID, new)    # ID 기록
          and bus._write_byte(new, REG_LOCK, 1))   # 새 ID 로 다시 잠금
    if not ok:
        print(f"  쓰기 중 응답이 끊겼습니다. {old} -> {new}")

    if bus.ping(new):
        back = bus.read_reg(new, REG_ID, 1)
        print(f"  ✓ ID {old} -> {new}   (되읽기 {back})")
        return back == new
    print(f"  ✗ {new} 번이 대답하지 않습니다. 실패했습니다.")
    return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=cfg.COM_PORT)
    ap.add_argument("--baud", type=int, default=cfg.BAUDRATE)
    ap.add_argument("--scan-all", action="store_true",
                    help=f"{ID_MIN}~{ID_MAX} 전부 훑는다 (느림)")
    ap.add_argument("--baud-scan", action="store_true",
                    help="통신속도를 바꿔 가며 찾는다")
    ap.add_argument("--set", type=int, default=None, metavar="ID",
                    help="지금 붙은 서보 하나를 이 번호로 (하나만 연결할 것)")
    ap.add_argument("--no-prompt", action="store_true",
                    help="번호를 묻지 않고 스캔 결과만 보여 준다")
    ap.add_argument("--from", dest="src", type=int, default=None, metavar="ID")
    ap.add_argument("--to", dest="dst", type=int, default=None, metavar="ID")
    args = ap.parse_args()

    hi = ID_MAX if args.scan_all else QUICK_MAX

    # ---- 통신속도 훑기 ----
    if args.baud_scan:
        print(f"\n  포트 {args.port} - 통신속도를 바꿔 가며 ID {ID_MIN}~{hi} 를 찾습니다.")
        hit = False
        for baud in BAUDS:
            bus = open_bus(args.port, baud)
            if bus is None:
                return 1
            found = scan(bus, hi)
            bus.close()
            mark = f"  <- 여기 있습니다" if found else ""
            print(f"    {baud:>8} bps : {found if found else '-'}{mark}")
            if found:
                hit = True
        if not hit:
            print("\n  어느 속도에서도 대답이 없습니다. 전원과 배선을 확인하세요.")
            return 1
        print(f"\n  config.py 의 BAUDRATE 는 지금 {cfg.BAUDRATE} 입니다.")
        print("  위에서 찾은 속도와 다르면 그 값으로 고치세요.")
        return 0

    bus = open_bus(args.port, args.baud)
    if bus is None:
        return 1
    print(f"\n  포트 {args.port} @ {args.baud}bps   ID {ID_MIN}~{hi} 를 훑습니다...")
    found = scan(bus, hi)

    # ---- 명시적 변경 ----
    if args.src is not None or args.dst is not None:
        if args.src is None or args.dst is None:
            print("\n  --from 과 --to 를 같이 주세요.")
            bus.close()
            return 1
        if not (ID_MIN <= args.dst <= ID_MAX):
            print(f"\n  ID 는 {ID_MIN}~{ID_MAX} 입니다.")
            bus.close()
            return 1
        show(found)
        print(f"\n  ID {args.src} -> {args.dst}")
        ok = write_id(bus, args.src, args.dst)
        print()
        show(scan(bus, hi))
        bus.close()
        return 0 if ok else 1

    # ---- 하나만 붙은 것을 지정 ----
    if args.set is not None:
        if not (ID_MIN <= args.set <= ID_MAX):
            print(f"\n  ID 는 {ID_MIN}~{ID_MAX} 입니다.")
            bus.close()
            return 1
        if not found:
            show(found)
            bus.close()
            return 1
        if len(found) > 1:
            print(f"\n  ⚠ {len(found)}개가 대답합니다: {found}")
            print("  --set 은 서보를 **하나만** 연결한 채로 해야 합니다.")
            print("  여러 개가 같은 ID 로 붙어 있으면 넷이 한꺼번에 같은")
            print("  번호를 받아버립니다. 하나만 남기고 다시 하세요.")
            print(f"\n  특정 ID 만 바꾸려면: py -3 set_id.py --from X --to Y")
            bus.close()
            return 1

        old = found[0]
        print(f"\n  붙어 있는 서보: ID {old}")
        print(f"  ID {old} -> {args.set}")
        ok = write_id(bus, old, args.set)
        print()
        show(scan(bus, hi))
        bus.close()
        return 0 if ok else 1

    # ---- 스캔 (하나만 붙어 있으면 그 자리에서 번호를 바꾼다) ----
    ok = show(found)

    if len(found) == 1 and not args.no_prompt:
        old = found[0]
        new = ask_new_id(old, list(cfg.MOTOR_IDS))
        if new is None:
            print(f"\n  그대로 둡니다 (ID {old}).")
        else:
            print(f"\n  ID {old} -> {new}")
            ok = write_id(bus, old, new)
            print()
            show(scan(bus, hi))
            bus.close()
            print()
            return 0 if ok else 1

    if not ok and found:
        print("\n  순서:")
        print("    1. 서보를 하나만 연결한다")
        print("    2. py -3 set_id.py --set <번호>")
        print("    3. 빼고 다음 서보를 꽂는다")
        print(f"   4. {list(cfg.MOTOR_IDS)} 이 다 나올 때까지 반복")
        print("    5. 전부 연결하고 py -3 set_id.py 로 확인")
    bus.close()
    print()
    return 0


if __name__ == "__main__":
    sys.exit(main())
