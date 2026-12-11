#!/usr/bin/env python3
"""hand_scan — check every plugged-in hand board: which servo IDs answer, at which baud, what voltage (read-only, nothing moves)

  arm hand-scan        (on the Pi — close arm player / arm rps / hand-teach / hand-calibrate first: they use the same hand port)

Replaces tools\\scan_servos.py on Windows · board = Waveshare Bus Servo Adapter (CH343 1a86:55d3)
"""
import glob
import os
import sys

from humanoi_games.amazinghand_node import find_ports, hand_boards, scalar

IDS = list(range(1, 9)) + list(range(11, 19))  # right hand kit 1-8 · in case a kit is set to 11-18
BAUDS = (1_000_000, 500_000, 250_000, 115_200)
VOLT_MIN, VOLT_MAX = 4.8, 7.4


def main():
    from rustypot import Scs0009PyController
    from serial.tools import list_ports
    serials = {p.device: p.serial_number for p in list_ports.comports()}
    boards = hand_boards()
    owner = {v["board"]: (arm, v["kit"]) for arm, v in boards.items()}  # board serial -> (arm, hand kit)
    by_baud = {(v["board"], v["baud"]): arm for arm, v in boards.items() if v["baud"]}  # both hands on one board
    ports = find_ports()
    if not ports:
        print("✗ no hand board found (Waveshare CH343 1a86:55d3) — plug in the hand board's USB")
        return 1
    ok_any = False
    for port in ports:
        byid = [os.path.basename(p) for p in glob.glob("/dev/serial/by-id/*") if os.path.realpath(p) == port]
        serial = serials.get(port)
        arm, kit = owner.get(serial, (None, None))
        shared = [a for (b, _), a in by_baud.items() if b == serial]
        th = {"left": "left", "right": "right"}
        print(f"Board {port}  serial {serial or '?'}  {byid[0] if byid else ''}  "
              + ("= both hands, told apart by baud" if len(shared) > 1 else
                 f"= {th[arm]} arm hand ({th[kit]} hand kit)" if arm else "(not in hand_boards.yaml)"))
        try:
            c = Scs0009PyController(serial_port=port, baudrate=BAUDS[0], timeout=0.02)
        except Exception as exc:
            print(f"  ✗ can't open port ({exc}) — another program using it? Close arm player / hand-teach first")
            continue
        found_any = False
        for baud in BAUDS:
            c.set_baudrate(baud)
            found = []
            for sid in IDS:
                try:
                    volts = scalar(c.read_present_voltage(sid)) / 10
                except Exception:
                    continue
                flag = "" if VOLT_MIN <= volts <= VOLT_MAX else " ⚠"
                found.append(f"ID{sid} {volts:.1f}V{flag}")
            if found:
                found_any = ok_any = True
                who = by_baud.get((serial, baud))
                print(f"  ✓ {baud} baud: {len(found)} servos — " + ", ".join(found)
                      + (f"   ← {who} arm hand" if who and len(shared) > 1 else ""))
        if not found_any:
            print("  ✗ no servo answers — hand power off / servo cable not connected (D V G pins) / jumper not on B (USB)")
        del c
    print(f"Safe voltage {VOLT_MIN}-{VOLT_MAX} V (⚠ = out of range, don't move) · each arm's board: "
          "humanoi_games/config/hand_boards.yaml")
    return 0 if ok_any else 1


if __name__ == "__main__":
    sys.exit(main())
