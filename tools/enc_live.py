"""Live view of the 4 wheel encoders from the Mega (humanoi_base_mega firmware) on a PC — no ROS needed

  python tools\\enc_live.py COM8          turn the wheels by hand to see which E counts (Ctrl+C to quit)
  python3 enc_live.py /dev/serial/by-id/usb-Arduino...    (on the Pi, inside the container)
  prints every 0.25 s: cumulative count / rpm / missed counts of E1-E4 + the Mega's mode
  counts per rev follow the counting mode the Mega reports at boot: enc=a2 / x2 = 720, enc=x4 = 1440
"""
import sys
import time

import serial

CPR = {"a2": 720, "x2": 720, "x4": 1440}


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "COM8"
    ser = serial.Serial(port, 115200, timeout=0.1)  # opening the port resets the Mega (relays off during boot)
    print(f"{port}: turn the wheels by hand to see which encoder counts · Ctrl+C to quit")
    mode = "?"
    cpr = 1440
    hist = []  # (t_ms, counts)
    last_print = 0.0
    try:
        while True:
            line = ser.readline().decode(errors="replace").strip()
            if line.startswith("READY"):
                print(f"\n{line}")
                hist.clear()
                cpr = next((v for k, v in CPR.items() if f"enc={k}" in line), 1440)
                if "enc=a2" in line:
                    print("  counting the A wire only — turning a stopped wheel by hand counts one way only (last commanded direction)")
            elif line.startswith("MODE:"):
                mode = line[5:]
            elif line.startswith("ENC "):
                p = line.split()
                if len(p) != 10:
                    continue
                v = [int(x) for x in p[1:]]
                hist.append((v[0], v[1:5], v[5:9]))
                hist = [h for h in hist if h[0] >= v[0] - 1000]  # rpm over the last 1 s
            now = time.monotonic()
            if hist and now - last_print >= 0.25:
                last_print = now
                (t0, c0, _), (t1, c1, e1) = hist[0], hist[-1]
                dt = (t1 - t0) / 1000.0
                cells = []
                for i in range(4):
                    rpm = (c1[i] - c0[i]) / cpr * 60.0 / dt if dt > 0 else 0.0
                    cells.append(f"E{i + 1} {c1[i]:+7d} {rpm:+6.1f}rpm" + (f" miss{e1[i]}" if e1[i] else ""))
                print("\r" + "  ".join(cells) + f"  [{mode}]   ", end="", flush=True)
    except KeyboardInterrupt:
        print()
    finally:
        ser.close()


if __name__ == "__main__":
    main()
