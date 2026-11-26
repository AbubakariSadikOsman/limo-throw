#!/usr/bin/env python3
"""Read-only connection test: sends NO motion command.

    python3 scripts/test_connection.py --port /dev/rfcomm0
    python3 scripts/test_connection.py --port /dev/ttyUSB0      # USB fallback
"""
import argparse
import sys
import time
from importlib.metadata import version


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/rfcomm0")
    ap.add_argument("--baud", type=int, default=115200)
    a = ap.parse_args()

    from pymycobot import MyCobot280

    print(f"[INFO] pymycobot {version('pymycobot')}; opening {a.port} @ {a.baud}")
    arm = MyCobot280(a.port, a.baud)
    time.sleep(1.0)
    for attempt in range(1, 4):
        print(f"[INFO] attempt {attempt}/3")
        angles = arm.get_angles()
        if isinstance(angles, list) and len(angles) == 6 and all(isinstance(x, (int, float)) for x in angles):
            print(f"[PASS] joint angles (deg): {angles}")
            print(f"[INFO] coords (mm, deg): {arm.get_coords()}")
            return 0
        print(f"[WARN] unexpected reply: {angles!r}")
        time.sleep(1.0)
    print("[FAIL] no valid reply. See docs/12_troubleshooting.md")
    return 1


if __name__ == "__main__":
    sys.exit(main())
