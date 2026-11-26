#!/usr/bin/env python3
"""Compare the Python FK model against the arm controller's own get_coords().

Pose the arm by hand (or with myStudio), press Enter, repeat. Prints the
position error of kinematics.fk() for each pose and the RMS at the end.
No motion command is sent unless you pass --free (which RELEASES the servos:
the arm will sag, so support it with your hand).

    python3 scripts/verify_dh.py --port /dev/rfcomm0 --poses 6
"""
import argparse
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "src" / "cobot_throw"))
from cobot_throw import kinematics as kin  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/rfcomm0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--poses", type=int, default=6)
    ap.add_argument("--free", action="store_true", help="release servos so you can pose by hand")
    a = ap.parse_args()

    from pymycobot import MyCobot280

    arm = MyCobot280(a.port, a.baud)
    if a.free:
        input("Support the arm with your hand, then press Enter to release the servos...")
        arm.release_all_servos()
    errs = []
    for i in range(a.poses):
        input(f"[{i + 1}/{a.poses}] Move the arm to a NEW pose, hold it, press Enter...")
        ang = arm.get_angles()
        crd = arm.get_coords()
        if not ang or not crd or len(ang) != 6 or len(crd) != 6:
            print("  bad reply, skipping")
            continue
        model = kin.fk(np.deg2rad(ang))[:3, 3] * 1000.0
        ctrl = np.array(crd[:3], float)
        e = model - ctrl
        errs.append(e)
        print(f"  angles {np.round(ang, 1)}\n  controller xyz {np.round(ctrl, 1)} mm | model xyz {np.round(model, 1)} mm | error {np.round(e, 1)} mm")
    if a.free:
        arm.power_on()
    if errs:
        errs = np.array(errs)
        print(f"\nRMS position error: {np.sqrt((errs ** 2).sum(axis=1).mean()):.1f} mm over {len(errs)} poses")
        print("Large, pose-dependent error -> fix DH_* in kinematics.py. Constant offset -> TOOL_OFFSET / base height.")


if __name__ == "__main__":
    main()
