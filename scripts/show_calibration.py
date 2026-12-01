#!/usr/bin/env python3
"""Print each joint's calibration as joint angles (q) and servo degrees.

  python3 scripts/show_calibration.py [servo_calibration.yaml]

Defaults to ros2/adeept_hardware/config/servo_calibration.yaml in this repo.
Use it to pick test angles inside a joint's allowed q range.
"""
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "ros2", "adeept_hardware"))
from adeept_hardware.calibration import load_calibration  # noqa: E402

path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
    ROOT, "ros2", "adeept_hardware", "config", "servo_calibration.yaml")

print(f"{path}\n")
print(f"{'joint':5} {'on':3} {'dir':>3} {'zero':>5} {'servo range':>12} {'start':>5}   q range (deg)    q range (rad)")
for j in load_calibration(path):
    lo, hi = j.q_limits()
    print(f"{j.joint_name:5} {'yes' if j.enabled else 'no':3} {j.direction:+3d} {j.zero_deg:5.0f} "
          f"{j.min_deg:5d}..{j.max_deg:<5d} {j.start_deg:5d}   "
          f"{math.degrees(lo):+5.0f} .. {math.degrees(hi):+5.0f}    {lo:+.3f} .. {hi:+.3f}")
