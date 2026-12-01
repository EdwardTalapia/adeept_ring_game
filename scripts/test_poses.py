#!/usr/bin/env python3
"""Move all calibrated joints through a sequence of poses, via serial_bridge.

  python3 scripts/test_poses.py              # run the sequence once
  python3 scripts/test_poses.py --list       # print poses (deg) and servo angles, no motion
  python3 scripts/test_poses.py --only home  # go to one pose

Run next to serial_bridge (and calib_view.launch.py to compare with RViz).
Every pose is checked against servo_calibration.yaml before anything moves.
Ctrl+C stops publishing; the bridge then HOLDs the arm where it is (0.5 s).
"""
import argparse
import math
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "ros2", "adeept_hardware"))
from adeept_hardware.calibration import load_calibration  # noqa: E402

# Joint angles in DEGREES (URDF convention, same as RViz sliders).
# Ranges with the current calibration: A0 -163..+17, A1 -180..0, A2 -180..0,
# A3 -90..+90, A5 -100..+50 (+ = open).
POSES = [
    ("home",          {"A0": 0,   "A1": 0,   "A2": 0,   "A3": 0,   "A5": 0}),
    ("base -45",      {"A0": -45, "A1": 0,   "A2": 0,   "A3": 0,   "A5": 0}),
    ("lift",          {"A0": -45, "A1": -30, "A2": -30, "A3": 0,   "A5": 0}),
    ("reach + open",  {"A0": -90, "A1": -45, "A2": -60, "A3": 30,  "A5": 30}),
    ("fold + close",  {"A0": -90, "A1": -60, "A2": -90, "A3": -30, "A5": -40}),
    ("swing back",    {"A0": -20, "A1": -30, "A2": -45, "A3": 0,   "A5": 0}),
    ("home",          {"A0": 0,   "A1": 0,   "A2": 0,   "A3": 0,   "A5": 0}),
]
ARRIVED_RAD = 0.02
TIMEOUT_S = 20.0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cal", default=os.path.join(ROOT, "ros2", "adeept_hardware", "config", "servo_calibration.yaml"))
    ap.add_argument("--hold", type=float, default=2.0, help="seconds to stay at each pose")
    ap.add_argument("--only", help="name of a single pose to go to")
    ap.add_argument("--list", action="store_true", help="print poses and exit")
    args = ap.parse_args()

    cal = {j.joint_name: j for j in load_calibration(args.cal) if j.enabled}
    poses = [p for p in POSES if args.only in (None, p[0])]
    if not poses:
        sys.exit(f"no pose named {args.only!r}; choose from {sorted({p[0] for p in POSES})}")

    # Check every pose against the calibration before moving anything.
    bad = False
    for name, pose in poses:
        cells = []
        for joint, deg in pose.items():
            j = cal.get(joint)
            if j is None:
                cells.append(f"{joint}=off")
                continue
            lo, hi = (math.degrees(x) for x in j.q_limits())
            servo = j.rad_to_deg(math.radians(deg))
            ok = lo - 0.5 <= deg <= hi + 0.5
            bad |= not ok
            cells.append(f"{joint}={deg:+4.0f}(s{servo:3.0f}){'' if ok else ' OUT OF RANGE'}")
        print(f"{name:14s} " + "  ".join(cells))
    if bad:
        sys.exit("\nsome poses are outside the calibrated range; edit POSES in this script")
    if args.list:
        return

    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState

    rclpy.init()
    node = Node("test_poses")
    pub = node.create_publisher(JointState, "/arm/joint_command", 10)
    state = {}
    node.create_subscription(JointState, "/joint_states",
                             lambda m: state.update(zip(m.name, m.position)), 10)

    def spin_for(seconds, target=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if target:
                msg = JointState(name=list(target), position=list(target.values()))
                msg.header.stamp = node.get_clock().now().to_msg()
                pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.1)

    try:
        print("\nwaiting for /joint_states from serial_bridge ...")
        while not state:
            spin_for(0.2)
        for name, pose in poses:
            target = {j: math.radians(d) for j, d in pose.items() if j in cal}
            print(f"-> {name}", end="", flush=True)
            start = time.monotonic()
            while True:
                spin_for(0.1, target)
                err = max(abs(state.get(j, 1e9) - q) for j, q in target.items())
                if err < ARRIVED_RAD:
                    print(f"  reached in {time.monotonic() - start:.1f} s")
                    break
                if time.monotonic() - start > TIMEOUT_S:
                    print(f"  NOT reached after {TIMEOUT_S:.0f} s (worst joint {math.degrees(err):.1f} deg off)"
                          " - check /arm/bridge_status")
                    break
            spin_for(args.hold, target)
        print("done; bridge holds the last pose")
    except KeyboardInterrupt:
        print("\nstopped; bridge will HOLD where the arm is")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
