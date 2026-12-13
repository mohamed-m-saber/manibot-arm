#!/usr/bin/env python3
"""Reach test with direct joint commands (forward kinematics), no MoveIt.

Checks on the REAL arm whether a pick point is reachable with joint 2 leaning
further forward than MoveIt's limit (joint_limits.yaml: 1.12 rad = 64 deg).

    python3 fk_test.py X Y            # pick point in base_link mm, at pick height -110 mm
    python3 fk_test.py X Y --z -100   # other height
    python3 fk_test.py X Y --j2max 70 # allowed joint-2 lean (deg), default 70
    python3 fk_test.py --joints J1 J2 J3 J4   # joint angles in degrees (MoveIt convention)

Sequence, each step waits for ENTER (q = stop where it is):
    home -> above the point (z = 0) -> down to the point -> back up -> home
Moves are slow (3 s). The gripper is not touched. Stop `pick`/the server first:
both would write to the same servo port.

Does NOT import ServoControl (importing it drives all servos to 500 at once).
"""
import argparse
import math
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
try:
    import serial
except ImportError:          # only needed to move; --dry-run works without it
    serial = None
from scipy.optimize import minimize

URDF = '/home/armbot/armbot_mani_ws/src/description/urdf/description.urdf'
PORT, BAUD = '/dev/ttyTHS1', 9600
PULSE_PER_DEG = 1000.0 / 240.0
REVERSED = {'joint_three', 'joint_four'}          # same as ppc_action_server
NAMES = ['joint_one', 'joint_two', 'joint_three', 'joint_four']
HOME_PULSES = [500, 500, 126, 873, 500]           # what the server sends for home
MOVE_MS = 3000
PICK_Z_MM = -110.0

# ── kinematics from the URDF (same model MoveIt uses) ─────────────────────────
_root = ET.parse(URDF).getroot()
_J = {j.find('child').get('link'): j for j in _root.findall('joint')}
_chain, _l = [], 'ik_frame'
while _l != 'base_link':
    _chain.append(_J[_l]); _l = _J[_l].find('parent').get('link')
_chain.reverse()


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p),
                              math.sin(p), math.cos(y), math.sin(y))
    return np.array([[cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
                     [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
                     [-sp, cp*sr, cp*cr]])


def _rot(axis, t):
    a = np.array(axis, float); a /= np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K


def fk(q_rad):
    """ik_frame pose in base_link for joint angles {name: rad}."""
    T = np.eye(4)
    for j in _chain:
        o = j.find('origin'); A = np.eye(4)
        A[:3, :3] = _rpy(*[float(v) for v in (o.get('rpy') or '0 0 0').split()])
        A[:3, 3] = [float(v) for v in o.get('xyz').split()]
        T = T @ A
        if j.get('type') == 'revolute':
            R = np.eye(4)
            R[:3, :3] = _rot([float(v) for v in j.find('axis').get('xyz').split()], q_rad.get(j.get('name'), 0.0))
            T = T @ R
    return T


def ik(target_m, j2max_deg):
    lim = [(-1.57, 1.57), (-1.12, math.radians(j2max_deg)), (-1.57, 1.57), (-1.57, 1.57)]
    rng = np.random.default_rng(0)
    best = None
    for _ in range(40):
        x0 = [rng.uniform(a, b) for a, b in lim]
        r = minimize(lambda q: np.sum((fk(dict(zip(NAMES, q)))[:3, 3] - target_m) ** 2),
                     x0, method='L-BFGS-B', bounds=lim)
        # prefer an exact solution with the least joint-2 lean
        key = (round(math.sqrt(r.fun) * 1000, 1) > 1.0, r.x[1])
        if best is None or key < best[0]:
            best = (key, r)
    return dict(zip(NAMES, best[1].x)), math.sqrt(best[1].fun) * 1000


def pulses(q_rad):
    out = []
    for n in NAMES:
        rad = -q_rad[n] if n in REVERSED else q_rad[n]
        out.append(int(round(500 + math.degrees(rad) * PULSE_PER_DEG)))
    return out + [500]                                  # wrist (joint 5) straight


def describe(label, q):
    T = fk(q); tilt = math.degrees(math.acos(max(-1, min(1, -T[2, 2]))))
    p = pulses(q)
    print(f"  {label:10s} joints(deg) " + ' '.join(f"{math.degrees(q[n]):6.1f}" for n in NAMES) +
          f"   servos {p}   gripper point ({T[0,3]*1000:.0f}, {T[1,3]*1000:.0f}, {T[2,3]*1000:.0f}) mm"
          f"  tilt {tilt:.0f}°")
    bad = [v for v in p if not 0 <= v <= 1000]
    if bad:
        sys.exit(f"❌ servo value out of 0..1000: {p}")
    return p


def send(port, p, ms=MOVE_MS):
    servos = list(enumerate(p, start=1))
    buf = bytearray([0x55, 0x55, len(servos) * 3 + 5, 3, len(servos)])
    buf += int(ms).to_bytes(2, 'little')
    for sid, pos in servos:
        buf.append(sid); buf += int(pos).to_bytes(2, 'little')
    port.write(buf); port.flush()
    time.sleep(ms / 1000.0 + 0.3)


def step(port, text, p):
    a = input(f"\n▶ ENTER = {text}   (q = stop here) ").strip().lower()
    if a == 'q':
        print("Stopped. The arm stays where it is."); sys.exit(0)
    send(port, p)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('x', nargs='?', type=float); ap.add_argument('y', nargs='?', type=float)
    ap.add_argument('--z', type=float, default=PICK_Z_MM)
    ap.add_argument('--j2max', type=float, default=70.0)
    ap.add_argument('--joints', type=float, nargs=4, metavar=('J1', 'J2', 'J3', 'J4'))
    ap.add_argument('--dry-run', action='store_true', help='only print the plan, do not move')
    a = ap.parse_args()

    busy = None if a.dry_run else subprocess.run(['pgrep', '-f', 'lib/arm_control_py/ppc_action_server'], capture_output=True)
    if busy is not None and busy.returncode == 0:
        sys.exit("❌ The pick server is running (pick / ppc_action_server). Stop it first (Ctrl+C).")

    print("Plan:")
    if a.joints:
        q_down = {n: math.radians(v) for n, v in zip(NAMES, a.joints)}
        T = fk(q_down)
        q_up, err = ik(np.array([T[0, 3], T[1, 3], 0.0]), max(a.j2max, a.joints[1]))
    else:
        if a.x is None or a.y is None:
            ap.error('give X Y (mm) or --joints')
        q_down, err = ik(np.array([a.x, a.y, a.z]) / 1000.0, a.j2max)
        if err > 1.0:
            sys.exit(f"❌ ({a.x:.0f}, {a.y:.0f}, {a.z:.0f}) mm is {err:.1f} mm out of reach even with "
                     f"joint 2 up to {a.j2max:.0f}° — try a larger --j2max or a closer point.")
        q_up, _ = ik(np.array([a.x, a.y, 0.0]) / 1000.0, a.j2max)
    p_up = describe('above', q_up)
    p_down = describe('down', q_down)
    print(f"  (MoveIt's current joint-2 limit is 64.2°; servo 2 at 64.2° = 767)")

    if a.dry_run:
        print("(dry run — nothing moved)"); return
    port = serial.Serial(PORT, BAUD, timeout=0.1)
    step(port, "move HOME (slow)", HOME_PULSES)
    step(port, "move ABOVE the point", p_up)
    step(port, "move DOWN to the point — watch joint 2 and the table", p_down)
    step(port, "move back UP", p_up)
    step(port, "move HOME", HOME_PULSES)
    print("Done.")


if __name__ == '__main__':
    main()
