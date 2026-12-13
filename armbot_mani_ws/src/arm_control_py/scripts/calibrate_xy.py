#!/usr/bin/env python3
"""Measure the camera -> arm conversion on the real arm.

For each spot the arm puts its OPEN, upright gripper at pick height; you slide
a cube so it sits centred between the fingers; the arm lifts, goes home and the
camera measures the cube exactly like ppc_action_client does. The pairs
(where the arm went, where the camera saw the cube) give the conversion the
server should use instead of  x = -y_cam + 0.165, y = -x_cam.

    python3 calibrate_xy.py              # run (stop `pick` first)
    python3 calibrate_xy.py --dry-run    # only show spots / poses, no motion, no camera
    python3 calibrate_xy.py --camera-only  # only measure a cube now (no motion)
    python3 calibrate_xy.py --resume ~/cam_calib_XXXX.json   # keep earlier spots, do the rest

Keys at each prompt: ENTER = go on, s = skip this spot, q = finish (fit what we have).
Results: ~/cam_calib_<time>.json (saved after every spot).
"""
import argparse
import json
import math
import os
import subprocess
import sys
import time

import numpy as np
from scipy.optimize import minimize

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fk_test as F                                    # kinematics + raw servo protocol (no ServoControl)

PICK_Z_M     = -0.110          # same as the server's pick_z
ABOVE_Z_M    = 0.0             # same as the server's approach_z
GRIP_OPEN    = 340             # servos 6 + 7, same as the server
# All reachable with the gripper upright and joint 3 off its 90° limit (closer
# than ~160 mm the arm can only tip the wrist, so the gripper barely moves).
SPOTS_MM = [(165, 0), (200, 0), (165, 70), (165, -70), (200, 60), (200, -60),
            (185, 35), (185, -35), (215, 0), (180, 0)]
LIM = [(-1.57, 1.57), (-1.12, 1.48), (-1.57, 1.57), (-1.57, 1.57)]   # MoveIt limits (joint_two 1.48)


# ── kinematics: upright gripper at a point ──────────────────────────────────
def ik_upright(x, y, z):
    t = np.array([x, y, z]); rng = np.random.default_rng(0); best = None
    for _ in range(30):
        x0 = [rng.uniform(a, b) for a, b in LIM]
        def cost(v):
            T = F.fk(dict(zip(F.NAMES, v)))
            return 1e4 * np.sum((T[:3, 3] - t) ** 2) + (1 + T[2, 2])      # position, then tilt
        r = minimize(cost, x0, method='L-BFGS-B', bounds=LIM)
        if best is None or r.fun < best.fun:
            best = r
    q = dict(zip(F.NAMES, best.x)); T = F.fk(q)
    err = float(np.linalg.norm(T[:3, 3] - t) * 1000)
    tilt = math.degrees(math.acos(max(-1, min(1, -T[2, 2]))))
    return q, err, tilt


# ── camera: same pipeline as ppc_action_client ──────────────────────────────
class Camera:
    def __init__(self):
        import cv2
        from ament_index_python.packages import get_package_share_directory
        from arm_control_py import vision_utils as V
        from arm_control_py.ppc_action_client import AE_LADDER, AE_TARGET
        self.cv2, self.V, self.ladder, self.target = cv2, V, AE_LADDER, AE_TARGET
        calib = os.path.join(get_package_share_directory('arm_control_py'), 'assets', 'camera_calibration_data.npz')
        self.K, self.D = V.load_calibration(calib)
        self.cap = cv2.VideoCapture('/dev/video0', cv2.CAP_V4L2)
        for prop, val in [(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG')), (cv2.CAP_PROP_BUFFERSIZE, 1),
                          (cv2.CAP_PROP_FRAME_WIDTH, 1280), (cv2.CAP_PROP_FRAME_HEIGHT, 720), (cv2.CAP_PROP_FPS, 30),
                          (cv2.CAP_PROP_AUTO_EXPOSURE, 1)]:
            self.cap.set(prop, val)
        if not self.cap.isOpened():
            sys.exit("❌ cannot open /dev/video0 (is the client running?)")
        self.idx = next(i for i, (e, _) in enumerate(self.ladder) if e >= 150)
        self._apply()

    def _apply(self):
        e, g = self.ladder[self.idx]
        self.cap.set(self.cv2.CAP_PROP_EXPOSURE, e); self.cap.set(self.cv2.CAP_PROP_GAIN, g)

    def frames(self, n):
        out = []
        for k in range(n * 3):
            ok, f = self.cap.read()
            if not ok:
                continue
            if f.shape[1] < 1280:
                sys.exit(f"❌ camera gives {f.shape[1]}x{f.shape[0]} — re-plug the webcam (USB speed)")
            if k % 3 == 0:                                  # same idea as the client's auto-exposure
                p99 = float(np.percentile(f[::8, ::8].max(axis=2), 99))
                ratio = 0.6 if p99 >= 250 else self.target / max(p99, 1.0)
                if not 0.88 < ratio < 1.12:
                    step = max(-6, min(6, int(round(math.log(ratio) / math.log(1.12) * 0.7)))) or (1 if ratio > 1 else -1)
                    self.idx = max(0, min(len(self.ladder) - 1, self.idx + step)); self._apply()
                    continue
            out.append(f)
            if len(out) >= n:
                break
        return out

    def measure(self, n=20):
        """Median top-face position of the single cube in view, in the client's
        convention (mm from the IMAGE centre at the top-face distance)."""
        self.frames(30)                                     # let exposure settle
        xs, ys, labels = [], [], []
        for f in self.frames(n):
            und, K2, _ = self.V.undistort_image(f, self.K, self.D, crop=False)
            cubes = self.V.detect_colored_cubes(und, K2, draw=False)
            if len(cubes) != 1:
                continue
            c = cubes[0]
            fit = self.V.fit_cube_top_face(c['blob'], K2, theta_hint_deg=c['theta_deg'])
            if fit is None or fit['err_px'] > self.V.FIT_MAX_ERR_PX:
                continue
            z = fit['z_top_mm']
            xs.append((fit['u_top'] - c['img_w'] / 2.0) * z / K2[0, 0])
            ys.append((fit['v_top'] - c['img_h'] / 2.0) * z / K2[1, 1])
            labels.append(c['label'])
        if len(xs) < 5:
            return None
        return float(np.median(xs)), float(np.median(ys)), len(xs), max(set(labels), key=labels.count)


def current_formula(xc_mm, yc_mm):
    """The server's conversion today (arm_control_py/cam_to_world.py)."""
    from arm_control_py.cam_to_world import camera_to_world
    x, y = camera_to_world(xc_mm / 1000.0, yc_mm / 1000.0)
    return x * 1000.0, y * 1000.0


def fit_similarity(cam, world):
    """Scale + rotation + offset after the fixed axis swap — the model used in
    cam_to_world.py. Returns (scale, rot_deg, offset_mm, predicted)."""
    r = np.c_[-cam[:, 1], -cam[:, 0]]; mc, mw = r.mean(0), world.mean(0)
    U, S, Vt = np.linalg.svd((r - mc).T @ (world - mw)); R = (U @ Vt).T
    if np.linalg.det(R) < 0:
        Vt[-1] *= -1; R = (U @ Vt).T
    s = S.sum() / ((r - mc) ** 2).sum(); t = mw - s * R @ mc
    return s, math.degrees(math.atan2(R[1, 0], R[0, 0])), t, (s * (R @ r.T)).T + t


def fit_affine(cam, world):
    A = np.c_[cam, np.ones(len(cam))]
    M, *_ = np.linalg.lstsq(A, world, rcond=None)          # world = [xc yc 1] @ M
    return M, A @ M


def ask(text):
    a = input(f"\n▶ {text}  [ENTER / s = skip spot / q = finish] ").strip().lower()
    return a[:1] if a else ''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--camera-only', action='store_true')
    ap.add_argument('--resume', metavar='JSON', help='continue an earlier run (its spots are kept and skipped)')
    a = ap.parse_args()

    if a.camera_only:
        cam = Camera(); m = cam.measure()
        print("no single cube measured" if m is None else
              f"{m[3]} cube: cam x={m[0]:+.1f} y={m[1]:+.1f} mm ({m[2]} frames) -> current formula world "
              f"({current_formula(m[0], m[1])[0]:.1f}, {current_formula(m[0], m[1])[1]:.1f}) mm")
        return

    print("Spots (base_link mm) with the arm upright at pick height:")
    plans = []
    for x, y in SPOTS_MM:
        qd, ed, td = ik_upright(x / 1000, y / 1000, PICK_Z_M)
        qu, eu, tu = ik_upright(x / 1000, y / 1000, ABOVE_Z_M)
        ok = ed < 1.0 and eu < 1.0
        print(f"  ({x:4d},{y:4d})  reach err {ed:.1f} mm, tilt {td:4.1f}°  servos down {F.pulses(qd)[:4]}"
              + ("" if ok else "   ✗ not reachable — skipped"))
        if ok:
            plans.append(((x, y), F.pulses(qu), F.pulses(qd)))
    if a.dry_run:
        print("(dry run — nothing moved)"); return

    if subprocess.run(['pgrep', '-f', 'lib/arm_control_py/ppc_action_(server|client)'], capture_output=True).returncode == 0:
        sys.exit("❌ pick (server/client) is running — stop it first (Ctrl+C). It uses the servos and the camera.")

    import serial
    port = serial.Serial(F.PORT, F.BAUD, timeout=0.1)
    def grip(v):
        buf = bytearray([0x55, 0x55, 2 * 3 + 5, 3, 2]) + (500).to_bytes(2, 'little')
        for sid in (6, 7):
            buf.append(sid); buf += int(v).to_bytes(2, 'little')
        port.write(buf); port.flush(); time.sleep(0.8)
    cam = Camera()
    out_path = os.path.expanduser(time.strftime('~/cam_calib_%Y%m%d_%H%M%S.json'))
    pairs = []
    if a.resume:
        pairs = json.load(open(os.path.expanduser(a.resume)))['pairs']
        done = {tuple(p['arm_mm']) for p in pairs}
        plans = [pl for pl in plans if tuple(pl[0]) not in done]
        print(f"Resuming: {len(pairs)} spots kept from {a.resume}, {len(plans)} to do.")

    if ask("move HOME and open the gripper") == 'q':
        return
    F.send(port, F.HOME_PULSES); grip(GRIP_OPEN)

    for (x, y), p_up, p_down in plans:
        k = ask(f"spot ({x},{y}) mm: move above it, then DOWN to pick height (table must be clear there)")
        if k == 'q': break
        if k == 's': continue
        F.send(port, p_up); F.send(port, p_down)
        k = ask("slide a cube so it sits CENTRED between the open fingers (edges parallel to the fingers), then ENTER")
        F.send(port, p_up); F.send(port, F.HOME_PULSES)
        if k == 's': continue
        time.sleep(1.0)
        m = cam.measure()
        if m is None:
            print("  ⚠️ camera did not see exactly one cube — spot skipped"); continue
        xc, yc, n, label = m
        wx, wy = current_formula(xc, yc)
        pairs.append({'arm_mm': [x, y], 'cam_mm': [xc, yc], 'frames': n, 'colour': label})
        print(f"  {label} cube seen at cam ({xc:+.1f}, {yc:+.1f}) mm → current formula says ({wx:.1f}, {wy:.1f}); "
              f"arm was at ({x}, {y}) → error ({wx - x:+.1f}, {wy - y:+.1f}) mm = {math.hypot(wx - x, wy - y):.1f} mm")
        json.dump({'pairs': pairs}, open(out_path, 'w'), indent=1)
        if k == 'q' or ask("take the cube away (keep the spot clear), then ENTER") == 'q':
            break

    F.send(port, F.HOME_PULSES)
    if len(pairs) < 3:
        print(f"\nOnly {len(pairs)} spots measured — need at least 3 for a fit. Saved: {out_path}"); return
    cam_xy = np.array([p['cam_mm'] for p in pairs]); arm_xy = np.array([p['arm_mm'] for p in pairs], float)
    M, pred = fit_affine(cam_xy, arm_xy)
    old = np.array([current_formula(*c) for c in cam_xy])
    print("\nspot            current conversion error   affine fit error")
    for p, o, f in zip(arm_xy, old, pred):
        print(f"  ({p[0]:4.0f},{p[1]:4.0f})   {np.linalg.norm(o - p):5.1f} mm               {np.linalg.norm(f - p):5.1f} mm")
    print(f"mean error: current {np.mean(np.linalg.norm(old - arm_xy, axis=1)):.1f} mm  →  fitted "
          f"{np.mean(np.linalg.norm(pred - arm_xy, axis=1)):.1f} mm")
    s, rot, t, ps = fit_similarity(cam_xy, arm_xy)
    print(f"scale/rotation/offset fit: mean error {np.mean(np.linalg.norm(ps - arm_xy, axis=1)):.1f} mm "
          f"(this is the model the server uses)")
    print("\nPaste into arm_control_py/cam_to_world.py:")
    print(f"SCALE    = {s:.4f}\nROT_DEG  = {rot:.2f}\nOFFSET_M = ({t[0] / 1000:.4f}, {t[1] / 1000:.4f})")
    json.dump({'pairs': pairs, 'affine_world_mm_from_cam_mm': M.tolist(),
               'similarity': {'scale': s, 'rot_deg': rot, 'offset_m': (t / 1000).tolist()}},
              open(out_path, 'w'), indent=1)
    print(f"Saved: {out_path}")


if __name__ == '__main__':
    main()
