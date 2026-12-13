#!/usr/bin/env python3

import os
import math
import time
import threading
import http.server
from collections import deque

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from ament_index_python.packages import get_package_share_directory

from cube_msgs.action import PickAndPlace, SortCube
from geometry_msgs.msg import Pose
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from std_srvs.srv import Trigger
import rclpy.executors
from arm_control_py.vision_utils import (
    load_calibration,
    undistort_image,
    detect_colored_cubes,
    fit_cube_top_face,
    CUBE_REAL_MM,
    FIT_MAX_ERR_PX,
)

# ── Detection timing (seconds) ────────────────────────────────────────────────
SETTLE_S         = 0.5    # ignore frames this long after "camera ready" (arm shake / blur)
VOTE_WINDOW_S    = 1.5    # judge the cube over the frames of this window
DETECT_TIMEOUT_S = 6.0    # keep trying this long before giving up
MIN_HITS         = 3      # a cube must be seen in at least this many frames ...
MIN_HIT_RATIO    = 0.4    # ... and in this share of the window's frames
CLUSTER_MM       = 15.0   # detections closer than this are the same cube
HISTORY_LEN      = 120    # frames kept for voting (~4 s at 30 fps)
FIT_FRAMES       = 8      # top-face fits per cycle (median taken), ~50 ms each
AUTO_START_TIMEOUT_S = 180.0  # auto_start gives up waiting for MoveIt/server/camera after this
AUTO_START_DELAY_S   = 3.0
CYCLE_STUCK_S        = 120.0  # ENTER is ignored while a cycle runs, at most this long    # extra wait once everything is up, before the first pick
FIT_BUDGET_S     = 1.0    # stop fitting after this long (at least one fit always runs)
DEBUG_DIR        = os.path.expanduser('~/cube_debug')   # frames saved when detection fails

# ── Live web view: http://<robot-ip>:<stream_port>/ (0 disables) ─────────────
STREAM_JPEG_QUALITY = 75
PICK_OVERLAY_S      = 20.0   # keep the last pick target drawn on the live view this long
_STREAM_PAGE = b"""<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Cube camera</title>
<style>body{margin:0;background:#111;color:#ddd;font:14px sans-serif}
img{display:block;width:100%;max-width:1280px;margin:0 auto}
p{text-align:center;margin:6px}</style></head><body>
<img src="/stream" alt="live camera">
<p>Yellow: detected cubes &middot; Magenta: last pick target (top face) &middot; Cross: image centre</p>
</body></html>"""

# ── Software auto-exposure ────────────────────────────────────────────────────
# The webcam's own auto-exposure brightens for the table, so on a dark table a
# light cube is blown out to near-white (no colour left), and on a white table
# cubes go dark. Instead we expose for the BRIGHTEST part of the image (the
# top ~1 % of pixels — usually cube tops or white paper) and keep it just
# below clipping, so cube colours survive on any background.
AE_TARGET     = 215          # 99th percentile of max(R,G,B) aims here (0..255)
AE_EVERY      = 3            # adjust every N frames (camera needs a frame or two to apply)


def _ae_ladder():
    """(exposure, gain) steps from darkest to brightest, ~12 % apart.
    exposure_time_absolute is in 100 µs units. Order: exposure up to 33 ms,
    then gain up to 63. (This webcam only does 30 fps in MJPG at 1280x720, so
    longer exposures have no effect; very dark frames are brightened in
    software by vision_utils instead.)"""
    steps, e = [], 3.0
    while e < 330:
        steps.append((int(round(e)), 0)); e *= 1.12
    steps += [(330, g) for g in range(0, 61, 4)] + [(330, 63)]
    return [st for i, st in enumerate(steps) if i == 0 or st != steps[i - 1]]


AE_LADDER = _ae_ladder()


class ColorPoseClient(Node):
    def __init__(self):
        super().__init__('color_pose_client')

        self._sort_cube_client  = ActionClient(self, SortCube,    'sort_cube')
        self._pick_place_client = ActionClient(self, PickAndPlace, 'pick_and_place')

        self.declare_parameter("red_priority",   1)
        self.declare_parameter("blue_priority",  2)
        self.declare_parameter("green_priority", 3)
        self.declare_parameter("camera_device", '/dev/video0')
        self.declare_parameter("save_failed_frames", True)
        # detect_only: detect + log, but never send a PickAndPlace goal (arm
        # stays at the working pose; server ends the cycle by timeout).
        self.declare_parameter("detect_only", False)
        self.declare_parameter("sw_auto_exposure", True)
        self.declare_parameter("save_pick_frames", True)   # ~/cube_debug/pick_*.jpg per decision
        self.declare_parameter("stream_port", 8080)        # live web view, 0 = off
        # auto_start: start the first sort cycle by itself once MoveIt, the pick
        # server and the camera are ready (used by scripts/pick_cubes.sh)
        self.declare_parameter("auto_start", False)

        package_dir      = get_package_share_directory('arm_control_py')
        calibration_file = os.path.join(package_dir, 'assets', 'camera_calibration_data.npz')
        self.camera_matrix, self.dist_coeffs = load_calibration(calibration_file)

        self.camera_device   = self.get_parameter("camera_device").value
        self.image_pub       = self.create_publisher(Image, 'detection_feed', 10)
        self.bridge          = CvBridge()
        self._detection_done = False
        self._detecting      = False
        self._cycle_active   = False     # a SortCube goal is sent and not finished

        # ── Shared state ──────────────────────────────────────────────────
        # history: (timestamp, cubes, camera_matrix) per processed frame
        self._history         = deque(maxlen=HISTORY_LEN)
        self._latest_raw      = None        # last undistorted frame without drawings
        self._frame_lock      = threading.Lock()
        self._capture_running = True
        self._fps             = 0.0
        self._frame_size      = None        # (w, h) the camera actually delivers
        self._size_warned_at  = 0.0
        self._pick_overlay    = None        # (time, color, x_mm, y_mm, theta, z, matrix)
        self._stream_jpg      = None
        self._stream_seq      = 0
        self._stream_cond     = threading.Condition()
        self._stream_clients  = 0
        self._start_stream_server(int(self.get_parameter("stream_port").value))
        self._ae_idx          = next(i for i, (e, _) in enumerate(AE_LADDER) if e >= 150)
        self._exposure, self._gain = AE_LADDER[self._ae_idx]

        # ── `ros2 service call /save_frame std_srvs/srv/Trigger` saves the
        #    current clean frame (no drawings) for tuning ─────────────────
        self.create_service(Trigger, 'save_frame', self._save_frame_srv)

        # ── Start capture thread ──────────────────────────────────────────
        self._capture_thread = threading.Thread(target=self._capture_loop, daemon=True)
        self._capture_thread.start()

        self.get_logger().info("✅ ColorPoseClient ready.")
        self.get_logger().info("📡 Live feed publishing on /detection_feed  "
                               "(view with: ros2 run image_view image_view "
                               "--ros-args -r image:=/detection_feed)")

    # ═════════════════════════════════════════════════════════════════════════
    # Continuous camera capture thread — always running, reopens the camera
    # if it disappears (USB hiccup / unplugged).
    # ═════════════════════════════════════════════════════════════════════════
    def _open_camera(self):
        cap = cv2.VideoCapture(self.camera_device, cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_BUFFERSIZE,   1)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH,  1280)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        cap.set(cv2.CAP_PROP_FPS,          30)
        if self.get_parameter("sw_auto_exposure").value:
            cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)          # V4L2: 1 = manual
            cap.set(cv2.CAP_PROP_EXPOSURE, self._exposure)
            cap.set(cv2.CAP_PROP_GAIN,     self._gain)
        else:
            cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 3)          # camera's own AE
        return cap

    def _auto_expose(self, cap, frame):
        """One step of the software auto-exposure (see AE_* above)."""
        p99 = float(np.percentile(frame[::8, ::8].max(axis=2), 99))
        ratio = 0.6 if p99 >= 250 else AE_TARGET / max(p99, 1.0)   # clipped: step down
        if 0.88 < ratio < 1.12:
            return                                   # close enough (one ladder step)
        n = int(round(math.log(ratio) / math.log(1.12) * 0.7))      # damped
        n = max(-6, min(6, n)) or (1 if ratio > 1 else -1)
        idx = max(0, min(len(AE_LADDER) - 1, self._ae_idx + n))
        if idx == self._ae_idx:
            return
        self._ae_idx = idx
        exp, gain = AE_LADDER[idx]
        if exp != self._exposure:
            cap.set(cv2.CAP_PROP_EXPOSURE, exp)
            self._exposure = exp
        if gain != self._gain:
            cap.set(cv2.CAP_PROP_GAIN, gain)
            self._gain = gain

    def _capture_loop(self):
        cap = None
        bad_reads = 0
        last_err_log = 0.0
        n_frame = 0
        t_prev = 0.0

        while self._capture_running:
            if cap is None or not cap.isOpened():
                cap = self._open_camera()
                if not cap.isOpened():
                    if time.monotonic() - last_err_log > 10.0:
                        self.get_logger().error(
                            f"❌ Cannot open {self.camera_device} — retrying "
                            f"(is the camera plugged in and passed to the container?)")
                        last_err_log = time.monotonic()
                    cap.release()
                    cap = None
                    time.sleep(1.0)
                    continue
                self.get_logger().info(
                    f"📷 Camera {self.camera_device} opened "
                    f"({int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x{int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))})")
                bad_reads = 0

            ret, frame = cap.read()
            if not ret or frame is None:
                bad_reads += 1
                if bad_reads >= 40:          # ~2 s of failed reads → reopen
                    self.get_logger().warn("⚠️ Camera stopped delivering frames — reopening")
                    cap.release()
                    cap = None
                time.sleep(0.05)
                continue
            bad_reads = 0
            t = time.monotonic()
            self._frame_size = (frame.shape[1], frame.shape[0])
            if frame.shape[1] < 1280 and t - self._size_warned_at > 30.0:
                self._size_warned_at = t
                self.get_logger().error(
                    f"❌ Camera gives only {frame.shape[1]}x{frame.shape[0]} (needs 1280x720) — "
                    f"cubes will look too small to detect. Usually the webcam is connected at "
                    f"USB 1.1 speed: re-plug it (directly into the PC) and check `lsusb -t` shows 480M.")
            if n_frame:
                dt = t - t_prev
                if dt > 0:
                    self._fps = 0.9 * self._fps + 0.1 / dt if self._fps else 1.0 / dt
            t_prev = t
            n_frame += 1
            if self.get_parameter("sw_auto_exposure").value and n_frame % AE_EVERY == 0:
                try:
                    self._auto_expose(cap, frame)
                except Exception as e:
                    self.get_logger().error(f"Auto-exposure error: {e}")

            try:
                undistorted, active_matrix, _ = undistort_image(
                    frame, self.camera_matrix, self.dist_coeffs, crop=False
                )
            except Exception:
                undistorted   = frame
                active_matrix = self.camera_matrix

            raw = undistorted.copy()         # detection draws on `undistorted`
            try:
                cubes = detect_colored_cubes(
                    undistorted, active_matrix,
                    cube_real_size_mm=CUBE_REAL_MM,
                )
            except Exception as e:
                cubes = []
                if time.monotonic() - last_err_log > 10.0:
                    self.get_logger().error(f"❌ Detection error: {e}")
                    last_err_log = time.monotonic()

            with self._frame_lock:
                self._history.append((t, cubes, active_matrix))
                self._latest_raw = raw

            try:
                self.image_pub.publish(self.bridge.cv2_to_imgmsg(undistorted, encoding='bgr8'))
            except Exception as e:
                self.get_logger().error(f"Failed to publish image: {e}")

            if self._stream_clients > 0:
                try:
                    self._update_stream(undistorted, cubes)
                except Exception as e:
                    if time.monotonic() - last_err_log > 10.0:
                        self.get_logger().error(f"Live view error: {e}")
                        last_err_log = time.monotonic()

        if cap is not None:
            cap.release()

    # ═════════════════════════════════════════════════════════════════════════
    # Sort cycle — sends a SortCube goal to the arm server
    # ═════════════════════════════════════════════════════════════════════════
    def start_sort_cycle(self, task_id: str = ""):
        if not self._sort_cube_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("❌ sort_cube action server not available.")
            self._cycle_active = False
            return

        self._detection_done = False
        goal_msg             = SortCube.Goal()
        goal_msg.task_id     = task_id

        self.get_logger().info(f"📤 Sending SortCube goal (task_id='{task_id}') — "
                               f"waiting for the pick server to accept...")
        self._sort_cube_client.send_goal_async(
            goal_msg,
            feedback_callback=self._sort_cube_feedback_cb
        ).add_done_callback(self._sort_cube_goal_response_cb)

    # ─────────────────────────────────────────────────────────────────────────
    # SortCube callbacks
    # ─────────────────────────────────────────────────────────────────────────
    def _sort_cube_feedback_cb(self, feedback_msg):
        status = feedback_msg.feedback.status
        self.get_logger().info(f"📣 SortCube feedback: {status}")

        if ("camera ready" in status.lower()
                and not self._detection_done and not self._detecting):
            self.get_logger().info("🟢 Arm at home — detecting from live feed")
            # Detection takes a few seconds: run it off the executor thread
            # so action callbacks keep being processed.
            self._detecting = True
            threading.Thread(target=self._run_detection_and_send, daemon=True).start()

    def _sort_cube_goal_response_cb(self, future):
        gh = future.result()
        if not gh.accepted:
            self.get_logger().error("❌ SortCube goal rejected (is a cycle already running?)")
            self._cycle_active = False
            return
        self.get_logger().info("✅ SortCube goal accepted.")
        gh.get_result_async().add_done_callback(self._sort_cube_result_cb)

    def _sort_cube_result_cb(self, future):
        self._cycle_active = False
        result = future.result().result

        if not result.success:
            self.get_logger().warn(f"⚠️ SortCube failed: {result.message}")
            return

        if result.color:
            self.get_logger().info(
                f"🎉 SortCube pick done: color='{result.color}'  "
                f"message='{result.message}'"
            )
            self.get_logger().info(
                f"🚗 Mobile robot should navigate to '{result.color}' drop zone, "
                f"then send task_id='place_{result.color}'"
            )
        else:
            self.get_logger().info(
                f"🎉 SortCube place done: {result.message}"
            )

    # ═════════════════════════════════════════════════════════════════════════
    # Detection — votes over several frames from the capture thread
    # ═════════════════════════════════════════════════════════════════════════
    @staticmethod
    def _cube_cam_mm(cube, matrix):
        """Camera-plane position (mm) of one detection, same formula as before."""
        dist = cube.get('distance_mm') or 0.0
        return (cube['x_px'] * dist / matrix[0, 0],
                cube['y_px'] * dist / matrix[1, 1])

    def _stable_target(self, samples):
        """Group the detections of several frames into cubes (same colour,
        within CLUSTER_MM). Return the averaged cube with the best priority
        that was seen in enough frames, or None."""
        n_frames = len(samples)
        clusters = []          # each: {'label', 'cx', 'cy', 'items': [(frame_i, cube, x, y)]}
        for i, (_, cubes, matrix) in enumerate(samples):
            for c in cubes:
                x, y = self._cube_cam_mm(c, matrix)
                for cl in clusters:
                    if (cl['label'] == c['label']
                            and math.hypot(x - cl['cx'], y - cl['cy']) <= CLUSTER_MM):
                        cl['items'].append((i, c, x, y))
                        k = len(cl['items'])
                        cl['cx'] += (x - cl['cx']) / k
                        cl['cy'] += (y - cl['cy']) / k
                        break
                else:
                    clusters.append({'label': c['label'], 'cx': x, 'cy': y,
                                     'items': [(i, c, x, y)]})

        need = max(MIN_HITS, int(math.ceil(MIN_HIT_RATIO * n_frames)))
        good = []
        for cl in clusters:
            hits = len({it[0] for it in cl['items']})
            if hits >= need:
                cl['hits'] = hits
                good.append(cl)
        if not good:
            return None, clusters

        order = [p.lower() for p in self._build_priority_order()]
        rank  = lambda cl: (order.index(cl['label'].lower())
                            if cl['label'].lower() in order else len(order))
        best  = min(good, key=lambda cl: (rank(cl),
                                          -np.median([it[1]['size_px'] for it in cl['items']])))

        items = best['items']
        # theta is 90°-periodic: average on the 4θ circle
        th = np.radians([it[1]['theta_deg'] for it in items]) * 4.0
        theta = (math.degrees(math.atan2(np.sin(th).mean(), np.cos(th).mean())) / 4.0) % 90.0
        return {
            'label':       best['label'],
            'x_mm':        float(np.median([it[2] for it in items])),
            'y_mm':        float(np.median([it[3] for it in items])),
            'distance_mm': float(np.median([it[1]['distance_mm'] for it in items])),
            'theta_deg':   round(theta, 1),
            'hits':        best['hits'],
            'frames':      n_frames,
            'items':       [(it[1], samples[it[0]][2]) for it in items],   # (cube, matrix)
        }, clusters

    def _top_face_pose(self, target):
        """Perspective-correct pose of the voted cube: fit the 3-D cube model
        to its silhouette in up to FIT_FRAMES frames, take the median.
        Returns (x_mm, y_mm, theta_deg, z_top_mm, n_fits, err_px) in the same
        convention as before (x/y from the IMAGE centre, at the top face), or
        None if no fit is good enough."""
        items = [it for it in target['items'] if 'blob' in it[0]]
        if not items:
            return None
        step = max(1, len(items) // FIT_FRAMES)
        xs, ys, ths, errs, z = [], [], [], [], None
        t0 = time.monotonic()
        for cube, matrix in items[::step][:FIT_FRAMES]:
            if xs and time.monotonic() - t0 > FIT_BUDGET_S:
                break
            f = fit_cube_top_face(cube['blob'], matrix, theta_hint_deg=cube['theta_deg'])
            if f is None or f['err_px'] > FIT_MAX_ERR_PX:
                continue
            z = f['z_top_mm']
            xs.append((f['u_top'] - cube['img_w'] / 2.0) * z / matrix[0, 0])
            ys.append((f['v_top'] - cube['img_h'] / 2.0) * z / matrix[1, 1])
            ths.append(f['theta_deg'])
            errs.append(f['err_px'])
        if not xs:
            return None
        th = np.radians(ths) * 4.0
        theta = (math.degrees(math.atan2(np.sin(th).mean(), np.cos(th).mean())) / 4.0) % 90.0
        return (float(np.median(xs)), float(np.median(ys)), round(theta, 1),
                z, len(xs), float(np.median(errs)))

    def _save_frame_srv(self, request, response):
        with self._frame_lock:
            raw = None if self._latest_raw is None else self._latest_raw.copy()
            cubes = list(self._history[-1][1]) if self._history else []
        if raw is None:
            response.success, response.message = False, 'no camera frame yet'
            return response
        try:
            os.makedirs(DEBUG_DIR, exist_ok=True)
            path = os.path.join(DEBUG_DIR, time.strftime('frame_%Y%m%d_%H%M%S.png'))
            cv2.imwrite(path, raw)
            seen = ', '.join(f"{c['label']}@({c['x_px']:+.0f},{c['y_px']:+.0f})px" for c in cubes) or 'none'
            cam = f'exposure={self._exposure} gain={self._gain}'
            response.success, response.message = True, f'{path}  detected: {seen}  {cam}'
            self.get_logger().info(f"💾 Saved {path}  (detected: {seen}, {cam})")
        except Exception as e:
            response.success, response.message = False, str(e)
        return response

    @staticmethod
    def _draw_target(img, color, x_mm, y_mm, theta_deg, z_mm, matrix, y_text=40):
        """Draw a pick target (top-face square, centre cross, label) on img."""
        h, w = img.shape[:2]
        u = x_mm * matrix[0, 0] / z_mm + w / 2.0
        v = y_mm * matrix[1, 1] / z_mm + h / 2.0
        half = CUBE_REAL_MM / 2.0 * matrix[0, 0] / z_mm          # half cube side in px
        th = math.radians(theta_deg)
        c, s_ = math.cos(th), math.sin(th)
        sq = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]], float) * half
        pts = (sq @ np.array([[c, s_], [-s_, c]]) + (u, v)).astype(np.int32)
        cv2.polylines(img, [pts], True, (255, 0, 255), 2)
        cv2.drawMarker(img, (int(u), int(v)), (255, 0, 255), cv2.MARKER_CROSS, 30, 2)
        cv2.putText(img, f"target {color} x={x_mm:+.1f} y={y_mm:+.1f}mm th={theta_deg:.1f}",
                    (20, y_text), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 0, 255), 2)

    # ── Live web view ──────────────────────────────────────────────────────
    def _update_stream(self, img, cubes):
        """Add status overlays to the (already annotated) frame, JPEG it and
        wake the browser connections."""
        h, w = img.shape[:2]
        cv2.drawMarker(img, (w // 2, h // 2), (0, 255, 255), cv2.MARKER_CROSS, 24, 1)
        state = "DETECTING" if self._detecting else "live"
        seen = ' '.join(sorted(c['label'] for c in cubes)) or '-'
        if self._frame_size and self._frame_size[0] < 1280:
            msg = f"CAMERA ONLY {self._frame_size[0]}x{self._frame_size[1]} - RE-PLUG WEBCAM (USB speed)"
            fs = max(0.4, w / 1600.0)
            cv2.putText(img, msg, (10, int(h * 0.5)), cv2.FONT_HERSHEY_SIMPLEX, fs, (0, 0, 255), max(1, int(fs * 2)))
        status = (f"{state}  {self._fps:4.1f} fps  exp {self._exposure} gain {self._gain}"
                  f"  cubes: {seen}")
        cv2.putText(img, status, (20, h - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4)
        cv2.putText(img, status, (20, h - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 1)
        ov = self._pick_overlay
        if ov is not None and time.monotonic() - ov[0] < PICK_OVERLAY_S:
            self._draw_target(img, *ov[1:])
        ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, STREAM_JPEG_QUALITY])
        if ok:
            with self._stream_cond:
                self._stream_jpg = jpg.tobytes()
                self._stream_seq += 1
                self._stream_cond.notify_all()

    def _start_stream_server(self, port):
        if port <= 0:
            return
        node = self

        class Handler(http.server.BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_GET(self):
                if self.path in ('/', '/index.html'):
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/html; charset=utf-8')
                    self.send_header('Content-Length', str(len(_STREAM_PAGE)))
                    self.end_headers()
                    self.wfile.write(_STREAM_PAGE)
                    return
                if not self.path.startswith('/stream'):
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.send_header('Cache-Control', 'no-cache')
                self.end_headers()
                node._stream_clients += 1
                last = -1
                try:
                    while node._capture_running:
                        with node._stream_cond:
                            node._stream_cond.wait_for(
                                lambda: node._stream_seq != last or not node._capture_running,
                                timeout=2.0)
                            jpg, last = node._stream_jpg, node._stream_seq
                        if jpg is None:
                            continue
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n'
                                         b'Content-Length: ' + str(len(jpg)).encode() +
                                         b'\r\n\r\n' + jpg + b'\r\n')
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass                                   # browser closed
                finally:
                    node._stream_clients -= 1

        try:
            srv = http.server.ThreadingHTTPServer(('0.0.0.0', port), Handler)
            srv.daemon_threads = True
        except OSError as e:
            self.get_logger().error(f"❌ Live view: cannot listen on port {port}: {e}")
            return
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        self.get_logger().info(f"🌐 Live view: http://<robot-ip>:{port}/  (this machine's IP)")

    def _save_pick_frame(self, color, x_mm, y_mm, theta_deg, z_mm, matrix):
        """Save the current frame with the chosen pick target drawn on it, and
        keep the target on the live view for PICK_OVERLAY_S."""
        if matrix is None:
            return
        self._pick_overlay = (time.monotonic(), color, x_mm, y_mm, theta_deg, z_mm, matrix)
        if not self.get_parameter("save_pick_frames").value:
            return
        with self._frame_lock:
            img = None if self._latest_raw is None else self._latest_raw.copy()
        if img is None:
            return
        try:
            h, w = img.shape[:2]
            self._draw_target(img, color, x_mm, y_mm, theta_deg, z_mm, matrix)
            cv2.drawMarker(img, (w // 2, h // 2), (0, 255, 255), cv2.MARKER_CROSS, 20, 1)
            os.makedirs(DEBUG_DIR, exist_ok=True)
            path = os.path.join(DEBUG_DIR, time.strftime(f'pick_%Y%m%d_%H%M%S_{color}.jpg'))
            cv2.imwrite(path, img)
            self.get_logger().info(f"💾 Pick frame: {path}")
        except Exception as e:
            self.get_logger().error(f"Could not save pick frame: {e}")

    def _save_failed_frame(self, reason):
        if not self.get_parameter("save_failed_frames").value:
            return
        with self._frame_lock:
            raw = None if self._latest_raw is None else self._latest_raw.copy()
        if raw is None:
            return
        try:
            os.makedirs(DEBUG_DIR, exist_ok=True)
            path = os.path.join(DEBUG_DIR, time.strftime('fail_%Y%m%d_%H%M%S.png'))
            cv2.imwrite(path, raw)
            self.get_logger().warn(f"💾 Saved frame for tuning ({reason}): {path}")
        except Exception as e:
            self.get_logger().error(f"Could not save debug frame: {e}")

    def _run_detection_and_send(self):
        try:
            t_ready  = time.monotonic()
            t_start  = t_ready + SETTLE_S
            deadline = t_start + DETECT_TIMEOUT_S
            target, clusters = None, []

            while time.monotonic() < deadline and rclpy.ok():
                time.sleep(0.1)
                now = time.monotonic()
                if now - t_start < VOTE_WINDOW_S:
                    continue                      # still filling the first window
                with self._frame_lock:
                    samples = [s for s in self._history
                               if s[0] >= max(t_start, now - VOTE_WINDOW_S)]
                if not samples:
                    continue
                target, clusters = self._stable_target(samples)
                if target is not None:
                    break

            if target is None:
                if not self._history or time.monotonic() - self._history[-1][0] > 1.0:
                    self.get_logger().error("❌ No camera frames — is the camera connected?")
                else:
                    seen = ', '.join(f"{c['label']}×{len({i[0] for i in c['items']})}"
                                     for c in clusters) or 'nothing'
                    self.get_logger().warn(
                        f"⚠️ No stable cube after {DETECT_TIMEOUT_S:.0f}s "
                        f"(last window saw: {seen}).")
                    self._save_failed_frame("no stable cube")
                return

            color     = target['label']
            dist_mm   = target['distance_mm']
            x_mm      = round(target['x_mm'], 1)
            y_mm      = round(target['y_mm'], 1)
            theta_deg = target['theta_deg']

            pose = self._top_face_pose(target)
            if pose is not None:
                fx_mm, fy_mm, ftheta, fz, n_fit, ferr = pose
                self.get_logger().info(
                    f"📐 top face: x_mm={fx_mm:+.1f}  y_mm={fy_mm:+.1f}  θ={ftheta:.1f}°  "
                    f"(blob centre was {x_mm:+.1f},{y_mm:+.1f} @ {dist_mm:.0f}mm, "
                    f"θ={theta_deg:.1f}°; {n_fit} fits, err {ferr:.1f}px)")
                x_mm, y_mm = round(fx_mm, 1), round(fy_mm, 1)
                theta_deg, dist_mm = ftheta, fz
            else:
                self.get_logger().warn("⚠️ Top-face fit failed — using blob centre")

            self.get_logger().info(
                f"📷 {color}: x_mm={x_mm:+.1f}  y_mm={y_mm:+.1f}  "
                f"dist={dist_mm:.0f}mm  θ={theta_deg:.1f}°  "
                f"(seen in {target['hits']}/{target['frames']} frames)"
            )

            self._save_pick_frame(color, x_mm, y_mm, theta_deg, dist_mm,
                                  target['items'][-1][1] if target.get('items') else None)

            self._detection_done = True
            if self.get_parameter("detect_only").value:
                self.get_logger().info("🔍 detect_only — not sending PickAndPlace")
                return
            self._send_pick_and_place_goal(x_mm, y_mm, theta_deg, color, dist_mm)
        finally:
            self._detecting = False

    # ─────────────────────────────────────────────────────────────────────────
    def _send_pick_and_place_goal(self, x_mm, y_mm, theta_deg, color, dist_mm):
        if not self._pick_place_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error("❌ pick_and_place server not available.")
            return

        goal_msg = PickAndPlace.Goal()
        pose     = Pose()

        pose.position.x    = round(x_mm    / 1000.0, 6)
        pose.position.y    = round(y_mm    / 1000.0, 6)
        pose.position.z    = round(dist_mm / 1000.0, 6)
        pose.orientation.z = round(theta_deg, 2)
        pose.orientation.w = 1.0

        goal_msg.target_pose = pose
        goal_msg.color       = color

        self.get_logger().info(
            f"📤 PickAndPlace: {color}  "
            f"x={x_mm/1000:+.4f}m  y={y_mm/1000:+.4f}m  "
            f"dist={dist_mm/1000:.4f}m  θ={theta_deg:.1f}°"
        )

        self._pick_place_client.send_goal_async(
            goal_msg,
            feedback_callback=self._pick_place_feedback_cb
        ).add_done_callback(self._pick_place_goal_response_cb)

    def _pick_place_feedback_cb(self, feedback_msg):
        self.get_logger().info(f"📣 PickAndPlace: {feedback_msg.feedback.status}")

    def _pick_place_goal_response_cb(self, future):
        gh = future.result()
        if not gh.accepted:
            self.get_logger().error("❌ PickAndPlace goal rejected.")
            return
        self.get_logger().info("✅ PickAndPlace goal accepted.")
        gh.get_result_async().add_done_callback(self._pick_place_result_cb)

    def _pick_place_result_cb(self, future):
        result = future.result().result
        if result.success:
            self.get_logger().info(f"🎉 PickAndPlace done: {result.message}")
        else:
            self.get_logger().warn(f"⚠️ PickAndPlace failed: {result.message}")

    # ─────────────────────────────────────────────────────────────────────────
    def _build_priority_order(self):
        p = {
            'Red':   self.get_parameter("red_priority").get_parameter_value().integer_value,
            'Green': self.get_parameter("green_priority").get_parameter_value().integer_value,
            'Blue':  self.get_parameter("blue_priority").get_parameter_value().integer_value,
        }
        return [k for k, _ in sorted(p.items(), key=lambda item: item[1])]


def main(args=None):
    rclpy.init(args=args)
    node = ColorPoseClient()

    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)

    def spin():
        try:
            executor.spin()
        except Exception:
            pass                             # context shut down by Ctrl+C

    spin_thread = threading.Thread(target=spin, daemon=True)
    spin_thread.start()

    print("\n🎥 Live view: http://<robot-ip>:8080/   (ROS topic /detection_feed)")
    print("Press ENTER to start a sort cycle, Ctrl+C to quit.\n")

    cycle = {'n': 0, 't': 0.0}
    lock = threading.Lock()

    def start_cycle():
        with lock:
            if node._cycle_active and time.monotonic() - cycle['t'] < CYCLE_STUCK_S:
                print("⏳ A cycle is still running — ENTER ignored (wait for it to finish).")
                return
            if node._cycle_active:
                print(f"⚠️ Previous cycle gave no result for {CYCLE_STUCK_S:.0f}s — starting a new one.")
            node._cycle_active = True
            cycle['t'] = time.monotonic()
            cycle['n'] += 1
            n = cycle['n']
        print(f"🔄 Starting sort cycle #{n} — robot moving to home first...")
        node._detection_done = False
        node.start_sort_cycle(task_id=f"sort_{n:03d}")

    def auto_start():
        log = node.get_logger()
        log.info("⏳ auto_start: waiting for MoveIt (/move_action), the pick server and the camera...")
        t0 = time.monotonic()
        while rclpy.ok():
            names = [n for n, _ in rclpy.action.get_action_names_and_types(node)] if rclpy.ok() else []
            if ('/move_action' in names and '/sort_cube' in names
                    and node._sort_cube_client.server_is_ready() and node._history):
                break
            if time.monotonic() - t0 > AUTO_START_TIMEOUT_S:
                log.error(f"❌ auto_start: not ready after {AUTO_START_TIMEOUT_S:.0f}s "
                          f"(move_action={'/move_action' in names}, sort_cube={'/sort_cube' in names}, "
                          f"camera={bool(node._history)}) — press ENTER to start by hand")
                return
            time.sleep(1.0)
        log.info(f"✅ Everything is up — first pick in {AUTO_START_DELAY_S:.0f}s")
        time.sleep(AUTO_START_DELAY_S)       # let the server finish starting up
        if rclpy.ok():
            start_cycle()

    if node.get_parameter("auto_start").value:
        threading.Thread(target=auto_start, daemon=True).start()

    try:
        while rclpy.ok():
            try:
                input()
            except EOFError:                 # no keyboard (started from a launch/service)
                while rclpy.ok():
                    time.sleep(1.0)
                break
            if not rclpy.ok():
                break
            start_cycle()
    except KeyboardInterrupt:
        pass

    node._capture_running = False
    node._capture_thread.join(timeout=3.0)   # stop publishing before the node goes away
    executor.shutdown(timeout_sec=1.0)
    node.destroy_node()
    rclpy.try_shutdown()                     # Ctrl+C may already have shut ROS down


if __name__ == '__main__':
    main()
