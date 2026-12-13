"""
Computer Vision Utilities for Camera-Relative Object Detection (Webcam)
White-background tuned for 3x3x3 cm cubes (Red / Green / Blue).

Run this file directly to open a live debug view + click-to-print HSV:
    python3 vision_utils.py [camera_index_or_device]
"""

import cv2
import numpy as np


# =============================================================================
#  Calibration
# =============================================================================

def load_calibration(file_path='camera_calibration_data.npz'):
    data = np.load(file_path)
    return data['camera_matrix'], data['dist_coeffs']


_undistort_cache = {}


def undistort_image(img, cam_mtx, dist, crop=False):
    """Remove lens distortion. Maps are cached (computed once per size)."""
    h, w = img.shape[:2]
    key = (w, h, crop)
    if key not in _undistort_cache:
        alpha = 0 if crop else 1
        new_mtx, roi = cv2.getOptimalNewCameraMatrix(cam_mtx, dist, (w, h), alpha, (w, h))
        map1, map2 = cv2.initUndistortRectifyMap(
            cam_mtx, dist, None, new_mtx, (w, h), cv2.CV_16SC2)
        _undistort_cache[key] = (map1, map2, new_mtx, roi)
    map1, map2, new_mtx, roi = _undistort_cache[key]
    undist = cv2.remap(img, map1, map2, cv2.INTER_LINEAR)
    if crop:
        x, y, cw, ch = roi
        undist = undist[y:y + ch, x:x + cw]
    return undist, new_mtx, roi


# =============================================================================
#  Coordinate helpers
# =============================================================================

def pixel_to_camera_coords(pixel_x, pixel_y, frame_shape, cam_mtx):
    fx, fy = cam_mtx[0, 0], cam_mtx[1, 1]
    cx, cy = cam_mtx[0, 2], cam_mtx[1, 2]
    return (round((pixel_x - cx) / fx, 4),
            round((pixel_y - cy) / fy, 4))


def pixel_to_mm_from_corner(pixel_x_from_centre, pixel_y_from_centre,
                            distance_mm, cam_mtx):
    if cam_mtx is None or distance_mm is None:
        return None, None
    fx, fy = cam_mtx[0, 0], cam_mtx[1, 1]
    cx, cy = cam_mtx[0, 2], cam_mtx[1, 2]
    img_x = pixel_x_from_centre + cx
    img_y = pixel_y_from_centre + cy
    return round((img_x / fx) * distance_mm, 1), round((img_y / fy) * distance_mm, 1)


def _edge_angle(cnt):
    """Cube orientation (0..90 deg) from its hull edges: length-weighted
    circular mean of edge directions (mod 90). Much less sensitive to a few
    stray pixels than minAreaRect."""
    hull = cv2.convexHull(cnt)
    peri = cv2.arcLength(hull, True)
    poly = cv2.approxPolyDP(hull, 0.02 * peri, True).reshape(-1, 2).astype(np.float64)
    if len(poly) >= 4:
        d = np.roll(poly, -1, axis=0) - poly
        length = np.hypot(d[:, 0], d[:, 1])
        ang = np.arctan2(d[:, 1], d[:, 0]) * 4.0          # 90-deg periodic
        c, s_ = (length * np.cos(ang)).sum(), (length * np.sin(ang)).sum()
        if c * c + s_ * s_ > 1e-6:
            return float(np.degrees(np.arctan2(s_, c)) / 4.0 % 90.0)
    return float(cv2.minAreaRect(cnt)[2] % 90.0)


def estimate_pose_2d(cnt, frame_shape, cam_mtx):
    """
    Returns (x_px, y_px, x_norm, y_norm, theta_deg, size_px), all None on failure.
    x_px/y_px : centroid relative to the IMAGE centre (as before)
    theta_deg : 0..90 (cube is 90-deg symmetric)
    size_px   : sqrt(contour area)
    """
    if cnt is None or len(cnt) < 5:
        return (None,) * 6

    M = cv2.moments(cnt)
    if M['m00'] < 1:
        return (None,) * 6
    cx, cy = M['m10'] / M['m00'], M['m01'] / M['m00']

    theta_deg = round(_edge_angle(cnt), 1)

    fh, fw = frame_shape[:2]
    x_px = round(cx - fw / 2, 1)
    y_px = round(cy - fh / 2, 1)
    x_norm, y_norm = pixel_to_camera_coords(cx, cy, frame_shape, cam_mtx)
    size_px = round(float(np.sqrt(cv2.contourArea(cnt))), 1)
    return (x_px, y_px, x_norm, y_norm, theta_deg, size_px)


def estimate_relative_distance(size_px, known_real_size_mm, focal_length_px):
    if size_px <= 0 or known_real_size_mm <= 0 or focal_length_px <= 0:
        return None
    return round((known_real_size_mm * focal_length_px) / size_px, 1)


def focal_px(cam_mtx):
    if cam_mtx is None:
        return 600.0
    return (cam_mtx[0, 0] + cam_mtx[1, 1]) / 2.0


# =============================================================================
#  Cube detection
# =============================================================================

CUBE_REAL_MM = 30.0

# ---- TUNABLE (use the debug view at the bottom of this file) ----------------
# Colour is judged in CIE-Lab (intensity-independent), so shadows on cubes and
# dark blue still work, while grey shadows on the white table are ignored.
CHROMA_MIN = {'Red': 22.0, 'Green': 16.0, 'Blue': 12.0}   # min colourfulness
L_MIN      = 12          # ignore near-black pixels (L is 0..255 in OpenCV)
HUE_ANGLE  = {           # Lab hue angle atan2(b, a) in degrees, 0..360
    'Red':   (340.0, 65.0),    # wraps through 0
    'Green': (100.0, 200.0),
    'Blue':  (215.0, 335.0),   # includes purple-shifted webcam blue
}
DIST_RANGE_MM  = (80.0, 500.0)   # plausible camera->cube distance
MIN_SOLIDITY   = 0.80
MIN_RECT_FILL  = 0.72            # contour area / minAreaRect area
MIN_SQUARENESS = 0.60            # min(w,h)/max(w,h) of minAreaRect
# -----------------------------------------------------------------------------

_K_OPEN  = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
_K_CLOSE = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))


def _local_background(ch8, small_size, full_size, ksize):
    """Per-pixel background level of a uint8 channel: a big median on a
    downscaled copy removes the cubes (smaller than the window) and keeps the
    table's own brightness / colour cast, including shadow patches."""
    sm = cv2.resize(ch8, small_size, interpolation=cv2.INTER_AREA)
    k = min(ksize, (min(small_size) // 2) * 2 - 1)
    k = max(k | 1, 3)
    sm = cv2.medianBlur(sm, k)
    return cv2.resize(sm, full_size, interpolation=cv2.INTER_LINEAR).astype(np.float32)


BG_WINDOW_PX  = 330     # median window (full-res px): must be > ~2.5x a cube
DARK_BOOST_MAX = 2.6    # max colour-strength boost for pixels darker than their surroundings


def _lab_chroma_hue(frame):
    """Return (L, chroma, hue_deg), colour measured relative to the LOCAL table
    (so shadow patches and their colour cast are cancelled)."""
    blur = cv2.GaussianBlur(frame, (7, 7), 0)          # tame sensor / JPEG noise
    lab = cv2.cvtColor(blur, cv2.COLOR_BGR2LAB)
    L8 = lab[..., 0]
    H, W = L8.shape
    f = max(W // 160, 1)
    small = (max(W // f, 4), max(H // f, 4))
    k = max(int(BG_WINDOW_PX / f) | 1, 3)

    bgL = _local_background(L8,         small, (W, H), k)
    bgA = _local_background(lab[..., 1], small, (W, H), k)
    bgB = _local_background(lab[..., 2], small, (W, H), k)

    a = lab[..., 1].astype(np.float32) - bgA
    b = lab[..., 2].astype(np.float32) - bgB
    chroma = cv2.magnitude(a, b)
    hue = np.degrees(np.arctan2(b, a)) % 360.0

    # Dark objects on a lit/shadowed table have compressed Lab chroma; boost it
    # in proportion to how much darker the pixel is than its local background.
    Lf = L8.astype(np.float32)
    boost = np.clip(np.sqrt(bgL / np.maximum(Lf, 20.0)), 1.0, DARK_BOOST_MAX)
    return L8, chroma * boost, hue


BRIGHT_TARGET   = 200.0  # dark frames are scaled so their brightest 1 % reaches this
BRIGHT_MAX_GAIN = 6.0


def _normalise_brightness(frame):
    """Dark frames (dim room, camera at max exposure) keep their colour but at
    low values, which the fixed chroma thresholds read as grey. Scale such a
    frame up so its brightest ~1 % reaches BRIGHT_TARGET. Very dark frames
    (scale > 2) are smoothed first, otherwise sensor noise is amplified into
    ragged cube outlines. Normal frames are returned unchanged."""
    p99 = float(np.percentile(frame[::4, ::4].max(axis=2), 99))
    g = min(BRIGHT_TARGET / max(p99, 1.0), BRIGHT_MAX_GAIN)
    if g <= 1.15:
        return frame
    if g > 2.0:
        frame = cv2.GaussianBlur(frame, (0, 0), 3)
    return cv2.convertScaleAbs(frame, alpha=g)


def _hue_in(hue, lo, hi):
    return ((hue >= lo) | (hue <= hi)) if lo > hi else ((hue >= lo) & (hue <= hi))


def _colour_masks(frame):
    """Return {colour: binary mask}."""
    L, chroma, hue = _lab_chroma_hue(frame)
    dark_ok = L >= L_MIN
    masks = {}
    for name, (lo, hi) in HUE_ANGLE.items():
        m = (_hue_in(hue, lo, hi) & (chroma >= CHROMA_MIN[name]) & dark_ok)
        m = m.astype(np.uint8) * 255
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN,  _K_OPEN,  iterations=1)
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, _K_CLOSE, iterations=2)
        masks[name] = m
    return masks, chroma, hue


REFINE_FRAC = 0.6      # keep pixels with chroma >= 60 % of this cube's own colour


def _refine_contour(cnt, chroma, hue, name, shape):
    """Re-threshold one blob relative to ITS OWN colour strength so shadow
    penumbra / dim side faces (low chroma) are cut away before measuring pose."""
    H, W = shape[:2]
    x, y, bw, bh = cv2.boundingRect(cnt)
    pad = 6
    x0, y0 = max(x - pad, 0), max(y - pad, 0)
    x1, y1 = min(x + bw + pad, W), min(y + bh + pad, H)
    rc, rh = chroma[y0:y1, x0:x1], hue[y0:y1, x0:x1]

    filled = np.zeros(rc.shape, np.uint8)
    cv2.drawContours(filled, [cnt - np.array([x0, y0], dtype=cnt.dtype)], -1, 255, -1)
    inside = rc[filled > 0]
    if inside.size < 50:
        return cnt

    thr = max(CHROMA_MIN[name], REFINE_FRAC * float(np.percentile(inside, 80)))
    lo, hi = HUE_ANGLE[name]
    m = (_hue_in(rh, lo, hi) & (rc >= thr)).astype(np.uint8) * 255
    m = cv2.bitwise_and(m, filled)                       # only shrink, never grow
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, _K_OPEN)
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cs:
        return cnt
    best = max(cs, key=cv2.contourArea)
    if cv2.contourArea(best) < 0.5 * cv2.contourArea(cnt):
        return cnt
    return best + np.array([[[x0, y0]]], dtype=best.dtype)


# =============================================================================
#  Top-face pose from the cube silhouette (perspective-correct)
# =============================================================================
# At the detection pose the camera looks down at the table. A cube away from
# the image centre shows a side face as well as its top, so the coloured blob
# is pulled towards the image centre and looks bigger (closer) than the top
# face. fit_cube_top_face() fits a 3-D cube standing on the table whose
# projected outline (convex hull of its 8 corners) matches the blob, and
# returns the TOP face centre and angle.
#
# CAMERA_TO_TABLE_MM: camera -> table distance at the detection pose. Measured
# 2026-12-02 by fitting it as a free parameter on 31 cubes in 11 frames:
# median 155 mm (spread 149-165). Re-measure if the home pose or the camera
# mount changes.
CAMERA_TO_TABLE_MM = 155.0
FIT_MAX_ERR_PX     = 8.0     # RMS outline error above which a fit is not trusted

_UNIT_SQ = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]], float) / 2.0


def cube_corners_px(X, Y, th, cam_mtx, table_mm=CAMERA_TO_TABLE_MM,
                    cube_mm=CUBE_REAL_MM):
    """Image corners (top face, bottom face; 4x2 each) of a cube standing on
    the table with its centre axis at camera-frame X, Y (mm), rotated th (rad)."""
    fx, fy, cx, cy = cam_mtx[0, 0], cam_mtx[1, 1], cam_mtx[0, 2], cam_mtx[1, 2]
    c, s = np.cos(th), np.sin(th)
    xy = (_UNIT_SQ * cube_mm) @ np.array([[c, s], [-s, c]]) + (X, Y)
    faces = []
    for z in (table_mm - cube_mm, table_mm):
        faces.append(np.c_[fx * xy[:, 0] / z + cx, fy * xy[:, 1] / z + cy])
    return faces[0], faces[1]


def _dist_to_polygon(P, poly):
    """Distance of each point in P (Nx2) to the closed polygon outline."""
    A, B = poly, np.roll(poly, -1, axis=0)
    AB = B - A
    AP = P[:, None, :] - A[None]
    t = np.clip((AP * AB).sum(-1) / np.maximum((AB * AB).sum(-1), 1e-9), 0.0, 1.0)
    d = AP - t[..., None] * AB
    return np.sqrt((d * d).sum(-1)).min(axis=1)


def fit_cube_top_face(blob, cam_mtx, theta_hint_deg=None,
                      table_mm=CAMERA_TO_TABLE_MM, cube_mm=CUBE_REAL_MM):
    """Fit the cube model to one colour blob (contour of top + visible sides).
    Returns dict(u_top, v_top: top-face centre in px; theta_deg 0..90;
    X_mm, Y_mm: cube centre in camera frame from the principal point;
    z_top_mm; err_px: RMS outline error; top_px: 4x2 corners) or None."""
    try:
        from scipy.optimize import minimize
    except ImportError:
        return None
    pts = blob.reshape(-1, 2).astype(float)
    if len(pts) < 8:
        return None
    if len(pts) > 80:
        pts = pts[np.linspace(0, len(pts) - 1, 80).astype(int)]
    M = cv2.moments(blob)
    if M['m00'] < 1:
        return None
    fx, fy, cx, cy = cam_mtx[0, 0], cam_mtx[1, 1], cam_mtx[0, 2], cam_mtx[1, 2]
    z_top = table_mm - cube_mm
    X0 = (M['m10'] / M['m00'] - cx) * z_top / fx
    Y0 = (M['m01'] / M['m00'] - cy) * z_top / fy
    th0 = np.radians(theta_hint_deg if theta_hint_deg is not None else _edge_angle(blob))

    def cost(p):
        top, bot = cube_corners_px(p[0], p[1], p[2], cam_mtx, table_mm, cube_mm)
        hull = cv2.convexHull(np.vstack([top, bot]).astype(np.float32))
        d = _dist_to_polygon(pts, hull.reshape(-1, 2).astype(float))
        return float(np.mean(np.minimum(d, 8.0) ** 2))     # robust: clip outliers

    best = None
    for dth in (0.0, np.pi / 4):                          # angle hint may be 45° off
        r = minimize(cost, [X0, Y0, th0 + dth], method='Nelder-Mead',
                     options={'xatol': 0.05, 'fatol': 1e-3, 'maxiter': 400})
        if best is None or r.fun < best.fun:
            best = r
    X, Y, th = best.x
    top, _ = cube_corners_px(X, Y, th, cam_mtx, table_mm, cube_mm)
    u, v = top.mean(axis=0)
    return {'u_top': float(u), 'v_top': float(v),
            'theta_deg': float(np.degrees(th) % 90.0),
            'X_mm': float(X), 'Y_mm': float(Y), 'z_top_mm': z_top,
            'err_px': float(np.sqrt(best.fun)), 'top_px': top}


def detect_colored_cubes(frame, cam_mtx,
                         estimate_distance=False,
                         cube_real_size_mm=CUBE_REAL_MM,
                         draw=True):
    """
    Detect red/green/blue cubes. Returns list of dicts with keys:
        type, label, x_px, y_px, x_norm, y_norm, theta_deg, size_px,
        distance_mm, x_corner_mm, y_corner_mm,
        blob (raw silhouette contour, for fit_cube_top_face), img_w, img_h
    x_px/y_px/theta/distance come from the blob and are biased by visible side
    faces; use fit_cube_top_face() for the accurate top-face pose.
    """
    detected = []
    fl = focal_px(cam_mtx)
    fh, fw = frame.shape[:2]

    # expected apparent side length (px) from the allowed distance range
    max_side = cube_real_size_mm * fl / DIST_RANGE_MM[0]
    min_side = cube_real_size_mm * fl / DIST_RANGE_MM[1]
    min_area = (min_side * 0.7) ** 2
    max_area = (max_side * 1.4) ** 2

    masks, chroma, hue = _colour_masks(_normalise_brightness(frame))
    for name, mask in masks.items():
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                       cv2.CHAIN_APPROX_NONE)
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if not (min_area <= area <= max_area):
                continue

            blob = cnt                  # full silhouette (top + sides) for fit_cube_top_face

            # Trim dim side faces / shadow edge / blur fringe BEFORE the shape
            # and border tests: a cube seen off-centre shows a side face that
            # makes the blob non-square, and the fringe can reach the border.
            cnt = _refine_contour(cnt, chroma, hue, name, frame.shape)
            area = cv2.contourArea(cnt)
            if not (min_area <= area <= max_area):
                continue

            x, y, w, h = cv2.boundingRect(cnt)

            # partly visible cube -> wrong centre/size
            if x <= 2 or y <= 2 or x + w >= fw - 2 or y + h >= fh - 2:
                continue

            hull_area = cv2.contourArea(cv2.convexHull(cnt))
            if hull_area < 1 or area / hull_area < MIN_SOLIDITY:
                continue

            # squareness via rotated rectangle (rotation invariant)
            (_, _), (rw, rh), _ = cv2.minAreaRect(cnt)
            if rw < 1 or rh < 1:
                continue
            if min(rw, rh) / max(rw, rh) < MIN_SQUARENESS:
                continue
            if area / (rw * rh) < MIN_RECT_FILL:
                continue

            x_px, y_px, x_norm, y_norm, theta, size_px = \
                estimate_pose_2d(cnt, frame.shape, cam_mtx)
            if x_px is None:
                continue

            dist_mm = estimate_relative_distance(size_px, cube_real_size_mm, fl)
            if dist_mm is None or not (DIST_RANGE_MM[0] <= dist_mm <= DIST_RANGE_MM[1]):
                continue

            x_c, y_c = pixel_to_mm_from_corner(x_px, y_px, dist_mm, cam_mtx)

            detected.append({
                'type': 'Cube', 'label': name,
                'x_px': x_px, 'y_px': y_px,
                'x_norm': x_norm, 'y_norm': y_norm,
                'theta_deg': theta, 'size_px': size_px,
                'distance_mm': dist_mm,
                'x_corner_mm': x_c, 'y_corner_mm': y_c,
                'blob': blob, 'img_w': fw, 'img_h': fh,
            })

            if draw:
                box = cv2.boxPoints(cv2.minAreaRect(cnt)).astype(int)
                cv2.drawContours(frame, [box], 0, (0, 255, 255), 3)
                cv2.putText(frame, f'{name} {dist_mm:.0f}mm {theta:.0f}deg',
                            (x, max(y - 10, 20)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)

    return detected


def get_highest_priority_cube(cubes: list, priority_order: list = None):
    if not cubes:
        return None
    if priority_order:
        for color in [c.lower() for c in priority_order]:
            matches = [c for c in cubes if c['label'].lower() == color]
            if matches:
                return max(matches, key=lambda c: c['size_px'])
    return max(cubes, key=lambda c: c['size_px'])


# =============================================================================
#  Debug / tuning tool:  python3 vision_utils.py
#  Shows the live detection + the 3 colour masks. Click any pixel to print its
#  Lab chroma/hue so you can tune CHROMA_MIN / HUE_ANGLE for your lighting.
# =============================================================================
if __name__ == '__main__':
    import sys
    src = sys.argv[1] if len(sys.argv) > 1 else '/dev/video0'
    src = int(src) if src.isdigit() else src
    cap = cv2.VideoCapture(src, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)

    try:
        K, D = load_calibration('camera_calibration_data.npz')
    except Exception:
        K, D = None, None
        print('No calibration file found - using fx=fy=900 guess')

    state = {'raw': None}

    def on_click(ev, mx, my, *_):
        if ev == cv2.EVENT_LBUTTONDOWN and state['raw'] is not None:
            L, ch, hu = _lab_chroma_hue(state['raw'])
            print(f'({mx},{my}) L={int(L[my, mx])} chroma={ch[my, mx]:.1f} hue={hu[my, mx]:.0f}deg')

    cv2.namedWindow('detect')
    cv2.setMouseCallback('detect', on_click)

    while True:
        ok, frame = cap.read()
        if not ok:
            continue
        if K is not None:
            frame, K2, _ = undistort_image(frame, K, D)
        else:
            f = 900.0
            K2 = np.array([[f, 0, frame.shape[1] / 2],
                           [0, f, frame.shape[0] / 2], [0, 0, 1]])
        state['raw'] = frame.copy()
        masks, _, _ = _colour_masks(frame)
        cubes = detect_colored_cubes(frame, K2)
        small = [cv2.resize(m, (320, 180)) for m in masks.values()]
        cv2.imshow('masks R|G|B', np.hstack(small))
        cv2.imshow('detect', frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break
    cap.release()
    cv2.destroyAllWindows()
