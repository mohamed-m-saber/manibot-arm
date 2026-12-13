#!/usr/bin/env python3
import cv2
import time
from arm_control_py import ServoControl

# ========================= CONFIG =========================
CAMERA_ID = 0
ARUCO_DICT = cv2.aruco.DICT_5X5_250

SERVO_PAN   = 1     # Joint 1 - Pan  (horizontal)
SERVO_TILT0 = 2     # Joint 2 - Tilt (overflow)
SERVO_TILT1 = 3     # Joint 3 - Tilt (primary)
SERVO_TILT2 = 4     # Joint 4 - Tilt (primary)

CENTER_X = 320
CENTER_Y = 240
DEADZONE = 15

# ===================== INITIAL ANGLES =====================
INIT_PAN_ANGLE    =   0.0
INIT_TILT0_ANGLE  =   0.0   # Joint 2
INIT_TILT1_ANGLE  = -60.0   # Joint 3
INIT_TILT2_ANGLE  =  30.0   # Joint 4

# ==================== CONTROL GAINS ======================
GAIN_PAN          = -0.015
GAIN_TILT         = -0.015
J2_OVERFLOW_SCALE =  0.3    # How much J2 moves when J3/J4 are maxed

# ===================== JOINT LIMITS =======================
J2_MIN, J2_MAX = -90,  90
J3_MIN, J3_MAX = -90,  10
J4_MIN, J4_MAX =   0,  90

PULSE_PER_DEGREE = 1000.0 / 240.0

def degrees_to_pulse(deg):
    pulse = 500 + deg * PULSE_PER_DEGREE
    return int(max(50, min(950, pulse)))

# ======================= SETUP =======================
cap = cv2.VideoCapture(CAMERA_ID)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

aruco_dict = cv2.aruco.getPredefinedDictionary(ARUCO_DICT)
parameters = cv2.aruco.DetectorParameters()

print("🎯 ArUco Tracker - Pan + Tilt (J1, J2, J3, J4)")
print(f"Init → Pan: {INIT_PAN_ANGLE}° | J2: {INIT_TILT0_ANGLE}° | J3: {INIT_TILT1_ANGLE}° | J4: {INIT_TILT2_ANGLE}°")
print(f"Gains → Pan: {GAIN_PAN} | Tilt: {GAIN_TILT} | J2 overflow scale: {J2_OVERFLOW_SCALE}")

# ================= INITIAL POSITION =================
print("🏠 Moving to initial position...")
ServoControl.setMoreBusServoMove([
    (SERVO_PAN,   degrees_to_pulse(INIT_PAN_ANGLE)),
    (SERVO_TILT0, degrees_to_pulse(INIT_TILT0_ANGLE)),
    (SERVO_TILT1, degrees_to_pulse(INIT_TILT1_ANGLE)),
    (SERVO_TILT2, degrees_to_pulse(INIT_TILT2_ANGLE)),
], 1000)
time.sleep(2.0)
print("✅ Ready!\n")

# ================= STATE VARIABLES =================
pan_angle   = INIT_PAN_ANGLE
tilt0_angle = INIT_TILT0_ANGLE   # J2
tilt1_angle = INIT_TILT1_ANGLE   # J3
tilt2_angle = INIT_TILT2_ANGLE   # J4

try:
    while True:
        ret, frame = cap.read()
        if not ret:
            break

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = cv2.aruco.detectMarkers(gray, aruco_dict, parameters=parameters)

        j2_active = False

        if ids is not None and len(ids) > 0:
            c = corners[0][0]
            center_x = int(c[:, 0].mean())
            center_y = int(c[:, 1].mean())

            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            cv2.circle(frame, (center_x, center_y), 8, (0, 255, 0), -1)

            error_x = center_x - CENTER_X
            error_y = center_y - CENTER_Y

            # --- Pan correction (horizontal) ---
            if abs(error_x) > DEADZONE:
                pan_angle += error_x * GAIN_PAN
                pan_angle  = max(-80, min(80, pan_angle))

            # --- Tilt correction (vertical) ---
            if abs(error_y) > DEADZONE:
                delta_tilt = error_y * GAIN_TILT

                new_tilt1 = tilt1_angle + delta_tilt
                new_tilt2 = tilt2_angle + delta_tilt

                j3_maxed = new_tilt1 < J3_MIN or new_tilt1 > J3_MAX
                j4_maxed = new_tilt2 < J4_MIN or new_tilt2 > J4_MAX

                if j3_maxed or j4_maxed:
                    # J3/J4 at limit — J2 absorbs the overflow (inverted)
                    tilt0_angle += -delta_tilt * J2_OVERFLOW_SCALE
                    tilt0_angle  = max(J2_MIN, min(J2_MAX, tilt0_angle))
                    j2_active = True
                elif abs(tilt0_angle) > 1.0:
                    # J2 is away from 0 — return it to 0 before moving J3/J4
                    return_step = delta_tilt * J2_OVERFLOW_SCALE
                    if abs(tilt0_angle - return_step) < abs(tilt0_angle):
                        tilt0_angle -= return_step
                    else:
                        tilt0_angle = 0.0   # Snap to 0 if overshot
                    j2_active = True
                else:
                    # J2 is at 0 (or close enough) — normal J3/J4 movement
                    tilt0_angle = 0.0   # Lock it exactly at 0
                    tilt1_angle = new_tilt1
                    tilt2_angle = new_tilt2

            # Send all four joints
            ServoControl.setMoreBusServoMove([
                (SERVO_PAN,   degrees_to_pulse(pan_angle)),
                (SERVO_TILT0, degrees_to_pulse(tilt0_angle)),
                (SERVO_TILT1, degrees_to_pulse(tilt1_angle)),
                (SERVO_TILT2, degrees_to_pulse(tilt2_angle)),
            ], 80)

            # HUD
            j2_color = (0, 100, 255) if j2_active else (180, 180, 180)
            cv2.putText(frame, f"Pan  (J1): {pan_angle:5.1f}°", (10, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 255, 0), 2)
            cv2.putText(frame, f"Tilt (J2): {tilt0_angle:5.1f}° {'[ACTIVE]' if j2_active else '[idle]'}",
                        (10, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.75, j2_color, 2)
            cv2.putText(frame, f"Tilt (J3): {tilt1_angle:5.1f}°", (10, 100),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 200, 255), 2)
            cv2.putText(frame, f"Tilt (J4): {tilt2_angle:5.1f}°", (10, 130),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 200, 255), 2)
            cv2.putText(frame, f"Err X: {error_x:+4d}px  Err Y: {error_y:+4d}px", (10, 160),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 100), 2)

        else:
            cv2.putText(frame, "No ArUco marker detected", (10, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)

        # Crosshair guides
        cv2.line(frame, (CENTER_X, 0), (CENTER_X, 480), (0, 0, 255), 1)
        cv2.line(frame, (0, CENTER_Y), (640, CENTER_Y), (0, 0, 255), 1)

        cv2.imshow("ArUco Pan+Tilt Tracker (J1, J2, J3, J4)", frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

        time.sleep(0.02)

except KeyboardInterrupt:
    print("\nStopped by user")
finally:
    cap.release()
    cv2.destroyAllWindows()
    print("Camera released.")
