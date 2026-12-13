import cv2
import numpy as np

# =========================
# Chessboard configuration
# =========================
number_of_squares_X = 10   # total squares horizontally
number_of_squares_Y = 7    # total squares vertically

# Inner corners (IMPORTANT)
nX = number_of_squares_X - 1  # 9
nY = number_of_squares_Y - 1  # 6

square_size = 0.023  # meters

# =========================
# Prepare object points
# =========================
object_points = []  # 3D points in real world
image_points = []   # 2D points in image

criteria = (cv2.TERM_CRITERIA_EPS + 
            cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

object_points_3D = np.zeros((nX * nY, 3), np.float32)
object_points_3D[:, :2] = np.mgrid[0:nX, 0:nY].T.reshape(-1, 2)
object_points_3D *= square_size

# =========================
# Open Camera (Stable Setup)
# =========================
cap = cv2.VideoCapture(3, cv2.CAP_V4L2)

cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
cap.set(cv2.CAP_PROP_FPS, 30)
cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

if not cap.isOpened():
    print("❌ Cannot open camera")
    exit()

print("✅ Camera opened successfully")
print("Press 'c' to capture frame")
print("Press 'q' to quit")

collected_frames = 0
num_required_frames = 15

# =========================
# Capture Loop
# =========================
while True:
    ret, frame = cap.read()

    if not ret:
        print("❌ Failed to grab frame")
        break

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

    success, corners = cv2.findChessboardCorners(
        gray,
        (nX, nY),   # IMPORTANT: (columns, rows)
        None
    )

    if success:
        cv2.drawChessboardCorners(frame, (nX, nY), corners, success)

    cv2.imshow("Calibration", frame)

    key = cv2.waitKey(1) & 0xFF

    if key == ord('q'):
        break

    elif key == ord('c') and success:
        refined_corners = cv2.cornerSubPix(
            gray,
            corners,
            (11, 11),
            (-1, -1),
            criteria
        )

        object_points.append(object_points_3D)
        image_points.append(refined_corners)

        collected_frames += 1
        print(f"📸 Captured {collected_frames}/{num_required_frames}")

        if collected_frames >= num_required_frames:
            print("🎯 Enough frames collected. Calibrating...")
            break

# =========================
# Calibration
# =========================
if collected_frames > 0:

    ret, camera_matrix, dist_coeffs, rvecs, tvecs = cv2.calibrateCamera(
        object_points,
        image_points,
        gray.shape[::-1],
        None,
        None
    )

    print("\n========== Calibration Results ==========")
    print("Camera Matrix:\n", camera_matrix)
    print("\nDistortion Coefficients:\n", dist_coeffs)

    np.savez(
        "camera_calibration_data.npz",
        camera_matrix=camera_matrix,
        dist_coeffs=dist_coeffs
    )

    print("\n✅ Calibration data saved to camera_calibration_data.npz")

else:
    print("❌ No frames captured for calibration")

cap.release()
cv2.destroyAllWindows()
