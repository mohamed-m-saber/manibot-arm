"""Camera -> arm (base_link) conversion for the cube picks.

Input is what ppc_action_client sends (target_pose.position.x/y): the cube's
top-face centre in metres, measured from the IMAGE centre at the top-face
distance. Output is the pick point in base_link metres.

Model: swap/negate the axes (camera x -> -world y, camera y -> -world x), then
scale, rotate and shift. The numbers were MEASURED on the real arm with
scripts/calibrate_xy.py (the arm holds its open gripper at a spot, a cube is
put between the fingers, the camera measures it):

    2026-12-07, 9 spots, 165..215 mm forward, -70..+70 mm sideways
    old formula (x = -y_cam + 0.165, y = -x_cam): mean error 8.6 mm, max 11.9 mm
    this fit:                                     mean error 3.2 mm, max 5.7 mm

Re-run calibrate_xy.py after moving the camera, changing the home pose or the
arm, and paste the printed numbers here.
"""
import math

SCALE    = 1.0780            # positions in the camera were ~8 % too small
ROT_DEG  = 2.97              # camera turned ~3 degrees on its mount
OFFSET_M = (0.1686, -0.0059)  # where the image centre lands in base_link


def camera_to_world(x_cam_m, y_cam_m, scale=SCALE, rot_deg=ROT_DEG, offset_m=OFFSET_M):
    rx, ry = -y_cam_m, -x_cam_m
    c, s = math.cos(math.radians(rot_deg)), math.sin(math.radians(rot_deg))
    return (offset_m[0] + scale * (c * rx - s * ry),
            offset_m[1] + scale * (s * rx + c * ry))
