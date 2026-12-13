# Manibot Arm — vision-guided pick and place with ROS 2 and MoveIt 2

The arm of the Manibot mobile manipulator: a servo arm on an NVIDIA Jetson, running ROS 2 Jazzy and
MoveIt 2 inside Docker. A camera looks down at the table, finds coloured cubes, works out where
each one is in the arm's frame, and the arm picks them up and sorts them. The mobile base is in
[manibot](https://github.com/mohamed-m-saber/manibot).

<p>
  <img src="docs/manibot.jpg" width="42%" alt="Manibot mobile manipulator">
  <img src="docs/manibot_pick_place.jpg" width="56%" alt="Manibot picking up an object">
</p>

▶️ **Video:** [ManiBot Orin: autonomous manipulation and navigation platform](https://www.youtube.com/watch?v=CCtYUMaw_nc)
· [Product page](https://robox-industries.com/products/manibot-orin)

## How it works

1. **Detection** ([vision_utils.py](armbot_mani_ws/src/arm_control_py/arm_control_py/vision_utils.py)):
   - Colour segmentation of the camera image.
   - Multi-frame voting and software auto-exposure, which brightens dark frames.
   - Side faces are trimmed off, then shape and border tests reject non-cubes.
2. **Pose:** a 3-D cube is fitted to each blob's silhouette to get the top-face centre and rotation.
3. **Camera → arm:** [cam_to_world.py](armbot_mani_ws/src/arm_control_py/arm_control_py/cam_to_world.py) converts camera coordinates into the arm's frame.
   - The conversion was calibrated against measured points ([calibrate_xy.py](armbot_mani_ws/src/arm_control_py/scripts/calibrate_xy.py)): scale, rotation and offset.
   - Mean placement error went from 8.6 mm to 3.2 mm.
4. **Planning** ([ppc_action_server.py](armbot_mani_ws/src/arm_control_py/arm_control_py/ppc_action_server.py)):
   - A pick-and-place action server plans with MoveIt 2, using a 2 mm goal tolerance.
   - It tries to keep the gripper upright, in tiers: tilt ≤ 8.6°, ≤ 23°, then free.
   - It runs one pick at a time.
5. **Client** ([ppc_action_client.py](armbot_mani_ws/src/arm_control_py/arm_control_py/ppc_action_client.py)) runs detection and sends one goal per cube. It can also save debug frames.

Also included: hand-gesture control (MediaPipe), visual servoing, forward kinematics tools
([fk_test.py](armbot_mani_ws/src/arm_control_py/scripts/fk_test.py)), the URDF and the MoveIt 2 config.

## Run

```bash
./build.sh && ./run.sh   # Docker image with ROS 2 Jazzy + MoveIt 2, camera and serial passed in
./pick.sh                # copy the code in, build, start MoveIt + server + client
```

## Tech

ROS 2 Jazzy · MoveIt 2 (OMPL, Pilz, CHOMP, STOMP) · ros2_control · Python · OpenCV · MediaPipe ·
Docker · NVIDIA Jetson (arm64)
