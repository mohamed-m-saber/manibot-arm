#!/usr/bin/env python3

import math
import time
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped, PointStamped, Quaternion
from moveit_msgs.msg import (
    MotionPlanRequest, Constraints,
    PositionConstraint, JointConstraint, OrientationConstraint,
    RobotState,
)
from sensor_msgs.msg import JointState
from moveit_msgs.action import MoveGroup
from cube_msgs.action import PickAndPlace, SortCube
from rclpy.action import ActionServer, ActionClient, GoalResponse
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, LookupException, ConnectivityException, ExtrapolationException
import tf2_geometry_msgs
from arm_control_py import ServoControl
from arm_control_py import cam_to_world


# Home joint configuration:
#   joint_one   → 0.0
#   joint_two   → 0.0
#   joint_three → 1.570  (π/2)
#   joint_four  → -1.570 (-π/2)
#   joint_five  → 0.0
HOME_JOINTS = {
    'joint_one':   0.0,
    'joint_two':   0.0,
    'joint_three': math.pi / 2,
    'joint_four':  -math.pi / 2,
    'joint_five':  0.0,
}

# Drop positions per color (x, y) in world frame metres
COLOR_DROP_POSITIONS = {
    'red':   (0.25,  0.00),
    'green': (0.25,  0.00),
    'blue':  (0.25, 0.00),
}


# Seconds the SortCube pick phase waits for the camera client to send a cube
# (client gives up after ~7 s; this must be longer).
DETECTION_TIMEOUT_S = 15.0

# Radius (m) of the sphere the gripper point (ik_frame) must end in. Was 0.01:
# MoveIt then picked a random end point anywhere within 10 mm of the target
# (measured 2-9 mm off, -100..-112 mm high for a -110 target), so the same cube
# was sometimes missed. 2 mm keeps the planner free but lands on the target.
GOAL_TOLERANCE_M = 0.002
# If no plan exists within 2 mm (target at the edge of reach, e.g. x > ~0.20 m
# at pick height), plan again with the old 10 mm sphere instead of failing.
GOAL_TOLERANCE_FALLBACK_M = 0.01

# Keep the gripper upright. Without an orientation goal MoveIt let the gripper
# tilt anywhere from 1 to 32 deg (random per plan); picks with ~20 deg tilt
# landed behind the cube. Plans are tried in this order until one succeeds:
#   (goal sphere radius m, max tilt from vertical rad or None = free, planning time s)
PLAN_TIERS = [
    (GOAL_TOLERANCE_M,          0.15, 2.0),   # upright within  8.6 deg
    (GOAL_TOLERANCE_M,          0.40, 2.0),   # within 23 deg (close to the base the arm can't do better)
    (GOAL_TOLERANCE_M,          None, 5.0),   # free tilt (old behaviour)
    (GOAL_TOLERANCE_FALLBACK_M, None, 5.0),   # free tilt, 10 mm (edge of reach)
]
# ik_frame's z axis pointing straight down; rotation about it is left free
TOOL_DOWN = Quaternion(x=1.0, y=0.0, z=0.0, w=0.0)


class PickAndPlaceServer(Node):
    def __init__(self):
        super().__init__('pick_and_place_server')

        self.move_group_client = ActionClient(self, MoveGroup, '/move_action')
        self.tf_buffer   = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # ── Publisher for color commands to the mobile robot ──────────────
        self._color_pub = self.create_publisher(String, '/color_name', 10)

        # ── Wait for MoveIt BEFORE offering our actions: otherwise a client
        #    sees sort_cube, sends a goal, and nothing happens until MoveIt is
        #    up (~20 s) — which led to ENTER being pressed again. ───────────
        self.get_logger().info("⏳ Waiting for MoveIt (/move_action)...")
        self.move_group_client.wait_for_server()

        # ── One cycle at a time: a second SortCube (or PickAndPlace) goal
        #    while one runs is rejected — two cycles would drive the arm at
        #    the same time. ────────────────────────────────────────────────
        self._sort_busy = False
        self._pick_busy = False

        # ── Action servers ────────────────────────────────────────────────
        self.pick_and_place_action_server = ActionServer(
            self, PickAndPlace, 'pick_and_place', self.execute_callback,
            goal_callback=self._pick_goal_cb)

        self.sort_cube_action_server = ActionServer(
            self, SortCube, 'sort_cube', self.execute_sort_cube_callback,
            goal_callback=self._sort_goal_cb)

        # ── Motion heights (metres, world frame) ─────────────────────────
        self.approach_z = -0.0
        self.pick_z     = -0.11
        self.place_z    =  -0.07

        # ── Gripper ───────────────────────────────────────────────────────
        self.gripper_open   = 340
        self.gripper_closed = 550
        self.gripper_value  = self.gripper_open

        # ── Joint config ──────────────────────────────────────────────────
        self.joint_limits = [
            {'name': 'joint_one',   'lower': -1.57, 'upper': 1.57,  'reverse': False},
            {'name': 'joint_two',   'lower': -1.12, 'upper': 1.48,  'reverse': False},
            {'name': 'joint_three', 'lower': -1.57, 'upper': 1.57,  'reverse': True},
            {'name': 'joint_four',  'lower': -1.57, 'upper': 1.57,  'reverse': True},
            {'name': 'joint_five',  'lower': -1.57, 'upper': 1.57,  'reverse': False},
        ]
        self.pulse_per_degree = 1000.0 / 240.0

        # ── Track last joint positions ────────────────────────────────────
        self._current_joint_positions = {}

        # ── Future set by PickAndPlace callback to unblock SortCube ──────
        self._pick_result_future = None
        self._pick_goal_received = False

        self.get_logger().info("✅ PickAndPlaceServer ready.")

    # ═════════════════════════════════════════════════════════════════════════
    # camera_link → world
    # ═════════════════════════════════════════════════════════════════════════
    def camera_to_world(self, x_cam_m: float, y_cam_m: float):
        # Measured conversion (scale, camera rotation, offset) — see cam_to_world.py.
        # Was: x = -y_cam + 0.165, y = -x_cam (8.6 mm mean error on the real arm).
        x, y = cam_to_world.camera_to_world(x_cam_m, y_cam_m)
        return round(x, 4), round(y, 4)

    # ═════════════════════════════════════════════════════════════════════════
    # SortCube callback
    #
    # task_id = "sort_001"        → pick phase  (detect + pick cube)
    # task_id = "place_red"       → place phase (mobile robot has arrived)
    # task_id = "place_green"
    # task_id = "place_blue"
    # ═════════════════════════════════════════════════════════════════════════
    # ── one-at-a-time guards ─────────────────────────────────────────────
    def _sort_goal_cb(self, goal_request):
        if self._sort_busy:
            self.get_logger().warn(
                f"⛔ SortCube '{goal_request.task_id}' rejected: a cycle is already running")
            return GoalResponse.REJECT
        self._sort_busy = True
        return GoalResponse.ACCEPT

    def _pick_goal_cb(self, goal_request):
        if self._pick_busy:
            self.get_logger().warn("⛔ PickAndPlace rejected: a pick is already running")
            return GoalResponse.REJECT
        self._pick_busy = True
        return GoalResponse.ACCEPT

    async def execute_sort_cube_callback(self, goal_handle):
        try:
            return await self._execute_sort_cube(goal_handle)
        finally:
            self._sort_busy = False

    async def execute_callback(self, goal_handle):
        try:
            return await self._execute_pick_and_place(goal_handle)
        finally:
            self._pick_busy = False

    async def _execute_sort_cube(self, goal_handle):
        task_id  = goal_handle.request.task_id or ""
        feedback = SortCube.Feedback()

        def send_fb(status: str):
            feedback.status = status
            goal_handle.publish_feedback(feedback)
            self.get_logger().info(f"📣 [SortCube/{task_id}] {status}")

        # ── PLACE PHASE ───────────────────────────────────────────────────
        if task_id.startswith("place_"):
            color = task_id.split("_", 1)[1]
            self.get_logger().info(f"📦 Place phase — color='{color}'")
            try:
                send_fb(f"Placing {color} cube at drop position")
                await self._execute_place(send_fb, color)

                # ── Publish loading_area so mobile robot returns to base ──
                loading_msg = String()
                loading_msg.data = "loading_area"
                self._color_pub.publish(loading_msg)
                self.get_logger().info("📢 Published '/color_name' = 'loading_area'")

                goal_handle.succeed()
                return SortCube.Result(
                    success=True,
                    color=color,
                    message=f"{color.capitalize()} cube placed successfully."
                )
            except Exception as e:
                msg = f"Place failed: {e}"
                self.get_logger().error(f"❌ {msg}")
                goal_handle.abort()
                return SortCube.Result(success=False, color=color, message=msg)

        # ── PICK PHASE ────────────────────────────────────────────────────
        try:
            send_fb("Loading bin — moving to home position")
            await self._move_home()

            self._pick_result_future = rclpy.task.Future()
            self._pick_goal_received = False
            fut = self._pick_result_future

            # If the camera client finds no cube it sends nothing: end this
            # cycle after DETECTION_TIMEOUT_S instead of waiting forever.
            # Only covers the wait for a PickAndPlace goal, never a running pick.
            def _detection_timeout():
                timeout_timer.cancel()
                if not fut.done() and not self._pick_goal_received:
                    self.get_logger().warn(
                        f"⏱️ No cube detection within {DETECTION_TIMEOUT_S:.0f}s")
                    fut.set_result({'success': False, 'color': '',
                                    'message': 'No cube detected (camera client timed out)'})
            timeout_timer = self.create_timer(DETECTION_TIMEOUT_S, _detection_timeout)

            send_fb("Camera ready for detection")
            send_fb("Waiting for cube detection from camera client")

            try:
                pick_result = await fut
            finally:
                timeout_timer.cancel()
                self.destroy_timer(timeout_timer)

            if not pick_result['success']:
                goal_handle.abort()
                return SortCube.Result(
                    success=False,
                    color='',
                    message=pick_result['message']
                )

            detected_color = pick_result.get('color', '')

            # ── Publish detected color so mobile robot navigates to drop zone
            color_msg = String()
            color_msg.data = detected_color
            self._color_pub.publish(color_msg)
            self.get_logger().info(
                f"📢 Published '/color_name' = '{detected_color}'"
            )

            send_fb(
                f"Cube picked — color={detected_color} — "
                f"mobile robot: navigate to {detected_color} zone, "
                f"then send task_id='place_{detected_color}'"
            )

            goal_handle.succeed()
            return SortCube.Result(
                success=True,
                color=detected_color,
                message=(
                    f"{detected_color.capitalize()} cube picked. "
                    f"Send task_id='place_{detected_color}' when at drop zone."
                )
            )

        except Exception as e:
            msg = f"Error during pick phase: {e}"
            self.get_logger().error(f"❌ {msg}")
            goal_handle.abort()
            return SortCube.Result(success=False, color='', message=msg)

    # ═════════════════════════════════════════════════════════════════════════
    # PickAndPlace callback
    # ═════════════════════════════════════════════════════════════════════════
    async def _execute_pick_and_place(self, goal_handle):
        self._pick_goal_received = True
        color     = goal_handle.request.color.lower()
        x_cam_m   = goal_handle.request.target_pose.position.x
        y_cam_m   = goal_handle.request.target_pose.position.y
        theta_deg = goal_handle.request.target_pose.orientation.z

        try:
            x, y = self.camera_to_world(x_cam_m, y_cam_m)
        except (LookupException, ConnectivityException, ExtrapolationException) as e:
            msg = f"TF lookup failed: {e}"
            self.get_logger().error(f"❌ {msg}")
            if self._pick_result_future and not self._pick_result_future.done():
                self._pick_result_future.set_result(
                    {'success': False, 'color': color, 'message': msg}
                )
            goal_handle.abort()
            return PickAndPlace.Result(success=False, message=msg)

        self.get_logger().info(
            f"cam=({x_cam_m:.3f}, {y_cam_m:.3f})m  θ={theta_deg:.1f}°  →  "
            f"world=({x:.3f}, {y:.3f})m"
        )

        if not (0.05 <= x <= 0.35) or not (-0.25 <= y <= 0.25):
            msg = (
                f"Target world=({x:.3f}, {y:.3f}) outside reachable workspace. "
                f"cam=({x_cam_m:.3f}, {y_cam_m:.3f})"
            )
            self.get_logger().error(f"❌ {msg}")
            if self._pick_result_future and not self._pick_result_future.done():
                self._pick_result_future.set_result(
                    {'success': False, 'color': color, 'message': msg}
                )
            goal_handle.abort()
            return PickAndPlace.Result(success=False, message=msg)

        pick_wrist = self.compute_wrist_angle(x, y, theta_deg)

        feedback = PickAndPlace.Feedback()
        def send_feedback(status):
            feedback.status = status
            goal_handle.publish_feedback(feedback)
            self.get_logger().info(f"📣 {status}")

        async def pick():
            send_feedback("Opening gripper")
            self.send_gripper_command(self.gripper_open)

            send_feedback(f"Approaching {color} cube at ({x:.3f}, {y:.3f})")
            await self._move_to(x, y, self.approach_z, pick_wrist)

            send_feedback("Descending to pick")
            await self._move_to(x, y, self.pick_z, pick_wrist)

            send_feedback("Closing gripper")
            self.send_gripper_command(self.gripper_closed)
            time.sleep(1)

            send_feedback("Lifting cube")
            await self._move_to(x, y, self.approach_z, pick_wrist)

            send_feedback("Returning to home")
            await self._move_home()

        try:
            await pick()
            result_msg = f"{color.capitalize()} cube picked successfully."

            if self._pick_result_future and not self._pick_result_future.done():
                self._pick_result_future.set_result(
                    {'success': True, 'color': color, 'message': result_msg}
                )

            goal_handle.succeed()
            return PickAndPlace.Result(success=True, message=result_msg)

        except Exception as e:
            msg = f"Pick failed: {e}"
            self.get_logger().error(f"❌ {msg}")
            if self._pick_result_future and not self._pick_result_future.done():
                self._pick_result_future.set_result(
                    {'success': False, 'color': color, 'message': msg}
                )
            goal_handle.abort()
            return PickAndPlace.Result(success=False, message=msg)

    # ═════════════════════════════════════════════════════════════════════════
    # Place at color-specific drop position
    # ═════════════════════════════════════════════════════════════════════════
    async def _execute_place(self, send_fb, color: str = ""):
        px, py = COLOR_DROP_POSITIONS.get(color, (0.20, 0.10))
        place_wrist = 0.0

        send_fb(f"Moving to {color} drop zone ({px:.2f}, {py:.2f})")
        await self._move_to(px, py, self.approach_z, place_wrist)

        send_fb("Lowering to drop height")
        await self._move_to(px, py, self.place_z, place_wrist)

        send_fb("Opening gripper — releasing cube")
        self.send_gripper_command(self.gripper_open)
        time.sleep(0.5)

        send_fb("Retracting")
        await self._move_to(px, py, self.approach_z, place_wrist)

        send_fb("Returning to home")
        await self._move_home()

    # ═════════════════════════════════════════════════════════════════════════
    # Move to home using joint-space goal
    # ═════════════════════════════════════════════════════════════════════════
    async def _move_home(self):
        self.get_logger().info(
            f"🏠 Moving home: joint3={HOME_JOINTS['joint_three']:.3f} rad  "
            f"joint4={HOME_JOINTS['joint_four']:.3f} rad"
        )

        constraints = Constraints()
        for joint_name, target_rad in HOME_JOINTS.items():
            jc = JointConstraint()
            jc.joint_name      = joint_name
            jc.position        = target_rad
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight          = 1.0
            constraints.joint_constraints.append(jc)

        req = MotionPlanRequest()
        req.group_name                      = 'arm'
        req.allowed_planning_time           = 10.0
        req.num_planning_attempts           = 200
        req.max_velocity_scaling_factor     = 1.0
        req.max_acceleration_scaling_factor = 1.0
        req.start_state.is_diff             = True
        req.goal_constraints.append(constraints)

        mg_goal = MoveGroup.Goal()
        mg_goal.request                    = req
        mg_goal.planning_options.plan_only = True

        gh = await self.move_group_client.send_goal_async(mg_goal)
        if not gh.accepted:
            raise RuntimeError("MoveGroup home goal rejected.")

        result = await gh.get_result_async()
        if result.result.error_code.val != 1:
            raise RuntimeError(
                f"MoveGroup home planning failed. "
                f"Error code: {result.result.error_code.val}"
            )

        traj = result.result.planned_trajectory.joint_trajectory
        if not traj.points:
            raise RuntimeError("Home trajectory has no points.")

        home_wrist    = HOME_JOINTS.get('joint_five', 0.0)
        last_pt       = traj.points[-1]
        move_duration = (
            last_pt.time_from_start.sec +
            last_pt.time_from_start.nanosec * 1e-9
        )
        move_time_ms = max(500, int(move_duration * 1000))
        self.send_to_servos(traj.joint_names, last_pt.positions, home_wrist, move_time_ms)

        wait_sec = move_duration + 0.3
        self.get_logger().info(f"⏳ Waiting {wait_sec:.2f}s for servos to reach home")
        time.sleep(wait_sec)

        self._current_joint_positions = dict(HOME_JOINTS)

    # ═════════════════════════════════════════════════════════════════════════
    # MoveGroup Cartesian helper — plan only, drive servos manually
    # ═════════════════════════════════════════════════════════════════════════
    async def _move_to(self, px, py, pz, wrist):
        pose_target = PoseStamped()
        pose_target.header.frame_id    = 'base_link'
        pose_target.pose.position.x    = px
        pose_target.pose.position.y    = py
        pose_target.pose.position.z    = pz
        pose_target.pose.orientation.w = 1.0

        async def plan(tolerance_m, tilt_rad, planning_time_s):
            goal_constraints = Constraints()
            pc = PositionConstraint()
            pc.header    = pose_target.header
            pc.link_name = 'ik_frame'
            prim = SolidPrimitive()
            prim.type       = SolidPrimitive.SPHERE
            prim.dimensions = [tolerance_m]               # sphere radius
            pc.constraint_region.primitives.append(prim)
            pc.constraint_region.primitive_poses.append(pose_target.pose)
            pc.weight = 1.0
            goal_constraints.position_constraints.append(pc)

            if tilt_rad is not None:
                oc = OrientationConstraint()
                oc.header      = pose_target.header
                oc.link_name   = 'ik_frame'
                oc.orientation = TOOL_DOWN
                oc.absolute_x_axis_tolerance = tilt_rad
                oc.absolute_y_axis_tolerance = tilt_rad
                oc.absolute_z_axis_tolerance = math.pi     # wrist set separately
                oc.weight = 1.0
                goal_constraints.orientation_constraints.append(oc)

            req = MotionPlanRequest()
            req.group_name                      = 'arm'
            req.allowed_planning_time           = planning_time_s
            req.num_planning_attempts           = 20
            req.max_velocity_scaling_factor     = 1.0
            req.max_acceleration_scaling_factor = 1.0
            req.start_state.is_diff             = True
            req.goal_constraints.append(goal_constraints)

            mg_goal = MoveGroup.Goal()
            mg_goal.request                    = req
            mg_goal.planning_options.plan_only = True

            tilt_txt = "free tilt" if tilt_rad is None else f"tilt<={math.degrees(tilt_rad):.0f}°"
            self.get_logger().info(
                f"🔧 Sending plan: target=({px:.3f},{py:.3f},{pz:.3f}) "
                f"tolerance={tolerance_m * 1000:.0f}mm {tilt_txt}")

            gh = await self.move_group_client.send_goal_async(mg_goal)
            if not gh.accepted:
                raise RuntimeError("MoveGroup goal rejected.")

            res = await gh.get_result_async()
            code = res.result.error_code.val
            self.get_logger().info(f"🔧 MoveGroup error_code={code}")
            return code, res

        ec, result = None, None
        for i, (tol, tilt, t_plan) in enumerate(PLAN_TIERS):
            ec, result = await plan(tol, tilt, t_plan)
            if ec == 1:
                break
            if i + 1 < len(PLAN_TIERS):
                nt, ntilt, _ = PLAN_TIERS[i + 1]
                self.get_logger().warn(
                    f"⚠️ No plan for ({px:.3f},{py:.3f},{pz:.3f}) with this rule — trying "
                    f"{nt * 1000:.0f}mm, " + ("free tilt" if ntilt is None else f"tilt<={math.degrees(ntilt):.0f}°"))

        if ec != 1:
            raise RuntimeError(
                f"MoveGroup planning failed. "
                f"Error code: {ec} "
                f"target=({px:.3f}, {py:.3f}, {pz:.3f})"
            )

        traj = result.result.planned_trajectory.joint_trajectory
        if not traj.points:
            raise RuntimeError("Trajectory has no points.")

        self.get_logger().info(
            f"🔧 Trajectory: {len(traj.points)} points, joints={traj.joint_names}"
        )

        last_pt       = traj.points[-1]
        move_duration = (
            last_pt.time_from_start.sec +
            last_pt.time_from_start.nanosec * 1e-9
        )
        move_time_ms = max(500, int(move_duration * 1000))
        self.send_to_servos(traj.joint_names, last_pt.positions, wrist, move_time_ms)

        wait_sec = move_duration + 0.3
        self.get_logger().info(f"⏳ Waiting {wait_sec:.2f}s for servos to reach position")
        time.sleep(wait_sec)

        self._current_joint_positions = dict(zip(traj.joint_names, last_pt.positions))

    # ═════════════════════════════════════════════════════════════════════════
    # Servo helpers
    # ═════════════════════════════════════════════════════════════════════════
    def send_gripper_command(self, value):
        self.gripper_value = value
        self.get_logger().info(f'🤏 Gripper → {value}')
        try:
            servo_positions = [(6, value), (7, value)]
            ServoControl.setMoreBusServoMove(servo_positions, 500)
        except Exception as e:
            self.get_logger().error(f"Gripper servo error: {e}")

    def radians_to_pulse(self, radians: float) -> int:
        pulse = 500 + (math.degrees(radians) * self.pulse_per_degree)
        return int(max(0, min(1000, pulse)))

    def send_to_servos(self, joint_names, positions, wrist_angle, move_time_ms=1000):
        joint_map       = dict(zip(joint_names, positions))
        servo_positions = []
        for i, joint in enumerate(self.joint_limits):
            name = joint['name']
            if name == 'joint_five':
                pulse = self.radians_to_pulse(wrist_angle)
            elif name in joint_map:
                rad   = -joint_map[name] if joint['reverse'] else joint_map[name]
                pulse = self.radians_to_pulse(rad)
            else:
                pulse = 500
            servo_positions.append((i + 1, pulse))

        self.get_logger().info(f"Servos: {[p[1] for p in servo_positions]} t={move_time_ms}ms")
        try:
            ServoControl.setMoreBusServoMove(servo_positions, move_time_ms)
            self.get_logger().info(f"Sent servo pulses: {[p[1] for p in servo_positions]}")
        except Exception as e:
            self.get_logger().error(f"Failed to send servo positions: {e}")

    def compute_wrist_angle(self, x, y, theta_deg):
        base_x, base_y = 0.0, 0.0
        try:
            trans  = self.tf_buffer.lookup_transform('world', 'base_link', rclpy.time.Time())
            base_x = trans.transform.translation.x
            base_y = trans.transform.translation.y
        except (LookupException, ConnectivityException, ExtrapolationException):
            pass
        dx, dy   = x - base_x, y - base_y
        rotation = theta_deg - 90 if theta_deg >= 45 else theta_deg
        return math.atan2(dy, dx) + math.radians(rotation)

    def create_pose_constraint(self, pose_stamped):
        constraints = Constraints()
        pc = PositionConstraint()
        pc.header    = pose_stamped.header
        pc.link_name = 'ik_frame'
        prim = SolidPrimitive()
        prim.type       = SolidPrimitive.BOX
        prim.dimensions = [0.01, 0.01, 0.01]
        pc.constraint_region.primitives.append(prim)
        pc.constraint_region.primitive_poses.append(pose_stamped.pose)
        pc.weight = 1.0
        constraints.position_constraints.append(pc)
        return constraints


def main(args=None):
    rclpy.init(args=args)
    node = PickAndPlaceServer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
