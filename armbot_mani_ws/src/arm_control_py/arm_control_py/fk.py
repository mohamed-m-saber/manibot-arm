import rclpy
from rclpy.node import Node
from moveit_msgs.srv import GetPositionFK
from sensor_msgs.msg import JointState


class FKClient(Node):
    def __init__(self):
        super().__init__('fk_client')

        self.fk_client = self.create_client(GetPositionFK, '/compute_fk')

        while not self.fk_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for /compute_fk service...')

    def build_request(self, joint_positions: dict, fk_link_names=None):
        req = GetPositionFK.Request()

        # Header
        req.header.frame_id = 'base_link'
        req.header.stamp = self.get_clock().now().to_msg()

        # FK target link
        req.fk_link_names = fk_link_names or ['ik_frame']  # change if needed

        # Joint state
        js = JointState()
        js.name = list(joint_positions.keys())
        js.position = list(joint_positions.values())

        req.robot_state.joint_state = js

        return req


def main():
    rclpy.init()
    node = FKClient()

    # Example joint values
    joints = {
        'joint_one': 0.0,
        'joint_two': 0.0,
        'joint_three': 1.57,
        'joint_four': -1.57,
        'joint_five': 0.0,
    }

    # Build request
    req = node.build_request(joints, fk_link_names=['ik_frame'])

    # Call service
    future = node.fk_client.call_async(req)

    # Wait for result (ROS 2 way ✅)
    rclpy.spin_until_future_complete(node, future)

    result = future.result()

    # Handle result
    if result is not None and result.error_code.val == 1:
        for pose in result.pose_stamped:
            print("\n✅ End-effector pose:")
            print("Position:")
            print(f"  x: {pose.pose.position.x:.4f}")
            print(f"  y: {pose.pose.position.y:.4f}")
            print(f"  z: {pose.pose.position.z:.4f}")

            print("Orientation:")
            print(f"  x: {pose.pose.orientation.x:.4f}")
            print(f"  y: {pose.pose.orientation.y:.4f}")
            print(f"  z: {pose.pose.orientation.z:.4f}")
            print(f"  w: {pose.pose.orientation.w:.4f}")
    else:
        node.get_logger().error("FK failed or no result returned")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()