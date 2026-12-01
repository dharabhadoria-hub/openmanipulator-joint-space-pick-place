#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from control_msgs.action import GripperCommand
from builtin_interfaces.msg import Duration
import time


# === Controller Topics ===
ARM_TOPIC = '/arm_controller/joint_trajectory'
GRIPPER_TOPIC = '/gripper_controller/gripper_cmd'

# === Joint Names ===
JOINT_LIST = ['joint1', 'joint2', 'joint3', 'joint4']

# === Timing ===
ARM_MOVE_DELAY = 4.0
GRIPPER_DELAY = 2.0


class PickPlaceNode(Node):
    """Publishes joint trajectories and sends gripper goals."""

    def __init__(self):
        super().__init__('pick_place_controller')

        self.arm_pub = self.create_publisher(JointTrajectory, ARM_TOPIC, 10)
        self.grip_client = ActionClient(self, GripperCommand, GRIPPER_TOPIC)

        self.get_logger().info('Initializing robot controllers...')
        self.wait_for_controllers()
        self.get_logger().info('Controllers connected successfully!')

    def wait_for_controllers(self):
        while self.arm_pub.get_subscription_count() == 0:
            self.get_logger().info('Waiting for arm subscriber...', throttle_duration_sec=1.0)
            time.sleep(0.5)

        if not self.grip_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('Gripper action server not found. Exiting...')
            rclpy.shutdown()
            exit(1)

    def move_arm(self, target_joints, move_time):
        """Send a joint trajectory command."""
        msg = JointTrajectory()
        msg.joint_names = JOINT_LIST

        pt = JointTrajectoryPoint()
        pt.positions = list(map(float, target_joints))
        pt.time_from_start = Duration(sec=int(move_time))
        msg.points.append(pt)

        self.get_logger().info(f"→ Moving arm to: {target_joints}")
        self.arm_pub.publish(msg)

    def operate_gripper(self, width):
        """Send a gripper command."""
        goal = GripperCommand.Goal()
        goal.command.position = float(width)
        goal.command.max_effort = 1.0
        self.get_logger().info(f"→ Setting gripper to {width:.3f}")
        self.grip_client.send_goal_async(goal)


def main(args=None):
    rclpy.init(args=args)
    node = PickPlaceNode()

    # === Define Poses ===
    HOME = [-4.03e-05, -0.9999, 0.7000, 0.2999]
    APPROACH = [0.43, 0.51, -0.51, 1.50]
    PICK = [0.44, 0.65, -0.58, 1.48]
    RETREAT = [-0.45, 0.03, -0.33, 1.54]
    PLACE = [-0.52, 0.36, -0.10, 1.16]
    LIFT = APPROACH

    GRIP_OPEN = 0.01
    GRIP_CLOSE = -0.01

    try:
        node.get_logger().info('--- Pick and Place Sequence Initiated ---')

        sequence = [
            ("Home", HOME, GRIP_OPEN),
            ("Approach", APPROACH, None),
            ("Pick", PICK, GRIP_CLOSE),
            ("Lift", LIFT, None),
            ("Retreat", RETREAT, None),
            ("Place", PLACE, GRIP_OPEN),
            ("Retreat", RETREAT, None),
            ("Home", HOME, None),
        ]

        for step, pose, grip in sequence:
            node.get_logger().info(f"Executing step: {step}")
            node.move_arm(pose, ARM_MOVE_DELAY)
            time.sleep(ARM_MOVE_DELAY + 0.5)
            if grip is not None:
                node.operate_gripper(grip)
                time.sleep(GRIPPER_DELAY + 0.5)

        node.get_logger().info('--- Pick and Place Completed Successfully ---')

    except KeyboardInterrupt:
        node.get_logger().warn('Interrupted by user.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
