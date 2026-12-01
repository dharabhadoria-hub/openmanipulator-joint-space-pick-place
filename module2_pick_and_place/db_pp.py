#!/usr/bin/env python3

import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from control_msgs.action import GripperCommand
from builtin_interfaces.msg import Duration


ARM_CTRL = '/arm_controller/joint_trajectory'
GRIP_CTRL = '/gripper_controller/gripper_cmd'
JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']

ARM_DELAY = 4.0
GRIP_DELAY = 2.0


class ManipulatorCommander(Node):
    """Handles both arm motion and gripper control."""

    def __init__(self):
        super().__init__('manipulator_pick_place_node')
        self.arm_pub = self.create_publisher(JointTrajectory, ARM_CTRL, 10)
        self.grip_action = ActionClient(self, GripperCommand, GRIP_CTRL)

        self.get_logger().info('Connecting to controllers...')
        self._ensure_controllers()
        self.get_logger().info('All controllers active.')

    def _ensure_controllers(self):
        while self.arm_pub.get_subscription_count() == 0:
            self.get_logger().info('Waiting for arm controller...', throttle_duration_sec=1.0)
            time.sleep(0.5)
        if not self.grip_action.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('Gripper action server unavailable.')
            rclpy.shutdown()
            exit(1)

    def execute_joint_motion(self, positions, duration):
        traj = JointTrajectory()
        traj.joint_names = JOINTS

        pt = JointTrajectoryPoint()
        pt.positions = positions
        pt.time_from_start = Duration(sec=int(duration))
        traj.points.append(pt)

        self.get_logger().info(f"Arm command sent: {positions}")
        self.arm_pub.publish(traj)

    def control_gripper(self, value):
        goal = GripperCommand.Goal()
        goal.command.position = float(value)
        goal.command.max_effort = 1.0
        self.get_logger().info(f"Gripper target: {value}")
        self.grip_action.send_goal_async(goal)


def main(args=None):
    rclpy.init(args=args)
    bot = ManipulatorCommander()

    # Define key poses
    pose_home = [-0.00004, -1.0, 0.7, 0.3]
    pose_approach = [-0.45016943793548656, 0.59296344627031804, -0.5909216279938157, 1.4489357854343643]
    pose_pick = [-0.430489727623449, 0.711124036242209154, -0.569665488311651875, 1.49325158824219]
    pose_lift = [-0.43955737778868986, 0.599556983498891, -0.41711126069757043, 1.5317952444801339]
    pose_retreat = [0.42572891151386134, 0.024239098376127366, -0.319098145867690874, 1.5818615648851043]
    pose_place = [0.43022711478777964, 0.31030569512228006, -0.1800989318800141, 1.160907357352224]

    grip_open = 0.01
    grip_close = -0.01

    sequence = [
        ("Home", pose_home, grip_open),
        ("Approach", pose_approach, None),
        ("Pick", pose_pick, grip_close),
        ("Lift", pose_lift, None),
        ("Retreat", pose_retreat, None),
        ("Place", pose_place, grip_open),
        ("Return", pose_retreat, None),
        ("Home", pose_home, None)
    ]

    try:
        bot.get_logger().info("Starting pick-and-place routine...")
        for step, pose, grip in sequence:
            bot.get_logger().info(f"Step: {step}")
            bot.execute_joint_motion(pose, ARM_DELAY)
            time.sleep(ARM_DELAY + 0.5)
            if grip is not None:
                bot.control_gripper(grip)
                time.sleep(GRIP_DELAY + 0.5)
        bot.get_logger().info("Pick-and-place task finished.")
    except KeyboardInterrupt:
        bot.get_logger().warn("Process interrupted.")
    finally:
        bot.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
