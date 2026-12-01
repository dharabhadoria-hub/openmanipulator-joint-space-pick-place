#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import GripperCommand
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from time import sleep

class ManipulatorSequence(Node):
    def __init__(self):
        super().__init__('manipulator_sequence')
        # Publisher for arm
        self.arm_pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        # Gripper is a GripperActionController -> action client
        self.gripper_client = ActionClient(self, GripperCommand, '/gripper_controller/gripper_cmd')
        self.gripper_client.wait_for_server(timeout_sec=5.0)
        sleep(1)  # wait for publishers to register

        self.execute_sequence()

    def send_trajectory(self, joint_names, positions_list, time_offsets):
        """Helper function to publish a trajectory."""
        msg = JointTrajectory()
        msg.joint_names = joint_names

        for i, positions in enumerate(positions_list):
            point = JointTrajectoryPoint()
            point.positions = positions
            point.time_from_start.sec = time_offsets[i]
            point.time_from_start.nanosec = 0
            msg.points.append(point)

        self.arm_pub.publish(msg)
        self.get_logger().info(f'Trajectory sent: {joint_names}')
        # Give time for trajectory to execute
        sleep(time_offsets[-1] + 0.5)

    def send_gripper(self, position, duration=2):
        
        goal = GripperCommand.Goal()
        goal.command.position = float(position)
        goal.command.max_effort = 1.0
        self.gripper_client.send_goal_async(goal)
        self.get_logger().info(f'Gripper set to {position}')
        sleep(duration + 0.5)

    def execute_sequence(self):
        # --- Define joint names ---
        arm_joints = ['joint1', 'joint2', 'joint3', 'joint4']

        # --- Define key positions ---
        home_position = [0.0, 0.0, 0.0, 0.0]
        initial_position = [-0.5292, 0.3192, -0.0736, 1.1218]
        final_position   = [0.3852, 0.3499, -0.1196, 1.2768]

        # --- 1. Move to Home ---
        self.send_trajectory(arm_joints, [home_position], [2])

        # --- 2. Move to Initial Position ---
        self.send_trajectory(arm_joints, [initial_position], [2])

        # --- 3. Close Gripper ---
        self.send_gripper(position=-0.01)  # closed (same value as d_pp/sn_pp)

        # --- 4. Move back to Home ---
        self.send_trajectory(arm_joints, [home_position], [2])

        # --- 5. Move to Final Position ---
        self.send_trajectory(arm_joints, [final_position], [2])

        # --- 6. Open Gripper ---
        self.send_gripper(position=0.01)  # open

        self.get_logger().info('Sequence complete.')

def main(args=None):
    rclpy.init(args=args)
    node = ManipulatorSequence()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
