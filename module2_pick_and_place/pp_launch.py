"""
Single ROS 2 Control Node for OpenManipulator-X Pick and Place (Stage 1: Joint Control)

This script publishes JointTrajectory messages to the robot's controllers in Gazebo
to execute a predefined joint-space pick-and-place sequence.

USAGE PREREQUISITE:
1. ROS 2 Humble must be sourced.
2. The OpenManipulator-X Gazebo simulation and controllers MUST be running in a separate terminal:
   $ ros2 launch open_manipulator_x_gazebo open_manipulator_x_gazebo.launch.py
3. Run this node in a new terminal:
   $ ros2 run module2_pick_and_place pp_launch
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import GripperCommand
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import numpy as np
import time

# --- Configuration: Joint Waypoints (Radiant Angles) ---
# NOTE: These values are placeholders. They must be replaced with the actual,
# safe joint angles determined from your Gazebo or physical robot setup.
# Joint order: [J1_base, J2_shoulder, J3_elbow, J4_wrist]
JOINT_WAYPOINTS = {
    # 0. Home: Safe, retracted position
    "home_q": np.deg2rad([0.0, -45.0, 90.0, 0.0]),

    # 1. Approach: Above the block (prevents collision)
    "approach_q": np.deg2rad([30.0, -30.0, 60.0, 10.0]),

    # 2. Pick: Position to grasp the block
    "pick_q": np.deg2rad([30.0, -5.0, 45.0, 15.0]),

    # 3. Lift: Directly up from pick
    "lift_q": np.deg2rad([30.0, -30.0, 60.0, 10.0]), # Same as approach_q

    # 4. Place Approach: Above the target tray/bin
    "place_approach_q": np.deg2rad([-60.0, -35.0, 70.0, 5.0]),

    # 5. Place: Position over the target tray/bin to drop
    "place_q": np.deg2rad([-60.0, -10.0, 50.0, 15.0]),

    # 6. Retreat: Back to a safe state
    "retreat_q": np.deg2rad([0.0, -45.0, 90.0, 0.0]),
}

# --- Gripper Commands ---
# NOTE: The actual values depend on the specific OpenManipulator-X gripper model.
# Typically, positive/negative values control the symmetric closing/opening.
GRIPPER_OPEN = 0.01   # Position for open (safe distance)
GRIPPER_CLOSE = -0.01 # Position for closed/grasp

class PickPlaceControllerNode(Node):
    def __init__(self):
        super().__init__('omx_pick_place_controller_node')

        # --- ROS 2 Controller Communication Setup ---

        # 1. Arm Controller (Manipulator)
        # Verify this topic and joint names in your Gazebo configuration!
        self.arm_pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.arm_joint_names = ['joint1', 'joint2', 'joint3', 'joint4']

        # 2. Gripper Controller (GripperActionController, same as the other nodes)
        self.gripper_client = ActionClient(self, GripperCommand, '/gripper_controller/gripper_cmd')
        if not self.gripper_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().warn('Gripper action server not available yet.')

        self.get_logger().info('Controller Node ready. Waiting for controllers to stabilize...')
        time.sleep(1.0) # Small wait for safety

    def _publish_trajectory(self, publisher, joint_names, positions, duration):
        """Helper function to create and publish a JointTrajectory message."""
        msg = JointTrajectory()
        msg.joint_names = joint_names

        point = JointTrajectoryPoint()
        point.positions = [float(p) for p in positions]
       
        # Set duration for the trajectory controller
        point.time_from_start.sec = int(duration)
        point.time_from_start.nanosec = int((duration - int(duration)) * 1e9)
       
        msg.points.append(point)
        publisher.publish(msg)
       
        # Block and wait for the robot movement to (theoretically) complete
        time.sleep(duration + 0.5)

    def send_arm_joint_command(self, q_target: np.ndarray, duration: float, message: str):
        """Sends command to the 4-DOF arm joints."""
        self.get_logger().info(f"[ARM CMD] {message} - Joints: {[f'{j:.2f}' for j in q_target]}")
        self._publish_trajectory(self.arm_pub, self.arm_joint_names, q_target, duration)
        self.get_logger().info(f"[ARM DONE] Reached {message}")

    def send_gripper_command(self, position: float, duration: float = 1.0):
        """Sends command to the gripper joint."""
        action = "CLOSE" if position < 0.0 else "OPEN"
        self.get_logger().info(f"[GRIPPER CMD] Action: {action} (Pos: {position:.2f})")
        goal = GripperCommand.Goal()
        goal.command.position = float(position)
        goal.command.max_effort = 1.0
        self.gripper_client.send_goal_async(goal)
        time.sleep(duration + 0.5)
        self.get_logger().info(f"[GRIPPER DONE] {action} complete.")


    def run_stage_1_sequence(self):
        """Executes the full pick-and-place sequence."""
        self.get_logger().info("--- STAGE 1: Pick and Place Sequence Starting ---")
       
        sequence = [
            # Move to Start
            ("home_q", 2.0, "1. Moving to Home Position"),
            ("approach_q", 1.5, "2. Approaching Block (Clearance)"),
            ("pick_q", 1.0, "3. Moving to Pick Pose (Grasp Height)"),
           
            # Grasp
            ("GRIPPER_CLOSE", 1.5, "4. Grasping the Block"),
           
            # Move to Place
            ("lift_q", 1.5, "5. Lifting Block (Clearance)"),
            ("place_approach_q", 2.0, "6. Approaching Place Location"),
            ("place_q", 1.0, "7. Moving to Place Pose (Drop Height)"),
           
            # Release
            ("GRIPPER_OPEN", 1.5, "8. Releasing the Block"),
           
            # Retreat
            ("retreat_q", 1.5, "9. Retreating to Home"),
        ]

        for step, duration, message in sequence:
            if step in JOINT_WAYPOINTS:
                # Arm movement
                self.send_arm_joint_command(JOINT_WAYPOINTS[step], duration, message)
            elif step == "GRIPPER_CLOSE":
                # Gripper close
                self.send_gripper_command(GRIPPER_CLOSE, duration)
            elif step == "GRIPPER_OPEN":
                # Gripper open
                self.send_gripper_command(GRIPPER_OPEN, duration)
       
        self.get_logger().info("\n--- Pick and Place Sequence COMPLETE ---")


def main(args=None):
    rclpy.init(args=args)
    node = PickPlaceControllerNode()
   
    try:
        # Run the full sequence
        node.run_stage_1_sequence()
    except Exception as e:
        node.get_logger().error(f"An error occurred during execution: {e}")
    finally:
        # Cleanup
        time.sleep(1.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()