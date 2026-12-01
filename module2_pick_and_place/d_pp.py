#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from control_msgs.action import GripperCommand # Import the GripperCommand action

import time

# --- Constants ---

# Controller topic names
# FIX 1: Update Arm topic to match your 'ros2 topic list' output
ARM_CONTROLLER_TOPIC = '/arm_controller/joint_trajectory'

# FIX 2: Define the Gripper Action topic (this is the standard name)
GRIPPER_ACTION_TOPIC = '/gripper_controller/gripper_cmd'

# Arm joint names (must be in the correct order)
ARM_JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4']

# Times for movements (in seconds)
MOVE_TIME = 4.0  # Time for arm movements
GRIPPER_TIME = 2.0 # Time for gripper movements

# --- Joint Configurations (in Radians) ---
# Using your custom-found joint values.
#

# A neutral, upright position
HOME_POSE = [-4.031330028642088e-05, -0.9999643096900517, 0.7000812088235309, 0.29999320541928487]

# 1. Pick Poses
# Approach: Above the object
APPROACH_POSE = [0.4312591766731803, 0.5079956849780166, -0.5108156017822266, 1.5055702929408892]
# Pick: At the object, ready to grasp
PICK_POSE = [0.4420022878358574, 0.6522603205911089, -0.5829126987304688, 1.4840840706155352]
# Lift: Straight up from the pick pose
LIFT_POSE = [0.4312591766731803, 0.5079956849780166, -0.5108156017822266, 1.5055702929408892] # Same as approach

# 2. Place Poses
# Retreat: Above the place location (after rotating)
RETREAT_POSE = [-0.45405831269531255, 0.03069460332193454, -0.3328738305908203, 1.5439385470933074] # 90 deg turn
# Place: At the place location, ready to release
PLACE_POSE = [-0.5200194864990235, 0.3606615890327308, -0.10431069345703126, 1.1617907357352224]

# --- Gripper Positions ---
# A GripperActionController takes a single float for 'position' (width)
GRIPPER_OPEN_POS = 0.01
GRIPPER_CLOSE_POS = -0.01 # Adjust based on your object


class OpenManipulatorControllerNode(Node):
    """
    Sends arm trajectory commands (Publisher) and
    gripper action commands (Action Client).
    """
    def __init__(self):
        super().__init__('open_manipulator_pick_place')
        
        # Create publisher for the arm controller
        self.arm_publisher_ = self.create_publisher(
            JointTrajectory,
            ARM_CONTROLLER_TOPIC,
            10)
        
        # Create action client for the gripper controller
        self.gripper_action_client_ = ActionClient(
            self,
            GripperCommand,
            GRIPPER_ACTION_TOPIC)
        
        # Wait for controllers to be ready
        self.get_logger().info('Waiting for controllers...')
        
        # Wait for arm publisher to have a subscriber
        while self.arm_publisher_.get_subscription_count() == 0:
            self.get_logger().info('Waiting for arm controller subscriber...', throttle_duration_sec=1.0)
            time.sleep(0.5)
            
        # Wait for gripper action server to be up
        if not self.gripper_action_client_.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('Gripper action server not available! Exiting.')
            rclpy.shutdown()
            exit(1)
            
        self.get_logger().info('Controllers are ready!')

    def send_arm_command(self, joint_angles, path_time_sec):
        """
        Sends a single-point trajectory to the arm controller.
        """
        trajectory_msg = JointTrajectory()
        trajectory_msg.joint_names = ARM_JOINT_NAMES
        
        point = JointTrajectoryPoint()
        point.positions = [float(angle) for angle in joint_angles]
        
        move_duration = Duration()
        move_duration.sec = int(path_time_sec)
        move_duration.nanosec = int((path_time_sec % 1) * 1e9)
        point.time_from_start = move_duration
        
        trajectory_msg.points.append(point)
        
        self.get_logger().info(f"Sending arm command: {joint_angles}")
        self.arm_publisher_.publish(trajectory_msg)

    def send_gripper_command(self, gripper_position):
        """
        Sends a goal to the GripperActionController.
        """
        goal_msg = GripperCommand.Goal()
        goal_msg.command.position = float(gripper_position)
        goal_msg.command.max_effort = 1.0  # Set a reasonable max effort
        
        self.get_logger().info(f"Sending gripper goal: {gripper_position}")
        
        # Send the goal and forget. The time.sleep() in main() will handle timing.
        self.gripper_action_client_.send_goal_async(goal_msg)


# --- Main Pick-and-Place Logic ---

def main(args=None):
    rclpy.init(args=args)
    
    controller_node = OpenManipulatorControllerNode()
    
    arm_sleep = MOVE_TIME + 0.5
    grip_sleep = GRIPPER_TIME + 0.5

    try:
        controller_node.get_logger().info("--- Starting Pick-and-Place Sequence ---")

        # 1. Go to Home Position
        controller_node.get_logger().info("Moving to HOME position.")
        controller_node.send_arm_command(HOME_POSE, MOVE_TIME)
        time.sleep(arm_sleep)

        # 2. Open Gripper (in preparation)
        controller_node.get_logger().info("Opening gripper.")
        controller_node.send_gripper_command(GRIPPER_OPEN_POS)
        time.sleep(grip_sleep)

        # 3. Move to Approach Pose (above pick)
        controller_node.get_logger().info("Moving to APPROACH pose.")
        controller_node.send_arm_command(APPROACH_POSE, MOVE_TIME)
        time.sleep(arm_sleep)

        # 4. Move to Pick Pose
        controller_node.get_logger().info("Moving to PICK pose.")
        controller_node.send_arm_command(PICK_POSE, MOVE_TIME)
        time.sleep(arm_sleep)

        # 5. Grasp (Close Gripper)
        controller_node.get_logger().info("Closing gripper (GRASP).")
        controller_node.send_gripper_command(GRIPPER_CLOSE_POS)
        time.sleep(grip_sleep)

        # 6. Lift Object
        controller_node.get_logger().info("Moving to LIFT pose.")
        controller_node.send_arm_command(LIFT_POSE, MOVE_TIME)
        time.sleep(arm_sleep)

        # 7. Move to Retreat Pose (above place)
        controller_node.get_logger().info("Moving to RETREAT pose.")
        controller_node.send_arm_command(RETREAT_POSE, MOVE_TIME)
        time.sleep(arm_sleep)
        
        # 8. Move to Place Pose
        controller_node.get_logger().info("Moving to PLACE pose.")
        controller_node.send_arm_command(PLACE_POSE, MOVE_TIME)
        time.sleep(arm_sleep)

        # 9. Release (Open Gripper)
        controller_node.get_logger().info("Opening gripper (RELEASE).")
        controller_node.send_gripper_command(GRIPPER_OPEN_POS)
        time.sleep(grip_sleep)

        # 10. Move to Retreat Pose (clear the object)
        controller_node.get_logger().info("Moving to RETREAT pose.")
        controller_node.send_arm_command(RETREAT_POSE, MOVE_TIME)
        time.sleep(arm_sleep)

        # 11. Return to Home
        controller_node.get_logger().info("Returning to HOME position.")
        controller_node.send_arm_command(HOME_POSE, MOVE_TIME)
        time.sleep(arm_sleep)

        controller_node.get_logger().info("--- Sequence Complete ---")

    except KeyboardInterrupt:
        controller_node.get_logger().info("--- Sequence Interrupted ---")
    finally:
        # Cleanup
        controller_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()