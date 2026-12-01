import time

import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

class JointTrajectoryPublisher(Node):
    def __init__(self):
        super().__init__('joint_trajectory_publisher')
        self.publisher_ = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        # A one-shot publish is dropped if nobody is subscribed yet, so wait for the controller.
        deadline = time.time() + 10.0
        while self.publisher_.get_subscription_count() == 0 and time.time() < deadline:
            time.sleep(0.2)
        self.publish_trajectory()

    def publish_trajectory(self):
        msg = JointTrajectory()
        msg.joint_names = ['joint1', 'joint2', 'joint3', 'joint4']

        # Define trajectory points
        positions_list = [
            [ 0.000000, -0.9986214918,  0.6998369557, 0.2992723824],
            [ 0.175000, -0.9986214918,  0.6998369557, 0.2992723824],
            [ 0.350000, -0.9986214918,  0.6998369557, 0.2992723824],
            [ 0.175000, -0.9986214918,  0.6998369557, 0.2992723824],
            [ 0.000000, -0.9986214918,  0.6998369557, 0.2992723824],
            [-0.175000, -0.9986214918,  0.6998369557, 0.2992723824],
            [-0.350000, -0.9986214918,  0.6998369557, 0.2992723824],
            [-0.175000, -0.9986214918,  0.6998369557, 0.2992723824],
            [ 0.000000, -0.9986214918,  0.6998369557, 0.2992723824]
        ]

        for i, positions in enumerate(positions_list):
            point = JointTrajectoryPoint()
            point.positions = positions
            point.time_from_start.sec = i
            point.time_from_start.nanosec = 0
            msg.points.append(point)

        # Publish the message once
        self.publisher_.publish(msg)
        self.get_logger().info('JointTrajectory message published once.')

def main(args=None):
    rclpy.init(args=args)
    node = JointTrajectoryPublisher()
    # Give some time for message to be sent
    rclpy.spin_once(node, timeout_sec=0.5)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

	
