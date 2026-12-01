# OpenManipulator-X Joint-Space Pick & Place (ROS 2 Humble)

ROS 2 Python package `module2_pick_and_place` with several versions of a joint-space
pick-and-place routine for the OpenManipulator-X, talking to ros2_control:
arm → `/arm_controller/joint_trajectory` (JointTrajectory), gripper → `/gripper_controller/gripper_cmd` (GripperCommand action).

| Executable | What it does |
|---|---|
| `d_pp` | Main routine: home → open → approach → pick → close → lift → retreat → place → open → home (tuned joint poses) |
| `sn_pp` | Same sequence, compact table-driven version |
| `db_pp` | Mirrored variant (picks on the right, places on the left) |
| `pp_launch` | Stage-1 version with waypoints in degrees |
| `manipulator` | Early version: home → pick → home → place |
| `sin` | Sends a single multi-point trajectory sweeping joint1 ±0.35 rad |

## Build & run
```bash
cd ~/ros2_ws/src && git clone https://github.com/dharabhadoria-hub/openmanipulator-joint-space-pick-place.git
cd ~/ros2_ws && colcon build --packages-select module2_pick_and_place && source install/setup.bash
# with the OpenManipulator-X bringup / Gazebo + controllers running:
ros2 run module2_pick_and_place d_pp
```

## Changes in this cleanup
- `pp_launch` published to `/manipulator_controller/...` and a non-existent gripper trajectory topic; it now uses
  `/arm_controller/joint_trajectory` and the `GripperCommand` action like the other nodes.
- `manipulator` sent the gripper a JointTrajectory for a joint named `gripper_joint`; switched to the action, with the same open/close values as the other nodes.
- `sin` published once immediately after creating the publisher, so the message was usually lost; it now waits for the controller to subscribe.
- `package.xml` now declares its runtime dependencies (rclpy, trajectory_msgs, control_msgs, …).
