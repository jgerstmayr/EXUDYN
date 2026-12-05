# ROS 2: exudyn.robotics.rosInterface and the ROS examples

A design note of revision1.15 step RG11.15 (#2511, #3904-#3907): the decisions of the maintainer (2026-12-05) and the
interface built from them. The tests: [ROS2tests.md](ROS2tests.md); the user's view: the section ROS of
docs/manual/robotics.md.

## 1. The decisions

1. **ROS 1 is dropped.** `rosInterface.py` is written anew for rclpy; the earlier ROS 1 version (rospy, 2023, by
   Martin Sereinig and Peter Manzl) is named in its header and stays in the history of git. ROS 1 noetic reached its end
   of life in May 2025.
2. **The interface is new**, not bound to the names of the ROS 1 version (`InitPublisher`, `PublishPoseUpdate`, the
   topics `/exudyn/...`).
3. **Three cases**: A, a robot in Exudyn - joints, tool pose and gripper published and commanded, a raytraced camera
   as `sensor_msgs/Image`, a laser scanner as `LaserScan`; B, Exudyn as planner or digital twin commanding a robot
   reached by ROS 2; C, a real robot with the same interface - designed (the nodes use only standard topics), not
   tested; a simple case (differential drive) and an advanced one (mobile manipulator).
4. **The standard topics and messages of ROS 2** (ros2_control, mobile bases, sensors), each with an optional namespace.
5. **Running**: `AddToSystem(mbs)`, and `SpinOnce(mbs, t)` for a model with a PreStepUserFunction of its own; the
   stamps from the simulation time, `/clock` optional; rclpy imported at the first use, with an ImportError that says
   how to get it; `Shutdown()`.
6. **Tests**: an emulation of rclpy and a pytest of cases A and B and of the ImportError; the message definitions
   checked against rosbags (skipped without it); real ROS 2 by hand.
7. **Examples**: the ROS 1 examples and testData/ROS removed; a differential drive, a mobile manipulator and a case B
   example, the control nodes as plain rclpy scripts; each runs alone without windows (a second node in the same
   process), and in two terminals with ROS 2.

## 2. The interface

`ROSInterface(nodeName, namespace, publishClock, clockPeriod, qosDepth)` is one node with a `SingleThreadedExecutor`;
`SpinOnce` runs the pending callbacks (`spin_once(timeout_sec=0)` until none is left), writes the commanded robots and
publishes what is due at the simulation time. All topics are `ROSTopic`s with a period; generic ones by `AddPublisher`
and `AddSubscriber`.

- **Case A**: `AddJointStatePublisher`, `AddPosePublisher` (with `/tf`), `AddJointTrajectorySubscriber`,
  `AddJointCommandSubscriber`, `AddToolPoseSubscriber` (by `InverseKinematicsNumerical` of the kinematic chain),
  `AddMobileBase` (`cmd_vel` in, `odom` and `/tf` out, a differential or holonomic base of the joints x, y, heading,
  wheels turning, a stop after a timeout), `AddLaserScanPublisher` (`ShortestDistanceAlongLine` of the general
  contact), `AddCameraPublisher` (a view of the renderer without a window, camera-centric at a marker, raytraced,
  `rgb8`).
- **Case B**: `AddJointTrajectoryPublisher` (`Send`, `SendTrajectory` of a `motion.Trajectory`),
  `AddJointStateSubscriber` (with `robot`, a digital twin), `AddVelocityPublisher`, `AddOdometrySubscriber`.
- **The robot**: a `Robot` created by `CreateKinematicTree` with `PDcontrol` at each link. The commands of all
  subscriptions of a robot are collected in one model of it and written as `jointPositionOffsetVector` and
  `jointVelocityOffsetVector`; a trajectory starts at the stamp of its header, linear between its points or cubic with
  velocities. The joint names are given once per robot.

Not done: a C++ node (rclcpp would be a heavy dependency, CLAUDE.md rule 6), ros2_control hardware interfaces,
Gazebo bridges, launch files.
