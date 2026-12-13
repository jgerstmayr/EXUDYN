#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python example
#
# Details:  A ROS 2 node in plain rclpy, no ROS package: a mission for the mobile manipulator of
#           python/Examples/robotics/ROS2MobileManipulator.py - drive to the table by /cmd_vel, move the arm above
#           the box by a joint trajectory, open the gripper, lower the tool by a target pose, close the gripper and
#           lift the arm. It runs on the simulation time of /clock (use_sim_time), and it prints what it receives:
#           the joint states, the pose of the tool, the laser scan and the camera image.
#           Run it in a second terminal of the ROS 2 environment, beside the model:
#               python ROS2ControlMobileManipulator.py
#           The topics are those of ros2_control and of a mobile base: /cmd_vel, /joint_trajectory_controller/
#           joint_trajectory, /gripper_controller/commands, /target_pose; a real robot with these controllers takes the
#           same commands. The schedule of the mission, MissionCommands(), is also used by the model itself, without
#           this node, for its run without ROS 2 peers.
#
# Author:   Martin Sereinig (Original implementation for ROS 1), Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2026-12-05
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

armJointNames = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
gripperJointNames = ['finger_left_joint', 'finger_right_joint']
qAboveBox = [0, -1.2, 1.5, -1.87, -1.5708, 0]
#the tool (flange tool0) 0.15 m lower than in qAboveBox, pointing down; in the frame base_link of the platform
poseAtBox = {'position': [0.7733, 0.1091, 0.457], 'orientation': [0.7071, -0.7071, -0.0003, 0.0003]} #x, y, z, w


def MissionCommands(t, tLast):
    """the commands of the mission between the times tLast and t: a list of (kind, value), kind 'velocity' ([forward,
    turn rate], sent continuously while driving), 'trajectory' ([times], [positions]) of the arm, 'gripper' [left,
    right], 'pose' (the dict of a target pose of the tool)"""
    commands = []
    if t < 4:
        commands.append(('velocity', [0.25, 0.]))
    elif tLast < 4.2:
        commands.append(('velocity', [0., 0.]))
    events = [(4.5, 'trajectory', ([1.25, 2.5], [[0, -0.6, 0.75, -1.0, -1.5708, 0], qAboveBox])),
              (4.5, 'gripper', [0.05, 0.05]),
              (7.5, 'pose', poseAtBox),
              (10., 'gripper', [0.03, 0.03]),
              (11., 'trajectory', ([2.], [qAboveBox]))]
    for (tEvent, kind, value) in events:
        if tLast < tEvent <= t:
            commands.append((kind, value))
    return commands


def main():
    import rclpy
    from rclpy.parameter import Parameter
    from geometry_msgs.msg import Twist, PoseStamped
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from builtin_interfaces.msg import Duration
    from std_msgs.msg import Float64MultiArray
    from sensor_msgs.msg import JointState, LaserScan, Image

    rclpy.init()
    node = rclpy.create_node('mobile_manipulator_mission', parameter_overrides=[Parameter('use_sim_time', value=True)])
    velocity = node.create_publisher(Twist, 'cmd_vel', 10)
    trajectory = node.create_publisher(JointTrajectory, 'joint_trajectory_controller/joint_trajectory', 10)
    gripper = node.create_publisher(Float64MultiArray, 'gripper_controller/commands', 10)
    target = node.create_publisher(PoseStamped, 'target_pose', 10)
    received = {}
    for (Type, topic) in [(JointState, 'joint_states'), (PoseStamped, 'tool_pose'), (LaserScan, 'scan'), (Image, 'camera/image_raw')]:
        node.create_subscription(Type, topic, lambda message, topic=topic: received.__setitem__(topic, message), 10)
    state = {'tLast': -1., 'tPrint': 0.}

    def Send(kind, value):
        if kind == 'velocity':
            message = Twist()
            (message.linear.x, message.angular.z) = (float(value[0]), float(value[1]))
            velocity.publish(message)
        elif kind == 'trajectory':
            message = JointTrajectory(joint_names=armJointNames)
            for (t, q) in zip(*value):
                message.points.append(JointTrajectoryPoint(positions=[float(x) for x in q],
                                                           time_from_start=Duration(sec=int(t), nanosec=int(round((t % 1)*1e9)))))
            trajectory.publish(message)
        elif kind == 'gripper':
            gripper.publish(Float64MultiArray(data=[float(x) for x in value]))
        elif kind == 'pose':
            message = PoseStamped()
            message.header.frame_id = 'base_link'
            (message.pose.position.x, message.pose.position.y, message.pose.position.z) = value['position']
            (message.pose.orientation.x, message.pose.orientation.y, message.pose.orientation.z, message.pose.orientation.w) = value['orientation']
            target.publish(message)
        node.get_logger().info('sent ' + kind)

    def Timer():
        t = node.get_clock().now().nanoseconds*1e-9 #the simulation time, by /clock
        if t <= 0 or t < state['tLast']: #no clock yet, or the model was started again
            state['tLast'] = -1.
            return
        for (kind, value) in MissionCommands(t, state['tLast']):
            Send(kind, value)
        state['tLast'] = t
        if t >= state['tPrint']:
            state['tPrint'] = t + 2.
            text = 't=%.1f' % t
            if 'joint_states' in received:
                js = received['joint_states']
                text += ', shoulder_lift %.3f' % js.position[js.name.index('shoulder_lift_joint')]
            if 'tool_pose' in received:
                p = received['tool_pose'].pose.position
                text += ', tool at (%.3f, %.3f, %.3f)' % (p.x, p.y, p.z)
            if 'scan' in received:
                text += ', nearest obstacle %.2f m' % min(received['scan'].ranges)
            if 'camera/image_raw' in received:
                image = received['camera/image_raw']
                text += ', image %dx%d' % (image.width, image.height)
            node.get_logger().info(text)

    node.create_timer(0.1, Timer)
    node.get_logger().info('the mission starts with the simulation time of /clock; CTRL+C stops')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
