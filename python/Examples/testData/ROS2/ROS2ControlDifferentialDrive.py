#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python example
#
# Details:  A ROS 2 node in plain rclpy, no ROS package: it drives a differential drive through a room by its laser
#           scan - forward where the way is free, turning towards the side with more space where it is not. It
#           subscribes /scan (sensor_msgs/LaserScan) and publishes /cmd_vel (geometry_msgs/Twist), so it drives the
#           robot of python/Examples/robotics/ROS2DifferentialDrive.py, or a real robot with these topics, e.g. a
#           TurtleBot. Run it in a second terminal of the ROS 2 environment, beside the model:
#               python ROS2ControlDifferentialDrive.py
#           and stop it by CTRL+C. Steer(), the rule of the steering, is also used by the model itself, without this
#           node, for its run without ROS 2 peers.
#
# Author:   Martin Sereinig, Peter Manzl (Original implementation for ROS 1), Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2026-12-05
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import math


def Steer(ranges, angleMin, angleIncrement, speed=0.3, turnRate=1.2, clearance=0.6):
    """the velocity command [forward, turn rate] of a laser scan: straight on if the sector of +-30 degrees in front is
    free for clearance meters, else turning on the spot towards the side whose nearest obstacle is farther away"""
    front, left, right = math.inf, math.inf, math.inf
    for (i, r) in enumerate(ranges):
        angle = angleMin + i*angleIncrement
        if abs(angle) < math.pi/6:
            front = min(front, r)
        elif math.pi/6 <= angle < math.pi/2:
            left = min(left, r)
        elif -math.pi/2 < angle <= -math.pi/6:
            right = min(right, r)
    if front < clearance:
        return (0., turnRate if left > right else -turnRate)
    #slightly away from the nearer side, slower near an obstacle
    steering = 0.3*(min(left, 2.) - min(right, 2.))
    return (speed*min(1., front/(2*clearance)), steering)


def main():
    import rclpy
    from sensor_msgs.msg import LaserScan
    from geometry_msgs.msg import Twist

    rclpy.init()
    node = rclpy.create_node('differential_drive_pilot')
    publisher = node.create_publisher(Twist, 'cmd_vel', 10)

    def ScanCallback(scan):
        (forward, turnRate) = Steer(list(scan.ranges), scan.angle_min, scan.angle_increment)
        command = Twist()
        command.linear.x = float(forward)
        command.angular.z = float(turnRate)
        publisher.publish(command)

    node.create_subscription(LaserScan, 'scan', ScanCallback, 10)
    node.get_logger().info('driving by /scan on /cmd_vel; CTRL+C stops')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        publisher.publish(Twist()) #stop
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
