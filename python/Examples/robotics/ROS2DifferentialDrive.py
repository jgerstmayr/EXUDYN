#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ROS 2, the simple case: a differential drive like a TurtleBot in a room, simulated in Exudyn and connected to
#           ROS 2 by exudyn.robotics.rosInterface. It takes velocity commands on /cmd_vel (geometry_msgs/Twist) and
#           publishes its odometry on /odom (nav_msgs/Odometry), its frames on /tf, a laser scan of the room on /scan
#           (sensor_msgs/LaserScan) and the simulation time on /clock. The robot is a kinematic tree of the joints x, y
#           and heading under PD control, with two wheels turning with the commanded velocity; the contact of the
#           wheels with the floor is not modeled. The scan measures the walls and obstacles by the general contact.
#           Run without windows (or with the argument -autopilot), a second node in this process drives the robot by its
#           scan, with Steer() of testData/ROS2/ROS2ControlDifferentialDrive.py - over the same topics; -noautopilot
#           switches it off, -realtime runs in real time also without windows, -endTime 60 sets the end time.
#
#           Needs ROS 2 (tested with Lyrical Luth, RoboStack, Windows): a system installation with its setup script
#           sourced, or a conda environment by RoboStack with exudyn installed into it, see the section ROS of the
#           robotics manual. Two terminals of that environment, both with
#               set ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST       (Linux: export ...)
#           1st terminal, the robot:   python ROS2DifferentialDrive.py
#           2nd terminal, a driver:    python ../testData/ROS2/ROS2ControlDifferentialDrive.py
#                     or by keyboard:  ros2 run turtlesim turtle_teleop_key --ros-args -r /turtle1/cmd_vel:=/cmd_vel
#           and look at it:            ros2 topic echo /odom   or   rviz2 (fixed frame odom; LaserScan of /scan)
#
# Author:   Martin Sereinig, Peter Manzl (Original implementation for ROS 1), Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2026-12-05
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import os
import sys
import numpy as np
import exudyn as exu
from exudyn.utilities import *
import exudyn.graphics as graphics
from exudyn.robotics import Robot, RobotLink, VRobotLink
from exudyn.robotics.rosInterface import ROSInterface

#options: -autopilot / -noautopilot, -realtime, -endTime <seconds>
unattended = exu.special.userInterface.suppressRenderer #a run without windows, e.g. by the test of the examples
autopilot = '-autopilot' in sys.argv or (unattended and '-noautopilot' not in sys.argv)
realtime = not unattended or '-realtime' in sys.argv
tEnd = float(sys.argv[sys.argv.index('-endTime') + 1]) if '-endTime' in sys.argv else (300 if realtime else 20)

SC = exu.SystemContainer()
mbs = SC.AddSystem()

#%%+++ the room of 6 x 4 m: walls and obstacles, which the laser scanner sees, and the floor
height = 0.4
room = [graphics.Brick(centerPoint=c, size=s + [height], color=graphics.color.lightgrey) for (c, s) in [
        ([3, -0.05, 0.5*height], [6.2, 0.1]), ([3, 4.05, 0.5*height], [6.2, 0.1]),
        ([-0.05, 2, 0.5*height], [0.1, 4]), ([6.05, 2, 0.5*height], [0.1, 4])]]
room += [graphics.Brick(centerPoint=[2.5, 1.2, 0.5*height], size=[0.6, 0.6, height], color=graphics.color.steelblue),
         graphics.Brick(centerPoint=[4.4, 2.9, 0.5*height], size=[1.2, 0.3, height], color=graphics.color.steelblue),
         graphics.Cylinder(pAxis=[1.2, 3.0, 0], vAxis=[0, 0, height], radius=0.35, color=graphics.color.orange, nTiles=32)]
floor = graphics.CheckerBoard(point=[3, 2, 0], size=6.4, size2=4.4, nTiles=12, nTiles2=8)
oGround = mbs.CreateGround(graphicsDataList=room + [floor])
mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))
geometry = room[0] #one triangle list of what the scanner sees
for item in room[1:]:
    geometry = graphics.MergeTriangleLists(geometry, item)
(points, triangles) = graphics.ToPointsAndTrigs(geometry)
contactIndex = mbs.CreateDistanceSensorGeometry(points, triangles, rigidBodyMarkerIndex=mGround, searchTreeCellSize=[16, 16, 1])

#%%+++ the robot: joints x, y, heading under PD control, the body on the heading, and the wheels
(wheelRadius, track, bodyRadius) = (0.035, 0.23, 0.17)
robot = Robot(gravity=[0, 0, -9.81])
invisible = VRobotLink(linkWidth=0, jointWidth=0, jointRadius=0, showCOM=False, showMBSjoint=False)
(P, D) = (2e4, 2e3)
body = [graphics.Cylinder(pAxis=[0, 0, 0.02], vAxis=[0, 0, 0.12], radius=bodyRadius, color=graphics.color.dodgerblue, nTiles=40),
        graphics.Cylinder(pAxis=[0, 0, 0.14], vAxis=[0, 0, 0.05], radius=0.05, color=graphics.color.darkgrey, nTiles=24), #the scanner
        graphics.Brick(centerPoint=[0.13, 0, 0.145], size=[0.04, 0.12, 0.01], color=graphics.color.red)] #the front
robot.AddLink(RobotLink(mass=0.1, COM=[0, 0, 0], inertia=0.001*np.eye(3), jointType='Px', PDcontrol=(P, D), visualization=invisible))
robot.AddLink(RobotLink(mass=0.1, COM=[0, 0, 0], inertia=0.001*np.eye(3), jointType='Py', PDcontrol=(P, D), visualization=invisible))
robot.AddLink(RobotLink(mass=1.5, COM=[0, 0, 0.08], inertia=np.diag([0.01, 0.01, 0.02]), jointType='Rz', PDcontrol=(P, D),
                        visualization=VRobotLink(graphicsData=body, showMBSjoint=False, showCOM=False)))
wheel = graphics.Cylinder(pAxis=[0, -0.01, 0], vAxis=[0, 0.02, 0], radius=wheelRadius, color=graphics.color.grey, nTiles=16, addEdges=True)
for y in [0.5*track, -0.5*track]: #left, right
    robot.AddLink(RobotLink(mass=0.05, COM=[0, 0, 0], inertia=1e-5*np.eye(3), jointType='Ry', parent=2,
                            preHT=exu.HT(translation=[0, y, wheelRadius]), PDcontrol=(1., 0.1),
                            visualization=VRobotLink(graphicsData=[wheel], showMBSjoint=False, showCOM=False)))
robot.q0 = [0.6, 0.6, 0.4, 0, 0]
tree = robot.CreateKinematicTree(mbs)
mScanner = mbs.AddMarker(MarkerKinematicTreeRigid(objectNumber=tree['objectKinematicTree'], linkNumber=2,
                                                  localHT=exu.HT(translation=[0, 0, 0.17])))
sensorPath = mbs.AddSensor(SensorKinematicTree(objectNumber=tree['objectKinematicTree'], linkNumber=2, localPosition=[0, 0, 0.2],
                                               storeInternal=True, outputVariableType=exu.OutputVariableType.Position))

#%%+++ ROS 2: the robot side
ros = ROSInterface(nodeName='exudyn_differential_drive', publishClock=True)
ros.AddMobileBase(robot, poseJoints=[0, 1, 2], wheelJoints=[3, 4], wheelRadius=wheelRadius, track=track, period=0.02)
ros.AddLaserScanPublisher(mbs, contactIndex, mScanner, frameId='laser', angleMin=-np.pi, angleMax=np.pi*(1 - 1/90),
                          numberOfRays=180, rangeMax=8., period=0.1, worldFrameId='odom')
ros.AddJointStatePublisher(robot, jointNames=['base_x', 'base_y', 'base_yaw', 'wheel_left_joint', 'wheel_right_joint'], period=0.05)

if autopilot: #a second node, the driver, in this process: it receives /scan and sends /cmd_vel as a node of its own would
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'testData', 'ROS2'))
    from ROS2ControlDifferentialDrive import Steer
    pilot = ROSInterface(nodeName='differential_drive_pilot')
    command = pilot.AddVelocityPublisher('cmd_vel')
    pilot.AddSubscriber('sensor_msgs/LaserScan', 'scan',
                        callback=lambda scan: command.Send(*Steer(list(scan.ranges), scan.angle_min, scan.angle_increment)))

def PreStepUserFunction(mbs, t):
    ros.SpinOnce(mbs, t)
    if autopilot:
        pilot.SpinOnce(None, t)
    return True
mbs.SetPreStepUserFunction(PreStepUserFunction)
mbs.Assemble()

#%%+++ simulation in real time, as a robot runs
stepSize = 2e-3
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = int(tEnd/stepSize)
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.timeIntegration.realtime.active = realtime
simulationSettings.solution.file.write = False
simulationSettings.solution.storeInternal = True #for the SolutionViewer
simulationSettings.solution.file.writePeriod = 0.05 #the rows of the SolutionViewer
simulationSettings.solution.sensors.writePeriod = 0.05

SC.visualizationSettings.general.autoFitScene = False
SC.visualizationSettings.markers.show = False
SC.visualizationSettings.bodies.kinematicTree.showJointFrames = False
SC.visualizationSettings.openGL.multiSampling = 4
SC.visualizationSettings.openGL.light0.position = [2, -3, 6, 0]
SC.visualizationSettings.openGL.light0.shadow = 0.4
SC.visualizationSettings.view0.camera.perspective = 0.4
SC.visualizationSettings.openGL.advanced.initialModelRotation = RotationMatrixX(0.7)
SC.visualizationSettings.openGL.advanced.initialCenterPoint = [3, 2, 0]
SC.visualizationSettings.openGL.advanced.initialZoom = 3.
SC.visualizationSettings.sensors.traces.listOfPositionSensors = [sensorPath]
SC.visualizationSettings.sensors.traces.showPositionTrace = True
SC.visualizationSettings.sensors.traces.showPast = True

SC.renderer.Start()
mbs.SolveDynamic(simulationSettings)
SC.renderer.Stop()
ros.Shutdown()
if autopilot:
    pilot.Shutdown()

pose = mbs.GetObjectOutputBody(tree['objectKinematicTree'], exu.OutputVariableType.Coordinates)[0:3]
exu.Print('differential drive at x, y, heading =', np.round(pose, 3))
mbs.SolutionViewer()
