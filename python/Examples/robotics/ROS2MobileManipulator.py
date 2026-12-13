#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ROS 2, the advanced case: a mobile manipulator - a differential drive platform with a UR5 arm and a gripper
#           of two fingers -, simulated in Exudyn and connected to ROS 2 by exudyn.robotics.rosInterface with the topics
#           of ros2_control and of a mobile base. It publishes /joint_states (sensor_msgs/JointState), the pose of the
#           tool on /tool_pose, /odom, /tf, a laser scan of the front on /scan, the image of a camera on the platform
#           on /camera/image_raw (sensor_msgs/Image, raytraced without a window) and /clock; it takes /cmd_vel, joint
#           trajectories of the arm on /joint_trajectory_controller/joint_trajectory, the fingers on
#           /gripper_controller/commands (std_msgs/Float64MultiArray) and target poses of the tool on /target_pose
#           (geometry_msgs/PoseStamped in the frame base_link, by the inverse kinematics of the arm).
#           The robot is one kinematic tree: the joints x, y, heading of the platform, its wheels, the six joints of the
#           arm and the fingers, all under PD control; the wheels on the floor and the grasp of the box are not modeled.
#           Run without windows (or with the argument -autopilot), a second node in this process runs the mission of
#           testData/ROS2/ROS2ControlMobileManipulator.py over the same topics; -noautopilot switches it off,
#           -realtime runs in real time also without windows, -endTime 60 sets the end time.
#
#           Needs ROS 2 (tested with Lyrical Luth, RoboStack, Windows), see the section ROS of the robotics manual.
#           Two terminals of the ROS 2 environment, both with
#               set ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST       (Linux: export ...)
#           1st terminal, the robot:   python ROS2MobileManipulator.py
#           2nd terminal, the mission: python ../testData/ROS2/ROS2ControlMobileManipulator.py
#           and look at it:            ros2 topic echo /tool_pose   or   rviz2 (fixed frame odom; Image of /camera/image_raw)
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
import copy
import numpy as np
import exudyn as exu
from exudyn.utilities import *
import exudyn.graphics as graphics
from exudyn.robotics import Robot, RobotLink, VRobotLink
from exudyn.robotics.models import ManipulatorUR5, LinkDict2Robot
from exudyn.robotics.rosInterface import ROSInterface

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'testData', 'ROS2'))
from ROS2ControlMobileManipulator import armJointNames, gripperJointNames, MissionCommands

#options: -autopilot / -noautopilot, -realtime, -endTime <seconds>
unattended = exu.special.userInterface.suppressRenderer #a run without windows, e.g. by the test of the examples
autopilot = '-autopilot' in sys.argv or (unattended and '-noautopilot' not in sys.argv)
realtime = not unattended or '-realtime' in sys.argv
tEnd = float(sys.argv[sys.argv.index('-endTime') + 1]) if '-endTime' in sys.argv else (300 if realtime else 14)

SC = exu.SystemContainer()
mbs = SC.AddSystem()

#%%+++ the room with a table and a box on it
height = 0.6
walls = [graphics.Brick(centerPoint=c, size=s + [height], color=graphics.color.lightgrey) for (c, s) in [
         ([2, -0.05, 0.5*height], [4.2, 0.1]), ([2, 3.05, 0.5*height], [4.2, 0.1]), ([-0.05, 1.5, 0.5*height], [0.1, 3]), ([4.05, 1.5, 0.5*height], [0.1, 3])]]
table = [graphics.Brick(centerPoint=[2.45, 1.1, 0.15], size=[0.6, 0.9, 0.3], color=[0.75, 0.6, 0.4, 1])]
box = graphics.Brick(centerPoint=[2.27, 1.11, 0.36], size=[0.06, 0.06, 0.12], color=graphics.color.red)
floor = graphics.CheckerBoard(point=[2, 1.5, 0], size=4.2, size2=3.2, nTiles=14, nTiles2=10)
oGround = mbs.CreateGround(graphicsDataList=walls + table + [box, floor])
mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))
geometry = walls[0] #what the laser scanner sees
for item in walls[1:] + table:
    geometry = graphics.MergeTriangleLists(geometry, item)
(points, triangles) = graphics.ToPointsAndTrigs(geometry)
contactIndex = mbs.CreateDistanceSensorGeometry(points, triangles, rigidBodyMarkerIndex=mGround, searchTreeCellSize=[16, 16, 1])

#%%+++ the robot: the platform (joints x, y, heading and two wheels), the UR5 on it and the fingers on its flange
(wheelRadius, track) = (0.1, 0.5)
mountHT = exu.HT(translation=[0.15, 0, 0.32]) #the base of the arm on the platform
robot = Robot(gravity=[0, 0, -9.81])
invisible = VRobotLink(linkWidth=0, jointWidth=0, jointRadius=0, showCOM=False, showMBSjoint=False)
(P, D) = (2e5, 2e4)
platform = [graphics.Brick(centerPoint=[0, 0, 0.2], size=[0.8, 0.5, 0.24], color=graphics.color.dodgerblue),
            graphics.Cylinder(pAxis=[0.15, 0, 0.32], vAxis=[0, 0, -0.02], radius=0.08, color=graphics.color.grey, nTiles=24),
            graphics.Cylinder(pAxis=[0.38, 0, 0.12], vAxis=[0, 0, 0.05], radius=0.04, color=graphics.color.darkgrey, nTiles=16), #scanner
            graphics.Brick(centerPoint=[0.33, 0, 0.45], size=[0.04, 0.04, 0.26], color=graphics.color.grey),                      #camera mast
            graphics.Brick(centerPoint=[0.36, 0, 0.58], size=[0.04, 0.1, 0.05], color=graphics.color.darkgrey)]                   #camera
robot.AddLink(RobotLink(mass=1, COM=[0, 0, 0], inertia=0.01*np.eye(3), jointType='Px', PDcontrol=(P, D), visualization=invisible))
robot.AddLink(RobotLink(mass=1, COM=[0, 0, 0], inertia=0.01*np.eye(3), jointType='Py', PDcontrol=(P, D), visualization=invisible))
robot.AddLink(RobotLink(mass=40, COM=[0, 0, 0.2], inertia=np.diag([1., 2., 2.5]), jointType='Rz', PDcontrol=(P, D),
                        visualization=VRobotLink(graphicsData=platform, showMBSjoint=False, showCOM=False)))
wheel = graphics.Cylinder(pAxis=[0, -0.02, 0], vAxis=[0, 0.04, 0], radius=wheelRadius, color=graphics.color.darkgrey, nTiles=24, addEdges=True)
for y in [0.5*track, -0.5*track]: #left, right
    robot.AddLink(RobotLink(mass=1, COM=[0, 0, 0], inertia=0.005*np.eye(3), jointType='Ry', parent=2,
                            preHT=exu.HT(translation=[0, y, wheelRadius]), PDcontrol=(10., 1.),
                            visualization=VRobotLink(graphicsData=[wheel], showMBSjoint=False, showCOM=False)))
arm = LinkDict2Robot(ManipulatorUR5())
iArm = robot.NumberOfLinks()
for (i, link) in enumerate(arm.links):
    link = copy.deepcopy(link)
    link.parent = 2 if i == 0 else iArm + i - 1
    if i == 0:
        link.preHT = mountHT * link.preHT
    link.visualization = VRobotLink(jointRadius=0.055, jointWidth=0.12, linkWidth=0.1, linkColor=graphics.color.lightgrey, showCOM=False, showMBSjoint=False)
    robot.AddLink(link)
iFlange = robot.NumberOfLinks() - 1
finger = [graphics.Brick(centerPoint=[0, 0.01, 0.03], size=[0.02, 0.02, 0.06], color=graphics.color.grey)]
iFingers = []
for side in [1, -1]: #the fingers move along the y axis of the tool frame, outwards for positive values
    fingerHT = arm.tool.HT * exu.HT(rotation=RotationMatrixZ(0 if side == 1 else np.pi), translation=[0, 0, 0.05])
    iFingers.append(robot.NumberOfLinks())
    robot.AddLink(RobotLink(mass=0.1, COM=[0, 0, 0.03], inertia=1e-4*np.eye(3), jointType='Py', parent=iFlange, preHT=fingerHT,
                            PDcontrol=(1e3, 20.), visualization=VRobotLink(graphicsData=finger, showMBSjoint=False, showCOM=False)))
platformJointNames = ['base_x', 'base_y', 'base_yaw', 'wheel_left_joint', 'wheel_right_joint']
robot.q0 = [0.5, 1.1, 0, 0, 0] + [0, -0.5*np.pi, 0, -0.5*np.pi, 0, 0] + [0.04, 0.04] #the arm upright
tree = robot.CreateKinematicTree(mbs)
oTree = tree['objectKinematicTree']

arm.base.HT = mountHT #the arm alone, for the inverse kinematics of the target poses in the frame base_link
mTool = mbs.AddMarker(MarkerKinematicTreeRigid(objectNumber=oTree, linkNumber=iFlange, localHT=arm.tool.HT))
mScanner = mbs.AddMarker(MarkerKinematicTreeRigid(objectNumber=oTree, linkNumber=2, localHT=exu.HT(translation=[0.38, 0, 0.15])))
mCamera = mbs.AddMarker(MarkerKinematicTreeRigid(objectNumber=oTree, linkNumber=2,
                                                 localHT=exu.HT(rotation=RotationMatrixY(0.35), translation=[0.39, 0, 0.58])))
sensorTool = mbs.AddSensor(SensorMarker(markerNumber=mTool, storeInternal=True, outputVariableType=exu.OutputVariableType.Position))

#%%+++ ROS 2: the robot side
ros = ROSInterface(nodeName='exudyn_mobile_manipulator', publishClock=True)
ros.AddJointStatePublisher(robot, jointNames=platformJointNames + armJointNames + gripperJointNames, period=0.02)
ros.AddMobileBase(robot, poseJoints=[0, 1, 2], wheelJoints=[3, 4], wheelRadius=wheelRadius, track=track, period=0.02)
ros.AddJointTrajectorySubscriber(robot)
ros.AddJointCommandSubscriber(robot, gripperJointNames, topic='gripper_controller/commands', duration=0.5)
ros.AddToolPoseSubscriber(robot, topic='target_pose', ikRobot=arm, jointIndices=range(iArm, iArm + 6), duration=2.)
ros.AddPosePublisher(mbs, mTool, topic='tool_pose', frameId='odom', childFrameId='tool0', period=0.05)
ros.AddLaserScanPublisher(mbs, contactIndex, mScanner, frameId='laser', numberOfRays=181, rangeMax=6., period=0.1, worldFrameId='odom')
ros.AddCameraPublisher(SC, mCamera, frameId='camera', size=(320, 240), fieldOfView=50, period=0.5, worldFrameId='odom')

if autopilot: #the mission in a second node of this process, over the same topics as from a node of its own
    pilot = ROSInterface(nodeName='mobile_manipulator_mission')
    publishers = {'velocity': pilot.AddVelocityPublisher('cmd_vel'),
                  'trajectory': pilot.AddJointTrajectoryPublisher(armJointNames),
                  'gripper': pilot.AddPublisher('std_msgs/Float64MultiArray', 'gripper_controller/commands'),
                  'pose': pilot.AddPublisher('geometry_msgs/PoseStamped', 'target_pose')}
    def Send(kind, value):
        if kind == 'velocity':
            publishers[kind].Send(*value)
        elif kind == 'trajectory':
            publishers[kind].Send(*value)
        elif kind == 'gripper':
            publishers[kind].Publish(publishers[kind].messageType(data=[float(x) for x in value]))
        else:
            message = publishers[kind].messageType()
            message.header.frame_id = 'base_link'
            (message.pose.position.x, message.pose.position.y, message.pose.position.z) = value['position']
            (message.pose.orientation.x, message.pose.orientation.y, message.pose.orientation.z, message.pose.orientation.w) = value['orientation']
            publishers[kind].Publish(message)
    mission = {'tLast': -1.}

def PreStepUserFunction(mbs, t):
    if autopilot and t >= mission['tLast'] + 0.1: #the mission at 10 Hz, as the timer of its node
        for (kind, value) in MissionCommands(t, mission['tLast']):
            Send(kind, value)
        mission['tLast'] = t
        pilot.SpinOnce(None, t)
    ros.SpinOnce(mbs, t)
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
simulationSettings.solution.file.writePeriod = 0.05
simulationSettings.solution.sensors.writePeriod = 0.05

SC.visualizationSettings.general.autoFitScene = False
SC.visualizationSettings.markers.show = False #nor in the image of the camera
SC.visualizationSettings.bodies.kinematicTree.showJointFrames = False
SC.visualizationSettings.openGL.multiSampling = 4
SC.visualizationSettings.openGL.light0.position = [2, -3, 6, 0]
SC.visualizationSettings.openGL.light0.shadow = 0.4
SC.visualizationSettings.view0.camera.perspective = 0.4
SC.visualizationSettings.openGL.advanced.initialModelRotation = RotationMatrixX(0.9) @ RotationMatrixZ(-0.5)
SC.visualizationSettings.openGL.advanced.initialCenterPoint = [1.9, 1.2, 0.3]
SC.visualizationSettings.openGL.advanced.initialZoom = 1.2
SC.visualizationSettings.sensors.traces.listOfPositionSensors = [sensorTool]
SC.visualizationSettings.sensors.traces.showPositionTrace = True
SC.visualizationSettings.sensors.traces.showPast = True

SC.renderer.Start()
mbs.SolveDynamic(simulationSettings)
SC.renderer.Stop()
ros.Shutdown()
if autopilot:
    pilot.Shutdown()

q = mbs.GetObjectOutputBody(oTree, exu.OutputVariableType.Coordinates)
exu.Print('platform at x, y, heading =', np.round(q[0:3], 3), ', tool at', np.round(mbs.GetSensorValues(sensorTool), 3),
          ', fingers at', np.round(q[iFingers], 3))
mbs.SolutionViewer()
