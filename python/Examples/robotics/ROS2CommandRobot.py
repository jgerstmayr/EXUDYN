#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ROS 2, Exudyn as planner and digital twin of a robot reached by ROS 2: the planner waits for the joint states
#           of the robot (sensor_msgs/JointState on /joint_states), plans a point-to-point trajectory from there with
#           exudyn.robotics.motion and sends it as trajectory_msgs/JointTrajectory to the joint trajectory controller
#           of the robot (/joint_trajectory_controller/joint_trajectory, as ros2_control has it). A UR5 model in
#           Exudyn, the digital twin, follows the received joint states; the planner compares them with its plan.
#           The robot is a UR5 of its own, simulated in Exudyn as well, with the joint names of the UR driver; a real
#           UR5 with ros2_control takes the same messages.
#           Without arguments, both run in this process - the robot (grey) and its twin (orange, 1 m beside it), each
#           with a ROS 2 node of its own, over the same topics; -robot runs the robot only, -planner the planner and
#           twin only; -endTime 30 sets the end time.
#
#           Needs ROS 2 (tested with Lyrical Luth, RoboStack, Windows), see the section ROS of the robotics manual.
#           Two terminals of that environment, both with
#               set ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST       (Linux: export ...)
#           1st terminal, the robot:             python ROS2CommandRobot.py -robot
#           2nd terminal, planner and twin:      python ROS2CommandRobot.py -planner
#           and look at it:                      ros2 topic echo /joint_states
#
# Author:   Johannes Gerstmayr
# Date:     2026-12-05
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import sys
import numpy as np
import exudyn as exu
from exudyn.utilities import *
import exudyn.graphics as graphics
from exudyn.robotics import Robot, RobotBase, VRobotBase, VRobotLink
from exudyn.robotics.models import ManipulatorUR5, LinkDict2Robot
from exudyn.robotics.motion import Trajectory, ProfilePTP
from exudyn.robotics.rosInterface import ROSInterface

#options: -robot, -planner (default: both), -endTime <seconds>
unattended = exu.special.userInterface.suppressRenderer #a run without windows, e.g. by the test of the examples
runRobot = '-planner' not in sys.argv
runPlanner = '-robot' not in sys.argv
realtime = not unattended or not (runRobot and runPlanner) #robot and planner in two processes run in real time
tEnd = float(sys.argv[sys.argv.index('-endTime') + 1]) if '-endTime' in sys.argv else (60 if realtime else 9)

jointNames = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
qUpright = [0, -0.5*np.pi, 0, -0.5*np.pi, 0, 0]
#the configurations of the plan, through which the planner moves the robot from where it is
plan = [[0.8, -1.2, 1.5, -1.87, -1.5708, 0], [-0.8, -1.0, 1.2, -1.5, -1.5708, 0.8], qUpright]

SC = exu.SystemContainer()
mbs = SC.AddSystem()
mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0.5 if runRobot and runPlanner else 0, 0, 0], size=3, nTiles=12)])

def CreateUR5(x, color):
    """a UR5 with its base at [x, 0, 0] in the color color, created as kinematic tree; returns the robot and the
    kinematic chain for the compensation of gravity"""
    base = graphics.Cylinder(pAxis=[0, 0, -0.05], vAxis=[0, 0, 0.05], radius=0.08, color=graphics.color.darkgrey, nTiles=32)
    robot = LinkDict2Robot(ManipulatorUR5(), robotClass=Robot(gravity=[0, 0, -9.81],
                           base=RobotBase(HT=exu.HT(translation=[x, 0, 0.05]), visualization=VRobotBase(graphicsData=[base]))))
    for link in robot.links:
        link.visualization = VRobotLink(jointRadius=0.055, jointWidth=0.12, linkWidth=0.1, linkColor=color, showCOM=False, showMBSjoint=True)
    robot.q0 = qUpright
    robot.CreateKinematicTree(mbs)
    return (robot, robot.GetKinematicChain())

def CompensateGravity(robot, chain):
    """the joint torques that hold the robot against gravity at its commanded joint coordinates, as a robot controller adds them"""
    oKT = robot.modelData['objectKinematicTree']
    q = mbs.GetObjectParameter(oKT, 'jointPositionOffsetVector')
    mbs.SetObjectParameter(oKT, 'jointForceVector', list(-chain.StaticTorques(q)))

interfaces = []
#%%+++ the robot: a UR5 whose joint trajectory controller takes the trajectory and which publishes its joint states
if runRobot:
    (robot, robotChain) = CreateUR5(0., graphics.color.lightgrey)
    robotSide = ROSInterface(nodeName='ur5_robot')
    robotSide.AddJointTrajectorySubscriber(robot, jointNames)
    robotSide.AddJointStatePublisher(robot, jointNames, period=0.02)
    interfaces.append(robotSide)
    oRobot = robot.modelData['objectKinematicTree']
    sensorRobot = mbs.AddSensor(SensorKinematicTree(objectNumber=oRobot, linkNumber=5, localPosition=[0, 0, 0.1],
                                                    storeInternal=True, outputVariableType=exu.OutputVariableType.Position))

#%%+++ the planner and the digital twin
if runPlanner:
    (twin, twinChain) = CreateUR5(1. if runRobot else 0., [1., 0.55, 0.1, 1.])
    plannerSide = ROSInterface(nodeName='ur5_planner')
    command = plannerSide.AddJointTrajectoryPublisher(jointNames)
    states = plannerSide.AddJointStateSubscriber(jointNames=jointNames, robot=twin) #the twin follows the joint states
    interfaces.append(plannerSide)
    planner = {'trajectory': None, 'tStart': 0., 'maxError': 0.}

    def Plan(t):
        """once the joint states arrive: the trajectory from there through the configurations of plan, sent to the
        robot; then the deviation of the robot from the plan"""
        q = states.Positions()
        if q is None:
            return
        if planner['trajectory'] is None:
            trajectory = Trajectory(initialCoordinates=q, initialTime=0)
            for qPlan in plan:
                trajectory.Add(ProfilePTP(qPlan, maxVelocities=[1.2]*6, maxAccelerations=[3.]*6))
            command.SendTrajectory(trajectory, sampleTime=0.1)
            (planner['trajectory'], planner['tStart']) = (trajectory, t)
            exu.Print('planner: trajectory of', round(trajectory.GetTimes()[-1], 2), 's sent at t =', round(t, 2))
        elif states.time > planner['tStart'] + 0.1: #joint states of the motion
            qPlan = planner['trajectory'].Evaluate(states.time - planner['tStart'])[0]
            planner['maxError'] = max(planner['maxError'], np.max(np.abs(q - qPlan)))

def PreStepUserFunction(mbs, t):
    for ros in interfaces:
        ros.SpinOnce(mbs, t)
    if runRobot:
        CompensateGravity(robot, robotChain)
    if runPlanner:
        CompensateGravity(twin, twinChain)
        Plan(t)
    return True
mbs.SetPreStepUserFunction(PreStepUserFunction)
mbs.Assemble()

#%%+++ simulation in real time, as a robot runs
stepSize = 1e-3
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = int(tEnd/stepSize)
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.timeIntegration.realtime.active = realtime
simulationSettings.solution.file.write = False
simulationSettings.solution.storeInternal = True #for the SolutionViewer
simulationSettings.solution.file.writePeriod = 0.02

SC.visualizationSettings.general.autoFitScene = False
SC.visualizationSettings.markers.show = False
SC.visualizationSettings.bodies.kinematicTree.showJointFrames = False
SC.visualizationSettings.openGL.multiSampling = 4
SC.visualizationSettings.openGL.light0.position = [2, -3, 6, 0]
SC.visualizationSettings.openGL.light0.shadow = 0.4
SC.visualizationSettings.view0.camera.perspective = 0.4
SC.visualizationSettings.openGL.advanced.initialModelRotation = RotationMatrixX(1.1) @ RotationMatrixZ(-0.4)
SC.visualizationSettings.openGL.advanced.initialCenterPoint = [0.5 if runRobot and runPlanner else 0, 0, 0.4]
SC.visualizationSettings.openGL.advanced.initialZoom = 1.6
if runRobot:
    SC.visualizationSettings.sensors.traces.listOfPositionSensors = [sensorRobot]
    SC.visualizationSettings.sensors.traces.showPositionTrace = True
    SC.visualizationSettings.sensors.traces.showPast = True

SC.renderer.Start()
mbs.SolveDynamic(simulationSettings)
SC.renderer.Stop()
for ros in interfaces:
    ros.Shutdown()

if runPlanner:
    exu.Print('twin at q =', np.round(mbs.GetObjectOutputBody(twin.modelData['objectKinematicTree'], exu.OutputVariableType.Coordinates), 3),
              ', largest deviation of the robot from the plan', round(planner['maxError'], 4), 'rad')
mbs.SolutionViewer()
