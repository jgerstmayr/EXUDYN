#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Two UR5 robots in redundant coordinates (rigid bodies and joints, Robot.CreateRedundantCoordinateMBS),
#           whose first axis turns three times and whose last axis turns five times, while the other axes move a
#           little; it shows the three ways to follow a joint over several turns:
#           - robot A (left) is controlled by the ObjectConnectorTorsionalSpringDamper of each joint with its data
#             node, by Robot.SetControl and Robot.PreStepControl, with the joint torques of the inverse dynamics as a
#             feed-forward;
#           - robot B (right) is controlled by an ObjectConnectorCoordinateSpringDamper between a ground coordinate
#             and the joint coordinate of each joint, the MarkerBodiesRelativeRotationCoordinate with its data node
#             (jointCoordinateMarkerList of CreateRedundantCoordinateMBS), whose offsets are set in the
#             PreStepUserFunction; a LoadCoordinate on the same marker applies the feed-forward;
#           - the joint angles of both are measured by SensorObject with RotationVector on the joints, plotted against
#             the trajectory and the joint coordinates of the markers, and against Rotation, which wraps.
#           See the section on the rotation of a joint over several turns in the general information of the joints.
#
# Author:   Johannes Gerstmayr
# Date:     2026-12-01
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
import exudyn.graphics as graphics
from exudyn.itemInterface import (ObjectGround, MarkerBodyRigid, NodePointGround, MarkerNodeCoordinate,
                                  ObjectConnectorCoordinateSpringDamper, VCoordinateSpringDamper, LoadCoordinate,
                                  SensorObject)
from exudyn.robotics import Robot, RobotBase, VRobotBase, VRobotLink
from exudyn.robotics.models import ManipulatorUR5, LinkDict2Robot
from exudyn.robotics.motion import Trajectory, ProfileConstantAcceleration

import numpy as np
from math import pi

SC = exu.SystemContainer()
mbs = SC.AddSystem()
OVT = exu.OutputVariableType

useGraphics = True
tEnd = 3     #serialRobotMultiTurnTest.py runs a shorter version
P = np.array([4000, 4000, 2000, 200, 200, 50])   #the PD control of the joints, the same for both robots
D = np.array([40, 40, 20, 2, 2, 0.5])

def CreateUR5(offset, colorFactor):
    """a UR5 with its base at offset"""
    graphicsBase = [graphics.Cylinder([0,0,-0.05], [0,0,0.05], 0.1, graphics.color.grey)]
    robot = LinkDict2Robot(ManipulatorUR5(), robotClass=Robot(gravity=[0,0,-9.81],
                           base=RobotBase(HT=exu.HT(translation=offset), visualization=VRobotBase(graphicsData=graphicsBase))),
                           initialConfiguration='model')
    for (i, link) in enumerate(robot.links):
        color = list(np.array(graphics.colorList[i][:3])*colorFactor) + [1]
        link.visualization = VRobotLink(jointRadius=0.05, jointWidth=0.11, showMBSjoint=False, linkWidth=0.08,
                                        linkColor=color, showCOM=False)
    return robot

#the trajectory: axis 1 turns three times, axis 6 five times, and back by one and two turns
robotA = CreateUR5([0,-0.7,0], 1.)
robotB = CreateUR5([0, 0.7,0], 0.6)
q0 = np.array(robotA.q0)
q1 = q0 + np.array([6*pi, 0.3, -0.4, 0.3, 0.5, 10*pi])
q2 = q0 + np.array([4*pi, 0., 0., 0., 0., 6*pi])
trajectory = Trajectory(initialCoordinates=list(q0), initialTime=0)
trajectory.Add(ProfileConstantAcceleration(list(q1), 0.6*tEnd))
trajectory.Add(ProfileConstantAcceleration(list(q2), 0.4*tEnd))

objectGround = mbs.AddObject(ObjectGround(referencePosition=[0,0,0]))
def BaseMarker(robot): #the base frame of the robot on the ground
    return mbs.AddMarker(MarkerBodyRigid(bodyNumber=objectGround, localPosition=robot.base.HT.translation))

#robot A: the torsional spring-dampers with their data nodes, which CreateRedundantCoordinateMBS adds for the PD control
for (i, link) in enumerate(robotA.links):
    link.SetPDcontrol(P[i], D[i])
robotDictA = robotA.CreateRedundantCoordinateMBS(mbs, baseMarker=BaseMarker(robotA))
robotA.SetControl(trajectory, compensation='dynamic')

#robot B: without the PD control of the model, so that CreateRedundantCoordinateMBS adds no torsional spring-dampers;
#coordinate spring-dampers on the joint coordinates of the markers
for link in robotB.links:
    if link.HasPDcontrol():
        del link.PDcontrol
robotDictB = robotB.CreateRedundantCoordinateMBS(mbs, baseMarker=BaseMarker(robotB))
mGroundCoordinate = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
controllersB = []
compensationB = []
for (i, mJoint) in enumerate(robotDictB['jointCoordinateMarkerList']):
    controllersB += [mbs.AddObject(ObjectConnectorCoordinateSpringDamper(markerNumbers=[mGroundCoordinate, mJoint],
                                   stiffness=P[i], damping=D[i], offset=q0[i],
                                   visualization=VCoordinateSpringDamper(show=False)))]
    compensationB += [mbs.AddLoad(LoadCoordinate(markerNumber=mJoint, load=0))]
chainB = robotB.GetKinematicChain()

def PreStepUserFunction(mbs, t):
    robotA.PreStepControl(mbs, t)
    [q, q_t, q_tt] = trajectory.Evaluate(t)
    drive = chainB.InverseDynamics(q, q_t, q_tt) #the joint torques of the trajectory, a feed-forward
    for i in range(len(q)):
        mbs.SetObjectParameter(controllersB[i], 'offset', q[i])
        mbs.SetObjectParameter(controllersB[i], 'velocityOffset', q_t[i])
        mbs.SetLoadParameter(compensationB[i], 'load', drive[i])
    return True
mbs.SetPreStepUserFunction(PreStepUserFunction)

#the measurement: RotationVector of each joint, continued over the turns; Rotation, which wraps; the joint coordinates
axisIndex = {'Rx': 0, 'Ry': 1, 'Rz': 2} #the free axis of the generic joint of a link
sensorsRotationVector = {}
sensorsRotation = {}
sensorsCoordinates = {}
for (name, robot, robotDict) in [('A', robotA, robotDictA), ('B', robotB, robotDictB)]:
    sensorsRotationVector[name] = [mbs.AddSensor(SensorObject(objectNumber=joint, outputVariableType=OVT.RotationVector,
                                                              storeInternal=True)) for joint in robotDict['jointList']]
    sensorsRotation[name] = [mbs.AddSensor(SensorObject(objectNumber=joint, outputVariableType=OVT.Rotation,
                                                        storeInternal=True)) for joint in robotDict['jointList']]
    sensorsCoordinates[name] = robot.AddSensors(mbs, [OVT.Coordinates])[OVT.Coordinates]
sensorTrajectory = mbs.AddSensor(exu.itemInterface.SensorUserFunction(storeInternal=True,
                                 sensorUserFunction=lambda mbs, t, sensorNumbers, factors, configuration: trajectory.Evaluate(t)[0]))
mbs.Assemble()

SC.visualizationSettings.nodes.show = False
SC.visualizationSettings.loads.show = False
SC.visualizationSettings.markers.show = False
SC.visualizationSettings.openGL.multiSampling = 4
SC.visualizationSettings.openGL.light0.shadow = 0.3
SC.visualizationSettings.general.autoFitScene = False
SC.visualizationSettings.view0.window.renderWindowSize = [1600,1000]

h = 0.001
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = int(tEnd/h)
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.solution.file.writePeriod = 0.01
simulationSettings.solution.sensors.writePeriod = 0.005 #less than half a turn of the fastest axis between two writes
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
simulationSettings.timeIntegration.generalizedAlpha.computeInitialAccelerations = True

mbs.SolveDynamic(simulationSettings)

#the joint angles of the sensors, the free axis of each joint; the RotationVector starts at the reference configuration
def JointAngles(name):
    robot = robotA if name == 'A' else robotB
    return np.array([mbs.GetSensorStoredData(s)[:, 1 + axisIndex[link.jointType]] for (s, link) in
                     zip(sensorsRotationVector[name], robot.links)]).T

dataTrajectory = mbs.GetSensorStoredData(sensorTrajectory)
for name in ['A', 'B']:
    angles = JointAngles(name)
    coordinates = mbs.GetSensorStoredData(sensorsCoordinates[name])[:, 1:]
    exu.Print('robot', name, ': the joint angles at the end', np.round(angles[-1], 4), ', of the trajectory',
              np.round(dataTrajectory[-1, 1:], 4), ', largest tracking error', np.max(np.abs(angles - dataTrajectory[:, 1:])),
              ', largest difference to the joint coordinates', np.max(np.abs(angles - coordinates)))

if useGraphics:
    mbs.SolutionViewer()

    import exudyn.plot
    for (i, axis) in [(0, 'axis 1'), (5, 'axis 6')]:
        k = axisIndex[robotA.links[i].jointType] #the component of the free axis of the joint
        mbs.PlotSensor([sensorTrajectory, sensorsRotationVector['A'][i], sensorsRotationVector['B'][i], sensorsRotation['A'][i]],
                       components=[i, k, k, k], labels=['trajectory', 'A: RotationVector', 'B: RotationVector', 'A: Rotation'],
                       yLabel='angle (rad)', title=axis, newFigure=True, closeAll=(i == 0))
