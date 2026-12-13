#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Two UR5 robots in redundant coordinates whose first axis turns twice and whose last axis three times, a
#           shorter run of the example serialRobotUR5MultiTurn.py: robot A is controlled by the
#           ObjectConnectorTorsionalSpringDamper of each joint with its data node (Robot.SetControl), robot B by
#           ObjectConnectorCoordinateSpringDamper on the joint coordinates of MarkerBodiesRelativeRotationCoordinate
#           with its data node, with a LoadCoordinate for the joint torques of the inverse dynamics; SensorObject with RotationVector
#           on each joint measures the joint angle over the turns: it equals the joint coordinate of the marker, both
#           robots follow the trajectory alike, while Rotation wraps.
#           The result is the number of checks that pass plus the final angles of the two axes.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-01
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.itemInterface import (ObjectGround, MarkerBodyRigid, NodePointGround, MarkerNodeCoordinate,
                                  ObjectConnectorCoordinateSpringDamper, VCoordinateSpringDamper, LoadCoordinate,
                                  SensorObject, SensorUserFunction)
from exudyn.robotics import Robot, RobotBase
from exudyn.robotics.models import ManipulatorUR5, LinkDict2Robot
from exudyn.robotics.motion import Trajectory, ProfileConstantAcceleration
import numpy as np
from math import pi

testIsActive = exu.sys.get('testIsActive', False)
OVT = exu.OutputVariableType

SC = exu.SystemContainer()
mbs = SC.AddSystem()

tEnd = 1.2
P = np.array([4000, 4000, 2000, 200, 200, 50]) #the PD control of the joints, the same for both robots
D = np.array([40, 40, 20, 2, 2, 0.5])

def CreateUR5(offset):
    return LinkDict2Robot(ManipulatorUR5(), robotClass=Robot(gravity=[0,0,-9.81], base=RobotBase(HT=exu.HT(translation=offset))),
                          initialConfiguration='model')
robotA = CreateUR5([0,-0.7,0])
robotB = CreateUR5([0, 0.7,0])

q0 = np.array(robotA.q0)
trajectory = Trajectory(initialCoordinates=list(q0), initialTime=0)
trajectory.Add(ProfileConstantAcceleration(list(q0 + np.array([4*pi, 0.2, -0.2, 0.2, 0.3, 6*pi])), 0.8))
trajectory.Add(ProfileConstantAcceleration(list(q0 + np.array([2*pi, 0, 0, 0, 0, 4*pi])), 0.4))

oGround = mbs.AddObject(ObjectGround())
def BaseMarker(robot): #the base frame of the robot on the ground
    return mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localHT=exu.HT(translation=robot.base.HT.translation)))

#robot A: the torsional spring-dampers of CreateRedundantCoordinateMBS
for (i, link) in enumerate(robotA.links):
    link.SetPDcontrol(P[i], D[i])
robotDictA = robotA.CreateRedundantCoordinateMBS(mbs, baseMarker=BaseMarker(robotA))
robotA.SetControl(trajectory, compensation='dynamic')

#robot B: no torsional spring-dampers; coordinate spring-dampers on the joint coordinates
for link in robotB.links:
    if link.HasPDcontrol():
        del link.PDcontrol
robotDictB = robotB.CreateRedundantCoordinateMBS(mbs, baseMarker=BaseMarker(robotB))
mGroundCoordinate = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
controllersB = []
compensationB = []
for (i, mJoint) in enumerate(robotDictB['jointCoordinateMarkerList']):
    controllersB += [mbs.AddObject(ObjectConnectorCoordinateSpringDamper(markerNumbers=[mGroundCoordinate, mJoint],
                                   stiffness=P[i], damping=D[i], offset=q0[i], visualization=VCoordinateSpringDamper(show=False)))]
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
PreStepUserFunction(mbs, 0) #robot B starts with the control at the trajectory, as robot A by SetControl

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
sensorTrajectory = mbs.AddSensor(SensorUserFunction(storeInternal=True,
                                 sensorUserFunction=lambda mbs, t, sensorNumbers, factors, configuration: trajectory.Evaluate(t)[0]))
mbs.Assemble()

h = 0.002
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = int(tEnd/h)
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.solution.sensors.writePeriod = h
simulationSettings.timeIntegration.verboseMode = 0
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
simulationSettings.timeIntegration.generalizedAlpha.computeInitialAccelerations = True
mbs.SolveDynamic(simulationSettings)

def Angles(sensors, robot):
    return np.array([mbs.GetSensorStoredData(s)[:, 1 + axisIndex[link.jointType]] for (s, link) in zip(sensors, robot.links)]).T

checks = []
dataTrajectory = mbs.GetSensorStoredData(sensorTrajectory)[:, 1:]
anglesA = Angles(sensorsRotationVector['A'], robotA)
anglesB = Angles(sensorsRotationVector['B'], robotB)
for (name, angles, robot) in [('A', anglesA, robotA), ('B', anglesB, robotB)]:
    coordinates = mbs.GetSensorStoredData(sensorsCoordinates[name])[:, 1:]
    trackingError = np.max(np.abs(angles - dataTrajectory))
    exu.Print('robot', name, ': axes 1 and 6 at the end', angles[-1, [0, 5]], ', trajectory', dataTrajectory[-1, [0, 5]],
              ', largest tracking error', trackingError)
    checks += [np.max(np.abs(angles - coordinates)) < 1e-7] #the sensor gives the joint coordinate of the marker
    checks += [trackingError < 0.02] #the PD control with the feed-forward of the inverse dynamics
    wrapped = Angles(sensorsRotation[name], robot)
    checks += [np.max(np.abs(wrapped[:, [0, 5]])) <= pi + 1e-12]
checks += [np.max(np.abs(anglesA - anglesB)) < 1e-6]              #the two ways of control are the same
checks += [np.max(anglesA[:, 0]) > 3.9*pi, np.max(anglesA[:, 5]) > 5.9*pi]

u = sum(checks) + anglesA[-1, 0] + anglesA[-1, 5]
exu.Print('checks:', checks)
exu.Print('solution of serialRobotMultiTurnTest=', u)
exu.sys['testResult'] = u

if not testIsActive:
    mbs.SolutionViewer()
