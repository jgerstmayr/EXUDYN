#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The accelerations of markers, OutputVariableType.Acceleration and AngularAcceleration in
#           mbs.GetMarkerOutput and SensorMarker: a free rigid body spinning under gravity, with Euler parameters,
#           Tait-Bryan angles and rotation vectors, its MarkerBodyRigid and MarkerNodeRigid against the outputs of the body
#           and the node; a 2D rigid body in the kinematic solver, a point at an offset against the analytic
#           a_c + alpha x r - omega^2 r, and the ground; a marker on a kinematic tree, computed from its Jacobian and the
#           derivative of its velocity, against central differences of its velocities.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-07
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import exudyn.cMath as cMath
from exudyn.robotics import Robot, RobotLink
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)
OVT = exu.OutputVariableType
checks = []

#a free rigid body spinning about an axis off its principal axes, under gravity: the accelerations of the marker at a
#point against the output of the body at the same point
localPoint = [0.3, -0.2, 0.1]
for nodeType in [exu.NodeType.RotationEulerParameters, exu.NodeType.RotationRxyz, exu.NodeType.RotationRotationVector]:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oBody = mbs.CreateRigidBody(inertia=InertiaCuboid(1000, [0.4, 0.2, 0.1]), referencePosition=[0, 0, 0],
                                initialVelocity=[0.5, 0, 0], initialAngularVelocity=[2, 1, 3], gravity=[0, 0, -9.81],
                                nodeType=nodeType, graphicsDataList=[graphics.Brick(size=[0.4, 0.2, 0.1], color=graphics.color.steelblue)])
    nBody = mbs.GetObject(oBody)['nodeNumber']
    mRigid = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oBody, localHT=exu.HT(translation=localPoint)))
    mNode = mbs.AddMarker(MarkerNodeRigid(nodeNumber=nBody))
    sAcceleration = mbs.AddSensor(SensorMarker(markerNumber=mRigid, outputVariableType=OVT.Acceleration, storeInternal=True))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.timeIntegration.endTime = 0.5
    settings.timeIntegration.numberOfSteps = 100
    settings.timeIntegration.verboseMode = 0
    settings.solution.file.write = False
    settings.solution.sensors.writePeriod = 0.5
    mbs.SolveDynamic(settings)
    angularAcceleration = mbs.GetObjectOutputBody(oBody, OVT.AngularAcceleration, localPosition=[0, 0, 0])
    errors = [np.max(abs(mbs.GetMarkerOutput(mRigid, OVT.Acceleration) - mbs.GetObjectOutputBody(oBody, OVT.Acceleration, localPosition=localPoint))),
              np.max(abs(mbs.GetMarkerOutput(mRigid, OVT.AngularAcceleration) - angularAcceleration)),
              np.max(abs(mbs.GetMarkerOutput(mNode, OVT.Acceleration) - mbs.GetObjectOutputBody(oBody, OVT.Acceleration, localPosition=[0, 0, 0]))),
              np.max(abs(mbs.GetMarkerOutput(mNode, OVT.AngularAcceleration) - angularAcceleration)),
              np.max(abs(mbs.GetSensorStoredData(sAcceleration)[-1, 1:] - mbs.GetMarkerOutput(mRigid, OVT.Acceleration)))]
    scale = np.max(abs(mbs.GetMarkerOutput(mRigid, OVT.Acceleration)))
    exu.Print(str(nodeType), ': acceleration', scale, ', errors', errors)
    checks += [scale > 1, max(errors) < 1e-10*scale]

#a 2D rigid body on a crank of length 0.5, driven by angle = t^2 in the kinematic solver; the point at the offset
#[0.2, 0.1] of the body center against a_c + alpha x r - omega^2 r
SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.AddObject(ObjectGround())
nBody = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[0.5, 0, 0]))
oBody = mbs.AddObject(ObjectRigidBody2D(nodeNumber=nBody, mass=1, inertia=0.1, visualization=VObjectRigidBody2D(graphicsData=[
    graphics.Brick(size=[1, 0.05, 0.05], color=graphics.color.red)])))
mbs.AddObject(RevoluteJoint2D(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround)),
                                             mbs.AddMarker(MarkerBodyPosition(bodyNumber=oBody, localPosition=[-0.5, 0, 0]))]))
nGround = mbs.AddNode(NodePointGround())
mbs.AddObject(CoordinateConstraint(markerNumbers=[mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0)),
                                                  mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nBody, coordinate=2))],
                                   offsetUserFunction=lambda mbs, t, itemNumber, offset: t**2))
mPoint = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oBody, localPosition=[0.2, 0.1, 0]))
mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localHT=exu.HT(translation=[1, 2, 0])))
sPoint = mbs.AddSensor(SensorMarker(markerNumber=mPoint, outputVariableType=OVT.Acceleration, storeInternal=True))
mbs.Assemble()
settings = exu.SimulationSettings()
settings.kinematicSolver.endTime = 1.5
settings.kinematicSolver.numberOfSteps = 15
settings.kinematicSolver.verboseMode = 0
settings.solution.file.write = False
settings.solution.sensors.writePeriod = 0
mbs.SolveKinematic(settings)
data = mbs.GetSensorStoredData(sPoint)
t = data[:, 0]
(phi, omega, alpha) = (t**2, 2*t, 2 + 0*t)
c, s = cMath.cos(phi), cMath.sin(phi)
#the vector r from the pivot to the point, in global coordinates: the rotation of [0.7, 0.1]
r = np.array([0.7*c - 0.1*s, 0.7*s + 0.1*c]).T
aAnalytic = np.array([-alpha*r[:, 1] - omega**2*r[:, 0], alpha*r[:, 0] - omega**2*r[:, 1]]).T
error2D = np.max(abs(data[:, 1:3] - aAnalytic))
exu.Print('2D body in the kinematic solver: acceleration up to', np.max(abs(aAnalytic)), ', error', error2D)
checks += [error2D < 1e-7*np.max(abs(aAnalytic)), np.max(abs(data[:, 3])) == 0.]
checks += [np.max(abs(mbs.GetMarkerOutput(mGround, OVT.Acceleration))) == 0.,
           np.max(abs(mbs.GetMarkerOutput(mGround, OVT.AngularAcceleration))) == 0.]

#a marker on a kinematic tree, whose link gives no acceleration: J qDDot + (dv/dq) qDot from the Jacobian of the marker
#and the derivative of its velocity, against the central difference of its velocities along q + h qDot + h^2/2 qDDot;
#only in the current configuration
robot = Robot(gravity=[0, 0, -9.81])
inertia = InertiaCuboid(density=1000, sideLengths=[0.1, 0.15, 0.4])
for (jointType, preHT) in zip(['Rz', 'Ry', 'Px'], [exu.HT(), exu.HT(translation=[0.2, 0, 0.3]), exu.HT(translation=[0, 0.1, 0.2])]):
    robot.AddLink(RobotLink(mass=inertia.Mass(), COM=[0.05, 0.02, 0.1], inertia=inertia.InertiaCOM(), jointType=jointType, preHT=preHT))
SC = exu.SystemContainer()
mbs = SC.AddSystem()
tree = robot.CreateKinematicTree(mbs)
mTree = mbs.AddMarker(MarkerKinematicTreeRigid(objectNumber=tree['objectKinematicTree'], linkNumber=2,
                                                localHT=exu.HT(translation=[0.1, -0.2, 0.3])))
mbs.Assemble()
(q, q_t, q_tt) = (np.array([0.3, -0.5, 0.1]), np.array([1., -2., 0.5]), np.array([-3., 1., 2.]))
def SetState(h):
    mbs.systemData.SetODE2Coordinates(q + h*q_t + 0.5*h**2*q_tt)
    mbs.systemData.SetODE2Coordinates_t(q_t + h*q_tt)
    mbs.systemData.SetODE2Coordinates_tt(q_tt)
    return [np.array(mbs.GetMarkerOutput(mTree, variableType)) for variableType in [OVT.Velocity, OVT.AngularVelocity]]
h = 1e-5
(vPlus, wPlus), (vMinus, wMinus) = SetState(h), SetState(-h)
SetState(0)
treeErrors = [np.max(abs(mbs.GetMarkerOutput(mTree, OVT.Acceleration) - (vPlus - vMinus)/(2*h))),
              np.max(abs(mbs.GetMarkerOutput(mTree, OVT.AngularAcceleration) - (wPlus - wMinus)/(2*h)))]
exu.Print('kinematic tree: acceleration', np.max(abs((vPlus - vMinus)/(2*h))), ', errors against the differences', treeErrors)
checks += [max(treeErrors) < 1e-6]
message = ''
try:
    mbs.GetMarkerOutput(mTree, OVT.Acceleration, configuration=exu.ConfigurationType.Visualization)
except Exception as error:
    message = str(error)
exu.Print('kinematic tree, visualization configuration:', message.split(';')[0])
checks += ['derivative of its velocity' in message]

failed = len(checks) - sum(checks)
exu.Print('failed checks:', failed, checks)
testResult = failed
exu.Print('solution of markerAccelerationTest=', testResult)
exu.sys['testResult'] = testResult
