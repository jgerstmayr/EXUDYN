#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The force on a mass point by SensorBody with the output Force: the items acting on its coordinates,
#           selected by forceSources (1 connectors, 2 constraints, 4 loads):
#           (a) a mass point hanging on a spring under gravity, at rest by the static solver: the spring holds it with
#               m g upwards, the gravity pulls with m g, together 0;
#           (b) a pendulum, a mass point on a distance constraint to the ground, swinging: the force of the
#               constraint against its tension, and with gravity m times the acceleration;
#           (c) a 2D mass point and a 1D mass on springs at rest: the spring force against m g;
#           (d) two mass points on one node: refused.
#           The result is the number of passed checks plus the force of the spring of (a).
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-02
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn import cMath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

checks = []
(g, m) = (9.81, 2.)
OVT = exu.OutputVariableType

#(a) a mass point on a spring under gravity, at rest
SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -1.5], size=2)])
ball = mbs.CreateMassPoint(referencePosition=[0, 0, -1], mass=m, gravity=[0, 0, -g],
                           graphicsDataList=[graphics.Sphere(radius=0.1, color=graphics.color.red)])
mbs.CreateCartesianSpringDamper(itemNumbers=[oGround, ball], localPosition0=[0, 0, 0], localPosition1=[0, 0, 0],
                                stiffness=[1e3]*3, damping=[10]*3)
sAll = mbs.AddSensor(SensorBody(bodyNumber=ball, outputVariableType=OVT.Force))
sSpring = mbs.AddSensor(SensorBody(bodyNumber=ball, outputVariableType=OVT.Force, forceSources=1))
sGravity = mbs.AddSensor(SensorBody(bodyNumber=ball, outputVariableType=OVT.Force, forceSources=4))
mbs.Assemble()
staticSettings = exu.SimulationSettings()
staticSettings.solution.file.write = False
mbs.SolveStatic(staticSettings)
(fAll, fSpring, fGravity) = (mbs.GetSensorValues(sAll), mbs.GetSensorValues(sSpring), mbs.GetSensorValues(sGravity))
exu.Print('(a) the spring', fSpring, ', the gravity', fGravity, ', all', fAll)
checks += [cMath.norm(fSpring - [0, 0, m*g]) < 1e-10, cMath.norm(fGravity - [0, 0, -m*g]) < 1e-12, cMath.norm(fAll) < 1e-10]
u = fSpring[2]

#(b) a pendulum, a mass point on a distance constraint of length 1 to the ground, released horizontally: the force of
#    the constraint against its tension, and the sum of all forces against m times the acceleration
SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -1.5], size=3)])
ball = mbs.CreateMassPoint(referencePosition=[1, 0, 0], mass=m, gravity=[0, 0, -g],
                           graphicsDataList=[graphics.Sphere(radius=0.1, color=graphics.color.red)])
oRod = mbs.CreateDistanceConstraint(itemNumbers=[oGround, ball], localPosition0=[0, 0, 0], localPosition1=[0, 0, 0], distance=1)
sRodForce = mbs.AddSensor(SensorBody(bodyNumber=ball, outputVariableType=OVT.Force, forceSources=2, storeInternal=True))
sAllForce = mbs.AddSensor(SensorBody(bodyNumber=ball, outputVariableType=OVT.Force, storeInternal=True))
sTension = mbs.AddSensor(SensorObject(objectNumber=oRod, outputVariableType=OVT.Force, storeInternal=True))
sPosition = mbs.AddSensor(SensorBody(bodyNumber=ball, outputVariableType=OVT.Position, storeInternal=True))
sAcceleration = mbs.AddSensor(SensorBody(bodyNumber=ball, outputVariableType=OVT.Acceleration, storeInternal=True))
mbs.Assemble()
settings = exu.SimulationSettings()
settings.timeIntegration.endTime = 1
settings.timeIntegration.numberOfSteps = 1000
settings.timeIntegration.verboseMode = 0
settings.solution.file.write = False
settings.solution.storeInternal = not testIsActive #for the SolutionViewer
settings.solution.sensors.writePeriod = 0.01
mbs.SolveDynamic(settings)
(F, A) = (mbs.GetSensorStoredData(sRodForce)[1:, 1:], mbs.GetSensorStoredData(sAllForce)[1:, 1:])
(tension, position) = (mbs.GetSensorStoredData(sTension)[1:, 1], mbs.GetSensorStoredData(sPosition)[1:, 1:])
acceleration = mbs.GetSensorStoredData(sAcceleration)[1:, 1:]
#the force on the ball, marker m1, is -lambda times the unit vector from the ground point to the ball
expected = -tension[:, None]*position/np.linalg.norm(position, axis=1)[:, None]
errorRod = np.max(np.abs(F - expected))
errorNewton = np.max(np.abs(A - m*acceleration))
exu.Print('(b) the pendulum: the force of the rod against its tension', errorRod, ', all forces against m a', errorNewton,
          ', the largest force', np.max(np.abs(F)))
checks += [errorRod < 1e-8*m*g, errorNewton < 1e-6*m*g, np.max(np.abs(F)) > 2*m*g]
if not testIsActive:
    SC.visualizationSettings.openGL.light0.shadow = 0.3
    SC.visualizationSettings.openGL.advanced.initialModelRotation = RotationMatrixX(-0.5*np.pi).T.tolist() #the plane of the swing
    mbs.SolutionViewer()

#(c) a 2D mass point and a 1D mass (along y) on springs at rest under gravity
SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround()
nPoint2D = mbs.AddNode(NodePoint2D(referenceCoordinates=[0, -1]))
mass2D = mbs.AddObject(MassPoint2D(nodeNumber=nPoint2D, mass=m))
mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nPoint2D)), loadVector=[0, -m*g, 0]))
mGround2D = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
mbs.AddObject(CoordinateSpringDamper(markerNumbers=[mGround2D, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nPoint2D, coordinate=1))], stiffness=1e3))
mbs.AddObject(CoordinateSpringDamper(markerNumbers=[mGround2D, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nPoint2D, coordinate=0))], stiffness=1e3))
nMass1D = mbs.AddNode(NodeGenericODE2(referenceCoordinates=[0], initialCoordinates=[0], initialCoordinates_t=[0], numberOfODE2Coordinates=1))
mass1D = mbs.AddObject(Mass1D(nodeNumber=nMass1D, mass=m, referenceRotation=RotationMatrixZ(0.5*np.pi)))
mMass1D = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nMass1D, coordinate=0))
mbs.AddLoad(LoadCoordinate(markerNumber=mMass1D, load=-m*g))
mbs.AddObject(CoordinateSpringDamper(markerNumbers=[mGround2D, mMass1D], stiffness=1e3))
s2D = mbs.AddSensor(SensorBody(bodyNumber=mass2D, outputVariableType=OVT.Force, forceSources=1))
s1D = mbs.AddSensor(SensorBody(bodyNumber=mass1D, outputVariableType=OVT.Force, forceSources=1))
mbs.Assemble()
mbs.SolveStatic(staticSettings)
(f2D, f1D) = (mbs.GetSensorValues(s2D), mbs.GetSensorValues(s1D))
exu.Print('(c) the spring on the 2D mass point', f2D, ', on the 1D mass along y', f1D)
checks += [cMath.norm(f2D - [0, m*g, 0]) < 1e-10, cMath.norm(f1D - [0, m*g, 0]) < 1e-10]

#(d) two mass points on one node: the force of one cannot be separated, refused
SC = exu.SystemContainer()
mbs = SC.AddSystem()
nShared = mbs.AddNode(NodePoint(referenceCoordinates=[0, 0, 0]))
massA = mbs.AddObject(MassPoint(nodeNumber=nShared, mass=1))
mbs.AddObject(MassPoint(nodeNumber=nShared, mass=1))
mbs.AddSensor(SensorBody(bodyNumber=massA, outputVariableType=OVT.Force))
try:
    mbs.Assemble()
    checks += [False]
except exu.ExudynError as error:
    exu.Print('(d) refused:', str(error).split('\n')[0][:150])
    checks += ['cannot be separated' in str(error)]

u += sum(checks)
exu.Print('checks:', checks)
exu.Print('solution of sensorBodyForceMassPointTest=', u)
exu.sys['testResult'] = u
