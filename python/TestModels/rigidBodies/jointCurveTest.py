#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectJointCurve on MarkerRigidCurve:
#           (a) a mass point slides under gravity down a helix of two segments on the ground: the curve parameter
#               follows s = g sin(alpha) t^2/2 of the constant slope of the helix, the point stays on the helix, the
#               segment is switched on the way, and modified Newton in the local frame needs few Jacobians;
#           (b) the same slide on a quarter circle of 4 cubic Hermite segments, against ObjectJointCurve on the curve
#               of the elements of 4 ANCF cables of the same nodes, whose coordinates are all fixed: the same rigid
#               curve, the same motion;
#           (c) a rigid body with all rotations locked on a circle in a vertical plane: its frame follows the frame
#               of the curve, the energy is kept;
#           (d) a mass point on a circle on a rigid disc that turns freely about a vertical axis, without gravity:
#               the energy and the angular momentum of the two bodies are kept, a check of the forces on the carrier;
#           (f) a prescribed curve parameter, s = a t^2/2, of a mass point on a horizontal circle: the point is at the
#               prescribed point of the circle, and the joint force is its mass times its acceleration;
#           (g) the twist: a rigid body with all rotations locked, driven along a straight line by the axial force,
#               turns by the twist per unit of s, s'' = F/(m + Jx twist^2);
#           (e) refused: an explicit solver, and a marker m1 that is no curve marker.
#           The result is the number of passed checks plus the curve parameter of (a) at the end.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-22
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import exudyn.curves as curves
from exudyn.cUtilities import Curve
from exudyn import cMath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

checks = []
g = 9.81

def Settings(endTime, steps):
    settings = exu.SimulationSettings()
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.newton.relativeTolerance = 1e-12 #the constraints are checked to 1e-10, below the default Newton tolerance
    settings.timeIntegration.endTime = endTime
    settings.timeIntegration.numberOfSteps = steps
    settings.timeIntegration.generalizedAlpha.spectralRadius = 0.8
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive #for the SolutionViewer
    settings.solution.file.writePeriod = endTime/200
    return settings

def CheckerBoard(point, normal=[0, 0, 1], size=4):
    return [graphics.CheckerBoard(point=point, normal=normal, size=size)]

#(a) a helix of radius 0.5 and pitch 2 pi 0.15, about z, descending from its start, in two segments
SC = exu.SystemContainer()
mbs = SC.AddSystem()
radius, c = 0.5, 0.15
curvature, torsion = radius/(radius**2 + c**2), c/(radius**2 + c**2)
sinAlpha = c/cMath.norm([radius, c])
cosAlpha = radius/cMath.norm([radius, c])
start, tangent, normal = [radius, 0, 0], [0, -cosAlpha, -sinAlpha], [-1, 0, 0] #clockwise seen from above: descending
first = curves.HelixSegment(start, tangent, normal, curvature, torsion, 1)
state = curves.CurveState(first)
second = curves.HelixSegment(state['position'][0], state['position'][1], state['frame'][:, 1], curvature, torsion, 4)
segments = curves.CurveMatrix([first, second])
helix = Curve(segments)
ground = mbs.CreateGround(graphicsDataList=CheckerBoard([0, 0, -1.5]))
mCurve = mbs.AddMarker(MarkerRigidCurve(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground)), segments=segments,
                                        visualization=VMarkerRigidCurve(pointsPerSegment=64)))
mass = mbs.CreateMassPoint(referencePosition=start, mass=0.5, gravity=[0, 0, -g],
                           graphicsDataList=[graphics.Sphere(radius=0.04, color=graphics.color.red)])
nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=2, initialCoordinates=[0, 0]))
joint = mbs.AddObject(ObjectJointCurve(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=mass)), mCurve], nodeNumber=nData))
sensor = mbs.AddSensor(SensorObject(objectNumber=joint, storeInternal=True, outputVariableType=exu.OutputVariableType.SlidingCoordinate))
mbs.Assemble()
tEnd = 1.
mbs.SolveDynamic(Settings(tEnd, 2000))
s = mbs.GetObjectOutput(joint, exu.OutputVariableType.SlidingCoordinate)
sExact = 0.5*g*sinAlpha*tEnd**2
point = helix.Evaluate(helix.FindSegment(s), s)['position'][0]
position = mbs.GetObjectOutputBody(mass, exu.OutputVariableType.Position)
segment = mbs.GetNodeOutput(nData, exu.OutputVariableType.Coordinates)[0]
#modified Newton in the local frame: the point and the joint turn with the frame of the helix at s, 7 Jacobians in 2000
#steps; in the global frame 1723
jacobians = mbs.sys['dynamicSolver'].it.newtonJacobiCount
exu.Print('(a) s =', s, ', exact', sExact, ', distance to the helix', cMath.norm(position - point), ', segment', segment, ', Jacobians', jacobians)
checks += [abs(s - sExact) < 1e-5, cMath.norm(position - point) < 1e-10, segment == 1, jacobians < 50]
resultA = s
SCa, mbsA = SC, mbs

#(b) a quarter circle in the x-y plane of 4 cubic Hermite segments, the same as 4 ANCF cables on these nodes
def QuarterCircle(elementShape):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    R, nElements = 1., 4
    angles = [0.5*np.pi*i/nElements for i in range(nElements + 1)]
    points = [np.array([R*cMath.sin(phi), R*cMath.cos(phi), 0]) for phi in angles] #from the top, downwards
    tangents = [np.array([cMath.cos(phi), -cMath.sin(phi), 0]) for phi in angles]
    L = R*0.5*np.pi/nElements
    ground = mbs.CreateGround(graphicsDataList=CheckerBoard([0.5, 0, -0.1], size=3))
    mass = mbs.CreateMassPoint(referencePosition=points[0], initialVelocity=0.5*tangents[0], mass=1, gravity=[0, -g, 0],
                               graphicsDataList=[graphics.Sphere(radius=0.04, color=graphics.color.red)])
    mMass = mbs.AddMarker(MarkerBodyPosition(bodyNumber=mass))
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=2, initialCoordinates=[0, 0]))
    if elementShape:
        nodes = [mbs.AddNode(NodePointSlope1(referenceCoordinates=list(points[i]) + list(tangents[i]))) for i in range(nElements + 1)]
        elements = [mbs.AddObject(ObjectANCFCable(nodeNumbers=[nodes[i], nodes[i+1]], length=L, massPerLength=1,
                                                  bendingStiffness=1, axialStiffness=1)) for i in range(nElements)]
        mFixed = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
        for node in nodes: #all coordinates fixed: a rigid curve
            for k in range(6):
                mbs.AddObject(CoordinateConstraint(markerNumbers=[mFixed, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=k))],
                                                   visualization=VCoordinateConstraint(show=False)))
        mCables = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=elements, elementShape=True))
        joint = mbs.AddObject(ObjectJointCurve(markerNumbers=[mMass, mCables], nodeNumber=nData))
    else:
        segments = curves.CurveMatrix([curves.HermiteSegment(points[i], points[i+1], tangents[i], tangents[i+1], length=L)
                                       for i in range(nElements)])
        mCurve = mbs.AddMarker(MarkerRigidCurve(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground)), segments=segments))
        joint = mbs.AddObject(ObjectJointCurve(markerNumbers=[mMass, mCurve], nodeNumber=nData))
    mbs.Assemble()
    settings = Settings(0.5, 500)
    settings.timeIntegration.newton.relativeTolerance = 1e-10
    mbs.SolveDynamic(settings)
    return mbs.GetObjectOutputBody(mass, exu.OutputVariableType.Position), mbs.GetObjectOutput(joint, exu.OutputVariableType.SlidingCoordinate)

pCurve, sCurve = QuarterCircle(False)
pSliding, sSliding = QuarterCircle(True)
exu.Print('(b) curve joint', pCurve, sCurve, ', on the curve of the fixed cables', pSliding, sSliding)
checks += [cMath.norm(pCurve - pSliding) < 1e-8, abs(sCurve - sSliding) < 1e-8]

#(c) a rigid body with all rotations locked on a vertical circle (a looping), started at the bottom
SC = exu.SystemContainer()
mbs = SC.AddSystem()
R = 1.
ground = mbs.CreateGround(graphicsDataList=CheckerBoard([0, -R - 0.2, 0], normal=[0, 1, 0]))
circle = curves.CurveMatrix([curves.ArcSegment([0, -R, 0], [1, 0, 0], [0, 1, 0], R, np.pi),
                             curves.ArcSegment([0, R, 0], [-1, 0, 0], [0, -1, 0], R, np.pi)])
mCircle = mbs.AddMarker(MarkerRigidCurve(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground)), segments=circle))
v0 = 8.
body = mbs.CreateRigidBody(inertia=InertiaCuboid(density=1000, sideLengths=[0.2, 0.1, 0.1]), referencePosition=[0, -R, 0],
                           initialVelocity=[v0, 0, 0], initialAngularVelocity=[0, 0, v0/R], gravity=[0, -g, 0],
                           graphicsDataList=[graphics.Brick(size=[0.2, 0.1, 0.1], color=graphics.color.orange)])
nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=2, initialCoordinates=[0, 0]))
joint = mbs.AddObject(ObjectJointCurve(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=body)), mCircle], nodeNumber=nData,
                                       constrainRotations=[1, 1, 1]))
mbs.Assemble()
massC = 1000*0.2*0.1*0.1
def EnergyC():
    v = mbs.GetObjectOutputBody(body, exu.OutputVariableType.Velocity)
    omega = mbs.GetObjectOutputBody(body, exu.OutputVariableType.AngularVelocityLocal)
    Jz = massC*(0.2**2 + 0.1**2)/12
    y = mbs.GetObjectOutputBody(body, exu.OutputVariableType.Position)[1]
    return 0.5*massC*(v @ v) + 0.5*Jz*omega[2]**2 + massC*g*y
energy0 = EnergyC()
mbs.SolveDynamic(Settings(1., 2000))
s = mbs.GetObjectOutput(joint, exu.OutputVariableType.SlidingCoordinate)
segment = mbs.GetNodeOutput(nData, exu.OutputVariableType.Coordinates)[0]
frame = Curve(circle).Evaluate(int(segment), s)['frame']
A = mbs.GetObjectOutputBody(body, exu.OutputVariableType.RotationMatrix).reshape((3, 3))
drift = mbs.GetObjectOutput(joint, exu.OutputVariableType.ConstraintEquation)
exu.Print('(c) s =', s, ', segment', segment, ', |A - frame|', np.max(np.abs(A - frame)), ', energy', EnergyC(), energy0,
          ', torque', mbs.GetObjectOutput(joint, exu.OutputVariableType.Torque))
checks += [np.max(np.abs(A - frame)) < 1e-10, np.max(np.abs(drift)) < 1e-10, abs(EnergyC() - energy0) < 1e-3*abs(energy0), s > 2*np.pi*R]
SCc, mbsC = SC, mbs

#(d) a mass point on a circle on a disc that turns freely about z, no gravity
SC = exu.SystemContainer()
mbs = SC.AddSystem()
ground = mbs.CreateGround(graphicsDataList=CheckerBoard([0, 0, -0.2]))
mDisc, rDisc, mPoint = 2., 1., 0.5
disc = mbs.CreateRigidBody(inertia=InertiaCylinder(density=mDisc/(np.pi*rDisc**2*0.05), length=0.05, outerRadius=rDisc, axis=2),
                           referencePosition=[0, 0, 0], initialAngularVelocity=[0, 0, 2.], gravity=[0, 0, 0],
                           graphicsDataList=[graphics.Cylinder(pAxis=[0, 0, -0.025], vAxis=[0, 0, 0.05], radius=rDisc, color=graphics.color.lightgrey, nTiles=48)])
mbs.CreateRevoluteJoint(itemNumbers=[ground, disc], position=[0, 0, 0], axis=[0, 0, 1])
#an off-centre circle of radius 0.4 about [0.4, 0, 0] in the frame of the disc
track = curves.CurveMatrix([curves.ArcSegment([0, 0, 0.05], [0, -1, 0], [1, 0, 0], 0.4, np.pi),
                            curves.ArcSegment([0.8, 0, 0.05], [0, 1, 0], [-1, 0, 0], 0.4, np.pi)])
mTrack = mbs.AddMarker(MarkerRigidCurve(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=disc)), segments=track))
point = mbs.CreateMassPoint(referencePosition=[0, 0, 0.05], initialVelocity=[0, -1, 0], mass=mPoint, gravity=[0, 0, 0],
                            graphicsDataList=[graphics.Sphere(radius=0.04, color=graphics.color.red)])
nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=2, initialCoordinates=[0, 0]))
joint = mbs.AddObject(ObjectJointCurve(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=point)), mTrack], nodeNumber=nData))
mbs.Assemble()
Jdisc = 0.5*mDisc*rDisc**2
def EnergyMomentumD():
    omega = mbs.GetObjectOutputBody(disc, exu.OutputVariableType.AngularVelocity)[2]
    p = mbs.GetObjectOutputBody(point, exu.OutputVariableType.Position)
    v = mbs.GetObjectOutputBody(point, exu.OutputVariableType.Velocity)
    return 0.5*Jdisc*omega**2 + 0.5*mPoint*(v @ v), Jdisc*omega + mPoint*(p[0]*v[1] - p[1]*v[0])
(energy0, momentum0) = EnergyMomentumD()
settings = Settings(2., 4000)
settings.timeIntegration.generalizedAlpha.spectralRadius = 0.95
mbs.SolveDynamic(settings)
(energy, momentum) = EnergyMomentumD()
exu.Print('(d) energy', energy, energy0, ', angular momentum', momentum, momentum0,
          ', s', mbs.GetObjectOutput(joint, exu.OutputVariableType.SlidingCoordinate))
checks += [abs(energy - energy0) < 1e-3*energy0, abs(momentum - momentum0) < 1e-6*abs(momentum0)]
SCd, mbsD = SC, mbs

#(f) a prescribed curve parameter: a mass point driven around a horizontal circle with s = a t^2/2, no gravity; the
#    joint force is the mass times the acceleration of the point, a along the tangent and v^2/R to the centre
SC = exu.SystemContainer()
mbs = SC.AddSystem()
R, aS, mF = 0.8, 1.5, 0.5
ground = mbs.CreateGround(graphicsDataList=CheckerBoard([0, 0, -0.1], size=2.5))
circleF = curves.CurveMatrix([curves.ArcSegment([R, 0, 0], [0, 1, 0], [-1, 0, 0], R, np.pi),
                              curves.ArcSegment([-R, 0, 0], [0, -1, 0], [1, 0, 0], R, np.pi)])
mCircleF = mbs.AddMarker(MarkerRigidCurve(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground)), segments=circleF))
pointF = mbs.CreateMassPoint(referencePosition=[R, 0, 0], mass=mF, gravity=[0, 0, 0],
                             graphicsDataList=[graphics.Sphere(radius=0.04, color=graphics.color.red)])
def UFcurveCoordinate(mbs, t, itemNumber):
    return 0.5*aS*t**2
nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=2, initialCoordinates=[0, 0]))
jointF = mbs.AddObject(ObjectJointCurve(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=pointF)), mCircleF], nodeNumber=nData,
                                        curveCoordinateUserFunction=UFcurveCoordinate))
mbs.Assemble()
tEndF = 1.5
mbs.SolveDynamic(Settings(tEndF, 1500))
sF = mbs.GetObjectOutput(jointF, exu.OutputVariableType.SlidingCoordinate)
phi = sF/R
pExact = np.array([R*cMath.cos(phi), R*cMath.sin(phi), 0])
v = aS*tEndF
accelerationExact = aS*np.array([-cMath.sin(phi), cMath.cos(phi), 0]) - v**2/R*np.array([cMath.cos(phi), cMath.sin(phi), 0])
forceF = mbs.GetObjectOutput(jointF, exu.OutputVariableType.Force)
positionF = mbs.GetObjectOutputBody(pointF, exu.OutputVariableType.Position)
exu.Print('(f) s =', sF, ', prescribed', UFcurveCoordinate(mbs, tEndF, 0), ', |position error|', cMath.norm(positionF - pExact),
          ', force', forceF, ', m a', mF*accelerationExact)
checks += [abs(sF - UFcurveCoordinate(mbs, tEndF, 0)) < 1e-12, cMath.norm(positionF - pExact) < 1e-10,
           cMath.norm(forceF - mF*accelerationExact) < 1e-3*cMath.norm(mF*accelerationExact)]
SCf, mbsF = SC, mbs

#(g) the twist: a rigid body with all rotations locked on a straight line along x, driven by the axial force F; it
#    turns by tau per unit of s, so s'' = F/(m + Jx tau^2), and the rotation about x is tau s
SC = exu.SystemContainer()
mbs = SC.AddSystem()
ground = mbs.CreateGround(graphicsDataList=CheckerBoard([1, 0, -0.2], size=3))
line = curves.CurveMatrix([curves.LineSegment([0, 0, 0], [2, 0, 0], normal=[0, 1, 0])])
mLine = mbs.AddMarker(MarkerRigidCurve(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground)), segments=line))
inertiaG = InertiaCuboid(density=1000, sideLengths=[0.2, 0.1, 0.1])
bodyG = mbs.CreateRigidBody(inertia=inertiaG, referencePosition=[0, 0, 0], gravity=[0, 0, 0],
                            graphicsDataList=[graphics.Brick(size=[0.2, 0.1, 0.1], color=graphics.color.orange),
                                              graphics.Brick(centerPoint=[0, 0.06, 0], size=[0.05, 0.02, 0.05], color=graphics.color.blue)])
tau, F = 10., 1.
nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=2, initialCoordinates=[0, 0]))
jointG = mbs.AddObject(ObjectJointCurve(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=bodyG)), mLine], nodeNumber=nData,
                                        constrainRotations=[1, 1, 1], twist=tau, axialForce=F))
mbs.Assemble()
tEndG = 1.
mbs.SolveDynamic(Settings(tEndG, 1000))
sG = mbs.GetObjectOutput(jointG, exu.OutputVariableType.SlidingCoordinate)
Jx = inertiaG.InertiaCOM()[0, 0]
sExactG = 0.5*F/(inertiaG.Mass() + Jx*tau**2)*tEndG**2
AG = mbs.GetObjectOutputBody(bodyG, exu.OutputVariableType.RotationMatrix).reshape((3, 3))
exu.Print('(g) s =', sG, ', exact', sExactG, ', |A - Rx(tau s)|', np.max(np.abs(AG - RotationMatrixX(tau*sG))))
checks += [abs(sG - sExactG) < 1e-5*sExactG, np.max(np.abs(AG - RotationMatrixX(tau*sG))) < 1e-10]
SCg, mbsG = SC, mbs

#(e) refused: an explicit solver, which cannot eliminate the constraint, and a marker m1 that is no curve marker
settingsRefused = Settings(0.01, 10)
settingsRefused.solution.storeInternal = False #the SolutionViewer of (a) shows the simulation of (a), not the refused one
try:
    mbsA.SolveDynamic(settingsRefused, solverType=exu.DynamicSolverType.RK44)
    checks += [False]
except exu.ExudynError:
    checks += [True]
SC = exu.SystemContainer()
mbs = SC.AddSystem()
ground = mbs.CreateGround()
mass = mbs.CreateMassPoint(referencePosition=[0, 0, 0], mass=1)
mMass = mbs.AddMarker(MarkerBodyPosition(bodyNumber=mass))
mbs.AddObject(ObjectJointCurve(markerNumbers=[mMass, mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground))],
                               nodeNumber=mbs.AddNode(NodeGenericData(numberOfDataCoordinates=2))))
try:
    mbs.Assemble()
    checks += [False]
except exu.ExudynError:
    checks += [True]

if not testIsActive:
    for (SCv, mbsv) in [(SCa, mbsA), (SCc, mbsC), (SCd, mbsD), (SCf, mbsF), (SCg, mbsG)]:
        SCv.visualizationSettings.markers.show = True
        SCv.visualizationSettings.openGL.light0.shadow = 0.3
        SCv.visualizationSettings.nodes.show = False
        mbsv.SolutionViewer()

u = float(sum(checks) + round(resultA, 8))
exu.Print('checks', checks)
exu.Print('solution of jointCurveTest=', u)
exu.sys['testResult'] = u
