#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectContactCircleCurve: a circle of a rigid marker, a wheel, against a tube:
#           (a) a wheel with a round rim at rest on a fixed tube: its height against the radii and the penetration
#               m g/k;
#           (b) a disc thrown along a straight tube, sliding and not turning: friction makes it roll, after which it
#               moves with v0/(1 + I/(m R^2)) = 2/3 v0, and its angular velocity is v/R;
#           (c) the contact law of (b) as contactForceUserFunction: the same motion;
#           (d) a wheel resting on a rail of 3-node ObjectANCFBeam elements clamped at both ends (MarkerBeamCurve), a
#               static solution: the deflection under the wheel against F L^3/(192 EI) + F L/(4 GA); the analytic
#               Jacobian of the contact against the numerical one;
#           (e) a wheel tilted by 30 degrees about the tube, at rest on it: the point of the circle closest to the
#               tube and the height of the center against the geometry.
#           The result is the number of passed checks plus the velocity of (b).
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-24
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import exudyn.curves as curves
from exudyn import cMath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

checks = []
g = 9.81
viewers = []

def Settings(endTime, steps):
    settings = exu.SimulationSettings()
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.endTime = endTime
    settings.timeIntegration.numberOfSteps = steps
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive #for the SolutionViewer
    settings.solution.file.writePeriod = endTime/200
    return settings

def Line(start, end):
    return curves.CurveMatrix([curves.LineSegment(start, end, normal=[0, 0, 1])])

def Contact(mbs, mWheel, mCurve, s0, gap0=0., **kwargs):
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=5, initialCoordinates=[-1, s0, gap0, 0, 0]))
    return mbs.AddObject(ObjectContactCircleCurve(markerNumbers=[mWheel, mCurve], nodeNumber=nData, **kwargs))

R, rT, k, mW = 0.2, 0.02, 1e6, 2.
def Wheel(mbs, position, rotation=np.eye(3), constrained=[1, 1, 0, 1, 1, 1], velocity=[0, 0, 0]):
    """a disc of mass mW and radius R, its axis the local y axis, held by a generic joint with the constrained axes"""
    inertia = InertiaCylinder(density=mW/(np.pi*R**2*0.02), length=0.02, outerRadius=R, axis=1)
    wheel = mbs.CreateRigidBody(inertia=inertia, referencePosition=position, referenceRotationMatrix=rotation, initialVelocity=velocity,
                                gravity=[0, 0, -g], graphicsDataList=[graphics.Cylinder(pAxis=[0, -0.01, 0], vAxis=[0, 0.02, 0], radius=R,
                                                                                        color=graphics.color.orange, nTiles=32)])
    mWheel = mbs.AddMarker(MarkerBodyRigid(bodyNumber=wheel))
    mbs.AddObject(GenericJoint(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=0, localHT=HomogeneousTransformation(rotation, position))), mWheel],
                               constrainedAxes=constrained, visualization=VGenericJoint(show=False)))
    return wheel, mWheel, inertia

def FixedTube(mbs, start, end):
    ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -0.1], size=3)])
    return mbs.AddMarker(MarkerRigidCurve(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground)), segments=Line(start, end)))

#(a) a wheel with a rim of radius 0.01 at rest on a tube along x
SC = exu.SystemContainer()
mbs = SC.AddSystem()
mTube = FixedTube(mbs, [-1, 0, 0], [1, 0, 0])
rR = 0.01
wheel, mWheel, inertia = Wheel(mbs, [0, 0, R + rR + rT])
contact = Contact(mbs, mWheel, mTube, 1., circleRadius=R, circleAxis=[0, 1, 0], rimRadius=rR, curveRadius=rT, contactStiffness=k, contactDamping=2e3)
mbs.Assemble()
mbs.SolveDynamic(Settings(0.5, 500))
z = mbs.GetObjectOutputBody(wheel, exu.OutputVariableType.Position)[2]
force = mbs.GetObjectOutput(contact, exu.OutputVariableType.Force)
exu.Print('(a) wheel at rest: z =', z, ', expected', R + rR + rT - mW*g/k, ', force on the wheel', force)
checks += [abs(z - (R + rR + rT - mW*g/k)) < 1e-8, abs(force[2] - mW*g) < 1e-6]

#(b), (c) a disc thrown along the tube with v0, not turning; it moves along x and z and turns about its axis y
v0, mu = 2., 0.3
def UFcontact(mbs, t, itemNumber, gap, gap_t, normal, tangentialVelocity, impactVelocity):
    """the linear contact law with the regularized friction of the item, as a user function"""
    fN = -k*gap - 2e3*gap_t
    vt = np.array(tangentialVelocity)
    return -fN*np.array(normal) + mu*fN/max(cMath.norm(vt), 1e-3)*vt
results = []
for case in ['b', 'c']:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    mTube = FixedTube(mbs, [-1, 0, 0], [3, 0, 0])
    wheel, mWheel, inertia = Wheel(mbs, [0, 0, R + rT - mW*g/k], constrained=[0, 1, 0, 1, 0, 1], velocity=[v0, 0, 0])
    law = dict(contactStiffness=k, contactDamping=2e3, dynamicFriction=mu) if case == 'b' else dict(contactForceUserFunction=UFcontact)
    Contact(mbs, mWheel, mTube, 1., circleRadius=R, circleAxis=[0, 1, 0], curveRadius=rT, **law)
    mbs.Assemble()
    mbs.SolveDynamic(Settings(1., 2000))
    v = mbs.GetObjectOutputBody(wheel, exu.OutputVariableType.Velocity)[0]
    omega = mbs.GetObjectOutputBody(wheel, exu.OutputVariableType.AngularVelocity)[1]
    x = mbs.GetObjectOutputBody(wheel, exu.OutputVariableType.Position)[0]
    results.append((v, omega, x))
    vRolling = v0/(1 + inertia.InertiaCOM()[1, 1]/(mW*R**2))
    exu.Print('(' + case + ') disc thrown along the tube: v =', v, ', expected', vRolling, ', omega R =', omega*R, ', x =', x)
    checks += [abs(v/vRolling - 1) < 1e-3, abs(omega*R/v - 1) < 1e-3]
    viewers.append((SC, mbs))
vB = results[0][0]
checks += [abs(results[1][2] - results[0][2]) < 1e-5]

#(d) a wheel resting on the middle of a rail of 4 3-node ANCF beam elements, clamped at both ends
SC = exu.SystemContainer()
mbs = SC.AddSystem()
mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -0.1], size=3)])
L, EI, GA = 1., 200., 1e5
section = exu.BeamSection()
section.stiffnessMatrix = np.diag([1e6, GA, GA, 100, EI, EI])
section.massPerLength = 1.
section.inertia = np.diag([2, 1, 1])*1e-4
nodes = [mbs.AddNode(NodePointSlope23(referenceCoordinates=[-0.5*L + L*i/8, 0, 0, 0, 1, 0, 0, 0, 1])) for i in range(9)]
rail = [mbs.AddObject(ObjectANCFBeam(nodeNumbers=nodes[2*e:2*e + 3], length=L/4, sectionData=section)) for e in range(4)]
mFixed = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
for node in [nodes[0], nodes[-1]]:
    for c in range(9):
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mFixed, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=c))],
                                           visualization=VCoordinateConstraint(show=False)))
mRail = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=rail))
wheel, mWheel, inertia = Wheel(mbs, [0, 0, R + rT])
#static: the contact assumed closed at the start (the gap in the data node), else the wheel would be free
contactRail = Contact(mbs, mWheel, mRail, 0.5*L, gap0=-1., circleRadius=R, circleAxis=[0, 1, 0], curveRadius=rT, contactStiffness=k,
                      contactDamping=100., dynamicFriction=0.3, frictionProportionalZone=0.01)
mbs.Assemble()
staticSettings = exu.SimulationSettings()
staticSettings.staticSolver.verboseMode = 0
staticSettings.solution.file.write = False
staticSettings.solution.storeInternal = not testIsActive #for the SolutionViewer
mbs.SolveStatic(staticSettings)
F = mW*g
deflection = -mbs.GetNodeOutput(nodes[4], exu.OutputVariableType.Displacement)[2]
expected = F*L**3/(192*EI) + F*L/(4*GA)
exu.Print('(d) wheel on a flexible rail: deflection', deflection, ', clamped beam', expected)
checks += [abs(deflection/expected - 1) < 1e-2]
#the analytic Jacobian of the contact against the numerical one, at the static solution with some velocities: by the
#velocities exact, by the coordinates up to the change of the frame of the curve at fixed s (about 3e-5 here)
from exudyn.systemUtilities import NumericalJacobian
mbs.systemData.SetODE2Coordinates_t(0.01*np.array([cMath.sin(i) for i in range(mbs.systemData.ODE2Size())]))
coordinates = mbs.systemData.GetObjectLTGODE2(contactRail)
LHS = lambda: mbs.ComputeItem(contactRail, exu.ComputeItemType.ODE2LHS)
for (what, velocityLevel, tolerance) in [(exu.ComputeItemType.JacobianODE2, False, 1e-4), (exu.ComputeItemType.JacobianODE2_t, True, 1e-6)]:
    numerical = NumericalJacobian(mbs, LHS, coordinates, velocityLevel=velocityLevel, epsilon=1e-7)
    error = cMath.norm(mbs.ComputeItem(contactRail, what) - numerical)/cMath.norm(numerical)
    exu.Print('(d) the Jacobian of the contact by the', 'velocities' if velocityLevel else 'coordinates', ': relative difference', error)
    checks += [error < tolerance]
viewers.append((SC, mbs))

#(e) the wheel tilted by 30 degrees about the tube axis x: its lowest point, R cos(30) below the center, rests on the tube
SC = exu.SystemContainer()
mbs = SC.AddSystem()
mTube = FixedTube(mbs, [-1, 0, 0], [1, 0, 0])
tilt = np.pi/6
zExpected = R*cMath.cos(tilt) + rT - mW*g/k
wheel, mWheel, inertia = Wheel(mbs, [0, -R*cMath.sin(tilt), zExpected], rotation=RotationMatrixX(tilt))
contact = Contact(mbs, mWheel, mTube, 1., circleRadius=R, circleAxis=[0, 1, 0], curveRadius=rT, contactStiffness=k, contactDamping=2e3)
mbs.Assemble()
mbs.SolveDynamic(Settings(0.5, 500))
z = mbs.GetObjectOutputBody(wheel, exu.OutputVariableType.Position)[2]
point = mbs.GetObjectOutput(contact, exu.OutputVariableType.Position)
exu.Print('(e) tilted wheel: z =', z, ', expected', zExpected, ', contact point', point)
checks += [abs(z - zExpected) < 1e-8, abs(point[1]) < 1e-8]
viewers.append((SC, mbs))

if not testIsActive:
    for (SCv, mbsv) in viewers:
        SCv.visualizationSettings.openGL.light0.shadow = 0.3
        SCv.visualizationSettings.nodes.show = False
        SCv.visualizationSettings.contact.show.forces = True
        mbsv.SolutionViewer()

exu.Print('checks', checks)
u = float(sum(checks) + round(vB, 6))
exu.Print('solution of contactCircleCurveTest=', u)
exu.sys['testResult'] = u
