#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectContactSphereCurve: spheres against tubes, curve markers with a radius:
#           (a) a ball at rest on a tube along a rigid circular arc: the height against the tube radius, the sphere
#               radius and the penetration m g/k, the closest point at the top of the arc;
#           (b) a ball sliding without friction down two inclined parallel rails, tubes of three straight segments
#               each, through the segments: the travel against g sin(alpha) t^2/2;
#           (c) the same ball rolling with friction: the travel against the rolling ball on two rails,
#               a = g sin(alpha)/(1 + I/(m rho^2)) with the rolling radius rho, the distance of the center from the
#               line of the contact points;
#           (d) a ball resting on a clamped ANCF cable, a flexible tube (MarkerBeamCurve), held between nodes: the
#               deflection of the cable under the ball against the clamped beam under a point load.
#           The result is the number of passed checks plus the travel of (b) in m.
#
# Author:   Johannes Gerstmayr
# Date:     2026-11-23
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
solutionFiles = [] #each simulation its own solution file, for the SolutionViewer of its system

def Settings(endTime, steps):
    settings = exu.SimulationSettings()
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.endTime = endTime
    settings.timeIntegration.numberOfSteps = steps
    settings.solution.file.write = not testIsActive
    settings.solution.file.writePeriod = endTime/200
    solutionFiles.append('solution/contactSphereCurveTest' + str(len(solutionFiles)) + '.txt')
    settings.solution.file.name = solutionFiles[-1]
    return settings

def Contact(mbs, mSphere, mCurve, s0, **kwargs):
    """a contact of the sphere marker with the curve marker, its closest point started at s0"""
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=5, initialCoordinates=[-1, s0, 0, 0, 0]))
    return mbs.AddObject(ObjectContactSphereCurve(markerNumbers=[mSphere, mCurve], nodeNumber=nData, **kwargs))

#(a) a ball of 1 kg at rest on a tube along a half circle of radius 1 in the x-y plane, from the closest point
#    parameter 1.2 (the top of the arc at pi/2)
SC = exu.SystemContainer()
mbs = SC.AddSystem()
ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0.5, -0.1], size=3)])
arc = curves.CurveMatrix([curves.ArcSegment(start=[1, 0, 0], tangent=[0, 1, 0], normal=[-1, 0, 0], radius=1, angle=np.pi)])
mArc = mbs.AddMarker(MarkerRigidCurve(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground)), segments=arc))
rS, rT, k, mBall = 0.1, 0.05, 1e5, 1.
ball = mbs.CreateMassPoint(referencePosition=[0, 1, rS + rT], mass=mBall, gravity=[0, 0, -g],
                           graphicsDataList=[graphics.Sphere(radius=rS, color=graphics.color.red, nTiles=16)])
contactA = Contact(mbs, mbs.AddMarker(MarkerBodyPosition(bodyNumber=ball)), mArc, 1.2, sphereRadius=rS, curveRadius=rT,
                   contactStiffness=k, contactDamping=200)
mbs.Assemble()
mbs.SolveDynamic(Settings(1., 1000))
zA = mbs.GetObjectOutputBody(ball, exu.OutputVariableType.Position)[2]
sA = mbs.GetObjectOutput(contactA, exu.OutputVariableType.SlidingCoordinate)
exu.Print('(a) the ball at rest: z =', zA, ', expected', rS + rT - mBall*g/k, ', closest point s =', sA)
checks += [abs(zA - (rS + rT - mBall*g/k)) < 1e-6, abs(sA - 0.5*np.pi) < 1e-8]
SCa, mbsA = SC, mbs

#(b), (c) a ball of radius 0.1 on two rails of radius 0.02, 0.12 apart, inclined by alpha, each of three straight
#    segments of length 1; without and with friction
alpha, rS, rT, b = 0.2, 0.1, 0.02, 0.06
direction = np.array([cMath.cos(alpha), 0, -cMath.sin(alpha)])
up = np.array([cMath.sin(alpha), 0, cMath.cos(alpha)])
h = cMath.sqrt((rS + rT)**2 - b**2) #the height of the center above the plane of the rail axes
def Rails(friction):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[1.5, 0, -0.9], size=4)])
    mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground))
    inertia = InertiaSphere(mass=1, radius=rS)
    ball = mbs.CreateRigidBody(inertia=inertia, referencePosition=0.2*direction + h*up, gravity=[0, 0, -g],
                               graphicsDataList=[graphics.Sphere(radius=rS, color=graphics.color.red, nTiles=16),
                                                 graphics.Brick(size=[0.05, 2*rS, 0.05], color=graphics.color.grey)])
    mBall = mbs.AddMarker(MarkerBodyRigid(bodyNumber=ball))
    contacts = []
    for side in [-1, 1]:
        offset = np.array([0, side*b, 0])
        rail = curves.CurveMatrix([curves.LineSegment(offset + i*direction, offset + (i + 1)*direction, normal=up) for i in range(3)])
        mRail = mbs.AddMarker(MarkerRigidCurve(markerNumber=mGround, segments=rail))
        contacts.append(Contact(mbs, mBall, mRail, 0.2, sphereRadius=rS, curveRadius=rT, contactStiffness=1e6, contactDamping=1e3,
                                dynamicFriction=0.8 if friction else 0, frictionProportionalZone=1e-4))
    mbs.Assemble()
    tEnd = 1.
    mbs.SolveDynamic(Settings(tEnd, 2000))
    travel = mbs.GetObjectOutputBody(ball, exu.OutputVariableType.Position) @ direction - 0.2
    s = mbs.GetObjectOutput(contacts[0], exu.OutputVariableType.SlidingCoordinate)
    return SC, mbs, travel, s, tEnd

SCb, mbsB, travelB, sB, tEnd = Rails(False)
travelBexact = 0.5*g*cMath.sin(alpha)*tEnd**2
exu.Print('(b) frictionless on the rails: travel', travelB, ', exact', travelBexact, ', closest point s', sB)
checks += [abs(travelB - travelBexact) < 1e-3*travelBexact, abs(sB - 0.2 - travelB) < 1e-6]

rho = rS*h/(rS + rT) #the distance of the center from the line through the contact points
SCc, mbsC, travelC, sC, tEnd = Rails(True)
travelCexact = 0.5*g*cMath.sin(alpha)/(1 + 0.4*rS**2/rho**2)*tEnd**2
exu.Print('(c) rolling on the rails: travel', travelC, ', exact', travelCexact)
checks += [abs(travelC - travelCexact) < 2e-3*travelCexact]

#(d) a ball of 0.5 kg resting on an ANCF cable of length 1, clamped at both ends, held at x = 0.37, between nodes
SC = exu.SystemContainer()
mbs = SC.AddSystem()
mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0.5, 0, -0.3], size=2)])
nElements, L, EI, rS, rT, mD = 16, 1., 2., 0.05, 0.01, 0.5
hE = L/nElements
nodes = [mbs.AddNode(NodePointSlope1(referenceCoordinates=[i*hE, 0, 0, 1, 0, 0])) for i in range(nElements + 1)]
elements = [mbs.AddObject(ObjectANCFCable(nodeNumbers=[nodes[i], nodes[i + 1]], length=hE, massPerLength=0.1, bendingStiffness=EI,
                                          axialStiffness=1e5, bendingDamping=0.02, visualization=VObjectANCFCable(radius=rT)))
            for i in range(nElements)]
mFixed = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
#clamped; the right end free along the axis, as the beam without the tension of its deflection
for (node, coordinates) in [(nodes[0], range(6)), (nodes[-1], [1, 2, 4, 5])] + [(n, [1, 4]) for n in nodes[1:-1]]:
    for c in coordinates:
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mFixed, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=c))],
                                           visualization=VCoordinateConstraint(show=False)))
mCable = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=elements, director=[0, 1, 0]))
xD = 0.37
ballD = mbs.CreateMassPoint(referencePosition=[xD, 0, rS + rT], mass=mD, gravity=[0, 0, -g],
                            graphicsDataList=[graphics.Sphere(radius=rS, color=graphics.color.red, nTiles=16)])
nodeD = mbs.GetObjectParameter(ballD, 'nodeNumber')
for c in [0, 1]: #the ball held at x = xD: frictionless, it would slide to the middle of the sagging cable
    mbs.AddObject(CoordinateConstraint(markerNumbers=[mFixed, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodeD, coordinate=c))],
                                       visualization=VCoordinateConstraint(show=False)))
contactD = Contact(mbs, mbs.AddMarker(MarkerBodyPosition(bodyNumber=ballD)), mCable, xD, sphereRadius=rS, curveRadius=rT,
                   contactStiffness=1e6, contactDamping=200)
mbs.Assemble()
mbs.SolveDynamic(Settings(2., 2000))
F, a_, b_ = mD*g, xD, L - xD
deflectionExact = F*a_**3*b_**3/(3*EI*L**3) #a clamped-clamped beam under a point load, at the load
cableD = mbs.GetMarkerCurveOutput(mCable, s=xD)['position'][0][2]
zD = mbs.GetObjectOutputBody(ballD, exu.OutputVariableType.Position)[2]
gapD = mbs.GetObjectOutput(contactD, exu.OutputVariableType.Distance)
exu.Print('(d) the cable under the ball: deflection', -cableD, ', clamped beam', deflectionExact, ', the ball at', zD, ', gap', gapD)
checks += [abs(-cableD - deflectionExact) < 0.01*deflectionExact, abs(gapD + F/1e6) < 1e-7]
SCd, mbsD = SC, mbs

if not testIsActive:
    for (SCv, mbsv) in [(SCa, mbsA), (SCb, mbsB), (SCc, mbsC), (SCd, mbsD)]:
        SCv.visualizationSettings.openGL.light0.shadow = 0.3
        SCv.visualizationSettings.nodes.show = False
        mbsv.SolutionViewer()

u = float(sum(checks) + round(travelB, 6))
exu.Print('checks', checks)
exu.Print('solution of contactSphereCurveTest=', u)
exu.sys['testResult'] = u
