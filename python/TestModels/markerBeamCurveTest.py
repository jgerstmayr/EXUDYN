#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  MarkerBeamCurve, the C2 curve along a chain of ANCF cables, and ObjectJointCurve on it:
#           (a) a cable of 8 elements deformed to a sine: the curve, its first and second derivative are continuous at
#               the element boundaries, the curve passes the nodes within O(h^4), and the Jacobians times the nodal
#               velocities give the velocity, the angular velocity of the frame and the derivative of the velocity by s;
#           (b) a mass point slides on a flexible cantilever cable under gravity, with ObjectJointCurve on the curve and
#               with ObjectJointSliding on the elements: the two agree to the difference of the curves (B-spline and
#               the Hermite curve of the elements);
#           (c) a closed ring of 12 cables with all coordinates fixed, a mass point running around it more than once
#               without gravity: its speed and its distance to the centre are kept, the segments are switched
#               cyclically.
#           The result is the number of passed checks plus the tip deflection of (b) in mm.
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
from exudyn import cMath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

checks = []
g = 9.81

def Cable(mbs, points, slopes, length, closed=False, EI=1., EA=1e4, rhoA=1.):
    nodes = [mbs.AddNode(NodePointSlope1(referenceCoordinates=list(p) + list(t))) for (p, t) in zip(points, slopes)]
    n = len(nodes) if closed else len(nodes) - 1
    elements = [mbs.AddObject(ObjectANCFCable(nodeNumbers=[nodes[i], nodes[(i+1) % len(nodes)]], physicsLength=length,
                                              physicsMassPerLength=rhoA, physicsBendingStiffness=EI, physicsAxialStiffness=EA,
                                              visualization=VObjectANCFCable(radius=0.02)))
                for i in range(n)]
    return nodes, elements

def FixCoordinates(mbs, node, coordinates):
    mFixed = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for k in coordinates:
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mFixed, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=k))],
                                           visualization=VCoordinateConstraint(show=False)))

#(a) a sine of amplitude 0.1 over the length 2, as initial displacements of a straight cable
SC = exu.SystemContainer()
mbs = SC.AddSystem()
nElements, L = 8, 2.
h = L/nElements
xs = [i*h for i in range(nElements + 1)]
nodes, elements = Cable(mbs, [[x, 0, 0] for x in xs], [[1, 0, 0]]*(nElements + 1), h)
k = np.pi/L
for (node, x) in zip(nodes, xs):
    mbs.SetNodeParameter(node, 'initialCoordinates', [0, 0.1*cMath.sin(k*x), 0, 0, 0.1*k*cMath.cos(k*x), 0])
    mbs.SetNodeParameter(node, 'initialVelocities', [0.3*x, -0.2*x*x, 0.1, 0.05*x, 0.2, -0.1*x])
mCurve = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=elements, director=[0, 0, 1]))
mbs.Assemble()
jumps, nodeError = 0., 0.
for i in range(1, nElements):
    left = mbs.GetMarkerCurveOutput(mCurve, s=i*h, segment=i-1)['position']
    right = mbs.GetMarkerCurveOutput(mCurve, s=i*h, segment=i)['position']
    jumps = max(jumps, np.max(np.abs(left[0:3] - right[0:3])))
for (i, x) in enumerate(xs):
    p = mbs.GetMarkerCurveOutput(mCurve, s=x)['position'][0]
    nodeError = max(nodeError, cMath.norm(p - mbs.GetNodeOutput(nodes[i], exu.OutputVariableType.Position)))
qt = mbs.systemData.GetODE2Coordinates_t()
jacobianError = 0.
for s in [0.1, 0.77, 1.25, 1.9]:
    curve = mbs.GetMarkerCurveOutput(mCurve, s=s, jacobians=True)
    v = qt[curve['coordinates']]
    ds = 1e-6
    vPlus = mbs.GetMarkerCurveOutput(mCurve, s=s+ds, segment=curve['segment'])['velocity']
    vMinus = mbs.GetMarkerCurveOutput(mCurve, s=s-ds, segment=curve['segment'])['velocity']
    jacobianError = max(jacobianError, cMath.norm(curve['positionJacobian'] @ v - curve['velocity']),
                        cMath.norm(curve['rotationJacobian'] @ v - curve['angularVelocity']),
                        cMath.norm(curve['positionJacobian_s'] @ v - (vPlus - vMinus)/(2*ds))/1e3)
exu.Print('(a) jumps of r, r\', r\'\' at the element boundaries', jumps, ', at the nodes', nodeError, ', Jacobians', jacobianError)
checks += [jumps < 1e-12, nodeError < 2e-4, jacobianError < 1e-8]

#(b) a mass point on a flexible cantilever, with the curve joint and with the sliding joint
def Cantilever(useSlidingJoint):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nElements, L = 10, 2.
    h = L/nElements
    mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[1, -0.6, 0], normal=[0, 1, 0], size=3)])
    nodes, elements = Cable(mbs, [[i*h, 0, 0] for i in range(nElements + 1)], [[1, 0, 0]]*(nElements + 1), h, EI=50, EA=1e5, rhoA=2)
    FixCoordinates(mbs, nodes[0], range(6))
    for node in nodes[1:]: #a cable in the x-y plane
        FixCoordinates(mbs, node, [2, 5])
    mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[-1])), loadVector=[0, -5, 0]))
    mass = mbs.CreateMassPoint(referencePosition=[0.1, 0, 0], initialVelocity=[2, 0, 0], mass=0.5, gravity=[0, -g, 0],
                               graphicsDataList=[graphics.Sphere(radius=0.04, color=graphics.color.red)])
    mMass = mbs.AddMarker(MarkerBodyPosition(bodyNumber=mass))
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=2, initialCoordinates=[0, 0.1]))
    if useSlidingJoint:
        cableMarkers = [mbs.AddMarker(MarkerBodyBeamShape(bodyNumber=e)) for e in elements]
        joint = mbs.AddObject(ObjectJointSliding(markerNumbers=[mMass, cableMarkers[0]], slidingMarkerNumbers=cableMarkers,
                                                 slidingMarkerOffsets=[h*i for i in range(nElements)], nodeNumber=nData,
                                                 constrainRotations=[0, 0, 0]))
    else:
        mCurve = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=elements))
        joint = mbs.AddObject(ObjectJointCurve(markerNumbers=[mMass, mCurve], nodeNumber=nData))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.endTime = 0.6
    settings.timeIntegration.numberOfSteps = 600
    settings.timeIntegration.generalizedAlpha.spectralRadius = 0.8
    settings.timeIntegration.generalizedAlpha.checkInitialConstraints = False
    settings.solutionSettings.writeSolutionToFile = not testIsActive
    settings.solutionSettings.solutionWritePeriod = 0.005
    mbs.SolveDynamic(settings)
    return (SC, mbs, mbs.GetObjectOutputBody(mass, exu.OutputVariableType.Position),
            mbs.GetObjectOutput(joint, exu.OutputVariableType.SlidingCoordinate),
            -mbs.GetNodeOutput(nodes[-1], exu.OutputVariableType.Displacement)[1])

SCb, mbsB, pCurve, sCurve, tipCurve = Cantilever(False)
_, _, pSliding, sSliding, tipSliding = Cantilever(True)
exu.Print('(b) curve joint', pCurve, sCurve, tipCurve, ', sliding joint', pSliding, sSliding, tipSliding)
checks += [cMath.norm(pCurve - pSliding) < 2e-3, abs(sCurve - sSliding) < 2e-3, abs(tipCurve - tipSliding) < 2e-3, sCurve > 1.]

#(c) a closed ring of radius 1 of 12 cables, fixed; a mass point runs around it
SC = exu.SystemContainer()
mbs = SC.AddSystem()
nElements, R = 12, 1.
angles = [2*np.pi*i/nElements for i in range(nElements)]
h = R*2*np.pi/nElements
nodes, elements = Cable(mbs, [[R*cMath.cos(a), R*cMath.sin(a), 0] for a in angles], [[-cMath.sin(a), cMath.cos(a), 0] for a in angles], h, closed=True)
for node in nodes:
    FixCoordinates(mbs, node, range(6))
mRing = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=elements, closed=True, director=[0, 0, 1]))
v0 = 4.
mbs.Assemble() #the start on the curve, which passes the nodes within O(h^4)
start = mbs.GetMarkerCurveOutput(mRing, s=0)['position']
mass = mbs.CreateMassPoint(referencePosition=start[0], initialVelocity=v0*start[1]/cMath.norm(start[1]), mass=1, gravity=[0, 0, 0],
                           graphicsDataList=[graphics.Sphere(radius=0.05, color=graphics.color.red)])
nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=2, initialCoordinates=[0, 0]))
joint = mbs.AddObject(ObjectJointCurve(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=mass)), mRing], nodeNumber=nData))
mbs.Assemble()
settings = exu.SimulationSettings()
settings.timeIntegration.verboseMode = 0
settings.timeIntegration.endTime = 2.
settings.timeIntegration.numberOfSteps = 2000
settings.timeIntegration.generalizedAlpha.spectralRadius = 0.95
settings.solutionSettings.writeSolutionToFile = not testIsActive
settings.solutionSettings.solutionWritePeriod = 0.01
mbs.SolveDynamic(settings)
s = mbs.GetObjectOutput(joint, exu.OutputVariableType.SlidingCoordinate)
v = mbs.GetObjectOutputBody(mass, exu.OutputVariableType.Velocity)
p = mbs.GetObjectOutputBody(mass, exu.OutputVariableType.Position)
segment = mbs.GetNodeOutput(nData, exu.OutputVariableType.Coordinates)[0]
exu.Print('(c) s =', s, ', turns', s/(2*np.pi*R), ', speed', cMath.norm(v), ', radius', cMath.norm(p), ', segment', segment)
checks += [s > 2*np.pi*R, abs(cMath.norm(v) - v0) < 1e-4*v0, abs(cMath.norm(p) - R) < 3e-3, segment == int(((s % (2*np.pi*R))/h))]
SCc, mbsC = SC, mbs

if not testIsActive:
    for (SCv, mbsv) in [(SCb, mbsB), (SCc, mbsC)]:
        SCv.visualizationSettings.markers.show = True
        SCv.visualizationSettings.openGL.light0.shadow = 0.3
        SCv.visualizationSettings.nodes.show = False
        mbsv.SolutionViewer()

u = float(sum(checks) + round(tipCurve*1e3, 6))
exu.Print('checks', checks)
exu.Print('solution of markerBeamCurveTest=', u)
exu.sys['testResult'] = u
