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
#               cyclically;
#           (d) elements of different length, the cable deformed to a cubic polynomial with its slopes: the curve is the
#               cubic up to the ends of the open chain (the knots at the nodes, the end elements continued);
#           (e) the ring of (c) with the exact circle as reference curve: the mass point stays on the circle;
#           (f) a rigid body with all rotations locked slides on a flexible cantilever: the analytical Jacobian of the
#               algebraic equations, with the change of the curvature by the deformation, against central differences,
#               and the constraints kept in the motion.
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
import exudyn.curves as curves
from exudyn import cMath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)
solutionFiles = [] #each simulation its own solution file, for the SolutionViewer of its system
def SolutionFile():
    solutionFiles.append('solution/markerBeamCurveTest' + str(len(solutionFiles)) + '.txt')
    return solutionFiles[-1]

checks = []
g = 9.81

def Cable(mbs, points, slopes, length, closed=False, EI=1., EA=1e4, rhoA=1.):
    nodes = [mbs.AddNode(NodePointSlope1(referenceCoordinates=list(p) + list(t))) for (p, t) in zip(points, slopes)]
    n = len(nodes) if closed else len(nodes) - 1
    elements = [mbs.AddObject(ObjectANCFCable(nodeNumbers=[nodes[i], nodes[(i+1) % len(nodes)]], length=length,
                                              massPerLength=rhoA, bendingStiffness=EI, axialStiffness=EA,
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
    settings.solution.file.write = not testIsActive
    settings.solution.file.writePeriod = 0.005
    settings.solution.file.name = SolutionFile()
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
settings.solution.file.write = not testIsActive
settings.solution.file.writePeriod = 0.01
settings.solution.file.name = SolutionFile()
mbs.SolveDynamic(settings)
s = mbs.GetObjectOutput(joint, exu.OutputVariableType.SlidingCoordinate)
v = mbs.GetObjectOutputBody(mass, exu.OutputVariableType.Velocity)
p = mbs.GetObjectOutputBody(mass, exu.OutputVariableType.Position)
segment = mbs.GetNodeOutput(nData, exu.OutputVariableType.Coordinates)[0]
exu.Print('(c) s =', s, ', turns', s/(2*np.pi*R), ', speed', cMath.norm(v), ', radius', cMath.norm(p), ', segment', segment)
checks += [s > 2*np.pi*R, abs(cMath.norm(v) - v0) < 1e-4*v0, abs(cMath.norm(p) - R) < 3e-3, segment == int(((s % (2*np.pi*R))/h))]
SCc, mbsC = SC, mbs

#(d) elements of different length, the cable deformed to a cubic polynomial with its slopes: the curve is the cubic,
#    up to the ends of the open chain
SC = exu.SystemContainer()
mbs = SC.AddSystem()
lengths = [0.3, 0.55, 0.4, 0.25, 0.6, 0.35]
xs = [sum(lengths[:i]) for i in range(len(lengths) + 1)]
def Cubic(x):
    return np.array([x, 0.2*x - 0.15*x**2 + 0.05*x**3, -0.1*x**2 + 0.08*x**3])
def Cubic_x(x):
    return np.array([1, 0.2 - 0.3*x + 0.15*x**2, -0.2*x + 0.24*x**2])
nodes = [mbs.AddNode(NodePointSlope1(referenceCoordinates=[x, 0, 0, 1, 0, 0])) for x in xs]
elements = [mbs.AddObject(ObjectANCFCable(nodeNumbers=[nodes[i], nodes[i+1]], length=lengths[i], massPerLength=1,
                                          bendingStiffness=1, axialStiffness=1e4)) for i in range(len(lengths))]
for (node, x) in zip(nodes, xs):
    mbs.SetNodeParameter(node, 'initialCoordinates', list(Cubic(x) - np.array([x, 0, 0])) + list(Cubic_x(x) - np.array([1, 0, 0])))
mCubic = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=elements))
mbs.Assemble()
cubicError = 0.
for i in range(len(lengths)):
    for u in np.linspace(0, 1, 5):
        s = xs[i] + u*lengths[i]
        p = mbs.GetMarkerCurveOutput(mCubic, s=s, segment=i)['position']
        cubicError = max(cubicError, cMath.norm(p[0] - Cubic(s)), cMath.norm(p[1] - Cubic_x(s)))
exu.Print('(d) unequal elements: |curve - cubic| =', cubicError)
checks += [cubicError < 1e-12]

#(e) the closed ring of (c) with its exact reference circle: the mass point stays on the circle
def Ring(withReference):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nodes, elements = Cable(mbs, [[R*cMath.cos(a), R*cMath.sin(a), 0] for a in angles], [[-cMath.sin(a), cMath.cos(a), 0] for a in angles], h, closed=True)
    for node in nodes:
        FixCoordinates(mbs, node, range(6))
    circle = curves.CurveMatrix([curves.ArcSegment([R, 0, 0], [0, 1, 0], [-1, 0, 0], R, np.pi),
                                 curves.ArcSegment([-R, 0, 0], [0, -1, 0], [1, 0, 0], R, np.pi)])
    mRing = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=elements, closed=True, director=[0, 0, 1],
                                          referenceSegments=circle if withReference else []))
    mass = mbs.CreateMassPoint(referencePosition=[R, 0, 0], initialVelocity=[0, v0, 0], mass=1, gravity=[0, 0, 0],
                               graphicsDataList=[graphics.Sphere(radius=0.05, color=graphics.color.red)])
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=2, initialCoordinates=[0, 0]))
    mbs.AddObject(ObjectJointCurve(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=mass)), mRing], nodeNumber=nData))
    mbs.Assemble()
    sensor = mbs.AddSensor(SensorBody(bodyNumber=mass, storeInternal=True, outputVariableType=exu.OutputVariableType.Position))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.endTime = 1.
    settings.timeIntegration.numberOfSteps = 1000
    settings.solution.file.write = False
    mbs.SolveDynamic(settings)
    radii = [cMath.norm(p) for p in mbs.GetSensorStoredData(sensor)[:, 1:4]]
    return max(abs(r - R) for r in radii)
radiusErrorReference = Ring(True)
exu.Print('(e) ring with the reference circle: |radius - R| <=', radiusErrorReference)
checks += [radiusErrorReference < 1e-10]

#(f) a rigid body with all rotations locked slides on a flexible cantilever: the analytical Jacobian of the algebraic
#    equations, with the change of the curvature by the deformation, against central differences, at a moving state
def CantileverBody(steps, tEnd):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nElements, L = 6, 1.5
    h = L/nElements
    nodes, elements = Cable(mbs, [[i*h, 0, 0] for i in range(nElements + 1)], [[1, 0, 0]]*(nElements + 1), h, EI=20, EA=1e5, rhoA=2)
    FixCoordinates(mbs, nodes[0], range(6))
    mCurve = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=elements, director=[0, 1, 0]))
    mbs.Assemble()
    start = mbs.GetMarkerCurveOutput(mCurve, s=0.3)
    body = mbs.CreateRigidBody(inertia=InertiaCuboid(density=500, sideLengths=[0.2, 0.08, 0.08]), referencePosition=start['position'][0],
                               referenceRotationMatrix=start['frame'], initialVelocity=[1.5, 0, 0], gravity=[0, -g, 0],
                               nodeType=exu.NodeType.RotationRxyz,
                               graphicsDataList=[graphics.Brick(size=[0.2, 0.08, 0.08], color=graphics.color.orange)])
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=2, initialCoordinates=[-1, 0.3]))
    joint = mbs.AddObject(ObjectJointCurve(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=body)), mCurve], nodeNumber=nData,
                                           constrainRotations=[1, 1, 1]))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.endTime = tEnd
    settings.timeIntegration.numberOfSteps = steps
    settings.timeIntegration.generalizedAlpha.spectralRadius = 0.8
    settings.timeIntegration.generalizedAlpha.checkInitialConstraints = False
    settings.solution.file.write = not testIsActive
    settings.solution.file.writePeriod = 0.005
    settings.solution.file.name = SolutionFile()
    mbs.SolveDynamic(settings)
    return SC, mbs, settings, joint, body

SCf, mbsF, settingsF, jointF, bodyF = CantileverBody(100, 0.1)
systemData = mbsF.systemData
for (Get, Set) in [(systemData.GetODE2Coordinates, systemData.SetODE2Coordinates), (systemData.GetODE2Coordinates_t, systemData.SetODE2Coordinates_t),
                   (systemData.GetAECoordinates, systemData.SetAECoordinates), (systemData.GetDataCoordinates, systemData.SetDataCoordinates)]:
    Set(Get(exu.ConfigurationType.Current), exu.ConfigurationType.Initial)
solver = exu.MainSolverImplicitSecondOrder()
solver.InitializeSolver(mbsF, settingsF)
systemData.SetAECoordinates(systemData.GetAECoordinates(exu.ConfigurationType.Initial)) #InitializeSolver sets them to zero
(nODE2, nAE) = (solver.GetODE2size(), solver.GetAEsize())
nSystem = nODE2 + solver.GetODE1size() + nAE
solver.SetSystemJacobian(np.zeros((nSystem, nSystem)))
solver.ComputeJacobianAE(mbsF, scalarFactor_ODE2=1., scalarFactor_ODE2_t=0., scalarFactor_ODE1=0.)
J = np.array(solver.GetSystemJacobian())
rows = list(systemData.GetObjectLTGAE(jointF))
analytical = np.hstack([J[nODE2:, :nODE2], J[nODE2:, nODE2:]])[np.array(rows) - 0, :]
q0 = np.array(systemData.GetODE2Coordinates())
z0 = np.array(systemData.GetAECoordinates())
def AlgebraicEquations(q, z):
    systemData.SetODE2Coordinates(q)
    systemData.SetAECoordinates(z)
    solver.ComputeAlgebraicEquations(mbsF)
    return np.array(solver.GetSystemResidual())[nODE2:][rows].copy()
eps = 1e-6
differences = np.zeros((len(rows), nODE2 + nAE))
for j in range(nODE2 + nAE):
    (dq, dz) = (np.zeros(nODE2), np.zeros(nAE))
    if j < nODE2: dq[j] = eps
    else: dz[j - nODE2] = eps
    differences[:, j] = (AlgebraicEquations(q0 + dq, z0 + dz) - AlgebraicEquations(q0 - dq, z0 - dz))/(2*eps)
AlgebraicEquations(q0, z0)
solver.FinalizeSolver(mbsF, settingsF)
jacobianErrorF = np.max(np.abs(analytical - differences))
exu.Print('(f) locked rotations on the beam curve: |Jacobian - central differences| =', jacobianErrorF, ', multipliers', z0[rows])
checks += [jacobianErrorF < 1e-6, np.max(np.abs(z0[rows][4:])) > 1e-3]
SCf, mbsF, settingsF, jointF, bodyF = CantileverBody(500, 0.5)
sF = mbsF.GetObjectOutput(jointF, exu.OutputVariableType.SlidingCoordinate)
driftF = np.max(np.abs(mbsF.GetObjectOutput(jointF, exu.OutputVariableType.ConstraintEquation)))
exu.Print('(f) after 0.5 s: s =', sF, ', drift', driftF, ', Newton iterations', mbsF.sys['dynamicSolver'].it.newtonStepsCount if 'dynamicSolver' in mbsF.sys else '')
checks += [driftF < 1e-7, sF > 0.6]

if not testIsActive:
    for (SCv, mbsv) in [(SCb, mbsB), (SCc, mbsC), (SCf, mbsF)]:
        SCv.visualizationSettings.markers.show = True
        SCv.visualizationSettings.openGL.light0.shadow = 0.3
        SCv.visualizationSettings.nodes.show = False
        mbsv.SolutionViewer()

u = float(sum(checks) + round(tipCurve*1e3, 6))
exu.Print('checks', checks)
exu.Print('solution of markerBeamCurveTest=', u)
exu.sys['testResult'] = u
