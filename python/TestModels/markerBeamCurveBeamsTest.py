#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  MarkerBeamCurve on ObjectANCFBeam with 2 and 3 nodes and on ObjectBeamGeometricallyExact:
#           (a) nodes on a half circle, the cross sections with their y-axis to the center: the curve lies on the
#               circle within O(h^4), the chords of 2-node elements within O(h^2), and as close as the parabolas
#               of 3-node elements, which converge as fast on the circle; its normal points to the center; with
#               sectionOffset the curve is the circle of the offset point;
#           (b) a bent and twisted state with velocities: the Jacobians times the velocities give the velocity and the
#               angular velocity of the frame, which agree with central differences of the position and the frame -
#               the frame turns with the twist of the cross sections;
#           (c) a rigid body with all rotations locked slides on a cantilever loaded by a tip torque and gravity: the
#               analytical Jacobian of the algebraic equations against central differences, the constraints kept in
#               the motion, the body twisted with the beam.
#           The result is the number of passed checks plus the sliding coordinate of (c) on the 3-node elements.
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
solutionFiles = [] #each simulation its own solution file, for the SolutionViewer of its system
def SolutionFile():
    solutionFiles.append('solution/markerBeamCurveBeamsTest' + str(len(solutionFiles)) + '.txt')
    return solutionFiles[-1]

checks = []
g = 9.81

def Section(EI=20., GA=1e4, EA=1e5, GJ=10., rhoA=2., inertia=2e-4):
    section = exu.BeamSection()
    section.stiffnessMatrix = np.diag([EA, GA, GA, GJ, EI, EI])
    section.massPerLength = rhoA
    section.inertia = inertia*np.diag([2, 1, 1])
    return section

def Chain(mbs, kind, points, frames, length, nodesPerElement=2, section=None):
    """a chain of beam elements through the points with the cross section frames [x, y, z] (3x3 matrices);
    kind 'ANCF' for ObjectANCFBeam, 'EP' or 'Rxyz' for ObjectBeamGeometricallyExact with these rigid-body nodes"""
    section = Section() if section is None else section
    nodes = []
    for (p, A) in zip(points, frames):
        A = np.array(A)
        if kind == 'ANCF':
            nodes.append(mbs.AddNode(NodePointSlope23(referenceCoordinates=list(p) + list(A[:, 1]) + list(A[:, 2]))))
        elif kind == 'EP':
            nodes.append(mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=list(p) + list(RotationMatrix2EulerParameters(A)))))
        else:
            nodes.append(mbs.AddNode(NodeRigidBodyRxyz(referenceCoordinates=list(p) + list(RotationMatrix2RotXYZ(A)))))
    sectionGeometry = exu.BeamSectionGeometry()
    points2D = exu.Vector2DList()
    for p in [[-0.02, -0.02], [0.02, -0.02], [0.02, 0.02], [-0.02, 0.02]]:
        points2D.Append(p)
    sectionGeometry.polygonalPoints = points2D
    elements = []
    for k in range((len(points) - 1)//(nodesPerElement - 1)):
        nodeNumbers = nodes[k*(nodesPerElement - 1):k*(nodesPerElement - 1) + nodesPerElement]
        if kind == 'ANCF':
            elements.append(mbs.AddObject(ObjectANCFBeam(nodeNumbers=nodeNumbers, length=length, sectionData=section,
                                                         visualization=VObjectANCFBeam(sectionGeometry=sectionGeometry))))
        else:
            elements.append(mbs.AddObject(ObjectBeamGeometricallyExact(nodeNumbers=nodeNumbers, length=length, sectionData=section,
                                                                       visualization=VObjectBeamGeometricallyExact(sectionGeometry=sectionGeometry))))
    return nodes, elements

def FixCoordinates(mbs, node, coordinates):
    mFixed = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for k in coordinates:
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mFixed, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=k))],
                                           visualization=VCoordinateConstraint(show=False)))

#(a) the nodes on a half circle of radius R, the y-axis of the cross sections to the center, z normal to the plane
R = 1.
offset = [0.05, 0.02]
def Arc(kind, nodesPerElement, nElements):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nNodes = nElements*(nodesPerElement - 1) + 1
    phis = np.linspace(0, np.pi, nNodes)
    points = [[R*cMath.cos(phi), R*cMath.sin(phi), 0] for phi in phis]
    frames = [np.array([[-cMath.sin(phi), -cMath.cos(phi), 0], [cMath.cos(phi), -cMath.sin(phi), 0], [0, 0, 1]]) for phi in phis]
    nodes, elements = Chain(mbs, kind, points, frames, R*np.pi/nElements, nodesPerElement)
    mCurve = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=elements))
    mOffset = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=elements, sectionOffset=offset))
    mbs.Assemble()
    curveError, normalError, offsetError, axisError = 0., 0., 0., 0.
    for s in np.linspace(0, R*np.pi, 97):
        phi = s/R
        exact = np.array([R*cMath.cos(phi), R*cMath.sin(phi), 0])
        inward = -exact/R
        curve = mbs.GetMarkerCurveOutput(mCurve, s=s)
        curveError = max(curveError, cMath.norm(curve['position'][0] - exact))
        normalError = max(normalError, cMath.norm(curve['frame'][:, 1] - inward))
        pOffset = mbs.GetMarkerCurveOutput(mOffset, s=s)['position'][0]
        offsetError = max(offsetError, cMath.norm(pOffset - (exact + offset[0]*inward + np.array([0, 0, offset[1]]))))
    if kind == 'ANCF': #the axis of the elements, between their nodes
        hElement = R*np.pi/nElements
        for element in elements:
            for x in np.linspace(-0.5*hElement, 0.5*hElement, 9):
                p = mbs.GetObjectOutputBody(element, exu.OutputVariableType.Position, localPosition=[x, 0, 0])
                axisError = max(axisError, abs(cMath.norm(p) - R))
    return curveError, normalError, offsetError, axisError

for (kind, nodesPerElement) in [('ANCF', 2), ('ANCF', 3), ('EP', 2)]:
    errors = [Arc(kind, nodesPerElement, nNodes//(nodesPerElement - 1)) for nNodes in [8, 16]]
    order = cMath.log(errors[0][0]/errors[1][0])/cMath.log(2.)
    orderNormal = cMath.log(errors[0][1]/errors[1][1])/cMath.log(2.)
    exu.Print('(a)', kind, nodesPerElement, 'nodes per element: curve error', errors[0][0], errors[1][0], '(order', order,
              '), normal', errors[0][1], errors[1][1], '(order', orderNormal, '), offset point', errors[1][2],
              ', axis of the elements', errors[0][3], errors[1][3])
    checks += [errors[1][0] < 1e-4, order > 3.5, errors[1][1] < 3e-3, orderNormal > 2.5, errors[1][2] < 1e-4]
    if (kind, nodesPerElement) == ('ANCF', 2): checks += [errors[1][0] < 0.02*errors[1][3]]

#(b) a bent and twisted state with velocities: the Jacobians and the angular velocity against central differences
def RandomState(kind, nodesPerElement):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nElements = 6//(nodesPerElement - 1)
    nNodes = nElements*(nodesPerElement - 1) + 1
    xs = np.linspace(0, 1.2, nNodes)
    #a helix-like axis, the cross section twisted by 1.5 rad over the length
    points = [[x, 0.1*cMath.sin(2*x), 0.05*x*x] for x in xs]
    frames = [RotationMatrixZ(0.2*cMath.cos(2*x)) @ RotationMatrixX(1.25*x) for x in xs]
    nodes, elements = Chain(mbs, kind, points, frames, 1.2/nElements, nodesPerElement)
    mCurve = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=elements, sectionOffset=[0.03, -0.02]))
    mbs.Assemble()
    rng = np.random.default_rng(1)
    v = rng.uniform(-1, 1, mbs.systemData.ODE2Size())
    q0 = np.array(mbs.systemData.GetODE2Coordinates())
    mbs.systemData.SetODE2Coordinates_t(v)
    errorJacobians, errorDifferences, twistRate = 0., 0., 0.
    dt = 1e-6
    for s in [0.05, 0.37, 0.61, 1.17]:
        curve = mbs.GetMarkerCurveOutput(mCurve, s=s, jacobians=True)
        vLocal = v[curve['coordinates']]
        errorJacobians = max(errorJacobians, cMath.norm(curve['positionJacobian'] @ vLocal - curve['velocity']),
                             cMath.norm(curve['rotationJacobian'] @ vLocal - curve['angularVelocity']))
        states = []
        for sign in [1, -1]:
            mbs.systemData.SetODE2Coordinates(q0 + sign*dt*v)
            states.append(mbs.GetMarkerCurveOutput(mCurve, s=s))
        mbs.systemData.SetODE2Coordinates(q0)
        velocity = (states[0]['position'][0] - states[1]['position'][0])/(2*dt)
        W = (states[0]['frame'] - states[1]['frame'])/(2*dt) @ curve['frame'].T
        omega = np.array([W[2, 1], W[0, 2], W[1, 0]])
        errorDifferences = max(errorDifferences, cMath.norm(velocity - curve['velocity']), cMath.norm(omega - curve['angularVelocity']))
        twistRate = max(twistRate, abs(curve['curvature'] @ curve['frame'][:, 0]))
    return errorJacobians, errorDifferences, twistRate

for (kind, nodesPerElement) in [('ANCF', 2), ('ANCF', 3), ('Rxyz', 2)]:
    errorJacobians, errorDifferences, twistRate = RandomState(kind, nodesPerElement)
    exu.Print('(b)', kind, nodesPerElement, 'nodes per element: |Jacobians v - velocities|', errorJacobians,
              ', |velocities - central differences|', errorDifferences, ', twist of the frame', twistRate)
    checks += [errorJacobians < 1e-12, errorDifferences < 1e-6, twistRate > 1.]

#(c) a rigid body with all rotations locked slides on a cantilever under a tip torque and gravity: the Jacobian of the
#    algebraic equations against central differences at a moving state, then the motion
def CantileverBody(kind, nodesPerElement, steps, tEnd):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nElements = 6//(nodesPerElement - 1)
    nNodes = nElements*(nodesPerElement - 1) + 1
    L = 1.5
    nodes, elements = Chain(mbs, kind, [[x, 0, 0] for x in np.linspace(0, L, nNodes)], [np.eye(3)]*nNodes, L/nElements, nodesPerElement)
    FixCoordinates(mbs, nodes[0], range(mbs.systemData.GetNodeODE2Indices(nodes[0]).__len__()) if False else
                   range(len(mbs.GetNodeOutput(nodes[0], exu.OutputVariableType.Coordinates, exu.ConfigurationType.Reference))))
    mbs.AddLoad(LoadTorqueVector(markerNumber=mbs.AddMarker(MarkerNodeRigid(nodeNumber=nodes[-1])) if kind != 'ANCF' else
                                 mbs.AddMarker(MarkerBodyRigid(bodyNumber=elements[-1], localPosition=[0.5*L/nElements, 0, 0])),
                                 loadVector=[2., 0, 0]))
    mCurve = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=elements))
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
    return SC, mbs, settings, joint, body, elements

def JacobianError(mbs, settings, joint):
    systemData = mbs.systemData
    for (Get, Set) in [(systemData.GetODE2Coordinates, systemData.SetODE2Coordinates), (systemData.GetODE2Coordinates_t, systemData.SetODE2Coordinates_t),
                       (systemData.GetAECoordinates, systemData.SetAECoordinates), (systemData.GetDataCoordinates, systemData.SetDataCoordinates)]:
        Set(Get(exu.ConfigurationType.Current), exu.ConfigurationType.Initial)
    solver = exu.MainSolverImplicitSecondOrder()
    solver.InitializeSolver(mbs, settings)
    systemData.SetAECoordinates(systemData.GetAECoordinates(exu.ConfigurationType.Initial)) #InitializeSolver sets them to zero
    (nODE2, nAE) = (solver.GetODE2size(), solver.GetAEsize())
    nSystem = nODE2 + solver.GetODE1size() + nAE
    solver.SetSystemJacobian(np.zeros((nSystem, nSystem)))
    solver.ComputeJacobianAE(mbs, scalarFactor_ODE2=1., scalarFactor_ODE2_t=0., scalarFactor_ODE1=0.)
    J = np.array(solver.GetSystemJacobian())
    rows = list(systemData.GetObjectLTGAE(joint))
    analytical = np.hstack([J[nODE2:, :nODE2], J[nODE2:, nODE2:]])[np.array(rows), :]
    q0 = np.array(systemData.GetODE2Coordinates())
    z0 = np.array(systemData.GetAECoordinates())
    def AlgebraicEquations(q, z):
        systemData.SetODE2Coordinates(q)
        systemData.SetAECoordinates(z)
        solver.ComputeAlgebraicEquations(mbs)
        return np.array(solver.GetSystemResidual())[nODE2:][rows].copy()
    eps = 1e-6
    differences = np.zeros((len(rows), nODE2 + nAE))
    for j in range(nODE2 + nAE):
        (dq, dz) = (np.zeros(nODE2), np.zeros(nAE))
        if j < nODE2: dq[j] = eps
        else: dz[j - nODE2] = eps
        differences[:, j] = (AlgebraicEquations(q0 + dq, z0 + dz) - AlgebraicEquations(q0 - dq, z0 - dz))/(2*eps)
    AlgebraicEquations(q0, z0)
    solver.FinalizeSolver(mbs, settings)
    return np.max(np.abs(analytical - differences)), np.max(np.abs(z0[rows][4:]))

viewers = []
sliding = {}
for (kind, nodesPerElement) in [('ANCF', 2), ('ANCF', 3), ('Rxyz', 2)]:
    SCc, mbsC, settingsC, jointC, bodyC, elementsC = CantileverBody(kind, nodesPerElement, 100, 0.1)
    jacobianError, multipliers = JacobianError(mbsC, settingsC, jointC)
    SCc, mbsC, settingsC, jointC, bodyC, elementsC = CantileverBody(kind, nodesPerElement, 400, 0.4)
    s = mbsC.GetObjectOutput(jointC, exu.OutputVariableType.SlidingCoordinate)
    drift = np.max(np.abs(mbsC.GetObjectOutput(jointC, exu.OutputVariableType.ConstraintEquation)))
    #the body turns with the cross section of the beam: its rotation about the axis
    twist = RotationMatrix2RotXYZ(mbsC.GetObjectOutputBody(bodyC, exu.OutputVariableType.RotationMatrix, localPosition=[0, 0, 0]).reshape(3, 3))[0]
    exu.Print('(c)', kind, nodesPerElement, 'nodes per element: |Jacobian - central differences|', jacobianError, ', after 0.4 s: s =', s,
              ', drift', drift, ', twist of the body', twist)
    checks += [jacobianError < 1e-6, multipliers > 1e-4, drift < 1e-7, s > 0.6, abs(twist) > 0.01]
    sliding[(kind, nodesPerElement)] = s
    viewers.append((SCc, mbsC))
exu.Print('(c) the sliding coordinates', sliding)
checks += [abs(sliding[('ANCF', 3)] - sliding[('Rxyz', 2)]) < 0.02]

if not testIsActive:
    for (SCv, mbsv) in viewers:
        SCv.visualizationSettings.markers.show = True
        SCv.visualizationSettings.openGL.light0.shadow = 0.3
        SCv.visualizationSettings.nodes.show = False
        mbsv.SolutionViewer()

u = float(sum(checks) + round(sliding[('ANCF', 3)], 6))
exu.Print('checks', checks)
exu.Print('solution of markerBeamCurveBeamsTest=', u)
exu.sys['testResult'] = u
