#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectJointSliding with locked rotations (#2315, #2316, #2317): a rigid body slides along a sagging beam of
#           4 m, pushed by a force and loaded by a torque. On an ANCF cable, constrainRotations=[0,1,1] keeps the
#           x-axis of the body parallel to the slope of the cable, and the body turns freely about that axis; with
#           [0,0,0] the torque turns it away from the cable. On an ANCF beam (ObjectANCFBeam), constrainRotations=[1,1,1]
#           also locks the rotation about the axis: the y-axis of the cross-section stays perpendicular to the z-axis
#           of the body; with [0,1,1] the torque turns the body about the beam. The analytical Jacobian of the
#           algebraic equations agrees with central differences, for both elements, with the multipliers of a moving
#           state (the body with Rxyz rotations, as single Euler parameters cannot be varied without leaving their
#           constraint). The result is the sum of the sliding coordinates and vertical positions of the body at the
#           end of the runs with locked rotations. Run alone, it shows the motion on the beam in the SolutionViewer.
#
# Author:   Johannes Gerstmayr
# Date:     2026-11-13
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn.beams import GenerateBeamElementsAlongLine
import numpy as np
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform
testIsActive = exu.sys.get('testIsActive', False) #run alone: the SolutionViewer

errors = 0 #the number of failed checks

def Check(condition, text):
    global errors
    if not condition:
        errors += 1
        exu.Print('slidingJointRotationTest: FAILED:', text)

L = 4. #length of the beam

def Model(element, locks, nodeType=exu.NodeType.RotationEulerParameters):
    """element 'cable': 4 ANCF cable elements, clamped at the left and pinned at the right end; 'beam': 16 ANCF beam
    elements, the same supports; both sag under gravity; a brick of 0.2 m slides on it from x=1.3, pushed along x by
    2 N and loaded by a torque"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    if element == 'cable':
        nElements = 4
        cable = ObjectANCFCable(massPerLength=2, bendingStiffness=2e2, axialStiffness=1e5,
                                bendingDamping=1, axialDamping=10)
        beamInfo = GenerateBeamElementsAlongLine(mbs, positionStart=[0,0,0], positionEnd=[L,0,0], numberOfElements=nElements,
                                                 beamTemplate=cable, groundConstraintsStart=[1,1,1, 1,1,1], groundConstraintsEnd=[1,1,1, 0,0,0])
        elements = beamInfo['elements']
        torque = [0.05, 0.2, 0.3]
    else:
        nElements = 16
        (h, w, E, nu, rho) = (0.04, 0.04, 2e9, 0.3, 1000.)
        (A, G) = (h*w, E/(2*(1+nu)))
        (Iyy, Izz) = (h*w**3/12, w*h**3/12)
        section = exu.BeamSection()
        section.stiffnessMatrix = np.diag([E*A, G*A, G*A, G*(Iyy+Izz), E*Iyy, E*Izz])
        section.inertia = rho*(Iyy+Izz)*np.eye(3)
        section.massPerLength = rho*A
        mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
        nodes = [mbs.AddNode(NodePointSlope23(referenceCoordinates=[L/nElements*i,0,0, 0,1,0, 0,0,1])) for i in range(nElements+1)]
        elements = [mbs.AddObject(ObjectANCFBeam(nodeNumbers=[nodes[i], nodes[i+1]], length=L/nElements, sectionData=section,
                                                 crossSectionPenaltyFactor=[1,1,1])) for i in range(nElements)]
        for (node, coordinates) in [(nodes[0], range(9)), (nodes[-1], range(3))]: #clamped at the start, pinned at the end
            for i in coordinates:
                mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=i))]))
        torque = [0.002, 0.2, 0.3] #the body turns about the beam axis, if free, by about 1 rad in 0.5 s
    for e in elements:
        mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=e)), loadVector=[0,0,-9.81]))

    x0 = 1.3
    body = mbs.CreateRigidBody(inertia=InertiaCuboid(density=1000, sideLengths=[0.2,0.05,0.05]), referencePosition=[x0,0,0],
                               gravity=[0,0,-9.81], nodeType=nodeType,
                               graphicsDataList=[graphics.Brick(size=[0.2,0.05,0.05], color=graphics.color.orange)])
    mBody = mbs.AddMarker(MarkerBodyRigid(bodyNumber=body))
    mbs.AddLoad(Torque(markerNumber=mBody, loadVector=torque))
    mbs.AddLoad(Force(markerNumber=mBody, loadVector=[2, 0, 0]))

    beamMarkers = [mbs.AddMarker(MarkerBodyBeamShape(bodyNumber=e)) for e in elements]
    offsets = [L/nElements*i for i in range(nElements)]
    iElement = int(x0/(L/nElements))
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=2, initialCoordinates=[iElement, x0]))
    joint = mbs.AddObject(ObjectJointSliding(markerNumbers=[mBody, beamMarkers[iElement]], slidingMarkerNumbers=beamMarkers,
                                             slidingMarkerOffsets=offsets, nodeNumber=nData, constrainRotations=locks))
    mbs.Assemble()

    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.numberOfSteps = 250
    simulationSettings.timeIntegration.endTime = 0.5
    simulationSettings.timeIntegration.verboseMode = 0
    simulationSettings.timeIntegration.generalizedAlpha.checkInitialConstraints = False #the joint has no velocity level
    simulationSettings.linearSolver.solverType = exu.LinearSolverType.EXUdense
    simulationSettings.solution.file.write = False
    model = {'mbs': mbs, 'elements': elements, 'body': body, 'joint': joint, 'nData': nData, 'nElements': nElements}
    return (model, simulationSettings)

def Frames(element, model):
    """the unit slope of the beam, its cross-section vector r_y (beam only) at the sliding position, and the rotation
    matrix of the body"""
    (mbs, elements) = (model['mbs'], model['elements'])
    lElement = L/model['nElements']
    [index, s] = mbs.GetNodeOutput(model['nData'], exu.OutputVariableType.Coordinates)
    e = elements[int(index)]
    sLocal = s - lElement*int(index)
    if element == 'cable':
        slope = mbs.GetObjectOutputBody(e, exu.OutputVariableType.Director1, localPosition=[sLocal, 0, 0])
        rY = None
    else: #the axis of the ANCF beam is linear in an element, its local x runs from -L/2 to L/2
        Position = lambda x, y: np.array(mbs.GetObjectOutputBody(e, exu.OutputVariableType.Position, localPosition=[x, y, 0]))
        slope = Position(0.5*lElement, 0) - Position(-0.5*lElement, 0)
        rY = (Position(sLocal - 0.5*lElement, 0.01) - Position(sLocal - 0.5*lElement, 0))/0.01
    A = mbs.GetObjectOutputBody(model['body'], exu.OutputVariableType.RotationMatrix).reshape(3,3)
    return (slope/cMath.norm(slope), rY, A)

#the locked rotations: the body follows the beam
u = 0
for (element, locks) in [('cable', [0,1,1]), ('cable', [0,0,0]), ('beam', [1,1,1]), ('beam', [0,1,1])]:
    (model, simulationSettings) = Model(element, locks)
    show = (element == 'beam' and locks[0] == 1 and not testIsActive)
    simulationSettings.solution.file.write = False
    simulationSettings.solution.storeInternal = show #for the SolutionViewer
    mbs = model['mbs']
    objectType = mbs.GetObject(model['elements'][0])['objectType'] #the name AddObject takes back (#3502)
    Check(objectType == {'cable': 'ANCFCable', 'beam': 'ANCFBeam'}[element], 'objectType ' + objectType)
    mbs.SolveDynamic(simulationSettings)
    (slope, rY, A) = Frames(element, model)
    misalignment = cMath.norm(np.cross(A[:,0], slope))
    s = mbs.GetObjectOutput(model['joint'], exu.OutputVariableType.SlidingCoordinate)
    z = mbs.GetObjectOutputBody(model['body'], exu.OutputVariableType.Position)[2]
    torsion = abs(rY @ A[:,2])/cMath.norm(rY) if rY is not None else 0.
    exu.Print('slidingJointRotationTest:', element, 'constrainRotations', locks, ': sliding coordinate', s, ', z', z,
              ', |x-axis x slope|', misalignment, ', |r_y . z-axis|', torsion)
    if locks[1]:
        Check(misalignment < 1e-8, element + ': the x-axis of the body is parallel to the slope')
        Check(s > 1.3 + 0.1, element + ': the body slides')
    else:
        Check(misalignment > 1e-2, element + ': without locked rotations the torque turns the body away from the slope')
    if element == 'beam':
        if locks[0]:
            Check(torsion < 1e-8, 'beam: the rotation about the beam axis is locked')
        else:
            Check(torsion > 1e-2, 'beam: without the lock about the axis the torque turns the body about the beam')
    if locks[1]:
        u += s + z
    if show:
        mbs.SolutionViewer()

#the analytical Jacobian of the algebraic equations against central differences, at the state after a short motion
for element in ['cable', 'beam']:
    (model, simulationSettings) = Model(element, [1,1,1] if element == 'beam' else [0,1,1], nodeType=exu.NodeType.RotationRxyz)
    mbs = model['mbs']
    simulationSettings.timeIntegration.numberOfSteps = 50
    simulationSettings.timeIntegration.endTime = 0.1
    mbs.SolveDynamic(simulationSettings)
    systemData = mbs.systemData
    for (Get, Set) in [(systemData.GetODE2Coordinates, systemData.SetODE2Coordinates), (systemData.GetODE2Coordinates_t, systemData.SetODE2Coordinates_t),
                       (systemData.GetAECoordinates, systemData.SetAECoordinates), (systemData.GetDataCoordinates, systemData.SetDataCoordinates)]:
        Set(Get(exu.ConfigurationType.Current), exu.ConfigurationType.Initial)

    solver = exu.MainSolverImplicitSecondOrder()
    solver.InitializeSolver(mbs, simulationSettings)
    systemData.SetAECoordinates(systemData.GetAECoordinates(exu.ConfigurationType.Initial)) #InitializeSolver sets them to zero
    (nODE2, nAE) = (solver.GetODE2size(), solver.GetAEsize())
    n = nODE2 + solver.GetODE1size() + nAE
    solver.SetSystemJacobian(np.zeros((n, n)))
    solver.ComputeJacobianAE(mbs, scalarFactor_ODE2=1., scalarFactor_ODE2_t=0., scalarFactor_ODE1=0.)
    J = np.array(solver.GetSystemJacobian())
    analytical = np.hstack([J[nODE2:, :nODE2], J[nODE2:, nODE2:]])

    q0 = np.array(systemData.GetODE2Coordinates())
    z0 = np.array(systemData.GetAECoordinates())
    def AlgebraicEquations(q, z):
        systemData.SetODE2Coordinates(q)
        systemData.SetAECoordinates(z)
        solver.ComputeAlgebraicEquations(mbs)
        return np.array(solver.GetSystemResidual())[nODE2:].copy()
    eps = 1e-6
    differences = np.zeros((nAE, nODE2 + nAE))
    for j in range(nODE2 + nAE):
        (dq, dz) = (np.zeros(nODE2), np.zeros(nAE))
        if j < nODE2: dq[j] = eps
        else: dz[j - nODE2] = eps
        differences[:, j] = (AlgebraicEquations(q0 + dq, z0 + dz) - AlgebraicEquations(q0 - dq, z0 - dz))/(2*eps)
    AlgebraicEquations(q0, z0)
    solver.FinalizeSolver(mbs, simulationSettings)
    multipliers = z0[list(systemData.GetObjectLTGAE(model['joint']))]
    error = np.max(np.abs(analytical - differences))
    exu.Print('slidingJointRotationTest:', element, ': |Jacobian - central differences| =', error, ', multipliers of the joint', multipliers)
    Check(error < 1e-7, element + ': the analytical Jacobian of the algebraic equations')
    Check(np.max(np.abs(multipliers[4:])) > 1e-3, element + ': the check runs with multipliers of the locked rotations')

u += errors
exu.Print('slidingJointRotationTest: failed checks:', errors)
exu.Print('solution of slidingJointRotationTest=', u)
exu.sys['testResult'] = u
