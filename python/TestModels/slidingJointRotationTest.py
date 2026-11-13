#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectJointSliding with locked rotations (#2315, #2316): a rigid body slides along a sagging ANCF cable,
#           pushed by a force and loaded by a torque. With constrainRotations=[0,1,1] its x-axis stays parallel to the
#           slope of the cable, and it turns freely only about that axis; with [0,0,0] the torque turns it away from
#           the cable. The analytical Jacobian of the algebraic equations of the joint agrees with central differences
#           (the body with Rxyz rotations, as single Euler parameters cannot be varied without leaving their
#           constraint). The result is the sliding coordinate and the vertical position of the body at the end.
#           Run alone, it shows the motion in the SolutionViewer.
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
testIsActive = exu.sys.get('testIsActive', False) #run alone: the solution file and the SolutionViewer

errors = 0 #the number of failed checks

def Check(condition, text):
    global errors
    if not condition:
        errors += 1
        exu.Print('slidingJointRotationTest: FAILED:', text)

(L, nElements) = (4., 4)

def Model(locked, nodeType=exu.NodeType.RotationEulerParameters):
    """a cable of length L clamped at the left and pinned at the right end, sagging under gravity; a brick of 0.2 m
    slides on it from x=1.3, pushed along x by 2 N and loaded by a torque [0.05, 0.2, 0.3] Nm"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    cable = ObjectANCFCable(physicsMassPerLength=2, physicsBendingStiffness=2e2, physicsAxialStiffness=1e5,
                            physicsBendingDamping=1, physicsAxialDamping=10)
    beamInfo = GenerateBeamElementsAlongLine(mbs, positionStart=[0,0,0], positionEnd=[L,0,0], numberOfElements=nElements,
                                             beamTemplate=cable, groundConstraintsStart=[1,1,1, 1,1,1], groundConstraintsEnd=[1,1,1, 0,0,0])
    elements = beamInfo['elements']
    for element in elements:
        mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=element)), loadVector=[0,0,-9.81]))

    x0 = 1.3
    body = mbs.CreateRigidBody(inertia=InertiaCuboid(density=1000, sideLengths=[0.2,0.05,0.05]), referencePosition=[x0,0,0],
                               gravity=[0,0,-9.81], nodeType=nodeType,
                               graphicsDataList=[graphics.Brick(size=[0.2,0.05,0.05], color=graphics.color.orange)])
    mBody = mbs.AddMarker(MarkerBodyRigid(bodyNumber=body))
    mbs.AddLoad(Torque(markerNumber=mBody, loadVector=[0.05, 0.2, 0.3]))
    mbs.AddLoad(Force(markerNumber=mBody, loadVector=[2, 0, 0]))

    cableMarkers = [mbs.AddMarker(MarkerBodyBeamShape(bodyNumber=element)) for element in elements]
    offsets = [L/nElements*i for i in range(nElements)]
    iElement = int(x0/(L/nElements))
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=2, initialCoordinates=[iElement, x0]))
    joint = mbs.AddObject(ObjectJointSliding(markerNumbers=[mBody, cableMarkers[iElement]], slidingMarkerNumbers=cableMarkers,
                                             slidingMarkerOffsets=offsets, nodeNumber=nData,
                                             constrainRotations=[0,1,1] if locked else [0,0,0]))
    mbs.Assemble()

    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.numberOfSteps = 250
    simulationSettings.timeIntegration.endTime = 0.5
    simulationSettings.timeIntegration.verboseMode = 0
    simulationSettings.timeIntegration.generalizedAlpha.checkInitialConstraints = False #the joint has no velocity level
    simulationSettings.linearSolver.solverType = exu.LinearSolverType.EXUdense
    simulationSettings.solution.file.write = False
    return (mbs, elements, body, joint, nData, simulationSettings)

def Slope(mbs, elements, nData):
    """the unit slope of the cable at the current sliding position"""
    [index, s] = mbs.GetNodeOutput(nData, exu.OutputVariableType.Coordinates)
    slope = mbs.GetObjectOutputBody(elements[int(index)], exu.OutputVariableType.Director1, localPosition=[s - L/nElements*int(index), 0, 0])
    return slope/cMath.norm(slope)

#the locked rotations: the x-axis of the body follows the cable
results = {}
for locked in [True, False]:
    (mbs, elements, body, joint, nData, simulationSettings) = Model(locked)
    if locked and not testIsActive:
        simulationSettings.solution.file.write = True
    mbs.SolveDynamic(simulationSettings)
    A = mbs.GetObjectOutputBody(body, exu.OutputVariableType.RotationMatrix).reshape(3,3)
    misalignment = cMath.norm(np.cross(A[:,0], Slope(mbs, elements, nData)))
    s = mbs.GetObjectOutput(joint, exu.OutputVariableType.SlidingCoordinate)
    z = mbs.GetObjectOutputBody(body, exu.OutputVariableType.Position)[2]
    exu.Print('slidingJointRotationTest: constrainRotations', [0,1,1] if locked else [0,0,0], ': sliding coordinate', s,
              ', z', z, ', |x-axis x slope|', misalignment)
    results[locked] = (s, z)
    if locked:
        Check(misalignment < 1e-8, 'the x-axis of the body is parallel to the slope of the cable')
        Check(s > 1.3 + 0.1, 'the body slides')
        if not testIsActive:
            mbs.SolutionViewer()
    else:
        Check(misalignment > 1e-2, 'without locked rotations the torque turns the body away from the cable')

#the analytical Jacobian of the algebraic equations against central differences, at the state after a short motion
(mbs, elements, body, joint, nData, simulationSettings) = Model(True, nodeType=exu.NodeType.RotationRxyz)
simulationSettings.timeIntegration.numberOfSteps = 50
simulationSettings.timeIntegration.endTime = 0.1
mbs.SolveDynamic(simulationSettings)
systemData = mbs.systemData
for (Get, Set) in [(systemData.GetODE2Coordinates, systemData.SetODE2Coordinates), (systemData.GetODE2Coordinates_t, systemData.SetODE2Coordinates_t),
                   (systemData.GetAECoordinates, systemData.SetAECoordinates), (systemData.GetDataCoordinates, systemData.SetDataCoordinates)]:
    Set(Get(exu.ConfigurationType.Current), exu.ConfigurationType.Initial)

solver = exu.MainSolverImplicitSecondOrder()
solver.InitializeSolver(mbs, simulationSettings)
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
error = np.max(np.abs(analytical - differences))
exu.Print('slidingJointRotationTest: |Jacobian - central differences| =', error)
Check(error < 1e-7, 'the analytical Jacobian of the algebraic equations')

u = results[True][0] + results[True][1] + errors
exu.Print('slidingJointRotationTest: failed checks:', errors)
exu.Print('solution of slidingJointRotationTest=', u)
exu.sys['testResult'] = u
