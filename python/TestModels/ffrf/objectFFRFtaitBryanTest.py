#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectFFRF with its frame on Tait-Bryan angles (NodeRigidBodyRxyz): a free rotor (the Abaqus mesh of
#           testData/rotorDiscTest, 115 nodes) in a Tisserand frame, spinning about its axis and tilting,
#           omega = (20, 0, 100), the frame turning about all three axes; the end of the shaft against the rigid body
#           and against the frame on Euler parameters. Then the ODE2 Jacobian of the object on Tait-Bryan angles,
#           the frame turning fast, against the numerical one (numericalJacobian = True), with the terms of
#           dG/dt theta_t. The result is the sum of the coordinates of the end of the shaft plus the failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-11
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import os
import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.FEM import FEMmodel, ObjectFFRFinterface
from exudyn.rigidBodyUtilities import ComputeSkewMatrix
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

failed = 0 #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('objectFFRFtaitBryanTest: FAILED: ' + message)
        failed += 1

inputFileName = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'testData', 'rotorDiscTest')
fem = FEMmodel()
fem.ImportFromAbaqusInputFile(inputFileName+'.inp', typeName='Instance', name='rotor-1')
fem.ReadMassMatrixFromAbaqus(inputFileName+'MASS1.mtx')
fem.ReadStiffnessMatrixFromAbaqus(inputFileName+'STIF1.mtx')
fem.ComputeEigenmodes(4, excludeRigidBodyModes=6, useSparseSolver=True) #ObjectFFRFinterface reads the mode basis
ffrf = ObjectFFRFinterface(fem)

#mass, center of mass and inertia of the mesh, for the rigid body
M = fem.GetMassMatrix(sparse=True)
X = np.array(fem.GetNodePositionsAsArray())
ones = np.kron(np.ones((len(X), 1)), np.eye(3))
rotorMass = (ones.T @ (M @ ones))[0, 0]
rotorCOM = (ones.T @ (M @ X.ravel()))/rotorMass
XTilde = ComputeSkewMatrix((X - rotorCOM).ravel())
rotorInertia = XTilde.T @ (M @ XTilde)

def AddFFRF(mbs, nodeType, rotationMatrix, velocity, angularVelocity, stiffnessFactor=1.):
    """the ObjectFFRF of the mesh on a frame node of nodeType, with the constraints of a Tisserand frame, as
    ObjectFFRFinterface.AddObjectFFRF adds it on Euler parameters; returns the object number"""
    nFrame = mbs.AddNode(GetRigidBodyNode(nodeType=nodeType, position=[0, 0, 0], velocity=velocity,
                                          rotationMatrix=rotationMatrix, angularVelocity=angularVelocity))
    nodeList = [mbs.AddNode(NodePoint(referenceCoordinates=list(p), visualization=VNodePoint(show=False))) for p in X]
    oFFRF = mbs.AddObject(ObjectFFRF(nodeNumbers=[nFrame] + nodeList,
                                     massMatrixFF=exu.MatrixContainer(M),
                                     stiffnessMatrixFF=exu.MatrixContainer(stiffnessFactor*fem.GetStiffnessMatrix(sparse=True)),
                                     visualization=VObjectFFRF(triangleMesh=ffrf.trigList, showNodes=False)))
    nRigid = 6 if nodeType == exu.NodeType.RotationRxyz else 7
    mCoordinates = mbs.AddMarker(MarkerObjectODE2Coordinates(objectNumber=oFFRF))
    nGround = mbs.AddNode(NodePointGround(visualization=VNodePointGround(show=False)))
    mGround = mbs.AddMarker(MarkerNodeCoordinates(nodeNumber=nGround))
    tisserand = np.zeros((6, nRigid + 3*len(X)))
    tisserand[0:3, nRigid:] = ffrf.PhitTM
    tisserand[3:6, nRigid:] = ComputeSkewMatrix(ffrf.xRef).T @ M
    mbs.AddObject(CoordinateVectorConstraint(markerNumbers=[mGround, mCoordinates], scalingMarker1=tisserand,
                                             offset=np.hstack([ffrf.PhitTM @ ffrf.xRef, np.zeros(3)])))
    return oFFRF

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the free rotor spinning and tilting: the end of the shaft against the rigid body and Euler parameters
omegaTilting = [20., 0., 100.]
v0 = list(-np.cross(omegaTilting, rotorCOM)) #the center of mass at rest
def TiltingRotor(model, nodeType, endTime=0.02, numberOfSteps=200):
    """the position of the end of the shaft over time; model 'rigid' or 'ffrf'"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    if model == 'rigid':
        oBody = mbs.CreateRigidBody(inertia=RigidBodyInertia(rotorMass, rotorInertia, [0, 0, 0]).Translated(rotorCOM),
                                    initialVelocity=v0, initialAngularVelocity=omegaTilting, nodeType=nodeType, returnDict=True)['bodyNumber']
    else:
        oBody = AddFFRF(mbs, nodeType, np.eye(3), v0, omegaTilting)
    mEnd = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oBody, localPosition=[0, 0, 0.5]))
    sEnd = mbs.AddSensor(SensorMarker(markerNumber=mEnd, outputVariableType=exu.OutputVariableType.Position, storeInternal=True))
    mbs.Assemble()
    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.endTime = endTime
    simulationSettings.timeIntegration.numberOfSteps = numberOfSteps
    simulationSettings.timeIntegration.verboseMode = 0
    simulationSettings.solution.file.write = False
    simulationSettings.solution.sensors.writePeriod = endTime/numberOfSteps
    simulationSettings.solution.storeInternal = not testIsActive #for the SolutionViewer
    simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    mbs.SolveDynamic(simulationSettings)
    return (SC, mbs, mbs.GetSensorStoredData(sEnd)[:, 1:])

tiltingRigid = TiltingRotor('rigid', exu.NodeType.RotationEulerParameters)[2]
(SC, mbs, tiltingTaitBryan) = TiltingRotor('ffrf', exu.NodeType.RotationRxyz)
tiltingEP = TiltingRotor('ffrf', exu.NodeType.RotationEulerParameters)[2]
tiltingErrors = [np.max(np.abs(tiltingTaitBryan - tiltingRigid)), np.max(np.abs(tiltingTaitBryan - tiltingEP))]
exu.Print('objectFFRFtaitBryanTest: the end of the shaft on Tait-Bryan angles against the rigid body and Euler parameters',
          tiltingErrors, ', moved by', np.max(np.abs(tiltingRigid - tiltingRigid[0])))
#the flexible rotor differs from the rigid body by 1.5e-5 m, on Euler parameters alike; the two parametrizations differ
#by the time integration, 2.5e-7 m
Check(tiltingErrors[0] < 3e-5 and tiltingErrors[1] < 1e-6,'the tilting rotor ' + str(tiltingErrors))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the ODE2 Jacobian on Tait-Bryan angles against the numerical one, the frame turned and tilting fast; the
#stiffness scaled down, so that the stiffness matrix does not hide the terms of the frame in the rows of the mesh
def ODE2Jacobian(numericalJacobian, factors):
    """the ODE2 Jacobian factors[0] d/dq + factors[1] d/dq_t of the rotor after five steps, deformed and moving"""
    SCj = exu.SystemContainer()
    mbsj = SCj.AddSystem()
    oFFRF = AddFFRF(mbsj, exu.NodeType.RotationRxyz, RotationMatrixZ(0.3) @ RotationMatrixX(0.2), [0, 0, 0], [30, -50, 40], 1e-4)
    mbsj.SetObjectParameter(oFFRF, 'numericalJacobian', numericalJacobian)
    mbsj.Assemble()
    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.numberOfSteps = 5
    simulationSettings.timeIntegration.endTime = 5e-3
    simulationSettings.timeIntegration.verboseMode = 0
    simulationSettings.solution.file.write = False
    simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    mbsj.SolveDynamic(simulationSettings)
    #the state after the steps as initial state: InitializeSolver starts from the initial state
    mbsj.systemData.SetODE2Coordinates(mbsj.systemData.GetODE2Coordinates(), exu.ConfigurationType.Initial)
    mbsj.systemData.SetODE2Coordinates_t(mbsj.systemData.GetODE2Coordinates_t(), exu.ConfigurationType.Initial)
    solver = exu.MainSolverImplicitSecondOrder()
    solver.InitializeSolver(mbsj, simulationSettings)
    solver.ComputeJacobianODE2RHS(mbsj, scalarFactor_ODE2=factors[0], scalarFactor_ODE2_t=factors[1], scalarFactor_ODE1=0)
    jacobian = np.array(solver.GetSystemJacobian())[:6 + 3*len(X), :6 + 3*len(X)]
    solver.FinalizeSolver(mbsj, simulationSettings)
    return jacobian

jacobianErrors = []
for factors in [(1., 0.), (0., 1.)]:
    (analytic, numerical) = (ODE2Jacobian(False, factors), ODE2Jacobian(True, factors))
    for block in [np.s_[:, :6], np.s_[:6, 6:], np.s_[6:, 6:]]: #the frame, the rows of the frame, the mesh
        jacobianErrors.append(np.max(np.abs(analytic[block] - numerical[block]))/np.max(np.abs(numerical[block])))
exu.Print('objectFFRFtaitBryanTest: the Jacobian on Tait-Bryan angles, relative error against the numerical one', jacobianErrors)
#by the velocities the numerical differences of the large frame terms round off to 4e-5 in the rows of the frame,
#alike on Euler parameters
Check(np.max(jacobianErrors[0:3]) < 1e-5 and np.max(jacobianErrors[3:6]) < 2e-4, 'the Jacobian ' + str(jacobianErrors))

if not testIsActive:
    mbs.SolutionViewer()

result = float(np.sum(tiltingTaitBryan[-1])) + failed
exu.Print('solution of objectFFRFtaitBryanTest=', result)
exu.sys['testResult'] = result
