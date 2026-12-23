#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The tangent stiffness of a mesh at a prestressed state (FEMmodel.ComputeMassAndStiffnessMatrices with
#           prestressState): (1) a cantilever of TET10 and one of HEX20, clamped, bent and stretched by a tip load in a
#           nonlinear static solve of CreateSolidFEM: the tangent at the static displacements against the system
#           Jacobian of the static solver, analytic and numerical; zero displacements reproduce the linear matrices;
#           (2) a square plate of HEX20, simply supported along the mid-plane of its edges, stretched in its plane by
#           a uniform strain: the membrane tension N raises the bending frequencies as
#           omega^2 = (D k^4 + N k^2)/(rho h) of the Kirchhoff plate. The result is the number of failed checks plus
#           the frequencies of the (1,1) mode of the plate without and with the tension, in Hz.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-10
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('femPrestressedStiffnessTest: FAILED: ' + message)
        failed += 1

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) a cantilever [0, L] x [0, b] x [0, b], clamped at x = 0, a tip load that bends it by about 10 percent of L
(L, b) = (1., 0.1)
(rho, E, nu) = (1000., 1e7, 0.3)
material = MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=nu) #St. Venant-Kirchhoff

def SystemJacobian(mbs, numericalJacobian):
    """the ODE2 part of the Jacobian of the static solver at the current state of mbs"""
    solver = exu.MainSolverStatic()
    settings = exu.SimulationSettings()
    settings.staticSolver.newton.numericalDifferentiation.doSystemWideDifferentiation = numericalJacobian
    settings.staticSolver.verboseMode = 0
    solver.InitializeSolver(mbs, settings)
    n = mbs.systemData.ODE2Size()
    solver.ComputeJacobianODE2RHS(mbs, scalarFactor_ODE2=1, scalarFactor_ODE2_t=0, scalarFactor_ODE1=0)
    jacobian = np.array(solver.GetSystemJacobian())[:n, :n]
    solver.FinalizeSolver(mbs, settings)
    return jacobian

for elementType in ['Tet10', 'Hex20']:
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[L, b, b], divisions=[4, 1, 1], elementType=elementType)
    [M0, K0] = fem.ComputeMassAndStiffnessMatrices(material, enforceFullIntegration=True)

    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    [oMesh, nodes] = CreateSolidFEM(mbs, fem, enforceFullIntegration=True) #the material stored in fem
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for i in fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]):
        for k in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i], coordinate=k))]))
    tip = fem.GetNodesInPlane([L, 0, 0], [1, 0, 0])
    for i in tip: #dead loads: they add nothing to the Jacobian
        mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[i])),
                                    loadVector=[200./len(tip), 0, -30./len(tip)]))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.staticSolver.numberOfLoadSteps = 4
    mbs.SolveStatic(settings)
    u0 = np.array([mbs.GetNodeOutput(n, exu.OutputVariableType.Displacement) for n in nodes])
    exu.Print('femPrestressedStiffnessTest:', elementType, 'tip displacement', u0[tip].mean(axis=0))
    Check(-0.15*L < u0[tip, 2].mean() < -0.05*L, 'the cantilever bends by about 10 percent of its length')
    if not testIsActive and elementType == 'Hex20': #the cantilever bent and stretched, the contour of the deflection
        SC.visualizationSettings.nodes.show = False
        SC.visualizationSettings.view0.scene.showMeshEdges = True
        SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.Displacement
        SC.visualizationSettings.contour.outputVariableComponent = 2
        SC.renderer.Start()
        SC.renderer.DoIdleTasks()
        SC.renderer.Stop()

    [M, K] = fem.ComputeMassAndStiffnessMatrices(prestressState=u0, enforceFullIntegration=True)
    Check(fem.GetStiffnessMatrix(sparse=True) is K and fem.GetMassMatrix(sparse=True) is M, 'the matrices stored in the FEMmodel')
    K = K.toarray()
    scale = np.max(np.abs(K))
    mbs.systemData.SetODE2Coordinates(mbs.systemData.GetODE2Coordinates(exu.ConfigurationType.Current),
                                      configuration=exu.ConfigurationType.Initial) #the static state, for the solver
    analytic = SystemJacobian(mbs, numericalJacobian=False)
    numerical = SystemJacobian(mbs, numericalJacobian=True)
    exu.Print('femPrestressedStiffnessTest:', elementType, 'the tangent against the system Jacobian:',
              np.max(np.abs(K + analytic))/scale, np.max(np.abs(K + numerical))/scale,
              ', against the linear stiffness:', np.max(np.abs(K - K0.toarray()))/scale)
    Check(np.max(np.abs(K + analytic)) < 1e-12*scale, 'the tangent against the analytic system Jacobian')
    Check(np.max(np.abs(K + numerical)) < 1e-5*scale, 'the tangent against the numerical system Jacobian')
    Check(np.max(np.abs(K - K0.toarray())) > 1e-2*scale, 'the tangent differs from the linear stiffness')
    Check(np.max(np.abs((M - M0).toarray())) < 1e-14*np.max(np.abs(M0.toarray())), 'the mass matrix of the reference configuration')

    #zero displacements: the linear matrices; a wrong shape refused
    [Mz, Kz] = fem.ComputeMassAndStiffnessMatrices(prestressState=0*u0, enforceFullIntegration=True)
    Check(np.max(np.abs((Kz - K0).toarray())) < 1e-12*scale and np.max(np.abs((Mz - M0).toarray())) == 0,
          'zero prestress gives the linear matrices')
    try:
        fem.ComputeMassAndStiffnessMatrices(prestressState=u0[:-1], enforceFullIntegration=True)
        Check(False, 'a prestressState of the wrong size refused')
    except ValueError:
        pass

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) a square plate [-a/2, a/2]^2 x [-h/2, h/2], simply supported: the nodes on the edges of the mid-plane z = 0 fixed;
#    the uniform strain eps in x and y with the transverse strain of plane stress is the state of a uniform membrane
#    tension N = E eps h/(1 - nu), held by dead loads on the edges
(a, h) = (1., 0.05)
(rho, E, nu) = (7800., 2.1e11, 0.3)
plate = FEMmodel()
plate.CreateBlockMesh(size=[a, a, h], divisions=[8, 8, 2], elementType='Hex20', transformation=exu.HT(translation=[-a/2, -a/2, -h/2]))
material = MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=nu)
X = np.array(plate.GetNodePositionsAsArray())
edges = [i for i in range(len(X)) if abs(X[i, 2]) < 1e-8 and (abs(abs(X[i, 0]) - a/2) < 1e-8 or abs(abs(X[i, 1]) - a/2) < 1e-8)]
D = E*h**3/(12*(1 - nu**2))
k2 = 2*(np.pi/a)**2 #the (1,1) mode, k^2 = (m pi/a)^2 + (n pi/a)^2
eps = 2e-3
N = E*eps*h/(1 - nu)
prestress = X*np.array([eps, eps, -2*nu/(1 - nu)*eps])

def PlateFrequencyHz(prestressState):
    plate.ComputeMassAndStiffnessMatrices(material, prestressState=prestressState)
    plate.ComputeEigenmodesWithBoundaryNodes(edges, nEigenModes=1)
    return plate.GetEigenFrequenciesHz()[0]
(f0, f1) = (PlateFrequencyHz(None), PlateFrequencyHz(prestress))
(f0Kirchhoff, f1Kirchhoff) = (np.sqrt(D*k2**2/(rho*h))/(2*np.pi), np.sqrt((D*k2**2 + N*k2)/(rho*h))/(2*np.pi))
shift = ((2*np.pi*f1)**2 - (2*np.pi*f0)**2)/(N*k2/(rho*h)) #the rise of omega^2 by the tension against N k^2/(rho h)
exu.Print('femPrestressedStiffnessTest: plate (1,1) mode', f0, 'Hz, Kirchhoff', f0Kirchhoff, 'Hz; with the tension', f1,
          'Hz, Kirchhoff', f1Kirchhoff, 'Hz; the rise of omega^2 against N k^2/(rho h):', shift)
#the solid plate 3 percent below Kirchhoff, converged in the mesh: shear deformation and rotary inertia about 1 percent,
#the support of the mid-plane only (free rotation of the edge face about its normal) the rest
Check(abs(f0/f0Kirchhoff - 1) < 0.04, 'the plate without tension against Kirchhoff')
Check(abs(f1/f1Kirchhoff - 1) < 0.04, 'the plate with tension against Kirchhoff')
Check(abs(shift - 1) < 0.01, 'the rise of omega^2 by the membrane tension')

result = failed + f0 + f1
exu.Print('solution of femPrestressedStiffnessTest=', result)
exu.sys['testResult'] = result
exu.sys['testTolerance'] = 1e-8 #frequencies of about 500 Hz from the sparse eigensolver, 2e-11 relative
