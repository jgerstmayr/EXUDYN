#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Generalized Maxwell viscoelasticity of the solid elements (#3551): LawViscoelasticMaxwell with two
#           branches, the viscous strains of the integration points in the data nodes. (1) The material item carries
#           the group viscoelasticity. (2) Relaxation: a cube of TET4 (ObjectSolidFEM) held at a uniaxial strain, all
#           nodes prescribed, in a dynamic run: the reaction force on the face against the backward Euler solution of
#           the branches, (lambda + 2 mu) eps + sum 4/3 G_i eps (tau_i/(tau_i + h))^k, for the linear and the
#           geometrically nonlinear element, and close to the exponential relaxation; the strain energy with the
#           energy of the branches. (3) The analytic Jacobian of a Neo-Hooke material with the branches at a deformed
#           state with a history, cube of six TET10 (ObjectSolidTetrahedron), against numericalJacobian=True. (4) The
#           law together with plasticity is refused. The result is the number of failed checks plus the final force.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-17
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import numpy as np
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform
from itertools import permutations

testIsActive = exu.sys.get('testIsActive', False) #run alone: the SolutionViewer of the relaxing cube

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidViscoelasticMaxwellTest: FAILED: ' + message)
        failed += 1

E, nu, density = 1000., 0.3, 100.
lam = E*nu/((1 + nu)*(1 - 2*nu))
mu = E/(2*(1 + nu))
shearModuli, relaxationTimes = [200., 100.], [0.1, 1.]
maxwell = LawViscoelasticMaxwell(shearModuli=shearModuli, relaxationTimes=relaxationTimes)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the material item with the group viscoelasticity
SC = exu.SystemContainer()
mbs = SC.AddSystem()
d = mbs.GetMaterial(mbs.AddMaterial(MaterialSolidBasic(youngsModulus=E, poissonsRatio=nu, viscoelasticity=maxwell)))
Check(d['viscoelasticity'] == {'lawType': 'ViscoelasticMaxwell', 'shearModuli': shearModuli, 'relaxationTimes': relaxationTimes},
      'the group viscoelasticity of the material: ' + str(d['viscoelasticity']))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) relaxation at a uniaxial strain, all nodes prescribed: u_x = eps x
eps, h, steps = 0.01, 0.02, 25
def Relaxation(linearKinematics):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = mbs.AddMaterial(MaterialSolidBasic(density=density, youngsModulus=E, poissonsRatio=nu, viscoelasticity=maxwell))
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[1, 1, 1], divisions=[2, 2, 2], elementType='Tet4')
    nodes = [mbs.AddNode(NodePoint(referenceCoordinates=list(p), initialCoordinates=[eps*p[0], 0, 0])) for p in fem.GetNodePositionsAsArray()]
    [oMesh, nodes] = CreateSolidFEM(mbs, fem, material, nodeNumbers=nodes, linearKinematics=linearKinematics)
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    face = fem.GetNodesInPlane([1, 0, 0], [1, 0, 0])
    loaded = []
    for (i, p) in enumerate(fem.GetNodePositionsAsArray()):
        for k in range(3):
            c = mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i], coordinate=k))],
                                                   offset=eps*p[0] if k == 0 else 0.))
            if k == 0 and i in face:
                loaded.append(c)
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive and not linearKinematics #for the SolutionViewer
    settings.timeIntegration.endTime = steps*h
    settings.timeIntegration.numberOfSteps = steps
    settings.timeIntegration.verboseMode = 0
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    mbs.SolveDynamic(settings)
    force = -sum(mbs.GetObjectOutput(c, exu.OutputVariableType.Force) for c in loaded) #Force acts on the ground (marker 0); the face has area 1
    energy = mbs.GetObjectOutputBody(oMesh, exu.OutputVariableType.PotentialEnergy, [0, 0, 0])
    return force, energy, SC, mbs

decay = [(tau/(tau + h))**steps for tau in relaxationTimes] #the backward Euler steps of the branches
for linearKinematics in [True, False]:
    strain = eps if linearKinematics else eps + 0.5*eps**2 #E_xx, Green-Lagrange in the nonlinear element
    stress = (lam + 2*mu)*strain + sum(4/3*G*strain*c for (G, c) in zip(shearModuli, decay))
    expected = stress*(1 if linearKinematics else 1 + eps) #the first Piola-Kirchhoff stress P_xx = F_xx S_xx
    energyExpected = 0.5*(lam + 2*mu)*strain**2 + sum(G*c**2*2/3*strain**2 for (G, c) in zip(shearModuli, decay))
    force, energy, SCrelax, mbsRelax = Relaxation(linearKinematics)
    exact = (lam + 2*mu)*strain + sum(4/3*G*strain*cMath.exp(-steps*h/tau) for (G, tau) in zip(shearModuli, relaxationTimes))
    exu.Print('relaxation, linearKinematics', linearKinematics, ': force', force, ', backward Euler', expected,
              ', exponential', exact*(1 if linearKinematics else 1 + eps), ', energy', energy, energyExpected)
    Check(abs(force - expected) < 1e-10*expected, 'the relaxed stress, linearKinematics ' + str(linearKinematics) + ': ' + str(force - expected))
    Check(abs(energy - energyExpected) < 1e-10*energyExpected, 'the energy with the branches: ' + str(energy - energyExpected))
    Check(abs(stress - exact) < 0.02*exact, 'close to the exponential relaxation: ' + str(stress - exact))
    if linearKinematics:
        finalForce = force

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) the analytic Jacobian of Neo-Hooke with the branches against the numerical one
def Cube(mbs, material, history, **parameters):
    """the unit cube of six TET10, deformed, each with its data node of 4 points x 12 history values"""
    points = [np.array([i % 2, (i//2) % 2, i//4], dtype=float) for i in range(8)]
    nodes = {}
    def Node(p):
        key = tuple(np.round(p, 12))
        if key not in nodes:
            deformed = np.diag([0.05, -0.03, 0.02]) @ p + 0.01*np.array([cMath.sin(5*p[k] + k + 1) for k in range(3)])
            nodes[key] = mbs.AddNode(NodePoint(referenceCoordinates=list(p), initialCoordinates=list(deformed)))
        return nodes[key]
    for (a, b, c) in permutations([0, 1, 2]):
        corners = [0, 2**a, 2**a + 2**b, 7]
        X = np.array([points[i] for i in corners])
        if np.linalg.det((X[1:] - X[0]).T) < 0:
            corners[1], corners[2] = corners[2], corners[1]
        P = [points[i] for i in corners]
        nodeNumbers = [Node(p) for p in P] + [Node(0.5*(P[i] + P[j])) for (i, j) in [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)]]
        dataNode = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=len(history), initialCoordinates=history))
        mbs.AddObject(ObjectSolidTetrahedron(nodeNumbers=nodeNumbers, materialNumber=material, dataNodeNumber=dataNode, **parameters))

def Jacobian(numericalJacobian):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = mbs.AddMaterial(MaterialSolidNeoHooke(density=density, youngsModulus=E, poissonsRatio=nu, viscoelasticity=maxwell))
    history = [0.002*cMath.sin(k + 1.) for k in range(4*12)]
    Cube(mbs, material, history, numericalJacobian=numericalJacobian)
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.linearSolver.solverType = exu.LinearSolverType.EXUdense
    solver = exu.MainSolverImplicitSecondOrder()
    solver.InitializeSolver(mbs, settings)
    n = mbs.systemData.ODE2Size()
    solver.ComputeJacobianODE2RHS(mbs, scalarFactor_ODE2=1, scalarFactor_ODE2_t=0, scalarFactor_ODE1=0)
    return np.array(solver.GetSystemJacobian())[:n, :n]

numericalJacobian = Jacobian(True)
difference = np.max(np.abs(Jacobian(False) - numericalJacobian))/np.max(np.abs(numericalJacobian))
exu.Print('the Jacobian with the branches against the numerical one:', difference)
Check(difference < 1e-6, 'the tangent of the branches against the numerical Jacobian: ' + str(difference))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) the law together with plasticity is refused
try:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = mbs.AddMaterial(MaterialSolidBasic(density=density, youngsModulus=E, poissonsRatio=nu, viscoelasticity=maxwell,
                                                  plasticity=LawPlasticityJ2(yieldStress=10.)))
    Cube(mbs, material, [0.]*(4*(7 + 12)))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.staticSolver.verboseMode = 0
    settings.solution.file.write = False
    mbs.SolveStatic(settings)
    Check(False, 'plasticity together with viscoelasticity raises')
except Exception as e:
    Check('LawPlasticityJ2' in str(e), 'the error names the plasticity: ' + str(e)[:300])

if not testIsActive: #the cube held at the strain, the stress relaxing
    SCrelax.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StressLocal
    SCrelax.visualizationSettings.contour.outputVariableComponent = 0
    mbsRelax.SolutionViewer()

exu.Print('solidViscoelasticMaxwellTest: failed checks:', failed)
result = failed + round(finalForce, 8)
exu.Print('solution of solidViscoelasticMaxwellTest=', result)
exu.sys['testResult'] = result
