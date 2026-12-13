#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectSolidFEM with linearKinematics and a material without history: the stiffness and damping matrices
#           of the elements are computed once, the forces are f0 + K u + D v. A block of TET4 and of TET10 with
#           Rayleigh damping, thermal expansion of a temperature field and an initial stress: (1) residual, Jacobians
#           and mass matrix at a deformed, moving state against the same elements as single ObjectSolidTetrahedron,
#           which evaluate their integration points; (2) a surface pressure, residual against numericalJacobian, which
#           evaluates the points as well; (3) the clamped block under gravity, static and dynamic, against the single
#           elements, all coordinates; (4) a change of the temperature and of the material acts on the matrices. The
#           result is the number of failed checks plus the static and dynamic tip displacements of (3).
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-03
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

testIsActive = exu.sys.get('testIsActive', False) #run alone: the SolutionViewer of the dynamic block

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidFEMLinearStiffnessTest: FAILED: ' + message)
        failed += 1

(L, W, H) = (1., 0.2, 0.2)
(density, E, nu, T0, alphaT) = (2700., 7e10, 0.33, 20., 2.3e-5)
g = [0, 0, -9.81]

def Material(youngsModulus=E):
    return MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=nu,
                              damping=LawDampingRayleigh(alpha=2., beta=2e-4),
                              thermalExpansion=LawThermalExpansion(coefficient=alphaT, referenceTemperature=T0))

def Temperature(p): #a field along the block
    return T0 + 50*p[0] + 20*cMath.sin(10*p[1])

def System(meshOrder, kind, initial=False, clamped=False, loadFaces=None, **parameters):
    """the block as mesh ('mesh') or as active single elements ('elements'); with initial a deformed, moving state;
    with clamped the face x = 0 fixed and gravity on the bodies; loadFaces, rows [element, face], under a
    follower pressure of 1e6 on the mesh"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = mbs.AddMaterial(Material())
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[L, W, H], divisions=[5, 2, 2], elementType=('Tet4' if meshOrder == 1 else 'Tet10'), transformation=exu.HT(translation=[0, -0.5*W, -0.5*H]))
    positions = fem.GetNodePositionsAsArray()
    temperatures = [Temperature(p) for p in positions]
    nPoints = 1 if meshOrder == 1 else 4
    S0 = [1e6, -2e6, 0.5e6, 0.3e6, 0., -0.4e6] #a uniform initial stress
    elements = fem.GetSolidElements()
    if kind == 'mesh':
        [oMesh, nodes] = CreateSolidFEM(mbs, fem, material, linearKinematics=True, temperature=temperatures,
                                        initialStress=[S0]*(nPoints*len(elements)), **parameters)
        bodies = [oMesh]
        if loadFaces is not None:
            mSurface = mbs.AddMarker(MarkerSuperElementSurface(bodyNumber=oMesh, faces=fem.GetSolidElementFaceNodes(loadFaces)))
            mbs.AddLoad(LoadSurfacePressure(markerNumber=mSurface, pressure=1e6, pressureMode=exu.PressureMode.Follower))
    else: #the same elements as single ObjectSolidTetrahedron, which evaluate their integration points
        oMesh = None
        nodes = [mbs.AddNode(NodePoint(referenceCoordinates=list(p))) for p in positions]
        bodies = [mbs.AddObject(ObjectSolidTetrahedron(nodeNumbers=[nodes[k] for k in element], materialNumber=material,
                                                        linearKinematics=True, temperature=[temperatures[k] for k in element],
                                                        initialStress=S0*nPoints, **parameters)) for element in elements]
    if initial:
        for (k, p) in enumerate(positions):
            mbs.SetNodeParameter(nodes[k], 'initialCoordinates', [1e-3*cMath.sin(3*p[0] + p[1]), 2e-3*cMath.cos(2*p[2] + p[0]), 1e-3*p[0]*p[1]])
            mbs.SetNodeParameter(nodes[k], 'initialVelocities', [0.3*p[1], -0.2*p[2] + 0.1, 0.5*p[0]])
    tip = None
    if clamped:
        for body in bodies:
            mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=body)), loadVector=g))
        mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
        for k in fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]):
            for c in range(3):
                mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[k], coordinate=c))]))
        tip = nodes[fem.GetNodeAtPoint([L, 0.5*W, 0.5*H])]
    return (SC, mbs, oMesh, nodes, fem, tip)

def Matrices(mbs):
    """the residual, the Jacobians by positions and velocities and the mass matrix of the system, dense"""
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.linearSolver.solverType = exu.LinearSolverType.EXUdense
    settings.solution.file.write = False
    settings.timeIntegration.computeLoadsJacobian = 1 #the Jacobians below take the loads
    solver = exu.MainSolverImplicitSecondOrder()
    solver.InitializeSolver(mbs, settings)
    n = mbs.systemData.ODE2Size()
    solver.ComputeODE2RHS(mbs)
    result = [np.array(solver.GetSystemResidual())[:n]]
    for (factorODE2, factorODE2_t) in [(1, 0), (0, 1)]:
        solver.ComputeJacobianODE2RHS(mbs, scalarFactor_ODE2=factorODE2, scalarFactor_ODE2_t=factorODE2_t, scalarFactor_ODE1=0,
                                      computeLoadsJacobian=1)
        result.append(np.array(solver.GetSystemJacobian())[:n, :n])
    solver.ComputeMassMatrix(mbs)
    result.append(np.array(solver.GetSystemMassMatrix())[:n, :n])
    solver.FinalizeSolver(mbs, settings)
    return result

def Differences(a, b):
    return [np.max(np.abs(x - y))/max(1., np.max(np.abs(y))) for (x, y) in zip(a, b)]

result = 0
for meshOrder in [1, 2]:
    name = 'TET' + ('4' if meshOrder == 1 else '10')
    #%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #(1) the matrices of the elements against single elements
    differences = Differences(Matrices(System(meshOrder, 'mesh', initial=True)[1]), Matrices(System(meshOrder, 'elements', initial=True)[1]))
    exu.Print(name + ': mesh against single elements, relative differences of residual, Jacobians, mass matrix', differences)
    Check(max(differences) < 1e-13, 'mesh against single elements, ' + name + ': ' + str(differences))

    #%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #(2) a follower pressure on the face x = L: the residual against the evaluation at the points (numericalJacobian)
    fem = System(meshOrder, 'mesh')[4]
    faces = fem.GetSolidElementFaces(fem.GetNodesInPlane([L, 0, 0], [1, 0, 0]))
    [constant, points] = [Matrices(System(meshOrder, 'mesh', initial=True, loadFaces=faces,
                                          numericalJacobian=numerical)[1]) for numerical in [False, True]]
    differences = Differences(constant, points)
    exu.Print(name + ': with pressure, against numericalJacobian, relative differences of residual, Jacobians, mass matrix', differences)
    Check(differences[0] < 1e-13 and max(differences[1:3]) < 1e-5 and differences[3] == 0, 'with pressure against numericalJacobian, ' + name + ': ' + str(differences))

    #%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #(3) the clamped block under gravity, static and dynamic, against the single elements
    (tips, states) = ([], [])
    for kind in ['mesh', 'elements']:
        (SC, mbs, oMesh, nodes, fem, tip) = System(meshOrder, kind, clamped=True)
        mbs.Assemble()
        settings = exu.SimulationSettings()
        settings.solution.file.write = False
        settings.staticSolver.verboseMode = 0
        settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
        mbs.SolveStatic(settings)
        uStatic = mbs.GetNodeOutput(tip, exu.OutputVariableType.Displacement)[2]
        qStatic = np.array(mbs.systemData.GetODE2Coordinates())
        settings.timeIntegration.numberOfSteps = 50
        settings.timeIntegration.endTime = 5e-3
        settings.timeIntegration.verboseMode = 0
        settings.solution.storeInternal = not testIsActive and kind == 'mesh' #for the SolutionViewer
        settings.solution.file.writePeriod = 1e-4
        mbs.SolveDynamic(settings)
        uDynamic = mbs.GetNodeOutput(tip, exu.OutputVariableType.Displacement)[2]
        tips.append([uStatic, uDynamic])
        states.append([qStatic, np.array(mbs.systemData.GetODE2Coordinates())])
        if not testIsActive and kind == 'mesh' and meshOrder == 2:
            SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StressLocal
            SC.visualizationSettings.contour.outputVariableComponent = 0
            SC.visualizationSettings.bodies.deformationScaleFactor = 1000
            SC.visualizationSettings.nodes.show = False
            SC.visualizationSettings.connectors.show = False
            mbs.SolutionViewer()
    differences = [np.max(np.abs(states[0][i] - states[1][i]))/np.max(np.abs(states[1][i])) for i in range(2)]
    exu.Print(name + ': static and dynamic tip displacement', tips[0], ', relative differences of the coordinates to the single elements', differences)
    Check(differences[0] < 1e-12 and differences[1] < 1e-9, 'mesh against single elements, static and dynamic, ' + name + ': ' + str(differences))
    result += tips[0][0] + tips[0][1]

    #%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #(4) a changed temperature and a changed material act on the matrices of the elements
    (SC, mbs, oMesh, nodes, fem, tip) = System(meshOrder, 'mesh', initial=True)
    first = Matrices(mbs)
    positions = fem.GetNodePositionsAsArray()
    mbs.SetObjectParameter(oMesh, 'temperature', [Temperature(p) + 30 for p in positions])
    mbs.SetMaterialParameter(mbs.GetObjectParameter(oMesh, 'materialNumbers')[0], 'youngsModulus', 2*E)
    changed = Matrices(mbs)
    (SC, mbs, oMesh, nodes, fem, tip) = System(meshOrder, 'mesh', initial=True)
    mbs.SetObjectParameter(oMesh, 'temperature', [Temperature(p) + 30 for p in positions])
    mbs.SetMaterialParameter(mbs.GetObjectParameter(oMesh, 'materialNumbers')[0], 'youngsModulus', 2*E)
    mbs.Assemble()
    differences = Differences(changed, Matrices(mbs))
    exu.Print(name + ': changed temperature and material against a new system, relative differences', differences,
              ', the residual changed by', Differences([changed[0]], [first[0]])[0])
    Check(max(differences) == 0 and Differences([changed[0]], [first[0]])[0] > 1e-3, 'changed temperature and material, ' + name + ': ' + str(differences))

exu.Print('solidFEMLinearStiffnessTest: failed checks =', failed)
result += failed
exu.Print('solution of solidFEMLinearStiffnessTest=', result)
exu.sys['testResult'] = result
