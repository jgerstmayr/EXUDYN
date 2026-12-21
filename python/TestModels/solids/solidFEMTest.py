#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectSolidFEM (#3531), the mesh of solid tetrahedra, on the Abaqus block meshes C3D4 and C3D10 (4 x 1 x 1,
#           steel): the mesh against the same elements as single ObjectSolidTetrahedron - residual, Jacobian and mass
#           matrix at a deformed, moving state, and a dynamic run -; the linear limit - the tangent at the reference
#           configuration and the mass matrix, lumped for C3D4 and consistent for C3D10 as Abaqus gives them - against
#           the stiffness and mass matrices of Abaqus, and the eigenfrequencies; the mesh on 1 and 4 threads, its tasks in the parallel loops; the mass by MarkerBodyMass
#           and gravity by LoadMassProportional; an inactive single element as a view of the mesh; explicit
#           integration with lumped mass and the mass inverse per body. The result is the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-16
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import os
import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM, CreateSolidElementsFromFEM
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform
import numpy as np

testIsActive = exu.sys.get('testIsActive', False) #run alone: the renderer and the SolutionViewer of the swinging block

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidFEMTest: FAILED: ' + message)
        failed += 1

fileDir = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'testData', 'abaqus')
density, youngsModulus, poissonsRatio = 2900., 2e11, 0.3 #the material of the Abaqus files

def Deformed(p): #a smooth deformation of the block, about 1 % strain
    return 0.01*np.array([cMath.sin(p[0] + 0.3*p[1]), 0.5*cMath.cos(2*p[2] + p[0]) - 0.5, 0.2*p[0]*p[1]])
def Moving(p):
    return np.array([0.3*p[1], -0.2*p[2] + 0.1, 0.5*p[0]])

def System(fem, kind, initial=False, damping=None, **parameters):
    """the block as mesh ('mesh') or as active single elements ('elements'), in a deformed, moving state if initial"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = mbs.AddMaterial(MaterialSolidNeoHooke(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio,
                                                     damping=LawDampingRayleigh() if damping is None else damping))
    nodes = []
    for p in fem.GetNodePositionsAsArray():
        nodes.append(mbs.AddNode(NodePoint(referenceCoordinates=list(p), initialCoordinates=list(Deformed(p)) if initial else [0, 0, 0],
                                           initialVelocities=list(Moving(p)) if initial else [0, 0, 0])))
    if kind == 'mesh':
        [oMesh, nodes] = CreateSolidFEM(mbs, fem, material, nodeNumbers=nodes, **parameters)
        objects = [oMesh]
    else:
        objects = [mbs.AddObject(ObjectSolidTetrahedron(nodeNumbers=[nodes[k] for k in element], materialNumber=material, **parameters))
                   for element in fem.GetSolidElements()]
    return (SC, mbs, objects, nodes)

def Matrices(mbs):
    """the residual, the Jacobians by positions and velocities and the mass matrix of the system, dense"""
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.linearSolver.solverType = exu.LinearSolverType.EXUdense
    settings.solution.file.write = False
    solver = exu.MainSolverImplicitSecondOrder()
    solver.InitializeSolver(mbs, settings)
    n = mbs.systemData.ODE2Size()
    solver.ComputeODE2RHS(mbs)
    result = [np.array(solver.GetSystemResidual())[:n]]
    for (factorODE2, factorODE2_t) in [(1, 0), (0, 1)]:
        solver.ComputeJacobianODE2RHS(mbs, scalarFactor_ODE2=factorODE2, scalarFactor_ODE2_t=factorODE2_t, scalarFactor_ODE1=0)
        result.append(np.array(solver.GetSystemJacobian())[:n, :n])
    solver.ComputeMassMatrix(mbs)
    result.append(np.array(solver.GetSystemMassMatrix())[:n, :n])
    return result

def DynamicSettings(steps=10, endTime=2e-4, threads=1):
    settings = exu.SimulationSettings()
    settings.timeIntegration.numberOfSteps = steps
    settings.timeIntegration.endTime = endTime
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.newton.useModifiedNewton = True
    settings.timeIntegration.newton.modifiedNewtonInLocalFrame = False #the mesh nodes get a local frame, the single elements none: the same iteration in both runs
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    settings.solution.file.write = False
    settings.parallel.numberOfThreads = threads
    settings.parallel.useLoadBalancing = False
    return settings

for element in ['C3D4', 'C3D10']:
    fem = FEMmodel()
    fem.ImportFromAbaqusInputFile(os.path.join(fileDir, 'block' + element + '.inp'), typeName='Instance', name='rotor-1')
    nElements = len(fem.GetSolidElements())

    #%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #the mesh against the single elements, at a deformed and moving state, with Rayleigh damping
    damping = LawDampingRayleigh(alpha=0.5, beta=1e-5)
    mesh = Matrices(System(fem, 'mesh', initial=True, damping=damping)[1])
    single = Matrices(System(fem, 'elements', initial=True, damping=damping)[1])
    differences = [np.max(np.abs(a - b))/max(1., np.max(np.abs(b))) for (a, b) in zip(mesh, single)]
    exu.Print(element, nElements, 'elements: mesh against single elements, relative differences of residual, Jacobians, mass matrix', differences)
    Check(max(differences) < 1e-13, 'mesh against single elements, ' + element)

    #%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #the linear limit: the tangent and the mass matrix in the reference configuration against Abaqus; the mass of
    #Abaqus is lumped for C3D4 (the row sums, rho V/4 per node) and consistent for C3D10
    def ReadAbaqusMatrix(fileName): #the rows, columns (1-based) and values of a matrix file of Abaqus, dense
        data = np.loadtxt(os.path.join(fileDir, fileName))
        matrix = np.zeros((3*fem.NumberOfNodes(), 3*fem.NumberOfNodes()))
        np.add.at(matrix, (data[:, 0].astype(int) - 1, data[:, 1].astype(int) - 1), data[:, 2])
        return matrix
    (KAbaqus, MAbaqus) = (ReadAbaqusMatrix('block' + element + '_STIF1.mtx'), ReadAbaqusMatrix('block' + element + '_MASS1.mtx'))
    [residual, tangent, unused, massMatrix] = Matrices(System(fem, 'mesh', lumpedMass=(element == 'C3D4'))[1])
    differenceK = np.max(np.abs(-tangent - KAbaqus))/np.max(np.abs(KAbaqus))
    differenceM = np.max(np.abs(massMatrix - MAbaqus))/np.max(np.abs(MAbaqus))
    #the eigenfrequencies of the free block, the six rigid body modes left out; symmetric with the Cholesky factor of M
    def Frequencies(K, M):
        Linv = np.linalg.inv(np.linalg.cholesky(M))
        return np.sqrt(np.abs(np.linalg.eigvalsh(Linv @ (0.5*(K + K.T)) @ Linv.T)))[6:16]/(2*np.pi)
    frequencies = Frequencies(-tangent, massMatrix)
    frequenciesAbaqus = Frequencies(KAbaqus, MAbaqus)
    differenceF = np.max(np.abs(frequencies - frequenciesAbaqus)/frequenciesAbaqus)
    exu.Print(element, ': against Abaqus, relative differences of stiffness', differenceK, ', mass', differenceM,
              ', eigenfrequencies', differenceF, '; first frequency', frequencies[0], 'Hz')
    Check(differenceK < 1e-12, 'stiffness against Abaqus, ' + element)
    Check(differenceM < 1e-12, 'mass against Abaqus, ' + element)
    Check(differenceF < 1e-10, 'eigenfrequencies against Abaqus, ' + element)

    #%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #a dynamic run of the mesh against the single elements; the mesh on 1 and 4 threads, in tasks of 16 elements
    results = []
    for (kind, threads) in [('elements', 1), ('mesh', 1), ('mesh', 4)]:
        (SC, mbs, objects, nodes) = System(fem, kind, initial=True, **({'elementsPerTask': 16} if kind == 'mesh' else {}))
        mbs.Assemble()
        mbs.SolveDynamic(DynamicSettings(threads=threads))
        results.append(np.array(mbs.systemData.GetODE2Coordinates()))
    differenceRun = np.max(np.abs(results[1] - results[0]))/np.max(np.abs(results[0]))
    differenceThreads = np.max(np.abs(results[2] - results[1]))/np.max(np.abs(results[1]))
    exu.Print(element, ': dynamic run, relative difference mesh against single elements', differenceRun, ', 4 threads against 1', differenceThreads)
    Check(differenceRun < 1e-10, 'dynamic run of mesh and single elements, ' + element)
    Check(differenceThreads < 1e-12, 'the mesh on 4 threads, ' + element)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the C3D10 block clamped at x = 0 under gravity: the mass by MarkerBodyMass, the reaction forces, a view of an element
(SC, mbs, objects, nodes) = System(fem, 'mesh')
oMesh = objects[0]
mMesh = mbs.AddMarker(MarkerBodyMass(bodyNumber=oMesh))
g = [0, 0, -9.81]
mbs.AddLoad(LoadMassProportional(markerNumber=mMesh, loadVector=g))
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
clamped = fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])
constraints = [mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[k], coordinate=c))]))
               for k in clamped for c in range(3)]
[views, localPosition] = CreateSolidElementsFromFEM(mbs, oMesh, point=[1.03, 0.41, 0.52]) #a view, for its stress
mbs.Assemble()
mass = np.sum(np.array(mbs.ComputeItem(oMesh, exu.ComputeItemType.MassWeightedPositionJacobian))[0])
exu.Print('mass of the block', mass, '; density times volume', density*4)
Check(abs(mass - density*4) < 1e-9*density*4, 'the mass of the block')
settings = exu.SimulationSettings()
settings.staticSolver.verboseMode = 0
settings.solution.file.write = False
settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
mbs.SolveStatic(settings)
reaction = sum(mbs.GetObjectOutput(c, exu.OutputVariableType.Force) for c in constraints[2::3])
exu.Print('vertical reaction force', reaction, '; weight', mass*g[2])
Check(abs(reaction - mass*g[2]) < 1e-8*abs(mass*g[2]), 'the reaction force of the weight') #the force on the ground (marker 0), the weight
#the deflection of the tip and the bending stress at the point of the view against the Euler-Bernoulli beam of the
#block, clamped at x = 0, length 4, square section 1 x 1, line load rho g; the coarse mesh and the shear give some %
(L, q, I) = (4., density*9.81, 1/12)
deflectionBeam = q*L**4/(8*youngsModulus*I)
point = [1.03, 0.41, 0.52]
stressBeam = q*(L - point[0])**2/2*(point[2] - 0.5)/I #the bending moment times the distance to the neutral axis
tipDisplacement = mbs.GetNodeOutput(nodes[fem.GetNodeAtPoint([4, 0, 0])], exu.OutputVariableType.Displacement)
stressView = mbs.GetObjectOutputBody(views[0], exu.OutputVariableType.StressLocal, localPosition)
stressMesh = mbs.GetObjectOutputSuperElement(oMesh, exu.OutputVariableType.StressLocal, int(clamped[0]))
exu.Print('tip deflection', tipDisplacement[2], ', beam', -deflectionBeam, '; S_xx of the view', stressView[0], ', beam', stressBeam,
          '; S_xx at a clamped node, averaged', stressMesh[0])
Check(abs(-tipDisplacement[2]/deflectionBeam - 1) < 0.05, 'the deflection against the beam')
Check(abs(stressView[0]/stressBeam - 1) < 0.2, 'the stress of the view against the beam')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#explicit integration with lumped mass: the mass inverse per body against the global mass matrix
results = []
for inversePerBody in [False, True]:
    (SC, mbs, objects, nodes) = System(fem, 'mesh', initial=True, lumpedMass=True)
    mbs.Assemble()
    settings = DynamicSettings(steps=50, endTime=1e-5)
    settings.timeIntegration.explicit.computeMassMatrixInversePerBody = inversePerBody
    mbs.SolveDynamic(settings, solverType=exu.DynamicSolverType.RK44)
    results.append(np.array(mbs.systemData.GetODE2Coordinates()))
differenceExplicit = np.max(np.abs(results[1] - results[0]))/np.max(np.abs(results[0]))
exu.Print('explicit, lumped mass: the mass inverse per body against the global mass matrix', differenceExplicit)
Check(differenceExplicit < 1e-12, 'the mass inverse per body')

if not testIsActive: #the block swinging under gravity, the stress as contour
    (SC, mbs, objects, nodes) = System(fem, 'mesh')
    mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=objects[0])), loadVector=[0, 0, -9.81e4]))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for k in fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]):
        for c in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[k], coordinate=c))]))
    mbs.Assemble()
    settings = DynamicSettings(steps=200, endTime=0.02, threads=4)
    settings.solution.storeInternal = True #for the SolutionViewer
    settings.solution.file.writePeriod = 1e-4
    SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StressLocal
    SC.visualizationSettings.contour.outputVariableComponent = 0
    mbs.SolveDynamic(settings)
    mbs.SolutionViewer()

exu.Print('failed checks:', failed)
u = failed
exu.Print('solution of solidFEMTest=', u)
exu.sys['testResult'] = u
