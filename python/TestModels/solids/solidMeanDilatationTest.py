#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  meanDilatation of ObjectSolidTetrahedron and ObjectSolidFEM (#3544): the volumetric energy of a
#           Mooney-Rivlin material with the mean dilatation of the element instead of J at each point. (1) The analytic
#           Jacobian against numericalJacobian=True at a deformed, moving state of a cube of six TET4 and TET10, with
#           Rayleigh damping. (2) The forces are the derivative of the strain energy. (3) A nearly incompressible
#           cantilever (K = 1000 mu) of TET10, 16 x 2 x 2 cells, under a small end load: the deflection against the
#           beam theory, which the element without mean dilatation underestimates (locking). (4) A material without the isochoric and
#           volumetric parts is refused. The result is the number of failed checks.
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
import exudyn.graphics as graphics
import numpy as np
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
from itertools import permutations

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidMeanDilatationTest: FAILED: ' + message)
        failed += 1

density = 100.
c10, c01, K = 200., 50., 3000.

def Cube(mbs, order, material, initial, velocity, **parameters):
    """the unit cube of six tetrahedra; TET10 with the mid nodes on the edges"""
    points = [np.array([i % 2, (i//2) % 2, i//4], dtype=float) for i in range(8)]
    nodes = {}
    def Node(p):
        key = tuple(np.round(p, 12))
        if key not in nodes:
            nodes[key] = mbs.AddNode(NodePoint(referenceCoordinates=list(p), initialCoordinates=list(initial(p)),
                                               initialVelocities=list(velocity(p))))
        return nodes[key]
    elements = []
    for (a, b, c) in permutations([0, 1, 2]):
        corners = [0, 2**a, 2**a + 2**b, 7]
        X = np.array([points[i] for i in corners])
        if np.linalg.det((X[1:] - X[0]).T) < 0:
            corners[1], corners[2] = corners[2], corners[1]
        P = [points[i] for i in corners]
        nodeNumbers = [Node(p) for p in P]
        if order == 2:
            nodeNumbers += [Node(0.5*(P[i] + P[j])) for (i, j) in [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)]]
        elements.append(mbs.AddObject(ObjectSolidTetrahedron(nodeNumbers=nodeNumbers, materialNumber=material, **parameters)))
    return elements

def Deformed(p):
    return np.diag([0.1, -0.1, 0.05]) @ p + 0.02*np.array([cMath.sin(5*p[k] + k + 1) for k in range(3)])
def Moving(p):
    return np.array([0.3*p[1], -0.2*p[2] + 0.1, 0.5*p[0]])

def Model(order, material, **parameters):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    elements = Cube(mbs, order, mbs.AddMaterial(material), Deformed, Moving, **parameters)
    mbs.Assemble()
    return SC, mbs, elements

def Jacobians(order, material, numericalJacobian):
    SC, mbs, elements = Model(order, material, meanDilatation=True, numericalJacobian=numericalJacobian)
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.linearSolver.solverType = exu.LinearSolverType.EXUdense
    solver = exu.MainSolverImplicitSecondOrder()
    solver.InitializeSolver(mbs, settings)
    n = mbs.systemData.ODE2Size()
    result = []
    for (factorODE2, factorODE2_t) in [(1, 0), (0, 1)]:
        solver.ComputeJacobianODE2RHS(mbs, scalarFactor_ODE2=factorODE2, scalarFactor_ODE2_t=factorODE2_t, scalarFactor_ODE1=0)
        result.append(np.array(solver.GetSystemJacobian())[:n, :n])
    return result

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the analytic Jacobian against the numerical one
damping = LawDampingRayleigh(alpha=0.3, beta=0.02)
materials = [('MooneyRivlin', MaterialSolidMooneyRivlin(density=density, c10=c10, c01=c01, bulkModulus=K)),
             ('MooneyRivlin damped', MaterialSolidMooneyRivlin(density=density, c10=c10, c01=c01, bulkModulus=K, damping=damping))]
for order in [1, 2]:
    for (name, material) in materials:
        analytic = Jacobians(order, material, False)
        numerical = Jacobians(order, material, True)
        for (k, what) in enumerate(['coordinates', 'velocities']):
            scale = np.max(np.abs(numerical[k]))
            difference = np.max(np.abs(analytic[k] - numerical[k]))/scale if scale != 0 else np.max(np.abs(analytic[k]))
            Check(difference < 1e-7, 'Jacobian by the ' + what + ', ' + name + ', order ' + str(order) + ': ' + str(difference))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the forces are the derivative of the strain energy: the work of a small virtual displacement
result = 0.
for order in [1, 2]:
    SC, mbs, elements = Model(order, materials[0][1], meanDilatation=True)
    def Energy():
        return sum(mbs.GetObjectOutputBody(e, exu.OutputVariableType.PotentialEnergy, [0, 0, 0]) for e in elements)
    q0 = np.array(mbs.systemData.GetODE2Coordinates())
    solver = exu.MainSolverStatic()
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    solver.InitializeSolver(mbs, settings)
    solver.ComputeODE2RHS(mbs)
    rhs = -np.array(solver.GetSystemResidual())[:len(q0)] #the right-hand side is minus the elastic forces
    energy0 = Energy()
    h = 1e-6
    maxError = 0.
    for i in range(0, len(q0), max(1, len(q0)//12)):
        q = np.array(q0); q[i] += h; mbs.systemData.SetODE2Coordinates(q)
        ePlus = Energy()
        q[i] -= 2*h; mbs.systemData.SetODE2Coordinates(q)
        eMinus = Energy()
        mbs.systemData.SetODE2Coordinates(q0)
        maxError = max(maxError, abs((ePlus - eMinus)/(2*h) - rhs[i]))
    scale = max(np.max(np.abs(rhs)), 1.)
    Check(maxError/scale < 1e-5, 'the forces are the derivative of the energy, order ' + str(order) + ': ' + str(maxError/scale))
    result += energy0

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) a nearly incompressible cantilever: locking without the mean dilatation
L, a = 1., 0.1
mu = 2*(c10 + 0)
def TipDeflection(meanDilatation, show=False):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[L, a, a], divisions=[16, 2, 2], elementType='Tet10', transformation=exu.HT(translation=[0, -a/2, -a/2]))
    material = mbs.AddMaterial(MaterialSolidMooneyRivlin(density=density, c10=c10, c01=0, bulkModulus=1000*mu))
    [oBar, nodes] = CreateSolidFEM(mbs, fem, material, meanDilatation=meanDilatation)
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for k in fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]):
        for c in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[k], coordinate=c))]))
    endFace = fem.GetNodesInPlane([L, 0, 0], [1, 0, 0])
    weights = fem.GetNodeWeightsFromSurfaceAreas(endFace)
    mEnd = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oBar, meshNodeNumbers=endFace, weightingFactors=weights))
    E = 3*mu #incompressible
    P = 1e-4*E*a**4/12/L**2 #a small deflection
    mbs.AddLoad(LoadForceVector(markerNumber=mEnd, loadVector=[0, 0, -P]))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    settings.solution.file.write = False
    settings.solution.storeInternal = show #for the SolutionViewer
    settings.staticSolver.verboseMode = 0
    mbs.SolveStatic(settings)
    if show: #run alone: the deflection magnified, the stress xx as contour colors
        SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StressLocal
        SC.visualizationSettings.contour.outputVariableComponent = 0
        SC.visualizationSettings.bodies.deformationScaleFactor = 1000
        SC.visualizationSettings.nodes.show = False
        mbs.SolutionViewer()
    deflection = -mbs.GetMarkerOutput(mEnd, exu.OutputVariableType.Displacement)[2]
    beam = P*L**3/(3*E*a**4/12)
    return deflection/beam

ratioLocked = TipDeflection(False)
ratioMean = TipDeflection(True)
exu.Print('cantilever, K = 1000 mu: deflection / beam theory without mean dilatation', ratioLocked, ', with', ratioMean)
#the converged ratio is about 0.99 (meshes of 32 x 4 x 4 cells: 0.996 with, 0.972 without the mean dilatation, which
#converges from above, as its single pressure per element leaves a coarse mesh too soft)
Check(abs(ratioMean - 0.99) < 0.05, 'the mean dilatation removes the locking: ' + str(ratioMean))
Check(abs(ratioLocked - 0.99) > abs(ratioMean - 0.99), 'the element without mean dilatation locks: ' + str(ratioLocked))
result += round(ratioMean, 6) #a solve of a nearly incompressible model: the last digits differ between the modules

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) a law without isochoric and volumetric parts is refused
try:
    SC, mbs, elements = Model(2, MaterialSolidNeoHooke(density=density, youngsModulus=1000., poissonsRatio=0.3), meanDilatation=True)
    mbs.GetObjectOutputBody(elements[0], exu.OutputVariableType.PotentialEnergy, [0, 0, 0])
    Check(False, 'meanDilatation with MaterialSolidNeoHooke raises')
except Exception as e:
    Check('MooneyRivlin' in str(e), 'the error names MaterialSolidMooneyRivlin: ' + str(e)[:200])

if not testIsActive:
    TipDeflection(True, show=True)

exu.Print('solidMeanDilatationTest: failed checks:', failed)
result += failed
exu.Print('solution of solidMeanDilatationTest=', result)
exu.sys['testResult'] = result
