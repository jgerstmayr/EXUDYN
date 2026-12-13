#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The scaling of the constraint equations by the stiffness of the coordinates, linearSolver.scaleConstraints:
#           a steel block of ObjectSolidFEM, clamped at x = 0 by CoordinateConstraint, under gravity and a tip load;
#           static solver, generalized-alpha with a large step and Radau5, with EigenSparse and EXUdense, each with
#           and without the scaling. The constraint error is the largest clamped coordinate relative to the largest
#           coordinate: with the scaling at round-off (0 to 3e-13), without it 6e-8 to 1e-4, and the tip displacements
#           of the settings differ by as much; with the scaling, EigenSparse and EXUdense agree to 5e-12 (static) and
#           9e-10 (generalized-alpha, one Newton iteration per step).
#           The result is the number of failed checks plus the tip displacements of the scaled runs.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-04
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import numpy as np
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM

testIsActive = exu.sys.get('testIsActive', False) #run alone: the SolutionViewer of the dynamic block

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('constraintScalingStiffTest: FAILED: ' + message)
        failed += 1

(L, W, H) = (1., 0.2, 0.2)
(density, E, nu) = (7850., 2.1e11, 0.3)
g = [0, 0, -9.81]

def System():
    """the block, clamped at x = 0, under gravity and a tip load"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = mbs.AddMaterial(MaterialSolidBasic(density=density, youngsModulus=E, poissonsRatio=nu))
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[L, W, H], divisions=[8, 2, 2], elementType='Tet10', transformation=exu.HT(translation=[0, -0.5*W, -0.5*H]))
    [oMesh, nodes] = CreateSolidFEM(mbs, fem, material, linearKinematics=True)
    mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=oMesh)), loadVector=g))
    tip = nodes[fem.GetNodeAtPoint([L, 0.5*W, 0.5*H])]
    mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=tip)), loadVector=[0, 2e5, -5e5]))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    clampedNodes = fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])
    for k in clampedNodes:
        for c in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[k], coordinate=c))]))
    mbs.Assemble()
    clamped = [mbs.GetNodeODE2Index(nodes[k]) + c for k in clampedNodes for c in range(3)] #the clamped coordinates
    return (SC, mbs, tip, clamped)

def Solve(solver, linearSolver, scaleConstraints, storeSolution=False):
    """the constraint error and the tip displacement of one run"""
    (SC, mbs, tip, clamped) = System()
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.solution.storeInternal = storeSolution
    settings.linearSolver.solverType = linearSolver
    settings.linearSolver.scaleConstraints = scaleConstraints
    settings.staticSolver.verboseMode = 0
    settings.timeIntegration.verboseMode = 0
    if solver == 'static':
        mbs.SolveStatic(settings)
    else:
        settings.timeIntegration.endTime = 0.05
        settings.timeIntegration.numberOfSteps = 5 #h = 0.01, far beyond the eigenperiods of the block
        settings.timeIntegration.automaticStepSize = False #Radau5 would resolve the vibrations of the block
        settings.timeIntegration.newton.relativeTolerance = 1e-10
        mbs.SolveDynamic(settings, solverType=solver)
    q = np.array(mbs.systemData.GetODE2Coordinates())
    error = np.max(np.abs(q[clamped])) / np.max(np.abs(q))
    return (error, np.array(mbs.GetNodeOutput(tip, exu.OutputVariableType.Displacement)), mbs)

result = 0
tips = {} #the tip of the scaled run per solver
for (solver, linearSolver) in [('static', exu.LinearSolverType.EigenSparse), ('static', exu.LinearSolverType.EXUdense),
                               (exu.DynamicSolverType.GeneralizedAlpha, exu.LinearSolverType.EigenSparse),
                               (exu.DynamicSolverType.GeneralizedAlpha, exu.LinearSolverType.EXUdense),
                               (exu.DynamicSolverType.Radau5, exu.LinearSolverType.EigenSparse)]:
    (errorScaled, tipScaled, mbs) = Solve(solver, linearSolver, True)
    (errorUnscaled, tipUnscaled, mbs) = Solve(solver, linearSolver, False)
    name = str(solver).replace('DynamicSolverType.', '') + ', ' + str(linearSolver).replace('LinearSolverType.', '')
    difference = np.max(np.abs(tipScaled - tipUnscaled)) / np.max(np.abs(tipScaled))
    exu.Print(name + ': constraint error scaled %.3g, unscaled %.3g; tip displacement' % (errorScaled, errorUnscaled),
              tipScaled, ', relative difference of the settings %.3g' % difference)
    Check(errorScaled < 1e-12, name + ': constraint error with scaling ' + str(errorScaled))
    if str(solver) in tips: #the scaled runs of EigenSparse and EXUdense agree
        differenceSolvers = np.max(np.abs(tipScaled - tips[str(solver)])) / np.max(np.abs(tipScaled))
        exu.Print('  EigenSparse against EXUdense with scaling: relative difference %.3g' % differenceSolvers)
        Check(differenceSolvers < 1e-8, name + ': EigenSparse and EXUdense differ by ' + str(differenceSolvers))
    tips[str(solver)] = tipScaled
    result += np.sum(tipScaled)

result += failed
if not testIsActive: #the block in the renderer, generalized-alpha
    (error, tip, mbs) = Solve(exu.DynamicSolverType.GeneralizedAlpha, exu.LinearSolverType.EigenSparse, True, storeSolution=True)
    mbs.SolutionViewer()

exu.Print('solution of constraintScalingStiffTest=', result)
exu.sys['testResult'] = result
