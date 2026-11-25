#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Performance of ObjectSolidFEM (#3531), a mesh of nonlinear tetrahedra: a block 4 x 1 x 1 of aluminium,
#           clamped at x = 0, swinging under gravity, as TET4 (24 000 elements, 14 883 coordinates) and as TET10 (3000
#           elements, 14 883 coordinates), 10 steps of the generalized-alpha method with modified Newton and
#           EigenSparse, on 1 and on 8 threads: the mesh gives the parallel loops one task per 64 elements (#3530).
#
# Author:   Johannes Gerstmayr
# Date:     2026-11-16
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.itemInterface import *
from exudyn.utilities import *
from exudyn.FEM import FEMinterface
from exudyn.FEM.nonlinear import CreateSolidFEM
import numpy as np

import testRunnerTools

testIsActive = exu.sys.get('testIsActive', True)

runs = [{'order': 1, 'divisions': [40, 10, 10], 'threads': 1},
        {'order': 1, 'divisions': [40, 10, 10], 'threads': 8},
        {'order': 2, 'divisions': [20, 5, 5], 'threads': 1},
        {'order': 2, 'divisions': [20, 5, 5], 'threads': 8}]

for run in runs:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    fem = FEMinterface()
    fem.CreateTetrahedralBlockMesh(size=[4, 1, 1], divisions=run['divisions'], meshOrder=run['order'])
    aluminium = mbs.AddMaterial(MaterialSolidNeoHooke(density=2700, youngsModulus=7e10, poissonsRatio=0.33))
    [oMesh, nodes] = CreateSolidFEM(mbs, fem, aluminium)
    mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=oMesh)), loadVector=[0, 0, -9.81]))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for k in fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]):
        for c in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[k], coordinate=c))]))
    tipNode = nodes[fem.GetNodeAtPoint([4, 0, 0])]
    mbs.Assemble()

    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.numberOfSteps = 10
    simulationSettings.timeIntegration.endTime = 1e-3
    simulationSettings.timeIntegration.verboseMode = 1
    simulationSettings.timeIntegration.newton.useModifiedNewton = True
    simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    simulationSettings.parallel.numberOfThreads = run['threads']
    simulationSettings.solution.file.write = False
    simulationSettings.show.computationTime = True #the solver sub-timers (#3078)
    mbs.SolveDynamic(simulationSettings)

    result = abs(mbs.GetNodeOutput(tipNode, exu.OutputVariableType.Displacement)[2])
    runName = 'perfSolidFEM:tet' + ('4' if run['order'] == 1 else '10') + '-threads' + str(run['threads'])
    exu.Print('result ' + runName + '=', result)
    testRunnerTools.AddTiming(runName, mbs, result)

exu.sys['testResult'] = result
