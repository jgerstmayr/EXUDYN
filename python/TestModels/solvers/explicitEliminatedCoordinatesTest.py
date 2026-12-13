#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The explicit solvers eliminate the coordinates fixed by CoordinateConstraint to the ground also from the
#           mass matrix: a cantilever of ANCFCable2D elements, clamped by constraints on the position and the slope of
#           its first node, whose consistent mass matrix couples the slope with the positions, falls under gravity.
#           The tip displacement of RK44 and DOPRI5 agrees with the implicit trapezoidal rule; with the full mass
#           matrix solved and the eliminated accelerations set to 0 afterwards, it differed by 7 %.
#           Run alone, it shows the cantilever of the RK44 run in the SolutionViewer.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-22
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
testIsActive = exu.sys.get('testIsActive', False)

errors = 0 #the number of failed checks

def Check(condition, text):
    global errors
    if not condition:
        errors += 1
        exu.Print('explicitEliminatedCoordinatesTest: FAILED:', text)

L = 2.          #the length of the cantilever
nElements = 8
EA = 2e5        #axial stiffness
EI = 50         #bending stiffness
rhoA = 0.78     #mass per length
g = 9.81

def TipDisplacement(solverType, numberOfSteps, sparse):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[1, -0.5, -0.05], size=3)])
    lElem = L/nElements
    nodes = [mbs.AddNode(Point2DS1(referenceCoordinates=[i*lElem, 0, 1, 0])) for i in range(nElements + 1)]
    for i in range(nElements):
        cable = mbs.AddObject(Cable2D(length=lElem, massPerLength=rhoA, bendingStiffness=EI, axialStiffness=EA,
                                      nodeNumbers=[nodes[i], nodes[i + 1]]))
        mbs.AddLoad(Gravity(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=cable)), loadVector=[0, -g, 0]))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for coordinate in [0, 1, 3]: #the position and the y-slope of the first node
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[0], coordinate=coordinate))]))
    mbs.Assemble()

    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.numberOfSteps = numberOfSteps
    simulationSettings.timeIntegration.endTime = 0.2
    simulationSettings.timeIntegration.verboseMode = 0
    simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 1 #the trapezoidal rule, no numerical damping
    simulationSettings.timeIntegration.newton.useModifiedNewton = True
    if sparse:
        simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    show = (not testIsActive and solverType == exu.DynamicSolverType.RK44 and not sparse)
    simulationSettings.solution.file.write = False
    simulationSettings.solution.storeInternal = show #for the SolutionViewer
    simulationSettings.solution.file.writePeriod = 0.002
    mbs.SolveDynamic(simulationSettings, solverType=solverType)
    if show:
        SC.visualizationSettings.openGL.light0.shadow = 0.3
        mbs.SolutionViewer()
    return mbs.GetNodeOutput(nodes[-1], exu.OutputVariableType.Displacement)[1]

yImplicit = TipDisplacement(exu.DynamicSolverType.TrapezoidalIndex2, 4000, False)
results = {}
for (name, solverType) in [('RK44', exu.DynamicSolverType.RK44), ('DOPRI5', exu.DynamicSolverType.DOPRI5)]:
    for sparse in [False, True]:
        y = TipDisplacement(solverType, 4000, sparse)
        results[name + (' sparse' if sparse else '')] = y
        Check(abs(y - yImplicit) < 1e-4*abs(yImplicit), name + ' (sparse=' + str(sparse) + '): tip ' + str(y) + ' against implicit ' + str(yImplicit))
exu.Print('explicitEliminatedCoordinatesTest: errors', errors, ', implicit tip', yImplicit, ', explicit', results)

exu.sys['testResult'] = errors + round(yImplicit, 8) + round(results['RK44'], 8)
