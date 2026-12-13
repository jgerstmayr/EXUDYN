#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The Newton iteration at the round-off level of its residual: a mass hangs on three stiff springs (10^9 N/m) far
#           from the origin (100 m), so that its force is evaluated to about 10^9 * 100 * eps = 2e-5 N, far above
#           newton.absoluteTolerance. With newton.roundOffFactor = 0 the static solve does not converge; with the
#           default the stagnation at the round-off level is accepted, counted as the event newtonRoundOff of
#           exudyn.diagnostics.solver, and the static and the dynamic solution give the analytic sag m g / k; the
#           dynamic solve with roundOffFactor = 0 stops at the minimum step size.
#           The result is the number of passed checks plus the sag in micrometers.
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

checks = []
mass, k, g, x0 = 1., 1e9, 9.81, 100.
sagExact = mass*g/k

def Model(initialSag=0.):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[x0, 0, 0], normal=[0, 0, 1], size=2)])
    mass0 = mbs.CreateMassPoint(referencePosition=[x0, 0, 0], initialDisplacement=[0, -initialSag, 0], mass=mass, gravity=[0, -g, 0],
                                graphicsDataList=[graphics.Sphere(radius=0.1, color=graphics.color.red)])
    #three orthogonal springs, inclined, from points at the distance 1 (stiffness k in every direction); a spring
    #evaluates its length from the positions, x0 + u, which round off at 100 * eps
    for direction in (RotationMatrixZ(0.3) @ RotationMatrixX(0.4)).T:
        mbs.CreateSpringDamper(itemNumbers=[ground, mass0], localPosition0=[x0, 0, 0] + direction, referenceLength=1.,
                               stiffness=k, damping=1e3)
    mbs.Assemble()
    return SC, mbs, mbs.GetObject(mass0)['nodeNumber']

for roundOffFactor in [0., 10.]:
    SC, mbs, node = Model()
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.staticSolver.verboseMode = 0
    settings.staticSolver.newton.roundOffFactor = roundOffFactor
    exu.diagnostics.solver.Reset()
    try:
        mbs.SolveStatic(settings)
        converged = True
    except exu.SolverError:
        converged = False
    sag = -mbs.GetNodeOutput(node, exu.OutputVariableType.Displacement)[1]
    events = exu.diagnostics.solver.counts.get('newtonRoundOff', 0)
    exu.Print('static, roundOffFactor', roundOffFactor, ': converged', converged, ', sag', sag, ', events', events)
    if roundOffFactor == 0:
        checks += [not converged and events == 0]
    else:
        checks += [converged, events > 0, abs(sag - sagExact) < 1e-6*sagExact]
        sagStatic = sag

#dynamic: the mass released at the static sag stays at rest
SC, mbs, node = Model(sagExact)
settings = exu.SimulationSettings()
settings.timeIntegration.endTime = 0.1
settings.timeIntegration.numberOfSteps = 100
settings.timeIntegration.verboseMode = 0
settings.solution.file.write = False
settings.solution.storeInternal = not testIsActive #for the SolutionViewer
exu.diagnostics.solver.Reset()
mbs.SolveDynamic(settings)

sagDynamic = -mbs.GetNodeOutput(node, exu.OutputVariableType.Displacement)[1]
events = exu.diagnostics.solver.counts.get('newtonRoundOff', 0)
exu.Print('dynamic: sag', sagDynamic, ', events', events)
checks += [abs(sagDynamic - sagExact) < 1e-6*sagExact, events > 0]

#without the criterion the steps are reduced to the minimum step size and the solver stops
SC0, mbs0, node0 = Model(sagExact)
settings.timeIntegration.newton.roundOffFactor = 0
settings.solution.file.write = False
try:
    mbs0.SolveDynamic(settings)
    checks += [False]
except exu.SolverError:
    checks += [True]

if not testIsActive:
    SC.visualizationSettings.openGL.light0.shadow = 0.3
    mbs.SolutionViewer()

u = float(sum(checks) + round(sagStatic*1e6, 6))
exu.Print('checks', checks)
exu.Print('solution of newtonRoundOffTest=', u)
exu.sys['testResult'] = u
