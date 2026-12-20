#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  exudyn.diagnostics.solverStatistics, the counts of the solvers over every solve since the import of exudyn
#           or the last Reset(): a rigid pendulum of two links on revolute joints, solved with generalized-alpha, once
#           more in a loop of InitializeSolver, SolveSteps and FinalizeSolver; a mass on a spring with the explicit
#           DOPRI5 at automatic step size (steps and rejected steps, no Newton) and with the static solver. The counts are checked
#           against the iteration data of the solvers; they are statistics, not events: not in Summary() and
#           HasEvents(), and Reset() clears them.
#           Run alone, it shows the pendulum in the SolutionViewer.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-20
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import numpy as np
testIsActive = exu.sys.get('testIsActive', False)
statistics = exu.diagnostics.solverStatistics

errors = 0 #the number of failed checks

def Check(condition, text):
    global errors
    if not condition:
        errors += 1
        exu.Print('solverStatisticsTest: FAILED:', text)

SC = exu.SystemContainer()
mbs = SC.AddSystem()
ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, -1, -0.1], normal=[0, 0, 1], size=3)])

#a double pendulum of two links of 0.5 m, started horizontally
L = 0.5
bodies = []
for i in range(2):
    bodies += [mbs.CreateRigidBody(inertia=InertiaCuboid(density=1000, sideLengths=[L, 0.05, 0.05]),
                                   referencePosition=[(i + 0.5)*L, 0, 0], gravity=[0, -9.81, 0],
                                   graphicsDataList=[graphics.Brick(size=[L, 0.05, 0.05], color=graphics.color.steelblue)])]
mbs.CreateRevoluteJoint(itemNumbers=[ground, bodies[0]], position=[0, 0, 0], axis=[0, 0, 1])
mbs.CreateRevoluteJoint(itemNumbers=[bodies[0], bodies[1]], position=[L, 0, 0], axis=[0, 0, 1])
mbs.Assemble()

simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = 200
simulationSettings.timeIntegration.endTime = 1
simulationSettings.timeIntegration.verboseMode = 0
simulationSettings.solution.file.write = False
simulationSettings.solution.storeInternal = not testIsActive #for the SolutionViewer

exu.diagnostics.Reset()
Check(statistics.counts == {}, 'no counts after Reset(): ' + str(statistics.counts))

#generalized-alpha: the counts are those of the iteration data of the solver
mbs.SolveDynamic(simulationSettings)
it = mbs.sys['dynamicSolver'].it
counts = statistics.counts
exu.Print('solverStatisticsTest: generalized-alpha', counts)
Check(counts.get('solves') == 1 and counts.get('steps') == 200 and counts.get('rejectedSteps') == 0,
      'one solve of 200 steps: ' + str(counts))
Check(counts.get('newtonIterations') == it.newtonStepsCount and counts.get('jacobians') == it.newtonJacobiCount
      and counts.get('discontinuousIterations') == it.discontinuousIterationsCount,
      'the counts of the iteration data: ' + str((it.newtonStepsCount, it.newtonJacobiCount, it.discontinuousIterationsCount)))
Check(counts.get('newtonIterations', 0) >= 200 and 0 < counts.get('jacobians', 0) < counts.get('newtonIterations', 0),
      'modified Newton: an iteration per step at least, fewer Jacobians')
first = dict(counts)

#statistics, not events
Check(not exu.diagnostics.HasEvents(), 'no events: ' + str(exu.diagnostics.Summary()))
Check('solverStatistics' not in exu.diagnostics.Summary(), 'not in the summary')

#a loop of the steps by hand: counted once per SolveSteps, not again by FinalizeSolver
solver = exu.MainSolverImplicitSecondOrder()
solver.InitializeSolver(mbs, simulationSettings)
solver.SolveSteps(mbs, simulationSettings)
solver.FinalizeSolver(mbs, simulationSettings)
counts = statistics.counts
Check(counts.get('solves') == 2 and counts.get('steps') == 400 and counts.get('jacobians') == 2*first['jacobians'],
      'the second solve summed: ' + str(counts))

#a mass on a spring, without constraints, for the explicit and the static solver
mbs2 = SC.AddSystem()
oMass = mbs2.CreateMassPoint(referencePosition=[0, 0, 0], initialVelocity=[1, 0, 0], mass=1,
                             graphicsDataList=[graphics.Sphere(radius=0.05, color=graphics.color.red)])
mbs2.CreateSpringDamper(itemNumbers=[mbs2.CreateGround(), oMass], referenceLength=0, stiffness=100)
mbs2.CreateForce(itemNumber=oMass, loadVector=[10, 0, 0])
mbs2.Assemble()

#the explicit DOPRI5 with automatic step size: steps and rejected steps, no Newton iteration
exu.diagnostics.Reset()
simulationSettings.timeIntegration.automaticStepSize = True
simulationSettings.timeIntegration.initialStepSize = 0.5 #too large: the first steps are rejected
mbs2.SolveDynamic(simulationSettings, solverType=exu.DynamicSolverType.DOPRI5)
counts = statistics.counts
exu.Print('solverStatisticsTest: DOPRI5', counts)
Check(counts.get('solves') == 1 and counts.get('steps', 0) > 0 and counts.get('rejectedSteps', 0) > 0,
      'DOPRI5: steps and rejected steps: ' + str(counts))
Check(counts.get('newtonIterations') == 0 and counts.get('jacobians') == 0, 'DOPRI5: no Newton: ' + str(counts))
explicitCounts = dict(counts)

#the static solver: one load step per step
exu.diagnostics.Reset()
simulationSettings.staticSolver.numberOfLoadSteps = 4
simulationSettings.staticSolver.verboseMode = 0
mbs2.SolveStatic(simulationSettings)
counts = statistics.counts
exu.Print('solverStatisticsTest: static', counts)
Check(counts.get('solves') == 1 and counts.get('steps') == 4 and counts.get('newtonIterations', 0) >= 4,
      'the static solver: four load steps: ' + str(counts))
Check(counts.get('jacobians') == counts.get('newtonIterations'), 'the static solver: full Newton by default')
exu.diagnostics.Reset()
Check(statistics.counts == {}, 'Reset() clears the statistics')

if not testIsActive:
    simulationSettings.timeIntegration.automaticStepSize = False
    mbs.SolveDynamic(simulationSettings)
    mbs.SolutionViewer()

testResult = errors + first['steps'] + first['newtonIterations'] + first['jacobians'] + explicitCounts['steps'] + explicitCounts['rejectedSteps']
exu.Print('solution of solverStatisticsTest=', testResult)
exu.sys['testResult'] = testResult
