#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The placement and the waiting of the threads of a multithreaded simulation (#3494):
#           exu.special.solver.multithreading.pinThreadsToCores places the main thread and the workers on cores of their own (True by
#           default), exu.special.solver.multithreading.workersIdleSpinTime is the time a worker spins for its next task before it
#           sleeps (1e-3 s by default; 0: it sleeps after every task, < 0: never). A chain of 30 mass points on springs
#           is solved with 4 threads for every combination of the two; each run gives the result of the run with one
#           thread, the persistent threads included. The settings are restored at the end. Run alone, it shows the
#           chain in the SolutionViewer.
#           The reference is the sum of all coordinates after 0.2 s, -5.988 against -5.886 of a free fall: the springs
#           deform, so the threads compute forces that differ from zero.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-13
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import numpy as np
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform
testIsActive = exu.sys.get('testIsActive', False) #run alone: the SolutionViewer

errors = 0 #the number of failed checks

def Check(condition, text):
    global errors
    if not condition:
        errors += 1
        exu.Print('threadPlacementTest: FAILED:', text)

def Solve(numberOfThreads, show=False):
    """a chain of 30 mass points on springs, hanging from the ground, more items than
    parallel.multithreadedLowerLimitResiduals; all coordinates after 0.2 s"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    previous = mbs.CreateGround()
    for i in range(30):
        body = mbs.CreateMassPoint(referencePosition=[0.5*(i+1), 0, 0], mass=1, gravity=[0, -9.81, 0],
                                   graphicsDataList=[graphics.Sphere(radius=0.05, color=graphics.color.dodgerblue)])
        mbs.CreateSpringDamper(itemNumbers=[previous, body], stiffness=1e4, damping=10)
        previous = body
    mbs.Assemble()

    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.numberOfSteps = 200
    simulationSettings.timeIntegration.endTime = 0.2
    simulationSettings.timeIntegration.verboseMode = 0
    simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    simulationSettings.parallel.numberOfThreads = numberOfThreads
    simulationSettings.solution.file.write = False
    simulationSettings.solution.storeInternal = show #for the SolutionViewer
    mbs.SolveDynamic(simulationSettings)
    if show:
        mbs.SolutionViewer()
    return np.array(mbs.systemData.GetODE2Coordinates())

special = exu.special.solver.multithreading
Check(special.pinThreadsToCores == True, 'pinThreadsToCores is True by default')
Check(special.workersIdleSpinTime == 1e-3, 'workersIdleSpinTime is 1e-3 by default')
(storedPin, storedIdle) = (special.pinThreadsToCores, special.workersIdleSpinTime)

reference = Solve(1)
exu.Print('threadPlacementTest: sum of the coordinates', sum(reference))

for pin in [True, False]:
    for idle in [1e-3, 0., -1.]:
        special.pinThreadsToCores = pin
        special.workersIdleSpinTime = idle
        Check(cMath.norm(Solve(4) - reference) < 1e-12, 'pinThreadsToCores=' + str(pin) + ', workersIdleSpinTime=' + str(idle))

#the persistent threads, which take their placement at every run
special.pinThreadsToCores = True
special.workersIdleSpinTime = 0.
special.StartPersistentThreads(4)
for i in range(2):
    Check(cMath.norm(Solve(4) - reference) < 1e-12, 'persistent threads, run ' + str(i))
special.StopPersistentThreads()

(special.pinThreadsToCores, special.workersIdleSpinTime) = (storedPin, storedIdle)

if not testIsActive:
    Solve(4, show=True)

u = float(sum(reference)) + errors
exu.Print('threadPlacementTest: failed checks:', errors)
exu.Print('solution of threadPlacementTest=', u)
exu.sys['testResult'] = u
