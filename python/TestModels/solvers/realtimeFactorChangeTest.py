#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The real-time mode with timeIntegration.realtime.factor changed during the simulation by a pre-step user
#           function, as a slider for slow motion would change it: the solver reads the setting at every step, and
#           the paced time is summed piece by piece, so that the new factor acts from then on. Two runs of
#           T = 0.8 s simulated time, the factor changed at T/2: from 4 to 1 the run takes T/8 + T/2 = 0.5 s of wall
#           time (the whole elapsed time scaled by the new factor would stall the run up to T), from 1 to 4 also
#           0.5 s (scaled at once, the rest would run without waiting, 0.4 s). The bounds are loose for a busy
#           machine; the result is the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-12
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
import time

testIsActive = exu.sys.get('testIsActive', False)

testError = 0
def Check(condition, message):
    global testError
    if not condition:
        exu.Print('realtimeFactorChangeTest: ' + message)
        testError += 1

SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround()
oMass = mbs.CreateMassPoint(referencePosition=[1, 0, 0], mass=1, gravity=[0, -9.81, 0])
mbs.CreateSpringDamper(itemNumbers=[oGround, oMass], stiffness=100, damping=0.5)
mbs.Assemble()

T = 0.8 #simulated time
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.endTime = T
simulationSettings.timeIntegration.numberOfSteps = 100 #1 ms of wall time per step at factor 4, more than a step takes
simulationSettings.timeIntegration.verboseMode = 0
simulationSettings.solution.file.write = False
simulationSettings.timeIntegration.realtime.active = True

factors = [1, 1] #the factor before and after T/2
def PreStepUserFunction(mbs, t):
    simulationSettings.timeIntegration.realtime.factor = factors[0] if t < 0.5*T else factors[1]
    return True
mbs.SetPreStepUserFunction(PreStepUserFunction)

def WallTime(factorBefore, factorAfter):
    """the wall-clock time of a run with the factor changed at T/2"""
    factors[0], factors[1] = factorBefore, factorAfter
    simulationSettings.timeIntegration.realtime.factor = factorBefore
    start = time.perf_counter()
    mbs.SolveDynamic(simulationSettings)
    return time.perf_counter() - start

#a first run without the real-time mode: a slow first run would be behind the paced time, which the real-time mode
#catches up later, so that the timed runs would be shorter
simulationSettings.timeIntegration.realtime.active = False
mbs.SolveDynamic(simulationSettings)
simulationSettings.timeIntegration.realtime.active = True
slowDown = WallTime(4, 1) #expected T/8 + T/2 = 0.5 s
speedUp = WallTime(1, 4)  #expected T/2 + T/8 = 0.5 s
exu.Print('wall times: 4 -> 1:', round(slowDown, 3), 's, 1 -> 4:', round(speedUp, 3), 's, expected 0.5 s each')
#a sleep of the waiting loop lasts up to some ms longer: at factor 4 the paced time is then ahead by 4 times that,
#which shortens the rest of the run; under load (pytest -n 8) 0.44 s was measured for 4 -> 1, while the error
#of #4097 gave 0.80 s for it (stalled) and 0.41 s for 1 -> 4 (jumped ahead)
Check(0.40 < slowDown < 0.68, 'factor 4 -> 1: the run stalled or did not wait, ' + str(slowDown) + ' s')
Check(0.44 < speedUp < 0.68, 'factor 1 -> 4: the run jumped ahead or did not wait, ' + str(speedUp) + ' s')
Check(simulationSettings.timeIntegration.realtime.factor == 4, 'the factor set by the user function is not in the settings')

#run directly: the same with the render window, slow motion from 1 to 0.25 at T/2
if not testIsActive:
    SC.renderer.Start()
    SC.renderer.DoIdleTasks()
    WallTime(1, 0.25)
    SC.renderer.DoIdleTasks()
    SC.renderer.Stop()

u = testError
exu.Print('solution of realtimeFactorChangeTest=', u)

exu.sys['testResult'] = u
