#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  An Exudyn error that the script catches does not stop the render window: GetState of a view that is not
#           enabled and an invalid object number raise, in the script and in a pre-step user function, and are caught;
#           exu.special.exceptions.stopRendererFlag, which closes the render window, stays False and the simulation
#           runs to its end. An error that ends the solver - a user function that raises - sets the flag, as before.
#           Run alone, the render window is open during both simulations: it stays open after the first one and
#           closes with the second one.
#
# Author:   Johannes Gerstmayr
# Date:     2026-12-12
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import numpy as np
testIsActive = exu.sys.get('testIsActive', False) #run alone: the render window is open during the simulations

stopRendererFlagStored = exu.special.exceptions.stopRendererFlag #restored at the end
exu.special.exceptions.stopRendererFlag = False

errors = 0 #the number of failed checks

def Check(condition, text):
    global errors
    if not condition:
        errors += 1
        exu.Print('caughtErrorRendererTest: FAILED:', text)

SC = exu.SystemContainer()
mbs = SC.AddSystem()
mbs.CreateMassPoint(mass=1, referencePosition=[0, 0, 0], initialVelocity=[1, 0, 0], gravity=[0, -9.81, 0])
mbs.Assemble()

caught = [0] #the number of errors caught

def ProvokeAndCatch():
    try:
        SC.renderer.GetState(viewID=1) #view 1 is not enabled
    except exu.ModelError:
        caught[0] += 1
    try:
        mbs.GetObject(99)
    except exu.ExudynError:
        caught[0] += 1

raiseInUserFunction = [False]
def PreStepUserFunction(mbs, t):
    ProvokeAndCatch()
    if raiseInUserFunction[0] and t > 0.05:
        raise ValueError('an error in the user function, which ends the solver')
    return True

mbs.SetPreStepUserFunction(PreStepUserFunction)

simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = 10
simulationSettings.timeIntegration.endTime = 0.1
simulationSettings.solution.file.write = False
if not testIsActive:
    simulationSettings.timeIntegration.numberOfSteps = 1000
    simulationSettings.timeIntegration.endTime = 1
    simulationSettings.timeIntegration.realtime.active = True
    SC.renderer.Start()

#errors caught in the script
ProvokeAndCatch()
Check(caught[0] == 2, 'two errors caught in the script')
Check(not exu.special.exceptions.stopRendererFlag, 'a caught error leaves the flag False')

#errors caught in a user function, during the simulation
mbs.SolveDynamic(simulationSettings)
Check(abs(mbs.systemData.GetTime() - simulationSettings.timeIntegration.endTime) < 1e-12, 'the simulation runs to its end')
Check(not exu.special.exceptions.stopRendererFlag, 'errors caught in a user function leave the flag False')
if not testIsActive:
    Check(SC.renderer.IsActive(), 'the render window is still open')
nCaught = caught[0]
exu.Print('caughtErrorRendererTest: errors caught:', nCaught)

#an error that ends the solver sets the flag
raiseInUserFunction[0] = True
try:
    mbs.SolveDynamic(simulationSettings)
    Check(False, 'the user function raises')
except exu.ModelError:
    pass
Check(exu.special.exceptions.stopRendererFlag, 'an error that ends the solver sets the flag')

if not testIsActive:
    SC.renderer.Stop() #closed already by the error

exu.special.exceptions.stopRendererFlag = stopRendererFlagStored

u = nCaught + 1000*errors
exu.Print('caughtErrorRendererTest: failed checks:', errors)
exu.Print('solution of caughtErrorRendererTest=', u)
exu.sys['testResult'] = u
