#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  CTRL-C during a simulation (#3628). A mass on a spring is solved dynamically and statically; a
#           PreStepUserFunction presses CTRL-C at t = 0.5 (or at the load factor 0.5) by _thread.interrupt_main(),
#           which Python handles like CTRL-C in a console or the interrupt of an IPython kernel (Spyder). Checked:
#           - throwErrorWithCtrlC = False (default): the solver stops after the step in which CTRL-C was pressed (the
#             PreStepUserFunction gets the time at the end of its step, so the stop is at t = 0.5),
#             the solve returns True without an exception, the solver reports simulationStoppedByCtrlC;
#           - throwErrorWithCtrlC = True: the same stop, then KeyboardInterrupt;
#           - CTRL-C pressed twice in a user function: KeyboardInterrupt at once, unwrapped, for both values;
#           - the handler of SIGINT is Python's own again after each solve.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-21
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import _thread
import signal
testIsActive = exu.sys.get('testIsActive', False)

errors = 0 #the number of failed checks

def Check(condition, text):
    global errors
    if not condition:
        errors += 1
        exu.Print('ctrlCStopTest: FAILED:', text)

def Solve(static=False, presses=1, throwError=False):
    """solve until CTRL-C, pressed presses times at t = 0.5 by the PreStepUserFunction; returns (exception, time)"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, -0.6, 0], size=2)])
    oMass = mbs.CreateMassPoint(referencePosition=[0, 0, 0], mass=1, gravity=[0, -9.81, 0],
                                graphicsDataList=[graphics.Sphere(radius=0.1, color=graphics.color.red)])
    mbs.CreateCartesianSpringDamper(itemNumbers=[oGround, oMass], stiffness=[100, 100, 100], damping=[1, 1, 1])
    pressed = [False]
    def PreStep(mbs, t):
        if t >= 0.5 - 1e-10 and not pressed[0]:
            pressed[0] = True
            for i in range(presses):
                _thread.interrupt_main() #as CTRL-C
                for j in range(10): pass #Python runs the handler of the signal here
        return True
    mbs.SetPreStepUserFunction(PreStep)
    mbs.Assemble()

    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.numberOfSteps = 100
    simulationSettings.timeIntegration.endTime = 1
    simulationSettings.staticSolver.numberOfLoadSteps = 100
    simulationSettings.timeIntegration.verboseMode = 0
    simulationSettings.staticSolver.verboseMode = 0
    simulationSettings.solution.file.write = False
    simulationSettings.solution.storeInternal = not testIsActive #for the SolutionViewer

    exu.special.solver.throwErrorWithCtrlC = throwError
    exception = None
    try:
        if static:
            success = mbs.SolveStatic(simulationSettings)
            stoppedByCtrlC = mbs.sys['staticSolver'].output.simulationStoppedByCtrlC
        else:
            success = mbs.SolveDynamic(simulationSettings)
            stoppedByCtrlC = mbs.sys['dynamicSolver'].output.simulationStoppedByCtrlC
        Check(success, 'the solve returns True')
        Check(stoppedByCtrlC, 'simulationStoppedByCtrlC')
    except KeyboardInterrupt as e:
        exception = e
    except Exception as e: #anything but KeyboardInterrupt is wrong
        exception = e
        Check(False, 'an exception other than KeyboardInterrupt: ' + type(e).__name__)
    exu.special.solver.throwErrorWithCtrlC = False
    Check(getattr(exception, '__notes__', []) == [], 'no FAILED note on a KeyboardInterrupt')
    if not testIsActive and not static and presses == 1 and not throwError:
        mbs.SolutionViewer()
    return (exception, mbs.systemData.GetTime())

handlerBefore = signal.getsignal(signal.SIGINT)
u = 0
if callable(handlerBefore): #Python handles CTRL-C in this process
    (e, t) = Solve()
    Check(e is None and abs(t - 0.5) < 1e-10, 'dynamic: stopped after the step of CTRL-C, no exception')
    u += t
    (e, t) = Solve(throwError=True)
    Check(isinstance(e, KeyboardInterrupt) and abs(t - 0.5) < 1e-10, 'dynamic: KeyboardInterrupt after the stop')
    u += t
    (e, t) = Solve(static=True)
    Check(e is None and abs(t - 0.5) < 1e-10, 'static: stopped after the load step of CTRL-C, no exception')
    u += t
    for throwError in [False, True]:
        (e, t) = Solve(presses=2, throwError=throwError)
        Check(isinstance(e, KeyboardInterrupt) and abs(t - 0.5) < 1e-10, 'twice: KeyboardInterrupt at once')
        u += t
    Check(signal.getsignal(signal.SIGINT) is handlerBefore, "Python's handler of SIGINT restored")
else:
    exu.Print('ctrlCStopTest: no Python handler of SIGINT in this process; checks skipped')
    u = 0.5*5

u += errors
exu.Print('ctrlCStopTest: failed checks:', errors)
exu.Print('solution of ctrlCStopTest=', u)
exu.sys['testResult'] = u
