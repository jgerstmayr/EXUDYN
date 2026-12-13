#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The output of the solvers of exudyn.symbolics.solvers at the exact times of the write periods,
#           interpolated within the step (#3241): an oscillator of a NumpySystem by RK44 with a write period that is
#           no multiple of the step, written at the multiples of the period and the end, interpolated by the cubic
#           Hermite polynomial with an error of the order of the error of RK44 (h^4), the states of the steps written as
#           computed; a mass point on a spring of a SymbolicSystem by SolveGeneralizedAlpha, its sensor and solution file
#           written through mbs at the times of their own write periods, equal to the interpolated result.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-04
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.itemInterface import SensorBody
from exudyn.symbolics.userItems import UserItemCreator
from exudyn.symbolics.systemModel import SymbolicSystem, NumpySystem
from exudyn.symbolics.solvers import SolveExplicit, SolveGeneralizedAlpha
import exudyn.utilities as utilities
import exudyn.cMath as cMath
import numpy as np

testError = 0
def Check(condition, message):
    global testError
    if not condition:
        exu.Print('symbolicSolverOutputTest: ' + message)
        testError += 1

#an oscillator q_tt = -omega^2 q, q = cos(omega t)
omega = 10.
oscillator = NumpySystem(np.array([[1.]]), lambda q, q_t, t: np.array([-omega**2*q[0]]), initialState=([1.], [0.]))
def Settings(steps, writePeriod, endTime=1.):
    settings = exu.SimulationSettings()
    settings.timeIntegration.endTime = endTime
    settings.timeIntegration.numberOfSteps = steps
    settings.timeIntegration.verboseMode = 0
    settings.solution.file.writePeriod = writePeriod
    return settings

#a write period which is no multiple of the step: the multiples of the period and the end
u = 0
errors = []
for steps in [37, 74]:
    result = SolveExplicit(oscillator, Settings(steps, 0.0137), exu.DynamicSolverType.RK44)
    times = np.append(0.0137*np.arange(int(1/0.0137) + 1), 1.)
    Check(len(result['time']) == len(times) and np.max(np.abs(result['time'] - times)) < 1e-12, 'the write times')
    errors.append(np.max(np.abs(result['q'][:, 0] - np.array([cMath.cos(omega*t) for t in result['time']]))))
    u += float(np.sum(np.abs(result['q'][:, 0])))
order = np.log2(errors[0]/errors[1])
Check(order > 3.5, 'the order of the interpolated output: ' + str(order))
exu.Print('error of the interpolated output with 37 and 74 steps', errors, ', order', order)

#the steps written as computed: a write period of a multiple of the step against the period of the step
resultSteps = SolveExplicit(oscillator, Settings(100, 0.01), exu.DynamicSolverType.RK44)
resultMultiple = SolveExplicit(oscillator, Settings(100, 0.02), exu.DynamicSolverType.RK44)
Check(np.max(np.abs(resultSteps['q'][::2] - resultMultiple['q'])) == 0. and np.max(np.abs(resultSteps['time'][::2] - resultMultiple['time'])) < 1e-14,
      'the states of the steps')

#a SymbolicSystem: the sensor and the solution file through mbs at their own write periods, interpolated
SC = exu.SystemContainer()
mbs = SC.AddSystem()
creator = UserItemCreator(mbs)
ground = creator.CreateGround()
mass = creator.CreateMassPoint(referencePosition=[1, 0, 0], initialVelocity=[0, 1, 0], mass=1)
creator.CreateSpringDamper(itemNumbers=[ground, mass], stiffness=100)
creator.Record()
sensor = mbs.AddSensor(SensorBody(bodyNumber=mass, storeInternal=True, outputVariableType=exu.OutputVariableType.Position))
mbs.Assemble()
system = SymbolicSystem(mbs)
settings = Settings(50, 0.003, endTime=0.5)
settings.solution.sensors.writePeriod = 0.007
settings.solution.file.write = True
settings.solution.file.name = 'solution/symbolicSolverOutputTest.txt'
result = SolveGeneralizedAlpha(system, settings)
sensorData = mbs.GetSensorStoredData(sensor)
times = np.append(0.007*np.arange(int(0.5/0.007) + 1), 0.5)
Check(len(sensorData) == len(times) and np.max(np.abs(sensorData[:, 0] - times)) < 1e-12, 'the sensor times')
#the result at the period 0.003 contains the times 0.021*k of both periods; the solution file has 10 digits
resultCommon = result['q'][::7]
Check(np.max(np.abs(sensorData[::3, 1:3][:len(resultCommon)] - resultCommon[:, :2] - [1, 0])) < 1e-14, 'the sensor values')
solution = utilities.LoadSolutionFile(utilities.OutputFilePath('solution/symbolicSolverOutputTest.txt'), verbose=False)
Check(np.max(np.abs(solution['data'][:, 0] - result['time'])) < 1e-12 and np.max(np.abs(solution['data'][:, 1:4] - result['q'])) < 1e-8,
      'the solution file')
u += float(np.sum(np.abs(sensorData[:, 1:3])))

u = round(u, 8) + testError #rounded: the last bits of numpy differ between platforms
exu.Print('solution of symbolicSolverOutputTest=', u)

exu.sys['testResult'] = u
