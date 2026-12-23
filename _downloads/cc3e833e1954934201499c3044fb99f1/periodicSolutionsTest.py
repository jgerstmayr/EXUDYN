#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  exudyn.analysis.nonlinear.PeriodicSolution and ContinuationOfPeriodicSolutions by shooting: the limit cycle
#           of the van der Pol oscillator with its period and its Floquet multiplier from the divergence along the
#           orbit; the frequency response of the forced Duffing oscillator through its two fold points, the multipliers
#           against Liouville's formula, the linear oscillator against its analytic solution; the trivial solution of
#           the damped Mathieu equation losing its stability by period doubling at the principal parametric resonance.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-06
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.advancedUtilities import CreateSymbolicUserFunction
from exudyn.analysis import PeriodicSolution, ContinuationOfPeriodicSolutions
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform
import numpy as np
esym = exu.symbolic

testIsActive = exu.sys.get('testIsActive', False)

checks = []

def CreateOscillator(SC, RHS, variable, value, initialCoordinates):
    """a new mbs with an oscillator of the coordinates [x, v] whose right-hand side RHS is a symbolic user function
    that reads the named variable; returns (mbs, sensor of the coordinates)"""
    SC.Reset()
    mbs = SC.AddSystem()
    esym.Real(variable, value, scope=mbs)
    node = mbs.AddNode(NodeGenericODE1(referenceCoordinates=[0, 0], initialCoordinates=initialCoordinates,
                                       numberOfODE1Coordinates=2))
    oscillator = mbs.AddObject(ObjectGenericODE1(nodeNumbers=[node], rhsUserFunction=RHS))
    mbs.variables['symbolicRHS'] = CreateSymbolicUserFunction(mbs, RHS, 'rhsUserFunction', oscillator)
    mbs.SetObjectParameter(oscillator, 'rhsUserFunction', mbs.variables['symbolicRHS'])
    sensor = mbs.AddSensor(SensorNode(nodeNumber=node, outputVariableType=exu.OutputVariableType.Coordinates,
                                      storeInternal=True, writeToFile=False))
    mbs.Assemble()
    return (mbs, sensor)

SC = exu.SystemContainer()

#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#van der Pol: x_tt - mu (1 - x^2) x_t + x = 0; at mu = 1 the period 6.6632868593231 and the largest x 2.0086198608;
#the multiplier besides 1 is exp of the integral of the divergence mu (1 - x^2) over the period
def VanDerPol(mbs, t, itemNumber, q):
    mu = mbs.symbolicVariables.Get('mu')
    return [q[1], mu*(1 - q[0]**2)*q[1] - q[0]]

(mbs, sensor) = CreateOscillator(SC, VanDerPol, 'mu', 1., [2., 0.])
settings = exu.SimulationSettings()
settings.solution.file.write = False
settings.timeIntegration.verboseMode = 0
result = PeriodicSolution(mbs, period=6.5, numberOfSteps=1000, autonomous=True, phaseComponent=1,
                          sensorNumbers=[sensor], simulationSettings=settings)
data = result['sensorValues'][0]
divergence = 1 - data[:-1, 1]**2 #the periodic trapezoidal rule, exact up to round-off for a smooth periodic function
multiplier = cMath.exp(np.sum(divergence)*result['period']/(len(data) - 1))
nontrivial = result['multipliers'][np.argmax(abs(result['multipliers'] - 1.))]
exu.Print('van der Pol: period', result['period'], ', x0', result['state'], ', multipliers', result['multipliers'],
          ', exp of the divergence', multiplier, ',', result['iterations'], 'iterations')
checks += [abs(result['period'] - 6.6632868593231) < 1e-8, abs(result['state'][0] - 2.0086198608) < 1e-8]
checks += [result['state'][1] == 0., result['stable'], abs(nontrivial - multiplier) < 1e-6*multiplier]
checks += [mbs.systemData.GetSystemState(exu.ConfigurationType.Initial)[2][0] == 2.] #the initial values set back
checks += [settings.timeIntegration.automaticStepSize == True, settings.solution.sensors.writePeriod == 0.01]

def SetMu(mbs, value):
    mbs.symbolicVariables.Set('mu', value)

result = ContinuationOfPeriodicSolutions(mbs, SetMu, 1., 2., stepSize=0.1, period=6.5, numberOfSteps=500,
                                         autonomous=True, phaseComponent=1)
exu.Print('van der Pol over mu:', len(result['parameter']), 'points, the period from', result['period'][0], 'to',
          result['period'][-1], 'at mu =', result['parameter'][-1])
checks += [np.all(np.diff(result['period']) > 0), np.all(result['unstableDirections'] == 0),
           len(result['specialPoints']) == 0, result['parameter'][-1] >= 2.]

#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the forced Duffing oscillator x_tt + 2 zeta x_t + x + beta x^3 = F cos(Omega t); by Liouville's formula the product
#of the multipliers is exp(-2 zeta T)
(zeta, F) = (0.05, 0.1)
def DuffingRHS(beta):
    def RHS(mbs, t, itemNumber, q):
        Omega = mbs.symbolicVariables.Get('Omega')
        return [q[1], -2*zeta*q[1] - q[0] - beta*q[0]**3 + F*np.cos(Omega*t)] #checkPythonMath: allowed - a symbolic.Real
    return RHS

def SetOmega(mbs, value):
    mbs.symbolicVariables.Set('Omega', value)

#the linear oscillator: x = A cos(Omega t - phi)
(mbs, sensor) = CreateOscillator(SC, DuffingRHS(0.), 'Omega', 1., [0., 0.])
errors = []
for Omega in [0.9, 1., 1.1]:
    SetOmega(mbs, Omega)
    result = PeriodicSolution(mbs, period=2*np.pi/Omega)
    A = F/cMath.sqrt((1 - Omega**2)**2 + (2*zeta*Omega)**2)
    phi = cMath.atan2(2*zeta*Omega, 1 - Omega**2)
    errors += [cMath.norm(result['state'] - [A*cMath.cos(phi), A*Omega*cMath.sin(phi)])/A]
exu.Print('linear oscillator: the relative errors of x0 against the analytic solution', errors)
checks += [max(errors) < 1e-6]

(mbs, sensor) = CreateOscillator(SC, DuffingRHS(1.), 'Omega', 0.5, [0., 0.])
result = ContinuationOfPeriodicSolutions(mbs, SetOmega, 0.5, 2., stepSize=0.05, period=lambda Omega: 2*np.pi/Omega,
                                         sensorNumbers=[sensor])
Omegas = result['parameter']
amplitude = np.array([np.max(abs(data[:, 1])) for data in result['sensorValues'][0]])
liouville = max(abs(np.prod(m) - cMath.exp(-2*zeta*T)) for (m, T) in zip(result['multipliers'], result['period']))
folds = [(p['type'], p['parameter'], np.min(abs(p['multipliers'] - 1.))) for p in result['specialPoints']]
exu.Print('Duffing:', len(Omegas), 'points, the largest amplitude', np.max(amplitude), 'at Omega =',
          Omegas[np.argmax(amplitude)], '; folds (type, Omega, |multiplier - 1|):', folds,
          '; the largest error of the product of the multipliers', liouville)
checks += [[p['type'] for p in result['specialPoints']] == ['limit', 'limit'], liouville < 1e-6]
checks += [max(f[2] for f in folds) < 1e-4, folds[0][1] > folds[1][1], Omegas[-1] > 2.]
(k0, k1) = (result['specialPoints'][0]['index'], result['specialPoints'][1]['index'])
counts = result['unstableDirections']
checks += [np.all(counts[:k0] == 0), np.all(counts[k0:k1] == 1), np.all(counts[k1:] == 0)]

#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the damped Mathieu equation x_tt + 2 zeta x_t + (1 + epsilon cos(2 t)) x = 0: the solution x = 0, of the period pi
#of the excitation, gets unstable by period doubling at about epsilon = 4 zeta
def Mathieu(mbs, t, itemNumber, q):
    epsilon = mbs.symbolicVariables.Get('epsilon')
    return [q[1], -2*zeta*q[1] - (1 + epsilon*np.cos(2*t))*q[0]] #checkPythonMath: allowed - a symbolic.Real

def SetEpsilon(mbs, value):
    mbs.symbolicVariables.Set('epsilon', value)

(mbs, sensor) = CreateOscillator(SC, Mathieu, 'epsilon', 0., [0., 0.])
result = ContinuationOfPeriodicSolutions(mbs, SetEpsilon, 0., 0.3, stepSize=0.02, period=np.pi)
points = [(p['type'], p['parameter'], np.min(abs(p['multipliers'] + 1.))) for p in result['specialPoints']]
exu.Print('Mathieu: special points (type, epsilon, |multiplier + 1|)', points, ', 4 zeta =', 4*zeta)
checks += [len(points) == 1 and points[0][0] == 'periodDoubling' and abs(points[0][1]/(4*zeta) - 1) < 0.05]
checks += [len(points) == 1 and points[0][2] < 1e-6, np.max(abs(result['states'])) == 0.]

failed = len(checks) - sum(checks)
exu.Print('failed checks:', failed, checks)
testResult = failed
exu.Print('solution of periodicSolutionsTest=', testResult)
exu.sys['testResult'] = testResult
