#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Hopf points of exudyn.analysis.nonlinear.ContinuationOfEquilibria with dynamicStability, and the first
#           Lyapunov coefficient from the exact third derivatives of the symbolic system (FirstLyapunovCoefficient):
#           a Rayleigh-van der Pol oscillator with a supercritical and a subcritical Hopf point against the analytic
#           coefficient beta/4, and a block on a moving belt with a Stribeck friction curve, whose falling part excites
#           a vibration between two Hopf points over the belt speed, against the coefficient -F'''/8 of the friction
#           curve; the amplitude of the limit cycle predicted at the Hopf point against shooting.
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
from exudyn.analysis import ContinuationOfEquilibria, FirstLyapunovCoefficient, PeriodicSolution
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform
import numpy as np
esym = exu.symbolic

testIsActive = exu.sys.get('testIsActive', False)

checks = []
SC = exu.SystemContainer()

def CreateOscillator(Force, variable, value):
    """a new mbs with x_tt + x = Force(x, x_t), mass and stiffness 1, Force a symbolic user function that reads the
    named variable; returns mbs, with a sensor of the coordinate as mbs.variables['sensor']"""
    SC.Reset()
    mbs = SC.AddSystem()
    esym.Real(variable, value, scope=mbs)
    def UFforce(mbs, t, itemNumber, q, q_t):
        return [Force(mbs, q[0], q_t[0])]
    node = mbs.AddNode(NodeGenericODE2(referenceCoordinates=[0], initialCoordinates=[0], initialCoordinates_t=[0],
                                       numberOfODE2Coordinates=1))
    oscillator = mbs.AddObject(ObjectGenericODE2(nodeNumbers=[node], massMatrix=np.eye(1), stiffnessMatrix=np.eye(1),
                                                 forceUserFunction=UFforce))
    mbs.SetObjectParameter(oscillator, 'forceUserFunction',
                           CreateSymbolicUserFunction(mbs, UFforce, 'forceUserFunction', oscillator))
    mbs.variables['sensor'] = mbs.AddSensor(SensorNode(nodeNumber=node, storeInternal=True, writeToFile=False,
                                                       outputVariableType=exu.OutputVariableType.Coordinates))
    mbs.Assemble()
    return mbs

def ShootingAmplitude(mbs, x0, amplitude):
    """the amplitude (max - min)/2 of the limit cycle by shooting, from the initial guess of a circle of the amplitude
    around x0"""
    mbs.systemData.SetODE2Coordinates([x0 + amplitude], configuration=exu.ConfigurationType.Initial)
    result = PeriodicSolution(mbs, period=2*np.pi, numberOfSteps=400, autonomous=True,
                              sensorNumbers=[mbs.variables['sensor']])
    mbs.systemData.SetODE2Coordinates([0.], configuration=exu.ConfigurationType.Initial)
    x = result['sensorValues'][0][:, 1]
    return 0.5*(np.max(x) - np.min(x))

#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#x_tt - (mu + beta x^2 - x^4) x_t + x = 0: the equilibrium x = 0 loses its stability at mu = 0 with the frequency 1;
#the eigenvalues mu/2 +- i..., the slope 1/2; l1 = beta/4, so the cycle has the amplitude 2 sqrt(mu/|beta|)
for beta in [-1., 1.]:
    def Force(mbs, x, x_t):
        return (mbs.symbolicVariables.Get('mu') + beta*x**2 - x**4)*x_t
    mbs = CreateOscillator(Force, 'mu', -0.3)
    def SetMu(mbs, value):
        mbs.symbolicVariables.Set('mu', value)
    result = ContinuationOfEquilibria(mbs, SetMu, -0.3, 0.3, stepSize=0.05, dynamicStability=True)
    points = result['specialPoints']
    exu.Print('Rayleigh-van der Pol, beta =', beta, ':', [(p['type'], p['parameter'], p['frequency'],
              p['eigenvalueSlope'], p['firstLyapunovCoefficient'], p['cycleAmplitude'], p['cycleSide']) for p in points])
    checks += [len(points) == 1 and points[0]['type'] == 'hopf']
    hopf = points[0]
    checks += [abs(hopf['parameter']) < 1e-6, abs(hopf['frequency'] - 1) < 1e-10, abs(hopf['eigenvalueSlope'] - 0.5) < 1e-8,
               abs(hopf['firstLyapunovCoefficient'] - beta/4) < 1e-12, abs(hopf['cycleAmplitude'][0] - 2) < 1e-7,
               hopf['cycleSide'] == (1 if beta < 0 else -1)]
    checks += [np.all(result['unstableDirections'][result['parameter'] < -1e-8] == 0),
               np.all(result['unstableDirections'][result['parameter'] > 1e-8] == 2)]
    #the predicted cycle near the Hopf point against shooting
    mu = 1e-3*hopf['cycleSide']
    SetMu(mbs, mu)
    shooting = ShootingAmplitude(mbs, 0., hopf['cycleAmplitude'][0]*cMath.sqrt(abs(mu)))
    predicted = hopf['cycleAmplitude'][0]*cMath.sqrt(abs(mu))
    exu.Print('  at mu =', mu, ': the amplitude of the cycle by shooting', shooting, ', predicted', predicted)
    checks += [abs(shooting/predicted - 1) < 0.01]
    checks += [FirstLyapunovCoefficient(mbs)['type'] == ('supercritical' if beta < 0 else 'subcritical')]

#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a block on a belt moving at the speed vb: x_tt + c x_t + x = F(vb - x_t), the friction F(v) = Fc + (Fs - Fc)
#exp(-(v/vs)^2) + sigma2 v for v > 0 (the block slides backwards relative to the belt); where the slope F' of the curve
#is below -c, the equilibrium x = F(vb) is unstable: Hopf points where c + F'(vb) = 0, l1 = -F'''(vb)/8
(c, Fc, Fs, vs, sigma2) = (1., 0.5, 1., 0.1, 0.1)
def FrictionDerivative(v, order):
    """the derivative of the order 0 to 3 of the friction curve"""
    u = v/vs
    g = cMath.exp(-u**2)
    derivatives = [g, -2*u*g, (4*u**2 - 2)*g, (-8*u**3 + 12*u)*g]
    return (Fs - Fc)*derivatives[order]/vs**order + [Fc + sigma2*v, sigma2, 0., 0.][order]

def Friction(mbs, x, x_t):
    v = mbs.symbolicVariables.Get('vb') - x_t
    return -c*x_t + Fc + (Fs - Fc)*np.exp(-(v/vs)**2) + sigma2*v #checkPythonMath: allowed - a symbolic.Real

def SetBeltSpeed(mbs, value):
    mbs.symbolicVariables.Set('vb', value)

mbs = CreateOscillator(Friction, 'vb', 0.002)
result = ContinuationOfEquilibria(mbs, SetBeltSpeed, 0.002, 0.4, stepSize=0.005, dynamicStability=True)
points = result['specialPoints']
analytic = []
for v in [0.03, 0.15]: #the speeds where c + F'(vb) = 0, by Newton from both sides of the minimum of F' at vs/sqrt(2)
    for i in range(30):
        v -= (c + FrictionDerivative(v, 1))/FrictionDerivative(v, 2)
    analytic += [v]
exu.Print('belt: Hopf points (vb, frequency, l1, amplitude/sqrt(dvb), side):', [(p['type'], p['parameter'], p['frequency'],
          p['firstLyapunovCoefficient'], p['cycleAmplitude'], p['cycleSide']) for p in points], ', analytic vb', analytic,
          ', l1 = -F\'\'\'/8:', [-FrictionDerivative(v, 3)/8 for v in analytic])
checks += [[p['type'] for p in points] == ['hopf', 'hopf']]
for (p, v) in zip(points, analytic):
    checks += [abs(p['parameter'] - v) < 1e-6, abs(p['frequency'] - 1) < 1e-8,
               abs(p['firstLyapunovCoefficient']/(-FrictionDerivative(v, 3)/8) - 1) < 1e-3]
    #exact at the exact Hopf point; the one found by the continuation is off by about 1e-7, the precision of the damping
    #matrix by numerical differentiation, which changes l1 by 1e-4 at this strongly curved friction curve
    SetBeltSpeed(mbs, v)
    exact = FirstLyapunovCoefficient(mbs, coordinates=[FrictionDerivative(v, 0)])
    exu.Print('  at the analytic vb =', v, ': l1 =', exact['coefficient'], ', frequency', exact['frequency'])
    checks += [abs(exact['coefficient']/(-FrictionDerivative(v, 3)/8) - 1) < 1e-10, abs(exact['frequency'] - 1) < 1e-12]
    vb = p['parameter'] + 1e-5*p['cycleSide']
    SetBeltSpeed(mbs, vb)
    predicted = p['cycleAmplitude'][0]*cMath.sqrt(1e-5)
    shooting = ShootingAmplitude(mbs, FrictionDerivative(vb, 0), predicted)
    exu.Print('  at vb =', vb, ': the amplitude of the cycle by shooting', shooting, ', predicted', predicted)
    checks += [abs(shooting/predicted - 1) < 0.03]
counts = result['unstableDirections']
(k0, k1) = (points[0]['index'], points[1]['index'])
checks += [np.all(counts[:k0] == 0), np.all(counts[k0:k1] == 2), np.all(counts[k1:] == 0)]

failed = len(checks) - sum(checks)
exu.Print('failed checks:', failed, checks)
testResult = failed
exu.Print('solution of hopfBifurcationTest=', testResult)
exu.sys['testResult'] = testResult
