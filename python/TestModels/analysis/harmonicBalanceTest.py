#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  exudyn.analysis.nonlinear.HarmonicBalance and ContinuationOfHarmonicBalance: the linear oscillator against
#           its analytic solution; the frequency response of the forced Duffing oscillator through its two folds
#           against shooting, with the stability by the Floquet multipliers; a forced pendulum as a mass point on a
#           distance constraint - the constraint and its Lagrange multiplier balanced with the motion - against
#           shooting on the pendulum in its angle, at one frequency and through the folds of its softening response;
#           the limit cycle of the van der Pol oscillator with its frequency as an unknown.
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
from exudyn.analysis import (HarmonicBalance, ContinuationOfHarmonicBalance, PeriodicSolution,
                                      ContinuationOfPeriodicSolutions)
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform
import numpy as np
esym = exu.symbolic

testIsActive = exu.sys.get('testIsActive', False)

checks = []
SC = exu.SystemContainer()

def CreateOscillator(SC, Force, damping, stiffness, variable, value):
    """a new mbs in SC with x_tt + damping x_t + stiffness x = Force(mbs, t, x, x_t), Force a symbolic user function
    that reads the named variable; returns mbs"""
    SC.Reset()
    mbs = SC.AddSystem()
    esym.Real(variable, value, scope=mbs)
    def UFforce(mbs, t, itemNumber, q, q_t):
        return [Force(mbs, t, q[0], q_t[0])]
    node = mbs.AddNode(NodeGenericODE2(referenceCoordinates=[0], initialCoordinates=[0], initialCoordinates_t=[0],
                                       numberOfODE2Coordinates=1))
    oscillator = mbs.AddObject(ObjectGenericODE2(nodeNumbers=[node], massMatrix=np.eye(1),
                                                 stiffnessMatrix=stiffness*np.eye(1),
                                                 dampingMatrix=damping*np.eye(1), forceUserFunction=UFforce))
    mbs.SetObjectParameter(oscillator, 'forceUserFunction',
                           CreateSymbolicUserFunction(mbs, UFforce, 'forceUserFunction', oscillator))
    mbs.Assemble()
    return mbs

def SetOmega(mbs, value):
    mbs.symbolicVariables.Set('Omega', value)

#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the forced Duffing oscillator x_tt + 2 zeta x_t + x + beta x^3 = F cos(Omega t)
(zeta, F) = (0.05, 0.1)
def Duffing(beta):
    def Force(mbs, t, x, x_t):
        return -beta*x**3 + F*np.cos(mbs.symbolicVariables.Get('Omega')*t) #checkPythonMath: allowed - a symbolic.Real
    return Force

#the linear oscillator is exact with one harmonic: x = A cos(Omega t - phi)
mbs = CreateOscillator(SC, Duffing(0.), 2*zeta, 1., 'Omega', 1.)
errors = []
for Omega in [0.9, 1., 1.1]:
    SetOmega(mbs, Omega)
    result = HarmonicBalance(mbs, frequency=Omega, numberOfHarmonics=1)
    A = F/cMath.sqrt((1 - Omega**2)**2 + (2*zeta*Omega)**2)
    phi = cMath.atan2(2*zeta*Omega, 1 - Omega**2)
    errors += [cMath.norm(result['coefficients'][:, 0] - [0., A*cMath.cos(phi), A*cMath.sin(phi)])/A]
    checks += [result['stable']]
exu.Print('linear oscillator: the relative errors of the coefficients', errors)
checks += [max(errors) < 1e-12]

#the frequency response by harmonic balance against shooting
mbs = CreateOscillator(SC, Duffing(1.), 2*zeta, 1., 'Omega', 0.5)
balance = ContinuationOfHarmonicBalance(mbs, SetOmega, 0.5, 2., stepSize=0.05, frequency=lambda Omega: Omega,
                                        numberOfHarmonics=5)
shooting = ContinuationOfPeriodicSolutions(mbs, SetOmega, 0.5, 2., stepSize=0.05, period=lambda Omega: 2*np.pi/Omega,
                                           numberOfSteps=400)
(foldsBalance, foldsShooting) = ([p['parameter'] for p in r['specialPoints']] for r in [balance, shooting])
amplitudes = balance['amplitudes'][:, :, 0] #per point the harmonics 0 to 5
exu.Print('Duffing:', len(balance['parameter']), 'points by harmonic balance, folds', foldsBalance, ', by shooting',
          foldsShooting, '; the largest amplitudes of the harmonics', np.max(amplitudes, axis=0))
checks += [[p['type'] for p in balance['specialPoints']] == ['limit', 'limit']]
checks += [len(foldsShooting) == 2 and max(abs(np.array(foldsBalance) - foldsShooting)) < 1e-5]
checks += [np.max(amplitudes[:, [0, 2, 4]]) < 1e-12, np.max(amplitudes[:, 5]) < 1e-3] #odd harmonics only
(k0, k1) = (balance['specialPoints'][0]['index'], balance['specialPoints'][1]['index'])
counts = balance['unstableDirections']
checks += [np.all(counts[:k0] == 0), np.all(counts[k0:k1] == 1), np.all(counts[k1:] == 0)]
#one point against shooting: the state at t = 0
SetOmega(mbs, 1.)
pointBalance = HarmonicBalance(mbs, frequency=1., numberOfHarmonics=7)
pointShooting = PeriodicSolution(mbs, period=2*np.pi, numberOfSteps=1000)
x0 = pointBalance['TimeHistory'](0.)[0, 0]
exu.Print('Duffing at Omega = 1: x(0) by harmonic balance', x0, ', by shooting', pointShooting['state'][0])
checks += [abs(x0 - pointShooting['state'][0]) < 1e-7]

#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a pendulum of length 1 and mass 1 under gravity 1: a mass point on a distance constraint to the origin, a viscous
#damper d on its velocity and a horizontal force F cos(Omega t); in the angle: phi_tt + d phi_t + sin(phi) =
#F cos(phi) cos(Omega t)
(d, Fp) = (0.1, 0.2)
SC.Reset()
mbs = SC.AddSystem()
esym.Real('Omega', 0.6, scope=mbs)
node = mbs.AddNode(NodePoint2D(referenceCoordinates=[0, -1]))
mbs.AddObject(MassPoint2D(nodeNumber=node, mass=1.))
mMass = mbs.AddMarker(MarkerNodePosition(nodeNumber=node))
mOrigin = mbs.AddMarker(MarkerBodyPosition(bodyNumber=mbs.AddObject(ObjectGround()), localPosition=[0, 0, 0]))
mbs.AddObject(DistanceConstraint(markerNumbers=[mOrigin, mMass], distance=1.))
mbs.AddObject(CartesianSpringDamper(markerNumbers=[mOrigin, mMass], stiffness=[0, 0, 0], damping=[d, d, 0]))
mbs.AddLoad(Force(markerNumber=mMass, loadVector=[0, -1., 0]))
def UFload(mbs, t, load):
    return [Fp*np.cos(mbs.symbolicVariables.Get('Omega')*t), 0, 0] #checkPythonMath: allowed - a symbolic.Real
load = mbs.AddLoad(Force(markerNumber=mMass, loadVector=[0, 0, 0], loadVectorUserFunction=UFload))
mbs.SetLoadParameter(load, 'loadVectorUserFunction', CreateSymbolicUserFunction(mbs, UFload, 'loadVectorUserFunction', load))
mbs.Assemble()
pendulum = mbs

def PendulumAngle(mbs, t, phi, phi_t):
    return -np.sin(phi) + Fp*np.cos(phi)*np.cos(mbs.symbolicVariables.Get('Omega')*t) #checkPythonMath: allowed - a symbolic.Real
SCangle = exu.SystemContainer()
angle = CreateOscillator(SCangle, PendulumAngle, d, 0., 'Omega', 0.6) #sin(phi) is in the force

Omega = 0.6
for system in [pendulum, angle]:
    SetOmega(system, Omega)
result = HarmonicBalance(pendulum, frequency=Omega, numberOfHarmonics=9)
reference = PeriodicSolution(angle, period=2*np.pi/Omega, numberOfSteps=1000)
phi0 = reference['state'][0]
q0 = result['TimeHistory'](0.)[0]
exu.Print('pendulum at Omega =', Omega, ': the mass point at t = 0 by harmonic balance', q0, ', in the angle by shooting',
          [cMath.sin(phi0), 1 - cMath.cos(phi0)], '; the tension a0', result['algebraicCoefficients'][0], ', multipliers',
          result['multipliers'])
checks += [abs(q0[0] - cMath.sin(phi0)) < 1e-8, abs(q0[1] - (1 - cMath.cos(phi0))) < 1e-8, result['multipliers'] is None]

#the softening response through its folds, against shooting in the angle
balance = ContinuationOfHarmonicBalance(pendulum, SetOmega, 0.6, 1.2, stepSize=0.02, frequency=lambda Omega: Omega,
                                        numberOfHarmonics=9)
shooting = ContinuationOfPeriodicSolutions(angle, SetOmega, 0.6, 1.2, stepSize=0.02, period=lambda Omega: 2*np.pi/Omega,
                                           numberOfSteps=400)
(foldsBalance, foldsShooting) = ([p['parameter'] for p in r['specialPoints'] if p['type'] == 'limit']
                                 for r in [balance, shooting])
exu.Print('pendulum:', len(balance['parameter']), 'points, folds by harmonic balance', foldsBalance, ', by shooting',
          foldsShooting)
checks += [len(foldsBalance) == 2, len(foldsShooting) == 2, np.all(balance['unstableDirections'] == -1)]
checks += [len(foldsBalance) == 2 and max(abs(np.array(foldsBalance) - foldsShooting)) < 1e-5]

#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#van der Pol, x_tt - mu (1 - x^2) x_t + x = 0 at mu = 1: the frequency 2 pi/6.6632868593231 as an unknown
def VanDerPol(mbs, t, x, x_t):
    return mbs.symbolicVariables.Get('mu')*(1 - x**2)*x_t
mbs = CreateOscillator(SC, VanDerPol, 0., 1., 'mu', 1.)
mbs.systemData.SetODE2Coordinates([2.], configuration=exu.ConfigurationType.Initial) #the amplitude of the guess
errors = []
for H in [5, 10, 20]:
    result = HarmonicBalance(mbs, frequency=1., numberOfHarmonics=H, autonomous=True)
    errors += [abs(2*np.pi/result['frequency'] - 6.6632868593231)]
exu.Print('van der Pol: the error of the period with 5, 10 and 20 harmonics', errors, ', multipliers',
          result['multipliers'])
checks += [errors[0] > errors[1] > errors[2], errors[2] < 1e-9, result['stable']]

failed = len(checks) - sum(checks)
exu.Print('failed checks:', failed, checks)
testResult = failed
exu.Print('solution of harmonicBalanceTest=', testResult)
exu.sys['testResult'] = testResult
