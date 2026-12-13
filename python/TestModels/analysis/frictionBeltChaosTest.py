#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The nonlinear analysis of a friction oscillator on a moving belt, as in Examples/frictionBeltChaos.py: a
#           block on a spring, driven by a harmonic force and by the LuGre friction of the belt (Canudas de Wit et al.
#           1995), its coordinates [x, v, z] with the bristle deflection z in an ObjectGenericODE1 whose right-hand
#           side is a symbolic user function; in the stroboscopic section and by the largest Lyapunov exponent and the
#           0-1 test: period 1 at the excitation frequency 2.3, period 2 at 1.4, chaos at 1.1.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-05
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.advancedUtilities import CreateSymbolicUserFunction
from exudyn.analysis import BifurcationDiagram, LargestLyapunovExponent
from exudyn.signalProcessing import ZeroOneTestForChaos
import numpy as np
esym = exu.symbolic

testIsActive = exu.sys.get('testIsActive', False)

#nondimensional: mass, stiffness and natural frequency 1; the force amplitude F0, the belt speed vb; LuGre: bristle
#stiffness and damping, viscous friction, Coulomb and static friction force, Stribeck velocity
(m, k, F0, vb) = (1., 1., 0.5, 0.2)
(sigma0, sigma1, sigma2, Fc, Fs, vs) = (100., 5., 0., 0.5, 1., 0.1)

def RHS(mbs, t, itemNumber, q):
    """x_t = v, m v_t = -k x + F_friction + F0 cos(Omega t), z_t of LuGre; numpy functions, so that it records"""
    (x, v, z) = (q[0], q[1], q[2])
    vRelative = vb - v #the belt relative to the block
    g = (Fc + (Fs - Fc)*np.exp(-(vRelative/vs)**2))/sigma0 #checkPythonMath: allowed - a symbolic.Real
    z_t = vRelative - np.abs(vRelative)*z/g
    friction = sigma0*z + sigma1*z_t + sigma2*vRelative
    return [v, (-k*x + friction + F0*np.cos(mbs.symbolicVariables.Get('Omega')*t))/m, z_t] #checkPythonMath: allowed - a symbolic.Real

def CreateModel(mbs, Omega):
    """the oscillator in mbs, with the excitation frequency as the named variable 'Omega'; returns its sensor"""
    esym.Real('Omega', Omega, scope=mbs)
    node = mbs.AddNode(NodeGenericODE1(referenceCoordinates=[0, 0, 0], initialCoordinates=[0, 0, 0],
                                       numberOfODE1Coordinates=3))
    oscillator = mbs.AddObject(ObjectGenericODE1(nodeNumbers=[node], rhsUserFunction=RHS))
    mbs.variables['symbolicRHS'] = CreateSymbolicUserFunction(mbs, RHS, 'rhsUserFunction', oscillator)
    mbs.SetObjectParameter(oscillator, 'rhsUserFunction', mbs.variables['symbolicRHS'])
    return mbs.AddSensor(SensorNode(nodeNumber=node, outputVariableType=exu.OutputVariableType.Coordinates,
                                    storeInternal=True, writeToFile=False))

def SetOmega(mbs, value):
    mbs.symbolicVariables.Set('Omega', value)

def NumberOfPoints(points, tolerance=1e-4):
    """the number of distinct points: one more than the gaps between the sorted points larger than tolerance"""
    return 1 + int(np.sum(np.diff(np.sort(points)) > tolerance))

SC = exu.SystemContainer()
mbs = SC.AddSystem()
sensor = CreateModel(mbs, 1.)
mbs.Assemble()

checks = []

stepSize = 0.005 #a divisor of the period below it: the stroboscopic section on the steps
for (Omega, expected) in [(2.3, 1), (1.4, 2), (1.1, None)]:
    T = 2*np.pi/Omega
    (values, x) = BifurcationDiagram(mbs, SetOmega, [Omega], sensor, tTransient=100*T, tRecord=300*T,
                                     stepSize=stepSize, sectionPeriod=T)
    K = ZeroOneTestForChaos(x)
    (exponent, times, estimates) = LargestLyapunovExponent(lambda mbs: CreateModel(mbs, Omega), tEnd=200*T,
                                                           interval=T, stepSize=stepSize, tTransient=50*T)
    exu.Print('Omega =', Omega, ':', NumberOfPoints(x), 'distinct points in the section, K =', K,
              ', the largest Lyapunov exponent', exponent)
    if expected is None: #chaos
        checks += [NumberOfPoints(x) > 200, K > 0.9, exponent > 0.02]
    else:
        checks += [NumberOfPoints(x) == expected, K < 0.3, exponent < -0.05]

failed = len(checks) - sum(checks)
exu.Print('failed checks:', failed, checks)
testResult = failed
exu.Print('solution of frictionBeltChaosTest=', testResult)
exu.sys['testResult'] = testResult
