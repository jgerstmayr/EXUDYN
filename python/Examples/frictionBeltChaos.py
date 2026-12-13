#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The nonlinear analysis of a friction oscillator on a moving belt: a block on a spring, driven by a
#           harmonic force F0 cos(Omega t) and by the friction of the belt, which moves with the speed vb under it.
#           The friction is the LuGre model (Canudas de Wit et al. 1995) with a Stribeck curve: the bristle
#           deflection z is a state of its own, so the coordinates [x, v, z] are those of an ObjectGenericODE1, whose
#           right-hand side is a symbolic user function, computed in C++ at about the speed of a built-in item.
#           Over the excitation frequency Omega the bifurcation diagram by simulation (the stroboscopic section) and
#           the largest Lyapunov exponent show where the motion is periodic, where it sticks and slips in a
#           multiple of the period and where it is chaotic; the 0-1 test confirms the chaos from one signal.
#           The tests are in TestModels/analysis/frictionBeltChaosTest.py.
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
import matplotlib.pyplot as plt
import time
esym = exu.symbolic

#nondimensional: mass, stiffness and natural frequency 1; the force amplitude F0, the belt speed vb; LuGre: bristle
#stiffness and damping, viscous friction, Coulomb and static friction force, Stribeck velocity
(m, k, F0, vb) = (1., 1., 0.5, 0.2)
(sigma0, sigma1, sigma2, Fc, Fs, vs) = (100., 5., 0., 0.5, 1., 0.1)

def RHS(mbs, t, itemNumber, q):
    """x_t = v, m v_t = -k x + F_friction + F0 cos(Omega t), z_t of LuGre; numpy functions, so that it records"""
    (x, v, z) = (q[0], q[1], q[2])
    vRelative = vb - v #the belt relative to the block
    g = (Fc + (Fs - Fc)*np.exp(-(vRelative/vs)**2))/sigma0
    z_t = vRelative - np.abs(vRelative)*z/g
    friction = sigma0*z + sigma1*z_t + sigma2*vRelative
    return [v, (-k*x + friction + F0*np.cos(mbs.symbolicVariables.Get('Omega')*t))/m, z_t]

def CreateModel(mbs, Omega):
    """the oscillator in mbs, with the excitation frequency as the named variable 'Omega'; returns its sensor"""
    esym.Real('Omega', Omega, scope=mbs) #a value that changes after the recording
    node = mbs.AddNode(NodeGenericODE1(referenceCoordinates=[0, 0, 0], initialCoordinates=[0, 0, 0],
                                       numberOfODE1Coordinates=3))
    oscillator = mbs.AddObject(ObjectGenericODE1(nodeNumbers=[node], rhsUserFunction=RHS))
    mbs.variables['symbolicRHS'] = CreateSymbolicUserFunction(mbs, RHS, 'rhsUserFunction', oscillator)
    mbs.SetObjectParameter(oscillator, 'rhsUserFunction', mbs.variables['symbolicRHS'])
    return mbs.AddSensor(SensorNode(nodeNumber=node, outputVariableType=exu.OutputVariableType.Coordinates,
                                    storeInternal=True, writeToFile=False))

def SetOmega(mbs, value):
    mbs.symbolicVariables.Set('Omega', value)

SC = exu.SystemContainer()
mbs = SC.AddSystem()
sensor = CreateModel(mbs, 1.)
mbs.Assemble()

#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the bifurcation diagram: x at the multiples of the period T = 2 pi/Omega, after 100 periods of transient; every
#frequency from the block at rest; the step size is made a divisor of each period
stepSize = 0.005
start = time.time()
diagramOmegas = np.linspace(0.8, 2.4, 81)
points = [BifurcationDiagram(mbs, SetOmega, [Omega], sensor, tTransient=100*2*np.pi/Omega, tRecord=40*2*np.pi/Omega,
                             stepSize=stepSize, sectionPeriod=2*np.pi/Omega) for Omega in diagramOmegas]
(Omegas, x) = (np.concatenate([p[0] for p in points]), np.concatenate([p[1] for p in points]))
exu.Print('bifurcation diagram:', len(diagramOmegas), 'frequencies in', round(time.time() - start, 1), 's')

#the largest Lyapunov exponent at fewer frequencies; positive: chaos
start = time.time()
exponentOmegas = np.linspace(0.8, 2.4, 17)
exponents = [LargestLyapunovExponent(lambda mbs: CreateModel(mbs, Omega), tEnd=200*2*np.pi/Omega,
                                     interval=2*np.pi/Omega, stepSize=stepSize, tTransient=50*2*np.pi/Omega)[0]
             for Omega in exponentOmegas]
exu.Print('Lyapunov exponents:', len(exponentOmegas), 'frequencies in', round(time.time() - start, 1), 's')
for (Omega, exponent) in zip(exponentOmegas, exponents):
    exu.Print('  Omega =', round(Omega, 2), ': exponent', round(exponent, 3))

#the 0-1 test on the stroboscopic samples of one chaotic and one periodic frequency
for Omega in [1.1, 1.4]:
    T = 2*np.pi/Omega
    (values, samples) = BifurcationDiagram(mbs, SetOmega, [Omega], sensor, tTransient=100*T, tRecord=300*T,
                                           stepSize=stepSize, sectionPeriod=T)
    exu.Print('0-1 test at Omega =', Omega, ': K =', round(ZeroOneTestForChaos(samples), 3), '(1: chaos, 0: regular)')

#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
(figure, (axisDiagram, axisExponent)) = plt.subplots(2, 1, sharex=True, figsize=(8, 7))
axisDiagram.plot(Omegas, x, '.', markersize=1.5, color='tab:blue')
axisDiagram.set_ylabel('x at t = n T')
axisDiagram.set_title('friction oscillator on a belt: stroboscopic section and largest Lyapunov exponent')
axisDiagram.grid(True)
axisExponent.plot(exponentOmegas, exponents, 'o-', color='tab:red')
axisExponent.axhline(0., color='gray', linewidth=0.8)
axisExponent.set_xlabel('excitation frequency Omega')
axisExponent.set_ylabel('largest Lyapunov exponent')
axisExponent.grid(True)
figure.tight_layout()
plt.show()
