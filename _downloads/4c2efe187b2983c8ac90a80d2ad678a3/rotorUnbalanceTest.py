#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The unbalance response of a Jeffcott (Laval) rotor by harmonic balance, exudyn.analysis.ComputeUnbalanceResponse:
#           the disk as a mass point on an elastic shaft with external damping, an unbalance m e turning with the speed;
#           (1) the linear shaft against the analytic amplitude r = e Omega^2/sqrt((Omega_c^2 - Omega^2)^2 + (c Omega/m)^2);
#           (2) a hardening bearing, the isotropic cubic spring force k3 |u|^2 u, whose response is a circular whirl
#           r^2 ((k + k3 r^2 - m Omega^2)^2 + (c Omega)^2) = (m e Omega^2)^2 with two fold points; the branch through
#           them, the points on the analytic curve, the middle branch unstable by the Floquet multipliers, and a point
#           against exudyn.analysis.HarmonicBalance at one speed; the model unchanged afterwards (the loads deleted).
#           The test suite runs fewer speeds, 2 harmonics and the stability at three points (by HarmonicBalance).
#           The result is the largest amplitude of the nonlinear rotor (in mm), the speeds of the folds (in rad/s,
#           times 1e-3) and the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-07
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.analysis import ComputeUnbalanceResponse, HarmonicBalance
import numpy as np
import exudyn.cMath as cMath

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('rotorUnbalanceTest: FAILED: ' + message)
        failed += 1

(m, k, c) = (10., 4e5, 40.)    #disk mass, shaft stiffness, external damping
me = 1e-3                      #unbalance: mass times eccentricity, kg m
Omega_c = np.sqrt(k/m)         #the critical speed, 200 rad/s

def Rotor(k3):
    """the Jeffcott rotor on a shaft with the cubic bearing stiffness k3"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    mbs.variables['speed'] = 0.
    oGround = mbs.CreateGround()
    oDisk = mbs.CreateMassPoint(referencePosition=[0, 0, 0], mass=m)
    def Shaft(mbs, t, itemNumber, u, v, stiffness, damping, offset): #the isotropic cubic bearing
        r2 = u[0]**2 + u[1]**2
        return [k*u[0] + k3*r2*u[0] + c*v[0], k*u[1] + k3*r2*u[1] + c*v[1], k*u[2] + c*v[2]]
    mbs.CreateCartesianSpringDamper(itemNumbers=[oGround, oDisk], stiffness=[k, k, k], damping=[c, c, c],
                                    springForceUserFunction=Shaft)
    mDisk = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oDisk))
    mbs.Assemble()
    return (SC, mbs, mDisk)

def SetSpeed(mbs, speed): #the model has no term of the speed; the unbalance force turns with it
    mbs.variables['speed'] = speed

def Outputs(mDisk):
    return [{'marker': mDisk, 'variableType': exu.OutputVariableType.Displacement, 'components': [0, 1]}]

#the full run: the speeds of the figures, 3 harmonics and the Floquet multipliers along the branch (10 s); the suite:
#fewer speeds around the folds, 2 harmonics (exact for the circular whirl) and the stability at three points (0.5 s)
if testIsActive:
    (linearSpeeds, nonlinearSpeeds, nHarmonics, stabilityAlongBranch) = (np.linspace(100, 300, 5), np.linspace(190, 250, 7), 2, False)
else:
    (linearSpeeds, nonlinearSpeeds, nHarmonics, stabilityAlongBranch) = (np.linspace(100, 300, 21), np.linspace(150, 300, 31), 3, True)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the linear rotor against the analytic amplitude
(SC, mbs, mDisk) = Rotor(0.)
(nLoads, nMarkers) = (mbs.systemData.NumberOfLoads(), mbs.systemData.NumberOfMarkers())
linear = ComputeUnbalanceResponse(mbs, SetSpeed, linearSpeeds, [{'marker': mDisk, 'massEccentricity': me}],
                                  Outputs(mDisk), numberOfHarmonics=1, computeStability=False)
speeds = linear['speeds']
analytic = (me/m)*speeds**2/np.sqrt((Omega_c**2 - speeds**2)**2 + (c*speeds/m)**2)
Check(np.max(np.abs(linear['amplitudes'][:, 0]/analytic - 1)) < 1e-8 and np.max(np.abs(linear['amplitudes'][:, 1]/analytic - 1)) < 1e-8,
      'the linear amplitudes against the analytic ones')
Check(np.allclose(linear['peaks'], linear['amplitudes'], rtol=2e-3), 'the peaks of a harmonic response are its amplitudes')
Check(linear['outputNames'] == ['marker' + str(mDisk) + '.Displacement.' + x for x in 'xy'] and speeds[-1] >= linearSpeeds[-1] - 1e-8,
      'the names of the outputs and the speeds to the end: ' + str(linear['outputNames']))
Check(mbs.systemData.NumberOfLoads() == nLoads and mbs.systemData.NumberOfMarkers() == nMarkers, 'the unbalance loads deleted afterwards, the markers kept')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the hardening bearing: the branch through the two fold points
k3 = 4e9  #the frequency of the whirl rises by 25 rad/s at the peak, against the half width c/m of 4 rad/s
(SC, mbs, mDisk) = Rotor(k3)
result = ComputeUnbalanceResponse(mbs, SetSpeed, nonlinearSpeeds, [{'marker': mDisk, 'massEccentricity': me, 'phase': 0.3}],
                                  Outputs(mDisk), numberOfHarmonics=nHarmonics, computeStability=stabilityAlongBranch)
(speeds, r) = (result['speeds'], result['amplitudes'][:, 0])
residual = r**2*((k + k3*r**2 - m*speeds**2)**2 + (c*speeds)**2)/(me*speeds**2)**2 - 1
Check(np.max(np.abs(residual)) < 1e-7, 'the points of the branch on the analytic curve, largest relative residual ' + str(np.max(np.abs(residual))))
folds = [p for p in result['specialPoints'] if p['type'] == 'limit']
Check(len(folds) == 2, str(len(folds)) + ' fold points instead of 2')
foldSpeeds = sorted(p['parameter'] for p in folds)
middle = [] if len(folds) != 2 else list(range(min(p['index'] for p in folds) + 1, max(p['index'] for p in folds) - 1))
exu.Print('rotorUnbalanceTest: largest amplitude (mm):', 1e3*np.max(r), ', the folds at', foldSpeeds, 'rad/s')

#points of the branch by HarmonicBalance, with the unbalance as the load of a user function at the speed Omega
Omega = 0.
def Unbalance(mbs, t, load):
    return [me*Omega**2*cMath.cos(Omega*t + 0.3), me*Omega**2*cMath.sin(Omega*t + 0.3), 0]
mbs.AddLoad(LoadForceVector(markerNumber=mDisk, loadVector=[0, 0, 0], loadVectorUserFunction=Unbalance))
mbs.Assemble()
def PointByHarmonicBalance(i, computeStability):
    global Omega
    Omega = speeds[i]
    return HarmonicBalance(mbs, frequency=Omega, numberOfHarmonics=nHarmonics, computeStability=computeStability,
                           initialCoefficients=result['branch']['coefficients'][i])

i = int(np.argmax(r))
Check(abs(PointByHarmonicBalance(i, False)['amplitudes'][1, 0]/r[i] - 1) < 1e-8, 'the largest amplitude against HarmonicBalance at its speed')
if stabilityAlongBranch:
    stable = result['stable']
    Check(len(middle) > 0 and not np.any(stable[middle]) and stable[0] and stable[-1], 'the middle branch unstable, the ends stable')
else: #the first, a middle and the last point
    stable = [PointByHarmonicBalance(j, True)['stable'] for j in [0, middle[len(middle)//2] if len(middle) else 0, len(speeds) - 1]]
    Check(len(middle) > 0 and stable == [True, False, True], 'the middle branch unstable, the ends stable: ' + str(stable))

u = 1e3*np.max(r) + 1e-3*sum(foldSpeeds) + failed
exu.Print('solution of rotorUnbalanceTest=', u)
exu.sys['testResult'] = u
exu.sys['testTolerance'] = 1e-8 #the points of the arc length and the folds, by Newton to 1e-10
