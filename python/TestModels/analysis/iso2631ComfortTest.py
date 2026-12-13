#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The ride comfort by ISO 2631-1 of exudyn.analysis.comfort: (1) a seat, a mass on a spring-damper, excited by
#           a harmonic force, simulated; ComputeISO2631Comfort of its stored acceleration sensor against the steady
#           response weighted by ISO2631Weighting; (2) a sine against the analytic values a_w = |W| a/sqrt(2),
#           VDV = |W| a (3T/8)^(1/4) and the steady weighted signal; (3) three axes for the health, the total value with
#           the factors 1.4 of x and y; motion sickness with Wf; (4) a random signal of given PSD (a multisine): its
#           weighted RMS value from the time signal and from the PSD with ISO2631Weighting; (5) the weighting factors of Wk
#           and Wd against those tabulated in the standard. The result is the weighted
#           RMS acceleration of the seat and the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-08
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.analysis import ComputeISO2631Comfort, ISO2631Weighting
import exudyn.graphics as graphics
import numpy as np
from exudyn import cMath #the functions of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('iso2631ComfortTest: FAILED: ' + message)
        failed += 1

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) a seat of 80 kg on a spring-damper (2 Hz, 20 percent damping), a vertical harmonic force of 4 Hz
(m, f0, zeta, F0, fF) = (80., 2., 0.2, 200., 4.)
(k, d) = (m*(2*np.pi*f0)**2, 2*zeta*m*2*np.pi*f0)
SC = exu.SystemContainer()
mbs = SC.AddSystem()
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
nSeat = mbs.AddNode(Node1D(referenceCoordinates=[0]))
mbs.AddObject(ObjectMass1D(nodeNumber=nSeat, mass=m, referenceRotation=RotationMatrixZ(np.pi/2), #moves along the global y axis
                           visualization=VObjectMass1D(graphicsData=[graphics.Brick(size=[0.4, 0.4, 0.4], color=graphics.color.steelblue)])))
mSeat = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nSeat, coordinate=0))
mbs.AddObject(ObjectConnectorCoordinateSpringDamper(markerNumbers=[mGround, mSeat], stiffness=k, damping=d))
mbs.AddLoad(LoadCoordinate(markerNumber=mSeat, loadUserFunction=lambda mbs, t, load: F0*cMath.sin(2*np.pi*fF*t)))
sAcceleration = mbs.AddSensor(SensorNode(nodeNumber=nSeat, outputVariableType=exu.OutputVariableType.Coordinates_tt,
                                         storeInternal=True))
mbs.Assemble()
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.endTime = 20
simulationSettings.timeIntegration.numberOfSteps = 20000
simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 1 #no numerical damping
simulationSettings.solution.file.write = not testIsActive
simulationSettings.solution.sensors.writePeriod = 1e-3
simulationSettings.timeIntegration.verboseMode = 0
mbs.SolveDynamic(simulationSettings)
if not testIsActive:
    mbs.SolutionViewer()

result = ComputeISO2631Comfort(mbs.GetSensorStoredData(sAcceleration), evaluation='comfort') #one column: z, Wk
omega = 2*np.pi*fF
amplitude = omega**2*F0/abs(k - m*omega**2 + 1j*omega*d) #the steady acceleration amplitude
awSteady = abs(ISO2631Weighting(fF, 'Wk'))*amplitude/np.sqrt(2)
exu.Print('iso2631ComfortTest: the seat: a_w =', result['aw'][0], ', of the steady response', awSteady)
Check(abs(result['aw'][0]/awSteady - 1) < 5e-3 and result['weightings'] == ['Wk'] and result['directions'] == ['z'],
      'the weighted RMS acceleration of the seat')
awSeat = result['aw'][0]

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) a sine of 4 Hz over 60 s
(a, f, T, h) = (1.5, 4., 60., 1e-3)
t = np.arange(int(round(T/h)))*h
result = ComputeISO2631Comfort(a*cMath.sin(2*np.pi*f*t), timeStep=h)
W = ISO2631Weighting(f, 'Wk')
steady = (t > 10) & (t < 50) #the filter starts at rest
Check(np.max(np.abs(result['weightedSignal'][steady, 0] - abs(W)*a*cMath.sin(2*np.pi*f*t[steady] + np.angle(W)))) < 1e-6,
      'the steady weighted signal of a sine')
for (name, value, expected, tolerance) in [('a_w', result['aw'][0], abs(W)*a/np.sqrt(2), 1e-3),
                                           ('VDV', result['VDV'][0], abs(W)*a*np.sqrt(np.sqrt(3*T/8)), 1e-3),
                                           ('MTVV', result['MTVV'][0], abs(W)*a/np.sqrt(2), 2e-2),
                                           ('crest factor', result['crestFactor'][0], np.sqrt(2), 4e-2)]: #the filter overshoots at the start
    exu.Print('iso2631ComfortTest: sine:', name, value, ', analytic', expected)
    Check(abs(value/expected - 1) < tolerance, 'the ' + name + ' of a sine: ' + str(value) + ' against ' + str(expected))
Check(not result['crestFactorAbove9'][0], 'a sine needs no VDV or MTVV')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) three axes for the health, as sensor data with the time in the first column
data = np.column_stack([t, a*cMath.sin(2*np.pi*1.*t), 0.5*a*cMath.sin(2*np.pi*2.*t), a*cMath.sin(2*np.pi*f*t)])
health = ComputeISO2631Comfort(data, evaluation='health')
Check(health['weightings'] == ['Wd', 'Wd', 'Wk'] and np.allclose(health['factors'], [1.4, 1.4, 1.]), 'the weightings of the health')
Check(abs(health['av'] - np.sqrt(np.sum((health['factors']*health['aw'])**2))) < 1e-14 and abs(health['aw'][2] - result['aw'][0]) < 1e-14,
      'the total value of the health')
Check(abs(health['aw'][0]/(abs(ISO2631Weighting(1., 'Wd'))*a/np.sqrt(2)) - 1) < 5e-3, 'a_w of x for the health: ' + str(health['aw'][0]/(abs(ISO2631Weighting(1., 'Wd'))*a/np.sqrt(2))))
tSickness = np.arange(0, 1200, 0.05) #20 minutes
sickness = ComputeISO2631Comfort(cMath.sin(2*np.pi*0.2*tSickness), timeStep=0.05, evaluation='motionSickness')
Check(sickness['weightings'] == ['Wf'] and abs(sickness['aw'][0]/(abs(ISO2631Weighting(0.2, 'Wf'))/np.sqrt(2)) - 1) < 1e-2,
      'motion sickness: ' + str(sickness['aw']))
try:
    ComputeISO2631Comfort(data, evaluation='motionSickness')
    Check(False, 'motion sickness has no weighting for x and y')
except ValueError:
    pass

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) a random acceleration with the one-sided PSD S(f) = S0 between 0.5 and 40 Hz, as a sum of sines with random phases
#    at the frequency lines of its period T: the weighted RMS of the time signal and of the PSD
(S0, T) = (0.02, 20.) #(m/s^2)^2/Hz, s
df = 1/T
t = np.arange(int(round(T/h)))*h
lines = np.arange(int(round(0.5/df)), int(round(40/df)) + 1)*df
phases = np.random.default_rng(1).uniform(0, 2*np.pi, len(lines))
signal = np.sqrt(2*S0*df)*cMath.sin(2*np.pi*np.outer(t, lines) + phases).sum(axis=1)
fromTime = ComputeISO2631Comfort(signal, timeStep=h)['aw'][0]
fromPSD = np.sqrt(np.sum(np.abs(ISO2631Weighting(lines, 'Wk'))**2*S0)*df)
exu.Print('iso2631ComfortTest: random: a_w of the time signal', fromTime, ', of the PSD', fromPSD)
Check(abs(fromTime/fromPSD - 1) < 2e-3, 'the weighted RMS value of a random signal, from the time signal and from the PSD')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(5) the weighting factors at third-octave frequencies, as tabulated in ISO 2631-1 (Table 3, factors x 1000)
tabulated = {'Wk': {0.5: 418, 1.: 482, 2.: 531, 4.: 967, 6.3: 1054, 8.: 1036, 31.5: 405, 80.: 132},
             'Wd': {0.5: 853, 1.: 1011, 2.: 890, 4.: 512, 8.: 253, 16.: 125}}
for (weighting, table) in tabulated.items():
    for (frequency, factor) in table.items():
        value = abs(ISO2631Weighting(frequency, weighting))
        Check(abs(value - factor/1000) < 1.5e-3, 'the weighting factor of ' + weighting + ' at ' + str(frequency) + ' Hz: ' + str(value))

u = awSeat + failed
exu.Print('solution of iso2631ComfortTest=', u)
exu.sys['testResult'] = u
