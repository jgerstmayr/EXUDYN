#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The linear analysis of exudyn.analysis.linear: (1) ComputeLinearStateSpace of a mass on a spring-damper
#           against the analytic A, B, C, D, with the position, its first and second derivative and a velocity sensor
#           as outputs; ComputeFrequencyResponse against H = 1/(k - omega^2 m + j omega d); ComputePSDResponse under white
#           noise against the analytic RMS value sqrt(pi f0 S0/(4 zeta k^2)); (2) two masses with two inputs: the state
#           space in the coordinates and in the modes give the same frequency response, modal damping ratios, and the
#           PSD of correlated inputs; (3) a pendulum on a distance constraint, linearized at its static equilibrium:
#           the eigenvalues +-i sqrt(g/L) and the transfer function from a horizontal force to the position and the
#           acceleration of the mass. The result is the RMS value of (1) and the number of failed checks.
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
from exudyn.analysis import ComputeLinearStateSpace, ComputeFrequencyResponse, ComputePSDResponse
import numpy as np
from exudyn import cMath #the functions of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('linearStateSpaceTest: FAILED: ' + message)
        failed += 1

def RelativeError(value, reference):
    return np.max(np.abs(np.asarray(value) - np.asarray(reference)))/np.max(np.abs(reference))

SC = exu.SystemContainer()
mbs = SC.AddSystem()

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) a mass on a spring-damper, a force as input
(m, k, d) = (2., 800., 4.)
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
nMass = mbs.AddNode(Node1D(referenceCoordinates=[0]))
mbs.AddObject(ObjectMass1D(nodeNumber=nMass, mass=m))
mMass = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nMass, coordinate=0))
mbs.AddObject(ObjectConnectorCoordinateSpringDamper(markerNumbers=[mGround, mMass], stiffness=k, damping=d))
lForce = mbs.AddLoad(LoadCoordinate(markerNumber=mMass, load=1, name='force'))
sPosition = mbs.AddSensor(SensorNode(nodeNumber=nMass, outputVariableType=exu.OutputVariableType.Coordinates, name='x',
                                     storeInternal=True))
sVelocity = mbs.AddSensor(SensorNode(nodeNumber=nMass, outputVariableType=exu.OutputVariableType.Coordinates_t, name='v',
                                     storeInternal=True))
mbs.Assemble()

stateSpace = ComputeLinearStateSpace(mbs, inputs=[lForce],
                                     outputs=[sPosition, {'sensor': sPosition, 'derivative': 1, 'name': 'x_t'},
                                              {'sensor': sPosition, 'derivative': 2, 'name': 'x_tt'}, sVelocity])
A = np.array([[0, 1], [-k/m, -d/m]])
B = np.array([[0], [1/m]])
C = np.array([[1, 0], [0, 1], [-k/m, -d/m], [0, 1]])
D = np.array([[0], [0], [1/m], [0]])
Check(np.allclose(stateSpace['A'], A, rtol=1e-10, atol=0) and np.allclose(stateSpace['B'], B, rtol=1e-10, atol=0),
      'A, B of the oscillator: ' + str(stateSpace['A']) + str(stateSpace['B']))
Check(np.allclose(stateSpace['C'], C, rtol=1e-7, atol=1e-7) and np.allclose(stateSpace['D'], D, rtol=1e-7, atol=1e-7),
      'C, D of the oscillator: ' + str(stateSpace['C']) + str(stateSpace['D']))
Check(stateSpace['outputNames'] == ['x', 'x_t', 'x_tt', 'v'] and stateSpace['inputNames'] == ['force'], 'the names')

frequencies = np.array([0.5, 3., 3.2, 10., 50.])
response = ComputeFrequencyResponse(stateSpace, frequencies)
omega = 2*np.pi*frequencies
H = 1/(k - omega**2*m + 1j*omega*d)
for (i, factor) in enumerate([1, 1j*omega, -omega**2, 1j*omega]):
    Check(RelativeError(response['H'][:, i, 0], factor*H) < 1e-7, 'the frequency response of output ' + str(i))
Check(np.allclose(response['phaseDeg'][:, 0, 0], np.degrees(np.unwrap(np.angle(H))), atol=1e-5), 'the phase of the position')

#white noise of the force: RMS of the position
S0 = 0.5 #N^2/Hz, one-sided
f0 = np.sqrt(k/m)/(2*np.pi)
zeta = d/(2*np.sqrt(k*m))
fine = ComputeFrequencyResponse(stateSpace, np.linspace(0, 100*f0, 20001))
psd = ComputePSDResponse(fine, inputPSD=np.full(20001, S0))
rmsAnalytic = np.sqrt(np.pi*f0*S0/(4*zeta*k**2))
exu.Print('linearStateSpaceTest: RMS of the position', psd['rms'][0], ', analytic', rmsAnalytic)
Check(abs(psd['rms'][0]/rmsAnalytic - 1) < 1e-4, 'the RMS value of the position under white noise')
Check(np.allclose(psd['autoPSD'][:, 0], S0*fine['magnitude'][:, 0, 0]**2), 'the PSD of the position')
rms = psd['rms'][0]

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) two masses in a chain, a force on each
mbs.Reset()
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
(markers, loads) = ([mGround], [])
for i in range(2):
    node = mbs.AddNode(Node1D(referenceCoordinates=[0]))
    mbs.AddObject(ObjectMass1D(nodeNumber=node, mass=[1., 2.][i]))
    markers.append(mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=0)))
    mbs.AddObject(ObjectConnectorCoordinateSpringDamper(markerNumbers=markers[-2:], stiffness=[1000., 500.][i], damping=[1., 2.][i]))
    loads.append(mbs.AddLoad(LoadCoordinate(markerNumber=markers[-1], load=1)))
sensors = [mbs.AddSensor(SensorMarker(markerNumber=marker, outputVariableType=exu.OutputVariableType.Coordinates,
                                      storeInternal=True)) for marker in markers[1:]]
mbs.Assemble()
frequencies = np.linspace(0.1, 20, 50)
full = ComputeFrequencyResponse(ComputeLinearStateSpace(mbs, inputs=loads, outputs=sensors), frequencies)
modalStateSpace = ComputeLinearStateSpace(mbs, inputs=[{'load': loads[0], 'name': 'F0'}, loads[1]], outputs=sensors, numberOfModes=2)
modal = ComputeFrequencyResponse(modalStateSpace, frequencies)
Check(RelativeError(modal['H'], full['H']) < 1e-9, 'the frequency response in the modes and in the coordinates')
Check(np.allclose(modalStateSpace['massMatrix'], np.eye(2)), 'the modes are mass-normalized')
damped = ComputeLinearStateSpace(mbs, inputs=loads, outputs=sensors, numberOfModes=2, modalDampingRatios=[0.01, 0.03])
values = np.linalg.eigvals(damped['A'])
values = values[values.imag > 0]
values = values[np.argsort(np.abs(values))]
Check(np.allclose(-values.real/np.abs(values), [0.01, 0.03]) and np.allclose(np.abs(values)/(2*np.pi), damped['eigenFrequenciesHz']),
      'the modal damping ratios ' + str(values))
#uncorrelated inputs as a diagonal cross-spectral matrix, fully correlated inputs as their sum
S = np.array([1., 3.])
uncorrelated = ComputePSDResponse(full, np.tile(S, (len(frequencies), 1)))
diagonal = ComputePSDResponse(full, np.tile(np.diag(S), (len(frequencies), 1, 1)))
Check(np.allclose(uncorrelated['Syy'], diagonal['Syy'], rtol=1e-14, atol=0), 'uncorrelated inputs given in two forms')
correlated = ComputePSDResponse(full, lambda f: np.ones((len(f), 2, 2)), frequencyRange=[1, 10])
Check(np.allclose(correlated['autoPSD'], np.abs(full['H'][:, :, 0] + full['H'][:, :, 1])**2), 'fully correlated inputs')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) a pendulum: a mass point on a distance constraint, under gravity, started at an angle and linearized at its
#    static equilibrium, where the reaction force gives the stiffness
(m, L, g) = (0.5, 0.8, 9.81)
mbs.Reset()
oGround = mbs.AddObject(ObjectGround())
nPoint = mbs.AddNode(NodePoint2D(referenceCoordinates=[L*cMath.sin(0.3), -L*cMath.cos(0.3)]))
mbs.AddObject(ObjectMassPoint2D(nodeNumber=nPoint, mass=m))
mPoint = mbs.AddMarker(MarkerNodePosition(nodeNumber=nPoint))
mbs.AddObject(ObjectConnectorDistance(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround)), mPoint], distance=L))
mbs.AddLoad(LoadForceVector(markerNumber=mPoint, loadVector=[0, -m*g, 0]))
lHorizontal = mbs.AddLoad(LoadForceVector(markerNumber=mPoint, loadVector=[1, 0, 0], name='Fx'))
mbs.Assemble()
initial = mbs.systemData.GetODE2Coordinates(exu.ConfigurationType.Initial)
position = {'marker': mPoint, 'variableType': exu.OutputVariableType.Position, 'components': [0]}
pendulum = ComputeLinearStateSpace(mbs, inputs=[lHorizontal], outputs=[position, dict(position, derivative=2)],
                                   computeAtStaticEquilibrium=True)
Check(np.allclose(mbs.systemData.GetODE2Coordinates(exu.ConfigurationType.Initial), initial)
      and mbs.GetLoad(lHorizontal)['loadVector'][0] == 1, 'the initial state and the input load are restored')
values = np.linalg.eigvals(pendulum['A'])
Check(len(values) == 2 and np.allclose(np.sort(values.imag), [-np.sqrt(g/L), np.sqrt(g/L)], rtol=1e-6)
      and np.max(np.abs(values.real)) < 1e-6, 'the eigenvalues of the pendulum: ' + str(values))
Check(abs(pendulum['linearizationCoordinates'][0] + L*cMath.sin(0.3)) < 1e-8, 'the static equilibrium: ' + str(pendulum['linearizationCoordinates']))
frequencies = np.array([0.1, 1., 5.])
omega = 2*np.pi*frequencies
H = 1/(m*g/L - m*omega**2)
response = ComputeFrequencyResponse(pendulum, frequencies)
Check(RelativeError(response['H'][:, 0, 0], H) < 1e-6 and RelativeError(response['H'][:, 1, 0], -omega**2*H) < 1e-6,
      'the transfer functions of the pendulum: ' + str(response['H'][:, :, 0]))
Check(abs(pendulum['D'][1, 0] - 1/m) < 1e-6, 'the feedthrough of the acceleration, 1/m')

if not testIsActive:
    import exudyn.plot
    exudyn.plot.PlotFrequencyResponse(ComputeFrequencyResponse(stateSpace, np.linspace(0.1, 20, 500)), outputIndex=[0, 2],
                                      figureName='oscillator')

u = rms*1e3 + failed
exu.Print('solution of linearStateSpaceTest=', u)
exu.sys['testResult'] = u
