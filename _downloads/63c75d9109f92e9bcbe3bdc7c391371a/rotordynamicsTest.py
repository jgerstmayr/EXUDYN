#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The rotordynamics of exudyn.analysis on a Jeffcott (Laval) rotor: a rigid disk (NodeRigidBodyRxyz) on an
#           elastic shaft, the shaft as a Cartesian spring-damper with external damping and, by a user function, the
#           internal (rotating) damping of the shaft, as tilt springs, and two dampers on the axis that damp the tilt; ComputeCampbellDiagram over the speed with
#           mode tracking and the whirl of a point on the axis, against the analytic eigenvalues: the translation
#           m z'' + (ce + ci) z' + (k - i ci Omega) z = 0 (z = x + i y) and the gyroscopic splitting of the tilt,
#           Jt theta'' + (dtheta - i Jp Omega) theta' + ktheta theta = 0; ComputeCriticalSpeeds (the forward translation crosses
#           the 1x line near sqrt(k/m)); ComputeStabilityThreshold against Omega_s = sqrt(k/m) (1 + ce/ci).
#           The result is the critical speed, the threshold and two tilt frequencies, and the number of failed checks.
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
from exudyn.analysis import ComputeCampbellDiagram, ComputeCriticalSpeeds, ComputeStabilityThreshold
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('rotordynamicsTest: FAILED: ' + message)
        failed += 1

#the disk and the shaft
(m, r, w) = (10., 0.15, 0.03)        #mass, radius and width of the disk
Jp = 0.5*m*r**2                      #polar moment of inertia
Jt = m*(3*r**2 + w**2)/12            #transverse moment of inertia
(k, ce, ci) = (4e5, 20., 40.)        #shaft stiffness, external and internal damping
(kTheta, dTheta) = (2e4, 0.1)        #tilt stiffness and external damping of the shaft
h = 0.1                              #the distance of the dampers of the tilt from the disk
dPoint = dTheta/(2*h**2)             #their damping; they add 2 dPoint to the external damping of the translation
Omega_c = np.sqrt(k/m)               #the critical speed of the undamped Laval rotor

SC = exu.SystemContainer()
mbs = SC.AddSystem()
mbs.variables['speed'] = 0.
oGround = mbs.CreateGround()
oDisk = mbs.CreateRigidBody(inertia=InertiaCylinder(density=m/(np.pi*r**2*w), length=w, outerRadius=r, axis=2),
                            referencePosition=[0, 0, 0], nodeType=exu.NodeType.RotationRxyz)
nDisk = mbs.GetObject(oDisk)['nodeNumber']

def ShaftForce(mbs, t, itemNumber, u, v, stiffness, damping, offset):
    #the shaft force on the disk, with the internal damping of the rotating shaft: ci (v - Omega e_z x u)
    Omega = mbs.variables['speed']
    return [k*u[0] + damping[0]*v[0] + ci*(v[0] + Omega*u[1]),
            k*u[1] + damping[1]*v[1] + ci*(v[1] - Omega*u[0]),
            stiffness[2]*u[2] + damping[2]*v[2]]

mbs.CreateCartesianSpringDamper(itemNumbers=[oGround, oDisk], stiffness=[k, k, 1e9], damping=[ce - 2*dPoint, ce - 2*dPoint, 100.],
                                springForceUserFunction=ShaftForce)
for z in [-h, h]: #two dampers on the axis, fixed in space: the external damping of the tilt, dTheta = 2 dPoint h^2
    mbs.CreateCartesianSpringDamper(itemNumbers=[oGround, oDisk], localPosition0=[0, 0, z], localPosition1=[0, 0, z],
                                    stiffness=[0, 0, 0], damping=[dPoint, dPoint, 0])
mbs.CreateRigidBodySpringDamper(itemNumbers=[oGround, oDisk],
                                stiffness=np.diag([0, 0, 0, kTheta, kTheta, 0]), damping=np.zeros((6, 6)))
mAxis = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oDisk, localHT=exu.HT(translation=[0, 0, 0.1]))) #a point on the axis, for the whirl
mbs.Assemble()

def SetSpeed(mbs, speed):
    v = mbs.systemData.GetODE2Coordinates_t(configuration=exu.ConfigurationType.Initial)
    v[5] = speed #the spin, the third Tait-Bryan angle of the disk node
    mbs.systemData.SetODE2Coordinates_t(v, configuration=exu.ConfigurationType.Initial)
    mbs.variables['speed'] = speed

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the Campbell diagram against the analytic eigenvalues
speeds = np.linspace(0, 400, 21)
campbell = ComputeCampbellDiagram(mbs, SetSpeed, speeds, numberOfModes=4, whirlOutput=mAxis)
Check(campbell['eigenvalues'].shape == (len(speeds), 4), 'four modes at each speed')

def AnalyticEigenvalues(Omega):
    #z = x + i y and theta = phi_x + i phi_y: a root with Im > 0 is a forward whirl, one with Im < 0 a backward whirl,
    #whose eigenvalue of the real system is its conjugate
    translation = np.roots([m, ce + ci, k - 1j*ci*Omega])
    tilt = np.roots([Jt, dTheta - 1j*Jp*Omega, kTheta])
    (translation, tilt) = (np.concatenate([translation, np.conj(translation)]), np.concatenate([tilt, np.conj(tilt)]))
    return (translation, tilt)

maxError = 0.
for (i, Omega) in enumerate(speeds):
    (translation, tilt) = AnalyticEigenvalues(Omega)
    computed = campbell['eigenvalues'][i]
    expected = list(translation[translation.imag > 0]) + list(tilt[tilt.imag > 0])
    for value in expected: #each analytic eigenvalue is one of the computed ones
        maxError = max(maxError, np.min(np.abs(computed - value))/abs(value))
Check(maxError < 1e-6, 'the eigenvalues of the Campbell diagram against the analytic ones, relative error ' + str(maxError))

#the tracking: a column keeps its mode, the tilt modes split with forward above backward; at speed 0 the modes are
#double and their eigenvectors any combination, so the MAC to the next speed is that of the combination (0.5)
whirl = campbell['whirl']
Check(np.all(whirl[0] == 0) and np.all(whirl[1:] != 0), 'the whirl undecided at speed 0 (double modes), decided above')
Check(np.all(campbell['MAC'][2:] > 0.999), 'the modes tracked between the speeds')
tiltColumns = campbell['frequenciesHz'][0] > 1.5*Omega_c/(2*np.pi) #the tilt is above the translation at speed 0
frequencies = campbell['frequenciesHz'][-1]
tiltForward = 2*np.pi*frequencies[tiltColumns & (whirl[-1] == 1)][0]
tiltBackward = 2*np.pi*frequencies[tiltColumns & (whirl[-1] == -1)][0]
(_, tilt) = AnalyticEigenvalues(speeds[-1])
tilt = np.sort(tilt.imag[tilt.imag > 0]) #the backward and the forward whirl
Check(abs(tiltForward/tilt[1] - 1) < 1e-6 and abs(tiltBackward/tilt[0] - 1) < 1e-6,
      'the forward and backward whirl of the tilt at the highest speed')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the critical speed: the forward whirl of the translation crosses the 1x line
critical = ComputeCriticalSpeeds(campbell, orders=[1], whirl='forward')
exu.Print('critical speeds (rad/s):', critical['speeds'], ', analytic undamped:', Omega_c)
Check(len(critical['speeds']) >= 1 and abs(critical['speeds'][0]/Omega_c - 1) < 1e-3, 'the critical speed near sqrt(k/m)')
criticalSpeed = critical['speeds'][0] if len(critical['speeds']) else 0.

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the stability threshold of the internal damping
threshold = ComputeStabilityThreshold(mbs, SetSpeed, 0., 2*Omega_c*(1 + ce/ci), numberOfSteps=8, tolerance=1e-10)
Omega_s = Omega_c*(1 + ce/ci)
exu.Print('stability threshold (rad/s):', threshold['speed'], ', analytic:', Omega_s)
Check(threshold['speed'] is not None and abs(threshold['speed']/Omega_s - 1) < 1e-6, 'the threshold of the internal damping')
Check(threshold['frequencyHz'] is not None and abs(2*np.pi*threshold['frequencyHz']/Omega_c - 1) < 1e-6,
      'the whirl frequency at the threshold, sqrt(k/m)')
Check(np.all(mbs.systemData.GetODE2Coordinates_t(configuration=exu.ConfigurationType.Initial) == 0), 'the initial state set back')

u = criticalSpeed*1e-2 + (threshold['speed'] or 0.)*1e-2 + tiltForward*1e-2 + tiltBackward*1e-2 + failed
exu.Print('solution of rotordynamicsTest=', u)
exu.sys['testResult'] = u
exu.sys['testTolerance'] = 1e-8 #the eigenvalues come from central differences and LAPACK, whose last digits differ between compilers
