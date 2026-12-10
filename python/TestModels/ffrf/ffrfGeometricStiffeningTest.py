#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The geometric stiffening of a reduced body in the simulation: ObjectFFRFreducedOrder with the elastic force
#           (K_r + sum_k p_k Kbar_k) q, the matrices Kbar_k of FEMmodel.ComputeGeometricStiffeningMatrices and p_k the
#           products omega_i omega_j of the angular velocity of its frame in body coordinates, added by a
#           forceUserFunction; a square steel beam of HEX20 clamped at its root, reduced by Hurty-Craig-Bampton modes
#           in the frame of the root plus the static response of its stretch (ComputeStaticResponseModes):
#           (1) the spin-up beam of Kane, Ryan and Banerjee (1987), its hub spun up to Omega_s within T_s in the ratios
#           Omega_s/omega_1 and T_s omega_1 of their beam: the tip deflection in the rotating frame against
#           ObjectBeamGeometricallyExact2D, while the linear reduced body diverges once the speed passes its first
#           bending frequency; (2) the beam rotating at a constant speed about z: the flapwise bending frequency of the
#           linearized steady motion (ComputeSteadyMotion, ComputeLinearizedMotion) against the exact values of
#           Hodges and Rutkowski (1981) for the Euler-Bernoulli beam, and the in-plane frequency, which has the spin
#           softening omega^2 - Omega^2; (3) the rotor of ffrfRotorCampbellTest.py on bearings with its stiffening:
#           the umbrella mode of the disk rises by 3 percent at 1500 rad/s and the backward conical whirl towards that of
#           a beam with rigid sections. The result is a combination of the errors and frequency ratios.
#
# Author:   Johannes Gerstmayr
# Date:     2026-12-10
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.FEM import FEMmodel, HCBstaticModeSelection, ObjectFFRFreducedOrderInterface
from exudyn.analysis import ComputeSteadyMotion
import exudyn.cMath as cMath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('ffrfGeometricStiffeningTest: FAILED: ' + message)
        failed += 1

(rho, E, nu) = (7800., 2.1e11, 0.3)
steel = MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=nu) #St. Venant-Kirchhoff

def StiffeningUserFunction(Kbar):
    """the forceUserFunction of the stiffening for a frame node with Tait-Bryan angles: -(sum_k p_k Kbar_k) q of
    the modal coordinates, p_k the products omega_i omega_j in the order of GetInertiaLoadVectors"""
    def UFforce(mbs, t, itemNumber, q, q_t):
        w = RotXYZ2GLocal(q[3:6]) @ q_t[3:6] #the angular velocity in body coordinates
        p = [w[0]**2, w[1]**2, w[2]**2, w[0]*w[1], w[1]*w[2], w[0]*w[2]]
        f = np.zeros(len(q))
        f[6:] = -np.einsum('k,kij,j->i', p, Kbar, q[6:])
        return f
    return UFforce

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the beam along x, clamped at x = 0; 20 HEX20 in a row, fully integrated (no spurious modes)
(L, h, nElements) = (1., 0.02, 20)
(A, I) = (h**2, h**4/12)
base = np.sqrt(E*I/(rho*A*L**4)) #omega_1 = 3.516 base
fem = FEMmodel()
fem.CreateBlockMesh(size=[L, h, h], divisions=[nElements, 1, 1], elementType='Hex20', transformation=exu.HT(translation=[0, -h/2, -h/2]))
fem.ComputeMassAndStiffnessMatrices(steel, enforceFullIntegration=True)
root = fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])
tip = fem.GetNodesInPlane([L, 0, 0], [1, 0, 0])
fem.ComputeHurtyCraigBamptonModes([fem.GetInterface(root)], 6, frame='firstInterface')
fem.ComputeStaticResponseModes(fem.GetInertiaLoadVectors()[:, 2], root) #the stretch of a rotation about z
Kbar = fem.ComputeGeometricStiffeningMatrices(enforceFullIntegration=True)['matrices'] #the root clamped
Psi = fem.modeBasis['matrix']

def ReducedBeam(mbs, stiffened, constraintUserFunction=None, speed=0.):
    """the reduced beam, its frame held but the rotation about z, which follows constraintUserFunction or, without
    it, keeps the angular velocity speed; the frame node and the body"""
    cms = ObjectFFRFreducedOrderInterface(fem, rigidBodyNodeType=exu.NodeType.RotationRxyz)
    body = cms.AddObjectFFRFreducedOrder(mbs, initialAngularVelocity=[0, 0, speed])
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for k in range(6):
        rotation = (k == 5)
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=body['nRigidBody'], coordinate=k))],
                                           offset=speed if rotation else 0., velocityLevel=rotation and constraintUserFunction is None,
                                           offsetUserFunction=constraintUserFunction if rotation and constraintUserFunction else 0))
    if stiffened:
        mbs.SetObjectParameter(body['oFFRFreducedOrder'], 'forceUserFunction', StiffeningUserFunction(Kbar))
    return body

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the spin-up beam: Kane et al. spin their beam (omega_1 = 3.80 rad/s) up to 6 rad/s within 15 s
omegaKane = 1.8751**2*np.sqrt(7e10*2e-7/(3000*4e-4*10**4))
(OmegaS, TS) = (6/omegaKane*3.516*base, 15*omegaKane/(3.516*base))
def Angle(t):
    """the angle of the hub, whose speed rises as Omega_s/T_s (t - T_s/(2 pi) sin(2 pi t/T_s)) up to T_s"""
    if t < TS:
        return OmegaS/TS*(t**2/2 + (TS/(2*np.pi))**2*(cMath.cos(2*np.pi*t/TS) - 1))
    return OmegaS*(t - TS/2)
def UFangle(mbs, t, itemNumber, offset):
    return Angle(t)

def SpinUp(model, endTime, numberOfSteps):
    """the times and the tip deflection in the rotating frame of 'beam' (ObjectBeamGeometricallyExact2D), 'stiffened'
    or 'linear' (the reduced body)"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    if model == 'beam':
        nodes = [mbs.AddNode(Rigid2D(referenceCoordinates=[i*L/nElements, 0, 0])) for i in range(nElements + 1)]
        for i in range(nElements):
            mbs.AddObject(ObjectBeamGeometricallyExact2D(nodeNumbers=[nodes[i], nodes[i + 1]], length=L/nElements,
                                                         massPerLength=rho*A, crossSectionInertia=rho*I, bendingStiffness=E*I,
                                                         axialStiffness=E*A, shearStiffness=5/6*E/(2*(1 + nu))*A))
        mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
        for k in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[0], coordinate=k))],
                                               offsetUserFunction=UFangle if k == 2 else 0))
        mTip = mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[-1]))
    else:
        body = ReducedBeam(mbs, model == 'stiffened', UFangle)
        mTip = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=body['oFFRFreducedOrder'], meshNodeNumbers=tip,
                                                        weightingFactors=[1/len(tip)]*len(tip)))
    sTip = mbs.AddSensor(SensorMarker(markerNumber=mTip, outputVariableType=exu.OutputVariableType.Position, storeInternal=True))
    mbs.Assemble()
    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.endTime = endTime
    simulationSettings.timeIntegration.numberOfSteps = numberOfSteps
    simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.8
    simulationSettings.solution.file.write = False
    simulationSettings.solution.sensors.writePeriod = endTime/numberOfSteps
    mbs.SolveDynamic(simulationSettings)
    data = mbs.GetSensorStoredData(sTip)
    angles = np.array([Angle(t) for t in data[:, 0]])
    return (data[:, 0], np.array([-cMath.sin(a)*x + cMath.cos(a)*y for (a, x, y) in zip(angles, data[:, 1], data[:, 2])]))

endTime = 4/3*TS #20 s of Kane et al.
(times, beam) = SpinUp('beam', endTime, 2000)
stiffened = SpinUp('stiffened', endTime, 2000)[1]
linear = SpinUp('linear', 0.7*TS, 1050)[1]
spinUpError = np.max(np.abs(stiffened - beam))/np.max(np.abs(beam))
exu.Print('ffrfGeometricStiffeningTest: spin-up, the largest tip deflection', np.min(beam)/L, 'L of the beam,',
          np.min(stiffened)/L, 'L stiffened, error', spinUpError, '; linear', np.max(np.abs(linear))/L, 'L at 0.7 T_s')
#the solid is 1 percent stiffer than the Euler-Bernoulli beam (the first frequency, 16.86 against 16.76 Hz)
Check(spinUpError < 0.02 and 0.05 < -np.min(beam)/L < 0.065, 'the spin-up beam: stiffened against the beam ' + str(spinUpError))
Check(np.max(np.abs(linear)) > 0.5*L, 'the spin-up beam: the linear reduced body diverges')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the beam rotating at speed lambda base about z: the lowest flapwise (z) and in-plane (y) frequency of the
#steady motion
def RotatingBeam(speed, stiffened=True):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    body = ReducedBeam(mbs, stiffened, speed=speed)
    mbs.Assemble()
    ComputeSteadyMotion(mbs) #the beam stretched
    [values, data] = mbs.ComputeLinearizedMotion(computeEigenvectors=True)
    iModal = mbs.GetNodeODE2Index(body['nGenericODE2'])
    keep = np.nonzero(values.imag > 1e-6*np.abs(values))[0]
    keep = keep[np.argsort(values[keep].imag)]
    tipMotion = np.abs((Psi @ data['eigenvectors'][iModal:iModal + Psi.shape[1], keep]).reshape(-1, 3, len(keep))[tip]).sum(axis=0)
    omega = values[keep].imag
    return (omega[tipMotion[2] > tipMotion[1]][0], omega[tipMotion[1] > tipMotion[2]][0])

standstill = RotatingBeam(0.)
hodgesRutkowski = {0: 3.5160, 3: 4.7973, 6: 7.3604} #the flapwise omega_1/base of the Euler-Bernoulli beam
(flapRatios, inPlaneErrors) = ([], [])
for speedRatio in [3, 6]:
    speed = speedRatio*base
    (flapwise, inPlane) = RotatingBeam(speed)
    flapRatios.append(flapwise/standstill[0]/(hodgesRutkowski[speedRatio]/hodgesRutkowski[0]))
    inPlaneErrors.append(inPlane/np.sqrt(flapwise**2 - speed**2) - 1)
linearInPlane = RotatingBeam(3*base, stiffened=False)[1]
exu.Print('ffrfGeometricStiffeningTest: rotating beam, flapwise frequency ratio over that of Hodges and Rutkowski',
          flapRatios, ', in-plane against omega_flap^2 - Omega^2', inPlaneErrors)
#7 modes and the solid: 0.2 and 0.3 percent below the beam
Check(np.all(np.abs(np.array(flapRatios) - 1) < 5e-3) and np.all(np.abs(inPlaneErrors) < 2e-3),
      'the rotating beam against Hodges and Rutkowski ' + str([flapRatios, inPlaneErrors]))
#the linear reduced body: the first in-plane mode unstable above omega_1, at 3 base = 0.85 omega_1 nearly so
Check(linearInPlane < 0.6*standstill[1], 'the in-plane frequency of the linear reduced body softens ' + str(linearInPlane))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) the rotor of ffrfRotorCampbellTest.py on spring bearings, frame none, with the inertia-relief mode of its stretch
sections = [(0, 0.04, 0.025, 'bearing0', 1), (0.04, 0.25, 0.025, 'shaft0', 3), (0.25, 0.265, 0.15, 'disk', 1),
            (0.265, 0.76, 0.025, 'shaft1', 6), (0.76, 0.8, 0.025, 'bearing1', 1)]
contour = [{'axialRange': [z0, z1], 'radius': r, 'name': name, 'axialDivisions': n} for (z0, z1, r, name, n) in sections]
rotor = FEMmodel()
rotor.CreateRotorMesh(contour, circumferentialDivisions=8, radialDivisions=1, elementType='Hex20')
rotor.ComputeMassAndStiffnessMatrices(steel)
interfaces = [rotor.GetInterface(rotor.GetNodeSet(name + '.outer')) for name in ['bearing0', 'bearing1']]
(kBearing, kAxial) = (2e7, 1e8)
rotor.ComputeHurtyCraigBamptonModes(interfaces=interfaces, nEigenModes=8, computationMode=HCBstaticModeSelection.RBE3, frame='none')
rotor.ComputeInertiaReliefModes(rotor.GetInertiaLoadVectors()[:, 2])
KbarRotor = rotor.ComputeGeometricStiffeningMatrices()['matrices'] #inertia relief, from the frame none
PsiRotor = rotor.modeBasis['matrix']

def RotorModes(speed, stiffened):
    """the first forward and backward whirl of the bending modes (n = 1) and the umbrella mode (n = 0) in Hz in the
    fixed frame"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    cms = ObjectFFRFreducedOrderInterface(rotor, rigidBodyNodeType=exu.NodeType.RotationRxyz)
    body = cms.AddObjectFFRFreducedOrder(mbs, initialAngularVelocity=[0, 0, speed])
    (oBody, nFrame) = (body['oFFRFreducedOrder'], body['nRigidBody'])
    mCoordinate = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for k in range(5):
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mCoordinate, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nFrame, coordinate=k))]))
    ground = mbs.CreateGround()
    for (i, interface) in enumerate(interfaces):
        mGround = mbs.AddMarker(MarkerBodyPosition(bodyNumber=ground, localPosition=interface['center']))
        mSeat = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oBody, meshNodeNumbers=interface['nodes'],
                                                         weightingFactors=interface['weights']))
        mbs.AddObject(CartesianSpringDamper(markerNumbers=[mGround, mSeat], stiffness=[kBearing, kBearing, kAxial if i == 0 else 0.]))
    mSeat0 = mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=oBody, localHT=HTtranslate(interfaces[0]['center']),
                                                   meshNodeNumbers=interfaces[0]['nodes'], weightingFactors=interfaces[0]['weights']))
    mbs.AddObject(GenericJoint(markerNumbers=[mbs.AddMarker(MarkerNodeRigid(nodeNumber=nFrame)), mSeat0], constrainedAxes=[0, 0, 0, 0, 0, 1]))
    if stiffened:
        mbs.SetObjectParameter(oBody, 'forceUserFunction', StiffeningUserFunction(KbarRotor))
    mbs.Assemble()
    ComputeSteadyMotion(mbs)
    [values, data] = mbs.ComputeLinearizedMotion(computeEigenvectors=True)
    iModal = mbs.GetNodeODE2Index(body['nGenericODE2'])
    keep = np.nonzero(values.imag > 1e-6*np.abs(values))[0]
    keep = keep[np.argsort(values[keep].imag)][:14]
    (n, s) = rotor.GetCircumferentialHarmonics(PsiRotor @ data['eigenvectors'][iModal:iModal + PsiRotor.shape[1], keep], rotationAxis=2)
    f = values[keep].imag/(2*np.pi) + s*n*speed/(2*np.pi) #in the fixed frame
    whirl = s*np.sign(f)
    f = np.abs(f)
    return np.array([np.min(f[(n == 1) & (whirl == 1)]), np.min(f[(n == 1) & (whirl == -1)]),
                     np.sort(f[(n == 1) & (whirl == -1)])[1], np.min(f[(n == 0) & (f > 600)])])

#columns: forward 1, backward 1, backward conical whirl, umbrella
(rotor0, rotorLinear, rotorStiffened) = (RotorModes(0., True), RotorModes(1500., False), RotorModes(1500., True))
umbrellaRise = rotorStiffened[3]/rotor0[3] - 1
exu.Print('ffrfGeometricStiffeningTest: rotor at 1500 rad/s (Hz): forward 1, backward 1, backward conical, umbrella:',
          'linear', rotorLinear, ', stiffened', rotorStiffened, '; umbrella rising by', umbrellaRise)
Check(abs(rotorLinear[3]/rotor0[3] - 1) < 1e-3 and 0.02 < umbrellaRise < 0.04, 'the umbrella mode rising with the stiffening '
      + str(umbrellaRise))
#the backward conical whirl of the linear reduced body is 26 percent below the beam with rigid sections
#(ffrfRotorCampbellTest.py); the centrifugal moment of the stiffening lifts it
Check(rotorStiffened[2] > 1.1*rotorLinear[2] and abs(rotorStiffened[0]/rotorLinear[0] - 1) < 0.05,
      'the backward conical whirl rising with the stiffening ' + str(rotorStiffened[2]/rotorLinear[2]))

if not testIsActive:
    import exudyn.plot
    import matplotlib.pyplot as plt
    plt.figure('spin-up beam')
    plt.plot(times, beam, 'k-', label='ObjectBeamGeometricallyExact2D')
    plt.plot(times, stiffened, 'r--', label='reduced body with stiffening')
    plt.plot(times[:len(linear)], linear, 'b:', label='linear reduced body')
    plt.ylim(1.5*np.min(beam), -0.5*np.min(beam))
    plt.xlabel('time (s)')
    plt.ylabel('tip deflection in the rotating frame (m)')
    plt.legend()
    plt.grid()
    plt.show()

result = failed + spinUpError + sum(flapRatios) + umbrellaRise + rotorStiffened[2]/rotorLinear[2]
exu.Print('solution of ffrfGeometricStiffeningTest=', result)
exu.sys['testResult'] = result
exu.sys['testTolerance'] = 1e-8 #the eigenvalues by central differences of ComputeLinearizedMotion
