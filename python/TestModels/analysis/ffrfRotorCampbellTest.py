#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The Campbell diagram of a flexible rotor as a reduced FFRF body on bearings, against the full mesh and a
#           Timoshenko beam: a shaft with a thin disk off the middle, FEMmodel.CreateRotorMesh of Hex20, the two bearing
#           seats as RBE3 interfaces of Hurty-Craig-Bampton modes (frame none: the modes hold the rigid motions), an
#           ObjectFFRFreducedOrder whose frame turns freely about the axis and is held otherwise, the torsion of the
#           first seat tied to the frame, spring bearings to ground at the seats and an axial spring at the first one;
#           (1) at each speed the steady motion (ComputeSteadyMotion, the rotor stretched by its centrifugal loads) and
#           its eigenvalues, those of the rotating frame: ComputeCampbellDiagram(rotatingFrameBody=...) classifies each
#           mode by the circumferential harmonic n and the whirl s in the rotating frame of its mesh displacements, and
#           its frequency in the fixed frame is |f + s n speed/(2 pi)|, checked against the mapping of the modes of
#           ComputeLinearizedMotion; (2) the same for the full mesh in the rotating frame, M q'' + 2 speed X M q' +
#           (K + Kb - speed^2 Mp) q = 0 with the bearing springs Kb on the RBE3 averages of the seats and the spin
#           softening Mp, the linear equations that the FFRF body contains, without the stress stiffening of the
#           centrifugal prestress; (3) the forward and backward whirl against a Timoshenko beam with rigid sections,
#           and against the same beam without the centrifugal moment on a tilted section, which the linear kinematics
#           of the rotating frame lack; (4) the critical speed at the order line, orthotropic bearings at standstill and,
#           run directly, the convergence with the number of eigenmodes, the diagram and a simulation; (5) the umbrella
#           mode of the thin disk over the speed: constant in the reduced body as in the full mesh, the baseline of the
#           stress stiffening. The result is a combination of the frequencies in kHz and the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-10
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
import exudyn.graphics as graphics
from exudyn.FEM import FEMmodel, HCBstaticModeSelection, ObjectFFRFreducedOrderInterface
from exudyn.analysis import ComputeSteadyMotion, ComputeCriticalSpeeds, ComputeCampbellDiagram
import numpy as np
import scipy.sparse as sparse
import scipy.sparse.linalg

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('ffrfRotorCampbellTest: FAILED: ' + message)
        failed += 1

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the rotor: shaft radius 0.025, bearing seats at both ends, a disk of radius 0.15 and thickness 0.015 at 0.25 of 0.8
(rho, E, nu) = (7800., 2.1e11, 0.3)
steel = MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=nu)
(rShaft, rDisk) = (0.025, 0.15)
sections = [(0, 0.04, rShaft, 'bearing0', 1), (0.04, 0.25, rShaft, 'shaft0', 3), (0.25, 0.265, rDisk, 'disk', 1),
            (0.265, 0.76, rShaft, 'shaft1', 6), (0.76, 0.8, rShaft, 'bearing1', 1)]
contour = [{'axialRange': [z0, z1], 'radius': r, 'name': name, 'axialDivisions': n} for (z0, z1, r, name, n) in sections]
fem = FEMmodel()
fem.CreateRotorMesh(contour, circumferentialDivisions=8, radialDivisions=1, elementType='Hex20')
fem.ComputeMassAndStiffnessMatrices(steel)
interfaces = [fem.GetInterface(fem.GetNodeSet(name + '.outer')) for name in ['bearing0', 'bearing1']]
(kBearing, kAxial) = (2e7, 1e8) #N/m: the radial springs at the seats, the axial spring at the first seat

nNodes = fem.NumberOfNodes()
def Harmonics(U):
    """the circumferential harmonic n and the whirl s in the rotating frame of the modes, the columns of U"""
    return fem.GetCircumferentialHarmonics(U, rotationAxis=2)

def FixedFrame(frequencies, U, speed):
    """the frequencies in Hz of the fixed frame from those of the rotating frame, |f + s n speed/(2 pi)|, the harmonics
    n and the whirl in the fixed frame, +1 forward, -1 backward, 0 for n = 0"""
    (n, s) = Harmonics(U)
    f = frequencies + s*n*speed/(2*np.pi)
    return (np.abs(f), n, np.where(n == 0, 0, s*np.sign(f)).astype(int))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the full mesh in the rotating frame: the bearing springs on the RBE3 averages of the seats, the translations of
#MarkerSuperElementPosition; the eigenvalues next to zero by shift-invert of the first-order system with the
#factorization of K + sigma speed G + sigma^2 M (n x n, real)
nC = fem.NumberOfCoordinates()
(M, K) = (sparse.csc_matrix(fem.GetMassMatrix(sparse=True)), sparse.csc_matrix(fem.GetStiffnessMatrix(sparse=True)))
G = sparse.csc_matrix(2*fem.GetGyroscopicMatrix(rotationAxis=2)) #2 X M: the Coriolis terms of the rotating frame
Mp = sparse.csc_matrix(sparse.kron(sparse.eye(nNodes), sparse.diags([1., 1., 0.])) @ M) #the spin softening about z
def Average(interface, direction):
    row = np.zeros(nC)
    row[3*np.array(interface['nodes']) + direction] = interface['weights']
    return row
def BearingStiffness(kx, ky):
    springs = [(kx, Average(i, 0)) for i in interfaces] + [(ky, Average(i, 1)) for i in interfaces] + [(kAxial, Average(interfaces[0], 2))]
    return sparse.csc_matrix(sum(k*np.outer(row, row) for (k, row) in springs))

def FullModes(speed, Kb, numberOfModes=14):
    """the rotating frequencies in Hz (> 0) and the displacement vectors of the full mesh at speed"""
    sigma = -1. #a real shift next to zero: the factorization stays real
    lu = scipy.sparse.linalg.splu(sparse.csc_matrix(K + Kb - speed**2*Mp + sigma*speed*G + sigma**2*M))
    D = sparse.csc_matrix(speed*G + sigma*M)
    def Apply(y): #(A - sigma E)^-1 E y of E x' = A x, x = [q, q'], E = diag(I, M), A = [[0, I], [-Kt, -speed G]]
        a = -lu.solve(M @ y[nC:] + D @ y[:nC])
        return np.concatenate([a, y[:nC] + sigma*a])
    operator = scipy.sparse.linalg.LinearOperator((2*nC, 2*nC), matvec=Apply, dtype=float)
    k = 2*numberOfModes + 8
    #the Lanczos basis well above k: the zero of the free torsion is a Jordan block at standstill, which otherwise
    #takes thousands of iterations
    [mu, V] = scipy.sparse.linalg.eigs(operator, k=k, ncv=2*k + 20, v0=np.ones(2*nC))
    values = sigma + 1/mu
    keep = np.nonzero((values.imag > 1e-6*np.abs(values) + 1e-3) & (np.abs(values.real) < 1e-6*np.abs(values)))[0]
    keep = keep[np.argsort(values[keep].imag)][:numberOfModes] #free torsion: a zero and, with the spin softening, a real pair
    return (values[keep].imag/(2*np.pi), V[:nC, keep])

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the reduced FFRF body on bearings
def ReducedRotor(nEigenModes, kx, ky):
    """the SystemContainer and mbs of the reduced rotor, Modes(speed), the rotating frequencies and the displacement
    vectors of the mesh, the mode basis, the index of the first modal coordinate, SetSpeed(mbs, speed) and the body"""
    fem.ComputeHurtyCraigBamptonModes(interfaces=interfaces, nEigenModes=nEigenModes,
                                      computationMode=HCBstaticModeSelection.RBE3, frame='none')
    Psi = fem.modeBasis['matrix']
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    cms = ObjectFFRFreducedOrderInterface(fem, rigidBodyNodeType=exu.NodeType.RotationRxyz) #Tait-Bryan angles for the linearization
    body = cms.AddObjectFFRFreducedOrder(mbs, color=graphics.color.lightgrey)
    (oBody, nFrame) = (body['oFFRFreducedOrder'], body['nRigidBody'])
    #the frame turns about z and is held otherwise
    mCoordinate = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for i in range(5):
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mCoordinate, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nFrame, coordinate=i))]))
    ground = mbs.CreateGround()
    for (i, interface) in enumerate(interfaces): #the springs without preload: the ground marker at the center of the seat
        mGround = mbs.AddMarker(MarkerBodyPosition(bodyNumber=ground, localPosition=interface['center']))
        mSeat = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oBody, meshNodeNumbers=interface['nodes'],
                                                         weightingFactors=interface['weights']))
        mbs.AddObject(CartesianSpringDamper(markerNumbers=[mGround, mSeat], stiffness=[kx, ky, kAxial if i == 0 else 0.],
                                            visualization=VCartesianSpringDamper(show=False)))
    #the torsion of the first seat tied to the frame, so that the modes, which hold the rigid motions, do not turn the rotor
    mSeat0 = mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=oBody, localHT=HTtranslate(interfaces[0]['center']),
                                                   meshNodeNumbers=interfaces[0]['nodes'], weightingFactors=interfaces[0]['weights']))
    mbs.AddObject(GenericJoint(markerNumbers=[mbs.AddMarker(MarkerNodeRigid(nodeNumber=nFrame)), mSeat0],
                               constrainedAxes=[0, 0, 0, 0, 0, 1], visualization=VGenericJoint(show=False)))
    mbs.Assemble()
    iSpeed = mbs.GetNodeODE2Index(nFrame) + 5
    iModal = mbs.GetNodeODE2Index(body['nGenericODE2'])
    def SetSpeed(mbs, speed):
        v = mbs.systemData.GetODE2Coordinates_t(configuration=exu.ConfigurationType.Initial)
        v[iSpeed] = speed
        mbs.systemData.SetODE2Coordinates_t(v, configuration=exu.ConfigurationType.Initial)
    def Modes(speed, numberOfModes=14):
        SetSpeed(mbs, speed)
        ComputeSteadyMotion(mbs) #the rotor stretched by its centrifugal loads
        [values, data] = mbs.ComputeLinearizedMotion(computeEigenvectors=True)
        keep = np.nonzero(values.imag > 1e-6*np.abs(values))[0]
        keep = keep[np.argsort(values[keep].imag)][:numberOfModes]
        return (values[keep].imag/(2*np.pi), Psi @ data['eigenvectors'][iModal:iModal + Psi.shape[1], keep])
    return (SC, mbs, Modes, Psi, iModal, SetSpeed, oBody)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) a Timoshenko beam rotor in complex coordinates z = x + i y of the deflections and slopes:
#M z'' - i speed G z' + K z = 0 with G the polar rotary inertia; z ~ exp(i omega t): omega > 0 forward, < 0 backward
def BeamWhirl(speed, linearKinematics=False, elementsPerSection=8):
    Gs = E/(2*(1 + nu))
    kappa = 6*(1 + nu)/(7 + 6*nu)
    elements = []
    for (z0, z1, r, name, n) in sections:
        elements += [((z1 - z0)/elementsPerSection, r)]*elementsPerSection
    n = 2*(len(elements) + 1)
    (Kb, Mb, Gb) = (np.zeros((n, n)), np.zeros((n, n)), np.zeros((n, n)))
    for (e, (h, r)) in enumerate(elements):
        (A, I) = (np.pi*r**2, np.pi*r**4/4)
        Phi = 12*E*I/(kappa*Gs*A*h**2)
        Ke = E*I/((1 + Phi)*h**3)*np.array([[12, 6*h, -12, 6*h], [6*h, (4 + Phi)*h**2, -6*h, (2 - Phi)*h**2],
                                             [-12, -6*h, 12, -6*h], [6*h, (2 - Phi)*h**2, -6*h, (4 + Phi)*h**2]])
        Mt = rho*A*h/420*np.array([[156, 22*h, 54, -13*h], [22*h, 4*h**2, 13*h, -3*h**2],
                                   [54, 13*h, 156, -22*h], [-13*h, -3*h**2, -22*h, 4*h**2]])
        Mr = rho*I/(30*h)*np.array([[36, 3*h, -36, 3*h], [3*h, 4*h**2, -3*h, -h**2],
                                    [-36, -3*h, 36, -3*h], [3*h, -h**2, -3*h, 4*h**2]])
        rows = np.arange(2*e, 2*e + 4)
        Kb[np.ix_(rows, rows)] += Ke
        Mb[np.ix_(rows, rows)] += Mt + Mr
        Gb[np.ix_(rows, rows)] += 2*Mr #the polar moment of inertia is twice the diametral one
    for j in [elementsPerSection//2, n//2 - 1 - elementsPerSection//2]: #the bearings at the middle of the seats
        Kb[2*j, 2*j] += kBearing
    #omega^2 M Z - omega speed G Z - K Z = 0 as omega [Z, omega Z] = A [Z, omega Z]
    Minv = np.linalg.inv(Mb)
    if linearKinematics: #the rotary inertia of the axial displacements in the linear kinematics of a rotating frame:
        Kb -= speed**2*Gb/2 #the centrifugal moment of the tilted section is missing, which the stress stiffening gives
    A = np.block([[np.zeros((n, n)), np.eye(n)], [Minv @ Kb, speed*Minv @ Gb]])
    omega = np.sort(np.linalg.eigvals(A).real)
    return (omega[omega > 0][:2]/(2*np.pi), -omega[omega < 0][::-1][:2]/(2*np.pi)) #the two lowest forward, backward

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the Campbell diagrams: per speed the two lowest forward and backward bending modes (n = 1) in the fixed frame
def Branches(modes, speed):
    (f, n, whirl) = modes
    if speed == 0: #the pairs of equal frequencies: their vectors are any combinations of forward and backward
        return np.tile(np.sort(f[n == 1])[0:4:2], 2)
    forward = np.sort(f[(n == 1) & (whirl == 1)])[:2]
    backward = np.sort(f[(n == 1) & (whirl == -1)])[:2]
    return np.concatenate([forward, backward])
def Diagram(speeds, rows):
    """a diagram as of ComputeCampbellDiagram, columns forward 1, forward 2, backward 1, backward 2"""
    return {'speeds': np.array(speeds), 'frequenciesHz': np.array(rows), 'whirl': np.tile([1, 1, -1, -1], (len(speeds), 1))}

speeds = [0., 500., 1000., 1500.] if testIsActive else np.linspace(0, 1500, 16) #rad/s, 1500: 14300 rpm, 225 m/s at the rim of the disk
nEigenModes = 8
(SC, mbs, ReducedModes, Psi, iModal, SetSpeed, oBody) = ReducedRotor(nEigenModes, kBearing, kBearing)
#the diagram of the reduced rotor in the fixed frame: per speed the steady motion and its modes, each mapped by its
#circumferential harmonic (rotatingFrameBody); ComputeCampbellDiagram restores the initial state of mbs
campbell = ComputeCampbellDiagram(mbs, SetSpeed, speeds, numberOfModes=14, trackModes=False, steadyMotion=True,
                                  rotatingFrameBody=oBody)
KbIsotropic = BearingStiffness(kBearing, kBearing)
(reduced, full, beam, beamLinear, umbrella) = ([], [], [], [], [])
for (k, speed) in enumerate(speeds):
    modesReduced = (campbell['frequenciesHz'][k], campbell['harmonics'][k], campbell['whirl'][k])
    modesFull = FixedFrame(*FullModes(speed, KbIsotropic), speed)
    reduced.append(Branches(modesReduced, speed))
    full.append(Branches(modesFull, speed))
    beam.append(np.concatenate(BeamWhirl(speed)))
    beamLinear.append(np.concatenate(BeamWhirl(speed, linearKinematics=True)))
    #(5) the umbrella mode of the disk: the lowest n = 0 mode above the axial mode on the spring and the torsion
    umbrella.append([np.min(f[(n == 0) & (f > 600)]) for (f, n, whirl) in [modesReduced, modesFull]])
(reduced, full, beam, beamLinear, umbrella) = [np.array(x) for x in (reduced, full, beam, beamLinear, umbrella)]
exu.Print('ffrfRotorCampbellTest: forward 1, 2 and backward 1, 2 (Hz) at', speeds[-1], 'rad/s: reduced', reduced[-1],
          ', full', full[-1], ', beam', beam[-1])

#rotatingFrameBody against the mapping of the rotating modes by the harmonics of their mesh displacements at the
#largest speed, the lowest 8 in the fixed frame; its refusals
(fOwn, nOwn, whirlOwn) = FixedFrame(*ReducedModes(speeds[-1]), speeds[-1])
own = np.argsort(fOwn, kind='stable')[:8]
Check(np.all(np.abs(campbell['frequenciesHz'][-1][:8]/fOwn[own] - 1) < 1e-9) and np.all(campbell['harmonics'][-1][:8] == nOwn[own])
      and np.all(campbell['whirl'][-1][:8] == whirlOwn[own]), 'rotatingFrameBody against the mapping of the rotating modes')
def Refused(function):
    try:
        function()
    except ValueError:
        return True
    return False
Check(Refused(lambda: ComputeCampbellDiagram(mbs, SetSpeed, [0.], rotatingFrameBody=oBody, whirlOutput=0))
      and Refused(lambda: ComputeCampbellDiagram(mbs, SetSpeed, [0.], rotatingFrameBody=oBody + 1)),
      'rotatingFrameBody refused with whirlOutput and for another object')

#at standstill the reduced basis is stiffer than the full mesh (Rayleigh-Ritz), by 2e-5 and 7e-4
Check(np.all(reduced[0] >= full[0]*(1 - 1e-9)) and np.all(reduced[0]/full[0] - 1 < 2e-3),
      'the bending frequencies at standstill: reduced ' + str(reduced[0]) + ', full ' + str(full[0]))
#over the speed the reduced rotor follows the full mesh, the same linear equations of the rotating frame (8 eigenmodes:
#1.1e-3 at the forward conical whirl at 1500 rad/s)
Check(np.all(np.abs(reduced/full - 1) < 2e-3), 'the whirl frequencies of the reduced against the full rotor: '
      + str(np.max(np.abs(reduced/full - 1))))
#the gyroscopic splitting by the disk: the conical whirl splits strongly, the first bending mode a little
Check(np.all(np.diff(reduced[:, 1]) > 0) and np.all(np.diff(reduced[:, 3]) < 0)
      and reduced[-1, 1] - reduced[-1, 3] > 0.3*reduced[0, 1], 'the forward and backward conical whirl split by the disk')
#the 3D rotor against the beam: 1.3 and 2.5% softer at standstill, where the shaft enters the disk; with the speed the
#reduced rotor whirls slower than the beam (backward conical whirl at 1500 rad/s: -26%), as the linear kinematics of the
#rotating frame have no centrifugal moment on a tilted section, which the stress stiffening of the centrifugal prestress
#gives; the beam without it (linearKinematics) explains the first bending mode and the forward whirl; the backward
#conical whirl veers towards the backward whirl of the disk mode of one nodal diameter, also unstiffened
Check(np.all(np.abs(full[0]/beam[0] - 1) < 0.03), 'the full mesh against the Timoshenko beam at standstill: ' + str(full[0]/beam[0]))
Check(np.all(np.abs(full[:, :3]/beamLinear[:, :3] - 1) < 0.05) and np.all(np.abs(full[-1]/beam[-1] - 1) > np.abs(full[-1]/beamLinear[-1] - 1)),
      'the full mesh against the Timoshenko beam without the centrifugal moment: ' + str(full[-1]/beamLinear[-1]))

#(4) the critical speeds of the unbalance, forward whirl at order 1: the first bending mode only, as the forward
#conical whirl of a thin disk (polar over diametral moment 2) stays above the order line
criticalSpeeds = [ComputeCriticalSpeeds(Diagram(speeds, x), orders=[1], whirl='forward')['speeds'] for x in (reduced, full, beam)]
exu.Print('ffrfRotorCampbellTest: critical speeds (rad/s) of the reduced rotor, the full mesh and the beam:', criticalSpeeds)
Check(len(criticalSpeeds[0]) == 1 and len(criticalSpeeds[1]) == 1 and abs(criticalSpeeds[0][0]/criticalSpeeds[1][0] - 1) < 1e-3
      and abs(criticalSpeeds[0][0]/criticalSpeeds[2][0] - 1) < 0.05, 'the critical speeds ' + str(criticalSpeeds))

#(5) the umbrella mode (n = 0) of the thin disk over the speed, the baseline of the stress stiffening: the reduced body
#has the spin softening of the rotating frame, not the stiffening of the centrifugal prestress (Southwell,
#omega^2 = omega0^2 + S speed^2), and its umbrella mode stays constant to 1.5e-4, as that of the full mesh without
#prestress; the reduced one is 2% stiffer with 8 eigenmodes; the Rayleigh quotient of the umbrella mode with the
#prestress of the rotating annular disk in plane stress gives S = 1.0 to 1.1, +3% at 1500 rad/s
umbrellaChange = umbrella[-1]/umbrella[0] - 1
exu.Print('ffrfRotorCampbellTest: umbrella mode of the disk (Hz), reduced and full, at', speeds[0], 'and', speeds[-1],
          'rad/s:', umbrella[[0, -1]], ', change', umbrellaChange)
Check(np.all(np.abs(umbrellaChange) < 1e-3) and abs(umbrellaChange[0] - umbrellaChange[1]) < 2e-4
      and abs(umbrella[0, 0]/umbrella[0, 1] - 1) < 0.03, 'the umbrella mode without stress stiffening ' + str(umbrella))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) orthotropic bearings at standstill: the pairs split into four bending frequencies; with speed the rotating frame of
#the FFRF body sees the bearings turn, a periodic system, which the linearization about one state does not describe
(kx, ky) = (kBearing, 2*kBearing)
ReducedModes2 = ReducedRotor(nEigenModes, kx, ky)[2]
bending = []
for (f, U) in [ReducedModes2(0.), FullModes(0., BearingStiffness(kx, ky))]:
    bending.append(np.sort(f[Harmonics(U)[0] == 1])[:4])
Check(np.all(np.abs(bending[0]/bending[1] - 1) < 2e-3) and bending[1][1] > 1.05*bending[1][0],
      'orthotropic bearings: the bending frequencies of the reduced ' + str(bending[0]) + ' and the full rotor ' + str(bending[1]))

if not testIsActive:
    #the convergence with the number of eigenmodes at the largest speed
    for nModes in [4, 8, 12, 16]:
        Modes3 = ReducedRotor(nModes, kBearing, kBearing)[2]
        (f, n, whirl) = FixedFrame(*Modes3(speeds[-1], 16), speeds[-1])
        error = Branches((f, n, whirl), speeds[-1])/full[-1] - 1
        exu.Print('ffrfRotorCampbellTest:', nModes, 'eigenmodes: the errors of the whirl frequencies', error,
                  ', umbrella mode', np.min(f[(n == 0) & (f > 600)]), 'against', umbrella[-1, 1])

    import exudyn.plot
    plt = exudyn.plot.PlotCampbellDiagram(Diagram(speeds, reduced), speedUnit='rad/s', figureName='Campbell')
    for (x, style) in [(full, 'k+'), (beam, 'rx'), (beamLinear, 'b.')]:
        plt.plot(speeds, x, style)
    plt.title('reduced (lines), full (+), beam (x), beam without centrifugal moment (.)', fontsize=9)
    plt.gcf().tight_layout() #the layout again with the title
    plt.show()

    #the reduced rotor at 1000 rad/s, from its steady motion, with an initial lateral velocity of 0.05 m/s, in the
    #modal coordinates, which hold the rigid motions
    ReducedModes(1000.)
    v = mbs.systemData.GetODE2Coordinates_t(configuration=exu.ConfigurationType.Initial)
    v[iModal:] = np.linalg.lstsq(Psi, np.tile([0.05, 0., 0.], nNodes), rcond=None)[0]
    mbs.systemData.SetODE2Coordinates_t(v, configuration=exu.ConfigurationType.Initial)
    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.endTime = 0.02
    simulationSettings.timeIntegration.numberOfSteps = 400
    simulationSettings.solution.file.writePeriod = 1e-4
    SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.DisplacementLocal
    SC.visualizationSettings.contour.outputVariableComponent = -1
    SC.visualizationSettings.bodies.deformationScaleFactor = 300 #the whirl of 0.07 mm visible
    mbs.SolveDynamic(simulationSettings)
    mbs.SolutionViewer()

result = 1e-3*(np.sum(reduced[-1]) + criticalSpeeds[0][0] + np.sum(umbrella[-1]) + np.sum(bending[0])) + failed
exu.Print('solution of ffrfRotorCampbellTest=', result)
exu.sys['testResult'] = result
exu.sys['testTolerance'] = 1e-9 #the eigenvalues by central differences of ComputeLinearizedMotion
