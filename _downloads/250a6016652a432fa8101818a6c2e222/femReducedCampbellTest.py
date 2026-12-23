#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The Campbell diagram of the reduced body, FEMmodel.ComputeCampbellDiagram(reduced=True,
#           geometricStiffening=True), on a free rotor of CreateRotorMesh with a disk, its basis the free-free
#           eigenmodes with the rigid motions and the inertia-relief mode of its stretch: (1) without stiffening the
#           reduced diagram follows the diagram of the full mesh; (2) with stiffening it follows the full mesh with
#           the tangent at its centrifugal state (ComputeMassAndStiffnessMatrices with prestressState), and zero
#           matrices give the diagram without stiffening; (3) in the turning frame the diagram has the eigenvalues
#           of ObjectFFRFreducedOrder with geometricStiffnessMatrices, linearized at its steady motion; (4) the
#           refusals; (5) Hurty-Craig-Bampton modes of the bearing seats: with RBE3 the free-free frequencies
#           converge to the free mesh, with RBE2 to the mesh with rigid seats, and the diagram of the basis has no
#           zeros of its rigid motions. The result is the number of failed checks plus the frequencies of the reduced body with
#           stiffening at the largest speed in kHz.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-11
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.FEM import FEMmodel
from exudyn.analysis import ComputeSteadyMotion
import numpy as np
import scipy.sparse as sparse
from scipy.sparse.linalg import spsolve

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('femReducedCampbellTest: FAILED: ' + message)
        failed += 1

def Deviation(frequencies, reference):
    """the largest relative deviation of each frequency from the nearest reference frequency"""
    reference = np.asarray(reference)
    return max(np.min(np.abs(reference - f))/f for f in frequencies)

steel = MaterialSolidBasic(density=7800., youngsModulus=2.1e11, poissonsRatio=0.3) #St. Venant-Kirchhoff

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a free rotor: shaft radius 0.025, a disk of radius 0.15 and thickness 0.015, a coarse mesh of HEX20
sections = [(0, 0.04, 0.025, 'bearing0', 1), (0.04, 0.25, 0.025, 'shaft0', 1), (0.25, 0.265, 0.15, 'disk', 1),
            (0.265, 0.76, 0.025, 'shaft1', 2), (0.76, 0.8, 0.025, 'bearing1', 1)]
contour = [{'axialRange': [z0, z1], 'radius': r, 'name': name, 'axialDivisions': n} for (z0, z1, r, name, n) in sections]
def RotorMesh():
    fem = FEMmodel()
    fem.CreateRotorMesh(contour, circumferentialDivisions=8, radialDivisions=1, elementType='Hex20')
    return fem
rotor = RotorMesh()
rotor.ComputeMassAndStiffnessMatrices(steel)
rotor.ComputeEigenmodes(16, excludeRigidBodyModes=0) #the free-free modes with the six rigid motions: frame none
loadZ = rotor.GetInertiaLoadVectors(['omegaSquared'])[:, 2]
rotor.ComputeInertiaReliefModes(loadZ) #the stretch of the rotation about z
rotor.ComputeGeometricStiffeningMatrices() #support: inertia relief

(speed, nFrequencies) = (1500., 6)
speedHz = speed/(2*np.pi)
[speeds, reduced] = rotor.ComputeCampbellDiagram(speedHz, nFrequencies, 6, reduced=True)
[_, stiffened] = rotor.ComputeCampbellDiagram(speedHz, nFrequencies, 6, reduced=True, geometricStiffening=True)
[_, tracked] = rotor.ComputeCampbellDiagram(speedHz, nFrequencies, 6, reduced=True, geometricStiffening=True, trackModes=True)
Check(all(np.allclose(np.sort(a), np.sort(b), rtol=1e-12) for (a, b) in zip(stiffened, tracked)),
      'the tracked diagram has the frequencies of the sorted one')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) without stiffening against the full mesh, at standstill and at the largest speed
[_, full] = rotor.ComputeCampbellDiagram(speedHz, nFrequencies, 1, useSparseSolver=True)
deviationFull = max(Deviation(reduced[0], full[0]), Deviation(reduced[-1], full[-1]))
exu.Print('femReducedCampbellTest: at', speed, 'rad/s the full mesh', np.round(full[-1], 2), 'Hz, the reduced body',
          np.round(reduced[-1], 2), 'Hz; largest deviation', deviationFull)
Check(deviationFull < 1e-3, 'the reduced body against the full mesh: ' + str(deviationFull))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) with stiffening against the full mesh prestressed by its static centrifugal state at the speed:
#    K u = speed^2 (f - M R a), R^T M u = 0, the load balanced by the inertia of the rigid motions
M = rotor.GetMassMatrix(sparse=True)
MR = sparse.csr_matrix(M @ rotor.GetRigidBodyDirections())
u = speed**2*spsolve(sparse.bmat([[rotor.GetStiffnessMatrix(sparse=True), MR], [MR.T, None]], format='csc'),
                     np.r_[loadZ, np.zeros(6)])[:len(loadZ)]
prestressed = RotorMesh()
prestressed.ComputeMassAndStiffnessMatrices(steel, prestressState=u)
[_, fullPrestressed] = prestressed.ComputeCampbellDiagram(speedHz, nFrequencies + 3, 1, useSparseSolver=True)
deviationPrestressed = Deviation(stiffened[-1], fullPrestressed[-1])
exu.Print('femReducedCampbellTest: at', speed, 'rad/s the prestressed full mesh', np.round(fullPrestressed[-1], 2),
          'Hz, the reduced body with stiffening', np.round(stiffened[-1], 2), 'Hz; largest deviation', deviationPrestressed)
#the prestressed mesh has two more low frequencies of its rigid motions, as its tangent lacks the stiffness of the
#centrifugal load that holds the state; the nutation of the free rotor deviates most (3e-3)
Check(deviationPrestressed < 4e-3, 'the reduced body with stiffening against the prestressed full mesh: ' + str(deviationPrestressed))
Check(Deviation(stiffened[-1], reduced[-1]) > 0.03, 'the stiffening raises the frequencies')

#zero matrices: the diagram without stiffening, bit by bit
stored = rotor.geometricStiffening
rotor.geometricStiffening = dict(stored, matrices=0*stored['matrices'])
[_, zero] = rotor.ComputeCampbellDiagram(speedHz, nFrequencies, 6, reduced=True, geometricStiffening=True)
rotor.geometricStiffening = stored
Check(np.array_equal(np.array(zero), np.array(reduced)), 'zero stiffening matrices give the diagram without stiffening')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) in the turning frame against ObjectFFRFreducedOrder: its frame turning about z at the speed, held otherwise
[_, turning] = rotor.ComputeCampbellDiagram(speedHz, 10, 1, reduced=True, geometricStiffening=True, useCorotationalFrame=True)
SC = exu.SystemContainer()
mbs = SC.AddSystem()
body = mbs.CreateFFRFReducedOrderObject(name=None, femInterface=rotor, rigidBodyNodeType=exu.NodeType.RotationRxyz,
                                        initialAngularVelocity=[0, 0, speed], geometricStiffening=True)['FFRFReducedOrderObjectDict']
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
for k in range(6):
    mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=body['nRigidBody'], coordinate=k))],
                                       offset=speed if k == 5 else 0., velocityLevel=(k == 5)))
mbs.Assemble()
ComputeSteadyMotion(mbs) #the stretch; the modal equations are linear, so it does not change the eigenvalues
[values, _] = mbs.ComputeLinearizedMotion()
objectHz = np.sort(values.imag[values.imag > 1e-6*np.abs(values)])/(2*np.pi)
#the free translations normal to the axis are a defective pair at the speed, accurate to 1e-6 only: left out
(diagramHz, objectHz) = [np.array([f for f in row if abs(f/speedHz - 1) > 1e-4]) for row in (turning[-1], objectHz)]
deviationObject = Deviation(diagramHz, objectHz)
exu.Print('femReducedCampbellTest: the turning frame, the diagram', np.round(diagramHz, 3), 'Hz; against the object', deviationObject)
Check(deviationObject < 1e-8, 'the diagram against the linearized ObjectFFRFreducedOrder: ' + str(deviationObject))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) the refusals
def Refused(Function):
    try:
        Function()
    except ValueError:
        return True
    return False
Check(Refused(lambda: rotor.ComputeCampbellDiagram(speedHz, 4, 1, geometricStiffening=True)), 'geometricStiffening without reduced')
Check(Refused(lambda: RotorMesh().ComputeCampbellDiagram(speedHz, 4, 1, reduced=True)), 'reduced without modeBasis')
rotor.modeBasis = dict(rotor.modeBasis) #a new basis clears the stiffening matrices
Check(Refused(lambda: rotor.ComputeCampbellDiagram(speedHz, 4, 1, reduced=True, geometricStiffening=True)),
      'geometricStiffening without the matrices of the basis')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(5) Hurty-Craig-Bampton modes of the bearing seats, frame none, against the free-free frequencies of the mesh at
#    standstill: RBE3 converges with the eigenmodes to the free mesh, RBE2 to the mesh with rigid seats (666.63 Hz
#    in the conical mode, 2.8 percent stiff)
from exudyn.FEM import HCBstaticModeSelection
import scipy.linalg
seats = [rotor.GetInterface(rotor.GetNodeSet(name + '.outer')) for name in ['bearing0', 'bearing1']]
def SeatModesHz(computationMode, nEigenModes):
    """the lowest six elastic free-free frequencies of the Hurty-Craig-Bampton basis of the seats"""
    rotor.ComputeHurtyCraigBamptonModes(seats, nEigenModes, computationMode=computationMode, frame='none')
    Psi = rotor.modeBasis['matrix']
    values = scipy.linalg.eigh(Psi.T @ np.asarray(rotor.GetStiffnessMatrix(sparse=True) @ Psi),
                               Psi.T @ np.asarray(M @ Psi), eigvals_only=True)
    return np.sqrt(np.abs(values[6:12]))/(2*np.pi)
seatDeviations = [Deviation(SeatModesHz(mode, nModes), full[0]) for (mode, nModes) in
                  [(HCBstaticModeSelection.RBE3, 8), (HCBstaticModeSelection.RBE3, 32), (HCBstaticModeSelection.RBE2, 32)]]
exu.Print('femReducedCampbellTest: seat modes against the free mesh at standstill, RBE3 with 8 and 32 eigenmodes, RBE2 with 32:',
          seatDeviations)
Check(seatDeviations[0] < 2e-3 and seatDeviations[1] < 5e-4, 'RBE3 seats converge to the free mesh: ' + str(seatDeviations[:2]))
Check(seatDeviations[2] > 0.025, 'RBE2 seats stay stiff: ' + str(seatDeviations[2]))
#the rigid motions of this basis have zeros of round-off above 1e-7 of its largest frequency; they are left out at the
#scale of the mesh, in both frames
for corotational in [False, True]:
    [_, seatDiagram] = rotor.ComputeCampbellDiagram(speedHz, 4, 1, reduced=True, useCorotationalFrame=corotational)
    Check(min(seatDiagram[0]) > 100, 'no rigid motions at standstill: ' + str(seatDiagram[0]))

result = failed + np.sum(stiffened[-1])/1000
exu.Print('solution of femReducedCampbellTest=', result)
exu.sys['testResult'] = result
exu.sys['testTolerance'] = 1e-8 #the derivative of the tangent by a central difference
