#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Inertia-relief and free-interface modes in the mean-axis frame (FEMmodel.ComputeInertiaReliefModes,
#           ComputeFreeInterfaceModes, CheckMeanAxisConditions): (1) the free-free eigenfrequencies of a slender beam
#           of Tet10 against the Euler-Bernoulli values; (2) the inertia-relief modes of an end force and of a
#           centrifugal field equal the static deformation with any statically determinate support, freed from its
#           rigid-body part, and fulfill the mean-axis conditions; gravity, which does not deform a free body, is
#           refused; (3) the free-interface modes of two RBE3 interfaces: the reduced body has the free-free
#           eigenfrequencies of the full mesh of its eigenmodes exactly, and the next one approximately; as
#           ObjectFFRFreducedOrder, free and with one interface clamped by a joint, against the full mesh; the
#           residual modes of the fields of a FlexibleIE interface; rigid interfaces refused; (4) the frame of
#           Hurty-Craig-Bampton modes (HCBframe): the modes with the frame at the first interface do not fulfill the
#           mean-axis conditions, those of the mean-axis frame do, and give the reduced body the same frequencies,
#           free and clamped, as the same span; excludeRigidBodyMotion as the alias of the frames firstInterface and none.
#           The result is the first free-free eigenfrequency (in kHz) of the beam of (1) and the number of failed checks.
#
# Author:   Johannes Gerstmayr
# Date:     2026-12-09
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.FEM import FEMmodel, HCBstaticModeSelection, HCBframe, ObjectFFRFreducedOrderInterface
import exudyn.cMath as cMath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('freeInterfaceModesTest: FAILED: ' + message)
        failed += 1

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) a free slender beam along z, square section, nu = 0: the bending modes in x and y have the same frequencies
(L, h, rho, E) = (1., 0.02, 7800., 2.1e11)
steel = MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=0.)
beam = FEMmodel()
beam.CreateBlockMesh(size=[h, h, L], divisions=[1, 1, 16], elementType='Tet10', transformation=exu.HT(translation=[-h/2, -h/2, 0]))
beam.ComputeMassAndStiffnessMatrices(steel)
beam.ComputeFreeInterfaceModes([], 4)
(A, I) = (h**2, h**4/12)
analyticHz = np.array([4.730041, 4.730041, 7.853205, 7.853205])**2*np.sqrt(E*I/(rho*A*L**4))/(2*np.pi)
errors = beam.GetEigenFrequenciesHz()/analyticHz - 1
exu.Print('freeInterfaceModesTest: free-free bending frequencies (Hz)', beam.GetEigenFrequenciesHz().round(3), 'against', analyticHz.round(3))
Check(np.max(np.abs(errors)) < 3e-3, 'the free-free frequencies against Euler-Bernoulli: ' + str(errors))
Check(beam.CheckMeanAxisConditions() < 1e-12, 'the free-free eigenmodes in the mean-axis frame: ' + str(beam.CheckMeanAxisConditions()))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) a block of Tet4: inertia relief of a transverse end force and of the centrifugal field of a rotation about x
fem = FEMmodel()
fem.CreateBlockMesh(size=[0.06, 0.1, 1.], divisions=[1, 2, 8], elementType='Tet4', transformation=exu.HT(translation=[-0.03, -0.05, 0]))
fem.ComputeMassAndStiffnessMatrices(MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=0.3))
M = fem.GetMassMatrix()
K = fem.GetStiffnessMatrix()
positions = fem.GetNodePositionsAsArray()
n = 3*len(positions)
end = fem.GetNodeAtPoint([0.03, 0.05, 1.])
force = np.zeros(n)
force[3*end + 1] = 1.
centrifugal = -M @ np.cross([1., 0, 0], np.cross([1., 0, 0], positions)).flatten()
loads = np.column_stack([force, centrifugal])
fem.ComputeEigenmodes(4, excludeRigidBodyModes=6)
relief = fem.ComputeInertiaReliefModes(loads)
Check(fem.modeBasis['matrix'].shape[1] == 6 and np.array_equal(fem.modeBasis['matrix'][:, 4:], relief), 'appended to the four eigenmodes')
Check(fem.CheckMeanAxisConditions(relief) < 1e-12, 'the inertia-relief modes in the mean-axis frame: ' + str(fem.CheckMeanAxisConditions(relief)))

#the same with a statically determinate support (3 + 2 + 1 coordinates of three corners), freed from the rigid motion
R = fem.GetRigidBodyDirections()
MR = M @ R
balanced = loads - MR @ np.linalg.solve(R.T @ MR, R.T @ loads)
corners = [fem.GetNodeAtPoint(p) for p in ([-0.03, -0.05, 0], [-0.03, -0.05, 1.], [0.03, -0.05, 0])]
held = [3*corners[0], 3*corners[0] + 1, 3*corners[0] + 2, 3*corners[1], 3*corners[1] + 1, 3*corners[2] + 1]
free = np.delete(np.arange(n), held)
import scipy.sparse.linalg
supported = np.zeros((n, 2))
supported[free] = scipy.sparse.linalg.spsolve(K[free, :][:, free].tocsc(), balanced[free])
supported -= R @ np.linalg.solve(R.T @ MR, MR.T @ supported)
supported /= np.max(np.abs(supported), axis=0)
Check(np.max(np.abs(relief - supported)) < 1e-10, 'inertia relief against the supported solution: ' + str(np.max(np.abs(relief - supported))))
#equilibrium with the loads balanced by the rigid-body inertia: K x is proportional to P F
scale = (K @ relief[:, 0]) @ balanced[:, 0]/(balanced[:, 0] @ balanced[:, 0])
Check(cMath.norm(K @ relief[:, 0] - scale*balanced[:, 0]) < 1e-10*cMath.norm(K @ relief[:, 0]), 'K x = P F')
try:
    fem.ComputeInertiaReliefModes(M @ np.tile([0, 0, -9.81], len(positions)), appendToBasis=False)
    Check(False, 'gravity refused')
except ValueError as e:
    exu.Print('freeInterfaceModesTest: refused as expected:', str(e)[:90] + '...')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) free-interface modes of the block, both ends RBE3 interfaces
left = fem.GetNodesInPlane([0, 0, 0], [0, 0, 1])
right = fem.GetNodesInPlane([0, 0, 1.], [0, 0, 1])
nEigenModes = 4
full = FEMmodel()
full.CreateBlockMesh(size=[0.06, 0.1, 1.], divisions=[1, 2, 8], elementType='Tet4', transformation=exu.HT(translation=[-0.03, -0.05, 0]))
full.ComputeMassAndStiffnessMatrices(MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=0.3))
full.ComputeEigenmodes(nEigenModes + 4, excludeRigidBodyModes=6)
fullHz = full.GetEigenFrequenciesHz()

fem.ComputeFreeInterfaceModes([fem.GetInterface(left), fem.GetInterface(right)], nEigenModes)
Psi = fem.modeBasis['matrix']
Check(Psi.shape[1] == nEigenModes + 12, 'the eigenmodes and 6 residual modes per interface: ' + str(Psi.shape[1]))
Check(fem.CheckMeanAxisConditions() < 1e-12, 'the free-interface modes in the mean-axis frame: ' + str(fem.CheckMeanAxisConditions()))
Mr = Psi.T @ (M @ Psi)
Kr = Psi.T @ (K @ Psi)
Check(np.max(np.abs(Mr - np.eye(len(Mr)))) < 1e-10 and np.max(np.abs(Kr - np.diag(np.diag(Kr)))) < 1e-8*np.max(Kr),
      'mass-orthonormal and stiffness-orthogonal')
reducedHz = np.sort(np.sqrt(np.abs(np.diag(Kr))))/(2*np.pi)
exu.Print('freeInterfaceModesTest: free-free frequencies of the free-interface basis (Hz)', reducedHz[:nEigenModes + 2].round(2),
          'full mesh', fullHz[:nEigenModes + 2].round(2))
Check(np.max(np.abs(reducedHz[:nEigenModes]/fullHz[:nEigenModes] - 1)) < 1e-10, 'the free-free frequencies of the eigenmodes exact')

#the reduced body in an mbs, free and with the left interface clamped, against the full mesh
def ReducedFrequencies(clamped):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    cms = ObjectFFRFreducedOrderInterface(fem, rigidBodyNodeType=exu.NodeType.RotationRxyz)
    body = cms.AddObjectFFRFreducedOrder(mbs)
    if clamped:
        weights = fem.GetInterface(left)['weights']
        marker = mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=body['oFFRFreducedOrder'], meshNodeNumbers=left,
                                                       weightingFactors=weights))
        ground = mbs.AddMarker(MarkerBodyRigid(bodyNumber=mbs.AddObject(ObjectGround()), localHT=exu.HT(translation=weights @ positions[left])))
        mbs.AddObject(GenericJoint(markerNumbers=[ground, marker], constrainedAxes=[1]*6))
    mbs.Assemble()
    [values, _] = mbs.ComputeLinearizedMotion()
    values = values[values.imag > 1]
    return np.sort(values.imag)/(2*np.pi)

freeHz = ReducedFrequencies(False)
Check(np.max(np.abs(freeHz[:nEigenModes]/fullHz[:nEigenModes] - 1)) < 1e-8, 'the free reduced body: ' + str(freeHz[:nEigenModes]))
clampedHz = ReducedFrequencies(True)
full.ComputeHurtyCraigBamptonModes([full.GetInterface(left)], 4, computationMode=HCBstaticModeSelection.RBE3)
clampedFullHz = full.GetEigenFrequenciesHz() #the fixed-interface modes are those of the mesh clamped at the interface
exu.Print('freeInterfaceModesTest: clamped at the left interface (Hz)', clampedHz[:4].round(2), 'full mesh', clampedFullHz.round(2))
Check(np.max(np.abs(clampedHz[:4]/clampedFullHz - 1)) < 1e-5, 'the reduced body clamped: ' + str(clampedHz[:4]/clampedFullHz - 1))

#a FlexibleIE interface adds the residual modes of its fields
interfaces = [fem.GetInterface(left, fields=['stretch', 'bending']), fem.GetInterface(right)]
fem.ComputeFreeInterfaceModes(interfaces, nEigenModes, computationMode=HCBstaticModeSelection.FlexibleIE)
nFields = interfaces[0]['fields'].shape[1] + interfaces[1]['fields'].shape[1]
Check(fem.modeBasis['matrix'].shape[1] == nEigenModes + 12 + nFields and fem.CheckMeanAxisConditions() < 1e-12,
      'FlexibleIE: ' + str(fem.modeBasis['matrix'].shape[1]) + ' modes, ' + str(nFields) + ' fields')
try:
    fem.ComputeFreeInterfaceModes([left, right], nEigenModes, computationMode=HCBstaticModeSelection.RBE2)
    Check(False, 'RBE2 refused')
except ValueError as e:
    exu.Print('freeInterfaceModesTest: refused as expected:', str(e)[:90] + '...')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) Hurty-Craig-Bampton modes with the frame at the first interface: their static modes move against the frame
fem.ComputeHurtyCraigBamptonModes([left, right], 4, computationMode=HCBstaticModeSelection.RBE3, frame=HCBframe.firstInterface)
Check(fem.CheckMeanAxisConditions() > 0.1, 'the Hurty-Craig-Bampton modes are not in the mean-axis frame: ' + str(fem.CheckMeanAxisConditions()))
firstInterface = np.array(fem.modeBasis['matrix'])
firstInterfaceHz = [ReducedFrequencies(False), ReducedFrequencies(True)]
fem.ComputeHurtyCraigBamptonModes([left, right], 4, computationMode=HCBstaticModeSelection.RBE3, excludeRigidBodyMotion=True)
Check(np.array_equal(fem.modeBasis['matrix'], firstInterface), 'excludeRigidBodyMotion=True is the frame firstInterface')
#the mean-axis frame: the same span with the frame, without the rigid-body part of the modes
fem.ComputeHurtyCraigBamptonModes([left, right], 4, computationMode=HCBstaticModeSelection.RBE3, frame='meanAxis')
Check(fem.CheckMeanAxisConditions() < 1e-12, 'the Hurty-Craig-Bampton modes in the mean-axis frame: ' + str(fem.CheckMeanAxisConditions()))
meanAxisHz = [ReducedFrequencies(False), ReducedFrequencies(True)]
exu.Print('freeInterfaceModesTest: Hurty-Craig-Bampton modes in the mean-axis frame, free (Hz)', meanAxisHz[0][:6].round(2),
          'clamped', meanAxisHz[1][:4].round(2))
for (k, case) in enumerate(['free', 'clamped']):
    Check(len(meanAxisHz[k]) == len(firstInterfaceHz[k]) and np.max(np.abs(meanAxisHz[k]/firstInterfaceHz[k] - 1)) < 1e-8,
          'the reduced body ' + case + ' in both frames: ' + str(meanAxisHz[k]/firstInterfaceHz[k] - 1))
Check(np.max(np.abs(meanAxisHz[0][:6]/fullHz[:6] - 1)) < 0.11 and np.max(np.abs(meanAxisHz[1][:4]/clampedFullHz - 1)) < 0.02,
      'the reduced body in the mean-axis frame against the full mesh: ' + str(meanAxisHz[0][:6]/fullHz[:6] - 1))
#the free-free modes are the eigenmodes of the reduced matrices in the mean-axis frame
Psi = fem.modeBasis['matrix']
values = np.sort(np.linalg.eigvals(np.linalg.solve(Psi.T @ (M @ Psi), Psi.T @ (K @ Psi))).real)
Check(np.max(np.abs(np.sqrt(values)/(2*np.pi)/meanAxisHz[0] - 1)) < 1e-8, 'the free-free frequencies from the reduced matrices alone')
fem.ComputeHurtyCraigBamptonModes([left, right], 4, computationMode=HCBstaticModeSelection.RBE3, frame=HCBframe.none)
Psi = fem.modeBasis['matrix'] #six combinations of the modes are rigid-body motions: zero eigenvalues of the reduced matrices
values = np.sort(np.abs(np.linalg.eigvals(np.linalg.solve(Psi.T @ (M @ Psi), Psi.T @ (K @ Psi)))))
Check(Psi.shape[1] == firstInterface.shape[1] + 6 and np.max(values[0:6]) < 1e-8*values[6],
      'the frame none keeps the rigid-body motion in the modes: ' + str(values[0:7]))
try:
    fem.ComputeHurtyCraigBamptonModes([left, right], 4, computationMode=HCBstaticModeSelection.RBE3, excludeRigidBodyMotion=False,
                                      frame=HCBframe.meanAxis)
    Check(False, 'excludeRigidBodyMotion=False and frame meanAxis refused')
except ValueError as e:
    exu.Print('freeInterfaceModesTest: refused as expected:', str(e)[:90] + '...')

firstFrequency = beam.GetEigenFrequenciesHz()[0]
u = 1e-3*firstFrequency + failed
exu.Print('solution of freeInterfaceModesTest=', u)
exu.sys['testResult'] = u
exu.sys['testTolerance'] = 1e-10 #the sparse eigenvalues of the beam
