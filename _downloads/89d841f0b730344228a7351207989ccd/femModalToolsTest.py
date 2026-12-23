#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The modal tools of the FEMmodel on a clamped beam of Tet4: (1) ComputeModalMasses with the rigid-body
#           directions of GetRigidBodyDirections - the effective masses of all modes of the clamped beam sum up to
#           the mass that the free nodes move; CheckMassOrthogonality of eigenmodes (orthogonal) and of
#           Hurty-Craig-Bampton modes (not); ComputeMAC of the sparse modes against the dense ones;
#           (2) CheckStaticResponse: a tip load in the span of the eigenmodes and with the static response added to them
#           (exact), and with Hurty-Craig-Bampton modes; (3) modal damping of the reduced body (dampingRatios of
#           AddObjectFFRFreducedOrder): the damping ratios of its eigenvalues, clamped by a joint, from
#           mbs.ComputeLinearizedMotion; (4) ComputeCampbellDiagram, dense and sparse alike, in the turning frame
#           the free translations at the speed, in the fixed frame left out; GetCircumferentialHarmonics; the complex
#           eigenvalues of ComputeCampbellDiagramFromMatrices dense and sparse on springs, without and with damping.
#           The result is the first eigenfrequency (in kHz) of the reduced body and the
#           number of failed checks.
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
from exudyn.FEM import FEMmodel, HCBstaticModeSelection, ObjectFFRFreducedOrderInterface
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('femModalToolsTest: FAILED: ' + message)
        failed += 1

(L, h) = (1., 0.1)
steel = MaterialSolidBasic(density=7800, youngsModulus=2.1e11, poissonsRatio=0.3)
fem = FEMmodel()
fem.CreateBlockMesh(size=[h, h, L], divisions=[2, 2, 10], elementType='Tet4', transformation=exu.HT(translation=[-h/2, -h/2, 0]))
fem.ComputeMassAndStiffnessMatrices(steel)
n = fem.NumberOfCoordinates()
left = fem.GetNodesInPlane([0, 0, 0], [0, 0, 1])
right = fem.GetNodesInPlane([0, 0, L], [0, 0, 1])
M = fem.GetMassMatrix(sparse=True)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the effective masses of all modes of the clamped beam: the mass the free coordinates move in each direction,
#    (M r)_i^T M_ii^-1 (M r)_i of the rows i of the free coordinates, over r^T M r
fem.ComputeEigenmodesWithBoundaryNodes(left, n - 3*len(left), useSparseSolver=False)
masses = fem.ComputeModalMasses()
free = np.delete(np.arange(n), [3*node + i for node in left for i in range(3)])
R = fem.GetRigidBodyDirections()
MR = (M @ R)[free]
moved = np.sum(MR*np.linalg.solve(M[free][:, free].toarray(), MR), axis=0)/masses['referenceMasses']
Check(np.max(np.abs(masses['effectiveMassRatios'][-1] - moved)) < 1e-10, 'the effective masses of all modes against the mass the free nodes move')
Check(abs(masses['referenceMasses'][0] - 7800*h*h*L) < 1e-10*7800*h*h*L, 'the reference mass of a translation, the mass of the beam')
Check(fem.CheckMassOrthogonality()['orthogonal'], 'the eigenmodes are mass orthogonal')
denseModes = fem.modeBasis['matrix'][:, 0:6].copy()
fem.ComputeEigenmodesWithBoundaryNodes(left, 6) #sparse
mac = fem.ComputeMAC(denseModes)
Check(np.allclose(np.diag(mac), 1, atol=1e-10), 'the MAC of the sparse modes against the dense ones, diagonal ' + str(np.diag(mac)))
#the bending pairs of the square beam have the same frequency in a symmetric mesh only: MAC only on the diagonal checked
#the sign of each mode fixed: the dense and the sparse eigensolver give the same modes, the first entry of at least half
#the largest magnitude positive
sparseModes = fem.modeBasis['matrix']
Check(np.max(np.abs(sparseModes - denseModes)) < 1e-8*np.max(np.abs(denseModes)), 'the sparse modes equal the dense ones, with their sign')
first = np.argmax(np.abs(sparseModes) >= 0.5*np.max(np.abs(sparseModes), axis=0), axis=0)
Check(np.all(sparseModes[first, np.arange(6)] > 0), 'the sign convention of the eigenmodes')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the static check: a transverse tip load, held at the left end
tipLoad = np.zeros(n)
tipLoad[3*np.array(right)] = 1e3/len(right)
static = fem.CheckStaticResponse(tipLoad, left)
exu.Print('femModalToolsTest: the static error of 6 eigenmodes:', static['relativeError'])
Check(1e-4 < static['relativeError'] < 0.05, 'the static error of 6 eigenmodes, ' + str(static['relativeError']))
fem.modeBasis['matrix'] = np.column_stack([fem.modeBasis['matrix'], static['full']]) #the static response as a mode
Check(fem.CheckStaticResponse(tipLoad, left)['relativeError'] < 1e-10
      and fem.CheckStaticResponse(tipLoad, left, useSparseSolver=False)['relativeError'] < 1e-10, 'the static response in the basis: exact')
fem.ComputeHurtyCraigBamptonModes([left, right], 6, computationMode=HCBstaticModeSelection.RBE2)
Check(not fem.CheckMassOrthogonality()['orthogonal'], 'Hurty-Craig-Bampton modes are not mass orthogonal')
hcb = fem.CheckStaticResponse(tipLoad, left)['relativeError']
Check(hcb < static['relativeError'], 'the static modes of the right end improve the static response, ' + str(hcb))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) modal damping of the reduced body, clamped at the left interface by a joint: the damping ratios of its eigenvalues
zeta = 0.02
SC = exu.SystemContainer()
mbs = SC.AddSystem()
cms = ObjectFFRFreducedOrderInterface(fem, rigidBodyNodeType=exu.NodeType.RotationRxyz)
body = cms.AddObjectFFRFreducedOrder(mbs, dampingRatios=zeta, dampingModes='reduced')
weights = np.ones(len(left))/len(left)
mLeft = mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=body['oFFRFreducedOrder'], meshNodeNumbers=np.array(left),
                                              weightingFactors=weights))
mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=mbs.CreateGround(), localHT=exu.HT(translation=[0, 0, 0])))
mbs.AddObject(GenericJoint(markerNumbers=[mGround, mLeft], constrainedAxes=[1, 1, 1, 1, 1, 1]))
mbs.Assemble()
[values, data] = mbs.ComputeLinearizedMotion()
oscillating = values[np.abs(values.imag) > 1]
ratios = -oscillating.real/np.abs(oscillating)
Check(len(oscillating) > 0 and np.max(np.abs(ratios - zeta)) < 1e-6, 'the damping ratios of the clamped reduced body: ' + str(ratios))
firstFrequency = np.min(np.abs(oscillating))/(2*np.pi)
exu.Print('femModalToolsTest: first eigenfrequency of the clamped reduced body (Hz):', firstFrequency)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) the Campbell diagram of a free coarse beam about its axis z, dense and sparse alike: in the turning frame the free
#    translations normal to the axis turn at the speed, in the fixed frame they stay at zero and are left out
coarse = FEMmodel()
coarse.CreateBlockMesh(size=[h, h, L], divisions=[1, 1, 6], elementType='Tet4', transformation=exu.HT(translation=[-h/2, -h/2, 0]))
coarse.ComputeMassAndStiffnessMatrices(steel)
diagrams = []
for useCorotationalFrame in (True, False):
    [speeds, dense] = coarse.ComputeCampbellDiagram(200, nEigenfrequencies=8, frequencySteps=4, useCorotationalFrame=useCorotationalFrame)
    [speeds, sparse] = coarse.ComputeCampbellDiagram(200, nEigenfrequencies=8, frequencySteps=4, useSparseSolver=True,
                                                     useCorotationalFrame=useCorotationalFrame)
    (dense, sparse) = (np.array(dense), np.array(sparse)) #without the zero frequencies of the rigid body motions
    Check(dense.shape == sparse.shape and np.max(np.abs(dense - sparse)/dense) < 1e-5, 'the dense and the sparse Campbell diagram')
    diagrams.append(dense)
(turning, fixed) = diagrams
Check(np.max(np.abs(turning[0] - fixed[0])) < 1e-10*turning[0, 0], 'the frames alike at standstill')
Check(all(np.sum(np.abs(row - speed) < 1e-5*speed) == 2 for (speed, row) in zip(speeds[1:], turning[1:])), #a double, defective eigenvalue
      'the free translations at the speed in the turning frame')
Check(all(np.min(np.abs(row - speed)) > 1e-3*speed and np.min(row) > 1e-3*speed for (speed, row) in zip(speeds[1:], fixed[1:])),
      'the free translations left out in the fixed frame')
#the circumferential harmonics: a translation n = 1, turning negatively for x + i y; a rotation about the axis n = 0
X = np.array(coarse.GetNodePositionsAsArray())
shapes = np.c_[np.tile([1, 1j, 0], len(X)), np.tile([1, -1j, 0], len(X)), np.c_[-X[:, 1], X[:, 0], 0*X[:, 0]].ravel()]
Check([list(v) for v in coarse.GetCircumferentialHarmonics(shapes)] == [[1, 1, 0], [-1, 1, 0]], 'the circumferential harmonics')

#ComputeCampbellDiagramFromMatrices, dense and sparse (shift-invert by the factorization of the quadratic pencil): the
#same complex eigenvalues of the coarse beam on springs in x and y at both ends, its torsion and axial motion free (a
#Jordan block at standstill), in the turning frame, without and with damping
from exudyn.analysis import ComputeCampbellDiagramFromMatrices
from scipy import sparse as scipySparse
X = np.array(coarse.GetNodePositionsAsArray())
ends = np.nonzero((X[:, 2] < 1e-9) | (X[:, 2] > L - 1e-9))[0]
springs = np.zeros(3*len(X))
springs[3*ends] = springs[3*ends + 1] = 1e7
(Mc, Kc) = (coarse.GetMassMatrix(sparse=True), coarse.GetStiffnessMatrix(sparse=True) + scipySparse.diags(springs))
Mperp = scipySparse.kron(scipySparse.eye(len(X)), scipySparse.diags([1., 1., 0.])) @ Mc
for D in (None, 20*Mc + 1e-7*Kc):
    (dense, sparse) = [ComputeCampbellDiagramFromMatrices(Mc, Kc, 2*coarse.GetGyroscopicMatrix(rotationAxis=2), [0., 1000., 3000.],
                                                          numberOfModes=8, trackModes=False, dampingMatrix=D, useSparseSolver=useSparse,
                                                          speedSquaredStiffnessMatrix=-Mperp)['eigenvalues'] for useSparse in (False, True)]
    Check(np.max(np.abs(sparse - dense)/np.abs(dense)) < 1e-9, 'the dense and the sparse eigenvalues of ComputeCampbellDiagramFromMatrices, damping '
          + str(D is not None) + ': ' + str(np.max(np.abs(sparse - dense)/np.abs(dense))))

u = 1e-3*firstFrequency + failed
exu.Print('solution of femModalToolsTest=', u)
exu.sys['testResult'] = u
exu.sys['testTolerance'] = 1e-8 #the eigenvalues by central differences of ComputeLinearizedMotion: 1e-9 with the BLAS kernels of another CPU
