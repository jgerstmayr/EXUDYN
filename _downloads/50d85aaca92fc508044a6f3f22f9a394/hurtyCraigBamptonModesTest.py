#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  FEMmodel.ComputeHurtyCraigBamptonModes on a block: (1) computationMode noStaticModes gives only the
#           eigen modes of the inner nodes with the boundary nodes fixed, against the dense eigenvalues of Kii, Mii;
#           nEigenModes=0 is refused; (2) the interfaces of FlexibleIE, fem.interfaces, are saved with the
#           FEMmodel and loaded again, in the formats NPZ and PKL (and HDF5 if h5py is installed); (3) the eigenmodes
#           of RBE3 and FlexibleIE, from the shift-invert of the saddle-point matrix of the stiffness and the
#           interface constraints, fulfill the constraints and have the eigenvalues of the dense problem in the null
#           space of the constraints, and the static modes their unit values; the same modes in a second call;
#           (4) ComputeEigenmodesWithBoundaryNodes, sparse and dense, gives the eigenvalues of its nEigenModes;
#           (5) an RBE2 and an RBE3 interface in one basis by the 'type' of the interface dicts, either first: the
#           RBE2 face follows its rigid motions in its static modes and is fixed in the others, the eigenvalues those of
#           the dense problem with the RBE2 face fixed and the RBE3 constraints; the types saved with the FEMmodel;
#           (6) without computationMode the modes of RBE2 and one warning per call, none if every interface has its
#           own 'type'; (7) the static modes of an RBE3 face of uneven nodes in mm, whose largest displacement is
#           negative, scaled to the largest magnitude 1.
#           The result is the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-05
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.FEM import FEMmodel, HCBstaticModeSelection
from exudyn.basicUtilities import OutputFilePath
import numpy as np
from scipy.linalg import eigh

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('hurtyCraigBamptonModesTest: FAILED: ' + message)
        failed += 1

(L, h) = (1., 0.2)
material = MaterialSolidBasic(density=1000, youngsModulus=1e7, poissonsRatio=0.3)
fem = FEMmodel()
fem.CreateBlockMesh(size=[L, h, h], divisions=[6, 2, 2], elementType='Tet4', transformation=exu.HT(translation=[0, -h/2, -h/2]))
fem.ComputeMassAndStiffnessMatrices(material)
faces = [list(fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])), list(fem.GetNodesInPlane([L, 0, 0], [1, 0, 0]))]

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) noStaticModes: the eigen modes with the boundary fixed
nEigenModes = 4
fem.ComputeHurtyCraigBamptonModes(faces, nEigenModes, computationMode=HCBstaticModeSelection.noStaticModes,
                                  useSparseSolver=False)
modes = fem.modeBasis['matrix']
DOFb = [3*node + i for face in faces for node in face for i in range(3)]
DOFi = np.delete(np.arange(modes.shape[0]), DOFb)
K = fem.GetStiffnessMatrix(sparse=False)
M = fem.GetMassMatrix(sparse=False)
eigenValuesFixed = eigh(K[np.ix_(DOFi, DOFi)], M[np.ix_(DOFi, DOFi)], eigvals_only=True)[:nEigenModes]
Check(modes.shape[1] == nEigenModes, 'noStaticModes gives ' + str(modes.shape[1]) + ' modes')
Check(np.max(np.abs(modes[DOFb, :])) == 0, 'the boundary nodes move in the modes of noStaticModes')
Check(np.allclose(fem.eigenValues[:nEigenModes], eigenValuesFixed, rtol=1e-10), 'the eigenvalues of noStaticModes')
for nModes in [0]:
    try:
        fem.ComputeHurtyCraigBamptonModes(faces, nModes, computationMode=HCBstaticModeSelection.noStaticModes)
        Check(False, 'noStaticModes with nEigenModes=' + str(nModes) + ' not refused')
    except ValueError as e:
        exu.Print('refused as expected:', e)
exu.Print('noStaticModes: fixed-boundary eigen frequencies (Hz):', np.sqrt(eigenValuesFixed)/(2*np.pi))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the interfaces of FlexibleIE saved and loaded with the FEMmodel
fem.ComputeHurtyCraigBamptonModes(faces, 2, computationMode=HCBstaticModeSelection.FlexibleIE, interfaceFields=['stretch'])
Check(len(fem.interfaces) == 2, 'FlexibleIE stores ' + str(len(fem.interfaces)) + ' interfaces')
modes = ['NPZ', 'PKL']
try:
    import h5py #optional
    modes.append('HDF5')
except ImportError:
    pass
fileName = OutputFilePath('solution/testFEM', 'hurtyCraigBamptonModesTest')
for mode in modes:
    fem.SaveToFile(fileName, mode=mode)
    fem2 = FEMmodel()
    fem2.LoadFromFile(fileName, mode=mode)
    Check(len(fem2.interfaces) == len(fem.interfaces), mode + ': ' + str(len(fem2.interfaces)) + ' interfaces loaded')
    for (a, b) in zip(fem.interfaces, fem2.interfaces):
        Check(set(a.keys()) == set(b.keys()), mode + ': the keys of a loaded interface')
        for key in a:
            Check(np.array_equal(np.asarray(a[key]), np.asarray(b[key])), mode + ': the loaded interface differs in ' + key)
    Check(np.array_equal(fem.modeBasis['matrix'], fem2.modeBasis['matrix']), mode + ': the loaded modes differ')

#a FEMmodel without interfaces loads one of a file without the key, as written by older versions
data = fem.GetDictionary()
del data['interfaces']
fem3 = FEMmodel()
fem3.SetWithDictionary(data)
Check(fem3.interfaces == [], 'a dictionary without interfaces')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) RBE3 and FlexibleIE: the constraints of the interfaces, the weighted mean displacement and rotation of each and
#the weighted projections on its fields; the eigenmodes in their null space, the static modes with their unit values
from scipy.linalg import null_space
interfaces = [fem.GetInterface(face, fields=['stretch']) for face in faces]
n = K.shape[0]
for (mode, rows) in [(HCBstaticModeSelection.RBE3, 6), (HCBstaticModeSelection.FlexibleIE, 8)]:
    fem.ComputeHurtyCraigBamptonModes(interfaces, nEigenModes, computationMode=mode)
    basis = fem.modeBasis['matrix']
    C = np.zeros((2*rows, n)) #the projectors of GetInterface span the same rows as the constraints of the function
    for (k, interface) in enumerate(interfaces):
        columns = [3*node + i for node in interface['nodes'] for i in range(3)]
        C[k*rows:(k+1)*rows, columns] = interface['projector'][:rows, :]
    eigenModes = basis[:, -nEigenModes:]
    Check(np.max(np.abs(C @ eigenModes)) < 1e-12*np.max(np.abs(eigenModes)), mode.name + ': the eigenmodes fulfill the constraints')
    N = null_space(C)
    reference = eigh(N.T @ K @ N, N.T @ M @ N, eigvals_only=True)[:nEigenModes]
    Check(np.allclose(fem.eigenValues, reference, rtol=1e-10), mode.name + ': the eigenvalues in the null space of the constraints')
    staticModes = basis[:, :-nEigenModes]
    KX = K @ staticModes
    Check(np.max(np.abs(N.T @ KX)) < 1e-10*np.max(np.abs(KX)), mode.name + ': the static modes are in equilibrium with the constraint forces')
    fem.ComputeHurtyCraigBamptonModes(interfaces, nEigenModes, computationMode=mode)
    Check(np.array_equal(basis, fem.modeBasis['matrix']), mode.name + ': the same modes in a second call')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) ComputeEigenmodesWithBoundaryNodes: the eigenvalues of its modes, sparse and dense
for useSparseSolver in [True, False]:
    fem.ComputeEigenmodesWithBoundaryNodes(faces[0], nEigenModes, useSparseSolver=useSparseSolver)
    DOFfixed = [3*node + i for node in faces[0] for i in range(3)]
    DOFfree = np.delete(np.arange(n), DOFfixed)
    reference = eigh(K[np.ix_(DOFfree, DOFfree)], M[np.ix_(DOFfree, DOFfree)], eigvals_only=True)[:nEigenModes]
    Check(len(fem.eigenValues) == nEigenModes and np.allclose(fem.eigenValues, reference, rtol=1e-10),
          'ComputeEigenmodesWithBoundaryNodes, useSparseSolver=' + str(useSparseSolver))
    Check(np.max(np.abs(fem.modeBasis['matrix'][DOFfixed, :])) == 0, 'the fixed nodes move, useSparseSolver=' + str(useSparseSolver))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(5) interfaces of different types in one basis, by the 'type' of the interface dicts: a rigid RBE2 face and an
#averaging RBE3 face; the RBE2 face fixed in all modes but its own, the RBE3 constraints as in (3)
for first in ['RBE2', 'RBE3']: #the rigid face first (its rigid motion defines the frame) or second
    types = ['RBE2', HCBstaticModeSelection.RBE3] if first == 'RBE2' else ['RBE3', HCBstaticModeSelection.RBE2]
    mixed = [dict(interface, type=kind) for (interface, kind) in zip(interfaces, types)]
    fem.ComputeHurtyCraigBamptonModes(mixed, nEigenModes)
    basis = fem.modeBasis['matrix']
    (kRigid, kAveraging) = (0, 1) if first == 'RBE2' else (1, 0)
    rigidCoordinates = [3*node + i for node in faces[kRigid] for i in range(3)]
    columns = [3*node + i for node in faces[kAveraging] for i in range(3)]
    C = np.zeros((6, n))
    C[:, columns] = interfaces[kAveraging]['projector'][:6, :]
    Check(basis.shape[1] == 6 + nEigenModes, first + ' first: ' + str(basis.shape[1]) + ' modes')
    Check([interface['type'] for interface in fem.interfaces] == [getattr(kind, 'name', kind) for kind in types],
          first + ' first: the types of fem.interfaces')
    if kRigid == 1: #the static modes of the rigid face are its rigid motions there, all other modes keep it fixed
        center = interfaces[1]['weights'] @ fem.GetNodePositionsAsArray()[faces[1]]
        T = np.vstack([np.hstack([np.eye(3), Skew(p - center)]) for p in fem.GetNodePositionsAsArray()[faces[1]]])
        Check(np.max(np.abs(basis[rigidCoordinates, :6] - T)) < 1e-14, first + ' first: the rigid motions of the RBE2 face')
        Check(np.max(np.abs(basis[rigidCoordinates, 6:])) == 0, first + ' first: the RBE2 face fixed in the other modes')
    else:
        Check(np.max(np.abs(basis[rigidCoordinates, :])) == 0, first + ' first: the RBE2 face fixed in all modes')
    eigenModes = basis[:, -nEigenModes:]
    Check(np.max(np.abs(C @ eigenModes)) < 1e-12*np.max(np.abs(eigenModes)), first + ' first: the eigenmodes fulfill the RBE3 constraints')
    free = np.delete(np.arange(n), rigidCoordinates)
    N = null_space(C[:, free])
    reference = eigh(N.T @ K[np.ix_(free, free)] @ N, N.T @ M[np.ix_(free, free)] @ N, eigvals_only=True)[:nEigenModes]
    Check(np.allclose(fem.eigenValues, reference, rtol=1e-10), first + ' first: the eigenvalues with the RBE2 face fixed and the RBE3 constraints')
    staticModes = basis[:, :6]
    KX = (K @ staticModes)[free]
    Check(np.max(np.abs(N.T @ KX)) < 1e-10*np.max(np.abs(KX)), first + ' first: the static modes are in equilibrium with the constraint and support forces')
fileName = OutputFilePath('solution/testFEM', 'hurtyCraigBamptonModesTestMixed')
fem.SaveToFile(fileName, mode='NPZ')
fem2 = FEMmodel()
fem2.LoadFromFile(fileName, mode='NPZ')
Check([interface['type'] for interface in fem2.interfaces] == ['RBE3', 'RBE2'], 'the types of the loaded interfaces')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(6) without computationMode: the modes of RBE2 and one warning per call where an interface has no 'type' of its own
warnings = exu.diagnostics.warnings
warningEvent = 'FEM.interfacesDefaultRBE2'
suppressWarnings = exu.config.suppressWarnings #the warnings are expected; they are counted also when suppressed
exu.config.suppressWarnings = True
def Warned(compute):
    """the number of warnings of warningEvent during compute()"""
    count = warnings.counts.get(warningEvent, 0)
    compute()
    return warnings.counts.get(warningEvent, 0) - count
Check(Warned(lambda: fem.ComputeHurtyCraigBamptonModes(faces, 2)) == 1, 'one warning without computationMode')
Check('computationMode=HCBstaticModeSelection.RBE2' in warnings.GetRecords()[-1]['message'],
      'the warning names computationMode=HCBstaticModeSelection.RBE2')
basis = fem.modeBasis['matrix']
Check(Warned(lambda: fem.ComputeHurtyCraigBamptonModes(faces, 2, computationMode=HCBstaticModeSelection.RBE2)) == 0,
      'no warning with computationMode=RBE2')
Check(np.array_equal(basis, fem.modeBasis['matrix']), 'the modes without computationMode are those of RBE2')
Check(Warned(lambda: fem.ComputeHurtyCraigBamptonModes([dict(interfaces[0], type='RBE2'), dict(interfaces[1], type='RBE3')], 2)) == 0,
      'no warning if every interface has its type')
Check(Warned(lambda: fem.ComputeHurtyCraigBamptonModes([dict(interfaces[0], type='RBE3'), interfaces[1]], 2)) == 1,
      'a warning if an interface has no type')
Check([interface['type'] for interface in fem.interfaces] == ['RBE3', 'RBE2'], 'the interface without type is RBE2')
exu.config.suppressWarnings = suppressWarnings

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(7) the static modes of an averaging interface are scaled to the largest displacement magnitude 1, also where it is
#negative: a block in mm, an RBE3 face of uneven nodes about its center, whose rotations move nodes by more than 1
fem7 = FEMmodel()
fem7.CreateBlockMesh(size=[1000, 100, 100], divisions=[10, 2, 2], elementType='Hex8')
fem7.ComputeMassAndStiffnessMatrices(MaterialSolidBasic(density=7.85e-9, youngsModulus=2.1e5, poissonsRatio=0.3))
positions = fem7.GetNodePositionsAsArray()
uneven = [node for node in fem7.GetNodesInPlane([1000, 0, 0], [1, 0, 0])
          if positions[node, 2] < 1e-9 or (positions[node, 1] < 1e-9 and positions[node, 2] < 60)]
fem7.ComputeHurtyCraigBamptonModes([list(fem7.GetNodesInPlane([0, 0, 0], [1, 0, 0])), uneven], 2,
                                   computationMode=HCBstaticModeSelection.RBE3)
staticModes = fem7.modeBasis['matrix'][:, :6] #those of the second interface; the first gives the frame
Check(abs(np.max(np.abs(staticModes)) - 1) < 1e-14 and np.min(staticModes) < -1 + 1e-14,
      'RBE3: the static modes scaled to the largest magnitude 1, which is negative')

testResult = failed
exu.Print('solution of hurtyCraigBamptonModesTest=', testResult)
exu.sys['testResult'] = testResult
