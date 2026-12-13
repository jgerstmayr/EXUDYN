#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The interface elements of FEMmodel.ComputeHurtyCraigBamptonModes on an open cross-section: a C profile
#           of Tet10, clamped at x = 0 (warping restrained), twisted by an end moment distributed by the RBE3 weights,
#           is cut at L/2 into two bodies, each reduced to the static modes of its interfaces; the two reduced bodies
#           are tied at the cut by equal interface amplitudes - the rigid motion (RBE2, RBE3) plus the polynomial fields
#           (FlexibleIE, PolynomialIE) -, a linear static solve. Against the one-body mesh, RBE2 is too stiff (the
#           cut cannot warp) and RBE3 too soft (the two sides warp independently); FlexibleIE approaches the one body
#           with the degree of its fields, PolynomialIE improves RBE2. FlexibleIE without fields is RBE3, and the reduced
#           bodies give the same twist as the two meshes tied by the same constraints. The result is the sum of the
#           twists over that of the one body plus the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-25
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.itemInterface import MaterialSolidBasic
from exudyn.FEM import FEMmodel, HCBstaticModeSelection, HCBframe
import numpy as np
from scipy import sparse
from scipy.sparse.linalg import spsolve

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('interfaceElementsTorsionTest: FAILED: ' + message)
        failed += 1

(t, L, cells) = (0.05, 1.2, 8)       #wall thickness, length, cells along x
material = MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3)
moment = np.array([1000., 0, 0])     #the end moment about x

def CProfile(length, cellsX, x0=0.):
    """a C profile along x, open towards +y: the web y in [0, t], z in [0, 4t], the flanges z in [0, t] and [3t, 4t],
    y in [0, 3t]; the block mesh of Tet10 without the cells of the opening"""
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[length, 3*t, 4*t], divisions=[cellsX, 3, 4], elementType='Tet10', transformation=exu.HT(translation=[x0, 0, 0]))
    elements = fem.elements[0]['Tet10']
    positions = fem.GetNodePositionsAsArray()
    centers = np.mean(positions[elements[:, :4]], axis=1)
    (j, k) = (np.floor(centers[:, 1]/t), np.floor(centers[:, 2]/t))
    elements = elements[(j == 0) | (k == 0) | (k == 3)]
    used = np.unique(elements)
    newIndex = -np.ones(len(positions), dtype=int)
    newIndex[used] = np.arange(len(used))
    fem.nodes = {'Position': positions[used]}
    fem.elements = [{'Name': 'C', 'Tet10': newIndex[elements]}]
    fem.surface = []
    fem.VolumeToSurfaceElements()
    fem.ComputeMassAndStiffnessMatrices(material)
    return fem

def Clamp(fem):
    """the nodes at x = 0 on stiff springs"""
    nodes = fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])
    dofs = np.ravel([[3*i, 3*i + 1, 3*i + 2] for i in nodes])
    springs = np.zeros(fem.stiffnessMatrix.shape[0])
    springs[dofs] = 1e4*material.youngsModulus*t
    fem.stiffnessMatrix = fem.stiffnessMatrix + sparse.diags(springs)

def Dofs(nodes):
    return np.ravel([[3*i, 3*i + 1, 3*i + 2] for i in nodes])

#the one body: the twist of the end face
fem = CProfile(L, cells)
Clamp(fem)
end = fem.GetNodesInPlane([L, 0, 0], [1, 0, 0])
endInterface = fem.GetInterface(end)
f = np.zeros(fem.stiffnessMatrix.shape[0])
f[Dofs(end)] = endInterface['projector'][3:6].T @ moment
u = spsolve(fem.stiffnessMatrix.tocsc(), f)
twistReference = (endInterface['projector'][3:6] @ u[Dofs(end)])[0]
exu.Print('the twist of the one body:', twistReference)

#the two bodies, cut at L/2
femA = CProfile(L/2, cells//2)
Clamp(femA)
femB = CProfile(L/2, cells//2, x0=L/2)
cutA = femA.GetNodesInPlane([L/2, 0, 0], [1, 0, 0])
cutB = femB.GetNodesInPlane([L/2, 0, 0], [1, 0, 0])
endB = femB.GetNodesInPlane([L, 0, 0], [1, 0, 0])
weightsA = [femA.GetNodeWeightsFromSurfaceAreas(cutA)]
weightsB = [femB.GetNodeWeightsFromSurfaceAreas(cutB), femB.GetNodeWeightsFromSurfaceAreas(endB)]

def TwistRatio(mode, fields):
    """the twist of the two reduced bodies, tied at the cut by the amplitudes of their interfaces"""
    interfaceElement = mode in (HCBstaticModeSelection.FlexibleIE, HCBstaticModeSelection.PolynomialIE)
    femA.ComputeHurtyCraigBamptonModes([femA.GetInterface(nodes, weights) for (nodes, weights) in zip([cutA], weightsA)], 0, computationMode=mode,
                                       frame=HCBframe.none, interfaceFields=fields)
    femB.ComputeHurtyCraigBamptonModes([femB.GetInterface(nodes, weights) for (nodes, weights) in zip([cutB, endB], weightsB)], 0, computationMode=mode,
                                       frame=HCBframe.none, interfaceFields=fields)
    (PhiA, PhiB) = (femA.modeBasis['matrix'], femB.modeBasis['matrix'])
    (iA, iB) = (femA.interfaces[0], femB.interfaces[0]) if interfaceElement else (femA.GetInterface(cutA, weightsA[0]),
                                                                                    femB.GetInterface(cutB, weightsB[0]))
    iEnd = femB.GetInterface(endB, weightsB[1])
    KA = PhiA.T @ (femA.stiffnessMatrix @ PhiA)
    KB = PhiB.T @ (femB.stiffnessMatrix @ PhiB)
    G = np.hstack([iA['projector'] @ PhiA[Dofs(cutA)], -iB['projector'] @ PhiB[Dofs(cutB)]]) #equal amplitudes
    (nA, nB, nG) = (KA.shape[0], KB.shape[0], G.shape[0])
    S = np.block([[KA, np.zeros((nA, nB)), G[:, :nA].T], [np.zeros((nB, nA)), KB, G[:, nA:].T], [G, np.zeros((nG, nG))]])
    rhs = np.zeros(nA + nB + nG)
    rhs[nA:nA + nB] = PhiB[Dofs(endB)].T @ (iEnd['projector'][3:6].T @ moment)
    q = np.linalg.solve(S, rhs)
    return (iEnd['projector'][3:6] @ (PhiB[Dofs(endB)] @ q[nA:nA + nB]))[0]/twistReference

H = HCBstaticModeSelection
twists = {}
for (mode, fields) in [(H.RBE2, ()), (H.RBE3, ()), (H.FlexibleIE, ()), (H.FlexibleIE, 2), (H.FlexibleIE, 3),
                       (H.PolynomialIE, 2)]:
    twists[(mode.name, str(fields))] = TwistRatio(mode, fields)
    exu.Print('%-12s fields %-3s: twist over the one body %.5f' % (mode.name, str(fields), twists[(mode.name, str(fields))]))

Check(abs(twists[('FlexibleIE', '()')] - twists[('RBE3', '()')]) < 1e-10, 'FlexibleIE without fields is RBE3')
Check(twists[('RBE2', '()')] < twists[('PolynomialIE', '2')] < 1, 'PolynomialIE between RBE2 and the one body')
Check(1 < twists[('FlexibleIE', '3')] < twists[('FlexibleIE', '2')] < twists[('RBE3', '()')], 'FlexibleIE towards the one body')
Check(abs(twists[('FlexibleIE', '3')] - 1) < 0.01, 'FlexibleIE with fields of degree 3 within 1 percent')

#the two meshes tied by the constraints of FlexibleIE of degree 2: the same twist as the reduced bodies
(iA, iB) = (femA.GetInterface(cutA, weightsA[0], 2), femB.GetInterface(cutB, weightsB[0], 2))
iEnd = femB.GetInterface(endB, weightsB[1])
(nA, nB) = (femA.stiffnessMatrix.shape[0], femB.stiffnessMatrix.shape[0])
G = sparse.lil_matrix((iA['projector'].shape[0], nA + nB))
G[:, Dofs(cutA)] = iA['projector']
G[:, nA + Dofs(cutB)] = -iB['projector']
S = sparse.bmat([[sparse.block_diag([femA.stiffnessMatrix, femB.stiffnessMatrix]), G.T], [G, None]]).tocsc()
rhs = np.zeros(S.shape[0])
rhs[nA + Dofs(endB)] = iEnd['projector'][3:6].T @ moment
x = spsolve(S, rhs)
twistMeshes = (iEnd['projector'][3:6] @ x[nA + Dofs(endB)])[0]/twistReference
exu.Print('the two meshes tied by the constraints of FlexibleIE, degree 2:', twistMeshes)
Check(abs(twistMeshes - twists[('FlexibleIE', '2')]) < 1e-8, 'the reduced bodies give the tied meshes')

#the eigenmodes of FlexibleIE leave the interface amplitudes zero
femB.ComputeHurtyCraigBamptonModes([femB.GetInterface(nodes, weights) for (nodes, weights) in zip([cutB, endB], weightsB)], 4, computationMode=H.FlexibleIE,
                                   interfaceFields=2)
modes = femB.modeBasis['matrix']
nStatic = modes.shape[1] - 4
for (k, nodes) in enumerate([cutB, endB]):
    amplitudes = femB.interfaces[k]['projector'] @ modes[Dofs(nodes), nStatic:]
    Check(np.max(np.abs(amplitudes)) < 1e-10*np.max(np.abs(modes)), 'the eigenmodes free of the interface ' + str(k))
Check(nStatic == 2*18 - 6, 'the static modes without the rigid motion of the first interface')

exu.Print('failed checks:', failed)
u = sum(twists.values()) + failed
exu.Print('solution of interfaceElementsTorsionTest=', u)
exu.sys['testResult'] = u
exu.sys['testTolerance'] = 1e-8 #the clamp by stiff springs conditions the solves; scipy 1.18 against 1.15: 3e-9
