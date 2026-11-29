#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  FEMinterface.ComputeMassAndStiffnessMatrices: the mass and stiffness matrices of a tetrahedral mesh from the
#           elements of ObjectSolidFEM, against those of NGsolve on the same mesh; two boxes of steel and aluminium,
#           glued, with straight edges, as Tet4 and Tet10, one material per element set; the eigenfrequencies of the
#           free body and the Hurty-Craig-Bampton modes (RBE2) of both. The comparison with NGsolve runs where NGsolve
#           is installed; the result does not depend on it: the first eigenfrequencies of the steel box as block meshes
#           of FEMinterface, Tet4 and Tet10, in kHz, plus the number of failed checks.
#
# Author:   Johannes Gerstmayr
# Date:     2026-11-25
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.itemInterface import MaterialSolidBasic
from exudyn.FEM import FEMinterface, HCBstaticModeSelection
import numpy as np
try:
    import ngsolve as ngs
    import netgen.occ as occ
except ImportError:
    ngs = None

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidFEMMassStiffnessTest: FAILED: ' + message)
        failed += 1

def RelativeDifference(A, B):
    """the largest entry of A - B relative to the largest entry of B, for SciPy sparse matrices"""
    return abs(A - B).max()/abs(B).max()

steel = {'density': 7850, 'youngsModulus': 2.1e11, 'poissonsRatio': 0.3}
aluminium = {'density': 2700, 'youngsModulus': 7e10, 'poissonsRatio': 0.33}

def Mesh():
    """a box of steel, 1 x 0.2 x 0.1, glued to a box of aluminium of the same section at x = 1, length 0.6"""
    box0 = occ.Box(occ.Pnt(0, 0, 0), occ.Pnt(1, 0.2, 0.1))
    box0.mat('steel')
    box1 = occ.Box(occ.Pnt(1, 0, 0), occ.Pnt(1.6, 0.2, 0.1))
    box1.mat('aluminium')
    return ngs.Mesh(occ.OCCGeometry(occ.Glue([box0, box1])).GenerateMesh(maxh=0.2))

nModes = 6
result = 0
for meshOrder in ([1, 2] if ngs is not None else []):
    fem = FEMinterface()
    fem.ImportMeshFromNGsolve(Mesh(), materials={'steel': steel, 'aluminium': aluminium}, meshOrder=meshOrder)
    (Mng, Kng) = (fem.massMatrix.copy(), fem.stiffnessMatrix.copy())
    exu.Print('meshOrder', meshOrder, ':', fem.NumberOfNodes(), 'nodes')

    #the matrices from ObjectSolidFEM, one material item per element set, against NGsolve
    [M, K] = fem.ComputeMassAndStiffnessMatrices({'steel': MaterialSolidBasic(**steel),
                                                  'aluminium': MaterialSolidBasic(**aluminium)})
    (dM, dK) = (RelativeDifference(M, Mng), RelativeDifference(K, Kng))
    exu.Print('  relative difference to NGsolve: M', dM, ', K', dK)
    Check(dM < 1e-12 and dK < 1e-12, 'the matrices of meshOrder ' + str(meshOrder))
    Check(fem.massMatrix is M and fem.stiffnessMatrix is K, 'the matrices stored in the FEMinterface')

    #the eigenfrequencies of the free body
    fem.ComputeEigenmodes(nModes, excludeRigidBodyModes=6, useSparseSolver=False)
    f = np.sort(fem.GetEigenFrequenciesHz())[6:6 + nModes] #the dense solver stores all
    (fem.massMatrix, fem.stiffnessMatrix) = (Mng, Kng)
    fem.ComputeEigenmodes(nModes, excludeRigidBodyModes=6, useSparseSolver=False)
    fng = np.sort(fem.GetEigenFrequenciesHz())[6:6 + nModes]
    exu.Print('  eigenfrequencies in Hz:', np.round(f, 3))
    Check(np.max(np.abs(f - fng)/fng) < 1e-10, 'the eigenfrequencies of meshOrder ' + str(meshOrder))

    #the Hurty-Craig-Bampton modes with RBE2 at both ends, up to the sign of each mode
    ends = [fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]), fem.GetNodesInPlane([1.6, 0, 0], [1, 0, 0])]
    modes = []
    for (fem.massMatrix, fem.stiffnessMatrix) in [(M, K), (Mng, Kng)]:
        fem.ComputeHurtyCraigBamptonModes(boundaryNodesList=ends, nEigenModes=4, useSparseSolver=True,
                                          computationMode=HCBstaticModeSelection.RBE2)
        modes.append(np.array(fem.modeBasis['matrix']))
    signs = np.sign(np.sum(modes[0]*modes[1], axis=0))
    dModes = np.max(np.abs(modes[0] - modes[1]*signs))/np.max(np.abs(modes[1]))
    exu.Print('  HCB modes:', modes[0].shape[1], ', relative difference', dModes)
    Check(dModes < 1e-8, 'the HCB modes of meshOrder ' + str(meshOrder))

#one material item for the whole mesh, Tet4 of the steel box alone
fem = FEMinterface()
fem.CreateTetrahedralBlockMesh(size=[1, 0.2, 0.1], divisions=[5, 2, 1])
[M, K] = fem.ComputeMassAndStiffnessMatrices(MaterialSolidBasic(**steel))
[M2, K2] = fem.ComputeMassAndStiffnessMatrices(dict(MaterialSolidBasic(**steel)))
Check(RelativeDifference(M, M2) == 0 and RelativeDifference(K, K2) == 0, 'a material item and its dict')
Check(abs(M.sum()/3 - 7850*0.02) < 1e-12*7850*0.02, 'the mass of the block')

#the values of the result: the first eigenfrequencies of the steel box as block meshes, Tet4 and Tet10
for meshOrder in [1, 2]:
    fem = FEMinterface()
    fem.CreateTetrahedralBlockMesh(size=[1, 0.2, 0.1], divisions=[5, 2, 1], meshOrder=meshOrder)
    fem.ComputeMassAndStiffnessMatrices(MaterialSolidBasic(**steel))
    fem.ComputeEigenmodes(nModes, excludeRigidBodyModes=6, useSparseSolver=False)
    f = np.sort(fem.GetEigenFrequenciesHz())[6:6 + nModes]
    exu.Print('block mesh, meshOrder', meshOrder, ': eigenfrequencies in Hz:', np.round(f, 3))
    result += f[0]/1000

exu.Print('failed checks:', failed)
u = result + failed
exu.Print('solution of solidFEMMassStiffnessTest=', u)
exu.sys['testResult'] = u
