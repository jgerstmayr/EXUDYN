#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The meshes of FEM/meshGenerators.py placed by a homogeneous transformation: (1) CreateBlockMesh of Tet4 and
#           Tet10 with a rotated and moved HT against the block at the origin moved by FEMmodel.Transform: the same
#           nodes, the matrices computed for the placed block equal to those rotated by Transform, the same
#           eigenfrequencies; a 4x4 matrix of HTtranslate is taken as an exu.HT. The result is the sum of the first
#           four elastic eigenfrequencies of the placed Tet10 block (in kHz) and the number of failed checks.
#
# Author:   Johannes Gerstmayr
# Date:     2026-12-08
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.FEM import FEMmodel
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('femMeshGeneratorsTest: FAILED: ' + message)
        failed += 1

steel = MaterialSolidBasic(density=7800, youngsModulus=2.1e11, poissonsRatio=0.3)
def RelativeDifference(A, B):
    return abs(A - B).max()/abs(A).max()

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) CreateBlockMesh placed by an HT, against Transform
H = exu.HT(rotation=RotationMatrixZ(0.4) @ RotationMatrixX(-0.7), translation=[0.3, -1.2, 2.])
for elementType in ['Tet4', 'Tet10']:
    placed = FEMmodel()
    placed.CreateBlockMesh(size=[2, 0.5, 0.4], divisions=[4, 2, 1], elementType=elementType, transformation=H)
    moved = FEMmodel()
    moved.CreateBlockMesh(size=[2, 0.5, 0.4], divisions=[4, 2, 1], elementType=elementType)
    moved.ComputeMassAndStiffnessMatrices(steel)
    moved.Transform(H.HT44()) #a 4x4 matrix
    placed.ComputeMassAndStiffnessMatrices(steel)
    Check(np.allclose(placed.nodes['Position'], moved.nodes['Position'], atol=1e-14), elementType + ': the placed nodes')
    Check(RelativeDifference(placed.GetMassMatrix(), moved.GetMassMatrix()) < 1e-12
          and RelativeDifference(placed.GetStiffnessMatrix(), moved.GetStiffnessMatrix()) < 1e-12,
          elementType + ': the matrices of the placed block and the rotated matrices of Transform')
    frequencies = []
    for fem in [placed, moved]:
        fem.ComputeEigenmodes(4, excludeRigidBodyModes=6, useSparseSolver=False)
        frequencies.append(fem.GetEigenFrequenciesHz())
    Check(np.allclose(frequencies[0], frequencies[1], rtol=1e-10), elementType + ': the eigenfrequencies')

shifted = FEMmodel()
shifted.CreateBlockMesh(size=[1, 1, 1], divisions=[1, 1, 1], transformation=HTtranslate([1, 2, 3]))
origin = FEMmodel()
origin.CreateBlockMesh(size=[1, 1, 1], divisions=[1, 1, 1])
Check(np.array_equal(shifted.nodes['Position'], origin.nodes['Position'] + [1, 2, 3]), 'the translation of HTtranslate, exact')

exu.Print('femMeshGeneratorsTest: eigenfrequencies (Hz) of the placed Tet10 block', frequencies[0])
u = 1e-3*np.sum(frequencies[0]) + failed
exu.Print('solution of femMeshGeneratorsTest=', u)
exu.sys['testResult'] = u
exu.sys['testTolerance'] = 1e-10 #the eigenvalues of the dense solver
