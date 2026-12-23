#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  FEMmodel.ReadMassMatrixFromMatrixMarket and ReadStiffnessMatrixFromMatrixMarket: the matrices of a block
#           of Tet10 written by scipy.io.mmwrite, the mass matrix as a symmetric coordinate file, the stiffness matrix
#           as a general file in the order of a dofMapping (the coordinates of the nodes in reverse order, the
#           directions z, y, x), read back to the matrices of Exudyn; the eigenfrequencies from the read matrices.
#           The result is the sum of the first four elastic eigenfrequencies (in kHz) and the number of failed checks.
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
from exudyn.FEM import FEMmodel
import numpy as np
import scipy.io
import scipy.sparse

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('matrixMarketImportTest: FAILED: ' + message)
        failed += 1

fem = FEMmodel()
fem.CreateBlockMesh(size=[0.4, 0.1, 0.1], divisions=[4, 1, 1], elementType='Tet10')
fem.ComputeMassAndStiffnessMatrices(MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3))
(M, K) = (fem.GetMassMatrix(), fem.GetStiffnessMatrix())
n = fem.NumberOfNodes()

massFile = OutputFilePath('solution/testFEM/matrixMarketImportTestMass.mtx')
stiffnessFile = OutputFilePath('solution/testFEM/matrixMarketImportTestStiffness.mtx')
CreateDirectoryForFile(massFile)
scipy.io.mmwrite(massFile, M, symmetry='symmetric', precision=17)
dofMapping = (3*np.arange(n)[::-1, None] + np.array([2, 1, 0])[None, :]).ravel() #row k of the file is coordinate dofMapping[k]
inverse = np.argsort(dofMapping)
scipy.io.mmwrite(stiffnessFile, K[dofMapping][:, dofMapping], symmetry='general', precision=17)

fem2 = FEMmodel()
fem2.nodes = {'Position': fem.nodes['Position']}
fem2.ReadMassMatrixFromMatrixMarket(massFile)
fem2.ReadStiffnessMatrixFromMatrixMarket(stiffnessFile, dofMapping=dofMapping)
lower = scipy.sparse.tril(M) #the symmetric file holds the lower triangle; M is symmetric to round-off
Check(abs(fem2.GetMassMatrix() - (lower + scipy.sparse.tril(M, -1).T)).max() == 0, 'the symmetric mass matrix')
Check(abs(fem2.GetStiffnessMatrix() - K).max() == 0, 'the general stiffness matrix by its dofMapping')
try:
    fem2.ReadStiffnessMatrixFromMatrixMarket(stiffnessFile, dofMapping=dofMapping[:-1])
    Check(False, 'a dofMapping of the wrong size raises')
except ValueError:
    pass

fem2.ComputeEigenmodes(nEigenModes=4, excludeRigidBodyModes=6, useSparseSolver=False)
f = np.array(fem2.GetEigenFrequenciesHz())/1000
u = np.sum(f) + failed
exu.Print('solution of matrixMarketImportTest=', u)
exu.sys['testResult'] = u
