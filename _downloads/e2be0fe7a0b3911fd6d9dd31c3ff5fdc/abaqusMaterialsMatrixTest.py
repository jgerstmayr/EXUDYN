#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The materials of an Abaqus input file and the matrices of *MATRIX OUTPUT: (1) blockSetsC3D4.inp, two
#           sections of the same material over all elements, is one material of the mesh; (2) the file
#           testData/abaqus/blockMaterialsC3D4.inp, a block of two cells of steel and aluminium, the second in an
#           internal set, gives one material per element set, and the mass of ComputeMassAndStiffnessMatrices is
#           that of the two cells; (3) the stiffness matrix of the block written as FORMAT=MATRIX INPUT (node labels,
#           one triangle, the label with the instance) and as FORMAT=COORDINATE with a dofMapping, which leaves out
#           the equations of the constrained nodes, reads back to the matrix of Exudyn. The result is the mass of
#           the block plus the number of failed checks.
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
from scipy.sparse import tril
import numpy as np
import os

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('abaqusMaterialsMatrixTest: FAILED: ' + message)
        failed += 1

folder = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'testData', 'abaqus')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) two sections of steel over all elements: one material of the mesh
fem = FEMmodel()
fem.ImportFromAbaqusInputFile(os.path.join(folder, 'blockSetsC3D4.inp'), typeName='Part', name='block')
Check(len(fem.metaData['materials']) == 1 and fem.metaData['materials'][0]['elementSet'] == '', 'one material of the mesh')
steel = fem.GetMaterial()
Check([steel['density'], steel['youngsModulus'], steel['poissonsRatio']] == [7800., 2.1e11, 0.3], 'the material steel')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) steel and aluminium per element set, the second set internal
fem = FEMmodel()
fem.ImportFromAbaqusInputFile(os.path.join(folder, 'blockMaterialsC3D4.inp'))
Check([entry['elementSet'] for entry in fem.metaData['materials']] == ['steelCell', '_aluCell'], 'a material per element set')
Check(np.array_equal(fem.GetElementSet('_aluCell'), np.arange(6, 12)), 'the internal set of a section is an element set')
(steel, aluminium) = (fem.GetMaterial('steelCell'), fem.GetMaterial('_aluCell'))
Check([steel['density'], steel['youngsModulus'], steel['poissonsRatio']] == [7850., 2.1e11, 0.3]
      and [aluminium['density'], aluminium['youngsModulus'], aluminium['poissonsRatio']] == [2700., 7e10, 0.33],
      'density, Young modulus and Poisson ratio, with *Damping between them')
Check(fem.metaData['nodeLabels'][:3] == ['101', '102', '103'], 'the node labels')
fem.ComputeMassAndStiffnessMatrices() #the stored materials
M = fem.GetMassMatrix()
mass = np.sum(M[0::3, 0::3]) #the mass of the translation along x: the unit cells of steel and aluminium
Check(abs(mass - (7850. + 2700.)) < 1e-9*mass, 'the mass of the two materials')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) the stiffness matrix written in the formats of *MATRIX OUTPUT and read back
K = fem.GetStiffnessMatrix().tocoo()
n = fem.NumberOfNodes()
fileName = OutputFilePath('solution/testFEM/abaqusMaterialsMatrixTest_STIF1.mtx')
CreateDirectoryForFile(fileName)
with open(fileName, 'w') as file: #MATRIX INPUT: node label, direction, node label, direction, value; lower triangle
    for (i, j, value) in zip(K.row, K.col, K.data):
        if i >= j:
            file.write('block-1.' + fem.metaData['nodeLabels'][i//3] + ', ' + str(i%3 + 1) + ', '
                       + fem.metaData['nodeLabels'][j//3] + ', ' + str(j%3 + 1) + ', ' + repr(float(value)) + '\n')
fem2 = FEMmodel()
fem2.ImportFromAbaqusInputFile(os.path.join(folder, 'blockMaterialsC3D4.inp'))
fem2.ReadStiffnessMatrixFromAbaqus(fileName)
lower = tril(K, format='csr') #the matrix of one triangle is the lower one mirrored: the assembled matrix is symmetric only up to round-off
Check(abs(fem2.GetStiffnessMatrix() - (lower + tril(K, k=-1, format='csr').T)).max() == 0, 'FORMAT=MATRIX INPUT, one triangle')

fixed = fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]) #constrained nodes: their equations left out
free = np.array([k for k in range(3*n) if k//3 not in fixed])
equation = -np.ones(3*n, dtype=int)
equation[free] = np.arange(len(free))
with open(fileName, 'w') as file: #COORDINATE: row, column, value by the equations, 1-based
    for (i, j, value) in zip(K.row, K.col, K.data):
        if equation[i] >= 0 and equation[j] >= 0:
            file.write(str(equation[i] + 1) + ' ' + str(equation[j] + 1) + ' ' + repr(float(value)) + '\n')
fem2.ReadStiffnessMatrixFromAbaqus(fileName, dofMapping=free)
K2 = fem2.GetStiffnessMatrix()
Kfree = fem.GetStiffnessMatrix()[free][:, free]
Check(K2.shape == (3*n, 3*n) and abs(K2[free][:, free] - Kfree).max() == 0 and abs(K2).sum() == abs(Kfree).sum(),
      'FORMAT=COORDINATE with dofMapping: the constrained coordinates without entries')

u = mass + failed
exu.Print('solution of abaqusMaterialsMatrixTest=', u)
exu.sys['testResult'] = u
