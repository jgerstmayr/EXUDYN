#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  FEMmodel.ImportFromAbaqusInputFile with several element blocks and types and the sets of the file: the
#           file testData/abaqus/blockSetsC3D4.inp holds the block of CreateBlockMesh (4 cells of 6 Tet4) as
#           the part 'block', its nodes in reverse order with the labels 10, 20, ..., its elements in two blocks
#           (elset left and right, the second with the nodes of an element over two lines), node sets (a list over
#           several lines, generate, the names of sets), an element set (generate), a surface of element labels and
#           internal element sets, and in the assembly a node set and a surface of the instance; and the part 'mixed'
#           of a C3D8 and a C3D4 element; (1) the nodes, the elements and the sets against those of the block mesh;
#           (2) the eigenfrequencies of the imported mesh equal those of the block mesh; (3) the mixed part: its blocks,
#           element numbers and faces across the types. The result is the sum of the first four elastic
#           eigenfrequencies (in kHz) and the number of failed checks.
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
import os

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('abaqusSetsImportTest: FAILED: ' + message)
        failed += 1

fileName = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'testData', 'abaqus', 'blockSetsC3D4.inp')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the imported block against the block mesh: the nodes in reverse order
block = FEMmodel()
block.CreateBlockMesh(size=[4, 1, 1], divisions=[4, 1, 1], elementType='Tet4')
fem = FEMmodel()
fem.ImportFromAbaqusInputFile(fileName, typeName='Part', name='block')
n = block.NumberOfNodes()
reverse = np.arange(n)[::-1] #imported node i is node reverse[i] of the block
Check(np.array_equal(fem.nodes['Position'], block.nodes['Position'][reverse]), 'the node positions')
Check(len(fem.elements) == 2 and [entry['Name'] for entry in fem.elements] == ['left', 'right'], 'two element blocks')
Check(np.array_equal(reverse[fem.GetSolidElements()], block.GetSolidElements()), 'the elements, of both blocks')
Check(np.array_equal(fem.GetElementSet('left'), np.arange(12)) and np.array_equal(fem.GetElementSet('right'), np.arange(12, 24))
      and np.array_equal(fem.GetElementSet('firstCell'), np.arange(6)), 'the element sets of the blocks and of generate')
leftNodes = fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])
rightNodes = fem.GetNodesInPlane([4, 0, 0], [1, 0, 0])
Check(np.array_equal(fem.GetNodeSet('leftEnd'), np.sort(leftNodes)) and np.array_equal(fem.GetNodeSet('rightEnd'), np.sort(rightNodes))
      and np.array_equal(fem.GetNodeSet('ends'), np.sort(np.concatenate([leftNodes, rightNodes])))
      and np.array_equal(fem.GetNodeSet('allNodes'), np.arange(n)), 'the node sets: a list, the names of sets, generate')
Check(np.array_equal(fem.GetSurfaceSet('tipSurface'), fem.GetSolidElementFaces(rightNodes)), 'the surface of labels and internal element sets')
Check(np.array_equal(fem.GetNodeSet('assemblyLeft'), np.sort(leftNodes))
      and np.array_equal(fem.GetSurfaceSet('leftSurface'), fem.GetSolidElementFaces(leftNodes)), 'the sets of the assembly')
Check(not any(entry['Name'].startswith('_') for entry in fem.elementSets), 'internal sets are not imported')
Check(len(fem.surface[0]['Trigs']) == len(block.surface[0]['Trigs']), 'the surface triangles')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the eigenfrequencies of the imported mesh and of the block mesh
steel = MaterialSolidBasic(density=7800, youngsModulus=2.1e11, poissonsRatio=0.3)
frequencies = []
for mesh in [block, fem]:
    mesh.ComputeMassAndStiffnessMatrices(steel)
    mesh.ComputeEigenmodes(4, excludeRigidBodyModes=6, useSparseSolver=False)
    frequencies.append(mesh.GetEigenFrequenciesHz())
exu.Print('abaqusSetsImportTest: eigenfrequencies (Hz)', frequencies[1])
Check(np.allclose(frequencies[0], frequencies[1], rtol=1e-10), 'the eigenfrequencies of the imported mesh')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) a part of two types: the element numbers count both blocks, the faces S1 of both
mixed = FEMmodel()
mixed.ImportFromAbaqusInputFile(fileName, typeName='Part', name='mixed')
Check([list(entry.keys())[1] for entry in mixed.elements] == ['Hex8', 'Tet4'], 'the blocks of the mixed part')
Check(np.array_equal(mixed.GetElementSet('hexa'), [0]) and np.array_equal(mixed.GetElementSet('tetra'), [1])
      and np.array_equal(mixed.GetSurfaceSet('bottom'), [[0, 0], [1, 0]]), 'the sets of the mixed part')
Check(np.array_equal(mixed.GetNodeSet('mixedCorner'), [0, 8]), 'the node set of the assembly of the mixed part')
Check(len(mixed.surface[0]['Trigs']) == 6*2 + 4, 'the surface of the mixed part')

u = 1e-3*np.sum(frequencies[1]) + failed
exu.Print('solution of abaqusSetsImportTest=', u)
exu.sys['testResult'] = u
exu.sys['testTolerance'] = 1e-10 #the eigenvalues of the dense solver
