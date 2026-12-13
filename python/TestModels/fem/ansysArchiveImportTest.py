#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  FEMmodel.ImportFromAnsysArchive with two archive files in the layout of CDWRITE, written by
#           testData/ansys/makeAnsysTestFiles.py from meshes of CreateBlockMesh: (1) blockTet10.cdb, a block of
#           SOLID187 (Tet10) with negative coordinates that fill the fixed-width fields, a node component FIXED and an
#           element component FIRST given by ranges, one material: the nodes, elements, sets and material against the
#           block, the eigenfrequencies equal to those of the block; (2) mixedTypes.cdb, seven blocks side by side:
#           SOLID186 as Hex20 and its degenerate prism and tetrahedron (Wedge15, Tet10), SOLID185 as Hex8 and its
#           degenerate prism, pyramid and tetrahedron (Wedge6, Pyramid5, Tet4), a MASS21 element left out, two
#           materials as element sets: each block against the mesh of CreateBlockMesh it came from. The result is the
#           sum of the first four elastic eigenfrequencies (in kHz) of (1) and the number of failed checks.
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
        exu.Print('ansysArchiveImportTest: FAILED: ' + message)
        failed += 1

folder = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'testData', 'ansys')

def Frequencies(fem, material):
    """the first four elastic eigenfrequencies in kHz"""
    fem.ComputeMassAndStiffnessMatrices(material)
    fem.ComputeEigenmodes(nEigenModes=4, excludeRigidBodyModes=6, useSparseSolver=False)
    return np.array(fem.GetEigenFrequenciesHz())/1000

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the block of Tet10
block = FEMmodel()
block.CreateBlockMesh(size=[0.4, 0.1, 0.1], divisions=[8, 2, 2], elementType='Tet10')
fem = FEMmodel()
fem.ImportFromAnsysArchive(os.path.join(folder, 'blockTet10.cdb'))
positions = fem.nodes['Position']
Check(np.max(np.abs(positions - (block.nodes['Position'] - [0.2, 0.05, 0.05]))) < 1e-15, 'the node positions')
Check(np.array_equal(fem.GetSolidElements(), block.GetSolidElements()), 'the Tet10 elements')
Check(fem.metaData['nodeLabels'][:3] == ['1', '2', '3'], 'the node numbers of the file')
left = fem.GetNodesInPlane([-0.2, 0, 0], [1, 0, 0])
Check(np.array_equal(fem.GetNodeSet('FIXED'), np.sort(left)), 'the node component')
Check(np.array_equal(fem.GetElementSet('FIRST'), np.arange(20)), 'the element component by a range')
material = fem.GetMaterial()
Check(material is not None and material['youngsModulus'] == 2.1e11 and material['poissonsRatio'] == 0.3
      and material['density'] == 7850., 'the material of MPDATA')
f = Frequencies(fem, None)
fBlock = Frequencies(block, MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3))
exu.Print('ansysArchiveImportTest: eigenfrequencies (Hz)', f*1000)
Check(np.max(np.abs(f/fBlock - 1)) < 1e-12, 'the eigenfrequencies equal to those of the block')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the seven types side by side
fem = FEMmodel()
fem.ImportFromAnsysArchive(os.path.join(folder, 'mixedTypes.cdb'))
types = ['Hex20', 'Wedge15', 'Tet10', 'Hex8', 'Wedge6', 'Pyramid5', 'Tet4']
Check([list(entry.keys())[1] for entry in fem.elements] == types, 'a block of each type, in the order of the file')
(nodeOffset, elementOffset) = (0, 0)
for (k, elementType) in enumerate(types):
    mesh = FEMmodel()
    mesh.CreateBlockMesh(size=[0.1, 0.1, 0.1], divisions=[1, 1, 2], elementType=elementType)
    nNodes = len(mesh.nodes['Position'])
    Check(np.max(np.abs(fem.nodes['Position'][nodeOffset:nodeOffset + nNodes] - (mesh.nodes['Position'] + [0.2*k, 0, 0]))) < 1e-15,
          'the nodes of ' + elementType)
    Check(np.array_equal(fem.elements[k][elementType], mesh.elements[0][elementType] + nodeOffset), 'the elements of ' + elementType)
    nodeOffset += nNodes
    elementOffset += len(mesh.elements[0][elementType])
nQuadratic = sum(len(fem.elements[k][types[k]]) for k in range(3))
Check(np.array_equal(fem.GetElementSet('QUADRATIC'), np.arange(nQuadratic)), 'the element component of the quadratic blocks')
Check(np.array_equal(fem.GetNodeSet('ORIGIN'), [0]), 'the node component')
Check(np.array_equal(fem.GetElementSet('material1'), np.arange(nQuadratic))
      and np.array_equal(fem.GetElementSet('material2'), np.arange(nQuadratic, elementOffset)), 'the element sets of the materials')
Check(fem.GetMaterial('material2')['youngsModulus'] == 7e10 and fem.GetMaterial('material1')['density'] == 7850.,
      'the materials of the element sets')
Check(len(fem.GetElementSet('MASS')) == 0, 'the MASS21 element left out')

u = np.sum(f) + failed
exu.Print('solution of ansysArchiveImportTest=', u)
exu.sys['testResult'] = u
