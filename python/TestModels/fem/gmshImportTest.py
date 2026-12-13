#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  FEMmodel.ImportFromGmsh with two files written by gmsh 4.15 (version 4.1 ASCII): (1) testData/gmsh/
#           blockTet10.msh, a block 0.4 x 0.1 x 0.1 of Tet10 with the physical groups solid (volume), left and right
#           (surfaces) and origin (a point): the mid nodes in the middle of the edges of Abaqus C3D10, the elements
#           positive, the volume, the sets against the node selection of the FEMmodel, the eigenfrequencies against
#           a block of CreateBlockMesh; (2) testData/gmsh/hexWedge.msh, a block of Hex20 beside a block of Wedge15
#           extruded in layers, the groups hexa, wedges (volumes) and bottom (quads and triangles): the mid nodes of
#           C3D20 and C3D15, the volume, the faces of the bottom of both types. The result is the sum of the first
#           four elastic eigenfrequencies (in kHz) of (1) and the number of failed checks.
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
        exu.Print('gmshImportTest: FAILED: ' + message)
        failed += 1

folder = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'testData', 'gmsh')
#the mid nodes of the edges in the node order of Abaqus: (mid node, corner, corner)
midNodes = {'Tet10': [(4,0,1), (5,1,2), (6,2,0), (7,0,3), (8,1,3), (9,2,3)],
            'Hex20': [(8,0,1), (9,1,2), (10,2,3), (11,3,0), (12,4,5), (13,5,6), (14,6,7), (15,7,4), (16,0,4), (17,1,5),
                      (18,2,6), (19,3,7)],
            'Wedge15': [(6,0,1), (7,1,2), (8,2,0), (9,3,4), (10,4,5), (11,5,3), (12,0,3), (13,1,4), (14,2,5)]}

def MidNodeError(positions, elementType, elements):
    """the largest distance of a mid node from the middle of its edge"""
    return max(np.max(np.abs(positions[elements[:, m]] - 0.5*(positions[elements[:, a]] + positions[elements[:, b]])))
               for (m, a, b) in midNodes[elementType])

def Volumes(positions, elementType, elements):
    """the volumes of the elements by their corners: tetrahedra, wedges as three, hexahedra as six tetrahedra"""
    tets = {'Tet10': [[0,1,2,3]], 'Wedge15': [[0,1,2,3], [1,2,3,4], [2,3,4,5]],
            'Hex20': [[0,1,2,6], [0,2,3,6], [0,3,7,6], [0,7,4,6], [0,4,5,6], [0,5,1,6]]}[elementType]
    volumes = 0
    for tet in tets:
        p = positions[elements[:, tet]]
        volumes = volumes + np.einsum('ij,ij->i', np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]), p[:, 3] - p[:, 0])/6
    return volumes

steel = MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3)
def Frequencies(fem):
    """the first four elastic eigenfrequencies in kHz"""
    fem.ComputeMassAndStiffnessMatrices(steel)
    fem.ComputeEigenmodes(nEigenModes=4, excludeRigidBodyModes=6, useSparseSolver=False)
    return np.array(fem.GetEigenFrequenciesHz())/1000

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the block of Tet10
fem = FEMmodel()
fem.ImportFromGmsh(os.path.join(folder, 'blockTet10.msh'))
positions = fem.nodes['Position']
elements = fem.GetSolidElements()
Check(MidNodeError(positions, 'Tet10', elements) < 1e-12, 'the mid nodes of C3D10')
volumes = Volumes(positions, 'Tet10', elements)
Check(np.all(volumes > 0) and abs(np.sum(volumes) - 0.004) < 1e-15, 'positive elements, the volume')
Check(np.array_equal(fem.GetElementSet('solid'), np.arange(len(elements))), 'the element set of the volume')
left = fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])
right = fem.GetNodesInPlane([0.4, 0, 0], [1, 0, 0])
Check(np.array_equal(fem.GetNodeSet('left'), np.sort(left)) and np.array_equal(fem.GetNodeSet('right'), np.sort(right)),
      'the node sets of the surfaces')
Check(np.array_equal(fem.GetSurfaceSet('left'), fem.GetSolidElementFaces(left))
      and np.array_equal(fem.GetSurfaceSet('right'), fem.GetSolidElementFaces(right)), 'the surface sets')
Check(len(fem.GetNodeSet('origin')) == 1 and np.max(np.abs(positions[fem.GetNodeSet('origin')[0]])) == 0, 'the node set of a point')
Check(len(fem.metaData['nodeLabels']) == len(positions), 'the node tags')
f = Frequencies(fem)
block = FEMmodel()
block.CreateBlockMesh(size=[0.4, 0.1, 0.1], divisions=[8, 2, 2], elementType='Tet10')
fBlock = Frequencies(block)
exu.Print('gmshImportTest: eigenfrequencies (Hz) of the gmsh mesh', f*1000, ', of the block mesh', fBlock*1000)
Check(np.max(np.abs(f/fBlock - 1)) < 0.02, 'the eigenfrequencies against the coarser block mesh, 2 percent')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) Hex20 beside Wedge15
fem = FEMmodel()
fem.ImportFromGmsh(os.path.join(folder, 'hexWedge.msh'))
positions = fem.nodes['Position']
Check([list(block.keys())[1] for block in fem.elements] == ['Hex20', 'Wedge15'], 'a block of each type')
(hexa, wedges) = (fem.elements[0]['Hex20'], fem.elements[1]['Wedge15'])
Check(MidNodeError(positions, 'Hex20', hexa) < 1e-12 and MidNodeError(positions, 'Wedge15', wedges) < 1e-12,
      'the mid nodes of C3D20 and C3D15')
(vHexa, vWedges) = (Volumes(positions, 'Hex20', hexa), Volumes(positions, 'Wedge15', wedges))
Check(np.all(vHexa > 0) and np.all(vWedges > 0) and abs(np.sum(vHexa) - 0.002) < 1e-15 and abs(np.sum(vWedges) - 0.002) < 1e-15,
      'positive elements, the volumes')
Check(np.array_equal(fem.GetElementSet('hexa'), np.arange(len(hexa)))
      and np.array_equal(fem.GetElementSet('wedges'), len(hexa) + np.arange(len(wedges))), 'the element sets')
bottom = fem.GetSurfaceSet('bottom')
nBottom = len(hexa)//2 + len(wedges)//2 #the elements of the first of two layers
Check(len(bottom) == nBottom and np.all(bottom[:, 1] == 0)
      and np.max(np.abs(positions[fem.GetNodeSet('bottom'), 2])) == 0
      and len(fem.GetNodeSet('bottom')) == np.sum(positions[:, 2] == 0), 'the bottom faces S1 of both types and its nodes')

u = np.sum(f) + failed
exu.Print('solution of gmshImportTest=', u)
exu.sys['testResult'] = u
