#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ImportFromAbaqusInputFile of the assembly of testData/abaqus/blockAssembly.inp: three instances of a cube
#           of 6 Tet4, whose nodes the part reads by *Include, placed by translations and by a rotation of 120 degrees
#           about the diagonal of the third cube; (1) typeName='Assembly': the placed nodes, the sets named
#           instance.set and the sets of the assembly, the instances joined by MergeCoincidentNodes against the block of
#           3 cells meshed at once (eigenfrequencies); (2) typeName='Instance' and 'Part': one placed instance with the
#           sets of the assembly that refer to it, the part unplaced; (3) the wedges C3D6 and C3D15: the surface of a
#           cube of two wedges, closed and outward. The result is the sum of the first four elastic eigenfrequencies of
#           the merged assembly (in kHz) and the number of failed checks.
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
        exu.Print('abaqusAssemblyImportTest: FAILED: ' + message)
        failed += 1

fileName = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'testData', 'abaqus', 'blockAssembly.inp')
cell = FEMmodel() #the part as written to the file
cell.CreateBlockMesh(size=[1, 1, 1], divisions=[1, 1, 1])
P = cell.nodes['Position']

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the assembly
fem = FEMmodel()
fem.ImportFromAbaqusInputFile(fileName, typeName='Assembly')
X = fem.nodes['Position']
Check(len(X) == 24 and [entry['Name'] for entry in fem.elements] == ['cell-1.tets', 'cell-2.tets', 'cell-3.tets'],
      'the nodes and element blocks of three instances')
#cell-3: translated by (2,0,0), then rotated by 120 degrees about (1,1,1): x, y, z relative to the corner become z, x, y
Check(np.allclose(X[0:8], P) and np.allclose(X[8:16], P + [1, 0, 0]) and np.allclose(X[16:24], P[:, [2, 0, 1]] + [2, 0, 0], atol=1e-14),
      'the placed nodes of the instances')
Check(np.array_equal(fem.GetNodeSet('cell-2.leftFace'), 8 + np.nonzero(P[:, 0] == 0)[0])
      and np.array_equal(fem.GetElementSet('cell-3.all'), np.arange(12, 18)), 'the sets of an instance, named instance.set')
Check(np.array_equal(np.sort(X[fem.GetNodeSet('rightEnd'), 0]), [3, 3, 3, 3])
      and np.array_equal(fem.GetNodeSet('bothLeftFaces'), np.concatenate([np.nonzero(P[:, 0] == 0)[0], 8 + np.nonzero(P[:, 0] == 0)[0]])),
      'the node sets of the assembly, by instance= and by instance.set')
mapping = fem.MergeCoincidentNodes()
block = FEMmodel()
block.CreateBlockMesh(size=[3, 1, 1], divisions=[3, 1, 1])
Check(fem.NumberOfNodes() == 16, 'the merged instances')
Check(np.array_equal(fem.GetSurfaceSet('rightSurface'), fem.GetSolidElementFaces(fem.GetNodesInPlane([3, 0, 0], [1, 0, 0]))),
      'the surface of the assembly')
steel = MaterialSolidBasic(density=7800, youngsModulus=2.1e11, poissonsRatio=0.3)
frequencies = []
for mesh in [block, fem]:
    mesh.ComputeMassAndStiffnessMatrices(steel)
    mesh.ComputeEigenmodes(4, excludeRigidBodyModes=6, useSparseSolver=False)
    frequencies.append(mesh.GetEigenFrequenciesHz())
exu.Print('abaqusAssemblyImportTest: eigenfrequencies (Hz)', frequencies[1])
Check(np.allclose(frequencies[0], frequencies[1], rtol=1e-10), 'the eigenfrequencies of the merged assembly and of the block')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) one instance, placed, with the sets of the assembly that refer to it; the part
instance = FEMmodel()
instance.ImportFromAbaqusInputFile(fileName, typeName='Instance', name='cell-3')
Check(np.allclose(instance.nodes['Position'], P[:, [2, 0, 1]] + [2, 0, 0], atol=1e-14), 'the placed instance')
Check([entry['Name'] for entry in instance.nodeSets] == ['leftFace', 'rightEnd'] and len(instance.GetSurfaceSet('rightSurface')) == 2,
      'the sets of the instance and of the assembly that refer to it')
part = FEMmodel()
part.ImportFromAbaqusInputFile(fileName, typeName='Part', name='cell')
Check(np.allclose(part.nodes['Position'], P) and np.array_equal(part.GetSolidElements(), cell.GetSolidElements()),
      'the part with its nodes of *Include, unplaced')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) the wedges: a cube of two C3D6 and of two C3D15; the surface triangles close the cube and point outward
for (name, elementType) in [('wedges', 'Wedge6'), ('wedges15', 'Wedge15')]:
    wedges = FEMmodel()
    wedges.ImportFromAbaqusInputFile(fileName, typeName='Part', name=name)
    trigs = np.array(wedges.surface[0]['Trigs'])
    Y = wedges.nodes['Position']
    normals = np.cross(Y[trigs[:, 1]] - Y[trigs[:, 0]], Y[trigs[:, 2]] - Y[trigs[:, 0]]) #twice the area
    volume = np.sum(np.einsum('ij,ij->i', Y[trigs[:, 0]], normals))/6 #by the divergence theorem
    Check(elementType in wedges.elements[0] and len(trigs) == 12 and np.allclose(np.sum(normals, axis=0), 0) and abs(volume - 1) < 1e-14,
          name + ': the surface of 12 triangles, closed and outward')
    wedges.ImportFromAbaqusInputFile(fileName, typeName='Part', name=name, surfaceTrigsAll=True)
    Check(len(wedges.surface[0]['Trigs']) == 16, name + ': 8 triangles per element')

u = 1e-3*np.sum(frequencies[1]) + failed
exu.Print('solution of abaqusAssemblyImportTest=', u)
exu.sys['testResult'] = u
exu.sys['testTolerance'] = 1e-10 #the eigenvalues of the dense solver
