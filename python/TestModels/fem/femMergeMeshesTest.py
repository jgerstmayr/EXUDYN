#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  FEMmodel.Merge and MergeCoincidentNodes: two blocks of CreateBlockMesh (2 cells of 6 Tet4 each),
#           meshed separately with their mass and stiffness matrices and sets, merged into one block of 4 cells;
#           (1) the merged mesh against the block meshed at once: the nodes, the matrices (summed at the common face) and
#           the eigenfrequencies, the surface without the common face; (2) the sets of the second part with its numbers
#           shifted; (3) Merge without tolerance and MergeCoincidentNodes after it: the same matrices, the weights of
#           merged nodes added; (4) the errors: sets of the same name, a tolerance that merges nodes of one element.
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

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('femMergeMeshesTest: FAILED: ' + message)
        failed += 1

steel = MaterialSolidBasic(density=7800, youngsModulus=2.1e11, poissonsRatio=0.3)
whole = FEMmodel()
whole.CreateBlockMesh(size=[4, 1, 1], divisions=[4, 1, 1])
whole.ComputeMassAndStiffnessMatrices(steel)

def Part(x0, name):
    """a block of 2 cells at x0 with its matrices, a node set at its far end, an element set and the faces there"""
    part = FEMmodel()
    part.CreateBlockMesh(size=[2, 1, 1], divisions=[2, 1, 1], transformation=exu.HT(translation=[x0, 0, 0]))
    part.ComputeMassAndStiffnessMatrices(steel)
    end = part.GetNodesInPlane([x0 + 2, 0, 0], [1, 0, 0])
    part.AddNodeSet('end' + name, end)
    part.AddElementSet('cells' + name, np.arange(12))
    part.AddSurfaceSet('face' + name, part.GetSolidElementFaces(end))
    return part

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the merged mesh against the block meshed at once
fem = Part(0, '0')
second = Part(2, '1')
[nodes0, nodes1] = fem.Merge(second, tolerance=1e-8)
n = whole.NumberOfNodes()
Check(fem.NumberOfNodes() == n and np.array_equal(nodes0, np.arange(12)) and len(set(nodes1)) == 12
      and len(set(nodes0) & set(nodes1)) == 4, 'the nodes of the merged mesh, 4 of them common')
toWhole = np.array([whole.GetNodeAtPoint(point) for point in fem.nodes['Position']])
Check(sorted(toWhole) == list(range(n)), 'each node of the merged mesh is one of the whole block')
coordinates = (3*np.repeat(toWhole, 3) + np.tile(np.arange(3), n))
(M, K) = (whole.GetMassMatrix(sparse=False), whole.GetStiffnessMatrix(sparse=False))
Check(np.allclose(fem.GetMassMatrix(sparse=False), M[np.ix_(coordinates, coordinates)], rtol=0, atol=1e-12*np.max(np.abs(M)))
      and np.allclose(fem.GetStiffnessMatrix(sparse=False), K[np.ix_(coordinates, coordinates)], rtol=0, atol=1e-12*np.max(np.abs(K))),
      'the matrices of the merged mesh, summed at the common face')
frequencies = []
for mesh in [whole, fem]:
    mesh.ComputeEigenmodes(4, excludeRigidBodyModes=6, useSparseSolver=False)
    frequencies.append(mesh.GetEigenFrequenciesHz())
exu.Print('femMergeMeshesTest: eigenfrequencies (Hz)', frequencies[1])
Check(np.allclose(frequencies[0], frequencies[1], rtol=1e-10), 'the eigenfrequencies of the merged mesh')
Check(len(fem.surface[0]['Trigs']) == len(whole.surface[0]['Trigs']), 'the surface without the common face')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the sets of the second part, shifted
end1 = fem.GetNodesInPlane([4, 0, 0], [1, 0, 0])
common = fem.GetSolidElementFaces(fem.GetNodesInPlane([2, 0, 0], [1, 0, 0])) #the faces of both parts at the common face
Check(np.array_equal(fem.GetNodeSet('end1'), np.sort(end1)) and np.array_equal(fem.GetElementSet('cells1'), np.arange(12, 24))
      and np.array_equal(fem.GetSurfaceSet('face1'), fem.GetSolidElementFaces(end1))
      and np.array_equal(fem.GetSurfaceSet('face0'), common[common[:, 0] < 12]),
      'the node, element and surface sets of both parts')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) Merge without tolerance, MergeCoincidentNodes after it; the weights of merged nodes added
separate = Part(0, '0')
separate.AddNodeSet('common', separate.GetNodesInPlane([2, 0, 0], [1, 0, 0]), weights=[0.25]*4)
[nodes0, nodes1] = separate.Merge(Part(2, '1'))
Check(separate.NumberOfNodes() == 24 and np.array_equal(nodes1, np.arange(12, 24)), 'Merge without tolerance keeps all nodes')
separate.AddNodeSet('both', separate.GetNodesInPlane([2, 0, 0], [1, 0, 0]), weights=[0.125]*8)
mapping = separate.MergeCoincidentNodes(1e-8)
Check(separate.NumberOfNodes() == n and np.array_equal(mapping[:12], np.arange(12)), 'MergeCoincidentNodes')
Check(np.allclose(separate.GetStiffnessMatrix(sparse=False), fem.GetStiffnessMatrix(sparse=False), rtol=0, atol=1e-12*np.max(np.abs(K))),
      'the same matrices as with the tolerance of Merge')
both = [entry for entry in separate.nodeSets if entry['Name'] == 'both'][0]
Check(len(both['NodeNumbers']) == 4 and np.allclose(both['NodeWeights'], 0.25), 'the weights of merged nodes added')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) the errors
def Raises(Function):
    try:
        Function()
    except ValueError:
        return True
    return False
Check(Raises(lambda: Part(0, '0').Merge(Part(2, '0'))), 'sets of the same name')
Check(Raises(lambda: Part(0, '0').MergeCoincidentNodes(1.5)), 'a tolerance that merges the nodes of one element')

u = 1e-3*np.sum(frequencies[1]) + failed
exu.Print('solution of femMergeMeshesTest=', u)
exu.sys['testResult'] = u
exu.sys['testTolerance'] = 1e-10 #the eigenvalues of the dense solver
