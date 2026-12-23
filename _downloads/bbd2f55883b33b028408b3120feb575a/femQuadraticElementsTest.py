#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  FEMmodel.ConvertToQuadraticElements, linear meshes converted to quadratic ones: (1) blocks of Tet4, Hex8
#           and Wedge6 converted against the blocks created directly as Tet10, Hex20 and Wedge15 - the same nodes and
#           elements up to the numbering, the same eigenfrequencies, CheckMesh clean, the node sets extended, the
#           matrices and modes deleted; (2) rotors of Tet4 and Hex8 converted against the rotors of Tet10 and Hex20
#           with their mid nodes moved onto the straight edges, the same eigenfrequencies, and the surface sets kept;
#           (3) mixed meshes: Hex8 merged with Wedge6, and Tet4 merged with Tet10, whose mid nodes the converted
#           elements share; (4) the refusals of pyramids and ties.
#           The result is the number of failed checks plus the first elastic eigenfrequency of the converted rotor in kHz.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-10
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.FEM import FEMmodel
import numpy as np

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('femQuadraticElementsTest: FAILED: ' + message)
        failed += 1

def Raises(Function):
    try:
        Function()
    except ValueError:
        return True
    return False

steel = MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3)

def Frequencies(fem):
    fem.ComputeMassAndStiffnessMatrices(steel)
    fem.ComputeEigenmodes(4, excludeRigidBodyModes=6)
    return np.array(fem.GetEigenFrequenciesHz())

def SameMesh(a, b):
    """True if the meshes a and b have the same nodes and elements up to the numbering of the nodes"""
    (pa, pb) = (a.GetNodePositionsAsArray(), b.GetNodePositionsAsArray())
    (oa, ob) = (np.lexsort(pa.T[::-1]), np.lexsort(pb.T[::-1]))
    if pa.shape != pb.shape or np.max(np.abs(pa[oa] - pb[ob])) > 1e-14:
        return False
    byTypeA = a.GetSolidElementsByType()
    byTypeB = b.GetSolidElementsByType()
    return (list(byTypeA) == list(byTypeB)
            and all(np.max(np.abs(pa[byTypeA[t][1]] - pb[byTypeB[t][1]])) < 1e-14 for t in byTypeA))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) blocks converted against the blocks of quadratic elements
size = [0.6, 0.1, 0.05]
for (linear, quadratic) in [('Tet4', 'Tet10'), ('Hex8', 'Hex20'), ('Wedge6', 'Wedge15')]:
    fem = FEMmodel()
    fem.CreateBlockMesh(size=size, divisions=[6, 2, 1], elementType=linear)
    fem.AddNodeSet('end', fem.GetNodesInPlane([size[0], 0, 0], [1, 0, 0]), weights=None)
    fem.AddNodeSet('corner', [fem.GetNodeAtPoint([0, 0, 0])])
    fem.AddSurfaceSet('end', fem.GetSolidElementFaces(fem.GetNodesInPlane([size[0], 0, 0], [1, 0, 0])))
    fem.ComputeMassAndStiffnessMatrices(steel) #the matrices and modes of the linear mesh, deleted by the conversion
    fem.ComputeEigenmodes(4, excludeRigidBodyModes=6, useSparseSolver=False)
    nNodes = fem.NumberOfNodes()
    edges = fem.ConvertToQuadraticElements()
    direct = FEMmodel()
    direct.CreateBlockMesh(size=size, divisions=[6, 2, 1], elementType=quadratic)
    Check(SameMesh(fem, direct), linear + ' converted: the nodes and elements of ' + quadratic)
    Check(fem.massMatrix is None and fem.stiffnessMatrix is None and len(fem.modeBasis) == 0 and len(fem.eigenValues) == 0,
          linear + ': the matrices and modes are deleted')
    Check(fem.NumberOfNodes() == nNodes + len(edges) and np.allclose(fem.GetNodePositionsAsArray()[nNodes:],
          0.5*np.sum(fem.GetNodePositionsAsArray()[edges], axis=1)), linear + ': the new nodes at the midpoints of their edges')
    Check(fem.CheckMesh(), linear + ': CheckMesh of the converted mesh')
    Check(np.array_equal(fem.GetNodeSet('end'), np.sort(fem.GetNodesInPlane([size[0], 0, 0], [1, 0, 0])))
          and len(fem.GetNodeSet('corner')) == 1, linear + ': the node sets get the mid nodes of their edges')
    Check(np.array_equal(fem.GetSolidElementFaces(fem.GetNodesInPlane([size[0], 0, 0], [1, 0, 0])), fem.GetSurfaceSet('end')),
          linear + ': the surface set stays')
    (f, fDirect) = (Frequencies(fem), Frequencies(direct))
    exu.Print('femQuadraticElementsTest:', linear, 'converted:', fem.NumberOfNodes(), 'nodes, eigenfrequencies', f)
    Check(np.allclose(f, fDirect, rtol=1e-7), linear + ': the eigenfrequencies of ' + quadratic + ': ' + str(f - fDirect))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) rotors: the converted mesh keeps the facets of the linear one, the rotor of quadratic elements has its mid nodes on
#the circles; with them moved onto the straight edges, both are the same
contour = [[0, 0.1, 0.02], [0.1, 0.13, 0.06, 0.01], [0.13, 0.3, 0.02]]
for (linear, quadratic) in [('Tet4', 'Tet10'), ('Hex8', 'Hex20')]:
    fem = FEMmodel()
    fem.CreateRotorMesh(contour, circumferentialDivisions=8, elementSize=0.05, elementType=linear)
    fem.ConvertToQuadraticElements()
    direct = FEMmodel()
    direct.CreateRotorMesh(contour, circumferentialDivisions=8, elementSize=0.05, elementType=quadratic)
    Check(all(np.array_equal(fem.GetNodeSet(entry['Name']), np.sort(np.array(fem.GetNodeSet(entry['Name']))))
              and len(fem.GetNodeSet(entry['Name'])) == len(direct.GetNodeSet(entry['Name'])) for entry in direct.nodeSets)
          and all(np.array_equal(fem.GetSurfaceSet(entry['Name']), direct.GetSurfaceSet(entry['Name'])) for entry in direct.surfaceSets)
          and all(np.array_equal(fem.GetElementSet(entry['Name']), direct.GetElementSet(entry['Name'])) for entry in direct.elementSets),
          linear + ' rotor: the node, surface and element sets of the rotor of ' + quadratic)
    elements = direct.GetSolidElements()
    corners = {'Tet10': 4, 'Hex20': 8}[quadratic]
    edgeTable = {'Tet10': [[0, 1], [1, 2], [2, 0], [0, 3], [1, 3], [2, 3]],
                 'Hex20': [[0, 1], [1, 2], [2, 3], [3, 0], [4, 5], [5, 6], [6, 7], [7, 4], [0, 4], [1, 5], [2, 6], [3, 7]]}[quadratic]
    positions = direct.GetNodePositionsAsArray()
    for (k, (i, j)) in enumerate(edgeTable): #the mid nodes onto the straight edges
        positions[elements[:, corners + k]] = 0.5*(positions[elements[:, i]] + positions[elements[:, j]])
    direct.nodes['Position'] = positions
    Check(SameMesh(fem, direct) and fem.CheckMesh(), linear + ' rotor converted: the nodes and elements of ' + quadratic)
    (f, fDirect) = (Frequencies(fem), Frequencies(direct))
    exu.Print('femQuadraticElementsTest:', linear, 'rotor converted:', fem.NumberOfNodes(), 'nodes, eigenfrequencies', f)
    Check(np.allclose(f, fDirect, rtol=1e-7), linear + ' rotor: the eigenfrequencies of ' + quadratic + ': ' + str(f - fDirect))
    if linear == 'Hex8':
        frequencyRotor = f[0]

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) mixed meshes: hexahedra and wedges, and Tet4 joined to Tet10, whose mid nodes the converted elements take
fem = FEMmodel()
fem.CreateBlockMesh(size=[0.3, 0.1, 0.05], divisions=[3, 2, 1], elementType='Hex8')
wedges = FEMmodel()
wedges.CreateBlockMesh(size=[0.3, 0.1, 0.05], divisions=[3, 2, 1], elementType='Wedge6', transformation=exu.HT(translation=[0.3, 0, 0]))
fem.Merge(wedges, tolerance=1e-10)
fem.ConvertToQuadraticElements()
direct = FEMmodel()
direct.CreateBlockMesh(size=[0.3, 0.1, 0.05], divisions=[3, 2, 1], elementType='Hex20')
wedges = FEMmodel()
wedges.CreateBlockMesh(size=[0.3, 0.1, 0.05], divisions=[3, 2, 1], elementType='Wedge15', transformation=exu.HT(translation=[0.3, 0, 0]))
direct.Merge(wedges, tolerance=1e-10)
Check(SameMesh(fem, direct) and fem.CheckMesh(), 'Hex8 and Wedge6 converted: the mesh of Hex20 and Wedge15')
Check(np.allclose(Frequencies(fem), Frequencies(direct), rtol=1e-7), 'Hex8 and Wedge6 converted: the eigenfrequencies') #2.4e-10 of the sparse eigensolver

fem = FEMmodel()
fem.CreateBlockMesh(size=[0.3, 0.1, 0.05], divisions=[3, 2, 1], elementType='Tet4')
quadraticPart = FEMmodel()
quadraticPart.CreateBlockMesh(size=[0.3, 0.1, 0.05], divisions=[3, 2, 1], elementType='Tet10', transformation=exu.HT(translation=[0.3, 0, 0]))
fem.Merge(quadraticPart, tolerance=1e-10)
nNodes = fem.NumberOfNodes()
edges = fem.ConvertToQuadraticElements()
direct = FEMmodel()
direct.CreateBlockMesh(size=[0.6, 0.1, 0.05], divisions=[6, 2, 1], elementType='Tet10')
Check(fem.CheckMesh() and fem.NumberOfNodes() == direct.NumberOfNodes(), 'Tet4 joined to Tet10: one mesh, the mid nodes of the common face shared')
Check(np.allclose(Frequencies(fem), Frequencies(direct), rtol=1e-7), 'Tet4 joined to Tet10 converted: the eigenfrequencies of the block of Tet10')
Check(len(fem.ConvertToQuadraticElements()) == 0, 'a quadratic mesh stays')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) the refusals: pyramids, which have no quadratic type, and ties
fem = FEMmodel()
fem.CreateBlockMesh(size=[0.3, 0.1, 0.05], divisions=[3, 2, 1], elementType='Pyramid5')
Check(Raises(lambda: fem.ConvertToQuadraticElements()), 'a mesh of pyramids is refused')
fem = FEMmodel()
fem.CreateBlockMesh(size=[0.3, 0.1, 0.05], divisions=[3, 2, 1], elementType='Hex8')
fem.ties.append({'slaveNodes': [0], 'masterNodes': [[1, 2, 3]], 'weights': [[1/3, 1/3, 1/3]]})
Check(Raises(lambda: fem.ConvertToQuadraticElements()), 'a mesh with ties is refused')

u = failed + 1e-3*frequencyRotor
exu.Print('femQuadraticElementsTest: failed checks =', failed)
exu.Print('solution of femQuadraticElementsTest=', u)
exu.sys['testResult'] = u
exu.sys['testTolerance'] = 1e-8 #the eigenvalues of the sparse eigensolver, whose BLAS kernels depend on the CPU
