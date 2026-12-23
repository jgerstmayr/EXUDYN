#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  FEMmodel.CheckMesh on meshes broken on purpose: (1) the block meshes of CreateBlockMesh of all seven element
#           types pass; (2) one element of each type inverted by renumbering its nodes, a Tet10 with a mid node moved
#           beyond the opposite edge; (3) degenerate elements, a Hex8 with a repeated node and a flat Tet4; (4) an
#           unused node; (5) two parts merged without a tolerance: the duplicate nodes and two connected components,
#           one after MergeCoincidentNodes, one component with the ties of TieSurfaces; (6) a mesh of Hex8, Wedge6 and
#           Pyramid5 with an inverted pyramid, its element number of the mesh; (7) a mesh without elements is refused.
#           The result is the number of failed checks plus the sum of the smallest scaled Jacobians of the seven
#           block meshes.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-09
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.FEM import FEMmodel
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('femCheckMeshTest: FAILED: ' + message)
        failed += 1

elementTypes = ['Tet4', 'Tet10', 'Hex8', 'Hex20', 'Wedge6', 'Wedge15', 'Pyramid5']
def Block(elementType, size=(2, 1, 1), divisions=(2, 1, 1), x0=0.):
    fem = FEMmodel()
    fem.CreateBlockMesh(size=size, divisions=divisions, elementType=elementType, transformation=exu.HT(translation=[x0, 0, 0]))
    return fem

def Elements(fem):
    """the element array of a mesh of one type, which the checks below change in place"""
    return fem.elements[0][list(fem.elements[0].keys() - {'Name'})[0]]

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the block meshes pass
sumMinScaled = 0.
for elementType in elementTypes:
    details = Block(elementType).CheckMesh(returnDetails=True)
    sumMinScaled += np.min(details['minScaledJacobian'])
    Check(details['passed'] and details['numberOfComponents'] == 1, 'the block mesh of ' + elementType)
exu.Print('femCheckMeshTest: the sum of the smallest scaled Jacobians of the block meshes:', sumMinScaled)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) inverted elements: each type mirrored by its node order, the nodes of one face exchanged with those opposite
mirrored = {'Tet4': [0, 2, 1, 3], 'Tet10': [0, 2, 1, 3, 6, 5, 4, 7, 9, 8],
            'Hex8': [4, 5, 6, 7, 0, 1, 2, 3],
            'Hex20': [4, 5, 6, 7, 0, 1, 2, 3, 12, 13, 14, 15, 8, 9, 10, 11, 16, 17, 18, 19],
            'Wedge6': [3, 4, 5, 0, 1, 2], 'Wedge15': [3, 4, 5, 0, 1, 2, 9, 10, 11, 6, 7, 8, 12, 13, 14],
            'Pyramid5': [0, 3, 2, 1, 4]}
for elementType in elementTypes:
    fem = Block(elementType)
    elements = Elements(fem)
    elements[1] = elements[1][mirrored[elementType]]
    details = fem.CheckMesh(returnDetails=True)
    Check(not details['passed'] and list(details['invertedElements']) == [1] and len(details['degenerateElements']) == 0
          and details['minScaledJacobian'][1] < -0.1, 'the inverted ' + elementType + ': ' + str(details['invertedElements']))

#a Tet10 whose mid node of the edge 0-1 lies beyond the opposite edge: det J < 0 at the corners 0 and 1 only
fem = Block('Tet10', divisions=(1, 1, 1))
elements = Elements(fem)
positions = fem.nodes['Position']
(a, b) = (positions[elements[0, 0]], positions[elements[0, 1]])
positions[elements[0, 4]] = 0.5*(a + b) + 1.2*(positions[elements[0, 2]] - 0.5*(a + b)) #beyond corner 2
details = fem.CheckMesh(returnDetails=True)
Check(0 in details['invertedElements'], 'the Tet10 with a mid node beyond the opposite edge: ' + str(details['invertedElements']))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) degenerate elements: a Hex8 with its node 1 replaced by node 0 (an edge collapsed), a Tet4 with its corners in a plane
fem = Block('Hex8')
elements = Elements(fem)
elements[0, 1] = elements[0, 0]
details = fem.CheckMesh(returnDetails=True)
Check(list(details['degenerateElements']) == [0] and len(details['invertedElements']) == 0 and not details['passed'],
      'the Hex8 with a repeated node: ' + str(details['degenerateElements']))

fem = FEMmodel()
fem.nodes['Position'] = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1], [1, 1, 0]], dtype=float)
fem.elements = [{'Name': 'flat', 'Tet4': np.array([[0, 1, 2, 3], [0, 1, 4, 2]])}] #the second in the plane z = 0
details = fem.CheckMesh(returnDetails=True)
Check(list(details['degenerateElements']) == [1] and details['numberOfComponents'] == 1,
      'the flat Tet4: ' + str(details['degenerateElements']))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) an unused node
fem = Block('Wedge15')
fem.nodes['Position'] = np.vstack([fem.nodes['Position'], [[5., 5., 5.]]])
details = fem.CheckMesh(returnDetails=True)
Check(list(details['unusedNodes']) == [fem.NumberOfNodes() - 1] and not details['passed'], 'the unused node')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(5) two blocks of 1 x 1 x 1 merged without a tolerance: the 4 nodes of the common face twice, two parts
fem = Block('Tet4', size=(1, 1, 1), divisions=(1, 1, 1))
fem.Merge(Block('Tet4', size=(1, 1, 1), divisions=(1, 1, 1), x0=1.))
details = fem.CheckMesh(returnDetails=True, verbose=not testIsActive)
Check(len(details['duplicateNodes']) == 4 and details['numberOfComponents'] == 2
      and list(details['elementComponents']) == [0]*6 + [1]*6, 'the duplicate nodes and the two components')
fem.MergeCoincidentNodes(1e-8)
Check(fem.CheckMesh(), 'the merged mesh passes')

#a coarse and a fine block tied at x = 1: one component through the tie
fem = Block('Tet4', size=(1, 1, 1), divisions=(1, 1, 1))
fem.Merge(Block('Tet4', size=(1, 1, 1), divisions=(2, 2, 2), x0=1.))
nodesFace = fem.GetNodesInPlane([1, 0, 0], [1, 0, 0])
faces = fem.GetSolidElementFaces(nodesFace)
fem.AddSurfaceSet('coarse', faces[faces[:, 0] < 6])
fem.AddSurfaceSet('fine', faces[faces[:, 0] >= 6])
Check(fem.CheckMesh(returnDetails=True)['numberOfComponents'] == 2, 'two components before the tie')
fem.TieSurfaces('fine', 'coarse')
details = fem.CheckMesh(returnDetails=True)
Check(details['numberOfComponents'] == 1 and len(details['duplicateNodes']) == 4, 'one component with the tie')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(6) a mesh of Hex8, Wedge6 and Pyramid5 (8 + 16 + 48 elements in this order) with the pyramid 30 inverted
fem = Block('Hex8', size=(0.5, 0.2, 0.2), divisions=(2, 2, 2))
for (k, elementType) in enumerate(['Wedge6', 'Pyramid5']):
    fem.Merge(Block(elementType, size=(0.5, 0.2, 0.2), divisions=(2, 2, 2), x0=0.5*(k + 1)), tolerance=1e-10)
Check(fem.CheckMesh(), 'the mesh of three types passes')
pyramids = fem.elements[2]['Pyramid5']
pyramids[6] = pyramids[6][mirrored['Pyramid5']]
details = fem.CheckMesh(returnDetails=True)
Check(list(details['invertedElements']) == [8 + 16 + 6] and not details['passed'],
      'the inverted pyramid in the mesh of three types: ' + str(details['invertedElements']))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(7) a mesh without elements is refused
fem = FEMmodel()
fem.nodes['Position'] = np.zeros((2, 3))
try:
    fem.CheckMesh()
    Check(False, 'a mesh without elements')
except ValueError as error:
    Check('no solid elements' in str(error), 'the message: ' + str(error))

u = failed + sumMinScaled
exu.Print('solution of femCheckMeshTest=', u)
exu.sys['testResult'] = u
