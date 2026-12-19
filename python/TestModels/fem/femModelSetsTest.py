#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The data of a FEMmodel: named node, element and surface sets (AddNodeSet, AddElementSet, AddSurfaceSet,
#           GetNodeSet, GetElementSet, GetSurfaceSet, CombineSets with union, intersection and difference), saved and
#           loaded in the NPZ, PKL and HDF5 files; the material per element set (SetMaterial, GetMaterial), used by
#           ComputeMassAndStiffnessMatrices and CreateSolidFEM without a material; one 'Position' node list checked
#           at loading; the vectorized node selection against the test of single nodes; the markers of CreateFFRFReducedOrderObject for the boundary node sets only,
#           its body the same as of ObjectFFRFreducedOrderInterface.AddObjectFFRFreducedOrder;
#           CMSObjectComputeNorm of an ObjectSolidFEM. A block of two materials, clamped at x = 0, sags under gravity.
#           The result is the sum of the first eigenfrequencies (kHz), the largest displacement (mm), the largest
#           von Mises stress (MPa) and the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-07
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.FEM import FEMmodel, HCBstaticModeSelection, CMSObjectComputeNorm, ObjectFFRFreducedOrderInterface
from exudyn.FEM.nonlinear import CreateSolidFEM
from exudyn.basicUtilities import OutputFilePath
import numpy as np
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('femModelSetsTest: FAILED: ' + message)
        failed += 1

def Raises(function):
    """True if function raises a ValueError"""
    try:
        function()
    except ValueError:
        return True
    return False

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the mesh: a block of 1 x 0.2 x 0.2 with 8 x 2 x 2 cells of six TET4
(L, h) = (1., 0.2)
fem = FEMmodel()
fem.CreateBlockMesh(size=[L, h, h], divisions=[8, 2, 2], elementType='Tet4', transformation=exu.HT(translation=[0, -h/2, -h/2]))
nElements = len(fem.GetSolidElements())

#node sets: the end faces as boundary sets with weights, the lower edge of the left face by set operations
left = fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])
right = fem.GetNodesInPlane([L, 0, 0], [1, 0, 0])
fem.AddNodeSet('left', left, fem.GetNodeWeightsFromSurfaceAreas(left), boundary=True)
fem.AddNodeSet('right', right[::-1], fem.GetNodeWeightsFromSurfaceAreas(right)[::-1], boundary=True) #sorted with the weights
fem.AddNodeSet('bottom', fem.GetNodesInPlane([0, 0, -h/2], [0, 0, 1]))
edge = fem.CombineSets('leftBottomEdge', ['left', 'bottom'], operation='intersection')
Check(len(edge) == 3 and np.all(fem.GetNodePositionsAsArray()[edge][:, [0, 2]] == [0, -h/2]), 'the intersection of two node sets')
Check(len(fem.CombineSets('leftWithoutEdge', ['left', 'leftBottomEdge'], operation='difference')) == len(left) - 3, 'the difference')
Check(len(fem.CombineSets('ends', ['left', 'right'])) == len(left) + len(right), 'the union')
Check(list(fem.GetNodeSet('right')) == sorted(right), 'GetNodeSet sorted')
weightsRight = dict(zip(right, fem.GetNodeWeightsFromSurfaceAreas(right)))
Check(np.allclose(fem.nodeSets[1]['NodeWeights'], [weightsRight[n] for n in sorted(right)]), 'the weights follow the sorted nodes')

#element sets: the two halves of the block, the second by the difference to all elements
centers = np.mean(fem.GetNodePositionsAsArray()[fem.GetSolidElements()], axis=1)
fem.AddElementSet('all', range(nElements))
fem.AddElementSet('steel', np.nonzero(centers[:, 0] < L/2)[0])
fem.CombineSets('aluminium', ['all', 'steel'], operation='difference', kind='element')
Check(len(fem.GetElementSet('steel')) + len(fem.GetElementSet('aluminium')) == nElements, 'the element sets of the halves')

#surface sets: the faces of the right end and of the bottom, as [element, face]
fem.AddSurfaceSet('rightFace', fem.GetSolidElementFaces(right))
fem.AddSurfaceSet('bottomFace', fem.GetSolidElementFaces(fem.GetNodeSet('bottom')))
Check(len(fem.GetSurfaceSet('rightFace')) == 2*2*2, 'the faces of the right end')
Check(len(fem.CombineSets('rightAndBottom', ['rightFace', 'bottomFace'], kind='surface'))
      == len(fem.GetSurfaceSet('rightFace')) + len(fem.GetSurfaceSet('bottomFace')), 'the union of surface sets')

#the errors
Check(Raises(lambda: fem.AddNodeSet('left', [0])), 'a name used twice')
Check(Raises(lambda: fem.GetElementSet('left')), 'an unknown name')
Check(Raises(lambda: fem.CombineSets('x', ['left'], operation='xor')), 'an unknown operation')
Check(Raises(lambda: fem.AddNodeSet('noWeights', [0, 1], boundary=True)), 'a boundary set without weights')
Check(Raises(lambda: fem.GetMaterial()), 'no material stored')

#the node selection, computed for all nodes at once, selects the nodes of the test of each single node
X = fem.GetNodePositionsAsArray()
def Select(test):
    return [i for (i, p) in enumerate(X) if test(p)]
axis = np.array([1., 0, 0])
def OnCylinder(p, radius, tolerance):
    s = axis @ (p - 0)
    return -tolerance <= s <= L + tolerance and abs(cMath.norm(p - s*axis) - radius) <= tolerance
Check(fem.GetNodesInPlane([0.5, 0, 0], [0.6, 0.8, 0], tolerance=0.02)
      == Select(lambda p: abs(np.dot(p - [0.5, 0, 0], [0.6, 0.8, 0])) <= 0.02), 'GetNodesInPlane')
Check(fem.GetNodesInBox([0.2, -0.1, -0.05], [0.6, 0.1, 0.05])
      == Select(lambda p: np.all(p >= [0.2, -0.1, -0.05]) and np.all(p <= [0.6, 0.1, 0.05])), 'GetNodesInBox')
Check(fem.GetNodesOnCylinder([0, 0, 0], [L, 0, 0], 0.1, tolerance=0.02) == Select(lambda p: OnCylinder(p, 0.1, 0.02)),
      'GetNodesOnCylinder')
Check(fem.GetNodesOnLine([0, 0, 0], [L, 0, 0], tolerance=0.12) == Select(lambda p: OnCylinder(p, 0, 0.12)),
      'GetNodesOnLine with its tolerance')
Check(fem.GetNodeAtPoint(X[17] + 1e-7) == 17 and fem.GetNodeAtPoint([5, 5, 5], raiseException=False) == -1, 'GetNodeAtPoint')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the materials per element set: the matrices without a material argument are those of the explicit materials
steel = MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3)
aluminium = MaterialSolidBasic(density=2700, youngsModulus=7e10, poissonsRatio=0.33)
[M1, K1] = fem.ComputeMassAndStiffnessMatrices({'steel': steel, 'aluminium': aluminium})
Check(fem.GetMaterial('steel')['density'] == 7850 and fem.GetMaterial(2)['density'] == 2700, 'the materials stored by the matrices')
Check(Raises(lambda: fem.GetMaterial()), 'no material of the whole mesh')
fem.metaData['materials'] = []
fem.SetMaterial(aluminium, 'aluminium')
fem.SetMaterial(steel, elementSet='steel')
[M2, K2] = fem.ComputeMassAndStiffnessMatrices()
Check(abs(M1 - M2).max() <= 1e-12*abs(M1).max() and abs(K1 - K2).max() <= 1e-12*abs(K1).max(), 'the matrices of the stored materials')
mass = M2.sum()/3
Check(abs(mass - (7850 + 2700)*L/2*h*h) < 1e-9*mass, 'the mass of the two materials: ' + str(mass))

fem.ComputeEigenmodesWithBoundaryNodes(left, 4, useSparseSolver=False)
frequencies = fem.GetEigenFrequenciesHz()[:4]
exu.Print('femModelSetsTest: eigenfrequencies (Hz):', np.round(frequencies, 3))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the sets and the materials in the files; a file with other node lists is refused
for ending in ['.npz', '.pkl', '.hdf5']:
    fileName = OutputFilePath('solution/testFEM', 'femModelSetsTest' + ending)
    fem.SaveToFile(fileName)
    loaded = FEMmodel()
    loaded.LoadFromFile(fileName)
    Check(np.all(loaded.GetSurfaceSet('rightAndBottom') == fem.GetSurfaceSet('rightAndBottom'))
          and list(loaded.GetElementSet('aluminium')) == list(fem.GetElementSet('aluminium'))
          and np.allclose(loaded.nodeSets[1]['NodeWeights'], fem.nodeSets[1]['NodeWeights']), 'the sets in ' + ending)
    Check(loaded.GetMaterial('aluminium')['youngsModulus'] == 7e10 and loaded.metaData['units'] == 'SI', 'the materials in ' + ending)
Check(Raises(lambda: FEMmodel().SetWithDictionary({'nodes': {'Position2D': np.zeros((3, 2))}}, warn=False)),
      'nodes other than one Position list')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#CreateFFRFReducedOrderObject: one marker per boundary node set, named after it, beside the other sets
fem.ComputeHurtyCraigBamptonModes([fem.GetInterface(left), fem.GetInterface(right)], 2, computationMode=HCBstaticModeSelection.RBE2)
SC = exu.SystemContainer()
mbs = SC.AddSystem()
body = mbs.CreateFFRFReducedOrderObject(name='block', femInterface=fem)
Check(sorted(k for k in body if k != 'FFRFReducedOrderObjectDict') == ['block:left', 'block:right'], 'two markers of the boundary sets')
Check(list(mbs.GetMarker(body['block:left'])['meshNodeNumbers']) == sorted(left), 'the marker of the set left')
mbs2 = exu.SystemContainer().AddSystem()
items = ObjectFFRFreducedOrderInterface(fem).AddObjectFFRFreducedOrder(mbs2, name='block', color=exu.graphics.color.defaultFFRF)
(object1, object2) = (mbs.GetObject(body['FFRFReducedOrderObjectDict']['oFFRFreducedOrder']), mbs2.GetObject(items['oFFRFreducedOrder']))
Check(object1.keys() == object2.keys() and all(np.array_equal(np.asarray(object1[key], dtype=object), np.asarray(object2[key], dtype=object))
                                               for key in object1 if key not in ('stiffnessMatrixReduced', 'massMatrixReduced', 'dampingMatrixReduced')),
      'the body of CreateFFRFReducedOrderObject is that of AddObjectFFRFreducedOrder')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the two materials as ObjectSolidFEM on shared nodes, clamped at x = 0, under gravity; CMSObjectComputeNorm
SC = exu.SystemContainer()
mbs = SC.AddSystem()
[oSteel, nodes] = CreateSolidFEM(mbs, fem, elementSet='steel', linearKinematics=True)
[oAluminium, nodes] = CreateSolidFEM(mbs, fem, elementSet='aluminium', nodeNumbers=nodes, linearKinematics=True)
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
for n in left:
    for i in range(3):
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[n], coordinate=i))]))
for o in [oSteel, oAluminium]:
    mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=o)), loadVector=[0, 0, -9.81]))
mbs.Assemble()
simulationSettings = exu.SimulationSettings()
simulationSettings.solution.file.write = False
mbs.SolveStatic(simulationSettings)

if not testIsActive: #the block of steel and aluminium sagging, its deflection scaled, the contour of the deflection
    SC.visualizationSettings.nodes.show = False
    SC.visualizationSettings.view0.scene.showMeshEdges = True
    SC.visualizationSettings.bodies.deformationScaleFactor = 1e4
    SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.Displacement
    SC.visualizationSettings.contour.outputVariableComponent = 2
    SC.renderer.Start()
    SC.renderer.DoIdleTasks()
    SC.renderer.Stop()

displacement = CMSObjectComputeNorm(mbs, oAluminium, exu.OutputVariableType.Displacement, norm='maxNorm')
mises = max(CMSObjectComputeNorm(mbs, o, exu.OutputVariableType.StressLocal, norm='Mises') for o in [oSteel, oAluminium])
tip = mbs.GetNodeOutput(nodes[fem.GetNodeAtPoint([L, 0, -h/2])], exu.OutputVariableType.Displacement)
Check(abs(displacement - cMath.norm(tip)) < 0.05*displacement, 'the largest displacement at the tip')
exu.Print('femModelSetsTest: largest displacement (mm):', displacement*1e3, ', von Mises (MPa):', mises*1e-6,
          ', failed checks:', failed)

u = np.sum(frequencies)*1e-3 + displacement*1e3 + mises*1e-6 + failed
exu.Print('solution of femModelSetsTest=', u)
exu.sys['testResult'] = u
