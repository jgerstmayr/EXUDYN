#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  FEMmodel.ExportToAbaqusInputFile, read back by ImportFromAbaqusInputFile: (1) the block of two materials of
#           testData/abaqus/blockMaterialsC3D4.inp with a node set, a surface set and the steps of the
#           eigenfrequencies and the matrices gives the same nodes, elements, sets and materials, and the same
#           eigenfrequencies; (2) an L profile extruded into each element type (Tet4, Tet10, Hex8, Hex20, Wedge6,
#           Wedge15, Pyramid5) gives the same nodes, elements and node sets, Hex20 with rows over two lines.
#           The result is the sum of the first four elastic eigenfrequencies (in kHz) of (1) and the number of failed
#           checks.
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
from exudyn.FEM import FEMmodel, QuadMeshAxisAlignedPolygon
import numpy as np
import os

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('abaqusExportTest: FAILED: ' + message)
        failed += 1

folder = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'testData', 'abaqus')
fileName = OutputFilePath('solution/testFEM/abaqusExportTest.inp')

def Frequencies(fem):
    """the first four elastic eigenfrequencies in kHz of the materials stored in fem"""
    fem.ComputeMassAndStiffnessMatrices()
    fem.ComputeEigenmodes(nEigenModes=4, excludeRigidBodyModes=6, useSparseSolver=False)
    return np.array(fem.GetEigenFrequenciesHz())/1000

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the block of two materials, with a node set and a surface set
fem = FEMmodel()
fem.ImportFromAbaqusInputFile(os.path.join(folder, 'blockMaterialsC3D4.inp'))
tip = fem.GetNodesInPlane([2, 0, 0], [1, 0, 0])
fem.AddNodeSet('tip', tip)
fem.AddSurfaceSet('tipFaces', fem.GetSolidElementFaces(tip))
fem.ExportToAbaqusInputFile(fileName, partName='block', numberOfFrequencies=10, matrixOutput=True)
fem2 = FEMmodel()
fem2.ImportFromAbaqusInputFile(fileName, name='block')
Check(np.array_equal(fem2.nodes['Position'], fem.nodes['Position']) and np.array_equal(fem2.GetSolidElements(), fem.GetSolidElements()),
      'the nodes and the elements')
Check([entry['Name'] for entry in fem2.nodeSets] == ['tip'] and np.array_equal(fem2.GetNodeSet('tip'), np.sort(tip)), 'the node set')
Check([entry['Name'] for entry in fem2.elementSets] == ['steelCell', '_aluCell']
      and all(np.array_equal(fem2.GetElementSet(s), fem.GetElementSet(s)) for s in ['steelCell', '_aluCell']), 'the element sets')
Check(np.array_equal(fem2.GetSurfaceSet('tipFaces'), fem.GetSurfaceSet('tipFaces')), 'the surface set')
Check([(entry['elementSet'], entry['material']) for entry in fem2.metaData['materials']]
      == [(entry['elementSet'], entry['material']) for entry in fem.metaData['materials']], 'the materials per element set')
with open(fileName) as file:
    text = file.read()
Check('*Frequency, eigensolver=Lanczos\n10,' in text and 'format=MATRIX INPUT' in text, 'the steps')
f = Frequencies(fem)
f2 = Frequencies(fem2)
Check(np.max(np.abs(f2 - f)) == 0, 'the eigenfrequencies of the exported mesh')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) an L profile extruded into each element type
for elementType in ['Tet4', 'Tet10', 'Hex8', 'Hex20', 'Wedge6', 'Wedge15', 'Pyramid5']:
    quadratic = elementType in ['Tet10', 'Hex20', 'Wedge15']
    profile = QuadMeshAxisAlignedPolygon([[0, 0], [0.3, 0], [0.3, 0.1], [0.1, 0.1], [0.1, 0.2], [0, 0.2]], elementSize=0.1,
                                         quadratic=quadratic)
    fem = FEMmodel()
    fem.CreateExtrudedMesh(profile, layers=2, height=0.4, elementType=elementType)
    fem.ExportToAbaqusInputFile(fileName)
    fem2 = FEMmodel()
    fem2.ImportFromAbaqusInputFile(fileName)
    Check(np.array_equal(fem2.nodes['Position'], fem.nodes['Position'])
          and [list(block.keys())[1] for block in fem2.elements] == [elementType]
          and np.array_equal(fem2.elements[0][elementType], fem.elements[0][elementType]), elementType + ': the nodes and the elements')
    Check([entry['Name'] for entry in fem2.nodeSets] == [entry['Name'] for entry in fem.nodeSets]
          and all(np.array_equal(fem2.GetNodeSet(entry['Name']), fem.GetNodeSet(entry['Name'])) for entry in fem.nodeSets),
          elementType + ': the node sets')
    Check([entry['Name'] for entry in fem2.surfaceSets] == [entry['Name'] for entry in fem.surfaceSets]
          and all(np.array_equal(np.unique(fem2.GetSurfaceSet(entry['Name']), axis=0), np.unique(fem.GetSurfaceSet(entry['Name']), axis=0))
                  for entry in fem.surfaceSets), elementType + ': the surface sets')

u = np.sum(f) + failed
exu.Print('solution of abaqusExportTest=', u)
exu.sys['testResult'] = u
