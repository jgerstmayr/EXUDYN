#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The text export of an Ansys mesh read by FEMmodel.ReadNodalCoordinatesFromAnsys and ReadElementsFromAnsys
#           (decimal commas, a header line, the Ansys node numbers): the mesh of Hex8 elements of the two-disk rotor of
#           Holzinger et al. (2026), testData/ansys/asmeTwoDiskRotorNodes.txt and asmeTwoDiskRotorElements.txt from
#           the original data of the paper; a steel shaft with a steel and an aluminum disk, the aluminum elements
#           found by their centers. Checked are the nodes, the elements, the mass and the free-free eigenfrequencies of
#           Exudyn's own Hex8 matrices with the materials of the paper. The mass equals that of the Ansys mass matrix
#           of the paper, 0.107667 kg; the Ansys matrices give 866.9, 866.9, 1841.7, 2312.0 Hz with Young's modulus
#           scaled by the paper so that the first bending mode is at 866.9 Hz (computed with a newer Exudyn on the
#           original files). A second export of two Hex8 elements, gapNumbersNodes.txt and gapNumbersElements.txt, has
#           node numbers with gaps and in no order: its elements must connect to the nodes of their numbers, as the rows of
#           the matrices of gapNumbersDOFmapping.txt (ReadMatrixDOFmappingVectorFromAnsysTxt). The result
#           is the sum of the first four eigenfrequencies in kHz and the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-12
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
        exu.Print('ansysTextMeshRotorTest: FAILED: ' + message)
        failed += 1

folder = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'testData', 'ansys')
fem = FEMmodel()
fem.ReadNodalCoordinatesFromAnsys(os.path.join(folder, 'asmeTwoDiskRotorNodes.txt'))
fem.ReadElementsFromAnsys(os.path.join(folder, 'asmeTwoDiskRotorElements.txt'))
positions = fem.GetNodePositionsAsArray()
elements = fem.GetSolidElements()
Check(fem.NumberOfNodes() == 1620, 'the number of nodes')
Check(elements.shape == (958, 8), 'the Hex8 elements')
Check(np.max(np.abs(np.min(positions, axis=0) - [-0.02, -0.02, -0.1])) < 1e-12
      and np.max(np.abs(np.max(positions, axis=0) - [0.02, 0.02, 0.1])) < 1e-12, 'the bounding box')

#the aluminum disk from z = 0.072 to 0.076 outside the shaft of radius 0.004, the rest steel
centers = np.mean(positions[elements], axis=1)
aluminum = (centers[:, 2] > 0.072) & (centers[:, 2] < 0.076) & (np.linalg.norm(centers[:, 0:2], axis=1) > 0.004)
fem.AddElementSet('aluminum', np.nonzero(aluminum)[0])
fem.AddElementSet('steel', np.nonzero(~aluminum)[0])
fem.SetMaterial(MaterialSolidBasic(density=2700., youngsModulus=7.2e10, poissonsRatio=0.3), 'aluminum')
fem.SetMaterial(MaterialSolidBasic(density=7850., youngsModulus=2.1e11, poissonsRatio=0.3), 'steel')
fem.ComputeMassAndStiffnessMatrices()
mass = np.sum(fem.GetMassMatrix())/3
Check(abs(mass - 0.107667) < 1e-6, 'the mass')

fem.ComputeEigenmodes(4, excludeRigidBodyModes=6)
frequencies = fem.GetEigenFrequenciesHz()
exu.Print('ansysTextMeshRotorTest: mass', mass, 'kg, free-free eigenfrequencies', frequencies, 'Hz')
Check(abs(frequencies[0] - 866.9) < 0.01*866.9 and abs(frequencies[1] - frequencies[0]) < 0.1, 'the first bending mode')
Check(abs(frequencies[2] - 1841.7) < 0.03*1841.7, 'the torsion mode')

if not testIsActive: #the mesh of the rotor as a linear body, the steel and the aluminum disk in the colors of their materials
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    fem.CreateLinearFEMObjectGenericODE2(mbs)
    mbs.Assemble()
    SC.visualizationSettings.nodes.show = False
    SC.visualizationSettings.view0.scene.showMeshEdges = True
    SC.renderer.Start()
    SC.renderer.DoIdleTasks()
    SC.renderer.Stop()

#a node export with gaps in the node numbers, in no order: the elements connect to the nodes of their numbers
corners = np.array([[0,0,0], [1,0,0], [1,1,0], [0,1,0], [0,0,1], [1,0,1], [1,1,1], [0,1,1]], dtype=float) #Hex8 order
gapMesh = FEMmodel()
gapMesh.ReadNodalCoordinatesFromAnsys(os.path.join(folder, 'gapNumbersNodes.txt'))
gapMesh.ReadElementsFromAnsys(os.path.join(folder, 'gapNumbersElements.txt'))
gapPositions = gapMesh.GetNodePositionsAsArray()
gapElements = gapMesh.GetSolidElements()
Check(gapElements.shape == (2, 8) and np.max(np.abs(gapPositions[gapElements[0]] - corners)) < 1e-14
      and np.max(np.abs(gapPositions[gapElements[1]] - corners - [1,0,0])) < 1e-14, 'the elements of a node export with gaps')
gapMesh.SetMaterial(MaterialSolidBasic(density=1., youngsModulus=1e3, poissonsRatio=0.3))
gapMesh.ComputeMassAndStiffnessMatrices()
Check(abs(np.sum(gapMesh.GetMassMatrix())/3 - 2.) < 1e-12, 'the mass of the mesh with gaps')

from exudyn.FEM import ReadElementsFromAnsysTxt
numbers = [int(label) for label in gapMesh.metaData['nodeLabels']]
Check(numbers == sorted(numbers) and len(numbers) == 12, 'the node numbers of the nodes')
gapDict = ReadElementsFromAnsysTxt(os.path.join(folder, 'gapNumbersElements.txt'), nodeNumbers=numbers)
Check(np.array_equal(gapDict['Hex8'], gapElements), 'ReadElementsFromAnsysTxt with nodeNumbers')
try:
    ReadElementsFromAnsysTxt(os.path.join(folder, 'gapNumbersElements.txt'), nodeNumbers=numbers[1:])
    Check(False, 'a node number not among nodeNumbers is refused')
except ValueError:
    pass

#the rows of the matrices exported from Ansys map to the coordinates of the nodes of their numbers
from exudyn.FEM import ReadMatrixDOFmappingVectorFromAnsysTxt
mappingFile = os.path.join(folder, 'gapNumbersDOFmapping.txt')
mapping = ReadMatrixDOFmappingVectorFromAnsysTxt(mappingFile, nodeNumbers=numbers)
mappedNodes = [numbers.index(number) for number in [44, 7, 30, 12, 60, 8, 40, 15, 55, 31, 42, 41]] #the numbers of the file
Check(list(mapping) == [3*node + i for node in mappedNodes for i in range(3)], 'the matrix rows of a node export with gaps')
try:
    ReadMatrixDOFmappingVectorFromAnsysTxt(mappingFile, nodeNumbers=numbers[1:])
    Check(False, 'a node number of the mapping not among nodeNumbers is refused')
except ValueError:
    pass

result = failed + np.sum(frequencies)/1000
exu.Print('solution of ansysTextMeshRotorTest=', result)
exu.sys['testResult'] = result
exu.sys['testTolerance'] = 1e-7 #the eigenfrequencies of scipy (ARPACK), which differ on arm64 beyond 3e-11
