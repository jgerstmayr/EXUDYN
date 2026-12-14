#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The integration rules of ObjectSolidElement: the default rule of each type (HEX20 the reduced rule
#           2 x 2 x 2 as C3D20R, the full rule of the others: HEX8 2 x 2 x 2, WEDGE6 3 x 2, WEDGE15 3 x 3, PYRAMID5
#           2 x 2 x 2 points), the full rule of every type with enforceFullIntegration=True (HEX20 3 x 3 x 3), and the
#           reduced rules by numberOfIntegrationPoints (HEX20 8, WEDGE6 2, WEDGE15 6): the number of points, the
#           zero-energy modes of the stiffness of a single affine element, of a row of HEX20 and of blocks of 2 x 2 x 2
#           cells, the table of each type in exudyn.cFEM.ElementTypeInfo against the nodes and the rules of the
#           elements, the default rule of HEX20 against numberOfIntegrationPoints=8, the warning of CreateSolidFEM about
#           HEX20 elements with a face neighbour in fewer than two directions (a single element, a straight or an
#           L-shaped row, a row on a block; none for a block or a plate, none with enforceFullIntegration) against the
#           zero-energy modes of the mesh, and the refusal of
#           enforceFullIntegration together with numberOfIntegrationPoints. The result is the number of failed checks
#           plus the first bending eigenfrequency of a clamped block of HEX20 with its default rule.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-09
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn.FEM import FEMmodel
import numpy as np

testIsActive = exu.sys.get('testIsActive', False) #run alone: the mode shapes of the zero-energy modes are drawn
warnings = exu.diagnostics.warnings

youngsModulus, poissonsRatio, density = 1000., 0.3, 100.

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidElementReducedIntegrationTest: FAILED: ' + message)
        failed += 1

#the natural coordinates of the nodes, in the node order of Abaqus
hexCorners = [np.array(c, dtype=float) for c in [(-1, -1, -1), (1, -1, -1), (1, 1, -1), (-1, 1, -1), (-1, -1, 1), (1, -1, 1), (1, 1, 1), (-1, 1, 1)]]
hexEdges = [(0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7)]
wedgeCorners = [np.array(c, dtype=float) for c in [(0, 0, -1), (1, 0, -1), (0, 1, -1), (0, 0, 1), (1, 0, 1), (0, 1, 1)]]
wedgeEdges = [(0, 1), (1, 2), (2, 0), (3, 4), (4, 5), (5, 3), (0, 3), (1, 4), (2, 5)]
naturalNodes = {'Hex8': hexCorners,
                'Hex20': hexCorners + [0.5*(hexCorners[a] + hexCorners[b]) for (a, b) in hexEdges],
                'Wedge6': wedgeCorners,
                'Wedge15': wedgeCorners + [0.5*(wedgeCorners[a] + wedgeCorners[b]) for (a, b) in wedgeEdges],
                'Pyramid5': hexCorners[:4] + [np.array([0., 0., 1.])]}
defaultPoints = {'Hex8': 8, 'Hex20': 8, 'Wedge6': 6, 'Wedge15': 9, 'Pyramid5': 8}
fullPoints = {'Hex8': 8, 'Hex20': 27, 'Wedge6': 6, 'Wedge15': 9, 'Pyramid5': 8}
reducedPoints = {'Hex20': 8, 'Wedge6': 2, 'Wedge15': 6}
#the zero-energy modes of a single element with the reduced rule: the six rigid body modes and the spurious modes
reducedZeroModes = {'Hex20': 6 + 6, 'Wedge6': 6 + 1, 'Wedge15': 6 + 3}

A = np.array([[0.6, 0.1, 0.05], [-0.05, 0.4, 0.1], [0.08, -0.03, 0.5]]) #an affine map of the natural coordinates

def SingleElement(mbs, elementType, **parameters):
    """one affine element of the type"""
    material = mbs.AddMaterial(MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio))
    nodes = [mbs.AddNode(NodePoint(referenceCoordinates=list(A @ c))) for c in naturalNodes[elementType]]
    return mbs.AddObject(ObjectSolidElement(nodeNumbers=nodes, materialNumber=material, linearKinematics=True,
                                            visualization={'color': graphics.color.lightgreen}, **parameters))

def BlockMesh(mbs, elementType, divisions, size, **parameters):
    """the block of FEMmodel.CreateBlockMesh; returns the reference positions and the nodes"""
    material = mbs.AddMaterial(MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio))
    fem = FEMmodel()
    fem.CreateBlockMesh(size=size, divisions=divisions, elementType=elementType)
    positions = fem.GetNodePositionsAsArray()
    nodes = [mbs.AddNode(NodePoint(referenceCoordinates=list(p))) for p in positions]
    for element in fem.elements[0][elementType]:
        mbs.AddObject(ObjectSolidElement(nodeNumbers=[nodes[n] for n in element], materialNumber=material, linearKinematics=True,
                                         visualization={'color': graphics.color.lightgreen}, **parameters))
    return (positions, nodes)

def Stiffness(mbs):
    mbs.Assemble()
    [M, K, D] = exu.solver.ComputeLinearizedSystem(mbs)
    return (M, K)

def ZeroModes(K):
    eigenvalues = np.linalg.eigvalsh(K)
    return int(np.sum(np.abs(eigenvalues) < 1e-9*np.max(np.abs(eigenvalues))))

def BlockZeroModes(elementType, divisions, **parameters):
    """the zero-energy modes of a block of CreateBlockMesh"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    BlockMesh(mbs, elementType, divisions, [1, 0.8, 0.6], **parameters)
    return ZeroModes(Stiffness(mbs)[1])

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the number of points and the zero-energy modes of a single affine element: the full rule of every type has only the
#six rigid body modes; the reduced rule has spurious modes as a single element, none in a block of 2 x 2 x 2 cells
modeShapes = [] #the systems with a spurious mode, drawn when run alone
for elementType in naturalNodes:
    rules = [('default', {}, defaultPoints[elementType]),
             ('enforceFullIntegration', {'enforceFullIntegration': True}, fullPoints[elementType])]
    if elementType in reducedPoints:
        rules += [('reduced', {'numberOfIntegrationPoints': reducedPoints[elementType]}, reducedPoints[elementType])]
    for (ruleName, parameters, expectedPoints) in rules:
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        oElement = SingleElement(mbs, elementType, **parameters)
        (M, K) = Stiffness(mbs)
        nPoints = mbs.GetObjectOutputIntegrationPoints(oElement, exu.OutputVariableType.StressLocal).shape[0]
        Check(nPoints == expectedPoints, elementType + ', ' + ruleName + ': ' + str(nPoints) + ' points')
        zeroModes = ZeroModes(K)
        reduced = elementType in reducedPoints and nPoints == reducedPoints[elementType]
        expectedModes = reducedZeroModes[elementType] if reduced else 6
        exu.Print(elementType + ', ' + ruleName + ':', nPoints, 'points,', zeroModes, 'zero-energy modes of a single element')
        Check(zeroModes == expectedModes, elementType + ', ' + ruleName + ': ' + str(zeroModes) + ' zero-energy modes')
        if ruleName == 'reduced': #a spurious mode: a zero-energy mode orthogonal to the rigid body modes
            (eigenvalues, eigenvectors) = np.linalg.eigh(K)
            X = np.array([A @ c for c in naturalNodes[elementType]])
            rigid = np.array([np.concatenate([np.eye(3)[k]]*len(X)) for k in range(3)]
                             + [np.cross(np.eye(3)[k], X).flatten() for k in range(3)]).T
            (Q, R) = np.linalg.qr(rigid)
            zeroSpace = eigenvectors[:, :zeroModes]
            (U, s, V) = np.linalg.svd(zeroSpace - Q @ (Q.T @ zeroSpace))
            modeShapes.append((SC, mbs, U[:, 0]))

            #a block of 2 x 2 x 2 cells has no spurious mode
            zeroModesBlock = BlockZeroModes(elementType, [2, 2, 2], **parameters)
            exu.Print(elementType + ', reduced rule:', zeroModesBlock, 'zero-energy modes of a block of 2 x 2 x 2 cells')
            Check(zeroModesBlock == 6, elementType + ', reduced rule, a block of 2 x 2 x 2 cells: ' + str(zeroModesBlock) + ' zero-energy modes')

#the table of each type in exudyn.cFEM.ElementTypeInfo: the nodes and the rules of the elements above
from exudyn.cFEM import ElementTypeInfo
for elementType in naturalNodes:
    info = ElementTypeInfo(len(naturalNodes[elementType]))
    Check(info['name'] == elementType and info['defaultPoints'] == defaultPoints[elementType]
          and info['fullPoints'] == fullPoints[elementType]
          and (elementType not in reducedPoints or reducedPoints[elementType] in info['pointCounts'])
          and np.max(np.abs(info['nodes'] - np.array(naturalNodes[elementType]))) == 0, 'ElementTypeInfo of ' + elementType)
Check([ElementTypeInfo(n)['defaultPoints'] for n in [4, 10]] == [1, 4], 'ElementTypeInfo of Tet4 and Tet10')

#the default rule of HEX20 is the rule of 8 points, to the bit
stiffness = []
for parameters in [{}, {'numberOfIntegrationPoints': 8}]:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    SingleElement(mbs, 'Hex20', **parameters)
    stiffness.append(Stiffness(mbs)[1])
Check(np.array_equal(stiffness[0], stiffness[1]), 'HEX20: the default rule and numberOfIntegrationPoints=8')

#HEX20 with its default rule: spurious modes in a row of cells (one cell in two directions), none with two cells in
#two directions; enforceFullIntegration removes them
zeroModesRow = [BlockZeroModes('Hex20', divisions) for divisions in [[3, 1, 1], [2, 2, 1], [5, 1, 2]]]
zeroModesRowFull = BlockZeroModes('Hex20', [3, 1, 1], enforceFullIntegration=True)
exu.Print('HEX20, default rule: zero-energy modes of the blocks of 3 x 1 x 1, 2 x 2 x 1 and 5 x 1 x 2 cells:', zeroModesRow,
          '; of 3 x 1 x 1 cells with enforceFullIntegration:', zeroModesRowFull)
Check(zeroModesRow[0] > 6 and zeroModesRow[1:] == [6, 6], 'HEX20, the zero-energy modes of the blocks: ' + str(zeroModesRow))
Check(zeroModesRowFull == 6, 'HEX20 with enforceFullIntegration, a row of cells: ' + str(zeroModesRowFull) + ' zero-energy modes')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the warning of CreateSolidFEM (here inside ComputeMassAndStiffnessMatrices) about the HEX20 elements with the default
#rule that have a neighbour across a face in fewer than two of their three directions; the zero-energy modes of the mesh
#show the spurious modes where it warns
def Hex20Mesh(blocks):
    """a mesh of HEX20 blocks of CreateBlockMesh with cells of size 0.5, [(divisions, offset in cells), ...], merged at
    their common faces"""
    fem = FEMmodel()
    for (k, (divisions, offset)) in enumerate(blocks):
        part = FEMmodel()
        part.CreateBlockMesh(size=[0.5*d for d in divisions], divisions=divisions, elementType='Hex20',
                             transformation=exu.HT(translation=[0.5*x for x in offset]))
        if k == 0:
            fem = part
        else:
            fem.Merge(part, tolerance=1e-10)
    return fem

warningEvent = 'FEM.hex20SpuriousModes'
suppressWarnings = exu.config.suppressWarnings #the warnings are expected; they are counted also when suppressed
exu.config.suppressWarnings = True
#per mesh: the blocks, the number of elements warned about, the number of elements, spurious modes with the default rule
meshes = {'a single element': ([([1, 1, 1], [0, 0, 0])], 1, 1, True),
          'a row of 3 cells': ([([3, 1, 1], [0, 0, 0])], 3, 3, True),
          'an L-shaped row': ([([3, 1, 1], [0, 0, 0]), ([1, 3, 1], [2, 1, 0])], 5, 6, True),
          'a row of 3 cells on a block of 2 x 2 x 2': ([([2, 2, 2], [0, 0, 0]), ([3, 1, 1], [2, 0, 0])], 3, 11, True),
          'a block of 2 x 2 x 3': ([([2, 2, 3], [0, 0, 0])], 0, 12, False),
          'a plate of 4 x 4 x 1': ([([4, 4, 1], [0, 0, 0])], 0, 16, False)}
materialBlock = MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio)
for (name, (blocks, nWarned, nElements, spurious)) in meshes.items():
    fem = Hex20Mesh(blocks)
    count = warnings.counts.get(warningEvent, 0)
    [M, K] = fem.ComputeMassAndStiffnessMatrices(materialBlock)
    warned = warnings.counts.get(warningEvent, 0) - count
    message = warnings.GetRecords()[-1]['message'] if warned else ''
    zeroModes = ZeroModes(K.toarray())
    exu.Print('HEX20, ' + name + ':', zeroModes, 'zero-energy modes,', warned, 'warning:', message[:30])
    Check(warned == (1 if nWarned else 0) and message.startswith(str(nWarned) + ' of the ' + str(nElements) + ' Hex20' if nWarned else ''),
          'HEX20, ' + name + ': the warning ' + str(warned) + ', ' + message)
    Check((zeroModes > 6) == spurious, 'HEX20, ' + name + ': ' + str(zeroModes) + ' zero-energy modes')
    if spurious: #no warning and no spurious modes with the full rule
        [M, K] = fem.ComputeMassAndStiffnessMatrices(materialBlock, enforceFullIntegration=True)
        Check(warnings.counts.get(warningEvent, 0) - count == 1 and ZeroModes(K.toarray()) == 6,
              'HEX20 with enforceFullIntegration, ' + name)
exu.config.suppressWarnings = suppressWarnings

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#refused at Assemble: enforceFullIntegration together with numberOfIntegrationPoints
printToConsole = exu.config.printToConsole #the error messages are expected
exu.config.printToConsole = False
for (elementType, parameters) in [('Hex20', {'enforceFullIntegration': True, 'numberOfIntegrationPoints': 27}),
                                  ('Wedge6', {'enforceFullIntegration': True, 'numberOfIntegrationPoints': 2})]:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    SingleElement(mbs, elementType, **parameters)
    refused = False
    try:
        mbs.Assemble()
    except exu.ExudynError as error:
        refused = 'enforceFullIntegration' in str(error) and 'numberOfIntegrationPoints' in str(error)
    Check(refused, elementType + ' with ' + str(parameters) + ' is refused')
exu.config.printToConsole = printToConsole

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the first bending eigenfrequency of the block [1 x 0.2 x 0.2] clamped at x = 0, linear kinematics, of HEX20 on
#10 x 2 x 2 cells: with the default rule (8 points) 0.10036, 0.12 percent below the full rule (0.10048 in
#solidElementHex20Test.py), towards the TET10 reference on 15 x 3 x 3 cells (0.1002)
SC = exu.SystemContainer()
mbs = SC.AddSystem()
(positions, nodes) = BlockMesh(mbs, 'Hex20', [10, 2, 2], [1, 0.2, 0.2])
settings = exu.SimulationSettings()
settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
mbs.Assemble()
[M, K, D] = exu.solver.ComputeLinearizedSystem(mbs, settings)
free = [mbs.GetNodeODE2Index(node) + k for (p, node) in zip(positions, nodes) if p[0] > 1e-12 for k in range(3)]
L = np.linalg.cholesky(M[np.ix_(free, free)])
Linv = np.linalg.inv(L)
eigenvalues = np.linalg.eigvalsh(Linv @ K[np.ix_(free, free)] @ Linv.T)
fHex20 = np.sqrt(eigenvalues[0])/(2*np.pi)
fHex20full = 0.1004801018923741 #the full rule, solidElementHex20Test.py
exu.Print('first bending eigenfrequency of HEX20 with the default rule:', fHex20, ', with the full rule', fHex20full)
Check(0.99*fHex20full < fHex20 < fHex20full, 'HEX20 with the default rule slightly softer than with the full rule: ' + str(fHex20/fHex20full))

if not testIsActive: #the first spurious mode of each reduced rule on the single element, scaled for the drawing
    for (SC, mbs, mode) in modeShapes:
        mbs.systemData.SetODE2Coordinates(list(0.2*mode/np.max(np.abs(mode))), configuration=exu.ConfigurationType.Visualization)
        SC.renderer.Start()
        SC.renderer.DoIdleTasks()
        SC.renderer.Stop()

exu.Print('failed checks:', failed)
u = failed + fHex20
exu.Print('solution of solidElementReducedIntegrationTest=', u)
exu.sys['testResult'] = u
