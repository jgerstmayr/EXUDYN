#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The integration rules of ObjectSolidElement: the default rule of each type, the full one (HEX8 2 x 2 x 2,
#           HEX20 3 x 3 x 3, WEDGE6 3 x 2, WEDGE15 3 x 3, PYRAMID5 2 x 2 x 2 points), and with reducedIntegration=True
#           the reduced rule (HEX20 2 x 2 x 2 as C3D20R, WEDGE6 1 x 2, WEDGE15 3 x 2): the number of points, the
#           zero-energy modes of the stiffness of a single affine element and of a block of 2 x 2 x 2 cells, the
#           reduced rule against the same rule chosen by numberOfIntegrationPoints, and the refusal of reducedIntegration
#           for HEX8 and PYRAMID5, which have no reduced rule, and together with numberOfIntegrationPoints. The result is
#           the number of failed checks plus the first bending eigenfrequency of a clamped block of HEX20 with the
#           reduced rule.
#
# Author:   Johannes Gerstmayr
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
defaultPoints = {'Hex8': 8, 'Hex20': 27, 'Wedge6': 6, 'Wedge15': 9, 'Pyramid5': 8}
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

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the number of points and the zero-energy modes of a single affine element: the default rule of every type has only
#the six rigid body modes; the reduced rule has spurious modes as a single element, none in a block of 2 x 2 x 2 cells
modeShapes = [] #the systems with a spurious mode, drawn when run alone
for elementType in naturalNodes:
    for reduced in ([False, True] if elementType in reducedPoints else [False]):
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        oElement = SingleElement(mbs, elementType, reducedIntegration=reduced)
        (M, K) = Stiffness(mbs)
        nPoints = mbs.GetObjectOutputIntegrationPoints(oElement, exu.OutputVariableType.StressLocal).shape[0]
        expectedPoints = reducedPoints[elementType] if reduced else defaultPoints[elementType]
        Check(nPoints == expectedPoints, elementType + ', reducedIntegration=' + str(reduced) + ': ' + str(nPoints) + ' points')
        zeroModes = ZeroModes(K)
        expectedModes = reducedZeroModes[elementType] if reduced else 6
        exu.Print(elementType + ', reducedIntegration=' + str(reduced) + ':', nPoints, 'points,', zeroModes, 'zero-energy modes of a single element')
        Check(zeroModes == expectedModes, elementType + ', reducedIntegration=' + str(reduced) + ': ' + str(zeroModes) + ' zero-energy modes')
        if reduced: #a spurious mode: a zero-energy mode orthogonal to the rigid body modes
            (eigenvalues, eigenvectors) = np.linalg.eigh(K)
            X = np.array([A @ c for c in naturalNodes[elementType]])
            rigid = np.array([np.concatenate([np.eye(3)[k]]*len(X)) for k in range(3)]
                             + [np.cross(np.eye(3)[k], X).flatten() for k in range(3)]).T
            (Q, R) = np.linalg.qr(rigid)
            zeroSpace = eigenvectors[:, :zeroModes]
            (U, s, V) = np.linalg.svd(zeroSpace - Q @ (Q.T @ zeroSpace))
            modeShapes.append((SC, mbs, U[:, 0]))

            #the reduced rule is the rule of its number of points, to the bit
            SC2 = exu.SystemContainer()
            mbs2 = SC2.AddSystem()
            SingleElement(mbs2, elementType, numberOfIntegrationPoints=reducedPoints[elementType])
            (M2, K2) = Stiffness(mbs2)
            Check(np.array_equal(K, K2), elementType + ': reducedIntegration and numberOfIntegrationPoints=' + str(reducedPoints[elementType]))

            #a block of 2 x 2 x 2 cells has no spurious mode
            SC3 = exu.SystemContainer()
            mbs3 = SC3.AddSystem()
            BlockMesh(mbs3, elementType, [2, 2, 2], [1, 0.8, 0.6], reducedIntegration=True)
            (M3, K3) = Stiffness(mbs3)
            zeroModesBlock = ZeroModes(K3)
            exu.Print(elementType + ', reducedIntegration=True:', zeroModesBlock, 'zero-energy modes of a block of 2 x 2 x 2 cells')
            Check(zeroModesBlock == 6, elementType + ', reducedIntegration, a block of 2 x 2 x 2 cells: ' + str(zeroModesBlock) + ' zero-energy modes')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#refused at Assemble: reducedIntegration for HEX8 and PYRAMID5, which have no reduced rule (their rule of one point
#would need an hourglass control), and reducedIntegration together with numberOfIntegrationPoints
printToConsole = exu.config.printToConsole #the error messages are expected
exu.config.printToConsole = False
for (elementType, parameters, expected) in [('Hex8', {'reducedIntegration': True}, 'hourglass'),
                                            ('Pyramid5', {'reducedIntegration': True}, 'hourglass'),
                                            ('Hex20', {'reducedIntegration': True, 'numberOfIntegrationPoints': 27}, 'numberOfIntegrationPoints'),
                                            ('Wedge6', {'reducedIntegration': True, 'numberOfIntegrationPoints': 2}, 'numberOfIntegrationPoints')]:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    SingleElement(mbs, elementType, **parameters)
    refused = False
    try:
        mbs.Assemble()
    except exu.ExudynError as error:
        refused = 'reducedIntegration' in str(error) and expected in str(error)
    Check(refused, elementType + ' with ' + str(parameters) + ' is refused')
exu.config.printToConsole = printToConsole

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the first bending eigenfrequency of the block [1 x 0.2 x 0.2] clamped at x = 0, linear kinematics, of HEX20 on
#10 x 2 x 2 cells: with the reduced rule 0.10036, 0.12 percent below the default rule (0.10048 in
#solidElementHex20Test.py), towards the TET10 reference on 15 x 3 x 3 cells (0.1002); one cell over the height of
#the block would leave spurious modes of the reduced rule in the mesh
SC = exu.SystemContainer()
mbs = SC.AddSystem()
(positions, nodes) = BlockMesh(mbs, 'Hex20', [10, 2, 2], [1, 0.2, 0.2], reducedIntegration=True)
settings = exu.SimulationSettings()
settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
mbs.Assemble()
[M, K, D] = exu.solver.ComputeLinearizedSystem(mbs, settings)
free = [mbs.GetNodeODE2Index(node) + k for (p, node) in zip(positions, nodes) if p[0] > 1e-12 for k in range(3)]
L = np.linalg.cholesky(M[np.ix_(free, free)])
Linv = np.linalg.inv(L)
eigenvalues = np.linalg.eigvalsh(Linv @ K[np.ix_(free, free)] @ Linv.T)
fHex20reduced = np.sqrt(eigenvalues[0])/(2*np.pi)
fHex20 = 0.1004801018923741 #the default rule, solidElementHex20Test.py
exu.Print('first bending eigenfrequency of HEX20 with the reduced rule:', fHex20reduced, ', with the default rule', fHex20)
Check(0.99*fHex20 < fHex20reduced < fHex20, 'HEX20 with the reduced rule slightly softer than with the default rule: ' + str(fHex20reduced/fHex20))

if not testIsActive: #the first spurious mode of each reduced rule on the single element, scaled for the drawing
    for (SC, mbs, mode) in modeShapes:
        mbs.systemData.SetODE2Coordinates(list(0.2*mode/np.max(np.abs(mode))), configuration=exu.ConfigurationType.Visualization)
        SC.renderer.Start()
        SC.renderer.DoIdleTasks()
        SC.renderer.Stop()

exu.Print('failed checks:', failed)
u = failed + fHex20reduced
exu.Print('solution of solidElementReducedIntegrationTest=', u)
exu.sys['testResult'] = u
