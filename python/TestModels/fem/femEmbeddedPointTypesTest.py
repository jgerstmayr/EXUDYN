#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  FEMmodel.GetEmbeddedPoint for every element type: (1) blocks of Tet4, Tet10, Hex8, Hex20, Wedge6, Wedge15
#           and Pyramid5 with their inner nodes moved at random (the quadratic elements curved): points at random
#           natural coordinates of random elements (by exudyn.cFEM.ShapeFunctions) are found in their
#           element at their natural coordinates, and the weighted nodes reproduce them; a point at an inner node has
#           the weight 1 there, also at the apex of the pyramids; (2) a mesh of Hex8, Wedge6 and Pyramid5 merged; (3)
#           LocalPosition of a point outside an element; (4) a cantilever of Hex20 as a linear ObjectGenericODE2:
#           the deflection of embedded points follows the bending line of the beam.
#           The result is the sum of the deflections of the embedded points over the end deflection plus the number of
#           failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-09
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.FEM import FEMmodel
from exudyn.cFEM import ShapeFunctions, LocalPosition
from exudyn import cMath #the norm of the C++ code, the same bits on every platform
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('femEmbeddedPointTypesTest: FAILED: ' + message)
        failed += 1

types = ['Tet4', 'Tet10', 'Hex8', 'Hex20', 'Wedge6', 'Wedge15', 'Pyramid5']
nodesOfType = {'Tet4': 4, 'Tet10': 10, 'Hex8': 8, 'Hex20': 20, 'Wedge6': 6, 'Wedge15': 15, 'Pyramid5': 5}
rng = np.random.default_rng(3)

def RandomNaturalCoordinates(elementType):
    """natural coordinates inside the element, at least 0.05 away from its faces"""
    if elementType in ('Tet4', 'Tet10'):
        L = 0.05 + 0.8*rng.dirichlet([1, 1, 1, 1])
        return L[1:]
    if elementType in ('Wedge6', 'Wedge15'):
        L = 0.05 + 0.85*rng.dirichlet([1, 1, 1])
        return np.array([L[1], L[2], rng.uniform(-0.9, 0.9)])
    if elementType == 'Pyramid5':
        return np.array([rng.uniform(-0.8, 0.8), rng.uniform(-0.8, 0.8), rng.uniform(-0.9, 0.6)])
    return rng.uniform(-0.9, 0.9, size=3)

def DistortedBlock(elementType, size=(1., 0.6, 0.6), divisions=(3, 2, 2)):
    """a block whose inner nodes are moved at random by up to 8 % of the cell size"""
    fem = FEMmodel()
    fem.CreateBlockMesh(size=size, divisions=divisions, elementType=elementType)
    positions = fem.GetNodePositionsAsArray()
    inner = np.all((positions > 1e-12) & (positions < np.array(size) - 1e-12), axis=1)
    cell = np.min(np.array(size)/np.array(divisions))
    positions[inner] += rng.uniform(-0.08*cell, 0.08*cell, size=(np.sum(inner), 3))
    fem.nodes['Position'] = positions
    return fem

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) distorted blocks of every type
for elementType in types:
    fem = DistortedBlock(elementType)
    positions = fem.GetNodePositionsAsArray()
    elements = fem.GetSolidElements()
    (errorPosition, errorLocal) = (0., 0.)
    for e in rng.choice(len(elements), size=12, replace=False):
        local = RandomNaturalCoordinates(elementType)
        point = ShapeFunctions(nodesOfType[elementType], local)[0] @ positions[elements[e]]
        embedded = fem.GetEmbeddedPoint(point)
        Check(embedded['element'] == e and embedded['elementType'] == elementType,
              elementType + ': the point is found in element ' + str(embedded['element']) + ', not in ' + str(e))
        Check(abs(sum(embedded['weights']) - 1) < 1e-12, elementType + ': the weights do not sum to 1')
        errorPosition = max(errorPosition, cMath.norm(np.array(embedded['weights']) @ positions[embedded['nodes']] - point))
        errorLocal = max(errorLocal, cMath.norm(np.array(embedded['naturalCoordinates']) - local))
    exu.Print('femEmbeddedPointTypesTest:', elementType, 'error of the position', errorPosition, ', of the natural coordinates', errorLocal)
    Check(errorPosition < 1e-14 and errorLocal < 1e-13, elementType + ': the weighted nodes are not the point')

    #a point at an inner node: the weight 1 there; the cell centres are the apices of the pyramids
    node = int(np.nonzero(np.all((positions > 1e-12) & (positions < np.array([1., 0.6, 0.6]) - 1e-12), axis=1))[0][0])
    embedded = fem.GetEmbeddedPoint(positions[node])
    weights = dict(zip(embedded['nodes'], embedded['weights']))
    Check(node in weights and abs(weights[node] - 1) < 1e-10 and sum(abs(w) for w in weights.values()) < 1 + 1e-9,
          elementType + ': a point at a node has not the weight 1 there: ' + str(weights))
    if elementType == 'Pyramid5':
        apex = int(elements[0][4])
        embedded = fem.GetEmbeddedPoint(positions[apex])
        weights = dict(zip(embedded['nodes'], embedded['weights']))
        Check(apex in weights and abs(weights[apex] - 1) < 1e-10, 'Pyramid5: the apex has not the weight 1: ' + str(weights))
    try:
        fem.GetEmbeddedPoint([1.1, 0.3, 0.3])
        Check(False, elementType + ': a point outside the mesh was accepted')
    except ValueError:
        pass

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) a mesh of Hex8, Wedge6 and Pyramid5 merged at their common faces
fem = FEMmodel()
fem.CreateBlockMesh(size=[1, 1, 1], divisions=[2, 2, 2], elementType='Hex8')
for (x0, elementType) in [(1., 'Wedge6'), (2., 'Pyramid5')]:
    other = FEMmodel()
    other.CreateBlockMesh(size=[1, 1, 1], divisions=[2, 2, 2], elementType=elementType, transformation=exu.HT(translation=[x0, 0, 0]))
    fem.Merge(other, tolerance=1e-10)
positions = fem.GetNodePositionsAsArray()
for (point, elementType) in [([0.3, 0.6, 0.2], 'Hex8'), ([1.45, 0.3, 0.8], 'Wedge6'), ([2.6, 0.55, 0.4], 'Pyramid5')]:
    embedded = fem.GetEmbeddedPoint(point)
    (numbers, elements) = fem.GetSolidElementsByType()[embedded['elementType']]
    Check(embedded['elementType'] == elementType and list(elements[list(numbers).index(embedded['element'])]) == embedded['nodes'],
          'the merged mesh: the point ' + str(point) + ' is in a ' + embedded['elementType'] + ', not in a ' + elementType)
    Check(cMath.norm(np.array(embedded['weights']) @ positions[embedded['nodes']] - point) < 1e-13, 'the merged mesh: the weighted nodes are not the point')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) LocalPosition: a point outside a Hex20 has a negative depth; several elements at once
fem = DistortedBlock('Hex20', divisions=(1, 1, 1))
X = fem.GetNodePositionsAsArray()[fem.GetSolidElements()[0]]
(local, depth, iterations) = LocalPosition(X, [1.2, 0.3, 0.3])
Check(iterations >= 0 and depth < -0.05, 'LocalPosition: a point outside the element: depth ' + str(depth))
(local, depth, iterations) = LocalPosition(np.array([X, X + [2, 0, 0]]), [0.5, 0.3, 0.3])
Check(local.shape == (2, 3) and depth[0] > 0 and depth[1] < 0, 'LocalPosition of two elements')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) the deflection of points on the axis of a cantilever of Hex20, between the nodes, as a linear ObjectGenericODE2
(L, h) = (1., 0.1)
material = MaterialSolidBasic(density=1000, youngsModulus=1e7, poissonsRatio=0.3)
fem = FEMmodel()
fem.CreateBlockMesh(size=[L, h, h], divisions=[8, 2, 2], elementType='Hex20', transformation=exu.HT(translation=[0, -0.5*h, -0.5*h]))
fem.ComputeMassAndStiffnessMatrices(material)
SC = exu.SystemContainer()
mbs = SC.AddSystem()
[oBody, nodes] = fem.CreateLinearFEMObjectGenericODE2(mbs)
mGround = mbs.AddMarker(MarkerBodyPosition(bodyNumber=mbs.CreateGround(), localPosition=[0, 0, 0]))
for i in fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]): #clamped at x = 0
    mNode = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oBody, meshNodeNumbers=[i], weightingFactors=[1]))
    mbs.AddObject(CartesianSpringDamper(markerNumbers=[mGround, mNode], offset=fem.GetNodePositionsAsArray()[i],
                                        stiffness=[1e2*material.youngsModulus*h]*3)) #stiff against the beam, 3EI/L^3 = 250 N/m
endNodes = fem.GetNodesInPlane([L, 0, 0], [1, 0, 0])
mEnd = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oBody, meshNodeNumbers=endNodes,
                                                weightingFactors=fem.GetNodeWeightsFromSurfaceAreas(endNodes)))
mbs.AddLoad(LoadForceVector(markerNumber=mEnd, loadVector=[0, 0, -1.]))

xEmbedded = [0.27, 0.43, 0.61, 0.88] #not at nodes, which are at multiples of 0.0625 along x
sensors = []
for x in xEmbedded:
    embedded = fem.GetEmbeddedPoint([x, 0.013, -0.008])
    marker = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oBody, meshNodeNumbers=embedded['nodes'],
                                                      weightingFactors=embedded['weights']))
    sensors += [mbs.AddSensor(SensorMarker(markerNumber=marker, outputVariableType=exu.OutputVariableType.Displacement,
                                           storeInternal=True))]
mbs.Assemble()
settings = exu.SimulationSettings()
settings.staticSolver.verboseMode = 0
settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
mbs.SolveStatic(settings)

if not testIsActive: #the deflected cantilever of Hex20, its deflection scaled
    SC.visualizationSettings.nodes.show = False
    SC.visualizationSettings.view0.scene.showMeshEdges = True
    SC.visualizationSettings.bodies.deformationScaleFactor = 20
    SC.renderer.Start()
    SC.renderer.DoIdleTasks()
    SC.renderer.Stop()

uEnd = mbs.GetMarkerOutput(mEnd, exu.OutputVariableType.Position)[2]
ratios = [float(mbs.GetSensorValues(s)[2]/uEnd) for s in sensors]
bendingLine = [x**2*(3*L - x)/(2*L**3) for x in xEmbedded] #the cantilever under an end load, normalized at the end
exu.Print('femEmbeddedPointTypesTest: deflection over the end deflection:', ratios, ', the bending line:', bendingLine)
for (ratio, reference, x) in zip(ratios, bendingLine, xEmbedded):
    Check(abs(ratio - reference) < 0.02, 'the deflection at x = ' + str(x) + ' differs from the bending line: ' + str(ratio))

u = sum(ratios) + failed
exu.Print('solution of femEmbeddedPointTypesTest=', u)
exu.sys['testResult'] = u
