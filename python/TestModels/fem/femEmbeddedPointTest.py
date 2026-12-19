#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  FEMmodel.GetEmbeddedPoint: a point inside a mesh as MarkerSuperElementPosition, with the nodes of the
#           tetrahedron that contains it and the shape functions there as weights. A block of Tet10 (and of Tet4),
#           clamped at x = 0 and loaded at its end, as a linear ObjectGenericODE2: the embedded points reproduce their
#           reference positions, a point at a node has the weight 1 on it, and the deflection of points on the axis
#           follows the bending line of the beam.
#           The result is the sum of the deflections of the embedded points over the end deflection plus the number of
#           failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-01
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.FEM import FEMmodel
from exudyn import cMath #the norm of the C++ code, the same bits on every platform
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('femEmbeddedPointTest: FAILED: ' + message)
        failed += 1

(L, h) = (1., 0.1)
material = MaterialSolidBasic(density=1000, youngsModulus=1e7, poissonsRatio=0.3)
forceZ = -1.  #a small end load

def Block(meshOrder):
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[L, h, h], divisions=[10, 2, 2], elementType=('Tet4' if meshOrder == 1 else 'Tet10'), transformation=exu.HT(translation=[0, -0.5*h, -0.5*h]))
    return fem

#the geometry: the weighted nodes give the point, for Tet4 and Tet10
rng = np.random.default_rng(1)
for meshOrder in [1, 2]:
    fem = Block(meshOrder)
    positions = fem.GetNodePositionsAsArray()
    for point in rng.uniform([0, -0.5*h, -0.5*h], [L, 0.5*h, 0.5*h], size=(20, 3)):
        embedded = fem.GetEmbeddedPoint(point)
        Check(abs(sum(embedded['weights']) - 1) < 1e-12, 'the weights do not sum to 1')
        Check(cMath.norm(np.array(embedded['weights']) @ positions[embedded['nodes']] - point) < 1e-12*L,
              'Tet' + str(4 if meshOrder == 1 else 10) + ': the weighted nodes are not the point')
    node = 7 #a point at a node: the weight 1 on that node
    embedded = fem.GetEmbeddedPoint(positions[node])
    weights = dict(zip(embedded['nodes'], embedded['weights']))
    Check(abs(weights[node] - 1) < 1e-10 and sum(abs(w) for w in weights.values()) < 1 + 1e-9,
          'a point at a node has not the weight 1 there: ' + str(weights))
try:
    fem.GetEmbeddedPoint([2*L, 0, 0])
    Check(False, 'a point outside the mesh was accepted')
except ValueError:
    pass

#the deflection of points on the axis, between the nodes, as a linear ObjectGenericODE2
fem = Block(2)
fem.ComputeMassAndStiffnessMatrices(material)
SC = exu.SystemContainer()
mbs = SC.AddSystem()
[oBody, nodes] = fem.CreateLinearFEMObjectGenericODE2(mbs)
mGround = mbs.AddMarker(MarkerBodyPosition(bodyNumber=mbs.CreateGround(), localPosition=[0, 0, 0]))
for i in fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]): #clamped at x = 0
    mNode = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oBody, meshNodeNumbers=[i], weightingFactors=[1]))
    mbs.AddObject(CartesianSpringDamper(markerNumbers=[mGround, mNode], offset=fem.GetNodePositionsAsArray()[i],
                                        stiffness=[1e4*material.youngsModulus*h]*3))
endNodes = fem.GetNodesInPlane([L, 0, 0], [1, 0, 0])
mEnd = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oBody, meshNodeNumbers=endNodes,
                                                weightingFactors=fem.GetNodeWeightsFromSurfaceAreas(endNodes)))
mbs.AddLoad(LoadForceVector(markerNumber=mEnd, loadVector=[0, 0, forceZ]))

xEmbedded = [0.27, 0.43, 0.61, 0.88] #not at nodes, which are at multiples of 0.05 along x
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

if not testIsActive: #the deflected cantilever of Tet10, its deflection scaled
    SC.visualizationSettings.nodes.show = False
    SC.visualizationSettings.view0.scene.showMeshEdges = True
    SC.visualizationSettings.bodies.deformationScaleFactor = 20
    SC.renderer.Start()
    SC.renderer.DoIdleTasks()
    SC.renderer.Stop()

uEnd = mbs.GetMarkerOutput(mEnd, exu.OutputVariableType.Position)[2]
ratios = [float(mbs.GetSensorValues(s)[2]/uEnd) for s in sensors]
bendingLine = [x**2*(3*L - x)/(2*L**3) for x in xEmbedded] #the cantilever under an end load, normalized at the end
exu.Print('deflection over the end deflection:', ratios, ', the bending line:', bendingLine)
for (ratio, reference, x) in zip(ratios, bendingLine, xEmbedded):
    Check(abs(ratio - reference) < 0.02, 'the deflection at x = ' + str(x) + ' differs from the bending line: ' + str(ratio))

u = sum(ratios) + failed
exu.Print('solution of femEmbeddedPointTest=', u)
exu.sys['testResult'] = u
