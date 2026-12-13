#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  visualizationSettings.bodies.deformationScaleFactor for the drawing of the solids: a block of HEX20 as
#           ObjectSolidElement and a block of TET10 as ObjectSolidFEM (CreateSolidFEM), and a single TET4
#           ObjectSolidTetrahedron, with a prescribed displacement field in the Visualization configuration, drawn with
#           the scale 0, 1 and 10 and counted with SC.renderer.GetGraphicsData() without a window: relative to the
#           drawing with the scale 0, the reference configuration, the drawn points move by the displacement and by ten
#           times it; the contour colors of a stress are the same for all scales.
#           The result is the number of failed checks plus the largest drawn displacement of HEX20 with the scale 10.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-11
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
import numpy as np
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False) #run alone: the blocks drawn with the scale 10

material = MaterialSolidBasic(density=1000., youngsModulus=1e6, poissonsRatio=0.3)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidDeformationScaleTest: FAILED: ' + message)
        failed += 1

def Displacement(p):
    """a bending-like displacement field, quadratic in x so that the mid nodes leave the straight edges"""
    return 0.01*np.array([-p[0]*p[2], 0.5*p[1]*p[2], p[0]**2])

def SetDisplacements(mbs, nodes):
    """the displacement field at the nodes as the Visualization configuration"""
    q = np.zeros(mbs.systemData.ODE2Size())
    for n in nodes:
        p = mbs.GetNodeOutput(n, exu.OutputVariableType.Position, exu.ConfigurationType.Reference)
        q[mbs.GetNodeODE2Index(n) + np.arange(3)] = Displacement(p)
    mbs.systemData.SetODE2Coordinates(list(q), configuration=exu.ConfigurationType.Visualization)
    return max(cMath.norm(Displacement(mbs.GetNodeOutput(n, exu.OutputVariableType.Position,
                                                             exu.ConfigurationType.Reference))) for n in nodes)

def Drawn(SC, objects):
    """the points and the colors of the triangles and the 6-node triangles drawn for objects"""
    data = SC.renderer.GetGraphicsData()
    points, colors = [], []
    for kind in ['triangles', 'triangles6']:
        shapes = data[kind]
        if len(shapes['items']) == 0: continue
        select = (shapes['items'][:, 1] == int(exu.ItemType.Object)) & np.isin(shapes['items'][:, 2], [int(o) for o in objects])
        points.append(np.asarray(shapes['points'])[select].reshape(-1, 3))
        colors.append(np.asarray(shapes['colors'])[select].reshape(-1, 4))
    return (np.concatenate(points), np.concatenate(colors))

def CheckScales(name, SC, objects, uMax, varying=True):
    """the drawing with the scale 0, 1 and 10, the contour colors varying over the faces or constant; returns the largest drawn displacement with the scale 10"""
    SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StressLocal
    SC.visualizationSettings.contour.outputVariableComponent = 0
    drawn = {}
    for scale in [0., 1., 10.]:
        SC.visualizationSettings.bodies.deformationScaleFactor = scale
        drawn[scale] = Drawn(SC, objects)
    d1 = drawn[1.][0] - drawn[0.][0]
    d10 = drawn[10.][0] - drawn[0.][0]
    maxDrawn = [float(max(cMath.norm(row) for row in d)) for d in [d1, d10]]
    exu.Print(name, ': largest displacement', uMax, ', drawn with the scales 1, 10:', maxDrawn, ',', len(d1), 'points')
    Check(len(d1) > 0 and abs(maxDrawn[0]/uMax - 1) < 1e-5, name + ': the drawing with the scale 1')
    Check(np.allclose(d10, 10*d1, atol=1e-5), name + ': the drawing with the scale 10 is ten times the displacement')
    colors = drawn[1.][1]
    Check(np.allclose(drawn[10.][1], colors, atol=1e-6) and (np.max(np.abs(colors - colors[0])) > 0.1) == varying,
          name + ': the contour colors do not depend on the scale')
    return maxDrawn[1]

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#HEX20 as ObjectSolidElement and TET10 as ObjectSolidFEM
showSystems = []
for elementType in ['Hex20', 'Tet10']:
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[1, 0.25, 0.25], divisions=[4, 1, 1], elementType=elementType)
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    if elementType == 'Hex20': #one ObjectSolidElement per element
        nodes = [mbs.AddNode(NodePoint(referenceCoordinates=list(p))) for p in fem.GetNodePositionsAsArray()]
        m = mbs.AddMaterial(material)
        objects = [mbs.AddObject(ObjectSolidElement(nodeNumbers=[nodes[k] for k in row], materialNumber=m, enforceFullIntegration=True))
                   for row in fem.GetSolidElements()]
    else:
        [objects, nodes] = CreateSolidFEM(mbs, fem, material)
        objects = [objects]
    Check(mbs.GetObject(objects[0])['objectType'] == ('SolidElement' if elementType == 'Hex20' else 'SolidFEM'),
          elementType + ': the object type')
    mbs.Assemble()
    uMax = SetDisplacements(mbs, nodes)
    drawn = CheckScales(elementType, SC, objects, uMax)
    if elementType == 'Hex20': drawnHex20 = drawn
    showSystems += [SC]

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a single TET4 as ObjectSolidTetrahedron
SC = exu.SystemContainer()
mbs = SC.AddSystem()
nMaterial = mbs.AddMaterial(material)
nodes = [mbs.AddNode(NodePoint(referenceCoordinates=p)) for p in [[0, 0, 0], [1, 0, 0], [0, 0.5, 0], [0, 0, 0.5]]]
oTet = mbs.AddObject(ObjectSolidTetrahedron(nodeNumbers=nodes, materialNumber=nMaterial))
mbs.Assemble()
uMax = SetDisplacements(mbs, nodes)
CheckScales('Tet4', SC, [oTet], uMax, varying=False) #the constant stress of TET4
showSystems += [SC]

if not testIsActive:
    for SC in showSystems:
        SC.visualizationSettings.bodies.deformationScaleFactor = 10.
        SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StressLocal
        SC.renderer.Start()
        SC.renderer.DoIdleTasks()
        SC.renderer.Stop()

u = float(failed + round(drawnHex20, 6))
exu.Print('solution of solidDeformationScaleTest=', u)
exu.sys['testResult'] = u
