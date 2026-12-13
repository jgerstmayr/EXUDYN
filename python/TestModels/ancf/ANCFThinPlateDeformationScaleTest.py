#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  visualizationSettings.bodies.deformationScaleFactor for the drawing of ObjectANCFThinPlate: a plate strip of
#           4 x 2 elements, clamped at x = 0 and bent by a force at its free edge, drawn with the scale 0, 1 and 3 from
#           SC.renderer.GetGraphicsData: (1) the mid surface (shells.drawSolid = False) drawn with the scale 0 is the
#           reference, with the scale 1 the computed and with the scale 3 three times the computed displacement;
#           (2) drawn as a solid with the scale 3, the top and the bottom surface at the free edge are the scaled mid
#           surface plus and minus half the thickness along the normal of the scaled slopes.
#           The result is the number of passed checks plus the drawn edge deflection with the scale 3.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-26
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn.shells import ShellMesh
import numpy as np
from exudyn import cMath

testIsActive = exu.sys.get('testIsActive', False)

(L, W, h, F) = (1., 0.4, 0.01, -20.)
SC = exu.SystemContainer()
mbs = SC.AddSystem()
ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0.5, 0.2, -0.4], size=1.6)])
plate = ShellMesh(vertices=[[0, 0, 0], [L, 0, 0], [L, W, 0], [0, W, 0]], numberOfElementsX=4, numberOfElementsY=2,
                  youngsModulus=2e9, poissonsRatio=0.3, density=1000, thickness=h)
plate.CreateANCFThinPlateElements(mbs)
for node in plate.boundaryNodeNumbers['left']:
    position = mbs.GetNodeOutput(node, exu.OutputVariableType.Position, exu.ConfigurationType.Reference)
    mbs.AddObject(ObjectJointGeneric(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground, localHT=exu.HT(translation=list(position)))),
                                                    mbs.AddMarker(MarkerNodeRigid(nodeNumber=node))]))
edgeNodes = plate.boundaryNodeNumbers['right']
for node in edgeNodes:
    mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=node)), loadVector=[0, 0, F/len(edgeNodes)]))
mbs.Assemble()
settings = exu.SimulationSettings()
settings.staticSolver.verboseMode = 0
settings.solution.file.write = False
settings.solution.storeInternal = not testIsActive
mbs.SolveStatic(settings)
tip = min(mbs.GetNodeOutput(node, exu.OutputVariableType.Displacement)[2] for node in edgeNodes) #the corners bend most

def DrawnPoints():
    """the points of the triangles the plate elements draw"""
    triangles = SC.renderer.GetGraphicsData()['triangles']
    select = (triangles['items'][:, 1] == int(exu.ItemType.Object)) & np.isin(triangles['items'][:, 2], [int(e) for e in plate.elementNumbers])
    return np.array(triangles['points'])[select].reshape(-1, 3)

v = SC.visualizationSettings
checks = []
#(1) the mid surface
v.bodies.shells.drawSolid = False
drawn = []
for scale in [0., 1., 3.]:
    v.bodies.deformationScaleFactor = scale
    drawn.append(np.min(DrawnPoints()[:, 2]))
deflections = [drawn[1] - drawn[0], drawn[2] - drawn[0]]
exu.Print('edge deflection', tip, ', drawn with the scales 1, 3:', deflections)
#the graphics data are float: the tolerances of single precision
checks += [abs(drawn[0]) < 1e-7, abs(deflections[0]/tip - 1) < 1e-5, abs(deflections[1]/(3*tip) - 1) < 1e-5]

#(2) the solid with the scale 3: at the corner of the free edge, top and bottom along the normal of the scaled slopes
v.bodies.shells.drawSolid = True
v.bodies.deformationScaleFactor = 3.
points = DrawnPoints()
element = plate.elementNumbers[3] #the element at the corner [L, 0]
local = [1, -1, 0]
pRef = mbs.GetObjectOutputBody(element, exu.OutputVariableType.Position, localPosition=local, configuration=exu.ConfigurationType.Reference)
pMid = pRef + 3*(mbs.GetObjectOutputBody(element, exu.OutputVariableType.Position, localPosition=local) - pRef)
slopes = []
for ovt in [exu.OutputVariableType.Director1, exu.OutputVariableType.Director2]:
    sRef = mbs.GetObjectOutputBody(element, ovt, localPosition=local, configuration=exu.ConfigurationType.Reference)
    slopes.append(sRef + 3*(mbs.GetObjectOutputBody(element, ovt, localPosition=local) - sRef))
normal = np.cross(slopes[0], slopes[1])
normal /= cMath.norm(normal)
cornerError = max(min(cMath.norm(p - (pMid + side*0.5*h*normal)) for p in points) for side in [1, -1])
exu.Print('the corner of the solid drawn with the scale 3 against the scaled mid surface and normal:', cornerError)
checks += [cornerError < 1e-6]

if not testIsActive:
    v.bodies.deformationScaleFactor = 3.
    v.openGL.light0.shadow = 0.3
    v.nodes.show = False
    mbs.SolutionViewer()

exu.Print('checks', checks)
u = float(sum(checks) + round(float(deflections[1]), 5))
exu.Print('solution of ANCFThinPlateDeformationScaleTest=', u)
exu.sys['testResult'] = u
