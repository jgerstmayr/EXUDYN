#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The drawing of the contact items by visualizationSettings.contact, counted in the drawing data of
#           SC.renderer.GetGraphicsData:
#           (a) a ball resting on a ground surface of a plane patch and a spherical patch (ObjectContactSphereSurface):
#               contact.show.surfaces draws the patches by the contact item, each in quadrilaterals subdivided by
#               the angle of its normals (openGL.advanced.curvedTriangleTilingAngle) and at least
#               contact.surfaceMinTiling times - the collapsed edge at the pole left out; contact.show.surfaceNormals
#               adds an arrow per patch; the surface marker draws its point only;
#           (b) a ball on a tube along an arc (ObjectContactSphereCurve): contact.show.curves draws the curve as
#               contact.tilingCurves lines per segment;
#           (c) ObjectContactCoordinate: contact.show.points draws its two points;
#           (d) the deprecated names forward to the new ones.
#           The result is the number of failed checks plus the height of the ball of (a).
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-03
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import exudyn.surfaces as surfaces
import exudyn.curves as curves
import numpy as np
import warnings

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('contactDrawingSettingsTest: FAILED: ' + message)
        failed += 1

def Count(SC, kind, itemType, index):
    """the number of drawing elements of kind ('triangles', 'lines') of one item"""
    items = SC.renderer.GetGraphicsData()[kind]['items']
    if len(items) == 0:
        return 0
    return int(np.sum((items[:, 1] == int(itemType)) & (items[:, 2] == int(index))))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(a) a ball on a plane patch next to a spherical patch (a quarter of a sphere of radius 0.5 above the plane, its pole up)
SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -0.001], size=3)])
patches = surfaces.SurfaceMatrix([surfaces.PlanePatch([-1, -1, 0], [2, 0, 0], [0, 2, 0]),
                                  surfaces.SpherePatch([0.5, 0, 0], 0.5, longitudeRange=[0, 0.5*np.pi], latitudeRange=[0, 0.5*np.pi])])
mSurface = mbs.AddMarker(MarkerRigidSurface(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround)), patches=patches))
r, m, k = 0.1, 1., 1e5
ball = mbs.CreateMassPoint(referencePosition=[-0.5, 0, r], mass=m, gravity=[0, 0, -9.81],
                           graphicsDataList=[graphics.Sphere(radius=r, color=graphics.color.red, nTiles=16)])
nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=6, initialCoordinates=[-1, 0.5, 0.5, 0, 0, 0]))
oContact = mbs.AddObject(ObjectContactSphereSurface(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=ball)), mSurface],
                                                    nodeNumber=nData, sphereRadius=r, contactStiffness=k, contactDamping=1e2))
mbs.Assemble()
settings = exu.SimulationSettings()
settings.timeIntegration.numberOfSteps = 200
settings.timeIntegration.endTime = 0.2
settings.solution.storeInternal = not testIsActive #for the SolutionViewer
mbs.SolveDynamic(settings)
zBall = mbs.GetObjectOutputBody(ball, exu.OutputVariableType.Position)[2]
exu.Print('(a) the ball at z =', zBall, ', expected', r - m*9.81/k)
Check(abs(zBall - (r - m*9.81/k)) < 1e-4, 'the ball rests on the plane patch: ' + str(zBall))

vis = SC.visualizationSettings
vis.contact.show.surfaces = False
Check(Count(SC, 'triangles', exu.ItemType.Object, oContact) == 0, 'no surfaces without contact.show.surfaces')
vis.contact.show.surfaces = True
#the plane patch: 2 x 2 quadrilaterals (surfaceMinTiling); the spherical patch spans 90 degrees in both directions:
#6 x 6 at 15 degrees, of which the 6 at the pole are collapsed to one triangle each
nSurface = Count(SC, 'triangles', exu.ItemType.Object, oContact)
exu.Print('(a) triangles of the surfaces:', nSurface)
Check(nSurface == 2*2*2 + 6*6*2 - 6, 'the plane by surfaceMinTiling and the sphere by its curvature: ' + str(nSurface))
vis.openGL.advanced.curvedTriangleTilingAngle = 30
nSurface30 = Count(SC, 'triangles', exu.ItemType.Object, oContact)
Check(nSurface30 == 2*2*2 + 3*3*2 - 3, 'the sphere with 30 degrees: ' + str(nSurface30))
vis.openGL.advanced.curvedTriangleTilingAngle = 15
vis.contact.surfaceMinTiling = 4
nSurfaceMin4 = Count(SC, 'triangles', exu.ItemType.Object, oContact)
Check(nSurfaceMin4 == 4*4*2 + 6*6*2 - 6, 'the plane by surfaceMinTiling = 4: ' + str(nSurfaceMin4))
vis.contact.surfaceMinTiling = 2
vis.contact.show.surfaceNormals = True
nNormals = Count(SC, 'triangles', exu.ItemType.Object, oContact) - nSurface
Check(nNormals > 0 and nNormals % 2 == 0, 'an arrow per patch with contact.show.surfaceNormals: ' + str(nNormals))
Check(Count(SC, 'triangles', exu.ItemType.Marker, mSurface) == 0, 'the surface marker draws no patches')
SCa, mbsA = SC, mbs

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(b) a ball on a tube along an arc: the curve as lines
SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround()
segments = curves.CurveMatrix([curves.ArcSegment(start=[1, 0, 0], tangent=[0, 1, 0], normal=[-1, 0, 0], radius=1, angle=np.pi)])
mTube = mbs.AddMarker(MarkerRigidCurve(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround)), segments=segments,
                                       visualization=VMarkerRigidCurve(show=False)))
ballB = mbs.CreateMassPoint(referencePosition=[0, 1, 0.15], mass=1, gravity=[0, 0, -9.81])
nDataB = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=5, initialCoordinates=[-1, 0.5*np.pi, 0, 0, 0]))
oCurve = mbs.AddObject(ObjectContactSphereCurve(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=ballB)), mTube],
                                                nodeNumber=nDataB, sphereRadius=0.1, curveRadius=0.05, contactStiffness=1e5))
mbs.Assemble()
SC.visualizationSettings.contact.show.curves = False
Check(Count(SC, 'lines', exu.ItemType.Object, oCurve) == 0, 'no curve without contact.show.curves')
SC.visualizationSettings.contact.show.curves = True
SC.visualizationSettings.contact.tilingCurves = 10
nLines = Count(SC, 'lines', exu.ItemType.Object, oCurve)
exu.Print('(b) lines of the curve:', nLines)
Check(nLines == 10, 'tilingCurves lines per segment: ' + str(nLines))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(c) ObjectContactCoordinate: its two points
SC = exu.SystemContainer()
mbs = SC.AddSystem()
nGround = mbs.AddNode(NodePointGround())
nMass = mbs.AddNode(Point(referenceCoordinates=[0, 0.1, 0]))
nDataC = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=1, initialCoordinates=[0.1]))
oCoordinate = mbs.AddObject(ObjectContactCoordinate(markerNumbers=[mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=1)),
                                                                   mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nMass, coordinate=1))],
                                                    nodeNumber=nDataC, contactStiffness=1e4))
mbs.Assemble()
nPoints0 = Count(SC, 'circles', exu.ItemType.Object, oCoordinate)
SC.visualizationSettings.contact.show.points = True
nPoints = Count(SC, 'circles', exu.ItemType.Object, oCoordinate)
exu.Print('(c) circles of the points:', nPoints0, nPoints)
Check(nPoints0 == 0 and nPoints == 2, 'the two points with contact.show.points: ' + str(nPoints))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(d) the deprecated names forward to the new ones; this model uses deprecated names on purpose
with warnings.catch_warnings():
    warnings.simplefilter('ignore', DeprecationWarning)
    v = exu.SystemContainer().visualizationSettings
    v.connectors.showContact = True
    v.contact.showContactForces = True
    v.contact.contactForcesFactor = 0.5
    v.contact.showSurfaceNormals = True
    v.contact.showBoundingBoxes = True
    v.contact.colorSearchTree = [1, 0, 0, 1]
    v.connectors.contactPointsDefaultSize = 0.25
Check(v.contact.show.curves and v.contact.show.forces and v.contact.forcesFactor == 0.5 and v.contact.show.surfaceNormals
      and v.contact.show.boundingBoxes and list(v.contact.color.searchTree) == [1, 0, 0, 1] and v.contact.pointsSize == 0.25,
      'the deprecated names forward to contact.show, contact.color and contact.pointsSize')

if not testIsActive:
    SCa.visualizationSettings.openGL.light0.shadow = 0.3
    SCa.visualizationSettings.contact.show.surfaceNormals = True
    SCa.visualizationSettings.contact.surfaceNormalsLength = 0.1
    mbsA.SolutionViewer()

exu.Print('contactDrawingSettingsTest: failed checks:', failed)
result = failed + round(zBall, 6)
exu.Print('solution of contactDrawingSettingsTest=', result)
exu.sys['testResult'] = result
