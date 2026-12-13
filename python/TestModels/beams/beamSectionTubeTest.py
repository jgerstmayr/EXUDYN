#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The drawn cross-sections of beams, BeamSectionGeometry: a Tube (crossSectionType Tube, the outer radius
#           crossSectionRadiusY and innerRadius) is drawn as the outer and the inner surface with rings at both ends,
#           a Circular section as its surface, a Polygon as before; three ObjectBeamGeometricallyExact side by side,
#           bent by gravity. The graphics data without a window: the number of quads (two triangles each) of each
#           beam, and the distance of every point of the tube from the axis, the inner or the outer radius. The result
#           is the number of triangles of the tube plus the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-25
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)
SC = exu.SystemContainer()
mbs = SC.AddSystem()

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('beamSectionTubeTest: FAILED: ' + message)
        failed += 1

(L, outer, inner) = (1., 0.05, 0.035)
segments = 12   #general.circleTiling
tiling = 8      #bodies.beams.axialTiling
section = exu.BeamSection()
section.stiffnessMatrix = np.diag([1e7, 4e6, 4e6, 1e3, 2e3, 2e3])
section.massPerLength = 5.
section.inertia = np.diag([0.01, 0.005, 0.005])

geometries = {}
geometries['Tube'] = exu.BeamSectionGeometry()
geometries['Tube'].crossSectionType = exu.CrossSectionType.Tube
geometries['Tube'].crossSectionRadiusY = outer
geometries['Tube'].innerRadius = inner
geometries['Circular'] = exu.BeamSectionGeometry()
geometries['Circular'].crossSectionType = exu.CrossSectionType.Circular
geometries['Circular'].crossSectionRadiusY = outer
geometries['Circular'].crossSectionRadiusZ = 0.5*outer
geometries['Polygon'] = exu.BeamSectionGeometry()
geometries['Polygon'].polygonalPoints = exu.Vector2DList([[-outer, -outer], [outer, -outer], [outer, outer], [-outer, outer]])

oGround = mbs.CreateGround()
beams = {}
for (k, (name, geometry)) in enumerate(geometries.items()):
    y = 0.2*k
    n0 = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=[0, y, 0, 1, 0, 0, 0]))
    n1 = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=[L, y, 0, 1, 0, 0, 0]))
    beams[name] = mbs.AddObject(ObjectBeamGeometricallyExact(nodeNumbers=[n0, n1], length=L, sectionData=section,
                                                              visualization=VObjectBeamGeometricallyExact(sectionGeometry=geometry)))
    mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=n1)), loadVector=[0, 0, -50]))
    mbs.AddObject(ObjectJointGeneric(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localHT=exu.HT(translation=[0, y, 0]))),
                                                    mbs.AddMarker(MarkerNodeRigid(nodeNumber=n0))], constrainedAxes=[1]*6))

mbs.Assemble()
SC.visualizationSettings.general.circleTiling = segments
SC.visualizationSettings.bodies.beams.axialTiling = tiling
mbs.SolveStatic()

data = SC.renderer.GetGraphicsData()
def Triangles(data, oBeam):
    """the rows of the triangles of an object: items are [system, itemType, itemNumber], itemType 2 for objects"""
    items = np.array(data['triangles']['items'])
    return np.where((items[:, 2] == int(oBeam)) & (items[:, 1] == 2))[0]
counts = dict((name, len(Triangles(data, oBeam))) for (name, oBeam) in beams.items())
exu.Print('triangles per beam:', counts)
Check(counts['Tube'] == 2*(2*tiling*segments + 2*segments), 'the triangles of the tube: outer and inner surface, two rings')
Check(counts['Circular'] == 2*tiling*segments, 'the triangles of the circular section')
Check(counts['Polygon'] == 2*tiling*4, 'the triangles of the polygon')

#every point of the tube at the inner or the outer radius from the deformed axis: in the reference configuration
SC.visualizationSettings.bodies.deformationScaleFactor = 0
data = SC.renderer.GetGraphicsData()
points = np.array(data['triangles']['points'])[Triangles(data, beams['Tube'])].reshape(-1, 3)
radii = np.sqrt(points[:, 1]**2 + points[:, 2]**2) #the tube lies along x at y = 0
Check(len(points) != 0 and np.all((np.abs(radii - outer) < 1e-6) | (np.abs(radii - inner) < 1e-6)), 'the radii of the tube') #float graphics

if not testIsActive:
    SC.visualizationSettings.bodies.deformationScaleFactor = 1
    SC.visualizationSettings.general.circleTiling = 32
    SC.visualizationSettings.bodies.beams.axialTiling = 16
    mbs.SolutionViewer()

exu.Print('failed checks:', failed)
u = counts['Tube'] + failed
exu.Print('solution of beamSectionTubeTest=', u)
exu.sys['testResult'] = u
