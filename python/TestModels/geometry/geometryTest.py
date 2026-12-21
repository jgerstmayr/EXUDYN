#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  exudyn.geometry on netgen.occ: parts generated in the script (Box, Cylinder, Cone, Sphere, Torus,
#           ExtrudePolygon, RevolvePolygon, booleans, Fillet, Move, Rotate) against their analytic volumes and
#           centers; the entity table (surface and curve types, normals, axes, radii) and the queries with Expect,
#           Sorted, the set operations, ofFaces and ofSolids; names through SaveSTEP and ImportSTEP and through
#           ToDict and FromDict with the same ids, shapes in meters and millimeters; MassProperties; the guard of
#           Fillet (two fillets meeting on a face refused, a fillet next to a short facet made); the tessellation
#           (closed and outward: its volume) and GraphicsData; a rigid body from RigidBodyParameters with a revolute joint on
#           the axis of a named bore, simulated as a pendulum; GeometryScene with an explosion view.
#           The result is the period of the pendulum in seconds plus the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-19
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
import numpy as np
import os
import tempfile
import shutil
import netgen.occ #noqa: F401 - needs netgen; the test suite skips the model without it
import exudyn.geometry as eg
from exudyn.itemInterface import SensorBody

pi = np.pi
testIsActive = exu.sys.get('testIsActive', False)   #True only while a runner runs this file
failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('geometryTest: FAILED: ' + message)
        failed += 1

def Raises(function, message):
    try:
        function()
    except ValueError:
        return
    Check(False, message + ' raises no ValueError')

def Near(a, b, tol=1e-9):
    return np.max(np.abs(np.array(a, dtype=float) - np.array(b, dtype=float))) <= tol*max(1., np.max(np.abs(b)))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#a link: a plate with two bores, generated in the script
a, b, t, r = 0.2, 0.04, 0.01, 0.006
link = eg.Box([0, 0, 0], [a, b, t], name='link')
for x in [0.02, a - 0.02]:
    link = link - eg.Cylinder([x, b/2, 0], [0, 0, 1], r, t)
Check(Near(link.Volume(), a*b*t - 2*pi*r**2*t), 'the volume of the link')
counts = link.Summary()['counts']
Check(counts == {'solids': 1, 'faces': 8, 'edges': 18}, 'the counts of the link ' + str(counts))

bores = link.Faces(surfaceType='cylinder', axis=[0, 0, 1], radius=r).Expect(2)
bores.Sorted('x')[0].Name('boreLeft')
bores.Sorted('-x')[0].Name('boreRight')
link.Faces(normal=[0, 0, -1]).Expect(1).Name('bottom')
link.Faces(extreme='max z').Expect(1).Name('top')
point, axis = link.Faces(name='boreLeft').Axis()
Check(Near(point, [0.02, b/2, t/2]) and Near(np.abs(axis), [0, 0, 1]), 'the axis of boreLeft')
Check(Near(link.Faces(name='boreRight').Radius(), r), 'the radius of boreRight')
Check(Near(link.Faces(name='top').Normal(), [0, 0, 1]), 'the normal of top')
Check(len(link.Faces(name='bore*')) == 2, 'the names with a wildcard')
Check(link.Faces(inBox=([0, 0, 0], [0.04, b, t])).Types() == ['plane', 'cylinder'], 'inBox: the left end and the left bore')
Check(link.Faces(near=[a, b/2, t/2]).Types() == ['plane'], 'near finds the end face')
circles = link.Edges(curveType='circle', radius=r).Expect(4)
Check(len(link.Edges(ofFaces=link.Faces(name='top'))) == 6, 'the edges of top: 4 lines and 2 circles')
Check(len(circles & link.Edges(ofFaces=link.Faces(name='top'))) == 2, 'the set operation &')
Check(len(link.Faces() - link.Faces(name='bore*')) == 6, 'the set operation -')
Check(len(link.Edges(direction=[1, 0, 0])) == 4, 'the lines along x')
Raises(lambda: link.Faces(surfaceType='cylinder').Expect(3), 'Expect with a wrong count')
Raises(lambda: link.Faces(surfaceType='cylindrical'), 'an unknown surface type')
Check('boreLeft' in link.Describe() and "Geometry 'link'" in link.Describe(), 'the text of Describe')

#mass properties: about the center of mass
inertia = link.MassProperties(density=7850)
Check(Near(inertia.mass, 7850*link.Volume()), 'the mass')
Check(Near(inertia.COM(), [a/2, b/2, t/2]), 'the center of mass')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#saving: STEP (in mm) and the dict (BREP text with the attributes), both with the names and the same ids
tempDir = tempfile.mkdtemp()
try:
    fileName = os.path.join(tempDir, 'link.STEP') #upper case, as SolidWorks writes it
    link.SaveSTEP(fileName)
    linkSTEP = eg.ImportSTEP(fileName)
    Check(Near(linkSTEP.Volume(), link.Volume(), 1e-7), 'the volume after STEP')
    Check(linkSTEP.fileUnit == 0.001, 'STEP is written in mm')
    Check(linkSTEP.Faces(name='boreLeft').Ids() == link.Faces(name='boreLeft').Ids(), 'the ids after STEP')
    Check(linkSTEP.Solids(name='link').Ids() == [0], 'the name of the solid after STEP')
finally:
    shutil.rmtree(tempDir, ignore_errors=True)
linkDict = eg.FromDict(link.ToDict())
Check(linkDict.Faces(name='boreRight').Ids() == link.Faces(name='boreRight').Ids(), 'the ids after ToDict')
Check(Near(linkDict.Volume(), link.Volume()), 'the volume after ToDict')
Raises(lambda: eg.FromDict({'brep': ''}), 'FromDict of another dict')
#a dict of a BREP text in meters (lengthUnit 1) is scaled to the unit of the backend
d = link.ToDict()
Check(d['lengthUnit'] == link.backend.lengthUnit, 'the unit of the BREP text')
dMeters = dict(d, lengthUnit=1., brep=link.backend.ToBREP(link.backend.Scale(link.shape, link.backend.lengthUnit)))
Check(Near(eg.FromDict(dMeters).Volume(), link.Volume()), 'FromDict of a BREP text in meters')

#netgen.occ shapes built in meters or millimeters
Check(Near(eg.Geometry(netgen.occ.Box((0, 0, 0), (0.1, 0.02, 0.01))).Volume(), 2e-5), 'a shape in meters')
Check(Near(eg.Geometry(netgen.occ.Box((0, 0, 0), (100, 20, 10)), unit=0.001).Volume(), 2e-5), 'a shape in mm')
Check(Near(link.BoundingBox()[1], [0.2, 0.04, 0.01]) and Near(link.Faces(name='boreLeft').Radius(), 0.006),
      'lengths in meters')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#generated parts against their analytic volumes
Check(Near(eg.Sphere([1, 2, 3], 0.5).Volume(), 4/3*pi*0.5**3), 'the sphere')
cone = eg.Cone([0, 0, 0], [1, 0, 0], 0.02, 0.01, 0.05)
Check(Near(cone.Volume(), pi*0.05/3*(0.02**2 + 0.02*0.01 + 0.01**2)), 'the cone')
Check(Near(cone.Faces(surfaceType='cone').Radius(), 0.02) and Near(np.abs(cone.Faces(surfaceType='cone').Axis()[1]), [1, 0, 0]),
      'the radius and the axis of the cone')
torus = eg.Torus([0, 0, 0.1], [0, 1, 0], 0.05, 0.01)
Check(Near(torus.Volume(), 2*pi**2*0.05*0.01**2), 'the torus')
Check(torus.Faces().Types() == ['torus'] and Near(torus.Faces().Radius(), 0.05), 'the type and radius of the torus')
#an L profile, clockwise: the polygon is turned, the names stay at their edges
lProfile = eg.ExtrudePolygon([[0, 0], [0, 0.05], [0.01, 0.05], [0.01, 0.01], [0.1, 0.01], [0.1, 0]], height=0.3,
                             edgeNames=['back', None, None, None, None, 'bottom'])
Check(Near(lProfile.Volume(), (0.1*0.01 + 0.01*0.04)*0.3), 'the L profile')
Check(Near(lProfile.Faces(name='bottom').Expect(1).Normal(), [0, -1, 0]), 'the face bottom of the L profile')
Check(Near(lProfile.Faces(name='back').Expect(1).Normal(), [-1, 0, 0]), 'the face back of the L profile')
plateWithHole = eg.ExtrudePolygon([[0, 0], [1, 0], [1, 1], [0, 1]], 0.1, holes=[[[0.2, 0.2], [0.2, 0.4], [0.4, 0.4], [0.4, 0.2]]])
Check(Near(plateWithHole.Volume(), 0.96*0.1), 'the hole, drawn in either sense, is cut')
ring = eg.RevolvePolygon([[0.04, 0], [0.05, 0], [0.05, 0.01], [0.04, 0.01]])
Check(Near(ring.Volume(), pi*(0.05**2 - 0.04**2)*0.01), 'the ring')
moved = link.Move([1, 0, 0]).Rotate([0, 0, 0], [0, 0, 1], pi/2)
Check(Near(moved.MassProperties(1).COM(), [-b/2, 1 + a/2, t/2]), 'Move and Rotate (radians)')
Check(len(moved.Faces(name='bore*')) == 2, 'the names after Move and Rotate')
filleted = link.Fillet(link.Edges(direction=[0, 0, 1], inBox=([a - 0.001, -1, -1], [1, 1, 1])), 0.004)
Check(Near(filleted.Volume(), link.Volume() - 2*(1 - pi/4)*0.004**2*t), 'the fillet of two edges')
Check(len(filleted.Faces(name='fillet')) == 2 and len(filleted.Faces(name='boreRight')) == 1, 'the names after the fillet')
#the guard of Fillet: two roundings that meet on a face crash OCC and are refused, other edges of the faces do not
#matter: a fillet next to a facet of 8.6 mm at the end of the edge
d = 0.0086/np.sqrt(2)
faceted = eg.ExtrudePolygon([[0, 0], [0.5, 0], [0.5, 1.0], [d, 1.0], [0, 1.0 - d]], 0.3)
filletedFacet = faceted.Fillet(faceted.Edges(direction=[0, 1, 0], inBox=([-0.01, -0.01, 0.29], [0.01, 2, 0.31])), 0.04)
Check(Near(filletedFacet.Volume(), faceted.Volume() - (1 - pi/4)*0.04**2*(1 - d), 1e-5), 'the fillet next to a short facet')
Raises(lambda: link.Fillet(link.Edges(direction=[0, 0, 1], inBox=([a - 0.001, -1, -1], [1, 1, 1])), b/2),
       'two fillets that meet on the end face')
Raises(lambda: link.Fillet(link.Edges(direction=[0, 0, 1], inBox=([a - 0.001, -1, -1], [1, 1, 1])), 0.03), 'a fillet larger than the end face')
Raises(lambda: link.Fillet(link.Edges(direction=[1, 0, 0], inBox=([-1, -1, t - 0.001], [1, 0.001, 1])), 1.5*t),
       'a fillet larger than the side face, refused by OCC')
Raises(lambda: eg.Cone([0, 0, 0], [0, 0, 1], 0.1, 0.1, 1), 'a cone with equal radii')
Raises(lambda: eg.Box([0, 0, 0], [1, 0, 1]), 'a flat box')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#the tessellation: closed and outward oriented, with the normals of the surface
tessellation = link.Tessellate()
p = tessellation['points'][tessellation['triangles']]
volume = np.sum(np.einsum('ij,ij->i', p[:, 0], np.cross(p[:, 1], p[:, 2])))/6
#1e-3: netgen.occ before 6.2.2608 tessellates with its own fineness (3e-4 here); a reversed face errs by far more
Check(abs(volume - link.Volume()) < 1e-3*link.Volume(), 'the volume of the tessellation')
Check(set(tessellation['faceIds']) == set(range(8)), 'every face is tessellated')
radial = tessellation['normals'][tessellation['triangles'][tessellation['faceIds'] == link.Faces(name='boreLeft').Ids()[0]].flatten()]
Check(np.allclose(radial[:, 2], 0., atol=1e-12) and np.allclose(np.linalg.norm(radial, axis=1), 1.), 'the normals in the bore')
gData = link.GraphicsData(faceColors={'bore*': [1, 0, 0, 1]})
Check(gData['type'] == 'TriangleList' and len(gData['edges']) > 0, 'the GraphicsData with edges')
Check(np.sum(np.all(gData['colors'].reshape(-1, 4) == [1, 0, 0, 1], axis=1)) > 0, 'the color of the bores')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#the scene of the viewer: a part per solid of a compound of two solids, with an explosion view
scene = eg.GeometryScene(link + link.Move([0, 0, t]), parts='solids')
Check(len(scene.parts) == 1, 'the fused links are one solid')
scene = eg.GeometryScene([link, ring], parts='geometries')
scene.explode = 0.5
scene.Update()
Check(len(scene.parts) == 2 and scene.mbs.systemData.NumberOfObjects() == 2, 'a ground object per part')
#a geometry built in a script has no assembly parts: parts='parts' shows its solids
Check(link.Parts() == [] and linkDict.Parts() == [], 'no parts of a generated geometry')
Check(len(eg.GeometryScene(link, parts='parts').parts) == 1, 'parts falls back to the solids')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#a pendulum: the link as a rigid body on a revolute joint at the axis of boreLeft
SC = exu.SystemContainer()
mbs = SC.AddSystem()
g = 9.81
oGround = mbs.CreateGround()
body = mbs.CreateRigidBody(**link.RigidBodyParameters(density=7850), gravity=[0, -g, 0])
jointPoint, jointAxis = link.Faces(name='boreLeft').Axis()
mbs.CreateRevoluteJoint(itemNumbers=[oGround, body], position=jointPoint, axis=jointAxis, axisRadius=r, axisLength=t)
sPos = mbs.AddSensor(SensorBody(bodyNumber=body, storeInternal=True, outputVariableType=exu.OutputVariableType.Position))
mbs.Assemble()
simulationSettings = exu.SimulationSettings()
endTime = 2.
simulationSettings.timeIntegration.numberOfSteps = 4000
simulationSettings.timeIntegration.endTime = endTime
simulationSettings.timeIntegration.verboseMode = 0
simulationSettings.solution.file.write = not testIsActive
mbs.SolveDynamic(simulationSettings)
if not testIsActive:
    mbs.SolutionViewer()
#the period of the swing from the horizontal: twice the time between two passes of the center of mass below the joint
data = mbs.GetSensorStoredData(sPos)
dx = data[:, 1] - jointPoint[0]
passes = np.nonzero(np.sign(dx[:-1]) != np.sign(dx[1:]))[0]
times = [data[k, 0] - dx[k]*(data[k + 1, 0] - data[k, 0])/(dx[k + 1] - dx[k]) for k in passes]
period = 2*(times[1] - times[0]) if len(times) >= 2 else 0.
Check(len(times) >= 2, 'the pendulum swings')
inertiaJoint = inertia.InertiaCOM()[2, 2] + inertia.mass*(a/2 - 0.02)**2
period0 = 2*pi*np.sqrt(inertiaJoint/(inertia.mass*g*(a/2 - 0.02)))
exu.Print('period', period, ', small oscillations', period0)
Check(abs(period/period0 - 1.1803406) < 1e-4, 'the period of the swing from the horizontal: 1.1803406 times that of '
      'small oscillations (the complete elliptic integral)')

exu.Print('failed checks:', failed)
u = period + failed
exu.Print('solution of geometryTest=', u)
exu.sys['testResult'] = u
