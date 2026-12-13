#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The smooth surface over a triangle mesh, surfaces.SmoothTriangleMesh: one Gregory triangle per triangle,
#           through the points with the normals there, tangent plane continuous (G1) across the edges.
#           (a) the triangles of a sphere (an icosahedron subdivided once): the positions and the normals of the two
#               triangles at every edge agree, the normals at the points are the given ones, the derivatives agree with
#               central differences, the distance to the sphere is a fraction of that of the flat triangles; with the
#               normal of the face at all corners a patch is the flat triangle;
#           (b) a ball oscillating without friction in a horizontal bore of 24 x 2 triangles, against the same ball in
#               the exact cylinder: on the smooth triangles the contact force follows the exact one closely, on the
#               flat triangles it jumps at each edge.
#           The result is the number of passed checks plus the largest force differences.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-01
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import exudyn.surfaces as surfaces
from exudyn import cMath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

checks = {} #name: passed

def Icosphere(radius):
    """the points and triangles of an icosahedron subdivided once, on the sphere: points of 5 and of 6 triangles"""
    t = (1 + cMath.sqrt(5))/2
    p = [[-1, t, 0], [1, t, 0], [-1, -t, 0], [1, -t, 0], [0, -1, t], [0, 1, t], [0, -1, -t], [0, 1, -t],
         [t, 0, -1], [t, 0, 1], [-t, 0, -1], [-t, 0, 1]]
    faces = [[0, 11, 5], [0, 5, 1], [0, 1, 7], [0, 7, 10], [0, 10, 11], [1, 5, 9], [5, 11, 4], [11, 10, 2], [10, 7, 6], [7, 1, 8],
             [3, 9, 4], [3, 4, 2], [3, 2, 6], [3, 6, 8], [3, 8, 9], [4, 9, 5], [2, 4, 11], [6, 2, 10], [8, 6, 7], [9, 8, 1]]
    p = [np.array(x, dtype=float)/cMath.norm(x) for x in p]
    middle = {}
    def Middle(a, b):
        key = (min(a, b), max(a, b))
        if key not in middle:
            m = p[a] + p[b]
            p.append(m/cMath.norm(m))
            middle[key] = len(p) - 1
        return middle[key]
    triangles = []
    for (a, b, c) in faces:
        (ab, bc, ca) = (Middle(a, b), Middle(b, c), Middle(c, a))
        triangles += [[a, ab, ca], [b, bc, ab], [c, ca, bc], [ab, bc, ca]]
    return (radius*np.array(p), np.array(triangles))

def EdgeUV(localEdge, t):
    """(u, v) of the point at t along the edge 0-1, 1-2 or 2-0 of the collapsed square xi = u (1 - v), eta = v"""
    (xi, eta) = [(t, 0.), (1 - t, t), (0., 1 - t)][localEdge]
    return (xi/(1 - eta) if eta < 1 else 0., eta)

#(a) the sphere of radius 1
(points, triangles) = Icosphere(1.)
smooth = exu.cUtilities.Surface(surfaces.SmoothTriangleMesh(points, triangles))
normals = surfaces.TriangleMeshNormals(points, triangles)
edges = {}
for (i, triangle) in enumerate(triangles):
    for k in range(3):
        (a, b) = (triangle[k], triangle[(k + 1) % 3])
        edges.setdefault((min(a, b), max(a, b)), []).append((i, k, a < b))
(gap, kink) = (0., 0.)
for sides in edges.values():
    for s in np.linspace(0.05, 0.95, 7):
        data = [smooth.Evaluate(i, *EdgeUV(k, s if forward else 1 - s)) for (i, k, forward) in sides]
        gap = max(gap, cMath.norm(data[0]['position'] - data[1]['position']))
        kink = max(kink, cMath.norm(np.cross(data[0]['normal'], data[1]['normal'])))
exu.Print('(a) at the edges: the gap', gap, ', the sine of the angle of the normals', kink)
checks['all edges shared by two triangles'] = all(len(sides) == 2 for sides in edges.values())
checks['G0 and G1 across the edges'] = gap < 1e-14 and kink < 1e-13
checks['the normals at the points'] = max(cMath.norm(smooth.Evaluate(i, u, v)['normal'] - normals[triangle[k]])
                                          for (i, triangle) in enumerate(triangles) for (k, (u, v)) in enumerate([(0, 0), (1, 0), (0.3, 1)])) < 1e-13

h = 1e-5
derivativeErrors = []
for (u, v) in [(0.3, 0.4), (0.8, 0.1), (0.1, 0.9)]:
    d = smooth.Evaluate(3, u, v)
    Difference = lambda key, du, dv: (smooth.Evaluate(3, u + du, v + dv)[key] - smooth.Evaluate(3, u - du, v - dv)[key])/(2*h)
    derivativeErrors += [cMath.norm(d['r_u'] - Difference('position', h, 0)), cMath.norm(d['r_v'] - Difference('position', 0, h)),
                         cMath.norm(d['r_uu'] - Difference('r_u', h, 0)), cMath.norm(d['r_uv'] - Difference('r_u', 0, h)),
                         cMath.norm(d['r_vv'] - Difference('r_v', 0, h)), cMath.norm(d['normal_u'] - Difference('normal', h, 0)),
                         cMath.norm(d['normal_v'] - Difference('normal', 0, h))]
checks['the derivatives against central differences'] = max(derivativeErrors) < 1e-8

samples = [(0.3, 0.3), (0.5, 0.5), (0.7, 0.2), (0.2, 0.6)]
radialSmooth = max(abs(cMath.norm(smooth.Position(i, u, v)) - 1) for i in range(len(triangles)) for (u, v) in samples)
faceNormals = [np.cross(points[b] - points[a], points[c] - points[a]) for (a, b, c) in triangles]
flat = exu.cUtilities.Surface(surfaces.SurfaceMatrix([surfaces.GregoryTrianglePatch(points[t], [n]*3) for (t, n) in zip(triangles, faceNormals)]))
radialFlat = max(abs(cMath.norm(flat.Position(i, u, v)) - 1) for i in range(len(triangles)) for (u, v) in samples)
linear = max(cMath.norm(flat.Position(i, u, v) - (points[t[0]] + u*(1 - v)*(points[t[1]] - points[t[0]]) + v*(points[t[2]] - points[t[0]])))
             for (i, t) in enumerate(triangles) for (u, v) in samples)
exu.Print('(a) the largest distance to the sphere: smooth', radialSmooth, ', flat', radialFlat)
checks['closer to the sphere than the flat triangles'] = radialSmooth < 0.1*radialFlat
checks['the face normal at all corners gives the flat triangle'] = linear < 1e-14

#(b) a ball of radius 0.1 in a horizontal bore of radius 0.5 along y, released at theta0 from the bottom, without
#    friction, on the exact cylinder, on the smooth and on the flat triangles of 24 points around
(R, rS, theta0, g) = (0.5, 0.1, 0.4, 9.81)
L = R - rS
nAround = 24
meshPoints = np.array([[R*cMath.sin(2*np.pi*i/nAround), y, -R*cMath.cos(2*np.pi*i/nAround)] for y in [-0.3, 0, 0.3] for i in range(nAround)])
meshTriangles = []
for j in range(2):
    for i in range(nAround):
        (a, b, c, d) = (j*nAround + i, j*nAround + (i + 1) % nAround, (j + 1)*nAround + (i + 1) % nAround, (j + 1)*nAround + i)
        meshTriangles += [[a, b, c], [a, c, d]] #counterclockwise about the inward normal
meshTriangles = np.array(meshTriangles)
inward = np.array([[-x, 0, -z] for (x, y, z) in meshPoints])/R
checks['the bore triangles oriented inward'] = all(np.cross(meshPoints[b] - meshPoints[a], meshPoints[c] - meshPoints[a]) @ inward[a] > 0
                                                   for (a, b, c) in meshTriangles)
bores = {'exact': surfaces.SurfaceMatrix([surfaces.CylinderPatch([0, 0, 0], R, [-0.3, 0.3], rotationMatrix=RotationMatrixX(-0.5*np.pi), inward=True)]),
         'smooth': surfaces.SmoothTriangleMesh(meshPoints, meshTriangles, inward),
         'flat': surfaces.SurfaceMatrix([surfaces.GregoryTrianglePatch(meshPoints[t], [np.cross(meshPoints[t[1]] - meshPoints[t[0]],
                                                                                              meshPoints[t[2]] - meshPoints[t[0]])]*3)
                                         for t in meshTriangles])}
period = 2*np.pi*cMath.sqrt(L/g)*(1 + theta0**2/16 + 11*theta0**4/3072)
forces = {}
viewers = []
for (name, patches) in bores.items():
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -0.6], size=2)])
    mBore = mbs.AddMarker(MarkerRigidSurface(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground)), patches=patches,
                                             visualization=VMarkerRigidSurface(color=[0.6, 0.6, 0.8, 0.5])))
    ball = mbs.CreateMassPoint(referencePosition=[L*cMath.sin(theta0), 0.1, -L*cMath.cos(theta0)], mass=1, gravity=[0, 0, -g],
                               graphicsDataList=[graphics.Sphere(radius=rS, color=graphics.color.red, nTiles=16)])
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=6, initialCoordinates=[-1, 0.5, 0.5, 0, 0, 0]))
    contact = mbs.AddObject(ObjectContactSphereSurface(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=ball)), mBore],
                                                       nodeNumber=nData, sphereRadius=rS, contactStiffness=1e4, contactDamping=200))
    sForce = mbs.AddSensor(SensorObject(objectNumber=contact, outputVariableType=exu.OutputVariableType.Force, storeInternal=True,
                                        writeToFile=False))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.endTime = 0.5*period
    settings.timeIntegration.numberOfSteps = 2000
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive #for the SolutionViewer
    settings.solution.file.writePeriod = settings.timeIntegration.endTime/200
    settings.solution.sensors.writePeriod = settings.timeIntegration.endTime/2000
    mbs.SolveDynamic(settings)
    forces[name] = np.array([cMath.norm(f) for f in mbs.GetSensorStoredData(sForce)[:, 1:4]])
    viewers.append((SC, mbs))

mg = 1*g
deviationSmooth = float(np.max(np.abs(forces['smooth'] - forces['exact'])))/mg
deviationFlat = float(np.max(np.abs(forces['flat'] - forces['exact'])))/mg
exu.Print('(b) the largest difference of the contact force to the exact bore, over m g: smooth', deviationSmooth, ', flat', deviationFlat)
checks['the force on the smooth triangles close to the exact one'] = deviationSmooth < 0.1
checks['the force on the smooth triangles without the jumps of the flat ones'] = deviationSmooth < 0.2*deviationFlat

if not testIsActive:
    for (SC, mbsv) in viewers:
        SC.visualizationSettings.openGL.light0.shadow = 0.3
        SC.visualizationSettings.nodes.show = False
        mbsv.SolutionViewer()

for (name, passed) in checks.items():
    if not passed:
        exu.Print('smoothTriangleMeshTest: FAILED:', name)
u = float(sum(checks.values()) + round(deviationSmooth, 4) + round(deviationFlat, 3))
exu.Print('solution of smoothTriangleMeshTest=', u)
exu.sys['testResult'] = u
