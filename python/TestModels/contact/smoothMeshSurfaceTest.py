#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  MarkerSuperElementSurface with patchType = 1: smooth triangles over the faces of a mesh, the Gregory
#           triangles of their corners with the angle-weighted normals of the faces at each mesh node. A half ring of
#           Tet4 (a block mesh bent to a bore of radius 0.5), as a linear ObjectGenericODE2, its inner faces the surface:
#           (a) the triangles at each edge agree in position and normal, also after a deformation; the position Jacobian
#               and the rotation Jacobian agree with central differences in the coordinates, and the velocity with the
#               Jacobian times the velocities of the coordinates;
#           (b) a ball oscillating without friction in the bore, held by springs at its outer face, against the same
#               ball in the exact cylinder, with steps of the size of a third of a triangle: on the smooth triangles the
#               contact force follows the exact one closely, as the closest point continues across the edges during
#               the Newton iteration, on the faces it jumps at each edge.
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
from exudyn.FEM import FEMmodel
from exudyn import cMath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

checks = {} #name: passed
(R, thickness, width, angle) = (0.5, 0.05, 0.4, 0.7) #the bore from -angle to angle about the bottom
(rS, theta0, g) = (0.1, 0.4, 9.81)
material = MaterialSolidBasic(density=7800, youngsModulus=2e10, poissonsRatio=0.3)

def BoreMesh():
    """a block of Tet4 bent to a part of a ring about the y-axis: x along the arc, z outward from the radius R; the inner
    faces (z = 0) of its surface, outward of the solid, towards the axis"""
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[2*angle*R, width, thickness], divisions=[12, 2, 1], transformation=exu.HT(translation=[-angle*R, -0.5*width, 0]))
    block = fem.GetNodePositionsAsArray().copy()
    bent = np.array([[(R + z)*cMath.sin(-x/R), y, -(R + z)*cMath.cos(-x/R)] for (x, y, z) in block])
    fem.nodes['Position'] = bent
    triangles = np.array(fem.GetSurfaceTriangles(), dtype=int)
    inner = np.array([np.all(np.abs(block[t, 2]) < 1e-12) for t in triangles])
    return (fem, block, triangles[inner])

def AddBore(mbs, patchType):
    (fem, block, faces) = BoreMesh()
    fem.ComputeMassAndStiffnessMatrices(material)
    [oBody, nodes] = fem.CreateLinearFEMObjectGenericODE2(mbs, color=[0.6, 0.6, 0.8, 1])
    mGround = mbs.AddMarker(MarkerBodyPosition(bodyNumber=mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -0.6], size=2)]),
                                               localPosition=[0, 0, 0]))
    positions = fem.GetNodePositionsAsArray()
    for i in np.nonzero(np.abs(block[:, 2] - thickness) < 1e-12)[0]: #the outer face held by stiff springs
        mNode = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oBody, meshNodeNumbers=[int(i)], weightingFactors=[1]))
        mbs.AddObject(CartesianSpringDamper(markerNumbers=[mGround, mNode], offset=positions[i], stiffness=[1e7]*3, damping=[1e4]*3,
                                            visualization=VCartesianSpringDamper(show=False)))
    mSurface = mbs.AddMarker(MarkerSuperElementSurface(bodyNumber=oBody, faces=faces, patchType=patchType,
                                                       visualization=VMarkerSuperElementSurface(color=[0.6, 0.6, 0.8, 0.5])))
    return (oBody, mSurface, faces)

def EdgeUV(localEdge, t):
    """(u, v) of the point at t along the edge 0-1, 1-2 or 2-0 of the collapsed square xi = u (1 - v), eta = v"""
    (xi, eta) = [(t, 0.), (1 - t, t), (0., 1 - t)][localEdge]
    return (xi/(1 - eta) if eta < 1 else 0., eta)

#(a) the smooth surface of the bore, undeformed and deformed
SC = exu.SystemContainer()
mbs = SC.AddSystem()
(oBody, mSurface, faces) = AddBore(mbs, 1)
mbs.Assemble()
edges = {}
for (i, face) in enumerate(faces):
    for k in range(3):
        (a, b) = (face[k], face[(k + 1) % 3])
        edges.setdefault((min(a, b), max(a, b)), []).append((i, k, a < b))
q0 = np.array(mbs.systemData.GetODE2Coordinates())
rng = np.random.default_rng(1)
deformation = 1e-3*rng.uniform(-1, 1, len(q0)) #a deformation of 1 mm per coordinate, larger than the elastic ones
for (name, q) in [('undeformed', q0), ('deformed', q0 + deformation)]:
    mbs.systemData.SetODE2Coordinates(q)
    (gap, kink) = (0., 0.)
    for sides in edges.values():
        if len(sides) != 2:
            continue
        for s in [0.2, 0.5, 0.8]:
            data = [mbs.GetMarkerSurfaceOutput(mSurface, patch=i, u=EdgeUV(k, s if forward else 1 - s)[0], v=EdgeUV(k, s if forward else 1 - s)[1])
                    for (i, k, forward) in sides]
            gap = max(gap, cMath.norm(data[0]['position'] - data[1]['position']))
            kink = max(kink, cMath.norm(np.cross(data[0]['normal'], data[1]['normal'])))
    exu.Print('(a)', name, ': at the edges the gap', gap, ', the sine of the angle of the normals', kink)
    checks['G0 and G1 across the edges, ' + name] = gap < 1e-14 and kink < 1e-12

#the Jacobians against central differences in the coordinates, and the velocity
(patch, u, v) = (7, 0.3, 0.4)
q = q0 + deformation
mbs.systemData.SetODE2Coordinates(q)
qt = 0.1*rng.uniform(-1, 1, len(q0))
mbs.systemData.SetODE2Coordinates_t(qt)
surface = mbs.GetMarkerSurfaceOutput(mSurface, patch=patch, u=u, v=v, jacobians=True)
columns = surface['coordinates']
(Jpos, Jrot) = (np.array(surface['positionJacobian']), np.array(surface['rotationJacobian']))
h = 1e-6
(errorPosition, errorRotation) = (0., 0.)
for (c, coordinate) in enumerate(columns):
    (qPlus, qMinus) = (q.copy(), q.copy())
    qPlus[coordinate] += h
    qMinus[coordinate] -= h
    mbs.systemData.SetODE2Coordinates(qPlus)
    plus = mbs.GetMarkerSurfaceOutput(mSurface, patch=patch, u=u, v=v)
    mbs.systemData.SetODE2Coordinates(qMinus)
    minus = mbs.GetMarkerSurfaceOutput(mSurface, patch=patch, u=u, v=v)
    errorPosition = max(errorPosition, cMath.norm(Jpos[:, c] - (plus['position'] - minus['position'])/(2*h)))
    errorRotation = max(errorRotation, cMath.norm(Jrot[:, c] - np.cross(surface['normal'], (plus['normal'] - minus['normal'])/(2*h))))
mbs.systemData.SetODE2Coordinates(q)
exu.Print('(a) the Jacobians against central differences: position', errorPosition, ', rotation', errorRotation, 'in', len(columns), 'columns')
checks['the position Jacobian'] = errorPosition < 1e-6
checks['the rotation Jacobian'] = errorRotation < 1e-5
checks['the coordinates of a patch: its 1-ring'] = 3*3 < len(columns) < len(q0)
errorVelocity = cMath.norm(surface['velocity'] - Jpos @ qt[columns])
checks['the velocity equals the Jacobian times the velocities'] = errorVelocity < 1e-8*cMath.norm(surface['velocity'])

#(b) a ball released at theta0 from the bottom of the bore, without friction, on the exact cylinder, on the faces and
#    on the smooth triangles
period = 2*np.pi*cMath.sqrt((R - rS)/g)*(1 + theta0**2/16 + 11*theta0**4/3072)
forces = {}
viewers = []
for case in ['exact', 'faces', 'smooth']:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    if case == 'exact':
        ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -0.6], size=2)])
        mSurface = mbs.AddMarker(MarkerRigidSurface(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground)),
                                                    patches=surfaces.SurfaceMatrix([surfaces.CylinderPatch([0, 0, 0], R, [-0.5*width, 0.5*width],
                                                    angleRange=[0.5*np.pi - angle, 0.5*np.pi + angle], rotationMatrix=RotationMatrixX(-0.5*np.pi), inward=True)]),
                                                    visualization=VMarkerRigidSurface(color=[0.6, 0.6, 0.8, 0.5])))
    else:
        (oBody, mSurface, faces) = AddBore(mbs, 1 if case == 'smooth' else 0)
    ball = mbs.CreateMassPoint(referencePosition=[(R - rS)*cMath.sin(theta0), 0.05, -(R - rS)*cMath.cos(theta0)], mass=1, gravity=[0, 0, -g],
                               graphicsDataList=[graphics.Sphere(radius=rS, color=graphics.color.red, nTiles=16)])
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=6, initialCoordinates=[-1, 0.5, 0.5, 0, 0, 0]))
    contact = mbs.AddObject(ObjectContactSphereSurface(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=ball)), mSurface],
                                                       nodeNumber=nData, sphereRadius=rS, contactStiffness=1e4, contactDamping=200))
    sForce = mbs.AddSensor(SensorObject(objectNumber=contact, outputVariableType=exu.OutputVariableType.Force, storeInternal=True,
                                        writeToFile=False))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.endTime = 0.5*period
    settings.timeIntegration.numberOfSteps = 500
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive #for the SolutionViewer
    settings.solution.file.writePeriod = settings.timeIntegration.endTime/200
    settings.solution.sensors.writePeriod = settings.timeIntegration.endTime/500
    mbs.SolveDynamic(settings)
    forces[case] = np.array([cMath.norm(f) for f in mbs.GetSensorStoredData(sForce)[:, 1:4]])
    viewers.append((SC, mbs))

mg = 1*g
deviationSmooth = float(np.max(np.abs(forces['smooth'] - forces['exact'])))/mg
deviationFaces = float(np.max(np.abs(forces['faces'] - forces['exact'])))/mg
exu.Print('(b) the largest difference of the contact force to the exact bore, over m g: smooth', deviationSmooth, ', faces', deviationFaces)
checks['the force on the smooth triangles close to the exact one, without peaks at the edges'] = deviationSmooth < 0.01
checks['the force on the smooth triangles without the jumps of the faces'] = deviationSmooth < 0.2*deviationFaces

if not testIsActive:
    for (SC, mbsv) in viewers:
        SC.visualizationSettings.openGL.light0.shadow = 0.3
        SC.visualizationSettings.nodes.show = False
        mbsv.SolutionViewer()

for (name, passed) in checks.items():
    if not passed:
        exu.Print('smoothMeshSurfaceTest: FAILED:', name)
u = float(sum(checks.values()) + round(deviationSmooth, 4) + round(deviationFaces, 3))
exu.Print('solution of smoothMeshSurfaceTest=', u)
exu.sys['testResult'] = u
