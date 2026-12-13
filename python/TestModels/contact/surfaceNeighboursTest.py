#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The neighbours of the patches of the surface markers, across which the contacts continue their closest
#           point: (1) a cube of six plane patches on MarkerRigidSurface, each edge with its neighbour; (2) a drum as
#           surfaces.SmoothTriangleMesh, open at its ends: the edges at the ends and the collapsed edges of the
#           triangles without neighbour; (3) the faces of a block of Tet4 on MarkerSuperElementSurface, a closed
#           surface; (4) the elements of a plate of 2 x 2 ObjectANCFThinPlate on MarkerShellSurface. Each neighbour
#           has the patch as its neighbour across an edge with the same middle point. The result is the number of
#           failed checks plus the number of edges with a neighbour in the four cases.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-02
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.surfaces as surfaces
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
from exudyn.shells import ShellMesh
from exudyn import cMath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('surfaceNeighboursTest: FAILED: ' + message)
        failed += 1

def EdgeUV(edge, t):
    """the parameters of the point at t along the edge u = 0, u = 1, v = 0, v = 1 (0 to 3)"""
    return (float(edge), t) if edge < 2 else (t, float(edge - 2))

def Neighbours(mbs, marker, numberOfPatches, name):
    """the neighbours of all patches, checked: each neighbour has the patch as its neighbour across an edge with the
    same middle point; returns the number of edges with a neighbour and of the patches without any"""
    neighbours = [mbs.GetMarkerSurfaceOutput(marker, patch=i, u=0.5, v=0.5)['neighbours'] for i in range(numberOfPatches)]
    count = 0
    for (i, nb) in enumerate(neighbours):
        for (e, n) in enumerate(nb):
            if n < 0:
                continue
            count += 1
            middle = mbs.GetMarkerSurfaceOutput(marker, patch=i, u=EdgeUV(e, 0.5)[0], v=EdgeUV(e, 0.5)[1])['position']
            matches = [f for f in range(4) if neighbours[n][f] == i and not (n == i and f == e) and
                       cMath.norm(mbs.GetMarkerSurfaceOutput(marker, patch=n, u=EdgeUV(f, 0.5)[0], v=EdgeUV(f, 0.5)[1])['position'] - middle) < 1e-10]
            Check(len(matches) == 1, name + ': patch ' + str(i) + ', edge ' + str(e) + ': the neighbour ' + str(n) + ' has it across one edge')
    return count

counts = []
#(1) a cube of side 1 of six plane patches, the normals outward
SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround()
mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))
cube = [surfaces.PlanePatch([0, 0, 0], [0, 1, 0], [1, 0, 0]), surfaces.PlanePatch([0, 0, 1], [1, 0, 0], [0, 1, 0]),
        surfaces.PlanePatch([0, 0, 0], [1, 0, 0], [0, 0, 1]), surfaces.PlanePatch([0, 1, 0], [0, 0, 1], [1, 0, 0]),
        surfaces.PlanePatch([0, 0, 0], [0, 0, 1], [0, 1, 0]), surfaces.PlanePatch([1, 0, 0], [0, 1, 0], [0, 0, 1])]
mCube = mbs.AddMarker(MarkerRigidSurface(markerNumber=mGround, patches=surfaces.SurfaceMatrix(cube)))

#(2) a drum of radius 0.1 about the x-axis, 24 x 2 quads of two triangles, open at its ends
(R, width, nAround, nAlong) = (0.1, 0.1, 24, 2)
points = np.array([[x, R*cMath.cos(phi), R*cMath.sin(phi)] for x in np.linspace(-0.5*width, 0.5*width, nAlong + 1)
                   for phi in np.linspace(0, 2*np.pi, nAround, endpoint=False)])
triangles = []
for i in range(nAlong):
    for j in range(nAround):
        (a, b, c, d) = (i*nAround + j, i*nAround + (j + 1) % nAround, (i + 1)*nAround + (j + 1) % nAround, (i + 1)*nAround + j)
        triangles += [[a, b, c], [a, c, d]]
mDrum = mbs.AddMarker(MarkerRigidSurface(markerNumber=mGround, patches=surfaces.SmoothTriangleMesh(points, np.array(triangles))))

#(3) the faces of a block of Tet4, a closed surface
fem = FEMmodel()
fem.CreateBlockMesh(size=[1, 1, 1], divisions=[2, 2, 2])
fem.VolumeToSurfaceElements()
[block, meshNodes] = CreateSolidFEM(mbs, fem, mbs.AddMaterial(MaterialSolidBasic(density=1000, youngsModulus=1e7, poissonsRatio=0.3)))
faces = fem.GetSurfaceTriangles()
mFaces = mbs.AddMarker(MarkerSuperElementSurface(bodyNumber=block, faces=faces))

#(4) a plate of 2 x 2 elements
plate = ShellMesh(vertices=[[0,0,0],[1,0,0],[1,1,0],[0,1,0]], numberOfElementsX=2, numberOfElementsY=2,
                  youngsModulus=2e9, poissonsRatio=0.3, density=1000, thickness=0.01)
plate.CreateANCFThinPlateElements(mbs)
mPlate = mbs.AddMarker(MarkerShellSurface(bodyNumbers=plate.elementNumbers))
mbs.Assemble()

for (name, marker, numberOfPatches, expected) in [('cube', mCube, 6, 24), ('drum', mDrum, len(triangles), 3*len(triangles) - 2*nAround),
                                                    ('Tet4 faces', mFaces, len(faces), 3*len(faces)), ('plate', mPlate, 4, 8)]:
    count = Neighbours(mbs, marker, numberOfPatches, name)
    exu.Print('(' + name + ')', count, 'edges with a neighbour, of', 4*numberOfPatches)
    Check(count == expected, name + ': ' + str(expected) + ' edges with a neighbour, not ' + str(count))
    counts.append(count)
#the collapsed edge v = 1 of a triangle has none
Check(mbs.GetMarkerSurfaceOutput(mDrum, patch=0, u=0.5, v=0.5)['neighbours'][3] == -1, 'the collapsed edge of a triangle has no neighbour')

exu.Print('surfaceNeighboursTest: failed checks:', failed)
result = failed + sum(counts)
exu.Print('solution of surfaceNeighboursTest=', result)
exu.sys['testResult'] = result
