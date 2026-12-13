#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  FEMmodel.GetSolidSurfaceFaces and GetSolidSurfacePatches: the faces of the surface and its connected
#           patches, for a block with a cylindrical bore of each of the seven element types (an extruded ring between a
#           circle and a square): the number of faces per type, the seven patches (the bore, the four sides, bottom and
#           top) and one patch without a feature angle, the bore found by its radius with its faces pointing into the
#           bore, the patches together the faces of the surface and the triangles of VolumeToSurfaceElements; two
#           separate blocks (two patches without a feature angle), the surface of an element set and of a mesh of
#           hexahedra and wedges; the default feature angle on tubes of 12 and of 8 facets. The result is the number of passed checks plus 1e-4 times the number of faces of
#           all patches.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-09
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.FEM import FEMmodel, QuadMeshBetweenLines
import exudyn.cMath as cMath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

checks = {} #name: passed
nFaces = 0  #the number of faces of all patches, for the result

def Check(name, condition):
    checks[name] = bool(condition)
    if not condition:
        exu.Print('femSurfacePatchesTest: FAILED:', name)

def BoreBlock(elementType, segments=16, radius=0.3, layers=2):
    """a block 2 x 2 x 1 about the z-axis with a bore of radius: a ring of quads between the circle and the square,
    extruded in layers; the seam of the ring merged"""
    quadratic = elementType in ('Tet10', 'Hex20', 'Wedge15')
    angles = np.linspace(0, 2*np.pi, (2 if quadratic else 1)*segments + 1)
    inner = [[radius*cMath.cos(a), radius*cMath.sin(a)] for a in angles]
    outer = [[cMath.cos(a)/max(abs(cMath.cos(a)), abs(cMath.sin(a))), cMath.sin(a)/max(abs(cMath.cos(a)), abs(cMath.sin(a)))] for a in angles]
    fem = FEMmodel()
    fem.CreateExtrudedMesh(QuadMeshBetweenLines(inner, outer, divisions=1, quadratic=quadratic), layers=layers,
                           height=1., elementType=elementType)
    fem.MergeCoincidentNodes()
    return fem

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the block with a bore: 16 segments, 1 element across the ring, 2 layers
#per type: the faces of the surface, triangles and quadrilaterals, and the faces of a side of the block (a quarter of the
#16 segments times 2 layers); the bore has 16 x 2 faces of the hexahedra, twice as many triangles
expected = {'Tet4': (192, 0, 16), 'Tet10': (192, 0, 16), 'Hex8': (0, 96, 8), 'Hex20': (0, 96, 8),
            'Wedge6': (64, 64, 8), 'Wedge15': (64, 64, 8), 'Pyramid5': (0, 96, 8)}
radius = 0.3
for (elementType, (nTriangles, nQuads, nSide)) in expected.items():
    fem = BoreBlock(elementType, radius=radius)
    points = fem.GetNodePositionsAsArray()
    faces = fem.GetSolidSurfaceFaces()
    faceNodes = [fem.GetSolidElementFaceNodes(faces, nodesPerFace=n) for n in [3, 4, 6, 8]]
    Check(elementType + ': faces', len(faces) == nTriangles + nQuads
          and sum(len(nodes) for nodes in faceNodes) == len(faces))
    Check(elementType + ': triangles and quadrilaterals',
          len(faceNodes[0]) + len(faceNodes[2]) == nTriangles and len(faceNodes[1]) + len(faceNodes[3]) == nQuads)
    fem.VolumeToSurfaceElements()
    Check(elementType + ': VolumeToSurfaceElements', len(fem.GetSurfaceTriangles()) == nTriangles + 2*nQuads)

    patches = fem.GetSolidSurfacePatches()
    nFaces += sum(len(patch) for patch in patches)
    Check(elementType + ': seven patches', len(patches) == 7)
    together = np.vstack(patches)
    Check(elementType + ': the patches are the surface',
          np.array_equal(together[np.lexsort((together[:, 1], together[:, 0]))], faces))
    Check(elementType + ': the patches in the order of their first row',
          all(patches[i][0].tolist() < patches[i + 1][0].tolist() for i in range(len(patches) - 1)))
    sizes = sorted(len(patch) for patch in patches)
    Check(elementType + ': the sides', sizes.count(nSide) == 4)

    #the bore: all nodes at the radius, the faces pointing into the bore
    bores = [patch for patch in patches if np.allclose(np.linalg.norm(
             points[np.unique(fem.GetSolidElementFaceNodes(patch))][:, :2], axis=1), radius)]
    Check(elementType + ': one bore', len(bores) == 1)
    if len(bores) == 1:
        corners = points[fem.GetSolidElementFaceNodes(bores[0])[:, :3]]
        normals = np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])
        Check(elementType + ': the bore points inward', np.all(np.einsum('ij,ij->i', normals[:, :2], corners[:, 0, :2]) < 0)
              and len(bores[0]) == 2*16*(2 if elementType in ('Tet4', 'Tet10') else 1))

    whole = fem.GetSolidSurfacePatches(featureAngle=None)
    Check(elementType + ': one patch without a feature angle', len(whole) == 1 and np.array_equal(whole[0], faces))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#two separate blocks of Hex8: two closed surfaces, 6 plane patches each
fem = FEMmodel()
fem.CreateBlockMesh(size=[1, 1, 1], divisions=(2, 2, 2), elementType='Hex8')
other = FEMmodel()
other.CreateBlockMesh(size=[1, 1, 1], divisions=(2, 2, 2), elementType='Hex8', transformation=exu.HT(translation=[2, 0, 0]))
fem.Merge(other)
patches = fem.GetSolidSurfacePatches()
nFaces += sum(len(patch) for patch in patches)
Check('two blocks: 12 patches', len(patches) == 12 and all(len(patch) == 4 for patch in patches))
whole = fem.GetSolidSurfacePatches(featureAngle=None)
Check('two blocks: two patches without a feature angle', len(whole) == 2 and len(whole[0]) == 24 and len(whole[1]) == 24
      and np.all(whole[0][:, 0] < 8) and np.all(whole[1][:, 0] >= 8))

#the surface of an element set: the first block alone
fem.AddElementSet('first', np.arange(8))
Check('element set', np.array_equal(fem.GetSolidSurfaceFaces('first'), fem.GetSolidSurfaceFaces()[:24]))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#hexahedra and wedges joined at x = 1: the faces between them are not on the surface
fem = FEMmodel()
fem.CreateBlockMesh(size=[1, 1, 1], divisions=(2, 2, 2), elementType='Hex8')
other = FEMmodel()
other.CreateBlockMesh(size=[1, 1, 1], divisions=(2, 2, 2), elementType='Wedge6', transformation=exu.HT(translation=[1, 0, 0]))
fem.Merge(other)
fem.MergeCoincidentNodes()
faces = fem.GetSolidSurfaceFaces()
Check('hexahedra and wedges: faces', len(faces) == 5*4 + 3*4 + 2*8) #5 sides of 4 hexahedron faces, 3 sides of 4 wedge quadrilaterals, 2 of 8 triangles
Check('hexahedra and wedges: none at x = 1', not np.any(np.all(np.isclose(fem.GetNodePositionsAsArray()[
      fem.GetSolidElementFaceNodes(faces, nodesPerFace=4)][:, :, 0], 1.), axis=1)))
patches = fem.GetSolidSurfacePatches()
nFaces += sum(len(patch) for patch in patches)
Check('hexahedra and wedges: 6 patches', len(patches) == 6)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the default feature angle of 36 degrees: a tube of 12 facets (30 degrees) has a round outer and inner patch, a tube
#of 8 facets (45 degrees) one patch per facet
for (facets, nPatches) in [(12, 4), (8, 2 + 2*8)]:
    fem = FEMmodel()
    fem.CreateCylinderMesh(length=1, radius=0.1, innerRadius=0.05, divisions=(facets, 1, 2), elementType='Hex8')
    Check('tube of ' + str(facets) + ' facets: ' + str(nPatches) + ' patches', len(fem.GetSolidSurfacePatches()) == nPatches)

if not testIsActive:
    for (name, passed) in checks.items():
        print(name, passed)

u = float(sum(checks.values()) + 1e-4*nFaces)
exu.Print('femSurfacePatchesTest: passed', sum(checks.values()), 'of', len(checks))
exu.Print('solution of femSurfacePatchesTest=', u)
exu.sys['testResult'] = u
