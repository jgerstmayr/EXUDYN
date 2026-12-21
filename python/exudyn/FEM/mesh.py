#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  Node selection, surfaces, node weights, solid elements and faces, placing, merging and tying meshes: the methods of FEMmodel
#           (the mixin _MeshMixin) and the surface helpers.
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2020-03-10 (created as FEM.py), 2026-11-25 (the package exudyn.FEM)
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
import exudyn.cMath as cMath
from exudyn.graphicsDataUtilities import ComputeTriangleArea
import numpy as np

#the colors of the materials of a mesh without a color of their own (GetSurfaceFaceColors), in the order of the materials
_materialColors = [(0.9, 0.4, 0.4, 1.), (0.4, 0.75, 0.4, 1.), (0.4, 0.5, 0.9, 1.), (0.9, 0.75, 0.3, 1.),
                   (0.35, 0.8, 0.85, 1.), (0.75, 0.45, 0.85, 1.), (0.6, 0.6, 0.6, 1.)]

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    ]

def _ConvertHexToTrigs(nodeNumbers):
    """convert list of Hex8/C3D8  element with 8 nodes in nodeNumbers into triangle-List

    Note:
        works for Hex20 elements, but does only take the corner nodes for drawing!
    """
    localList = [[0,1,2], [0,2,3], [6,5,4], [6,4,7], [0,4,1], [1,4,5], [1,5,2], [2,5,6], [2,6,3], [3,6,7], [3,7,0], [0,7,4]]

    trigList = []
    for trig in localList:
        ind = [nodeNumbers[trig[0]], nodeNumbers[trig[1]], nodeNumbers[trig[2]]]
        trigList += [ind]
    return trigList

def _ConvertTetToTrigs(nodeNumbers):
    """convert list of Tet4/Tet10 element with 4 or 10 nodes in nodeNumbers into triangle-List

    Note:
        works for Tet10 elements, but does only take the corner nodes for drawing!
    """
    localList = [[0,1,2], [0,3,1], [1,3,2], [0,2,3]]

    trigList = []
    for trig in localList:
        ind = [nodeNumbers[trig[0]], nodeNumbers[trig[1]], nodeNumbers[trig[2]]]
        trigList += [ind]
    return trigList

def _ConvertWedgeToTrigs(nodeNumbers):
    """convert a Wedge6/C3D6 element (or the corners of a Wedge15/C3D15) into its 8 surface triangles"""
    localList = [[0,2,1], [3,4,5], [0,1,4], [0,4,3], [1,2,5], [1,5,4], [2,0,3], [2,3,5]]
    return [[nodeNumbers[i] for i in trig] for trig in localList]

def _NetgenElements(ngmesh, order, where):
    """the tetrahedra and surface elements of a netgen mesh (netgen.meshing.Mesh, made second order before for order 2),
    0-based: (elements, elementIndices, triangles, triangleIndices) as numpy arrays - the elements Tet4 or Tet10 in the
    node order of Abaqus C3D4 and C3D10, their domain index of netgen (1-based), the surface triangles with 3 corners
    counterclockwise seen from outside and for order 2 the mid nodes of the edges 0-1, 1-2, 2-0, their face descriptor
    index of netgen (1-based); where is the name of the caller for the errors"""
    #netgen orients a tetrahedron negatively and puts the mid nodes on the edges 0-1, 0-2, 0-3, 1-2, 1-3, 2-3: corners
    #1 and 2 swapped give the positive orientation and the order of C3D4 and C3D10, the mid nodes on 0-1, 1-2, 2-0, 0-3,
    #1-3, 2-3; the surface elements of netgen point outward, of order 2 with the mid nodes on 1-2, 2-0, 0-1
    tetOrder = [0, 2, 1, 3] if order == 1 else [0, 2, 1, 3, 5, 7, 4, 6, 9, 8]
    triangleOrder = [0, 1, 2] if order == 1 else [0, 1, 2, 5, 3, 4]
    (elements, elementIndices, triangles, triangleIndices) = ([], [], [], [])
    for (cnt, el) in enumerate(ngmesh.Elements3D()):
        points = el.vertices if order == 1 else el.points
        if len(el.vertices) != 4 or len(points) != len(tetOrder):
            raise ValueError(where + ': the element ' + str(cnt) + ' of the netgen mesh is no tetrahedron of order '
                             + str(order))
        elements.append([points[i].nr - 1 for i in tetOrder])
        elementIndices.append(el.index)
    for el in ngmesh.Elements2D():
        points = el.vertices if order == 1 else el.points
        if len(points) != len(triangleOrder):
            raise ValueError(where + ': a surface element of the netgen mesh is no triangle of order ' + str(order))
        triangles.append([points[i].nr - 1 for i in triangleOrder])
        triangleIndices.append(el.index)
    return (np.array(elements, dtype=int).reshape(-1, len(tetOrder)), np.array(elementIndices, dtype=int),
            np.array(triangles, dtype=int).reshape(-1, len(triangleOrder)), np.array(triangleIndices, dtype=int))

def _SplitTriangles6(triangles6):
    """the 6-node triangles [n0, n1, n2, m01, m12, m20] split into four 3-node triangles each, for drawing"""
    w = np.asarray(triangles6, dtype=int).reshape(-1, 6)
    return np.stack([w[:, [0, 3, 5]], w[:, [3, 1, 4]], w[:, [3, 4, 5]], w[:, [5, 4, 2]]], axis=1).reshape(-1, 3)

#the solid element types of the meshes, in the node order of Abaqus; per type the faces S1, S2, ... of Abaqus as the local
#faces 0, 1, ...: the corners counterclockwise seen from outside a positively oriented element, then the mid nodes of
#the face edges 0-1, 1-2, ...; the table of the types in C++ (src/Solids/SolidElementTypes.h) is the same
_solidElementFaces = {
    'Tet4': [[0, 2, 1], [0, 1, 3], [1, 2, 3], [0, 3, 2]],
    'Tet10': [[0, 2, 1, 6, 5, 4], [0, 1, 3, 4, 8, 7], [1, 2, 3, 5, 9, 8], [0, 3, 2, 7, 9, 6]],
    'Hex8': [[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]],
    'Hex20': [[0, 3, 2, 1, 11, 10, 9, 8], [4, 5, 6, 7, 12, 13, 14, 15], [0, 1, 5, 4, 8, 17, 12, 16],
              [1, 2, 6, 5, 9, 18, 13, 17], [2, 3, 7, 6, 10, 19, 14, 18], [3, 0, 4, 7, 11, 16, 15, 19]],
    'Wedge6': [[0, 2, 1], [3, 4, 5], [0, 1, 4, 3], [1, 2, 5, 4], [2, 0, 3, 5]],
    'Wedge15': [[0, 2, 1, 8, 7, 6], [3, 4, 5, 9, 10, 11], [0, 1, 4, 3, 6, 13, 9, 12], [1, 2, 5, 4, 7, 14, 10, 13],
                [2, 0, 3, 5, 8, 12, 11, 14]],
    'Pyramid5': [[0, 3, 2, 1], [0, 1, 4], [1, 2, 4], [2, 3, 4], [3, 0, 4]],
    }
#the number of nodes of each type
_solidElementNodes = {'Tet4': 4, 'Tet10': 10, 'Hex8': 8, 'Hex20': 20, 'Wedge6': 6, 'Wedge15': 15, 'Pyramid5': 5}
#the number of corners of each type, its first nodes
_solidElementCorners = {'Tet4': 4, 'Tet10': 4, 'Hex8': 8, 'Hex20': 8, 'Wedge6': 6, 'Wedge15': 6, 'Pyramid5': 5}

def _FaceCorners(face):
    """the corners of a face of _solidElementFaces: 3 of a triangle (3 or 6 nodes), 4 of a quadrilateral (4 or 8 nodes)"""
    return face[:3] if len(face) in (3, 6) else face[:4]

def _OrientationCorners(elementType):
    """the corners a, b, c, d of an element type with (b - a) x (c - a) . (d - a) > 0 for a positively oriented element"""
    return [0, 1, 3, 4] if elementType in ('Hex8', 'Hex20', 'Pyramid5') else [0, 1, 2, 3]

#the reversed cycle of the corners of a face of _solidElementFaces, and of the mid nodes of their edges, per number of nodes
_reversedFace = {3: [0, 2, 1], 4: [0, 3, 2, 1], 6: [0, 2, 1, 5, 4, 3], 8: [0, 3, 2, 1, 7, 6, 5, 4]}

#the edges of the linear element types by their corners, in the order of the mid nodes of the quadratic type of Abaqus,
#which follow its corners: Tet10 4..9, Hex20 8..19, Wedge15 6..14
_solidElementEdges = {
    'Tet4': [[0, 1], [1, 2], [2, 0], [0, 3], [1, 3], [2, 3]],
    'Hex8': [[0, 1], [1, 2], [2, 3], [3, 0], [4, 5], [5, 6], [6, 7], [7, 4], [0, 4], [1, 5], [2, 6], [3, 7]],
    'Wedge6': [[0, 1], [1, 2], [2, 0], [3, 4], [4, 5], [5, 3], [0, 3], [1, 4], [2, 5]],
    }
#the quadratic type of each linear type, and the linear type of each quadratic one
_quadraticType = {'Tet4': 'Tet10', 'Hex8': 'Hex20', 'Wedge6': 'Wedge15'}
_linearType = {quadratic: linear for (linear, quadratic) in _quadraticType.items()}

#the tetrahedra of each type of ConvertToTetrahedra, and the natural coordinates of the corners and of the centroid of
#the quadratic types (those of exudyn.cFEM.ShapeFunctions), for the new mid nodes
_tetrahedralType = {'Tet4': 'Tet4', 'Hex8': 'Tet4', 'Wedge6': 'Tet4', 'Pyramid5': 'Tet4',
                    'Tet10': 'Tet10', 'Hex20': 'Tet10', 'Wedge15': 'Tet10'}
_naturalCorners = {'Hex20': [[-1,-1,-1], [1,-1,-1], [1,1,-1], [-1,1,-1], [-1,-1,1], [1,-1,1], [1,1,1], [-1,1,1], [0,0,0]],
                   'Wedge15': [[0,0,-1], [1,0,-1], [0,1,-1], [0,0,1], [1,0,1], [0,1,1], [1/3,1/3,0]]}

def _FaceTriangles(elementType, corners):
    """the triangles of the faces of the elements of one linear type with the corners (mesh node numbers, m x number
    of corners): per face of _solidElementFaces an array m x (1 or 2) x 3 of the local corners of its triangles, a
    quadrilateral split by its diagonal from its corner of the smallest node number, so that two elements sharing the
    face split it alike"""
    split = np.array([[[0, 1, 2], [0, 2, 3]], [[1, 2, 3], [1, 3, 0]]]) #the diagonal 0-2, the diagonal 1-3
    result = []
    for face in _solidElementFaces[elementType]:
        face = np.array(_FaceCorners(face))
        if len(face) == 3:
            result.append(np.broadcast_to(face, (len(corners), 1, 3)))
        else:
            result.append(face[split[np.argmin(corners[:, face], axis=1) % 2]])
    return result

def _ElementTetrahedra(elementType, elements, positions):
    """the tetrahedra of the hexahedra, wedges or pyramids elements (mesh node numbers, one type, linear or quadratic) of
    ConvertToTetrahedra by their local corners, the centroid as the local corner after the last one: each element as
    the cones from its corner of the smallest node number to the triangles of its faces that do not contain this
    corner (6 tetrahedra of a hexahedron, 3 of a wedge, 2 of a pyramid), which split the faces at this corner by their
    diagonals from it; an element for which a tetrahedron of these is not oriented as the element (a strongly
    distorted element) as the cones from its centroid to the triangles of all its faces; the faces are split as
    _FaceTriangles splits them, so that the tetrahedra of neighbouring elements conform

    Args:
        elementType: the type of the elements, e.g. 'Hex8' or 'Wedge15'
        elements: the mesh node numbers of the elements, one row per element
        positions: the node positions, one row per mesh node

    Returns:
        (tets, owner, centroid): tets the local corners, one row per tetrahedron, owner the row in elements of each,
        ascending; centroid the rows of the elements split about their centroid
    """
    linear = _linearType.get(elementType, elementType)
    nCorners = _solidElementCorners[elementType]
    corners = elements[:, :nCorners]
    faces = [_FaceCorners(face) for face in _solidElementFaces[linear]]
    triangles = _FaceTriangles(linear, corners)
    first = np.argmin(corners, axis=1)
    nTets = None
    star = None
    for c in range(nCorners):
        selected = np.nonzero(first == c)[0]
        if len(selected) == 0:
            continue
        cones = np.concatenate([triangles[f][selected] for f in range(len(faces)) if c not in faces[f]], axis=1)
        if star is None:
            nTets = cones.shape[1]
            star = np.zeros((len(elements), nTets, 4), dtype=int)
        star[selected] = np.concatenate([np.full(cones.shape[:2] + (1,), c), cones], axis=2)
    #the centroid split of the elements with a tetrahedron of the star not oriented as the element
    points = np.concatenate([positions[corners], np.mean(positions[corners], axis=1)[:, None, :]], axis=1)
    sign = np.where(_PositiveElements(linear, corners, positions), 1., -1.)
    def Volumes6(tets, rows):
        p = points[rows[:, None, None], tets] #element, tetrahedron, corner, 3
        return np.einsum('ijk,ijk->ij', np.cross(p[:, :, 1] - p[:, :, 0], p[:, :, 2] - p[:, :, 0]), p[:, :, 3] - p[:, :, 0])
    rows = np.arange(len(elements))
    centroid = np.nonzero(np.any(sign[:, None]*Volumes6(star, rows) <= 0, axis=1))[0]
    tets = [star.reshape(-1, 4)]
    owner = [np.repeat(rows, nTets)]
    if len(centroid):
        cones = np.concatenate([triangles[f][centroid] for f in range(len(faces))], axis=1)
        cones = np.concatenate([np.full(cones.shape[:2] + (1,), nCorners), cones], axis=2)
        bad = np.nonzero(np.any(sign[centroid, None]*Volumes6(cones, centroid) <= 0, axis=1))[0]
        if len(bad):
            raise ValueError('FEMmodel.ConvertToTetrahedra: the ' + elementType + ' element ' + str(centroid[bad[0]])
                             + ' of its list is too distorted to be split into tetrahedra; check the mesh (CheckMesh)')
        keep = np.ones(len(elements), dtype=bool)
        keep[centroid] = False
        tets = [star[keep].reshape(-1, 4), cones.reshape(-1, 4)]
        owner = [np.repeat(rows[keep], nTets), np.repeat(centroid, cones.shape[1])]
    (tets, owner) = (np.vstack(tets), np.concatenate(owner))
    order = np.argsort(owner, kind='stable')
    return (tets[order], owner[order], centroid)

#the integration points (xi, eta, weight) of the faces of 3, 4, 6 and 8 nodes for the loads on them, those of
#LoadSurfacePressure (src/Solids/SolidFaces.h): the centre of the flat triangle, the 6 points of degree 4 of Dunavant
#for the 6-node triangle, 2x2 and 3x3 Gauss points of the quadrilaterals of 4 and 8 nodes
def _FaceIntegrationPoints():
    (a1, w1, a2, w2) = (0.445948490915965, 0.5*0.223381589678011, 0.091576213509771, 0.5*0.109951743655322)
    (g2, g3) = (np.sqrt(1/3), np.sqrt(3/5))
    gauss3 = [(-g3, 5/9), (0., 8/9), (g3, 5/9)]
    return {3: np.array([[1/3, 1/3, 0.5]]),
            6: np.array([[a1, a1, w1], [1 - 2*a1, a1, w1], [a1, 1 - 2*a1, w1],
                         [a2, a2, w2], [1 - 2*a2, a2, w2], [a2, 1 - 2*a2, w2]]),
            4: np.array([[x, y, 1.] for y in (-g2, g2) for x in (-g2, g2)]),
            8: np.array([[x, y, wx*wy] for (y, wy) in gauss3 for (x, wx) in gauss3])}
_faceIntegrationPoints = _FaceIntegrationPoints()

#the corner of a quadrilateral face of _solidElementFaces at which its two triangles for drawing start, if not its first
#one: the top face of the hexahedra, whose triangles keep the diagonal they always had (also in the node weights)
_quadSplitCorner = {('Hex8', 1): 3, ('Hex20', 1): 3}

def _PositiveElements(elementType, elements, positions):
    """True for the elements with (b - a) x (c - a) . (d - a) > 0 of their corners a, b, c, d of _OrientationCorners"""
    corners = positions[elements[:, _OrientationCorners(elementType)]]
    return np.einsum('ij,ij->i', np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0]),
                     corners[:, 3] - corners[:, 0]) > 0

def _SolidFaceCounts(blocks):
    """the number of elements that have each face of the elements of blocks [(elementType, elements)], elements the
    rows of mesh node numbers: a list of one int array [element, face] per block, 1 for a face of the surface, 2 for a
    face between two elements; the faces are counted by their sorted corners with one sort of all faces"""
    keys = []
    for (elementType, elements) in blocks:
        for face in _solidElementFaces[elementType]:
            corners = np.sort(elements[:, _FaceCorners(face)], axis=1)
            if corners.shape[1] == 3: #-1 first: a triangle never has the corners of a quadrilateral
                corners = np.hstack([np.full((len(elements), 1), -1, dtype=corners.dtype), corners])
            keys.append(corners)
    if len(keys) == 0:
        return []
    keys = np.vstack(keys)
    order = np.lexsort(keys.T[::-1])
    sortedKeys = keys[order]
    newKey = np.ones(len(keys), dtype=bool)
    newKey[1:] = np.any(sortedKeys[1:] != sortedKeys[:-1], axis=1)
    group = np.cumsum(newKey) - 1
    counts = np.empty(len(keys), dtype=int)
    counts[order] = np.bincount(group)[group]
    result = []
    first = 0
    for (elementType, elements) in blocks:
        nFaces = len(_solidElementFaces[elementType])
        result.append(counts[first:first + nFaces*len(elements)].reshape(nFaces, len(elements)).T)
        first += nFaces*len(elements)
    return result

def _SolidMeshSurface(blocks, positions):
    """the faces of the solid elements of blocks [(elementType, elements)] that belong to one element only, the
    surface of the elements of all blocks together; their nodes as GetSolidElementFaceNodes gives them, outward
    whatever the orientation of the elements: the corners counterclockwise seen from outside, then the mid nodes of the
    face edges 0-1, 1-2, ...; an element that is not positively oriented counts as negatively oriented

    Args:
        blocks: a list of (elementType, elements), elements the mesh node numbers, one row per element
        positions: the node positions, one row per mesh node

    Returns:
        a list per block of a dict {number of face nodes: (rows, faces, nodes)}: the element rows in the block, the
        local faces of _solidElementFaces and the face nodes, one row per face in the order of the elements and of
        their faces
    """
    result = []
    for ((elementType, elements), counts) in zip(blocks, _SolidFaceCounts(blocks)):
        table = _solidElementFaces[elementType]
        negative = ~_PositiveElements(elementType, elements, positions)
        faceSizes = {}
        for (face, faceNodes) in enumerate(table):
            faceSizes.setdefault(len(faceNodes), []).append(face)
        surface = {}
        for (size, faces) in faceSizes.items():
            nodes = elements[:, np.array([table[face] for face in faces])] #element, face, node
            nodes[negative] = nodes[negative][:, :, _reversedFace[size]]
            isSurface = counts[:, faces] == 1
            (rows, k) = np.nonzero(isSurface)
            surface[size] = (rows, np.array(faces, dtype=int)[k], nodes[isSurface])
        result.append(surface)
    return result

def _SurfaceTriangles(elementType, elements, surface):
    """the triangles for drawing of the faces surface of one block of _SolidMeshSurface: (triangles, quadTriangles),
    the triangular faces by their corners, and each quadrilateral as two triangles from its first corner (or that of
    _quadSplitCorner), in the order of the faces"""
    triangles = [np.zeros((0, 3), dtype=int)]
    quads = [np.zeros((0, 4), dtype=int)]
    for (size, (rows, faces, nodes)) in surface.items():
        if size in (3, 6):
            triangles.append(nodes[:, :3])
            continue
        corners = nodes[:, :4].copy()
        for ((splitType, splitFace), corner) in _quadSplitCorner.items():
            selected = np.nonzero(faces == splitFace)[0] if splitType == elementType else []
            if len(selected):
                first = elements[rows[selected], _solidElementFaces[elementType][splitFace][corner]]
                start = np.argmax(corners[selected] == first[:, None], axis=1)
                corners[selected] = np.take_along_axis(corners[selected], (start[:, None] + np.arange(4)) % 4, axis=1)
        quads.append(corners)
    quads = np.vstack(quads)
    return (np.vstack(triangles), np.stack([quads[:, [0, 1, 2]], quads[:, [0, 2, 3]]], axis=1).reshape(-1, 3))

def _SolidElementsSurface(blocks, positions, returnRows=False):
    """the faces of the solid elements of blocks [(elementType, elements)] that belong to one element only, the surface
    of the elements of all blocks together, outward, as the triangleMesh of ObjectSolidFEM takes them: the nodes of the
    faces as GetSurfaceFaceNodes gives them, as many columns as the largest face has nodes - of a mesh of Tet4 3, of Tet10
    6: the corners, then the mid nodes of the edges 0-1, 1-2 and 2-0; with quadrilaterals 4 or 8 -, a face of fewer
    nodes ending with -1; one row per face, block after block; with returnRows also the row of the element of each face
    in the elements of all blocks, one block after the other"""
    blocks = [(elementType, np.asarray(elements, dtype=int).reshape(-1, _solidElementNodes[elementType]))
              for (elementType, elements) in blocks]
    surfaces = _SolidMeshSurface(blocks, positions)
    nColumns = max(size for surface in surfaces for size in surface)
    (triangles, rows) = ([np.zeros((0, nColumns), dtype=int)], [np.zeros(0, dtype=int)])
    first = 0
    for ((elementType, elements), surface) in zip(blocks, surfaces):
        for (size, (faceRows, faces, nodes)) in surface.items():
            triangles.append(np.pad(nodes, ((0, 0), (0, nColumns - size)), constant_values=-1))
            rows.append(first + faceRows)
        first += len(elements)
    (triangles, rows) = (np.vstack(triangles), np.concatenate(rows))
    return (triangles, rows) if returnRows else triangles

def _SurfacePatches(numbers, faces, nodes, positions, featureAngle):
    """the connected patches of surface faces: numbers, faces the [element, face] of each face, nodes its corners (-1
    for the fourth of a triangle); two faces are connected over a shared edge, if their normals differ by no more than
    featureAngle (None: always); a list of arrays of [element, face] rows, each sorted, ordered by their first row"""
    order = np.lexsort((faces, numbers))
    (numbers, faces, nodes) = (numbers[order], faces[order], nodes[order])
    isQuad = nodes[:, 3] >= 0
    cycle = np.where(isQuad[:, None], nodes, nodes[:, [0, 1, 2, 0]]) #a triangle with a repeated corner: a zero edge
    edges = np.stack([cycle, np.roll(cycle, -1, axis=1)], axis=2).reshape(-1, 2) #4 edges per face
    owner = np.repeat(np.arange(len(nodes)), 4)
    valid = edges[:, 0] != edges[:, 1]
    (edges, owner) = (np.sort(edges[valid], axis=1), owner[valid])
    edgeOrder = np.lexsort((edges[:, 1], edges[:, 0]))
    (edges, owner) = (edges[edgeOrder], owner[edgeOrder])
    same = np.all(edges[1:] == edges[:-1], axis=1) #consecutive faces at the same edge
    (i, j) = (owner[:-1][same], owner[1:][same])
    if featureAngle is not None:
        p = positions[cycle]
        normals = np.cross(p[:, 2] - p[:, 0], p[:, 3] - p[:, 1]) #of a triangle (p2 - p0) x (p0 - p1)
        normals /= np.linalg.norm(normals, axis=1)[:, None]
        smooth = np.einsum('ij,ij->i', normals[i], normals[j]) >= cMath.cos(featureAngle)
        (i, j) = (i[smooth], j[smooth])
    #the connected components by the joining of labels to their smallest connected face
    labels = np.arange(len(nodes))
    while True:
        lower = np.minimum(labels[i], labels[j])
        newLabels = labels.copy()
        np.minimum.at(newLabels, i, lower)
        np.minimum.at(newLabels, j, lower)
        newLabels = newLabels[newLabels] #pointer jumping
        if np.array_equal(newLabels, labels):
            break
        labels = newLabels
    rows = np.column_stack([numbers, faces])
    byLabel = np.argsort(labels, kind='stable') #a label is the first face of its patch
    return np.split(rows[byLabel], np.nonzero(np.diff(labels[byLabel]))[0] + 1) if len(rows) else []


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class _MeshMixin:
    """the selection of nodes, the surfaces and their node weights, the solid elements and the block mesh; a part of FEMmodel, which holds the data"""

    def GetBoundaryNodeSetsAsLists(self):
        """function to get all node sets in FEMmodel.nodeSets which have type 'boundary', e.g. of CreateNGsolveBoundaryNodeSets or AddNodeSet(..., boundary=True); can be directly used for HCB modes
        """
        boundaryNodesList = []
        boundaryWeightsList= []
        for nodeSet in self.nodeSets:
            if ('NodeNumbers' in nodeSet
                and 'NodeWeights' in nodeSet):
                    if 'type' in nodeSet:
                        if nodeSet['type'] == 'boundary':
                            boundaryNodesList += [nodeSet['NodeNumbers']]
                            boundaryWeightsList += [nodeSet['NodeWeights']]
        return [boundaryNodesList, boundaryWeightsList]

    def _NodePositions(self, caller):
        """the node positions as an array of float, one row per node; the mesh has only Position nodes"""
        if len(self.nodes) != 1 or 'Position' not in self.nodes:
            raise ValueError('FEMmodel.' + caller + ': only Position type nodes allowed')
        return np.asarray(self.nodes['Position'], dtype=float).reshape(-1, 3)

    @staticmethod
    def _Candidates(distance, tolerance, positions):
        """the nodes whose distance, computed for all nodes at once, is within tolerance plus a margin of rounding; each
        is then checked by the expression of the single node, so that the vectorized search selects the same nodes"""
        margin = tolerance + 1e-12*(1. + np.max(np.abs(positions), initial=0.))
        return np.nonzero(distance <= margin)[0]

    def GetNodeAtPoint(self, point, tolerance = 1e-5, raiseException = True):
        """get the node number of the node at a given point, e.g. point=[0.1,0.5,-0.2]: the first node whose
        coordinates differ from those of the point by at most tolerance each

        Args:
            point: the point, 3 coordinates
            tolerance: the largest difference (+/-) of each coordinate, for coordinates available only with reduced
                accuracy
            raiseException: True: a ValueError if no node is found; False: -1 is returned then

        Returns:
            the node number, or -1 if no node is found and raiseException is False
        """
        positions = self._NodePositions('GetNodeAtPoint')
        found = np.nonzero(np.max(np.abs(positions - np.asarray(point, dtype=float)), axis=1, initial=0.) <= tolerance)[0]
        if len(found) != 0:
            return int(found[0]) #the first node within the tolerance

        if raiseException:
            raise ValueError("ERROR: GetNodeAtPoint: node point not found!")
        return -1 #invalid index, only if no exception raised

    def GetNodesInPlane(self, point, normal,  tolerance = 1e-5):
        """get the node numbers of the nodes in the plane defined by a point and the normal vector, using a tolerance
        for the distance to the plane

        Args:
            point: a point of the plane, 3 coordinates
            normal: the normal vector of the plane, normalized (its length scales the distance)
            tolerance: the largest distance of a node from the plane

        Returns:
            the list of node numbers; an empty list if no node is found
        """
        positions = self._NodePositions('GetNodesInPlane')
        (point, normal) = (np.asarray(point, dtype=float), np.asarray(normal, dtype=float))
        d = positions - point
        distance = np.abs(d[:, 0]*normal[0] + d[:, 1]*normal[1] + d[:, 2]*normal[2])
        return [int(i) for i in self._Candidates(distance, tolerance, positions)
                if abs(np.dot(positions[i] - point, normal)) <= tolerance]

    def GetNodesInBox(self, pMin, pMax):
        """get node numbers in cube, given by pMin and pMax, containing the minimum and maximum x, y, and z coordinates

        Returns:
            returns list of nodes; if no nodes found, return an empty list

        Example:
            nList = GetNodesInBox([-1,-0.2,0],[1,0.5,0.5])
        """
        positions = self._NodePositions('GetNodesInBox')
        inside = np.all((positions >= np.asarray(pMin, dtype=float)) & (positions <= np.asarray(pMax, dtype=float)), axis=1)
        return [int(i) for i in np.nonzero(inside)[0]]

    def GetNodesOnLine(self, p1, p2, tolerance=1e-5):
        """get the node numbers of the nodes on the line segment from p1 to p2, using a tolerance for the distance to
        the segment

        Args:
            p1: the start point of the segment, 3 coordinates
            p2: the end point of the segment, 3 coordinates
            tolerance: the largest distance of a node from the line, and how far beyond the end points along the
                line a node may lie

        Returns:
            the list of node numbers; an empty list if no node is found
        """
        return self.GetNodesOnCylinder(p1, p2, radius=0, tolerance=tolerance)

    def GetNodesOnCylinder(self, p1, p2, radius, tolerance=1e-5):
        """get the node numbers of the nodes on the lateral surface of a cylinder, given by the end points of its axis
        and its radius, using a tolerance for the distance to the surface

        Args:
            p1: the first end point of the cylinder axis, 3 coordinates
            p2: the second end point of the cylinder axis, 3 coordinates
            radius: the radius of the cylinder; 0 gives the nodes on the segment from p1 to p2
            tolerance: the largest distance of a node from the cylinder surface, and how far beyond the end points along
                the axis a node may lie

        Returns:
            the list of node numbers; an empty list if no node is found
        """
        positions = self._NodePositions('GetNodesOnCylinder')
        p1 = np.asarray(p1, dtype=float)
        v0 = np.asarray(p2, dtype=float) - p1
        lAxis = cMath.norm(v0)
        if lAxis != 0:
            v0 = v0/lAxis

        def OnCylinder(p): #the test of one node
            v1 = p-p1
            s = v0 @ v1
            if s <= lAxis+tolerance and s >= -tolerance:
                pp = p1 + s*v0 #projected point
                r = cMath.norm(p-pp) #shortest distance to axis
                return abs(r-radius) <= tolerance
            return False

        d = positions - p1
        s = d[:, 0]*v0[0] + d[:, 1]*v0[1] + d[:, 2]*v0[2]
        q = d - s[:, None]*v0
        distance = np.maximum(np.abs(np.sqrt(q[:, 0]**2 + q[:, 1]**2 + q[:, 2]**2) - radius),
                              np.maximum(s - lAxis, -s))
        return [int(i) for i in self._Candidates(distance, tolerance, positions) if OnCylinder(positions[i])]

    def GetNodesOnCircle(self, point, normal, r, tolerance = 1e-5):
        """get the node numbers of the nodes on a circle, given by its center, the normal vector of its plane (the axis
        of the circle) and its radius, using a tolerance for the distance to the plane

        Args:
            point: the center of the circle, 3 coordinates
            normal: the normal vector of the plane of the circle, normalized (its length scales the distance)
            r: the radius of the circle
            tolerance: the largest distance of a node from the plane of the circle; the squared distance of a node
                from the center may differ from r**2 by at most tolerance**2

        Returns:
            the list of node numbers; an empty list if no node is found
        """
        positions = self._NodePositions('GetNodesOnCircle')
        (point, normal) = (np.asarray(point, dtype=float), np.asarray(normal, dtype=float))
        d = positions - point
        distance = np.abs(d[:, 0]*normal[0] + d[:, 1]*normal[1] + d[:, 2]*normal[2])
        squared = np.abs(d[:, 0]**2 + d[:, 1]**2 + d[:, 2]**2 - r**2)
        candidates = np.intersect1d(self._Candidates(distance, tolerance, positions),
                                    self._Candidates(squared, tolerance**2, positions))
        return [int(i) for i in candidates
                if abs(np.dot(positions[i] - point, normal)) <= tolerance
                and abs(np.dot(positions[i] - point, positions[i] - point) - r**2) <= tolerance**2]


    def GetNodeWeightsFromSurfaceAreas(self, nodeList, normalizeWeights=True):
        """return list of node weights based on surface triangle areas; surface triangles are identified as such for which all nodes of a triangle are on the surface;
        a 3-node triangle gives a third of its area A to each corner, a 6-node triangle of a quadratic mesh ('Trigs6', for
        every mesh source) A/19 to each corner and 16A/57 to each mid node, the lumped (HRZ) mass of the face scaled to its
        area, so that every node of a quadratic interface carries weight

        Args:
            nodeList: list of local (Position) node numbers
            normalizeWeights: if True, weights are normalized to sum(weights)==1; otherwise, returned list contains areas according to nodes per

        Returns:
            numpy array with weights according to indices in node list

        Note:
            requires that surface triangles have been already built during import of finite element mesh, or by calling VolumeToSurfaceElements!
        """
        if len(self.surface) != 1:
            raise ValueError('FEMmodel.GetNodeWeightsFromSurfaceAreas: expected one surface triangle list in FEM, but received: '+str(len(self.surface)))

        if 'Trigs' not in self.surface[0]:
            raise ValueError('FEMmodel.GetNodeWeightsFromSurfaceAreas: only works for triangle surfaces!')

        if len(self.nodes) != 1:
            raise ValueError('FEMmodel.GetNodeWeightsFromSurfaceAreas: only works for one node set!')
            
        trigList = self.surface[0]['Trigs']
        nodesPerTrig = 3
        if 'Trigs6' in self.surface[0] and len(self.surface[0]['Trigs6']) != 0:
            trigList = self.surface[0]['Trigs6'] #corners, then the mid nodes
            nodesPerTrig = 6
        nodeFractions = [1/3]*3 if nodesPerTrig == 3 else [1/19]*3 + [16/57]*3
        nNodes = self.NumberOfNodes()
        
        #build a node list, which contains !=-1 for every node in nodelist
        globalToLocal = -np.ones(nNodes, dtype=int)
        for i, node in enumerate(nodeList):
            globalToLocal[node] = i #also stores global to local mapping ...

        #find according surface trigs and compute areas:
        femNodes = self.GetNodePositionsAsArray()
        weights = np.zeros(len(nodeList))
        trigArray = np.asarray(trigList, dtype=int).reshape(-1, nodesPerTrig)
        onSurface = np.all(globalToLocal[trigArray] != -1, axis=1) #-1: the node is not in nodeList
        for trig in trigArray[onSurface]: #if all nodes are on surface, also trig is on surface ... (except rare events, which are not considered)
            A = ComputeTriangleArea(femNodes[trig[0]], femNodes[trig[1]], femNodes[trig[2]]) #always positive
            for (k, fraction) in zip(trig, nodeFractions):
                weights[globalToLocal[k]] += A*fraction

        sumWeights = sum(weights)
        if sumWeights == 0:
            raise ValueError('FEMmodel.GetNodeWeightsFromSurfaceAreas: no according triangle surfaces found!')

        if normalizeWeights:
            weights *= 1./sumWeights
        
        return weights

    def GetSurfaceTriangles(self):
        """return surface trigs as node number list (for node weights; the faces for drawing give GetSurfaceFaceNodes)
        """
        trigList = []
        for surface in self.surface:
            if 'Trigs' in surface:
                trigList += self._NumpyArray2ListOfLists(surface['Trigs'])
        return trigList

    def GetSurfaceTriangles6(self):
        """return the 6-node surface triangles of a quadratic mesh as node number list, six per triangle - the corners,
        then the mid nodes of the edges 0-1, 1-2 and 2-0 -, for the node weights; an empty list if a surface has no
        6-node triangles; the faces for drawing give GetSurfaceFaceNodes
        """
        trigList = []
        for surface in self.surface:
            if 'Trigs' in surface:
                if 'Trigs6' not in surface:
                    return []
                trigList += self._NumpyArray2ListOfLists(surface['Trigs6'])
        return trigList

    def GetSurfaceFaceNodes(self):
        """the faces of the surface for drawing, as the triangleMesh of ObjectFFRFreducedOrder, ObjectFFRF and
        ObjectGenericODE2 takes them: one row of mesh node numbers per face, the corners counterclockwise seen from
        outside, then the mid nodes of the edges 0-1, 1-2, ...; 3 for a flat triangle, 4 for a quadrilateral, 6 for a
        6-node triangle and 8 for an 8-node quadrilateral; a mesh of solid elements with quadrilateral faces (Hex8,
        Hex20, Wedge6, Wedge15, Pyramid5) gives the faces of its elements that belong to one element only, which are
        drawn with the edges of the mesh only and the quadratic ones curved; any other mesh the triangles of its
        surfaces, of 6 nodes if every surface has them (GetSurfaceTriangles6), else of 3 (GetSurfaceTriangles)

        Returns:
            a numpy array of int with one row per face and as many columns as the largest face has nodes, a row of
            fewer nodes ending with -1, e.g. 8 columns for a mesh of Tet10 and Hex20 elements
        """
        blocks = [(elementType, np.asarray(elementDict[elementType], dtype=int).reshape(-1, _solidElementNodes[elementType]))
                  for elementDict in self.elements for elementType in _solidElementNodes
                  if elementType in elementDict and len(elementDict[elementType]) != 0]
        if not any(len(face) in (4, 8) for (elementType, elements) in blocks for face in _solidElementFaces[elementType]):
            triangles = self.GetSurfaceTriangles6() or self.GetSurfaceTriangles()
            return np.array(triangles, dtype=int).reshape(-1, len(triangles[0]) if len(triangles) else 3)
        faces = [nodes for surface in _SolidMeshSurface(blocks, self.GetNodePositionsAsArray())
                 for (rows, localFaces, nodes) in surface.values() if len(nodes) != 0]
        nColumns = max([rows.shape[1] for rows in faces], default=3)
        return np.vstack([np.pad(rows, ((0, 0), (0, nColumns - rows.shape[1])), constant_values=-1) for rows in faces]
                         + [np.zeros((0, nColumns), dtype=int)])

    def GetSurfaceFaceColors(self, defaultColor=(0.7, 0.7, 0.7, 1.)):
        """the colors of the faces of GetSurfaceFaceNodes by the material of the element of each face, as the
        faceColors of ObjectFFRFreducedOrder, ObjectFFRF, ObjectGenericODE2 and ObjectSolidFEM take them: the color
        stored with the material by SetMaterial, or else a color of a fixed list by the position of the material in
        metaData['materials']; the bodies of the mesh (CreateFFRFReducedOrderObject, ObjectFFRFreducedOrderInterface,
        ObjectFFRFinterface, CreateLinearFEMObjectGenericODE2) draw them

        Args:
            defaultColor: the color of the faces of elements without a material

        Returns:
            a numpy array with one RGBA row per row of GetSurfaceFaceNodes; no rows if the mesh has no material, or one
            for the whole mesh without a color, so that the faces take the color of the body
        """
        faces = self.GetSurfaceFaceNodes()
        stored = self.metaData.get('materials', [])
        if len(stored) == 0 or (len(stored) == 1 and stored[0]['elementSet'] == '' and 'color' not in stored[0]):
            return np.zeros((0, 4))
        byType = self.GetSolidElementsByType()
        elementColors = np.tile(np.asarray(defaultColor, dtype=float), (sum(len(numbers) for (numbers, elements) in byType.values()), 1))
        for (k, entry) in sorted(enumerate(stored), key=lambda item: item[1]['elementSet'] != ''): #the whole mesh first
            color = entry['color'] if 'color' in entry else _materialColors[k % len(_materialColors)]
            elements = slice(None) if entry['elementSet'] == '' else self.GetElementSet(entry['elementSet'])
            elementColors[elements] = color
        (numbers, localFaces, corners) = self._SolidSurface(None)
        elementOfFace = {tuple(sorted(row[row >= 0])): number for (number, row) in zip(numbers, corners)}
        nCorners = np.where(np.sum(faces >= 0, axis=1) % 3 == 0, 3, 4) #3 or 6 nodes: a triangle; 4 or 8: a quadrilateral
        keys = [tuple(sorted(row[:n])) for (row, n) in zip(faces, nCorners)]
        if any(key not in elementOfFace for key in keys):
            #a surface that is not the boundary of the elements - that of NGsolve has the faces between its domains:
            #the face takes the color of an element with all its corners
            elementsOfNode = {}
            for (elementNumbers, elements) in byType.values():
                for (number, row) in zip(elementNumbers, elements):
                    for node in row:
                        elementsOfNode.setdefault(node, set()).add(number)
            for key in keys:
                if key not in elementOfFace:
                    common = set.intersection(*[elementsOfNode.get(node, set()) for node in key])
                    elementOfFace[key] = min(common) if common else -1
        return np.array([elementColors[elementOfFace[key]] if elementOfFace[key] >= 0 else np.asarray(defaultColor, dtype=float)
                         for key in keys]).reshape(-1, 4)

    def _MaterialColor(self, elementSet, defaultColor):
        """the color of the material of elementSet (or of the whole mesh) as GetSurfaceFaceColors gives it, for the
        objects of one material of CreateSolidFEM; defaultColor if the mesh has no material, or one without a color"""
        stored = self.metaData.get('materials', [])
        setName = self._ElementSetName(elementSet, 'CreateSolidFEM')
        for name in ([] if setName is None else [setName]) + ['']:
            for (k, entry) in enumerate(stored):
                if entry['elementSet'] == name:
                    return entry['color'] if 'color' in entry else (_materialColors[k % len(_materialColors)]
                                                                    if len(stored) > 1 else defaultColor)
        return defaultColor

    def VolumeToSurfaceElements(self, verbose=False):
        """generate surface elements from volume elements
        stores the surface in self.surface
        for the element types 'Hex8', 'Hex20', 'Tet4', 'Tet10', 'Wedge6', 'Wedge15' and 'Pyramid5', in one or several element lists: a face is on the surface
        if no other element has a face with its corners; the triangles in the order of the element lists, in a list of
        the types in the order above, of the elements and of their faces, and then the quadrilaterals, each as two
        triangles, in the same order; a surface of Tet10 elements also gets its 6-node triangles ('Trigs6', the faces with
        their mid nodes); the faces for drawing, curved and with the edges of the mesh only, give GetSurfaceFaceNodes; the triangles point outward, whichever the orientation of the elements; the faces of the surface as
        rows [element, face] give GetSolidSurfaceFaces, their connected patches GetSolidSurfacePatches
        """
        if verbose: exu.Print("create surface from volume elements")
        elementTypes = ['Hex8','Hex20','Tet4','Tet10','Wedge6','Wedge15','Pyramid5']
        blocks = [(elementType, np.asarray(elementDict[elementType], dtype=int).reshape(-1, _solidElementNodes[elementType]))
                  for elementDict in self.elements for elementType in elementTypes
                  if elementType in elementDict and len(elementDict[elementType]) != 0]
        surfaces = _SolidMeshSurface(blocks, self.GetNodePositionsAsArray())
        triangles = [np.zeros((0, 3), dtype=int)]
        quadTriangles = [np.zeros((0, 3), dtype=int)]
        for ((elementType, elements), surface) in zip(blocks, surfaces):
            if verbose: exu.Print("process", len(elements), elementType, "elements")
            (blockTriangles, blockQuadTriangles) = _SurfaceTriangles(elementType, elements, surface)
            triangles.append(blockTriangles)
            quadTriangles.append(blockQuadTriangles)
        surfaceListTrigs = np.vstack(triangles + quadTriangles)
        #the 6-node triangles if all faces are faces of Tet10
        allTet10 = all(elementType == 'Tet10' or sum(len(rows) for (rows, faces, nodes) in surface.values()) == 0
                       for ((elementType, elements), surface) in zip(blocks, surfaces))
        surfaceListTrigs6 = (np.vstack([surface[6][2] for ((elementType, elements), surface) in zip(blocks, surfaces)
                                        if elementType == 'Tet10']) if allTet10 and len(surfaceListTrigs) != 0 else None)
        if verbose: exu.Print("surface quads:", sum(len(t) for t in quadTriangles)//2)

        surfaceExists = False
        for surf in self.surface:
            if surf['Name'] == 'meshSurface':
                surfaceExists = True
                surf['Trigs'] = surfaceListTrigs
                if surfaceListTrigs6 is not None:
                    surf['Trigs6'] = surfaceListTrigs6
                elif 'Trigs6' in surf:
                    del surf['Trigs6']

        #otherwise add new surface
        if not surfaceExists:
            self.surface += [{'Name':'meshSurface', 'Trigs':surfaceListTrigs}]
            if surfaceListTrigs6 is not None:
                self.surface[-1]['Trigs6'] = surfaceListTrigs6

        self._ConvertSurfaceLists2Numpy()

    def GetSolidSurfaceFaces(self, elementSet=None):
        """the faces of the solid elements that belong to one element only - the surface of the mesh, or of the element
        set alone -, as rows [element, face] as GetSolidElementFaces gives them, for GetSolidElementFaceNodes, the surface
        sets and convectionFaces of ObjectSolidFEM; for every element type and for meshes of several types

        Args:
            elementSet: None for the whole mesh, or the name or the index of an element set; then the faces between
                an element of the set and one outside the set belong to the surface as well

        Returns:
            a numpy array of int with 2 columns, one row [element, face] per face, sorted
        """
        (numbers, faces, corners) = self._SolidSurface(elementSet)
        return np.column_stack([numbers, faces])[np.lexsort((faces, numbers))].reshape(-1, 2)

    def GetSolidSurfacePatches(self, elementSet=None, featureAngle=0.2*np.pi):
        """the connected patches of the surface of GetSolidSurfaceFaces, as candidates for interfaces and surface sets,
        e.g. a cylindrical bore, a plane face or the surface of each separate body: two faces of the surface are
        connected if they share an edge and their outward normals differ by no more than featureAngle; with
        featureAngle=None all faces that share an edge, such as the whole closed surface of a body

        Args:
            elementSet: as in GetSolidSurfaceFaces
            featureAngle: the largest angle in radians between the normals of two connected faces, the faces of a
                curved surface meshed by facets; an edge with a larger angle separates two patches; None: no limit;
                the default of 36 degrees keeps a cylinder of 12 or more facets in one patch and separates
                45-degree chamfers; a cylinder with exactly 360/featureAngle facets splits or not by rounding

        Returns:
            a list of numpy arrays of int with 2 columns, one per patch, the rows [element, face] of its faces, sorted;
            the patches in the order of their first row

        Example:
            patches = fem.GetSolidSurfacePatches()
            points = fem.GetNodePositionsAsArray()
            #the patch of the bore of radius 0.3 about the z-axis
            bore = [faces for faces in patches if np.allclose(np.linalg.norm(points[np.unique(
                    fem.GetSolidElementFaceNodes(faces))][:, :2], axis=1), 0.3)][0]
            fem.AddSurfaceSet('bore', bore)
        """
        (numbers, faces, corners) = self._SolidSurface(elementSet)
        return _SurfacePatches(numbers, faces, corners, self.GetNodePositionsAsArray(), featureAngle)

    def _SolidSurface(self, elementSet):
        """the faces of the surface of GetSolidSurfaceFaces: (numbers, faces, corners), the element numbers, the local
        faces and the outward corners, -1 as the fourth of a triangle"""
        byType = self.GetSolidElementsByType(elementSet)
        blocks = [(elementType, elements) for (elementType, (numbers, elements)) in byType.items()]
        (numbers, faces, corners) = ([np.zeros(0, dtype=int)], [np.zeros(0, dtype=int)], [np.zeros((0, 4), dtype=int)])
        for ((elementType, (elementNumbers, elements)), surface) in zip(byType.items(),
                                                                        _SolidMeshSurface(blocks, self.GetNodePositionsAsArray())):
            for (size, (rows, blockFaces, nodes)) in surface.items():
                numbers.append(elementNumbers[rows])
                faces.append(blockFaces)
                corners.append(nodes[:, :4] if size in (4, 8) else np.column_stack([nodes[:, :3], np.full(len(nodes), -1)]))
        return (np.concatenate(numbers), np.concatenate(faces), np.vstack(corners))

    #%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def _NumberOfAllElements(self):
        """the number of elements of all entries of elements, the count of the element numbers of the sets"""
        return sum(len(value) for block in self.elements for (key, value) in block.items() if key != 'Name')

    def _ClearModes(self):
        """delete the modes and what refers to them, after the nodes changed"""
        self.modeBasis = {}
        self.eigenValues = []
        self.postProcessingModes = {}
        self.interfaces = []

    def Transform(self, transformation):
        """move and rotate the mesh by a homogeneous transformation: the node positions p become A p + t, the mass and
        stiffness matrices are rotated with the nodes (T M T^T, T the block-diagonal of the rotations A); the elements,
        sets, surfaces and ties stay; the modes and interfaces are deleted, as they refer to the earlier positions;
        e.g. to place a part before Merge

        Args:
            transformation: the homogeneous transformation, an exu.HT or a 4x4 matrix (e.g. of HTtranslate)

        Example:
            part = FEMmodel()
            part.CreateBlockMesh(size=[1,1,1], divisions=[2,2,2])
            part.Transform(exu.HT(rotation=RotationMatrixZ(0.5*np.pi), translation=[1,0,0])) #rotated about z, then moved
        """
        import scipy.sparse
        H = exu.HT(transformation)
        A = np.array(H.rotation)
        self.nodes['Position'] = self._NodePositions('Transform') @ A.T + np.array(H.translation)
        if not H.HasNoRotation():
            T = scipy.sparse.kron(scipy.sparse.identity(len(self.nodes['Position']), format='csr'), A, format='csr')
            for name in ['massMatrix', 'stiffnessMatrix']:
                if getattr(self, name) is not None:
                    setattr(self, name, (T @ getattr(self, name) @ T.T).tocsr())
        self._ClearModes()

    def ScaleGeometry(self, factor, keepMatrices=False):
        """scale the mesh by factor about the origin, e.g. factor=1e-3 for a mesh in mm (as of a model in mm-t-s) in a
        model in m: the node positions p become factor*p; the elements, the sets, the surfaces and the ties stay, as
        they do not depend on the size, and so do the node weights (normalized weights do not depend on it, the areas of
        GetNodeWeightsFromSurfaceAreas(normalizeWeights=False) are those of the earlier size); the modes, eigenvalues, post processing modes and interfaces
        are deleted, as they belong to the earlier geometry; the materials in metaData and metaData['units'] are not
        changed - set the materials in the units of the scaled mesh (SetMaterial). The mass and stiffness matrices
        depend on the units of mass and force as well, so that no factor of the geometry converts them: a mesh with
        matrices raises a ValueError, unless keepMatrices=True keeps them unchanged, e.g. to convert imported matrices
        of mm-t-s to SI by ScaleMassMatrix(1e3) (t to kg) and ScaleStiffnessMatrix(1e3) (N/mm to N/m); scale the
        geometry before ComputeMassAndStiffnessMatrices otherwise

        Args:
            factor: the scale factor of the node positions, positive
            keepMatrices: True to keep mass and stiffness matrices unchanged; False to refuse a mesh with matrices

        Example:
            fem.ImportFromAbaqusInputFile('partInMillimeters.inp') #with the materials of mm-t-s
            fem.ScaleGeometry(1e-3)                                 #the mesh in m
            fem.SetMaterial(MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3))
            fem.ComputeMassAndStiffnessMatrices()
        """
        if not np.isfinite(factor) or factor <= 0:
            raise ValueError('FEMmodel.ScaleGeometry: factor must be positive, not ' + str(factor))
        if not keepMatrices and (self.massMatrix is not None or self.stiffnessMatrix is not None):
            raise ValueError('FEMmodel.ScaleGeometry: the mesh has mass or stiffness matrices, which the geometry factor '
                             'does not convert; scale the geometry before ComputeMassAndStiffnessMatrices, or give '
                             'keepMatrices=True and convert their units by ScaleMassMatrix and ScaleStiffnessMatrix')
        self.nodes['Position'] = self._NodePositions('ScaleGeometry')*float(factor)
        self._ClearModes()

    def ConvertToQuadraticElements(self):
        """convert the linear solid elements into quadratic ones with a mid node on each edge: Tet4 into Tet10, Hex8 into
        Hex20 and Wedge6 into Wedge15, in the node order of Abaqus; the mid node of an edge is shared by all elements
        at the edge, and is the existing mid node where the edge is an edge of a quadratic element of the mesh; the
        new nodes are added after the existing ones, at the midpoints of the straight edges, so that the geometry stays
        that of the linear mesh (a curved surface keeps its facets); the element numbers, the element sets and the
        surface sets [element, face] stay; a node set gets the mid nodes of the edges whose two nodes are in the set,
        with the weight 0 if the set has weights (compute the weights of the quadratic mesh again, e.g. by
        GetNodeWeightsFromSurfaceAreas); the surface is computed again (VolumeToSurfaceElements); the mass and stiffness
        matrices, the modes, the post processing modes and the interfaces are deleted, as they belong to the linear
        mesh; a mesh with Pyramid5 elements (there is no quadratic pyramid) or with ties (TieSurfaces) is refused

        Returns:
            a numpy array of int with 2 columns, the nodes of the edge of each new node, in the order of the new nodes

        Example:
            fem = FEMmodel()
            fem.ImportFromAbaqusInputFile('partTet4.inp')
            fem.ConvertToQuadraticElements()  #the mesh of Tet10
            fem.CheckMesh(verbose=True)
            fem.ComputeMassAndStiffnessMatrices()
        """
        where = 'FEMmodel.ConvertToQuadraticElements'
        positions = self._NodePositions('ConvertToQuadraticElements')
        nNodes = len(positions)
        if self.ties:
            raise ValueError(where + ': the mesh has ties; convert the elements before TieSurfaces')
        keys = [(b, key) for (b, block) in enumerate(self.elements) for key in block if key != 'Name']
        if any(key == 'Pyramid5' and len(self.elements[b][key]) for (b, key) in keys):
            raise ValueError(where + ': the mesh has Pyramid5 elements, which have no quadratic type')
        for (b, key) in keys:
            if key in _quadraticType and _quadraticType[key] in self.elements[b]:
                raise ValueError(where + ': a block of elements has ' + key + ' and ' + _quadraticType[key]
                                 + ' elements; give them in separate blocks of elements')

        #the edges of all linear elements, and the existing mid nodes of the edges of the quadratic elements
        linearEdges = []
        (knownEdges, knownMidNodes) = ([np.zeros((0, 2), dtype=int)], [np.zeros(0, dtype=int)])
        for (b, key) in keys:
            elements = np.array(self.elements[b][key], dtype=int).reshape(-1, _solidElementNodes.get(key, 1))
            if key in _quadraticType:
                linearEdges.append(np.sort(elements[:, _solidElementEdges[key]], axis=2).reshape(-1, 2))
            elif key in _linearType:
                edges = _solidElementEdges[_linearType[key]]
                knownEdges.append(np.sort(elements[:, edges], axis=2).reshape(-1, 2))
                knownMidNodes.append(elements[:, _solidElementCorners[key] + np.arange(len(edges))].ravel())
        if len(linearEdges) == 0:
            return np.zeros((0, 2), dtype=int)
        (edges, edgeIndex) = np.unique(np.vstack(linearEdges), axis=0, return_inverse=True)
        edgeIndex = edgeIndex.ravel()
        #the edges with a mid node already: the mid node of their first quadratic element
        (knownEdges, knownMidNodes) = (np.vstack(knownEdges), np.concatenate(knownMidNodes))
        midNodes = np.full(len(edges), -1)
        if len(knownEdges):
            (known, first) = np.unique(knownEdges, axis=0, return_index=True)
            allEdges = np.vstack([known, edges])
            (unique, inverse) = np.unique(allEdges, axis=0, return_inverse=True)
            inverse = inverse.ravel()
            byUnique = np.full(len(unique), -1)
            byUnique[inverse[:len(known)]] = knownMidNodes[first]
            midNodes = byUnique[inverse[len(known):]]
        isNew = midNodes < 0
        newEdges = edges[isNew]
        midNodes[isNew] = nNodes + np.arange(len(newEdges))

        #the elements, in their blocks and their order
        offset = 0
        for (b, block) in enumerate(self.elements):
            newBlock = {}
            for (key, value) in block.items():
                if key not in _quadraticType:
                    newBlock[key] = value
                    continue
                elements = np.array(value, dtype=int).reshape(-1, _solidElementNodes[key])
                nEdges = len(_solidElementEdges[key])
                mids = midNodes[edgeIndex[offset:offset + nEdges*len(elements)]].reshape(-1, nEdges)
                offset += nEdges*len(elements)
                newBlock[_quadraticType[key]] = np.hstack([elements, mids])
            self.elements[b] = newBlock

        #the node sets: the mid nodes of the edges whose two nodes are in the set
        for entry in self.nodeSets:
            numbers = np.array(entry['NodeNumbers'], dtype=int)
            inSet = np.zeros(nNodes, dtype=bool)
            inSet[numbers] = True
            added = nNodes + np.nonzero(inSet[newEdges[:, 0]] & inSet[newEdges[:, 1]])[0]
            entry['NodeNumbers'] = np.concatenate([numbers, added])
            if 'NodeWeights' in entry:
                entry['NodeWeights'] = np.concatenate([np.array(entry['NodeWeights'], dtype=float), np.zeros(len(added))])
        if 'nodeLabels' in self.metaData:
            self.metaData['nodeLabels'] = list(self.metaData['nodeLabels']) + [''] * len(newEdges)

        self.nodes['Position'] = np.vstack([positions, 0.5*(positions[newEdges[:, 0]] + positions[newEdges[:, 1]])])
        self.massMatrix = None
        self.stiffnessMatrix = None
        self.VolumeToSurfaceElements()
        self._ClearModes()
        return newEdges

    def ConvertToTetrahedra(self):
        """split the hexahedra, wedges and pyramids of the mesh into tetrahedra, e.g. for a material with a history
        (plasticity, viscoelasticity, a user law with a history), which the tetrahedra take: Hex8, Wedge6 and Pyramid5
        into Tet4, Hex20 and Wedge15 into Tet10, in the node order of Abaqus and positively oriented; the tetrahedra
        stay. Each element is split into the tetrahedra from its corner of the smallest node number to the faces that
        do not contain it - 6 per hexahedron, 3 per wedge, 2 per pyramid -, and a quadrilateral face by its diagonal from
        its corner of the smallest node number, so that the tetrahedra of neighbouring elements share their faces in
        any conforming mesh (Dompierre et al., How to subdivide pyramids, prisms and hexahedra into tetrahedra, 1999) -
        a quadrilateral face that meets the two triangles of tetrahedra directly does not conform before the conversion
        and is not made to conform by it;
        a strongly distorted element, for which one of these tetrahedra would be turned inside out, is split about a new
        node at its centroid instead, and an element too distorted for this as well raises a ValueError. The quadratic elements keep their nodes; the new mid nodes of the tetrahedra - the centres
        of the quadrilateral faces, the centre of a hexahedron on its diagonal - are placed by the shape functions of
        the element, shared by the elements at the face. The tetrahedra of an element follow each other in the
        order of the elements; the element sets get the tetrahedra of their elements, the surface sets the faces of
        the tetrahedra on their faces, a node set the new nodes between two of its nodes (the weight 0 if the set has
        weights; compute the weights of the new mesh again, e.g. by GetNodeWeightsFromSurfaceAreas); the materials of
        the element sets stay; the surface is computed again (VolumeToSurfaceElements); the mass and stiffness
        matrices, the modes, the post processing modes and the interfaces are deleted, as they belong to the earlier
        elements; a mesh with ties (TieSurfaces) is refused

        Returns:
            a numpy array of int, the element number of the original mesh of each tetrahedron, in the order of the
            element numbers of the converted mesh

        Example:
            fem = FEMmodel()
            fem.CreateBlockMesh(size=[1,0.2,0.2], divisions=[10,2,2], elementType='Hex20')
            fem.ConvertToTetrahedra()  #the mesh of Tet10, 6 per hexahedron
            fem.CheckMesh(verbose=True)
        """
        from exudyn.cFEM import ShapeFunctions
        from .CMS import _PositivelyOrientedTets
        where = 'FEMmodel.ConvertToTetrahedra'
        positions = self._NodePositions('ConvertToTetrahedra')
        nNodes = len(positions)
        if self.ties:
            raise ValueError(where + ': the mesh has ties; convert the elements before TieSurfaces')
        oldBlocks = self._SolidElementBlocks()
        nOld = sum(len(elements) for (elementType, elements, first) in oldBlocks)

        #the tetrahedra of each list of elements: the corners, the new nodes at the centroids, the keys of the new mid nodes
        chunks = [] #(block, tetrahedral type, tets of mesh nodes or new nodes, old element numbers)
        centroidPositions = []
        (midKeys, midPositions) = ([np.zeros((0, 2), dtype=int)], [np.zeros((0, 3))])
        nCentroids = 0
        first = 0
        for (b, block) in enumerate(self.elements):
            for (elementType, value) in block.items():
                if elementType not in _solidElementNodes:
                    continue
                elements = np.array(value, dtype=int).reshape(-1, _solidElementNodes[elementType])
                if elementType in ('Tet4', 'Tet10') or len(elements) == 0:
                    chunks.append((b, elementType, elements, first + np.arange(len(elements))))
                    first += len(elements)
                    continue
                (local, owner, centroid) = _ElementTetrahedra(elementType, elements, positions)
                nCorners = _solidElementCorners[elementType]
                centroidNodes = np.full(len(elements), -1)
                centroidNodes[centroid] = nNodes + nCentroids + np.arange(len(centroid))
                nCentroids += len(centroid)
                nodes = np.hstack([elements[:, :nCorners], centroidNodes[:, None]]) #the corners and the centroid
                tets = nodes[owner[:, None], local]
                if elementType in _linearType: #the mid nodes of the edges 01, 12, 20, 03, 13, 23 of the tetrahedra
                    natural = np.array(_naturalCorners[elementType], dtype=float)
                    centroidPositions.append(np.einsum('n,knd->kd', ShapeFunctions(elements.shape[1], natural[-1])[0],
                                                       positions[elements[centroid]]))
                    localMid = np.full((nCorners + 1, nCorners + 1), -1)
                    for (k, (i, j)) in enumerate(_solidElementEdges[_linearType[elementType]]):
                        localMid[i, j] = localMid[j, i] = nCorners + k
                    shapes = np.array([[ShapeFunctions(elements.shape[1], 0.5*(natural[i] + natural[j]))[0]
                                        for j in range(nCorners + 1)] for i in range(nCorners + 1)])
                    mids = np.zeros((len(tets), 6), dtype=int)
                    for (k, (i, j)) in enumerate([[0, 1], [1, 2], [2, 0], [0, 3], [1, 3], [2, 3]]):
                        (li, lj) = (local[:, i], local[:, j])
                        existing = localMid[li, lj] >= 0
                        mids[existing, k] = elements[owner[existing], localMid[li[existing], lj[existing]]]
                        new = np.nonzero(~existing)[0]
                        mids[new, k] = -1 - (sum(len(keys) for keys in midKeys) + np.arange(len(new))) #numbered below
                        midKeys.append(np.sort(tets[new][:, [i, j]], axis=1))
                        midPositions.append(np.einsum('kn,knd->kd', shapes[li[new], lj[new]], positions[elements[owner[new]]]))
                    tets = np.hstack([tets, mids])
                else:
                    centroidPositions.append(np.mean(positions[elements[centroid]], axis=1))
                chunks.append((b, _tetrahedralType[elementType], tets, first + owner))
                first += len(elements)

        #the new mid nodes, one per pair of nodes, after the mesh nodes and the centroids; the mid node of a Tet10 of the
        #mesh where the pair is its edge
        (midKeys, midPositions) = (np.vstack(midKeys), np.vstack(midPositions))
        (edges, firstKey, keyIndex) = np.unique(midKeys, axis=0, return_index=True, return_inverse=True)
        edgeNodes = np.full(len(edges), -1)
        tet10 = [tets for (b, kind, tets, old) in chunks if kind == 'Tet10' and len(tets) and tets.min() >= 0] #those of the mesh
        if len(edges) and len(tet10):
            tet10 = np.vstack(tet10)
            knownEdges = np.sort(tet10[:, _solidElementEdges['Tet4']], axis=2).reshape(-1, 2)
            knownNodes = tet10[:, 4:].ravel()
            (unique, inverse) = np.unique(np.vstack([knownEdges, edges]), axis=0, return_inverse=True)
            inverse = inverse.ravel()
            byUnique = np.full(len(unique), -1)
            byUnique[inverse[:len(knownEdges)]] = knownNodes
            edgeNodes = byUnique[inverse[len(knownEdges):]]
        isNew = edgeNodes < 0
        newEdges = edges[isNew]
        edgeNodes[isNew] = nNodes + nCentroids + np.arange(len(newEdges))
        midNumbers = edgeNodes[keyIndex.ravel()]
        allPositions = np.vstack([positions] + centroidPositions + [midPositions[firstKey[isNew]]])

        #the elements, in their blocks: the tetrahedra of a block in one list per type, in the order of the elements
        newElements = []
        oldOf = []
        for (b, block) in enumerate(self.elements):
            lists = {}
            for (bb, kind, tets, old) in chunks:
                if bb == b:
                    if kind == 'Tet10':
                        tets = tets.copy()
                        pending = tets < 0
                        tets[pending] = midNumbers[-1 - tets[pending]]
                    lists.setdefault(kind, []).append((tets, old))
            newBlock = {key: value for (key, value) in block.items() if key not in _solidElementNodes}
            for (kind, parts) in lists.items():
                newBlock[kind] = _PositivelyOrientedTets(allPositions, np.vstack([tets for (tets, old) in parts]))
                oldOf.append(np.concatenate([old for (tets, old) in parts]))
            newElements.append(newBlock)
        oldOf = np.concatenate(oldOf) if len(oldOf) else np.zeros(0, dtype=int)

        #the surface sets: the faces of the tetrahedra on the faces of the sets, found by their sorted corners
        if len(self.surfaceSets):
            tetFaces = {}
            #the tetrahedra in the order of the element numbers: the lists of each block in their order
            allTets = np.vstack([block[kind][:, :4] for block in newElements for kind in block if kind in ('Tet4', 'Tet10')] + [np.zeros((0, 4), dtype=int)])
            wanted = np.zeros(nOld, dtype=bool)
            for entry in self.surfaceSets:
                wanted[np.array(entry['Faces'], dtype=int).reshape(-1, 2)[:, 0]] = True
            for e in np.nonzero(wanted[oldOf])[0]:
                for (face, faceNodes) in enumerate(_solidElementFaces['Tet4']):
                    tetFaces[(int(oldOf[e]),) + tuple(sorted(allTets[e, faceNodes]))] = (int(e), face)
            oldElements = {}
            for (elementType, elements, firstOld) in oldBlocks:
                for k in range(len(elements)):
                    oldElements[firstOld + k] = (elementType, elements[k])
            for entry in self.surfaceSets:
                faces = []
                for (e, f) in np.array(entry['Faces'], dtype=int).reshape(-1, 2):
                    (elementType, element) = oldElements[int(e)]
                    linear = _linearType.get(elementType, elementType)
                    corners = element[:_solidElementCorners[elementType]][None, :]
                    for triangle in _FaceTriangles(linear, corners)[f][0]:
                        faces.append(tetFaces[(int(e),) + tuple(sorted(element[triangle]))])
                entry['Faces'] = np.unique(np.array(faces, dtype=int).reshape(-1, 2), axis=0).reshape(-1, 2)
        for entry in self.elementSets:
            entry['ElementNumbers'] = np.nonzero(np.isin(oldOf, np.array(entry['ElementNumbers'], dtype=int)))[0]

        #the node sets: the new mid nodes between two nodes of the set
        for entry in self.nodeSets:
            numbers = np.array(entry['NodeNumbers'], dtype=int)
            inSet = np.zeros(nNodes + nCentroids, dtype=bool)
            inSet[numbers] = True
            added = nNodes + nCentroids + np.nonzero(inSet[newEdges[:, 0]] & inSet[newEdges[:, 1]])[0]
            entry['NodeNumbers'] = np.concatenate([numbers, added])
            if 'NodeWeights' in entry:
                entry['NodeWeights'] = np.concatenate([np.array(entry['NodeWeights'], dtype=float), np.zeros(len(added))])
        if 'nodeLabels' in self.metaData:
            self.metaData['nodeLabels'] = list(self.metaData['nodeLabels']) + [''] * (len(allPositions) - nNodes)

        self.elements = newElements
        self.nodes['Position'] = allPositions
        self.massMatrix = None
        self.stiffnessMatrix = None
        self.VolumeToSurfaceElements()
        self._ClearModes()
        return oldOf

    def MergeCoincidentNodes(self, tolerance=1e-8):
        """merge the nodes at the same position into one node, e.g. of parts meshed separately with matching faces
        (see Merge): the elements, the node sets (the weights of merged nodes added) and the mass and stiffness matrices
        (summed) take the merged nodes, the surface is recomputed from the elements; the nodes are numbered in the order
        of their first one. The modes, post processing modes and interfaces are deleted, as they refer to the separate
        nodes

        Args:
            tolerance: nodes closer than tolerance in each coordinate are merged, also along chains of such nodes

        Returns:
            a numpy array of int, the new number of each old node

        Example:
            fem.Merge(otherFem)
            fem.MergeCoincidentNodes(tolerance=1e-8)
        """
        import scipy.sparse
        from scipy.spatial import cKDTree
        from scipy.sparse.csgraph import connected_components
        if self.ties:
            raise ValueError('FEMmodel.MergeCoincidentNodes: the mesh has ties; merge the nodes before TieSurfaces')
        positions = self._NodePositions('MergeCoincidentNodes')
        n = len(positions)
        pairs = cKDTree(positions).query_pairs(tolerance, p=np.inf, output_type='ndarray')
        graph = scipy.sparse.coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(n, n))
        (count, groups) = connected_components(graph, directed=False)
        first = np.full(count, n)
        np.minimum.at(first, groups, np.arange(n)) #the first node of each group
        order = np.argsort(first)
        newNumber = np.empty(count, dtype=int)
        newNumber[order] = np.arange(count)
        mapping = newNumber[groups]
        if count == n:
            return mapping

        for block in self.elements:
            for (key, value) in block.items():
                if key != 'Name' and len(value):
                    merged = mapping[np.array(value, dtype=int)]
                    if any(len(set(row)) != len(row) for row in merged.tolist()):
                        raise ValueError('FEMmodel.MergeCoincidentNodes: nodes of one element are merged; the tolerance '
                                         + str(tolerance) + ' is too large for the mesh')
                    block[key] = merged
        for entry in self.nodeSets:
            numbers = mapping[np.array(entry['NodeNumbers'], dtype=int)]
            (entry['NodeNumbers'], inverse) = np.unique(numbers, return_inverse=True)
            if 'NodeWeights' in entry:
                weights = np.zeros(len(entry['NodeNumbers']))
                np.add.at(weights, inverse, np.array(entry['NodeWeights'], dtype=float))
                entry['NodeWeights'] = weights
        if self.massMatrix is not None or self.stiffnessMatrix is not None:
            rows = np.arange(3*n)
            T = scipy.sparse.csr_matrix((np.ones(3*n), (rows, 3*np.repeat(mapping, 3) + rows % 3)), shape=(3*n, 3*count))
            if self.massMatrix is not None:
                self.massMatrix = (T.T @ scipy.sparse.csr_matrix(self.massMatrix) @ T).tocsr()
            if self.stiffnessMatrix is not None:
                self.stiffnessMatrix = (T.T @ scipy.sparse.csr_matrix(self.stiffnessMatrix) @ T).tocsr()
        self.nodes['Position'] = positions[first[order]]
        if len(self.elements):
            self.VolumeToSurfaceElements()
        else:
            for surface in self.surface:
                for (key, value) in surface.items():
                    if key != 'Name':
                        surface[key] = mapping[np.array(value, dtype=int)]
        self._ClearModes()
        return mapping

    def Merge(self, otherFem, tolerance=None):
        """add the mesh of another FEMmodel to this one: its nodes after those of this mesh, its element lists after
        those of this mesh (the element numbers of its element and surface sets shifted), its sets (the names must
        differ from those of this mesh) and its surface; the mass and stiffness matrices are joined block-diagonally if
        both meshes have them, else deleted; the materials are kept if both meshes have the same ones, else deleted (set
        them again with SetMaterial); with tolerance, MergeCoincidentNodes joins the nodes at the same position, so that
        parts meshed separately with matching faces become one mesh

        Args:
            otherFem: the FEMmodel added; it is not changed
            tolerance: None to keep all nodes; else the tolerance of MergeCoincidentNodes

        Returns:
            [nodesThis, nodesOther]: numpy arrays of the node numbers of the nodes of this mesh and of otherFem in the
            merged mesh

        Example:
            part0 = FEMmodel(); part0.CreateBlockMesh(size=[1,1,1], divisions=[2,2,2])
            part1 = FEMmodel(); part1.CreateBlockMesh(size=[1,1,1], divisions=[2,2,2], transformation=exu.HT(translation=[1,0,0]))
            part0.Merge(part1, tolerance=1e-8) #one block of 4 x 2 x 2 cells
        """
        import scipy.sparse
        if self.ties or otherFem.ties:
            raise ValueError('FEMmodel.Merge: a mesh has ties; merge the meshes before TieSurfaces')
        for (attribute, kind) in [('nodeSets', 'node'), ('elementSets', 'element'), ('surfaceSets', 'surface')]:
            common = {entry['Name'] for entry in getattr(self, attribute)} & {entry['Name'] for entry in getattr(otherFem, attribute)}
            if len(common):
                raise ValueError('FEMmodel.Merge: both meshes have the ' + kind + ' sets ' + str(sorted(common))
                                 + '; rename them before merging')
        positions = self._NodePositions('Merge') if 'Position' in self.nodes else np.zeros((0, 3))
        otherPositions = otherFem._NodePositions('Merge')
        (nodeOffset, elementOffset) = (len(positions), self._NumberOfAllElements())

        for block in otherFem.elements:
            self.elements.append({key: (value if key == 'Name' else np.array(value, dtype=int) + nodeOffset)
                                  for (key, value) in block.items()})
        for entry in otherFem.nodeSets:
            self.nodeSets.append(dict(entry, NodeNumbers=np.array(entry['NodeNumbers'], dtype=int) + nodeOffset))
        for entry in otherFem.elementSets:
            self.elementSets.append(dict(entry, ElementNumbers=np.array(entry['ElementNumbers'], dtype=int) + elementOffset))
        for entry in otherFem.surfaceSets:
            self.surfaceSets.append(dict(entry, Faces=np.array(entry['Faces'], dtype=int).reshape(-1, 2) + [elementOffset, 0]))
        if self.massMatrix is not None and otherFem.massMatrix is not None:
            self.massMatrix = scipy.sparse.block_diag([self.massMatrix, otherFem.massMatrix], format='csr')
        else:
            self.massMatrix = None
        if self.stiffnessMatrix is not None and otherFem.stiffnessMatrix is not None:
            self.stiffnessMatrix = scipy.sparse.block_diag([self.stiffnessMatrix, otherFem.stiffnessMatrix], format='csr')
        else:
            self.stiffnessMatrix = None
        if str(self.metaData.get('materials', [])) != str(otherFem.metaData.get('materials', [])):
            self.metaData.pop('materials', None)
        self.nodes['Position'] = np.vstack([positions, otherPositions])
        if len(self.elements):
            self.VolumeToSurfaceElements()
        else:
            for surface in otherFem.surface:
                self.surface.append({key: (value if key == 'Name' else np.array(value, dtype=int) + nodeOffset)
                                     for (key, value) in surface.items()})
        self._ClearModes()

        mapping = np.arange(nodeOffset + len(otherPositions))
        if tolerance is not None:
            mapping = self.MergeCoincidentNodes(tolerance)
        return [mapping[:nodeOffset], mapping[nodeOffset:]]

    def TieSurfaces(self, slaveSurfaceSet, masterSurfaceSet, tolerance=1e-6):
        """tie the nodes of a slave surface to the faces of a master surface, for parts meshed separately whose faces do
        not match (as the *TIE of Abaqus): each node of the slave faces follows the point of the master faces closest to
        it, u_s = sum_k N_k u_m,k with the shape functions N_k of the master face, triangles of 3 or 6 nodes and
        quadrilaterals of 4 or 8 nodes of every element type (exudyn.cFEM.FaceShapeFunctions), the point by
        FaceClosestPoint, also on curved faces; the tie is stored in ties as constraints, one entry per size of the
        master faces, which ComputeEigenmodes, ComputeEigenmodesWithBoundaryNodes, ComputeHurtyCraigBamptonModes and
        CheckStaticResponse add to their sparse solves, so that the modes of the tied parts are those of one body; the
        mass and stiffness matrices stay those of the separate parts, so that a model of the matrices
        (ObjectGenericODE2, ObjectFFRF, CreateSolidFEM, ComputeCampbellDiagram) does not see the tie; slave nodes that
        are nodes of the master faces are not tied; the faces of the slave are usually the finer ones; the tie of the
        nodes reproduces a linear field, but passes the patch test of a constant stress across the tie only where the
        slave faces subdivide the master faces, otherwise the stress near the tie is approximate

        Args:
            slaveSurfaceSet: the name of the surface set of the slave faces (AddSurfaceSet)
            masterSurfaceSet: the name of the surface set of the master faces
            tolerance: the largest distance of a slave node from the master faces, in the length unit of the mesh; a
                node farther away raises a ValueError

        Returns:
            the number of tied slave nodes

        Example:
            fem.AddSurfaceSet('fine', fem.GetSolidElementFaces(nodesFine))
            fem.AddSurfaceSet('coarse', fem.GetSolidElementFaces(nodesCoarse))
            fem.TieSurfaces('fine', 'coarse', tolerance=1e-6)
        """
        from scipy.spatial import cKDTree
        from exudyn.cFEM import FaceShapeFunctions, FaceClosestPoint
        where = 'FEMmodel.TieSurfaces'
        positions = self._NodePositions('TieSurfaces')

        def FaceNodes(name):
            """the node rows of the faces of a surface set, per number of face nodes"""
            faces = self.GetSurfaceSet(name)
            if len(faces) == 0:
                raise ValueError(where + ': the surface set ' + name + ' has no faces')
            rows = {nodesPerFace: self.GetSolidElementFaceNodes(faces, nodesPerFace=nodesPerFace) for nodesPerFace in (3, 4, 6, 8)}
            return {nodesPerFace: nodes for (nodesPerFace, nodes) in rows.items() if len(nodes)}
        master = FaceNodes(masterSurfaceSet)
        masterAll = np.unique(np.concatenate([nodes.ravel() for nodes in master.values()]))
        slaveNodes = np.setdiff1d(np.unique(np.concatenate([nodes.ravel() for nodes in FaceNodes(slaveSurfaceSet).values()])), masterAll)
        tiedBefore = np.intersect1d(slaveNodes, np.concatenate([np.array(tie['slaveNodes'], dtype=int) for tie in self.ties] + [[]]))
        if len(tiedBefore):
            raise ValueError(where + ': ' + str(len(tiedBefore)) + ' slave nodes are tied already, e.g. node '
                             + str(tiedBefore[0]) + '; a node is the slave of one tie only')

        best = [(np.inf, 0, None, None)] * len(slaveNodes) #(distance, nodesPerFace, master face nodes, local coordinates)
        for (nodesPerFace, nodes) in master.items():
            X = positions[nodes] #(faces, nodes, 3)
            centers = np.mean(X, axis=1)
            radius = np.max(np.sqrt(np.sum((X - centers[:, None, :])**2, axis=2))) #the largest distance of a node from its center
            for (j, candidates) in enumerate(cKDTree(centers).query_ball_point(positions[slaveNodes], radius + tolerance)):
                if len(candidates) == 0:
                    continue
                candidates = np.array(candidates, dtype=int)
                (local, distance, iterations) = FaceClosestPoint(X[candidates], positions[slaveNodes[j]])
                k = int(np.argmin(distance))
                if distance[k] < best[j][0]:
                    best[j] = (distance[k], nodesPerFace, nodes[candidates[k]], local[k])
        far = [(node, b[0]) for (node, b) in zip(slaveNodes, best) if not b[0] <= tolerance]
        if len(far):
            raise ValueError(where + ': ' + str(len(far)) + ' nodes of ' + slaveSurfaceSet + ' are farther than tolerance='
                             + str(tolerance) + ' from the faces of ' + masterSurfaceSet + ', e.g. node ' + str(far[0][0])
                             + ' at distance ' + str(far[0][1]) + '; restrict the slave surface to the master')
        for nodesPerFace in master:
            tied = [j for j in range(len(slaveNodes)) if best[j][1] == nodesPerFace]
            if len(tied):
                self.ties.append({'slaveNodes': slaveNodes[tied],
                                  'masterNodes': np.array([best[j][2] for j in tied], dtype=int),
                                  'weights': np.array([FaceShapeFunctions(nodesPerFace, best[j][3])[0] for j in tied])})
        return len(slaveNodes)

    def _TieConstraintMatrix(self):
        """the constraint rows C u = 0 of the ties of TieSurfaces, three per slave node (u_s - sum_k N_k u_m,k), on the
        coordinates of all nodes, as a sparse matrix"""
        import scipy.sparse
        n = 3*len(self.nodes['Position'])
        (rows, columns, values) = ([], [], [])
        row = 0
        for tie in self.ties:
            slaveNodes = np.array(tie['slaveNodes'], dtype=int)
            masterNodes = np.array(tie['masterNodes'], dtype=int)
            weights = np.array(tie['weights'], dtype=float)
            for i in range(3):
                tieRows = row + 3*np.arange(len(slaveNodes)) + i
                rows += [tieRows, np.repeat(tieRows, masterNodes.shape[1])]
                columns += [3*slaveNodes + i, (3*masterNodes + i).ravel()]
                values += [np.ones(len(slaveNodes)), -weights.ravel()]
            row += 3*len(slaveNodes)
        if row == 0:
            return scipy.sparse.csr_matrix((0, n))
        return scipy.sparse.csr_matrix((np.concatenate(values), (np.concatenate(rows), np.concatenate(columns))), shape=(row, n))

    #%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def _SolidElementBlocks(self):
        """the solid elements of the mesh as [(elementType, elements, first)]: the blocks of elements in their order, in a
        block the element types in their order, with the element number of the first element of each; the element
        numbers of the mesh count the elements in this order, as ImportFromAbaqusInputFile numbers them"""
        blocks = []
        first = 0
        for block in self.elements:
            for (elementType, elements) in block.items():
                if elementType not in _solidElementNodes:
                    continue
                elements = np.array(elements, dtype=int).reshape(-1, _solidElementNodes[elementType])
                blocks.append((elementType, elements, first))
                first += len(elements)
        return blocks

    def GetSolidElementsByType(self, elementSet=None):
        """the solid elements of the mesh per element type, with their element numbers: the element numbers of the mesh
        count the elements of all blocks of elements in their order, in a block the types in their order (the numbering
        of the element sets, of the surface sets and of ImportFromAbaqusInputFile); with elementSet the elements of that
        set, numbered by their position in the set

        Args:
            elementSet: None for all elements, or the name or the index of an element set of fem.elementSets

        Returns:
            a dict {elementType: (elementNumbers, elements)} of the types of the mesh (of the set), in the order in which
            they first occur: elementNumbers a numpy array of the element numbers (of the mesh, or the positions in the
            set), elements the rows of the mesh node numbers in the node order of Abaqus, 4 (Tet4), 10 (Tet10), 8 (Hex8),
            20 (Hex20), 6 (Wedge6), 15 (Wedge15) or 5 (Pyramid5) columns

        Example:
            for (elementType, (numbers, elements)) in fem.GetSolidElementsByType().items():
                print(elementType, len(elements), 'elements')
        """
        blocks = self._SolidElementBlocks()
        nElements = sum(len(elements) for (elementType, elements, first) in blocks)
        local = np.arange(nElements)
        name = self._ElementSetName(elementSet, 'GetSolidElements')
        if name is not None:
            members = self.GetElementSet(name)
            if len(members) and (members.min() < 0 or members.max() >= nElements):
                raise ValueError('FEMmodel.GetSolidElements: the element set ' + name + ' has element numbers outside 0..'
                                 + str(nElements - 1))
            local = np.full(nElements, -1)
            local[members] = np.arange(len(members))
        result = {}
        for (elementType, elements, first) in blocks:
            numbers = local[first:first + len(elements)]
            inSet = numbers >= 0
            (previousNumbers, previousElements) = result.get(elementType, (np.zeros(0, dtype=int),
                                                                          np.zeros((0, elements.shape[1]), dtype=int)))
            result[elementType] = (np.concatenate([previousNumbers, numbers[inSet]]), np.vstack([previousElements, elements[inSet]]))
        for (elementType, (numbers, elements)) in list(result.items()):
            if len(numbers) == 0:
                del result[elementType]
                continue
            order = np.argsort(numbers, kind='stable') #in the order of the set
            result[elementType] = (numbers[order], elements[order])
        return result

    def GetSolidElements(self, elementSet=None, elementType=None, padded=False):
        """the solid elements of a mesh of one element type as one array, one element per row in the node order of
        Abaqus, as the importers and the mesh generators store them; the rows are the element numbers of the mesh (of
        the element sets and the surface sets, GetSolidElementsByType); with elementSet only the elements of that set,
        in its order; a mesh of several types gives the elements of one of them by elementType, or all of them with
        padded=True, as the elementNodes of ObjectSolidFEM take them

        Args:
            elementSet: None for all elements, or the name or the index of an element set of fem.elementSets
            elementType: None for a mesh (or a set) of one type; else 'Tet4', 'Tet10', 'Hex8', 'Hex20', 'Wedge6',
                'Wedge15' or 'Pyramid5', the elements of that type, whose element numbers are those of
                GetSolidElementsByType
            padded: True: the elements of all types, one row per element number, with as many columns as the largest
                element has nodes, the rows of the smaller elements ending with -1, so that the type of an element is
                the number of its nodes before the -1; for a mesh of one type the same array as without padded

        Returns:
            a numpy array of the mesh node numbers, 4 columns (Tet4, C3D4), 10 (Tet10, C3D10), 8 (Hex8, C3D8), 20 (Hex20,
            C3D20), 6 (Wedge6, C3D6), 15 (Wedge15, C3D15) or 5 (Pyramid5, C3D5); with padded those of the largest type
        """
        byType = self.GetSolidElementsByType(elementSet)
        if elementType is not None:
            if elementType not in _solidElementNodes:
                raise ValueError('FEMmodel.GetSolidElements: elementType must be one of ' + str(list(_solidElementNodes))
                                 + ', not ' + repr(elementType))
            return byType.get(elementType, (None, np.zeros((0, _solidElementNodes[elementType]), dtype=int)))[1]
        if len(byType) == 0:
            raise ValueError('FEMmodel.GetSolidElements: the mesh' + ('' if elementSet is None else ' (its element set)')
                             + ' has no solid elements')
        if padded:
            nElements = sum(len(numbers) for (numbers, elements) in byType.values())
            result = np.full((nElements, max(elements.shape[1] for (numbers, elements) in byType.values())), -1, dtype=int)
            for (numbers, elements) in byType.values():
                result[numbers, :elements.shape[1]] = elements
            return result
        if len(byType) > 1:
            raise ValueError('FEMmodel.GetSolidElements: the mesh' + ('' if elementSet is None else ' (its element set)')
                             + ' has the element types ' + ', '.join(byType) + '; give elementType or padded=True, or use GetSolidElementsByType')
        return next(iter(byType.values()))[1]

    def GetSolidElementFaces(self, nodeNumbers, elementSet=None):
        """the faces of the solid elements whose corner nodes are all in nodeNumbers, as rows [element, face], for
        GetSolidElementFaceNodes, the surface sets and convectionFaces of ObjectSolidFEM: the element number (of the
        mesh, or of the set, GetSolidElementsByType; for a mesh of one type the row of GetSolidElements(elementSet)), the
        local face 0, 1, ... of its type as the faces S1, S2, ... of Abaqus: of Tet4 and Tet10 face 0 through the corners
        0, 1, 2, face 1 through 0, 1, 3, face 2 through 1, 2, 3, face 3 through 0, 2, 3; of Hex8 and Hex20 the faces of
        the corners 0-3, 4-7, 0-1-5-4, 1-2-6-5, 2-3-7-6, 3-0-4-7; of Wedge6 and Wedge15 the triangles 0-1-2, 3-4-5, then
        the quadrilaterals 0-1-4-3, 1-2-5-4, 2-0-3-5; of Pyramid5 the base, then the triangles 0-1-4, 1-2-4, 2-3-4, 3-0-4;
        with the nodes of a surface, e.g. of GetNodesInPlane, the faces of that surface

        Args:
            nodeNumbers: the mesh node numbers of the surface
            elementSet: as in GetSolidElements, the same as for CreateSolidFEM

        Returns:
            a numpy array of int with 2 columns, one row [element, face] per face, sorted; empty (0 x 2) if no face is found
        """
        inSet = np.zeros(len(self.nodes['Position']), dtype=bool)
        inSet[np.array(nodeNumbers, dtype=int)] = True
        faces = []
        for (elementType, (numbers, elements)) in self.GetSolidElementsByType(elementSet).items():
            for (face, faceNodes) in enumerate(_solidElementFaces[elementType]):
                for e in np.nonzero(np.all(inSet[elements[:, _FaceCorners(faceNodes)]], axis=1))[0]:
                    faces.append([int(numbers[e]), face])
        faces.sort()
        return np.array(faces, dtype=int).reshape(-1, 2)

    def GetSolidElementFaceNodes(self, faces, elementSet=None, nodesPerFace=None):
        """the mesh node numbers of element faces, as the faces of MarkerSuperElementSurface, or of MarkerNodesSurface
        with nodeNumbers the nodes in the order of the mesh nodes, for a LoadSurfacePressure: the corners
        counterclockwise seen from outside the element, whichever its orientation, then the mid nodes of the face edges
        0-1, 1-2, ... (Tet10, Hex20, Wedge15); one array has faces of one size, so the triangles and the quadrilaterals
        of a surface of wedges or pyramids, or of a mesh of several types, go into two markers, by nodesPerFace

        Args:
            faces: rows [element, face] as GetSolidElementFaces and GetSurfaceSet give them, the element number of
                GetSolidElementsByType(elementSet) (for a mesh of one type the row of GetSolidElements(elementSet)), the
                local face 0, 1, ... of its type
            elementSet: as in GetSolidElements
            nodesPerFace: None if all faces have the same number of nodes; else 3, 4, 6 or 8, the faces of that size only

        Returns:
            a numpy array of int, one row of mesh node numbers per face: 3 (Tet4, the triangles of Wedge6 and Pyramid5),
            4 (Hex8, the quadrilaterals of Wedge6 and Pyramid5), 6 (Tet10, the triangles of Wedge15) or 8 columns (Hex20,
            the quadrilaterals of Wedge15)

        Example:
            .. code-block:: python

                [oMesh, nodes] = CreateSolidFEM(mbs, fem, material)
                top = fem.GetSolidElementFaceNodes(fem.GetSolidElementFaces(fem.GetNodesInPlane([0, 0, 1], [0, 0, 1])))
                mTop = mbs.AddMarker(MarkerSuperElementSurface(bodyNumber=oMesh, faces=top))
                mbs.AddLoad(LoadSurfacePressure(markerNumber=mTop, pressure=1e5))
        """
        if nodesPerFace is not None and nodesPerFace not in (3, 4, 6, 8):
            raise ValueError('FEMmodel.GetSolidElementFaceNodes: nodesPerFace must be None, 3, 4, 6 or 8, not ' + repr(nodesPerFace))
        faces = np.array(faces, dtype=int).reshape(-1, 2)
        (bySize, indices) = self._FaceNodesBySize(faces, 'GetSolidElementFaceNodes', elementSet, returnIndices=True)
        sizes = sorted(bySize)
        if nodesPerFace is None and len(sizes) > 1:
            raise ValueError('FEMmodel.GetSolidElementFaceNodes: the faces have ' + ' and '.join(str(size) for size in sizes)
                             + ' nodes; give nodesPerFace for the faces of one size, one marker each')
        size = nodesPerFace if nodesPerFace is not None else (sizes[0] if sizes else 3)
        if size not in bySize:
            return np.zeros((0, size), dtype=int)
        return bySize[size][np.argsort(indices[size], kind='stable')] #in the order of faces

    def _FaceNodesBySize(self, faces, caller, elementSet=None, returnIndices=False):
        """the nodes of the faces [element, face] of the mesh or of elementSet as GetSolidElementFaceNodes gives them,
        outward, all faces at once: a dict {number of face nodes: node rows}; with returnIndices also a dict
        {number of face nodes: the rows in faces of the node rows}"""
        byType = self.GetSolidElementsByType(elementSet)
        nElements = sum(len(numbers) for (numbers, elements) in byType.values())
        if len(faces) != 0 and (faces[:, 0].min() < 0 or faces[:, 0].max() >= nElements or faces[:, 1].min() < 0):
            raise ValueError('FEMmodel.' + caller + ': faces must be rows [element, face] with an element number 0..'
                             + str(nElements - 1) + ' of GetSolidElementsByType and a face of its type')
        positions = self.GetNodePositionsAsArray()
        result = {}
        resultIndices = {}
        for (elementType, (numbers, elements)) in byType.items():
            table = _solidElementFaces[elementType]
            row = np.full(nElements, -1)
            row[numbers] = np.arange(len(numbers))
            selectedIndices = np.nonzero(row[faces[:, 0]] >= 0)[0]
            selected = faces[selectedIndices]
            if len(selected) == 0:
                continue
            if selected[:, 1].max() >= len(table):
                raise ValueError('FEMmodel.' + caller + ': a ' + elementType + ' has the faces 0..' + str(len(table) - 1)
                                 + ', not ' + str(selected[:, 1].max()))
            selectedElements = elements[row[selected[:, 0]]]
            negative = ~_PositiveElements(elementType, selectedElements, positions)
            for (face, faceNodes) in enumerate(table):
                isFace = selected[:, 1] == face
                if not np.any(isFace):
                    continue
                nodes = selectedElements[isFace][:, faceNodes]
                nodes[negative[isFace]] = nodes[negative[isFace]][:, _reversedFace[len(faceNodes)]]
                result.setdefault(len(faceNodes), []).append(nodes)
                resultIndices.setdefault(len(faceNodes), []).append(selectedIndices[isFace])
        result = {size: np.vstack(rows) for (size, rows) in result.items()}
        if returnIndices:
            return (result, {size: np.concatenate(rows) for (size, rows) in resultIndices.items()})
        return result

    def GetSurfaceLoadVector(self, surfaceSet, pressure=0, traction=None):
        """the consistent nodal loads of a pressure and of a traction on faces of the solid elements, f_i = int N_i
        (-p n + t) dA over the faces with the shape functions N_i of the face nodes and the outward normal n: a
        positive pressure p pushes into the body, the traction t is a force per area in the coordinates of the mesh;
        for the faces of all element types, triangles of 3 and 6 nodes and quadrilaterals of 4 and 8 nodes, integrated
        with the points of LoadSurfacePressure, exactly for elements with straight edges: a 3-node triangle gives a third
        of its load to each corner, a 6-node triangle 0 to the corners and a third to each mid node, a 4-node rectangle
        a quarter to each corner, an 8-node rectangle -1/12 to each corner and 1/3 to each mid node; the loads of the
        reference configuration, which do not follow the deformation (LoadSurfacePressure on a MarkerSuperElementSurface
        follows it); the vector is the load of a model of the full mesh - forceVector of the ObjectGenericODE2 of
        CreateLinearFEMObjectGenericODE2, or a LoadForceVector per loaded node of CreateSolidFEM -, a load of the modes -
        loadVectors of ComputeInertiaReliefModes (the deformation of the free body under the load), forces of
        CheckStaticResponse, or a static mode K^-1 f of the supported mesh added to the basis -, and, projected on the
        mode basis Phi (modeBasis['matrix']), the modal loads Phi^T f of a reduced body (ObjectFFRFreducedOrder), a
        LoadCoordinate on each coordinate of its modal node, which act in the body frame

        Args:
            surfaceSet: the name of a surface set (AddSurfaceSet, the sets of the generators and the imports), or the
                faces as rows [element, face] of GetSolidSurfaceFaces, GetSolidElementFaces or GetSurfaceSet
            pressure: the pressure on the faces, a force per area; positive into the body, against the outward normal
            traction: None, or the traction on the faces, a 3D vector of force per area in the coordinates of the mesh

        Returns:
            a numpy array of the 3n nodal loads, x, y, z per node of the mesh

        Example:
            fem = FEMmodel()
            fem.CreateBlockMesh(size=[1, 0.1, 0.1], divisions=[10, 2, 2], elementType='Hex20')
            fem.ComputeMassAndStiffnessMatrices(MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3))
            top = fem.GetSolidElementFaces(fem.GetNodesInPlane([0, 0, 0.1], [0, 0, 1]))
            f = fem.GetSurfaceLoadVector(top, pressure=1e5)   #the total force 1e5*0.1*[0, 0, -1]
            fem.ComputeEigenmodes(8, excludeRigidBodyModes=6)
            fem.ComputeInertiaReliefModes(f)                  #the deformation under the pressure added to the modes
        """
        from exudyn.cFEM import FaceShapeFunctions
        where = 'GetSurfaceLoadVector'
        faces = self.GetSurfaceSet(surfaceSet) if isinstance(surfaceSet, str) else np.array(surfaceSet, dtype=int).reshape(-1, 2)
        positions = self._NodePositions(where)
        if not np.isfinite(pressure):
            raise ValueError('FEMmodel.GetSurfaceLoadVector: pressure must be a number, not ' + str(pressure))
        traction = np.zeros(3) if traction is None else np.array(traction, dtype=float)
        if traction.shape != (3,):
            raise ValueError('FEMmodel.GetSurfaceLoadVector: traction must be None or a 3D vector, not ' + str(traction))
        loads = np.zeros((len(positions), 3))
        for (size, nodes) in self._FaceNodesBySize(faces, where).items():
            X = positions[nodes] #(faces, nodes, 3)
            faceLoads = np.zeros(X.shape)
            for (xi, eta, weight) in _faceIntegrationPoints[size]:
                (N, dN) = FaceShapeFunctions(size, [xi, eta])
                normal = np.cross(np.einsum('k,fkd->fd', dN[:, 0], X), np.einsum('k,fkd->fd', dN[:, 1], X)) #n dA/(dxi deta)
                load = weight*(-pressure*normal + np.linalg.norm(normal, axis=1)[:, None]*traction)
                faceLoads += N[None, :, None]*load[:, None, :]
            np.add.at(loads, nodes.ravel(), faceLoads.reshape(-1, 3))
        return loads.ravel()

    def GetEmbeddedPoint(self, point, elementSet=None, tolerance=1e-8):
        """the element that contains a point of the reference configuration, the natural coordinates of the point in it
        and the values of the shape functions there: as meshNodeNumbers and weightingFactors of MarkerSuperElementPosition,
        a point at fixed local coordinates inside the mesh, which moves with the deformed body - for a sensor, a load or a
        joint inside a body, on ObjectFFRFreducedOrder, ObjectSolidFEM and ObjectGenericODE2; for every element type and
        for meshes of several types; the natural coordinates by the Newton inverse map of exudyn.cFEM.LocalPosition
        with the shape functions of the elements (ShapeFunctions), also for distorted and curved elements; the
        weights sum to 1, and some are negative for the quadratic elements

        Args:
            point: the point, a 3D list or numpy array, in the coordinates of the mesh
            elementSet: as in GetSolidElements, to search only the elements of that set
            tolerance: a point outside an element by less than tolerance in its natural coordinates (the barycentric
                coordinates of the tetrahedra and the triangles of the wedges, the coordinates on [-1, 1] halved) counts as
                inside; of several elements, e.g. for a point on a face, the one the point is deepest in

        Returns:
            a dict with 'nodes' (the mesh node numbers of the element), 'weights' (the shape functions at the point, in
            the order of 'nodes'), 'element' (the element number of GetSolidElementsByType(elementSet), for a mesh of one
            type the row of GetSolidElements(elementSet)), 'elementType' ('Tet4', 'Hex8', ...) and 'naturalCoordinates'
            (xi, eta, zeta of ShapeFunctions: of the tetrahedra with the volume coordinates 1-xi-eta-zeta, xi, eta,
            zeta, of the hexahedra and pyramids in [-1, 1]^3, of the wedges the triangle (xi, eta) times zeta in [-1, 1])

        Example:
            .. code-block:: python

                embedded = fem.GetEmbeddedPoint([0.3, 0.02, 0.01])
                marker = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oBody, meshNodeNumbers=embedded['nodes'],
                                                                  weightingFactors=embedded['weights']))
        """
        from exudyn.cFEM import ShapeFunctions, LocalPosition
        where = 'FEMmodel.GetEmbeddedPoint'
        byType = self.GetSolidElementsByType(elementSet)
        if len(byType) == 0:
            raise ValueError(where + ': the mesh' + ('' if elementSet is None else ' (its element set)') + ' has no solid elements')
        nodes = self.GetNodePositionsAsArray()
        point = np.array(point, dtype=float)
        best = None #(depth, elementType, element number, element nodes, natural coordinates)
        notConverged = 0
        for (elementType, (numbers, elements)) in byType.items():
            X = nodes[elements] #(e, n, 3)
            (lower, upper) = (np.min(X, axis=1), np.max(X, axis=1))
            margin = tolerance*np.max(upper - lower, axis=1)
            candidates = np.nonzero(np.all(lower - margin[:, None] <= point, axis=1) & np.all(upper + margin[:, None] >= point, axis=1))[0]
            if len(candidates) == 0:
                continue
            (local, depth, iterations) = LocalPosition(X[candidates], point)
            notConverged += int(np.sum(iterations < 0))
            depth[iterations < 0] = -np.inf
            k = int(np.argmax(depth))
            if depth[k] >= -tolerance and (best is None or depth[k] > best[0]):
                best = (depth[k], elementType, int(numbers[candidates[k]]), elements[candidates[k]], local[k])
        if best is None:
            raise ValueError(where + ': the point ' + str(list(point)) + ' is in no element of the mesh'
                             + ('' if notConverged == 0 else '; the inverse map did not converge in ' + str(notConverged)
                                + ' elements near the point, which may be distorted too much'))
        (depth, elementType, element, elementNodes, local) = best
        weights = ShapeFunctions(len(elementNodes), local)[0]
        return {'nodes': [int(n) for n in elementNodes], 'weights': [float(w) for w in weights], 'element': element,
                'elementType': elementType, 'naturalCoordinates': [float(x) for x in local]}

    #%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def CheckMesh(self, verbose=False, returnDetails=False, jacobianTolerance=1e-6, duplicateTolerance=1e-6):
        """check the mesh of solid elements before computing with it: inverted and degenerate elements, nodes of no
        element, coincident nodes and the parts of the mesh that are not connected; for all element types, also in a
        mesh of several types; the nodes, elements and matrices are not changed

        - an element is checked by its Jacobian J = dX/d(xi, eta, zeta) at its corners - without the apex of a Pyramid5,
          where det J = 0 for every pyramid - and at its centroid, with the shape functions of ObjectSolidFEM
          (exudyn.cFEM.MeshJacobians); its quality is the smallest scaled Jacobian det J/(|J_0| |J_1| |J_2|) of
          the columns J_k there, 1 for a cube, about 0.7 at the corners of a regular tetrahedron, independent of the
          size; the element is inverted if it is below -jacobianTolerance, as for nodes not in the order of Abaqus
          (the corners positively oriented, as the importers and the mesh generators store them) or a mid node beyond
          the opposite edge, and degenerate if it is within jacobianTolerance of 0, as for an element of nodes in a
          plane or of a repeated node; ObjectSolidFEM and ObjectSolidElement refuse both
        - unused nodes are nodes of no solid element; they have no stiffness, so the stiffness matrix is singular
        - duplicate nodes are pairs of nodes closer than duplicateTolerance times the median size of the elements in
          each coordinate, e.g. of parts meshed separately, which are not connected unless merged (MergeCoincidentNodes)
        - the connected components are the parts of the mesh whose elements share no node, counted without the unused
          nodes; the ties of TieSurfaces connect their slave and master nodes; a mesh of several parts has more rigid
          body modes than one body

        Args:
            verbose: True to print a short report with exu.Print
            returnDetails: False to return True or False; True to return the dict of the findings
            jacobianTolerance: the scaled Jacobian within which an element counts as degenerate
            duplicateTolerance: the distance of duplicate nodes, relative to the median size of the elements (the
                largest edge of the box of their corners)

        Returns:
            True if the mesh has no inverted, degenerate or unused nodes and elements, no duplicate nodes and one
            connected component, else False; with returnDetails a dict: 'passed' (this bool), 'invertedElements',
            'degenerateElements' (numpy arrays of the element numbers of the mesh, GetSolidElementsByType),
            'minScaledJacobian' (per element, its quality), 'unusedNodes' (numpy array of node numbers),
            'duplicateNodes' (rows of two node numbers), 'numberOfComponents' and 'elementComponents' (the component of
            each element, numbered from 0 in the order of the elements)

        Example:
            fem = FEMmodel()
            fem.ImportFromAbaqusInputFile('part.inp')
            if not fem.CheckMesh(verbose=True):
                details = fem.CheckMesh(returnDetails=True)
                print('inverted elements:', details['invertedElements'])
        """
        import scipy.sparse
        from scipy.spatial import cKDTree
        from scipy.sparse.csgraph import connected_components
        from exudyn.cFEM import MeshJacobians
        positions = self._NodePositions('CheckMesh')
        nNodes = len(positions)
        blocks = self._SolidElementBlocks()
        nElements = sum(len(elements) for (elementType, elements, first) in blocks)
        if nElements == 0:
            raise ValueError('FEMmodel.CheckMesh: the mesh has no solid elements')

        #the Jacobians, per block of one type; the element numbers of the mesh count the blocks in their order
        minScaled = np.zeros(nElements)
        sizes = np.zeros(nElements)
        used = np.zeros(nNodes, dtype=bool)
        (rows, columns) = ([], []) #the graph of the nodes of each element, connected to its first node
        for (elementType, elements, first) in blocks:
            if len(elements) == 0:
                continue
            if elements.min() < 0 or elements.max() >= nNodes:
                raise ValueError('FEMmodel.CheckMesh: ' + elementType + ' elements have node numbers outside 0..' + str(nNodes - 1))
            (determinants, scaled) = MeshJacobians(positions, elements)
            minScaled[first:first + len(elements)] = np.min(scaled, axis=1)
            corners = positions[elements[:, :_solidElementCorners[elementType]]]
            sizes[first:first + len(elements)] = np.max(np.max(corners, axis=1) - np.min(corners, axis=1), axis=1)
            used[elements.ravel()] = True
            rows.append(np.repeat(elements[:, 0], elements.shape[1]))
            columns.append(elements.ravel())
        inverted = np.nonzero(minScaled < -jacobianTolerance)[0]
        degenerate = np.nonzero(np.abs(minScaled) <= jacobianTolerance)[0]
        unused = np.nonzero(~used)[0]

        tolerance = duplicateTolerance*np.median(sizes)
        duplicates = cKDTree(positions).query_pairs(tolerance, p=np.inf, output_type='ndarray').reshape(-1, 2)
        duplicates = duplicates[np.lexsort((duplicates[:, 1], duplicates[:, 0]))]

        for tie in self.ties: #a slave node follows the nodes of its master face
            masterNodes = np.array(tie['masterNodes'], dtype=int)
            rows.append(np.repeat(np.array(tie['slaveNodes'], dtype=int), masterNodes.shape[1]))
            columns.append(masterNodes.ravel())
        (rows, columns) = (np.concatenate(rows), np.concatenate(columns))
        graph = scipy.sparse.coo_matrix((np.ones(len(rows)), (rows, columns)), shape=(nNodes, nNodes))
        (count, nodeComponents) = connected_components(graph, directed=False)
        firstElementNodes = np.concatenate([elements[:, 0] for (elementType, elements, first) in blocks])
        (componentNumbers, elementComponents) = np.unique(nodeComponents[firstElementNodes], return_inverse=True)
        order = np.argsort(np.unique(elementComponents, return_index=True)[1]) #numbered in the order of the elements
        renumber = np.empty(len(componentNumbers), dtype=int)
        renumber[order] = np.arange(len(componentNumbers))
        elementComponents = renumber[elementComponents.ravel()]
        numberOfComponents = len(componentNumbers)

        passed = bool(len(inverted) == 0 and len(degenerate) == 0 and len(unused) == 0 and len(duplicates) == 0
                      and numberOfComponents == 1)
        if verbose:
            def Listed(numbers):
                return (' (e.g. ' + ', '.join(str(n) for n in numbers[:5]) + (', ...' if len(numbers) > 5 else '') + ')') if len(numbers) else ''
            exu.Print('FEMmodel.CheckMesh: ' + str(nNodes) + ' nodes, ' + str(nElements) + ' elements: '
                      + ('passed' if passed else 'FAILED'))
            exu.Print('  inverted elements:  ', len(inverted), Listed(inverted.tolist()))
            exu.Print('  degenerate elements:', len(degenerate), Listed(degenerate.tolist()))
            exu.Print('  smallest scaled Jacobian:', float(np.min(minScaled)), 'in element', int(np.argmin(minScaled)))
            exu.Print('  unused nodes:       ', len(unused), Listed(unused.tolist()))
            exu.Print('  duplicate nodes:    ', len(duplicates), 'pairs' + Listed(duplicates.tolist()))
            exu.Print('  connected components:', numberOfComponents)
        if not returnDetails:
            return passed
        return {'passed': passed, 'invertedElements': inverted, 'degenerateElements': degenerate,
                'minScaledJacobian': minScaled, 'unusedNodes': unused, 'duplicateNodes': duplicates,
                'numberOfComponents': numberOfComponents, 'elementComponents': elementComponents}
