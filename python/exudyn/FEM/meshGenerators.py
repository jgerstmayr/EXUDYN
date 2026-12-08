#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  Meshes made without a mesher, for tests and examples: the block meshes and the 2D quad meshes of profiles,
#           placed by a homogeneous transformation; the methods of FEMmodel (the mixin _MeshGeneratorMixin).
#
# Author:   Johannes Gerstmayr
# Date:     2026-12-08
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
import numpy as np

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'QuadMeshStrip', 'QuadMeshBetweenLines', 'QuadMeshAxisAlignedPolygon',
    ]

def _TransformPoints(points, transformation):
    """the points (one per row) transformed by an exu.HT or a 4x4 matrix: A p + t; None leaves them"""
    if transformation is None:
        return points
    H = exu.HT(transformation)
    return points @ np.array(H.rotation).T + np.array(H.translation)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#2D quad meshes: dicts {'points': (n,2) array, 'quads': (m,4) or (m,9) array, 'edges': {name: node numbers}}
#the quads counterclockwise in the plane; 9-node quads: the corners, the mid nodes of the edges 01, 12, 23, 30, the centre

_quad9Corners = [(0, 0), (2, 0), (2, 2), (0, 2), (1, 0), (2, 1), (1, 2), (0, 1), (1, 1)] #grid offsets of the 9 nodes

def _Cross2D(a, b):
    """the z-component of the cross product of 2D vectors (rows)"""
    return a[..., 0]*b[..., 1] - a[..., 1]*b[..., 0]

def _QuadMeshFromGrid(grid, quadratic, edges, functionName):
    """the quads of a structured grid of points grid[i, j] (i along, j across), numbered with i running fastest;
    quadratic: every second grid line is a mid line; each quad is made counterclockwise; edges: name -> list of
    (i, j) grid indices along a boundary"""
    (nI, nJ) = grid.shape[:2]
    step = 2 if quadratic else 1
    if quadratic and (nI % 2 == 0 or nJ % 2 == 0):
        raise ValueError(functionName + ': quadratic quads need an odd number of points along each line')
    number = lambda i, j: j*nI + i
    offsets = _quad9Corners if quadratic else [(0, 0), (1, 0), (1, 1), (0, 1)]
    quads = []
    for b in range(0, nJ - 1, step):
        for a in range(0, nI - 1, step):
            quads.append([number(a + di, b + dj) for (di, dj) in offsets])
    quads = np.array(quads, dtype=int)
    points = grid.transpose(1, 0, 2).reshape(-1, 2)
    corners = points[quads[:, :4]]
    area2 = _Cross2D(corners[:, 2] - corners[:, 0], corners[:, 3] - corners[:, 1]) #twice the signed area
    if np.any(area2 == 0):
        raise ValueError(functionName + ': a quad has no area; the lines must not touch')
    clockwise = area2 < 0
    reverse = [0, 3, 2, 1, 7, 6, 5, 4, 8] if quadratic else [0, 3, 2, 1]
    quads[clockwise] = quads[clockwise][:, reverse]
    return {'points': points, 'quads': quads, 'edges': {name: np.array([number(i, j) for (i, j) in indices], dtype=int)
                                                      for (name, indices) in edges.items()}}

def _Polyline(points, functionName, quadratic):
    """the points of a polyline as (n,2) array, checked"""
    points = np.array(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 2 or len(points) < 2:
        raise ValueError(functionName + ': the points must be a list of at least two 2D points')
    if quadratic and len(points) % 2 == 0:
        raise ValueError(functionName + ': with quadratic=True three adjacent points make the edge of a quad, so the '
                         'number of points must be odd, not ' + str(len(points)))
    return points

def QuadMeshStrip(points, thickness, divisions=1, quadratic=False):
    """a 2D quad mesh of a strip of constant thickness about a polyline, e.g. the wall of a profile: the strip reaches
    thickness/2 to both sides of each point, along the normal perpendicular to the line through the two neighbours of
    the point (at the first and the last point perpendicular to the first and the last segment), so that the strip is
    thinner at a sharp corner; with divisions quads across and one quad between two points (two with quadratic=True);
    for CreateExtrudedMesh

    Args:
        points: the points of the polyline, a list or array of 2D points
        thickness: the thickness of the strip
        divisions: the number of quads across the thickness
        quadratic: False for 4-node quads; True for 9-node quads, each through three adjacent points of the polyline,
            which gives curved edges for points on a curve; then the number of points must be odd

    Returns:
        a dict of the 2D mesh: 'points' (n x 2), 'quads' (one quad per row, counterclockwise: 4 corners, or with
        quadratic=True the 4 corners, the mid nodes of the edges 01, 12, 23, 30 and the centre), 'edges' (the node
        numbers along the boundary: 'start', 'end', 'left' and 'right', left of the direction of the polyline)

    Example:
        profile = QuadMeshStrip([[0,1], [0,0], [1,0]], thickness=0.1, divisions=2) #an L of two quads along each leg
    """
    points = _Polyline(points, 'QuadMeshStrip', quadratic)
    tangents = np.vstack([points[1] - points[0], points[2:] - points[:-2], points[-1] - points[-2]])
    lengths = np.linalg.norm(tangents, axis=1)
    if np.any(lengths == 0):
        raise ValueError('QuadMeshStrip: two points coincide, or the neighbours of a point')
    normals = np.column_stack([-tangents[:, 1], tangents[:, 0]])/lengths[:, None] #to the left
    nJ = (2 if quadratic else 1)*divisions + 1
    offsets = thickness*(np.arange(nJ)/(nJ - 1) - 0.5)
    grid = points[:, None, :] + offsets[None, :, None]*normals[:, None, :]
    nI = len(points)
    edges = {'start': [(0, j) for j in range(nJ)], 'end': [(nI - 1, j) for j in range(nJ)],
             'right': [(i, 0) for i in range(nI)], 'left': [(i, nJ - 1) for i in range(nI)]}
    return _QuadMeshFromGrid(grid, quadratic, edges, 'QuadMeshStrip')

def QuadMeshBetweenLines(points0, points1, divisions=1, quadratic=False):
    """a 2D quad mesh between two polylines with the same number of points: the points i of both lines and the
    divisions quads between them make the quads, the inner points on the straight lines between the points i; for
    CreateExtrudedMesh

    Args:
        points0: the points of the first polyline, a list or array of 2D points
        points1: the points of the second polyline, as many as points0
        divisions: the number of quads between the lines
        quadratic: False for 4-node quads; True for 9-node quads, each through three adjacent points of each line;
            then the number of points must be odd

    Returns:
        a dict of the 2D mesh as QuadMeshStrip gives it, with the 'edges' 'start', 'end', 'line0' and 'line1'

    Example:
        ring = QuadMeshBetweenLines([[np.cos(a), np.sin(a)] for a in np.linspace(0, np.pi, 9)],
                                    [[2*np.cos(a), 2*np.sin(a)] for a in np.linspace(0, np.pi, 9)],
                                    divisions=2, quadratic=True) #a half ring of 4 x 2 curved quads
    """
    points0 = _Polyline(points0, 'QuadMeshBetweenLines', quadratic)
    points1 = _Polyline(points1, 'QuadMeshBetweenLines', quadratic)
    if points0.shape != points1.shape:
        raise ValueError('QuadMeshBetweenLines: both lines must have the same number of points')
    nJ = (2 if quadratic else 1)*divisions + 1
    s = np.arange(nJ)/(nJ - 1)
    grid = (1 - s)[None, :, None]*points0[:, None, :] + s[None, :, None]*points1[:, None, :]
    nI = len(points0)
    edges = {'start': [(0, j) for j in range(nJ)], 'end': [(nI - 1, j) for j in range(nJ)],
             'line0': [(i, 0) for i in range(nI)], 'line1': [(i, nJ - 1) for i in range(nI)]}
    return _QuadMeshFromGrid(grid, quadratic, edges, 'QuadMeshBetweenLines')

def QuadMeshAxisAlignedPolygon(points, elementSize, quadratic=False):
    """a 2D quad mesh of a polygon whose edges are parallel to the axes, e.g. an L, T, U or C cross-section: the grid of
    the corner coordinates, each interval divided into quads of at most elementSize, the cells inside the polygon; for
    CreateExtrudedMesh

    Args:
        points: the corners of the polygon in order (the last connects to the first), a list or array of 2D points;
            each edge parallel to the x or the y-axis
        elementSize: the largest edge length of a quad
        quadratic: True for 9-node quads (with straight edges)

    Returns:
        a dict of the 2D mesh as QuadMeshStrip gives it, with the 'edges' 'edge0', 'edge1', ...: the nodes of the edge
        from the corner i to the corner i+1, in this order

    Example:
        profileL = QuadMeshAxisAlignedPolygon([[0,0], [2,0], [2,0.5], [0.5,0.5], [0.5,1.5], [0,1.5]], elementSize=0.25)
    """
    points = np.array(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 2 or len(points) < 4:
        raise ValueError('QuadMeshAxisAlignedPolygon: the points must be a list of at least four 2D points')
    segments = np.roll(points, -1, axis=0) - points
    if np.any(np.all(segments == 0, axis=1)) or np.any(np.all(segments != 0, axis=1)):
        raise ValueError('QuadMeshAxisAlignedPolygon: each edge must be parallel to the x or the y-axis, and of nonzero length')
    if elementSize <= 0:
        raise ValueError('QuadMeshAxisAlignedPolygon: elementSize must be positive')
    def GridLines(values): #the coordinates of the grid lines of one direction, with the mid lines for quadratic quads
        corners = np.unique(values)
        lines = [corners[0]]
        for (a, b) in zip(corners[:-1], corners[1:]):
            n = int(np.ceil((b - a)/elementSize - 1e-10))*(2 if quadratic else 1)
            lines += list(a + (b - a)*np.arange(1, n + 1)/n)
            lines[-1] = b
        return np.array(lines)
    (xs, ys) = (GridLines(points[:, 0]), GridLines(points[:, 1]))
    def Inside(p): #by the crossings of a ray in +x with the vertical edges
        crossings = 0
        for (a, s) in zip(points, segments):
            if s[0] == 0 and min(a[1], a[1] + s[1]) < p[1] < max(a[1], a[1] + s[1]) and a[0] > p[0]:
                crossings += 1
        return crossings % 2 == 1
    grid = np.stack(np.meshgrid(xs, ys, indexing='ij'), axis=2)
    mesh = _QuadMeshFromGrid(grid, quadratic, {}, 'QuadMeshAxisAlignedPolygon')
    centres = mesh['points'][mesh['quads'][:, 8]] if quadratic else np.mean(mesh['points'][mesh['quads']], axis=1)
    quads = mesh['quads'][[Inside(c) for c in centres]]
    if len(quads) == 0:
        raise ValueError('QuadMeshAxisAlignedPolygon: no quad inside the polygon')
    used = np.unique(quads)
    renumber = np.full(len(mesh['points']), -1, dtype=int)
    renumber[used] = np.arange(len(used))
    newPoints = mesh['points'][used]
    edges = {}
    for (k, (a, s)) in enumerate(zip(points, segments)):
        t = (newPoints - a) @ s/(s @ s)
        onEdge = np.nonzero((np.abs(_Cross2D(s[None, :], newPoints - a)) <= 1e-12*(s @ s)) & (t >= -1e-12) & (t <= 1 + 1e-12))[0]
        edges['edge' + str(k)] = onEdge[np.argsort(t[onEdge])]
    return {'points': newPoints, 'quads': renumber[quads], 'edges': edges}

class _MeshGeneratorMixin:
    """the methods of FEMmodel that create meshes; see FEMcore.FEMmodel"""

    def CreateBlockMesh(self, size=(1,1,1), divisions=(2,2,2), elementType='Tet4', transformation=None):
        """create a structured mesh of a block, without a mesher, for tests and examples: divisions[0] x divisions[1] x
        divisions[2] cells, each a hexahedron (Hex8, Hex20) or split into six tetrahedra along its diagonal from the
        corner with the smallest coordinates (Tet4, Tet10), in the node order of Abaqus C3D8, C3D20, C3D4 or C3D10,
        with its surface; replaces the mesh of the FEMmodel

        Args:
            size: the edge lengths of the block in x, y and z
            divisions: the number of cells in x, y and z
            elementType: 'Tet4', 'Tet10', 'Hex8' or 'Hex20', the quadratic ones with the mid nodes on the straight edges
            transformation: None for the block from the origin to size, or the homogeneous transformation of the
                block, an exu.HT or a 4x4 matrix (e.g. of HTtranslate), which moves and rotates it from there

        Returns:
            the number of nodes; the nodes, the elements and the surface are stored in the FEMmodel

        Example:
            fem = FEMmodel()
            fem.CreateBlockMesh(size=[4,1,1], divisions=[8,2,2], elementType='Tet10',
                                transformation=exu.HT(translation=[0,-0.5,-0.5]))
        """
        (nx, ny, nz) = divisions
        h = np.array(size, dtype=float)/np.array(divisions)
        if elementType in ('Hex8', 'Hex20'): #the rectangle in x-y extruded along z
            quadratic = elementType == 'Hex20'
            halfSteps = [np.arange((2 if quadratic else 1)*n + 1)*(1 if quadratic else 2) for n in [nx, ny]]
            grid = np.stack(np.meshgrid((0.5*halfSteps[0])*h[0], (0.5*halfSteps[1])*h[1], indexing='ij'), axis=2)
            quadMesh = _QuadMeshFromGrid(grid, quadratic, {}, 'FEMmodel.CreateBlockMesh')
            (lattice, n2D, planes) = self._ExtrusionLattice(quadMesh, nz, size[2], transformation, None)
            blocks = self._ExtrusionElements(quadMesh, nz, lattice, n2D, elementType, 'FEMmodel.CreateBlockMesh')
            return self._StoreExtrudedMesh(quadMesh, lattice, n2D, planes, blocks)
        if elementType not in ('Tet4', 'Tet10'):
            raise ValueError("FEMmodel.CreateBlockMesh: elementType must be 'Tet4', 'Tet10', 'Hex8' or 'Hex20', not " + str(elementType))
        nodeIndex = {}
        positions = []
        def Node(key): #key: twice the grid index, so that the mid nodes are integers as well
            if key not in nodeIndex:
                nodeIndex[key] = len(positions)
                positions.append(0.5*np.array(key)*h)
            return nodeIndex[key]
        def Corner(i): #the corner i of a cell, as grid offsets
            return (i % 2, (i//2) % 2, i//4)
        cellTets = [[0,1,3,7], [0,3,2,7], [0,2,6,7], [0,6,4,7], [0,4,5,7], [0,5,1,7]] #positively oriented, conforming
        edges = [(0,1), (1,2), (2,0), (0,3), (1,3), (2,3)] #the mid nodes of C3D10
        elements = []
        for k in range(nz):
            for j in range(ny):
                for i in range(nx):
                    for tet in cellTets:
                        keys = [tuple(2*(np.array([i, j, k]) + np.array(Corner(c)))) for c in tet]
                        element = [Node(key) for key in keys]
                        if elementType == 'Tet10':
                            element += [Node(tuple((np.array(keys[a]) + np.array(keys[b]))//2)) for (a, b) in edges]
                        elements.append(element)
        self.nodes = {'Position': _TransformPoints(np.array(positions), transformation)}
        self.elements = [{'Name': 'block', elementType: np.array(elements, dtype=int)}]
        self.elementSets = []
        self.VolumeToSurfaceElements()
        return len(positions)

    def CreateExtrudedMesh(self, quadMesh, layers, height=None, transformation=None, endTransformation=None,
                           elementType='Hex8', setPrefix=''):
        """create the mesh of a 2D quad mesh (of QuadMeshStrip, QuadMeshBetweenLines, QuadMeshAxisAlignedPolygon)
        extruded in layers: straight along the normal of its plane by height, or along the screw motion from the frame
        transformation to the frame endTransformation, which gives curved bodies (a bent profile, a helix); the plane
        of the quad mesh is the x-y plane of each frame; replaces the nodes, elements, node sets and surface of the
        FEMmodel

        Args:
            quadMesh: the dict of a 2D quad mesh, with 4-node quads for Hex8 and 9-node quads (quadratic=True) for Hex20
            layers: the number of element layers
            height: the length of the straight extrusion along the local z-axis; None with endTransformation
            transformation: the frame of the first layer, an exu.HT or a 4x4 matrix; None for the global frame
            endTransformation: the frame of the last layer for the screw extrusion: the layers lie in the frames
                H(s) = H0 ExpSE3(s LogSE3(H0^-1 H1)), 0 <= s <= 1, with H0 the transformation and H1 the
                endTransformation (the motion of constant twist, exu.HT.InterpolateSE3); None with height
            elementType: 'Hex8' or 'Hex20', in the node order of Abaqus C3D8 or C3D20
            setPrefix: the start of the names of the node sets, e.g. 'part1.' to merge two extruded meshes

        Returns:
            the number of nodes; the node sets 'bottom' (the first layer), 'top' (the last layer) and one per edge of
            the quad mesh (e.g. 'left', 'edge0') with the nodes of its face are added

        Example:
            profile = QuadMeshStrip([[0,0.1], [0,0], [0.2,0]], thickness=0.01, divisions=1)
            fem = FEMmodel()
            fem.CreateExtrudedMesh(profile, layers=20, transformation=exu.HT(),
                                   endTransformation=exu.HT(rotation=RotationMatrixY(0.5*np.pi), translation=[1,0,1])) #an L bent by 90 degrees
        """
        self._ExtrusionCheck(quadMesh, layers, height, endTransformation, elementType, ('Hex8', 'Hex20'))
        (lattice, n2D, planes) = self._ExtrusionLattice(quadMesh, layers, height, transformation, endTransformation)
        blocks = self._ExtrusionElements(quadMesh, layers, lattice, n2D, elementType, 'FEMmodel.CreateExtrudedMesh')
        return self._StoreExtrudedMesh(quadMesh, lattice, n2D, planes, blocks, setPrefix)

    def _ExtrusionElements(self, quadMesh, layers, lattice, n2D, elementType, functionName):
        """the elements between the planes of the lattice, as [(elementType, elements)], positively oriented"""
        quadratic = elementType == 'Hex20'
        quads = np.array(quadMesh['quads'], dtype=int)
        step = 2 if quadratic else 1
        hexes = []
        for k in range(layers):
            (b, t) = (step*k*n2D, step*(k + 1)*n2D)
            if quadratic:
                hexes.append(np.hstack([quads[:, :4] + b, quads[:, :4] + t, quads[:, 4:8] + b, quads[:, 4:8] + t,
                                        quads[:, :4] + (b + t)//2]))
            else:
                hexes.append(np.hstack([quads + b, quads + t]))
        hexes = np.vstack(hexes)
        corners = lattice[hexes[:, [0, 1, 3, 4]]]
        volumes = np.einsum('ij,ij->i', np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0]),
                            corners[:, 3] - corners[:, 0])
        if np.all(volumes < 0): #the extrusion against the normal of the quads: top and bottom swapped
            hexes = hexes[:, [4,5,6,7,0,1,2,3,12,13,14,15,8,9,10,11,16,17,18,19] if quadratic else [4,5,6,7,0,1,2,3]]
        elif not np.all(volumes > 0):
            raise ValueError(functionName + ': the layers fold; take more layers or a smaller twist')
        return [(elementType, hexes)]

    def _ExtrusionCheck(self, quadMesh, layers, height, endTransformation, elementType, elementTypes):
        """check the arguments of an extrusion; returns True for 9-node quads"""
        name = 'FEMmodel.CreateExtrudedMesh'
        if elementType not in elementTypes:
            raise ValueError(name + ': elementType must be one of ' + str(list(elementTypes)) + ', not ' + str(elementType))
        if (height is None) == (endTransformation is None):
            raise ValueError(name + ': give either height (straight) or endTransformation (screw)')
        if int(layers) != layers or layers < 1:
            raise ValueError(name + ': layers must be a positive integer')
        quadratic = np.array(quadMesh['quads']).shape[1] == 9
        if quadratic != (elementType in ('Hex20', 'Tet10', 'Wedge15')):
            raise ValueError(name + ': elementType ' + elementType + ' needs a quad mesh with ' + ('4' if quadratic else '9')
                             + '-node quads (quadratic=' + str(not quadratic) + ')')
        return quadratic

    def _ExtrusionLattice(self, quadMesh, layers, height, transformation, endTransformation):
        """the positions of the points of the quad mesh in all planes of the extrusion (with the mid planes of 9-node
        quads), plane after plane: the point i of the plane m is the row m*n2D+i; returns (lattice, n2D, planes)"""
        points = np.array(quadMesh['points'], dtype=float)
        n2D = len(points)
        quadratic = np.array(quadMesh['quads']).shape[1] == 9
        planes = (2 if quadratic else 1)*layers + 1
        halfIndices = np.arange(planes)*(1 if quadratic else 2) #in units of half a layer
        local = np.zeros((n2D, 3))
        local[:, :2] = points
        lattice = []
        if endTransformation is None:
            for half in halfIndices:
                local[:, 2] = (0.5*half)*(height/layers)
                lattice.append(local.copy())
            return (_TransformPoints(np.vstack(lattice), transformation), n2D, planes)
        H0 = exu.HT() if transformation is None else exu.HT(transformation)
        H1 = exu.HT(endTransformation)
        for half in halfIndices:
            lattice.append(_TransformPoints(local, H0.InterpolateSE3(H1, half/(2*layers))))
        return (np.vstack(lattice), n2D, planes)

    def _StoreExtrudedMesh(self, quadMesh, lattice, n2D, planes, blocks, setPrefix=None):
        """store the elements of blocks [(elementType, elements of lattice nodes), ...] with the lattice nodes they use,
        numbered in the order in which the elements use them, the node sets of the extrusion (none for setPrefix=None)
        and the surface"""
        allNodes = np.concatenate([elements.ravel() for (kind, elements) in blocks])
        (used, first) = np.unique(allNodes, return_index=True)
        order = used[np.argsort(first)]
        renumber = np.full(len(lattice), -1, dtype=int)
        renumber[order] = np.arange(len(order))
        self.nodes = {'Position': lattice[order]}
        self.elements = [{'Name': 'extrusion', kind: renumber[elements]} for (kind, elements) in blocks]
        self.elementSets = []
        self.nodeSets = []
        self.surfaceSets = []
        self.ties = []
        self.massMatrix = None
        self.stiffnessMatrix = None
        self._ClearModes()
        if setPrefix is None:
            self.VolumeToSurfaceElements()
            return len(order)
        sets = {'bottom': renumber[np.arange(n2D)], 'top': renumber[(planes - 1)*n2D + np.arange(n2D)]}
        for (name, nodes) in quadMesh['edges'].items():
            sets[name] = renumber[(np.arange(planes)[:, None]*n2D + np.array(nodes, dtype=int)[None, :]).ravel()]
        for (name, nodes) in sets.items():
            self.AddNodeSet(setPrefix + name, nodes[nodes >= 0])
        self.VolumeToSurfaceElements()
        return len(order)
