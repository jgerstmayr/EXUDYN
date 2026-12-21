#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The core of exudyn.geometry: the class Geometry with its entity table of solids, faces and edges, the class
#           Selection of the queries, and the contract a backend fulfils (GeometryBackend). Only numpy; the backend
#           (netgen.occ) is loaded on first use.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-19
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import fnmatch
import os
import re
import numpy as np
import exudyn.cMath as cMath #the math functions of the C++ code, the same bits on every platform

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = ['GeometryBackend', 'Geometry', 'Box', 'Cylinder', 'Sphere', 'Cone', 'Torus', 'ExtrudePolygon',
           'RevolvePolygon', 'Assembly', 'FromDict', 'Selection', 'ImportSTEP', 'ImportIGES', 'ImportBREP']

#the kinds of entities, with the words of the texts and the name of their size
_kinds = {'solid': ('solid', 'solids', 'volume'), 'face': ('face', 'faces', 'area'),
          'edge': ('edge', 'edges', 'length')}
_sizeUnits = {'solid': 'm^3', 'face': 'm^2', 'edge': 'm'}

#the surface types of faces and the curve types of edges in the entity table
_surfaceTypes = ['plane', 'cylinder', 'cone', 'sphere', 'torus', 'bspline', 'bezier', 'revolution', 'extrusion',
                'offset', 'other']
_curveTypes = ['line', 'circle', 'ellipse', 'hyperbola', 'parabola', 'bspline', 'bezier', 'offset', 'other']


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class GeometryBackend:
    """the contract of a backend of exudyn.geometry: the functions that Geometry calls; one class per package
    (netgenBackend.NetgenBackend first), so that a script using only Geometry and its selections runs on any backend;
    the shapes are kept in the length unit of the backend (lengthUnit, in meters), every function takes and gives
    meters"""

    name = ''
    lengthUnit = 1. #the length unit of the shapes in meters: 0.001 for a backend in millimeters

    def IsShape(self, shape):
        """True if shape is a shape of this backend"""
        raise NotImplementedError

    def ReadFile(self, fileName, fileType):
        """(shape, unit, parts) of a STEP ('step'), IGES ('iges') or BREP ('brep') file: the shape in the units of
        the file as the backend reads them, the length of this unit in meters (None if the file has none), and the
        leaves of the product structure as a list of dicts with 'name' (as the backend names the leaf, the STEP
        instance id), 'path' (the names of the assemblies above it), 'solids' (indices into Entities(shape,
        'solid')), 'rotation' and 'position' (in the units of the file)"""
        raise NotImplementedError

    def WriteSTEP(self, shape, fileName):
        """write the shape to a STEP file in millimeters, with the names and colors"""
        raise NotImplementedError

    def Scale(self, shape, factor):
        """the shape scaled about the origin by the factor, with its names and colors"""
        raise NotImplementedError

    def Entities(self, shape, kind):
        """the list of the distinct entities of the kind ('solid', 'face', 'edge') of the shape, in the order of the
        backend"""
        raise NotImplementedError

    def EntityRow(self, entity, kind, attributesOnly=False):
        """a dict of the entity (with attributesOnly only 'name', 'color', 'maxh'): 'center', 'size' (volume, area, length), 'box' ([min, max]), 'type' (surface or
        curve type), 'normal' (outward normal of planes), 'axis' and 'axisPoint' (cylinders, cones, spheres, tori,
        circles), 'radius' (cylinders, spheres, circles, and the reference radius of cones), 'radius2' (the minor
        radius of tori, the semi-angle of cones in radians), 'name', 'color', 'maxh'"""
        raise NotImplementedError

    def EdgeFaces(self, shape, faces, edges):
        """for each edge the list of the indices of the faces (in the list faces) that contain it"""
        raise NotImplementedError

    def SetAttribute(self, entity, attribute, value):
        """set 'name', 'color' or 'maxh' of an entity"""
        raise NotImplementedError

    def MassProperties(self, shape):
        """(volume, center, inertia tensor about the center for density 1) of the solids of the shape"""
        raise NotImplementedError

    def BoundingBox(self, shape):
        """[min, max] of the shape"""
        raise NotImplementedError

    def Tessellate(self, shape, faces, edges, deflection, angle):
        """the triangles of the surface: (points, normals, triangles, face of each triangle as an index into faces,
        segments of the edges as an array (n, 2, 3), edge of each segment as an index into edges); the normals are
        those of the exact surface per point, pointing outward, the triangles oriented accordingly; deflection is the
        largest distance of the triangles from the surface, angle the largest angle between neighboring normals"""
        raise NotImplementedError

    def ToBREP(self, shape):
        """the BREP text of the shape"""
        raise NotImplementedError

    def MeshSolids(self, solids, faces, maxMeshSize, order, faceSizes):
        """the tetrahedral mesh of the solids (entities of the backend), for FEMmodel.MeshFromGeometry: a dict with
        'points' (n x 3, in meters), 'elements' (the nodes of the Tet4 (order 1) or Tet10 (order 2) elements in the
        order of Abaqus C3D4 and C3D10, positively oriented), 'elementSolids' (the index into solids of each element),
        'triangles' (the surface elements: 3 corners counterclockwise seen from outside, then for order 2 the mid
        nodes of the edges 0-1, 1-2, 2-0) and 'triangleFaces' (the index into faces of each surface element, -1 for
        none); maxMeshSize is the largest element size in meters, faceSizes a dict {index into faces: size}; the mid
        nodes of order 2 lie on the exact surface"""
        raise NotImplementedError

    #the generation; points and directions as numpy arrays, angles in radians, the checks done by the caller
    def MakeBox(self, pMin, pMax):
        """the box between two corners"""
        raise NotImplementedError

    def MakeCylinder(self, point, axis, radius, height):
        """the cylinder with the center of its base at point"""
        raise NotImplementedError

    def MakeSphere(self, center, radius):
        """the sphere"""
        raise NotImplementedError

    def MakeCone(self, point, axis, radius1, radius2, height):
        """the truncated cone with the center of its base (radius1) at point"""
        raise NotImplementedError

    def MakeTorus(self, center, axis, majorRadius, minorRadius):
        """the torus"""
        raise NotImplementedError

    def MakePolygonFace(self, origin, normal, xAxis, points, holes, edgeNames):
        """the planar face of a counter-clockwise polygon (2D points in the plane given by origin, normal and
        xAxis) with counter-clockwise holes, the edges of the outer polygon named by edgeNames (a list or None)"""
        raise NotImplementedError

    def Extrude(self, face, vector):
        """the solid of a face moved along vector"""
        raise NotImplementedError

    def Revolve(self, face, point, axis, angle):
        """the solid of a face revolved about an axis"""
        raise NotImplementedError

    def Boolean(self, shape1, shape2, operation):
        """'fuse', 'cut' or 'common' of two shapes"""
        raise NotImplementedError

    def Move(self, shape, vector):
        """the shape moved"""
        raise NotImplementedError

    def Rotate(self, shape, point, axis, angle):
        """the shape rotated about an axis"""
        raise NotImplementedError

    def Fillet(self, shape, edges, radius):
        """the shape with the edges rounded"""
        raise NotImplementedError

    def Chamfer(self, shape, edges, distance):
        """the shape with the edges chamfered"""
        raise NotImplementedError

    def FromBREP(self, text):
        """the shape of a BREP text"""
        raise NotImplementedError

    #assemblies and contacts
    def Compound(self, shapes):
        """the compound of the shapes, which stay separate solids"""
        raise NotImplementedError

    def Glue(self, shapes):
        """the shapes as separate solids whose touching faces are shared (a conforming mesh)"""
        raise NotImplementedError

    def Distance(self, shape1, shape2):
        """the smallest distance of two shapes"""
        raise NotImplementedError

    def CommonFace(self, face1, face2):
        """(area, center) of the common part of two faces, (0, None) if they have none, None if the backend fails"""
        raise NotImplementedError

    def FaceIsConvex(self, face, axisPoint, axis):
        """True if the outward normal of a cylinder, cone or sphere points away from its axis (a shaft, a ball), False
        if towards it (a bore, a socket); axis None for a sphere with the center axisPoint"""
        raise NotImplementedError


_backends = {}

def _GetBackend(name='netgen'):
    """the backend of the name, loaded on first use"""
    if name not in _backends:
        if name == 'netgen':
            from exudyn.geometry.netgenBackend import NetgenBackend
            _backends[name] = NetgenBackend()
        else:
            raise ValueError("exudyn.geometry: unknown backend '" + str(name) + "'; available: 'netgen'")
    return _backends[name]

def _BackendOfShape(shape):
    """the backend whose shape it is"""
    backend = _GetBackend('netgen')
    if backend.IsShape(shape):
        return backend
    raise TypeError('exudyn.geometry: the shape of type ' + type(shape).__name__ + ' is not a shape of a backend; '
                    'expected a netgen.occ shape')

def _Fmt(x, digits=4):
    """a short text of a number or a vector"""
    if np.ndim(x) == 0:
        return ('%.' + str(digits) + 'g') % (float(x) + 0.) #+0. avoids '-0'
    return '[' + ', '.join(_Fmt(v, digits) for v in x) + ']'


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class _UnionFind:
    """the groups of the integers 0..n-1 joined by Union"""
    def __init__(self, n):
        self.parent = list(range(n))

    def Root(self, i):
        while self.parent[i] != i:
            self.parent[i] = self.parent[self.parent[i]]
            i = self.parent[i]
        return i

    def Union(self, a, b):
        (ra, rb) = (self.Root(a), self.Root(b))
        if ra != rb:
            self.parent[max(ra, rb)] = min(ra, rb)

    def Groups(self):
        """the groups, each sorted, ordered by their first integer"""
        groups = {}
        for i in range(len(self.parent)):
            groups.setdefault(self.Root(i), []).append(i)
        return sorted(groups.values())


_couplingDefaults = {'looseFit': None, 'shaft': 'tie', 'cylinder': 'tie', 'thrust': 'tie'}
_couplingPresets = {'machine': {'looseFit': 0.01, 'shaft': 'revolute', 'thrust': 'contact'}}
#the couplings of a contact pair, as ContactPairs suggests them and FaceRoles accepts them
_pairCouplings = ['tie', 'revolute', 'cylindrical', 'spherical', 'planar', 'contact', 'interface', 'shared', 'none']

def _CouplingRules(couplings):
    """the switches of ContactPairs: the defaults updated by a dict or by the name of a preset"""
    rules = dict(_couplingDefaults)
    if couplings is None:
        return rules
    if isinstance(couplings, str):
        if couplings not in _couplingPresets:
            raise ValueError("ContactPairs: couplings must be a dict or one of " + str(list(_couplingPresets)) +
                             "; got '" + couplings + "'")
        couplings = _couplingPresets[couplings]
    for (key, value) in dict(couplings).items():
        if key not in rules:
            raise ValueError("ContactPairs: unknown switch '" + str(key) + "' of couplings; the switches are " +
                             str(list(rules)))
        if key == 'looseFit':
            if value is not None and not float(value) > 0.:
                raise ValueError('ContactPairs: looseFit must be > 0 or None; got ' + str(value))
        elif value not in _pairCouplings:
            raise ValueError("ContactPairs: couplings['" + key + "'] must be one of " + str(_pairCouplings) + '; got ' +
                             repr(value))
        rules[key] = value
    return rules


class Geometry:
    """a solid, a compound or an assembly of a CAD backend (netgen.occ) in meters, with a table of its solids, faces
    and edges: their ids, names, surface or curve types, sizes, centers, normals, axes and radii; the entities are
    selected by queries (Faces, Edges, Solids) and named, and the geometry describes itself as text (Describe) and as
    a dict (Summary)

    Args:
        shape: a shape of the backend (e.g. a netgen.occ shape built in a script), in the length unit given by unit
        name: the name of the geometry, used in its texts
        source: where it comes from (a file name); set by the import functions
        fileUnit: the length unit of the file in meters (0.001 for mm), for the texts; set by the import functions
        unit: the length unit of shape in meters: 1 for a shape built in meters, 0.001 in millimeters; the geometry
            keeps the shape in the unit of the backend (geo.backend.lengthUnit; millimeters for netgen.occ, for
            which its tolerances are made) and gives every length in meters

    Example:
        import netgen.occ as occ
        import exudyn.geometry as eg
        geo = eg.Geometry(occ.Box((0,0,0), (0.1,0.04,0.02)) - occ.Cylinder((0.08,0.02,0), occ.Z, r=0.006, h=0.02))
        geo.Faces(surfaceType='cylinder').Expect(1).Name('bore')
        geo.Faces(normal=[0,0,-1]).Expect(1).Name('bottom')
        print(geo.Describe())

    Note:
        the ids of the entities are numbers 0, 1, ... per kind, ordered by the center (x, then y, then z, rounded to
        1e-9 of the size of the geometry) and then by the size; so they do not depend on the order of the backend,
        but they change when the geometry changes; names and queries are the reference across changes and runs
    """

    def __init__(self, shape, name='', source='', fileUnit=1., unit=1.):
        self.backend = _BackendOfShape(shape)
        if not float(unit) > 0:
            raise ValueError('Geometry: unit must be > 0; got ' + str(unit))
        self.shape = self.backend.Scale(shape, float(unit)/self.backend.lengthUnit)
        self.name = str(name)
        self.source = str(source)
        self.fileUnit = float(fileUnit)
        self.cadSystem = '' #the system that wrote the file, set by ImportSTEP
        self._parts = []
        self._BuildTable()

    def _BuildTable(self):
        """the entity table: per kind the entities (in id order) and the columns as numpy arrays"""
        b = self.backend
        box = np.array(b.BoundingBox(self.shape), dtype=float)
        self._diagonal = float(cMath.norm(box[1] - box[0])) if np.all(np.isfinite(box)) else 1.
        if self._diagonal == 0.:
            self._diagonal = 1.
        self._box = box
        self._entities, self._table = {}, {}
        self._faceSolids, self._faceEdges = None, None #built on first use by ContactPairs
        for kind in _kinds:
            entities = b.Entities(self.shape, kind)
            rows = [b.EntityRow(e, kind) for e in entities]
            n = len(rows)
            t = {'name': [r.get('name') for r in rows], 'type': [r.get('type', '') for r in rows],
                 'color': [r.get('color') for r in rows], 'maxh': np.array([r.get('maxh', np.inf) for r in rows]),
                 'size': np.array([r.get('size', 0.) for r in rows], dtype=float).reshape(n),
                 'center': np.array([r.get('center', [np.nan]*3) for r in rows], dtype=float).reshape(n, 3),
                 'box': np.array([r.get('box', [[np.nan]*3]*2) for r in rows], dtype=float).reshape(n, 2, 3)}
            for col in ['normal', 'axis', 'axisPoint']:
                t[col] = np.array([r[col] if r.get(col) is not None else [np.nan]*3 for r in rows],
                                  dtype=float).reshape(n, 3)
            for col in ['radius', 'radius2']:
                t[col] = np.array([r[col] if r.get(col) is not None else np.nan for r in rows], dtype=float).reshape(n)
            #the order of the ids: rounded center x, y, z, then size
            key = np.round(np.nan_to_num(t['center']) / (1e-9*self._diagonal))
            order = np.lexsort((t['size'], key[:, 2], key[:, 1], key[:, 0])) if n else np.zeros(0, dtype=int)
            self._entities[kind] = [entities[i] for i in order]
            self._table[kind] = {col: ([v[i] for i in order] if isinstance(v, list) else v[order])
                                 for (col, v) in t.items()}
        #the adjacency of edges and faces
        nEdges = len(self._entities['edge'])
        self._edgeFaces = [[] for _ in range(nEdges)]
        if nEdges:
            for (j, faceList) in enumerate(b.EdgeFaces(self.shape, self._entities['face'], self._entities['edge'])):
                self._edgeFaces[j] = sorted(faceList)

    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #queries
    def Solids(self, name=None, inBox=None, near=None, extreme=None, size=None):
        """the solids that fulfil all given conditions, as a Selection; the arguments as in Faces"""
        return self._Query('solid', 'Geometry.Solids', name=name, inBox=inBox, near=near, extreme=extreme, size=size)

    def Faces(self, name=None, surfaceType=None, normal=None, axis=None, radius=None, inBox=None, near=None,
              extreme=None, size=None, ofSolids=None, angleTolerance=1e-6):
        """the faces that fulfil all given conditions, as a Selection (possibly empty; check the count with Expect)

        Args:
            name: a name or a list of names, with the wildcards * and ? (fnmatch); None for all
            surfaceType: 'plane', 'cylinder', 'cone', 'sphere', 'torus', 'bspline', 'bezier', 'revolution',
                'extrusion', 'offset' or 'other', or a list of them
            normal: a direction: the planes whose outward normal points in this direction
            axis: a direction: the cylinders, cones, spheres and tori whose axis is parallel to it (either sign)
            radius: a value (equal within 1e-9 of the size of the geometry) or a range [min, max]: the radius of
                cylinders and spheres, the reference radius of cones, the major radius of tori
            inBox: [pMin, pMax]: the faces whose bounding box is inside this box (within 1e-6 of the size of the
                geometry, as the boxes of OCC include the tolerances of the shapes)
            near: a point: the one face whose center is closest to it
            extreme: a text like 'max z', 'min x': the faces whose center coordinate is the largest or the smallest
                (within 1e-9 of the size), after the other conditions
            size: [min, max] of the area
            ofSolids: a Selection of solids: only their faces
            angleTolerance: the tolerance in radians of normal and axis

        Returns:
            a Selection of faces, in the order of their ids (near and extreme: the selected faces only)

        Example:
            geo.Faces(surfaceType='cylinder', axis=[0,0,1], radius=[0.005, 0.007]).Expect(2)
            geo.Faces(normal=[0,0,-1], extreme='min z').Expect(1).Name('mount')
        """
        return self._Query('face', 'Geometry.Faces', name=name, entityType=surfaceType, normal=normal, axis=axis,
                           radius=radius, inBox=inBox, near=near, extreme=extreme, size=size, ofSolids=ofSolids,
                           angleTolerance=angleTolerance)

    def Edges(self, name=None, curveType=None, direction=None, axis=None, radius=None, inBox=None, near=None,
              extreme=None, size=None, ofFaces=None, angleTolerance=1e-6):
        """the edges that fulfil all given conditions, as a Selection

        Args:
            name: a name or a list of names, with the wildcards * and ?
            curveType: 'line', 'circle', 'ellipse', 'hyperbola', 'parabola', 'bspline', 'bezier', 'offset' or
                'other', or a list of them
            direction: a direction: the lines parallel to it (either sign)
            axis: a direction: the circles whose axis is parallel to it (either sign)
            radius: a value or a range [min, max]: the radius of circles
            inBox: [pMin, pMax]: the edges whose bounding box is inside this box, as in Faces
            near: a point: the one edge whose center is closest to it, as in Faces
            extreme: a text like 'max z', 'min x', as in Faces
            size: [min, max] of the length
            ofFaces: a Selection of faces: only the edges of these faces
            angleTolerance: the tolerance in radians of direction and axis

        Returns:
            a Selection of edges
        """
        return self._Query('edge', 'Geometry.Edges', name=name, entityType=curveType, direction=direction, axis=axis,
                           radius=radius, inBox=inBox, near=near, extreme=extreme, size=size, ofFaces=ofFaces,
                           angleTolerance=angleTolerance)

    def Select(self, query, count=1):
        """the entities of a query given as data (Selection.QueryArgs, as stored in a JSON file), as a Selection
        checked by Expect(count)

        Args:
            query: a dict with 'kind' ('solid', 'face', 'edge') and the arguments of Solids, Faces or Edges, or 'id'
            count: the expected number of entities, or a range [min, max]; None: no check

        Returns:
            a Selection

        Example:
            geo.Select({'kind': 'face', 'surfaceType': 'cylinder', 'radius': 0.006, 'near': [0.08, 0.02, 0.01]})
        """
        if not isinstance(query, dict) or query.get('kind') not in _kinds:
            raise ValueError("Geometry.Select: query must be a dict with 'kind' 'solid', 'face' or 'edge'; got " +
                             str(query))
        kind = query['kind']
        if 'id' in query:
            i = int(query['id'])
            if not 0 <= i < len(self._entities[kind]):
                raise ValueError('Geometry.Select: id ' + str(i) + ' out of range')
            sel = Selection(self, kind, [i])
        else:
            kwargs = {k: v for (k, v) in query.items() if k != 'kind'}
            if 'ofSolids' in kwargs:
                kwargs['ofSolids'] = self.Select(kwargs['ofSolids'], count=None)
            method = {'solid': self.Solids, 'face': self.Faces, 'edge': self.Edges}[kind]
            try:
                sel = method(**kwargs)
            except TypeError as e:
                raise ValueError('Geometry.Select: the query ' + str(query) + ' has an unknown argument: ' + str(e))
        return sel if count is None else sel.Expect(count)

    def _Query(self, kind, where, name=None, entityType=None, normal=None, direction=None, axis=None, radius=None,
               inBox=None, near=None, extreme=None, size=None, ofSolids=None, ofFaces=None, angleTolerance=1e-6):
        """the ids of the entities of the kind that fulfil all conditions"""
        t = self._table[kind]
        n = len(self._entities[kind])
        mask = np.ones(n, dtype=bool)
        tol = 1e-9*self._diagonal
        if name is not None:
            names = [name] if isinstance(name, str) else list(name)
            mask &= np.array([t['name'][i] is not None and any(fnmatch.fnmatchcase(t['name'][i], p) for p in names)
                              for i in range(n)], dtype=bool)
        if entityType is not None:
            types = [entityType] if isinstance(entityType, str) else list(entityType)
            known = _surfaceTypes if kind == 'face' else _curveTypes
            for x in types:
                if x not in known:
                    raise ValueError(where + ": unknown type '" + str(x) + "'; known: " + ', '.join(known))
            mask &= np.array([t['type'][i] in types for i in range(n)], dtype=bool)
        cosTol = cMath.cos(angleTolerance)
        if normal is not None:
            d = self._Direction(normal, where, 'normal')
            mask &= np.nan_to_num(t['normal'] @ d) >= cosTol
        if direction is not None:
            d = self._Direction(direction, where, 'direction')
            lineDir = np.where(np.array(t['type'])[:, None] == 'line', t['axis'], np.nan) if n else t['axis']
            mask &= np.abs(np.nan_to_num(lineDir @ d)) >= cosTol
        if axis is not None:
            d = self._Direction(axis, where, 'axis')
            isAxial = np.array([ty != 'line' for ty in t['type']], dtype=bool)
            mask &= isAxial & (np.abs(np.nan_to_num(t['axis'] @ d)) >= cosTol)
        if radius is not None:
            r = t['radius']
            if np.ndim(radius) == 0:
                mask &= np.abs(np.nan_to_num(r, nan=np.inf) - float(radius)) <= tol
            else:
                mask &= (np.nan_to_num(r, nan=-np.inf) >= radius[0] - tol) & (np.nan_to_num(r, nan=np.inf) <= radius[1] + tol)
        if size is not None:
            mask &= (t['size'] >= size[0]) & (t['size'] <= size[1])
        if inBox is not None:
            lo, hi = np.array(inBox[0], dtype=float), np.array(inBox[1], dtype=float)
            boxTol = 1e-6*self._diagonal
            mask &= np.all(t['box'][:, 0, :] >= lo - boxTol, axis=1) & np.all(t['box'][:, 1, :] <= hi + boxTol, axis=1)
        if ofSolids is not None:
            mask &= self._SubMask(kind, self._CheckSelection(ofSolids, 'solid', where, 'ofSolids'))
        if ofFaces is not None:
            sel = self._CheckSelection(ofFaces, 'face', where, 'ofFaces')
            faces = set(sel.Ids())
            mask &= np.array([any(f in faces for f in self._edgeFaces[j]) for j in range(n)], dtype=bool)
        ids = np.nonzero(mask)[0]
        if extreme is not None and len(ids):
            words = str(extreme).split()
            if len(words) != 2 or words[0] not in ('max', 'min') or words[1] not in ('x', 'y', 'z'):
                raise ValueError(where + ": extreme must be 'max x', 'min z', ...; got '" + str(extreme) + "'")
            c = t['center'][ids, 'xyz'.index(words[1])]
            value = np.max(c) if words[0] == 'max' else np.min(c)
            ids = ids[np.abs(c - value) <= 1e-9*self._diagonal]
        if near is not None and len(ids):
            p = np.array(near, dtype=float)
            ids = ids[[int(np.argmin(np.linalg.norm(t['center'][ids] - p, axis=1)))]]
        return Selection(self, kind, ids)

    def _SubMask(self, kind, solids):
        """the mask of the faces (or edges) that belong to the solids of the selection"""
        faceIndex = {f: i for (i, f) in enumerate(self._entities['face'])}
        faceIds = set()
        for s in solids.Ids():
            for f in self.backend.Entities(self._entities['solid'][s], 'face'):
                if f in faceIndex:
                    faceIds.add(faceIndex[f])
        if kind == 'face':
            return np.array([i in faceIds for i in range(len(self._entities['face']))], dtype=bool)
        return np.array([any(f in faceIds for f in self._edgeFaces[j]) for j in range(len(self._entities['edge']))],
                        dtype=bool)

    def _CheckSelection(self, sel, kind, where, argument):
        """sel if it is a Selection of the kind of this geometry"""
        if not isinstance(sel, Selection) or sel.geometry is not self or sel.kind != kind:
            raise TypeError(where + ': ' + argument + ' must be a Selection of ' + _kinds[kind][1] + ' of this geometry')
        return sel

    @staticmethod
    def _Direction(d, where, argument):
        """the normalized direction"""
        d = np.array(d, dtype=float)
        if d.shape != (3,) or cMath.norm(d) == 0.:
            raise ValueError(where + ': ' + argument + ' must be a vector of 3 components, not zero; got ' + str(d))
        return d/cMath.norm(d)

    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #the parts of an assembly
    def _SetParts(self, parts):
        """the parts as the import gives them, with the solids as entities of the backend (or ids)"""
        ids = {e: i for (i, e) in enumerate(self._entities['solid'])}
        self._parts = []
        for p in parts:
            solids = [s if isinstance(s, (int, np.integer)) else ids.get(s) for s in p['solids']]
            self._parts.append({'name': str(p['name']), 'instance': str(p.get('instance', '')),
                                'path': [str(a) for a in p.get('path', [])],
                                'solids': sorted(int(i) for i in solids if i is not None),
                                'rotation': np.array(p.get('rotation', np.eye(3)), dtype=float).reshape(3, 3),
                                'position': np.array(p.get('position', [0, 0, 0]), dtype=float).reshape(3)})

    def Parts(self, name=None):
        """the parts of an assembly read from a STEP file: per placed part (an instance of a product) its name, the
        name of the instance, the assemblies above it, its solids and its placement; the unnamed solids of a part
        carry its name, so that Solids(name=...) finds all instances of a part; a geometry built in a script or
        changed by an operation has no parts

        Args:
            name: only the parts of this name (wildcards * and ? allowed); default all

        Returns:
            list of dicts with 'name' (of the product, e.g. 'Gear wheel'), 'instance' (e.g. 'Gear wheel-2'), 'path'
            (the names of the assemblies above it), 'solids' (a Selection), 'rotation' (3x3) and 'position' (in
            meters): the placement of the part frame of the CAD system in the frame of the file

        Example:
            geo = eg.ImportSTEP('gearbox.step')
            for p in geo.Parts():
                print(p['name'], len(p['solids']), p['position'])
        """
        return [{'name': p['name'], 'instance': p['instance'], 'path': list(p['path']),
                 'solids': Selection(self, 'solid', p['solids']), 'rotation': p['rotation'].copy(),
                 'position': p['position'].copy()}
                for p in self._parts if name is None or fnmatch.fnmatchcase(p['name'], str(name))]

    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #the contact pairs of an assembly
    def _FaceSolids(self):
        """for each face the sorted list of the ids of the solids that contain it (two for a face shared by Glue)"""
        if self._faceSolids is None:
            faceIndex = {f: i for (i, f) in enumerate(self._entities['face'])}
            self._faceSolids = [[] for _ in self._entities['face']]
            for (s, solid) in enumerate(self._entities['solid']):
                for f in self.backend.Entities(solid, 'face'):
                    i = faceIndex.get(f)
                    if i is not None and s not in self._faceSolids[i]:
                        self._faceSolids[i].append(s)
        return self._faceSolids

    def _AxialRange(self, i, point, axis):
        """[min, max] of the boundary of face i along the axis through point: from the centers of its circles, the
        end points of its lines and the boxes of its other edges"""
        if self._faceEdges is None:
            self._faceEdges = [[] for _ in self._entities['face']]
            for (j, faces) in enumerate(self._edgeFaces):
                for f in faces:
                    self._faceEdges[f].append(j)
        t = self._table['edge']
        points = []
        for j in self._faceEdges[i]:
            if t['type'][j] == 'circle' and np.all(np.isfinite(t['axisPoint'][j])):
                points.append(t['axisPoint'][j])
            elif t['type'][j] == 'line' and np.all(np.isfinite(t['axisPoint'][j])):
                points += [t['axisPoint'][j], t['axisPoint'][j] + t['size'][j]*t['axis'][j]]
            else:
                b = t['box'][j]
                points += [[b[k % 2][0], b[(k//2) % 2][1], b[k//4][2]] for k in range(8)]
        if not points: #a closed face without edges (a full sphere): its box
            b = self._table['face']['box'][i]
            points = [[b[k % 2][0], b[(k//2) % 2][1], b[k//4][2]] for k in range(8)]
        s = (np.array(points, dtype=float) - point) @ axis
        return (float(np.min(s)), float(np.max(s)))

    def ContactPairs(self, tolerance=None, clearance=0., angleTolerance=1e-6, couplings=None):
        """the faces of different solids that touch each other, or face each other with a small gap: the places where
        the parts of an assembly are tied, joined or coupled; found from the entity table, with the overlap computed
        by the backend; faces that meet only along an edge or at a point are not pairs
        - planes with opposite normals in one plane ('planar'), or at a distance up to clearance
        - coaxial cylinders with equal radii or radii differing up to clearance, overlapping along the axis
          ('cylindrical': a shaft in a bore, a bearing seat)
        - concentric spheres ('spherical'), coaxial cones of equal angle ('conical')
        - equal tori and other surface types (B-splines, ...) that touch and overlap ('surface')
        - a face shared by two solids of Glue or of an Assembly with glue=True ('shared')

        Args:
            tolerance: the distance up to which faces touch; default 1e-6 of the diagonal of the geometry
            clearance: the largest gap of planar, cylindrical and spherical pairs that are reported as well (a bearing
                seat with clearance); 0 for touching faces only
            angleTolerance: the tolerance in radians of the normals and axes
            couplings: switches that change the suggested couplings, a dict (the keys not given keep the default,
                which leaves the suggestions as below) or 'machine' for {'looseFit': 0.01, 'shaft': 'revolute',
                'thrust': 'contact'}, a preselection for machines with rotating shafts; 'looseFit': a cylindrical
                pair with a gap of at least looseFit times the radius is 'tie' (a screw in a clearance hole; bearings
                have 0.001 to 0.003), default None; 'shaft': the coupling of touching cylinders where the solid
                inside reaches beyond the outer face along the axis on both sides, or on one side by more than two
                diameters (a shaft in a bearing drawn as one solid, a pin through a link; a hub on a shaft as well,
                which stays on it by a key; a dowel pin reaches less far), default 'tie'; 'cylinder': the coupling
                of all touching cylinders, before 'shaft', default 'tie'; 'thrust': the coupling of touching planes
                normal to the axis of a revolute pair of one of their solids that would tie the two sides of a
                revolute pair into one body (the shoulder of a shaft against its bearing; a washer, a nut or a
                circlip stays 'tie'), default 'tie'; a hub held on its shaft only by friction then rotates freely and
                needs its pair set to 'tie' in the script; 'none' leaves the pairs of a switch unconnected

        Returns:
            a list of dicts, sorted by the solids and faces, with 'faces' [i, j] and 'solids' [a, b] (ids, a < b; face
            i belongs to solid a), 'names' (the names of the two solids, None if unnamed), 'kind', 'gap' (the distance
            of the faces, negative for a small overlap of planes), 'area' (of the common part of touching faces; None
            for a pair with a gap), 'point' (the center of the common part of planes, the center of the overlap on
            the axis of cylinders and cones, the center of spheres), 'axis' (the normal of face i for planes, the axis
            for cylinders and cones; None for spheres) and 'coupling', the suggestion: 'tie' (bonded) for touching
            faces, 'revolute' for cylinders and 'spherical' for spheres with a clearance, 'contact' for planes with a
            gap, 'shared' for a shared face (the mesh is conforming, no coupling needed); couplings changes these
            suggestions

        Example:
            geo = eg.ImportSTEP('gearbox.step')
            pairs = geo.ContactPairs(clearance=0.0002, couplings='machine')
            print(geo.DescribePairs(pairs))
        """
        rules = _CouplingRules(couplings)
        tol = 1e-6*self._diagonal if tolerance is None else float(tolerance)
        clearance = float(clearance)
        if tol < 0. or clearance < 0.:
            raise ValueError('Geometry.ContactPairs: tolerance and clearance must be >= 0')
        cosTol = cMath.cos(angleTolerance)
        t = self._table['face']
        faceSolids = self._FaceSolids()
        pairs = []
        for (i, solids) in enumerate(faceSolids):
            for (k, a) in enumerate(solids):
                for b in solids[k + 1:]:
                    pairs.append(self._Pair([i, i], [a, b], 'shared', 0., float(t['size'][i]), t['center'][i],
                                            t['normal'][i] if np.all(np.isfinite(t['normal'][i])) else None, 'shared'))
        #the candidates: faces of different solids with overlapping boxes, by a sweep along x
        margin = tol + clearance
        box = t['box']
        ids = np.array([i for i in range(len(faceSolids)) if faceSolids[i] and np.all(np.isfinite(box[i]))], dtype=int)
        order = ids[np.argsort(box[ids, 0, 0], kind='stable')] if len(ids) else ids
        xMin = box[order, 0, 0]
        for (k, i) in enumerate(order):
            end = int(np.searchsorted(xMin, box[i, 1, 0] + margin, side='right'))
            js = order[k + 1:end]
            if not len(js):
                continue
            overlap = np.all(box[js, 0, :] <= box[i, 1, :] + margin, axis=1) & np.all(box[js, 1, :] >= box[i, 0, :] - margin, axis=1)
            for j in js[overlap]:
                if set(faceSolids[i]) & set(faceSolids[j]):
                    continue
                (fi, fj) = (int(i), int(j)) if faceSolids[i][0] < faceSolids[j][0] else (int(j), int(i))
                p = self._ContactPair(fi, fj, tol, clearance, cosTol, rules)
                if p is not None:
                    pairs.append(p)
        pairs.sort(key=lambda p: (p['solids'], p['faces']))
        if rules['thrust'] != 'tie':
            self._ThrustCouplings(pairs, rules['thrust'], cosTol)
        return pairs

    def _ThrustCouplings(self, pairs, thrust, cosTol):
        """the touching planes normal to the axis of a revolute pair of one of their solids get the coupling thrust
        if they would tie the two sides of a revolute pair into one body; the others stay 'tie' (a washer, a nut or a
        circlip stays on the side it touches); the solids are grouped as in a body: by ties and by parts"""
        revolute = [p for p in pairs if p['coupling'] == 'revolute' and p['axis'] is not None]
        axes = {}
        for p in revolute:
            for sId in p['solids']:
                axes.setdefault(sId, []).append(p['axis'])
        candidates = [p for p in pairs if p['kind'] == 'planar' and p['coupling'] == 'tie' and any(
            abs(p['axis'] @ a) >= cosTol for sId in p['solids'] for a in axes.get(sId, ()))]
        groups = _UnionFind(len(self._entities['solid']))
        for p in pairs:
            if p['coupling'] in ('tie', 'shared') and not any(p is c for c in candidates):
                groups.Union(*p['solids'])
        for part in self._parts:
            for sId in part['solids'][1:]:
                groups.Union(part['solids'][0], sId)
        for p in candidates:
            (ra, rb) = (groups.Root(p['solids'][0]), groups.Root(p['solids'][1]))
            if ra != rb and any({groups.Root(q['solids'][0]), groups.Root(q['solids'][1])} == {ra, rb} for q in revolute):
                p['coupling'] = thrust
            else:
                groups.Union(ra, rb)

    def _SolidFaces(self, s):
        """the ids of the faces of solid s"""
        if getattr(self, '_solidFaces', None) is None:
            self._solidFaces = [[] for _ in self._entities['solid']]
            for (i, solids) in enumerate(self._FaceSolids()):
                for sId in solids:
                    self._solidFaces[sId].append(i)
        return self._solidFaces[s]

    def _ReachesBeyond(self, s, rangeOuter, point, axis, length, tol):
        """True if solid s reaches beyond rangeOuter along the axis through point on both sides, or on one side by
        more than length"""
        (lo, hi) = (np.inf, -np.inf)
        for f in self._SolidFaces(s):
            r = self._AxialRange(f, point, axis)
            (lo, hi) = (min(lo, r[0]), max(hi, r[1]))
        (below, above) = (rangeOuter[0] - lo, hi - rangeOuter[1])
        return min(below, above) > tol or max(below, above) > length

    def _SolidName(self, s):
        """the name of solid s, or the name of its part, or None"""
        name = self._table['solid']['name'][s]
        if not name:
            for p in self._parts:
                if s in p['solids']:
                    return p['instance'] or p['name']
        return name

    def _Pair(self, faces, solids, kind, gap, area, point, axis, coupling):
        names = [self._SolidName(s) for s in solids]
        gap = gap if abs(gap) > 1e-12*self._diagonal else 0. #the round-off of the placements
        return {'faces': [int(f) for f in faces], 'solids': [int(s) for s in solids],
                'names': names, 'kind': kind, 'gap': float(gap),
                'area': None if area is None else float(area),
                'point': None if point is None else np.where(np.abs(point) > 1e-12*self._diagonal, point, 0.),
                'axis': None if axis is None else np.array(axis, dtype=float), 'coupling': coupling}

    def _ContactPair(self, i, j, tol, clearance, cosTol, rules):
        """the pair of the faces i and j of different solids, or None"""
        t = self._table['face']
        b = self.backend
        (ti, tj) = (t['type'][i], t['type'][j])
        solids = [self._FaceSolids()[i][0], self._FaceSolids()[j][0]]
        fi, fj = self._entities['face'][i], self._entities['face'][j]
        minArea = 1e-9*min(t['size'][i], t['size'][j])
        if ti == 'plane' and tj == 'plane':
            (ni, nj) = (t['normal'][i], t['normal'][j])
            if not (np.all(np.isfinite(ni)) and np.all(np.isfinite(nj))) or ni @ nj > -cosTol:
                return None
            gap = float((t['center'][j] - t['center'][i]) @ ni)
            if gap < -tol or gap > clearance + tol:
                return None
            #the overlap of face j moved into the plane of face i
            common = b.CommonFace(fi, b.Move(fj, -gap*ni) if abs(gap) > 0. else fj)
            if common is None or common[0] <= minArea:
                return None
            touching = abs(gap) <= tol
            return self._Pair([i, j], solids, 'planar', gap, common[0] if touching else None, common[1], ni,
                              'tie' if touching else 'contact')
        if ti == tj and ti in ('cylinder', 'cone', 'sphere'):
            (pi, pj, ai, aj, ri, rj) = (t['axisPoint'][i], t['axisPoint'][j], t['axis'][i], t['axis'][j],
                                        t['radius'][i], t['radius'][j])
            if not np.all(np.isfinite([*pi, *pj, *ai, *aj, ri, rj])):
                return None
            dr = abs(ri - rj)
            if ti == 'sphere':
                if cMath.norm(pj - pi) > tol or dr > clearance + tol or b.Distance(fi, fj) > dr + tol:
                    return None
                axis, point = None, pi
            else:
                off = (pj - pi) - ((pj - pi) @ ai)*ai
                if abs(ai @ aj) < cosTol or cMath.norm(off) > tol:
                    return None
                if ti == 'cone':
                    #the radius of cone j at the reference circle of cone i, along the same axis
                    if abs(t['radius2'][i] - t['radius2'][j]) > 1e-6:
                        return None
                    dr = 0. if b.Distance(fi, fj) <= tol else np.inf
                if dr > clearance + tol:
                    return None
                (si, sj) = (self._AxialRange(i, pi, ai), self._AxialRange(j, pi, ai))
                (s0, s1) = (max(si[0], sj[0]), min(si[1], sj[1]))
                if s1 - s0 <= tol or b.Distance(fi, fj) > dr + tol:
                    return None
                axis, point = ai, pi + 0.5*(s0 + s1)*ai
            area = None
            if dr <= tol:
                common = b.CommonFace(fi, fj)
                if common is not None and common[0] <= minArea:
                    return None #touching along a circle or a line only
                area = common[0] if common is not None else None
            kind = {'cylinder': 'cylindrical', 'cone': 'conical', 'sphere': 'spherical'}[ti]
            coupling = 'tie' if dr <= tol else {'cylinder': 'revolute', 'sphere': 'spherical'}[ti]
            if ti == 'cylinder':
                coupling = self._CylinderCoupling(i, j, solids, dr, (si, sj), coupling, tol, rules)
            return self._Pair([i, j], solids, kind, dr, area, point, axis, coupling)
        analytic = ('plane', 'cylinder', 'cone', 'sphere', 'torus')
        if ti == 'torus' and tj == 'torus':
            #the same torus (a rounded groove on a rounded ring); otherwise tori, mostly fillets, touch along lines;
            #the distance of OCC to a torus takes up to 0.1 s
            (pi, pj, ai, aj) = (t['axisPoint'][i], t['axisPoint'][j], t['axis'][i], t['axis'][j])
            if not (np.all(np.isfinite([*pi, *pj, *ai, *aj])) and cMath.norm(pj - pi) <= tol and abs(ai @ aj) >= cosTol
                    and abs(t['radius'][i] - t['radius'][j]) <= tol and abs(t['radius2'][i] - t['radius2'][j]) <= tol):
                return None
        elif ti in analytic and tj in analytic:
            return None #different analytic surfaces touch along a line or at a point only
        gap = b.Distance(fi, fj)
        if gap > tol:
            return None
        common = b.CommonFace(fi, fj)
        if common is None or common[0] <= minArea:
            return None
        return self._Pair([i, j], solids, 'surface', gap, common[0], common[1], None, 'tie')

    def _CylinderCoupling(self, i, j, solids, gap, ranges, coupling, tol, rules):
        """the coupling of the cylinders i and j of the solids by the rules of _CouplingRules"""
        t = self._table['face']
        if gap > tol:
            return 'tie' if rules['looseFit'] is not None and gap >= rules['looseFit']*t['radius'][i] else coupling
        if rules['cylinder'] != 'tie':
            return rules['cylinder']
        if rules['shaft'] != 'tie':
            (point, axis) = (t['axisPoint'][i], t['axis'][i])
            k = 0 if self.backend.FaceIsConvex(self._entities['face'][i], point, axis) else 1
            if self._ReachesBeyond(solids[k], ranges[1 - k], point, axis, 4.*t['radius'][i], tol):
                return rules['shaft']
        return coupling

    def DescribePairs(self, pairs, maxLines=50):
        """a text with one line per contact pair of ContactPairs: the solids by name, the kind with its gap, area
        and radius, the faces and the suggested coupling

        Args:
            pairs: the list of ContactPairs (or a part of it)
            maxLines: the largest number of lines; the rest are counted

        Returns:
            the text
        """
        t = self._table['face']
        lines = []
        for (k, p) in enumerate(pairs[:maxLines]):
            names = [("'" + n + "'" if n else 'solid ' + str(s)) for (n, s) in zip(p['names'], p['solids'])]
            words = [p['kind'], 'gap ' + _Fmt(p['gap'])]
            if p['area'] is not None:
                words.append('area ' + _Fmt(p['area']) + ' m^2')
            if p['kind'] in ('cylindrical', 'spherical', 'conical'):
                words.append('r=' + _Fmt(min(t['radius'][f] for f in p['faces'])))
            if p['point'] is not None:
                words.append('at ' + _Fmt(p['point']))
            lines.append('pair ' + str(k) + ': ' + names[0] + ' - ' + names[1] + ', ' + ', '.join(words) + '; faces ' +
                         str(p['faces'][0]) + ', ' + str(p['faces'][1]) + ' -> ' + p['coupling'])
        if len(pairs) > maxLines:
            lines.append('... ' + str(len(pairs) - maxLines) + ' more pairs')
        return '\n'.join(lines)

    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #properties
    def BoundingBox(self):
        """[pMin, pMax] of the geometry in meters, as numpy arrays"""
        return [self._box[0].copy(), self._box[1].copy()]

    def MassProperties(self, density, solids=None):
        """the mass, the center of mass and the inertia of the solids for a constant density, exact from the B-rep

        Args:
            density: the density in kg/m^3
            solids: a Selection of solids: only these (the parts of one body); default all

        Returns:
            a RigidBodyInertia (exudyn.rigidBodyUtilities) with the inertia tensor about the center of mass; give it
            to mbs.CreateRigidBody(inertia=...); its mass divided by the density is the volume

        Example:
            inertia = geo.MassProperties(density=7850)
            print(inertia.mass, inertia.COM())
        """
        from exudyn.rigidBodyUtilities import RigidBodyInertia
        if len(self._entities['solid']) == 0:
            raise ValueError('Geometry.MassProperties: the geometry has no solid (only faces or edges)')
        shape = self.shape
        if solids is not None:
            sel = self._CheckSelection(solids, 'solid', 'Geometry.MassProperties', 'solids')
            if len(sel) == 0:
                raise ValueError('Geometry.MassProperties: solids is empty')
            shape = self.backend.Compound(sel.Shapes())
        volume, center, inertia = self.backend.MassProperties(shape)
        rho = float(density)
        return RigidBodyInertia(mass=rho*volume, inertiaTensor=rho*np.array(inertia), com=list(center),
                                inertiaTensorAtCOM=True)

    def Volume(self):
        """the volume of the solids in m^3"""
        return float(np.sum(self._table['solid']['size']))

    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #graphics
    def Tessellate(self, deflection=None, angle=0.15, faces=None):
        """the triangles of the surface of the geometry, with the normals of the exact surface, without a mesh

        Args:
            deflection: the largest distance of the triangles from the surface in meters; default 1e-3 of the
                diagonal of the bounding box; netgen before 6.2.2608 ignores deflection and angle
            angle: the largest angle in radians between the normals of neighboring points; smaller for thin tubes
            faces: a Selection of faces: only these; default all

        Returns:
            dict with 'points' (n, 3), 'normals' (n, 3, outward), 'triangles' (m, 3, counter-clockwise from outside),
            'faceIds' (m, the face id of each triangle), 'segments' (k, 2, 3, the polylines of the edges) and
            'edgeIds' (k)
        """
        if deflection is None:
            deflection = 1e-3*self._diagonal
        if not deflection > 0 or not angle > 0:
            raise ValueError('Geometry.Tessellate: deflection and angle must be > 0')
        key = (float(deflection), float(angle))
        if getattr(self, '_tessellation', (None,))[0] != key:
            (points, normals, triangles, faceOfTriangle, segments, edgeOfSegment) = self.backend.Tessellate(
                self.shape, self._entities['face'], self._entities['edge'], deflection, angle)
            self._tessellation = (key, {'points': points, 'normals': normals, 'triangles': triangles,
                                        'faceIds': faceOfTriangle, 'segments': segments, 'edgeIds': edgeOfSegment})
        t = dict(self._tessellation[1])
        if faces is not None:
            sel = self._CheckSelection(faces, 'face', 'Geometry.Tessellate', 'faces')
            keep = np.isin(t['faceIds'], sel.Ids())
            t['triangles'], t['faceIds'] = t['triangles'][keep], t['faceIds'][keep]
            if not hasattr(self, '_edgeFacePairs'):
                pairs = [(j, f) for (j, faceList) in enumerate(self._edgeFaces) for f in faceList]
                self._edgeFacePairs = np.array(pairs, dtype=int).reshape(len(pairs), 2)
            edgeSelected = np.zeros(len(self._edgeFaces) + 1, dtype=bool) #the last entry: edges not in the table
            pairs = self._edgeFacePairs
            edgeSelected[pairs[np.isin(pairs[:, 1], sel.Ids()), 0]] = True
            keepEdge = edgeSelected[t['edgeIds']] #edgeId -1 gives the last entry
            t['segments'], t['edgeIds'] = t['segments'][keepEdge], t['edgeIds'][keepEdge]
        return t

    def GraphicsData(self, color=[0.7, 0.7, 0.7, 1.], faceColors=None, useColors=True, faces=None, addEdges=True,
                     edgeColor=[0.1, 0.1, 0.1, 1.], deflection=None, angle=0.15):
        """the GraphicsData of the surface for the renderer (a graphicsDataList of a body or the ground), from the
        tessellation with the normals of the exact surface, so that curved faces are drawn smooth; the edges of the
        B-rep as lines

        Args:
            color: the color [r, g, b, a] of the faces without another color
            faceColors: a dict {name: color} of the faces with these names (wildcards * and ?) and {face id: color}
                of single faces, the colors [r, g, b] or [r, g, b, a]; over the colors of the geometry
            useColors: if True, the colors of the faces in the geometry (from STEP or Selection.Color)
            faces: a Selection of faces: only these; default all
            addEdges: if True, the edges of the B-rep as lines (the feature edges, not the edges of the triangles)
            edgeColor: the color of the edges
            deflection: of the tessellation, see Tessellate
            angle: of the tessellation, see Tessellate

        Returns:
            GraphicsData (a dict of type 'TriangleList') in meters, in the coordinates of the geometry

        Example:
            gData = geo.GraphicsData(faceColors={'bore*': [1, 0, 0, 1]})
            mbs.CreateGround(graphicsDataList=[gData])
        """
        t = self.Tessellate(deflection=deflection, angle=angle, faces=faces)
        nFaces = len(self._entities['face'])
        faceColor = np.tile(np.array(color, dtype=float), (nFaces + 1, 1)) #the last row: faces not in the table
        names = self._table['face']['name']
        tableColors = self._table['face']['color']
        for i in ([i for (i, c) in enumerate(tableColors) if c is not None] if useColors else []):
            c = list(tableColors[i])
            faceColor[i] = c + [1.] if len(c) == 3 else c[:4]
        def RGBA(c):
            return list(c) + [1.] if len(c) == 3 else list(c)[:4]
        patterns = {key: c for (key, c) in (faceColors or {}).items() if isinstance(key, str)}
        for i in ([i for (i, n) in enumerate(names) if n is not None] if patterns else []):
            for (pattern, c) in patterns.items():
                if fnmatch.fnmatchcase(names[i], pattern):
                    faceColor[i] = RGBA(c)
        for (key, c) in (faceColors or {}).items():
            if not isinstance(key, str):
                faceColor[int(key)] = RGBA(c)
        trigs = t['triangles']
        used = np.unique(trigs)
        newIndex = -np.ones(len(t['points']), dtype=int)
        newIndex[used] = np.arange(len(used))
        points = t['points'][used]
        normals = t['normals'][used]
        colors = np.zeros((len(points), 4))
        colors[newIndex[trigs.flatten()]] = np.repeat(faceColor[t['faceIds']], 3, axis=0)
        triangles = newIndex[trigs]
        data = {'type': 'TriangleList', 'points': points.flatten(), 'normals': normals.flatten(),
                'colors': colors.flatten(), 'triangles': triangles.flatten()}
        if addEdges and len(t['segments']):
            seg = t['segments'].reshape(-1, 3)
            n0 = len(points)
            data['points'] = np.concatenate([data['points'], seg.flatten()])
            data['normals'] = np.concatenate([data['normals'], np.zeros(seg.size)])
            data['colors'] = np.concatenate([data['colors'], np.tile(np.array(edgeColor, dtype=float), len(seg))])
            data['edges'] = np.arange(n0, n0 + len(seg))
            data['edgeColor'] = np.array(edgeColor, dtype=float)
        return data

    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #texts
    def _EntityText(self, kind, i):
        """a short text of one entity: its type, its main parameters and its size"""
        t = self._table[kind]
        words = [t['type'][i]] if t['type'][i] else []
        if kind != 'solid':
            if np.all(np.isfinite(t['normal'][i])):
                words.append('n=' + _Fmt(np.round(t['normal'][i], 6)))
            if np.all(np.isfinite(t['axis'][i])):
                if t['type'][i] == 'line':
                    words.append('direction ' + _Fmt(np.round(t['axis'][i], 6)))
                else:
                    words.append('axis ' + _Fmt(np.round(t['axis'][i], 6)) + ' through ' + _Fmt(t['axisPoint'][i]))
            if np.isfinite(t['radius'][i]):
                words.append('r=' + _Fmt(t['radius'][i]))
            if np.isfinite(t['radius2'][i]):
                words.append(('semi-angle ' if t['type'][i] == 'cone' else 'r2=') + _Fmt(t['radius2'][i]))
        words.append(_Fmt(t['size'][i]) + ' ' + _sizeUnits[kind])
        return ', '.join(words)

    def Describe(self, maxLines=20):
        """a short text of the geometry: the counts, the unit of the file, the bounding box, the volume and center,
        the named entities with their type and size, and the counts of the unnamed faces by type

        Args:
            maxLines: the largest number of names listed per kind; the rest are counted

        Returns:
            the text (several lines)
        """
        counts = [str(len(self._entities[k])) + ' ' + (_kinds[k][0] if len(self._entities[k]) == 1 else _kinds[k][1])
                  for k in _kinds]
        unitText = {1.: 'm', 0.001: 'mm', 0.01: 'cm', 0.0254: 'inch'}.get(self.fileUnit, _Fmt(self.fileUnit) + ' m')
        title = "Geometry '" + (self.name or self.source or 'unnamed') + "': " + ', '.join(counts)
        if self.source:
            title += '; unit of the file ' + unitText + ' -> m'
            if self.cadSystem:
                title += ', written by ' + self.cadSystem
        lines = [title + '; box ' + _Fmt(self._box[0]) + '-' + _Fmt(self._box[1]) + ' m']
        if len(self._entities['solid']):
            volume, center, _ = self.backend.MassProperties(self.shape)
            lines.append('volume ' + _Fmt(volume) + ' m^3, center ' + _Fmt(center))
        if self._parts:
            byName = {}
            for p in self._parts:
                byName.setdefault(p['name'], []).append(p)
            items = []
            for (name, ps) in list(byName.items())[:maxLines]:
                nSolids = sum(len(p['solids']) for p in ps)
                items.append("'" + name + "' (" + (str(len(ps)) + ' instances, ' if len(ps) > 1 else '') +
                             str(nSolids) + ' ' + _kinds['solid'][0 if nSolids == 1 else 1] + ')')
            lines.append('parts (' + str(len(self._parts)) + ', ' + str(len(byName)) + ' names): ' + ', '.join(items) +
                         (', ...' if len(byName) > maxLines else ''))
        for kind in _kinds:
            t = self._table[kind]
            byName = {}
            for i in range(len(self._entities[kind])):
                if t['name'][i]:
                    byName.setdefault(t['name'][i], []).append(i)
            if byName:
                items = []
                for (name, ids) in list(byName.items())[:maxLines]:
                    if len(ids) == 1:
                        items.append("'" + name + "' (" + self._EntityText(kind, ids[0]) + ')')
                    else:
                        types = [t['type'][i] for i in ids]
                        items.append("'" + name + "' (" + str(len(ids)) + ' ' + _kinds[kind][1] + ': ' + ', '.join(
                            str(types.count(x)) + ' ' + x for x in dict.fromkeys(types)) + ')')
                lines.append('named ' + _kinds[kind][1] + ' (' + str(sum(len(v) for v in byName.values())) + ', ' +
                             str(len(byName)) + ' names): ' + ', '.join(items) +
                             (', ...' if len(byName) > maxLines else ''))
        t = self._table['face']
        unnamed = [t['type'][i] for i in range(len(self._entities['face'])) if not t['name'][i]]
        if unnamed:
            byType = [str(unnamed.count(x)) + ' ' + x for x in _surfaceTypes if unnamed.count(x)]
            lines.append('unnamed faces: ' + str(len(unnamed)) + ' (' + ', '.join(byType) + ')')
        return '\n'.join(lines)

    def Summary(self):
        """a dict of the geometry, JSON-able and in a deterministic order: 'name', 'source', 'fileUnit',
        'cadSystem', 'counts', 'boundingBox', 'volume', 'center', per kind ('solids', 'faces', 'edges') a list of
        dicts with 'id', 'name', 'type', 'size', 'center' and, where defined, 'normal', 'axis', 'axisPoint', 'radius',
        'radius2', and 'parts' as in Parts with the ids of the solids"""
        d = {'name': self.name, 'source': self.source, 'fileUnit': self.fileUnit, 'cadSystem': self.cadSystem,
             'counts': {_kinds[k][1]: len(self._entities[k]) for k in _kinds},
             'boundingBox': [self._box[0].tolist(), self._box[1].tolist()]}
        if len(self._entities['solid']):
            volume, center, _ = self.backend.MassProperties(self.shape)
            d['volume'] = float(volume)
            d['center'] = [float(x) for x in center]
        for kind in _kinds:
            t = self._table[kind]
            rows = []
            for i in range(len(self._entities[kind])):
                r = {'id': i, 'name': t['name'][i], 'type': t['type'][i], 'size': float(t['size'][i]),
                     'center': t['center'][i].tolist()}
                for col in ['normal', 'axis', 'axisPoint']:
                    if np.all(np.isfinite(t[col][i])):
                        r[col] = t[col][i].tolist()
                for col in ['radius', 'radius2']:
                    if np.isfinite(t[col][i]):
                        r[col] = float(t[col][i])
                rows.append(r)
            d[_kinds[kind][1]] = rows
        d['parts'] = self._PartsAsLists()
        return d

    def _PartsAsLists(self):
        """the parts with lists instead of arrays, for Summary and ToDict"""
        return [{'name': p['name'], 'instance': p['instance'], 'path': list(p['path']), 'solids': list(p['solids']),
                 'rotation': p['rotation'].tolist(), 'position': p['position'].tolist()} for p in self._parts]

    def __repr__(self):
        return self.Describe()

    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #saving
    def SaveSTEP(self, fileName):
        """write the geometry to a STEP file (AP214, in millimeters as CAD systems expect it), with the names and
        colors of the solids, faces and edges and the mesh sizes; read it again with ImportSTEP

        Args:
            fileName: the file name incl. path, e.g. 'part.step'
        """
        from exudyn.basicUtilities import CreateDirectoryForFile
        CreateDirectoryForFile(fileName)
        self.backend.WriteSTEP(self.shape, fileName)

    def ToDict(self):
        """the geometry as a dict of texts, numbers and lists, to be stored inside other data (a FEMmodel, a model
        saved to JSON or HDF5): the BREP text of the shape, and per entity its name, color and mesh size; FromDict
        restores it, with the same ids

        Returns:
            dict with 'format', 'backend', 'name', 'source', 'fileUnit', 'cadSystem', 'lengthUnit' (of the BREP
            text, in meters), 'brep', 'attributes' and 'parts'
        """
        b = self.backend
        attributes = {}
        order = {}
        for kind in _kinds:
            #the order of the backend, which the BREP text keeps
            backendList = b.Entities(self.shape, kind)
            rows = []
            for (k, e) in enumerate(backendList):
                row = b.EntityRow(e, kind, attributesOnly=True)
                if row.get('name') is not None or row.get('color') is not None or np.isfinite(row.get('maxh', np.inf)):
                    rows.append([k, row.get('name'), row.get('color'),
                                 float(row['maxh']) if np.isfinite(row.get('maxh', np.inf)) else None])
            attributes[kind] = rows
            order[kind] = len(backendList)
        return {'format': 'exudyn.geometry', 'version': 1, 'backend': b.name, 'name': self.name, 'source': self.source,
                'fileUnit': self.fileUnit, 'cadSystem': self.cadSystem, 'lengthUnit': b.lengthUnit,
                'brep': b.ToBREP(self.shape),
                'attributes': attributes, 'counts': order, 'parts': self._PartsAsLists()}

    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #modeling: each function returns a new Geometry; the names of the faces and solids are kept by the backend
    def _New(self, shape, where):
        g = Geometry(shape, name=self.name, unit=self.backend.lengthUnit)
        if len(self._entities['solid']) and len(g._entities['solid']) == 0:
            raise ValueError(where + ': the result has no solid')
        if len(g._entities['solid']) and g.Volume() <= 0.:
            raise ValueError(where + ': the result has a volume <= 0; the shapes do not form a valid solid')
        return g

    def _Other(self, other, where):
        if not isinstance(other, Geometry) or other.backend is not self.backend:
            raise TypeError(where + ': both must be Geometry objects of the same backend')
        return other

    def __add__(self, other):
        return self._New(self.backend.Boolean(self.shape, self._Other(other, 'Geometry +').shape, 'fuse'), 'Geometry +')

    def __sub__(self, other):
        return self._New(self.backend.Boolean(self.shape, self._Other(other, 'Geometry -').shape, 'cut'), 'Geometry -')

    def __mul__(self, other):
        return self._New(self.backend.Boolean(self.shape, self._Other(other, 'Geometry *').shape, 'common'),
                         'Geometry *')

    def Move(self, vector):
        """the geometry moved by vector (in meters); a new Geometry"""
        return self._New(self.backend.Move(self.shape, _Vector(vector, 'Geometry.Move', 'vector')), 'Geometry.Move')

    def Rotate(self, point, axis, angle):
        """the geometry rotated about the axis through point by angle in radians (right-hand rule); a new Geometry"""
        return self._New(self.backend.Rotate(self.shape, _Vector(point, 'Geometry.Rotate', 'point'),
                                             _Direction(axis, 'Geometry.Rotate', 'axis'), float(angle)),
                         'Geometry.Rotate')

    def _CheckRounding(self, edges, size, where, what):
        sel = self._CheckSelection(edges, 'edge', where, 'edges')
        if len(sel) == 0:
            raise ValueError(where + ': no edges selected')
        if not size > 0:
            raise ValueError(where + ': the ' + what + ' must be > 0')
        #OCC crashes (ends the process) where the roundings of two selected edges of one face meet or overlap:
        #a size of at least half the distance of two such edges that do not touch; a single rounding too large
        #for its faces raises an error in OCC instead (_RoundedShape), and other edges of the faces do not matter
        #(found by cases of boxes, slots, faceted faces and cylinders, netgen 6.2.2608, #4328)
        selected = set(sel.Ids())
        distances = {}
        for f in sorted({f for e in selected for f in self._edgeFaces[e]}):
            inFace = sorted(e for e in selected if f in self._edgeFaces[e])
            for (k, e) in enumerate(inFace):
                for j in inFace[k + 1:]:
                    if (e, j) not in distances:
                        distances[(e, j)] = self.backend.Distance(self._entities['edge'][e], self._entities['edge'][j])
                    d = distances[(e, j)]
                    if d > 1e-9*self._diagonal and size >= 0.5*d*(1. - 1e-9):
                        raise ValueError(where + ': the ' + what + ' ' + _Fmt(size) + ' does not fit into face ' +
                                         str(f) + ' between its selected edges ' + str(e) + ' and ' + str(j) +
                                         ': it must be smaller than half their distance (' + _Fmt(0.5*d) + ')')
        return sel

    def _RoundedShape(self, function, sel, size, where):
        """the geometry rounded by the backend function (Fillet, Chamfer) at the edges of sel, checked"""
        try:
            shape = function(self.shape, sel.Shapes(), size)
        except RuntimeError as e:
            raise ValueError(where + ': OCC could not make it (' + str(e).strip() + '); the size ' + _Fmt(size) +
                             ' is too large for the faces at the edges') from None
        return self._CheckRounded(self._New(shape, where), where)

    def _CheckRounded(self, result, where):
        """result if its volume is plausible: a fillet or chamfer that OCC could not make gives an invalid solid
        with a volume that differs by more than a half"""
        if len(self._entities['solid']) and abs(result.Volume() - self.Volume()) > 0.5*self.Volume():
            raise ValueError(where + ': OCC gave an invalid solid (its volume ' + _Fmt(result.Volume()) + ' instead of '
                             'about ' + _Fmt(self.Volume()) + '); the size is too large for the faces at the edges')
        return result

    def Fillet(self, edges, radius):
        """the geometry with the edges of the selection rounded with the radius; the new faces are named 'fillet'

        Args:
            edges: a Selection of edges of this geometry
            radius: the radius; it must leave a part of every face at the selected edges

        Returns:
            a new Geometry
        """
        sel = self._CheckRounding(edges, radius, 'Geometry.Fillet', 'radius')
        return self._RoundedShape(self.backend.Fillet, sel, float(radius), 'Geometry.Fillet')

    def Chamfer(self, edges, distance):
        """the geometry with the edges of the selection chamfered by the distance; the new faces are named 'chamfer'

        Args:
            edges: a Selection of edges of this geometry
            distance: the distance; it must leave a part of every face at the selected edges

        Returns:
            a new Geometry
        """
        sel = self._CheckRounding(edges, distance, 'Geometry.Chamfer', 'distance')
        return self._RoundedShape(self.backend.Chamfer, sel, float(distance), 'Geometry.Chamfer')

    def RigidBodyParameters(self, density, color=[0.7, 0.7, 0.7, 1.], faceColors=None, addEdges=True, solids=None,
                            deflection=None, angle=0.15):
        """the arguments of mbs.CreateRigidBody for a rigid body of this geometry with a constant density: the body
        frame at the center of mass, parallel to the frame of the geometry, placed where the geometry is

        Args:
            density: the density in kg/m^3
            color: of the graphics, see GraphicsData
            faceColors: of the graphics, see GraphicsData
            addEdges: of the graphics, see GraphicsData
            solids: a Selection of solids: a body of these only (the parts of an assembly that move together);
                default all
            deflection: of the tessellation, see Tessellate
            angle: of the tessellation, see Tessellate

        Returns:
            dict with 'referencePosition' (the center of mass), 'inertia' (a RigidBodyInertia about the center of
            mass) and 'graphicsDataList' (the surface in the body frame), to be given as mbs.CreateRigidBody(**d,
            ...) together with the other arguments

        Example:
            body = mbs.CreateRigidBody(**geo.RigidBodyParameters(density=7850), gravity=[0,0,-9.81])
        """
        from exudyn.rigidBodyUtilities import RigidBodyInertia
        import exudyn.graphics as graphics
        inertia = self.MassProperties(density, solids=solids)
        com = np.array(inertia.COM())
        bodyInertia = RigidBodyInertia(mass=inertia.mass, inertiaTensor=inertia.InertiaCOM(), com=[0., 0., 0.],
                                       inertiaTensorAtCOM=True)
        faces = None if solids is None else self.Faces(ofSolids=solids)
        gData = graphics.Move(self.GraphicsData(color=color, faceColors=faceColors, addEdges=addEdges, faces=faces,
                                                deflection=deflection, angle=angle), -com, np.eye(3))
        return {'referencePosition': com.tolist(), 'inertia': bodyInertia, 'graphicsDataList': [gData]}

    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #access
    def Shapes(self, kind, ids):
        """the backend shapes of the entities of the kind ('solid', 'face', 'edge') with the ids"""
        return [self._entities[kind][int(i)] for i in ids]

    def EdgeFaces(self, edgeId):
        """the ids of the faces that contain the edge"""
        return list(self._edgeFaces[int(edgeId)])


def _Vector(v, where, argument):
    v = np.array(v, dtype=float)
    if v.shape != (3,):
        raise ValueError(where + ': ' + argument + ' must be a vector of 3 components; got ' + str(v))
    return v

def _Direction(d, where, argument):
    return Geometry._Direction(d, where, argument)

def _Positive(x, where, argument):
    if not float(x) > 0:
        raise ValueError(where + ': ' + argument + ' must be > 0; got ' + str(x))
    return float(x)

def _Named(shape, name):
    """the shape with its solids named, if a name is given"""
    g = Geometry(shape, name=name, unit=_GetBackend('netgen').lengthUnit)
    if name:
        g.Solids().Name(name)
    return g

def Box(pMin, pMax, name=''):
    """a box between the corners pMin and pMax (in meters), as a Geometry

    Args:
        pMin: the corner of the smallest coordinates [x, y, z]
        pMax: the corner of the largest coordinates [x, y, z]
        name: the name of its solid

    Returns:
        a Geometry

    Example:
        import exudyn.geometry as eg
        plate = eg.Box([0, 0, 0], [0.1, 0.04, 0.01]) - eg.Cylinder([0.05, 0.02, 0], [0, 0, 1], 0.005, 0.01)
    """
    pMin, pMax = _Vector(pMin, 'Box', 'pMin'), _Vector(pMax, 'Box', 'pMax')
    if np.any(pMax <= pMin):
        raise ValueError('exudyn.geometry.Box: pMax must be larger than pMin in every coordinate')
    b = _GetBackend()
    return _Named(b.MakeBox(pMin, pMax), name)

def Cylinder(point, axis, radius, height, name=''):
    """a cylinder with the center of its base at point, its axis along axis, as a Geometry"""
    b = _GetBackend()
    return _Named(b.MakeCylinder(_Vector(point, 'Cylinder', 'point'), _Direction(axis, 'Cylinder', 'axis'),
                                 _Positive(radius, 'Cylinder', 'radius'), _Positive(height, 'Cylinder', 'height')), name)

def Sphere(center, radius, name=''):
    """a sphere, as a Geometry"""
    b = _GetBackend()
    return _Named(b.MakeSphere(_Vector(center, 'Sphere', 'center'), _Positive(radius, 'Sphere', 'radius')), name)

def Cone(point, axis, radius1, radius2, height, name=''):
    """a truncated cone with the center of its base (radius1) at point and the top (radius2) at point + height*axis,
    as a Geometry; one of the radii may be 0"""
    r1, r2 = float(radius1), float(radius2)
    if r1 < 0 or r2 < 0 or r1 + r2 == 0. or r1 == r2:
        raise ValueError('exudyn.geometry.Cone: the radii must be >= 0, not both 0 and not equal (use Cylinder)')
    b = _GetBackend()
    return _Named(b.MakeCone(_Vector(point, 'Cone', 'point'), _Direction(axis, 'Cone', 'axis'), r1, r2,
                             _Positive(height, 'Cone', 'height')), name)

def Torus(center, axis, majorRadius, minorRadius, name=''):
    """a torus about the axis through center, as a Geometry; minorRadius < majorRadius"""
    R, r = _Positive(majorRadius, 'Torus', 'majorRadius'), _Positive(minorRadius, 'Torus', 'minorRadius')
    if r >= R:
        raise ValueError('exudyn.geometry.Torus: minorRadius must be smaller than majorRadius')
    b = _GetBackend()
    return _Named(b.MakeTorus(_Vector(center, 'Torus', 'center'), _Direction(axis, 'Torus', 'axis'), R, r), name)

def _PolygonFace(points, holes, origin, normal, xAxis, edgeNames, where):
    """the planar face of a polygon, with the orientation of the polygon and of the holes corrected"""
    def Oriented(pts, what):
        pts = np.array(pts, dtype=float)
        if pts.ndim != 2 or pts.shape[1] != 2 or len(pts) < 3:
            raise ValueError(where + ': ' + what + ' must be a list of at least 3 points [x, y]')
        if cMath.norm(pts[0] - pts[-1]) == 0.:
            pts = pts[:-1] #closed by the function
        area = 0.5*np.sum(pts[:, 0]*np.roll(pts[:, 1], -1) - np.roll(pts[:, 0], -1)*pts[:, 1])
        if area == 0.:
            raise ValueError(where + ': the polygon ' + what + ' has no area')
        return (pts, area > 0)
    pts, ccw = Oriented(points, 'points')
    names = None
    if edgeNames is not None:
        if len(edgeNames) != len(pts):
            raise ValueError(where + ': edgeNames needs one name (or None) per edge of the polygon: ' + str(len(pts)))
        names = list(edgeNames)
    if not ccw: #counter-clockwise, as OCC needs it for a face with a positive area
        pts = pts[::-1]
        if names is not None:
            names = names[::-1][1:] + names[::-1][:1] #the edge i runs from point i to i+1
    holeList = []
    for h in holes:
        hp, hccw = Oriented(h, 'a hole')
        holeList.append(hp if hccw else hp[::-1])
    normal = _Direction(normal, where, 'normal')
    xAxis = _Vector(xAxis, where, 'xAxis')
    xAxis = xAxis - (xAxis @ normal)*normal
    if cMath.norm(xAxis) == 0.:
        raise ValueError(where + ': xAxis must not be parallel to normal')
    b = _GetBackend()
    return b, b.MakePolygonFace(_Vector(origin, where, 'origin'), normal, xAxis/cMath.norm(xAxis), pts, holeList,
                                names)

def ExtrudePolygon(points, height, holes=[], origin=[0, 0, 0], normal=[0, 0, 1], xAxis=[1, 0, 0], edgeNames=None,
                   name=''):
    """a prism: a polygon in a plane, extruded along the normal of the plane, as a Geometry

    Args:
        points: the points [x, y] of the polygon in the plane, in either sense of rotation; closed by the function
        height: the length of the extrusion along normal (> 0)
        holes: a list of polygons of holes inside, in either sense of rotation
        origin: the origin of the plane in 3D
        normal: the normal of the plane, the direction of the extrusion
        xAxis: the direction of x of the plane (made orthogonal to normal); y = normal x xAxis
        edgeNames: a name (or None) per edge of the polygon (edge i from point i to point i+1): the names of the
            side faces of the prism
        name: the name of the solid

    Returns:
        a Geometry

    Example:
        lProfile = eg.ExtrudePolygon([[0,0], [0.1,0], [0.1,0.01], [0.01,0.01], [0.01,0.05], [0,0.05]], height=0.3,
                                     edgeNames=['bottom', None, None, None, None, 'back'])
    """
    b, face = _PolygonFace(points, holes, origin, normal, xAxis, edgeNames, 'ExtrudePolygon')
    n = _Direction(normal, 'ExtrudePolygon', 'normal')
    return _Named(b.Extrude(face, _Positive(height, 'ExtrudePolygon', 'height')*n), name)

def RevolvePolygon(points, angle=2*np.pi, holes=[], origin=[0, 0, 0], normal=[0, 0, 1], xAxis=[1, 0, 0],
                   axisPoint=[0, 0, 0], axis=[0, 1, 0], edgeNames=None, name=''):
    """a solid of revolution: a polygon in a plane, revolved about an axis in this plane, as a Geometry

    Args:
        points: the points [x, y] of the polygon in the plane, in either sense of rotation; on one side of the axis
        angle: the angle of the revolution in radians, up to 2*pi
        holes: a list of polygons of holes inside, as in ExtrudePolygon
        origin: the origin of the plane in 3D
        normal: the normal of the plane
        xAxis: the direction of x of the plane, as in ExtrudePolygon
        axisPoint: a point of the axis in 3D
        axis: the direction of the axis in 3D
        edgeNames: a name (or None) per edge of the polygon, as in ExtrudePolygon
        name: the name of the solid

    Returns:
        a Geometry

    Example:
        #a ring of rectangular cross section about the global y-axis, drawn in the x-y plane
        ring = eg.RevolvePolygon([[0.04,0], [0.05,0], [0.05,0.01], [0.04,0.01]])
    """
    if not 0. < angle <= 2*np.pi + 1e-12:
        raise ValueError('RevolvePolygon: angle must be in (0, 2*pi]')
    b, face = _PolygonFace(points, holes, origin, normal, xAxis, edgeNames, 'RevolvePolygon')
    return _Named(b.Revolve(face, _Vector(axisPoint, 'RevolvePolygon', 'axisPoint'),
                            _Direction(axis, 'RevolvePolygon', 'axis'), min(float(angle), 2*np.pi)), name)

def Assembly(geometries, name='', glue=False):
    """an assembly of geometries built in a script: their solids side by side in one Geometry, each geometry a part
    named by its name (Parts, as of an assembly read from STEP); the solids stay separate, ContactPairs finds where
    they touch; with glue=True the touching faces are shared by the two solids (ContactPairs: 'shared'), so that a
    mesh of the assembly is conforming

    Args:
        geometries: a list of Geometry objects, each the part of its name (an empty name gives 'part<k>')
        name: the name of the assembly
        glue: if True, the touching faces are shared; the geometries must not overlap

    Returns:
        a Geometry with Parts

    Example:
        shaft = eg.Cylinder([0, 0, -0.02], [0, 0, 1], 0.01, 0.08, name='shaft')
        hub = eg.Cylinder([0, 0, 0], [0, 0, 1], 0.03, 0.02, name='hub') - eg.Cylinder([0, 0, 0], [0, 0, 1], 0.01, 0.02)
        asm = eg.Assembly([shaft, hub], name='shaftHub')
        print(asm.DescribePairs(asm.ContactPairs()))
    """
    geometries = list(geometries)
    if not geometries or not all(isinstance(g, Geometry) for g in geometries):
        raise TypeError('Assembly: geometries must be a non-empty list of Geometry objects')
    b = geometries[0].backend
    if any(g.backend is not b for g in geometries):
        raise TypeError('Assembly: the geometries must be of the same backend')
    shapes = [g.shape for g in geometries]
    asm = Geometry(b.Glue(shapes) if glue else b.Compound(shapes), name=name, unit=b.lengthUnit)
    #the solids of each part: by volume and center, as Glue makes new solids
    t = asm._table['solid']
    used = set()
    parts = []
    for (k, g) in enumerate(geometries):
        partName = g.name or 'part' + str(k)
        solids = []
        for s in range(len(g._entities['solid'])):
            (v, c) = (g._table['solid']['size'][s], g._table['solid']['center'][s])
            match = [i for i in range(len(asm._entities['solid'])) if i not in used and
                     abs(t['size'][i] - v) <= 1e-6*abs(v) and cMath.norm(t['center'][i] - c) <= 1e-6*asm._diagonal]
            if not match:
                raise ValueError("Assembly: a solid of '" + partName + "' is not a solid of the assembly; with glue=True "
                                 'the geometries must touch, not overlap')
            used.add(match[0])
            solids.append(match[0])
        parts.append({'name': partName, 'instance': partName, 'solids': solids})
    asm._SetParts(parts)
    return asm

def FromDict(d):
    """the Geometry of a dict written by Geometry.ToDict, with the same names, colors, mesh sizes and ids

    Args:
        d: the dict of ToDict

    Returns:
        a Geometry
    """
    if not isinstance(d, dict) or d.get('format') != 'exudyn.geometry':
        raise ValueError("exudyn.geometry.FromDict: not a dict of Geometry.ToDict (its 'format' must be "
                         "'exudyn.geometry')")
    b = _GetBackend(d.get('backend', 'netgen'))
    shape = b.Scale(b.FromBREP(d['brep']), d.get('lengthUnit', 1.)/b.lengthUnit)
    for kind in _kinds:
        entities = b.Entities(shape, kind)
        if len(entities) != d['counts'][kind]:
            raise ValueError('exudyn.geometry.FromDict: the BREP text has ' + str(len(entities)) + ' ' + _kinds[kind][1]
                             + ' instead of ' + str(d['counts'][kind]))
        for (k, name, color, maxh) in d['attributes'][kind]:
            if name is not None:
                b.SetAttribute(entities[k], 'name', name)
            if color is not None:
                b.SetAttribute(entities[k], 'color', color)
            if maxh is not None:
                b.SetAttribute(entities[k], 'maxh', maxh)
    geo = Geometry(shape, name=d.get('name', ''), source=d.get('source', ''), fileUnit=d.get('fileUnit', 1.),
                   unit=b.lengthUnit)
    geo.cadSystem = d.get('cadSystem', '')
    geo._SetParts(d.get('parts', [])) #the ids of the solids are the same as in the geometry of ToDict
    return geo


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class Selection:
    """a list of entities of one kind (solids, faces or edges) of a Geometry, the result of a query; it names and
    colors them, checks their count and gives their axes, centers and sizes; set operations | & - combine
    selections of the same geometry and kind

    Args:
        geometry: the Geometry of the entities
        kind: 'solid', 'face' or 'edge'
        ids: the ids of the entities

    Example:
        bores = geo.Faces(surfaceType='cylinder', radius=0.006).Expect(2)
        bores.Sorted('x')[0].Name('boreLeft')
        point, direction = geo.Faces(name='boreLeft').Axis()
    """

    def __init__(self, geometry, kind, ids):
        self.geometry = geometry
        self.kind = kind
        self._ids = [int(i) for i in ids]

    def Ids(self):
        """the ids of the entities, in the order of the selection"""
        return list(self._ids)

    def __len__(self):
        return len(self._ids)

    def __iter__(self):
        for i in self._ids:
            yield Selection(self.geometry, self.kind, [i])

    def __getitem__(self, index):
        if isinstance(index, slice):
            return Selection(self.geometry, self.kind, self._ids[index])
        return Selection(self.geometry, self.kind, [self._ids[index]])

    def _Other(self, other, operation):
        if not isinstance(other, Selection) or other.geometry is not self.geometry or other.kind != self.kind:
            raise TypeError('Selection ' + operation + ': both must be selections of ' + _kinds[self.kind][1] +
                            ' of the same geometry')
        return other

    def __or__(self, other):
        o = self._Other(other, '|')
        return Selection(self.geometry, self.kind, sorted(set(self._ids) | set(o._ids)))

    def __and__(self, other):
        o = self._Other(other, '&')
        return Selection(self.geometry, self.kind, sorted(set(self._ids) & set(o._ids)))

    def __sub__(self, other):
        o = self._Other(other, '-')
        return Selection(self.geometry, self.kind, [i for i in self._ids if i not in set(o._ids)])

    def _Column(self, column):
        return self.geometry._table[self.kind][column]

    def Describe(self):
        """a text with one line per entity: id, name and the text of its type, parameters and size"""
        g = self.geometry
        names = self._Column('name')
        return '\n'.join(_kinds[self.kind][0] + ' ' + str(i) + (" '" + names[i] + "'" if names[i] else '') + ': ' +
                         g._EntityText(self.kind, i) for i in self._ids)

    def Query(self, variable='geo'):
        """the expression of a script that selects exactly these entities again, with Expect: by the name of an
        entity that no other entity has, otherwise by its type, normal or radius and the point near its center; for
        the lines that the GeometryViewer prints and for scripts written by AI tools

        Args:
            variable: the name of the Geometry in the script

        Returns:
            a text like "geo.Faces(surfaceType='cylinder', radius=0.006, near=[0.02, 0.02, 0.005]).Expect(1)"; for
            several entities the queries of the single ones joined by |; with ofSolids where two faces of the same
            type have the same center, by the id ("geo.Faces()[12]") where nothing else separates them
        """
        if len(self._ids) != 1:
            return ' | '.join(s.Query(variable) for s in self) if self._ids else ''
        return _QueryText(self.QueryArgs(), variable)

    def QueryArgs(self):
        """the query of one entity as data, which Geometry.Select runs again: a dict with 'kind' ('solid', 'face',
        'edge') and the arguments of Solids, Faces or Edges ('ofSolids' as such a dict), or with 'id' where nothing
        else separates the entity; the form of the queries in a JSON file, as a text needs eval

        Returns:
            e.g. {'kind': 'face', 'surfaceType': 'cylinder', 'radius': 0.006, 'near': [0.02, 0.02, 0.005]}
        """
        if len(self._ids) != 1:
            raise ValueError('Selection.QueryArgs: the selection must have one entity; it has ' + str(len(self._ids)))
        g = self.geometry
        i = self._ids[0]
        t = g._table[self.kind]
        method = {'solid': 'Solids', 'face': 'Faces', 'edge': 'Edges'}[self.kind]
        name = t['name'][i]
        if name and not any(c in name for c in '*?[') and t['name'].count(name) == 1:
            return {'kind': self.kind, 'name': name}
        def Num(x, digits):
            return float(('%.' + str(digits) + 'g') % x) + 0. if abs(x) > 1e-12*g._diagonal else 0.
        #the solid of a face, for two faces of the same type and center in different solids (a cone in a cup)
        solids = g._FaceSolids()[i] if self.kind == 'face' else []
        ofSolids = [None] + ([Selection(g, 'solid', solids[:1])] if len(solids) == 1 else [])
        for (digits, solid) in [(d, s) for s in ofSolids for d in (6, 10, 17)]:
            for detailed in (True, False):
                kwargs = {}
                if self.kind != 'solid' and t['type'][i]:
                    kwargs['surfaceType' if self.kind == 'face' else 'curveType'] = t['type'][i]
                if detailed and self.kind == 'face' and np.all(np.isfinite(t['normal'][i])):
                    kwargs['normal'] = [Num(x, digits) for x in t['normal'][i]]
                if detailed and self.kind != 'solid' and np.isfinite(t['radius'][i]):
                    kwargs['radius'] = Num(t['radius'][i], digits)
                kwargs['near'] = [Num(x, digits) for x in t['center'][i]]
                if solid is not None:
                    kwargs['ofSolids'] = solid
                if getattr(g, method)(**kwargs).Ids() == [i]:
                    if solid is not None:
                        kwargs['ofSolids'] = solid.QueryArgs()
                    return dict({'kind': self.kind}, **kwargs)
        return {'kind': self.kind, 'id': i} #two entities of the same type and center: by the id

    def Faces(self):
        """the faces of the solids of this selection, as a Selection (a selection of faces gives itself)"""
        if self.kind == 'face':
            return self
        g = self.geometry
        if self.kind == 'solid':
            ids = set(self._ids)
            return Selection(g, 'face', [f for (f, solids) in enumerate(g._FaceSolids()) if ids.intersection(solids)])
        return Selection(g, 'face', sorted({f for j in self._ids for f in g._edgeFaces[j]}))

    def Solids(self):
        """the solids that contain the faces (or edges) of this selection, as a Selection (a selection of solids gives
        itself)"""
        if self.kind == 'solid':
            return self
        g = self.geometry
        faces = self._ids if self.kind == 'face' else sorted({f for j in self._ids for f in g._edgeFaces[j]})
        fs = g._FaceSolids()
        return Selection(g, 'solid', sorted({s for f in faces for s in fs[f]}))

    def __repr__(self):
        return ('Selection of ' + str(len(self._ids)) + ' ' + _kinds[self.kind][1] +
                (':\n' + self.Describe() if self._ids else ''))

    def Expect(self, count):
        """the selection itself if it has count entities, otherwise a ValueError that lists the entities found; use
        it after every query in a script, so that a changed geometry stops the script at the query

        Args:
            count: the expected number, or a range [min, max]

        Returns:
            the selection
        """
        n = len(self._ids)
        ok = (n == count) if np.ndim(count) == 0 else (count[0] <= n <= count[1])
        if not ok:
            raise ValueError('Selection.Expect: expected ' + str(count) + ' ' + _kinds[self.kind][1] + ', found ' +
                             str(n) + (':\n' + self.Describe() if n else '; the geometry has ' +
                                       str(len(self.geometry._entities[self.kind])) + ' ' + _kinds[self.kind][1]))
        return self

    def Sorted(self, key='x'):
        """the selection sorted by 'x', 'y', 'z' of the centers, 'size' or 'name'; '-x' etc. for descending"""
        descending = key.startswith('-')
        k = key[1:] if descending else key
        if k in ('x', 'y', 'z'):
            values = [self._Column('center')[i, 'xyz'.index(k)] for i in self._ids]
        elif k == 'size':
            values = [self._Column('size')[i] for i in self._ids]
        elif k == 'name':
            values = [self._Column('name')[i] or '' for i in self._ids]
        else:
            raise ValueError("Selection.Sorted: key must be 'x', 'y', 'z', 'size' or 'name' (with '-' for "
                             "descending); got '" + str(key) + "'")
        order = sorted(range(len(self._ids)), key=lambda j: values[j], reverse=descending)
        return Selection(self.geometry, self.kind, [self._ids[j] for j in order])

    def Name(self, name):
        """give all entities of the selection the name (the same name for all, like a boundary name); it is kept by
        SaveSTEP and becomes the name of a node and a surface set of a mesh; returns the selection"""
        if not isinstance(name, str) or not name:
            raise ValueError('Selection.Name: the name must be a non-empty string')
        self._Set('name', name)
        return self

    def Color(self, color):
        """give all entities of the selection a color [r, g, b] or [r, g, b, a] (0..1); returns the selection"""
        color = [float(c) for c in color]
        if len(color) not in (3, 4):
            raise ValueError('Selection.Color: the color must have 3 or 4 components (RGB or RGBA, 0..1)')
        self._Set('color', color if len(color) == 4 else color + [1.])
        return self

    def MeshSize(self, maxMeshSize):
        """the largest size of the mesh elements on the entities (for the mesh generator); returns the selection"""
        if not maxMeshSize > 0:
            raise ValueError('Selection.MeshSize: maxMeshSize must be > 0')
        self._Set('maxh', float(maxMeshSize))
        return self

    def _Set(self, attribute, value):
        g = self.geometry
        for i in self._ids:
            g.backend.SetAttribute(g._entities[self.kind][i], attribute, value)
            if attribute == 'maxh':
                g._table[self.kind]['maxh'][i] = value
            else:
                g._table[self.kind][attribute][i] = value

    def Names(self):
        """the names of the entities (None for unnamed ones)"""
        return [self._Column('name')[i] for i in self._ids]

    def Types(self):
        """the surface or curve types of the entities"""
        return [self._Column('type')[i] for i in self._ids]

    def Sizes(self):
        """the volumes, areas or lengths of the entities, as a numpy array"""
        return self._Column('size')[self._ids].copy()

    def Size(self):
        """the total volume, area or length of the entities"""
        return float(np.sum(self.Sizes()))

    def Center(self):
        """the center of the entities, their centers weighted by their sizes (for one face: its area center)"""
        if not self._ids:
            raise ValueError('Selection.Center: the selection is empty')
        w = self.Sizes()
        c = self._Column('center')[self._ids]
        if np.sum(np.abs(w)) == 0.:
            return np.mean(c, axis=0)
        return (w @ c)/np.sum(w)

    def _Single(self, column, what):
        values = self._Column(column)[self._ids]
        if not self._ids:
            raise ValueError('Selection.' + what + ': the selection is empty')
        valid = np.all(np.isfinite(values.reshape(len(self._ids), -1)), axis=1)
        if not np.all(valid):
            raise ValueError('Selection.' + what + ': not defined for ' + ', '.join(
                _kinds[self.kind][0] + ' ' + str(self._ids[j]) + ' (' + str(self._Column('type')[self._ids[j]]) + ')'
                for j in range(len(self._ids)) if not valid[j]))
        return values

    def Normal(self):
        """the outward normal of the planar faces; all faces of the selection must be planes with the same normal"""
        n = self._Single('normal', 'Normal')
        if np.max(np.abs(n - n[0])) > 1e-9:
            raise ValueError('Selection.Normal: the planes have different normals:\n' + self.Describe())
        return n[0].copy()

    def Radius(self):
        """the radius of the cylinders, spheres, circles (the reference radius of cones); all equal"""
        r = self._Single('radius', 'Radius')
        if np.max(np.abs(r - r[0])) > 1e-9*self.geometry._diagonal:
            raise ValueError('Selection.Radius: the radii differ:\n' + self.Describe())
        return float(r[0])

    def Axis(self):
        """(point, direction) of the common axis of the cylinders, cones, spheres, tori or circles of the selection,
        or the direction of lines; the point is the one on the axis closest to the center of the selection

        Returns:
            (point, direction) as numpy arrays; direction normalized
        """
        d = self._Single('axis', 'Axis')
        p = self._Column('axisPoint')[self._ids]
        d0 = d[0]
        tol = 1e-9*self.geometry._diagonal
        for (pj, dj) in zip(p, d):
            off = (pj - p[0]) - ((pj - p[0]) @ d0)*d0 if np.all(np.isfinite(pj)) else np.zeros(3)
            if abs(abs(dj @ d0) - 1.) > 1e-9 or cMath.norm(off) > tol:
                raise ValueError('Selection.Axis: the entities have different axes:\n' + self.Describe())
        if not np.all(np.isfinite(p[0])):
            return (self.Center(), d0.copy())
        c = self.Center()
        return (p[0] + ((c - p[0]) @ d0)*d0, d0.copy())

    def Shapes(self):
        """the backend shapes of the entities (netgen.occ faces, ...), for functions of the backend"""
        return self.geometry.Shapes(self.kind, self._ids)


def _QueryText(args, variable):
    """the expression of a script of a query given as data by Selection.QueryArgs"""
    method = {'solid': 'Solids', 'face': 'Faces', 'edge': 'Edges'}[args['kind']]
    if 'id' in args:
        return variable + '.' + method + '()[' + str(args['id']) + ']'
    def Value(k, v):
        if k == 'ofSolids':
            return _QueryText(v, variable)
        if isinstance(v, str):
            return repr(v)
        return '[' + ', '.join(repr(x) for x in v) + ']' if np.ndim(v) else repr(v)
    return (variable + '.' + method + '(' + ', '.join(k + '=' + Value(k, v) for (k, v) in args.items() if k != 'kind') +
            ').Expect(1)')


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#import
_stepString = r"'((?:[^']|'')*)'"
_stepStringOrNone = r"(?:'((?:[^']|'')*)'|\$)"

def _StepString(text):
    """the text of a STEP string: '' to ', the encodings \\X2\\...\\X0\\ (UTF-16), \\X4\\...\\X0\\ (UTF-32),
    \\X\\hh (ISO 8859-1) and \\S\\c (c + 128)"""
    if text is None:
        return ''
    text = text.replace("''", "'")
    def Wide(m, width):
        h = m.group(1)
        return ''.join(chr(int(h[i:i+width], 16)) for i in range(0, len(h) - width + 1, width))
    text = re.sub(r'\\X2\\([0-9A-Fa-f]*)\\X0\\', lambda m: Wide(m, 4), text)
    text = re.sub(r'\\X4\\([0-9A-Fa-f]*)\\X0\\', lambda m: Wide(m, 8), text)
    text = re.sub(r'\\X\\([0-9A-Fa-f]{2})', lambda m: chr(int(m.group(1), 16)), text)
    text = re.sub(r'\\S\\(.)', lambda m: chr(ord(m.group(1)) + 128), text)
    return text.replace('\\\\', '\\').strip()

def _StepFileInfo(fileName):
    """what a STEP file says about itself and its products, read from its text: 'system' (the originating system
    of FILE_NAME), 'instances' (the id of each NEXT_ASSEMBLY_USAGE_OCCURRENCE -> (its name, the name of the product
    it places)) and 'tessellatedOnly' (only triangulated faces, no B-rep faces)"""
    with open(fileName, 'rb') as f:
        text = f.read().decode('latin-1')
    info = {'system': '', 'instances': {}, 'tessellatedOnly': False}
    s, sn = _stepString, _stepStringOrNone
    m = re.search(r'FILE_NAME\s*\((?:\s*/\*.*?\*/)?\s*' + sn + r'\s*,(?:\s*/\*.*?\*/)?\s*' + sn +
                  r'\s*,(?:\s*/\*.*?\*/)?\s*\((.*?)\)\s*,(?:\s*/\*.*?\*/)?\s*\((.*?)\)\s*,(?:\s*/\*.*?\*/)?\s*' + sn +
                  r'\s*,(?:\s*/\*.*?\*/)?\s*' + sn, text[:20000], re.S)
    if m is not None:
        system, preprocessor = _StepString(m.group(6)), _StepString(m.group(5))
        info['system'] = system if system and system.lower() not in ('unspecified', 'unknown') else preprocessor
    products = {k: _StepString(n) or _StepString(i) for (k, i, n) in
                re.findall(r'#(\d+)\s*=\s*PRODUCT\s*\(\s*' + sn + r'\s*,\s*' + sn, text)}
    formations = {k: p for (k, _, _, p) in
                  re.findall(r'#(\d+)\s*=\s*PRODUCT_DEFINITION_FORMATION\w*\s*\(\s*' + sn + r'\s*,\s*' + sn +
                             r'\s*,\s*#(\d+)', text)}
    definitions = {k: fo for (k, _, _, fo) in
                   re.findall(r'#(\d+)\s*=\s*PRODUCT_DEFINITION\s*\(\s*' + sn + r'\s*,\s*' + sn + r'\s*,\s*#(\d+)',
                              text)}
    for (instanceId, instanceName, _, related) in re.findall(
            r'NEXT_ASSEMBLY_USAGE_OCCURRENCE\s*\(\s*' + s + r'\s*,\s*' + sn + r'\s*,\s*' + sn +
            r'\s*,\s*#\d+\s*,\s*#(\d+)', text):
        product = products.get(formations.get(definitions.get(related, ''), ''), '')
        info['instances'][_StepString(instanceId)] = (_StepString(instanceName), product)
    if re.search(r'=\s*(?:COMPLEX_)?TRIANGULATED_FACE\s*\(|=\s*TESSELLATED_(?:SOLID|SHELL)\s*\(', text) and \
       not re.search(r'=\s*(?:ADVANCED_FACE|FACE_SURFACE)\s*\(', text):
        info['tessellatedOnly'] = True
    return info

def _Import(fileName, fileType, unit, name, where):
    backend = _GetBackend('netgen')
    info = None
    if fileType == 'step' and os.path.isfile(fileName):
        info = _StepFileInfo(fileName)
        if info['tessellatedOnly']:
            #OCC crashes the process on some of them (netgenOCC.md)
            raise ValueError(where + ": the file '" + str(fileName) + "' has triangulated faces only and no exact "
                             'geometry (B-rep); export it from the CAD system with exact geometry')
    shape, fileUnit, parts = backend.ReadFile(fileName, fileType)
    if fileUnit is None:
        if unit is None or not unit > 0:
            raise ValueError(where + ': a BREP file has no unit; give unit, the length of its unit in meters')
        fileUnit = float(unit)
    elif unit is not None:
        raise ValueError(where + ': the unit of a ' + fileType.upper() + ' file is read from the file; do not give unit')
    readSolids = len(backend.Entities(shape, 'solid'))
    shape = backend.Scale(shape, fileUnit/backend.lengthUnit)
    solids = backend.Entities(shape, 'solid')
    if len(solids) != readSolids:
        parts = [] #the scaling changed the solids; the parts cannot be mapped
    instances = info['instances'] if info is not None else {}
    count = {}
    for p in parts:
        (instance, product) = instances.get(p['name'], ('', ''))
        if product:
            p['name'] = product
        p['path'] = [instances.get(a, ('', ''))[1] or a for a in p['path']]
        if not p['name']:
            #an unnamed leaf is the shape of the product above it
            p['name'] = p['path'].pop() if p['path'] else os.path.splitext(os.path.basename(fileName))[0]
        #the instances without a name of their own (SolidWorks writes NAUO1, ... as ids) are counted per product,
        #as CAD systems show them
        count[p['name']] = count.get(p['name'], 0) + 1
        p['instance'] = instance or p['name'] + '-' + str(count[p['name']])
        p['position'] = np.array(p['position'], dtype=float)*fileUnit
        p['solids'] = [solids[k] for k in p['solids']]
        #the unnamed solids of a part get its name, so that Solids(name=...) finds them
        for s in p['solids']:
            if not backend.EntityRow(s, 'solid', attributesOnly=True).get('name'):
                backend.SetAttribute(s, 'name', p['name'])
    geo = Geometry(shape, name=name or os.path.basename(fileName), source=str(fileName), fileUnit=fileUnit,
                   unit=backend.lengthUnit)
    geo.cadSystem = info['system'] if info is not None else ''
    geo._SetParts(parts)
    return geo

def ImportSTEP(fileName, name=''):
    """read a STEP file (AP203, AP214, AP242; extension .step or .stp in any case) into a Geometry in meters, with
    the names and colors of its solids and faces; the unit of the file is read and converted

    Args:
        fileName: the file name incl. path
        name: the name of the geometry in its texts; default: the file name

    Returns:
        a Geometry

    Example:
        import exudyn.geometry as eg
        geo = eg.ImportSTEP('bracket.step')
        print(geo.Describe())
    """
    return _Import(fileName, 'step', None, name, 'exudyn.geometry.ImportSTEP')

def ImportIGES(fileName, name=''):
    """read an IGES file (extension .iges or .igs) into a Geometry in meters; IGES has no names of faces, and STEP
    is preferred where the CAD system writes it

    Args:
        fileName: the file name incl. path
        name: the name of the geometry in its texts; default: the file name

    Returns:
        a Geometry
    """
    return _Import(fileName, 'iges', None, name, 'exudyn.geometry.ImportIGES')

def ImportBREP(fileName, unit, name=''):
    """read a BREP file of OpenCASCADE into a Geometry in meters; BREP has neither names nor a unit

    Args:
        fileName: the file name incl. path (extension .brep)
        unit: the length of the unit of the file in meters: 1 for meters, 0.001 for millimeters
        name: the name of the geometry in its texts; default: the file name

    Returns:
        a Geometry
    """
    return _Import(fileName, 'brep', unit, name, 'exudyn.geometry.ImportBREP')
