#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The mesh of the solids of an exudyn.geometry Geometry (the mixin _GeometryMeshMixin of FEMmodel): the
#           tetrahedra of netgen, the named faces of the geometry as node and surface sets, the solids as element
#           sets, the type, axis and radius of the named faces in metaData['geometry'].
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-20
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import fnmatch
import exudyn as exu
import numpy as np
from .mesh import _solidElementFaces, _solidElementEdges, _FaceCorners, _SplitTriangles6

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = []

def _Plain(x):
    """a value of the entity table as a plain Python value (lists of floats), None for nan"""
    a = np.asarray(x, dtype=float)
    if np.any(np.isnan(a)):
        return None
    return float(a) if a.ndim == 0 else a.tolist()

def _StraightenedTet10(positions, elements, tolerance=1e-6):
    """the Tet10 elements checked by their scaled Jacobians at the corners and the centroid (exudyn.cFEM.MeshJacobians,
    as FEMmodel.CheckMesh): the mid nodes of the inverted and degenerate elements are put on the midpoints of their
    straight edges, and the elements of the moved mid nodes are checked again, until all are valid or all mid nodes of
    the invalid ones are straight; returns (positions, the elements straightened, the elements still invalid)"""
    from exudyn.cFEM import MeshJacobians
    positions = np.array(positions, dtype=float) #a copy
    edges = np.array(_solidElementEdges['Tet4']) #the edges of the mid nodes 4..9
    def Invalid(rows):
        return rows[np.min(MeshJacobians(positions, elements[rows])[1], axis=1) <= tolerance]
    invalid = Invalid(np.arange(len(elements)))
    straightened = set()
    while len(invalid):
        e = elements[invalid]
        mids = e[:, 4:].ravel()
        midpoints = 0.5*(positions[e[:, edges[:, 0]].ravel()] + positions[e[:, edges[:, 1]].ravel()])
        moved = np.any(midpoints != positions[mids], axis=1)
        if not np.any(moved): #straight elements with inverted or degenerate corners
            break
        positions[mids[moved]] = midpoints[moved]
        straightened.update(invalid.tolist())
        #a mid node is shared by the elements of its edge: those are checked again
        invalid = Invalid(np.nonzero(np.isin(elements[:, 4:], mids[moved]).any(axis=1))[0])
    return (positions, np.array(sorted(straightened), dtype=int), invalid)


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class _GeometryMeshMixin:
    """the mesh of a geometry of exudyn.geometry; a part of FEMmodel, which holds the data"""

    def MeshFromGeometry(self, geometry, solids=None, maxMeshSize=None, order=2, faceNames=None, localMaxMeshSize=None,
                         mesher='netgen', verbose=False):
        """the tetrahedral mesh of the solids of a Geometry of exudyn.geometry, by netgen (without NGsolve), in meters:
        the nodes, the elements (Tet4 for order 1, Tet10 for order 2, the mid nodes on the exact surface; a Tet10
        inverted or degenerate at a corner or its centroid by its mid nodes on a curved surface, as in a thin layer at
        the shoulder of a shaft, gets straight edges, with a warning naming the solids), the surface
        (for drawing and the node weights), and for every named face a node set (with the weights of
        GetNodeWeightsFromSurfaceAreas) and a surface set ([element, face] rows) of that name - faces of one name in
        one set -, for every solid an element set named as the solid (the name of the solid, of its part, or 'solid'
        and its id); metaData['geometry'] holds the name, source and unit of the geometry, the ids of the solids
        meshed and per named face its ids, surface type, area, center, normal (planes), axis, axisPoint and radius
        (cylinders, cones, spheres, tori), exact from the geometry; the existing nodes, elements, sets, matrices and
        modes are replaced; the matrices follow by ComputeMassAndStiffnessMatrices(material)

        Args:
            geometry: a Geometry of exudyn.geometry
            solids: None for all solids of the geometry, or a Selection of its solids; solids that touch are meshed
                separately, their meshes are not joined
            maxMeshSize: the largest element size in meters; None: a tenth of the diagonal of the box of the solids;
                the mesh sizes of the faces (Selection.MeshSize) and localMaxMeshSize make it smaller there
            order: 1 for Tet4, 2 for Tet10; a Tet10 mesh that stays inverted with straight edges raises a ValueError
                naming the solids
            faceNames: None, or a dict {face id: name} that names faces for the sets beyond (or instead of) their
                names in the geometry, e.g. the names of a ModelDescription
            localMaxMeshSize: None, or a dict {name pattern: mesh size} (wildcards * and ?) of the mesh size at the named
                faces
            mesher: 'netgen' (the backend of the geometry)
            verbose: if True, the numbers of nodes, elements and sets are printed

        Returns:
            the node positions as a numpy array, one row per node

        Example:
            import exudyn.geometry as eg
            from exudyn.FEM import FEMmodel
            geo = eg.Box([0, -0.01, -0.01], [0.2, 0.01, 0.01], name='beam')
            geo.Faces(normal=[-1, 0, 0]).Expect(1).Name('clamped')
            fem = FEMmodel()
            fem.MeshFromGeometry(geo, maxMeshSize=0.005, order=2)
            fem.ComputeMassAndStiffnessMatrices(MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3))
            interface = fem.GetInterface('clamped') #the nodes and weights of the node set
        """
        where = 'FEMmodel.MeshFromGeometry'
        from exudyn.geometry.geometryCore import Geometry, Selection
        if not isinstance(geometry, Geometry):
            raise TypeError(where + ': geometry must be a Geometry of exudyn.geometry')
        if mesher != 'netgen':
            raise ValueError(where + ": mesher must be 'netgen'; got " + repr(mesher))
        if order not in (1, 2):
            raise ValueError(where + ': order must be 1 or 2; got ' + str(order))
        if solids is None:
            solidIds = list(range(len(geometry._entities['solid'])))
        else:
            if not isinstance(solids, Selection) or solids.geometry is not geometry or solids.kind != 'solid':
                raise ValueError(where + ': solids must be a Selection of solids of the geometry')
            solidIds = solids.Ids()
        if len(solidIds) == 0:
            raise ValueError(where + ': no solid to mesh')
        meshed = Selection(geometry, 'solid', solidIds)
        faceIds = geometry.Faces(ofSolids=meshed).Ids()
        table = geometry._table['face']
        names = {i: table['name'][i] for i in faceIds if table['name'][i]}
        for (i, name) in (faceNames or {}).items():
            if int(i) in faceIds and name:
                names[int(i)] = str(name)
        if maxMeshSize is None:
            box = np.array([geometry._table['solid']['box'][s] for s in solidIds])
            maxMeshSize = 0.1*float(exu.cMath.norm(np.max(box[:, 1], axis=0) - np.min(box[:, 0], axis=0)))
        if not float(maxMeshSize) > 0:
            raise ValueError(where + ': maxMeshSize must be > 0; got ' + str(maxMeshSize))
        faceSizes = {}
        for (pattern, h) in (localMaxMeshSize or {}).items():
            if not float(h) > 0:
                raise ValueError(where + ': the sizes of localMaxMeshSize must be > 0; got ' + str(h))
            matched = [i for (i, name) in names.items() if fnmatch.fnmatchcase(name, pattern)]
            if not matched:
                raise ValueError(where + ": no named face matches '" + str(pattern) + "' of localMaxMeshSize; the names are "
                                 + ', '.join(sorted(set(names.values())))[:300])
            for i in matched:
                faceSizes[faceIds.index(i)] = min(float(h), faceSizes.get(faceIds.index(i), np.inf))

        faces = [geometry._entities['face'][i] for i in faceIds]
        m = geometry.backend.MeshSolids([geometry._entities['solid'][s] for s in solidIds], faces, float(maxMeshSize), order,
                                        faceSizes)
        elementType = 'Tet4' if order == 1 else 'Tet10'
        if order == 2: #the mid nodes on the curved surface may invert an element of a thin layer, e.g. at a shoulder
            (m['points'], straightened, invalid) = _StraightenedTet10(m['points'], m['elements'])
            def SolidsOf(rows):
                return ', '.join("'" + (geometry._SolidName(solidIds[k]) or 'solid' + str(solidIds[k])) + "'"
                                 for k in np.unique(m['elementSolids'][rows]))
            if len(invalid):
                raise ValueError(where + ': ' + str(len(invalid)) + ' Tet10 elements of the mesh of ' + SolidsOf(invalid)
                                 + ' are inverted or degenerate also with straight edges; make maxMeshSize smaller, refine '
                                 'the thin regions with localMaxMeshSize, or use order=1')
            if len(straightened):
                exu.diagnostics.Warn('FEM.meshElementsStraightened', where + ': ' + str(len(straightened)) + ' of '
                                     + str(len(m['elements'])) + ' Tet10 elements of ' + SolidsOf(straightened)
                                     + ' inverted by their mid nodes on the curved surface; their edges made straight')
        self.nodes = {'Position': m['points']}
        self.elements = [{'Name': geometry.name or 'geometry', elementType: m['elements']}]
        self.massMatrix = None #clears the modes
        self.stiffnessMatrix = None
        (self.nodeSets, self.elementSets, self.surfaceSets) = ([], [], [])
        (self.interfaces, self.ties) = ([], [])
        self.metaData['materials'] = []
        self._ngsolve = None
        #the surface: the 3-node triangles, for order 2 the 6-node triangles and their split into four for drawing
        triangles = m['triangles']
        if order == 1:
            self.surface = [{'Name': 'meshSurface', 'Trigs': triangles}]
        else:
            self.surface = [{'Name': 'meshSurface', 'Trigs': _SplitTriangles6(triangles), 'Trigs6': triangles}]

        #the element sets of the solids
        used = set()
        for (k, s) in enumerate(solidIds):
            name = geometry._SolidName(s) or 'solid' + str(s)
            (base, j) = (name, 1)
            while name in used:
                j += 1
                name = base + '-' + str(j)
            used.add(name)
            self.AddElementSet(name, np.nonzero(m['elementSolids'] == k)[0])
        #the node and surface sets of the named faces
        faceOf = {} #sorted corner nodes -> (element, face)
        for (e, element) in enumerate(m['elements']):
            for (face, corners) in enumerate([_FaceCorners(f) for f in _solidElementFaces[elementType]]):
                faceOf[tuple(sorted(element[corners]))] = (e, face)
        entities = {}
        for name in sorted(set(names.values())):
            ids = sorted(i for (i, n) in names.items() if n == name)
            local = [faceIds.index(i) for i in ids]
            rows = triangles[np.isin(m['triangleFaces'], local)]
            if len(rows) == 0:
                raise ValueError(where + ": the face '" + name + "' has no surface elements in the mesh")
            faces = []
            for row in rows:
                key = tuple(sorted(row[:3]))
                if key not in faceOf:
                    raise ValueError(where + ": a surface element of the face '" + name + "' is no face of a tetrahedron")
                faces.append(faceOf[key])
            nodes = np.unique(rows.ravel())
            self.AddNodeSet(name, nodes, weights=self.GetNodeWeightsFromSurfaceAreas(nodes))
            self.AddSurfaceSet(name, faces)
            entity = {'kind': 'face', 'ids': ids, 'area': float(sum(table['size'][i] for i in ids))}
            if len(ids) == 1:
                i = ids[0]
                entity.update({'surfaceType': table['type'][i], 'center': _Plain(table['center'][i])})
                for column in ('normal', 'axis', 'axisPoint', 'radius', 'radius2'):
                    value = _Plain(table[column][i])
                    if value is not None:
                        entity[column] = value
            entities[name] = entity
        self.metaData['source'] = 'netgen'
        self.metaData['units'] = 'SI'
        self.metaData['geometry'] = {'name': geometry.name, 'source': geometry.source, 'unit': geometry.fileUnit,
                                     'solids': [int(s) for s in solidIds], 'entities': entities}
        if verbose:
            exu.Print(where + ':', len(m['points']), 'nodes,', len(m['elements']), elementType, 'elements; element sets',
                      [entry['Name'] for entry in self.elementSets], '; node and surface sets', list(entities))
        return self.nodes['Position']
