#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The backend of exudyn.geometry on netgen.occ (OpenCASCADE in the pip package netgen-mesher): reading and
#           writing STEP, IGES and BREP, the entity rows with the surface and curve types, the mass properties.
#           The surface and curve types are read from the DumpJson text of OCC (str(face)), their parameters from
#           evaluations of the located surfaces and curves. The shapes are kept in millimeters, for which the
#           absolute tolerances of OCC and netgen are made; the functions take and give meters.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-19
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import os
import re
import shutil
import tempfile
import numpy as np
import exudyn.cMath as cMath #the math functions of the C++ code, the same bits on every platform

from exudyn.geometry.geometryCore import GeometryBackend

try:
    import netgen.occ as occ
except ImportError:
    raise ImportError('exudyn.geometry needs netgen.occ, which is not installed: pip install netgen-mesher') from None

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = ['NetgenBackend']

#the OCC classes of the surfaces and curves, and the types of the entity table
_surfaceClasses = {'Geom_Plane': 'plane', 'Geom_CylindricalSurface': 'cylinder', 'Geom_ConicalSurface': 'cone',
                   'Geom_SphericalSurface': 'sphere', 'Geom_ToroidalSurface': 'torus',
                   'Geom_BSplineSurface': 'bspline', 'Geom_BezierSurface': 'bezier',
                   'Geom_SurfaceOfRevolution': 'revolution', 'Geom_SurfaceOfLinearExtrusion': 'extrusion',
                   'Geom_OffsetSurface': 'offset'}
_curveClasses = {'Geom_Line': 'line', 'Geom_Circle': 'circle', 'Geom_Ellipse': 'ellipse',
                 'Geom_Hyperbola': 'hyperbola', 'Geom_Parabola': 'parabola', 'Geom_BSplineCurve': 'bspline',
                 'Geom_BezierCurve': 'bezier', 'Geom_OffsetCurve': 'offset'}
_kindLists = {'solid': 'solids', 'face': 'faces', 'edge': 'edges'}
_fileExtensions = {'step': ('.step', '.stp'), 'iges': ('.iges', '.igs'), 'brep': ('.brep',)}
_s = 1000. #the length of a meter in the unit of the shapes (mm)


def _P(p):
    """numpy array of a gp_Pnt or gp_Vec"""
    return np.array([p.x, p.y, p.z], dtype=float)

def _Pm(p):
    """numpy array of a gp_Pnt in meters"""
    return _P(p)/_s

def _Pnt(p):
    """the gp_Pnt of a point in meters"""
    return occ.Pnt(*(_s*np.asarray(p, dtype=float)))

def _Vec(v):
    """the gp_Vec of a vector in meters"""
    return occ.Vec(*(_s*np.asarray(v, dtype=float)))

def _Box(shape):
    lo, hi = shape.bounding_box
    return [_Pm(lo), _Pm(hi)]

def _ClassOf(text, block):
    """the class name of the OCC geometry in the block ('Surface' or 'Curve') of a DumpJson text; for trimmed
    geometries the class of the basis (the key 'basisSurf' or 'basisCurve')"""
    m = re.search('"' + block + r'": \{"className": "(Geom_\w+)"', text)
    if m is None:
        return None
    name = m.group(1)
    if name in ('Geom_RectangularTrimmedSurface', 'Geom_TrimmedCurve'):
        mb = re.compile(r'"basis\w*": \{"className": "(Geom_\w+)"').search(text, m.end())
        if mb is not None:
            name = mb.group(1)
    return name

def _Circle(p0, p1, p2):
    """(center, radius, normal) of the circle through three points; None if they are on a line"""
    a, b = p1 - p0, p2 - p0
    n = np.cross(a, b)
    nn = n @ n
    if nn <= 1e-30*max(a @ a, b @ b, 1e-300)**2:
        return None
    c = p0 + (np.cross(n, a)*(b @ b) + np.cross(b, n)*(a @ a))/(2.*nn)
    return (c, float(cMath.norm(p0 - c)), n/np.sqrt(nn))


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class NetgenBackend(GeometryBackend):
    """the backend of exudyn.geometry on netgen.occ; see GeometryBackend for the functions"""

    name = 'netgen'
    lengthUnit = 1./_s

    def IsShape(self, shape):
        return isinstance(shape, occ.TopoDS_Shape)

    def ReadFile(self, fileName, fileType):
        if not os.path.isfile(fileName):
            raise FileNotFoundError("exudyn.geometry: the file '" + str(fileName) + "' does not exist")
        root, ext = os.path.splitext(fileName)
        if ext.lower() not in _fileExtensions[fileType]:
            raise ValueError("exudyn.geometry: the file '" + str(fileName) + "' is not a " + fileType.upper() +
                             ' file; expected the extension ' + ' or '.join(_fileExtensions[fileType]))
        readName, tempDir = fileName, None
        if ext != ext.lower():
            #netgen.occ accepts the extensions in lower case only ('.STEP' of SolidWorks is rejected)
            tempDir = tempfile.mkdtemp()
            readName = os.path.join(tempDir, 'geometry' + ext.lower())
            shutil.copyfile(fileName, readName)
        try:
            geometry = occ.OCCGeometry(readName)
        except RuntimeError as e:
            raise ValueError("exudyn.geometry: OCC cannot read the file '" + str(fileName) + "': " + str(e)) from None
        finally:
            if tempDir is not None:
                shutil.rmtree(tempDir, ignore_errors=True)
        shape = geometry.shape
        #OCC converts STEP and IGES to millimeters; BREP has no unit
        return (shape, 0.001 if fileType in ('step', 'iges') else None, self._Parts(geometry, shape))

    def _Parts(self, geometry, shape):
        """the leaves of the product structure: their names, the names of the assemblies above them, the indices of
        their solids in Entities(shape, 'solid') and their placement (rotation, position)"""
        tree = geometry.GetAssemblyTree() if hasattr(geometry, 'GetAssemblyTree') else None
        if tree is None:
            return []
        solidIndex = {s: k for (k, s) in enumerate(self.Entities(shape, 'solid'))}
        parts = []
        def Name(node):
            #OCC names an unnamed node by its label ('=>[0:1:1:2]'), e.g. the solid of a single part
            return '' if node.name.startswith('=>[') else node.name
        def Walk(node, path):
            if node.is_assembly:
                for child in node.children:
                    Walk(child, path + ([Name(node)] if Name(node) else []))
            elif node.shape is not None:
                solids = sorted({solidIndex[s] for s in node.shape.solids if s in solidIndex})
                if solids: #construction surfaces and curves are no parts
                    (rotation, position) = self._Placement(node.shape.location)
                    parts.append({'name': Name(node), 'path': path, 'solids': solids, 'rotation': rotation,
                                  'position': position})
        Walk(tree, [])
        return parts

    @staticmethod
    def _Placement(location):
        """(rotation matrix, position) of a TopLoc_Location; netgen.occ gives no access to the matrix of a gp_Trsf,
        so it follows from the centers of the faces of a unit box placed by the location"""
        box = occ.Box(occ.Pnt(0, 0, 0), occ.Pnt(1, 1, 1)).Located(location)
        local, placed = [], []
        for f in box.faces:
            (area, c) = f.Properties()
            placed.append(_P(c))
        for f in occ.Box(occ.Pnt(0, 0, 0), occ.Pnt(1, 1, 1)).faces:
            local.append(_P(f.Properties()[1]))
        local, placed = np.array(local), np.array(placed)
        l0, p0 = local.mean(axis=0), placed.mean(axis=0)
        #placed - p0 = (local - l0) @ R.T; the face centers of a unit box span all directions
        R = np.linalg.lstsq(local - l0, placed - p0, rcond=None)[0].T
        return (R, p0 - R @ l0)

    def WriteSTEP(self, shape, fileName):
        shape.WriteStep(fileName)

    def Scale(self, shape, factor):
        if factor == 1.:
            return shape
        return shape.Scale(occ.Pnt(0, 0, 0), float(factor))

    def Entities(self, shape, kind):
        entities = {}
        for e in getattr(shape, _kindLists[kind]):
            if e not in entities:
                if kind == 'edge' and e.mass == 0.:
                    continue #the degenerated edges at the poles of spheres and cones
                entities[e] = None
        return list(entities)

    def EntityRow(self, entity, kind, attributesOnly=False):
        e = entity
        col = e.col
        maxh = e.maxh
        row = {'name': e.name if e.name else None, 'color': [float(c) for c in col] if col is not None else None,
               'maxh': float(maxh)/_s if maxh < 1e98 else np.inf}
        if attributesOnly:
            return row
        (mass, center) = e.Properties() #one integration for both, as e.mass and e.center would do it twice
        row['center'] = _Pm(center)
        row['size'] = abs(float(mass))/_s**{'edge': 1, 'face': 2, 'solid': 3}[kind]
        row['box'] = _Box(e)
        if kind == 'face':
            row.update(self._FaceGeometry(e))
        elif kind == 'edge':
            row.update(self._EdgeGeometry(e))
        else:
            row['type'] = 'solid'
        return row

    def _FaceGeometry(self, face):
        """type, normal, axis, axisPoint, radius, radius2 of a face, from its located surface"""
        text = str(face)
        cls = _ClassOf(text, 'Surface')
        t = _surfaceClasses.get(cls, 'other')
        r = {'type': t}
        s = face.surf
        if t == 'plane':
            p, du, dv = s.D1(0., 0.)
            n = np.cross(_P(du), _P(dv))
            n /= cMath.norm(n)
            orient = re.findall(r'"Orient": (\d)', text)
            if orient and orient[-1] == '1':
                n = -n
            r['normal'] = n
        elif t in ('cylinder', 'sphere', 'torus', 'cone'):
            def CircleAt(v):
                return _Circle(*[_P(s.Value(u, v)) for u in (0., 0.5*np.pi, np.pi)])
            if t == 'cone':
                c1, c2 = CircleAt(1.), CircleAt(2.)
                if c1 is not None and c2 is not None:
                    axis = c2[0] - c1[0]
                    h = cMath.norm(axis)
                    if h > 0.:
                        axis /= h
                        p0 = _P(s.Value(0., 0.))
                        d = p0 - c1[0]
                        r['axis'], r['axisPoint'] = axis, c1[0] + (d @ axis)*axis #the center of the reference circle
                        r['radius'] = float(cMath.norm(d - (d @ axis)*axis))
                        r['radius2'] = float(abs(cMath.atan2(c2[1] - c1[1], h)))
            else:
                c = CircleAt(0.)
                if c is not None:
                    r['axis'], r['axisPoint'] = c[2], c[0]
                    if t == 'torus':
                        ci = CircleAt(np.pi)
                        if ci is not None:
                            r['radius'] = 0.5*(c[1] + ci[1])
                            r['radius2'] = 0.5*(c[1] - ci[1])
                    else:
                        r['radius'] = c[1]
        return self._InMeters(r)

    @staticmethod
    def _InMeters(r):
        """the lengths of a row of _FaceGeometry or _EdgeGeometry in meters; radius2 of a cone is its angle"""
        for key in ('axisPoint', 'radius'):
            if key in r:
                r[key] = r[key]/_s
        if 'radius2' in r and r['type'] == 'torus':
            r['radius2'] = r['radius2']/_s
        return r

    def _EdgeGeometry(self, edge):
        """type, axis (direction of lines), axisPoint, radius of an edge, from its located curve"""
        cls = _ClassOf(str(edge), 'Curve')
        t = _curveClasses.get(cls, 'other')
        r = {'type': t}
        if t == 'line':
            p0, p1 = _P(edge.start), _P(edge.end)
            d = p1 - p0
            if cMath.norm(d) > 0.:
                r['axis'], r['axisPoint'] = d/cMath.norm(d), p0
        elif t == 'circle':
            t0, t1 = edge.parameter_interval
            c = _Circle(*[_P(edge.Value(t0 + k*(t1 - t0)/3.)) for k in range(3)])
            if c is not None:
                r['axisPoint'], r['radius'], r['axis'] = c
        return self._InMeters(r)

    def EdgeFaces(self, shape, faces, edges):
        edgeIndex = {e: j for (j, e) in enumerate(edges)}
        result = [[] for _ in edges]
        for (i, f) in enumerate(faces):
            for e in f.edges:
                j = edgeIndex.get(e)
                if j is not None and i not in result[j]:
                    result[j].append(i)
        return result

    def SetAttribute(self, entity, attribute, value):
        if attribute == 'name':
            entity.name = value
        elif attribute == 'color':
            entity.col = list(value)
        elif attribute == 'maxh':
            entity.maxh = value*_s
        else:
            raise ValueError("NetgenBackend.SetAttribute: unknown attribute '" + str(attribute) + "'")

    def MassProperties(self, shape):
        solids = shape.solids
        volume = float(sum(s.mass for s in solids))
        if volume == 0.:
            return (0., np.zeros(3), np.zeros((3, 3)))
        #the inertia of the compound about its center: the sum of the solids moved by Steiner's theorem
        center = sum(s.mass*_P(s.center) for s in solids)/volume
        inertia = np.zeros((3, 3))
        for s in solids:
            J = s.inertia
            d = _P(s.center) - center
            inertia += np.array([[J[i, j] for j in range(3)] for i in range(3)]) + s.mass*((d @ d)*np.eye(3) - np.outer(d, d))
        return (volume/_s**3, center/_s, inertia/_s**5)

    def Tessellate(self, shape, faces, edges, deflection, angle):
        if not hasattr(occ.OCCGeometry, '_visualizationData'):
            raise RuntimeError('exudyn.geometry: this version of netgen.occ has no OCCGeometry._visualizationData, '
                               'which the tessellation uses; netgen-mesher 6.2.2608 has it')
        g = occ.OCCGeometry(shape)
        try:
            d = g._visualizationData(float(deflection)*_s, float(angle))
        except TypeError: #netgen.occ before 6.2.2608 takes no fineness and uses the triangulation of the shape
            d = g._visualizationData()
        points = np.array(d['vertices'], dtype=float).reshape(-1, 3)/_s
        normals = np.array(d['normals'], dtype=float).reshape(-1, 3)
        faceIndex = {f: i for (i, f) in enumerate(faces)}
        faceMap = np.array([faceIndex.get(f, -1) for f in g.faces], dtype=int)
        faceOfTriangle = faceMap[np.array(d['indices'], dtype=int)]
        triangles = np.arange(len(points)).reshape(-1, 3)
        #the triangles of the reversed faces are not flipped by OCC; the orientation follows from the normals of
        #the surface, which point outward
        p = points[triangles]
        nTrig = np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0])
        flip = np.einsum('ij,ij->i', nTrig, normals[triangles].sum(axis=1)) < 0.
        triangles[flip] = triangles[flip][:, [0, 2, 1]]
        edgeIndex = {e: j for (j, e) in enumerate(edges)}
        edgeMap = np.array([edgeIndex.get(e, -1) for e in g.edges], dtype=int)
        segments = np.array(d['edges'], dtype=float).reshape(-1, 2, 3)/_s
        edgeOfSegment = edgeMap[np.array(d['edge_indices'], dtype=int)] if len(segments) else np.zeros(0, dtype=int)
        return (points, normals, triangles, faceOfTriangle, segments, edgeOfSegment)

    def BoundingBox(self, shape):
        return _Box(shape)

    def MeshSolids(self, solids, faces, maxh, order, faceSizes):
        #netgen gives the boundaries the names of the faces and the domains those of the solids: each face and solid is
        #named by its index for the meshing, and the names and mesh sizes of the user are restored afterwards
        saved = ([f.name for f in faces], [s.name for s in solids], {i: faces[i].maxh for i in faceSizes})
        try:
            for (i, f) in enumerate(faces):
                f.name = '_exuFace' + str(i)
            for (k, s) in enumerate(solids):
                s.name = '_exuSolid' + str(k)
            for (i, h) in faceSizes.items():
                faces[i].maxh = float(h)*_s
            shape = solids[0] if len(solids) == 1 else occ.Compound(list(solids))
            #netgen takes its local mesh sizes from a triangulation stored in the shape, left by an earlier mesh or
            #tessellation; a copy (scaled by 1, with the names and sizes) has none, so the mesh is always the same
            shape = shape.Scale(occ.Pnt(0, 0, 0), 1.)
            mesh = occ.OCCGeometry(shape).GenerateMesh(maxh=float(maxh)*_s)
        finally:
            for (f, name) in zip(faces, saved[0]):
                f.name = name
            for (s, name) in zip(solids, saved[1]):
                s.name = name
            for (i, h) in saved[2].items():
                faces[i].maxh = h
        if order == 2:
            mesh.SecondOrder() #the mid nodes on the exact surface
        points = np.array([[p[0], p[1], p[2]] for p in mesh.Points()], dtype=float).reshape(-1, 3)/_s
        #netgen orients a tetrahedron negatively, the mid nodes on the edges 0-1, 0-2, 0-3, 1-2, 1-3, 2-3: corners 1
        #and 2 swapped give the order of Abaqus C3D4 and C3D10, as in FEMmodel.ImportMeshFromNGsolve
        tetOrder = [0, 2, 1, 3] if order == 1 else [0, 2, 1, 3, 5, 7, 4, 6, 9, 8]
        def Index(name, prefix):
            return int(name[len(prefix):]) if name and name.startswith(prefix) else -1
        nDomains = len(solids)
        domainSolid = [Index(mesh.GetMaterial(d), '_exuSolid') for d in range(1, nDomains + 1)]
        elements, elementSolids = [], []
        for el in mesh.Elements3D():
            nodes = el.points if order == 2 else el.vertices
            if len(el.vertices) != 4 or len(nodes) != len(tetOrder):
                raise ValueError('exudyn.geometry: netgen gave an element that is no tetrahedron of order ' + str(order))
            elements.append([nodes[i].nr - 1 for i in tetOrder])
            elementSolids.append(domainSolid[el.index - 1])
        triangles, triangleFaces = [], []
        for el in mesh.Elements2D():
            w = [p.nr - 1 for p in (el.points if order == 2 else el.vertices)]
            #the surface elements of netgen point outward; of order 2 the mid nodes on 1-2, 2-0, 0-1
            triangles.append(w if order == 1 else [w[0], w[1], w[2], w[5], w[3], w[4]])
            triangleFaces.append(Index(mesh.FaceDescriptor(el.index).bcname, '_exuFace'))
        return {'points': points, 'elements': np.array(elements, dtype=int).reshape(-1, len(tetOrder)),
                'elementSolids': np.array(elementSolids, dtype=int),
                'triangles': np.array(triangles, dtype=int).reshape(-1, 3*order),
                'triangleFaces': np.array(triangleFaces, dtype=int)}

    def MakeBox(self, pMin, pMax):
        return occ.Box(_Pnt(pMin), _Pnt(pMax))

    def MakeCylinder(self, point, axis, radius, height):
        return occ.Cylinder(_Pnt(point), occ.Dir(*axis), radius*_s, height*_s)

    def MakeSphere(self, center, radius):
        return occ.Sphere(_Pnt(center), radius*_s)

    def MakeCone(self, point, axis, radius1, radius2, height):
        #netgen.occ takes the angle of the cone in radians; 0 gives an empty shape whose tessellation crashes
        return occ.Cone(occ.gp_Ax2(_Pnt(point), occ.Dir(*axis)), radius1*_s, radius2*_s, height*_s, 2*np.pi)

    def MakeTorus(self, center, axis, majorRadius, minorRadius):
        d = np.array(axis)
        x = np.cross(d, [1., 0., 0.]) if abs(d[0]) < 0.9 else np.cross(d, [0., 1., 0.])
        x /= cMath.norm(x)
        y = np.cross(d, x)
        c = np.array(center) + majorRadius*x
        wp = occ.WorkPlane(occ.Axes(_Pnt(c), n=occ.Dir(*y), h=occ.Dir(*x)))
        face = wp.Circle(minorRadius*_s).Face()
        return face.Revolve(occ.Axis(_Pnt(center), occ.Dir(*d)), 360.)

    def MakePolygonFace(self, origin, normal, xAxis, points, holes, edgeNames):
        wp = occ.WorkPlane(occ.Axes(_Pnt(origin), n=occ.Dir(*normal), h=occ.Dir(*xAxis)))
        points = _s*np.asarray(points, dtype=float)
        holes = [_s*np.asarray(h, dtype=float) for h in holes]
        n = len(points)
        wp.MoveTo(*points[0])
        for i in range(1, n):
            name = edgeNames[i - 1] if edgeNames is not None else None
            wp.LineTo(*points[i], name=name) if name else wp.LineTo(*points[i])
        name = edgeNames[n - 1] if edgeNames is not None else None
        wp.Close(name=name) if name else wp.Close()
        for h in holes:
            wp.MoveTo(*h[0])
            for p in h[1:]:
                wp.LineTo(*p)
            wp.Close().Reverse() #a hole runs in the opposite sense; without Reverse its area would be added
        return wp.Face()

    def Extrude(self, face, vector):
        return face.Extrude(_Vec(vector))

    def Revolve(self, face, point, axis, angle):
        return face.Revolve(occ.Axis(_Pnt(point), occ.Dir(*axis)), np.degrees(angle)) #in degrees

    def Boolean(self, shape1, shape2, operation):
        if operation == 'fuse':
            return shape1 + shape2
        if operation == 'cut':
            return shape1 - shape2
        if operation == 'common':
            return shape1*shape2
        raise ValueError("NetgenBackend.Boolean: unknown operation '" + str(operation) + "'")

    def Move(self, shape, vector):
        return shape.Move(_Vec(vector))

    def Rotate(self, shape, point, axis, angle):
        return shape.Rotate(occ.Axis(_Pnt(point), occ.Dir(*axis)), np.degrees(angle)) #in degrees

    def Fillet(self, shape, edges, radius):
        return shape.MakeFillet(edges, radius*_s)

    def Chamfer(self, shape, edges, distance):
        return shape.MakeChamfer(edges, distance*_s)

    def ToBREP(self, shape):
        tempDir = tempfile.mkdtemp()
        try:
            fileName = os.path.join(tempDir, 'geometry.brep')
            shape.WriteBrep(fileName)
            with open(fileName, 'r') as f:
                return f.read()
        finally:
            shutil.rmtree(tempDir, ignore_errors=True)

    def FromBREP(self, text):
        tempDir = tempfile.mkdtemp()
        try:
            fileName = os.path.join(tempDir, 'geometry.brep')
            with open(fileName, 'w') as f:
                f.write(text)
            return occ.OCCGeometry(fileName).shape
        finally:
            shutil.rmtree(tempDir, ignore_errors=True)

    def Compound(self, shapes):
        return occ.Compound(list(shapes))

    def Glue(self, shapes):
        return occ.Glue(list(shapes))

    def Distance(self, shape1, shape2):
        #the distance of OCC to B-spline faces takes 8 times longer in millimeters than in meters (ACE Excavator:
        #167 s against 21 s, the same pairs); the copies in meters take 0.2 ms
        origin = occ.Pnt(0, 0, 0)
        return float(shape1.Scale(origin, 1./_s).Distance(shape2.Scale(origin, 1./_s)))

    def CommonFace(self, face1, face2):
        try:
            faces = list((face1*face2).faces)
        except Exception: #a boolean of OCC that fails gives no common face, it does not stop the search
            return None
        area = float(sum(abs(f.mass) for f in faces))
        if area == 0.:
            return (0., None)
        return (area/_s**2, sum(abs(f.mass)*_Pm(f.center) for f in faces)/area)

    def FaceIsConvex(self, face, axisPoint, axis):
        (p, du, dv) = face.surf.D1(0.3, 0.3) #a point inside the parameter range of the analytic surfaces
        n = np.cross(_P(du), _P(dv))
        orient = re.findall(r'"Orient": (\d)', str(face))
        if orient and orient[-1] == '1':
            n = -n
        d = _Pm(p) - np.array(axisPoint, dtype=float)
        if axis is not None:
            d -= (d @ axis)*np.array(axis, dtype=float)
        return bool(n @ d > 0.)
