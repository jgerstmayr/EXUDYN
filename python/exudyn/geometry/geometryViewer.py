#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  Showing geometries of exudyn.geometry in the renderer of Exudyn without a mesh: the parts (solids, faces
#           or whole geometries) as ground objects of a separate SystemContainer, with labels, colors, transparency and
#           an explosion view; GeometryViewer opens the render window with a dialog of the parts, RenderImage writes
#           a raytraced image without a window.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-21
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import numpy as np
import exudyn.cMath as cMath #the math functions of the C++ code, the same bits on every platform

import exudyn
from exudyn.geometry.geometryCore import Geometry, Selection, _pairCouplings

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = ['GeometryScene', 'RenderImage', 'FaceRoles', 'GeometryViewer']

from exudyn.geometry.modelDescription import namedColors as _namedColors, partColors as _partColorsRGB, faceRoles as _faceRoles
_partColors = [c + [1.] for c in _partColorsRGB]

#the options of the view of a GeometryScene, with their defaults
_viewOptions = {'explode': 0., 'explodeBy': 'part', 'transparency': 0.3, 'edges': True, 'names': True,
                'useColors': True, 'deflection': None, 'angle': None, 'edgeColor': [0.1, 0.1, 0.1, 1.],
                'highlightColor': [0.95, 0.15, 0.15, 1.], 'nameColor': [0., 0., 0., 1.]}


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class GeometryScene:
    """the parts of one or several geometries as ground objects of their own SystemContainer, to be shown or rendered
    without a mesh; a part has a name, its faces, a color, a visibility and a transparency, and each face may have
    its own; the options of the view (explosion by part or by face, the transparency, edges, names, the
    tessellation) are in options; Update() writes them into the graphics of the ground objects; used by
    GeometryViewer and RenderImage

    Args:
        geometries: a Geometry or a list of them
        parts: 'solids' (a part per solid; a geometry without solids is one part), 'parts' (a part per part of an
            assembly read from STEP, see Geometry.Parts; per solid without them), 'faces' (a part per face) or
            'geometries' (a part per geometry); not used with a description
        showNames: if True, the name of each part is written at its center
        useColors: if True, the colors of the faces in the geometries for the faces without a color of their own;
            otherwise the color of the part
        addEdges: if True, the edges of the B-rep as lines
        deflection, angle: of the tessellation, see Geometry.Tessellate; deflection default 1e-3 of the diagonal of
            each geometry; angle default 0.15, and 0.5 for more than 2000 faces
        description: a ModelDescription of one geometry: its parts are the parts of the scene and their settings
            (color, show, transparent; the faces in description.faces) are those of the description

    Example:
        scene = GeometryScene(geo, parts='solids')
        scene.options['explode'] = 0.5
        scene.Update()
        image = scene.Image(fileName='parts.png')
    """

    def __init__(self, geometries, parts='solids', showNames=True, useColors=True, addEdges=True, deflection=None,
                 angle=None, description=None):
        if description is not None:
            geometries = [description.geometry]
            parts = description.partsMode
        if isinstance(geometries, Geometry):
            geometries = [geometries]
        for g in geometries:
            if not isinstance(g, Geometry):
                raise TypeError('GeometryScene: geometries must be a Geometry or a list of Geometry objects')
        if parts not in ('solids', 'parts', 'faces', 'geometries'):
            raise ValueError("GeometryScene: parts must be 'solids', 'parts', 'faces' or 'geometries'; got '" +
                             str(parts) + "'")
        self.geometries = list(geometries)
        self.partsMode = parts
        self.description = description
        self.options = dict(_viewOptions)
        if description is not None:
            self.options.update({k: v for (k, v) in description.view.items() if k in _viewOptions})
        self.options.update({'names': showNames, 'useColors': useColors, 'edges': addEdges})
        if deflection is not None:
            self.options['deflection'] = deflection
        if angle is None and self.options['angle'] is None:
            #the angle sets the triangles of the small curved faces: 0.5 draws an assembly of 10000 faces with 350000
            #triangles in 20 s, 0.15 with 2.2 million in 120 s
            angle = 0.15 if sum(len(g.Faces()) for g in self.geometries) <= 2000 else 0.5
        if angle is not None:
            self.options['angle'] = angle
        self.roles = None #the FaceRoles of GeometryViewer
        self.highlighted = set() #(geometry index, face id) drawn in the highlight color
        #the settings of single faces: (geometry index, face id) -> dict with 'color', 'show', 'transparent'; with a
        #description those of description.faces
        self.faceSettings = {}
        self.parts = [] #dict per part: name, geometry, geometryIndex, faces (Selection), center, color, show, transparent
        if description is not None:
            g = description.geometry
            for p in description.parts:
                faces = Selection(g, 'solid', p['solids']).Faces()
                p.update({'geometry': g, 'geometryIndex': 0, 'faces': faces,
                          'center': faces.Center() if len(faces) else np.zeros(3)})
                self.parts.append(p) #the parts of the scene are those of the description
        else:
            for (k, g) in enumerate(self.geometries):
                gName = g.name or ('geometry ' + str(k))
                if parts == 'faces':
                    selections = [(gName + ': face ' + str(i) + (" '" + f.Names()[0] + "'" if f.Names()[0] else ''), f)
                                  for (i, f) in enumerate(g.Faces())]
                elif parts == 'parts' and len(g.Parts()):
                    selections = [(gName + ': ' + p['instance'], p['solids'].Faces()) for p in g.Parts()]
                    inParts = {s for p in g.Parts() for s in p['solids'].Ids()}
                    selections += [(gName + ': ' + (g._SolidName(s) or 'solid ' + str(s)),
                                    Selection(g, 'solid', [s]).Faces()) for s in range(len(g.Solids())) if s not in inParts]
                elif parts in ('solids', 'parts') and len(g.Solids()):
                    selections = [(gName + ': ' + (s.Names()[0] or 'solid ' + str(i)), s.Faces())
                                  for (i, s) in enumerate(g.Solids())]
                else:
                    selections = [(gName, g.Faces())]
                for (name, faces) in selections:
                    self.parts.append({'name': name, 'geometry': g, 'geometryIndex': k, 'faces': faces,
                                       'center': faces.Center() if len(faces) else np.zeros(3),
                                       'color': list(_partColorsRGB[len(self.parts) % len(_partColorsRGB)]),
                                       'show': True, 'transparent': True})
        allCenters = np.array([p['center'] for p in self.parts]) if self.parts else np.zeros((1, 3))
        boxes = np.array([np.array(g.BoundingBox()) for g in self.geometries])
        self.center = 0.5*(np.min(boxes[:, 0], axis=0) + np.max(boxes[:, 1], axis=0)) if len(boxes) else np.mean(allCenters, axis=0)
        self.size = float(cMath.norm(np.max(boxes[:, 1], axis=0) - np.min(boxes[:, 0], axis=0))) if len(boxes) else 1.
        self._tess = {} #geometry index -> the tessellation sorted by faces
        self._drawn = {} #part index -> (points, triangles, face of each triangle) as drawn, for picking

        self.SC = exudyn.SystemContainer()
        self.mbs = self.SC.AddSystem()
        self.groundObjects = []
        for (i, p) in enumerate(self.parts):
            self.groundObjects.append(self.mbs.CreateGround(name=_ItemName(p['name'], i),
                                                            graphicsDataList=self._Graphics(i)))
        self._objectToPart = {int(o): i for (i, o) in enumerate(self.groundObjects)}
        self.mbs.Assemble()
        v = self.SC.visualizationSettings
        v.view0.scene.drawWorldBasis = False
        v.general.showSolverInformation = False
        v.general.showSolverTime = False
        v.general.autoFitScene = True
        v.openGL.multiSampling = 4
        v.openGL.lineWidth = 1.5
        v.raytracer.multiSampling = 2

    #the options as attributes, as before the options dict
    explode = property(lambda self: self.options['explode'], lambda self, x: self.options.__setitem__('explode', float(x)))
    showNames = property(lambda self: self.options['names'], lambda self, x: self.options.__setitem__('names', bool(x)))
    addEdges = property(lambda self: self.options['edges'], lambda self, x: self.options.__setitem__('edges', bool(x)))
    useColors = property(lambda self: self.options['useColors'], lambda self, x: self.options.__setitem__('useColors', bool(x)))

    def FaceSettings(self, partIndex, face):
        """the dict of the settings of a face of a part ('color', 'show', 'transparent'; missing keys: those of the
        part), created if needed; with a description the entry of description.faces"""
        p = self.parts[partIndex]
        if self.description is not None:
            return self.description.faces.setdefault(int(face), {'name': None, 'role': ''})
        return self.faceSettings.setdefault((p['geometryIndex'], int(face)), {})

    def _Tess(self, k):
        """the tessellation of geometry k, its triangles sorted by face, with the slices per face and per edge"""
        key = (self.options['deflection'], self.options['angle'])
        if k in self._tess and self._tess[k]['key'] == key:
            return self._tess[k]
        g = self.geometries[k]
        t = g.Tessellate(deflection=self.options['deflection'], angle=self.options['angle'])
        nFaces = len(g.Faces())
        order = np.argsort(t['faceIds'], kind='stable')
        faceStarts = np.searchsorted(t['faceIds'][order], np.arange(nFaces + 1))
        segOrder = np.argsort(t['edgeIds'], kind='stable')
        nEdges = len(g._edgeFaces)
        edgeStarts = np.searchsorted(t['edgeIds'][segOrder], np.arange(nEdges + 1))
        faceEdges = [[] for _ in range(nFaces)]
        for (j, faces) in enumerate(g._edgeFaces):
            for f in faces:
                faceEdges[f].append(j)
        self._tess[k] = {'key': key, 'points': t['points'], 'normals': t['normals'],
                         'triangles': t['triangles'][order], 'faceStarts': faceStarts,
                         'segments': t['segments'][segOrder], 'edgeStarts': edgeStarts, 'faceEdges': faceEdges}
        return self._tess[k]

    def _Graphics(self, i):
        """the graphicsDataList of part i: its faces shown, in their colors, shifted by the explosion, its edges and
        its name"""
        import exudyn.graphics as graphics
        self._drawn.pop(i, None)
        p = self.parts[i]
        if not p['show'] or not len(p['faces']):
            return []
        o = self.options
        g = p['geometry']
        k = p['geometryIndex']
        T = self._Tess(k)
        tableColors = g._table['face']['color']
        partShift = o['explode']*(p['center'] - self.center)
        byFace = o['explodeBy'] == 'face' and o['explode'] != 0.
        faceCenters = g._table['face']['center']
        partColor = list(p['color'][:3])
        partAlpha = o['transparency'] if p['transparent'] else 1.
        shown, colors, shifts = [], [], []
        for f in p['faces'].Ids():
            fs = (self.description.faces.get(f, {}) if self.description is not None else
                  self.faceSettings.get((k, f), {}))
            if not fs.get('show', True):
                continue
            alpha = o['transparency'] if fs.get('transparent', p['transparent']) else 1.
            if (k, f) in self.highlighted:
                color = list(o['highlightColor'][:3])
                alpha = max(alpha, 0.6) #a highlighted transparent face stays visible
            elif 'color' in fs:
                color = list(fs['color'][:3])
            elif o['useColors'] and tableColors[f] is not None and alpha == 1. and alpha == partAlpha:
                color = list(tableColors[f][:3])
            else:
                color = partColor
            shown.append(f)
            colors.append(color + [alpha])
            shifts.append(partShift + (o['explode']*(faceCenters[f] - p['center']) if byFace else 0.))
        if not shown:
            return []
        starts = T['faceStarts']
        triList = [T['triangles'][starts[f]:starts[f + 1]] for f in shown]
        counts = np.array([len(t) for t in triList])
        trigs = np.concatenate(triList) if len(triList) else np.zeros((0, 3), dtype=int)
        faceOfTri = np.repeat(np.arange(len(shown)), counts) #the index into shown
        #the points per face and point, so that each face has its color and shift
        nPoints = len(T['points'])
        keys = (faceOfTri[:, None].astype(np.int64)*nPoints + trigs).ravel()
        (uniqueKeys, inverse) = np.unique(keys, return_inverse=True)
        pointIds = uniqueKeys % nPoints
        pointFaces = uniqueKeys // nPoints
        shiftArray = np.array(shifts, dtype=float).reshape(len(shown), 3)
        points = T['points'][pointIds] + shiftArray[pointFaces]
        triangles = inverse.reshape(-1, 3)
        colorArray = np.array(colors, dtype=float)[pointFaces]
        data = {'type': 'TriangleList', 'points': points.flatten(), 'normals': T['normals'][pointIds].flatten(),
                'colors': colorArray.flatten(), 'triangles': triangles.flatten()}
        self._drawn[i] = (points, triangles, np.array(shown)[faceOfTri])
        if o['edges']:
            shownIndex = {f: j for (j, f) in enumerate(shown)}
            edgeShift = {}
            for f in shown:
                for e in T['faceEdges'][f]:
                    edgeShift.setdefault(e, shownIndex[f])
            if edgeShift:
                es = T['edgeStarts']
                segList = [T['segments'][es[e]:es[e + 1]] + shiftArray[j] for (e, j) in edgeShift.items()]
                seg = np.concatenate(segList).reshape(-1, 3) if segList else np.zeros((0, 3))
                if len(seg):
                    n0 = len(points)
                    edgeColor = np.array(o['edgeColor'], dtype=float)
                    data['points'] = np.concatenate([data['points'], seg.flatten()])
                    data['normals'] = np.concatenate([data['normals'], np.zeros(seg.size)])
                    data['colors'] = np.concatenate([data['colors'], np.tile(edgeColor, len(seg))])
                    data['edges'] = np.arange(n0, n0 + len(seg))
                    data['edgeColor'] = edgeColor
        result = [data]
        if o['names']:
            result.append(graphics.Text(point=list(p['center'] + partShift), text=p['name'], color=o['nameColor']))
        return result

    def Update(self, partIndices=None):
        """write the settings of the parts, of their faces and of the view into the ground objects

        Args:
            partIndices: the indices of the parts to update; default all
        """
        indices = range(len(self.parts)) if partIndices is None else partIndices
        for i in indices:
            self.mbs.SetObjectParameter(self.groundObjects[i], 'VgraphicsData', self._Graphics(i))
        self.SC.renderer.SendRedrawSignal() #a running render window takes the new graphics

    def PartOfObject(self, objectIndex):
        """the index of the part of a ground object, or -1"""
        return self._objectToPart.get(int(objectIndex), -1)

    def PartOfFace(self, geometryIndex, face):
        """the index of the part that contains a face, or -1"""
        for (i, p) in enumerate(self.parts):
            if p['geometryIndex'] == geometryIndex and int(face) in p['faces'].Ids():
                return i
        return -1

    def FaceAt(self, partIndex, point):
        """the id of the face of part partIndex as drawn (shifted by the explosion) that is closest to the point, or
        None"""
        if partIndex not in self._drawn or point is None:
            return None
        (points, triangles, faces) = self._drawn[partIndex]
        if not len(triangles):
            return None
        d = _PointTriangleDistances(np.array(point, dtype=float), points[triangles[:, 0]], points[triangles[:, 1]],
                                    points[triangles[:, 2]])
        return int(faces[int(np.argmin(d))])

    def Highlight(self, faces):
        """draw these faces in the highlight color: a list of (geometry index, face id); the faces highlighted
        before return to their colors"""
        new = set((int(k), int(f)) for (k, f) in faces)
        changed = {self.PartOfFace(k, f) for (k, f) in (new ^ self.highlighted)}
        self.highlighted = new
        self.Update(sorted(i for i in changed if i >= 0))

    def Image(self, fileName='', size=[800, 600], modelRotation=None):
        """the scene raytraced without a window, as numpy array (height, width, 3); written to fileName if given
        (needs matplotlib); modelRotation is a 3x3 rotation matrix of the view, default a view from the front
        right above"""
        from exudyn.interactive import ShowImage
        if modelRotation is None:
            modelRotation = _ViewRotation()
        return ShowImage(self.SC, size=size, modelRotation=modelRotation, zoomAll=True, show=False,
                         fileName=fileName)


def _ViewRotation():
    """the rotation of the view of the scene: z up, from the front right above"""
    from exudyn.rigidBodyUtilities import RotationMatrixX, RotationMatrixZ
    return RotationMatrixZ(0.15*np.pi) @ RotationMatrixX(0.35*np.pi)


def _PointTriangleDistances(p, a, b, c):
    """the distances of the point p to the triangles (a, b, c) (arrays of n points each), vectorized"""
    ab, ac, ap = b - a, c - a, p - a
    n = np.cross(ab, ac)
    nn = np.einsum('ij,ij->i', n, n)
    nn = np.where(nn > 0., nn, 1.)
    #the projection on the plane, inside if its barycentric coordinates are >= 0
    dist = np.einsum('ij,ij->i', ap, n)/np.sqrt(nn)
    q = p - (dist/np.sqrt(nn))[:, None]*n
    v0, v1, v2 = ab, ac, q - a
    d00, d01, d11 = np.einsum('ij,ij->i', v0, v0), np.einsum('ij,ij->i', v0, v1), np.einsum('ij,ij->i', v1, v1)
    d20, d21 = np.einsum('ij,ij->i', v2, v0), np.einsum('ij,ij->i', v2, v1)
    den = d00*d11 - d01*d01
    den = np.where(np.abs(den) > 0., den, 1.)
    v = (d11*d20 - d01*d21)/den
    w = (d00*d21 - d01*d20)/den
    inside = (v >= 0.) & (w >= 0.) & (v + w <= 1.)
    result = np.abs(dist)
    #outside: the distance to the closest edge
    def SegmentDistance(x, y):
        xy = y - x
        t = np.clip(np.einsum('ij,ij->i', p - x, xy)/np.maximum(np.einsum('ij,ij->i', xy, xy), 1e-300), 0., 1.)
        return np.linalg.norm(p - (x + t[:, None]*xy), axis=1)
    edgeDist = np.minimum(np.minimum(SegmentDistance(a, b), SegmentDistance(b, c)), SegmentDistance(c, a))
    return np.where(inside, result, edgeDist)


def _ItemName(name, index):
    """a unique item name of the ground object of a part"""
    return 'part' + str(index) + ' ' + ''.join(c if (c.isalnum() or c in ' _-:.') else '_' for c in name)


def RenderImage(geometries, fileName='', size=[800, 600], modelRotation=None, parts='solids', showNames=False,
                explode=0., useColors=True, addEdges=True):
    """a raytraced image of one or several geometries, without a window: to check a geometry in a script, by people
    and by AI tools

    Args:
        geometries: a Geometry or a list of them
        fileName: if not empty, the image is written to this file (PNG; needs matplotlib)
        size: [width, height] in pixels
        modelRotation: the rotation of the view as 3x3 matrix; default a view from the front right above
        parts: 'solids', 'parts', 'faces' or 'geometries', see GeometryScene; each part in its own color unless useColors
            and the geometry has colors
        showNames: if True, the names of the parts at their centers
        explode: the factor of the explosion view: each part shifted by explode times its center minus the center
            of all
        useColors: if True, the colors of the faces in the geometry
        addEdges: if True, the edges of the B-rep as lines

    Returns:
        the image as numpy array (height, width, 3), RGB 0..255

    Example:
        import exudyn.geometry as eg
        geo = eg.ImportSTEP('gearbox.step')
        eg.RenderImage(geo, 'gearbox.png', explode=0.3)
    """
    scene = GeometryScene(geometries, parts=parts, showNames=showNames, useColors=useColors, addEdges=addEdges)
    if explode != 0.:
        scene.explode = explode
        scene.Update()
    return scene.Image(fileName=fileName, size=size, modelRotation=modelRotation)


class FaceRoles:
    """the names and FEM roles of the faces of a geometry and the couplings of its contact pairs, chosen in the
    GeometryViewer (or in a script) and given as the lines of a script: a query per face with its name, and a dict of
    the roles for the FEM model, whose node and surface sets have the names of the faces; nothing is stored in the
    geometry, the script is the record

    Args:
        geometry: the Geometry
        pairs: the contact pairs of geometry.ContactPairs, or None
        variable: the name of the geometry in the script
        rolesVariable: the name of the dict of the roles in the script

    Example:
        roles = eg.FaceRoles(geo, pairs=geo.ContactPairs())
        roles.SetFace(geo.Faces(surfaceType='cylinder', radius=0.006).Sorted('x')[0], name='boreLeft', role='RBE3')
        roles.SetPair(0, 'tie')
        print(roles.Script())
    """

    roles = _faceRoles
    couplings = _pairCouplings

    def __init__(self, geometry, pairs=None, variable='geo', rolesVariable='femRoles'):
        if not isinstance(geometry, Geometry):
            raise TypeError('FaceRoles: geometry must be a Geometry')
        self.geometry = geometry
        self.pairs = list(pairs) if pairs is not None else []
        self.variable = variable
        self.rolesVariable = rolesVariable
        self.faces = {}     #face id -> {'name': ..., 'role': ...}
        self.couplings = {} #index of a pair -> coupling

    def _FaceId(self, face, where):
        if isinstance(face, Selection):
            if face.geometry is not self.geometry or face.kind != 'face' or len(face) != 1:
                raise ValueError(where + ': face must be a Selection of one face of the geometry, or a face id')
            return face.Ids()[0]
        i = int(face)
        if not 0 <= i < len(self.geometry.Faces()):
            raise ValueError(where + ': face id ' + str(i) + ' out of range')
        return i

    def SetFace(self, face, name=None, role=None):
        """name a face and give it a role

        Args:
            face: a Selection of one face, or a face id
            name: the name in the script; None keeps the name the face has (from CAD or set before)
            role: '' (none), 'RBE2', 'RBE3', 'FlexibleIE' (an interface of a reduced body), 'fixed' or 'load';
                None keeps the role
        """
        i = self._FaceId(face, 'FaceRoles.SetFace')
        if role is not None and role not in _faceRoles:
            raise ValueError("FaceRoles.SetFace: role must be one of " + ', '.join(repr(r) for r in _faceRoles))
        if name is not None and (not isinstance(name, str) or not name):
            raise ValueError('FaceRoles.SetFace: name must be a non-empty string')
        entry = self.faces.setdefault(i, {'name': None, 'role': ''})
        if name is not None:
            entry['name'] = name
        if role is not None:
            entry['role'] = role

    def SetPair(self, index, coupling):
        """accept the contact pair of this index with the coupling ('tie', 'revolute', 'cylindrical', 'spherical',
        'planar', 'contact', 'interface', 'shared'; usually its suggestion pairs[index]['coupling']), or remove it
        with None"""
        if not 0 <= int(index) < len(self.pairs):
            raise ValueError('FaceRoles.SetPair: index ' + str(index) + ' out of range; ' + str(len(self.pairs)) +
                             ' pairs')
        if coupling is None:
            self.couplings.pop(int(index), None)
        elif coupling not in _pairCouplings:
            raise ValueError('FaceRoles.SetPair: coupling must be one of ' + ', '.join(_pairCouplings))
        else:
            self.couplings[int(index)] = coupling

    def FaceName(self, face):
        """the name of a face in the script: the one set, the one from CAD, or the name of its solid with the id"""
        i = self._FaceId(face, 'FaceRoles.FaceName')
        g = self.geometry
        name = self.faces.get(i, {}).get('name') or g.Faces()[i].Names()[0]
        if name:
            return name
        solids = g._FaceSolids()[i]
        solidName = g._SolidName(solids[0]) if solids else None
        base = ''.join(c if c.isalnum() else '_' for c in (solidName or 'face'))
        return base + '_' + str(i)

    def FaceText(self, face):
        """a text of the face: its id, name, type and parameters, its query and its role"""
        i = self._FaceId(face, 'FaceRoles.FaceText')
        f = self.geometry.Faces()[i]
        role = self.faces.get(i, {}).get('role', '')
        return (f.Describe() + '\n' + f.Query(self.variable) + "  #name '" + self.FaceName(i) + "'" +
                (', role ' + role if role else ''))

    def _Faces(self):
        """the ids of the faces of the script: those set, then those of the accepted pairs"""
        ids = list(self.faces)
        for k in sorted(self.couplings):
            for i in self.pairs[k]['faces']:
                if i not in ids:
                    ids.append(i)
        return ids

    def Lines(self):
        """the lines of the script: a query per face that names it, and the dict of the roles and couplings"""
        g = self.geometry
        lines = []
        for i in self._Faces():
            query = g.Faces()[i].Query(self.variable)
            name = self.FaceName(i)
            lines.append(query if query == self.variable + '.Faces(name=' + repr(name) + ').Expect(1)' else
                         query + '.Name(' + repr(name) + ')')
        entries = []
        for (i, e) in self.faces.items():
            if e['role']:
                entries.append(repr(self.FaceName(i)) + ": {'type': " + repr(e['role']) + '}')
        counts = {}
        for k in sorted(self.couplings):
            p = self.pairs[k]
            c = self.couplings[k]
            counts[c] = counts.get(c, 0) + 1
            items = ["'type': " + repr(c), "'faces': (" + ', '.join(repr(self.FaceName(i)) for i in p['faces']) + ')',
                     "'kind': " + repr(p['kind']), "'gap': " + repr(float('%.6g' % p['gap']))]
            if c in ('revolute', 'cylindrical', 'spherical', 'planar'):
                if p['point'] is not None:
                    items.append("'point': [" + ', '.join('%.6g' % x for x in p['point']) + ']')
                if p['axis'] is not None:
                    items.append("'axis': [" + ', '.join('%.6g' % x for x in p['axis']) + ']')
            entries.append(repr(c + str(counts[c])) + ': {' + ', '.join(items) + '}')
        lines.append(self.rolesVariable + ' = {' + ''.join('\n    ' + e + ',' for e in entries) +
                     ('\n    }' if entries else '}'))
        return lines

    def Script(self):
        """the lines of the script as one text"""
        return '\n'.join(self.Lines())


def GeometryViewer(geometries, parts='parts', showNames=True, useColors=True, addEdges=True, explode=0.,
                   title='', pairs=None, roles=None, description=None, fileName=None, pairOptions=None,
                   material='Steel', materials=None):
    """show one or several geometries in the render window with a dialog (Qt) to check them and to describe the
    multibody model of an assembly: the parts as a tree with their faces, with show, transparent and color per part
    and per face, the body type and material per part (with the options of the flexible parts and further
    materials in subdialogs), names and FEM roles of faces, the contact pairs grouped by part
    pair with their couplings and the bodies they give, the options of the view, and the model description saved as
    JSON; several rows are set at once; a double click in the render window selects the part and the face under the
    mouse; returns when the dialog or the render window is closed; '?' in the dialog explains it

    Args:
        geometries: a Geometry or a list of them; the model description needs one geometry with solids
        parts: 'parts' (a part per part of the STEP structure, else per solid), 'solids', 'faces' (a part per face)
            or 'geometries' (a part per geometry); a description needs 'parts' or 'solids'
        showNames: if True, the names of the parts at their centers
        useColors: if True, the colors of the faces in the geometry, otherwise a color per part
        addEdges: if True, the edges of the B-rep as lines
        explode: the initial factor of the explosion view
        title: the title of the dialog
        pairs: the contact pairs of Geometry.ContactPairs; default computed for the description with pairOptions
        roles: a FaceRoles of the geometry to continue with (parts='faces')
        description: a ModelDescription of the geometry to continue with; default a new one for one geometry with
            solids and parts 'parts' or 'solids'
        fileName: a JSON file of a model description: read if it exists (G14: the file beside the script), the default
            of 'save...'
        pairOptions: the arguments of ContactPairs of a new description
        material: the material of the parts of a new description, a standard material of exudyn.materials or one
            of materials
        materials: the further materials of a new description, a dict {name: material} as in ModelDescription

    Returns:
        the GeometryScene, with the settings as they were at the end; scene.description is the ModelDescription
        (or None), scene.roles a FaceRoles with the names, roles and couplings of the faces (one geometry)

    Example:
        import exudyn.geometry as eg
        geo = eg.ImportSTEP('engine.step')
        scene = eg.GeometryViewer(geo, fileName='engine.json', pairOptions={'clearance': 2e-4})
        model = eg.CreateMultibodyModel(mbs, geo, description=scene.description)

    Note:
        the dialog needs a Qt binding: PySide6, PyQt6 or PyQt5 (pip install PySide6-Essentials); the one already
        imported is used, else the one named by the environment variable QT_API; with EXUDYN_SUPPRESS_UI_WINDOW_OPEN
        set, nothing is opened and the scene is returned
    """
    import os
    from exudyn.basicUtilities import UIWindowSuppressed
    from exudyn.geometry.modelDescription import ModelDescription
    geometryList = [geometries] if isinstance(geometries, Geometry) else list(geometries)
    if description is None and len(geometryList) == 1 and parts in ('parts', 'solids') and len(geometryList[0].Solids()):
        if fileName is not None and os.path.isfile(fileName):
            description = ModelDescription.Load(fileName, geometryList[0], pairs=pairs)
        else:
            description = ModelDescription(geometryList[0], parts=parts, pairs=pairs, pairOptions=pairOptions,
                                           material=material, materials=materials)
    if description is not None:
        if explode != 0.:
            description.view['explode'] = explode
        scene = GeometryScene(None, showNames=showNames, useColors=useColors, addEdges=addEdges,
                              description=description)
    else:
        scene = GeometryScene(geometryList, parts=parts, showNames=showNames, useColors=useColors, addEdges=addEdges)
        if explode != 0.:
            scene.options['explode'] = explode
    if scene.options['explode'] != 0.:
        scene.Update()
    if roles is not None:
        if not isinstance(roles, FaceRoles) or roles.geometry is not scene.geometries[0]:
            raise ValueError('GeometryViewer: roles must be a FaceRoles of the (first) geometry')
        scene.roles = roles
        if pairs is not None:
            roles.pairs = list(pairs)
    elif len(scene.geometries) == 1 and (parts == 'faces' or pairs is not None or description is not None):
        scene.roles = FaceRoles(scene.geometries[0], pairs=description.pairs if description is not None else pairs)
    if not UIWindowSuppressed('Renderer', 'GeometryViewer'):
        from exudyn.geometry.geometryDialog import RunDialog
        RunDialog(scene, title=title, fileName=fileName)
    _RolesFromScene(scene)
    return scene


def _RolesFromScene(scene):
    """the names, roles and couplings of the description into the FaceRoles of the scene"""
    d, fr = scene.description, scene.roles
    if d is None or fr is None:
        return
    for (i, e) in d.faces.items():
        if e.get('name') or e.get('role'):
            fr.SetFace(i, name=e.get('name') or None, role=e.get('role', ''))
    for (k, c) in enumerate(d.couplings):
        fr.SetPair(k, c)
