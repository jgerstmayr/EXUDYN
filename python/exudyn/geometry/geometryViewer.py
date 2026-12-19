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
# Date:     2026-12-19
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import numpy as np
import exudyn.cMath as cMath #the math functions of the C++ code, the same bits on every platform

import exudyn
from exudyn.geometry.geometryCore import Geometry, Selection

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = ['GeometryScene', 'RenderImage', 'FaceRoles', 'GeometryViewer']

#the colors of the parts, in turn
_partColors = [[0.55, 0.65, 0.80, 1.], [0.85, 0.60, 0.40, 1.], [0.55, 0.78, 0.55, 1.], [0.80, 0.55, 0.75, 1.],
               [0.85, 0.80, 0.45, 1.], [0.50, 0.75, 0.80, 1.], [0.75, 0.50, 0.50, 1.], [0.65, 0.65, 0.65, 1.]]


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class GeometryScene:
    """the parts of one or several geometries as ground objects of their own SystemContainer, to be shown or rendered
    without a mesh; each part has a name, a color, a transparency, a visibility and a shift of the explosion view,
    and Update() writes them into the graphics of its ground object; used by GeometryViewer and RenderImage

    Args:
        geometries: a Geometry or a list of them
        parts: 'solids' (a part per solid; a geometry without solids is one part), 'parts' (a part per part of an
            assembly read from STEP, see Geometry.Parts; per solid without them), 'faces' (a part per face) or
            'geometries' (a part per geometry)
        showNames: if True, the name of each part is written at its center
        useColors: if True, the colors of the faces in the geometries; otherwise a color per part
        addEdges: if True, the edges of the B-rep as lines
        deflection, angle: of the tessellation, see Geometry.Tessellate; deflection default 1e-3 of the diagonal of
            each geometry; angle default 0.15, and 0.5 for more than 2000 faces

    Example:
        scene = GeometryScene(geo, parts='solids')
        scene.explode = 0.5
        scene.Update()
        image = scene.Image(fileName='parts.png')
    """

    def __init__(self, geometries, parts='solids', showNames=True, useColors=True, addEdges=True, deflection=None,
                 angle=None):
        if isinstance(geometries, Geometry):
            geometries = [geometries]
        for g in geometries:
            if not isinstance(g, Geometry):
                raise TypeError('GeometryScene: geometries must be a Geometry or a list of Geometry objects')
        if parts not in ('solids', 'parts', 'faces', 'geometries'):
            raise ValueError("GeometryScene: parts must be 'solids', 'parts', 'faces' or 'geometries'; got '" +
                             str(parts) + "'")
        self.geometries = list(geometries)
        self.showNames = showNames
        self.addEdges = addEdges
        self.useColors = useColors
        self.explode = 0.
        self.roles = None #the FaceRoles of GeometryViewer
        self.parts = [] #dict per part: name, geometry, faces (Selection), center, color, alpha, show
        for (k, g) in enumerate(self.geometries):
            gName = g.name or ('geometry ' + str(k))
            if parts == 'faces':
                selections = [(gName + ': face ' + str(i) + (" '" + f.Names()[0] + "'" if f.Names()[0] else ''), f)
                              for (i, f) in enumerate(g.Faces())]
            elif parts == 'parts' and len(g.Parts()):
                selections = [(gName + ': ' + p['instance'], g.Faces(ofSolids=p['solids'])) for p in g.Parts()]
            elif parts in ('solids', 'parts') and len(g.Solids()):
                selections = [(gName + ': ' + (s.Names()[0] or 'solid ' + str(i)), g.Faces(ofSolids=s))
                              for (i, s) in enumerate(g.Solids())]
            else:
                selections = [(gName, g.Faces())]
            for (name, faces) in selections:
                center = faces.Center() if len(faces) else np.zeros(3)
                self.parts.append({'name': name, 'geometry': g, 'faces': faces, 'center': center,
                                   'color': list(_partColors[len(self.parts) % len(_partColors)]), 'alpha': 1.,
                                   'show': True})
        allCenters = np.array([p['center'] for p in self.parts]) if self.parts else np.zeros((1, 3))
        boxes = np.array([np.array(g.BoundingBox()) for g in self.geometries])
        self.center = 0.5*(np.min(boxes[:, 0], axis=0) + np.max(boxes[:, 1], axis=0)) if len(boxes) else np.mean(allCenters, axis=0)
        self.size = float(cMath.norm(np.max(boxes[:, 1], axis=0) - np.min(boxes[:, 0], axis=0))) if len(boxes) else 1.
        if angle is None:
            #the angle sets the triangles of the small curved faces: 0.5 draws an assembly of 10000 faces with 350000
            #triangles in 20 s, 0.15 with 2.2 million in 120 s
            angle = 0.15 if sum(len(g.Faces()) for g in self.geometries) <= 2000 else 0.5
        self._tessellation = {'deflection': deflection, 'angle': angle}

        self.SC = exudyn.SystemContainer()
        self.mbs = self.SC.AddSystem()
        self.groundObjects = []
        for p in self.parts:
            self.groundObjects.append(self.mbs.CreateGround(name=_ItemName(p['name'], len(self.groundObjects)),
                                                            graphicsDataList=self._Graphics(p)))
        self.mbs.Assemble()
        v = self.SC.visualizationSettings
        v.general.drawWorldBasis = False
        v.general.showSolverInformation = False
        v.general.showSolverTime = False
        v.general.autoFitScene = True
        v.openGL.multiSampling = 4
        v.openGL.lineWidth = 1.5
        v.raytracer.multiSampling = 2

    def _Graphics(self, p):
        """the graphicsDataList of a part: its faces (shifted by the explosion), its edges and its name"""
        import exudyn.graphics as graphics
        if not p['show']:
            return []
        g = p['geometry']
        color = list(p['color'][:3]) + [p['alpha']]
        gData = g.GraphicsData(color=color, useColors=self.useColors and p['alpha'] == 1., faces=p['faces'],
                               addEdges=self.addEdges, deflection=self._tessellation['deflection'],
                               angle=self._tessellation['angle'])
        shift = self.explode*(p['center'] - self.center)
        if self.explode != 0.:
            gData = graphics.Move(gData, shift, np.eye(3))
        result = [gData]
        if self.showNames:
            result.append(graphics.Text(point=list(p['center'] + shift), text=p['name'], color=[0., 0., 0., 1.]))
        return result

    def Update(self, partIndices=None):
        """write name, color, transparency, visibility and explosion of the parts into their ground objects

        Args:
            partIndices: the indices of the parts to update; default all
        """
        indices = range(len(self.parts)) if partIndices is None else partIndices
        for i in indices:
            self.mbs.SetObjectParameter(self.groundObjects[i], 'VgraphicsData', self._Graphics(self.parts[i]))

    def Image(self, fileName='', size=[800, 600], modelRotation=None):
        """the scene raytraced without a window, as numpy array (height, width, 3); written to fileName if given
        (needs matplotlib); modelRotation is a 3x3 rotation matrix of the view, default a view from the front
        right above"""
        from exudyn.interactive import ShowImage
        if modelRotation is None:
            from exudyn.rigidBodyUtilities import RotationMatrixX, RotationMatrixZ
            modelRotation = RotationMatrixZ(0.15*np.pi) @ RotationMatrixX(0.35*np.pi) #z up, from the front right
        return ShowImage(self.SC, size=size, modelRotation=modelRotation, zoomAll=True, show=False,
                         fileName=fileName)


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


#the roles of a face and the couplings of a contact pair that FaceRoles and the dialog offer
_faceRoles = ['', 'RBE2', 'RBE3', 'FlexibleIE', 'fixed', 'load']
_pairCouplings = ['tie', 'revolute', 'cylindrical', 'spherical', 'planar', 'contact', 'interface', 'shared']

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


def GeometryViewer(geometries, parts='solids', showNames=True, useColors=True, addEdges=True, explode=0.,
                   title='', fontSize=10, maxListedParts=200, pairs=None, roles=None):
    """show one or several geometries in the render window with a dialog of their parts, to check a geometry
    before it is used: a list of the parts with show, transparent and color, the names at the parts, and an
    explosion view; the parts are ground objects of a separate SystemContainer, so that the mouse selects them in the
    render window (their item names are the names of the parts); returns when the dialog or the window is closed;
    with parts='faces' and one geometry, a face selected in the render window (double click) is named and given a
    FEM role in the dialog, and the contact pairs are accepted with a coupling: 'print script' prints the lines for
    the script (FaceRoles)

    Args:
        geometries: a Geometry or a list of them
        parts: 'solids' (a part per solid), 'parts' (a part per part of an assembly), 'faces' (a part per face) or
            'geometries' (a part per geometry)
        showNames: if True, the names of the parts at their centers
        useColors: if True, the colors of the faces in the geometry, otherwise a color per part
        addEdges: if True, the edges of the B-rep as lines
        explode: the initial factor of the explosion view
        title: the title of the dialog
        fontSize: the font size of the dialog
        maxListedParts: the largest number of parts (and pairs) in the lists of the dialog; the other parts are
            shown and switched with 'all'
        pairs: the contact pairs of Geometry.ContactPairs, listed in the dialog with their suggested coupling, to be
            accepted or changed; 'show' colors their two faces (with parts='faces')
        roles: a FaceRoles of the geometry to continue with; default a new one

    Returns:
        the GeometryScene, with the settings of the parts as they were at the end, and with parts='faces' or pairs
        its FaceRoles as scene.roles

    Example:
        import exudyn.geometry as eg
        geo = eg.ImportSTEP('engine.step')
        eg.GeometryViewer(geo, explode=0.2)

    Note:
        a line 'geo.Solids(...)' or 'geo.Faces(...)' of a part is printed when its name is clicked in the list, to
        be copied into the script; with EXUDYN_SUPPRESS_UI_WINDOW_OPEN set, nothing is opened and the scene is
        returned
    """
    from exudyn.basicUtilities import UIWindowSuppressed
    scene = GeometryScene(geometries, parts=parts, showNames=showNames, useColors=useColors, addEdges=addEdges)
    if explode != 0.:
        scene.explode = explode
        scene.Update()
    picking = parts == 'faces' and len(scene.geometries) == 1
    if roles is not None:
        if not isinstance(roles, FaceRoles) or roles.geometry is not scene.geometries[0]:
            raise ValueError('GeometryViewer: roles must be a FaceRoles of the (first) geometry')
        scene.roles = roles
        if pairs is not None:
            roles.pairs = list(pairs)
    elif picking or pairs is not None:
        scene.roles = FaceRoles(scene.geometries[0], pairs=pairs)
    if UIWindowSuppressed('Renderer', 'GeometryViewer'):
        return scene

    import tkinter as tk
    SC = scene.SC
    SC.renderer.Start()
    SC.renderer.ZoomAll()

    root = tk.Tk()
    root.title(title or 'GeometryViewer: ' + ', '.join(g.name or 'geometry' for g in scene.geometries))
    font = ('TkDefaultFont', fontSize)

    #the explosion and the global switches
    top = tk.Frame(root)
    top.pack(fill='x', padx=4, pady=4)
    tk.Label(top, text='explode', font=font).pack(side='left')
    explodeVar = tk.DoubleVar(value=scene.explode)

    def SetExplode(value):
        scene.explode = float(value)
        scene.Update()
    tk.Scale(top, from_=0., to=2., resolution=0.01, orient='horizontal', variable=explodeVar, command=SetExplode,
             length=200, font=font).pack(side='left')
    namesVar = tk.IntVar(value=int(scene.showNames))

    def SetNames():
        scene.showNames = bool(namesVar.get())
        scene.Update()
    tk.Checkbutton(top, text='names', variable=namesVar, command=SetNames, font=font).pack(side='left')

    #the list of the parts, scrollable
    frame = tk.Frame(root)
    frame.pack(fill='both', expand=True)
    canvas = tk.Canvas(frame, height=min(600, 26*min(len(scene.parts), maxListedParts) + 30))
    bar = tk.Scrollbar(frame, orient='vertical', command=canvas.yview)
    inner = tk.Frame(canvas)
    inner.bind('<Configure>', lambda e: canvas.configure(scrollregion=canvas.bbox('all')))
    canvas.create_window((0, 0), window=inner, anchor='nw')
    canvas.configure(yscrollcommand=bar.set)
    canvas.pack(side='left', fill='both', expand=True)
    bar.pack(side='right', fill='y')

    for (col, text) in enumerate(['part', 'show', 'transparent', 'color']):
        tk.Label(inner, text=text, font=font + ('bold',)).grid(row=0, column=col, sticky='w', padx=3)
    colorNames = {'blue': [0.55, 0.65, 0.80], 'orange': [0.85, 0.60, 0.40], 'green': [0.55, 0.78, 0.55],
                  'violet': [0.80, 0.55, 0.75], 'yellow': [0.85, 0.80, 0.45], 'cyan': [0.50, 0.75, 0.80],
                  'red': [0.90, 0.25, 0.25], 'grey': [0.65, 0.65, 0.65], 'white': [0.95, 0.95, 0.95]}
    variables = []

    def Changed(i):
        showVar, transparentVar, colorVar = variables[i]
        p = scene.parts[i]
        p['show'] = bool(showVar.get())
        p['alpha'] = 0.3 if transparentVar.get() else 1.
        p['color'] = colorNames[colorVar.get()] + [1.]
        scene.Update([i])

    def PrintQuery(i):
        #the line of a script that selects the part, printed to be copied
        p = scene.parts[i]
        faces = p['faces']
        names = ', '.join(sorted(set(n for n in faces.Names() if n))) or '-'
        c = faces.Center() if len(faces) else p['center']
        if parts == 'faces':
            print(faces.Query('geo') + '  #' + p['name'])
        elif parts == 'solids':
            print("geo.Solids(near=[%.6g, %.6g, %.6g]).Expect(1)  #%s; its faces are named: %s" %
                  (c[0], c[1], c[2], p['name'], names))
        else:
            print('#' + p['name'] + ': ' + str(len(faces)) + ' faces, named: ' + names)

    for (i, p) in enumerate(scene.parts[:maxListedParts]):
        showVar, transparentVar = tk.IntVar(value=1), tk.IntVar(value=0)
        colorVar = tk.StringVar(value=min(colorNames, key=lambda k: cMath.norm(np.array(colorNames[k]) -
                                                                                  np.array(p['color'][:3]))))
        variables.append((showVar, transparentVar, colorVar))
        tk.Button(inner, text=p['name'], font=font, anchor='w', relief='flat',
                  command=lambda i=i: PrintQuery(i)).grid(row=i + 1, column=0, sticky='w')
        tk.Checkbutton(inner, variable=showVar, command=lambda i=i: Changed(i)).grid(row=i + 1, column=1)
        tk.Checkbutton(inner, variable=transparentVar, command=lambda i=i: Changed(i)).grid(row=i + 1, column=2)
        tk.OptionMenu(inner, colorVar, *colorNames, command=lambda _, i=i: Changed(i)).grid(row=i + 1, column=3)

    #the picked face: its name and role; the contact pairs: their couplings
    fr = scene.roles
    highlighted = {} #part index -> color before
    def Highlight(indices):
        for (i, color) in highlighted.items():
            scene.parts[i]['color'] = color
            scene.Update([i])
        highlighted.clear()
        for i in indices:
            highlighted[i] = scene.parts[i]['color']
            scene.parts[i]['color'] = [0.9, 0.15, 0.15, 1.]
            scene.Update([i])
    picked = {'face': None}
    if fr is not None and picking:
        pickFrame = tk.LabelFrame(root, text='face (double click in the render window)', font=font)
        pickFrame.pack(fill='x', padx=4, pady=4)
        pickText = tk.Label(pickFrame, text='-', font=font, justify='left', anchor='w')
        pickText.grid(row=0, column=0, columnspan=5, sticky='w')
        tk.Label(pickFrame, text='name', font=font).grid(row=1, column=0)
        nameVar = tk.StringVar()
        tk.Entry(pickFrame, textvariable=nameVar, font=font, width=24).grid(row=1, column=1)
        tk.Label(pickFrame, text='role', font=font).grid(row=1, column=2)
        roleVar = tk.StringVar(value='')
        tk.OptionMenu(pickFrame, roleVar, *_faceRoles).grid(row=1, column=3)

        def SetFace():
            if picked['face'] is not None:
                fr.SetFace(picked['face'], name=nameVar.get() or None, role=roleVar.get())
                pickText.configure(text=fr.FaceText(picked['face']))
        tk.Button(pickFrame, text='set', font=font, command=SetFace).grid(row=1, column=4)

        def Pick(i):
            picked['face'] = i
            Highlight([i])
            nameVar.set(fr.FaceName(i))
            roleVar.set(fr.faces.get(i, {}).get('role', ''))
            pickText.configure(text=fr.FaceText(i))
            print(fr.FaceText(i))
        objectToPart = {int(o): k for (k, o) in enumerate(scene.groundObjects)}
        SC.visualizationSettings.interactive.advanced.selectionLeftMouseItemTypes = 2 #objects only

    if fr is not None and fr.pairs:
        pairFrame = tk.LabelFrame(root, text='contact pairs: use, coupling', font=font)
        pairFrame.pack(fill='both', padx=4, pady=4)
        pairLines = scene.geometries[0].DescribePairs(fr.pairs, maxLines=maxListedParts).split('\n')
        pairVariables = []

        def PairChanged(k):
            (useVar, couplingVar) = pairVariables[k]
            fr.SetPair(k, couplingVar.get() if useVar.get() else None)
        for (k, p) in enumerate(fr.pairs[:maxListedParts]):
            useVar = tk.IntVar(value=int(k in fr.couplings))
            couplingVar = tk.StringVar(value=fr.couplings.get(k, p['coupling']))
            pairVariables.append((useVar, couplingVar))
            tk.Checkbutton(pairFrame, variable=useVar, command=lambda k=k: PairChanged(k)).grid(row=k, column=0)
            tk.OptionMenu(pairFrame, couplingVar, *_pairCouplings, command=lambda _, k=k: PairChanged(k)).grid(row=k, column=1)
            if picking:
                tk.Button(pairFrame, text='show', font=font,
                          command=lambda p=p: Highlight(p['faces'])).grid(row=k, column=2)
            tk.Label(pairFrame, text=pairLines[k], font=font, anchor='w').grid(row=k, column=3, sticky='w')

        def AcceptAll():
            for (k, (useVar, couplingVar)) in enumerate(pairVariables):
                useVar.set(1)
                PairChanged(k)
        tk.Button(pairFrame, text='use all', font=font, command=AcceptAll).grid(row=len(pairVariables), column=0,
                                                                                columnspan=2)

    bottom = tk.Frame(root)
    bottom.pack(fill='x', padx=4, pady=4)
    if fr is not None:
        tk.Button(bottom, text='print script', font=font, command=lambda: print(fr.Script())).pack(side='left')

    def SetAll(show):
        for (i, p) in enumerate(scene.parts):
            p['show'] = show
            if i < len(variables):
                variables[i][0].set(int(show))
        scene.Update()
    tk.Button(bottom, text='show all', font=font, command=lambda: SetAll(True)).pack(side='left')
    tk.Button(bottom, text='hide all', font=font, command=lambda: SetAll(False)).pack(side='left')
    tk.Button(bottom, text='close', font=font, command=root.destroy).pack(side='right')

    def CheckRenderer():
        if not SC.renderer.IsActive() or scene.mbs.GetRenderEngineStopFlag():
            root.destroy()
            return
        if fr is not None and picking:
            (_, itemType, index, _) = SC.renderer.GetItemSelection(resetSelection=True)
            if itemType == exudyn.ItemType.Object and int(index) in objectToPart:
                Pick(objectToPart[int(index)]) #a part is a face of the one geometry, in the order of the ids
        root.after(200, CheckRenderer)
    root.after(200, CheckRenderer)
    root.mainloop()
    SC.renderer.Stop()
    return scene
