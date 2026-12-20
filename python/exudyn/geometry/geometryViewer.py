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
from exudyn.geometry.geometryCore import Geometry, Selection, _pairCouplings

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = ['GeometryScene', 'RenderImage', 'FaceRoles', 'GeometryViewer']

#the named colors of the parts, given to the parts in turn and chosen in the dialog of GeometryViewer
_namedColors = {'steel blue': [0.55, 0.65, 0.80], 'orange': [0.85, 0.60, 0.40], 'green': [0.55, 0.78, 0.55],
                'violet': [0.80, 0.55, 0.75], 'yellow': [0.85, 0.80, 0.45], 'cyan': [0.50, 0.75, 0.80],
                'rose': [0.75, 0.50, 0.50], 'grey': [0.65, 0.65, 0.65], 'blue': [0.25, 0.40, 0.85],
                'red': [0.90, 0.25, 0.25], 'dark green': [0.20, 0.55, 0.25], 'purple': [0.55, 0.30, 0.70],
                'gold': [0.90, 0.70, 0.15], 'teal': [0.10, 0.60, 0.60], 'brown': [0.55, 0.35, 0.20],
                'pink': [0.95, 0.60, 0.75], 'olive': [0.55, 0.55, 0.20], 'navy': [0.15, 0.20, 0.50],
                'lime': [0.65, 0.90, 0.30], 'salmon': [0.95, 0.55, 0.45], 'sky': [0.55, 0.80, 0.95],
                'lavender': [0.75, 0.70, 0.95], 'sand': [0.85, 0.75, 0.60], 'dark grey': [0.35, 0.35, 0.35],
                'white': [0.95, 0.95, 0.95], 'black': [0.10, 0.10, 0.10]}
_partColors = [c + [1.] for c in list(_namedColors.values())[:-2]] #the parts in turn: not white and black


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
        self.SC.renderer.SendRedrawSignal() #a running render window takes the new graphics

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


#the roles of a face that FaceRoles and the dialog offer (the couplings of a pair: _pairCouplings)
_faceRoles = ['', 'RBE2', 'RBE3', 'FlexibleIE', 'fixed', 'load']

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
                   title='', fontSize=0, maxListedParts=200, pairs=None, roles=None):
    """show one or several geometries in the render window with a dialog of their parts, to check a geometry
    before it is used: a table of the parts, a row per part with show, transparent and color in columns (a click on
    a cell changes it), the names at the parts, and an explosion view; the parts are ground objects of a separate
    SystemContainer, so that the mouse selects them in the render window (their item names are the names of the
    parts); returns when the dialog or the window is closed; with parts='faces' and one geometry, a face selected in
    the render window (double click) selects its row and is named and given a FEM role in the table or below it, and
    the contact pairs are accepted with a coupling in a second table: 'print script' prints the lines for the script
    (FaceRoles)

    Args:
        geometries: a Geometry or a list of them
        parts: 'solids' (a part per solid), 'parts' (a part per part of an assembly), 'faces' (a part per face) or
            'geometries' (a part per geometry)
        showNames: if True, the names of the parts at their centers
        useColors: if True, the colors of the faces in the geometry, otherwise a color per part
        addEdges: if True, the edges of the B-rep as lines
        explode: the initial factor of the explosion view
        title: the title of the dialog
        fontSize: the font size of the dialog in points; 0: the size of the dialogs of Exudyn, with the display scaling
            and visualizationSettings.dialogs.fontScaling
        maxListedParts: the largest number of parts (and pairs) in the tables of the dialog; the other parts are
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
        a line 'geo.Solids(...)' or 'geo.Faces(...)' of a part is printed when its name is clicked in the table, to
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
    from tkinter import ttk
    import tkinter.font as tkFont
    from exudyn.misc.GUI import GetTkRootAndNewWindow, DialogScaling, DialogFontSize, DialogRowMetrics
    from exudyn.interactive import _pollEventsInTkCallback
    SC = scene.SC
    SC.renderer.Start()
    SC.renderer.ZoomAll()

    #the window with the display scaling of the dialogs of Exudyn
    [root, window, tkRuns] = GetTkRootAndNewWindow()
    window.title(title or 'GeometryViewer: ' + ', '.join(g.name or 'geometry' for g in scene.geometries))
    [_, fontFactor] = DialogScaling(root)
    font = tkFont.Font(root=root, size=fontSize if fontSize > 0 else DialogFontSize(fontFactor))
    boldFont = tkFont.Font(root=root, size=font.cget('size'), weight='bold')
    [rowHeight, _] = DialogRowMetrics(root, fontFactor)
    rowHeight = max(rowHeight, font.metrics('linespace') + 4)
    style = ttk.Style(window)
    style.configure('GeometryViewer.Treeview', font=font, rowheight=rowHeight)
    style.configure('GeometryViewer.Treeview.Heading', font=boldFont)
    checked = {True: '\u2611', False: '\u2610'}  #the check boxes in the cells
    em = font.measure('m')

    #the explosion and the names
    top = tk.Frame(window)
    top.pack(fill='x', padx=4, pady=4)
    tk.Label(top, text='explode', font=font).pack(side='left')
    explodeVar = tk.DoubleVar(value=scene.explode)

    def SetExplode(value):
        scene.explode = float(value)
        scene.Update()
    tk.Scale(top, from_=0., to=2., resolution=0.01, orient='horizontal', variable=explodeVar, command=SetExplode,
             length=16*em, font=font).pack(side='left')
    namesVar = tk.IntVar(value=int(scene.showNames))

    def SetNames():
        scene.showNames = bool(namesVar.get())
        scene.Update()
    tk.Checkbutton(top, text='names', variable=namesVar, command=SetNames, font=font).pack(side='left')

    def Table(parent, columns, headings, widths, height, showTree=True):
        """a ttk.Treeview with a vertical scroll bar; the first column is the tree column if showTree"""
        frame = tk.Frame(parent)
        frame.pack(fill='both', expand=True, padx=4, pady=2)
        tree = ttk.Treeview(frame, columns=columns, height=height, style='GeometryViewer.Treeview',
                            show='tree headings' if showTree else 'headings', selectmode='browse')
        bar = ttk.Scrollbar(frame, orient='vertical', command=tree.yview)
        tree.configure(yscrollcommand=bar.set)
        for (column, heading, width) in zip(['#0'] + list(columns) if showTree else columns, headings, widths):
            tree.heading(column, text=heading, anchor='w')
            tree.column(column, width=int(width*em), stretch=(width == max(widths)), anchor='w')
        tree.pack(side='left', fill='both', expand=True)
        bar.pack(side='right', fill='y')
        return tree

    def Popup(event, choices, Choose):
        """a menu of the choices at the mouse; Choose(choice) is called with the one taken"""
        menu = tk.Menu(window, tearoff=0, font=font)
        for c in choices:
            menu.add_command(label=c if c else '(none)', command=lambda c=c: Choose(c))
        menu.tk_popup(event.x_root, event.y_root)

    #the table of the parts: a row per part, the choices in columns; a click on a cell changes it
    fr = scene.roles
    colorNames = _namedColors
    columns = ['show', 'transparent', 'color'] + (['name', 'role'] if picking else [])
    listed = scene.parts[:maxListedParts]
    partTable = Table(window, columns, ['part', 'show', 'transparent', 'color', 'name', 'role'][:len(columns) + 1],
                      [22, 5, 8, 9, 16, 8][:len(columns) + 1], height=min(20, max(len(listed), 3)))
    colorOf = [min(colorNames, key=lambda k: cMath.norm(np.array(colorNames[k]) - np.array(p['color'][:3])))
               for p in listed]
    transparent = [False]*len(listed)

    def PartRow(i):
        p = scene.parts[i]
        values = [checked[p['show']], checked[transparent[i]], colorOf[i]]
        if picking:
            values += [fr.FaceName(i), fr.faces.get(i, {}).get('role', '')]
        partTable.item(str(i), values=values)
    for (i, p) in enumerate(listed):
        partTable.insert('', 'end', iid=str(i), text=p['name'])
        PartRow(i)

    def Changed(i):
        p = scene.parts[i]
        p['alpha'] = 0.3 if transparent[i] else 1.
        p['color'] = colorNames[colorOf[i]] + [1.]
        highlighted.pop(i, None)
        scene.Update([i])
        PartRow(i)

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
    def Pick(i, fromRenderer=False):
        #a face picked in the render window or in the table: highlighted, its row selected, its text printed
        picked['face'] = i
        Highlight([i])
        if i < len(listed):
            partTable.selection_set(str(i))
            partTable.see(str(i))
        nameVar.set(fr.FaceName(i))
        roleVar.set(fr.faces.get(i, {}).get('role', ''))
        pickText.configure(text=fr.FaceText(i))
        if fromRenderer:
            print(fr.FaceText(i))

    def PartClick(event):
        row = partTable.identify_row(event.y)
        if row == '' or partTable.identify_region(event.x, event.y) not in ('tree', 'cell'):
            return
        i = int(row)
        column = partTable.identify_column(event.x)
        name = 'part' if column == '#0' else columns[int(column[1:]) - 1]
        p = scene.parts[i]
        if name == 'part':
            PrintQuery(i)
            if picking:
                Pick(i)
        elif name == 'show':
            p['show'] = not p['show']
            Changed(i)
        elif name == 'transparent':
            transparent[i] = not transparent[i]
            Changed(i)
        elif name == 'color':
            def Choose(c):
                colorOf[i] = c
                Changed(i)
            Popup(event, colorNames, Choose)
        elif name == 'role':
            def ChooseRole(c):
                fr.SetFace(i, role=c)
                PartRow(i)
                if picked['face'] == i:
                    Pick(i)
            Popup(event, _faceRoles, ChooseRole)
        elif name == 'name':
            Pick(i)
            nameEntry.focus_set()
            nameEntry.select_range(0, 'end')
    partTable.bind('<ButtonRelease-1>', PartClick)

    #the picked face: its name and role
    if fr is not None and picking:
        pickFrame = tk.LabelFrame(window, text='face (double click in the render window, or click its row)', font=font)
        pickFrame.pack(fill='x', padx=4, pady=4)
        pickText = tk.Label(pickFrame, text='-', font=font, justify='left', anchor='w')
        pickText.grid(row=0, column=0, columnspan=5, sticky='w')
        tk.Label(pickFrame, text='name', font=font).grid(row=1, column=0)
        nameVar = tk.StringVar()
        nameEntry = tk.Entry(pickFrame, textvariable=nameVar, font=font, width=24)
        nameEntry.grid(row=1, column=1)
        tk.Label(pickFrame, text='role', font=font).grid(row=1, column=2)
        roleVar = tk.StringVar(value='')
        roleMenu = tk.OptionMenu(pickFrame, roleVar, *_faceRoles)
        roleMenu.configure(font=font)
        roleMenu['menu'].configure(font=font)
        roleMenu.grid(row=1, column=3)

        def SetFace(event=None):
            i = picked['face']
            if i is not None:
                fr.SetFace(i, name=nameVar.get() or None, role=roleVar.get())
                pickText.configure(text=fr.FaceText(i))
                if i < len(listed):
                    PartRow(i)
        nameEntry.bind('<Return>', SetFace)
        tk.Button(pickFrame, text='set', font=font, command=SetFace).grid(row=1, column=4)
        objectToPart = {int(o): k for (k, o) in enumerate(scene.groundObjects)}
        SC.visualizationSettings.interactive.advanced.selectionLeftMouseItemTypes = 2 #objects only

    #the table of the contact pairs: used, coupling, the pair; a click on a row shows its faces
    if fr is not None and fr.pairs:
        tk.Label(window, text='contact pairs: click "use" to accept, "coupling" to change, the row to show its faces',
                 font=font, anchor='w').pack(fill='x', padx=4)
        pairLines = scene.geometries[0].DescribePairs(fr.pairs, maxLines=maxListedParts).split('\n')
        listedPairs = fr.pairs[:maxListedParts]
        pairTable = Table(window, ['use', 'coupling', 'pair'], ['use', 'coupling', 'pair'], [4, 9, 60],
                          height=min(10, max(len(listedPairs), 2)), showTree=False)

        def PairRow(k):
            pairTable.item(str(k), values=[checked[k in fr.couplings],
                                           fr.couplings.get(k, fr.pairs[k]['coupling']), pairLines[k]])
        for k in range(len(listedPairs)):
            pairTable.insert('', 'end', iid=str(k))
            PairRow(k)
        chosen = {} #pair index -> coupling chosen while it is not used
        def PairClick(event):
            row = pairTable.identify_row(event.y)
            if row == '' or pairTable.identify_region(event.x, event.y) != 'cell':
                return
            k = int(row)
            column = pairTable.identify_column(event.x)
            coupling = fr.couplings.get(k, chosen.get(k, fr.pairs[k]['coupling']))
            if column == '#1':
                fr.SetPair(k, None if k in fr.couplings else coupling)
                PairRow(k)
            elif column == '#2':
                def Choose(c):
                    chosen[k] = c
                    if k in fr.couplings:
                        fr.SetPair(k, c)
                    pairTable.item(str(k), values=[checked[k in fr.couplings], c, pairLines[k]])
                Popup(event, _pairCouplings, Choose)
            if picking:
                Highlight(fr.pairs[k]['faces'])
        pairTable.bind('<ButtonRelease-1>', PairClick)

        def UseAll():
            for k in range(len(listedPairs)):
                fr.SetPair(k, fr.couplings.get(k, chosen.get(k, fr.pairs[k]['coupling'])))
                PairRow(k)

    bottom = tk.Frame(window)
    bottom.pack(fill='x', padx=4, pady=4)
    if fr is not None:
        tk.Button(bottom, text='print script', font=font, command=lambda: print(fr.Script())).pack(side='left')
        if fr.pairs:
            tk.Button(bottom, text='use all pairs', font=font, command=UseAll).pack(side='left')

    def SetAll(show):
        for p in scene.parts:
            p['show'] = show
        scene.Update()
        for i in range(len(listed)):
            PartRow(i)
    tk.Button(bottom, text='show all', font=font, command=lambda: SetAll(True)).pack(side='left')
    tk.Button(bottom, text='hide all', font=font, command=lambda: SetAll(False)).pack(side='left')

    closed = {'done': False}
    def Close():
        if not closed['done']:
            closed['done'] = True
            window.destroy()
    tk.Button(bottom, text='close', font=font, command=Close).pack(side='right')
    window.protocol('WM_DELETE_WINDOW', Close)

    #the event loop of the render window runs with that of the dialog, as in the SolutionViewer
    def Idle():
        if closed['done']:
            return
        if not SC.renderer.IsActive() or scene.mbs.GetRenderEngineStopFlag():
            Close()
            return
        SC.renderer.DoIdleTasks(0, pollEvents=_pollEventsInTkCallback)
        if fr is not None and picking:
            (_, itemType, index, _) = SC.renderer.GetItemSelection(resetSelection=True)
            if itemType == exudyn.ItemType.Object and int(index) in objectToPart:
                Pick(objectToPart[int(index)], fromRenderer=True) #a part is a face of the one geometry, by its id
        window.after(50, Idle)
    window.after(50, Idle)
    if tkRuns:
        window.wait_window()
    else:
        window.mainloop()
    SC.renderer.Stop()
    return scene
