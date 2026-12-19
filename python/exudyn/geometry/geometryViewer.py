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
from exudyn.geometry.geometryCore import Geometry

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = ['GeometryScene', 'RenderImage', 'GeometryViewer']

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


def GeometryViewer(geometries, parts='solids', showNames=True, useColors=True, addEdges=True, explode=0.,
                   title='', fontSize=10, maxListedParts=200):
    """show one or several geometries in the render window with a dialog of their parts, to check a geometry
    before it is used: a list of the parts with show, transparent and color, the names at the parts, and an
    explosion view; the parts are ground objects of a separate SystemContainer, so that the mouse selects them in the
    render window (their item names are the names of the parts); returns when the dialog or the window is closed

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
        maxListedParts: the largest number of parts in the list of the dialog; the others are shown and switched
            with 'all'

    Returns:
        the GeometryScene, with the settings of the parts as they were at the end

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
            print("geo.Faces(near=[%.6g, %.6g, %.6g]).Expect(1)  #%s" % (c[0], c[1], c[2], p['name']))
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

    bottom = tk.Frame(root)
    bottom.pack(fill='x', padx=4, pady=4)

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
        root.after(200, CheckRenderer)
    root.after(200, CheckRenderer)
    root.mainloop()
    SC.renderer.Stop()
    return scene
