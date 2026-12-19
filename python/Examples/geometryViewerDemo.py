#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  exudyn.geometry: a set of parts built in the script - a link with two bores and rounded ends, an L profile,
#           a flange revolved from its cross section with a ring of holes, a cone, a torus, a sphere cut by a box -
#           described as text, with the bores named by a query and colored, shown in the GeometryViewer (a list of the
#           parts with show, transparent, color and an explosion view); give the name of a STEP file as argument to
#           show it instead. Without a window (EXUDYN_SUPPRESS_UI_WINDOW_OPEN), a raytraced image is written.
#           Needs netgen.occ: pip install netgen-mesher.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-19
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import sys
import os
import numpy as np
import exudyn as exu
import netgen.occ #noqa: F401 - exudyn.geometry needs netgen.occ
import exudyn.geometry as eg

pi = np.pi

if len(sys.argv) > 1 and sys.argv[1].lower().endswith(('.step', '.stp')):
    #a STEP file: one part per solid
    geometries = [eg.ImportSTEP(sys.argv[1])]
else:
    #a link with two bores and rounded ends
    a, b, t, r = 0.2, 0.04, 0.01, 0.006
    link = eg.Box([0, 0, 0], [a, b, t], name='link')
    for x in [0.02, a - 0.02]:
        link = link - eg.Cylinder([x, b/2, 0], [0, 0, 1], r, t)
    link = link.Fillet(link.Edges(direction=[0, 0, 1], inBox=([a - 1e-3, -1, -1], [1, 1, 1])), 0.015)
    link = link.Fillet(link.Edges(direction=[0, 0, 1], inBox=([-1, -1, -1], [1e-3, 1, 1])), 0.015)
    link.Faces(surfaceType='cylinder', radius=r).Expect(2).Name('bore').Color([0.9, 0.2, 0.2])

    #an L profile with named faces
    lProfile = eg.ExtrudePolygon([[0, 0], [0.06, 0], [0.06, 0.008], [0.008, 0.008], [0.008, 0.04], [0, 0.04]],
                                 height=0.25, origin=[0, 0.1, 0], normal=[1, 0, 0], xAxis=[0, 1, 0],
                                 edgeNames=['bottom', None, None, None, None, 'back'], name='L profile')

    #a flange: a cross section revolved about the z-axis, with a ring of six holes
    flange = eg.RevolvePolygon([[0.015, 0], [0.06, 0], [0.06, 0.01], [0.03, 0.01], [0.03, 0.04], [0.015, 0.04]],
                               normal=[0, -1, 0], xAxis=[1, 0, 0], axis=[0, 0, 1], name='flange')
    for k in range(6):
        phi = 2*pi*k/6
        flange = flange - eg.Cylinder([0.045*np.cos(phi), 0.045*np.sin(phi), 0], [0, 0, 1], 0.005, 0.01)
    flange = flange.Move([0.35, 0.05, 0])

    cone = eg.Cone([0.5, 0, 0], [0, 0, 1], 0.03, 0.01, 0.06, name='cone')
    torus = eg.Torus([0.5, 0.15, 0.02], [0, 0, 1], 0.04, 0.012, name='torus')
    halfSphere = eg.Sphere([0.62, 0.05, 0], 0.04, name='half sphere') * eg.Box([0.5, -0.1, 0], [0.8, 0.2, 0.1])
    geometries = [link, lProfile, flange, cone, torus, halfSphere]

for geo in geometries:
    print(geo.Describe(maxLines=5))
    print()

if 'EXUDYN_SUPPRESS_UI_WINDOW_OPEN' in os.environ:
    #no window: a raytraced image, with an explosion view
    fileName = os.path.join(exu.config.outputDirectory or '.', 'geometryViewerDemo.png')
    try:
        eg.RenderImage(geometries, fileName=fileName, parts='geometries' if len(geometries) > 1 else 'solids',
                       explode=0.3)
        print('image written to', fileName)
    except ImportError as e: #matplotlib writes the image
        print(e)
else:
    #the viewer: the list of the parts; a click on a name prints its query
    eg.GeometryViewer(geometries, parts='geometries' if len(geometries) > 1 else 'solids')
