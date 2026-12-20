#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  exudyn.geometry: the faces of FEM interfaces, supports and loads, and the couplings of the contact pairs,
#           chosen by hand in the GeometryViewer. A small machine built in the script - a base plate, a bearing block
#           with radial clearance, a shaft with a pressed-on hub - is shown in the viewer: a double click on a face in
#           the render window selects its row in the tree of the parts, where it is named and given a role
#           ('RBE2', 'RBE3', 'FlexibleIE', 'fixed', 'load'); the contact pairs are listed by part pair with their
#           suggested couplings, to be changed. After the viewer is closed, the lines for the script are printed: a
#           query that names each face and the dict of the roles. Without a window (EXUDYN_SUPPRESS_UI_WINDOW_OPEN),
#           the same choices are made by FaceRoles in the script and its lines are printed and run on the geometry.
#           Needs netgen.occ (pip install netgen-mesher) and a Qt binding for the viewer (pip install PySide6-Essentials).
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-19
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import os
import exudyn as exu
import netgen.occ #noqa: F401 - exudyn.geometry needs netgen.occ
import exudyn.geometry as eg

#the machine: z is the axis of the shaft
r, c = 0.01, 0.0002 #the radius of the shaft, the radial clearance of the bearing
zAxis = [0, 0, 1]
plate = eg.Box([-0.06, -0.04, -0.03], [0.06, 0.04, -0.02], name='plate')
block = eg.Box([-0.03, -0.03, -0.02], [0.03, 0.03, 0.02], name='block') - eg.Cylinder([0, 0, -0.02], zAxis, r + c, 0.04)
shaft = eg.Cylinder([0, 0, -0.02], zAxis, r, 0.1, name='shaft')
hub = eg.Cylinder([0, 0, 0.05], zAxis, 0.03, 0.02, name='hub') - eg.Cylinder([0, 0, 0.05], zAxis, r, 0.02)
geo = eg.Assembly([plate, block, shaft, hub], name='machine')

#the contact pairs with their suggested couplings: the shaft turns in the block, the hub is pressed on the shaft
pairs = geo.ContactPairs(clearance=0.0005)
print(geo.DescribePairs(pairs))

if 'EXUDYN_SUPPRESS_UI_WINDOW_OPEN' in os.environ:
    #no window: the choices of the dialog made in the script
    roles = eg.FaceRoles(geo, pairs=pairs)
    roles.SetFace(geo.Faces(normal=[0, 0, -1], ofSolids=geo.Solids(name='plate')).Expect(1), name='plateBottom',
                  role='fixed')
    roles.SetFace(geo.Faces(surfaceType='cylinder', radius=0.03, ofSolids=geo.Solids(name='hub')).Expect(1),
                  name='hubOuter', role='RBE3')
    for (k, p) in enumerate(pairs):
        roles.SetPair(k, p['coupling'])
else:
    #the viewer: double click a face in the render window, name it and give it a role in the tree of the dialog;
    #change the couplings in the tab of the pairs; the lines below are printed when it is closed
    scene = eg.GeometryViewer(geo, pairs=pairs, explode=0.3)
    roles = scene.roles

script = roles.Script()
print(script)

#the lines run on the geometry: the faces are named, femRoles holds the roles and the couplings
namespace = {'geo': geo}
exec(script, namespace)
print('femRoles =', namespace['femRoles'])
