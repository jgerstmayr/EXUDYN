#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  exudyn.geometry on netgen.occ: an assembly built in the script (Assembly) of a shaft in a hub (pressed),
#           a bearing with a radial clearance, a plate under the shaft, a box beside the plate, a box touching it
#           along an edge only, a ball in a socket with clearance and a cone in a cup; ContactPairs against the
#           areas, gaps, axes and couplings of the drawing, with and without clearance, and on the glued assembly
#           (shared faces); the queries of Selection.Query selecting every entity again; FaceRoles giving the
#           script of names, roles and couplings, which is run on a copy of the assembly from ToDict; the
#           GeometryViewer without a window returning its FaceRoles. The result is the sum of the areas of the
#           touching pairs in cm^2 plus the number of pairs plus the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-19
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
import numpy as np
import os
import netgen.occ #noqa: F401 - needs netgen; the test suite skips the model without it
import exudyn.geometry as eg

pi = np.pi
testIsActive = exu.sys.get('testIsActive', False)   #True only while a runner runs this file
failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('geometryContactPairsTest: FAILED: ' + message)
        failed += 1

def Near(a, b, tol=1e-9):
    return np.max(np.abs(np.array(a, dtype=float) - np.array(b, dtype=float))) <= tol*max(1., np.max(np.abs(b)))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#the assembly: z is the axis of the shaft
r, c = 0.01, 0.0002 #the radius of the shaft, the radial clearance of the bearing
zAxis = [0, 0, 1]
shaft = eg.Cylinder([0, 0, -0.02], zAxis, r, 0.1, name='shaft')
hub = eg.Cylinder([0, 0, 0], zAxis, 0.03, 0.02, name='hub') - eg.Cylinder([0, 0, 0], zAxis, r, 0.02)
bearing = eg.Cylinder([0, 0, 0.04], zAxis, 0.03, 0.02, name='bearing') - eg.Cylinder([0, 0, 0.04], zAxis, r + c, 0.02)
plate = eg.Box([-0.05, -0.05, -0.03], [0.05, 0.05, -0.02], name='plate')
sideBox = eg.Box([0.05, -0.05, -0.03], [0.07, 0.05, -0.02], name='sideBox')       #touches the plate at x=0.05
edgeBox = eg.Box([0.05, 0.05, -0.02], [0.07, 0.07, 0.], name='edgeBox')           #touches the plate along an edge
ball = eg.Sphere([0.1, 0, 0], 0.01, name='ball')
socket = eg.Box([0.08, -0.02, -0.02], [0.12, 0.02, 0.], name='socket') - eg.Sphere([0.1, 0, 0], 0.0101)
cone = eg.Cone([0.2, 0, 0], zAxis, 0.02, 0.01, 0.02, name='cone')
cup = eg.Cylinder([0.2, 0, 0], zAxis, 0.03, 0.02, name='cup') - eg.Cone([0.2, 0, 0], zAxis, 0.02, 0.01, 0.02)
geometries = [shaft, hub, bearing, plate, sideBox, edgeBox, ball, socket, cone, cup]
asm = eg.Assembly(geometries, name='assembly')
Check([p['name'] for p in asm.Parts()] == [g.name for g in geometries], 'the parts of the assembly')
Check(all(len(p['solids']) == 1 for p in asm.Parts()), 'one solid per part')
Check(Near(asm.Volume(), sum(g.Volume() for g in geometries)), 'the volume of the assembly')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#the contact pairs, with the clearance of the bearing and the socket
pairs = asm.ContactPairs(clearance=0.0005)
exu.Print(asm.DescribePairs(pairs))
byNames = {tuple(sorted(p['names'])): p for p in pairs}
expected = {('hub', 'shaft'): ('cylindrical', 'tie', 0., 2*pi*r*0.02),
            ('plate', 'shaft'): ('planar', 'tie', 0., pi*r**2),
            ('plate', 'sideBox'): ('planar', 'tie', 0., 0.1*0.01),
            ('bearing', 'shaft'): ('cylindrical', 'revolute', c, None),
            ('ball', 'socket'): ('spherical', 'spherical', 0.0001, None),
            ('cone', 'cup'): ('conical', 'tie', 0., pi*(0.02 + 0.01)*np.sqrt(0.01**2 + 0.02**2))}
Check(sorted(byNames) == sorted(expected), 'the pairs: ' + str(sorted(byNames)))
for (names, (kind, coupling, gap, area)) in expected.items():
    p = byNames.get(names)
    if p is None:
        continue
    Check(p['kind'] == kind and p['coupling'] == coupling, str(names) + ': kind and coupling ' + p['kind'] + ', ' +
          p['coupling'])
    Check(abs(p['gap'] - gap) < 1e-12, str(names) + ': the gap ' + str(p['gap']))
    Check((area is None and p['area'] is None) or (area is not None and p['area'] is not None and
                                                   Near(p['area'], area, 1e-6)), str(names) + ': the area ' + str(p['area']))
    Check(all(asm._FaceSolids()[f] == [s] for (f, s) in zip(p['faces'], p['solids'])), str(names) + ': the faces of the solids')
p = byNames[('bearing', 'shaft')]
Check(Near(np.abs(p['axis']), zAxis) and Near(p['point'], [0, 0, 0.05]), 'the axis of the bearing for a revolute joint')
p = byNames[('plate', 'shaft')]
Check(Near(p['point'], [0, 0, -0.02]) and Near(np.abs(p['axis']), zAxis), 'the center of the planar pair')
touching = asm.ContactPairs()
Check(sorted(tuple(sorted(p['names'])) for p in touching) ==
      sorted(n for n in expected if expected[n][2] == 0.), 'the touching pairs without clearance')

#glued: the touching faces are shared by the two solids
glued = eg.Assembly([eg.Box([0, 0, 0], [0.1, 0.1, 0.1], name='a'), eg.Box([0.1, 0, 0], [0.2, 0.1, 0.1], name='b')],
                    glue=True)
gPairs = glued.ContactPairs()
Check(len(gPairs) == 1 and gPairs[0]['kind'] == 'shared' and gPairs[0]['faces'][0] == gPairs[0]['faces'][1] and
      Near(gPairs[0]['area'], 0.01), 'the shared face of the glued boxes')
Check(len(glued.Faces()) == 11, 'the glued boxes have 11 faces')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#the queries select every entity again
for kind in ['Solids', 'Faces', 'Edges']:
    for e in getattr(asm, kind)():
        Check(eval(e.Query('asm')).Ids() == e.Ids(), 'the query ' + e.Query('asm'))
Check(asm.Solids(name='hub').Query('asm') == "asm.Solids(name='hub').Expect(1)", 'the query by a unique name')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#the roles of faces and the couplings of pairs as script lines, run on a copy of the assembly
roles = eg.FaceRoles(asm, pairs=pairs, variable='geo')
hubOuter = asm.Faces(surfaceType='cylinder', radius=0.03, ofSolids=asm.Solids(name='hub')).Expect(1)
roles.SetFace(hubOuter, name='hubOuter', role='RBE3')
roles.SetFace(asm.Faces(normal=[0, 0, -1], ofSolids=asm.Solids(name='plate')).Expect(1), name='plateBottom',
              role='fixed')
for (k, p) in enumerate(pairs):
    roles.SetPair(k, p['coupling'])
script = roles.Script()
exu.Print(script)
geo = eg.FromDict(asm.ToDict())
namespace = {'geo': geo}
exec(script, namespace)
femRoles = namespace['femRoles']
Check(femRoles.get('hubOuter') == {'type': 'RBE3'} and femRoles.get('plateBottom') == {'type': 'fixed'},
      'the roles of the faces')
Check(len(geo.Faces(name='hubOuter')) == 1 and Near(geo.Faces(name='hubOuter').Radius(), 0.03), 'the named face')
revolute = femRoles.get('revolute1', {})
Check(Near(revolute.get('point', [1, 1, 1]), [0, 0, 0.05]), 'the point of the revolute coupling')
for (key, entry) in femRoles.items():
    for name in entry.get('faces', ()):
        Check(len(geo.Faces(name=name)) == 1, key + ': the face ' + name + ' is named by the script')
Check(sum(1 for e in femRoles.values() if 'faces' in e) == len(pairs), 'one entry per accepted pair')

#the viewer gives its FaceRoles; without a window (EXUDYN_SUPPRESS_UI_WINDOW_OPEN of the test suite) at once,
#run as a script after its window is closed
if os.environ.get('EXUDYN_SUPPRESS_UI_WINDOW_OPEN') or not testIsActive:
    scene = eg.GeometryViewer(asm, parts='faces', pairs=pairs, showNames=False)
    Check(isinstance(scene.roles, eg.FaceRoles) and len(scene.roles.pairs) == len(pairs) and
          len(scene.parts) == len(asm.Faces()), 'the FaceRoles of the viewer')

areaSum = sum(p['area'] for p in pairs if p['area'] is not None)
exu.Print('failed checks:', failed)
u = areaSum*1e4 + len(pairs) + failed
exu.Print('solution of geometryContactPairsTest=', u)
exu.sys['testResult'] = u
