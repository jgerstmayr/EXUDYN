#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Writes the gmsh files of gmshImportTest.py with the Python API of gmsh (pip install gmsh; 4.15.2 wrote
#           the files): blockTet10.msh and hexWedge.msh, version 4.1 ASCII, into the folder given as argument.
#           Not a test model; run it only to write the files again.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-08
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import gmsh, sys
out = sys.argv[1]
#(1) a block 0.4 x 0.1 x 0.1 of Tet10
gmsh.initialize(); gmsh.option.setNumber('General.Terminal', 0)
gmsh.model.add('blockTet10')
v = gmsh.model.occ.addBox(0, 0, 0, 0.4, 0.1, 0.1); gmsh.model.occ.synchronize()
surfs = gmsh.model.getBoundary([(3, v)], oriented=False)
def SurfAt(x):
    for (d, t) in surfs:
        c = gmsh.model.occ.getCenterOfMass(d, t)
        if abs(c[0] - x) < 1e-9: return t
gmsh.model.addPhysicalGroup(3, [v], name='solid')
gmsh.model.addPhysicalGroup(2, [SurfAt(0)], name='left')
gmsh.model.addPhysicalGroup(2, [SurfAt(0.4)], name='right')
pts = [t for (d, t) in gmsh.model.getEntities(0) if max(abs(a) for a in gmsh.model.getValue(0, t, [])) < 1e-12]
gmsh.model.addPhysicalGroup(0, pts, name='origin')
gmsh.option.setNumber('Mesh.MeshSizeMax', 0.08)
gmsh.model.mesh.generate(3); gmsh.model.mesh.setOrder(2)
gmsh.option.setNumber('Mesh.MshFileVersion', 4.1)
gmsh.write(out + '/blockTet10.msh'); gmsh.finalize()
#(2) a block of Hex20 beside a block of Wedge15, extruded in layers
gmsh.initialize(); gmsh.option.setNumber('General.Terminal', 0)
gmsh.model.add('hexWedge')
g = gmsh.model.geo
p = [g.addPoint(x, y, 0) for (x, y) in [(0, 0), (0.2, 0), (0.2, 0.1), (0, 0.1), (0.4, 0), (0.4, 0.1)]]
l = [g.addLine(p[0], p[1]), g.addLine(p[1], p[2]), g.addLine(p[2], p[3]), g.addLine(p[3], p[0]),
     g.addLine(p[1], p[4]), g.addLine(p[4], p[5]), g.addLine(p[5], p[2])]
s1 = g.addPlaneSurface([g.addCurveLoop([l[0], l[1], l[2], l[3]])])
s2 = g.addPlaneSurface([g.addCurveLoop([l[4], l[5], l[6], -l[1]])])
for c in l: g.mesh.setTransfiniteCurve(c, 3)
g.mesh.setTransfiniteSurface(s1); g.mesh.setRecombine(2, s1)
e1 = g.extrude([(2, s1)], 0, 0, 0.1, numElements=[2], recombine=True)
e2 = g.extrude([(2, s2)], 0, 0, 0.1, numElements=[2], recombine=True)
g.synchronize()
vols = [t for (d, t) in e1 + e2 if d == 3]
gmsh.model.addPhysicalGroup(3, [vols[0]], name='hexa')
gmsh.model.addPhysicalGroup(3, [vols[1]], name='wedges')
gmsh.model.addPhysicalGroup(2, [s1, s2], name='bottom')
gmsh.option.setNumber('Mesh.SecondOrderIncomplete', 1)
gmsh.model.mesh.generate(3); gmsh.model.mesh.setOrder(2)
gmsh.option.setNumber('Mesh.MshFileVersion', 4.1)
gmsh.write(out + '/hexWedge.msh'); gmsh.finalize()
