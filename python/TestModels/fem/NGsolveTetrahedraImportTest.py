#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The tetrahedra of FEMmodel.ImportMeshFromNGsolve (#3528): a box of steel glued to a cylinder of
#           aluminium, meshed by netgen; with meshOrder=1 the elements are 'Tet4', with meshOrder=2 'Tet10', both in
#           the node order of Abaqus C3D4 and C3D10 - the corners positively oriented, the mid nodes on the edges
#           0-1, 1-2, 2-0, 0-3, 1-3, 2-3 -, and elementSets has one set per material of the mesh; the same NGsolve
#           mesh imported twice with meshOrder=2 gives the same nodes, all used by the elements. The result is the
#           number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-16
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.FEM import FEMmodel
import numpy as np
import ngsolve as ngs
import netgen.occ as occ

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('NGsolveTetrahedraImportTest: FAILED: ' + message)
        failed += 1

def Mesh():
    """a box of steel, 1 x 0.5 x 0.3, and a cylinder of aluminium on its face x = 1"""
    box = occ.Box(occ.Pnt(0, 0, 0), occ.Pnt(1, 0.5, 0.3))
    box.mat('steel')
    cylinder = occ.Cylinder(occ.Pnt(1, 0.25, 0.15), occ.X, r=0.1, h=0.4)
    cylinder.mat('aluminium')
    return ngs.Mesh(occ.OCCGeometry(occ.Glue([box, cylinder])).GenerateMesh(maxh=0.2))

#the mid nodes of a Tet10 in the order of Abaqus C3D10
edges = [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)]
materials = {'steel': {'youngsModulus': 2.1e11, 'poissonsRatio': 0.3, 'density': 7850},
             'aluminium': {'youngsModulus': 7e10, 'poissonsRatio': 0.33, 'density': 2700}}

for meshOrder in [1, 2]:
    fem = FEMmodel()
    fem.ImportMeshFromNGsolve(Mesh(), materials=materials, meshOrder=meshOrder)
    elementType = 'Tet4' if meshOrder == 1 else 'Tet10'
    Check(len(fem.elements) == 1 and elementType in fem.elements[0], 'the element type ' + elementType)
    tets = fem.elements[0][elementType]
    points = fem.GetNodePositionsAsArray()
    exu.Print('meshOrder', meshOrder, ':', len(tets), elementType, 'elements,', len(points), 'nodes')

    #the corners positively oriented, as Abaqus C3D4 and C3D10
    (p0, p1, p2, p3) = (points[tets[:, k]] for k in range(4))
    volumes = np.einsum('ij,ij->i', np.cross(p1 - p0, p2 - p0), p3 - p0)/6
    Check(np.all(volumes > 0), 'the corners positively oriented')

    if meshOrder == 2: #each mid node is nearest to the middle of its own edge; on the cylinder it lies on the surface
        ownEdge = True
        for (k, (a, b)) in enumerate(edges):
            distances = [np.linalg.norm(points[tets[:, 4 + k]] - 0.5*(points[tets[:, i]] + points[tets[:, j]]), axis=1)
                         for (i, j) in edges]
            ownEdge = ownEdge and np.all(np.argmin(np.array(distances), axis=0) == k)
        Check(ownEdge, 'the mid nodes in the order of C3D10')

    #one element set per material, each element in one set, the sets on their side of the face x = 1
    sets = dict((elementSet['Name'], elementSet['ElementNumbers']) for elementSet in fem.elementSets)
    Check(sorted(sets) == ['aluminium', 'steel'], 'the element sets named by the materials')
    numbers = np.sort(np.concatenate(list(sets.values())))
    Check(np.array_equal(numbers, np.arange(len(tets))), 'each element in one element set')
    centers = (p0 + p1 + p2 + p3)/4
    Check(np.all(centers[sets['steel'], 0] < 1.) and np.all(centers[sets['aluminium'], 0] > 1.), 'the element sets')
    exu.Print('  element sets:', dict((name, len(value)) for (name, value) in sets.items()),
              ', volume of the corner tetrahedra', np.sum(volumes))

#the same NGsolve mesh imported twice: it is made second order once, no node without an element
mesh = Mesh()
(fem1, fem2) = (FEMmodel(), FEMmodel())
fem1.ImportMeshFromNGsolve(mesh, materials=materials, meshOrder=2)
fem2.ImportMeshFromNGsolve(mesh, materials=materials, meshOrder=2)
Check(fem1.NumberOfNodes() == fem2.NumberOfNodes(), 'the same nodes in the second import')
Check(len(np.unique(fem2.elements[0]['Tet10'])) == fem2.NumberOfNodes(), 'each node used by an element in the second import')
exu.Print('imported twice:', fem1.NumberOfNodes(), 'and', fem2.NumberOfNodes(), 'nodes')

exu.Print('failed checks:', failed)
u = failed
exu.Print('solution of NGsolveTetrahedraImportTest=', u)
exu.sys['testResult'] = u
