#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The node weights of an interface, FEMmodel.GetNodeWeightsFromSurfaceAreas: on the face of a Tet10 mesh
#           every node carries weight, the corners A/19 and the mid nodes 16A/57 of each 6-node triangle, the same for
#           the block mesh and the NGsolve import (where NGsolve is installed); Tet4 keeps A/3 per corner. A cantilever of Tet10 (Poisson's ratio 0,
#           so that pure bending is exact in the mesh) under a moment distributed by the RBE3 weights rotates its tip
#           face as the beam does, which the weights of the corner triangles alone missed by 5 percent. The result is
#           the rotation of the tip face over that of the beam plus the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-25
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.itemInterface import MaterialSolidBasic
from exudyn.FEM import FEMmodel
import numpy as np
from scipy.sparse.linalg import spsolve
try:
    import ngsolve as ngs
    import netgen.occ as occ
except ImportError:
    ngs = None #the NGsolve import is checked where NGsolve is installed

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidFEMInterfaceWeightsTest: FAILED: ' + message)
        failed += 1

#one cell of the block mesh: its face x = 1 is two triangles of area 1/2, split along a diagonal
for meshOrder in [1, 2]:
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[1, 1, 1], divisions=[1, 1, 1], elementType=('Tet4' if meshOrder == 1 else 'Tet10'))
    face = fem.GetNodesInPlane([1, 0, 0], [1, 0, 0])
    weights = np.sort(fem.GetNodeWeightsFromSurfaceAreas(face, normalizeWeights=False))
    if meshOrder == 1: #the corners of the diagonal in both triangles
        expected = [1/6, 1/6, 1/3, 1/3]
    else:              #corners, mid nodes of the edges of the face, mid node of the diagonal
        expected = [1/38, 1/38, 1/19, 1/19, 8/57, 8/57, 8/57, 8/57, 16/57]
    Check(np.allclose(weights, np.sort(expected), rtol=1e-14, atol=0), 'the weights of a cell face, meshOrder ' + str(meshOrder))

#the face x = 1 of a box 1 x 0.2 x 0.1, as block mesh and from NGsolve, both Tet10: every node weighted, the area, the centroid
def NGsolveMesh():
    return ngs.Mesh(occ.OCCGeometry(occ.Box(occ.Pnt(0, 0, 0), occ.Pnt(1, 0.2, 0.1))).GenerateMesh(maxh=0.05))
femBlock = FEMmodel()
femBlock.CreateBlockMesh(size=[1, 0.2, 0.1], divisions=[10, 4, 2], elementType='Tet10')
meshes = [('block mesh', femBlock)]
if ngs is not None:
    femNG = FEMmodel()
    femNG.ImportMeshFromNGsolve(NGsolveMesh(), density=1000, youngsModulus=1e9, poissonsRatio=0.3, meshOrder=2)
    meshes.append(('NGsolve', femNG))
for (name, fem) in meshes:
    face = fem.GetNodesInPlane([1, 0, 0], [1, 0, 0])
    weights = fem.GetNodeWeightsFromSurfaceAreas(face, normalizeWeights=False)
    centroid = weights @ fem.GetNodePositionsAsArray()[face]/np.sum(weights)
    exu.Print(name + ':', len(face), 'nodes on the face, area', np.sum(weights), ', centroid', centroid)
    Check(np.all(weights > 0), 'every node of the face weighted, ' + name)
    Check(abs(np.sum(weights) - 0.02) < 1e-15, 'the area of the face, ' + name)
    Check(np.max(np.abs(centroid - [1, 0.1, 0.05])) < 1e-14, 'the centroid of the face, ' + name)

#a cantilever 1 x 0.1 x 0.1 of Tet10, clamped at x = 0, a moment about z on the face x = L by the RBE3 weights
(L, h, E) = (1., 0.1, 1e9)
fem = FEMmodel()
fem.CreateBlockMesh(size=[L, h, h], divisions=[10, 2, 2], elementType='Tet10')
[M, K] = fem.ComputeMassAndStiffnessMatrices(MaterialSolidBasic(density=1000, youngsModulus=E, poissonsRatio=0))
positions = fem.GetNodePositionsAsArray()
n = fem.NumberOfNodes()
clamped = fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])
tip = np.array(fem.GetNodesInPlane([L, 0, 0], [1, 0, 0]))
free = np.setdiff1d(np.arange(3*n), np.concatenate([[3*i, 3*i + 1, 3*i + 2] for i in clamped]))
Kfree = K[free][:, free].tocsc()
rotationBeam = L/(E*h**4/12) #a unit moment

def TipRotation(weights):
    """the rotation about z of the tip face under a unit moment, both by the RBE3 weights"""
    y = positions[tip, 1] - np.sum(weights*positions[tip, 1])/np.sum(weights)
    J = np.sum(weights*y**2)
    f = np.zeros(3*n)
    f[3*tip] = -weights*y/J #the forces in x of a unit moment about z
    u = np.zeros(3*n)
    u[free] = spsolve(Kfree, f[free])
    return -np.sum(weights*y*u[3*tip])/J

rotation = TipRotation(fem.GetNodeWeightsFromSurfaceAreas(tip))
del fem.surface[0]['Trigs6'] #the corner triangles alone, the weights of the block mesh before
rotationCorners = TipRotation(fem.GetNodeWeightsFromSurfaceAreas(tip))
exu.Print('tip rotation over the beam: weights of the 6-node triangles', rotation/rotationBeam,
          ', of the corner triangles', rotationCorners/rotationBeam)
Check(abs(rotation/rotationBeam - 1) < 3e-3, 'the rotation of the tip face')
Check(abs(rotationCorners/rotationBeam - 1) > 10*abs(rotation/rotationBeam - 1), 'the corner triangles alone worse')

exu.Print('failed checks:', failed)
u = rotation/rotationBeam + failed
exu.Print('solution of solidFEMInterfaceWeightsTest=', u)
exu.sys['testResult'] = u
