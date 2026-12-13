#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  FEMmodel.VolumeToSurfaceElements: the surface triangles of blocks of Tet4, Tet10 and Hex8 elements -
#           their number, on the faces of the block and pointing outward, also for hexahedra of negative volume, the
#           6-node triangles of Tet10 with the mid nodes of their edges -, the same surface from the elements in two lists as from one, and a block of 24000
#           Tet4 in less than 3 s (the time grows linearly with the number of elements).
#           The result is the number of passed checks plus 1e-4 times the number of surface triangles.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-26
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.FEM import FEMmodel
import numpy as np
import time

testIsActive = exu.sys.get('testIsActive', False)

checks = {} #name: passed
nTrigs = 0  #the number of surface triangles of all cases, for the result

def Check(name, condition):
    checks[name] = bool(condition)
    if not condition:
        exu.Print('femVolumeToSurfaceTest: FAILED:', name)

def CheckBlockSurface(name, fem, size, divisions, checkOutward=True):
    """the triangles of the surface: their number, all on a face of the block, all pointing outward"""
    global nTrigs
    points = fem.GetNodePositionsAsArray()
    trigs = np.array(fem.GetSurfaceTriangles())
    nTrigs += len(trigs)
    (nx, ny, nz) = divisions
    Check(name + ': number of triangles', len(trigs) == 4*(nx*ny + ny*nz + nz*nx))
    corners = points[trigs]
    onFace = np.zeros(len(trigs), dtype=bool)
    for k in range(3):
        for bound in [0., size[k]]:
            onFace |= np.all(np.abs(corners[:, :, k] - bound) < 1e-12, axis=1)
    Check(name + ': on the faces of the block', np.all(onFace))
    normals = np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])
    outward = np.einsum('ij,ij->i', normals, corners.mean(axis=1) - 0.5*np.array(size)) > 0
    if checkOutward:
        Check(name + ": pointing outward", np.all(outward))
    return trigs

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#blocks of tetrahedra: the surface computed by CreateBlockMesh
size = [1.2, 0.8, 0.5]
divisions = (3, 2, 2)
for meshOrder in [1, 2]:
    fem = FEMmodel()
    fem.CreateBlockMesh(size=size, divisions=divisions, elementType=('Tet4' if meshOrder == 1 else 'Tet10'))
    trigs = CheckBlockSurface('Tet' + ('4' if meshOrder == 1 else '10'), fem, size, divisions)
    surface = fem.surface[0]
    if meshOrder == 2: #the mid nodes of the 6-node triangles are those of their edges
        points = fem.GetNodePositionsAsArray()
        trigs6 = np.array(surface['Trigs6'])
        mids = 0.5*(points[trigs6[:, [0, 1, 2]]] + points[trigs6[:, [1, 2, 0]]])
        Check('Tet10: Trigs6 corners are Trigs', np.all(trigs6[:, :3] == trigs))
        Check('Tet10: Trigs6 mid nodes', np.max(np.abs(points[trigs6[:, 3:]] - mids)) < 1e-12)
    else:
        Check('Tet4: no Trigs6', 'Trigs6' not in surface)

    #the same surface from the elements split into two lists
    elementType = 'Tet4' if meshOrder == 1 else 'Tet10'
    elements = np.array(fem.elements[0][elementType])
    n = len(elements)//3
    fem.elements = [{'Name': 'first', elementType: elements[:n]}, {'Name': 'second', elementType: elements[n:]}]
    fem.VolumeToSurfaceElements()
    trigsSplit = np.array(fem.GetSurfaceTriangles())
    Check(elementType + ': two element lists', set(map(tuple, trigsSplit.tolist())) == set(map(tuple, trigs.tolist())))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a block of Hex8: two triangles per quad
(nx, ny, nz) = (4, 3, 2)
nodeIndex = {}
positions = []
for k in range(nz + 1):
    for j in range(ny + 1):
        for i in range(nx + 1):
            nodeIndex[(i, j, k)] = len(positions)
            positions += [[i*size[0]/nx, j*size[1]/ny, k*size[2]/nz]]
hexes = []
for k in range(nz):
    for j in range(ny):
        for i in range(nx):
            hexes += [[nodeIndex[c] for c in [(i, j, k), (i+1, j, k), (i+1, j+1, k), (i, j+1, k),
                                              (i, j, k+1), (i+1, j, k+1), (i+1, j+1, k+1), (i, j+1, k+1)]]]
fem = FEMmodel()
fem.nodes = {'Position': np.array(positions)}
fem.elements = [{'Name': 'hexes', 'Hex8': np.array(hexes)}]
fem.VolumeToSurfaceElements()
CheckBlockSurface('Hex8', fem, size, (nx, ny, nz))
fem.elements = [{'Name': 'hexes', 'Hex8': np.array(hexes)[:, [4, 5, 6, 7, 0, 1, 2, 3]]}] #negatively oriented: top and bottom swapped
fem.VolumeToSurfaceElements()
CheckBlockSurface('Hex8 negative', fem, size, (nx, ny, nz))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a large block: the faces are counted by their nodes, the time grows linearly
fem = FEMmodel()
fem.CreateBlockMesh(size=size, divisions=(20, 20, 10), elementType='Tet4')
timeStart = time.time()
fem.VolumeToSurfaceElements()
duration = time.time() - timeStart
exu.Print('femVolumeToSurfaceTest: 24000 Tet4 in', round(duration, 3), 's')
CheckBlockSurface('Tet4 large', fem, size, (20, 20, 10))
Check('24000 Tet4 in less than 3 s', duration < 3.)

if not testIsActive:
    for (name, passed) in checks.items():
        print(name, passed)

u = float(sum(checks.values()) + 1e-4*nTrigs)
exu.Print('femVolumeToSurfaceTest: passed', sum(checks.values()), 'of', len(checks))
exu.Print('solution of femVolumeToSurfaceTest=', u)
exu.sys['testResult'] = u
