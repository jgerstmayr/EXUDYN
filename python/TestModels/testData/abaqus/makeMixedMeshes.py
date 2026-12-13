#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Writes the mesh files of femMixedMeshImportTest.py, with numpy only and independent of the mesh functions
#           of Exudyn: a block [0, 1] x [0, 0.2] x [0, 0.2] of cubic cells, 10 x 2 x 2 at level 1 and 20 x 4 x 4 at
#           level 2, as hexahedra, the cells in 0.4 < x < 0.6 split into two wedges each (extruded in z, the diagonal
#           alternating), the cells in 0.6 < x < 0.8 into six pyramids each about a node at the centre of the cell, so
#           that all faces between the types are the same quadrilaterals; the element sets hexa, wedges, pyramids, the
#           node sets clamped (x = 0) and tip (x = 1), a steel. Writes into the folder testData given as argument:
#           abaqus/blockMixedLevel1.inp and abaqus/blockMixedLevel2.inp (C3D8, C3D6, C3D5), and gmsh/blockMixed.msh
#           (level 1, version 4.1 ASCII, the element types 5, 6, 7, the physical groups of the sets).
#           Not a test model; run it only to write the files again.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-10
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import numpy as np
import sys, os

(L, b) = (1., 0.2)

def MixedMesh(level):
    """the nodes (one row per node, labels 1, 2, ... in this order), the elements per type as lists of node indices
    (from 0) in the node order of Abaqus, the node sets"""
    (nx, ny) = (10*level, 2*level)
    h = L/nx
    grid = lambda i, j, k: i + (nx + 1)*(j + (ny + 1)*k)
    nodes = [[i*h, j*h, k*h] for k in range(ny + 1) for j in range(ny + 1) for i in range(nx + 1)]
    elements = {'Hex8': [], 'Wedge6': [], 'Pyramid5': []}
    def Volume6(p):  #six times the volume of the tetrahedron p0, p1, p2, p3
        (p0, p1, p2, p3) = [np.array(nodes[i]) for i in p]
        return np.dot(np.cross(p1 - p0, p2 - p0), p3 - p0)
    for k in range(ny):
        for j in range(ny):
            for i in range(nx):
                c = [grid(i, j, k), grid(i + 1, j, k), grid(i + 1, j + 1, k), grid(i, j + 1, k)]
                hexa = c + [n + (nx + 1)*(ny + 1) for n in c] #C3D8: the bottom counterclockwise about +z, then the top
                xMid = (i + 0.5)*h
                if 0.4 < xMid < 0.6:
                    triangles = [[0, 1, 2], [0, 2, 3]] if (i + j) % 2 == 0 else [[0, 1, 3], [1, 2, 3]]
                    for t in triangles: #C3D6: the bottom triangle counterclockwise about +z, then the top
                        elements['Wedge6'].append([hexa[m] for m in t] + [hexa[m + 4] for m in t])
                elif 0.6 < xMid < 0.8:
                    nodes.append(list(np.mean([nodes[n] for n in hexa], axis=0)))
                    apex = len(nodes) - 1
                    for face in [[0, 1, 2, 3], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]]:
                        base = [hexa[m] for m in face]
                        if Volume6(base[0:2] + [base[3], apex]) < 0: #C3D5: the base counterclockwise seen from the apex
                            base = [base[0], base[3], base[2], base[1]]
                        elements['Pyramid5'].append(base + [apex])
                else:
                    elements['Hex8'].append(hexa)
    nodes = np.array(nodes)
    nodeSets = {'clamped': np.where(nodes[:, 0] == 0)[0], 'tip': np.where(np.abs(nodes[:, 0] - L) < 1e-12)[0]}
    return (nodes, elements, nodeSets)

abaqusTypes = {'Hex8': 'C3D8', 'Wedge6': 'C3D6', 'Pyramid5': 'C3D5'}
setNames = {'Hex8': 'hexa', 'Wedge6': 'wedges', 'Pyramid5': 'pyramids'}

def WriteAbaqus(fileName, level):
    (nodes, elements, nodeSets) = MixedMesh(level)
    lines = ['*Heading', '** ' + os.path.basename(fileName) + ': a block of hexahedra, wedges and pyramids, written by makeMixedMeshes.py for femMixedMeshImportTest.py',
             '**', '*Part, name=block', '*Node']
    lines += ['%d, %.12g, %.12g, %.12g' % (n + 1, *p) for (n, p) in enumerate(nodes)]
    label = 1
    for (elementType, rows) in elements.items():
        lines.append('*Element, type=' + abaqusTypes[elementType] + ', elset=' + setNames[elementType])
        for row in rows:
            lines.append(', '.join(str(v) for v in [label] + [n + 1 for n in row]))
            label += 1
    for (name, nodeSet) in nodeSets.items():
        lines.append('*Nset, nset=' + name)
        lines += [', '.join(str(n + 1) for n in nodeSet[i:i + 16]) for i in range(0, len(nodeSet), 16)]
    for name in setNames.values():
        lines += ['*Solid Section, elset=' + name + ', material=steel', ',']
    lines += ['*End Part', '**', '*Material, name=steel', '*Density', '7850.,', '*Elastic', '2.1e+11, 0.3']
    with open(fileName, 'w', newline='\n') as file:
        file.write('\n'.join(lines) + '\n')

def WriteGmsh(fileName, level):
    (nodes, elements, nodeSets) = MixedMesh(level)
    (lo, hi) = (np.min(nodes, axis=0), np.max(nodes, axis=0))
    box = ' '.join('%g' % v for v in list(lo) + list(hi))
    gmshTypes = {'Hex8': 5, 'Wedge6': 6, 'Pyramid5': 7}
    #the quads of the end faces as surfaces of gmsh: (name, x) -> the corners of the faces of the hexahedra there
    quads = {}
    for (name, x) in [('clamped', 0.), ('tip', L)]:
        quads[name] = [[n for n in row if abs(nodes[n, 0] - x) < 1e-12] for row in elements['Hex8']]
        quads[name] = [q for q in quads[name] if len(q) == 4]
        quads[name] = [[q[0], q[1], q[3], q[2]] for q in quads[name]] #the corners of a hexahedron face around the quad
    lines = ['$MeshFormat', '4.1 0 8', '$EndMeshFormat', '$PhysicalNames', '5']
    lines += ['3 %d "%s"' % (k + 1, name) for (k, name) in enumerate(setNames.values())]
    lines += ['2 4 "clamped"', '2 5 "tip"', '$EndPhysicalNames']
    lines += ['$Entities', '0 0 2 3', '1 ' + box + ' 1 4 0', '2 ' + box + ' 1 5 0']
    lines += ['%d ' % (k + 1) + box + ' 1 %d 0' % (k + 1) for k in range(3)]
    lines += ['$EndEntities', '$Nodes', '1 %d 1 %d' % (len(nodes), len(nodes)), '3 1 0 %d' % len(nodes)]
    lines += [str(n + 1) for n in range(len(nodes))]
    lines += ['%.12g %.12g %.12g' % tuple(p) for p in nodes]
    lines += ['$EndNodes', '$Elements']
    blocks = [(3, k + 1, gmshTypes[t], elements[t]) for (k, t) in enumerate(elements)]
    blocks += [(2, 1, 3, quads['clamped']), (2, 2, 3, quads['tip'])]
    nElements = sum(len(rows) for (_, _, _, rows) in blocks)
    lines.append('%d %d 1 %d' % (len(blocks), nElements, nElements))
    tag = 1
    for (dim, entity, gmshType, rows) in blocks:
        lines.append('%d %d %d %d' % (dim, entity, gmshType, len(rows)))
        for row in rows:
            lines.append(' '.join(str(v) for v in [tag] + [n + 1 for n in row]))
            tag += 1
    lines += ['$EndElements']
    with open(fileName, 'w', newline='\n') as file:
        file.write('\n'.join(lines) + '\n')

if __name__ == '__main__':
    folder = sys.argv[1]
    WriteAbaqus(os.path.join(folder, 'abaqus', 'blockMixedLevel1.inp'), 1)
    WriteAbaqus(os.path.join(folder, 'abaqus', 'blockMixedLevel2.inp'), 2)
    WriteGmsh(os.path.join(folder, 'gmsh', 'blockMixed.msh'), 1)
