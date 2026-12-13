#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Writes the Ansys archive files of ansysArchiveImportTest.py in the layout of CDWRITE (fixed-width NBLOCK
#           and EBLOCK of the format SOLID, CMBLOCK, MPDATA) from the meshes of FEMmodel.CreateBlockMesh:
#           blockTet10.cdb (SOLID187) and mixedTypes.cdb (SOLID186 and SOLID185 with their degenerate forms, a
#           MASS21 element, two materials) into the folder given as argument. Not a test model; run it only to write
#           the files again. The files are not written by Ansys.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-08
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import sys
import numpy as np
from exudyn.FEM import FEMmodel

def Real(x):
    """a real in the Fortran format e21.13e3: '-1.0000000000000E-001'"""
    if x == 0:
        return ' 0.0000000000000E+000'
    (mantissa, exponent) = ('%.13E' % x).split('E')
    return ('%s' % mantissa).rjust(16) + 'E' + exponent[0] + exponent[1:].rjust(3, '0')

def Integers(values, width=9):
    return ''.join(str(int(v)).rjust(width) for v in values)

def Ranges(numbers):
    """the numbers of a CMBLOCK, a run of consecutive numbers as the first and the negative last"""
    numbers = sorted(numbers)
    out, k = [], 0
    while k < len(numbers):
        j = k
        while j + 1 < len(numbers) and numbers[j + 1] == numbers[j] + 1:
            j += 1
        out += [numbers[k]] + ([-numbers[j]] if j > k else [])
        k = j + 1
    return out

def AnsysNodes(elementType, e):
    """the nodes of an element of the node order of Abaqus as SOLID187, SOLID186 or SOLID185, with repeated corners"""
    if elementType in ('Tet10', 'Tet4'):
        return list(e) if elementType == 'Tet10' else [e[0], e[1], e[2], e[2], e[3], e[3], e[3], e[3]]
    if elementType == 'Hex20' or elementType == 'Hex8':
        return list(e)
    if elementType == 'Wedge6':
        return [e[0], e[1], e[2], e[2], e[3], e[4], e[5], e[5]]
    if elementType == 'Pyramid5':
        return [e[0], e[1], e[2], e[3], e[4], e[4], e[4], e[4]]
    if elementType == 'Wedge15':
        return [e[0], e[1], e[2], e[2], e[3], e[4], e[5], e[5], e[6], e[7], e[2], e[8], e[9], e[10], e[5], e[11],
                e[12], e[13], e[14], e[14]]
    raise ValueError(elementType)

def AnsysNodesTet10As186(e):
    """a Tet10 as the degenerate SOLID186"""
    return [e[0], e[1], e[2], e[2], e[3], e[3], e[3], e[3], e[4], e[5], e[2], e[6], e[3], e[3], e[3], e[3],
            e[7], e[8], e[9], e[9]]

def Write(fileName, elementTypes, positions, elements, nodeComponents, elementComponents, materials):
    """elements: [(number, type number, material, nodes)], node numbers from 1"""
    lines = ['/COM,ANSYS RELEASE 2024 R1      BUILD 24.1      UP20231106',
             '/PREP7', '/NOPR', '/TITLE,', '*IF,_CDRDOFF,EQ,1,THEN', '_CDRDOFF=', '*ELSE',
             'NUMOFF,NODE,%9d' % len(positions), 'NUMOFF,ELEM,%9d' % len(elements), '*ENDIF', 'DOF,DELETE']
    for (number, ansysType) in elementTypes:
        lines.append('ET,%9d,%d' % (number, ansysType))
    lines.append('KEYOP,       1,  2,      1')
    lines += ['NBLOCK,6,SOLID,%10d,%10d' % (len(positions), len(positions)), '(3i9,6e21.13e3)']
    for (k, p) in enumerate(positions):
        p = list(p)
        while len(p) and p[-1] == 0: #Ansys leaves out the trailing zero coordinates
            p.pop()
        lines.append(Integers([k + 1, 0, 0]) + ''.join(Real(x) for x in p))
    lines.append('N,R5.3,LOC,       -1,')
    lines += ['EBLOCK,19,SOLID,%10d,%10d' % (len(elements), len(elements)), '(19i9)']
    for (number, typeNumber, material, nodes) in elements:
        header = [material, typeNumber, 1, 1, 0, 0, 0, 0, len(nodes), 0, number]
        lines.append(Integers(header + list(nodes[:8])))
        if len(nodes) > 8:
            lines.append(Integers(nodes[8:]))
    lines.append('       -1')
    for (material, (E, nu, rho)) in materials.items():
        lines += ['MPTEMP,R5.0, 1, 1,  0.00000000    ,',
                  'MPDATA,R5.0, 1,EX  ,%8d, 1,  %.8E,' % (material, E),
                  'MPTEMP,R5.0, 1, 1,  0.00000000    ,',
                  'MPDATA,R5.0, 1,PRXY,%8d, 1,  %.8f    ,' % (material, nu),
                  'MPTEMP,R5.0, 1, 1,  0.00000000    ,',
                  'MPDATA,R5.0, 1,DENS,%8d, 1,  %.5f    ,' % (material, rho)]
    for (kind, components) in (('NODE', nodeComponents), ('ELEM', elementComponents)):
        for (name, numbers) in components.items():
            values = Ranges(numbers)
            lines += ['CMBLOCK,%-8s,%s,%8d  ! users %s component definition' % (name, kind, len(values), kind.lower()),
                      '(8i10)']
            for k in range(0, len(values), 8):
                lines.append(Integers(values[k:k + 8], 10))
    lines += ['/GO', 'FINISH']
    with open(fileName, 'w', newline='\n') as file:
        file.write('\n'.join(lines) + '\n')

out = sys.argv[1]
#(1) a block of Tet10 as SOLID187, with a node component at x = 0 and an element component of the first elements
fem = FEMmodel()
fem.CreateBlockMesh(size=[0.4, 0.1, 0.1], divisions=[8, 2, 2], elementType='Tet10')
p = fem.nodes['Position'] - [0.2, 0.05, 0.05] #negative coordinates, which fill the width of the field
tets = fem.GetSolidElements()
elements = [(k + 1, 1, 1, list(e + 1)) for (k, e) in enumerate(tets)]
left = [n + 1 for n in fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])]
Write(out + '/blockTet10.cdb', [(1, 187)], p, elements, {'FIXED': left}, {'FIRST': list(range(1, 21))},
      {1: (2.1e11, 0.3, 7850.)})

#(2) the seven types side by side, each a block of its own, in two materials; a MASS21 element left out
positions, elements, offset, number = [], [], 0, 1
typeOf = {'Hex20': 1, 'Wedge15': 1, 'Tet10_186': 1, 'Hex8': 2, 'Wedge6': 2, 'Pyramid5': 2, 'Tet4': 2}
for (k, elementType) in enumerate(['Hex20', 'Wedge15', 'Tet10_186', 'Hex8', 'Wedge6', 'Pyramid5', 'Tet4']):
    mesh = FEMmodel()
    mesh.CreateBlockMesh(size=[0.1, 0.1, 0.1], divisions=[1, 1, 2], elementType=elementType.split('_')[0])
    positions += list(mesh.nodes['Position'] + [0.2*k, 0, 0])
    for e in mesh.elements[0][elementType.split('_')[0]]:
        nodes = AnsysNodesTet10As186(e) if elementType == 'Tet10_186' else AnsysNodes(elementType, e)
        elements.append((number, typeOf[elementType], 1 if k < 3 else 2, [n + 1 + offset for n in nodes]))
        number += 1
    offset += len(mesh.nodes['Position'])
elements.append((number, 3, 1, [1])) #MASS21 on node 1
Write(out + '/mixedTypes.cdb', [(1, 186), (2, 185), (3, 21)], positions, elements,
      {'ORIGIN': [1]}, {'QUADRATIC': [e[0] for e in elements if e[1] == 1], 'MASS': [number]},
      {1: (2.1e11, 0.3, 7850.), 2: (7.0e10, 0.33, 2700.)})
