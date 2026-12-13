#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The import of gmsh meshes (.msh, version 4 ASCII) with their physical groups as sets (the mixin
#           _GmshImportMixin of FEMmodel).
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-08
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
import numpy as np

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = []

#the element types of gmsh that ImportFromGmsh reads: the type of the FEMmodel and the permutation of the gmsh nodes
#to the node order of Abaqus (gmsh numbers the mid nodes of the edges in another order)
_gmshElementTypes = {4: ('Tet4', [0, 1, 2, 3]), 11: ('Tet10', [0, 1, 2, 3, 4, 5, 6, 7, 9, 8]),
                     5: ('Hex8', list(range(8))),
                     17: ('Hex20', [0, 1, 2, 3, 4, 5, 6, 7, 8, 11, 13, 9, 16, 18, 19, 17, 10, 12, 14, 15]),
                     6: ('Wedge6', list(range(6))), 18: ('Wedge15', [0, 1, 2, 3, 4, 5, 6, 9, 7, 12, 14, 13, 8, 10, 11]),
                     7: ('Pyramid5', list(range(5)))}
#the corners of the faces S1, S2, ... of the solid elements in the node order of Abaqus
_solidFaceCorners = {'Tet4': [[0, 1, 2], [0, 1, 3], [1, 2, 3], [0, 2, 3]],
                     'Hex8': [[0, 1, 2, 3], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]],
                     'Wedge6': [[0, 1, 2], [3, 4, 5], [0, 1, 4, 3], [1, 2, 5, 4], [2, 0, 3, 5]],
                     'Pyramid5': [[0, 1, 2, 3], [0, 1, 4], [1, 2, 4], [2, 3, 4], [3, 0, 4]]}
_solidFaceCorners.update({'Tet10': _solidFaceCorners['Tet4'], 'Hex20': _solidFaceCorners['Hex8'],
                          'Wedge15': _solidFaceCorners['Wedge6']})

def _GmshSections(fileName):
    """the sections of a gmsh .msh file as a dict {name: [lines]}, e.g. 'Nodes' with the lines between $Nodes and
    $EndNodes"""
    sections = {}
    with open(fileName, 'r') as file:
        current = None
        for line in file:
            line = line.strip()
            if line.startswith('$'):
                if line.startswith('$End'):
                    current = None
                else:
                    current = line[1:]
                    sections[current] = []
            elif current is not None:
                sections[current].append(line)
    return sections


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class _GmshImportMixin:
    """the import of gmsh meshes; a part of FEMmodel, which holds the data"""

    def ImportFromGmsh(self, fileName, verbose=False):
        """import the mesh of a gmsh file (.msh, version 4 ASCII): the nodes, the solid elements and the physical groups
        as sets - a group of volumes as an element set, a group of surfaces as a surface set (the faces of the solid
        elements with the corners of its triangles and quads) and a node set, a group of points or curves as a node
        set, by the names of the groups (else 'physical' + dimension + '_' + tag). The nodes are numbered from 0 in the
        order of the file, their tags in metaData['nodeLabels']; each block of solid elements of the file (an entity
        of gmsh) becomes one entry of elements, named 'volume' + tag; the mid nodes of the quadratic elements are put
        into the node order of Abaqus (C3D10, C3D20, C3D15). The existing nodes, elements, sets, materials and surface
        are replaced

        Args:
            fileName: the file name incl. path
            verbose: if True, some information on the import is printed

        Returns:
            the node positions as a numpy array, one row per node

        Example:
            fem = FEMmodel()
            fem.ImportFromGmsh('part.msh')
            fixed = fem.GetNodeSet('clamped') #a physical surface named clamped

        Note:
            the element types 4 (Tet4), 11 (Tet10), 5 (Hex8), 17 (Hex20), 6 (Wedge6), 18 (Wedge15) and 7 (Pyramid5);
            the 27-node hexahedra and 18-node prisms of gmsh (Mesh.SecondOrderIncomplete=0) are not read; a file of
            the binary format or of version 2 raises
        """
        name = 'FEMmodel.ImportFromGmsh'
        sections = _GmshSections(fileName)
        version = sections.get('MeshFormat', ['0 0 0'])[0].split()
        if not version[0].startswith('4') or version[1] != '0':
            raise ValueError(name + ': ' + fileName + ' is no gmsh file of version 4 ASCII (MeshFormat ' + ' '.join(version)
                             + '); write it with Mesh.MshFileVersion = 4.1 and Mesh.Binary = 0')
        physicalNames = {}
        for line in sections.get('PhysicalNames', [])[1:]:
            (dim, tag, text) = line.split(None, 2)
            physicalNames[(int(dim), int(tag))] = text.strip('"')
        #the physical tags of the entities: (dim, entity tag) -> [physical tags]
        entityGroups = {}
        lines = sections.get('Entities', [])
        if len(lines):
            counts = [int(v) for v in lines[0].split()]
            k = 1
            for dim in range(4):
                for _ in range(counts[dim]):
                    values = lines[k].split()
                    k += 1
                    first = 4 if dim == 0 else 7 #point: tag x y z; else tag and the bounding box
                    nPhysical = int(values[first])
                    entityGroups[(dim, int(values[0]))] = [int(v) for v in values[first + 1:first + 1 + nPhysical]]
        #the nodes
        lines = sections.get('Nodes', [])
        if len(lines) == 0:
            raise ValueError(name + ': ' + fileName + ' has no $Nodes')
        (numBlocks, numNodes) = [int(v) for v in lines[0].split()[:2]]
        tags = np.zeros(numNodes, dtype=int)
        positions = np.zeros((numNodes, 3))
        (k, n) = (1, 0)
        for _ in range(numBlocks):
            (dim, entity, parametric, count) = [int(v) for v in lines[k].split()]
            tags[n:n + count] = [int(v) for v in lines[k + 1:k + 1 + count]]
            positions[n:n + count] = [[float(v) for v in line.split()[:3]] for line in lines[k + 1 + count:k + 1 + 2*count]]
            (k, n) = (k + 1 + 2*count, n + count)
        nodeIndex = np.full(np.max(tags) + 1 if numNodes else 1, -1, dtype=int)
        nodeIndex[tags] = np.arange(numNodes)
        #the elements: the solid ones by block, the others (points, lines, triangles, quads) for the sets
        lines = sections.get('Elements', [])
        numBlocks = int(lines[0].split()[0]) if len(lines) else 0
        elementBlocks = []
        groupElements = {} #(3, physical tag) -> element numbers
        boundary = {} #(dim, physical tag) -> [node rows]
        (k, nElements) = (1, 0)
        for _ in range(numBlocks):
            (dim, entity, gmshType, count) = [int(v) for v in lines[k].split()]
            rows = np.array([[int(v) for v in line.split()] for line in lines[k + 1:k + 1 + count]], dtype=int)
            k += 1 + count
            groups = entityGroups.get((dim, entity), [])
            if dim == 3:
                if gmshType not in _gmshElementTypes:
                    raise ValueError(name + ': the solid elements of gmsh type ' + str(gmshType) + ' in ' + fileName
                                     + ' can not be imported; available: ' + ', '.join(str(t) + ' (' + v[0] + ')'
                                     for (t, v) in _gmshElementTypes.items()))
                (elementType, permutation) = _gmshElementTypes[gmshType]
                elementBlocks.append({'Name': 'volume' + str(entity), elementType: nodeIndex[rows[:, 1:][:, permutation]]})
                for group in groups:
                    groupElements.setdefault((3, group), []).extend(range(nElements, nElements + count))
                nElements += count
            elif len(groups):
                for group in groups:
                    boundary.setdefault((dim, group), []).append((gmshType, nodeIndex[rows[:, 1:]]))
        if nElements == 0:
            raise ValueError(name + ': ' + fileName + ' has no solid elements')
        self.nodes['Position'] = positions
        self.elements = elementBlocks
        self.surface = []
        (self.nodeSets, self.elementSets, self.surfaceSets) = ([], [], [])
        self.metaData['materials'] = []
        def SetName(dim, group):
            return physicalNames.get((dim, group), 'physical' + str(dim) + '_' + str(group))
        for ((dim, group), elements) in groupElements.items():
            self.AddElementSet(SetName(dim, group), elements)
        faceOf = {} #sorted corner nodes -> (element, face)
        if any(dim == 2 for (dim, group) in boundary):
            e = 0
            for block in self.elements:
                for (elementType, elements) in block.items():
                    if elementType == 'Name':
                        continue
                    for element in elements:
                        for (face, corners) in enumerate(_solidFaceCorners[elementType]):
                            faceOf[tuple(sorted(element[corners]))] = (e, face)
                        e += 1
        for ((dim, group), blocks) in boundary.items():
            setName = SetName(dim, group)
            self.AddNodeSet(setName, np.unique(np.concatenate([rows.ravel() for (gmshType, rows) in blocks])))
            if dim == 2:
                faces = []
                for (gmshType, rows) in blocks:
                    nCorners = 3 if gmshType in (2, 9, 20) else 4
                    for row in rows:
                        key = tuple(sorted(row[:nCorners]))
                        if key not in faceOf:
                            raise ValueError(name + ': a face of the physical surface ' + setName + ' in ' + fileName
                                             + ' is no face of a solid element')
                        faces.append(faceOf[key])
                self.AddSurfaceSet(setName, sorted(faces))
        self.metaData['nodeLabels'] = [str(t) for t in tags]
        self.VolumeToSurfaceElements(verbose)
        self._ConvertElementsLists2Numpy()
        self._ConvertSurfaceLists2Numpy()
        self.metaData['source'] = 'gmsh'
        if verbose: exu.Print(name + ': imported', numNodes, 'nodes,', nElements, 'elements in', len(elementBlocks), 'blocks; sets',
                              [entry['Name'] for entry in self.nodeSets], [entry['Name'] for entry in self.elementSets],
                              [entry['Name'] for entry in self.surfaceSets])
        return positions
