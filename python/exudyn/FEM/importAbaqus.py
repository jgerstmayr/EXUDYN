#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The import of Abaqus input files and of the matrices of *MATRIX OUTPUT: the keyword parser and the methods
#           of FEMmodel (the mixin _AbaqusImportMixin).
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting); Stefan Holzinger (Original co-implementation of the Abaqus import utilities)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2020-03-10 (created as FEM.py), 2026-12-08 (the Abaqus import in a file of its own)
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
import numpy as np
from .mesh import _ConvertHexToTrigs, _ConvertTetToTrigs, _ConvertWedgeToTrigs

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = []

#the element types of Abaqus that ImportFromAbaqusInputFile reads: the type of the FEMmodel, the number of nodes
_abaqusElementTypes = {'C3D4': ('Tet4', 4), 'C3D10': ('Tet10', 10), 'C3D10H': ('Tet10', 10), 'C3D10MH': ('Tet10', 10),
                       'C3D10HS': ('Tet10', 10), 'C3D8': ('Hex8', 8), 'C3D8R': ('Hex8', 8), #R: reduced integration
                       'C3D20': ('Hex20', 20), 'C3D20R': ('Hex20', 20), 'C3D6': ('Wedge6', 6), 'C3D15': ('Wedge15', 15),
                       'C3D5': ('Pyramid5', 5)}

def _AbaqusKeywords(fileName, includedFrom=None):
    """the keywords of an Abaqus input file as a list of (keyword, options, data, line): the keyword in lower case
    (e.g. 'node', 'end part'), its options as a dict with the keys in lower case ('generate': True for a flag), its data
    lines and its line, 'file:number' in an included file; comment lines (**) are left out; the keywords and data lines
    of a file of *Include, input=... (relative to the directory of the including file) take the place of *Include, its
    data lines before its first keyword those of the keyword before *Include"""
    import os
    if includedFrom is not None and not os.path.isfile(fileName):
        raise ValueError("ImportFromAbaqusInputFile: the file " + fileName + " of *Include in " + includedFrom + " does not exist")
    with open(fileName, 'r') as file:
        fileLines = file.readlines()
    keywords = []
    for (k, text) in enumerate(fileLines):
        text = text.strip()
        if text == '' or text.startswith('**'):
            continue
        if text.startswith('*'):
            parts = [part.strip() for part in text[1:].split(',')]
            options = {}
            for part in parts[1:]:
                if '=' in part:
                    (key, value) = part.split('=', 1)
                    options[key.strip().lower()] = value.strip()
                elif part != '':
                    options[part.lower()] = True
            keyword = ' '.join(parts[0].lower().split())
            line = k + 1 if includedFrom is None else os.path.basename(fileName) + ':' + str(k + 1)
            if keyword == 'include':
                inputFile = str(options.get('input', '')).strip('"\'')
                included = _AbaqusKeywords(os.path.join(os.path.dirname(fileName), inputFile), fileName)
                if len(included) and included[0][0] == '': #data lines of the keyword before *Include
                    if len(keywords) == 0:
                        raise ValueError("ImportFromAbaqusInputFile: the file of *Include in line " + str(line) + " of "
                                         + fileName + " starts with data lines, but no keyword is before *Include")
                    keywords[-1][2].extend(included.pop(0)[2])
                keywords += included
            else:
                keywords.append((keyword, options, [], line))
        else:
            if len(keywords) == 0: #data lines of an included file before its first keyword
                keywords.append(('', {}, [], k + 1))
            keywords[-1][2].append(text)
    return keywords

def _AbaqusIntegers(text, line, fileName):
    """the integers of the comma separated text of the data of the keyword in line"""
    try:
        return [int(v) for v in text.split(',') if v.strip() != '']
    except ValueError:
        raise ValueError("ImportFromAbaqusInputFile: expected integers in the data of the keyword in line " + str(line)
                         + " of " + fileName) from None

def _AbaqusInstancePositions(positions, data, line, fileName):
    """the node positions of an instance: the translation of its first data line, then the rotation of its second data
    line, by the angle in degrees about the axis from point a to point b (a1, a2, a3, b1, b2, b3, angle), as Abaqus
    applies them"""
    try:
        rows = [[float(v) for v in row.split(',') if v.strip() != ''] for row in data[:2]]
    except ValueError:
        raise ValueError("ImportFromAbaqusInputFile: expected numbers in the transformation of the *Instance in line "
                         + str(line) + " of " + fileName) from None
    if len(rows) and len(rows[0]) != 3 or len(rows) > 1 and len(rows[1]) != 7:
        raise ValueError("ImportFromAbaqusInputFile: the *Instance in line " + str(line) + " of " + fileName + " needs a "
                         "translation of 3 values and a rotation of 7 values (two points of the axis and the angle in degrees)")
    positions = np.array(positions, dtype=float)
    if len(rows):
        positions = positions + np.array(rows[0])
    if len(rows) > 1:
        (a, b, angle) = (np.array(rows[1][0:3]), np.array(rows[1][3:6]), rows[1][6]*np.pi/180)
        axis = (b - a)/np.sqrt(np.sum((b - a)**2))
        K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
        R = np.eye(3) + exu.cMath.sin(angle)*K + (1 - exu.cMath.cos(angle))*(K @ K) #Rodrigues
        positions = a + (positions - a) @ R.T
    return positions


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class _AbaqusImportMixin:
    """the import of meshes, materials and matrices from Abaqus files; a part of FEMmodel, which holds the data"""

    def ImportFromAbaqusInputFile(self, fileName, typeName='Part', name='Part-1', verbose=False,
                                  createSurfaceTrigs=True, surfaceTrigsAll=False):
        """import the mesh of one part or instance, or of all instances of the assembly, of an Abaqus input file: the
        nodes, the element blocks (several, also of different types), and the node sets (*Nset), element sets (*Elset)
        and element surfaces (*Surface) as the sets of the FEMmodel (AddNodeSet, AddElementSet, AddSurfaceSet). The
        nodes and elements are numbered from 0 in the order of the file, whatever their labels; each *Element block
        becomes one entry of elements, so that the element numbers of the sets count the elements of all blocks in the
        order of the file (the rows of GetSolidElements() for a mesh of one type); the faces S1, S2, ... of Abaqus are
        the local faces 0, 1, ... of the surface sets, the numbering of GetSolidElementFaces. The files of *Include are
        read in its place. A file without *Part and *Instance is read as one mesh. The materials (*Material with
        *Elastic and *Density) of the *Solid Section of the elements are stored as MaterialSolidBasic per element set
        (SetMaterial), as one material of the mesh if one material covers all elements; the labels of the nodes in
        metaData['nodeLabels'] (instance.label for an assembly), which map the matrices of *MATRIX OUTPUT,
        FORMAT=MATRIX INPUT. The existing nodes, elements, sets, materials and surface are replaced

        Args:
            fileName: file name incl. path
            typeName: 'Part', 'Instance' or 'Assembly': 'Part' reads the mesh of a part in the coordinates of the part,
                with the sets of the assembly that refer to an instance of it; 'Instance' the mesh of an instance (its
                own or that of its part), placed by the translation and rotation of the instance, with the sets of the
                assembly that refer to it; 'Assembly' the meshes of all instances one after the other, placed, their
                sets named instance.set as in Abaqus, and the sets of the assembly - the instances are not joined:
                MergeCoincidentNodes joins matching faces, TieSurfaces ties others
            name: the name of the part or instance; if no block of typeName has this name, the first one is read;
                not used for 'Assembly'
            verbose: use True for some debug information
            createSurfaceTrigs: if True, triangles are created for visualization (triangles both for Tet and Hex elements)
            surfaceTrigsAll: if False, visualization triangles are created at the surface; if True, surface triangles are created also for interior elements

        Returns:
            the node positions as a numpy array, one row per node

        Note:
            the element types C3D4, C3D10 (also H, MH, HS), C3D8(R), C3D20(R), C3D6, C3D15 and C3D5; *Surface of type
            ELEMENT; the internal sets of Abaqus (option internal) only through the surfaces built from them and as
            the element set of a *Solid Section; isotropic *Elastic only (another type gives a warning and no
            material); a mesh of several types, e.g. of C3D8, C3D6 and C3D5, gives one entry of elements per
            *Element block and is computed as it is by ComputeMassAndStiffnessMatrices and CreateSolidFEM, with the
            default rules of the types: C3D8R as C3D8, C3D20 as C3D20R unless enforceFullIntegration is given
        """
        keywords = _AbaqusKeywords(fileName)
        if verbose: exu.Print("ImportFromAbaqusInputFile: read", len(keywords), "keywords from", fileName)
        kind = typeName.lower()
        if kind not in ('part', 'instance', 'assembly'):
            raise ValueError("ImportFromAbaqusInputFile: typeName must be 'Part', 'Instance' or 'Assembly', but is " + repr(typeName))

        #the blocks of the parts and instances: (name, options, data, first, last) by the keyword
        blocks = {'part': [], 'instance': []}
        for (i, (keyword, options, data, line)) in enumerate(keywords):
            if keyword in blocks:
                last = next((j for j in range(i + 1, len(keywords)) if keywords[j][0] == 'end ' + keyword), len(keywords))
                blocks[keyword].append((options.get('name', ''), options, data, line, i + 1, last))
        def Mesh(block):
            """the keywords of the mesh of a part or of an instance, which is its own or the one of its part"""
            entries = keywords[block[4]:block[5]]
            if block in blocks['instance'] and not any(entry[0] == 'node' for entry in entries):
                parts = [part for part in blocks['part'] if part[0].lower() == str(block[1].get('part', '')).lower()]
                if len(parts) == 0:
                    raise ValueError("ImportFromAbaqusInputFile: the *Instance " + block[0] + " in line " + str(block[3])
                                     + " refers to the part " + str(block[1].get('part', '')) + ", which is not defined")
                entries = keywords[parts[0][4]:parts[0][5]]
            return entries
        def Placed(block):
            """the placement of the node positions of an instance"""
            return lambda positions: _AbaqusInstancePositions(positions, block[2], block[3], fileName)
        assemblyKeywords = [] #the keywords of the sets outside the parts and instances
        inBlock = False
        for entry in keywords:
            if entry[0] in ('part', 'instance'):
                inBlock = True
            elif entry[0] in ('end part', 'end instance'):
                inBlock = False
            elif not inBlock and entry[0] in ('nset', 'elset', 'surface'):
                assemblyKeywords.append(entry)

        #the meshes: (prefix of the keys, prefix of the names, keywords, placement); the keywords of the assembly with
        #the prefix of their instance, and the instances whose names are stripped from 'instance.label' in a single mesh
        meshes = []
        assembly = [] #(prefix, keyword entry, from other instances possibly)
        stripped = set()
        if len(blocks['part']) + len(blocks['instance']) == 0:
            if kind == 'assembly':
                raise ValueError("ImportFromAbaqusInputFile: found no *Instance in " + fileName)
            meshes.append(('', '', keywords, None)) #a file of one mesh
        elif kind == 'assembly':
            if len(blocks['instance']) == 0:
                raise ValueError("ImportFromAbaqusInputFile: found no *Instance in " + fileName)
            for block in blocks['instance']:
                meshes.append((block[0].lower() + '.', block[0] + '.', Mesh(block), Placed(block)))
            for entry in assemblyKeywords:
                instance = str(entry[1].get('instance', '')).lower()
                assembly.append((instance + '.' if instance != '' else '', entry, False))
        else:
            if len(blocks[kind]) == 0:
                raise ValueError("ImportFromAbaqusInputFile: did not find keyword '*" + typeName + "'")
            chosen = [block for block in blocks[kind] if block[0].lower() == name.lower()]
            block = chosen[0] if len(chosen) else blocks[kind][0]
            if verbose: exu.Print("read *" + typeName + ", name=" + block[0])
            meshes.append(('', '', Mesh(block), Placed(block) if kind == 'instance' else None))
            if kind == 'instance':
                stripped = {block[0].lower()}
            else:
                stripped = {instance[0].lower() for instance in blocks['instance']
                            if str(instance[1].get('part', '')).lower() == block[0].lower()}
            #the sets of the assembly with instance= one of these instances, and its surfaces without instance= whose
            #sets and labels are all those of these instances
            for entry in assemblyKeywords:
                if str(entry[1].get('instance', '')).lower() in stripped:
                    assembly.append(('', entry, False))
                elif entry[0] == 'surface' and 'instance' not in entry[1] and len(stripped):
                    assembly.append(('', entry, True))

        #the nodes and the elements, by the keys prefix + label
        nodeIndex = {} #key -> node number
        nodes = []
        elementIndex = {} #key -> element number
        elementBlocks = []
        elementSets = {} #key -> (name, numbers, internal), with the sets of the *Element blocks
        for (prefix, namePrefix, entries, Place) in meshes:
            first = len(nodes)
            for (keyword, options, data, line) in entries:
                if keyword == 'node':
                    for (k, row) in enumerate(data):
                        values = [v for v in row.split(',') if v.strip() != '']
                        if len(values) < 4:
                            raise ValueError("ImportFromAbaqusInputFile: expected a node label and 3 coordinates in the data "
                                             "of the *Node in line " + str(line) + " of " + fileName)
                        nodeIndex[prefix + str(int(values[0]))] = len(nodes)
                        nodes.append([float(v) for v in values[1:4]])
                elif keyword == 'element':
                    typeAbaqus = str(options.get('type', '')).upper()
                    if typeAbaqus not in _abaqusElementTypes:
                        raise ValueError("ImportFromAbaqusInputFile: element type '" + typeAbaqus + "' in line " + str(line)
                                         + " can not be imported; available: " + ', '.join(_abaqusElementTypes))
                    (elementType, nNodes) = _abaqusElementTypes[typeAbaqus]
                    values = _AbaqusIntegers(' '.join(data).replace(' ', ','), line, fileName)
                    if len(values) % (nNodes + 1) != 0:
                        raise ValueError("ImportFromAbaqusInputFile: the *Element block in line " + str(line) + " needs "
                                         + str(nNodes) + " node labels per element")
                    rows = np.array(values, dtype=int).reshape(-1, nNodes + 1)
                    try:
                        connectivity = np.array([[nodeIndex[prefix + str(label)] for label in row[1:]] for row in rows], dtype=int)
                    except KeyError as error:
                        raise ValueError("ImportFromAbaqusInputFile: the *Element block in line " + str(line)
                                         + " refers to node " + str(error)[len(prefix) + 1:-1] + ", which is not defined before it") from None
                    elementsBefore = len(elementIndex)
                    for (k, label) in enumerate(rows[:, 0]):
                        elementIndex[prefix + str(int(label))] = elementsBefore + k
                    elementBlocks.append({'Name': namePrefix + str(options.get('elset', 'elements')), elementType: connectivity})
                    if 'elset' in options and 'internal' not in options:
                        key = prefix + str(options['elset']).lower()
                        (setName, previous, internal) = elementSets.get(key, (namePrefix + str(options['elset']), [], False))
                        elementSets[key] = (setName, previous + list(elementsBefore + np.arange(len(rows))), False)
            if Place is not None and len(nodes) > first:
                nodes[first:] = Place(nodes[first:]).tolist()
        if len(nodes) == 0:
            raise ValueError("ImportFromAbaqusInputFile: found no *Node for *" + typeName + " in " + fileName)
        if verbose: exu.Print("imported", len(nodes), "nodes and", len(elementIndex), "elements in", len(elementBlocks), "blocks")

        #sets: by their names (as Abaqus, case-insensitive), the internal ones only to build the surfaces
        nodeSets = {}
        surfaceSets = {}
        def Key(token, prefix):
            """the key of a label or set name of the data: instance.name of the assembly, or prefix + name"""
            token = str(token).strip().lower()
            if '.' in token:
                (instance, rest) = token.split('.', 1)
                token = rest if instance in stripped else token
            elif prefix != '':
                token = prefix + token
            (head, tail) = token.rsplit('.', 1) if '.' in token else ('', token)
            if tail.lstrip('-').isdigit():
                return ((head + '.') if head else '') + str(int(tail))
            return token
        def Numbers(data, line, index, sets, generate, what, prefix):
            if generate: #rows 'first, last[, increment]'
                tokens = []
                for row in data:
                    values = _AbaqusIntegers(row, line, fileName) + [1]
                    tokens += list(range(values[0], values[1] + 1, values[2]))
            else:
                tokens = [v.strip() for v in ','.join(data).split(',') if v.strip() != '']
            result = []
            for token in tokens:
                key = Key(token, prefix)
                if key.rsplit('.', 1)[-1].lstrip('-').isdigit():
                    if key not in index:
                        raise ValueError("ImportFromAbaqusInputFile: the set in line " + str(line) + " refers to "
                                         + what + " " + str(token) + ", which is not defined")
                    result.append(index[key])
                elif key in sets:
                    result += list(sets[key][1])
                else:
                    raise ValueError("ImportFromAbaqusInputFile: the set in line " + str(line) + " refers to "
                                     + repr(token) + ", neither a label nor a set")
            return result
        setKeywords = [(prefix, namePrefix, entry, False) for (prefix, namePrefix, entries, Place) in meshes for entry in entries]
        setKeywords += [(prefix, '', entry, lenient) for (prefix, entry, lenient) in assembly]
        for (prefix, namePrefix, (keyword, options, data, line), lenient) in setKeywords:
            internal = 'internal' in options
            if keyword in ('nset', 'elset'):
                (sets, index) = (nodeSets, nodeIndex) if keyword == 'nset' else (elementSets, elementIndex)
                setName = str(options.get(keyword, ''))
                numbers = Numbers(data, line, index, sets, 'generate' in options, 'node' if keyword == 'nset' else 'element', prefix)
                #the sets of an instance keyed by prefix + name; those of the assembly with instance= by their name
                key = (prefix if namePrefix != '' else '') + setName.lower()
                (name0, previous, internal0) = sets.get(key, (namePrefix + setName, [], internal))
                sets[key] = (name0, previous + numbers, internal)
            elif keyword == 'surface':
                setName = str(options.get('name', ''))
                if str(options.get('type', 'ELEMENT')).upper() != 'ELEMENT':
                    if verbose: exu.Print("ImportFromAbaqusInputFile: *Surface", setName, "of type", options['type'], "not read")
                    continue
                faces = []
                try:
                    for row in data:
                        values = [v.strip() for v in row.split(',') if v.strip() != '']
                        if len(values) != 2 or not values[1].upper().startswith('S') or not values[1][1:].isdigit():
                            raise ValueError("ImportFromAbaqusInputFile: expected 'element set or label, S1...' in the "
                                             + "*Surface " + setName + " of line " + str(line))
                        face = int(values[1][1:]) - 1
                        faces += [[e, face] for e in Numbers([values[0]], line, elementIndex, elementSets, False, 'element', prefix)]
                except ValueError:
                    if not lenient:
                        raise
                    if verbose: exu.Print("ImportFromAbaqusInputFile: *Surface", setName, "of the assembly is of other instances")
                    continue
                surfaceSets[(prefix if namePrefix != '' else '') + setName.lower()] = (namePrefix + setName, faces, internal)

        #the FEMmodel
        self.nodes['Position'] = np.array(nodes, dtype=float)
        self.elements = elementBlocks
        self.surface = []
        (self.nodeSets, self.elementSets, self.surfaceSets) = ([], [], [])
        for (setName, numbers, internal) in nodeSets.values():
            if not internal:
                self.AddNodeSet(setName, np.unique(numbers))
        for (setName, numbers, internal) in elementSets.values():
            if not internal:
                self.AddElementSet(setName, numbers)
        for (setName, faces, internal) in surfaceSets.values():
            if not internal:
                self.AddSurfaceSet(setName, faces)
        self._AbaqusMaterials(keywords, meshes, elementSets, len(elementIndex), fileName, verbose)
        self.metaData['nodeLabels'] = [''] * len(nodes)
        for (key, node) in nodeIndex.items():
            self.metaData['nodeLabels'][node] = key
        if verbose:
            exu.Print("sets:", [entry['Name'] for entry in self.nodeSets], [entry['Name'] for entry in self.elementSets],
                      [entry['Name'] for entry in self.surfaceSets])

        #convert elements to triangles for drawing:
        if createSurfaceTrigs:
            if not surfaceTrigsAll:
                self.VolumeToSurfaceElements(verbose) #create surface from imported elements
            else:
                if verbose:
                    exu.Print('create surface triangles for all elements; may be large number of triangles for visualization ...')
                trigList = []
                for elementsDict in self.elements:
                    for (elementType, Convert) in [('Hex8', _ConvertHexToTrigs), ('Hex20', _ConvertHexToTrigs),
                                                   ('Tet4', _ConvertTetToTrigs), ('Tet10', _ConvertTetToTrigs),
                                                   ('Wedge6', _ConvertWedgeToTrigs), ('Wedge15', _ConvertWedgeToTrigs)]:
                        for element in elementsDict.get(elementType, []):
                            trigList += Convert(element) #node numbers are already 0-based
                self.surface += [{'Name':'meshSurface', 'Trigs':trigList}]    # [{'Name':'identifier', 'Trigs':[[n0,n1,n2],...], 'Quads':[[n0,...,n3],...],  },...]           #surface with faces

        self._ConvertElementsLists2Numpy() #avoid lists of lists
        self._ConvertSurfaceLists2Numpy() #store in numpy fomat

        self.metaData['source'] = 'ABAQUS'

        return np.array(nodes)




    def _AbaqusMaterials(self, keywords, meshes, elementSets, nElements, fileName, verbose):
        """the materials of the *Solid Section of the meshes as MaterialSolidBasic by SetMaterial: one for the whole
        mesh if all elements have the same material, else one per element set of a section, an internal set added"""
        import exudyn.itemInterface as eii
        materials = {} #name in lower case -> dict of MaterialSolidBasic, None if not isotropic elastic
        current = None
        for (keyword, options, data, line) in keywords:
            if keyword == 'material':
                current = str(options.get('name', '')).lower()
                materials[current] = {}
            elif current is not None and keyword in ('elastic', 'density'):
                if materials[current] is None:
                    continue
                try:
                    values = [float(v) for v in data[0].split(',') if v.strip() != ''] if len(data) else []
                except ValueError:
                    raise ValueError("ImportFromAbaqusInputFile: expected numbers in the data of *" + keyword.title()
                                     + " in line " + str(line) + " of " + fileName) from None
                if keyword == 'density' and len(values) >= 1:
                    materials[current]['density'] = values[0]
                elif keyword == 'elastic' and str(options.get('type', 'ISOTROPIC')).upper() == 'ISOTROPIC' and len(values) >= 2:
                    materials[current]['youngsModulus'] = values[0]
                    materials[current]['poissonsRatio'] = values[1]
                else:
                    exu.Print("ImportFromAbaqusInputFile: warning: the material " + current + " in line " + str(line)
                              + " is not isotropic elastic (*Elastic, type=" + str(options.get('type', 'ISOTROPIC'))
                              + ") and is not stored")
                    materials[current] = None
            elif keyword not in ('elastic', 'density'):
                if keyword not in ('damping', 'expansion', 'conductivity', 'specific heat', 'plastic', 'depvar',
                                   'user material', 'hyperelastic', 'viscoelastic'):
                    current = None
        sections = [] #(set key, material name, line)
        for (prefix, namePrefix, entries, Place) in meshes:
            for (keyword, options, data, line) in entries:
                if keyword == 'solid section':
                    sections.append((prefix + str(options.get('elset', '')).lower(), str(options.get('material', '')).lower(), line))
        self.metaData['materials'] = []
        regions = []
        for (key, materialName, line) in sections:
            if key not in elementSets:
                raise ValueError("ImportFromAbaqusInputFile: the *Solid Section in line " + str(line) + " of " + fileName
                                 + " refers to the element set " + key + ", which is not defined")
            if materialName not in materials:
                raise ValueError("ImportFromAbaqusInputFile: the *Solid Section in line " + str(line) + " of " + fileName
                                 + " refers to the material " + materialName + ", which is not defined")
            if materials[materialName] is not None:
                regions.append((elementSets[key], materials[materialName]))
        if len(regions) == 0:
            return
        covered = np.unique(np.concatenate([np.array(numbers, dtype=int) for ((setName, numbers, internal), material) in regions]))
        if all(material == regions[0][1] for (elementSet, material) in regions) and len(covered) == nElements:
            self.SetMaterial(dict(eii.MaterialSolidBasic(**regions[0][1])))
            return
        for ((setName, numbers, internal), material) in regions:
            if internal and setName not in [entry['Name'] for entry in self.elementSets]:
                self.AddElementSet(setName, numbers)
            self.SetMaterial(dict(eii.MaterialSolidBasic(**material)), setName)
        if verbose: exu.Print("materials:", [(entry['elementSet'], entry['material']) for entry in self.metaData['materials']])

    def ReadMassMatrixFromAbaqus(self, fileName, type='SparseRowColumnValue', dofMapping=None):
        """read the mass matrix of a file of *MATRIX OUTPUT of Abaqus into massMatrix, written by the lines

        *Step
        *Matrix Generate, stiffness, mass
        *Matrix Output, stiffness, mass, format=coordinate
        *End Step

        in the input file. FORMAT=COORDINATE writes 'row column value' by the equation numbers, which are the
        coordinates 3 node + direction of the nodes in the order of the file if every node has its three displacements;
        FORMAT=MATRIX INPUT writes 'node, direction, node, direction, value' by the node labels, mapped by the labels of
        ImportFromAbaqusInputFile (metaData['nodeLabels']): this format also fits meshes with constrained or unused
        nodes, whose coordinates get no entries. A matrix of which only one triangle is written is made symmetric

        Args:
            fileName: the file of *MATRIX OUTPUT, e.g. job_MASS1.mtx
            type: 'SparseRowColumnValue', the only type
            dofMapping: for FORMAT=COORDINATE, the coordinate of each equation (0-based), e.g. if equations of
                constrained nodes are left out; None: equation k is coordinate k-1
        """
        self.massMatrix = self._ReadAbaqusMatrix(fileName, dofMapping, 'ReadMassMatrixFromAbaqus')

    def ReadStiffnessMatrixFromAbaqus(self, fileName, type='SparseRowColumnValue', dofMapping=None):
        """read the stiffness matrix of a file of *MATRIX OUTPUT of Abaqus into stiffnessMatrix, as
        ReadMassMatrixFromAbaqus

        Args:
            fileName: the file of *MATRIX OUTPUT, e.g. job_STIF1.mtx
            type: 'SparseRowColumnValue', the only type
            dofMapping: for FORMAT=COORDINATE, the coordinate of each equation (0-based); None: equation k is
                coordinate k-1
        """
        self.stiffnessMatrix = self._ReadAbaqusMatrix(fileName, dofMapping, 'ReadStiffnessMatrixFromAbaqus')

    def _ReadAbaqusMatrix(self, fileName, dofMapping, caller):
        """the sparse matrix of a file of *MATRIX OUTPUT, FORMAT=COORDINATE or MATRIX INPUT, on the coordinates of the
        nodes, symmetric"""
        import scipy.sparse
        name = 'FEMmodel.' + caller
        with open(fileName, 'r') as file:
            lines = [line.replace(',', ' ').split() for line in file if line.strip() != '' and not line.startswith('*')]
        if len(lines) == 0:
            raise ValueError(name + ': the file ' + fileName + ' has no entries')
        nNodes = self.NumberOfNodes()
        columns = len(lines[0])
        if columns == 3: #FORMAT=COORDINATE: row, column, value by the equation numbers
            try:
                entries = np.array(lines, dtype=float)
            except ValueError:
                raise ValueError(name + ': expected rows of 3 numbers (FORMAT=COORDINATE) in ' + fileName) from None
            (rows, cols, values) = (entries[:, 0].astype(int) - 1, entries[:, 1].astype(int) - 1, entries[:, 2])
            if dofMapping is not None:
                dofMapping = np.array(dofMapping, dtype=int)
                if max(np.max(rows), np.max(cols)) >= len(dofMapping):
                    raise ValueError(name + ': dofMapping has ' + str(len(dofMapping)) + ' entries, but the matrix has '
                                     + str(max(np.max(rows), np.max(cols)) + 1) + ' equations')
                (rows, cols) = (dofMapping[rows], dofMapping[cols])
        elif columns == 5: #FORMAT=MATRIX INPUT: node, direction, node, direction, value by the node labels
            labels = self.metaData.get('nodeLabels', [])
            if len(labels) != nNodes or nNodes == 0:
                raise ValueError(name + ': FORMAT=MATRIX INPUT needs the nodes and their labels of ImportFromAbaqusInputFile')
            index = {label: i for (i, label) in enumerate(labels)}
            nodeOf = {} #the node numbers of the tokens of the file
            def Node(token):
                if token not in nodeOf:
                    key = token.lower()
                    if key not in index and '.' in key: #a label with the instance, for the mesh of one part
                        key = key.rsplit('.', 1)[1]
                    if key not in index:
                        raise ValueError(name + ': the node ' + token + ' of ' + fileName + ' is not a node of the mesh')
                    nodeOf[token] = index[key]
                return nodeOf[token]
            try:
                rows = np.array([3*Node(line[0]) + int(line[1]) - 1 for line in lines], dtype=int)
                cols = np.array([3*Node(line[2]) + int(line[3]) - 1 for line in lines], dtype=int)
                values = np.array([float(line[4]) for line in lines])
                directions = np.array([[int(line[1]), int(line[3])] for line in lines], dtype=int)
            except (ValueError, IndexError) as error:
                if 'is not a node of the mesh' in str(error):
                    raise
                raise ValueError(name + ': expected rows of node, direction, node, direction, value (FORMAT=MATRIX INPUT) in ' + fileName) from None
            if np.any(directions < 1) or np.any(directions > 3):
                raise ValueError(name + ': ' + fileName + ' has degrees of freedom other than the displacements 1, 2, 3')
        else:
            raise ValueError(name + ': expected rows of 3 (FORMAT=COORDINATE) or 5 (FORMAT=MATRIX INPUT) values in ' + fileName)
        size = max(3*nNodes, int(max(np.max(rows), np.max(cols))) + 1)
        if nNodes != 0 and size > 3*nNodes:
            raise ValueError(name + ': the matrix of ' + fileName + ' has ' + str(size) + ' equations, more than 3 per node ('
                             + str(nNodes) + ' nodes): nodes with rotations or other degrees of freedom; write it with '
                             'FORMAT=MATRIX INPUT or give dofMapping')
        matrix = scipy.sparse.csr_matrix((values, (rows, cols)), shape=(size, size))
        (upper, lower) = (np.any(rows < cols), np.any(rows > cols))
        if upper != lower: #one triangle written: the other one by symmetry
            matrix = matrix + scipy.sparse.triu(matrix, 1).T + scipy.sparse.tril(matrix, -1).T
            matrix = scipy.sparse.csr_matrix(matrix)
        return matrix
