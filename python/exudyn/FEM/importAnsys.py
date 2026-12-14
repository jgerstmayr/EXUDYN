#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The import of Ansys files: the archive (.cdb) with its nodes, solid elements, components and materials,
#           and the matrices, nodes and elements of the text exports (the mixin _AnsysImportMixin of FEMmodel and the
#           readers).
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting); Stefan Holzinger (Original co-implementation of the Ansys import utilities)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2020-03-10 (created as FEM.py), 2026-12-08 (the Ansys import in a file of its own)
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

from exudyn.misc.docmeta import docmeta
import exudyn as exu
import numpy as np
import re
import scipy.sparse
from .misc import SparseTripletsToScipySparseCSR, _ScipySparseToTriplets
from exudyn.misc.deprecation import DeprecatedArgument

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'ReadMatrixFromAnsysMMF', 'ReadMatrixDOFmappingVectorFromAnsysTxt', 'ReadNodalCoordinatesFromAnsysTxt',
    'ReadElementsFromAnsysTxt',
    ]

#the solid element types of Ansys that ImportFromAnsysArchive reads, by their number: the number of nodes
_ansysSolidTypes = {285: 4, 92: 10, 187: 10, 45: 8, 185: 8, 95: 20, 186: 20}

def _AnsysFieldWidths(formatLine):
    """the widths of the fields of a Fortran format line of a .cdb file, e.g. '(3i9,6e21.13e3)' -> [9, 9, 9, 21, ...]"""
    widths = []
    for item in formatLine.strip().strip('()').split(','):
        match = re.fullmatch(r'\s*(\d*)\s*[iIeEfFgGdD](\d+)(\.\d+)?([eE]\d+)?\s*', item)
        if match is not None: #'1p' and other scale factors have no width
            widths += [int(match.group(2))] * (int(match.group(1)) if match.group(1) else 1)
    return widths

def _AnsysFixedFields(line, widths):
    """the fields of a line of fixed width; a short line has fewer fields (Ansys leaves out trailing zeros)"""
    fields, position = [], 0
    for width in widths:
        text = line[position:position + width]
        if text.strip() == '':
            break
        fields.append(text)
        position += width
    return fields

def _AnsysSolidElement(nodes, nNodesType):
    """(type, nodes) of a solid element of Ansys in the node order of Abaqus: the 8- and 20-node bricks with repeated
    corners (the degenerate prism, pyramid and tetrahedron) as Wedge6, Pyramid5, Tet4, Wedge15 and Tet10; None for a
    degenerate form that is not read (the 13-node pyramid)"""
    if nNodesType == 4:
        return ('Tet4', nodes[:4])
    if nNodesType == 10:
        return ('Tet10', nodes[:10])
    c = nodes[:8]
    distinct = len(set(c))
    prism = c[2] == c[3] and c[6] == c[7] and distinct == 6
    pyramid = c[4] == c[5] == c[6] == c[7] and distinct == 5
    tetrahedron = c[2] == c[3] and c[4] == c[5] == c[6] == c[7] and distinct == 4
    if nNodesType == 8:
        if distinct == 8:
            return ('Hex8', c)
        if prism:
            return ('Wedge6', [c[0], c[1], c[2], c[4], c[5], c[6]])
        if pyramid:
            return ('Pyramid5', c[:5])
        if tetrahedron:
            return ('Tet4', [c[0], c[1], c[2], c[4]])
        return None
    n = nodes[:20] #Q, R, S, T at 8..11 (bottom edges), U, V, W, X at 12..15 (top), Y, Z, A, B at 16..19 (vertical)
    if distinct == 8:
        return ('Hex20', n)
    if prism:
        return ('Wedge15', [n[0], n[1], n[2], n[4], n[5], n[6], n[8], n[9], n[11], n[12], n[13], n[15], n[16], n[17], n[18]])
    if tetrahedron:
        return ('Tet10', [n[0], n[1], n[2], n[4], n[8], n[9], n[11], n[16], n[17], n[18]])
    return None


#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
@docmeta(author='Stefan Holzinger')
def ReadMatrixFromAnsysMMF(fileName, verbose=False):
    """This function reads either the mass or stiffness matrix from an Ansys
    Matrix Market Format (MMF) file in the coordinate format, as Ansys exports
    the sparse matrices. The header line '%%MatrixMarket matrix coordinate real
    general' gives all entries; with 'symmetric', as Ansys writes it, the file
    holds one triangle and the off-diagonal entries are mirrored ('skew-symmetric':
    mirrored with the opposite sign); a file without header line is read as symmetric.

    Args:
        fileName: the MMF file
        verbose: True: print the progress

    Returns:
        the non-zero entries as triplets [row, column, value] with 0-based indices, a numpy array of nEntries x 3

    Note:
        Ansys writes the sparse matrices in the MMF format with APDL commands placed in the solution tree of Ansys
        Workbench: the stiffness matrix with `*SMAT,MatKD,D,IMPORT,FULL,file.full,STIFF` and
        `*EXPORT,MatKD,MMF,fileNameStiffnessMatrix,,,`, the mass matrix with `*SMAT,MatMD,D,IMPORT,FULL,file.full,MASS`
        and `*EXPORT,MatMD,MMF,fileNameMassMatrix,,,`. With `*DMAT` instead of `*SMAT` Ansys writes the dense matrix,
        in the array format, which FEMmodel.ReadMassMatrixFromMatrixMarket reads. A lumped mass matrix, where the
        elements have one, needs `LUMPM, ON, , 0` in the tree of the modal analysis.
    """
    where = 'ReadMatrixFromAnsysMMF'
    if verbose: exu.Print("Start read matrix")
    with open(fileName, 'r') as file:
        fileLines = file.readlines()

    symmetry = 'symmetric' #Ansys writes one triangle of its symmetric matrices
    if fileLines and fileLines[0].lower().startswith('%%matrixmarket'):
        header = fileLines[0].lower().split()
        if len(header) < 5 or header[1] != 'matrix':
            raise ValueError(where + ': the header line of ' + fileName + ' is not "%%MatrixMarket matrix <format> <field> <symmetry>": '
                             + fileLines[0].strip())
        if header[2] != 'coordinate' or header[3] not in ('real', 'integer', 'double'):
            raise ValueError(where + ': ' + fileName + ' is "' + ' '.join(header[2:4]) + '"; only "coordinate real" is read here; '
                             'use FEMmodel.ReadMassMatrixFromMatrixMarket or ReadStiffnessMatrixFromMatrixMarket')
        symmetry = header[4]
        if symmetry not in ('general', 'symmetric', 'skew-symmetric'):
            raise ValueError(where + ': ' + fileName + ' has the unknown symmetry "' + symmetry + '"; expected general, symmetric or skew-symmetric')

    lines = [line for line in fileLines if line.strip() != '' and line.lstrip()[0] != '%'] #the size line, then the entries
    if verbose: exu.Print("parse", len(lines) - 1, "entries")
    entries = np.loadtxt(lines[1:], ndmin=2) if len(lines) > 1 else np.zeros((0, 3))
    data = np.column_stack((entries[:, 0] - 1, entries[:, 1] - 1, entries[:, 2])) #0-based
    if symmetry != 'general':
        offDiagonal = data[data[:, 0] != data[:, 1]]
        mirrored = offDiagonal[:, [1, 0, 2]]
        if symmetry == 'skew-symmetric':
            mirrored[:, 2] *= -1
        data = np.vstack((data, mirrored))
    return data


#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def ReadMatrixDOFmappingVectorFromAnsysTxt(fileName, nodeNumbers=None):
    """read the mapping of the rows of the mass and stiffness matrices exported by Ansys to the coordinates of the
    nodes: a Matrix Market file of one integer column, the Ansys node number of each matrix node, which gives three
    coordinates per node, x, y and z

    Args:
        fileName: the mapping file
        nodeNumbers: the Ansys numbers of the nodes, in the order of the nodal coordinates, as ReadElementsFromAnsysTxt
            takes them; None: the node numbers are 1, 2, ..., n

    Returns:
        the 0-based coordinate of each row of the matrices, a numpy array of 3 integers per line of the file
    """
    fileLines = []
    file=open(fileName,'r') 
    fileLines = file.readlines()
    file.close()
    nLines = len(fileLines)

    #read leading comments
    lineOffset = 0
    while lineOffset < nLines and fileLines[lineOffset][0] == '%':
        lineOffset+=1

    #check header:
    rowStr = fileLines[lineOffset].rsplit()
    nDOF = int(rowStr[0])
    if int(rowStr[1]) != 1:
        raise ValueError("ReadMatrixDOFmappingVectorFromAnsysTxt: invalid value in line " + str(lineOffset+1) + ", expected 1 column")

    if int(rowStr[0]) != nLines-lineOffset-1:
        raise ValueError("ReadMatrixDOFmappingVectorFromAnsysTxt: number of lines do not match the number of DOF: nDOF="+str(nDOF)+
                         ", #data lines="+ str(nLines-lineOffset-1))

    lineOffset+=1

    #read now the mapping of the DOF line by line
    nodeIndexOf = None if nodeNumbers is None else {int(number): index for (index, number) in enumerate(nodeNumbers)}
    dataList = []
    lineCnt = 0
    for line in fileLines:
        if lineCnt>=lineOffset:
            number = int(line)
            if nodeIndexOf is None:
                node = number-1 #node numbers 1..n
            elif number in nodeIndexOf:
                node = nodeIndexOf[number]
            else:
                raise ValueError("ReadMatrixDOFmappingVectorFromAnsysTxt: line " + str(lineCnt+1) + " of " + fileName
                                 + " refers to node " + str(number) + ", which is not among the nodeNumbers")
            dataList += [node*3+0, node*3+1, node*3+2] #the x, y and z coordinate of the node
        lineCnt+=1
                    
    return np.array(dataList)    


#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
@docmeta(author='Stefan Holzinger')
def ReadNodalCoordinatesFromAnsysTxt(fileName, verbose=None):
    """This function reads the nodal coordinates exported from Ansys.

    Args:
        fileName: the text file (.txt) of the nodes: a header line, then per line the node number and the coordinates
            x, y and z, with a decimal point or a decimal comma
        verbose: has no effect

    Returns:
        the coordinates of the nodes in the order of their node numbers, a numpy array of nNodes x 3

    Note:
        The nodal coordinates can be exported from Ansys by creating a named selection
        of the body whos mesh should to exported by choosing its geometry. Next,
        create a second named selcetion by using a worksheet. Add the named selection
        that was created first into the worksheet of the second named selection.
        Inside the working sheet, choose 'convert' and convert the first created
        named selection to 'mesh node' (Netzknoten in german) and click on generate
        to create the second named selection. Next, right click on the second
        named selection tha was created and choose 'export' and save the nodal
        coordinates as .txt file.
    """
    if verbose is not None:
        DeprecatedArgument('verbose', '1.14.396', 2031)
    return _ReadAnsysNodesTxt(fileName)[1]


def _ReadAnsysNodesTxt(fileName):
    """(node numbers, coordinates) of the text export of the nodes, both sorted by increasing node numbers"""
    with open(fileName, 'r') as file:
        fileLines = [line for line in file.readlines()[1:] if line.strip() != ''] #the first line is the header

    # the node number (1-based) and the coordinates of every line, the decimal comma read as a point
    numbers = np.array([int(line.split()[0]) for line in fileLines], dtype=int)
    coordinates = np.array([[float(value.replace(",",".")) for value in line.split()[1:4]] for line in fileLines], dtype=float).reshape(-1, 3)
    order = np.argsort(numbers, kind='stable')
    return (numbers[order], coordinates[order])





#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
@docmeta(author='Stefan Holzinger')
def ReadElementsFromAnsysTxt(fileName, verbose=False, nodeNumbers=None):
    """This function reads the elements exported from Ansys.

    Args:
        fileName: the text file (.txt) of the elements: a header line, then per line the element number (1, 2, ... in
            this order), the element type, e.g. Hex8, and the node numbers
        verbose: True: print the progress
        nodeNumbers: the Ansys numbers of the nodes, in the order of the nodal coordinates, i.e., increasing as
            ReadNodalCoordinatesFromAnsysTxt sorts them; an element refers to the node of its number. None: the nodes
            are numbered 1, 2, ..., n without gaps. FEMmodel.ReadElementsFromAnsys passes the numbers read by
            FEMmodel.ReadNodalCoordinatesFromAnsys, which is the way for a node export with gaps in its numbers

    Returns:
        a dict with 'Name': 'elements' and per element type the 0-based node indices of its elements, a numpy array
        of one row per element

    Note:
        The elements can be exported from Ansys by creating a named selection
        of the body whos mesh should to exported by choosing its geometry. Next,
        create a second named selcetion by using a worksheet. Add the named selection
        that was created first into the worksheet of the second named selection.
        Inside the worksheet, choose 'convert' and convert the first created
        named selection to 'mesh element' (Netzelement in german) and click on generate
        to create the second named selection. Next, right click on the second
        named selection tha was created and choose 'export' and save the elements
        as .txt file.
    """
    
    # read file
    fileLines = []
    file=open(fileName,'r') 
    fileLines = file.readlines()
    file.close()
                
    # delete first line ==> contains text
    del fileLines[0]
        
    # number of mesh nodes
    numberOfElements = 0

    #check file consistency => first columns should contain element number (1-based)
    for i in range(len(fileLines)):
        line = fileLines[i]
        n = int(line.rsplit()[0])
        if n == i+1: 
            numberOfElements = n
        else:
            raise ValueError("ReadElementsFromAnsysTxt: invalid format in line "+str(i+2)+": expected element number, type and connectivity; be careful with empty lines")
                
    
    nodeIndexOf = None #the node index of an Ansys node number
    if nodeNumbers is not None:
        nodeIndexOf = {int(number): index for (index, number) in enumerate(nodeNumbers)}

    # allocate memory
    elementTypeList = [None]*(numberOfElements)
    elementConnectivityList = [None]*(numberOfElements)
    currentNodeIndexList = []
    
    for lineCtr in range(numberOfElements):
        if lineCtr%10000 == 0 and lineCtr !=0: 
            if verbose: exu.Print("read element",lineCtr," / ", numberOfElements)
        line = fileLines[lineCtr]
        
        # split current line at \n
        currentLine = line.rsplit()
        
        # get element type of current element
        elementTypeList[lineCtr] = currentLine[1]
        
        # get element connectivity of current element
        for node in currentLine[2:]:
            if nodeIndexOf is None:
                currentNodeIndexList.append( int(node)-1 )  # convert to zero based
            elif int(node) in nodeIndexOf:
                currentNodeIndexList.append(nodeIndexOf[int(node)])
            else:
                raise ValueError("ReadElementsFromAnsysTxt: element " + currentLine[0] + " in line " + str(lineCtr+2) + " of "
                                 + fileName + " refers to node " + node + ", which is not among the nodeNumbers")
        
        # add element connectivity of current element to elementConnectivityList 
        elementConnectivityList[lineCtr] = currentNodeIndexList 
        
        # clear current node index list (nodes that form the current element)
        currentNodeIndexList = []
        
    elementsDict = {'Name':'elements'}

    if verbose: exu.Print("create element dictionaries...")
    for lineCtr in range(numberOfElements):
        if elementTypeList[lineCtr] not in elementsDict:
            elementsDict[elementTypeList[lineCtr]] = []
        elementsDict[elementTypeList[lineCtr]] += [elementConnectivityList[lineCtr]]

    #convert all element lists into np.arrays:
    for key, value in elementsDict.items():
        elementsDict[key] = np.array(value)

    return elementsDict




#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def _ReadAnsysMatrix(fileName, dofMappingVectorFile, sparse, verbose, where, nodeNumbers=None):
    """the matrix exported from Ansys as scipy CSR, its rows and columns in the order of the node coordinates"""
    if sparse:
        triplets = ReadMatrixFromAnsysMMF(fileName, verbose)
    else:
        triplets = _ScipySparseToTriplets(scipy.sparse.csr_matrix(np.loadtxt(fileName,delimiter=','))) #the non-zero entries

    sorting = ReadMatrixDOFmappingVectorFromAnsysTxt(dofMappingVectorFile, nodeNumbers)
    if len(sorting) <= max(triplets[:,0]):
        raise ValueError(where + ": dofMappingVectorFile and matrix size do not fit")

    sorting = np.array(sorting)
    triplets[:,0] = sorting[triplets[:,0].astype(int)] #rows and columns in the order of the nodes
    triplets[:,1] = sorting[triplets[:,1].astype(int)]
    return SparseTripletsToScipySparseCSR(triplets)


class _AnsysImportMixin:
    """the import of Ansys files; a part of FEMmodel, which holds the data"""

    def ImportFromAnsysArchive(self, fileName, verbose=False):
        """import the mesh of an Ansys archive file (.cdb, written by CDWRITE): the nodes of NBLOCK, the solid elements
        of EBLOCK, the components of CMBLOCK as node and element sets and the isotropic materials (EX, PRXY or NUXY,
        DENS of MP or MPDATA) by SetMaterial. The nodes are numbered from 0 in the order of the file, their numbers in
        metaData['nodeLabels']; the elements of one type (Tet4, Tet10, Hex8, ...) are one entry of elements, named by
        the type, in the order of the file; the degenerate bricks (a prism, a pyramid or a tetrahedron by repeated
        corners) become Wedge6, Pyramid5, Tet4, Wedge15 and Tet10 in the node order of Abaqus. A material that differs
        between the elements gets an element set 'material' + number. The existing nodes, elements, sets, materials
        and surface are replaced

        Args:
            fileName: the file name incl. path
            verbose: if True, some information on the import is printed

        Returns:
            the node positions as a numpy array, one row per node

        Example:
            fem = FEMmodel()
            fem.ImportFromAnsysArchive('part.cdb')
            fixed = fem.GetNodeSet('FIXED') #a node component named FIXED

        Note:
            the element types SOLID285 (Tet4), SOLID187 and SOLID92 (Tet10), SOLID185 and SOLID45 (Hex8 and its
            degenerate forms), SOLID186 and SOLID95 (Hex20, Wedge15, Tet10); elements of other types (surface, contact,
            mass, beam elements) and the 13-node pyramid are left out, with a message; the coordinate systems of the
            nodes, constraints, loads and the components of components are not read
        """
        import exudyn.itemInterface as eii
        name = 'FEMmodel.ImportFromAnsysArchive'
        with open(fileName, 'r') as file:
            lines = file.read().splitlines()
        elementTypes = {} #type number of the file -> number of the Ansys element (e.g. 187)
        nodeNumbers, positions = [], []
        elementRecords = [] #(element number, type number, material number, node numbers)
        components = [] #(name, 'NODE' or 'ELEM', numbers)
        properties = {} #material number -> {label: value}
        k = 0
        def BlockEnd(line):
            return line.strip().startswith('-1') or line.strip().upper().startswith('N,')
        while k < len(lines):
            line = lines[k]
            upper = line.strip().upper()
            fields = [f.strip() for f in line.split(',')]
            if upper.startswith('ET,') and len(fields) >= 3:
                elementTypes[int(fields[1])] = int(re.sub(r'\D', '', fields[2]) or 0)
            elif upper.startswith('ETBLOCK'):
                widths = _AnsysFieldWidths(lines[k + 1])
                k += 2
                while k < len(lines) and not BlockEnd(lines[k]):
                    values = [int(v) for v in _AnsysFixedFields(lines[k], widths)]
                    elementTypes[values[0]] = values[1]
                    k += 1
            elif upper.startswith('NBLOCK'):
                widths = _AnsysFieldWidths(lines[k + 1])
                nIntegers = int(re.match(r'\s*\(\s*(\d*)', lines[k + 1]).group(1) or 1)
                k += 2
                while k < len(lines) and not BlockEnd(lines[k]):
                    values = _AnsysFixedFields(lines[k], widths)
                    nodeNumbers.append(int(values[0]))
                    coordinates = [float(v.replace('D', 'E').replace('d', 'e')) for v in values[nIntegers:nIntegers + 3]]
                    positions.append(coordinates + [0.] * (3 - len(coordinates)))
                    k += 1
            elif upper.startswith('EBLOCK'):
                if len(fields) > 2 and fields[2].upper() != 'SOLID':
                    raise ValueError(name + ': the EBLOCK in line ' + str(k + 1) + ' of ' + fileName + ' has the format '
                                     + fields[2] + '; the elements are read from the format SOLID')
                widths = _AnsysFieldWidths(lines[k + 1])
                k += 2
                while k < len(lines) and not BlockEnd(lines[k]):
                    values = [int(v) for v in _AnsysFixedFields(lines[k], widths)]
                    nNodes = values[8]
                    nodes = values[11:]
                    while len(nodes) < nNodes:
                        k += 1
                        nodes += [int(v) for v in _AnsysFixedFields(lines[k], widths)]
                    elementRecords.append((values[10], values[1], values[0], nodes[:nNodes]))
                    k += 1
            elif upper.startswith('CMBLOCK'):
                (componentName, kind, count) = (fields[1], fields[2].upper(), int(fields[3].split('!')[0]))
                widths = _AnsysFieldWidths(lines[k + 1])
                k += 2
                values = []
                while len(values) < count:
                    values += [int(v) for v in _AnsysFixedFields(lines[k], widths)]
                    k += 1
                numbers = []
                for v in values[:count]:
                    if v < 0: #a range from the number before
                        numbers += list(range(numbers[-1] + 1, -v + 1))
                    else:
                        numbers.append(v)
                components.append((componentName, kind, numbers))
                continue
            elif upper.startswith('MPDATA') or upper.startswith('MP,'):
                if upper.startswith('MPDATA') and len(fields) > 6 and fields[1].upper().startswith('R'):
                    (label, material, values) = (fields[3], fields[4], fields[6:]) #MPDATA,R5.0,length,label,material,location,values
                elif upper.startswith('MPDATA'):
                    (label, material, values) = (fields[1], fields[2], fields[4:]) #MPDATA,label,material,location,values
                else:
                    (label, material, values) = (fields[1], fields[2], fields[3:]) #MP,label,material,value
                values = [v for v in values if v != '']
                if len(values):
                    properties.setdefault(int(material), {}).setdefault(label.upper(), float(values[0].replace('D', 'E')))
            k += 1

        if len(nodeNumbers) == 0:
            raise ValueError(name + ': ' + fileName + ' has no NBLOCK')
        nodeNumbers = np.array(nodeNumbers, dtype=int)
        nodeIndex = np.full(np.max(nodeNumbers) + 1, -1, dtype=int)
        nodeIndex[nodeNumbers] = np.arange(len(nodeNumbers))
        blocks = {} #element type -> [node rows], in the order of the first element of the type
        elementIndex = {} #element number of the file -> element number of the FEMmodel, after the blocks are joined
        skipped = {}
        materialOf = {} #element number of the file -> material number
        records = []
        for (number, typeNumber, material, nodes) in elementRecords:
            ansysType = elementTypes.get(typeNumber, 0)
            element = _AnsysSolidElement(nodes, _ansysSolidTypes[ansysType]) if ansysType in _ansysSolidTypes else None
            if element is None:
                key = str(ansysType) + ' with ' + str(len(set(nodes))) + ' distinct nodes'
                skipped[key] = skipped.get(key, 0) + 1
                continue
            blocks.setdefault(element[0], []).append(nodeIndex[np.array(element[1], dtype=int)])
            records.append((number, element[0], material))
        if len(records) == 0:
            raise ValueError(name + ': ' + fileName + ' has no solid elements that can be imported')
        offset, start = 0, {}
        for (elementType, rows) in blocks.items():
            start[elementType] = offset
            offset += len(rows)
        counters = {elementType: 0 for elementType in blocks}
        for (number, elementType, material) in records:
            elementIndex[number] = start[elementType] + counters[elementType]
            materialOf[number] = material
            counters[elementType] += 1
        for (key, count) in skipped.items():
            exu.Print(name + ': ' + str(count) + ' elements of the Ansys element ' + key + ' in ' + fileName + ' are left out')

        self.nodes['Position'] = np.array(positions)
        self.elements = [{'Name': elementType, elementType: np.array(rows, dtype=int)} for (elementType, rows) in blocks.items()]
        self.surface = []
        (self.nodeSets, self.elementSets, self.surfaceSets) = ([], [], [])
        self.metaData['materials'] = []
        for (componentName, kind, numbers) in components:
            if kind == 'NODE':
                self.AddNodeSet(componentName, [int(nodeIndex[n]) for n in numbers if n < len(nodeIndex) and nodeIndex[n] >= 0])
            elif kind == 'ELEM':
                self.AddElementSet(componentName, sorted(elementIndex[n] for n in numbers if n in elementIndex))
        #the materials: the isotropic elastic ones of the elements
        materials = {}
        for (material, values) in properties.items():
            if 'EX' in values:
                materials[material] = {'youngsModulus': values['EX'], 'poissonsRatio': values.get('PRXY', values.get('NUXY', 0.)),
                                       'density': values.get('DENS', 0.)}
        used = sorted(set(materialOf[number] for (number, elementType, material) in records if material in materials))
        if len(used) == 1 and all(materialOf[number] == used[0] for (number, elementType, material) in records):
            self.SetMaterial(dict(eii.MaterialSolidBasic(**materials[used[0]])))
        else:
            for material in used:
                setName = 'material' + str(material)
                self.AddElementSet(setName, sorted(elementIndex[number] for (number, elementType, m) in records if m == material))
                self.SetMaterial(dict(eii.MaterialSolidBasic(**materials[material])), setName)
        self.metaData['nodeLabels'] = [str(n) for n in nodeNumbers]
        self.VolumeToSurfaceElements(verbose)
        self._ConvertElementsLists2Numpy()
        self._ConvertSurfaceLists2Numpy()
        self.metaData['source'] = 'Ansys'
        if verbose: exu.Print(name + ': imported', len(nodeNumbers), 'nodes,', len(records), 'elements', [(t, len(r)) for (t, r) in blocks.items()],
                              '; sets', [entry['Name'] for entry in self.nodeSets], [entry['Name'] for entry in self.elementSets])
        return self.nodes['Position']


    def ReadMassMatrixFromAnsys(self, fileName, dofMappingVectorFile, sparse=True, verbose=False):
        """read the mass matrix exported from Ansys

        Args:
            fileName: the matrix, in the MMF format of Ansys (sparse=True) or as a dense CSV file (sparse=False)
            dofMappingVectorFile: the mapping of the matrix rows to the node coordinates, see ReadMatrixDOFmappingVectorFromAnsysTxt;
                the node numbers are those of the nodes read by ReadNodalCoordinatesFromAnsys (metaData['nodeLabels']), otherwise 1, 2, ...
            sparse: True for the MMF format, False for the CSV file
            verbose: if True, the progress is printed
        """
        self.massMatrix = _ReadAnsysMatrix(fileName, dofMappingVectorFile, sparse, verbose, 'ReadMassMatrixFromAnsys', self._AnsysNodeNumbers())

    def ReadStiffnessMatrixFromAnsys(self, fileName, dofMappingVectorFile, sparse=True, verbose=False):
        """read the stiffness matrix exported from Ansys

        Args:
            fileName: the matrix, in the MMF format of Ansys (sparse=True) or as a dense CSV file (sparse=False)
            dofMappingVectorFile: the mapping of the matrix rows to the node coordinates, see ReadMatrixDOFmappingVectorFromAnsysTxt;
                the node numbers are those of the nodes read by ReadNodalCoordinatesFromAnsys (metaData['nodeLabels']), otherwise 1, 2, ...
            sparse: True for the MMF format, False for the CSV file
            verbose: if True, the progress is printed
        """
        self.stiffnessMatrix = _ReadAnsysMatrix(fileName, dofMappingVectorFile, sparse, verbose, 'ReadStiffnessMatrixFromAnsys',
                                                self._AnsysNodeNumbers())

    def ReadNodalCoordinatesFromAnsys(self, fileName, verbose=None):
        """read the nodal coordinates exported from Ansys as a text file into the nodes, by
        ReadNodalCoordinatesFromAnsysTxt, sorted by their node numbers, which are stored in metaData['nodeLabels'] for
        ReadElementsFromAnsys; the existing nodes are replaced

        Args:
            fileName: the text file (.txt) of the nodes, as ReadNodalCoordinatesFromAnsysTxt reads it
            verbose: has no effect
        """
        if verbose is not None:
            DeprecatedArgument('verbose', '1.14.396', 2031, function='FEMmodel.ReadNodalCoordinatesFromAnsys')
        (numbers, positions) = _ReadAnsysNodesTxt(fileName)
        self.nodes['Position'] = positions
        self.metaData['nodeLabels'] = [str(number) for number in numbers]
        self.metaData['source'] = 'Ansys'

    def ReadElementsFromAnsys(self, fileName, verbose=False):
        """read the elements exported from Ansys as a text file by ReadElementsFromAnsysTxt, add them to the elements
        and compute the surface (VolumeToSurfaceElements); the node numbers of the elements are those of the nodes
        read by ReadNodalCoordinatesFromAnsys or ImportFromAnsysArchive (metaData['nodeLabels']), otherwise 1, 2, ...

        Args:
            fileName: the text file (.txt) of the elements, as ReadElementsFromAnsysTxt reads it
            verbose: True: print the progress
        """
        self.elements += [ReadElementsFromAnsysTxt(fileName, verbose, self._AnsysNodeNumbers())] #add dictionary to list of dicts

    def _AnsysNodeNumbers(self):
        """the Ansys numbers of the nodes read by ReadNodalCoordinatesFromAnsys or ImportFromAnsysArchive, otherwise None"""
        if self.metaData.get('source', '') == 'Ansys' and 'nodeLabels' in self.metaData:
            return [int(label) if label != '' else -1 for label in self.metaData['nodeLabels']] #'' for a node added in Exudyn
        return None
        self.VolumeToSurfaceElements() #generate surface elements
        self.metaData['source'] = 'Ansys'
