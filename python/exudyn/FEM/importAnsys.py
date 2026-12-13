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
    Matrix Market Format (MMF). The corresponding matrix can either be exported
    as dense matrix or sparse matrix.

    Args:
        fileName of MMF file

    Returns:
        internal compressed row sparse matrix (as (nrows x 3) numpy array)

    Note:
          A MMF file can be created in Ansys by placing the following APDL code inside
          the solution tree in Ansys Workbench:
          !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
          ! APDL code that exports sparse stiffnes and mass matrix in MMF format. If
          ! the dense matrix is needed, replace *SMAT with *DMAT in the following
          ! APDL code.
          ! Export the stiffness matrix in MMF format
          *SMAT,MatKD,D,IMPORT,FULL,file.full,STIFF
          *EXPORT,MatKD,MMF,fileNameStiffnessMatrix,,,
          ! Export the mass matrix in MMF format
          *SMAT,MatMD,D,IMPORT,FULL,file.full,MASS
          *EXPORT,MatMD,MMF,fileNameMassMatrix,,,
          !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
        In case a lumped mass matrix is needed, place the following APDL Code inside
        the Modal Analysis Tree:
          !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
          ! APDL code to force Ansys to use a lumped mass formulation (if available for
          ! used elements)
          LUMPM, ON, , 0
          !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
    """
    if verbose: exu.Print("Start read matrix")
    # read file
    fileLines = []
    file=open(fileName,'r') 
    fileLines = file.readlines()
    file.close()
    
    # delete text infos
    offset = 0 #compute offset of comments and others
    while fileLines[offset][0] == '%':
        offset += 1
        #del fileLines[0]
    
    # delete size information in fileLines
    #del fileLines[0]
    offset += 1

    # put CSR data into this list
    dataList = []
    
    # read row and col indices as well as corresponding matrix values
    lineCnt = 0
    for line in fileLines:
        if lineCnt%500000 == 0 and lineCnt !=0: 
            if verbose: exu.Print("parse line",lineCnt," / ", len(fileLines))
        if lineCnt>=offset:
            rowStr = line.rsplit()
            
            row=[int(rowStr[0])-1, int(rowStr[1])-1, float(rowStr[2])] #convert to 0-based format
            dataList+=[row]
            if row[0] != row[1]: #Ansys only stores half of matrix==>add symmetric terms except diagonal terms!
                dataList+=[[row[1],row[0],row[2]]]
        lineCnt+=1

    # do not use scipy sparse format for now, as it needs to resort indices first!
    # from scipy.sparse import csr_matrix
    # dataList = np.array(dataList)
    # return csr_matrix((dataList[:,2],(dataList[:,0].astype(int),dataList[:,1].astype(int))))
    return np.array(dataList)


#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def ReadMatrixDOFmappingVectorFromAnsysTxt(fileName):
    """read sorting vector for ANSYS mass and stiffness matrices and return sorting vector as np.array
    the file contains sorting for nodes and applies this sorting to the DOF (assuming 3 DOF per node!)
    the resulting sorted vector is already converted to 0-based indices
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
                         ", #data lines="+ str(nLines-lineOffset-1)) #removed arg_str() => Stefan

    lineOffset+=1

    #read now the mapping of the DOF line by line
    dataList = []
    lineCnt = 0
    for line in fileLines:
        if lineCnt>=lineOffset:
            dataList += [(int(line)-1)*3+0] #convert to 0-base and apply for x,y and z coordinate of node ...
            dataList += [(int(line)-1)*3+1] #convert to 0-base and apply for x,y and z coordinate of node ...
            dataList += [(int(line)-1)*3+2] #convert to 0-base and apply for x,y and z coordinate of node ...
        lineCnt+=1
                    
    return np.array(dataList)    


#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
@docmeta(author='Stefan Holzinger')
def ReadNodalCoordinatesFromAnsysTxt(fileName, verbose=False):
    """This function reads the nodal coordinates exported from Ansys.

    Args:
        fileName (file name ending must be .txt!)

    Returns:
        nodal coordinates as numpy array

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
    
    # read file
    fileLines = []
    file=open(fileName,'r') 
    fileLines = file.readlines()
    file.close()
            
    # delete first line
    del fileLines[0]
    
    # number of mesh nodes
    numberOfNodes = len(fileLines)
    
    # allocate memory
    # unsorted lists
    unsortedNodalCoordinates = [None]*(numberOfNodes)
    unsortedNodeNumberList   = [None]*(numberOfNodes)
    currentNodalCoordinates  = np.zeros(3)
    unsortedNodeDictList     = [None]*(numberOfNodes)
    # sorted lists
    #sortedNodalCoordinates = [None]*(numberOfNodes)
    sortedNodalCoordinates = np.zeros((numberOfNodes,3),dtype=float)
    sortedNodeNumberList   = [None]*(numberOfNodes)
    sortedNodeListDict     = [None]*(numberOfNodes)
    
    lineCtr = 0
    for line in fileLines:
        #if lineCtr%10000 == 0: exu.Print("read node",lineCtr)
        # remove '\n' from value at line end
        currentLine = line.rsplit()
            
        # add node index (one based) and corresponding nodal coordinates to node dict   
        currentNodalCoordinates = currentLine[1:]   
        for i in range(len(currentNodalCoordinates)): 
            currentNodalCoordinates[i] = float(currentNodalCoordinates[i].replace(",","."))   
        
        # add items to corresponding list
        unsortedNodeNumberList[lineCtr]   = int(currentLine[0])
        unsortedNodalCoordinates[lineCtr] = currentNodalCoordinates
        unsortedNodeDictList[lineCtr]     = {"nodeNr":int(currentLine[0]), "nodalCoordinates": currentNodalCoordinates}
            
        # increase line counter
        lineCtr += 1        
        
    
    # sort node list w.r.t. increasing node numbers
    sortedNodeListDict = sorted(unsortedNodeDictList, key = lambda i: i["nodeNr"])
    dictCtr = 0
    for dict_ in sortedNodeListDict:
        
        sortedNodalCoordinates[dictCtr] = sortedNodeListDict[dictCtr]["nodalCoordinates"]
        sortedNodeNumberList[dictCtr]   = sortedNodeListDict[dictCtr]["nodeNr"]
        dictCtr += 1
    
    return sortedNodalCoordinates





#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
@docmeta(author='Stefan Holzinger')
def ReadElementsFromAnsysTxt(fileName, verbose=False):
    """This function reads the nodal coordinates exported from Ansys.

    Args:
        fileName (file name ending must be .txt!)

    Returns:
        element connectivity as numpy array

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
    #numberOfElements = len(fileLines) #do not trust this, could be changed with one additional line
    numberOfElements = 0

    #check file consistency => first columns should contain element number (1-based)
    for i in range(len(fileLines)):
        line = fileLines[i]
        n = int(line.rsplit()[0])
        #exu.Print("element:", n)
        if n == i+1: 
            numberOfElements = n
        else:
            raise ValueError("ReadElementsFromAnsysTxt: invalid format in line "+str(i+2)+": expected element number, type and connectivity; be careful with empty lines")
                
    
    # allocate memory
    elementTypeList = [None]*(numberOfElements)
    elementConnectivityList = [None]*(numberOfElements)
    currentNodeIndexList = []
    
    for lineCtr in range(numberOfElements):
        if lineCtr%10000 == 0 and lineCtr !=0: 
            if verbose: exu.Print("read element",lineCtr," / ", numberOfElements)
        #if lineCtr%10000 == 0: exu.Print("read element",lineCtr)
        line = fileLines[lineCtr]
        
        # split current line at \n
        currentLine = line.rsplit()
        
        # get element type of current element
        elementTypeList[lineCtr] = currentLine[1]
        
        # get element connectivity of current element
        for node in currentLine[2:]:
            currentNodeIndexList.append( int(node)-1 )  # convert to zero based
        
        # add element connectivity of current element to elementConnectivityList 
        elementConnectivityList[lineCtr] = currentNodeIndexList 
        
        # clear current node index list (nodes that form the current element)
        currentNodeIndexList = []
        
    #elementsDict = {'Name':'elements', 'Tet4':[], 'Hex8':elementConnectivityList}
    elementsDict = {'Name':'elements'}

    if verbose: exu.Print("create element dictionaries...")
    for lineCtr in range(numberOfElements):
        line = fileLines[lineCtr]
        if elementTypeList[lineCtr] not in elementsDict:
            elementsDict[elementTypeList[lineCtr]] = []
        elementsDict[elementTypeList[lineCtr]] += [elementConnectivityList[lineCtr]]

    #convert all element lists into np.arrays:
    for key, value in elementsDict.items():
        elementsDict[key] = np.array(value)

    return elementsDict




#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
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
        """read mass matrix from CSV format (exported from Ansys)
        """
        if sparse:
            self.massMatrix = ReadMatrixFromAnsysMMF(fileName, verbose)
        else:
            M = np.loadtxt(fileName,delimiter=',')
            self.massMatrix = _ScipySparseToTriplets(scipy.sparse.csr_matrix(M)) #the non-zero entries

        sorting = ReadMatrixDOFmappingVectorFromAnsysTxt(dofMappingVectorFile)
        if len(sorting) < max(self.massMatrix[:,0]):
            raise ValueError("ReadMassMatrixFromAnsys: dofMappingVectorFile and matrix size do not fit")

        sorting = np.array(sorting)
        self.massMatrix[:,0] = sorting[self.massMatrix[:,0].astype(int)] #rows and columns in the order of the nodes
        self.massMatrix[:,1] = sorting[self.massMatrix[:,1].astype(int)]
        self.massMatrix = SparseTripletsToScipySparseCSR(self.massMatrix)

    def ReadStiffnessMatrixFromAnsys(self, fileName, dofMappingVectorFile, sparse=True, verbose=False):
        """read stiffness matrix from CSV format (exported from Ansys)
        """
        if sparse:
            self.stiffnessMatrix = ReadMatrixFromAnsysMMF(fileName, verbose) 
        else:
            K = np.loadtxt(fileName,delimiter=',')
            self.stiffnessMatrix = _ScipySparseToTriplets(scipy.sparse.csr_matrix(K)) #the non-zero entries

        sorting = ReadMatrixDOFmappingVectorFromAnsysTxt(dofMappingVectorFile)
        if len(sorting) < max(self.stiffnessMatrix[:,0]):
            raise ValueError("ReadStiffnessMatrixFromAnsys: dofMappingVectorFile and matrix size do not fit")

        sorting = np.array(sorting)
        self.stiffnessMatrix[:,0] = sorting[self.stiffnessMatrix[:,0].astype(int)] #rows and columns in the order of the nodes
        self.stiffnessMatrix[:,1] = sorting[self.stiffnessMatrix[:,1].astype(int)]
        self.stiffnessMatrix = SparseTripletsToScipySparseCSR(self.stiffnessMatrix)
                    
    def ReadNodalCoordinatesFromAnsys(self, fileName, verbose=False):
        """read nodal coordinates (exported from Ansys as .txt-File)
        """
        nodes = ReadNodalCoordinatesFromAnsysTxt(fileName, verbose)
        self.nodes['Position'] = np.array(nodes)
        self.metaData['source'] = 'Ansys'

    def ReadElementsFromAnsys(self, fileName, verbose=False):
        """read elements (exported from Ansys as .txt-File)
        """
        self.elements += [ReadElementsFromAnsysTxt(fileName, verbose)] #add dictionary to list of dicts
        self.VolumeToSurfaceElements() #generate surface elements
        self.metaData['source'] = 'Ansys'
