#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The import of meshes and matrices from Abaqus and Ansys files: the readers and the methods of FEMmodel
#           (the mixin _ImportMixin).
#
# Author:   Johannes Gerstmayr; Stefan Holzinger (Abaqus and Ansys import utilities)
# Date:     2020-03-10 (created as FEM.py), 2026-11-25 (the package exudyn.FEM)
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

from exudyn.misc.docmeta import docmeta
from exudyn.misc.deprecation import Deprecated
import exudyn as exu
import numpy as np
import scipy.sparse
from .mesh import _ConvertHexToTrigs, _ConvertTetToTrigs, _ConvertWedgeToTrigs
from .misc import SparseTripletsToScipySparseCSR, _ScipySparseToTriplets

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'ReadNodesFromAbaqusInp', 'ReadMatrixFromAnsysMMF', 'ReadMatrixDOFmappingVectorFromAnsysTxt',
    'ReadNodalCoordinatesFromAnsysTxt', 'ReadElementsFromAnsysTxt',
    ]

@Deprecated('1.11.0', 2029, use='FEMmodel.ImportFromAbaqusInputFile')
def ReadNodesFromAbaqusInp(fileName, typeName='Part', name='Part-1', exportElements=False):
    """DEPRECATED: read the nodes of an Abaqus input file into a numpy array; use FEMmodel.ImportFromAbaqusInputFile

    Args:
        fileName: name of the Abaqus input file
        typeName: 'Part' or 'Instance'
        name: the name of the part or instance
        exportElements: if True, the elements are returned as well

    Returns:
        np.array(nodes) with the nodal coordinates; if exportElements=True, [np.array(nodes), elementsDict, surfaceElementsDict]
    """
    fileLines = []
    try: #still close file if crashes
        file=open(fileName,'r') 
        fileLines = file.readlines()
    finally:
        file.close()
        
        
    exu.Print("read ", len(fileLines), "lines")
    
    startPart = False
    startReadNodes = False
    finishedReadNodes = False
    startReadElements = False
    finishedReadElements = False
    nodes = [] #store list of node values
    elements = [] #store list of elements with node numbers
    surfaceElements = [] #store list of surface elements (trigs, quads) with node numbers
    elementTypes = [] #string list of element types
    surfaceElementTypes = [] #string list of surface element types

    errorOccured = False
    lineCnt = 0
    for line in fileLines:
        #exu.Print("line", lineCnt, "=", line)
        lineCnt+=1
        if errorOccured:
            break
        
        if startReadNodes and not finishedReadNodes:
            if line[0] != '*': #check if nodes section has finished
                lineData = line.split(',') #split into values
                if len(lineData) != 4:
                    raise ValueError("ReadNodesFromAbaqusInp: Expected node number and 3 coordinates, line " + str(lineCnt))
                else:
                    v = []
                    for i in range(3):
                        v+=[float(lineData[i+1])]
                    nodes += [v] #add node data
            else:
                startReadNodes = False
                finishedReadNodes = True
    
        if startReadElements and not finishedReadElements:
            if line[0] != '*': #check if nodes section has finished
                lineData = line.split(',') #split into values
                if len(lineData) != 9:
                    raise ValueError("ReadNodesFromAbaqusInp: Expected element number and 8 indices for C3D8R, line= " + str(lineCnt))
                else:
                    v = []
                    for i in range(8):
                        v+=[float(lineData[i+1])]
                    elements += [v] #add node data
                    elementTypes += ['Hex8'] #8-noded hexahedral
            else:
                startReadElements = False
                finishedReadElements = True
    
        if startPart and not startReadNodes and not finishedReadNodes:
            if line[0:5] == '*Node':
                startReadNodes = True
                startPart = False
            else:
                raise ValueError("ReadNodesFromAbaqusInp: Expected *Node after *Part, line= " + str(lineCnt))

        if finishedReadNodes and exportElements and not startReadElements:
            if line[0:8] == '*Element':
                startReadElements = True
                #check "type=C3D8R" in future

            
        if line[0:len(typeName)+1] == '*'+typeName:
            if not startPart:
                #exu.Print("ERROR: only one *Part section allowed, line=", lineCnt)
                #errorOccured = True
                
                lineInfo = line.split(',')
                #exu.Print(lineInfo)
                if len(lineInfo) != 3:
                    raise ValueError("ReadNodesFromAbaqusInp: invalid information for part/instance name, line= " + str(lineCnt))
                else:
                    nameInfo = lineInfo[1].strip().split('=')
                    if nameInfo[0] != 'name':
                        raise ValueError("ReadNodesFromAbaqusInp: expected 'name=' in line= " + str(lineCnt))
                    else:
                        if nameInfo[1] != name:
                            raise ValueError("ReadNodesFromAbaqusInp: expected name='" + name + "' in line= " + str(lineCnt))
                        else:
                            startPart = True
    
    if not exportElements:
        return np.array(nodes)
    else:
        elementsDict = {'elements':np.array(elements), 'elementTypes':elementTypes}
        surfaceElementsDict = {'elements':np.array(surfaceElements), 'elementTypes':surfaceElementTypes}
        return [np.array(nodes), elementsDict, surfaceElementsDict]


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


#the element types of Abaqus that ImportFromAbaqusInputFile reads: the type of the FEMmodel, the number of nodes
_abaqusElementTypes = {'C3D4': ('Tet4', 4), 'C3D10': ('Tet10', 10), 'C3D10H': ('Tet10', 10), 'C3D10MH': ('Tet10', 10),
                       'C3D10HS': ('Tet10', 10), 'C3D8': ('Hex8', 8), 'C3D8R': ('Hex8', 8), #R: reduced integration
                       'C3D20': ('Hex20', 20), 'C3D20R': ('Hex20', 20), 'C3D6': ('Wedge6', 6), 'C3D15': ('Wedge15', 15)}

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
class _ImportMixin:
    """the import of meshes and matrices from Abaqus and Ansys files; a part of FEMmodel, which holds the data"""


    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #ABAQUS import functions

    def ImportFromAbaqusInputFile(self, fileName, typeName='Part', name='Part-1', verbose=False,
                                  createSurfaceTrigs=True, surfaceTrigsAll=False):
        """import the mesh of one part or instance, or of all instances of the assembly, of an Abaqus input file: the
        nodes, the element blocks (several, also of different types), and the node sets (*Nset), element sets (*Elset)
        and element surfaces (*Surface) as the sets of the FEMmodel (AddNodeSet, AddElementSet, AddSurfaceSet). The
        nodes and elements are numbered from 0 in the order of the file, whatever their labels; each *Element block
        becomes one entry of elements, so that the element numbers of the sets count the elements of all blocks in the
        order of the file (the rows of GetSolidElements() for a mesh of tetrahedra); the faces S1, S2, ... of Abaqus are
        the local faces 0, 1, ... of the surface sets, the numbering of GetSolidElementFaces. The files of *Include are
        read in its place. A file without *Part and *Instance is read as one mesh. The existing nodes, elements, sets
        and surface are replaced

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
            the element types C3D4, C3D10 (also H, MH, HS), C3D8(R), C3D20(R), C3D6 and C3D15; *Surface of type
            ELEMENT; the internal sets of Abaqus (option internal) only through the surfaces built from them; the
            materials are not read; only meshes of Tet4 or of Tet10 elements give the matrices of
            ComputeMassAndStiffnessMatrices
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




    def ReadMassMatrixFromAbaqus(self, fileName, type='SparseRowColumnValue'):
        """read mass matrix from compressed row text format (exported from Abaqus); in order to export system matrices, write the following lines in your Abaqus input file:
        *STEP
        *MATRIX GENERATE, STIFFNESS, MASS
        *MATRIX OUTPUT, STIFFNESS, MASS, FORMAT=COORDINATE
        *End Step
        """
        self.massMatrix = np.loadtxt(fileName)
        self.massMatrix[:,0] -= 1 #convert 1-based indices to 0-based indices
        self.massMatrix[:,1] -= 1
        self.massMatrix = SparseTripletsToScipySparseCSR(self.massMatrix)

    def ReadStiffnessMatrixFromAbaqus(self, fileName, type='SparseRowColumnValue'):
        """read stiffness matrix from compressed row text format (exported from Abaqus)
        """
        self.stiffnessMatrix = np.loadtxt(fileName)
        self.stiffnessMatrix[:,0] -= 1 #convert 1-based indices to 0-based indices
        self.stiffnessMatrix[:,1] -= 1
        self.stiffnessMatrix = SparseTripletsToScipySparseCSR(self.stiffnessMatrix)
                

    
    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    # Ansys    
    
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
