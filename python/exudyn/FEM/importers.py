#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The import of meshes and matrices from Ansys files and of Matrix Market matrices: the readers and the
#           methods of FEMmodel (the mixin _ImportMixin); the deprecated reader of Abaqus nodes. The Abaqus import is in importAbaqus.py.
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


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class _ImportMixin:
    """the import of meshes and matrices from Ansys and Matrix Market files; a part of FEMmodel, which holds the data"""


    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    # Ansys    
    
    def ReadMassMatrixFromMatrixMarket(self, fileName, dofMapping=None):
        """read the mass matrix of a Matrix Market file (.mtx, coordinate or array, general or symmetric; as Ansys
        *EXPORT, MMF and many FEM programs write it) by scipy.io.mmread into massMatrix

        Args:
            fileName: the Matrix Market file
            dofMapping: the coordinate of the FEMmodel (3 node + direction) of each row of the file, 0-based, e.g. the
                mapping vector of Ansys (ReadMatrixDOFmappingVectorFromAnsysTxt); None: row k is coordinate k

        Example:
            fem.ReadMassMatrixFromMatrixMarket('mass.mtx')
            fem.ReadStiffnessMatrixFromMatrixMarket('stiffness.mtx')
        """
        self.massMatrix = self._ReadMatrixMarket(fileName, dofMapping, 'ReadMassMatrixFromMatrixMarket')

    def ReadStiffnessMatrixFromMatrixMarket(self, fileName, dofMapping=None):
        """read the stiffness matrix of a Matrix Market file by scipy.io.mmread into stiffnessMatrix, as
        ReadMassMatrixFromMatrixMarket

        Args:
            fileName: the Matrix Market file
            dofMapping: the coordinate of the FEMmodel of each row of the file, 0-based; None: row k is coordinate k
        """
        self.stiffnessMatrix = self._ReadMatrixMarket(fileName, dofMapping, 'ReadStiffnessMatrixFromMatrixMarket')

    def _ReadMatrixMarket(self, fileName, dofMapping, caller):
        """the sparse matrix of a Matrix Market file on the coordinates of the nodes"""
        import scipy.io
        name = 'FEMmodel.' + caller
        matrix = scipy.sparse.coo_matrix(scipy.io.mmread(fileName))
        if matrix.shape[0] != matrix.shape[1]:
            raise ValueError(name + ': the matrix of ' + fileName + ' is not square: ' + str(matrix.shape))
        (rows, cols) = (matrix.row, matrix.col)
        if dofMapping is not None:
            dofMapping = np.array(dofMapping, dtype=int)
            if len(dofMapping) != matrix.shape[0]:
                raise ValueError(name + ': dofMapping has ' + str(len(dofMapping)) + ' entries, but the matrix of '
                                 + fileName + ' has ' + str(matrix.shape[0]) + ' rows')
            (rows, cols) = (dofMapping[rows], dofMapping[cols])
        nNodes = self.NumberOfNodes()
        size = max(3*nNodes, matrix.shape[0], int(np.max(rows)) + 1 if len(rows) else 0)
        if nNodes != 0 and size > 3*nNodes:
            raise ValueError(name + ': the matrix of ' + fileName + ' has ' + str(size) + ' rows, more than 3 per node ('
                             + str(nNodes) + ' nodes); give dofMapping')
        return scipy.sparse.csr_matrix((matrix.data, (rows, cols)), shape=(size, size))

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
