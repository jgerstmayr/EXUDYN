#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The import of meshes and matrices from Abaqus and Ansys files: the readers and the methods of FEMinterface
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
from .mesh import _ConvertHexToTrigs, _ConvertTetToTrigs
from .misc import SparseTripletsToScipySparseCSR, _ScipySparseToTriplets

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'ReadNodesFromAbaqusInp', 'ReadMatrixFromAnsysMMF', 'ReadMatrixDOFmappingVectorFromAnsysTxt',
    'ReadNodalCoordinatesFromAnsysTxt', 'ReadElementsFromAnsysTxt',
    ]

@Deprecated('1.11.0', 2029, use='FEMinterface.ImportFromAbaqusInputFile')
def ReadNodesFromAbaqusInp(fileName, typeName='Part', name='Part-1', exportElements=False):
    """DEPRECATED: read the nodes of an Abaqus input file into a numpy array; use FEMinterface.ImportFromAbaqusInputFile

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
    """the import of meshes and matrices from Abaqus and Ansys files; a part of FEMinterface, which holds the data"""


    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #ABAQUS import functions

    def ImportFromAbaqusInputFile(self, fileName, typeName='Part', name='Part-1', verbose=False,
                                  createSurfaceTrigs=True, surfaceTrigsAll=False):
        """import nodes and elements from Abaqus input file and create surface elements;
        node numbers in elements are converted from 1-based indices to python's 0-based indices;
        This function can only import one part or instance; this means that you have to merge all
        instances or parts in order to use this function for import of flexible bodies for order reduction methods

        Args:
            fileName: file name incl. path
            typeName: this is what is searched for regarding nodes and elements, see your .inp file
            name: if there are several parts, this name should address the according part name
            verbose: use True for some debug information
            createSurfaceTrigs: if True, triangles are created for visualization (triangles both for Tet and Hex elements)
            surfaceTrigsAll: if False, visualization triangles are created at the surface; if True, surface triangles are created also for interior elements

        Returns:
            return node numbers as numpy array

        Note:
            only works for Hex8, Hex20, Tet4 and Tet10 (C3D4, C3D8, C3D8R, C3D10, C3D20, C3D20R) elements; some functionality is untested and works in limited cases; only works for one single part or instance
        """
        #def ImportABAQUS(fileName, typeName, name, verbose = False):
        fileLines = []
        if verbose: exu.Print("ImportFromAbaqusInputFile: read file name=", fileName)
        file=open(fileName,'r') 
        fileLines = file.readlines()
        file.close()
        
        if verbose: exu.Print("read", len(fileLines), "lines")
    
        lineCnt = 0          #current counter for lines, makes life simpler
        nLines = len(fileLines)
        typeNameFound = False
        elementsDict = {'Name':'elements'} #this is the destination for elements
        #+++++++++++++++++++++++++++++++++++++++++++++
        #find *Instance or *Part
        strTypeName = '*'+typeName
    
        while lineCnt < nLines and not typeNameFound:
            line = fileLines[lineCnt]
            if line[0:len(strTypeName)] == strTypeName:
                typeNameFound = True
                if verbose: exu.Print("found ", strTypeName, "in line", lineCnt)
                
            lineCnt += 1
    
        if not typeNameFound: raise ValueError("ImportFromAbaqusInputFile: did not find keyword '"+strTypeName+"'")
    
        #+++++++++++++++++++++++++++++++++++++++++++++
        #read *Node keyword
        if fileLines[lineCnt][0:5] == '*Node':
            lineCnt += 1
        else:
            raise ValueError("ImportFromAbaqusInputFile: expected *Node in line"+str(lineCnt+1)+', but received: '+fileLines[lineCnt])
        
        #+++++++++++++++++++++++++++++++++++++++++++++
        #read nodes:
        nodeReadFinished = False
        nodes=[]
        while lineCnt < nLines and not nodeReadFinished:
            line = fileLines[lineCnt]
        
            if line[0] != '*': #check if nodes section has finished
                lineData = line.split(',') #split into values
                if len(lineData) != 4:
                    raise ValueError("ImportFromAbaqusInputFile: Expected node number and 3 coordinates, line "+str(lineCnt))
                else:
                    v = []
                    for i in range(3):
                        v+=[float(lineData[i+1])] 
                    nodes += [v] #add node data
                    #if verbose: exu.Print("node=",v)
                lineCnt += 1#do not increase counter if * found
            else:
                nodeReadFinished = True

        if verbose: exu.Print("imported ", len(nodes), "nodes")
    
        #+++++++++++++++++++++++++++++++++++++++++++++
        #read *Element keyword
        #expect something like: *Element, type= C3D20 
        availableElementTypesNodes={'C3D20':20, 'C3D20R':20, 'C3D8':8, 'C3D8R':8, #Hex
                                    'C3D4':4, 'C3D10':10, #Tet standard
                                    'C3D10H':10, 'C3D10MH':10, 'C3D10HS':10, #Tet advanced
                                    }
        elementTypeConversion={'C3D8':'Hex8', 'C3D20':'Hex20', 
                               'C3D8R':'Hex8', 'C3D20R':'Hex20', #same nodes as C3D8 / C3D20, only reduced integration
                               'C3D4':'Tet4', 'C3D10':'Tet10',
                               'C3D10H':'Tet10', 'C3D10MH':'Tet10', 'C3D10HS':'Tet10',
                               }
        elementSectionFound = False
        elementTypeName = ''
        while lineCnt < nLines and not elementSectionFound:
            line = fileLines[lineCnt]
            #exu.Print("now=", line)
            if line[0:len('*Element')] == '*Element':
                elementSectionFound = True
                elementTypeName=line.split(',')[1].split('=')[1].strip()
                if verbose: exu.Print("found *Element in line", lineCnt, 'element type=',elementTypeName)
                
                if elementTypeName not in availableElementTypesNodes:
                    raise ValueError("ImportFromAbaqusInputFile: element type '"+elementTypeName+"' can not yet be imported")
                
            lineCnt += 1
    
        if not elementSectionFound: 
            raise ValueError("ImportFromAbaqusInputFile: did not find keyword *Element ")
    
        elementType= elementTypeConversion[elementTypeName]
        if elementTypeName not in elementsDict:
            elementsDict[elementType] = []
    
        #+++++++++++++++++++++++++++++++++++++++++++++
        #read elements:
        elementReadFinished = False
        nElementNodes = availableElementTypesNodes[elementTypeName] #this is the expected number of nodes for element type
        elementCnt = 0
        while lineCnt < nLines and not elementReadFinished:
            line = fileLines[lineCnt]
            #exu.Print("read element line:",line)
        
            if line[0] != '*': #check if element section has finished
                lineStr = line.strip() #cut spaces at end in order to detect ',' at end
                while lineStr[-1] == ',' and lineCnt < nLines:
                    lineCnt += 1
                    line = fileLines[lineCnt]
                    if line[0] == '*': 
                        raise ValueError("ImportFromAbaqusInputFile: while reading elements, got invalid format of line "+str(lineCnt+1))
                    lineStr += line
                    #exu.Print("   extended line:",lineStr)
                    
                lineData = lineStr.strip().split(',') #split into values
                
                if len(lineData) != nElementNodes+1:
                    raise ValueError("ImportFromAbaqusInputFile: Expected element and "+str(nElementNodes)+" node numbers in line "+str(lineCnt))
                else:
                    v = []
                    for i in range(nElementNodes):
                        v+=[int(lineData[i+1])-1] #changed from float
                    elementsDict[elementType] += [v]
                    elementCnt += 1
            else:
                elementReadFinished = True
            lineCnt += 1
        
        if verbose: exu.Print("imported ", elementCnt, "elements")

        #FEMinterface:
        self.elements += [elementsDict]
        self.nodes['Position'] = np.array(nodes)

        #convert elements to triangles for drawing:
        if createSurfaceTrigs:
            if not surfaceTrigsAll:
                self.VolumeToSurfaceElements(verbose) #create surface from imported elements
            else:
                if verbose:
                    exu.Print('create surface triangles for all elements; may be large number of triangles for visualization ...')
                trigList = []
                if 'Hex8' in elementsDict:
                    for element in elementsDict['Hex8']:
                        trigList += _ConvertHexToTrigs(element) #node numbers are already 0-based
                if 'Hex20' in elementsDict:
                    for element in elementsDict['Hex20']:
                        trigList += _ConvertHexToTrigs(element) #node numbers are already 0-based
                if 'Tet4' in elementsDict:
                    for element in elementsDict['Tet4']:
                        trigList += _ConvertTetToTrigs(element) #node numbers are already 0-based
                if 'Tet10' in elementsDict:
                    for element in elementsDict['Tet10']:
                        trigList += _ConvertTetToTrigs(element) #node numbers are already 0-based
        
                self.surface += [{'Name':'meshSurface', 'Trigs':trigList}]    # [{'Name':'identifier', 'Trigs':[[n0,n1,n2],...], 'Quads':[[n0,...,n3],...],  },...]           #surface with faces

        self.ConvertElementsLists2Numpy() #avoid lists of lists
        self.ConvertSurfaceLists2Numpy() #store in numpy fomat
        
        self.metaData['source'] = 'ABAQUS'
        
        return np.array(nodes)
        
        #return [np.array(nodes), elementsDict]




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
