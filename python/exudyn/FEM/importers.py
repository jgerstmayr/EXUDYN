#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The import of the matrices of Matrix Market files (the methods of FEMmodel of the mixin _ImportMixin) and
#           the deprecated reader of Abaqus nodes; the Abaqus import is in importAbaqus.py, the Ansys import in
#           importAnsys.py.
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting); Stefan Holzinger (Original co-implementation of the Abaqus and Ansys import utilities)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2020-03-10 (created as FEM.py), 2026-11-25 (the package exudyn.FEM)
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

from exudyn.misc.deprecation import Deprecated
import exudyn as exu
import numpy as np
import scipy.sparse

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = ['ReadNodesFromAbaqusInp']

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


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class _ImportMixin:
    """the import of the matrices of Matrix Market files; a part of FEMmodel, which holds the data"""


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
