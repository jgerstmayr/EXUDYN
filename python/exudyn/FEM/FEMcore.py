#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The class FEMinterface: its data, storage, matrices and node data; composed of the mixins of the topic files
#           of exudyn.FEM.
#
# Author:   Johannes Gerstmayr
# Date:     2020-03-10 (created as FEM.py), 2026-11-25 (the package exudyn.FEM)
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.basicUtilities import CreateDirectoryForFile
import exudyn.itemInterface as eii
from exudyn.rigidBodyUtilities import ComputeSkewMatrix, RigidBodyInertia
import numpy as np
import scipy.sparse
from .CMS import PostProcessingModesFromStorage, PostProcessingModesToStorage, _CMSMixin
from .importers import _ImportMixin
from .mesh import SolidElementsSurface, _MeshMixin
from .misc import CompressedRowSparseToDenseMatrix, FileNameToMode
from .ngsolveInterface import _NGsolveMixin
from .nonlinear import _SolidPointsPerElement

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'FEMinterface',
    ]

class FEMinterface(_MeshMixin, _ImportMixin, _NGsolveMixin, _CMSMixin):
    """general interface to different FEM / mesh imports and export to EXUDYN functions
    use this class to import meshes from different meshing or FEM programs (NETGEN/NGsolve [NGsolve2022], ABAQUS, ANSYS, ..) and store it in a unique format
    do mesh operations, compute eigenmodes and reduced basis, etc.
    load/store the data efficiently with LoadFromFile(...), SaveToFile(...)  if import functions are slow
    export to EXUDYN objects
    """
    def __init__(self):
        """initalize all data of the FEMinterface by, e.g., `fem = FEMinterface()`

        Example:
            #**** this is not an example, just a description for internal variables ****
            #default values for member variables stored internally in FEMinterface fem and typical structure:
            dictionary of different node lists:
            fem.nodes = {}                 # {'Position':np.array([[x0,y0,z0],...]), 'RigidBodyRxyz':np.array([[x0,y0,z0,alpha0,beta0,gamma0],...]),  },...]
            list of elements (element connectivity):
            fem.elements = []              # [{'Name':'identifier', 'Tet4':np.array([[n0,n1,n2,n3],...]), 'Hex8':np.array([[n0,...,n7],...]),  },...]
            fem.massMatrix = None          # scipy csr_matrix
            fem.stiffnessMatrix= None      # scipy csr_matrix
            surface sets with faces, usually for drawing:
            fem.surface = []               # [{'Name':'identifier', 'Trigs':np.array([[n0,n1,n2],...]), 'Quads':np.array([[n0,...,n3],...]),  },...]
                                           # a quadratic mesh adds 'Trigs6':np.array([[n0,n1,n2,m01,m12,m20],...]), the 6-node triangles drawn curved
            node sets for boundary conditions, etc.
            fem.nodeSets = []              # [{'Name':'identifier', 'NodeNumbers':np.array([n_0,...,n_ns]), 'NodeWeights':np.array([w_0,...,w_ns])},...]
            element sets, e.g., for different domains, etc.
            fem.elementSets = []           # [{'Name':'identifier', 'ElementNumbers':np.array([n_0,...,n_ns])},...]
            mode basis: 'NormalModes' are eigenmodes, 'HCBmodes' are Craig-Bampton modes including static modes:
            fem.modeBasis = {}             # {'matrix':np.array([[Psi_00,Psi_01, ..., Psi_0m],...,[Psi_n0,Psi_n1, ..., Psi_nm]]),'type':'NormalModes'}
            eigenvalues related to eigenvectors in mode basis:
            fem.eigenValues = []           # np.array([ev0, ev1, ...])
            fem.postProcessingModes = {}   # {'matrix':<matrix (np.array) containing stress components (xx,yy,zz,yz,xz,xy) in each column, rows are for every mesh node>,'outputVariableType':exudyn.OutputVariableType.StressLocal}
        """
        self.metaData = {'source':'unknown'} # a dictionary with metaData that is used in load/save and can be used by the user for adding additional information (textual description, mesh, geometry, etc.); source contains information on where the mesh has been generated
        self.nodes = {}                 # {'Position':np.array([[x0,y0,z0],...]), 'RigidBodyRxyz':np.array([[x0,y0,z0,alpha0,beta0,gamma0],...]),  },...]                     #dictionary of different node lists
        self.elements = []              # [{'Name':'identifier', 'Tet4':np.array([[n0,n1,n2,n3],...]), 'Hex8':np.array([[n0,...,n7],...]),  },...]        #there may be several element sets
        self.massMatrix = None          # scipy csr_matrix; OLD: np.array([[r0,c0,value0],[r1,c1,value1], ... ])                                #currently only in SparseCSR format allowed!
        self.stiffnessMatrix = None     # scipy csr_matrix; OLD: np.array([[r0,c0,value0],[r1,c1,value1], ... ])                                #currently only in SparseCSR format allowed!
        # self.massMatrixReduced = np.zeros((0,0))    # np.array([[r0,c0,value0],[r1,c1,value1], ... ])                                #currently only in SparseCSR format allowed!
        # self.stiffnessMatrixReduced=np.zeros((0,0)) # np.array([[r0,c0,value0],[r1,c1,value1], ... ])                                #currently only in SparseCSR format allowed!
        self.surface = []               # [{'Name':'identifier', 'Trigs':np.array([[n0,n1,n2],...]), 'Quads':np.array([[n0,...,n3],...]),  },...]           #surface with faces
        self.nodeSets = []              # [{'Name':'identifier', 'NodeNumbers':np.array([n_0,...,n_ns]), 'NodeWeights':np.array([w_0,...,w_ns]) [, 'type':'boundary'] },...]     #for boundary conditions, etc.; type is optional and 'boundary' indicates that node set is used for e.g. HCB modes
        self.elementSets = []           # [{'Name':'identifier', 'ElementNumbers':np.array([n_0,...,n_ns])},...]                                #for different volumes, etc.

        self.modeBasis = {}             # {'matrix':np.array([[Psi_00,Psi_01, ..., Psi_0m],...,[Psi_n0,Psi_n1, ..., Psi_nm]]),'type':'NormalModes'}
        self.eigenValues = []           # np.array([ev0, ev1, ...])                                                                             #eigenvalues according to eigenvectors in mode basis
        self.postProcessingModes = {}   # {'matrix':<matrix (np.array) containing stress components (xx,yy,zz,yz,xz,xy) in each column, rows are for every mesh node>,'outputVariableType':exudyn.OutputVariableType.StressLocal}

        #some additional information, needed for checks and easier operation
        self.coordinatesPerNodeType = {'Position':3, 'Position2D':2, 'RigidBodyRxyz':6, 'RigidBodyEP':7} #number of coordinates for a certain node type


    #internal function to convert elements lists of lists to Numpy arrays:
    def ConvertElementsLists2Numpy(self):
        #convert all element lists into np.arrays:
        for dictItem in self.elements:
            for key, value in dictItem.items():
                if isinstance(value, list): #only for lists (or list of lists), not for strings, etc.
                    dictItem[key] = np.array(value)

    #internal function to convert surface lists of lists to Numpy arrays:
    def ConvertSurfaceLists2Numpy(self):
        for dictItem in self.surface:
            for key, value in dictItem.items():
                if isinstance(value, list): #only for lists (or list of lists), not for strings, etc.
                    dictItem[key] = np.array(value)
                
    #internal function to convert numpy arrays to lists of lists:
    def NumpyArray2ListOfLists(self, matrix):
        if isinstance(matrix, np.ndarray):
            matrix = matrix.tolist()

        return matrix

    def GetDictionary(self):
        """get dictionary containing current data of FEMinterface
        """

        data = {'metaData':self.metaData,
                'nodes':self.nodes,
                'elements':self.elements,
                'massMatrix':self.massMatrix,
                'stiffnessMatrix':self.stiffnessMatrix,
                'surface':self.surface,
                'nodeSets':self.nodeSets,
                'elementSets':self.elementSets,
                'modeBasis':self.modeBasis,
                'eigenValues':self.eigenValues,
                'postProcessingModes':self.postProcessingModes,
                }
        return data

    def SetWithDictionary(self, dictData, warn=True, fromNPZ=False):
        """set dictionary containing current data for FEMinterface; used internally
        """
        # for item in dictData['surface']:
        #     if 'Trigs' in item:
        #         if isinstance(item['Trigs'], np.ndarray):
        #             item['Trigs'] = item['Trigs'].tolist()
        #     if 'Quads' in item:
        #         if isinstance(item['Quads'], np.ndarray):
        #             item['Quads'] = item['Quads'].tolist()

        fileVersion = 1 if 'fileVersion' not in dictData else int(dictData['fileVersion'])
        if fileVersion < 1: #adjust this in future for different behavior
            exu.diagnostics.Warn('FEM.fileVersion', 'FEMinterface.SetWithDictionary: illegal fileVersion ' + str(fileVersion))
        #... fileVersion may be used in future

        attrlist = ['metaData', 'nodes', 'elements', 'massMatrix', 'stiffnessMatrix',
                    'surface', 'nodeSets', 'elementSets', 'modeBasis',
                    'eigenValues', 'postProcessingModes']
        listTypes = ['elements', 'surface', 'nodeSets', 'elementSets']
        itemTypes = ['metaData', 'nodes', 'massMatrix', 'stiffnessMatrix', 'modeBasis', 'postProcessingModes'] #can be converted with .item()
        
        for item in attrlist:
            if item in dictData: 
                data = dictData[item]
                if fromNPZ: #do some conversion, otherwise does not work!
                    if item in listTypes:
                        data = data.tolist()
                    if item in itemTypes:
                        data = data.item()
                self.__setattr__(item, data)
            elif warn and item != 'metaData':
                exu.diagnostics.Warn('FEM.dictionaryKey', 'FEMinterface.SetWithDictionary: key '+item+' not found in dictionary')
        
        #the file stores the outputVariableType by name since #2471; older files hold the enum
        self.postProcessingModes = PostProcessingModesFromStorage(self.postProcessingModes)

        self.ConvertElementsLists2Numpy() #if loading old format
        self.ConvertSurfaceLists2Numpy()  #if loading old format
        
        
    def SaveToFile(self, fileName, fileVersion = 4, mode=None):
        """save all data (nodes, elements, ...) to a data filename; this function is much faster than the text-based import functions; note that HDF5 and PKL formats lead to smaller files

        Args:
            fileName: string for path and file name; if no ending is provided ==> ".npz" will be added and NumPy format will be used; alternatives: '.pkl' ending uses Python's pickle method (smaller files) and '.hdf5' uses the HDF5 file format, but requires the python package h5py to be installed!
            fileVersion: FOR EXPERTS: the version stored in the file; must be integer > 0
            mode: default: numpy format ('NPZ'); alternatives: 'HDF5' (requires h5py package) and 'PKL' (pickle)

        Returns:
            stores file

        Note:
            test with 10-node tets and 86154 nodes, 50752 elements and 20 modes (incl. stress modes) gives the timings for save+load: [PKL: 0.76s, HDF5: 0.69s] and file sizes [PKL: 580MB, HDF5: 581MB]
        """
        [fileName, fileExtension, mode] = FileNameToMode(fileName, mode)

        CreateDirectoryForFile(fileName+fileExtension) #(#2493)

        data = self.GetDictionary()
        data['fileVersion'] = fileVersion
        data['type']  = 'FEMinterface'
        #by NAME, so that the file can be read by any exudyn module, #2471
        data['postProcessingModes'] = PostProcessingModesToStorage(self.postProcessingModes)

        if mode == 'NPZ':
            np.savez(fileName + fileExtension, **data)
        if mode == 'PKL':
            import pickle
            with open(fileName+fileExtension, 'wb') as f:
                pickle.dump(data, f) #not good: pickle.HIGHEST_PROTOCOL => switches always to newest protocol
        elif mode == 'HDF5':
            from exudyn.advancedUtilities import SaveDictToHDF5
            SaveDictToHDF5(fileName+fileExtension, data)


            
                    
    def LoadFromFile(self, fileName, forceVersion=None, mode=None):
        """load all data (nodes, elements, ...) from a data filename previously stored with SaveToFile(...).
        this function is much faster than the text-based import functions

        Args:
            fileName: string for path and file name; if no ending is provided ==> ".npz" will be added and NumPy format will be assumed; alternatives: '.pkl' ending uses Python's pickle method and '.hdf5' uses the HDF5 file format, but requires the python package h5py to be installed!
            forceVersion: ignored; it applied to the NPY format of NumPy 1.x, which is no longer read
            mode: the file format, None (from the ending), 'NPZ', 'PKL' or 'HDF5'

        Returns:
            loads data into fem (note that existing values are not overwritten!); returns file version or None if version is not available
        """
        [fileName, fileExtension, mode] = FileNameToMode(fileName, mode)

        fileVersion = None
        try:
            if mode == 'NPZ':
                with np.load(fileName+fileExtension, allow_pickle=True) as dictData:
                    self.SetWithDictionary(dictData,fromNPZ=True)
            elif mode == 'PKL':
                import pickle
                with open(fileName+fileExtension, 'rb') as f:
                    dictData = pickle.load(f)
                self.SetWithDictionary(dictData)
            elif mode == 'HDF5':
                from exudyn.advancedUtilities import LoadDictFromHDF5
                dictData = LoadDictFromHDF5(fileName+fileExtension)
                self.SetWithDictionary(dictData)

            self.ConvertElementsLists2Numpy() #in case that old format is loaded
            self.ConvertSurfaceLists2Numpy()  #in case that old format is loaded
                    
        except Exception as e:
            exu.Print(f'\n\nFEMinterface.LoadFromFile(...) failed:\n{e}\n; check the file name\n')
            raise
        return fileVersion
        




    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #general FEMinterface functionality


    def GetMassMatrix(self, sparse=True):
        """get sparse mass matrix in according format
        """
        if sparse:
            return self.massMatrix
        else:
            return CompressedRowSparseToDenseMatrix(self.massMatrix)

    def GetStiffnessMatrix(self, sparse=True):
        """get sparse stiffness matrix in according format
        """
        if sparse:
            return self.stiffnessMatrix
        else:
            return CompressedRowSparseToDenseMatrix(self.stiffnessMatrix)

    def NumberOfNodes(self):
        """get total number of nodes
        """
        nNodes = 0
        for nodeTypeName in self.nodes:
            nNodes += len(self.nodes[nodeTypeName])
        return nNodes

    def GetNodePositionsAsArray(self):
        """get node points as array; only possible, if there exists only one type of Position nodes

        Note:
            in order to obtain a list of certain node positions, see example

        Example:
            p=GetNodePositionsAsArray(self)[42] #get node 42 position
            nodeList=[1,13,42]
            pArray=GetNodePositionsAsArray(self)[nodeList] #get np.array with positions of node indices
        """
        if len(self.nodes) != 1:
            raise ValueError("ERROR: GetNodePositionsAsArray() only possible for one type of Position nodes!")

        nodeTypeName = list(self.nodes)[0]
        return self.nodes[nodeTypeName]

    def GetNodePositionsMean(self,nodeNumberList):
        """get mean (average) position of nodes defined by list of node numbers
        """
        if len(self.nodes) != 1:
            raise ValueError("ERROR: GetNodesMeanPositions(...) only possible for one type of Position nodes!")

        return np.mean(self.GetNodePositionsAsArray()[nodeNumberList], axis=0)

    def NumberOfCoordinates(self):
        """get number of total nodal coordinates
        """
        nCoordinates = 0
        for nodeTypeName in self.nodes:
            nCoordinates += len(self.nodes[nodeTypeName]) * self.coordinatesPerNodeType[nodeTypeName]
        return nCoordinates
        
        
    def GetRigidBodyInertia(self):
        """get rigid body inertia parameters according to Exudyn's internal RigidBodyInertia class, to be used e.g. for CreateRigidBody
        """
        # get nodes position array and the number of nodes
        nodeArray = self.GetNodePositionsAsArray() # fem interface class function
        nNodes = len(nodeArray)
        # compute inertia via nodes positions and mass matrix (can also be combinations of different materials)
        xRef = nodeArray.flatten()
        xRefTilde = ComputeSkewMatrix(xRef)
        massMatrixSparse = self.GetMassMatrix(sparse=True) # fem interface class function
        inertiaLocal = xRefTilde.T @ massMatrixSparse @ xRefTilde # LARGE MATRIX COMPUTATION
        # compute total mass via FFRFreduced constant matrices
        Phit = np.kron(np.ones(nNodes),np.eye(3)).T
        PhitTM = Phit.T @ massMatrixSparse # LARGE MATRIX COMPUTATION
        Mtt = PhitTM @ Phit
        totalMass = Mtt[0,0] # Mtt must be diagonal matrix with mass in diagonal
        # compute COM
        chiU = 1./totalMass*(PhitTM @ xRef)
        # make rigid body inertia object and return
        return RigidBodyInertia(mass=totalMass, inertiaTensor=inertiaLocal, 
                                com=chiU, inertiaTensorAtCOM=False)        



    def ScaleMassMatrix(self, factor):
        """scale (=multiply) mass matrix with factor
        """
        self.massMatrix *= factor


    def ScaleStiffnessMatrix(self, factor):
        """scale (=multiply) stiffness matrix with factor
        """
        self.stiffnessMatrix *= factor

        
    def AddElasticSupportAtNode(self, nodeNumber, springStiffness=[1e8,1e8,1e8]):
        """modify stiffness matrix to add elastic support (joint, etc.) to a node; nodeNumber zero based (as everywhere in the code...)
        springStiffness must have length according to the node size
        """
        if len(self.nodes) != 1:
            raise ValueError('FEMinterface.AddElasticSupportAtNode: there must be exactly one list of nodes')
        #nodeList = self.nodes(list(self.nodes)[0])
        nodeTypeName = list(self.nodes)[0]
        nodeSize = self.coordinatesPerNodeType[nodeTypeName]
        nCoordinate = nodeNumber * nodeSize
        #exu.Print("AddElasticSupportAtNode, nCoordinate=", nCoordinate)
        
        for i in range(nodeSize):
            self.stiffnessMatrix = self.stiffnessMatrix + scipy.sparse.coo_matrix(([springStiffness[i]], ([nCoordinate+i], [nCoordinate+i])),
                                                                                  shape=self.stiffnessMatrix.shape).tocsr()

    def AddNodeMass(self, nodeNumber, addedMass):
        """modify mass matrix by adding a mass to a certain node, modifying directly the mass matrix
        """
        if len(self.nodes) != 1:
            raise ValueError('FEMinterface.AddNodeMass: there must be exactly one list of nodes')

        #nodeList = self.nodes(list(self.nodes)[0])
        nodeTypeName = list(self.nodes)[0]
        nodeSize = self.coordinatesPerNodeType[nodeTypeName]

        nCoordinate = nodeNumber * nodeSize
        for i in range(nodeSize):
            self.massMatrix = self.massMatrix + scipy.sparse.coo_matrix(([addedMass], ([nCoordinate+i], [nCoordinate+i])),
                                                                        shape=self.massMatrix.shape).tocsr()

    #%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def CreateLinearFEMObjectGenericODE2(self, mbs, color=[0.9,0.4,0.4,1.]):
        """create GenericODE2 object out of (linear) FEM model; uses always the sparse matrix mode, independent of the solver settings; this model can be directly used inside the multibody system as a static or dynamic FEM subsystem undergoing small deformations; computation is several magnitudes slower than ObjectFFRFreducedOrder

        Args:
            mbs: multibody system to which the GenericODE2 is added

        Returns:
            return list [oGenericODE2, nodeList] containing object number of GenericODE2 as well as the list of mbs node numbers of all NodePoint nodes
        """
        femNodes = self.GetNodePositionsAsArray()
        
        #add nodes:
        allNodeList = [] #create node list
        for node in femNodes:
            allNodeList += [mbs.AddNode(eii.NodePoint(referenceCoordinates=node))]
        
        nRows = self.NumberOfCoordinates()
        Mcsr = exu.MatrixContainer()
        Mcsr.SetWithSparseMatrix(self.GetMassMatrix(sparse=True), nRows,nRows,useDenseMatrix=False)
        Kcsr = exu.MatrixContainer()
        Kcsr.SetWithSparseMatrix(self.GetStiffnessMatrix(sparse=True), nRows,nRows,useDenseMatrix=False)
        
        #now add generic body built from FEM model with mass and stiffness matrix (optional damping could be added):
        oGenericODE2 = mbs.AddObject(eii.ObjectGenericODE2(nodeNumbers = allNodeList, 
                                                        massMatrix=Mcsr, 
                                                        stiffnessMatrix=Kcsr,
                                                        #forceVector=np.zeros(nRows), 
                                                        #forceUserFunction=UFforce,
                                                        visualization=eii.VObjectGenericODE2(triangleMesh = self.GetSurfaceTriangles(), 
                                                                                         color=color)
                                                        ))
        return [oGenericODE2, allNodeList]

    #%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def CreateSolidFEM(self, mbs, materialNumber, elementSet=None, nodeNumbers=None, color=[0.9,0.4,0.4,1.], **parameters):
        """add the tetrahedra of the mesh as an ObjectSolidFEM, a geometrically nonlinear mesh of TET4 or TET10 on
        NodePoint nodes with a material item; with its surface as triangleMesh, curved for TET10; further keyword
        arguments are parameters of ObjectSolidFEM, e.g. lumpedMass=True or numberOfIntegrationPoints=5; for a
        material with plasticity, viscoelasticity or the history of a MaterialSolidUser, one NodeGenericData per element
        for the history, as dataNodeNumbers

        Args:
            mbs: the system to which the nodes and the object are added
            materialNumber: the material item, e.g. of mbs.AddMaterial(MaterialSolidBasic(...))
            elementSet: None for all elements, or the name or the index of an element set (GetSolidElements); several
                element sets, e.g. of several materials, are several objects on the same nodes
            nodeNumbers: None: a NodePoint is added for every node of the mesh; or the node list a former call
                returned, so that the objects share their nodes
            color: the color of the drawn surface

        Returns:
            [objectNumber, nodeList]: the number of the ObjectSolidFEM and the mbs node numbers of all mesh nodes,
            in the order of fem.nodes['Position']

        Example:
            fem = FEMinterface()
            fem.ImportMeshFromNGsolve(mesh, meshOrder=2)
            steel = mbs.AddMaterial(MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3))
            [oMesh, nodes] = fem.CreateSolidFEM(mbs, steel)
        """
        if nodeNumbers is None:
            nodeNumbers = [mbs.AddNode(eii.NodePoint(referenceCoordinates=list(p))) for p in self.GetNodePositionsAsArray()]
        elif len(nodeNumbers) != self.NumberOfNodes():
            raise ValueError('FEMinterface.CreateSolidFEM: nodeNumbers must have one node per mesh node')
        elements = self.GetSolidElements(elementSet)
        used = np.unique(elements)                       #the mesh nodes of the object
        local = -np.ones(self.NumberOfNodes(), dtype=int)
        local[used] = np.arange(len(used))
        triangles = SolidElementsSurface(elements)
        if 'dataNodeNumbers' not in parameters:
            nHistory = mbs.GetMaterialHistorySize(materialNumber) #per integration point
            if nHistory != 0:
                nData = nHistory*_SolidPointsPerElement(elements.shape[1], parameters.get('numberOfIntegrationPoints', 0))
                parameters['dataNodeNumbers'] = [mbs.AddNode(eii.NodeGenericData(numberOfDataCoordinates=nData,
                                                                                 initialCoordinates=[0.]*nData))
                                                 for e in range(len(elements))]
        oSolidFEM = mbs.AddObject(eii.ObjectSolidFEM(nodeNumbers=[int(nodeNumbers[k]) for k in used],
                                                     elementNodes=local[elements], materialNumber=materialNumber,
                                                     visualization=eii.VObjectSolidFEM(triangleMesh=local[triangles], color=color),
                                                     **parameters))
        return [oSolidFEM, list(nodeNumbers)]

    def CheckConsistency(self):
        """perform some consistency checks
        """
        nNodes = self.NumberOfNodes()
        #nNodes = len(self.nodes['Position']) #old
        (rows,columns) = self.massMatrix.shape if self.massMatrix is not None else (0, 0)
        if rows != nNodes*3:
            exu.Print("ERROR: CheckConsistency: massMatrix rows different from nodes coordinates dimension")
        if columns != nNodes*3:
            exu.Print("ERROR: CheckConsistency: massMatrix columns different from nodes coordinates dimension")

        (rows,columns) = self.stiffnessMatrix.shape if self.stiffnessMatrix is not None else (0, 0)
        if rows != nNodes*3:
            exu.Print("ERROR: CheckConsistency: stiffnessMatrix rows different from nodes coordinates dimension")
        if columns != nNodes*3:
            exu.Print("ERROR: CheckConsistency: stiffnessMatrix columns different from nodes coordinates dimension")
