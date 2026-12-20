#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The class FEMmodel: its data, storage, matrices and node data; composed of the mixins of the topic files
#           of exudyn.FEM. The deprecated FEMinterface, its subclass with the earlier names and arguments, is in legacy.py.
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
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
from .CMS import _PostProcessingModesFromStorage, _PostProcessingModesToStorage, _CMSMixin
from .importAbaqus import _AbaqusImportMixin
from .importAnsys import _AnsysImportMixin
from .importGmsh import _GmshImportMixin
from .importers import _ImportMixin
from .mesh import _MeshMixin
from .meshExport import _MeshExportMixin
from .meshFromGeometry import _GeometryMeshMixin
from .meshGenerators import _MeshGeneratorMixin
from .misc import CompressedRowSparseToDenseMatrix, _FileNameToMode
from .ngsolveInterface import _NGsolveMixin
from .reducedNonlinear import _ReducedNonlinearMixin
from .stiffening import _StiffeningMixin

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'FEMmodel',
    ]

class FEMmodel(_MeshMixin, _MeshGeneratorMixin, _AbaqusImportMixin, _AnsysImportMixin, _GmshImportMixin, _GeometryMeshMixin, _MeshExportMixin, _ImportMixin, _NGsolveMixin, _CMSMixin, _StiffeningMixin, _ReducedNonlinearMixin):
    """a finite element model: the mesh, its node and element sets, the mass and stiffness matrices, the modes and the
    interfaces; it imports meshes from meshing or FEM programs (NETGEN/NGsolve [NGsolve2022], ABAQUS, ANSYS, ..) or
    creates them, computes the matrices, eigenmodes and reduced bases, stores and loads the data with SaveToFile(...)
    and LoadFromFile(...), and gives the data to the Exudyn objects (ObjectFFRFreducedOrder, ObjectSolidFEM, ...)
    """
    def __init__(self):
        """initialize all data of the FEMmodel by, e.g., `fem = FEMmodel()`

        Example:
            #**** this is not an example, just a description for internal variables ****
            #default values for member variables stored internally in FEMmodel fem and typical structure:
            dictionary of different node lists:
            fem.nodes = {}                 # {'Position':np.array([[x0,y0,z0],...]), 'RigidBodyRxyz':np.array([[x0,y0,z0,alpha0,beta0,gamma0],...]),  },...]
            list of elements (element connectivity):
            fem.elements = []              # [{'Name':'identifier', 'Tet4':np.array([[n0,n1,n2,n3],...]), 'Hex8':np.array([[n0,...,n7],...]),  },...]
            fem.massMatrix = None          # scipy csr_matrix
            fem.stiffnessMatrix= None      # scipy csr_matrix
            surface sets with faces, usually for drawing:
            fem.surface = []               # [{'Name':'identifier', 'Trigs':np.array([[n0,n1,n2],...]), 'Quads':np.array([[n0,...,n3],...]),  },...]
                                           # a quadratic mesh adds 'Trigs6':np.array([[n0,n1,n2,m01,m12,m20],...]), the 6-node triangles drawn curved
            node sets for boundary conditions, etc. (AddNodeSet, GetNodeSet):
            fem.nodeSets = []              # [{'Name':'identifier', 'NodeNumbers':np.array([n_0,...,n_ns]), 'NodeWeights':np.array([w_0,...,w_ns])},...]
            element sets, e.g., for different domains, etc. (AddElementSet, GetElementSet); the element numbers of the mesh (GetSolidElementsByType):
            fem.elementSets = []           # [{'Name':'identifier', 'ElementNumbers':np.array([n_0,...,n_ns])},...]
            surface sets of element faces, for pressures, ties and interfaces (AddSurfaceSet, GetSurfaceSet):
            fem.surfaceSets = []           # [{'Name':'identifier', 'Faces':np.array([[element, face],...])},...]
            the units, the source of the mesh and the materials (SetMaterial, GetMaterial):
            fem.metaData = {}              # {'source':'NGsolve', 'units':'SI', 'materials':[{'elementSet':'' or name, 'material':dict}, ...]}
            nodes holds exactly one node list, 'Position', of the 3D positions of the mesh nodes
            mode basis: 'NormalModes' are eigenmodes, 'HCBmodes' are Craig-Bampton modes including static modes:
            fem.modeBasis = {}             # {'matrix':np.array([[Psi_00,Psi_01, ..., Psi_0m],...,[Psi_n0,Psi_n1, ..., Psi_nm]]),'type':'NormalModes'}
            eigenvalues related to eigenvectors in mode basis:
            fem.eigenValues = []           # np.array([ev0, ev1, ...])
            fem.postProcessingModes = {}   # {'matrix':<matrix (np.array) containing stress components (xx,yy,zz,yz,xz,xy) in each column, rows are for every mesh node>,'outputVariableType':exudyn.OutputVariableType.StressLocal}
            the interfaces of the Craig-Bampton modes of FlexibleIE and PolynomialIE, as returned by GetInterface:
            fem.interfaces = []            # [{'nodes':..., 'weights':..., 'projector':..., ...}, ...]
            the ties of TieSurfaces, each slave node on the shape functions (weights) of a master face, one entry per size of the master faces (3, 4, 6 or 8 nodes):
            fem.ties = []                  # [{'slaveNodes':np.array([s0,...]), 'masterNodes':np.array([[m00,m01,m02],...]), 'weights':np.array([[w00,w01,w02],...])},...]
        """
        self.metaData = {'source':'unknown', 'units':'SI'} # a dictionary with metaData that is used in load/save and can be used by the user for adding additional information (textual description, mesh, geometry, etc.); source contains information on where the mesh has been generated; materials those of SetMaterial
        self.nodes = {}                 # {'Position':np.array([[x0,y0,z0],...]), 'RigidBodyRxyz':np.array([[x0,y0,z0,alpha0,beta0,gamma0],...]),  },...]                     #dictionary of different node lists
        self.elements = []              # [{'Name':'identifier', 'Tet4':np.array([[n0,n1,n2,n3],...]), 'Hex8':np.array([[n0,...,n7],...]),  },...]        #there may be several element sets
        self.massMatrix = None          # scipy csr_matrix; a new one clears modeBasis, eigenValues and postProcessingModes
        self.stiffnessMatrix = None     # scipy csr_matrix; a new one clears modeBasis, eigenValues and postProcessingModes
        self.surface = []             # [{'Name':'identifier', 'Trigs':np.array([[n0,n1,n2],...]), 'Quads':np.array([[n0,...,n3],...]),  },...]           #surface with faces
        self.nodeSets = []              # [{'Name':'identifier', 'NodeNumbers':np.array([n_0,...,n_ns]), 'NodeWeights':np.array([w_0,...,w_ns]) [, 'type':'boundary'] },...]     #for boundary conditions, etc.; type is optional and 'boundary' indicates that node set is used for e.g. HCB modes
        self.elementSets = []           # [{'Name':'identifier', 'ElementNumbers':np.array([n_0,...,n_ns])},...]                                #for different volumes, etc.
        self.surfaceSets = []           # [{'Name':'identifier', 'Faces':np.array([[element, face],...])},...]                                  #faces for pressures, ties, interfaces

        self.geometricStiffening = {}   # of ComputeGeometricStiffeningMatrices: {'loadCases', 'matrices' (k x m x m), 'support', 'basisColumns', 'outsideBasis'}; cleared by a new modeBasis
        self.parametricStiffening = {}  # of ComputeParametricStiffeningMatrices: {'rotationAxis', 'speeds', 'degree', 'referenceSpeed', 'matrices' (d+1 x m x m), 'offsets' (d+1 x m), 'support', 'basisColumns', 'staticStates', 'reducedStaticStates', 'fitError', 'offsetFitError', 'addedModes'}; cleared by a new modeBasis
        self.hyperReduction = {}        # of TrainECSW: {'elementNumbers', 'weights', 'tolerance', 'error', 'basisColumns', 'material', ...}; cleared by a new modeBasis
        self.modeBasis = {}             # {'matrix':np.array([[Psi_00,Psi_01, ..., Psi_0m],...,[Psi_n0,Psi_n1, ..., Psi_nm]]),'type':'NormalModes'}
        self.eigenValues = []           # np.array([ev0, ev1, ...])                                                                             #eigenvalues according to eigenvectors in mode basis
        self.postProcessingModes = {}   # {'matrix':<matrix (np.array) containing stress components (xx,yy,zz,yz,xz,xy) in each column, rows are for every mesh node>,'outputVariableType':exudyn.OutputVariableType.StressLocal}
        self.interfaces = []            # the interfaces of GetInterface used by ComputeHurtyCraigBamptonModes (FlexibleIE, PolynomialIE)
        self.ties = []                  # the ties of TieSurfaces, constraints of the slave nodes on the master faces
        self._ngsolve = None            # the finite element space of ImportMeshFromNGsolve and the positions of its mesh, for backend='ngsolve'; not saved

        #some additional information, needed for checks and easier operation
        self.coordinatesPerNodeType = {'Position':3, 'Position2D':2, 'RigidBodyRxyz':6, 'RigidBodyEP':7} #number of coordinates for a certain node type


    #internal function to convert elements lists of lists to Numpy arrays:
    def _ConvertElementsLists2Numpy(self):
        #convert all element lists into np.arrays:
        for dictItem in self.elements:
            for key, value in dictItem.items():
                if isinstance(value, list): #only for lists (or list of lists), not for strings, etc.
                    dictItem[key] = np.array(value)

    #internal function to convert surface lists of lists to Numpy arrays:
    def _ConvertSurfaceLists2Numpy(self):
        for dictItem in self.surface:
            for key, value in dictItem.items():
                if isinstance(value, list): #only for lists (or list of lists), not for strings, etc.
                    dictItem[key] = np.array(value)
                
    #internal function to convert numpy arrays to lists of lists:
    def _NumpyArray2ListOfLists(self, matrix):
        if isinstance(matrix, np.ndarray):
            matrix = matrix.tolist()

        return matrix

    def GetDictionary(self):
        """get dictionary containing current data of FEMmodel
        """

        data = {'metaData':self.metaData,
                'nodes':self.nodes,
                'elements':self.elements,
                'massMatrix':self.massMatrix,
                'stiffnessMatrix':self.stiffnessMatrix,
                'surface':self.surface,
                'nodeSets':self.nodeSets,
                'elementSets':self.elementSets,
                'surfaceSets':self.surfaceSets,
                'modeBasis':self.modeBasis,
                'eigenValues':self.eigenValues,
                'postProcessingModes':self.postProcessingModes,
                'interfaces':self.interfaces,
                'ties':self.ties,
                'geometricStiffening':self.geometricStiffening,
                'parametricStiffening':self.parametricStiffening,
                'hyperReduction':self.hyperReduction,
                }
        return data

    @property
    def modeBasis(self):
        """the mode basis {'matrix': Psi, 'type': ..., 'frame': ... for HCB modes}; a new one clears geometricStiffening,
        parametricStiffening and hyperReduction"""
        return self._modeBasis

    @modeBasis.setter
    def modeBasis(self, value):
        self._modeBasis = value
        self.geometricStiffening = {} #the matrices of the former basis
        self.parametricStiffening = {}
        self.hyperReduction = {}

    @property
    def massMatrix(self):
        """the mass matrix, a SciPy CSR matrix or None; a new one clears the results of the former matrices:
        modeBasis (and with it geometricStiffening, parametricStiffening and hyperReduction), eigenValues and
        postProcessingModes"""
        return self._massMatrix

    @massMatrix.setter
    def massMatrix(self, value):
        self._massMatrix = value
        self._ClearMatrixResults()

    @property
    def stiffnessMatrix(self):
        """the stiffness matrix, a SciPy CSR matrix or None; a new one clears the results of the former matrices:
        modeBasis (and with it geometricStiffening, parametricStiffening and hyperReduction), eigenValues and
        postProcessingModes"""
        return self._stiffnessMatrix

    @stiffnessMatrix.setter
    def stiffnessMatrix(self, value):
        self._stiffnessMatrix = value
        self._ClearMatrixResults()

    def _ClearMatrixResults(self):
        """delete what was computed from the mass and stiffness matrices, which no longer belongs to them"""
        self.modeBasis = {} #clears the stiffening and the hyper-reduction
        self.eigenValues = []
        self.postProcessingModes = {}

    def SetWithDictionary(self, dictData, warn=True, fromNPZ=False):
        """set dictionary containing current data for FEMmodel; used internally
        """
        fileVersion = 1 if 'fileVersion' not in dictData else int(dictData['fileVersion'])
        if fileVersion < 1:
            exu.diagnostics.Warn('FEM.illegalFileVersion', 'FEMmodel.SetWithDictionary: illegal fileVersion ' + str(fileVersion))

        attrlist = ['metaData', 'nodes', 'elements', 'massMatrix', 'stiffnessMatrix',
                    'surface', 'nodeSets', 'elementSets', 'surfaceSets', 'modeBasis',
                    'eigenValues', 'postProcessingModes', 'interfaces', 'ties', 'geometricStiffening', 'parametricStiffening', 'hyperReduction'] #each before the data it clears: the matrices before the modes, modeBasis before the stiffening
        optionalItems = ['metaData', 'interfaces', 'surfaceSets', 'ties', 'geometricStiffening', 'parametricStiffening', 'hyperReduction'] #not in the files of older versions
        listTypes = ['elements', 'surface', 'nodeSets', 'elementSets', 'surfaceSets', 'interfaces', 'ties']
        itemTypes = ['metaData', 'nodes', 'massMatrix', 'stiffnessMatrix', 'modeBasis', 'postProcessingModes',
                     'geometricStiffening', 'parametricStiffening', 'hyperReduction'] #can be converted with .item()
        
        for item in attrlist:
            if item in dictData: 
                data = dictData[item]
                if fromNPZ: #do some conversion, otherwise does not work!
                    if item in listTypes:
                        data = data.tolist()
                    if item in itemTypes:
                        data = data.item()
                self.__setattr__(item, data)
            elif warn and item not in optionalItems:
                exu.diagnostics.Warn('FEM.dictionaryKeyMissing', 'FEMmodel.SetWithDictionary: key '+item+' not found in dictionary')
        
        #the file stores the outputVariableType by name since #2471; older files hold the enum
        self.postProcessingModes = _PostProcessingModesFromStorage(self.postProcessingModes)

        self._ConvertElementsLists2Numpy() #if loading old format
        self._ConvertSurfaceLists2Numpy()  #if loading old format
        self._CheckNodes('SetWithDictionary')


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
        [fileName, fileExtension, mode] = _FileNameToMode(fileName, mode)

        CreateDirectoryForFile(fileName+fileExtension) #(#2493)

        data = self.GetDictionary()
        data['fileVersion'] = fileVersion
        data['type']  = 'FEMinterface' #the type of the file format, the same for every version
        #by NAME, so that the file can be read by any exudyn module, #2471
        data['postProcessingModes'] = _PostProcessingModesToStorage(self.postProcessingModes)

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
            None; the data of the file replace those of the FEMmodel
        """
        [fileName, fileExtension, mode] = _FileNameToMode(fileName, mode)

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

            self._ConvertElementsLists2Numpy() #in case that old format is loaded
            self._ConvertSurfaceLists2Numpy()  #in case that old format is loaded
                    
        except Exception as e:
            exu.Print(f'\n\nFEMmodel.LoadFromFile(...) failed:\n{e}\n; check the file name\n')
            raise
        return fileVersion
        





    #%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #the named sets and the materials of the mesh
    _setKinds = {'node': ('nodeSets', 'NodeNumbers'), 'element': ('elementSets', 'ElementNumbers'),
                 'surface': ('surfaceSets', 'Faces')}

    def _SetEntry(self, kind, name, caller):
        """the entry of the set of kind ('node', 'element', 'surface') named name"""
        if kind not in FEMmodel._setKinds:
            raise ValueError('FEMmodel.' + caller + ": kind must be 'node', 'element' or 'surface', not " + repr(kind))
        entries = [entry for entry in getattr(self, FEMmodel._setKinds[kind][0]) if entry['Name'] == name]
        if len(entries) != 1:
            raise ValueError('FEMmodel.' + caller + ': ' + ('no ' if len(entries) == 0 else 'several ') + kind
                             + ' sets named ' + repr(name))
        return entries[0]

    def _AddSet(self, kind, name, numbers, caller, **further):
        """add the set of kind named name with the numbers (node or element numbers, or [element, face] rows)"""
        (attribute, key) = FEMmodel._setKinds[kind]
        if not isinstance(name, str) or name == '':
            raise ValueError('FEMmodel.' + caller + ': name must be a non-empty string')
        if any(entry['Name'] == name for entry in getattr(self, attribute)):
            raise ValueError('FEMmodel.' + caller + ': a ' + kind + ' set named ' + repr(name) + ' exists already')
        entry = {'Name': name, key: numbers}
        entry.update(further)
        getattr(self, attribute).append(entry)
        return numbers

    def AddNodeSet(self, name, nodeNumbers, weights=None, boundary=False):
        """add a named set of mesh nodes to nodeSets, e.g. of GetNodesInPlane, for loads, supports or interfaces

        Args:
            name: the name of the set, unique among the node sets
            nodeNumbers: the mesh node numbers, rows of nodes['Position']
            weights: None, or one weight per node, e.g. of GetNodeWeightsFromSurfaceAreas
            boundary: True for an interface of mbs.CreateFFRFReducedOrderObject, which adds a MarkerSuperElementRigid
                for each such set; it needs the weights

        Returns:
            the node numbers as a numpy array of int, sorted and without repetitions
        """
        nodes = np.unique(np.array(nodeNumbers, dtype=int))
        if len(nodes) != len(nodeNumbers):
            raise ValueError('FEMmodel.AddNodeSet: nodeNumbers repeat nodes')
        further = {}
        if weights is not None:
            if len(weights) != len(nodeNumbers):
                raise ValueError('FEMmodel.AddNodeSet: weights must have one value per node')
            order = np.argsort(np.array(nodeNumbers, dtype=int))
            further['NodeWeights'] = np.array(weights, dtype=float)[order]
        elif boundary:
            raise ValueError('FEMmodel.AddNodeSet: a boundary set needs weights')
        if boundary:
            further['type'] = 'boundary'
        return self._AddSet('node', name, nodes, 'AddNodeSet', **further)

    def AddElementSet(self, name, elementNumbers):
        """add a named set of elements to elementSets, e.g. a region of one material

        Args:
            name: the name of the set, unique among the element sets
            elementNumbers: the element numbers of the mesh, the rows of GetSolidElements() for a mesh of one type
                (GetSolidElementsByType)

        Returns:
            the element numbers as a numpy array of int, sorted and without repetitions
        """
        return self._AddSet('element', name, np.unique(np.array(elementNumbers, dtype=int)), 'AddElementSet')

    def AddSurfaceSet(self, name, faces):
        """add a named set of element faces to surfaceSets, for pressures, ties and interfaces

        Args:
            name: the name of the set, unique among the surface sets
            faces: rows [element, face], as GetSolidElementFaces(nodeNumbers) gives them for all elements: the element
                number of the mesh, the local face 0, 1, ... of its type (S1, S2, ... of Abaqus); GetSolidElementFaceNodes
                turns them into the faces of MarkerSuperElementSurface and MarkerNodesSurface

        Returns:
            the faces as a numpy array of int with 2 columns, sorted and without repetitions
        """
        faces = np.array(faces, dtype=int).reshape(-1, 2)
        return self._AddSet('surface', name, np.unique(faces, axis=0).reshape(-1, 2), 'AddSurfaceSet')

    def GetNodeSet(self, name):
        """the mesh node numbers of the node set named name, as a numpy array of int; its weights, if it has them, are
        nodeSets[...]['NodeWeights']"""
        return np.array(self._SetEntry('node', name, 'GetNodeSet')['NodeNumbers'], dtype=int)

    def GetElementSet(self, name):
        """the element numbers of the element set named name, element numbers of the mesh (GetSolidElementsByType), as a
        numpy array of int"""
        return np.array(self._SetEntry('element', name, 'GetElementSet')['ElementNumbers'], dtype=int)

    def GetSurfaceSet(self, name):
        """the faces of the surface set named name, rows [element, face] as in AddSurfaceSet, as a numpy array of int"""
        return np.array(self._SetEntry('surface', name, 'GetSurfaceSet')['Faces'], dtype=int).reshape(-1, 2)

    def CombineSets(self, name, setNames, operation='union', kind='node'):
        """add a set that combines named sets of one kind: their union, their intersection, or the first set without
        the others; the weights of node sets are not combined

        Args:
            name: the name of the new set
            setNames: the names of the sets combined, at least one
            operation: 'union', 'intersection' or 'difference' (the first set without the others)
            kind: 'node', 'element' or 'surface'

        Returns:
            the numbers of the new set, as GetNodeSet, GetElementSet or GetSurfaceSet give them

        Example:
            fem.CombineSets('innerFace', ['face', 'edges'], operation='difference')
        """
        if isinstance(setNames, str) or len(setNames) == 0:
            raise ValueError('FEMmodel.CombineSets: setNames must be a list of set names')
        key = FEMmodel._setKinds.get(kind, (None, None))[1]
        sets = [self._SetEntry(kind, setName, 'CombineSets')[key] for setName in setNames]
        if kind == 'surface':
            rows = [set(map(tuple, np.array(s, dtype=int).reshape(-1, 2))) for s in sets]
        else:
            rows = [set(int(k) for k in s) for s in sets]
        if operation == 'union':
            result = set().union(*rows)
        elif operation == 'intersection':
            result = rows[0].intersection(*rows[1:])
        elif operation == 'difference':
            result = rows[0].difference(*rows[1:])
        else:
            raise ValueError("FEMmodel.CombineSets: operation must be 'union', 'intersection' or 'difference', not "
                             + repr(operation))
        result = sorted(result)
        if kind == 'surface':
            return self._AddSet(kind, name, np.array(result, dtype=int).reshape(-1, 2), 'CombineSets')
        return self._AddSet(kind, name, np.array(result, dtype=int), 'CombineSets')

    def _ElementSetName(self, elementSet, caller):
        """the name of elementSet, given by its name or its index in elementSets; None stays None"""
        if elementSet is None or isinstance(elementSet, str):
            if isinstance(elementSet, str):
                self._SetEntry('element', elementSet, caller)
            return elementSet
        if not 0 <= int(elementSet) < len(self.elementSets):
            raise ValueError('FEMmodel.' + caller + ': no element set with index ' + str(elementSet))
        return self.elementSets[int(elementSet)]['Name']

    def SetMaterial(self, material, elementSet=None, color=None):
        """store the material of the mesh or of one element set in metaData['materials'], saved with the file; used
        by ComputeMassAndStiffnessMatrices and CreateSolidFEM when they are given no material, and its color by the
        bodies of the mesh (GetSurfaceFaceColors). The material of the whole mesh replaces those of the element sets,
        and the material of an element set that of the whole mesh

        Args:
            material: a material item, e.g. MaterialSolidBasic(...), or its dict; a material with Python user
                functions is kept, but not saved
            elementSet: None for the whole mesh, or the name or the index of an element set
            color: None, or the RGBA color of the material in the bodies of the mesh; without it a mesh of several
                materials shows each in a color of a fixed list, by the position of the material in metaData['materials']
        """
        if color is not None and (np.shape(color) != (4,) or not np.all(np.isfinite(np.asarray(color, dtype=float)))):
            raise ValueError('FEMmodel.SetMaterial: color must be a list of 4 values RGBA')
        if not isinstance(material, dict):
            try:
                material = dict(material)
            except TypeError:
                raise ValueError('FEMmodel.SetMaterial: material must be a material item or its dict, not '
                                 + str(type(material).__name__)) from None
        if 'materialType' not in material:
            raise ValueError("FEMmodel.SetMaterial: material is no material item (it has no 'materialType')")
        setName = self._ElementSetName(elementSet, 'SetMaterial')
        stored = self.metaData.get('materials', [])
        if setName is None:
            stored = []
        else:
            stored = [entry for entry in stored if entry['elementSet'] not in ['', setName]]
        entry = {'elementSet': '' if setName is None else setName, 'material': material}
        if color is not None:
            entry['color'] = [float(value) for value in color]
        stored.append(entry)
        self.metaData['materials'] = stored

    def GetMaterial(self, elementSet=None):
        """the material dict stored by SetMaterial (or ComputeMassAndStiffnessMatrices) for the whole mesh or for one
        element set; the material of the whole mesh also for an element set

        Args:
            elementSet: None for the whole mesh, or the name or the index of an element set

        Returns:
            the dict of the material item
        """
        setName = self._ElementSetName(elementSet, 'GetMaterial')
        stored = {entry['elementSet']: entry['material'] for entry in self.metaData.get('materials', [])}
        if setName in stored:
            return stored[setName]
        if '' in stored:
            return stored['']
        if len(stored) == 0:
            raise ValueError('FEMmodel.GetMaterial: no material stored (SetMaterial)')
        raise ValueError('FEMmodel.GetMaterial: the mesh has materials per element set (' + ', '.join(stored)
                         + '), none for ' + ('the whole mesh' if setName is None else repr(setName)))

    def _ElementMaterials(self, where):
        """the materials stored per element set (SetMaterial) for the whole mesh: None for no stored material or one
        of the whole mesh; else (entries, elementMaterials), the entries of metaData['materials'] and the index of the
        entry of each element, in the numbering of the elements (GetSolidElementsByType)"""
        stored = self.metaData.get('materials', [])
        if len(stored) == 0 or (len(stored) == 1 and stored[0]['elementSet'] == ''):
            return None
        nElements = sum(len(numbers) for (numbers, elements) in self.GetSolidElementsByType().values())
        elementMaterials = np.full(nElements, -1)
        for (k, entry) in sorted(enumerate(stored), key=lambda item: item[1]['elementSet'] != ''): #the whole mesh first
            elementMaterials[slice(None) if entry['elementSet'] == '' else self.GetElementSet(entry['elementSet'])] = k
        if np.any(elementMaterials < 0):
            raise ValueError(where + ': ' + str(int(np.sum(elementMaterials < 0))) + ' elements are in no element set '
                             'with a stored material (SetMaterial)')
        return (stored, elementMaterials)

    def _CheckNodes(self, caller):
        """the nodes are one list 'Position' of 3D positions, or none"""
        if len(self.nodes) == 0:
            return
        if list(self.nodes) != ['Position'] or len(np.shape(self.nodes['Position'])) != 2 or np.shape(self.nodes['Position'])[1] != 3:
            raise ValueError('FEMmodel.' + caller + ": nodes must be one list 'Position' of 3D positions; found "
                             + ', '.join(repr(k) + ' ' + str(np.shape(v)) for (k, v) in self.nodes.items()))

    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #general FEMmodel functionality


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
            raise ValueError("FEMmodel.GetNodePositionsMean: only possible for one type of Position nodes")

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
        nodeArray = self.GetNodePositionsAsArray()
        nNodes = len(nodeArray)
        # compute inertia via nodes positions and mass matrix (can also be combinations of different materials)
        xRef = nodeArray.flatten()
        xRefTilde = ComputeSkewMatrix(xRef)
        massMatrixSparse = self.GetMassMatrix(sparse=True)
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

        
    def AddElasticSupportAtNode(self, nodeNumber, springStiffness=(1e8,1e8,1e8)):
        """modify stiffness matrix to add elastic support (joint, etc.) to a node; nodeNumber zero based (as everywhere in the code...)
        springStiffness must have length according to the node size
        """
        if len(self.nodes) != 1:
            raise ValueError('FEMmodel.AddElasticSupportAtNode: there must be exactly one list of nodes')
        nodeTypeName = list(self.nodes)[0]
        nodeSize = self.coordinatesPerNodeType[nodeTypeName]
        nCoordinate = nodeNumber * nodeSize
        
        for i in range(nodeSize):
            self.stiffnessMatrix = self.stiffnessMatrix + scipy.sparse.coo_matrix(([springStiffness[i]], ([nCoordinate+i], [nCoordinate+i])),
                                                                                  shape=self.stiffnessMatrix.shape).tocsr()

    def AddNodeMass(self, nodeNumber, addedMass):
        """modify mass matrix by adding a mass to a certain node, modifying directly the mass matrix
        """
        if len(self.nodes) != 1:
            raise ValueError('FEMmodel.AddNodeMass: there must be exactly one list of nodes')

        nodeTypeName = list(self.nodes)[0]
        nodeSize = self.coordinatesPerNodeType[nodeTypeName]

        nCoordinate = nodeNumber * nodeSize
        for i in range(nodeSize):
            self.massMatrix = self.massMatrix + scipy.sparse.coo_matrix(([addedMass], ([nCoordinate+i], [nCoordinate+i])),
                                                                        shape=self.massMatrix.shape).tocsr()

    #%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def CreateLinearFEMObjectGenericODE2(self, mbs, color=(0.9,0.4,0.4,1.)):
        """create GenericODE2 object out of (linear) FEM model; uses always the sparse matrix mode, independent of the solver settings; this model can be directly used inside the multibody system as a static or dynamic FEM subsystem undergoing small deformations; computation is several magnitudes slower than ObjectFFRFreducedOrder; the same linear model with elements - stresses, pressures on faces, contact, materials per element set - is an ObjectSolidFEM with linearKinematics=True (CreateSolidFEM), whose constant element matrices are computed once

        Args:
            mbs: multibody system to which the GenericODE2 is added
            color: the color [red, green, blue, alpha] of the surface, each in [0, 1]; a mesh with colors of its
                materials (GetSurfaceFaceColors) is drawn in those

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
                                                        visualization=eii.VObjectGenericODE2(triangleMesh = self.GetSurfaceFaceNodes(), faceColors=self.GetSurfaceFaceColors(),
                                                                                         color=color)
                                                        ))
        return [oGenericODE2, allNodeList]

