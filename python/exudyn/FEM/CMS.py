#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  Component mode synthesis: eigenmodes, Hurty-Craig-Bampton modes, postprocessing modes, gyroscopic matrix and
#           Campbell diagram (the mixin _CMSMixin of FEMinterface); the reduced-order FFRF interface
#           ObjectFFRFreducedOrderInterface.
#
# Author:   Johannes Gerstmayr
# Date:     2020-03-10 (created as FEM.py), 2026-11-25 (the package exudyn.FEM)
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

from exudyn.misc.deprecation import DeprecatedArgument
import exudyn as exu
from exudyn.basicUtilities import CreateDirectoryForFile
import exudyn.itemInterface as eii
from exudyn.advancedUtilities import IsListOrArray, PlotLineCode, RoundMatrix
import exudyn.cMath as cMath
from exudyn.rigidBodyUtilities import AngularVelocity2EulerParameters_t, ComputeSkewMatrix, EulerParameters2GLocal, GetRigidBodyNode, RotXYZ2GLocal, RotXYZ2GLocal_t, RotationVector2GLocal, Skew, StrNodeType2NodeType
import numpy as np
from enum import Enum
from .misc import CompressedRowSparseToDenseMatrix, FileNameToMode, VectorDiadicUnitMatrix3D
from .ngsolveInterface import KirchhoffMaterial

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'FiniteElement', 'Tet4', 'CMSObjectComputeNorm', 'ObjectFFRFreducedOrderInterface',
    'HCBstaticModeSelection', 'PostProcessingModesToStorage', 'PostProcessingModesFromStorage',
    ]

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
class FiniteElement:
    """finite element base class for lateron implementations of other finite elements
    """
    def __init__(self, material):
        self.material = material
    
class Tet4(FiniteElement):
    """simplistic 4-noded tetrahedral interface to compute strain/stress at nodal points
    """
    def __init__(self, material):
        super().__init__(material)
    
    #return (per node) linearized strain, linearized stress, reference B-matrix and deformation gradient
    def ComputeMatrices(self, nodalReferenceCoordinates, nodalDisplacements):
        #following routines implemented according to implementation in AMFE (TU-Munich):
        [X1, Y1, Z1, X2, Y2, Z2, X3, Y3, Z3, X4, Y4, Z4] = nodalReferenceCoordinates
        
        Umat = nodalDisplacements.reshape(-1, 3)
        #Xmat = nodalReferenceCoordinates.reshape(-1, 3)

        det = (-X1*Y2*Z3 + X1*Y2*Z4 + X1*Y3*Z2 - X1*Y3*Z4 - X1*Y4*Z2 + X1*Y4*Z3 
              + X2*Y1*Z3 - X2*Y1*Z4 - X2*Y3*Z1 + X2*Y3*Z4 + X2*Y4*Z1 - X2*Y4*Z3 
              - X3*Y1*Z2 + X3*Y1*Z4 + X3*Y2*Z1 - X3*Y2*Z4 - X3*Y4*Z1 + X3*Y4*Z2 
              + X4*Y1*Z2 - X4*Y1*Z3 - X4*Y2*Z1 + X4*Y2*Z3 + X4*Y3*Z1 - X4*Y3*Z2)

        #compute B matrix for reference coordinates
        B0 = 1/det*np.array([
            [-Y2*Z3 + Y2*Z4 + Y3*Z2 - Y3*Z4 - Y4*Z2 + Y4*Z3,
              X2*Z3 - X2*Z4 - X3*Z2 + X3*Z4 + X4*Z2 - X4*Z3,
              -X2*Y3 + X2*Y4 + X3*Y2 - X3*Y4 - X4*Y2 + X4*Y3],
            [ Y1*Z3 - Y1*Z4 - Y3*Z1 + Y3*Z4 + Y4*Z1 - Y4*Z3,
              -X1*Z3 + X1*Z4 + X3*Z1 - X3*Z4 - X4*Z1 + X4*Z3,
              X1*Y3 - X1*Y4 - X3*Y1 + X3*Y4 + X4*Y1 - X4*Y3],
            [-Y1*Z2 + Y1*Z4 + Y2*Z1 - Y2*Z4 - Y4*Z1 + Y4*Z2,
              X1*Z2 - X1*Z4 - X2*Z1 + X2*Z4 + X4*Z1 - X4*Z2,
              -X1*Y2 + X1*Y4 + X2*Y1 - X2*Y4 - X4*Y1 + X4*Y2],
            [ Y1*Z2 - Y1*Z3 - Y2*Z1 + Y2*Z3 + Y3*Z1 - Y3*Z2,
              -X1*Z2 + X1*Z3 + X2*Z1 - X2*Z3 - X3*Z1 + X3*Z2,
              X1*Y2 - X1*Y3 - X2*Y1 + X2*Y3 + X3*Y1 - X3*Y2]])

        #displacement gradient:
        grad = Umat.T @ B0
        #deformation gradient:
        #F = grad + np.eye(3)

        #linearized strain:
        linE = 0.5*(grad + grad.T)
        strainVector = np.array([  linE[0,0],   linE[1,1],   linE[2,2],
                                 2*linE[1,2], 2*linE[0,2], 2*linE[0,1]])
        
        stressVector = self.material.StrainVector2StressVector(strainVector)
        
        # strainVector4 = np.ones((4,1)) @ np.array([[linE[0,0],   linE[1,1],   linE[2,2],
        #                                             2*linE[1,2], 2*linE[0,2], 2*linE[0,1]]])
        strainVector4 = np.ones((4,1)) @ np.array([strainVector])

        stressVector4 = np.ones((4,1)) @ np.array([stressVector])

        #strainvector per node:
        return [strainVector4, stressVector4, B0, grad]



def CMSObjectComputeNorm(mbs, objectNumber, outputVariableType, norm='max', nodeNumberList=[]):
    """compute current (max, min, ...) value for chosen ObjectFFRFreducedOrder object (CMSobject) with exu.OutputVariableType. The function operates on nodal values. This is a helper function, which can be used to conveniently compute output quantities of the CMSobject efficiently and to use it in sensors

    Args:
        mbs: MainSystem of objectNumber
        objectNumber: number of ObjectFFRFreducedOrder in mbs
        outputVariableType: a exu.OutputVariableType out of [StressLocal, DisplacementLocal, VelocityLocal]
        norm: string containing chosen norm to be computed, out of 'Mises', 'maxNorm', 'min', 'max'; 'max' will return maximum of all components (component wise), 'min' does same but for minimum; 'maxNorm' computes np.linalg.norm for every node and then takes maximum of all norms; Mises computes von-Mises stress for every node and then takes maximum of all nodes
        nodeNumberList: list of mesh node numbers (from FEMinterface); if empty [], all nodes are used; otherwise, only given nodes are evaluated

    Returns:
        return value or list of values according to chosen norm as np.array
    """
    #get generic node number containing current coordinates:
    nGeneric = mbs.GetObjectParameter(objectNumber,'nodeNumbers')[1]
    #problem with rigid body coordinates:
    #c = mbs.GetObjectOutputBody(objectNumber,variableType=exu.OutputVariableType.Coordinates,localPosition=[0,0,0])
    #c_t = mbs.GetObjectOutputBody(objectNumber,variableType=exu.OutputVariableType.Coordinates_t,localPosition=[0,0,0])
    
    #see which outputvariable to compute:
    if (mbs.GetObjectParameter(objectNumber,'outputVariableTypeModeBasis') == outputVariableType):
        #get current coordinates:
        c = mbs.GetNodeOutput(nGeneric,variableType=exu.OutputVariableType.Coordinates)
        X = mbs.GetObjectParameter(objectNumber,'outputVariableModeBasis')
        values = np.zeros((X.shape[0], 6))
        #compute stresses in nodes
        #nc = len(c)
        for i in range(len(c)):
            for j in range(6): #6 stress components
                values[:,j] += X[:,6*i+j] * c[i] #
                
    elif outputVariableType == exu.OutputVariableType.DisplacementLocal:
        c = mbs.GetNodeOutput(nGeneric,variableType=exu.OutputVariableType.Coordinates)
        X = mbs.GetObjectParameter(objectNumber,'modeBasis')
        nn = int(X.shape[0]/3)
        values = (X@c).reshape((nn,3))
    elif outputVariableType == exu.OutputVariableType.VelocityLocal:
        c_t = mbs.GetNodeOutput(nGeneric,variableType=exu.OutputVariableType.Coordinates_t)
        X = mbs.GetObjectParameter(objectNumber,'modeBasis')
        nn = int(X.shape[0]/3)
        values = (X@c_t).reshape((nn,3))
    #elif outputVariableType == exu.OutputVariableType.AccelerationLocal:
    #    c_tt = mbs.GetNodeOutput(nGeneric,variableType=exu.OutputVariableType.Coordinates_tt)
    #    X = mbs.GetObjectParameter(objectNumber,'modeBasis')
    #    nn = int(X.shape[0]/3)
    #    values = (X@c_tt).reshape((nn,3))
    else:
        raise ValueError("CMSObjectComputeNorm: illegal outputVariableType")

    #restrict evaluation to given nodes
    if nodeNumberList != []:
        values = values[nodeNumberList]

    if norm == 'max':
        return np.max(values, axis=0)
    elif norm == 'min':
        return np.min(values, axis=0)
    elif norm == 'maxNorm':
        return np.max(np.linalg.norm(values,axis=1))
    elif norm == 'Mises':
        from exudyn.physics import VonMisesStress
        if outputVariableType != exu.OutputVariableType.StressLocal:
            raise ValueError("CMSObjectComputeMaximum: norm = 'Mises' only possible for outputVariableType == StressLocal")
        return np.max(VonMisesStress(values))

    raise ValueError("CMSObjectComputeMaximum: unknown norm")
    return 0


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#+++++          ObjectFFRFreducedOrderTerms              ++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class ObjectFFRFreducedOrderInterface:
    """compute terms necessary for ObjectFFRFreducedOrder
    class used internally in FEMinterface to compute ObjectFFRFreducedOrder dictionary
    this class holds all data for ObjectFFRFreducedOrder user functions
    """
    def __init__(self, femInterface=None, rigidBodyNodeType = 'NodeType.RotationEulerParameters',
                 roundMassMatrix = 1e-13, roundStiffnessMatrix = 1e-13):
        """initialize ObjectFFRFreducedOrderInterface with FEMinterface class
        initializes the ObjectFFRFreducedOrderInterface with nodes, modes, surface description and reduced system matrices from FEMinterface
        data is then transfered to mbs object with classFunction AddObjectFFRFreducedOrderWithUserFunctions(...)

        Args:
            femInterface: must provide nodes, surfaceTriangles, modeBasis, massMatrix, stiffness; if femInterface=None, an empty ObjectFFRFreducedOrderInterface instance is created which may be used to load data with LoadFromFile()
            roundMassMatrix: use this value to set entries of reduced mass matrix to zero which are below the treshold
            roundStiffnessMatrix: use this value to set entries of reduced stiffness matrix to zero which are below the treshold
        """
 
        if femInterface is not None:
            #self.femInterface = femInterface #2023-04-20: removed in order to consistenly store class
            self.modeBasis = femInterface.modeBasis['matrix']
            nodeArray = femInterface.GetNodePositionsAsArray()
            self.trigList = femInterface.GetSurfaceTriangles6() or femInterface.GetSurfaceTriangles() #curved where the mesh is quadratic (#2709)
            self.postProcessingModes = femInterface.postProcessingModes
    
            # stiffnessMatrixCSR = CSRtoScipySparseCSR(femInterface.GetStiffnessMatrix(sparse=True))
            # massMatrixCSR = CSRtoScipySparseCSR(femInterface.GetMassMatrix(sparse=True))
            stiffnessMatrixSparse = femInterface.GetStiffnessMatrix(sparse=True)
            massMatrixSparse = femInterface.GetMassMatrix(sparse=True)
    
            #compute reduced mass and stiffness matrices, only flexible coordinates:
            self.massMatrixReduced = self.modeBasis.T @ massMatrixSparse @ self.modeBasis #LARGE MATRIX COMPUTATION
            self.stiffnessMatrixReduced = self.modeBasis.T @ stiffnessMatrixSparse @ self.modeBasis #LARGE MATRIX COMPUTATION
            RoundMatrix(self.massMatrixReduced, roundMassMatrix*abs(self.massMatrixReduced).max()) #erase off-diagonal terms for higher efficiency ...
            RoundMatrix(self.stiffnessMatrixReduced, roundStiffnessMatrix*abs(self.stiffnessMatrixReduced).max())
    
            #new coordinates:
            #nODE2 = nNodes*3        #non reduced, full coordinates
            #nODE2reduced = nModes
            self.nModes = self.modeBasis.shape[1]                 #number of columns in self.modeBasis is the number of modes to consider
            self.nNodes = len(nodeArray)                #stored in nNodes x 3 np-array
            self.dim3D = len(nodeArray[0])              #dimension of position, assuming that one node exists ....
            
            #the node type itself, also when given as string: the user functions compare it with exu.NodeType (#2873)
            self.rigidBodyNodeType = StrNodeType2NodeType(rigidBodyNodeType) if isinstance(rigidBodyNodeType, str) else rigidBodyNodeType
            if str(self.rigidBodyNodeType) == 'NodeType.RotationEulerParameters':
                self.nODE2rot = 4                       #Euler parameters
            else:
                self.nODE2rot = 3
            
            self.nODE2rigid = self.dim3D + self.nODE2rot
            self.nODE2FFRFreduced = self.nODE2rigid + self.nModes
    
            self.massMatrixFFRFreduced = np.zeros((self.nODE2FFRFreduced,self.nODE2FFRFreduced)) #create larger FFRF mass matrix
    
            #+++++++++++++++++++++++++++++++++++++++++++++++++++++++
            #FFRFreduced constant matrices:
            Phit = np.kron(np.ones(self.nNodes),np.eye(3)).T
            PhitTM = Phit.T @ massMatrixSparse #LARGE MATRIX COMPUTATION
            self.xRef = nodeArray.flatten()          #node reference values in single vector (can be added then to q[7:])
            xRefTilde = ComputeSkewMatrix(self.xRef) #rfTilde without q    
            self.inertiaLocal = xRefTilde.T @ massMatrixSparse @ xRefTilde #LARGE MATRIX COMPUTATION
    
            #+++++++++++++++++++++++++++++++++++++++++++++++++++++++
            #prepare CMS matrices (some already given):
            #according to: A. Zwölfer, J. Gerstmayr. The nodal-based floating frame of reference formulation with modal reduction, Acta Mechanica, 2020, submitted.
            #\bar x = xRef
            #\tilde \bar x = xRefTilde
            #\bar Theta = inertiaLocal
            #\bar mPsiPsi = massMatrixReduced
            #Psi = self.modeBasis
            self.Mtt = PhitTM @ Phit
            self.totalMass = self.Mtt[0,0]                #Mtt must be diagonal matrix with mass in diagonal
            self.PsiTilde = ComputeSkewMatrix(self.modeBasis)
            self.chiU = 1./self.totalMass*(PhitTM @ self.xRef)                 #center of mass
            self.chiUtilde = ComputeSkewMatrix(self.chiU)
            self.mPsiTildePsi = self.PsiTilde.T @ massMatrixSparse @ self.modeBasis         #LARGE MATRIX COMPUTATION
            self.mPsiTildePsiTilde = self.PsiTilde.T @ massMatrixSparse @ self.PsiTilde#LARGE MATRIX COMPUTATION
            self.mPhitTPsi = Phit.T @ massMatrixSparse @ self.modeBasis                #LARGE MATRIX COMPUTATION
            self.mPhitTPsiTilde = Phit.T @ massMatrixSparse @ self.PsiTilde       #LARGE MATRIX COMPUTATION
            self.mXRefTildePsi = xRefTilde.T @ massMatrixSparse @ self.modeBasis       #LARGE MATRIX COMPUTATION
            self.mXRefTildePsiTilde = xRefTilde.T @ massMatrixSparse @ self.PsiTilde    #LARGE MATRIX COMPUTATION
    
            #fill already parts of the mass matrix in order to avoid copying this constant data during user function calls:
            self.massMatrixFFRFreduced[0:3,0:3] = self.Mtt
            #FillInSubMatrix(self.massMatrixReduced, self.massMatrixFFRFreduced, self.nODE2rigid, self.nODE2rigid)
            self.massMatrixFFRFreduced[self.nODE2rigid:,self.nODE2rigid:] = self.massMatrixReduced

    #internal function
    def GetDictionary(self):
        data = {
                'modeBasis': self.modeBasis,
                'trigList': np.array(self.trigList),
                'postProcessingModes': self.postProcessingModes,
                'massMatrixReduced': self.massMatrixReduced,
                'stiffnessMatrixReduced': self.stiffnessMatrixReduced,
                'infoList': np.array([
                    self.nModes,
                    self.nNodes,
                    self.dim3D,
                    self.nODE2rot,
                    self.nODE2rigid,
                    self.nODE2FFRFreduced
                ]),
                'rigidBodyNodeType': str(self.rigidBodyNodeType),
                'xRef': self.xRef,
                'inertiaLocal': self.inertiaLocal,
                'Mtt': self.Mtt,
                'totalMass': self.totalMass,
                'chiU': self.chiU,
                'chiUtilde': self.chiUtilde,
                'mPsiTildePsi': self.mPsiTildePsi,
                'mPsiTildePsiTilde': self.mPsiTildePsiTilde,
                'mPhitTPsi': self.mPhitTPsi,
                'mPhitTPsiTilde': self.mPhitTPsiTilde,
                'mXRefTildePsi': self.mXRefTildePsi,
                'mXRefTildePsiTilde': self.mXRefTildePsiTilde
            }
        return data
    
    #internal function
    def SetWithDictionary(self, data):
        fileVersion = 1 if 'fileVersion' not in data else int(data['fileVersion'])

        if fileVersion == 1:
            self.modeBasis = data['modeBasis']
            self.trigList = data['trigList']
            self.postProcessingModes = data['postProcessingModes']
            self.massMatrixReduced = data['massMatrixReduced']
            self.stiffnessMatrixReduced = data['stiffnessMatrixReduced']

            infoList = data['infoList']
            [self.nModes, self.nNodes, self.dim3D,
             self.nODE2rot, self.nODE2rigid, self.nODE2FFRFreduced] = infoList
            
            if isinstance(data['rigidBodyNodeType'], str):
                self.rigidBodyNodeType = StrNodeType2NodeType(data['rigidBodyNodeType'])
            else:
                self.rigidBodyNodeType = StrNodeType2NodeType(data['rigidBodyNodeType'].item())

            self.xRef = data['xRef']
            self.inertiaLocal = data['inertiaLocal']
            self.Mtt = data['Mtt']
            self.totalMass = data['totalMass']
            self.chiU = data['chiU']
            self.chiUtilde = data['chiUtilde']
            self.mPsiTildePsi = data['mPsiTildePsi']
            self.mPsiTildePsiTilde = data['mPsiTildePsiTilde']
            self.mPhitTPsi = data['mPhitTPsi']
            self.mPhitTPsiTilde = data['mPhitTPsiTilde']
            self.mXRefTildePsi = data['mXRefTildePsi']
            self.mXRefTildePsiTilde = data['mXRefTildePsiTilde']

        else:
            raise ValueError(f"Unsupported fileVersion in ObjectFFRFreducedOrderInterface.LoadFromFile (NPZ): {fileVersion}")

        if not isinstance(self.postProcessingModes,dict): #NPZ
            self.postProcessingModes = self.postProcessingModes.item()

        if not isinstance(self.trigList,list): #NPZ
            self.trigList = self.trigList.tolist()

    def SaveToFile(self, fileName, fileVersion = 1 ):
        """save all data to a data filename; can be used to avoid loading femInterface and FE data

        Args:
            fileName: string for path and file name; without ending, ".npz" is added
            fileVersion: FOR EXPERTS: this allows to store in older format, will be recovered when loading; must be integer; version must by > 0; the default value will change in future!

        Returns:
            stores file
        """

        [fileName, fileExtension, mode] = FileNameToMode(fileName, None)

        CreateDirectoryForFile(fileName+fileExtension) #(#2493)

        data = self.GetDictionary()
        data['fileVersion'] = int(fileVersion)
        data['type'] = 'ObjectFFRFreducedOrderInterface'
        if mode == 'NPZ':
            np.savez(fileName + fileExtension, **data)
        if mode == 'PKL':
            import pickle
            with open(fileName+fileExtension, 'wb') as f:
                pickle.dump(data, f) #not good: pickle.HIGHEST_PROTOCOL => switches always to newest protocol
        elif mode == 'HDF5':
            from exudyn.advancedUtilities import SaveDictToHDF5
            SaveDictToHDF5(fileName+fileExtension, data)
                
    def LoadFromFile(self, fileName, mode=None):
        """load all data (nodes, elements, ...) from a data filename previously stored with SaveToFile(...).
        this function is much faster than the text-based import functions

        Args:
            fileName: string for path and file name; without ending, ".npz" is assumed
            mode: the file format, None (from the ending), 'NPZ', 'PKL' or 'HDF5'

        Returns:
            loads data into fem (note that existing values are not overwritten!)
        """
        [fileName, fileExtension, mode] = FileNameToMode(fileName, mode)
        
            
        
        fileVersion = None
        if mode == 'NPZ':
            with np.load(fileName+fileExtension, allow_pickle=True) as dictData:
                self.SetWithDictionary(dictData)
        elif mode == 'PKL':
            import pickle
            with open(fileName+fileExtension, 'rb') as f:
                dictData = pickle.load(f)
            self.SetWithDictionary(dictData)
        elif mode == 'HDF5':
            from exudyn.advancedUtilities import LoadDictFromHDF5
            dictData = LoadDictFromHDF5(fileName+fileExtension)
            self.SetWithDictionary(dictData)

        self.massMatrixFFRFreduced = np.zeros((self.nODE2FFRFreduced,self.nODE2FFRFreduced)) #create larger FFRF mass matrix
        #fill already parts of the mass matrix in order to avoid copying this constant data during user function calls:
        self.massMatrixFFRFreduced[0:3,0:3] = self.Mtt
        #FillInSubMatrix(self.massMatrixReduced, self.massMatrixFFRFreduced, self.nODE2rigid, self.nODE2rigid)
        self.massMatrixFFRFreduced[self.nODE2rigid:,self.nODE2rigid:] = self.massMatrixReduced
                
        return fileVersion
        
    ##  UFforce: (OPTIONAL, computation is slower) provide a user function, which computes the quadratic velocity vector and applied forces; usually this function reads like:\\ \texttt{def UFforceFFRFreducedOrder(mbs, t, itemIndex, qReduced, qReduced\_t):\\ \phantom{XXXX}return cms.UFforceFFRFreducedOrder(exu, mbs, t, qReduced, qReduced\_t)}

    def AddObjectFFRFreducedOrderWithUserFunctions(self, exu, mbs, 
                                                  positionRef=[0,0,0], 
                                                  initialVelocity=[0,0,0], 
                                                  rotationMatrixRef=[], 
                                                  initialAngularVelocity=[0,0,0],
                                                  gravity=[0,0,0],
                                                  UFforce=0, UFmassMatrix=0,
                                                  massProportionalDamping = 0, stiffnessProportionalDamping = 0,
                                                  color=[0.1,0.9,0.1,1.],
                                                  eulerParametersRef=[],
                                                  name=''):
        r"""add according nodes, objects and constraints for ObjectFFRFreducedOrder object to MainSystem mbs; use this function with userfunctions=0 in order to use internal C++ functionality, which is approx. 10x faster; implementation of userfunctions also available for rotation vector (Lie group formulation), which needs further testing

        Args:
            exu: the exudyn module
            mbs: a MainSystem object
            positionRef: reference position of created ObjectFFRFreducedOrder (set in rigid body node underlying to ObjectFFRFreducedOrder)
            initialVelocity: initial velocity of created ObjectFFRFreducedOrder (set in rigid body node underlying to ObjectFFRFreducedOrder)
            rotationMatrixRef: reference rotation of created ObjectFFRFreducedOrder (set in rigid body node underlying to ObjectFFRFreducedOrder); if [], it becomes the unit matrix
            initialAngularVelocity: initial angular velocity of created ObjectFFRFreducedOrder (set in rigid body node underlying to ObjectFFRFreducedOrder)
            eulerParametersRef: DEPRECATED, use rotationParametersRef or rotationMatrixRef in future: reference euler parameters of created ObjectFFRFreducedOrder (set in rigid body node underlying to ObjectFFRFreducedOrder)
            gravity: set [0,0,0] if no gravity shall be applied, or to the gravity vector otherwise
            UFforce: (OPTIONAL, computation is slower) provide a user function, which computes the quadratic velocity vector and applied forces; see example
            UFmassMatrix: (OPTIONAL, computation is slower) provide a user function, which computes the quadratic velocity vector and applied forces; see example
            massProportionalDamping: Rayleigh damping factor for mass proportional damping (multiplied with reduced mass matrix), added to floating frame/modal coordinates only
            stiffnessProportionalDamping: Rayleigh damping factor for stiffness proportional damping, added to floating frame/modal coordinates only (multiplied with reduced stiffness matrix)
            color: provided as list of 4 RGBA values
            name: name string for FFRFreducedOrder object, rigid body node is 'NodeRigidBody:'+name, GenericODE2 node is 'NodeGeneric:'+name

        Example:
            #example of a user function for forces:
            def UFforceFFRFreducedOrder(mbs, t, itemIndex, qReduced, qReduced_t):
                return cms.UFforceFFRFreducedOrder(exu, mbs, t, qReduced, qReduced_t)
            #example of a user function for mass matrix:
            def UFmassFFRFreducedOrder(mbs, t, itemIndex, qReduced, qReduced\_t):
                return cms.UFmassFFRFreducedOrder(exu, mbs, t, qReduced, qReduced\_t)
        """

        #check chosen rotation parameterization:
        if len(rotationMatrixRef) == 0 and len(eulerParametersRef) == 0:
            rotationMatrixRef=np.diag([1,1,1])
        elif len(rotationMatrixRef) != 0 and len(eulerParametersRef) != 0:
            raise ValueError('AddObjectFFRFreducedOrderWithUserFunctions: rotationMatrixRef or eulerParametersRef must be zero')
        
        nameNodeRigid = '' if name=='' else 'NodeRigidBody:'+name
        nameNodeGeneric = '' if name=='' else 'NodeGeneric:'+name
        
        if len(eulerParametersRef) != 0:
            DeprecatedArgument('eulerParametersRef', '1.11.0', 2029, use='rotationMatrixRef')
            if str(self.rigidBodyNodeType) != 'NodeType.RotationEulerParameters':
                raise ValueError('AddObjectFFRFreducedOrderWithUserFunctions: inconsistent reference rotation parameters and rigidBodyNodeType')
            #compute initial euler parameter velocities from angular velocity vector
            self.rotationParameters_t0 = AngularVelocity2EulerParameters_t(initialAngularVelocity, eulerParametersRef)
            self.rotationParameters0 = eulerParametersRef
    
            #rigid body node for ObjectFFRFreducedOrder
            self.nRigidBody = mbs.AddNode(eii.NodeRigidBodyEP(name=nameNodeRigid, referenceCoordinates=list(positionRef)+list(eulerParametersRef), 
                                                initialVelocities=list(initialVelocity)+list(self.rotationParameters_t0)))
            self.rigidBodyNodeType = exu.NodeType.RotationEulerParameters
        else:
            #compute initial rotation parameter velocities from angular velocity vector
            nodeItem = GetRigidBodyNode(nodeType=self.rigidBodyNodeType, position=positionRef, 
                                        velocity=initialVelocity, rotationMatrix=rotationMatrixRef, 
                                        angularVelocity=initialAngularVelocity)
            nodeItem.name = nameNodeRigid
            self.nRigidBody = mbs.AddNode(nodeItem)
                        
            self.rotationParameters0 = nodeItem.referenceCoordinates[3:]
            self.rotationParameters_t0 = nodeItem.initialVelocities[3:]

        #exu.Print("self.rotationParameters0 =",self.rotationParameters0 )
        #exu.Print("self.rotationParameters_t0 =",self.rotationParameters_t0 )

        self.gravity = gravity
        self.loadGravity = None #only defined if LoadMassProportional is added
        #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
        #check if postProcessingModes exist
        outputVariableModeBasis = []
        outputVariableTypeModeBasis = 0
        #FEM: self.postProcessingModes = {}   # {'matrix':<matrix containing stress components (xx,yy,zz,yz,xz,xy) in each column, rows are for every mesh node>,'outputVariableType':exudyn.OutputVariableType.StressLocal}

        if 'matrix' in self.postProcessingModes:
            #check FEMinterface if modes exist:
            if str(self.postProcessingModes['outputVariableType']) == 'OutputVariableType.StressLocal':
                outputVariableTypeModeBasis = exu.OutputVariableType.StressLocal
            elif str(self.postProcessingModes['outputVariableType']) == 'OutputVariableType.StrainLocal':
                outputVariableTypeModeBasis = exu.OutputVariableType.StrainLocal
            else:
                raise ValueError('AddObjectFFRFreducedOrderWithUserFunctions(...): invalid outputVariableType in postProcessingModes')

            outputVariableModeBasis  = self.postProcessingModes['matrix']
            
        #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
        #generic node for modal coordinates in ObjectFFRFreducedOrder
        self.nGenericODE2 = mbs.AddNode(eii.NodeGenericODE2(name=nameNodeGeneric,
                                                            numberOfODE2Coordinates=self.nModes,
                                                            referenceCoordinates=[0]*self.nModes,
                                                            initialCoordinates=[0]*self.nModes,
                                                            initialCoordinates_t=[0]*self.nModes))

        stiffnessMatrixMC = exu.MatrixContainer()
        stiffnessMatrixMC.SetWithDenseMatrix(self.stiffnessMatrixReduced,useDenseMatrix=False)

        self.dampingMatrixReduced = massProportionalDamping*self.massMatrixReduced+stiffnessProportionalDamping*self.stiffnessMatrixReduced
        if (massProportionalDamping != 0 or stiffnessProportionalDamping != 0):
            dampingMatrixMC = exu.MatrixContainer()
            dampingMatrixMC.SetWithDenseMatrix(self.dampingMatrixReduced, useDenseMatrix=False)
        else:
            dampingMatrixMC=[]

        massMatrixMC = exu.MatrixContainer()
        
        #not needed, as not included in C++ computation until full CMS functionality
        #factMass = 1.
        #if UFmassMatrix != 0:
        #    factMass = 0.
        #massMatrixMC.SetWithDenseMatrix(factMass*self.massMatrixReduced,useDenseMatrix=False)
        
        massMatrixMC.SetWithDenseMatrix(self.massMatrixReduced,useDenseMatrix=False)
        #emptyMC = exu.MatrixContainer()

        #add generic body for FFRF-Object:
        if UFmassMatrix == 0 or UFforce == 0:
            
            self.oFFRFreducedOrder = mbs.AddObject(eii.ObjectFFRFreducedOrder(name=name,
                                                                              nodeNumbers = [self.nRigidBody, self.nGenericODE2], 
                                                                            stiffnessMatrixReduced=stiffnessMatrixMC, 
                                                                            massMatrixReduced=massMatrixMC,
                                                                            dampingMatrixReduced=dampingMatrixMC,
                                                                            modeBasis=self.modeBasis,
                                                                            referencePositions = self.xRef,
                                                                            mass=self.totalMass,
                                                                            inertia=self.inertiaLocal,
                                                                            centerOfMass=self.chiU,
                                                                            mPsiTildePsi = self.mPsiTildePsi,
                                                                            mPsiTildePsiTilde = self.mPsiTildePsiTilde,
                                                                            mPhitTPsi = self.mPhitTPsi,
                                                                            mPhitTPsiTilde = self.mPhitTPsiTilde,
                                                                            mXRefTildePsi = self.mXRefTildePsi,
                                                                            mXRefTildePsiTilde = self.mXRefTildePsiTilde,
                                                                            outputVariableModeBasis = outputVariableModeBasis,
                                                                            outputVariableTypeModeBasis = outputVariableTypeModeBasis,
                                                                            #
                                                                            forceUserFunction=UFforce,
                                                                            massMatrixUserFunction=UFmassMatrix,
                                                                            computeFFRFterms=True, #only compute user function, no internal components ...
                                                                            visualization=eii.VObjectFFRF(triangleMesh = self.trigList, 
                                                                                                        color=color,
                                                                                                        showNodes = True)))

            if np.array(gravity) @ np.array(gravity) != 0.:
                mBody = mbs.AddMarker(eii.MarkerBodyMass(bodyNumber=self.oFFRFreducedOrder))
                self.loadGravity = mbs.AddLoad(eii.LoadMassProportional(markerNumber=mBody, loadVector= gravity))

        else:
            self.oFFRFreducedOrder = mbs.AddObject(eii.ObjectFFRFreducedOrder(name=name,
                                                                              nodeNumbers = [self.nRigidBody, self.nGenericODE2], 
                                                                stiffnessMatrixReduced=stiffnessMatrixMC, 
                                                                massMatrixReduced=massMatrixMC,
                                                                dampingMatrixReduced=dampingMatrixMC,
                                                                modeBasis=self.modeBasis,
                                                                referencePositions = self.xRef,
                                                                forceUserFunction=UFforce,
                                                                massMatrixUserFunction=UFmassMatrix,
                                                                computeFFRFterms=False, #only compaute user function, no internal components ...
                                                                visualization=eii.VObjectFFRF(triangleMesh = self.trigList, 
                                                                                            color=color,
                                                                                            showNodes = True)))

        dictReturn = {'nRigidBody':self.nRigidBody,
                      'nGenericODE2':self.nGenericODE2,
                      'oFFRFreducedOrder':self.oFFRFreducedOrder,
                      'loadGravity':self.loadGravity}

        #not needed any more; Euler parameter constraint included now in ObjectFFRFreducedOrder
        #if self.nODE2rot == 4: #for euler parameters --> add body to constrain EP
        #    epsMass = 1e-3#needed, if not all ffrf terms are included
        #    #add rigid body to node for Euler Parameter constraint:
        #    oAddedBody = mbs.AddObject(ObjectRigidBody(nodeNumber=self.nRigidBody, mass=epsMass, 
        #                                               inertia=[epsMass,epsMass,epsMass,0,0,0])) 
        #    dictReturn['oAddedBody'] = oAddedBody

        return dictReturn



    #+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def UFmassFFRFreducedOrder(self, exu, mbs, t, qReduced, qReduced_t):
        """CMS mass matrix user function; qReduced and qReduced_t contain the coordiantes of the rigid body node and the modal coordinates in one vector!
        """

        Avec = mbs.GetNodeOutput(self.nRigidBody,  exu.OutputVariableType.RotationMatrix)
        A = Avec.reshape((3,3))
        #compute rotation parameters including reference values:
        rp = np.array(qReduced[self.dim3D:self.nODE2rigid]) + np.array(self.rotationParameters0) #add reference values, q are only the change w.r.t. reference values!
        if self.rigidBodyNodeType == exu.NodeType.RotationEulerParameters:
            G = EulerParameters2GLocal(rp)
        elif self.rigidBodyNodeType == exu.NodeType.RotationRotationVector:
            G = RotationVector2GLocal(rp)
        elif self.rigidBodyNodeType ==exu.NodeType.RotationRxyz:
            G = RotXYZ2GLocal(rp)
        else:
            raise ValueError('UFmassFFRFreducedOrder: rotation parameterization not implemented')
        

        zetaI = VectorDiadicUnitMatrix3D(qReduced[self.nODE2rigid:])
        #zeta_tI = VectorDiadicUnitMatrix3D(qReduced_t[self.nODE2rigid:]) #not needed

        #exu.Print("Mtt=",self.massMatrixFFRFreduced[0:3,0:3])
        #exu.Print("Mff=",self.massMatrixFFRFreduced[self.nODE2rigid:,self.nODE2rigid:])
        #Mtt and Mff already filled into massMatrixFFRFreduced
        #Mtr:
        Mtr = -A @ (self.totalMass*self.chiUtilde + self.mPhitTPsiTilde @ zetaI) @ G
        self.massMatrixFFRFreduced[0:self.dim3D, self.dim3D:self.dim3D+self.nODE2rot] = Mtr
        self.massMatrixFFRFreduced[self.dim3D:self.dim3D+self.nODE2rot, 0:self.dim3D] = Mtr.T

        #Mtf:
        Mtf = A @ self.mPhitTPsi
        self.massMatrixFFRFreduced[0:self.dim3D, self.nODE2rigid:] = Mtf 
        self.massMatrixFFRFreduced[self.nODE2rigid:, 0:self.dim3D] = Mtf.T

        #Mrf:
        Mrf = -G.T @ (self.mXRefTildePsi + zetaI.T @ self.mPsiTildePsi)
        self.massMatrixFFRFreduced[self.dim3D:self.nODE2rigid, self.nODE2rigid:] = Mrf
        self.massMatrixFFRFreduced[self.nODE2rigid:, self.dim3D:self.nODE2rigid] = Mrf.T

        #Mrr:
        self.massMatrixFFRFreduced[self.dim3D:self.nODE2rigid, self.dim3D:self.nODE2rigid] = G.T@(self.inertiaLocal + self.mXRefTildePsiTilde @ zetaI + 
                                                                            zetaI.T @ self.mXRefTildePsiTilde.T + 
                                                                            zetaI.T @ self.mPsiTildePsiTilde @ zetaI)@G

        #exu.Print("Mtr=",Mtr)
        #exu.Print("Mtf=",Mtf)
        #exu.Print("Mrf=",Mrf)
        #exu.Print("Mrr=",self.massMatrixFFRFreduced[self.dim3D:self.nODE2rigid, self.dim3D:self.nODE2rigid])

        return self.massMatrixFFRFreduced

    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def UFforceFFRFreducedOrder(self, exu, mbs, t, qReduced, qReduced_t):
        """CMS force matrix user function; qReduced and qReduced_t contain the coordiantes of the rigid body node and the modal coordinates in one vector!
        """
        force = np.zeros(self.nODE2FFRFreduced)

        Avec = mbs.GetNodeOutput(self.nRigidBody,  exu.OutputVariableType.RotationMatrix)
        A = Avec.reshape((3,3))

        #compute rotation parameters including reference values:
        rp = np.array(qReduced[self.dim3D:self.nODE2rigid]) + np.array(self.rotationParameters0) #add reference values, q are only the change w.r.t. reference values!
        # if len(ep) != 4: 
        #     exu.Print("ERROR: equations only implemented for Euler parameters case (terms missing for other formulations)"); exit()

        if self.rigidBodyNodeType == exu.NodeType.RotationEulerParameters:
            G = EulerParameters2GLocal(rp)
        elif self.rigidBodyNodeType == exu.NodeType.RotationRotationVector:
            G = RotationVector2GLocal(rp)
        elif self.rigidBodyNodeType ==exu.NodeType.RotationRxyz:
            G = RotXYZ2GLocal(rp)
            #time derivatives:
            rp_t = np.array(qReduced_t[self.dim3D:self.nODE2rigid])
            G_t = RotXYZ2GLocal_t(rp, rp_t)
            G_tRp_t = G_t @ rp_t
        else:
            raise ValueError('UFforceFFRFreducedOrder: rotation parameterization not implemented')

        zetaI = VectorDiadicUnitMatrix3D(qReduced[self.nODE2rigid:])
        zeta_tI = VectorDiadicUnitMatrix3D(qReduced_t[self.nODE2rigid:])

        omega3D = G @ np.array(qReduced_t[self.dim3D:self.nODE2rigid])
        omega3Dtilde = Skew(omega3D)
        IZetadiadicOmega = np.kron(np.eye(self.nModes), np.array(omega3D)).T

        qReducedFF = np.array(qReduced[self.nODE2rigid:])
        qReduced_tFF = np.array(qReduced_t[self.nODE2rigid:])

        #CMS:
        force[0:self.dim3D] = (A @ omega3Dtilde @ (self.totalMass*self.chiUtilde + self.mPhitTPsiTilde @ zetaI) @ omega3D + 
                               2*A @ self.mPhitTPsiTilde @ zeta_tI @ omega3D) #identical to FFRF up to 1e-16
    
        force[self.dim3D:self.nODE2rigid] = (-G.T @ omega3Dtilde @ (self.inertiaLocal + self.mXRefTildePsiTilde @ zetaI + 
                                                                    zetaI.T @ self.mXRefTildePsiTilde.T + 
                                                                    zetaI.T @ self.mPsiTildePsiTilde @ zetaI ) @ omega3D - 
                                   2*G.T @ (self.mXRefTildePsiTilde @ zeta_tI + zetaI.T @ self.mPsiTildePsiTilde @ zeta_tI ) @ omega3D)  #identical to FFRF up to 1e-16
        
        force[self.nODE2rigid:] = (IZetadiadicOmega.T @ (self.mXRefTildePsiTilde.T + self.mPsiTildePsiTilde @ zetaI) @ omega3D + 
                                   2 * self.mPsiTildePsi.T @ zeta_tI @ omega3D #identical to FFRF up to 1e-16
                                   - self.stiffnessMatrixReduced @ qReducedFF  #stiffness term added to user function, for better distinguishing with internal FFRF
                                   - self.dampingMatrixReduced @ qReduced_tFF) #damping term added to user function, for better distinguishing with internal FFRF

        #exu.Print("fQV=", force)
        #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
        #additional terms for Euler angles:
        if self.rigidBodyNodeType == exu.NodeType.RotationRxyz:
            force[0:self.dim3D] += A @ (self.totalMass*self.chiUtilde + self.mPhitTPsiTilde @ zetaI) @ G_tRp_t
            
            force[self.dim3D:self.nODE2rigid] += -G.T @ (self.inertiaLocal + self.mXRefTildePsiTilde @ zetaI + 
                                                         zetaI.T @ self.mXRefTildePsiTilde.T + 
                                                         zetaI.T @ self.mPsiTildePsiTilde @ zetaI ) @ G_tRp_t
            
            force[self.nODE2rigid:] += (self.mXRefTildePsi.T + self.mPsiTildePsi.T @ zetaI) @ G_tRp_t

        #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
        #add gravity (needs to be tested):
        if True:
            force[0:self.dim3D] += self.totalMass*np.array(self.gravity)
            force[self.dim3D:self.nODE2rigid] += G.T @ (Skew(self.chiU) @ (self.totalMass*A.T @ np.array(self.gravity)))
            force[self.nODE2rigid:] += self.mPhitTPsi.T @ (A.T @ np.array(self.gravity))

            #force[nODE2rigid:] += modeBasis.T @ PhitTM.T @ (A.T @ g)

        return force

    def AddObjectFFRFreducedOrder(self, mbs, 
                                  positionRef=[0,0,0], initialVelocity=[0,0,0], 
                                  rotationMatrixRef=[], initialAngularVelocity=[0,0,0],
                                  massProportionalDamping = 0, stiffnessProportionalDamping = 0,
                                  gravity = [0,0,0],
                                  color=[0.1,0.9,0.1,1.], name=''):
        """add according nodes, objects and constraints for ObjectFFRFreducedOrder object to MainSystem mbs; use this function in order to use internal C++ functionality, which is approx. 10x faster than AddObjectFFRFreducedOrderWithUserFunctions(...)

        Args:
            exu: the exudyn module
            mbs: a MainSystem object
            positionRef: reference position of created ObjectFFRFreducedOrder (set in rigid body node underlying to ObjectFFRFreducedOrder)
            initialVelocity: initial velocity of created ObjectFFRFreducedOrder (set in rigid body node underlying to ObjectFFRFreducedOrder)
            rotationMatrixRef: reference rotation of created ObjectFFRFreducedOrder (set in rigid body node underlying to ObjectFFRFreducedOrder); if [], it becomes the unit matrix
            initialAngularVelocity: initial angular velocity of created ObjectFFRFreducedOrder (set in rigid body node underlying to ObjectFFRFreducedOrder)
            massProportionalDamping: Rayleigh damping factor for mass proportional damping, added to floating frame/modal coordinates only
            stiffnessProportionalDamping: Rayleigh damping factor for stiffness proportional damping, added to floating frame/modal coordinates only
            gravity: set [0,0,0] if no gravity shall be applied, or to the gravity vector otherwise
            color: provided as list of 4 RGBA values
            name: name string for FFRFreducedOrder object, rigid body node is 'NodeRigidBody:'+name, GenericODE2 node is 'NodeGeneric:'+name
        """
        return self.AddObjectFFRFreducedOrderWithUserFunctions(exu=exu, mbs=mbs, 
                                                  positionRef=positionRef, initialVelocity=initialVelocity, rotationMatrixRef=rotationMatrixRef, 
                                                  initialAngularVelocity=initialAngularVelocity,
                                                  massProportionalDamping = massProportionalDamping, stiffnessProportionalDamping = stiffnessProportionalDamping,
                                                  gravity = gravity, color=color, name=name)
    
        

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class HCBstaticModeSelection(Enum):
    """helper calss for function ComputeHurtyCraigBamptonModes, declaring some computation options. It offers the following options:
    - allBoundaryNodes:     compute a single static mode for every boundary coordinate
    - RBE2:                 static modes only for rigid body motion at boundary nodes; using rigid boundary surfaces (additional stiffening)
    - RBE3:                 static modes only for rigid body motion at boundary nodes; averaged rigid body motion at boundary surfaces (leads to deformation at boundaries)
    - noStaticModes:        do not compute static modes, only eigen modes (not recommended; usually only for tests)
    """
    allBoundaryNodes = 1    #compute a single static mode for every boundary coordinate; if this is used, 6 constraints need to be added to the ObjectFFRFreducedOrder, otherwise there is additional rigid body motion!
    RBE2 = 2                #static modes which include (exact / constrained) rigid body motion (3x translation, 3x rotation) at boundary / interface; recommended as basic / simpler method, however, leads to additional stiffening and stress concentration at boundary
    RBE3 = 3                #static modes which include averaged rigid body motion (3x translation, 3x rotation) at boundary / interface; recommended as advanced method; may lead to overly large deformation at boundary
    noStaticModes = 4       #do not compute static modes, only eigen modes (not really recommended; usually only for tests)


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#+++++   FEMinterface - finite element interface class   ++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#postProcessingModes carries an exudyn OutputVariableType. Stored as the enum object, reading the
#file unpickles it and therefore IMPORTS exudyn.exudynCPP - and a process that already holds
#exudynCPPfast then fails with 'type "Real" is already registered', so the data cannot be read at
#all by a second module. The file stores the NAME instead, and the value is converted back on
#load, so nothing changes for the object in memory (#2471).
def PostProcessingModesToStorage(postProcessingModes):
    """replace the outputVariableType enum by its name, on a COPY; used before writing a file"""
    if not isinstance(postProcessingModes, dict) or 'outputVariableType' not in postProcessingModes:
        return postProcessingModes
    storedModes = dict(postProcessingModes) #the live object keeps its enum
    storedModes['outputVariableType'] = str(storedModes['outputVariableType'])
    return storedModes

def PostProcessingModesFromStorage(postProcessingModes):
    """turn the outputVariableType name back into the enum; files written before #2471 hold the
    enum itself and are left as they are"""
    if not isinstance(postProcessingModes, dict) or 'outputVariableType' not in postProcessingModes:
        return postProcessingModes
    outputVariableType = postProcessingModes['outputVariableType']
    if isinstance(outputVariableType, str):
        typeName = outputVariableType.replace('OutputVariableType.','')
        if not hasattr(exu.OutputVariableType, typeName):
            raise ValueError('FEMinterface: unknown outputVariableType in postProcessingModes: '
                             + outputVariableType)
        postProcessingModes['outputVariableType'] = getattr(exu.OutputVariableType, typeName)
    return postProcessingModes


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class _CMSMixin:
    """the eigenmodes, the Hurty-Craig-Bampton modes, the postprocessing modes, the gyroscopic matrix and the Campbell diagram, the samples of curves; a part of FEMinterface, which holds the data"""
        
        
    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #+++++++++++      COMPUTATIONAL FUNCTIONS            ++++++++++++++++++++++
    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
            
    def GetGyroscopicMatrix(self, rotationAxis=2, sparse=True):
        """get gyroscopic matrix in according format; rotationAxis=[0,1,2] = [x,y,z]
        """
        #create gyroscopic terms
        nNodes = self.NumberOfNodes()
        if rotationAxis == 0:
            X=np.array([[ 0.,  0.,  0.],
                        [ 0.,  0., -1.],
                        [ 0.,  1.,  0.]])
        elif rotationAxis == 1:
            X=np.array([[ 0.,  0.,  1.],
                        [ 0.,  0.,  0.],
                        [-1.,  0.,  0.]])
        elif rotationAxis == 2:
            X=np.array([[ 0., -1.,  0.],
                        [ 1.,  0.,  0.],
                        [ 0.,  0.,  0.]])
            
        if sparse:
            from scipy import sparse
            xBlock = sparse.kron(sparse.eye(nNodes), X) #create big block-diagonal matrix
            G=np.dot(xBlock,self.massMatrix)
        else:
            xBlock = np.kron(np.eye(nNodes), X) #create big block-diagonal matrix
            G=np.dot(xBlock,CompressedRowSparseToDenseMatrix(self.massMatrix))

        return G
        
    #%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def CurveSamples(self, segments, sampleParameters, numberOfNodes=4):
        """the samples of a curve embedded in the mesh, for MarkerSuperElementCurve: each sample is the point of the curve
        at its parameter, as the weighted mean of the numberOfNodes mesh nodes nearest to it, with the affine weights of
        least norm that reproduce the point exactly (a single node where the point is a node); the curve and the mesh in
        the same coordinates, those of the mesh nodes (the body frame of an ObjectFFRFreducedOrder)

        Args:
            segments: the matrix of the curve, as exudyn.curves writes it, in the coordinates of the mesh
            sampleParameters: the curve parameters of the samples, increasing
            numberOfNodes: the number of mesh nodes of a sample, at least 4, not all in a plane near the sample

        Returns:
            a dict with sampleParameters, meshNodeNumbers, numberOfMeshNodes, weightingFactors and referenceSegments,
            the parameters of MarkerSuperElementCurve: MarkerSuperElementCurve(bodyNumber=body, **fem.CurveSamples(...))
        """
        from exudyn.cUtilities import Curve
        nodes = np.array(self.GetNodePositionsAsArray(), dtype=float)
        if len(nodes) == 0:
            raise ValueError('FEMinterface.CurveSamples: the mesh has no nodes')
        if numberOfNodes < 4:
            raise ValueError('FEMinterface.CurveSamples: numberOfNodes must be at least 4')
        curve = Curve(np.array(segments, dtype=float))
        size = np.max(np.max(nodes, axis=0) - np.min(nodes, axis=0))
        meshNodeNumbers, numberOfMeshNodes, weightingFactors = [], [], []
        for s in sampleParameters:
            point = np.array(curve.Evaluate(curve.FindSegment(s), s)['position'][0])
            distances = np.array([cMath.norm(x - point) for x in nodes])
            nearest = list(np.argsort(distances)[:numberOfNodes])
            if distances[nearest[0]] <= 1e-12*size:
                (selected, weights) = ([nearest[0]], np.array([1.]))
            else:
                A = np.vstack([np.ones(len(nearest)), nodes[nearest].T])
                weights = np.linalg.lstsq(A, np.concatenate([[1.], point]), rcond=None)[0]
                selected = nearest
                if cMath.norm(nodes[selected].T @ weights - point) > 1e-8*size:
                    raise ValueError('FEMinterface.CurveSamples: the point of the curve at s = ' + str(s) + ' is not reproduced by its '
                                     + str(numberOfNodes) + ' nearest mesh nodes; use more nodes')
                kept = [k for k in range(len(selected)) if abs(weights[k]) > 1e-12*np.max(np.abs(weights))] #without the zero weights
                (selected, weights) = ([selected[k] for k in kept], weights[kept])
            meshNodeNumbers += [int(i) for i in selected]
            numberOfMeshNodes.append(len(selected))
            weightingFactors += list(weights)
        return {'sampleParameters': list(sampleParameters), 'meshNodeNumbers': meshNodeNumbers, 'numberOfMeshNodes': numberOfMeshNodes,
                'weightingFactors': weightingFactors, 'referenceSegments': np.array(segments, dtype=float)}
        
    #%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def ComputeEigenmodes(self, nModes, excludeRigidBodyModes = 0, useSparseSolver = True):
        """compute nModes smallest eigenvalues and eigenmodes from mass and stiffnessMatrix; store mode vectors in modeBasis, but exclude a number of 'excludeRigidBodyModes' rigid body modes from modeBasis; uses scipy for solution of generalized eigenvalue problem

        Args:
            nModes: prescribe the number of modes to be computed; total computed modes are  (nModes+excludeRigidBodyModes), but only nModes with smallest absolute eigenvalues are considered and stored
            excludeRigidBodyModes: if rigid body modes are expected (in case of free-free modes), then this number specifies the number of eigenmodes to be excluded in the stored basis (usually 6 modes in 3D)
            useSparseSolver: for larger systems, the sparse solver needs to be used, which iteratively solves the problem and uses a random number generator (internally in ARPACK): therefore, results are not fully repeatable!!!

        Returns:
            eigenmodes are stored internally in FEMinterface as 'modeBasis' and eigenvalues as 'eigenValues'

        Note:
            for NGsolve / Netgen meshes, see the according ComputeEigenmodesNGsolve function, which is usually much faster
        """
        if not useSparseSolver:
            #unsorted, dense eigen vectors
            from scipy.linalg import eigh#, solve, eig #eigh for symmetric matrices, positive definite

            K = self.GetStiffnessMatrix(sparse=False)
            M = self.GetMassMatrix(sparse=False)

            [eigVals, eigVecs] = eigh(K,M) #this gives omega^2 ... squared eigen frequencies (rad/s)
            self.modeBasis = {'matrix':eigVecs[:,excludeRigidBodyModes:excludeRigidBodyModes + nModes], 'type':'NormalNodes'}
            self.eigenValues = abs(eigVals)
        else:
            #sorted, sparse eigen vectors
            from scipy.sparse.linalg import eigsh #eigh for symmetric matrices, positive definite

            K = self.GetStiffnessMatrix(sparse=True)
            M = self.GetMassMatrix(sparse=True)
            #optional, using shift-invert mode; DOES NOT WORK:
            #guess for smallest eigenvalue:
            #n=self.NumberOfCoordinates()
            #mMax = self.GetMassMatrix(sparse=True)[:,2].sum()/3 #take total mass
            #kMax = self.GetStiffnessMatrix(sparse=True)[:,2].max()   #assume only one node fixed
            #omegaMin = kMax/mMax*0.1 #factor 0.1 in order to make guess not too large
            #exu.Print("min freq=", np.sqrt(omegaMin)/(2*np.pi))
            #[eigVals, eigVecs] = eigsh(A=K, k=nModes+excludeRigidBodyModes, M=M, which='SM', sigma=omegaMin) #this gives omega^2 ... squared eigen frequencies (rad/s)

            #use "LM" (largest magnitude), but shift-inverted mode with sigma=0, to find the zero-eigenvalues:
            #see https://docs.scipy.org/doc/scipy/reference/tutorial/arpack.html
            [eigVals, eigVecs] = eigsh(A=K, k=nModes+excludeRigidBodyModes, M=M, 
                                       which='LM', sigma=0, mode='normal') #try modes 'normal','buckling' and 'cayley'
            
            #[eigVals, eigVecs] = eigsh(A=K, k=nModes+excludeRigidBodyModes, M=M, which='SM') #this gives omega^2 ... squared eigen frequencies (rad/s)

            self.modeBasis = {'matrix':eigVecs[:,excludeRigidBodyModes:excludeRigidBodyModes + nModes], 
                              'type':'NormalModes'}
            self.eigenValues = abs(eigVals[excludeRigidBodyModes:excludeRigidBodyModes + nModes])

    #%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
    def ComputeEigenModesWithBoundaryNodes(self, 
                                      boundaryNodes,
                                      nEigenModes, 
                                      useSparseSolver = True):
        """compute eigenmodes, using a set of boundary nodes that are all fixed; very similar to ComputeEigenmodes, but with additional definition of (fixed) boundary nodes.

        Args:
            boundaryNodes: a list of boundary node indices, refering to 'Position' type nodes in FEMinterface; all coordinates of these nodes are fixed for the computation of the modes
            nEigenModes: prescribe the number of modes to be computed; only nEigenModes with smallest abs(eigenvalues) are considered and stored
            useSparseSolver: [yet NOT IMPLEMENTED] for larger systems, the sparse solver needs to be used, which iteratively solves the problem and uses a random number generator (internally in ARPACK): therefore, results are not fully repeatable!!!

        Returns:
            eigenmodes are stored internally in FEMinterface as 'modeBasis' and eigenvalues as 'eigenValues'
        """
        if not useSparseSolver:
            #unsorted, dense eigen vectors
            from scipy.linalg import eigh#, solve, eig #eigh for symmetric matrices, positive definite
    
            K = self.GetStiffnessMatrix(sparse=False)
            M = self.GetMassMatrix(sparse=False)
            
            if len(boundaryNodes) != 0:
                #sizes of internal and boundary nodes:
                n = len(M)
                nb = len(boundaryNodes)*3
                ni = n-nb
        
                #compute indices for internal and boundary DOF/coordinates:
                DOFb = []
                for node in boundaryNodes:
                    DOFb += [node*3,node*3+1,node*3+2]
                
                DOFb = np.array(DOFb)
                DOFb.sort()
                DOFi = np.arange(n)
                DOFi = np.delete(DOFi, DOFb)
                DOFstatic = np.arange(nb) #for final mapping of boundary coordinates
                DOFeig = np.arange(nb,nb+nEigenModes) #for final mapping of eigenmode coordinates
                
                exu.Print("n=", n, ", nb=",nb, ", ni=", ni)
                #exu.Print("DOFb=", DOFb)
                #exu.Print("DOFi=", DOFi)
                
                #create mass and stiffness matrices with new indices:
                Mii = M[np.ix_(DOFi,DOFi)]
                Kii = K[np.ix_(DOFi,DOFi)]
                Kib = K[np.ix_(DOFi,DOFb)]
    
                exu.Print("solve eigenvalues...")
                [eigVals, eigVecs] = eigh(Kii,Mii) #this gives omega^2 ... squared eigen frequencies (rad/s)
    
                exu.Print("solve static modes...")
                KiiInvKib = -np.linalg.inv(Kii) @ Kib
    
                exu.Print("assemble matrices ...")
                if False:
                    modeBasis = np.zeros((n, nb+nEigenModes))
                    modeBasis[np.ix_(DOFi,DOFeig)] = eigVecs[:,:nEigenModes]
                    modeBasis[np.ix_(DOFb,DOFstatic)] = np.eye(nb)
                    modeBasis[np.ix_(DOFi,DOFstatic)] = KiiInvKib
                else:
                    modeBasis = np.zeros((n, nEigenModes))
                    DOFeig = np.arange(nEigenModes) #for final mapping of eigenmode coordinates
                    modeBasis[np.ix_(DOFi,DOFeig)] = eigVecs[:,:nEigenModes]
                
                #exu.Print(modeBasis.shape)
                #exu.Print(modeBasis.round(2))
               
                self.modeBasis = {'matrix':modeBasis, 'type':'NormalModes'}
                self.eigenValues = abs(eigVals)
    
            else:
                [eigVals, eigVecs] = eigh(K,M) #this gives omega^2 ... squared eigen frequencies (rad/s)
                self.modeBasis = {'matrix':eigVecs[:,0:nEigenModes], 'type':'NormalNodes'}
                self.eigenValues = abs(eigVals)
        else:
            raise ValueError("ComputeEigenModesWithBoundaryNodes: only implemented for dense mode")
    
    
    
    
    #%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
    def ComputeHurtyCraigBamptonModes(self,
                                  boundaryNodesList,
                                  nEigenModes, 
                                  useSparseSolver = True,
                                  computationMode = HCBstaticModeSelection.RBE2,
                                  boundaryNodesWeights = [],
                                  excludeRigidBodyMotion = True,
                                  RBE3secondMomentOfAreaWeighting = True,
                                  numberOfRigidBodyModes = None,
                                  verboseMode = False,
                                  timerTreshold = 20000):
        """compute static  and eigen modes based on Hurty-Craig-Bampton, for details see theory part [Section](#sec:theory:CMS). Note that this function may need significant time, depending on your hardware, but 50.000 nodes will require approx. 1-2 minutes and more nodes typically raise time more than linearly.

        Args:
            boundaryNodesList: [nodeList0, nodeList1, ...] a list of node lists, each of them representing a set of 'Position' nodes for which a rigid body interface (displacement/rotation and force/torque) is created; NOTE THAT boundary nodes may not overlap between the different node lists (no duplicated node indices!)
            nEigenModes: number of eigen modes in addition to static modes (may be zero for RBE2/RBE3 computationMode); eigen modes are computed for the case where all rigid body motions at boundaries are fixed; only smallest nEigenModes absolute eigenvalues are considered
            useSparseSolver: for more than approx.~500 nodes, it is recommended to use the sparse solver; dense mode not available for RBE3
            computationMode: see class HCBstaticModeSelection for available modes; select RBE2 / RBE3 as standard, which is both efficient and accurate and which uses rigid-body-interfaces (6 independent modes) per boundary; RBE3 mode uses singular value decomposition, which requires full matrices for boundary nodes; this becomes slow in particular if the number of a single boundary node set gets larger than 500 nodes
            boundaryNodesWeights: according list of weights with same order as boundaryNodesList, as returned e.g. by FEMinterface.GetNodeWeightsFromSurfaceAreas(...)
            excludeRigidBodyMotion: if True (recommended), the first set of boundary modes is eliminated, which defines the reference conditions for the FFRF object
            RBE3secondMomentOfAreaWeighting: if True, the weighting of RBE3 boundaries is done according to second moment of area; if False, the more conventional (but less appropriate) quadratic distance to reference point weighting is used
            numberOfRigidBodyModes: only used in case that no boundary interfaces (node lists) exist, then the rigid body motion can be excluded using this number of rigid body modes (in 3D usually)
            verboseMode: if True, some additional output is printed
            timerTreshold: for more DOF than this number, CPU times are printed even with verboseMode=False

        Returns:
            stores computed modes in self.modeBasis and abs(eigenvalues) in self.eigenValues

        Note:
            for NGsolve / Netgen meshes, see the according ComputeHurtyCraigBamptonModesNGsolve function, which is usually much faster - currently only implemented for RBE2 case
        """

        #only makes sense for RBE3 modes:  positionOnlyModes: provide empty list [] to compute rigid body interfaces for all boundary node lists, or a boolean list [False, False, True, ...] to indicate which modes only have 3 position but no rotation modes; only valid for computationMode = RBE2 
        #unsorted, dense eigen vectors
        from scipy.linalg import eigh#, solve, eig #eigh for symmetric matrices, positive definite
        from scipy.linalg import block_diag
        import time #for some timers
    
        addRotationModes = 1 #may become an argument in future ...
    
    
        if useSparseSolver: 
            from scipy.sparse.linalg import eigsh, factorized #eigh for symmetric matrices, positive definite
    
            K = self.GetStiffnessMatrix(sparse=True)
            M = self.GetMassMatrix(sparse=True)
    
        else: #not recommended for more than 2000 nodes (6000 DOF)!
            if computationMode == HCBstaticModeSelection.RBE3:
                raise ValueError('ComputeHurtyCraigBamptonModes: RBE3 mode only available in sparse mode')
    
            K = self.GetStiffnessMatrix(sparse=False)
            M = self.GetMassMatrix(sparse=False)
    
        n = M.shape[0] #size of mass and stiffness matrix; assume square matrix!
        verboseTimer = n>timerTreshold or verboseMode
    
    
        for bnl in boundaryNodesList:
            if not IsListOrArray(bnl,checkIfNoneEmpty=True):
                raise ValueError('ComputeHurtyCraigBamptonModes: boundaryNodesList must contain non-empty node lists')
                
    
            
        if len(boundaryNodesWeights) != 0:
            if len(boundaryNodesWeights) != len(boundaryNodesList):
                raise ValueError('ComputeHurtyCraigBamptonModes: boundaryNodesWeights must be either empty or have same dimension as boundaryNodesList')
            for i in range(len(boundaryNodesList)):
                if len(boundaryNodesWeights[i]) != len(boundaryNodesList[i]):
                    raise ValueError('ComputeHurtyCraigBamptonModes: boundaryNodesWeights and boundaryNodesList must have same dimension for every sublist')
            BNWlist = list(boundaryNodesWeights)
        else: #create boundaryNodesWeights
            BNWlist = []
            for i in range(len(boundaryNodesList)):
                nBNL = len(boundaryNodesList[i])
                BNWlist += [1/nBNL*np.ones(nBNL)]
        
        
        #implementation with RBE2 boundary mode
        if len(boundaryNodesList) != 0:
            
            nb = 0
            DOFb = []
            nNodeLists = len(boundaryNodesList)
            if 'Position' not in self.nodes or len(self.nodes) != 1:
                raise ValueError('ComputeHurtyCraigBamptonModes: nodes in FEMinterface must be of position type!')
            nodesPos = self.nodes['Position']
            boundaryNodesMidPoints = []
            
            #determine sizes and some parameters:
            for boundaryIndex, boundaryNodes in enumerate(boundaryNodesList):
            #sizes of internal and boundary nodes:
                nb += len(boundaryNodes)*3
                #compute indices for internal and boundary DOF/coordinates:
                for node in boundaryNodes:
                    DOFb += [node*3,node*3+1,node*3+2]
    
                #compute midpoints of boundary nodes:
                p = np.zeros(3)
                for nodeIndex, node in enumerate(boundaryNodes):
                    #OLD, without weighting: p += nodesPos[node]
                    p += BNWlist[boundaryIndex][nodeIndex]*nodesPos[node]
                
                #OLD, without weighting: boundaryNodesMidPoints += [p*(1./len(boundaryNodes))]
                boundaryNodesMidPoints += [p]
    
            if verboseMode:
                exu.Print('calculated boundary midpoints=', boundaryNodesMidPoints)
    
            #compute boundary and internal DOF numbers:
            DOFb = np.array(DOFb)
            DOFi = np.arange(n)
            DOFi = np.delete(DOFi, DOFb) #sorting not needed for DOFb
                    
            #create mass and stiffness matrices with new indices:
            if useSparseSolver: 
                #A = B.tocsr()[np.array(list1),:].tocsc()[:,np.array(list2)] faster?
                #takes 0,042 seconds for 16000 nodes ...
                Mii = M[DOFi,:][:,DOFi] #these matrices are np.array (dense) or sparse ...
                Kii = K[DOFi,:][:,DOFi]
                Kib = K[DOFi,:][:,DOFb]
                if computationMode == HCBstaticModeSelection.RBE3:
                    Kbi = K[DOFb,:][:,DOFi] #Kib.T may be used alternatively ...
                    Kbb = K[DOFb,:][:,DOFb]
                    
                    Mbi = M[DOFb,:][:,DOFi] 
                    Mib = M[DOFi,:][:,DOFb] 
                    Mbb = M[DOFb,:][:,DOFb] 
                
            else:
                #works also for sparse matrices, but computes dense matrices in between ...
                Mii = M[np.ix_(DOFi,DOFi)] 
                Kii = K[np.ix_(DOFi,DOFi)]
                Kib = K[np.ix_(DOFi,DOFb)]
            #Mii, Kii, Kib are now np.array (dense) or sparse ...
        
            #%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
            if nEigenModes != 0 and computationMode != HCBstaticModeSelection.RBE3:
                if verboseTimer: exu.Print("compute eigenvalues and eigenvectors... "); start_time = time.time()
                if useSparseSolver: 
                    #for details on solver settings, see selfComputeEigenmodes(...)
                    [eigVals, eigVecs] = eigsh(A=Kii, k=nEigenModes, M=Mii, 
                                               which='LM', sigma=0, mode='normal') #try modes 'normal','buckling' and 'cayley'
                else:
                    [eigVals, eigVecs] = eigh(Kii,Mii) #this gives omega^2 ... squared eigen frequencies (rad/s)
                if verboseTimer: exu.Print("   ... needed %.3f seconds" % (time.time() - start_time))
    
            #for testing and for case where only one boundary exists, which is eliminated afterwards ...
            if computationMode == HCBstaticModeSelection.allBoundaryNodes: #quite inefficient, because it 
                modeBasis = np.zeros((n, nb+nEigenModes))
                DOFstatic = np.arange(nb) #for final mapping of boundary coordinates
                if nEigenModes != 0:
                    DOFeig = np.arange(nb,nb+nEigenModes) #for final mapping of eigenmode coordinates
                    modeBasis[np.ix_(DOFi,DOFeig)] = eigVecs[:,:nEigenModes]
                
                modeBasis[np.ix_(DOFb,DOFstatic)] = np.eye(nb)
                if verboseTimer: exu.Print("factorize Kii... "); start_time = time.time()
                if useSparseSolver: 
                    invKii = factorized(Kii.tocsc()) #factorized expects csc format, otherwise warning
                    KiiInvKib = invKii(-Kib.toarray())
                else:
                    KiiInvKib = -np.linalg.inv(Kii) @ Kib
                if verboseTimer: exu.Print("   ... needed %.3f seconds" % (time.time() - start_time))
                modeBasis[np.ix_(DOFi,DOFstatic)] = KiiInvKib
    
            #%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
            #leading to infinitly stiff (rigid) boundaries; adds additional stiffening:
            elif computationMode == HCBstaticModeSelection.RBE2:
                rbSize = 3 + 3*addRotationModes #size of rigid body coordinates (3 for translation, 6 for translation+rotation)
                nbRBE = (nNodeLists-int(excludeRigidBodyMotion))*rbSize #number of chosen static modes, 6 DOF per rigid body interface; exclude first rigid body boundary in order to suppress rigid body motion of static modes
    
                modeBasis = np.zeros((n, nbRBE+nEigenModes))
                if nEigenModes != 0:
                    DOFeig = np.arange(nbRBE,nbRBE+nEigenModes) #for final mapping of eigenmode coordinates
                    modeBasis[np.ix_(DOFi,DOFeig)] = eigVecs[:,:nEigenModes]
                
                #create list of mappings between average rigid body motion and boundary DOF matrix
                rigidBodyMappings = [[]]*nNodeLists #list of mappings
                cntBoundary = 0 #counter for boundaryNodeLists / number of interfaces
                for boundaryNodes in boundaryNodesList:
                    nn = len(boundaryNodes)
                    #compute mapping from average displacement to displacement at boundary nodes:
                    T = np.kron(np.ones(nn),np.eye(3)).T #maps rigid body motion of interface to all boundary nodes
                    
                    #compute mapping from (averaged) rotation at boundary to displacement of boundary nodes:
                    if addRotationModes:
                        Trot = np.zeros((nn*3,3))
                        p0 = boundaryNodesMidPoints[cntBoundary]
                        # for i in range(3): #iterate about 3 rotation axes
                        #     rot = np.zeros(3) #rotation vector, unit rotation
                        #     rot[i] = 1
                        #     rotTilde = Skew(rot)
                        #     for j in range(len(boundaryNodes)):
                        #         p = nodesPos[boundaryNodes[j]]-p0
                        #         pRot = rotTilde@p
                        #         Trot[j*3:j*3+3,i] = pRot
                        #shorter:
                        for j in range(len(boundaryNodes)):
                            p = nodesPos[boundaryNodes[j]]-p0
                            pRot = Skew(p)
                            Trot[j*3:j*3+3,:] = pRot
                            
                        T = np.hstack((T,Trot))
                                
    
                    rigidBodyMappings[cntBoundary] = T
                    cntBoundary += 1
    
                
                Tall = block_diag(*rigidBodyMappings)  # '*' does unpacking of lists;
                if excludeRigidBodyMotion:
                    Tall = Tall[:,rbSize:] #exclude first rigid body boundary in order to suppress rigid body motion of static modes
    
                DOFstatic = np.arange(nbRBE) #for final mapping of boundary coordinates; 
                modeBasis[np.ix_(DOFb,DOFstatic)] = Tall
                if verboseTimer: exu.Print("factorize Kii... "); start_time = time.time()
                if useSparseSolver: 
                    invKii = factorized(Kii.tocsc()) #factorized expects csc format, otherwise warning
                    KiiInvKibTall = invKii(-(Kib @ Tall)) #(Kib @ Tall) gives already dense matrix; may be huge ...!
                else:
                    KiiInvKibTall = -np.linalg.inv(Kii) @ (Kib @ Tall)
                if verboseTimer: exu.Print("   ... needed %.3f seconds" % (time.time() - start_time))
    
                modeBasis[np.ix_(DOFi,DOFstatic)] = KiiInvKibTall #KiiInvKib @ Tall
    
            #%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
            #advanced case: modes average motion at boundary; may not be desired, but does not add additional stiffening
            elif computationMode == HCBstaticModeSelection.RBE3:
                from scipy.linalg import svd
                
                rbSize = 3 + 3*addRotationModes #size of rigid body coordinates (3 for translation, 6 for translation+rotation)
                nbRBE = (nNodeLists-int(excludeRigidBodyMotion))*rbSize #number of chosen static modes, 6 DOF per rigid body interface; exclude first rigid body boundary in order to suppress rigid body motion of static modes
                dim3D =3 #3D displacement nodes
    
                modeBasis = np.zeros((n, nbRBE+nEigenModes))
                
                #create list of mappings between average rigid body motion and boundary DOF matrix
                # rigidBodyMappings = [[]]*nNodeLists #list of mappings
                modesRBE3 = [[]]*nNodeLists
                #%%
                from scipy import sparse
                Knew = sparse.bmat([[Kbb,Kbi],[Kib, Kii]])
                
                bNodesCnt = 0
                bNodesCntList = [bNodesCnt] #this list contains start and end indices of number of boundary nodes
                for boundaryNodes in boundaryNodesList:
                    bNodesCnt += len(boundaryNodes)
                    bNodesCntList += [bNodesCnt]
    
                # exu.Print('boundaryNodesList =',boundaryNodesList )
                # exu.Print('bNodesCntList =',bNodesCntList )
    
                Cmat = np.zeros((nNodeLists*rbSize, n)) #Constraint matrix
                unitForces = []
                
                ClocalList = []
                
                for k, boundaryNodes in enumerate(boundaryNodesList):
                    # exu.Print('********\nboundary ',k,':\n********')
                    nPrev = bNodesCntList[k]
                    nn = len(boundaryNodes)
                    p0 = boundaryNodesMidPoints[k]
    
                    W=np.zeros((dim3D,dim3D)) #compute weighting ('inertia') for rotation part
                    if addRotationModes:
                        Clocal = np.zeros((rbSize, nn*dim3D))
                        for j in range(len(boundaryNodes)):
                            p = nodesPos[boundaryNodes[j]]-p0
                            pRot = Skew(p)
    
                            #Cnode = BNWlist[k][j]*block_diag(np.eye(dim3D), pRot)
                            Cnode = BNWlist[k][j]*np.vstack((np.eye(dim3D), pRot))
                            Clocal[:,j*dim3D:(j+1)*dim3D] = Cnode
                            
                            if RBE3secondMomentOfAreaWeighting:
                                W += -BNWlist[k][j]*pRot@pRot
                            else:
                                W += BNWlist[k][j]*(cMath.norm(p)**2)*np.eye(3) #could be easier to just sum up terms, but for consistency, it is also computed as matrix
    
                        WposRot = block_diag(np.eye(dim3D), W)
                        WposRotInv = np.eye(6) #old mode
                        #WposRotInv = np.linalg.inv(WposRot) #not necessary / does not influence results!
                        
                        Clocal = WposRotInv @ Clocal
                        unitForces += [WposRotInv @ WposRot]
                        #exu.Print('unit Forces=', unitForces)
                        #exu.Print('W=', W)
                        
    
                    else:
                        unitForces += [np.eye(dim3D)]
                        Clocal = np.kron(BNWlist[k],np.eye(dim3D)) #maps rigid body motion of interface to all boundary nodes
                    
                    ClocalList += [Clocal]
    
    
                    Cmat[k*rbSize:(k+1)*rbSize, nPrev*dim3D:(nPrev+nn)*dim3D] = Clocal
    
                    
                #==> now Cmat contains the constraint jacobian                
                # exu.Print('Knew=',Knew.shape)
                # exu.Print('Cmat=',Cmat.shape)
    
                #stiffness matrix + constraints:
                KC = sparse.bmat([[Knew,Cmat.T],[Cmat, None]])
                #exu.Print('KC=',KC.shape)
                if verboseTimer: exu.Print("factorize KC... "); start_time = time.time()
                invKC = factorized(KC.tocsc()) #factorized expects csc format, otherwise warning
                if verboseTimer: exu.Print("   ... needed %.3f seconds" % (time.time() - start_time))
                
                fUnit = np.zeros((n + nNodeLists*rbSize, rbSize)) #prescribed displacements
                        
                for k, boundaryNodes in enumerate(boundaryNodesList):
                
                    #add unit displacements at constraint equations side:
                    fUnit *= 0
                    #fUnit[n + k*rbSize:n + (k+1)*rbSize, :] = len(boundaryNodes)*np.eye(rbSize) #prescribed average unit displacemnets/rotations for boundary
                    fUnit[n + k*rbSize:n + (k+1)*rbSize, :] = unitForces[k] #prescribed average unit displacemnets/rotations for boundary
                    modesWithC = invKC(fUnit) 
                    modes = modesWithC [:n,:]
                    if verboseMode: exu.Print('max displacement=', np.amax(modes))
    
                    maxDisplacement = np.amax(modes)
                    if maxDisplacement == 0: #should not occur
                        maxDisplacement = 1
                    
                    modesRBE3[k] = (1/maxDisplacement)*modes #exclude solution for Lagrange multipliers
                    
                                
                allModes = np.hstack(tuple(modesRBE3[int(excludeRigidBodyMotion):])) 
                #exu.Print('allModes=',allModes.shape)
                DOFstatic = np.arange(nbRBE) #for final mapping of boundary coordinates; 
    
                modeBasis[np.ix_(DOFb,DOFstatic)] = allModes[0:nb,:]
                modeBasis[np.ix_(DOFi,DOFstatic)] = allModes[nb:,:]
    
    
                #+++++++++++++++++++++++++++++++++++++
                #now compute special RBE3 eigenmodes:
                rigidBoundaries = False
                if nEigenModes != 0: #otherwise, nothing to be done!
                    if rigidBoundaries:
                        [eigVals, eigVecs] = eigsh(A=Kii, k=nEigenModes, M=Mii, 
                                                   which='LM', sigma=0, mode='normal') #try modes 'normal','buckling' and 'cayley'
                        # exu.Print('eigValues RBE2=', 0.5/pi*np.sqrt(eigVals))
            
                        DOFeig = np.arange(nbRBE,nbRBE+nEigenModes) #for final mapping of eigenmode coordinates
                        modeBasis[np.ix_(DOFi,DOFeig)] = eigVecs[:,:nEigenModes]
                    if not rigidBoundaries:
                        #singular value decomposition needs to be done PER BOUNDARY!
                        
                        rowsC = nNodeLists*rbSize
                        nbReduced = nb-rowsC
                        VlocalList = []
                        for i, Clocal in enumerate(ClocalList):
                            [U, s, V] = svd(Clocal)
                            #VlocalList += [V[:-rbSize,:]]
                            VlocalList += [V[rbSize:,:]]
                        
                            if np.amin(s) / np.amax(s) < 1e-8:
                                exu.diagnostics.Warn('FEM.singularValues', 'ComputeHurtyCraigBamptonModes: expected '+str(rowsC) +
                                                                           ' singular values, but some values are smaller than a threshold of 1e-8; check boundary nodes and mesh')
                                #exu.Print('singular values=',s)
                        
                        V1 = block_diag(*VlocalList)
                               
                        # exu.Print('rowsC=',rowsC)
                        # exu.Print('nb=',nb)
                        # exu.Print('nbReduced=',nbReduced)
                        # exu.Print('Kbb=',Kbb.shape)
                        # exu.Print('Kbi=',Kbi.shape)
                        # exu.Print('V=',V.shape)
                        # exu.Print('U=',U.shape)
                        # exu.Print('V1=',V1.shape)
                        
                        #compute reduced size matrices (just 6 columns/rows less per boundary/interface)
                        KbbV = V1 @ Kbb @ V1.T
                        KbiV = V1 @ Kbi
                        KibV = Kib @ V1.T
        
                        MbbV = V1 @ Mbb @ V1.T
                        MbiV = V1 @ Mbi
                        MibV = Mib @ V1.T
                        
                        Knew = sparse.bmat([[KbbV,KbiV],[KibV, Kii]])
                        Mnew = sparse.bmat([[MbbV,MbiV],[MibV, Mii]])
                        # exu.Print('Knew=',Knew.shape)
                        # exu.Print('Mnew=',Mnew.shape)
                        
                        [eigVals, eigVecs] = eigsh(A=Knew, k=nEigenModes, M=Mnew, 
                                                   which='LM', sigma=0, mode='normal') #try modes 'normal','buckling' and 'cayley'
                        # exu.Print('eigValues RBE3=', 0.5/pi*np.sqrt(eigVals))
                        eigVecsB = eigVecs[0:nbReduced,:] 
                        eigVecsI = eigVecs[nbReduced:,:] 
                        # exu.Print('eigVecsB=',eigVecsB.shape)
                        eigVecsB = V1.T @ eigVecsB #project into original unconstrained space ...
                        eigVecs = np.vstack((eigVecsB, eigVecsI))
            
                        DOFeig = np.arange(nbRBE,nbRBE+nEigenModes) #for final mapping of eigenmode coordinates
                        modeBasis[np.ix_(list(DOFb)+list(DOFi),DOFeig)] = eigVecs[:,:nEigenModes]
                    
            #%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    
            elif computationMode == HCBstaticModeSelection.onlyEigenModes: #only eigen modes, e.g., for testing
                if nEigenModes != 0:
                    raise ValueError('ComputeHurtyCraigBamptonModes: in computationMode onlyEigenModes, nEigenModes must be != 0')
    
                modeBasis = np.zeros((n, nEigenModes))
                DOFeig = np.arange(nEigenModes) #for final mapping of eigenmode coordinates
                modeBasis[np.ix_(DOFi,DOFeig)] = eigVecs[:,:nEigenModes]
            
            if modeBasis.shape[1] == 0:
                exu.diagnostics.Warn('FEM.noModes', 'ComputeHurtyCraigBamptonModes computed 0 modes, check boundaryNodesList and settings')
           
            self.modeBasis = {'matrix':modeBasis, 'type':'HCBmodes'}
            if nEigenModes != 0:
                self.eigenValues = abs(eigVals)
            else:
                self.eigenValues = np.array([])
    
        else:
            if useSparseSolver:
                [eigVals, eigVecs] = eigsh(A=K, k=nEigenModes, M=M, 
                                           which='LM', sigma=0, mode='normal') 
            else:
                [eigVals, eigVecs] = eigh(K,M) #this gives omega^2 ... squared eigen frequencies (rad/s)
            
            if numberOfRigidBodyModes is None:
                numberOfRigidBodyModes = 6
            nRB = excludeRigidBodyMotion * numberOfRigidBodyModes
            self.modeBasis = {'matrix':eigVecs[:,nRB:nEigenModes], 'type':'NormalModes'}
            self.eigenValues = abs(eigVals)




    def GetEigenFrequenciesHz(self):
        """return list of eigenvalues in Hz of previously computed eigenmodes
        """
        return np.sqrt(self.eigenValues)/(2.*np.pi)

    #internal function for ComputePostProcessingModes, do not call from outside FEM
    def InternalComputePostprocessingMode(self,parameterList):
        #map list of parameters to internal variables (due to multiprocessing)
        iMode = parameterList[0]
        nodes = parameterList[1]
        modes = parameterList[2]
        elemList = parameterList[3]
        material = parameterList[4]
        computeStrains = parameterList[5]
        
        nNodes = len(nodes)
        nodesPerTet = 4
        elemRefCoords = np.zeros(nodesPerTet*3)
        displacements = np.zeros(nodesPerTet*3)
        stressModesCnt = np.zeros(nNodes) #store how many elements contribute to nodal stress (for averaging)

        stressModesMatrix = np.zeros((nNodes, 6)) #add up nodal stresses in this 6 modes for sigma_xx, sigma_yy, etc.
        for elem in elemList:
            for cnt in range(len(elem)):
                ind = elem[cnt]
                elemRefCoords[cnt*3:cnt*3+3] = nodes[ind,:]
                displacements[cnt*3:cnt*3+3] = modes[ind*3:ind*3+3,iMode]
                
            tet=Tet4(material) #all material is the same ...
            [Ev4, Sv4, B0, grad]=tet.ComputeMatrices(elemRefCoords, displacements)

            #now write stresses into stress modes
            for cnt in range(4): #number of nodes per element
                ind = elem[cnt]  #node index
                #if iMode == 0: #count how often nodes need to be averaged (count only for first mode)
                stressModesCnt[ind] += 1
                for j in range(6): #6 components
                    if computeStrains:
                        stressModesMatrix[ind,j] += Ev4[cnt, j]
                    else:
                        stressModesMatrix[ind,j] += Sv4[cnt, j]
        for ind in range(nNodes):
            elPerNode = stressModesCnt[ind]
            if elPerNode == 0:
                exu.diagnostics.Warn('FEM.nodeAveraging', 'Compute stress/strain modes: averaging of stress/strain at node ' + str(ind) + ' failed, because the node is not connected to elements; this function only works for linear elements!')
                elPerNode = 1 #does not matter because no element attached, no stress computed
            stressModesMatrix[ind,:] *= 1/elPerNode

        return stressModesMatrix


    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def ComputePostProcessingModes(self, material=0, 
                                   outputVariableType='OutputVariableType.StressLocal',
                                   numberOfThreads=1):
        """compute special stress or strain modes in order to enable visualization of stresses and strains in ObjectFFRFreducedOrder;

        Args:
            material: specify material properties for computation of stresses, using a material class, e.g. material = KirchhoffMaterial(Emodulus, nu, rho); not needed for strains
            outputVariableType: specify either exudyn.OutputVariableType.StressLocal or exudyn.OutputVariableType.StrainLocal as the desired output variables
            numberOfThreads: if numberOfThreads=1, it uses single threaded computation; if numberOfThreads>1, it uses the multiprocessing pools functionality, which requires that all code in your main file must be encapsulated within an if clause "if __name__ == '__main__':", see examples; if numberOfThreads==-1, it uses all threads/CPUs available

        Returns:
            post processing modes are stored in FEMinterface in local variable postProcessingModes as a dictionary, where 'matrix' represents the modes and 'outputVariableType' stores the type of mode as a OutputVariableType

        Note:
            This function is implemented in Python and rather slow for larger meshes; for NGsolve / Netgen meshes, see the according ComputePostProcessingModesNGsolve function, which is usually much faster
        """

        if str(outputVariableType) == 'OutputVariableType.StressLocal':
            computeStrains = False
        elif str(outputVariableType) == 'OutputVariableType.StrainLocal':
            computeStrains = True
        else:
            raise ValueError('ComputePostProcessingModes invoked with invalid outputVariableType')
            
        nodes = self.nodes['Position']
        nNodes = len(nodes)
        if len(self.elements) != 1:
            raise ValueError('ComputePostProcessingModes(...): only implemented for FEMinterface with one list of elements')
        if 'Tet4' not in self.elements[0] and 'Tet10' not in self.elements[0]:
            raise ValueError('ComputePostProcessingModes(...): only implemented for Tet4 and Tet10 elements')
        if 'matrix' not in self.modeBasis:
            raise ValueError('ComputePostProcessingModes(...): modeBasis needs to be computed in FEMinterface prior to calling ComputePostProcessingModes; use e.g. ComputeEigenmodes(...)')
            
        #the linear tetrahedra of the corners; of a Tet10, its first four nodes (#3528)
        elemList = self.elements[0]['Tet4'] if 'Tet4' in self.elements[0] else self.elements[0]['Tet10'][:, :4]
        modes = self.modeBasis['matrix']
        nModes = modes.shape[1]
        stressModes = np.zeros((nNodes, 6*nModes)) #add up nodal stresses

        if material == 0:
            material=KirchhoffMaterial(1, 0, 1)
            if not computeStrains:
                raise ValueError('ComputePostProcessingModes: if material=0, outputVariableType must be StrainLocal')

        showProgress = False
        if nModes*nNodes > 10000:
            showProgress = True
            #exu.Print("")

        #create vectorized input data for ComputePostprocessingMode
        vectorInput = [[]]*nModes
        for i in range(nModes):
            vectorInput[i] = [i,nodes, modes, elemList, material, computeStrains]
            

        useSingleThreading = True
        #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
        if numberOfThreads > 1 or numberOfThreads == -1:
            try:
                from multiprocessing import Pool, cpu_count #parallelization of computation
                if numberOfThreads == -1:
                    numberOfThreads = cpu_count() #cpu_count in fact gives number of threads ...
                useSingleThreading = False
            except (ImportError, NotImplementedError):
                pass
            if not useSingleThreading:
                vectorInput = np.array(vectorInput)
                
                useTQDM = False
                if showProgress:
                    try:
                        import tqdm #progress bar
                        try: #_instances only available after first run!
                            tqdm.tqdm._instances.clear() #if open instances of tqdm, which leads to nasty newline
                        except AttributeError:
                            pass
                        useTQDM = True
                        exu.Print("useTQDM")
                    except ImportError:
                        pass
                
                if useTQDM:
                    with Pool(processes=numberOfThreads) as p:
                        values = list(tqdm.tqdm(p.imap(self.InternalComputePostprocessingMode, vectorInput), 
                                                total=nModes))
                    exu.Print("", flush=True) #newline after tqdm progress bar output....
                else:
                    # simpler approach without tqdm:
                    with Pool(processes=numberOfThreads) as p:
                        values = p.map(self.InternalComputePostprocessingMode, vectorInput)

                for iMode in range(nModes):
                    stressModes[:,6*iMode:6*iMode+6] = values[iMode]
                
            
        #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
        if useSingleThreading:
            for iMode in range(nModes):
                stressModeMatrix = self.InternalComputePostprocessingMode(vectorInput[iMode])
                stressModes[:,6*iMode:6*iMode+6] = stressModeMatrix
                
                if showProgress:
                    exu.Print("\rComputePostProcessingModes: " + str(iMode/nModes*100) + str("%"),end='', flush=True)

            if showProgress:
                exu.Print("") #line break finally

        #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

        self.postProcessingModes = {'matrix': stressModes, 
                                    'outputVariableType': outputVariableType}
        
        #self.postProcessingModes = {}   # {'matrix':<matrix containing stress components (xx,yy,zz,yz,xz,xy) in each column, rows are for every mesh node>,'outputVariableType':exudyn.OutputVariableType.StressLocal}

    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def ComputeCampbellDiagram(self, terminalFrequency, nEigenfrequencies=10, frequencySteps=25, 
                               rotationAxis=2, plotDiagram=False, verbose=False, 
                               useCorotationalFrame=False, useSparseSolver=False):
        """compute Campbell diagram for given mechanical system
        create a first order system Axd + Bx = 0 with x= [q,qd]' and compute eigenvalues
        takes mass M, stiffness K and gyroscopic matrix G from FEMinterface
        currently only uses dense matrices, so it is limited to approx. 5000 unknowns!

        Args:
            terminalFrequency: frequency in Hz, up to which the campbell diagram is computed
            nEigenfrequencies: gives the number of computed eigenfrequencies(modes), in addition to the rigid body mode 0
            frequencySteps: gives the number of increments (gives frequencySteps+1 total points in campbell diagram)
            rotationAxis:[0,1,2] = [x,y,z] provides rotation axis
            plotDiagram: if True, plots diagram for nEigenfrequencies befor terminating
            verbose: if True, shows progress of computation; if verbose=2, prints also eigenfrequencies
            useCorotationalFrame: if False, the classic rotor dynamics formulation for rotationally-symmetric rotors is used, where the rotor can be understood in a Lagrangian-Eulerian manner: the rotation is represented by an additional (Eulerian) velocity in rotation direction; if True, the corotational frame is used, which gives a factor 2 in the gyroscopic matrix and can be used for non-symmetric rotors as well
            useSparseSolver: for larger systems, the sparse solver needs to be used for creation of system matrices and for the eigenvalue solver (uses a random number generator internally in ARPACK, therefore, results are not fully repeatable!!!)

        Returns:
            [listFrequencies, campbellFrequencies]
            listFrequencies: list of computed frequencies
            campbellFrequencies: array of campbell frequencies per eigenfrequency of system
        """
        from scipy.linalg import eig #eigh for symmetric matrices, positive definite
        
        #create gyroscopic terms
#        X=np.array([[ 0., -1.,  0.],
#                    [ 1.,  0.,  0.],
#                    [ 0.,  0.,  0.]])
#        xBlock = np.kron(np.eye(nNodes), X) #create big block-diagonal matrix
#        G=np.dot(xBlock,M)
        
        if self.NumberOfCoordinates() > 1000 and not useSparseSolver:
            exu.diagnostics.Warn('FEM.denseSolver', 'ComputeCampbellDiagram(...): system has more than 1000 coordinates, set useSparseSolver=True')
            if self.NumberOfCoordinates() > 5000:
                raise ValueError('ComputeCampbellDiagram(...): system has more than 5000 coordinates, MUST set useSparseSolver=True')

        #dense matrix version:
        if not useSparseSolver:        
            M = self.GetMassMatrix(sparse=False)
            K = self.GetStiffnessMatrix(sparse=False)
            G = self.GetGyroscopicMatrix(rotationAxis=rotationAxis, sparse=False)
    
            #create system:
            #A*x_t + B*x=0
            nODE = self.NumberOfCoordinates()
            B = np.block([[                    K, np.zeros((nODE,nODE))],
                          [np.zeros((nODE,nODE)), -M                   ]])
        
            factorGyro = 1
            if useCorotationalFrame:
                factorGyro = 2 #this is the only difference to between fixed and corotational frame
    #        terminalFrequencyCampbell = 2*np.pi*225 #rad/s
            campbellFrequencies = []
            listFrequencies = []
    
            for val in range(frequencySteps+1):
                
                omega = val * terminalFrequency * 2*np.pi / frequencySteps
                if verbose:
                    exu.Print("compute Campbell for frequency =", round(omega/(2*np.pi),3), " / ", terminalFrequency, '(Hz)')

                if True:
                    A = np.block([[factorGyro*omega * G, M                    ],
                                  [                   M, np.zeros((nODE,nODE))]])
            
                
                    Amod = -np.dot(np.linalg.inv(A),B)
                
                else:
                    Minv = np.linalg.inv(M)
                    #alternative approach:
                    Amod = np.block([[np.zeros((nODE,nODE)),  np.eye(nODE) ],
                                     [              -Minv@K, -Minv@(factorGyro*omega * G)]])
                    
                
                #exu.Print("Amod =", Amod)
                [eigVals, eigVecs] = eig(Amod) #this gives omega^2 ... squared eigen frequencies (rad/s)
            
                ev = np.sort(eigVals)
            
                listEigAbs = []
                for i in range(len(ev)):
                    v=abs(ev[i].imag/(2*np.pi))
                    if v not in listEigAbs:
                        listEigAbs += [v]
    
                listEigAbs = np.sort(listEigAbs)
                if verbose == 2:
                    exu.Print('  frequencies =',listEigAbs[0:nEigenfrequencies+1])
            
                campbellFrequencies += [list(listEigAbs[0:nEigenfrequencies+1])] #+1 for rigid body mode 0
                listFrequencies += [omega/(2*np.pi)]
        #+++++++++++++++++++++++++++++++++++++++++++++++++++++++++
        #SPARSE version:
        else: 
            from scipy import sparse
            from scipy.sparse.linalg import eigs #, factorized
            #[M, 0][q_tt] + [omega*G, 0] [q_t] = [0]
            #[0, 0][q_t ] + [       , K] [q  ] = [0]
 
            #M*d(q_t) + omega*G*q_t + K * q = 0
            #d(q) = q_t
            #d(q_t) = -Minv*(omega*G*q_t+K*q)
            
            #       [0      , I      ]
            #d(x) = [                ] * x
            #       [-Minv*K, -omega*Minv*G] 
 
            M = self.GetMassMatrix(sparse=True)
            K = self.GetStiffnessMatrix(sparse=True)
            G = self.GetGyroscopicMatrix(rotationAxis=rotationAxis, sparse=True) #already in scypi sparse format
    
            nODE = self.NumberOfCoordinates()

            # Minv = factorized(M.tocsc()) #factorized expects csc format, otherwise warning
            # MinvK = sparse.csr_matrix(Minv(-K.toarray())) #slow, but no other way right now
            # MinvG = sparse.csr_matrix(Minv((-G).toarray())) #this is for omega=1, multiplied with factor hereafter!

            #twice as large mass-matrix:
            M2 = sparse.bmat([[M   , None],
                              [None, M   ]]) 
            #M2inv = factorized(M2.tocsc()) 
        
            factorGyro = 1
            if useCorotationalFrame:
                factorGyro = 2 #this is the only difference to between fixed and corotational frame

            campbellFrequencies = []
            listFrequencies = []
   
            minNumberOfEigenvalues = 2*(nEigenfrequencies+1)
    
            for val in range(frequencySteps+1):
                
                omega = val * terminalFrequency * 2*np.pi / frequencySteps
                if verbose:
                    exu.Print("compute Campbell for frequency =", round(omega/(2*np.pi),3), " / ", terminalFrequency, '(Hz)')
                # exu.Print('nEig:',nEigenfrequencies)
                # A = sparse.bmat([[None , sparse.eye(nODE)        ],
                #                  [MinvK, (factorGyro*omega)*MinvG]]) #in fact negative sign included in MinvK and MinvG!!!
                
                # [eigVals, eigVecs] = eigs(A=A, k=2*(nEigenfrequencies+1), #M=Mii, 
                #                           which='LM', sigma=0)
                A = sparse.bmat([[None , M        ],
                                  [-K, -(factorGyro*omega)*G]]) #in fact negative sign included in MinvK and MinvG!!!
                [eigVals, eigVecs] = eigs(A=A, k=2*(nEigenfrequencies+1), M=M2, #Minv=M2inv,
                                          which='LM', sigma=0)
            
                ev = np.sort(eigVals)
            
                listEigAbs = []
                for i in range(len(ev)):
                    v=abs(ev[i].imag/(2*np.pi))
                    if v not in listEigAbs:
                        listEigAbs += [v]
    
                listEigAbs = np.sort(listEigAbs)
                if verbose == 2:
                    exu.Print('  frequencies =',listEigAbs[0:nEigenfrequencies+1])
            
                minNumberOfEigenvalues = min(minNumberOfEigenvalues, len(listEigAbs))
                campbellFrequencies += [list(listEigAbs[0:nEigenfrequencies+1])] #+1 for rigid body mode 0
                    
                listFrequencies += [omega/(2*np.pi)]

            #sometimes there are several duplicated eigenvalues, therefore need to clean up...
            cfClean = []
            for freq in campbellFrequencies:
                cfClean += [freq[0:minNumberOfEigenvalues]]
            campbellFrequencies = cfClean
            # exu.Print('minNumberOfEigenvalues=',minNumberOfEigenvalues)
            #adjust in case that less results are available
            nEigenfrequencies = min(nEigenfrequencies,minNumberOfEigenvalues-1)

            
        if plotDiagram:
            import matplotlib.pyplot as plt
            import matplotlib.ticker as ticker
        
            campbellFrequencies = np.array(campbellFrequencies)

            nPlotFrequencies = nEigenfrequencies
            if nEigenfrequencies > 27:
                nPlotFrequencies = 27
                exu.Print("only 27 eigenfrequencies can be plotted!")
            
            for i in range(nPlotFrequencies): #do not plot rigid body mode 0
                plt.plot(listFrequencies, campbellFrequencies[:,i+1], PlotLineCode(i+1), label='freq '+str(i))

            plt.plot(listFrequencies, listFrequencies, PlotLineCode(0), label='rotor speed (Hz)') 
            
            ax=plt.gca() # get current axes
            ax.grid(True, 'major', 'both')
            ax.xaxis.set_major_locator(ticker.MaxNLocator(10)) #use maximum of 8 ticks on y-axis
            ax.yaxis.set_major_locator(ticker.MaxNLocator(10)) #use maximum of 8 ticks on y-axis
            plt.xlabel("excitation / rotor frequency (Hz)")
            plt.ylabel("eigen frequency (Hz)")
            plt.tight_layout()
            plt.legend()
            from exudyn.basicUtilities import UIWindowSuppressed #exudyn.special.userInterface (#2477)
            if not UIWindowSuppressed('Plots', 'ComputeCampbellDiagram'):
                plt.show()

        return [listFrequencies, campbellFrequencies]
