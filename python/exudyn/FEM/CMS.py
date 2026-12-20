#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  Component mode synthesis: eigenmodes, Hurty-Craig-Bampton modes, postprocessing modes, gyroscopic matrix and
#           Campbell diagram (the mixin _CMSMixin of FEMmodel); the reduced-order FFRF interface
#           ObjectFFRFreducedOrderInterface.
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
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
from exudyn.rigidBodyUtilities import AngularVelocity2EulerParameters_t, ComputeSkewMatrix, GetRigidBodyNode, Skew, StrNodeType2NodeType
import numpy as np
from scipy.linalg import block_diag
from enum import Enum
from .misc import _FileNameToMode, _InterfaceSharedNodes, _SharedNodesText
from .FFRF import _AddObjectFFRFreducedOrderWithUserFunctions, _UFmassFFRFreducedOrder, _UFforceFFRFreducedOrder
from .stiffening import _GeometricStiffnessMatrices, _ParametricStiffnessParameters, _CheckParametricStiffening

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'CMSObjectComputeNorm', 'ObjectFFRFreducedOrderInterface', 'HCBstaticModeSelection', 'HCBframe', 'InterfaceQuadrature',
    ]

def CMSObjectComputeNorm(mbs, objectNumber, outputVariableType, norm='max', nodeNumberList=()):
    """compute current (max, min, ...) value for chosen ObjectFFRFreducedOrder object (CMSobject) or ObjectSolidFEM with exu.OutputVariableType. The function operates on nodal values. This is a helper function, which can be used to conveniently compute output quantities of the CMSobject efficiently and to use it in sensors

    Args:
        mbs: MainSystem of objectNumber
        objectNumber: number of ObjectFFRFreducedOrder or ObjectSolidFEM in mbs
        outputVariableType: an exu.OutputVariableType out of [StressLocal, DisplacementLocal, VelocityLocal]; for ObjectSolidFEM every output variable of its mesh nodes (GetObjectOutputSuperElement), e.g. StressLocal, Displacement, Velocity
        norm: string containing chosen norm to be computed, out of 'Mises', 'maxNorm', 'min', 'max'; 'max' will return maximum of all components (component wise), 'min' does same but for minimum; 'maxNorm' computes np.linalg.norm for every node and then takes maximum of all norms; Mises computes von-Mises stress for every node and then takes maximum of all nodes
        nodeNumberList: list of mesh node numbers (from FEMmodel; for ObjectSolidFEM the nodes of the object, in the order of its nodeNumbers); if empty [], all nodes are used; otherwise, only given nodes are evaluated

    Returns:
        return value or list of values according to chosen norm as np.array
    """
    if mbs.GetObject(objectNumber)['objectType'] == 'SolidFEM':
        meshNodes = nodeNumberList if len(nodeNumberList) != 0 else range(len(mbs.GetObjectParameter(objectNumber, 'nodeNumbers')))
        values = np.array([mbs.GetObjectOutputSuperElement(objectNumber, variableType=outputVariableType, meshNodeNumber=int(n))
                           for n in meshNodes], dtype=float).reshape(len(meshNodes), -1)
        return _NodalValuesNorm(values, outputVariableType, norm)

    #get generic node number containing current coordinates:
    nGeneric = mbs.GetObjectParameter(objectNumber,'nodeNumbers')[1]
    
    #see which outputvariable to compute:
    if (mbs.GetObjectParameter(objectNumber,'outputVariableTypeModeBasis') == outputVariableType):
        #get current coordinates:
        c = mbs.GetNodeOutput(nGeneric,variableType=exu.OutputVariableType.Coordinates)
        X = mbs.GetObjectParameter(objectNumber,'outputVariableModeBasis')
        values = np.zeros((X.shape[0], 6))
        #compute stresses in nodes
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
    else:
        raise ValueError("CMSObjectComputeNorm: illegal outputVariableType")

    #restrict evaluation to given nodes
    if len(nodeNumberList) != 0:
        values = values[nodeNumberList]
    return _NodalValuesNorm(values, outputVariableType, norm)

def _NodalValuesNorm(values, outputVariableType, norm):
    """the norm of CMSObjectComputeNorm of the values of the nodes, one row per node"""
    if norm == 'max':
        return np.max(values, axis=0)
    elif norm == 'min':
        return np.min(values, axis=0)
    elif norm == 'maxNorm':
        return np.max(np.linalg.norm(values,axis=1))
    elif norm == 'Mises':
        from exudyn.physics import VonMisesStress
        if outputVariableType not in [exu.OutputVariableType.StressLocal, exu.OutputVariableType.Stress]:
            raise ValueError("CMSObjectComputeNorm: norm = 'Mises' only possible for outputVariableType StressLocal or Stress")
        return np.max(VonMisesStress(values))

    raise ValueError("CMSObjectComputeNorm: unknown norm")


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#+++++          ObjectFFRFreducedOrderTerms              ++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class ObjectFFRFreducedOrderInterface:
    """compute terms necessary for ObjectFFRFreducedOrder
    class used internally in FEMmodel to compute ObjectFFRFreducedOrder dictionary
    this class holds all data for ObjectFFRFreducedOrder user functions
    """
    def __init__(self, femInterface=None, rigidBodyNodeType = 'NodeType.RotationEulerParameters',
                 roundMassMatrix = 1e-13, roundStiffnessMatrix = 1e-13):
        """initialize ObjectFFRFreducedOrderInterface with FEMmodel class
        initializes the ObjectFFRFreducedOrderInterface with nodes, modes, surface description and reduced system matrices from FEMmodel
        data is then transferred to mbs object with classFunction AddObjectFFRFreducedOrderWithUserFunctions(...)

        Args:
            femInterface: a FEMmodel with modeBasis, nodes, surface, mass and stiffness matrix; if femInterface=None, an empty ObjectFFRFreducedOrderInterface instance is created which may be used to load data with LoadFromFile()
            rigidBodyNodeType: the rotation parameters of the rigid body node of the reference frame, an exu.NodeType or
                its string: 'NodeType.RotationEulerParameters', 'NodeType.RotationRotationVector' or
                'NodeType.RotationRxyz'; eulerParametersRef of the functions that add the object requires Euler
                parameters
            roundMassMatrix: use this value to set entries of reduced mass matrix to zero which are below the threshold
            roundStiffnessMatrix: use this value to set entries of reduced stiffness matrix to zero which are below the threshold
        """
 
        if femInterface is not None:
            self.modeBasis = femInterface.modeBasis['matrix']
            nodeArray = femInterface.GetNodePositionsAsArray()
            self.trigList = femInterface.GetSurfaceFaceNodes().tolist() #the faces drawn, curved where the mesh is quadratic
            self.faceColors = femInterface.GetSurfaceFaceColors() #a color per material, or no rows
            self.postProcessingModes = femInterface.postProcessingModes
            self.geometricStiffening = femInterface.geometricStiffening #of ComputeGeometricStiffeningMatrices, or empty
            self.parametricStiffening = femInterface.parametricStiffening #of ComputeParametricStiffeningMatrices, or empty
            self.hyperReduction = {} #the parameters of ObjectReducedSolidForces of TrainECSW, or the reason why there are none
            if femInterface.hyperReduction:
                try:
                    self.hyperReduction = femInterface._ReducedSolidForcesData('AddObjectFFRFreducedOrder')
                except ValueError as error:
                    self.hyperReduction = {'error': str(error)}
    
            stiffnessMatrixSparse = femInterface.GetStiffnessMatrix(sparse=True)
            massMatrixSparse = femInterface.GetMassMatrix(sparse=True)
    
            #compute reduced mass and stiffness matrices, only flexible coordinates:
            self.massMatrixReduced = self.modeBasis.T @ massMatrixSparse @ self.modeBasis #LARGE MATRIX COMPUTATION
            self.stiffnessMatrixReduced = self.modeBasis.T @ stiffnessMatrixSparse @ self.modeBasis #LARGE MATRIX COMPUTATION
            RoundMatrix(self.massMatrixReduced, roundMassMatrix*abs(self.massMatrixReduced).max()) #erase off-diagonal terms for higher efficiency ...
            RoundMatrix(self.stiffnessMatrixReduced, roundStiffnessMatrix*abs(self.stiffnessMatrixReduced).max())
    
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

            #FFRFreduced constant matrices:
            Phit = np.kron(np.ones(self.nNodes),np.eye(3)).T
            PhitTM = Phit.T @ massMatrixSparse #LARGE MATRIX COMPUTATION
            self.xRef = nodeArray.flatten()          #node reference values in single vector (can be added then to q[7:])
            xRefTilde = ComputeSkewMatrix(self.xRef) #rfTilde without q    
            self.inertiaLocal = xRefTilde.T @ massMatrixSparse @ xRefTilde #LARGE MATRIX COMPUTATION
    
            #+++++++++++++++++++++++++++++++++++++++++++++++++++++++
            #prepare CMS matrices (some already given):
            #according to: A. Zwölfer, J. Gerstmayr. The nodal-based floating frame of reference formulation with modal reduction, Acta Mechanica (2021), doi:10.1007/s00707-020-02886-2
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

    #internal function
    def GetDictionary(self):
        data = {
                'modeBasis': self.modeBasis,
                'trigList': np.array(self.trigList),
                'faceColors': np.array(getattr(self, 'faceColors', np.zeros((0, 4)))),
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
                'mXRefTildePsiTilde': self.mXRefTildePsiTilde,
                'geometricStiffening': getattr(self, 'geometricStiffening', {}),
                'parametricStiffening': getattr(self, 'parametricStiffening', {}),
                'hyperReduction': getattr(self, 'hyperReduction', {})
            }
        return data
    
    #internal function
    def SetWithDictionary(self, data):
        fileVersion = 1 if 'fileVersion' not in data else int(data['fileVersion'])

        if fileVersion == 1:
            self.modeBasis = data['modeBasis']
            self.trigList = data['trigList']
            self.faceColors = np.array(data['faceColors']) if 'faceColors' in data else np.zeros((0, 4)) #files before 1.15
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
            #the files before 1.15 have no stiffening and no hyper-reduction
            self.geometricStiffening = data['geometricStiffening'] if 'geometricStiffening' in data else {}
            self.parametricStiffening = data['parametricStiffening'] if 'parametricStiffening' in data else {}
            self.hyperReduction = data['hyperReduction'] if 'hyperReduction' in data else {}

        else:
            raise ValueError(f"Unsupported fileVersion in ObjectFFRFreducedOrderInterface.LoadFromFile (NPZ): {fileVersion}")

        if not isinstance(self.postProcessingModes,dict): #NPZ
            self.postProcessingModes = self.postProcessingModes.item()
        if not isinstance(self.geometricStiffening, dict): #NPZ
            self.geometricStiffening = self.geometricStiffening.item()
        if not isinstance(self.parametricStiffening, dict): #NPZ
            self.parametricStiffening = self.parametricStiffening.item()
        if not isinstance(self.hyperReduction, dict): #NPZ
            self.hyperReduction = self.hyperReduction.item()

        if not isinstance(self.trigList,list): #NPZ
            self.trigList = self.trigList.tolist()

    def SaveToFile(self, fileName, fileVersion = 1 ):
        """save all data to a data filename; can be used to avoid loading femInterface and FE data; the data include the
        geometric and parametric stiffening and the hyper-reduction, so that a loaded interface adds the reduced body
        with geometricStiffening, parametricStiffening or hyperReduction as the original one

        Args:
            fileName: string for path and file name; without ending, ".npz" is added
            fileVersion: the version of the file format stored with the data, an integer > 0

        Returns:
            stores file
        """

        [fileName, fileExtension, mode] = _FileNameToMode(fileName, None)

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
            None; the data of the file replace those of this interface
        """
        [fileName, fileExtension, mode] = _FileNameToMode(fileName, mode)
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

    #the rigid body node and the node of the modal coordinates of the object, for both ways of adding it
    def _AddNodes(self, mbs, positionRef, initialVelocity, rotationMatrixRef, initialAngularVelocity, name,
                  eulerParametersRef=()):
        #check chosen rotation parameterization:
        if len(rotationMatrixRef) == 0 and len(eulerParametersRef) == 0:
            rotationMatrixRef=np.diag([1,1,1])
        elif len(rotationMatrixRef) != 0 and len(eulerParametersRef) != 0:
            raise ValueError('AddObjectFFRFreducedOrderWithUserFunctions: rotationMatrixRef or eulerParametersRef must be zero')
        
        nameNodeRigid = '' if name=='' else 'NodeRigidBody:'+name
        nameNodeGeneric = '' if name=='' else 'NodeGeneric:'+name
        
        if len(eulerParametersRef) != 0:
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

        #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
        #generic node for modal coordinates in ObjectFFRFreducedOrder
        self.nGenericODE2 = mbs.AddNode(eii.NodeGenericODE2(name=nameNodeGeneric,
                                                            numberOfODE2Coordinates=self.nModes,
                                                            referenceCoordinates=[0]*self.nModes,
                                                            initialCoordinates=[0]*self.nModes,
                                                            initialCoordinates_t=[0]*self.nModes))

    #the stress or strain modes of the object, if the interface has postprocessing modes
    def _OutputVariableModeBasis(self):
        #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
        #check if postProcessingModes exist
        outputVariableModeBasis = []
        outputVariableTypeModeBasis = 0

        if 'matrix' in self.postProcessingModes:
            #check FEMmodel if modes exist:
            if str(self.postProcessingModes['outputVariableType']) == 'OutputVariableType.StressLocal':
                outputVariableTypeModeBasis = exu.OutputVariableType.StressLocal
            elif str(self.postProcessingModes['outputVariableType']) == 'OutputVariableType.StrainLocal':
                outputVariableTypeModeBasis = exu.OutputVariableType.StrainLocal
            else:
                raise ValueError('ObjectFFRFreducedOrderInterface: invalid outputVariableType in postProcessingModes')

            outputVariableModeBasis  = self.postProcessingModes['matrix']
        return [outputVariableModeBasis, outputVariableTypeModeBasis]

    #the flexible free-free modes of the floating body: the rigid-body motions of the frame with the modal coordinates
    def _FreeFreeModes(self):
        massRigid = np.block([[self.Mtt, self.totalMass*self.chiUtilde],
                              [self.totalMass*self.chiUtilde.T, self.inertiaLocal]]) #rigid directions [Phit, xRefTilde]
        return _FreeFreeModes(massRigid, np.vstack([self.mPhitTPsi, self.mXRefTildePsi]), self.massMatrixReduced,
                              self.stiffnessMatrixReduced)

    #the matrix containers of the reduced mass, stiffness and damping matrices
    def _MatrixContainers(self, massProportionalDamping, stiffnessProportionalDamping, dampingRatios=None,
                          dampingModes='freeFree'):
        stiffnessMatrixMC = exu.MatrixContainer()
        stiffnessMatrixMC.SetWithDenseMatrix(self.stiffnessMatrixReduced,useDenseMatrix=False)

        if dampingModes not in ('reduced', 'freeFree'):
            raise ValueError("AddObjectFFRFreducedOrder: dampingModes must be 'reduced' or 'freeFree', not " + repr(dampingModes))
        if dampingRatios is not None and not np.isscalar(dampingRatios) and len(dampingRatios) != self.nModes:
            raise ValueError('AddObjectFFRFreducedOrder: dampingRatios needs one value or one per mode (' + str(self.nModes) + ')')
        from exudyn.analysis.modal import ComputeModalDampingMatrix
        if dampingRatios is None:
            self.dampingMatrixReduced = massProportionalDamping*self.massMatrixReduced+stiffnessProportionalDamping*self.stiffnessMatrixReduced
        elif dampingModes == 'reduced': #the Rayleigh damping, corrected in the eigenmodes of the reduced matrices to the given damping ratios
            self.dampingMatrixReduced = ComputeModalDampingMatrix(self.massMatrixReduced, self.stiffnessMatrixReduced, dampingRatios,
                                                                  massProportionalDamping=massProportionalDamping,
                                                                  stiffnessProportionalDamping=stiffnessProportionalDamping)
        else: #modal damping in the free-free modes, the Rayleigh ratio where no ratio is given; its block of the modal coordinates
            [omegas, modes, massMatrix, stiffnessMatrix] = self._FreeFreeModes()
            ratios = [dampingRatios]*self.nModes if np.isscalar(dampingRatios) else dampingRatios
            ratios = [massProportionalDamping/(2*omega) + stiffnessProportionalDamping*omega/2 if zeta is None else zeta
                      for (zeta, omega) in zip(ratios, omegas)]
            nRigid = len(massMatrix) - self.nModes
            self.dampingMatrixReduced = ComputeModalDampingMatrix(massMatrix, stiffnessMatrix, ratios, modes=modes,
                                                                  eigenFrequenciesHz=omegas/(2*np.pi))[nRigid:, nRigid:]
        if (massProportionalDamping != 0 or stiffnessProportionalDamping != 0 or dampingRatios is not None):
            dampingMatrixMC = exu.MatrixContainer()
            dampingMatrixMC.SetWithDenseMatrix(self.dampingMatrixReduced, useDenseMatrix=False)
        else:
            dampingMatrixMC=[]

        massMatrixMC = exu.MatrixContainer()
        massMatrixMC.SetWithDenseMatrix(self.massMatrixReduced,useDenseMatrix=False)
        return [stiffnessMatrixMC, massMatrixMC, dampingMatrixMC]

    #the item numbers of the object and its nodes and load, which both ways of adding return
    def _ItemNumbers(self):
        return {'nRigidBody':self.nRigidBody,
                'nGenericODE2':self.nGenericODE2,
                'oFFRFreducedOrder':self.oFFRFreducedOrder,
                'loadGravity':self.loadGravity,
                'oReducedSolidForces':getattr(self, 'oReducedSolidForces', None)}

    def AddObjectFFRFreducedOrder(self, mbs, 
                                  positionRef=(0,0,0), initialVelocity=(0,0,0), 
                                  rotationMatrixRef=(), initialAngularVelocity=(0,0,0),
                                  massProportionalDamping = 0, stiffnessProportionalDamping = 0,
                                  gravity = (0,0,0),
                                  color=(0.1,0.9,0.1,1.), name='', dampingRatios=None, dampingModes='freeFree',
                                  geometricStiffening=False, parametricStiffening=False, hyperReduction=False):
        """add according nodes, objects and constraints for ObjectFFRFreducedOrder object to MainSystem mbs; the FFRF terms are computed in C++, approx. 10x faster than with AddObjectFFRFreducedOrderWithUserFunctions(...); mbs.CreateFFRFReducedOrderObject(...) builds the body with this function and adds the markers of the boundary node sets

        Args:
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
            dampingRatios: modal damping of the modal coordinates, which gives each mode of dampingModes its damping ratio:
                one damping ratio for all modes, or a list with one per mode (in the order of their eigenfrequencies), None
                in the list for a mode that keeps the Rayleigh damping
            dampingModes: the modes of dampingRatios: 'freeFree', the flexible modes of the free body, the frame with the
                modal coordinates, in the order of their eigenfrequencies, e.g. for damping ratios measured on the free
                body (FEMmodel.ComputeFreeFreeDampingRatios): every free-free mode gets its ratio, a mode with None the
                Rayleigh ratio alpha/(2 omega) + beta omega/2, and the modes stay uncoupled; 'reduced', the eigenmodes of
                the reduced mass and stiffness matrices, the Rayleigh damping corrected in them: the eigenmodes of the
                clamped body for Hurty-Craig-Bampton modes, whose static modes are mixed into them; modes of zero
                frequency keep the Rayleigh damping (exudyn.analysis.modal.ComputeModalDampingMatrix); both are the same
                for free-free eigenmodes as the basis
            geometricStiffening: True: the stress stiffening of the centrifugal prestress, the matrices of
                FEMmodel.ComputeGeometricStiffeningMatrices of the FEMmodel of this interface as
                geometricStiffnessMatrices of the object, whose stiffness then grows with the products omega_i omega_j of
                the angular velocity of its frame
            parametricStiffening: True: the stiffness of a large centrifugal prestress fitted over the speed, the
                matrices, static offsets, reference speed and axis of FEMmodel.ComputeParametricStiffeningMatrices of the
                FEMmodel of this interface as the parametricStiffness parameters of the object, whose stiffness then
                follows the spin about the axis of the fit; not together with geometricStiffening
            hyperReduction: True: the geometrically nonlinear elastic force of the sampled elements and weights of
                FEMmodel.TrainECSW of the FEMmodel of this interface, as an ObjectReducedSolidForces on the modal node with
                the materials of the training, and stiffnessMatrixReduced zero, as the item gives the whole elastic force;
                the damping matrix is computed with the linear reduced stiffness; not together with geometricStiffening and
                parametricStiffening, as the force contains the stiffening of a basis with the centrifugal shapes
        """
        if hyperReduction and (geometricStiffening or parametricStiffening):
            raise ValueError('AddObjectFFRFreducedOrder: hyperReduction gives the whole nonlinear elastic force, which contains the '
                             'stiffening; it is not combined with geometricStiffening or parametricStiffening')
        if hyperReduction:
            reduction = getattr(self, 'hyperReduction', {})
            if len(reduction) == 0 or 'error' in reduction:
                raise ValueError(reduction.get('error', 'AddObjectFFRFreducedOrder: hyperReduction=True needs the hyper-reduction of '
                                               'FEMmodel.TrainECSW, computed before the interface is created'))
        if geometricStiffening and parametricStiffening:
            raise ValueError('AddObjectFFRFreducedOrder: geometricStiffening and parametricStiffening both contain the stiffening '
                             'of the spin; use one of them')
        geometricStiffnessMatrices = (_GeometricStiffnessMatrices(getattr(self, 'geometricStiffening', {}), self.nModes,
                                                                  'AddObjectFFRFreducedOrder') if geometricStiffening else [])
        parametricStiffnessParameters = (_ParametricStiffnessParameters(getattr(self, 'parametricStiffening', {}), self.nModes,
                                                                        'AddObjectFFRFreducedOrder') if parametricStiffening else {})
        self._AddNodes(mbs, positionRef, initialVelocity, rotationMatrixRef, initialAngularVelocity, name)
        self.gravity = gravity
        self.loadGravity = None #only defined if LoadMassProportional is added
        [outputVariableModeBasis, outputVariableTypeModeBasis] = self._OutputVariableModeBasis()
        [stiffnessMatrixMC, massMatrixMC, dampingMatrixMC] = self._MatrixContainers(massProportionalDamping, stiffnessProportionalDamping,
                                                                                    dampingRatios, dampingModes)
        if hyperReduction: #the item gives the whole elastic force
            stiffnessMatrixMC = exu.MatrixContainer()
            stiffnessMatrixMC.SetWithDenseMatrix(np.zeros((self.nModes, self.nModes)), useDenseMatrix=False)

        self.oFFRFreducedOrder = mbs.AddObject(eii.ObjectFFRFreducedOrder(name=name,
                                                                          nodeNumbers = [self.nRigidBody, self.nGenericODE2],
                                                                          stiffnessMatrixReduced=stiffnessMatrixMC,
                                                                          massMatrixReduced=massMatrixMC,
                                                                          dampingMatrixReduced=dampingMatrixMC,
                                                                          geometricStiffnessMatrices=geometricStiffnessMatrices,
                                                                          **parametricStiffnessParameters,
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
                                                                          computeFFRFterms=True,
                                                                          visualization=eii.VObjectFFRF(triangleMesh = self.trigList,
                                                                                                        faceColors=getattr(self, 'faceColors', np.zeros((0, 4))),
                                                                                                        color=color,
                                                                                                        showNodes = True)))

        self.oReducedSolidForces = None
        if hyperReduction:
            data = self.hyperReduction
            self.oReducedSolidForces = mbs.AddObject(eii.ObjectReducedSolidForces(name=('ReducedSolidForces:' + name) if name else '',
                nodeNumber=self.nGenericODE2, referencePositions=data['referencePositions'], modeBasis=data['modeBasis'],
                elementNodes=data['elementNodes'], elementWeights=data['elementWeights'],
                materialNumbers=[mbs.AddMaterial(material) for material in data['materials']],
                elementMaterials=data['elementMaterials'], numberOfIntegrationPoints=data['numberOfIntegrationPoints'],
                enforceFullIntegration=data['enforceFullIntegration']))

        if np.array(gravity) @ np.array(gravity) != 0.:
            mBody = mbs.AddMarker(eii.MarkerBodyMass(bodyNumber=self.oFFRFreducedOrder))
            self.loadGravity = mbs.AddLoad(eii.LoadMassProportional(markerNumber=mBody, loadVector= gravity))

        return self._ItemNumbers()

    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #the user-function path: the code is in exudyn.FEM.FFRF
    def AddObjectFFRFreducedOrderWithUserFunctions(self, exu, mbs, 
                                                  positionRef=(0,0,0), 
                                                  initialVelocity=(0,0,0), 
                                                  rotationMatrixRef=(), 
                                                  initialAngularVelocity=(0,0,0),
                                                  gravity=(0,0,0),
                                                  UFforce=0, UFmassMatrix=0,
                                                  massProportionalDamping = 0, stiffnessProportionalDamping = 0,
                                                  color=(0.1,0.9,0.1,1.),
                                                  eulerParametersRef=(),
                                                  name=''):
        r"""add the nodes and the object of an ObjectFFRFreducedOrder with the Python user functions UFforce and UFmassMatrix to MainSystem mbs; AddObjectFFRFreducedOrder adds the same body computed in C++, about 10 times faster

        Args:
            exu: the exudyn module
            mbs: a MainSystem object
            positionRef: reference position of created ObjectFFRFreducedOrder (set in rigid body node underlying to ObjectFFRFreducedOrder)
            initialVelocity: initial velocity of created ObjectFFRFreducedOrder (set in rigid body node underlying to ObjectFFRFreducedOrder)
            rotationMatrixRef: reference rotation of created ObjectFFRFreducedOrder (set in rigid body node underlying to ObjectFFRFreducedOrder); if [], it becomes the unit matrix
            initialAngularVelocity: initial angular velocity of created ObjectFFRFreducedOrder (set in rigid body node underlying to ObjectFFRFreducedOrder)
            eulerParametersRef: reference euler parameters of created ObjectFFRFreducedOrder (set in rigid body node underlying to ObjectFFRFreducedOrder)
            gravity: set [0,0,0] if no gravity shall be applied, or to the gravity vector otherwise
            UFforce: (OPTIONAL, computation is slower) provide a user function, which computes the quadratic velocity vector and applied forces; see example
            UFmassMatrix: (OPTIONAL, computation is slower) provide a user function, which computes the mass matrix; see example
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
        if len(eulerParametersRef) != 0:
            DeprecatedArgument('eulerParametersRef', '1.11.0', 2029, use='rotationMatrixRef')
        return _AddObjectFFRFreducedOrderWithUserFunctions(self, exu, mbs, positionRef=positionRef, initialVelocity=initialVelocity,
                                                           rotationMatrixRef=rotationMatrixRef,
                                                           initialAngularVelocity=initialAngularVelocity, gravity=gravity,
                                                           UFforce=UFforce, UFmassMatrix=UFmassMatrix,
                                                           massProportionalDamping=massProportionalDamping,
                                                           stiffnessProportionalDamping=stiffnessProportionalDamping,
                                                           color=color, eulerParametersRef=eulerParametersRef, name=name)

    def UFmassFFRFreducedOrder(self, exu, mbs, t, qReduced, qReduced_t):
        """CMS mass matrix user function; qReduced and qReduced_t contain the coordinates of the rigid body node and the modal coordinates in one vector!
        """
        return _UFmassFFRFreducedOrder(self, exu, mbs, t, qReduced, qReduced_t)

    def UFforceFFRFreducedOrder(self, exu, mbs, t, qReduced, qReduced_t):
        """CMS force vector user function; qReduced and qReduced_t contain the coordinates of the rigid body node and the modal coordinates in one vector!
        """
        return _UFforceFFRFreducedOrder(self, exu, mbs, t, qReduced, qReduced_t)


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def _PositivelyOrientedTets(nodes, elements):
    """the Tet4 or Tet10 elements with the corners positively oriented, as MeshNodalOutputs needs them: a negatively
    oriented element (as NETGEN orders them, and the meshes stored from it) with its corners 1 and 2 swapped and its
    mid nodes renumbered alike; the nodal values do not depend on the order"""
    corners = nodes[elements[:, 0:4]]
    volume6 = np.einsum('ij,ij->i', np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0]), corners[:, 3] - corners[:, 0])
    negative = volume6 < 0
    if not np.any(negative):
        return elements
    order = [0, 2, 1, 3] if elements.shape[1] == 4 else [0, 2, 1, 3, 6, 5, 4, 7, 9, 8]
    elements = np.array(elements)
    elements[negative] = elements[negative][:, order]
    return elements

class HCBstaticModeSelection(Enum):
    """helper class for function ComputeHurtyCraigBamptonModes, declaring some computation options. It offers the following options:
    - allBoundaryNodes:     compute a single static mode for every boundary coordinate
    - RBE2:                 static modes only for rigid body motion at boundary nodes; using rigid boundary surfaces (additional stiffening)
    - RBE3:                 static modes only for rigid body motion at boundary nodes; averaged rigid body motion at boundary surfaces (leads to deformation at boundaries)
    - noStaticModes:        no static modes, only the eigen modes of the inner nodes with the boundary nodes fixed (usually only for tests)
    - FlexibleIE:           the flexible interface element: RBE3 plus the polynomial fields of the interface (interfaceFields), each
                            as a weighted projection of the interface displacements, the interface otherwise free; without fields RBE3
    - PolynomialIE:         the polynomial interface element: the interface nodes follow exactly the rigid motion plus the polynomial
                            fields (interfaceFields); without fields RBE2
    """
    allBoundaryNodes = 1    #compute a single static mode for every boundary coordinate; if this is used, 6 constraints need to be added to the ObjectFFRFreducedOrder, otherwise there is additional rigid body motion!
    RBE2 = 2                #static modes which include (exact / constrained) rigid body motion (3x translation, 3x rotation) at boundary / interface; recommended as basic / simpler method, however, leads to additional stiffening and stress concentration at boundary
    RBE3 = 3                #static modes which include averaged rigid body motion (3x translation, 3x rotation) at boundary / interface; recommended as advanced method; may lead to overly large deformation at boundary
    noStaticModes = 4       #no static modes, only the eigen modes with the boundary nodes fixed (usually only for tests)
    FlexibleIE = 5          #RBE3 plus the weighted projections on the polynomial fields of each interface: one static mode per field
    PolynomialIE = 6        #RBE2 plus the polynomial fields of each interface: one static mode per field

class HCBframe(Enum):
    """the frame of the modes of ComputeHurtyCraigBamptonModes, the reference frame of the reduced body (ObjectFFRFreducedOrder),
    see [Section](#sec-theory-cms-referenceconditions):
    - firstInterface:   the frame attached to the first interface: its rigid motion is left out of the static modes, so that the
                        frame follows it
    - meanAxis:         the mean-axis frame: the modes of firstInterface without their rigid-body part, mass-orthogonal to the
                        rigid-body motions (the linearized Tisserand conditions, FEMmodel.CheckMeanAxisConditions); the same motions
                        of the body as with firstInterface, as the span with the frame is the same, and the same linear results;
                        suits a body without a natural reference interface, e.g. a free rotor disk
    - none:             all static modes, with the rigid-body motion of the body in them; the frame needs constraints on the modal
                        coordinates of the reduced body, e.g. for a modal analysis of the basis
    """
    firstInterface = 1      #the frame at the first interface; excludeRigidBodyMotion=True
    meanAxis = 2            #the mean-axis frame, the modes mass-orthogonal to the rigid-body motions
    none = 3                #the rigid-body motion in the modes; excludeRigidBodyMotion=False

def _HCBframeOf(frame, excludeRigidBodyMotion, where):
    """the HCBframe of frame (a member, its name or None) and of excludeRigidBodyMotion, its alias for firstInterface
    (True) and none (False); both given must agree"""
    if frame is None:
        return HCBframe.none if excludeRigidBodyMotion is False else HCBframe.firstInterface
    if isinstance(frame, str) and frame in HCBframe.__members__:
        frame = HCBframe[frame]
    if not isinstance(frame, HCBframe):
        raise ValueError(where + ': frame must be a HCBframe or its name, but is ' + str(frame))
    if excludeRigidBodyMotion is not None and bool(excludeRigidBodyMotion) != (frame != HCBframe.none):
        raise ValueError(where + ': excludeRigidBodyMotion=' + str(excludeRigidBodyMotion) + ' contradicts frame=' + frame.name
                         + '; give only frame')
    return frame


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#+++++   FEMmodel - finite element interface class   ++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#postProcessingModes carries an exudyn OutputVariableType. Stored as the enum object, reading the
#file unpickles it and therefore IMPORTS exudyn.exudynCPP - and a process that already holds
#exudynCPPfast then fails with 'type "Real" is already registered', so the data cannot be read at
#all by a second module. The file stores the NAME instead, and the value is converted back on
#load, so nothing changes for the object in memory (#2471).
def _PostProcessingModesToStorage(postProcessingModes):
    """replace the outputVariableType enum by its name, on a COPY; used before writing a file"""
    if not isinstance(postProcessingModes, dict) or 'outputVariableType' not in postProcessingModes:
        return postProcessingModes
    storedModes = dict(postProcessingModes) #the live object keeps its enum
    storedModes['outputVariableType'] = str(storedModes['outputVariableType'])
    return storedModes

def _PostProcessingModesFromStorage(postProcessingModes):
    """turn the outputVariableType name back into the enum; files of older versions hold the
    enum itself and are left as they are"""
    if not isinstance(postProcessingModes, dict) or 'outputVariableType' not in postProcessingModes:
        return postProcessingModes
    outputVariableType = postProcessingModes['outputVariableType']
    if isinstance(outputVariableType, str):
        typeName = outputVariableType.replace('OutputVariableType.','')
        if not hasattr(exu.OutputVariableType, typeName):
            raise ValueError('FEMmodel: unknown outputVariableType in postProcessingModes: '
                             + outputVariableType)
        postProcessingModes['outputVariableType'] = getattr(exu.OutputVariableType, typeName)
    return postProcessingModes


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the parts of FEMmodel.ComputeHurtyCraigBamptonModes; the linear algebra is in linearAlgebra.py
class _StepTimer:
    """prints the steps of a computation and their CPU times if verbose"""
    def __init__(self, verbose):
        self.verbose = verbose
    def Start(self, text):
        if self.verbose:
            import time
            exu.Print(text + '... ')
            self.start = time.time()
    def Stop(self):
        if self.verbose:
            import time
            exu.Print('   ... needed %.3f seconds' % (time.time() - self.start))

def _SubMatrix(A, rows, columns):
    """the rows and columns of a sparse or dense matrix"""
    if isinstance(A, np.ndarray):
        return A[np.ix_(rows, columns)]
    return A[rows, :][:, columns]

def _RowsDependent(C):
    """True if the rows of the dense or sparse matrix C are not independent: a singular value below 1e-8 of the largest,
    the singular values from the eigenvalues of C C^T, which is small"""
    CCt = C @ C.T
    s = np.sqrt(np.abs(np.linalg.eigvalsh(CCt.toarray() if hasattr(CCt, 'toarray') else CCt)))
    return np.amin(s) < 1e-8*np.amax(s)

def _InterfaceSecondMoment(relativePositions, weights):
    """the second moment of the weights of an interface about its center, sum w (|p|^2 I - p p^T) = -sum w Skew(p)^2,
    of the positions p relative to the center"""
    W = np.zeros((3, 3))
    for (w, p) in zip(weights, relativePositions):
        pRot = Skew(p)
        W += -w*pRot@pRot
    return W

def _FieldsGiven(interfaceFields):
    """True if interfaceFields gives fields: a degree or a non-empty list"""
    return not (isinstance(interfaceFields, (list, tuple)) and len(interfaceFields) == 0)

def _LoadColumns(loadVectors, n, where):
    """the load vectors as an array of n rows, one load per column, also for one vector"""
    loads = np.asarray(loadVectors, dtype=float)
    if loads.ndim == 1:
        loads = loads[:, None]
    if loads.ndim != 2 or loads.shape[0] != n:
        raise ValueError(where + ': loadVectors must have ' + str(n) + ' rows, one per coordinate, but has the shape '
                         + str(loads.shape))
    return loads

def _TieRowsOn(ties, columns):
    """the constraint rows of the ties (sparse) on the coordinates columns, without the rows that are zero on them, and
    the mask of the rows kept"""
    C = ties[:, columns].tocsr()
    C.eliminate_zeros()
    kept = np.diff(C.indptr) > 0
    return (C[kept], kept)

def _FreeFreeModes(massRigid, massCoupling, massModal, stiffnessModal):
    """the flexible free-free modes of a body in the coordinates of its rigid-body motions r and of a basis without
    rigid-body motion: massRigid r^T M r, massCoupling r^T M Psi, massModal Psi^T M Psi, stiffnessModal Psi^T K Psi;
    returns [omegas, modes, massMatrix, stiffnessMatrix]: the eigenfrequencies in rad/s and the modes in the coordinates
    (r, Psi), one column per flexible mode sorted by frequency, and the matrices of these coordinates; the rigid-body
    modes, the null space of the stiffness, have no modal part and are left out"""
    import scipy.linalg
    nRigid = len(massRigid)
    massMatrix = np.block([[np.asarray(massRigid), np.asarray(massCoupling)],
                           [np.asarray(massCoupling).T, np.asarray(massModal)]])
    stiffnessMatrix = np.zeros(massMatrix.shape)
    stiffnessMatrix[nRigid:, nRigid:] = np.asarray(stiffnessModal)
    [values, modes] = scipy.linalg.eigh(stiffnessMatrix, massMatrix)
    return [np.sqrt(np.maximum(values[nRigid:], 0.)), modes[:, nRigid:], massMatrix, stiffnessMatrix]

def _FreeFreeResiduals(M, K, C, modes, omegas):
    """the relative residuals of approximate free-free modes in the full mass and stiffness matrices M, K (sparse), with
    the constraint rows C of ties (sparse, possibly without rows): for mode x_j (column j of modes, all coordinates) and
    omega_j, r_j = |K x_j - omega_j^2 M x_j| / |K x_j| in the energy norm, |f|^2 = f^T (K + sigma M)^-1 f on the
    displacements that fulfill C, sigma the square of the lowest omega, and |K x_j|^2 = x_j^T K x_j; the error of an
    approximate mode lies mostly in the higher modes, so r_j^2/2 estimates the relative error of its frequency"""
    import scipy.sparse
    import scipy.sparse.linalg
    n = M.shape[0]
    sigma = max(omegas[0]**2, 1e-12*omegas[-1]**2) if len(omegas) else 1.
    system = scipy.sparse.bmat([[K + sigma*M, C.T], [C, None]], format='csc')
    factorization = scipy.sparse.linalg.splu(system)
    residuals = np.zeros(len(omegas))
    for j in range(len(omegas)):
        x = modes[:, j]
        Kx = K @ x
        r = Kx - omegas[j]**2*(M @ x)
        y = factorization.solve(np.concatenate([r, np.zeros(C.shape[0])]))[0:n]
        energy = np.dot(x, Kx)
        residuals[j] = np.sqrt(max(np.dot(r, y), 0.)/energy) if energy > 0 else np.inf
    return residuals

def _InterfaceNodesAndWeights(interfaces, where):
    """the node lists and the weights of the interfaces of ComputeHurtyCraigBamptonModes, given as node lists or as dicts
    with 'nodes' and 'weights'; equal weights for a node list"""
    if not IsListOrArray(interfaces):
        raise ValueError(where + ': interfaces must be a list of node lists or of dicts of GetInterface')
    boundaryNodesList = []
    weightsList = []
    for interface in interfaces:
        nodes = interface.get('nodes') if isinstance(interface, dict) else interface
        if not IsListOrArray(nodes, checkIfNoneEmpty=True):
            raise ValueError(where + ': interfaces must contain non-empty node lists, or dicts with non-empty nodes')
        nodes = [int(node) for node in nodes]
        if isinstance(interface, dict) and interface.get('weights') is not None:
            weights = np.array(interface['weights'], dtype=float)
            if len(weights) != len(nodes):
                raise ValueError(where + ': the weights of an interface must have one value per node')
        else:
            weights = np.ones(len(nodes))/len(nodes)
        boundaryNodesList.append(nodes)
        weightsList.append(weights)
    return [boundaryNodesList, weightsList]

def _InterfaceTypes(interfaces, computationMode, where):
    """the HCBstaticModeSelection of each interface: its 'type' if it is a dict with one (a member or its name), else
    computationMode; only RBE2, RBE3, FlexibleIE and PolynomialIE are mixed"""
    types = []
    for (k, interface) in enumerate(interfaces):
        kind = interface.get('type', computationMode) if isinstance(interface, dict) else computationMode
        if isinstance(kind, str) and kind in HCBstaticModeSelection.__members__:
            kind = HCBstaticModeSelection[kind]
        if not isinstance(kind, HCBstaticModeSelection):
            raise ValueError(where + ": the 'type' of interface " + str(k) + ' must be a HCBstaticModeSelection or its '
                             'name, but is ' + str(kind))
        types.append(kind)
    mixable = (HCBstaticModeSelection.RBE2, HCBstaticModeSelection.RBE3, HCBstaticModeSelection.FlexibleIE,
               HCBstaticModeSelection.PolynomialIE)
    if len(set(types)) > 1 and not all(kind in mixable for kind in types):
        raise ValueError(where + ': interfaces of different types must each be RBE2, RBE3, FlexibleIE or PolynomialIE, '
                         'but are ' + str([kind.name for kind in types]))
    return types

def _CheckInterfaceRotation(relativePositions, weights, k, where):
    """the rotation of interface k needs nodes that are not on a line: their second moment about the center,
    sum w (|p|^2 I - p p^T), has a zero eigenvalue for the rotation about the line, all three zero for one point"""
    eigenvalues = np.linalg.eigvalsh(_InterfaceSecondMoment(relativePositions, weights))
    if eigenvalues[-1] <= 0 or eigenvalues[0] <= 1e-10*eigenvalues[-1]:
        position = 'are at one point' if eigenvalues[-1] <= 0 else 'lie on a line'
        raise ValueError(where + ': the nodes of interface ' + str(k) + ' (' + str(len(weights))
                         + ' nodes) ' + position + ', which does not determine the rotation of the interface'
                         + ('' if eigenvalues[-1] <= 0 else ' about the line') + '; an interface needs at '
                         'least three nodes that are not on a line')

def _RigidInterfaceMapping(relativePositions, fields):
    """the displacements of the interface nodes (3n rows) by the rigid motion of the interface, its translation and
    rotation about the center, and, for PolynomialIE, by its fields"""
    n = len(relativePositions)
    T = np.zeros((3*n, 6))
    for (j, p) in enumerate(relativePositions):
        T[3*j:3*j+3, 0:3] = np.eye(3)
        T[3*j:3*j+3, 3:6] = Skew(p)
    return T if fields is None else np.hstack((T, fields))

def _InterfaceConstraintRows(relativePositions, weights, projectorFields, secondMomentWeighting):
    """the constraint rows of an RBE3 or FlexibleIE interface on its 3n node displacements: the weighted mean
    displacement, the weighted moment of the displacements about the center and, for FlexibleIE, the weighted
    projections on the fields; and the values of the constraints of its static modes: for the rotation the second
    moments W of the weights"""
    n = len(relativePositions)
    C = np.zeros((6, 3*n))
    for (j, (w, p)) in enumerate(zip(weights, relativePositions)):
        C[:, 3*j:3*j+3] = w*np.vstack((np.eye(3), Skew(p)))
    if secondMomentWeighting:
        W = _InterfaceSecondMoment(relativePositions, weights)
    else:
        W = np.zeros((3, 3))
        for (w, p) in zip(weights, relativePositions):
            W += w*(cMath.norm(p)**2)*np.eye(3)
    unit = block_diag(np.eye(3), W)
    if projectorFields is not None:
        C = np.vstack((C, projectorFields))
        unit = block_diag(unit, np.eye(C.shape[0] - 6))
    return [C, unit]

def _FixedBoundaryModes(K, M, DOFb, DOFi, boundaryNodesList, centers, nodesPos, interfaces, nEigenModes,
                        computationMode, excludeRigidBodyMotion, timer, where, backend='native'):
    """the modes of allBoundaryNodes, RBE2, PolynomialIE and noStaticModes: the static modes of the inner coordinates
    for the given boundary displacements, and the eigenmodes with the boundary fixed, of one factorization of Kii"""
    from .linearAlgebra import _Factorize, _SmallestEigenvalues, _IsSparse
    n = M.shape[0]
    Kii = _SubMatrix(K, DOFi, DOFi)
    Kib = _SubMatrix(K, DOFi, DOFb)
    if computationMode == HCBstaticModeSelection.allBoundaryNodes: #for tests; one static mode per boundary coordinate
        Tall = np.eye(len(DOFb))
    elif computationMode in (HCBstaticModeSelection.RBE2, HCBstaticModeSelection.PolynomialIE):
        Tall = block_diag(*[_RigidInterfaceMapping(nodesPos[nodes] - center, interfaces[k]['fields'] if interfaces else None)
                            for (k, (nodes, center)) in enumerate(zip(boundaryNodesList, centers))])
        if excludeRigidBodyMotion:
            Tall = Tall[:, 6:] #the rigid motion of the first interface defines the frame; its fields stay
    elif computationMode == HCBstaticModeSelection.noStaticModes: #only the eigenmodes with the boundary fixed, e.g., for tests
        if nEigenModes <= 0:
            raise ValueError(where + ': computationMode noStaticModes needs nEigenModes > 0')
        Tall = np.zeros((len(DOFb), 0))
    else:
        raise ValueError(where + ': unknown computationMode ' + str(computationMode))
    nStatic = Tall.shape[1]

    timer.Start('factorize Kii')
    solve = _Factorize(Kii, symmetric=True, backend=backend, positiveDefinite=True) if _IsSparse(Kii) else None
    timer.Stop()
    modeBasis = np.zeros((n, nStatic + nEigenModes))
    eigVals = np.array([])
    if nEigenModes != 0:
        timer.Start('compute eigenvalues and eigenvectors')
        [eigVals, eigVecs] = _SmallestEigenvalues(Kii, _SubMatrix(M, DOFi, DOFi), nEigenModes, solve=solve)
        timer.Stop()
        modeBasis[np.ix_(DOFi, np.arange(nStatic, nStatic + nEigenModes))] = eigVecs[:, :nEigenModes]
    if nStatic != 0:
        timer.Start('static modes')
        static = np.arange(nStatic)
        modeBasis[np.ix_(DOFb, static)] = Tall
        KibTall = Kib @ Tall #dense; may be large
        modeBasis[np.ix_(DOFi, static)] = solve(-KibTall) if solve is not None else -np.linalg.inv(Kii) @ KibTall
        timer.Stop()
    return [modeBasis, eigVals]

def _AnchorCoordinates(positions):
    """the 9 coordinates of three nodes far apart and not on a line, which hold the rigid body motions; the rows of
    positions, 3 coordinates each in this order"""
    first = 0
    second = int(np.argmax(np.sum((positions - positions[first])**2, axis=1)))
    axis = positions[second] - positions[first]
    r = positions - positions[first]
    third = int(np.argmax(np.sum(np.cross(r, axis)**2, axis=1))) #the farthest from the line
    return [3*node + i for node in (first, second, third) for i in range(3)]

def _ComponentAnchors(K, positions):
    """the anchor coordinates of _SaddlePointSolve for a mesh of parts that only constraints join, as the parts of
    TieSurfaces: those of _AnchorCoordinates in each connected component of the nodes in K"""
    from scipy import sparse
    from scipy.sparse.csgraph import connected_components
    n = K.shape[0]
    P = sparse.csr_matrix((np.ones(n), (np.arange(n), np.arange(n)//3)), shape=(n, n//3)) #the coordinates to their nodes
    (count, labels) = connected_components(P.T @ abs(sparse.csr_matrix(K)) @ P, directed=False)
    anchors = []
    for component in range(count):
        nodes = np.nonzero(labels == component)[0]
        anchors += sorted({3*int(nodes[i//3]) + i % 3 for i in _AnchorCoordinates(positions[nodes])})
    return anchors

def _TiedEigenmodes(K, M, C, positions, k, shifted, backend='native'):
    """the k smallest eigenvalues and the eigenvectors of K x = lambda M x with the constraints C x = 0 of ties, of one
    factorization of the saddle-point matrix of K - sigma M; shifted: sigma on the negative axis, for a free mesh, whose
    K is singular by the rigid body motions also with the constraints"""
    from .linearAlgebra import _NegativeShift, _SaddlePointSolve, _SmallestEigenvalues
    stiffness = np.max(np.abs(K.diagonal()))
    sigma = _NegativeShift(K, M) if shifted else 0.
    solve = _SaddlePointSolve((K - sigma*M).tocsr(), stiffness*C, _ComponentAnchors(K, positions), backend) #rows scaled as K
    return _SmallestEigenvalues(K, M, k, solve=solve, constraints=C.shape[0], sigma=sigma)

def _InterfaceConstraintMatrix(indices, boundaryNodesList, weightsList, centers, nodesPos, interfaces,
                               secondMomentWeighting, FirstColumn, nColumns, where):
    """the sparse constraint rows C of the averaging interfaces of the given indices (RBE3, FlexibleIE), on nColumns
    coordinates, where FirstColumn(node) gives the column of the x-coordinate of a node; the number of rows and the
    unit values of the static modes of each interface"""
    from scipy import sparse
    rowsList = []
    unitValues = []
    triplets = ([], [], []) #rows, columns, values of C
    rowsC = 0
    for k in indices:
        nodes = boundaryNodesList[k]
        [Clocal, unit] = _InterfaceConstraintRows(nodesPos[nodes] - centers[k], weightsList[k],
                                                  interfaces[k]['projector'][6:, :] if interfaces else None, secondMomentWeighting)
        if _RowsDependent(Clocal): #the rows of an interface must be independent
            exu.diagnostics.Warn('FEM.interfaceConstraintsDependent', where + ': the ' + str(Clocal.shape[0]) + ' constraints of interface '
                                 + str(k) + ' are not independent (a singular value below 1e-8 of the largest); check its nodes and the mesh')
        columns = np.array([FirstColumn(node) + i for node in nodes for i in range(3)])
        (r, c) = np.nonzero(Clocal)
        triplets[0].extend(rowsC + r)
        triplets[1].extend(columns[c])
        triplets[2].extend(Clocal[r, c])
        rowsList.append(Clocal.shape[0])
        unitValues.append(unit)
        rowsC += Clocal.shape[0]
    C = sparse.csr_matrix((triplets[2], (triplets[0], triplets[1])), shape=(rowsC, nColumns))
    return [C, rowsList, unitValues]

def _UnitConstraintModes(solve, n, rowsC, firstRow, unit, scale, withoutRigidMotion):
    """the static modes of an averaging interface: unit values of its constraints (the rows from firstRow on of the
    saddle-point solve of n coordinates and rowsC constraints scaled by scale), the others zero, scaled together so that
    their largest displacement has the magnitude 1; withoutRigidMotion: the first interface, whose rigid motion
    defines the frame, gives its fields only"""
    fUnit = np.zeros((n + rowsC, unit.shape[0]))
    fUnit[n + firstRow:n + firstRow + unit.shape[0], :] = scale*unit
    modes = solve(fUnit)[:n, :] #without the Lagrange multipliers
    if withoutRigidMotion:
        modes = modes[:, 6:]
    maxDisplacement = np.max(np.abs(modes)) if modes.shape[1] else 1. #the largest magnitude, which keeps the signs
    return (1/(maxDisplacement if maxDisplacement != 0 else 1))*modes

def _ConstrainedInterfaceModes(K, M, DOFb, DOFi, boundaryNodeIndex, boundaryNodesList, weightsList, centers, nodesPos,
                               interfaces, nEigenModes, excludeRigidBodyMotion, secondMomentWeighting, sharedNodes, timer, where, backend='native'):
    """the modes of RBE3 and FlexibleIE: the interfaces as sparse constraint rows C on the boundary coordinates; one
    factorization of the saddle-point matrix [[K, C^T], [C, 0]] gives the static modes, unit values of the constraints
    of one interface and the others zero, and serves the shift-invert of the eigenmodes with the constraints C x = 0"""
    from .linearAlgebra import _SaddlePointSolve, _SmallestEigenvalues
    n = M.shape[0]
    [C, rowsList, unitValues] = _InterfaceConstraintMatrix(range(len(boundaryNodesList)), boundaryNodesList, weightsList,
                                                           centers, nodesPos, interfaces, secondMomentWeighting,
                                                           lambda node: 3*boundaryNodeIndex[node], n, where)
    rowsC = C.shape[0]
    if sharedNodes: #shared nodes may make the constraints of the interfaces dependent
        if _RowsDependent(C):
            raise ValueError(where + ': ' + _SharedNodesText(sharedNodes) + ', and their '
                             'constraints are not independent of each other; use interfaces that share fewer nodes')

    order = np.concatenate((DOFb, DOFi)) #the boundary coordinates first
    Knew = K[order, :][:, order]
    #the constraint rows scaled to the size of the stiffness: the weights are small against it, and the LU of the
    #unscaled saddle-point matrix loses digits (eigenvalues 1e-10 off); the displacements do not change with the scale
    scale = np.max(np.abs(Knew.diagonal()))/np.max(np.abs(C.data))
    timer.Start('factorize the saddle-point matrix')
    solve = _SaddlePointSolve(Knew, scale*C, _AnchorCoordinates(nodesPos[order[0::3]//3]), backend)
    timer.Stop()

    #per interface the static modes of unit values of its constraints, the others zero
    timer.Start('static modes')
    rowsStart = np.concatenate(([0], np.cumsum(rowsList))).astype(int)
    staticModes = [_UnitConstraintModes(solve, n, rowsC, rowsStart[k], unitValues[k], scale, k == 0 and excludeRigidBodyMotion)
                   for k in range(len(boundaryNodesList))]
    timer.Stop()
    nStatic = rowsC - int(excludeRigidBodyMotion)*6

    modeBasis = np.zeros((n, nStatic + nEigenModes))
    if nStatic != 0:
        modeBasis[order, :nStatic] = np.hstack(staticModes)
    eigVals = np.array([])
    if nEigenModes != 0: #the eigenmodes with the constraints of all interfaces, of the same factorization
        timer.Start('compute eigenvalues and eigenvectors')
        [eigVals, eigVecs] = _SmallestEigenvalues(Knew, M[order, :][:, order], nEigenModes, solve=solve, constraints=rowsC)
        timer.Stop()
        modeBasis[order, nStatic:] = eigVecs
    return [modeBasis, eigVals]

def _MixedInterfaceModes(K, M, types, boundaryNodesList, weightsList, centers, nodesPos, interfaces, nEigenModes,
                         excludeRigidBodyMotion, secondMomentWeighting, timer, where, ties=None, backend='native'):
    """the modes of interfaces of different types: the coordinates of the nodes of the rigid interfaces (RBE2,
    PolynomialIE) are prescribed, by the rigid motion and the fields of one interface in its static modes and zero in
    all other modes; the averaging interfaces (RBE3, FlexibleIE) are constraint rows C on the other coordinates; one
    factorization of the saddle-point matrix [[Kff, C^T], [C, 0]] of the other coordinates gives the static modes of
    both kinds and the eigenmodes with the rigid interfaces fixed and C x = 0; the constraint rows of ties (on all
    coordinates) join C, their part on the rigid interfaces prescribed"""
    from .linearAlgebra import _SaddlePointSolve, _SmallestEigenvalues
    n = M.shape[0]
    rigid = [kind in (HCBstaticModeSelection.RBE2, HCBstaticModeSelection.PolynomialIE) for kind in types]
    DOFr = np.array([3*node + i for (k, nodes) in enumerate(boundaryNodesList) if rigid[k] for node in nodes for i in range(3)], dtype=int)
    DOFf = np.delete(np.arange(n), DOFr) #whole nodes, ascending
    column = np.full(n, -1)
    column[DOFf] = np.arange(len(DOFf))
    averaging = [k for k in range(len(types)) if not rigid[k]]
    [C, rowsList, unitValues] = _InterfaceConstraintMatrix(averaging, boundaryNodesList, weightsList, centers, nodesPos,
                                                           interfaces, secondMomentWeighting,
                                                           lambda node: column[3*node], len(DOFf), where)
    Kff = K[DOFf, :][:, DOFf]
    Kfr = K[DOFf, :][:, DOFr]
    scale = np.max(np.abs(Kff.diagonal()))/np.max(np.abs(C.data)) if C.nnz else 1. #as in _ConstrainedInterfaceModes
    rowsAveraging = C.shape[0]
    scaledC = scale*C
    tieR = np.zeros((0, len(DOFr)))
    if ties is not None: #the rows with coordinates in DOFf; the others hold between the rigid interfaces only
        from scipy import sparse
        (tieF, kept) = _TieRowsOn(ties, DOFf)
        tieScale = np.max(np.abs(Kff.diagonal()))
        tieF = tieScale*tieF
        tieR = tieScale*ties[:, DOFr].tocsr()[kept]
        scaledC = sparse.vstack([scaledC, tieF]).tocsr()
    rowsC = scaledC.shape[0]
    timer.Start('factorize the saddle-point matrix')
    anchors = _AnchorCoordinates(nodesPos[DOFf[0::3]//3]) if ties is None else _ComponentAnchors(Kff, nodesPos[DOFf[0::3]//3])
    solve = _SaddlePointSolve(Kff, scaledC, anchors, backend)
    timer.Stop()

    timer.Start('static modes')
    rowsStart = dict(zip(averaging, np.concatenate(([0], np.cumsum(rowsList))).astype(int)))
    rowR = 0 #the first row of the interface in DOFr
    staticModes = []
    for (k, nodes) in enumerate(boundaryNodesList):
        withoutRigidMotion = k == 0 and excludeRigidBodyMotion #the rigid motion of the first interface defines the frame
        modes = np.zeros((n, 0))
        if rigid[k]:
            T = _RigidInterfaceMapping(nodesPos[nodes] - centers[k], interfaces[k]['fields'] if types[k] == HCBstaticModeSelection.PolynomialIE else None)
            if withoutRigidMotion:
                T = T[:, 6:]
            if T.shape[1]:
                uR = np.zeros((len(DOFr), T.shape[1]))
                uR[rowR:rowR + T.shape[0]] = T
                modes = np.zeros((n, T.shape[1]))
                modes[DOFr] = uR
                modes[DOFf] = solve(np.vstack((-(Kfr @ uR), np.zeros((rowsAveraging, T.shape[1])), -(tieR @ uR))))[:len(DOFf)]
            rowR += 3*len(nodes)
        else:
            modes = np.zeros((n, unitValues[averaging.index(k)].shape[0] - 6*int(withoutRigidMotion)))
            modes[DOFf] = _UnitConstraintModes(solve, len(DOFf), rowsC, rowsStart[k], unitValues[averaging.index(k)],
                                               scale, withoutRigidMotion)
        staticModes.append(modes)
    staticModes = np.hstack(staticModes)
    timer.Stop()

    nStatic = staticModes.shape[1]
    modeBasis = np.zeros((n, nStatic + nEigenModes))
    modeBasis[:, :nStatic] = staticModes
    eigVals = np.array([])
    if nEigenModes != 0:
        timer.Start('compute eigenvalues and eigenvectors')
        [eigVals, eigVecs] = _SmallestEigenvalues(Kff, M[DOFf, :][:, DOFf], nEigenModes, solve=solve, constraints=rowsC)
        timer.Stop()
        modeBasis[DOFf, nStatic:] = eigVecs
    return [modeBasis, eigVals]

def _WithoutRigidBodyMotion(M, R, modes):
    """the modes without their rigid-body part, x - R (R^T M R)^-1 R^T M x for the rigid-body directions R (n x 6):
    mass-orthogonal to R, the linearized mean-axis (Tisserand) conditions R^T M x = 0"""
    return modes - R @ np.linalg.solve(R.T @ (M @ R), R.T @ (M @ modes))

def _InertiaRelief(K, M, R, loads, ties, positions, where):
    """the deformations x of the free body under the loads F (n x k) balanced by the inertia of its rigid-body motion
    R (n x 6), K x = P F with P F = F - M R (R^T M R)^-1 R^T F, and R^T M x = 0: one sparse saddle-point solve of K with
    the six rows R^T M and the constraint rows ties of TieSurfaces (or None); the result does not depend on a support
    of the body"""
    from scipy import sparse
    from .linearAlgebra import _SaddlePointSolve
    loads = np.asarray(loads, dtype=float)
    MR = M @ R
    balanced = loads - MR @ np.linalg.solve(R.T @ MR, R.T @ loads)
    norms = np.linalg.norm(loads, axis=0)
    zero = [j for j in range(loads.shape[1]) if cMath.norm(balanced[:, j]) <= 1e-12*norms[j]]
    if len(zero):
        raise ValueError(where + ': the load vectors ' + str(zero) + ' are balanced by the inertia of the rigid-body motion '
                         'alone, as a uniform acceleration such as gravity, and do not deform the free body')
    stiffness = np.max(np.abs(K.diagonal()))
    C = sparse.csr_matrix(MR.T)
    C = (stiffness/np.max(np.abs(MR)))*C #the rows scaled to the size of the stiffness, as in _ConstrainedInterfaceModes
    if ties is not None and ties.shape[0]:
        C = sparse.vstack([C, stiffness*ties]).tocsr()
        anchors = _ComponentAnchors(K, positions)
    else:
        anchors = _AnchorCoordinates(positions)
    solve = _SaddlePointSolve(sparse.csr_matrix(K), C, anchors)
    x = solve(np.vstack([balanced, np.zeros((C.shape[0], loads.shape[1]))]))[:K.shape[0]]
    return _WithoutRigidBodyMotion(M, R, x) #the rigid part of the solve is round-off

def _MassOrthonormalResiduals(M, K, modes, residuals):
    """the part of residuals (n x k) mass-orthogonal to the mass-orthonormal modes, mass-orthonormalized and
    stiffness-orthogonal (the Ritz vectors of their span); dependent columns are left out"""
    import scipy.linalg
    X = residuals - modes @ (modes.T @ (M @ residuals))
    X = X - modes @ (modes.T @ (M @ X)) #once more, for round-off
    [d, V] = np.linalg.eigh(X.T @ (M @ X))
    kept = d > 1e-10*np.max(d, initial=0.)
    X = X @ (V[:, kept]/np.sqrt(d[kept]))
    [_, Q] = scipy.linalg.eigh(X.T @ (K @ X), X.T @ (M @ X))
    return X @ Q


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class _CMSMixin:
    """the eigenmodes, the Hurty-Craig-Bampton modes, the postprocessing modes, the gyroscopic matrix and the Campbell diagram, the samples of curves; a part of FEMmodel, which holds the data"""
        
        
    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #+++++++++++      COMPUTATIONAL FUNCTIONS            ++++++++++++++++++++++
    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
            
    def GetGyroscopicMatrix(self, rotationAxis=2, sparse=True):
        """the gyroscopic matrix G = X M of the mesh for a rotation about a global axis, with X the block diagonal of the
        skew matrices of the axis per node, as ComputeCampbellDiagram uses it

        Args:
            rotationAxis: the axis of rotation, 0, 1 or 2 for x, y, z
            sparse: True: a SciPy sparse CSR matrix; False: a dense numpy array

        Returns:
            :ArrayLike: G, n x n with n the number of coordinates
        """
        from scipy import sparse as scipySparse
        if rotationAxis not in (0, 1, 2):
            raise ValueError('FEMmodel.GetGyroscopicMatrix: rotationAxis must be 0, 1 or 2')
        X = Skew(np.eye(3)[rotationAxis])
        G = scipySparse.kron(scipySparse.eye(self.NumberOfNodes()), X, format='csr') @ scipySparse.csr_matrix(self.GetMassMatrix(sparse=True))
        return G.tocsr() if sparse else G.toarray()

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
            raise ValueError('FEMmodel.CurveSamples: the mesh has no nodes')
        if numberOfNodes < 4:
            raise ValueError('FEMmodel.CurveSamples: numberOfNodes must be at least 4')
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
                    raise ValueError('FEMmodel.CurveSamples: the point of the curve at s = ' + str(s) + ' is not reproduced by its '
                                     + str(numberOfNodes) + ' nearest mesh nodes; use more nodes')
                kept = [k for k in range(len(selected)) if abs(weights[k]) > 1e-12*np.max(np.abs(weights))] #without the zero weights
                (selected, weights) = ([selected[k] for k in kept], weights[kept])
            meshNodeNumbers += [int(i) for i in selected]
            numberOfMeshNodes.append(len(selected))
            weightingFactors += list(weights)
        return {'sampleParameters': list(sampleParameters), 'meshNodeNumbers': meshNodeNumbers, 'numberOfMeshNodes': numberOfMeshNodes,
                'weightingFactors': weightingFactors, 'referenceSegments': np.array(segments, dtype=float)}

    #%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def GetInterface(self, nodeList, weights=None, fields=()):
        """the data of an interface of the mesh for the interface elements of ComputeHurtyCraigBamptonModes: its frame,
        the coordinates (u, v) of its nodes and the polynomial fields of FlexibleIE and PolynomialIE; the fields are
        displacement fields of the interface nodes, orthogonal to the rigid motions and to each other in the inner
        product weighted by the node weights, with the norm 1, so that their amplitudes in a displacement are its
        weighted projection on them

        Args:
            nodeList: the mesh node numbers of the interface, or the name of a node set (e.g. of a named face of
                MeshFromGeometry), whose nodes and weights are taken
            weights: the weights of the nodes, e.g. of GetNodeWeightsFromSurfaceAreas; None: those of the node set
                given by name, else those of GetNodeWeightsFromSurfaceAreas if the mesh has a surface, equal weights
                otherwise; normalized to the sum 1
            fields: the polynomial fields: a list of 'stretch' (the two in-plane stretches u along u and v along v),
                'shear' (the in-plane shear), 'warping' (w = u v) and 'bending' (w = u^2 and w = v^2, the bending of the
                cross-section); or a degree d: all fields of the three components with the monomials u^a v^b,
                1 <= a + b <= d; fields that depend on the others or on the rigid motions on these nodes are left out

        Returns:
            a dict with 'nodes', 'weights' (normalized), 'center' (the weighted mean of the nodes), 'axes' (3 x 3, the
            columns the in-plane principal axes of the weighted nodes, the larger second moment first, and the normal),
            'length' (the radius of gyration about the center, the unit of u and v), 'uv' (n x 2, the coordinates of the
            nodes along the in-plane axes over length), 'fields' (3n x k, the k fields, x, y, z per node), 'coefficients'
            (3k x m: the fields as polynomials in (u, v), row 3 j + c the component c of field j, the columns the m
            monomials u^a v^(e-a) of the degrees e = 0, ..., d in the order a = e, ..., 0, d the degree of the fields
            (2 for the named ones); the weighted least-squares fit of the fields at the nodes, exact for a plane
            interface) and 'projector' ((6 + k) x 3n: the weighted least-squares translation, rotation and field
            amplitudes of a displacement of the interface nodes, the translation and rotation in global coordinates)
        """
        if isinstance(nodeList, str):
            entry = self._SetEntry('node', nodeList, 'GetInterface')
            if weights is None and 'NodeWeights' in entry:
                weights = entry['NodeWeights']
            nodeList = entry['NodeNumbers']
        nodes = np.array(nodeList, dtype=int)
        n = len(nodes)
        if n < 3:
            raise ValueError('FEMmodel.GetInterface: an interface needs at least 3 nodes')
        positions = np.array(self.GetNodePositionsAsArray(), dtype=float)[nodes]
        if weights is None:
            weights = self.GetNodeWeightsFromSurfaceAreas(nodes) if len(self.surface) else np.ones(n)
        w = np.array(weights, dtype=float)
        if len(w) != n:
            raise ValueError('FEMmodel.GetInterface: weights must have one value per node of nodeList')
        w = w/np.sum(w)
        center = w @ positions
        r = positions - center
        S = (r*w[:, None]).T @ r                          #the weighted second moments
        (values, vectors) = np.linalg.eigh(S)             #ascending: the normal first
        def Signed(e):                                    #the largest component positive, for the same axes on both sides of a tie
            return e if e[np.argmax(np.abs(e))] > 0 else -e
        normal = Signed(vectors[:, 0])
        e1 = Signed(vectors[:, 2])
        axes = np.column_stack([e1, np.cross(normal, e1), normal])
        length = np.sqrt(values[1] + values[2])
        if length == 0:
            raise ValueError('FEMmodel.GetInterface: the nodes of the interface coincide')
        uv = r @ axes[:, 0:2]/length
        (u, v) = (uv[:, 0], uv[:, 1])

        #the fields as n x 3 arrays
        def Field(component, values):
            return np.outer(values, axes[:, component])
        raw = []
        if isinstance(fields, (int, np.integer)):
            raw = [Field(c, u**a*v**(d - a)) for d in range(1, int(fields) + 1) for a in range(d, -1, -1) for c in range(3)]
        else:
            for field in fields:
                if field == 'stretch':
                    raw += [Field(0, u), Field(1, v)]
                elif field == 'shear':
                    raw += [Field(0, v) + Field(1, u)]
                elif field == 'warping':
                    raw += [Field(2, u*v)]
                elif field == 'bending':
                    raw += [Field(2, u**2), Field(2, v**2)]
                else:
                    raise ValueError("FEMmodel.GetInterface: fields must be a degree or a list of 'stretch', 'shear', "
                                     "'warping' and 'bending', but contains " + str(field))

        #orthonormal in <A, B> = sum_i w_i A_i . B_i, the rigid motions first, which are not returned as fields
        def Inner(A, B):
            return np.sum(w*np.sum(A*B, axis=1))
        basis = []
        rigid = [np.tile(e, (n, 1)) for e in np.eye(3)] + [np.cross(e, r)/length for e in np.eye(3)]
        kept = []
        for (i, A) in enumerate(rigid + raw):
            norm0 = np.sqrt(Inner(A, A))
            for B in basis:
                A = A - Inner(A, B)*B
            norm = np.sqrt(Inner(A, A))
            if norm <= 1e-8*norm0: #depends on the others
                continue
            basis.append(A/norm)
            if i >= 6:
                kept.append(A/norm)
        fieldMatrix = np.column_stack([F.flatten() for F in kept]) if kept else np.zeros((3*n, 0))

        projector = np.zeros((6 + len(kept), 3*n))
        projector[0:3, :] = np.kron(w, np.eye(3))                                   #the weighted mean
        projector[3:6, :] = np.linalg.solve(_InterfaceSecondMoment(r, w), np.hstack([wi*Skew(ri) for (wi, ri) in zip(w, r)])) #r x u, least squares
        projector[6:, :] = (fieldMatrix*np.repeat(w, 3)[:, None]).T
        #the fields as polynomials in (u, v), for the evaluation between the nodes (MarkerSuperElementInterface)
        degree = int(fields) if isinstance(fields, (int, np.integer)) else 2
        monomials = np.column_stack([u**a*v**(e - a) for e in range(degree + 1) for a in range(e, -1, -1)])
        sqrtW = np.sqrt(w)[:, None]
        values = fieldMatrix.reshape(n, 3, len(kept)).transpose(0, 2, 1).reshape(n, 3*len(kept)) #row i: field j, component c at 3 j + c
        coefficients = np.linalg.lstsq(sqrtW*monomials, sqrtW*values, rcond=None)[0].T   #3k x m
        return {'nodes': nodes, 'weights': w, 'center': center, 'axes': axes, 'length': length, 'uv': uv,
                'fields': fieldMatrix, 'coefficients': coefficients, 'projector': projector}

    #%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def _MaterialRegions(self, material, where):
        """the regions [(elementSet, material), ...] of a material argument as ComputeMassAndStiffnessMatrices takes it"""
        if material is None:
            stored = self.metaData.get('materials', [])
            if len(stored) == 0:
                raise ValueError('FEMmodel.' + where + ': no material given and none stored (SetMaterial)')
            return [(entry['elementSet'] if entry['elementSet'] != '' else None, entry['material']) for entry in stored]
        if isinstance(material, dict) and 'materialType' not in material:
            return list(material.items()) #{elementSet: material}
        return [(None, material)]

    def ComputeMassAndStiffnessMatrices(self, material=None, numberOfIntegrationPoints=0, lumpedMass=False,
                                        enforceFullIntegration=False, prestressState=None, meanDilatation=False):
        """the mass and stiffness matrices of the mesh from the elements of one ObjectSolidFEM of all its types, with
        linear kinematics, at the reference configuration, without NGsolve (CreateSolidFEM); or, with prestressState,
        the tangent stiffness of the nonlinear kinematics at a deformed state, which contains the geometric stiffness of its stress, e.g. of a membrane tension
        or of a centrifugal load; stored in massMatrix and stiffnessMatrix, so that the eigenmodes, the
        Hurty-Craig-Bampton modes, the reduced bodies and the other computations of the FEMmodel follow; the rows are the
        coordinates x, y, z of the nodes in the order of nodes['Position']; the new matrices clear what was computed
        from the former ones - modeBasis, eigenValues, postProcessingModes, the stiffening matrices and the
        hyper-reduction -, as an assigned massMatrix or stiffnessMatrix does

        Args:
            material: a material item, e.g. MaterialSolidBasic(...), or its dict; or a dict {elementSet: material} with the
                names or indices of the element sets (GetSolidElements) for several regions; stored with SetMaterial, so
                that CreateSolidFEM takes the same material without one; None: the materials stored (SetMaterial); the
                matrices are those of CreateSolidFEM with the materials stored: an element in several element sets has
                the material of the last, and every element needs one
            numberOfIntegrationPoints: of the tetrahedra, as in ObjectSolidFEM: 0 for the default, 1 for Tet4 and 4 for
                Tet10; a mesh of tetrahedra and other types takes 0 only, as no rule is one of both
            lumpedMass: as in ObjectSolidFEM and ObjectSolidElement: True for the lumped (HRZ) mass matrix
            enforceFullIntegration: of the other types, as in ObjectSolidFEM: True for the full rule of each type,
                e.g. 3 x 3 x 3 points of Hex20, which a single Hex20 element or a row of them needs (CreateSolidFEM warns)
            prestressState: None: linear kinematics at the reference configuration; else the displacements of the mesh
                nodes at which the tangent is taken, as a vector x0, y0, z0, x1, ... or an array of one row per node,
                in the order of nodes['Position'], e.g. the result of a static solve of the mesh in a system of
                CreateSolidFEM, np.array([mbs.GetNodeOutput(n, exu.OutputVariableType.Displacement) for n in nodeNumbers]);
                the loads that hold this state are taken as dead loads, which add no stiffness; the mass matrix stays
                the one of the reference configuration; zero displacements give the linear stiffness matrix; the
                tangent comes from MeshEvaluator, for elastic materials
            meanDilatation: as in ObjectSolidFEM and ObjectSolidElement, for MaterialSolidMooneyRivlin; for the tangent
                of prestressState, as the linear kinematics have no mean dilatation

        Returns:
            [M, K]: the mass and the stiffness matrix as SciPy CSR matrices

        Example:
            fem = FEMmodel()
            fem.CreateBlockMesh(size=[1,0.1,0.1], divisions=[20,2,2], elementType='Tet10')
            fem.ComputeMassAndStiffnessMatrices(MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3))
            fem.ComputeEigenmodes(nEigenModes=8, excludeRigidBodyModes=6)
            #the tangent at the displacements u0 of a static solve, e.g. of a plate stretched in its plane:
            fem.ComputeMassAndStiffnessMatrices(prestressState=u0) #the material stored before
        """
        if prestressState is not None:
            u0 = np.array(prestressState, dtype=float)
            if u0.size != 3*self.NumberOfNodes() or u0.ndim > 2 or (u0.ndim == 2 and u0.shape[1] != 3):
                raise ValueError('FEMmodel.ComputeMassAndStiffnessMatrices: prestressState must have the displacements of '
                                 + str(self.NumberOfNodes()) + ' nodes, as a vector of ' + str(3*self.NumberOfNodes())
                                 + ' or an array of ' + str(self.NumberOfNodes()) + ' x 3; it has the shape ' + str(u0.shape))
            u0 = u0.ravel()
        regions = self._MaterialRegions(material, 'ComputeMassAndStiffnessMatrices')
        colors = {entry['elementSet']: entry['color'] for entry in self.metaData.get('materials', []) if 'color' in entry}
        self.metaData['materials'] = []
        for (elementSet, regionMaterial) in regions: #the colors of SetMaterial kept
            setName = self._ElementSetName(elementSet, 'ComputeMassAndStiffnessMatrices')
            self.SetMaterial(regionMaterial, elementSet, color=colors.get('' if setName is None else setName))
        from .nonlinear import CreateSolidFEM, MeshEvaluator
        from exudyn.solver import DeactivateWritingOfSolvers
        SC = exu.SystemContainer() #the mesh in a system of its own, with the materials stored above
        mbs = SC.AddSystem()
        types = self.GetSolidElementsByType()
        tetrahedra = [elementType for elementType in types if elementType in ('Tet4', 'Tet10')]
        if numberOfIntegrationPoints != 0 and 0 < len(tetrahedra) < len(types):
            raise ValueError('FEMmodel.ComputeMassAndStiffnessMatrices: numberOfIntegrationPoints=' + str(numberOfIntegrationPoints)
                             + ' of the tetrahedra is not available for a mesh of tetrahedra and other types, one '
                             'ObjectSolidFEM whose rule is one of every type; use 0, the default rule of each type')
        CreateSolidFEM(mbs, self, linearKinematics=True, lumpedMass=lumpedMass, #each option for the types it belongs to
                       numberOfIntegrationPoints=numberOfIntegrationPoints if len(tetrahedra) else 0,
                       enforceFullIntegration=bool(enforceFullIntegration) and len(tetrahedra) < len(types))
        mbs.Assemble()
        if prestressState is None:
            [M, K, _] = mbs.ComputeLinearizedSystem(useSparseMatrices=True)
        else: #only the mass matrix of the system; the tangent of the element formulas, of the same materials
            settings = exu.SimulationSettings()
            DeactivateWritingOfSolvers(settings)
            settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
            solver = exu.MainSolverStatic()
            solver.InitializeSolver(mbs, settings)
            solver.ComputeMassMatrix(mbs)
            M = solver.GetSystemMassMatrix(sparse=True)
            solver.FinalizeSolver(mbs, settings)
            K = MeshEvaluator(self, numberOfIntegrationPoints=numberOfIntegrationPoints, enforceFullIntegration=enforceFullIntegration,
                              meanDilatation=meanDilatation).TangentStiffness(u0)
        self.massMatrix = M
        self.stiffnessMatrix = K
        return [M, K]

    #%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def ComputeEigenmodes(self, nEigenModes, excludeRigidBodyModes=0, useSparseSolver=True, backend='native', verbose=False):
        """compute nEigenModes smallest eigenvalues and eigenmodes from mass and stiffnessMatrix; store mode vectors in modeBasis, but exclude a number of 'excludeRigidBodyModes' rigid body modes from modeBasis; uses scipy for solution of generalized eigenvalue problem

        Args:
            nEigenModes: prescribe the number of modes to be computed; total computed modes are  (nEigenModes+excludeRigidBodyModes), but only nEigenModes with smallest absolute eigenvalues are considered and stored
            excludeRigidBodyModes: if rigid body modes are expected (in case of free-free modes), then this number specifies the number of eigenmodes to be excluded in the stored basis (usually 6 modes in 3D)
            useSparseSolver: for larger systems, the sparse solver needs to be used, which iteratively solves the problem (ARPACK, from a fixed start vector, so the results repeat); the ties of TieSurfaces need the sparse solver, which adds them as constraints; backend='ngsolve' is always sparse
            backend: the factorization of the sparse eigensolver: 'native' (the sparse LU factorization of scipy), 'pardiso': Intel MKL PARDISO with the ordering of METIS (exudyn.solver.SparseFactorization), in parallel and for large meshes many times faster (0.7 instead of 22 s for 53k coordinates of a Tet10 mesh), which needs MKL installed (pip install mkl), or 'ngsolve': the sparse Cholesky factorization of NGsolve, in parallel and several times faster for large meshes, for any mesh; 'pardiso' and 'ngsolve' are always sparse, the free mesh shifted on the negative axis, as its stiffness matrix is singular; the results agree with 'native' within the accuracy of the eigensolver (1e-8 relative for the free modes of 70000 coordinates, rounding with fixed nodes)
            verbose: print the eigenfrequencies

        Returns:
            eigenmodes are stored internally in FEMmodel as 'modeBasis' and the abs(eigenvalues) of these modes as 'eigenValues', for both solvers and both backends; the sign of each mode is fixed (its first entry of at least half the largest magnitude is positive), so that the modes and the results computed from them do not depend on the solver or the platform, except for the orientation of the modes of a repeated eigenvalue within their space

        Example:
            fem.CreateBlockMesh(size=[1,0.1,0.1], divisions=[40,4,4], elementType='Tet10')
            fem.ComputeMassAndStiffnessMatrices(material=MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3))
            fem.ComputeEigenmodes(nEigenModes=8, excludeRigidBodyModes=6, backend='ngsolve')
        """
        from .linearAlgebra import _CheckBackend
        backend = _CheckBackend(backend, 'FEMmodel.ComputeEigenmodes')
        if backend != 'native':
            useSparseSolver = True
        K = self.GetStiffnessMatrix(sparse=useSparseSolver)
        M = self.GetMassMatrix(sparse=useSparseSolver)
        ties = self._TieRows(np.arange(K.shape[0]), 'FEMmodel.ComputeEigenmodes', useSparseSolver)
        [eigVals, eigVecs] = self._Eigenmodes(K, M, nEigenModes + excludeRigidBodyModes, ties, 'ComputeEigenmodes', backend=backend)
        kept = slice(excludeRigidBodyModes, excludeRigidBodyModes + nEigenModes)
        self.modeBasis = {'matrix':eigVecs[:, kept], 'type':'NormalModes'}
        self.eigenValues = eigVals[kept]
        if verbose:
            exu.Print('eigenfrequencies (Hz) =', self.GetEigenFrequenciesHz())

    #%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
    def ComputeEigenmodesWithBoundaryNodes(self, boundaryNodes, nEigenModes, useSparseSolver=True):
        """compute eigenmodes, using a set of boundary nodes that are all fixed; very similar to ComputeEigenmodes, but with additional definition of (fixed) boundary nodes.

        Args:
            boundaryNodes: a list of boundary node indices, referring to 'Position' type nodes in FEMmodel; all coordinates of these nodes are fixed for the computation of the modes; if empty, the modes of the free mesh
            nEigenModes: prescribe the number of modes to be computed; only nEigenModes with smallest abs(eigenvalues) are considered and stored
            useSparseSolver: for larger systems, the sparse solver needs to be used, which iteratively solves the problem (ARPACK, from a fixed start vector, so the results repeat); the ties of TieSurfaces need the sparse solver

        Returns:
            eigenmodes are stored internally in FEMmodel as 'modeBasis' (zero at the boundary nodes) and the abs(eigenvalues) of these modes as 'eigenValues'
        """
        if len(boundaryNodes) == 0:
            self.ComputeEigenmodes(nEigenModes, useSparseSolver=useSparseSolver)
            return
        K = self.GetStiffnessMatrix(sparse=useSparseSolver)
        M = self.GetMassMatrix(sparse=useSparseSolver)
        DOFb = np.sort(np.array([3*int(node) + i for node in boundaryNodes for i in range(3)]))
        DOFi = np.delete(np.arange(M.shape[0]), DOFb)
        ties = self._TieRows(DOFi, 'FEMmodel.ComputeEigenmodesWithBoundaryNodes', useSparseSolver)
        [eigVals, eigVecs] = self._Eigenmodes(_SubMatrix(K, DOFi, DOFi), _SubMatrix(M, DOFi, DOFi), nEigenModes, ties,
                                              'ComputeEigenmodesWithBoundaryNodes', nodes=DOFi[0::3]//3, shifted=False)
        modeBasis = np.zeros((M.shape[0], nEigenModes))
        modeBasis[DOFi, :] = eigVecs[:, :nEigenModes]
        self.modeBasis = {'matrix':modeBasis, 'type':'NormalModes'}
        self.eigenValues = eigVals[:nEigenModes]

    #%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
    def ComputeHurtyCraigBamptonModes(self,
                                      interfaces,
                                      nEigenModes,
                                      useSparseSolver=True,
                                      computationMode=None,
                                      excludeRigidBodyMotion=None,
                                      RBE3secondMomentOfAreaWeighting=True,
                                      numberOfRigidBodyModes=None,
                                      verbose=False,
                                      interfaceFields=(),
                                      backend='native', frame=None):
        """compute static and eigen modes based on Hurty-Craig-Bampton, for details see the theory part [Section](#sec-theory-cms); for large meshes, backend='pardiso' or 'ngsolve' factorize faster than the default

        Args:
            interfaces: [interface0, interface1, ...] the interfaces, each a set of 'Position' nodes for which a rigid body interface (displacement/rotation and force/torque) is created: a list of node numbers, whose nodes are weighted equally, or a dict with 'nodes' and 'weights', e.g. of GetInterface(nodeList, weights), the weights normalized to the sum 1; a dict may carry its own 'type', a HCBstaticModeSelection RBE2, RBE3, FlexibleIE or PolynomialIE or its name, which replaces computationMode for this interface, to mix rigid and averaging interfaces in one basis; with RBE3 and FlexibleIE, interfaces may share nodes, whose displacements then enter the averages of each of them; the rigid interfaces of RBE2, PolynomialIE and allBoundaryNodes may not (a ValueError names the interfaces and nodes); the nodes of an interface must not lie on a line or at one point, which leaves its rotation undetermined (a ValueError; the first interface of RBE2 and PolynomialIE without its rigid motion may)
            nEigenModes: number of eigen modes in addition to static modes (may be zero for RBE2/RBE3 computationMode); eigen modes are computed for the case where all rigid body motions at boundaries are fixed; only smallest nEigenModes absolute eigenvalues are considered
            useSparseSolver: for more than approx. 500 nodes, it is recommended to use the sparse solver; dense mode not available for RBE3 and for the ties of TieSurfaces, which join the constraints of interfaces of different types (with RBE2, RBE3, FlexibleIE or PolynomialIE)
            computationMode: see class HCBstaticModeSelection for available modes; None (the default) computes RBE2 and warns (FEM.interfacesDefaultRBE2) if an interface has no 'type' of its own - pass the mode to choose it; select RBE2 / RBE3 as standard, which is both efficient and accurate and which uses rigid-body-interfaces (6 independent modes) per boundary; RBE2 keeps the interface nodes rigid in every mode, so that the modes converge with nEigenModes to the body with rigid interfaces, stiffer near them than the mesh (on a coarse mesh by percents), while RBE3 leaves the interfaces free and converges to the mesh - for a free body or interfaces that are not rigid, use RBE3 or the free-free eigenmodes of ComputeEigenmodes; RBE3 and FlexibleIE solve one sparse saddle-point system of the stiffness matrix and the constraint rows of the interfaces, whose factorization serves the static modes and the eigenmodes; the type of the interfaces without a 'type' of their own; with interfaces of different types, the nodes of the RBE2 and PolynomialIE interfaces are prescribed (by their rigid motion and fields in their static modes, fixed in all other modes) and the RBE3 and FlexibleIE interfaces are constraints on the other coordinates, in one sparse saddle-point system
            excludeRigidBodyMotion: deprecated, use frame; True is frame=HCBframe.firstInterface, False is frame=HCBframe.none; None: given by frame
            RBE3secondMomentOfAreaWeighting: if True, the weighting of RBE3 boundaries is done according to second moment of area; if False, the more conventional (but less appropriate) quadratic distance to reference point weighting is used
            numberOfRigidBodyModes: only used in case that no boundary interfaces (node lists) exist, then the rigid body motion can be excluded using this number of rigid body modes (usually 6 in 3D)
            verbose: if True, the steps and their CPU times are printed
            interfaceFields: for computationMode FlexibleIE and PolynomialIE: the polynomial fields of every interface, as fields
                in GetInterface - a list of 'stretch', 'shear', 'warping' and 'bending', or a degree; without them, an interface
                given as a dict of GetInterface brings its own fields
            backend: the factorization of the static modes and of the eigensolver: 'native' (the sparse LU
                factorization of scipy), 'pardiso': Intel MKL PARDISO with the ordering of METIS
                (exudyn.solver.SparseFactorization), in parallel and for large meshes many times faster, which needs
                MKL installed (pip install mkl), or 'ngsolve': the sparse Cholesky factorization of NGsolve, in parallel
                and several times faster for large meshes; for all interface types and for any mesh; the eigenmodes by
                ARPACK with this factorization, so the results agree with 'native' to rounding; 'pardiso' and 'ngsolve'
                are always sparse
            frame: the frame of the modes, the reference frame of the reduced body, a HCBframe or its name: firstInterface
                (the default), the frame attached to the first interface, whose rigid motion
                is left out of the static modes; meanAxis, the same modes without their rigid-body part, mass-orthogonal to
                the rigid-body motions; none, all static modes with the rigid-body motion; not for allBoundaryNodes, whose
                static modes keep the rigid-body motion

        Returns:
            stores computed modes in self.modeBasis and the abs(eigenvalues) of its eigenmodes in self.eigenValues; for FlexibleIE and PolynomialIE
            the interfaces of GetInterface in self.interfaces (for interfaces of different types all of them, each with its 'type' as a name), the static modes of each interface ordered as its rows of
            'projector', the rigid motion and then the fields (without the rigid motion of the first interface for the
            frames firstInterface and meanAxis)

        Example:
            left = fem.GetNodesInPlane([0,0,0], [1,0,0])
            right = fem.GetNodesInPlane([1,0,0], [1,0,0])
            fem.ComputeHurtyCraigBamptonModes(interfaces=[fem.GetInterface(left, fem.GetNodeWeightsFromSurfaceAreas(left)),
                                                          fem.GetInterface(right, fem.GetNodeWeightsFromSurfaceAreas(right))],
                                              nEigenModes=8, computationMode=HCBstaticModeSelection.RBE3)
        """
        from .linearAlgebra import _CheckBackend
        where = 'FEMmodel.ComputeHurtyCraigBamptonModes'
        backend = _CheckBackend(backend, where)
        if backend != 'native':
            useSparseSolver = True
        if excludeRigidBodyMotion is not None:
            DeprecatedArgument('excludeRigidBodyMotion', '1.14.225', 2031, use='frame=HCBframe.firstInterface or HCBframe.none',
                               function='FEMmodel.ComputeHurtyCraigBamptonModes')
        frame = _HCBframeOf(frame, excludeRigidBodyMotion, where)
        excludeRigidBodyMotion = frame != HCBframe.none #the rigid motion of the first interface left out
        [boundaryNodesList, BNWlist] = _InterfaceNodesAndWeights(interfaces, where)
        if computationMode is None: #RBE2, with a warning where an interface takes it without a 'type' of its own
            computationMode = HCBstaticModeSelection.RBE2
            if any(not (isinstance(interface, dict) and 'type' in interface) for interface in interfaces):
                exu.diagnostics.Warn('FEM.interfacesDefaultRBE2', where + ': no computationMode given, using RBE2 (rigid '
                                     'interfaces); pass computationMode=HCBstaticModeSelection.RBE2 or RBE3 to choose '
                                     '(see computationMode)')
        #the type of each interface: its own 'type', else computationMode; one type for all takes the code of that type
        types = _InterfaceTypes(interfaces, computationMode, where)
        mixed = len(set(types)) > 1
        if len(types) and not mixed:
            computationMode = types[0]
        fieldTypes = (HCBstaticModeSelection.FlexibleIE, HCBstaticModeSelection.PolynomialIE)
        constrained = computationMode in (HCBstaticModeSelection.RBE3, HCBstaticModeSelection.FlexibleIE)
        ties = None
        if self.ties: #the constraint rows of the ties join those of the averaging interfaces, as for interfaces of different types
            if not useSparseSolver:
                raise ValueError(where + ': the ties of TieSurfaces need useSparseSolver=True')
            if not all(kind in (HCBstaticModeSelection.RBE2, HCBstaticModeSelection.RBE3, HCBstaticModeSelection.FlexibleIE,
                                HCBstaticModeSelection.PolynomialIE) for kind in types):
                raise ValueError(where + ': the ties of TieSurfaces need interfaces of type RBE2, RBE3, FlexibleIE or PolynomialIE')
            ties = self._TieConstraintMatrix()
            mixed = True
        if not useSparseSolver and (constrained or mixed): #not recommended for more than 2000 nodes (6000 DOF)
            raise ValueError(where + ': RBE3, FlexibleIE and interfaces of different types only available in sparse mode')
        K = self.GetStiffnessMatrix(sparse=useSparseSolver)
        M = self.GetMassMatrix(sparse=useSparseSolver)
        timer = _StepTimer(verbose)

        #a node of two rigid interfaces would follow two rigid motions; the averages of RBE3 can share it
        sharedNodes = _InterfaceSharedNodes(boundaryNodesList, where)
        rigidTypes = (HCBstaticModeSelection.RBE2, HCBstaticModeSelection.PolynomialIE)
        if mixed and any(types[k] in rigidTypes for k in set(sum(sharedNodes.values(), []))):
            raise ValueError(where + ': ' + _SharedNodesText(sharedNodes) + '; a node of an RBE2 or PolynomialIE interface '
                             'follows its rigid motion and may not be in another interface')
        if sharedNodes and not constrained and not mixed:
            raise ValueError(where + ': ' + _SharedNodesText(sharedNodes) + '; with computationMode '
                             + getattr(computationMode, 'name', str(computationMode)) + ' a shared node would have to follow the rigid motions of both; '
                             'use RBE3 or FlexibleIE, or interfaces without common nodes')

        #the interface elements: the fields of each interface, from interfaceFields or from the given dicts of GetInterface
        fieldsGiven = _FieldsGiven(interfaceFields)
        self.interfaces = []
        if mixed: #all interfaces, with their type; fields only for FlexibleIE and PolynomialIE
            if fieldsGiven and not any(kind in fieldTypes for kind in types):
                raise ValueError(where + ': interfaceFields needs an interface of type FlexibleIE or PolynomialIE')
            for (interface, nodes, weights, kind) in zip(interfaces, boundaryNodesList, BNWlist, types):
                if kind in fieldTypes and isinstance(interface, dict) and 'projector' in interface and not fieldsGiven:
                    interface = dict(interface)
                else:
                    interface = self.GetInterface(nodes, weights, interfaceFields if kind in fieldTypes else ())
                interface['type'] = kind.name
                self.interfaces.append(interface)
        elif computationMode in fieldTypes:
            for (interface, nodes, weights) in zip(interfaces, boundaryNodesList, BNWlist):
                if isinstance(interface, dict) and 'projector' in interface and not fieldsGiven:
                    self.interfaces.append(interface)
                else:
                    self.interfaces.append(self.GetInterface(nodes, weights, interfaceFields))
        elif fieldsGiven:
            raise ValueError(where + ': interfaceFields needs computationMode FlexibleIE or PolynomialIE')

        if len(boundaryNodesList) == 0: #the free modes, without the rigid body modes
            nRB = int(excludeRigidBodyMotion)*(6 if numberOfRigidBodyModes is None else numberOfRigidBodyModes)
            [eigVals, eigVecs] = self._Eigenmodes(K, M, nEigenModes, ties, 'ComputeHurtyCraigBamptonModes', backend=backend)
            modes = eigVecs[:, nRB:nEigenModes]
            if frame == HCBframe.meanAxis:
                modes = _WithoutRigidBodyMotion(M, self.GetRigidBodyDirections(), modes)
            self.modeBasis = {'matrix':modes, 'type':'NormalModes'}
            self.eigenValues = eigVals[nRB:nEigenModes]
            return

        if frame == HCBframe.meanAxis and HCBstaticModeSelection.allBoundaryNodes in types:
            raise ValueError(where + ': frame meanAxis needs static modes without the rigid-body motion, which '
                             'allBoundaryNodes keeps; use frame none and constraints of the frame')
        if 'Position' not in self.nodes or len(self.nodes) != 1:
            raise ValueError(where + ': nodes in FEMmodel must be of position type!')
        nodesPos = np.asarray(self.nodes['Position'], dtype=float)
        centers = [] #the weighted mean of the nodes, summed node by node
        for (nodes, weights) in zip(boundaryNodesList, BNWlist):
            center = np.zeros(3)
            for (node, weight) in zip(nodes, weights):
                center += weight*nodesPos[node]
            centers.append(center)
        if verbose:
            exu.Print('calculated boundary midpoints=', centers)

        #the rotation of an interface needs nodes that are not on a line; the rigid first interface without its rigid
        #motion only holds its nodes, which any nodes can
        if computationMode in rigidTypes or constrained or mixed:
            for (k, nodes) in enumerate(boundaryNodesList):
                if not (k == 0 and types[k] in rigidTypes and excludeRigidBodyMotion):
                    _CheckInterfaceRotation(nodesPos[nodes] - centers[k], BNWlist[k], k, where)

        #the boundary coordinates, each node once also if interfaces share it, and the inner coordinates
        boundaryNodeIndex = {}
        for nodes in boundaryNodesList:
            for node in nodes:
                boundaryNodeIndex.setdefault(node, len(boundaryNodeIndex))
        DOFb = np.array([3*node + i for node in boundaryNodeIndex for i in range(3)], dtype=int)
        DOFi = np.delete(np.arange(M.shape[0]), DOFb)

        if mixed:
            [modeBasis, eigVals] = _MixedInterfaceModes(K, M, types, boundaryNodesList, BNWlist, centers, nodesPos, self.interfaces,
                                                        nEigenModes, excludeRigidBodyMotion, RBE3secondMomentOfAreaWeighting, timer, where, ties, backend)
        elif constrained:
            [modeBasis, eigVals] = _ConstrainedInterfaceModes(K, M, DOFb, DOFi, boundaryNodeIndex, boundaryNodesList, BNWlist,
                                                             centers, nodesPos, self.interfaces, nEigenModes, excludeRigidBodyMotion,
                                                             RBE3secondMomentOfAreaWeighting, sharedNodes, timer, where, backend)
        else:
            [modeBasis, eigVals] = _FixedBoundaryModes(K, M, DOFb, DOFi, boundaryNodesList, centers, nodesPos, self.interfaces,
                                                      nEigenModes, computationMode, excludeRigidBodyMotion, timer, where, backend)

        if modeBasis.shape[1] == 0:
            exu.diagnostics.Warn('FEM.noModes', where + ' computed 0 modes, check the interfaces and settings')
        if frame == HCBframe.meanAxis: #the same span with the frame as firstInterface, without the rigid-body part
            modeBasis = _WithoutRigidBodyMotion(M, self.GetRigidBodyDirections(), modeBasis)
        #the frame and the interface nodes: the support of ComputeGeometricStiffeningMatrices
        self.modeBasis = {'matrix':modeBasis, 'type':'HCBmodes', 'frame':frame.name,
                          'interfaceNodes':[np.array(nodes, dtype=int) for nodes in boundaryNodesList]}
        self.eigenValues = eigVals

    #%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
    def ComputeInertiaReliefModes(self, loadVectors, appendToBasis=True):
        """the inertia-relief modes of load vectors: the static deformation of the free body under each load, balanced
        by the inertia of the rigid-body motion it causes, K x = P F with P F = F - M R (R^T M R)^-1 R^T F, R the
        rigid-body directions of GetRigidBodyDirections; the modes fulfill the mean-axis conditions R^T M x = 0 and do
        not depend on a support of the body; e.g. the deformation of a free body by a centrifugal field, by loads at its
        interfaces or at single nodes, for a basis of the mean-axis frame, see [Section](#sec-theory-cms-referenceconditions);
        the ties of TieSurfaces are constraints

        Args:
            loadVectors: the loads, n x k, one load vector of the n coordinates of the mesh per column (or one vector);
                a uniform acceleration such as gravity is balanced by the rigid-body inertia alone and refused
            appendToBasis: if True, the modes are appended to the columns of modeBasis, otherwise (or without a
                modeBasis) they become modeBasis, without eigenvalues; the modes must be independent of the columns of
                modeBasis, otherwise the reduced mass matrix is singular

        Returns:
            :ArrayLike: the modes, n x k, each scaled to the largest displacement 1

        Example:
            fem.ComputeEigenmodes(8, excludeRigidBodyModes=6)
            omega = np.array([0, 0, 1.])            #the centrifugal field of a rotation about z
            loads = -fem.GetMassMatrix() @ np.cross(omega, np.cross(omega, fem.GetNodePositionsAsArray())).flatten()
            fem.ComputeInertiaReliefModes(loads)
        """
        where = 'FEMmodel.ComputeInertiaReliefModes'
        M = self.GetMassMatrix(sparse=True)
        K = self.GetStiffnessMatrix(sparse=True)
        loads = _LoadColumns(loadVectors, K.shape[0], where)
        modes = _InertiaRelief(K, M, self.GetRigidBodyDirections(), loads, self._TieRows(np.arange(K.shape[0]), where),
                               self._NodePositions('ComputeInertiaReliefModes'), where)
        modes = modes/np.max(np.abs(modes), axis=0)
        self._SetOrAppendModes(modes, appendToBasis, 'InertiaReliefModes')
        return modes

    def _SetOrAppendModes(self, modes, appendToBasis, basisType):
        """the modes appended to the columns of modeBasis, or, without appendToBasis or without a modeBasis, the
        modeBasis of the type basisType, without eigenvalues"""
        if appendToBasis and 'matrix' in self.modeBasis:
            self.modeBasis = dict(self.modeBasis, matrix=np.hstack([np.asarray(self.modeBasis['matrix']), modes]))
        else:
            self.modeBasis = {'matrix':modes, 'type':basisType}
            self.eigenValues = np.array([])

    #%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
    def ComputeStaticResponseModes(self, loadVectors, fixedNodes, appendToBasis=True):
        """the static response modes of load vectors: the static deformation of the mesh under each load with fixedNodes
        held in all directions, K x = F; e.g. the centrifugal stretch of a blade or an arm clamped at its root, with the
        loads of GetInertiaLoadVectors, for a basis of Hurty-Craig-Bampton modes with frame='firstInterface', whose first
        interface is clamped; for a free body see ComputeInertiaReliefModes; the ties of TieSurfaces are constraints

        Args:
            loadVectors: the loads, n x k, one load vector of the n coordinates of the mesh per column (or one vector)
            fixedNodes: the mesh nodes held in all directions, a list or an interface of GetInterface; they must hold
                the mesh statically
            appendToBasis: if True, the modes are appended to the columns of modeBasis, otherwise (or without a
                modeBasis) they become modeBasis, without eigenvalues; the modes must be independent of the columns of
                modeBasis, otherwise the reduced mass matrix is singular

        Returns:
            :ArrayLike: the modes, n x k, each scaled to the largest displacement 1

        Example:
            root = fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])
            fem.ComputeHurtyCraigBamptonModes([fem.GetInterface(root)], 6, computationMode=HCBstaticModeSelection.RBE2,
                                              frame='firstInterface')
            fem.ComputeStaticResponseModes(fem.GetInertiaLoadVectors()[:, 2], root) #the stretch of a rotation about z
        """
        where = 'FEMmodel.ComputeStaticResponseModes'
        loads = _LoadColumns(loadVectors, self.NumberOfCoordinates(), where)
        if isinstance(fixedNodes, dict):
            fixedNodes = fixedNodes['nodes']
        modes = self._FixedStaticResponse(loads, fixedNodes, where)
        largest = np.max(np.abs(modes), axis=0)
        if np.any(largest == 0.):
            raise ValueError(where + ': the load vectors ' + str(list(np.nonzero(largest == 0.)[0])) + ' give no deformation')
        modes = modes/largest
        self._SetOrAppendModes(modes, appendToBasis, 'StaticResponseModes')
        return modes

    #%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
    def ComputeFreeInterfaceModes(self, interfaces, nEigenModes, computationMode=HCBstaticModeSelection.RBE3,
                                  useSparseSolver=True, interfaceFields=(), verbose=False):
        """the free-interface modes of Herting and Rubin, for a reduced body in the mean-axis frame: the free-free
        eigenmodes without the six rigid-body modes, and the residual modes of the interfaces - the inertia-relief modes
        (ComputeInertiaReliefModes) of the unit loads of each interface, distributed to its nodes by the weights as the
        loads of a MarkerSuperElementRigid (RBE3) and, for FlexibleIE, of its fields, without their part in the
        eigenmodes; all modes are mass-orthonormal, stiffness-orthogonal and fulfill the mean-axis conditions, so
        that the free-free eigenfrequencies of the reduced body include those of the eigenmodes exactly; the
        interfaces stay free in all modes, which suits interfaces loaded by forces or soft joints, while the
        fixed-interface modes of ComputeHurtyCraigBamptonModes suit interfaces held by stiff joints, see
        [Section](#sec-theory-cms-referenceconditions)

        Args:
            interfaces: the interfaces as in ComputeHurtyCraigBamptonModes, node lists or dicts of GetInterface; may be
                empty, which gives the free-free eigenmodes alone
            nEigenModes: the number of free-free eigenmodes, without the six rigid-body modes
            computationMode: HCBstaticModeSelection.RBE3 (six residual modes per interface) or FlexibleIE (six plus one
                per field); a dict of interfaces may carry its own 'type' of these two
            useSparseSolver: the eigenmodes by the sparse solver (the ties of TieSurfaces need it); the residual modes
                are always solved sparse
            interfaceFields: for FlexibleIE, the fields of every interface, as in ComputeHurtyCraigBamptonModes
            verbose: if True, the number of modes is printed

        Returns:
            stores the modes in self.modeBasis, the eigenmodes first, then the residual modes, of which dependent
            ones are left out; the eigenvalues of the eigenmodes in self.eigenValues; for FlexibleIE the interfaces
            of GetInterface in self.interfaces

        Example:
            left = fem.GetNodesInPlane([0,0,0], [1,0,0])
            right = fem.GetNodesInPlane([1,0,0], [1,0,0])
            fem.ComputeFreeInterfaceModes([fem.GetInterface(left), fem.GetInterface(right)], nEigenModes=8)
        """
        where = 'FEMmodel.ComputeFreeInterfaceModes'
        [boundaryNodesList, BNWlist] = _InterfaceNodesAndWeights(interfaces, where)
        types = _InterfaceTypes(interfaces, computationMode, where)
        averaging = (HCBstaticModeSelection.RBE3, HCBstaticModeSelection.FlexibleIE)
        if not all(kind in averaging for kind in types) or (not len(types) and computationMode not in averaging):
            raise ValueError(where + ': the free interfaces must be of type RBE3 or FlexibleIE, whose loads are '
                             'distributed by the weights; RBE2 and PolynomialIE would make the interfaces rigid')
        fieldsGiven = _FieldsGiven(interfaceFields)
        if fieldsGiven and HCBstaticModeSelection.FlexibleIE not in types:
            raise ValueError(where + ': interfaceFields needs an interface of type FlexibleIE')
        self.interfaces = []
        for (interface, nodes, weights, kind) in zip(interfaces, boundaryNodesList, BNWlist, types):
            if kind == HCBstaticModeSelection.FlexibleIE and isinstance(interface, dict) and 'projector' in interface and not fieldsGiven:
                self.interfaces.append(interface)
            else:
                self.interfaces.append(self.GetInterface(nodes, weights, interfaceFields if kind == HCBstaticModeSelection.FlexibleIE else ()))
        nodesPos = self._NodePositions('ComputeFreeInterfaceModes')
        centers = [weights @ nodesPos[nodes] for (nodes, weights) in zip(boundaryNodesList, BNWlist)]
        for (k, nodes) in enumerate(boundaryNodesList):
            _CheckInterfaceRotation(nodesPos[nodes] - centers[k], BNWlist[k], k, where)
        #the fields only of the FlexibleIE interfaces; the rows of the others are those of RBE3
        fieldInterfaces = [interface if kind == HCBstaticModeSelection.FlexibleIE else {'projector':interface['projector'][0:6]}
                           for (interface, kind) in zip(self.interfaces, types)]

        K = self.GetStiffnessMatrix(sparse=True)
        M = self.GetMassMatrix(sparse=True)
        R = self.GetRigidBodyDirections()
        self.ComputeEigenmodes(nEigenModes, excludeRigidBodyModes=6, useSparseSolver=useSparseSolver)
        eigVals = self.eigenValues
        eigenmodes = _WithoutRigidBodyMotion(M, R, np.asarray(self.modeBasis['matrix']))
        residualModes = np.zeros((K.shape[0], 0))
        if len(boundaryNodesList):
            [C, _, _] = _InterfaceConstraintMatrix(range(len(boundaryNodesList)), boundaryNodesList, BNWlist, centers, nodesPos,
                                                   fieldInterfaces, True, lambda node: 3*node, K.shape[0], where)
            loads = C.T.toarray() #the nodal loads of unit forces, moments and field loads of each interface
            relief = _InertiaRelief(K, M, R, loads, self._TieRows(np.arange(K.shape[0]), where), nodesPos, where)
            residualModes = _WithoutRigidBodyMotion(M, R, _MassOrthonormalResiduals(M, K, eigenmodes, relief))
        if verbose:
            exu.Print(where + ': ' + str(eigenmodes.shape[1]) + ' free-free eigenmodes and ' + str(residualModes.shape[1])
                      + ' residual modes of the interfaces')
        self.modeBasis = {'matrix':np.hstack([eigenmodes, residualModes]), 'type':'FreeInterfaceModes'}
        self.eigenValues = eigVals

    #%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
    def CheckMeanAxisConditions(self, modes=None):
        """how far modes are from the mean-axis frame, whose linearized (Tisserand, Buckens) conditions R^T M x = 0
        hold for each mode x, R the rigid-body directions of GetRigidBodyDirections: the largest cosine, in the inner
        product of the mass matrix, between a mode and the space of the rigid-body motions; 0 for the modes of
        ComputeFreeInterfaceModes and ComputeInertiaReliefModes, the free-free eigenmodes and the Hurty-Craig-Bampton
        modes in the mean-axis frame, larger for a frame attached to an interface, up to 1 for a rigid-body motion

        Args:
            modes: the modes, n x m; None: those of modeBasis

        Returns:
            :float: the largest cosine, between 0 and 1, of round-off size if the mean-axis conditions hold
        """
        modes = self._ModeBasisMatrix('CheckMeanAxisConditions') if modes is None else np.asarray(modes, dtype=float)
        if modes.ndim == 1:
            modes = modes[:, None]
        M = self.GetMassMatrix(sparse=True)
        R = self.GetRigidBodyDirections()
        Q = R @ np.linalg.inv(np.linalg.cholesky(R.T @ (M @ R))).T #mass-orthonormal rigid-body directions
        MX = M @ modes
        norms = np.sqrt(np.maximum(np.einsum('ij,ij->j', modes, MX), 0.))
        if modes.shape[1] == 0 or np.max(norms) == 0:
            return 0.
        cosines = np.linalg.norm(Q.T @ MX, axis=0)/np.where(norms > 0, norms, 1.)
        return float(np.max(cosines))

    def GetEigenFrequenciesHz(self):
        """return list of eigenvalues in Hz of previously computed eigenmodes
        """
        return np.sqrt(self.eigenValues)/(2.*np.pi)

    #%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
    def GetRigidBodyDirections(self, center=None):
        """the coordinate vectors of the six unit rigid-body motions of the mesh: the translations along x, y, z and the
        small rotations about x, y, z through center, the directions of ComputeModalMasses

        Args:
            center: the point of the rotations; None: the center of mass of the mass matrix

        Returns:
            :ArrayLike: the directions, n x 6, n the number of coordinates
        """
        positions = self.GetNodePositionsAsArray()
        translations = np.kron(np.ones((len(positions), 1)), np.eye(3))
        if center is None:
            M = self.GetMassMatrix(sparse=True)
            masses = translations.T @ (M @ translations)
            center = np.linalg.solve(masses, translations.T @ (M @ positions.flatten()))
        relative = positions - np.asarray(center, dtype=float)
        rotations = np.column_stack([np.cross(np.eye(3)[k], relative).flatten() for k in range(3)])
        return np.column_stack([translations, rotations])

    def ComputeModalMasses(self, directions=None):
        """the participation factors and effective masses of the modes of modeBasis with the mass matrix of the mesh,
        by exudyn.analysis.modal.ComputeModalMasses; e.g. the share of the mass that the modes of a clamped body move

        Args:
            directions: the coordinate vectors of unit motions, n x d; None: the rigid-body directions of
                GetRigidBodyDirections, translations along x, y, z and rotations about x, y, z through the center of mass

        Returns:
            :dict: as exudyn.analysis.modal.ComputeModalMasses: 'generalizedMasses', 'participationFactors',
                'effectiveMasses', 'referenceMasses', 'effectiveMassRatios' (cumulative over the modes)
        """
        from exudyn.analysis.modal import ComputeModalMasses
        return ComputeModalMasses(self.GetMassMatrix(sparse=True), self._ModeBasisMatrix('ComputeModalMasses'),
                                  self.GetRigidBodyDirections() if directions is None else directions)

    def CheckMassOrthogonality(self, tolerance=1e-8):
        """the largest off-diagonal entry of the modal mass matrix of modeBasis, normalized; eigenmodes are orthogonal,
        Hurty-Craig-Bampton modes are not (their static modes couple); by exudyn.analysis.modal.CheckMassOrthogonality

        Args:
            tolerance: the largest normalized off-diagonal entry for which the modes count as orthogonal

        Returns:
            :dict: 'maxOffDiagonal', 'pair' (i, j) of it, 'orthogonal' (maxOffDiagonal <= tolerance)
        """
        from exudyn.analysis.modal import CheckMassOrthogonality
        return CheckMassOrthogonality(self.GetMassMatrix(sparse=True), self._ModeBasisMatrix('CheckMassOrthogonality'), tolerance)

    def ComputeMAC(self, modes=None):
        """the modal assurance criterion of the modes of modeBasis against other modes of the mesh, weighted with the
        mass matrix, by exudyn.analysis.modal.ComputeMAC; e.g. to compare the modes of two meshes, solvers or settings

        Args:
            modes: the other modes, n x m; None: the auto-MAC of modeBasis

        Returns:
            :ArrayLike: the MAC values, one row per mode of modeBasis, one column per mode of modes
        """
        from exudyn.analysis.modal import ComputeMAC
        return ComputeMAC(self._ModeBasisMatrix('ComputeMAC'), modes, massMatrix=self.GetMassMatrix(sparse=True))

    def ComputeFreeFreeDampingRatios(self, measuredFrequenciesHz, measuredDampingRatios, measuredNodes=None,
                                     measuredModes=None, minimumMAC=0.5, frequencyTolerance=0.2, accuracyTolerance=0.05,
                                     verbose=False):
        """the damping ratios of the reduced body of modeBasis from damping ratios measured on the free body, e.g. hung
        on strings, for dampingRatios of mbs.CreateFFRFReducedOrderObject (dampingModes='freeFree'): the measured
        modes are paired with the flexible free-free modes of the reduced body, the six rigid-body motions of its frame
        with modeBasis, which has no rigid-body motion (Hurty-Craig-Bampton modes with the frame at the first interface,
        whose reduced matrices alone are those of the body held there, or in the mean-axis frame, free-interface modes,
        or free-free eigenmodes without the rigid ones); paired by the frequency or, with measured mode shapes, by the MAC (exudyn.analysis.modal.PairModes);
        a free-free mode without a measured one gets None, the Rayleigh damping; the free-free modes are accurate up to
        about the highest eigenfrequency of the eigenmodes of the basis, the fixed-interface modes of Hurty-Craig-Bampton
        modes; for a basis without eigenmodes (only static modes) the range is estimated from the residuals of the
        free-free modes in the full matrices, up to the last of the lowest modes whose estimated frequency error is at
        most accuracyTolerance; a paired measured mode above the range gives a warning

        Args:
            measuredFrequenciesHz: the measured eigenfrequencies in Hz, k values, without the rigid-body modes, in any order
            measuredDampingRatios: the measured damping ratios, k values
            measuredNodes: the mesh nodes of measuredModes, s node numbers
            measuredModes: the measured mode shapes, array 3 s x k, one mode per column: the displacements x, y, z of the
                nodes of measuredNodes in the coordinates of the mesh, nan for a direction that is not measured; None:
                paired by the frequency
            minimumMAC: with measuredModes, a measured mode whose largest MAC to the remaining modes is below this value
                stays unpaired
            frequencyTolerance: without measuredModes, a measured mode whose relative frequency deviation to every
                remaining mode is above this value stays unpaired
            accuracyTolerance: for a basis without eigenmodes, the largest relative frequency error, estimated from the
                residuals, of a free-free mode within the accurate range; the default 0.05 is about the uncertainty of
                measured damping ratios, which the decay of a mode inherits with its frequency error
            verbose: if True, the table of the computed and measured frequencies is printed

        Returns:
            :dict: 'dampingRatios' [m], one per free-free mode, m the number of modes of modeBasis, None where no
                measured mode is paired; 'eigenFrequenciesHz' [m], the free-free eigenfrequencies of the reduced body;
                'order' [k], the free-free mode per measured mode, -1 if unpaired; 'MAC' [k] (nan without measuredModes)
                and 'frequencyDeviations' [k], f_computed/f_measured - 1, of the pairs; 'residuals' [m], the relative
                residual r of each free-free mode x with omega in the full matrices, |K x - omega^2 M x| / |K x| in the
                energy norm, r^2/2 estimates the relative error of its frequency; 'accurateFrequencyHz', the highest
                eigenfrequency of the eigenmodes of the basis, or without eigenmodes the estimate from the residuals;
                'beyondAccurateRange' [k], True for a measured mode above it

        Example:
            fem.ComputeHurtyCraigBamptonModes(interfaces, nEigenModes=12, computationMode=HCBstaticModeSelection.RBE3)
            damping = fem.ComputeFreeFreeDampingRatios([412., 1130., 1610.], [0.004, 0.006, 0.009], verbose=True)
            mbs.CreateFFRFReducedOrderObject('body', fem, dampingRatios=damping['dampingRatios'], stiffnessProportionalDamping=2e-6)
        """
        from exudyn.analysis.modal import PairModes
        where = 'FEMmodel.ComputeFreeFreeDampingRatios'
        Psi = self._ModeBasisMatrix('ComputeFreeFreeDampingRatios')
        measuredHz = np.asarray(measuredFrequenciesHz, dtype=float).ravel()
        measuredZeta = np.asarray(measuredDampingRatios, dtype=float).ravel()
        if len(measuredZeta) != len(measuredHz):
            raise ValueError(where + ': measuredDampingRatios needs one value per measured frequency (' + str(len(measuredHz)) + ')')
        if (measuredModes is None) != (measuredNodes is None):
            raise ValueError(where + ': measuredModes and measuredNodes must be given both or none of them')
        M = self.GetMassMatrix(sparse=True)
        K = self.GetStiffnessMatrix(sparse=True)
        R = self.GetRigidBodyDirections()
        MPsi = M @ Psi
        [omegas, modes, _, _] = _FreeFreeModes(R.T @ (M @ R), R.T @ MPsi, Psi.T @ MPsi, Psi.T @ (K @ Psi))
        computedHz = omegas/(2*np.pi)
        residuals = _FreeFreeResiduals(M, K, self._TieConstraintMatrix(), np.column_stack([R, Psi]) @ modes, omegas)
        estimatedErrors = residuals**2/2
        shapes = None
        if measuredModes is not None: #the free-free modes at the coordinates of the measured nodes
            rows = (3*np.asarray(measuredNodes, dtype=int)[:, None] + np.arange(3)).ravel()
            shapes = np.column_stack([R[rows], Psi[rows]]) @ modes
        pairs = PairModes(computedHz, measuredHz, shapes, measuredModes, minimumMAC, frequencyTolerance)
        order = pairs['order']
        ratios = [None]*len(computedHz)
        for (i, j) in enumerate(order):
            if j >= 0:
                ratios[j] = float(measuredZeta[i])
        eigenValues = np.abs(np.asarray(getattr(self, 'eigenValues', []), dtype=float))
        accurateHz = float(np.sqrt(np.max(eigenValues, initial=0.))/(2*np.pi))
        rangeText = 'the highest eigenfrequency of the eigenmodes of the basis'
        if accurateHz == 0: #only static modes: the lowest modes up to an estimated frequency error of accuracyTolerance
            accurate = np.cumprod(estimatedErrors <= accuracyTolerance) > 0
            accurateHz = float(computedHz[np.sum(accurate) - 1]) if np.any(accurate) else 0.
            rangeText = ('estimated from the residuals of the free-free modes in the full matrices within an error of '
                         + str(100*accuracyTolerance) + ' percent, as the basis has no eigenmodes')
        beyond = measuredHz > accurateHz
        if verbose:
            exu.Print(where + ': free-free modes accurate up to about ' + str(round(accurateHz, 3)) + ' Hz (' + rangeText + ')')
            exu.Print('  measured: f / Hz, zeta | free-free mode: f / Hz, deviation, MAC, estimated frequency error')
            for i in range(len(measuredHz)):
                text = '  ' + str(i) + ': ' + str(round(measuredHz[i], 3)) + ', ' + str(measuredZeta[i]) + ' | '
                if order[i] < 0:
                    text += 'unpaired'
                else:
                    text += (str(order[i]) + ': ' + str(round(computedHz[order[i]], 3)) + ', '
                             + str(round(100*pairs['frequencyDeviations'][i], 2)) + '%, ' + str(round(pairs['MAC'][i], 4))
                             + ', ' + str(round(100*estimatedErrors[order[i]], 2)) + '%')
                exu.Print(text + (', beyond the accurate range' if beyond[i] else ''))
        warned = [i for i in range(len(measuredHz)) if beyond[i] and order[i] >= 0]
        if len(warned):
            exu.diagnostics.Warn('FEM.measuredModesBeyondAccurateRange', where + ': the measured modes ' + str(warned) + ' lie above '
                                 + str(round(accurateHz, 3)) + ' Hz, the accurate range of the free-free modes; more eigenmodes extend it')
        return {'dampingRatios': ratios, 'eigenFrequenciesHz': computedHz, 'order': order, 'MAC': pairs['MAC'],
                'frequencyDeviations': pairs['frequencyDeviations'], 'residuals': residuals, 'accurateFrequencyHz': accurateHz,
                'beyondAccurateRange': beyond}

    def CheckStaticResponse(self, forces, fixedNodes, useSparseSolver=True):
        """the static displacements of the mesh under nodal forces with fixedNodes held, by the full stiffness matrix
        and in the span of modeBasis (its combinations that hold the fixed nodes, as the reduced body held by a joint):
        how well the modes represent a static load case, e.g. loads on an interface whose static modes are in the basis

        Args:
            forces: the nodal forces, n values (the coordinates, x, y, z per node)
            fixedNodes: the mesh nodes held in all directions; they must hold the mesh statically
            useSparseSolver: True: the sparse factorization; False: dense; the ties of TieSurfaces need the sparse one

        Returns:
            :dict: 'full' and 'reduced', the displacements (n values, zero at the fixed nodes), and 'relativeError',
                the norm of their difference over the norm of 'full'
        """
        where = 'FEMmodel.CheckStaticResponse'
        Phi = self._ModeBasisMatrix('CheckStaticResponse')
        n = Phi.shape[0]
        forces = np.asarray(forces, dtype=float).flatten()
        if len(forces) != n:
            raise ValueError(where + ': forces need ' + str(n) + ' values, one per coordinate, but has ' + str(len(forces)))
        if len(fixedNodes) == 0:
            raise ValueError(where + ': fixedNodes must hold the mesh')
        DOFb = np.array([3*int(node) + i for node in fixedNodes for i in range(3)], dtype=int)
        K = self.GetStiffnessMatrix(sparse=useSparseSolver)
        if useSparseSolver:
            full = self._FixedStaticResponse(forces, fixedNodes, where)
        else:
            self._TieRows(np.arange(n), where, useSparseSolver) #raises for ties, which need the sparse solver
            DOFi = np.delete(np.arange(n), DOFb)
            full = np.zeros(n)
            full[DOFi] = np.linalg.solve(_SubMatrix(K, DOFi, DOFi), forces[DOFi])
        #the combinations of the modes that are zero at the fixed coordinates: the null space of their rows
        from scipy.linalg import null_space
        held = Phi @ null_space(Phi[DOFb, :], rcond=1e-10) if len(DOFb) else Phi
        KPhi = np.asarray(K @ held)
        reduced = held @ np.linalg.solve(held.T @ KPhi, held.T @ forces)
        norm = cMath.norm(full)
        return {'full': full, 'reduced': reduced,
                'relativeError': cMath.norm(reduced - full)/norm if norm > 0 else cMath.norm(reduced)}

    def _FixedStaticResponse(self, loads, fixedNodes, where):
        """the static displacements of the mesh under the loads (a vector or n x k) with fixedNodes held in all
        directions, by the sparse factorization; the ties of TieSurfaces are constraints"""
        from .linearAlgebra import _Factorize, _SaddlePointSolve
        loads = np.asarray(loads, dtype=float)
        n = self.NumberOfCoordinates()
        if len(fixedNodes) == 0:
            raise ValueError(where + ': fixedNodes must hold the mesh')
        DOFb = np.array([3*int(node) + i for node in fixedNodes for i in range(3)], dtype=int)
        DOFi = np.delete(np.arange(n), DOFb)
        Kii = _SubMatrix(self.GetStiffnessMatrix(sparse=True), DOFi, DOFi)
        full = np.zeros(loads.shape)
        ties = self._TieRows(DOFi, where)
        if ties is not None:
            solve = _SaddlePointSolve(Kii, np.max(np.abs(Kii.diagonal()))*ties,
                                      _ComponentAnchors(Kii, self._NodePositions(where.split('.')[-1])[DOFi[0::3]//3]))
            zeros = np.zeros((ties.shape[0],) + loads.shape[1:])
            full[DOFi] = solve(np.concatenate((loads[DOFi], zeros)))[:len(DOFi)]
        else:
            full[DOFi] = _Factorize(Kii, symmetric=True)(loads[DOFi])
        return full

    def _Eigenmodes(self, K, M, k, ties, where, nodes=None, shifted=True, backend='native'):
        """the k smallest eigenvalues and the eigenvectors of K and M, with the constraint rows ties of TieSurfaces (or
        None) by _TiedEigenmodes, whose anchors need the positions of the nodes (the rows of the node positions, None:
        all); shifted: K is singular by the rigid body motions"""
        from .linearAlgebra import _SmallestEigenvalues
        if ties is None:
            return _SmallestEigenvalues(K, M, k, backend=backend)
        positions = self._NodePositions(where)
        return _TiedEigenmodes(K, M, ties, positions if nodes is None else positions[nodes], k, shifted=shifted, backend=backend)

    def _TieRows(self, columns, where, useSparseSolver=True):
        """the constraint rows of the ties of TieSurfaces on the coordinates columns (the others fixed), without the rows
        that are zero on them; None if the mesh has no ties"""
        if not self.ties:
            return None
        if not useSparseSolver:
            raise ValueError(where + ': the ties of TieSurfaces need useSparseSolver=True')
        return _TieRowsOn(self._TieConstraintMatrix(), columns)[0]

    def _ModeBasisMatrix(self, functionName):
        """the matrix of modeBasis, with the message of functionName if there is none"""
        if 'matrix' not in self.modeBasis:
            raise ValueError('FEMmodel.' + functionName + ': no modes; compute them first, e.g. with ComputeEigenmodes(...)')
        return np.asarray(self.modeBasis['matrix'])

    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def ComputePostProcessingModes(self, material=None,
                                   outputVariableType=exu.OutputVariableType.StressLocal,
                                   numberOfThreads=0,
                                   backend='native'):
        """compute the stress or strain modes of the modes of modeBasis, for the stresses and strains of ObjectFFRFreducedOrder:
        the linearized strains or stresses at the mesh nodes, each averaged over the elements of the node, also of
        several element types, of one material at a node of several, the first of them in metaData['materials'] (as
        ObjectSolidFEM), with the element formulas of ObjectSolidFEM and ObjectSolidElement in C++
        (exudyn.cFEM.MeshNodalOutputs, the default rule of each type): constant in a Tet4, from the quadratic
        shape functions at the ten nodes of a Tet10, the field fitted to the integration points of the other types

        Args:
            material: the material of the stresses: a MaterialSolidBasic item or its dict, or a (deprecated) KirchhoffMaterial; a dict
                {elementSet: material} with the names or indices of the element sets, which cover all elements; None: the
                materials stored with SetMaterial (or ComputeMassAndStiffnessMatrices), per element set; not needed for strains
            outputVariableType: exudyn.OutputVariableType.StressLocal or exudyn.OutputVariableType.StrainLocal
            numberOfThreads: the threads over the modes, 0 (or -1) for all cores; not used by backend='ngsolve'
            backend: 'native' or 'ngsolve': the strains or stresses of each mode set into the nodal (H1) space of the
                finite element space of ImportMeshFromNGsolve by NGsolve, at a node of several materials averaged over
                the elements of all of them, which needs a mesh imported by
                ImportMeshFromNGsolve and not changed since; material may then also be a dict {name: material} with
                the names of the materials of the NGsolve mesh

        Returns:
            the modes are stored in postProcessingModes, a dictionary with 'matrix' (the rows the mesh nodes, the six
            Voigt components xx, yy, zz, yz, xz, xy of mode j in the columns 6j to 6j+5) and 'outputVariableType'
        """
        from .linearAlgebra import _CheckBackend
        from .nonlinear import _SolidMaterialOf, _IsMaterialPerSet, _MaterialsOfElements
        where = 'FEMmodel.ComputePostProcessingModes'
        if str(outputVariableType) not in ('OutputVariableType.StressLocal', 'OutputVariableType.StrainLocal'):
            raise ValueError(where + ': outputVariableType must be StressLocal or StrainLocal')
        outputVariableType = getattr(exu.OutputVariableType, str(outputVariableType).replace('OutputVariableType.', ''))
        if 'matrix' not in self.modeBasis:
            raise ValueError(where + ': modeBasis needs to be computed in FEMmodel prior to calling ComputePostProcessingModes; use e.g. ComputeEigenmodes(...)')
        _CheckBackend(backend, where)
        byType = self.GetSolidElementsByType()
        if len(byType) == 0:
            raise ValueError(where + ': the mesh has no solid elements')
        elementMaterials = None
        if isinstance(material, int) and material == 0: #the earlier value for no material
            material = None
        if backend == 'ngsolve':
            fes = self._NGsolveSpace(where)
            if material is None and len(self.metaData.get('materials', [])) != 0: #the stored materials, per material of the NGsolve mesh
                names = list(dict.fromkeys(fes.mesh.GetMaterials()))
                material = self.GetMaterial(names[0]) if len(names) == 1 else {name: self.GetMaterial(name) for name in names}
            self._NGsolvePostProcessingModes(fes, material, outputVariableType, False, where)
            return
        if material is None:
            stored = self.metaData.get('materials', [])
            if len(stored) == 0:
                if outputVariableType == exu.OutputVariableType.StressLocal:
                    raise ValueError(where + ': the stresses need a material, given or stored (SetMaterial)')
            elif len(stored) == 1 and stored[0]['elementSet'] == '':
                material = stored[0]['material']
            else: #a material per element set; the elements of no set have none
                (entries, elementMaterials) = self._ElementMaterials(where)
                material = [entry['material'] for entry in entries]
        elif _IsMaterialPerSet(material): #{elementSet: material}
            nElements = sum(len(numbers) for (numbers, elements) in byType.values())
            (material, elementMaterials) = _MaterialsOfElements(self, material, nElements, where)
            if np.any(elementMaterials < 0):
                raise ValueError(where + ': ' + str(int(np.sum(elementMaterials < 0))) + ' elements are in none of the element '
                                 'sets of material; give a material for each element set, or material=None for the stored materials')
        else:
            material = _SolidMaterialOf(material, where)
        nodes = self.GetNodePositionsAsArray()
        counts = {elementType: np.bincount(elements.ravel(), minlength=len(nodes)) for (elementType, (numbers, elements)) in byType.items()}
        count = sum(counts.values())
        if elementMaterials is not None and len(byType) > 1:
            #the weights of the types: their elements of the material of the node, the first of the materials of its
            #elements, whose elements alone give its values as the stresses jump between materials
            nodeMaterial = np.full(len(nodes), len(material))
            for (numbers, elements) in byType.values():
                np.minimum.at(nodeMaterial, elements.ravel(), np.repeat(elementMaterials[numbers], elements.shape[1]))
            for (elementType, (numbers, elements)) in byType.items():
                same = elementMaterials[numbers][:, None] == nodeMaterial[elements]
                counts[elementType] = np.bincount(elements[same], minlength=len(nodes))
            count = sum(counts.values())
        if np.any(count == 0):
            exu.diagnostics.Warn('FEM.nodesWithoutElements', where + ': ' + str(int(np.sum(count == 0)))
                                 + ' nodes are not connected to elements; their stresses and strains are zero')
        from exudyn.cFEM import MeshNodalOutputs
        matrix = 0.
        for (elementType, (numbers, elements)) in byType.items(): #the averages of the types, weighted by their elements at each node
            if elementType in ('Tet4', 'Tet10'):
                elements = _PositivelyOrientedTets(nodes, elements)
            values = MeshNodalOutputs(nodes, elements, self.modeBasis['matrix'], material, outputVariableType,
                                           None if elementMaterials is None else elementMaterials[numbers],
                                           max(int(numberOfThreads), 0))
            if len(byType) == 1:
                matrix = values
                break
            matrix = matrix + (counts[elementType]/np.maximum(count, 1))[:, None]*values
        self.postProcessingModes = {'matrix': matrix, 'outputVariableType': outputVariableType}

    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def GetCircumferentialHarmonics(self, displacements, rotationAxis=2, maxHarmonic=3):
        """the circumferential harmonic n and the turning sense s of modes of a mesh of revolution about a global axis:
        the dominant k of the radial, tangential and axial displacements ~ exp(i k theta) on the rings of nodes about
        the axis, n = |k|; for the time factor exp(i omega t) the wave turns positively about the axis (s = 1) for k < 0;
        a mode at the frequency f in a frame turning with the speed Omega has |f + s n Omega/(2 pi)| in the fixed frame

        Args:
            displacements: the modes, the columns of a matrix of 3 rows per node, complex (e.g. the eigenvectors of the
                first-order system) or real
            rotationAxis: the axis of rotation, 0, 1 or 2 for x, y, z, through the origin of the mesh
            maxHarmonic: the largest harmonic distinguished, at most half the number of nodes of the largest ring
                minus one; harmonics above it are taken for lower ones

        Returns:
            (n, s): two integer arrays, one entry per mode; s = 0 for n = 0
        """
        from exudyn.analysis.rotordynamics import _CircumferentialHarmonics
        return _CircumferentialHarmonics(self.GetNodePositionsAsArray(), displacements, rotationAxis, maxHarmonic,
                                         'FEMmodel.GetCircumferentialHarmonics')

    #%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def ComputeCampbellDiagram(self, terminalFrequency, nEigenfrequencies=10, frequencySteps=25,
                               rotationAxis=2, plotDiagram=False, verbose=False,
                               useCorotationalFrame=False, useSparseSolver=False, trackModes=False,
                               reduced=False, geometricStiffening=False, parametricStiffening=False):
        """the Campbell diagram of the free mesh rotating about a global axis: its eigenfrequencies over the speed
        Omega, from the linear equations of the frame turning with it, M q'' + 2 Omega X M q' + (K - Omega^2 M_perp) q = 0,
        with X M of GetGyroscopicMatrix and the spin softening M_perp, the mass matrix of the displacements normal to the
        axis, by exudyn.analysis.ComputeCampbellDiagramFromMatrices; the zero frequencies of the rigid body motions are
        left out; with reduced=True the same equations projected on modeBasis, q = Psi zeta, the free reduced body of
        CreateFFRFReducedOrderObject with its frame turning with the speed; with geometricStiffening=True the reduced
        body gets the stress stiffening of the centrifugal prestress, Omega^2 Kbar of the products omega_i omega_j of
        ComputeGeometricStiffeningMatrices about the axis, as the object with geometricStiffnessMatrices; with
        parametricStiffening=True the stiffness Kbar_0 + p Kbar_1 + ... + p^d Kbar_d, p = (Omega/Omega_ref)^2, of the
        large prestress of ComputeParametricStiffeningMatrices; the mesh itself has no stress stiffening here: its prestressed tangent at
        a speed comes from ComputeMassAndStiffnessMatrices(prestressState=...)

        Args:
            terminalFrequency: the largest speed in Hz
            nEigenfrequencies: the number of eigenfrequencies per speed, the lowest ones (one per pair +-i omega)
            frequencySteps: the number of steps of the speed, frequencySteps+1 speeds from 0 to terminalFrequency
            rotationAxis: the axis of rotation, 0, 1 or 2 for x, y, z, through the origin of the mesh
            plotDiagram: if True, the diagram is plotted with the speed line
            verbose: if True, the speeds are printed; if 2, also the eigenfrequencies
            useCorotationalFrame: if False, the frequencies of the fixed frame, for a mesh of revolution about the axis:
                each mode of the turning frame, of the circumferential harmonic n and the turning sense s of
                GetCircumferentialHarmonics, at |f + s n Omega/(2 pi)|, so that the free translations normal to the axis
                are zero; if True, the frequencies of the turning frame, for any mesh, the free translations normal to
                the axis at the speed
            useSparseSolver: if True, the sparse eigenvalue solver (ARPACK, shift-invert, from a fixed start vector) for
                large meshes; if False, dense, for up to about 1000 coordinates
            trackModes: if True, the columns follow the modes over the speed (by MAC), else sorted by frequency
            reduced: if True, the reduced body of modeBasis, a dense eigenproblem of 2m per speed (useSparseSolver is
                not used); the modes of the mesh Psi zeta decide the harmonics and the tracking; with frame='none' of
                the Hurty-Craig-Bampton modes the rigid motions are in the basis
            geometricStiffening: if True, with reduced=True, the geometric stiffening matrices of the load case
                'omegaSquared' of fem.geometricStiffening, computed for modeBasis; the basis should contain the
                centrifugal deformation about the axis (ComputeInertiaReliefModes)
            parametricStiffening: if True, with reduced=True, the reduced stiffness fitted over the speed,
                fem.parametricStiffening of ComputeParametricStiffeningMatrices about the same axis, computed for
                modeBasis; not together with geometricStiffening

        Returns:
            [listFrequencies, campbellFrequencies]: the speeds in Hz, and per speed the list of the eigenfrequencies in
            Hz; for the whirl, damping and tracking information use exudyn.analysis.ComputeCampbellDiagramFromMatrices
        """
        from scipy import sparse as scipySparse
        from exudyn.analysis.rotordynamics import _MatrixModes, _CampbellDiagram, _FixedFrameModes
        if self.ties:
            raise ValueError('FEMmodel.ComputeCampbellDiagram: the mesh has ties of TieSurfaces, which the matrices do not contain')
        if rotationAxis not in (0, 1, 2):
            raise ValueError('FEMmodel.ComputeCampbellDiagram: rotationAxis must be 0, 1 or 2')
        if geometricStiffening and not reduced:
            raise ValueError('FEMmodel.ComputeCampbellDiagram: geometricStiffening=True needs reduced=True; the prestressed '
                             'mesh at a speed comes from ComputeMassAndStiffnessMatrices(prestressState=...)')
        if parametricStiffening and (not reduced or geometricStiffening):
            raise ValueError('FEMmodel.ComputeCampbellDiagram: parametricStiffening=True needs reduced=True and replaces '
                             'geometricStiffening')
        if reduced and 'matrix' not in self.modeBasis:
            raise ValueError('FEMmodel.ComputeCampbellDiagram: reduced=True needs a modeBasis; compute the modes first')
        if self.NumberOfCoordinates() > 1000 and not useSparseSolver and not reduced:
            exu.diagnostics.Warn('FEM.denseSolverForLargeSystem', 'ComputeCampbellDiagram(...): system has more than 1000 coordinates, set useSparseSolver=True')
            if self.NumberOfCoordinates() > 5000:
                raise ValueError('ComputeCampbellDiagram(...): system has more than 5000 coordinates, MUST set useSparseSolver=True')
        speedsHz = np.linspace(0, terminalFrequency, frequencySteps + 1)
        M = scipySparse.csr_matrix(self.GetMassMatrix(sparse=True))
        normal = np.ones(3)
        normal[rotationAxis] = 0
        Mperp = scipySparse.kron(scipySparse.eye(self.NumberOfNodes()), scipySparse.diags(normal), format='csr') @ M
        (K, G) = (self.GetStiffnessMatrix(sparse=True), 2*self.GetGyroscopicMatrix(rotationAxis=rotationAxis))
        #the fixed frame: more modes of the turning frame, as the mapped free translations are left out and the order changes
        nModes = nEigenfrequencies if useCorotationalFrame else nEigenfrequencies + 8
        if reduced:
            Psi = np.asarray(self.modeBasis['matrix'], dtype=float)
            def Project(A):
                return Psi.T @ np.asarray(A @ Psi)
            (Mr, Kr, Gr, K2) = (Project(M), Project(K), Project(G), -Project(Mperp))
            if geometricStiffening:
                m = Psi.shape[1]
                Kbar = _GeometricStiffnessMatrices(self.geometricStiffening, m, 'FEMmodel.ComputeCampbellDiagram')
                K2 = K2 + Kbar[rotationAxis*m:(rotationAxis + 1)*m] #the block of omega_axis^2
            higher = []
            if parametricStiffening:
                fitted = self.parametricStiffening
                _CheckParametricStiffening(fitted, Psi.shape[1], 'FEMmodel.ComputeCampbellDiagram', rotationAxis)
                (matrices, referenceSpeed) = (np.asarray(fitted['matrices'], dtype=float), float(fitted['referenceSpeed']))
                (Kr, K2) = (matrices[0], K2 + matrices[1]/referenceSpeed**2) #the polynomial in p as one in Omega^2
                higher = [matrices[k]/referenceSpeed**(2*k) for k in range(2, len(matrices))]
            #the zeros of the rigid motions in the basis at the scale of the mesh, whose round-off Kr carries
            nodal = np.sqrt(np.max(np.abs(K.diagonal()))/np.max(np.abs(M.diagonal())))
            ReducedModes = _MatrixModes(Mr, Kr, Gr, nModes, speedSquaredStiffnessMatrix=K2, useSparseSolver=False,
                                        nodalFrequency=nodal, speedPowerStiffnessMatrices=higher)
            def RotatingModes(speed): #the modes of the mesh, for the harmonics and the tracking
                (values, vectors) = ReducedModes(speed)
                return (values, Psi @ vectors)
        else:
            RotatingModes = _MatrixModes(M, K, G, nModes, speedSquaredStiffnessMatrix=-Mperp, useSparseSolver=useSparseSolver)
        Modes = RotatingModes
        if not useCorotationalFrame:
            self.GetCircumferentialHarmonics(np.zeros(self.NumberOfCoordinates()), rotationAxis) #a mesh of revolution
            Modes = _FixedFrameModes(RotatingModes, lambda vectors: self.GetCircumferentialHarmonics(vectors, rotationAxis),
                                     nEigenfrequencies)
        diagram = _CampbellDiagram(2*np.pi*speedsHz, Modes, nEigenfrequencies, trackModes, None)
        listFrequencies = list(speedsHz)
        campbellFrequencies = [list(row) for row in diagram['frequenciesHz']]
        if verbose:
            for (speed, row) in zip(listFrequencies, campbellFrequencies):
                exu.Print('Campbell diagram at', round(speed, 3), '/', terminalFrequency, 'Hz' +
                          (': frequencies = ' + str(row) if verbose == 2 else ''))

        if plotDiagram:
            import matplotlib.pyplot as plt
            import matplotlib.ticker as ticker
        
            campbellFrequencies = np.array(campbellFrequencies)

            nPlotFrequencies = nEigenfrequencies
            if nEigenfrequencies > 27:
                nPlotFrequencies = 27
                exu.Print("only 27 eigenfrequencies can be plotted!")
            
            for i in range(nPlotFrequencies):
                plt.plot(listFrequencies, campbellFrequencies[:,i], PlotLineCode(i+1), label='freq '+str(i))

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


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def _TrianglesOfPolygon(points):
    """the triangles of a simple polygon by ear clipping, counterclockwise; a list of index triples"""
    n = len(points)
    def Cross(o, a, b):
        return (a[0] - o[0])*(b[1] - o[1]) - (a[1] - o[1])*(b[0] - o[0])
    area = sum(points[i][0]*points[(i + 1) % n][1] - points[(i + 1) % n][0]*points[i][1] for i in range(n))
    indices = list(range(n)) if area > 0 else list(range(n - 1, -1, -1))
    triangles = []
    while len(indices) > 3:
        for k in range(len(indices)):
            (i0, i1, i2) = (indices[k - 1], indices[k], indices[(k + 1) % len(indices)])
            (a, b, c) = (points[i0], points[i1], points[i2])
            if Cross(a, b, c) <= 0: #a reflex or flat corner is no ear
                continue
            inside = False
            for j in indices:
                if j in (i0, i1, i2):
                    continue
                p = points[j]
                if Cross(a, b, p) >= 0 and Cross(b, c, p) >= 0 and Cross(c, a, p) >= 0:
                    inside = True
                    break
            if not inside:
                triangles.append((i0, i1, i2))
                indices.pop(k)
                break
        else:
            raise ValueError('InterfaceQuadrature: the polygon cannot be triangulated; its points must form a simple polygon')
    triangles.append(tuple(indices))
    return triangles

def InterfaceQuadrature(sectionGeometry, interface, order=2, subdivisions=1, normalize=True):
    """the integration points and weights of a simplified section of an interface, for the layer of
    ObjectConnectorInterfaceSpringDamper: the section in the plane of the interface, its coordinates along the in-plane
    axes of the interface from its center; a polygon in triangles (ear clipping), each split into subdivisions^2
    triangles, with the rule of the order on each; a circle, ellipse or tube with Gauss points along the radius and
    equally spaced points along the circumference

    Args:
        sectionGeometry: an exudyn.BeamSectionGeometry, e.g. exudyn.materials.RectangularSection(...), CircularSection(...),
            TubeSection(...), or one with polygonalPoints; its y and z along the in-plane axes of the interface
        interface: the dict of FEMmodel.GetInterface, for its length, the unit of u and v
        order: 1 for one point per triangle (its centroid), 2 for three (exact for quadratic polynomials); for a
            circle or tube the number of Gauss points along the radius, with 4*order*subdivisions along the
            circumference
        subdivisions: the subdivisions of each triangle edge, or of the radius and the circumference
        normalize: True: the weights have the sum 1, so that the stiffnesses of the layer are those of the whole layer;
            False: the weights are areas

    Returns:
        a dict with 'integrationPoints' (n x 2, the coordinates (u, v)) and 'integrationWeights' (n), for
        ObjectConnectorInterfaceSpringDamper(..., **InterfaceQuadrature(...))

    Example:
        from exudyn.materials import RectangularSection
        interface = fem.GetInterface(nodes, fem.GetNodeWeightsFromSurfaceAreas(nodes), 2)
        quadrature = InterfaceQuadrature(RectangularSection(0.2, 0.1), interface)
        mbs.AddObject(ObjectConnectorInterfaceSpringDamper(markerNumbers=[m0, m1], normalStiffness=1e8,
                                                           tangentialStiffness=1e8, **quadrature))
    """
    if order not in (1, 2):
        raise ValueError('InterfaceQuadrature: order must be 1 or 2 for a polygon, but is ' + str(order))
    if subdivisions < 1:
        raise ValueError('InterfaceQuadrature: subdivisions must be at least 1')
    length = interface['length']
    kindName = str(sectionGeometry.crossSectionType).split('.')[-1]
    (points, weights) = ([], [])
    if kindName in ['Circular', 'Tube']:
        rY = sectionGeometry.crossSectionRadiusY
        rZ = rY if (kindName == 'Tube' or sectionGeometry.crossSectionRadiusZ == 0.) else sectionGeometry.crossSectionRadiusZ
        rI = sectionGeometry.innerRadius if kindName == 'Tube' else 0.
        if not (rY > 0 and 0 <= rI < rY):
            raise ValueError('InterfaceQuadrature: the section needs a radius, and a tube an inner radius smaller than it')
        (xi, w) = np.polynomial.legendre.leggauss(order*subdivisions)
        nAngles = 4*order*subdivisions
        for (s, ws) in zip(0.5*(1 + xi), 0.5*w): #s in (0, 1) from the inner to the outer boundary
            rho = rI/rY + s*(1 - rI/rY)    #the radius over the outer one, for the ellipse scaled along y and z
            for k in range(nAngles):
                phi = 2*cMath.pi*(k + 0.5)/nAngles
                points.append([rY*rho*cMath.cos(phi), rZ*rho*cMath.sin(phi)])
                weights.append(ws*(1 - rI/rY)*rho*rY*rZ*2*cMath.pi/nAngles)
    else:
        polygon = [list(p) for p in sectionGeometry.polygonalPoints]
        if len(polygon) < 3:
            raise ValueError('InterfaceQuadrature: a polygonal section needs at least 3 polygonalPoints')
        rule = [([1/3, 1/3, 1/3], 1.)] if order == 1 else [([2/3, 1/6, 1/6], 1/3), ([1/6, 2/3, 1/6], 1/3), ([1/6, 1/6, 2/3], 1/3)]
        m = subdivisions
        for (i0, i1, i2) in _TrianglesOfPolygon(polygon):
            (a, b, c) = (np.array(polygon[i0]), np.array(polygon[i1]), np.array(polygon[i2]))
            def Point(i, j): #the grid of the subdivided triangle
                return a + (b - a)*i/m + (c - a)*j/m
            small = []
            for i in range(m):
                for j in range(m - i):
                    small.append((Point(i, j), Point(i + 1, j), Point(i, j + 1)))
                    if i + j < m - 1:
                        small.append((Point(i + 1, j), Point(i + 1, j + 1), Point(i, j + 1)))
            for (p0, p1, p2) in small:
                area = 0.5*abs((p1[0] - p0[0])*(p2[1] - p0[1]) - (p1[1] - p0[1])*(p2[0] - p0[0]))
                for (barycentric, w) in rule:
                    points.append(list(barycentric[0]*p0 + barycentric[1]*p1 + barycentric[2]*p2))
                    weights.append(w*area)
    weights = np.array(weights)
    if normalize:
        weights = weights/np.sum(weights)
    return {'integrationPoints': np.array(points)/length, 'integrationWeights': weights}
