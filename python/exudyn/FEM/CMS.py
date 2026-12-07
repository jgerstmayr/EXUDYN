#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  Component mode synthesis: eigenmodes, Hurty-Craig-Bampton modes, postprocessing modes, gyroscopic matrix and
#           Campbell diagram (the mixin _CMSMixin of FEMmodel); the reduced-order FFRF interface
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
from exudyn.advancedUtilities import IsListOrArray, PlotLineCode, RoundMatrix, _ArpackStartVector
import exudyn.cMath as cMath
from exudyn.rigidBodyUtilities import AngularVelocity2EulerParameters_t, ComputeSkewMatrix, GetRigidBodyNode, Skew, StrNodeType2NodeType
import numpy as np
from enum import Enum
from .misc import CompressedRowSparseToDenseMatrix, _FileNameToMode, _InterfaceSharedNodes, _SharedNodesText
from .ngsolveInterface import KirchhoffMaterial, _KirchhoffMaterialOf
from .FFRF import _AddObjectFFRFreducedOrderWithUserFunctions, _UFmassFFRFreducedOrder, _UFforceFFRFreducedOrder

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'CMSObjectComputeNorm', 'ObjectFFRFreducedOrderInterface', 'HCBstaticModeSelection', 'InterfaceQuadrature',
    ]

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
class _Tet4:
    """simplistic 4-noded tetrahedral interface to compute strain/stress at nodal points
    """
    def __init__(self, material):
        self.material = material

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



#the natural coordinates of the ten nodes of a Tet10 in the node order of Abaqus C3D10: the corners, then the middles
#of the edges 0-1, 1-2, 2-0, 0-3, 1-3, 2-3
_tet10Edges = [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)]
_tet10Corners = np.array([[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]])
_tet10NaturalNodes = np.vstack([_tet10Corners] + [0.5*(_tet10Corners[i] + _tet10Corners[j]) for (i, j) in _tet10Edges])

def _Tet10ShapeDerivatives(xi):
    """the derivatives of the ten quadratic shape functions with respect to the natural coordinates xi, a 10x3 array"""
    L = np.array([1. - xi[0] - xi[1] - xi[2], xi[0], xi[1], xi[2]]) #the volume coordinates
    dL = np.array([[-1., -1., -1.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]])
    dN = np.zeros((10, 3))
    for i in range(4):
        dN[i] = (4.*L[i] - 1.)*dL[i]
    for (k, (i, j)) in enumerate(_tet10Edges):
        dN[4 + k] = 4.*(L[j]*dL[i] + L[i]*dL[j])
    return dN

def _Tet10NodalStrainModes(nodes, elements, modes, chunkSize=2000):
    """the linearized strains (Voigt, engineering shear strains) of the modes at the mesh nodes of Tet10 elements,
    evaluated at the ten nodes of each element from the quadratic shape functions and averaged over the elements of a
    node; returns an array (nNodes, 6, nModes) and the number of elements per node"""
    nNodes = len(nodes)
    nModes = modes.shape[1]
    U = modes.reshape(nNodes, 3, nModes)
    dNnatural = np.array([_Tet10ShapeDerivatives(xi) for xi in _tet10NaturalNodes]) #(point p, shape node k, 3)
    strains = np.zeros((nNodes, 6, nModes))
    count = np.bincount(elements.ravel(), minlength=nNodes).astype(float)
    for start in range(0, len(elements), chunkSize):
        E = elements[start:start + chunkSize]
        X = nodes[E]                                                     #(e, k, 3)
        J = np.einsum('eka,pkb->epab', X, dNnatural)                     #dX_a/dxi_b at each point p
        G = np.einsum('epba,pkb->epka', np.linalg.inv(J), dNnatural)     #dN_k/dX_a
        H = np.einsum('ekam,epkb->epabm', U[E], G)                       #the displacement gradient
        voigt = np.stack([H[:, :, 0, 0], H[:, :, 1, 1], H[:, :, 2, 2], H[:, :, 1, 2] + H[:, :, 2, 1],
                          H[:, :, 0, 2] + H[:, :, 2, 0], H[:, :, 0, 1] + H[:, :, 1, 0]], axis=2) #(e, p, 6, m)
        np.add.at(strains, E.ravel(), voigt.reshape(-1, 6, nModes))
    strains /= np.maximum(count, 1.)[:, None, None]
    return (strains, count)


def CMSObjectComputeNorm(mbs, objectNumber, outputVariableType, norm='max', nodeNumberList=()):
    """compute current (max, min, ...) value for chosen ObjectFFRFreducedOrder object (CMSobject) or ObjectSolidFEM with exu.OutputVariableType. The function operates on nodal values. This is a helper function, which can be used to conveniently compute output quantities of the CMSobject efficiently and to use it in sensors

    Args:
        mbs: MainSystem of objectNumber
        objectNumber: number of ObjectFFRFreducedOrder or ObjectSolidFEM in mbs
        outputVariableType: a exu.OutputVariableType out of [StressLocal, DisplacementLocal, VelocityLocal]; for ObjectSolidFEM every output variable of its mesh nodes (GetObjectOutputSuperElement), e.g. StressLocal, Displacement, Velocity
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
            loads data into fem (note that existing values are not overwritten!)
        """
        [fileName, fileExtension, mode] = _FileNameToMode(fileName, mode)
        
            
        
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

        return fileVersion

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
        #FEM: self.postProcessingModes = {}   # {'matrix':<matrix containing stress components (xx,yy,zz,yz,xz,xy) in each column, rows are for every mesh node>,'outputVariableType':exudyn.OutputVariableType.StressLocal}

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

    #the matrix containers of the reduced mass, stiffness and damping matrices
    def _MatrixContainers(self, massProportionalDamping, stiffnessProportionalDamping):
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
        return [stiffnessMatrixMC, massMatrixMC, dampingMatrixMC]

    #the item numbers of the object and its nodes and load, which both ways of adding return
    def _ItemNumbers(self):
        return {'nRigidBody':self.nRigidBody,
                'nGenericODE2':self.nGenericODE2,
                'oFFRFreducedOrder':self.oFFRFreducedOrder,
                'loadGravity':self.loadGravity}

    def AddObjectFFRFreducedOrder(self, mbs, 
                                  positionRef=(0,0,0), initialVelocity=(0,0,0), 
                                  rotationMatrixRef=(), initialAngularVelocity=(0,0,0),
                                  massProportionalDamping = 0, stiffnessProportionalDamping = 0,
                                  gravity = (0,0,0),
                                  color=(0.1,0.9,0.1,1.), name=''):
        """add according nodes, objects and constraints for ObjectFFRFreducedOrder object to MainSystem mbs; the FFRF terms are computed in C++, approx. 10x faster than with AddObjectFFRFreducedOrderWithUserFunctions(...)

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
        self._AddNodes(mbs, positionRef, initialVelocity, rotationMatrixRef, initialAngularVelocity, name)
        self.gravity = gravity
        self.loadGravity = None #only defined if LoadMassProportional is added
        [outputVariableModeBasis, outputVariableTypeModeBasis] = self._OutputVariableModeBasis()
        [stiffnessMatrixMC, massMatrixMC, dampingMatrixMC] = self._MatrixContainers(massProportionalDamping, stiffnessProportionalDamping)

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
                                                                          computeFFRFterms=True,
                                                                          visualization=eii.VObjectFFRF(triangleMesh = self.trigList,
                                                                                                        color=color,
                                                                                                        showNodes = True)))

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
        r"""add according nodes, objects and constraints for ObjectFFRFreducedOrder object to MainSystem mbs; use this function with userfunctions=0 in order to use internal C++ functionality, which is approx. 10x faster; implementation of userfunctions also available for rotation vector (Lie group formulation), which needs further testing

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
        """CMS mass matrix user function; qReduced and qReduced_t contain the coordiantes of the rigid body node and the modal coordinates in one vector!
        """
        return _UFmassFFRFreducedOrder(self, exu, mbs, t, qReduced, qReduced_t)

    def UFforceFFRFreducedOrder(self, exu, mbs, t, qReduced, qReduced_t):
        """CMS force matrix user function; qReduced and qReduced_t contain the coordiantes of the rigid body node and the modal coordinates in one vector!
        """
        return _UFforceFFRFreducedOrder(self, exu, mbs, t, qReduced, qReduced_t)


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class HCBstaticModeSelection(Enum):
    """helper calss for function ComputeHurtyCraigBamptonModes, declaring some computation options. It offers the following options:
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
    """turn the outputVariableType name back into the enum; files written before #2471 hold the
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
class _CMSMixin:
    """the eigenmodes, the Hurty-Craig-Bampton modes, the postprocessing modes, the gyroscopic matrix and the Campbell diagram, the samples of curves; a part of FEMmodel, which holds the data"""
        
        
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
            nodeList: the mesh node numbers of the interface
            weights: the weights of the nodes, e.g. of GetNodeWeightsFromSurfaceAreas; None: those of
                GetNodeWeightsFromSurfaceAreas if the mesh has a surface, equal weights otherwise; normalized to the sum 1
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
        W = np.sum([wi*(np.dot(ri, ri)*np.eye(3) - np.outer(ri, ri)) for (wi, ri) in zip(w, r)], axis=0)
        projector[3:6, :] = np.linalg.solve(W, np.hstack([wi*Skew(ri) for (wi, ri) in zip(w, r)])) #r x u, least squares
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
    def ComputeMassAndStiffnessMatrices(self, material=None, numberOfIntegrationPoints=0, lumpedMass=False):
        """the mass and stiffness matrices of the tetrahedral mesh from the elements of ObjectSolidFEM (linear kinematics,
        at the reference configuration), without NGsolve; stored in massMatrix and stiffnessMatrix, so that the eigenmodes,
        the Hurty-Craig-Bampton modes and the other computations of the FEMmodel follow; the rows are the coordinates
        x, y, z of the nodes in the order of nodes['Position']

        Args:
            material: a material item, e.g. MaterialSolidBasic(...), or its dict; or a dict {elementSet: material} with the
                names or indices of the element sets (GetSolidElements) for several regions; stored with SetMaterial, so
                that CreateSolidFEM takes the same material without one; None: the materials stored (SetMaterial)
            numberOfIntegrationPoints: as in ObjectSolidFEM: 0 for the default, 1 for Tet4 and 4 for Tet10
            lumpedMass: as in ObjectSolidFEM: True for the lumped (HRZ) mass matrix

        Returns:
            [M, K]: the mass and the stiffness matrix as SciPy CSR matrices

        Example:
            fem = FEMmodel()
            fem.CreateTetrahedralBlockMesh(size=[1,0.1,0.1], divisions=[20,2,2], meshOrder=2)
            fem.ComputeMassAndStiffnessMatrices(MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3))
            fem.ComputeEigenmodes(nEigenModes=8, excludeRigidBodyModes=6)
        """
        from .nonlinear import CreateSolidFEM
        if material is None:
            stored = self.metaData.get('materials', [])
            if len(stored) == 0:
                raise ValueError('FEMmodel.ComputeMassAndStiffnessMatrices: no material given and none stored (SetMaterial)')
            regions = [(entry['elementSet'] if entry['elementSet'] != '' else None, entry['material']) for entry in stored]
        elif isinstance(material, dict) and 'materialType' not in material:
            regions = list(material.items()) #{elementSet: material}
        else:
            regions = [(None, material)]
        self.metaData['materials'] = []
        for (elementSet, regionMaterial) in regions:
            self.SetMaterial(regionMaterial, elementSet)
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        nodeNumbers = None
        for (elementSet, regionMaterial) in regions:
            [_, nodeNumbers] = CreateSolidFEM(mbs, self, mbs.AddMaterial(regionMaterial), elementSet=elementSet,
                                              nodeNumbers=nodeNumbers, linearKinematics=True, lumpedMass=lumpedMass,
                                              numberOfIntegrationPoints=numberOfIntegrationPoints)
        mbs.Assemble()
        [M, K, _] = mbs.ComputeLinearizedSystem(useSparseMatrices=True)
        self.massMatrix = M
        self.stiffnessMatrix = K
        return [M, K]

    #%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def ComputeEigenmodes(self, nEigenModes, excludeRigidBodyModes=0, useSparseSolver=True):
        """compute nEigenModes smallest eigenvalues and eigenmodes from mass and stiffnessMatrix; store mode vectors in modeBasis, but exclude a number of 'excludeRigidBodyModes' rigid body modes from modeBasis; uses scipy for solution of generalized eigenvalue problem

        Args:
            nEigenModes: prescribe the number of modes to be computed; total computed modes are  (nEigenModes+excludeRigidBodyModes), but only nEigenModes with smallest absolute eigenvalues are considered and stored
            excludeRigidBodyModes: if rigid body modes are expected (in case of free-free modes), then this number specifies the number of eigenmodes to be excluded in the stored basis (usually 6 modes in 3D)
            useSparseSolver: for larger systems, the sparse solver needs to be used, which iteratively solves the problem (ARPACK, from a fixed start vector, so the results repeat)

        Returns:
            eigenmodes are stored internally in FEMmodel as 'modeBasis' and eigenvalues as 'eigenValues'

        Note:
            for NGsolve / Netgen meshes, see the according ComputeEigenmodesNGsolve function, which is usually much faster
        """
        if not useSparseSolver:
            #unsorted, dense eigen vectors
            from scipy.linalg import eigh#, solve, eig #eigh for symmetric matrices, positive definite

            K = self.GetStiffnessMatrix(sparse=False)
            M = self.GetMassMatrix(sparse=False)

            [eigVals, eigVecs] = eigh(K,M) #this gives omega^2 ... squared eigen frequencies (rad/s)
            self.modeBasis = {'matrix':eigVecs[:,excludeRigidBodyModes:excludeRigidBodyModes + nEigenModes], 'type':'NormalNodes'}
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
            #[eigVals, eigVecs] = eigsh(A=K, k=nEigenModes+excludeRigidBodyModes, M=M, which='SM', sigma=omegaMin) #this gives omega^2 ... squared eigen frequencies (rad/s)

            #use "LM" (largest magnitude), but shift-inverted mode with sigma=0, to find the zero-eigenvalues:
            #see https://docs.scipy.org/doc/scipy/reference/tutorial/arpack.html
            [eigVals, eigVecs] = eigsh(A=K, k=nEigenModes+excludeRigidBodyModes, M=M, v0=_ArpackStartVector(K.shape[0]),
                                       which='LM', sigma=0, mode='normal') #try modes 'normal','buckling' and 'cayley'
            
            #[eigVals, eigVecs] = eigsh(A=K, k=nEigenModes+excludeRigidBodyModes, M=M, which='SM') #this gives omega^2 ... squared eigen frequencies (rad/s)

            self.modeBasis = {'matrix':eigVecs[:,excludeRigidBodyModes:excludeRigidBodyModes + nEigenModes], 
                              'type':'NormalModes'}
            self.eigenValues = abs(eigVals[excludeRigidBodyModes:excludeRigidBodyModes + nEigenModes])

    #%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
    def ComputeEigenmodesWithBoundaryNodes(self, 
                                      boundaryNodes,
                                      nEigenModes, 
                                      useSparseSolver = True):
        """compute eigenmodes, using a set of boundary nodes that are all fixed; very similar to ComputeEigenmodes, but with additional definition of (fixed) boundary nodes.

        Args:
            boundaryNodes: a list of boundary node indices, refering to 'Position' type nodes in FEMmodel; all coordinates of these nodes are fixed for the computation of the modes
            nEigenModes: prescribe the number of modes to be computed; only nEigenModes with smallest abs(eigenvalues) are considered and stored
            useSparseSolver: [yet NOT IMPLEMENTED] for larger systems, the sparse solver needs to be used, which iteratively solves the problem

        Returns:
            eigenmodes are stored internally in FEMmodel as 'modeBasis' and eigenvalues as 'eigenValues'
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
            raise ValueError("FEMmodel.ComputeEigenmodesWithBoundaryNodes: only implemented for dense mode")
    
    
    
    
    #%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
    def ComputeHurtyCraigBamptonModes(self,
                                      interfaces,
                                      nEigenModes,
                                      useSparseSolver=True,
                                      computationMode=HCBstaticModeSelection.RBE2,
                                      excludeRigidBodyMotion=True,
                                      RBE3secondMomentOfAreaWeighting=True,
                                      numberOfRigidBodyModes=None,
                                      verbose=False,
                                      interfaceFields=()):
        """compute static  and eigen modes based on Hurty-Craig-Bampton, for details see theory part [Section](#sec:theory:CMS). Note that this function may need significant time, depending on your hardware, but 50.000 nodes will require approx. 1-2 minutes and more nodes typically raise time more than linearly.

        Args:
            interfaces: [interface0, interface1, ...] the interfaces, each a set of 'Position' nodes for which a rigid body interface (displacement/rotation and force/torque) is created: a list of node numbers, whose nodes are weighted equally, or a dict with 'nodes' and 'weights', e.g. of GetInterface(nodeList, weights), the weights normalized to the sum 1; with RBE3 and FlexibleIE, interfaces may share nodes, whose displacements then enter the averages of each of them; the rigid interfaces of RBE2, PolynomialIE and allBoundaryNodes may not (a ValueError names the interfaces and nodes); the nodes of an interface must not lie on a line or at one point, which leaves its rotation undetermined (a ValueError; the first interface of RBE2 and PolynomialIE without its rigid motion may)
            nEigenModes: number of eigen modes in addition to static modes (may be zero for RBE2/RBE3 computationMode); eigen modes are computed for the case where all rigid body motions at boundaries are fixed; only smallest nEigenModes absolute eigenvalues are considered
            useSparseSolver: for more than approx.~500 nodes, it is recommended to use the sparse solver; dense mode not available for RBE3
            computationMode: see class HCBstaticModeSelection for available modes; select RBE2 / RBE3 as standard, which is both efficient and accurate and which uses rigid-body-interfaces (6 independent modes) per boundary; RBE3 mode uses singular value decomposition, which requires full matrices for boundary nodes; this becomes slow in particular if the number of a single boundary node set gets larger than 500 nodes
            excludeRigidBodyMotion: if True (recommended), the first set of boundary modes is eliminated, which defines the reference conditions for the FFRF object
            RBE3secondMomentOfAreaWeighting: if True, the weighting of RBE3 boundaries is done according to second moment of area; if False, the more conventional (but less appropriate) quadratic distance to reference point weighting is used
            numberOfRigidBodyModes: only used in case that no boundary interfaces (node lists) exist, then the rigid body motion can be excluded using this number of rigid body modes (in 3D usually)
            verbose: if True, some additional output and the CPU times are printed
            interfaceFields: for computationMode FlexibleIE and PolynomialIE: the polynomial fields of every interface, as fields
                in GetInterface - a list of 'stretch', 'shear', 'warping' and 'bending', or a degree; without them, an interface
                given as a dict of GetInterface brings its own fields

        Returns:
            stores computed modes in self.modeBasis and abs(eigenvalues) in self.eigenValues; for FlexibleIE and PolynomialIE
            the interfaces of GetInterface in self.interfaces, the static modes of each interface ordered as its rows of
            'projector', the rigid motion and then the fields (without the rigid motion of the first interface if
            excludeRigidBodyMotion)

        Example:
            left = fem.GetNodesInPlane([0,0,0], [1,0,0])
            right = fem.GetNodesInPlane([1,0,0], [1,0,0])
            fem.ComputeHurtyCraigBamptonModes(interfaces=[fem.GetInterface(left, fem.GetNodeWeightsFromSurfaceAreas(left)),
                                                          fem.GetInterface(right, fem.GetNodeWeightsFromSurfaceAreas(right))],
                                              nEigenModes=8)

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
            if computationMode in (HCBstaticModeSelection.RBE3, HCBstaticModeSelection.FlexibleIE):
                raise ValueError('FEMmodel.ComputeHurtyCraigBamptonModes: RBE3 and FlexibleIE only available in sparse mode')
    
            K = self.GetStiffnessMatrix(sparse=False)
            M = self.GetMassMatrix(sparse=False)
    
        n = M.shape[0] #size of mass and stiffness matrix; assume square matrix!
        verboseTimer = verbose

        #the nodes and the weights of each interface
        if not IsListOrArray(interfaces):
            raise ValueError('FEMmodel.ComputeHurtyCraigBamptonModes: interfaces must be a list of node lists or of dicts of GetInterface')
        givenInterfaces = list(interfaces)
        boundaryNodesList = []
        BNWlist = []
        for interface in givenInterfaces:
            nodes = interface.get('nodes') if isinstance(interface, dict) else interface
            if not IsListOrArray(nodes, checkIfNoneEmpty=True):
                raise ValueError('FEMmodel.ComputeHurtyCraigBamptonModes: interfaces must contain non-empty node lists, '
                                 'or dicts with non-empty nodes')
            nodes = [int(node) for node in nodes]
            if isinstance(interface, dict) and interface.get('weights') is not None:
                weights = np.array(interface['weights'], dtype=float)
                if len(weights) != len(nodes):
                    raise ValueError('FEMmodel.ComputeHurtyCraigBamptonModes: the weights of an interface must have one value per node')
            else:
                weights = np.ones(len(nodes))/len(nodes)
            boundaryNodesList.append(nodes)
            BNWlist.append(weights)

        #a node of two rigid interfaces would follow two rigid motions; the averages of RBE3 can share it
        sharedNodes = _InterfaceSharedNodes(boundaryNodesList, 'FEMmodel.ComputeHurtyCraigBamptonModes')
        if sharedNodes and computationMode not in (HCBstaticModeSelection.RBE3, HCBstaticModeSelection.FlexibleIE):
            raise ValueError('FEMmodel.ComputeHurtyCraigBamptonModes: ' + _SharedNodesText(sharedNodes) + '; with computationMode '
                             + getattr(computationMode, 'name', str(computationMode)) + ' a shared node would have to follow the rigid motions of both; '
                             'use RBE3 or FlexibleIE, or interfaces without common nodes')

        #the interface elements: the fields of each interface, from interfaceFields or from the given dicts of GetInterface
        fieldsGiven = not (isinstance(interfaceFields, (list, tuple)) and len(interfaceFields) == 0)
        interfaces = []
        if computationMode in (HCBstaticModeSelection.FlexibleIE, HCBstaticModeSelection.PolynomialIE):
            for (interface, nodes, weights) in zip(givenInterfaces, boundaryNodesList, BNWlist):
                if isinstance(interface, dict) and 'projector' in interface and not fieldsGiven:
                    interfaces.append(interface)
                else:
                    interfaces.append(self.GetInterface(nodes, weights, interfaceFields))
        elif fieldsGiven:
            raise ValueError('FEMmodel.ComputeHurtyCraigBamptonModes: interfaceFields needs computationMode FlexibleIE or PolynomialIE')
        self.interfaces = interfaces
        
        
        #implementation with RBE2 boundary mode
        if len(boundaryNodesList) != 0:
            
            DOFb = []
            boundaryNodeIndex = {} #the index of each boundary node in DOFb, once also if interfaces share it
            if 'Position' not in self.nodes or len(self.nodes) != 1:
                raise ValueError('FEMmodel.ComputeHurtyCraigBamptonModes: nodes in FEMmodel must be of position type!')
            nodesPos = self.nodes['Position']
            boundaryNodesMidPoints = []
            
            #determine sizes and some parameters:
            for boundaryIndex, boundaryNodes in enumerate(boundaryNodesList):
            #sizes of internal and boundary nodes:
                #compute indices for internal and boundary DOF/coordinates:
                for node in boundaryNodes:
                    if int(node) not in boundaryNodeIndex:
                        boundaryNodeIndex[int(node)] = len(boundaryNodeIndex)
                        DOFb += [node*3,node*3+1,node*3+2]
    
                #compute midpoints of boundary nodes:
                p = np.zeros(3)
                for nodeIndex, node in enumerate(boundaryNodes):
                    #OLD, without weighting: p += nodesPos[node]
                    p += BNWlist[boundaryIndex][nodeIndex]*nodesPos[node]
                
                #OLD, without weighting: boundaryNodesMidPoints += [p*(1./len(boundaryNodes))]
                boundaryNodesMidPoints += [p]
    
            if verbose:
                exu.Print('calculated boundary midpoints=', boundaryNodesMidPoints)

            #the rotation of an interface needs nodes that are not on a line: their second moment about the mid point,
            #sum w (|p|^2 I - p p^T), has a zero eigenvalue for the rotation about the line, all three zero for one point;
            #the rigid first interface without its rigid motion only holds its nodes, which any nodes can
            rigidInterfaces = computationMode in (HCBstaticModeSelection.RBE2, HCBstaticModeSelection.PolynomialIE)
            if addRotationModes and (rigidInterfaces or computationMode in (HCBstaticModeSelection.RBE3, HCBstaticModeSelection.FlexibleIE)):
                for (k, boundaryNodes) in enumerate(boundaryNodesList):
                    if k == 0 and rigidInterfaces and excludeRigidBodyMotion:
                        continue
                    W = np.zeros((3, 3))
                    for (j, node) in enumerate(boundaryNodes):
                        q = nodesPos[node] - boundaryNodesMidPoints[k]
                        W += BNWlist[k][j]*((q @ q)*np.eye(3) - np.outer(q, q))
                    eigenvalues = np.linalg.eigvalsh(W)
                    if eigenvalues[-1] <= 0 or eigenvalues[0] <= 1e-10*eigenvalues[-1]:
                        where = 'are at one point' if eigenvalues[-1] <= 0 else 'lie on a line'
                        raise ValueError('FEMmodel.ComputeHurtyCraigBamptonModes: the nodes of interface ' + str(k) + ' (' + str(len(boundaryNodes))
                                         + ' nodes) ' + where + ', which does not determine the rotation of the interface'
                                         + ('' if eigenvalues[-1] <= 0 else ' about the line') + '; an interface needs at '
                                         'least three nodes that are not on a line')
    
            #compute boundary and internal DOF numbers:
            nb = len(DOFb)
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
                if computationMode in (HCBstaticModeSelection.RBE3, HCBstaticModeSelection.FlexibleIE):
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
            if nEigenModes != 0 and computationMode not in (HCBstaticModeSelection.RBE3, HCBstaticModeSelection.FlexibleIE):
                if verboseTimer: exu.Print("compute eigenvalues and eigenvectors... "); start_time = time.time()
                if useSparseSolver: 
                    #for details on solver settings, see selfComputeEigenmodes(...)
                    [eigVals, eigVecs] = eigsh(A=Kii, k=nEigenModes, M=Mii, v0=_ArpackStartVector(Kii.shape[0]),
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
            elif computationMode in (HCBstaticModeSelection.RBE2, HCBstaticModeSelection.PolynomialIE):
                rbSize = 3 + 3*addRotationModes #size of rigid body coordinates (3 for translation, 6 for translation+rotation)

                #per interface the mapping of its rigid motion and, for PolynomialIE, of its fields to its nodes
                rigidBodyMappings = []
                for (k, boundaryNodes) in enumerate(boundaryNodesList):
                    T = np.kron(np.ones(len(boundaryNodes)), np.eye(3)).T #the translation of all boundary nodes
                    if addRotationModes:
                        Trot = np.zeros((len(boundaryNodes)*3, 3))
                        for j in range(len(boundaryNodes)):
                            Trot[j*3:j*3+3, :] = Skew(nodesPos[boundaryNodes[j]] - boundaryNodesMidPoints[k])
                        T = np.hstack((T, Trot))
                    if interfaces:
                        T = np.hstack((T, interfaces[k]['fields']))
                    rigidBodyMappings.append(T)

                Tall = block_diag(*rigidBodyMappings)  # '*' does unpacking of lists;
                if excludeRigidBodyMotion:
                    Tall = Tall[:,rbSize:] #exclude the rigid motion of the first interface, which defines the frame; its fields stay
                nbRBE = Tall.shape[1] #the number of static modes

                modeBasis = np.zeros((n, nbRBE+nEigenModes))
                if nEigenModes != 0:
                    DOFeig = np.arange(nbRBE,nbRBE+nEigenModes) #for final mapping of eigenmode coordinates
                    modeBasis[np.ix_(DOFi,DOFeig)] = eigVecs[:,:nEigenModes]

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
            elif computationMode in (HCBstaticModeSelection.RBE3, HCBstaticModeSelection.FlexibleIE):
                from scipy.linalg import svd
                from scipy import sparse

                rbSize = 3 + 3*addRotationModes #size of rigid body coordinates (3 for translation, 6 for translation+rotation)
                dim3D = 3 #3D displacement nodes

                #per interface the constraint rows: the weighted mean displacement, the weighted moment of the
                #displacements about the center (RBE3) and, for FlexibleIE, the weighted projections on its fields
                #the values of the constraints of the static modes: for the rotation the second moments W of the weights
                ClocalList = []
                unitValues = []
                for (k, boundaryNodes) in enumerate(boundaryNodesList):
                    p0 = boundaryNodesMidPoints[k]
                    if addRotationModes:
                        Clocal = np.zeros((rbSize, len(boundaryNodes)*dim3D))
                        W = np.zeros((dim3D, dim3D))
                        for j in range(len(boundaryNodes)):
                            p = nodesPos[boundaryNodes[j]] - p0
                            pRot = Skew(p)
                            Clocal[:, j*dim3D:(j+1)*dim3D] = BNWlist[k][j]*np.vstack((np.eye(dim3D), pRot))
                            if RBE3secondMomentOfAreaWeighting:
                                W += -BNWlist[k][j]*pRot@pRot
                            else:
                                W += BNWlist[k][j]*(cMath.norm(p)**2)*np.eye(3)
                        unit = block_diag(np.eye(dim3D), W)
                    else:
                        Clocal = np.kron(BNWlist[k], np.eye(dim3D)) #maps rigid body motion of interface to all boundary nodes
                        unit = np.eye(dim3D)
                    if interfaces:
                        Clocal = np.vstack((Clocal, interfaces[k]['projector'][6:, :]))
                        unit = block_diag(unit, np.eye(Clocal.shape[0] - unit.shape[0]))
                    ClocalList.append(Clocal)
                    unitValues.append(unit)

                rowsList = [C.shape[0] for C in ClocalList]
                rowsStart = np.concatenate(([0], np.cumsum(rowsList))).astype(int)
                rowsC = int(rowsStart[-1])
                nbRBE = rowsC - int(excludeRigidBodyMotion)*rbSize #the number of static modes
                modeBasis = np.zeros((n, nbRBE+nEigenModes))

                Knew = sparse.bmat([[Kbb,Kbi],[Kib, Kii]])
                Cmat = np.zeros((rowsC, n)) #the constraint Jacobian, the boundary DOF first
                for (k, Clocal) in enumerate(ClocalList):
                    columns = np.array([3*boundaryNodeIndex[int(node)] + i for node in boundaryNodesList[k] for i in range(3)])
                    Cmat[rowsStart[k]:rowsStart[k+1], columns] = Clocal
                if sharedNodes: #shared nodes may make the constraints of the interfaces dependent
                    s = svd(Cmat[:, :nb], compute_uv=False)
                    if np.amin(s) < 1e-8*np.amax(s):
                        raise ValueError('FEMmodel.ComputeHurtyCraigBamptonModes: ' + _SharedNodesText(sharedNodes) + ', and their '
                                         'constraints are not independent of each other; use interfaces that share fewer nodes')

                #stiffness matrix + constraints:
                KC = sparse.bmat([[Knew,Cmat.T],[Cmat, None]])
                if verboseTimer: exu.Print("factorize KC... "); start_time = time.time()
                invKC = factorized(KC.tocsc()) #factorized expects csc format, otherwise warning
                if verboseTimer: exu.Print("   ... needed %.3f seconds" % (time.time() - start_time))

                #per interface the static modes of unit values of its constraints, the others zero
                modesRBE3 = []
                for k in range(len(boundaryNodesList)):
                    fUnit = np.zeros((n + rowsC, rowsList[k]))
                    fUnit[n + rowsStart[k]:n + rowsStart[k+1], :] = unitValues[k]
                    modes = invKC(fUnit)[:n, :] #without the Lagrange multipliers
                    if k == 0 and excludeRigidBodyMotion:
                        modes = modes[:, rbSize:] #the rigid motion of the first interface defines the frame; its fields stay
                    if modes.shape[1] == 0:
                        continue
                    maxDisplacement = np.amax(modes)
                    if maxDisplacement == 0: #should not occur
                        maxDisplacement = 1
                    modesRBE3.append((1/maxDisplacement)*modes)

                if nbRBE != 0:
                    allModes = np.hstack(tuple(modesRBE3))
                    DOFstatic = np.arange(nbRBE) #for final mapping of boundary coordinates;
                    modeBasis[np.ix_(DOFb,DOFstatic)] = allModes[0:nb,:]
                    modeBasis[np.ix_(DOFi,DOFstatic)] = allModes[nb:,:]

                #the eigenmodes in the null space of the constraints of each interface
                if nEigenModes != 0:
                    nbReduced = nb-rowsC
                    if sharedNodes: #the null space of the constraints of all interfaces together
                        [U, s, V] = svd(Cmat[:, :nb])
                        V1 = V[rowsC:,:]
                    else:
                        VlocalList = []
                        for (rows, Clocal) in zip(rowsList, ClocalList):
                            [U, s, V] = svd(Clocal)
                            VlocalList.append(V[rows:,:])
                            if np.amin(s) / np.amax(s) < 1e-8:
                                exu.diagnostics.Warn('FEM.singularValues', 'FEMmodel.ComputeHurtyCraigBamptonModes: expected '+str(rowsC) +
                                                                           ' singular values, but some values are smaller than a threshold of 1e-8; check boundary nodes and mesh')
                        V1 = block_diag(*VlocalList)

                    #compute reduced size matrices (the rows of the constraints less per boundary/interface)
                    KbbV = V1 @ Kbb @ V1.T
                    KbiV = V1 @ Kbi
                    KibV = Kib @ V1.T

                    MbbV = V1 @ Mbb @ V1.T
                    MbiV = V1 @ Mbi
                    MibV = Mib @ V1.T

                    Knew = sparse.bmat([[KbbV,KbiV],[KibV, Kii]])
                    Mnew = sparse.bmat([[MbbV,MbiV],[MibV, Mii]])

                    [eigVals, eigVecs] = eigsh(A=Knew, k=nEigenModes, M=Mnew, v0=_ArpackStartVector(Knew.shape[0]),
                                               which='LM', sigma=0, mode='normal') #try modes 'normal','buckling' and 'cayley'
                    eigVecsB = V1.T @ eigVecs[0:nbReduced,:] #project into original unconstrained space ...
                    eigVecs = np.vstack((eigVecsB, eigVecs[nbReduced:,:]))

                    DOFeig = np.arange(nbRBE,nbRBE+nEigenModes) #for final mapping of eigenmode coordinates
                    modeBasis[np.ix_(list(DOFb)+list(DOFi),DOFeig)] = eigVecs[:,:nEigenModes]

            #%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    
            elif computationMode == HCBstaticModeSelection.noStaticModes: #only the eigen modes with fixed boundary, e.g., for testing
                if nEigenModes <= 0:
                    raise ValueError('FEMmodel.ComputeHurtyCraigBamptonModes: computationMode noStaticModes needs nEigenModes > 0')
    
                modeBasis = np.zeros((n, nEigenModes))
                DOFeig = np.arange(nEigenModes) #for final mapping of eigenmode coordinates
                modeBasis[np.ix_(DOFi,DOFeig)] = eigVecs[:,:nEigenModes]
            
            if modeBasis.shape[1] == 0:
                exu.diagnostics.Warn('FEM.noModes', 'FEMmodel.ComputeHurtyCraigBamptonModes computed 0 modes, check the interfaces and settings')
           
            self.modeBasis = {'matrix':modeBasis, 'type':'HCBmodes'}
            if nEigenModes != 0:
                self.eigenValues = abs(eigVals)
            else:
                self.eigenValues = np.array([])
    
        else:
            if useSparseSolver:
                [eigVals, eigVecs] = eigsh(A=K, k=nEigenModes, M=M, v0=_ArpackStartVector(K.shape[0]),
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
    def _ComputePostProcessingMode(self,parameterList):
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
                
            tet=_Tet4(material) #all material is the same ...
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
        the linearized strains at the mesh nodes, averaged over the elements of a node: constant in a Tet4, from the quadratic
        shape functions at the ten nodes of a Tet10;

        Args:
            material: the material for the stresses: a MaterialSolidBasic item or its dict, or a KirchhoffMaterial; not needed for strains
            outputVariableType: specify either exudyn.OutputVariableType.StressLocal or exudyn.OutputVariableType.StrainLocal as the desired output variables
            numberOfThreads: for Tet4 only (Tet10 computes all modes at once); if numberOfThreads=1, it uses single threaded computation; if numberOfThreads>1, it uses the multiprocessing pools functionality, which requires that all code in your main file must be encapsulated within an if clause "if __name__ == '__main__':", see examples; if numberOfThreads==-1, it uses all threads/CPUs available

        Returns:
            post processing modes are stored in FEMmodel in local variable postProcessingModes as a dictionary, where 'matrix' represents the modes and 'outputVariableType' stores the type of mode as a OutputVariableType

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
            raise ValueError('FEMmodel.ComputePostProcessingModes: only implemented for FEMmodel with one list of elements')
        if 'Tet4' not in self.elements[0] and 'Tet10' not in self.elements[0]:
            raise ValueError('FEMmodel.ComputePostProcessingModes: only implemented for Tet4 and Tet10 elements')
        if 'matrix' not in self.modeBasis:
            raise ValueError('FEMmodel.ComputePostProcessingModes: modeBasis needs to be computed in FEMmodel prior to calling ComputePostProcessingModes; use e.g. ComputeEigenmodes(...)')
            
        modes = self.modeBasis['matrix']
        nModes = modes.shape[1]
        stressModes = np.zeros((nNodes, 6*nModes)) #add up nodal stresses

        if material == 0:
            material=KirchhoffMaterial(1, 0, 1)
            if not computeStrains:
                raise ValueError('ComputePostProcessingModes: if material=0, outputVariableType must be StrainLocal')
        material = _KirchhoffMaterialOf(material, 'ComputePostProcessingModes')

        if 'Tet4' not in self.elements[0]: #Tet10: the quadratic shape functions at all ten nodes, all modes at once
            (strains, count) = _Tet10NodalStrainModes(nodes, np.array(self.elements[0]['Tet10']), modes)
            if np.any(count == 0):
                exu.diagnostics.Warn('FEM.nodeAveraging', 'Compute stress/strain modes: ' + str(int(np.sum(count == 0)))
                                     + ' nodes are not connected to elements; their stresses and strains are zero')
            if not computeStrains:
                strains = np.einsum('jk,nkm->njm', material.elasticityTensor, strains)
            self.postProcessingModes = {'matrix': strains.transpose(0, 2, 1).reshape(nNodes, 6*nModes),
                                        'outputVariableType': outputVariableType}
            return

        elemList = self.elements[0]['Tet4']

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
                        values = list(tqdm.tqdm(p.imap(self._ComputePostProcessingMode, vectorInput), 
                                                total=nModes))
                    exu.Print("", flush=True) #newline after tqdm progress bar output....
                else:
                    # simpler approach without tqdm:
                    with Pool(processes=numberOfThreads) as p:
                        values = p.map(self._ComputePostProcessingMode, vectorInput)

                for iMode in range(nModes):
                    stressModes[:,6*iMode:6*iMode+6] = values[iMode]
                
            
        #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
        if useSingleThreading:
            for iMode in range(nModes):
                stressModeMatrix = self._ComputePostProcessingMode(vectorInput[iMode])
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
        takes mass M, stiffness K and gyroscopic matrix G from FEMmodel
        currently only uses dense matrices, so it is limited to approx. 5000 unknowns!

        Args:
            terminalFrequency: frequency in Hz, up to which the campbell diagram is computed
            nEigenfrequencies: gives the number of computed eigenfrequencies(modes), in addition to the rigid body mode 0
            frequencySteps: gives the number of increments (gives frequencySteps+1 total points in campbell diagram)
            rotationAxis:[0,1,2] = [x,y,z] provides rotation axis
            plotDiagram: if True, plots diagram for nEigenfrequencies befor terminating
            verbose: if True, shows progress of computation; if verbose=2, prints also eigenfrequencies
            useCorotationalFrame: if False, the classic rotor dynamics formulation for rotationally-symmetric rotors is used, where the rotor can be understood in a Lagrangian-Eulerian manner: the rotation is represented by an additional (Eulerian) velocity in rotation direction; if True, the corotational frame is used, which gives a factor 2 in the gyroscopic matrix and can be used for non-symmetric rotors as well
            useSparseSolver: for larger systems, the sparse solver needs to be used for creation of system matrices and for the eigenvalue solver (ARPACK, from a fixed start vector)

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
                [eigVals, eigVecs] = eigs(A=A, k=2*(nEigenfrequencies+1), M=M2, v0=_ArpackStartVector(A.shape[0]),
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
