#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  Advanced utility/mathematical functions for reference frames, rigid body kinematics
#           and dynamics. Useful Euler parameter and Tait-Bryan angle conversion functions
#           are included. A class for rigid body inertia creating and transformation is available.
#
# Author:   Johannes Gerstmayr, Stefan Holzinger (rotation vector and Tait-Bryan angles)
# Date:     2020-03-10 (created)
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

#constants and fixed structures:
from exudyn.misc.docmeta import docmeta
from exudyn.misc.deprecation import Deprecated #the deprecations of the library (#2807)
import numpy as np #LoadSolutionFile
import exudyn.itemInterface as eii
import exudyn as exu 
import exudyn.graphics as graphics
from exudyn.advancedUtilities import ExpectedType, RaiseTypeError, IsValidBool, IsValidRealInt, IsVector, IsSquareMatrix, IsValidObjectIndex, \
    IsValidURealInt, IsValidPRealInt, IsInteger
import exudyn.cUtilities as cu #the kinematics functions below compute in C++ (#2961)
from exudyn.cMath import sin, cos, cbrt #the same bits on every platform (#2959)

import copy
import exudyn.cMath as cMath #the math functions of the C++ code, the same bits on every platform (#2962)

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'eulerParameters0', 'ComputeOrthonormalBasisVectors', 'ComputeOrthonormalBasis', 'GramSchmidt', 'SymmetricBasis', 'SymmetricBasisRotationJacobian',
    'Skew', 'Skew2Vec', 'ComputeSkewMatrix', 'EulerParameters2G', 'EulerParameters2GLocal',
    'EulerParameters2RotationMatrix', 'RotationMatrix2EulerParameters',
    'AngularVelocity2EulerParameters_t', 'RotationVector2RotationMatrix',
    'RotationMatrix2RotationVector', 'ComputeRotationAxisFromRotationVector', 'RotationVector2G',
    'RotationVector2GLocal', 'RotXYZ2RotationMatrix', 'RotationMatrix2RotXYZ', 'RotXYZ2G',
    'RotXYZ2G_t', 'RotXYZ2GLocal', 'RotXYZ2GLocal_t', 'AngularVelocity2RotXYZ_t',
    'RotXYZ2EulerParameters', 'RotationMatrix2RotZYZ', 'RotationMatrixX', 'RotationMatrixY',
    'RotationMatrixZ', 'RotationMatrix2D', 'HomogeneousTransformation', 'HTtranslate',
    'HTtranslateX', 'HTtranslateY', 'HTtranslateZ', 'HT0', 'HTrotateX', 'HTrotateY', 'HTrotateZ',
    'HT2translation', 'HT2rotationMatrix', 'InverseHT', 'RotationX2T66', 'RotationY2T66',
    'RotationZ2T66', 'Translation2T66', 'TranslationX2T66', 'TranslationY2T66', 'TranslationZ2T66',
    'T66toRotationTranslation', 'InverseT66toRotationTranslation', 'RotationTranslation2T66',
    'RotationTranslation2T66Inverse', 'T66Inverse', 'T66toHT', 'HT2T66Inverse',
    'InertiaTensor2Inertia6D', 'Inertia6D2InertiaTensor', 'TreeLink', 'RigidBodyInertia',
    'InertiaCuboid', 'InertiaRodX', 'InertiaMassPoint', 'InertiaSphere', 'InertiaHollowSphere',
    'InertiaCylinder', 'JointAxisFeatures', 'StrNodeType2NodeType', 'GetRigidBodyNode', 'AddRigidBody',
    'AddRevoluteJoint', 'AddPrismaticJoint',
    ]

eulerParameters0 = [1.,0.,0.,0.] #Euler parameters for case where rotation angle is zero (rotation axis arbitrary)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def ComputeOrthonormalBasisVectors(vector0):
    """compute orthogonal basis vectors (normal1, normal2) for given vector0 (non-unique solution!); vector0 need not have unit length; if vector0 == [0,0,0], then the x and y axes are returned as normals; computed in C++ by exudyn.cUtilities.ComputeOrthonormalBasisVectors

    Returns:
        3x3 numpy array with the rows [vector0normalized, normal1, normal2], in which vector0normalized is the normalized vector0 (has unit length); unpacked as `[v0, n1, n2] = ComputeOrthonormalBasisVectors(vector0)`
    """
    return cu.ComputeOrthonormalBasisVectors(vector0)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def ComputeOrthonormalBasis(vector0):
    """compute orthogonal basis, in which the normalized vector0 is the first column and the other columns are normals to vector0 (non-unique solution!); vector0 need not have unit length; if vector0 == [0,0,0], then the unit matrix is returned; computed in C++ by exudyn.cUtilities.ComputeOrthonormalBasis

    Returns:
        returns A, a rotation matrix, in which the first column is parallel to vector0; A is a 2D numpy array
    """
    return cu.ComputeOrthonormalBasis(vector0)
    

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def GramSchmidt(vector0, vector1):
    """compute Gram-Schmidt projection of given 3D vector 1 on vector 0 and return normalized triad (vector0, vector1, vector0 x vector1) as the rows of a 3x3 numpy array, unpacked as `[v0, v1, v2] = GramSchmidt(vector0, vector1)`; a zero vector or parallel vectors raise a ValueError; computed in C++ by exudyn.cUtilities.GramSchmidt
    """
    return cu.GramSchmidt(vector0, vector1)


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def SymmetricBasis(vector0, vector1):
    """the rotation matrix of the symmetric basis of two non-parallel vectors, the frame of the slope nodes and of the ANCF beam and plate: its first two columns lie in the plane of the vectors at 45 degrees to their bisector, the first as close to vector0 as the second to vector1, the third is their cross product; symmetric in the two vectors, independent of their lengths, and the rotation of the polar decomposition of the normalized vectors; zero or parallel vectors raise a ValueError; computed in C++ by exudyn.cUtilities.SymmetricBasis

    Args:
        vector0: the first vector, 3D
        vector1: the second vector, 3D, not parallel to vector0

    Returns:
        the 3x3 rotation matrix [e1, e2, e3] (columns) as numpy array
    """
    return cu.SymmetricBasis(vector0, vector1)


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def SymmetricBasisRotationJacobian(vector0, vector1):
    """the 3x6 rotation Jacobian G of SymmetricBasis(vector0, vector1): the global angular velocity of the basis is G @ [vector0_t, vector1_t] for the time derivatives of the two vectors; computed in C++ by exudyn.cUtilities.SymmetricBasisRotationJacobian

    Args:
        vector0: the first vector, 3D
        vector1: the second vector, 3D, not parallel to vector0

    Returns:
        the 3x6 matrix G as numpy array
    """
    return cu.SymmetricBasisRotationJacobian(vector0, vector1)


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def Skew(vector):
    """compute skew symmetric 3x3-matrix from a 3D vector, also of shape (3,1) or (1,3), which gives the cross product: Skew(a) @ b = a x b; for a vector of 3n components or a matrix of 3n rows, see ComputeSkewMatrix; computed in C++ by exudyn.cUtilities.Skew
    """
    return cu.Skew(vector)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def Skew2Vec(skew):
    """convert skew symmetric 3x3 matrix to 3D vector; for a 4x4 matrix of the Lie algebra se(3), the 6 values [u, w] with the translational part u (last column) and w the vector of the skew symmetric part; other shapes raise a ValueError; computed in C++ by exudyn.cUtilities.Skew2Vec
    """
    return cu.Skew2Vec(skew)


#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def ComputeSkewMatrix(v):
    """compute skew matrix from vector or matrix; used for ObjectFFRF and CMS implementation; computed in C++ by exudyn.cUtilities.Skew

    Args:
        a vector v in np.array format, containing 3*n components or a matrix with m columns of same shape

    Returns:
        if v is a vector, output is (3*n x 3) skew matrix in np.array format; if v is a (3*n x m) matrix, the output is a (3*n x 3*m) skew matrix in np.array format; other shapes raise a ValueError
    """
    return cu.Skew(v)

#tests for ComputeSkewMatrix
#x = np.array([1,2,3,4,5,6])
#exu.Print(ComputeSkewMatrix(x))
#x = np.array([[1,2],[3,4],[5,6],[1,2],[3,4],[5,6]])
#exu.Print(ComputeSkewMatrix(x))


# OLD / duplicate with less functionality!
# #**function: compute (3 x 3*n) skew matrix from (3*n) vector
# def ComputeSkewMatrix(v):
#     n = int(len(v)/3) #number of nodes
#     sm = np.zeros((3*n,3))

#     for i in range(n):
#         off = 3*i
#         x=v[off+0]
#         y=v[off+1]
#         z=v[off+2]
#         sm[off:off+3,:] = np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
#         # mLoc = np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
#         # sm[off:off+3,:] = mLoc[:,:]
    
#     return sm



#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#helper functions for RIGID BODY KINEMATICS:

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def EulerParameters2G(eulerParameters):
    r"""convert Euler parameters (ep) to G-matrix (=$\partial \tomega  / \partial \pv_t$); computed in C++ by exudyn.cUtilities.EulerParameters2G

    Args:
        vector of 4 eulerParameters as list or np.array

    Returns:
        3x4 matrix G as np.array
    """
    return cu.EulerParameters2G(eulerParameters)

def EulerParameters2GLocal(eulerParameters):
    r"""convert Euler parameters (ep) to local G-matrix (=$\partial \LU{b}{\tomega} / \partial \pv_t$); computed in C++ by exudyn.cUtilities.EulerParameters2GLocal

    Args:
        vector of 4 eulerParameters as list or np.array

    Returns:
        3x4 matrix G as np.array
    """
    return cu.EulerParameters2GLocal(eulerParameters)

def EulerParameters2RotationMatrix(eulerParameters):
    """compute rotation matrix from eulerParameters; computed in C++ by exudyn.cUtilities.EulerParameters2RotationMatrix

    Args:
        vector of 4 eulerParameters as list or np.array

    Returns:
        3x3 rotation matrix as np.array
    """
    return cu.EulerParameters2RotationMatrix(eulerParameters)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def RotationMatrix2EulerParameters(rotationMatrix):
    """compute Euler parameters from given rotation matrix; computed in C++ by exudyn.cUtilities.RotationMatrix2EulerParameters

    Args:
        3x3 rotation matrix as list of lists or as np.array

    Returns:
        vector of 4 eulerParameters as np.array
    """
    return cu.RotationMatrix2EulerParameters(rotationMatrix)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def AngularVelocity2EulerParameters_t(angularVelocity, eulerParameters):
    r"""compute time derivative of Euler parameters from (global) angular velocity vector
    note that for Euler parameters $\pv$, we have $\tomega=\Gm \dot \pv$ ==> $\Gm^T \tomega = \Gm^T\cdot \Gm\cdot \dot \pv$ ==> $\Gm^T \Gm=4(\Im_{4 \times 4} - \pv\cdot \pv^T)\dot\pv = 4 (\Im_{4x4}) \dot \pv$; computed in C++ by exudyn.cUtilities.AngularVelocity2EulerParameters_t

    Args:
        angularVelocity: 3D vector of angular velocity in global frame, as lists or as np.array
        eulerParameters: vector of 4 eulerParameters as np.array or list

    Returns:
        vector of time derivatives of 4 eulerParameters as np.array
    """
    return cu.AngularVelocity2EulerParameters_t(angularVelocity, eulerParameters)


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#            ROTATION VECTOR
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def RotationVector2RotationMatrix(rotationVector):
    r"""rotaton matrix from rotation vector, see appendix B in [Simo1988]; computed in C++ by exudyn.cUtilities.RotationVector2RotationMatrix

    Args:
        3D rotation vector as list or np.array

    Returns:
        3x3 rotation matrix as np.array

    Note:
        gets inaccurate for very large rotations, $\phi \\gg 2*\pi$
    """
    return cu.RotationVector2RotationMatrix(rotationVector)


def RotationMatrix2RotationVector(rotationMatrix):
    """compute rotation vector from rotation matrix; computed in C++ by exudyn.cUtilities.RotationMatrix2RotationVector

    Args:
        3x3 rotation matrix as list of lists or as np.array

    Returns:
        vector of 3 components of rotation vector as np.array
    """
    return cu.RotationMatrix2RotationVector(rotationMatrix)
    
    # # compute a  rotation vector from given rotation matrix according to 
    # # 2015 - Sonneville - A geometrical local frame approach for flexible multibody systems, p45
    # if np.linalg.norm(rotationMatrix - np.eye(3)) == 0.:
    #     rotationVector = np.zeros(3)
    # else:
    #     theta = np.arccos(0.5*(np.trace(rotationMatrix)-1))
    #     if abs(theta) < np.pi and abs(theta) > 0:
    #         logR = (theta/(2*np.sin(theta)))*(rotationMatrix - np.transpose(rotationMatrix))
    #         rotationVector = Skew2Vec(logR)
    #     else:
    #         rotationVector = np.zeros(3)

    # return rotationVector


def ComputeRotationAxisFromRotationVector(rotationVector):
    """compute rotation axis from given rotation vector; computed in C++ by exudyn.cUtilities.ComputeRotationAxisFromRotationVector

    Args:
        3D rotation vector as np.array

    Returns:
        3D vector as np.array representing the rotation axis
    """
    return cu.ComputeRotationAxisFromRotationVector(rotationVector)


def RotationVector2G(rotationVector):
    r"""G-matrix of the rotation vector as the Lie group node NodeRigidBodyRotVecLG uses it, whose velocity coordinates are the local angular velocity: $\tomega = \Gm \LU{b}{\tomega}$, so G is the rotation matrix

    Args:
        vector of rotation vector (len=3) as list or np.array

    Returns:
        3x3 matrix G as np.array
    """
    return RotationVector2RotationMatrix(rotationVector)

def RotationVector2GLocal(rotationVector):
    r"""local G-matrix of the rotation vector as the Lie group node NodeRigidBodyRotVecLG uses it, whose velocity coordinates are the local angular velocity: the unit matrix

    Args:
        vector of rotation vector (len=3) as list or np.array

    Returns:
        3x3 matrix G as np.array
    """
    return np.eye(3)



#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#            TAIT BRYAN ANGLES
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

def RotXYZ2RotationMatrix(rot):
    """compute rotation matrix from consecutive xyz [Rots](#Rot) (Tait-Bryan angles); A=Ax*Ay*Az; rot=[rotX, rotY, rotZ]; computed in C++ by exudyn.cUtilities.RotXYZ2RotationMatrix

    Args:
        3D vector of Tait-Bryan rotation parameters [X,Y,Z] in radiant

    Returns:
        3x3 rotation matrix as np.array
    """
    return cu.RotXYZ2RotationMatrix(rot)

def RotationMatrix2RotXYZ(rotationMatrix):
    """convert rotation matrix to xyz Euler angles (Tait-Bryan angles);  A=Ax*Ay*Az;; computed in C++ by exudyn.cUtilities.RotationMatrix2RotXYZ

    Args:
        3x3 rotation matrix as list of lists or np.array

    Returns:
        vector of Tait-Bryan rotation parameters [X,Y,Z] (in radiant) as np.array

    Note:
        due to gimbal lock / singularity at rot[1] = pi/2, -pi/2, ... the reconstruction of
        `RotationMatrix2RotXYZ( RotXYZ2RotationMatrix(rot) )` may fail, but
        `RotXYZ2RotationMatrix( RotationMatrix2RotXYZ( RotXYZ2RotationMatrix(rot) ) )` works always
    """
    return cu.RotationMatrix2RotXYZ(rotationMatrix)

# #OLD, problems at rot[1]=pi/2: rotation represents different rotation matrix
# def RotationMatrix2RotXYZ(rotationMatrix):
#     R=np.array(rotationMatrix)
#     #rot=np.array([0,0,0])
#     rot=[0,0,0]
#     rot[0] = np.arctan2(-R[1,2], R[2,2])
#     rot[1] = np.arctan2(R[0,2], np.sqrt(abs(1. - R[0,2] * R[0,2]))) #fabs for safety, if small round up error in rotation matrix ...
#     rot[2] = np.arctan2(-R[0,1], R[0,0])
#     return np.array(rot);


def RotXYZ2G(rot):
    r"""compute (global-frame) G-matrix for xyz Euler angles (Tait-Bryan angles) ($\LU{0}{\Gm} = \partial \LU{0}{\tomega}  / \partial \dot \ttheta$); computed in C++ by exudyn.cUtilities.RotXYZ2G

    Args:
        3D vector of Tait-Bryan rotation parameters [X,Y,Z] in radiant

    Returns:
        3x3 matrix G as np.array
    """
    return cu.RotXYZ2G(rot)

def RotXYZ2G_t(rot, rot_t):
    r"""compute time derivative of (global-frame) G-matrix for xyz Euler angles (Tait-Bryan angles) ($\LU{0}{\Gm} = \partial \LU{0}{\tomega}  / \partial \dot \ttheta$); computed in C++ by exudyn.cUtilities.RotXYZ2G_t

    Args:
        rot: 3D vector of Tait-Bryan rotation parameters [X,Y,Z] in radiant
        rot_t: 3D vector of time derivative of Tait-Bryan rotation parameters [X,Y,Z] in radiant/s

    Returns:
        3x3 matrix G_t as np.array
    """
    return cu.RotXYZ2G_t(rot, rot_t)


def RotXYZ2GLocal(rot):
    r"""compute local (body-fixed) G-matrix for xyz Euler angles (Tait-Bryan angles) ($\LU{b}{\Gm} = \partial \LU{b}{\tomega}  / \partial \ttheta_t$); computed in C++ by exudyn.cUtilities.RotXYZ2GLocal

    Args:
        3D vector of Tait-Bryan rotation parameters [X,Y,Z] in radiant

    Returns:
        3x3 matrix GLocal as np.array
    """
    return cu.RotXYZ2GLocal(rot)

def RotXYZ2GLocal_t(rot, rot_t):
    r"""compute time derivative of (body-fixed) G-matrix for xyz Euler angles (Tait-Bryan angles) ($\LU{b}{\Gm} = \partial \LU{b}{\tomega}  / \partial \ttheta_t$); computed in C++ by exudyn.cUtilities.RotXYZ2GLocal_t

    Args:
        rot: 3D vector of Tait-Bryan rotation parameters [X,Y,Z] in radiant
        rot_t: 3D vector of time derivative of Tait-Bryan rotation parameters [X,Y,Z] in radiant/s

    Returns:
        3x3 matrix GLocal_t as np.array
    """
    return cu.RotXYZ2GLocal_t(rot, rot_t)






def AngularVelocity2RotXYZ_t(angularVelocity, rotation):
    """compute time derivatives of angles RotXYZ from (global) angular velocity vector and given rotation; computed in C++ by exudyn.cUtilities.AngularVelocity2RotXYZ_t

    Args:
        angularVelocity: global angular velocity vector as list or np.array
        rotation: 3D vector of Tait-Bryan rotation parameters [X,Y,Z] in radiant

    Returns:
        time derivative of vector of Tait-Bryan rotation parameters [X,Y,Z] (in radiant) as np.array; at the singularity |cos(rotation[1])| < 1e-14 a ValueError is raised
    """
    return cu.AngularVelocity2RotXYZ_t(angularVelocity, rotation)
  
    
def RotXYZ2EulerParameters(alpha):
    """compute four Euler parameters from given RotXYZ angles, see [Henderson1977]; computed in C++ by exudyn.cUtilities.RotXYZ2EulerParameters

    Args:
        alpha: 3D vector as np.array containing RotXYZ angles

    Returns:
        4D vector as np.array containing four Euler parameters
        entry zero of output represent the scalar part of Euler parameters
    """
    return cu.RotXYZ2EulerParameters(alpha)


#%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#            Euler ANGLES
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

@docmeta(author='Martin Sereinig')
def RotationMatrix2RotZYZ(rotationMatrix, flip=False):
    """convert rotation matrix to zyz Euler angles;  A=Az*Ay*Az;; computed in C++ by exudyn.cUtilities.RotationMatrix2RotZYZ

    Args:
        rotationMatrix: 3x3 rotation matrix as list of lists or np.array
        flip:           argument to choose first Euler angle to be in quadrant 2 or 3.

    Returns:
        vector of Euler rotation parameters [Z,Y,Z] (in radiant) as np.array

    Note:
        tested (compared with Robotics, Vision and Control book of P. Corke)
    """
    return cu.RotationMatrix2RotZYZ(rotationMatrix, flip)



#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def RotationMatrixX(angleRad):
    """compute rotation matrix w.r.t. X-axis (first axis); computed in C++ by exudyn.cUtilities.RotationMatrixX

    Args:
        angle around X-axis in radiant

    Returns:
        3x3 rotation matrix as np.array
    """
    return cu.RotationMatrixX(angleRad)

def RotationMatrixY(angleRad):
    """compute rotation matrix w.r.t. Y-axis (second axis); computed in C++ by exudyn.cUtilities.RotationMatrixY

    Args:
        angle around Y-axis in radiant

    Returns:
        3x3 rotation matrix as np.array
    """
    return cu.RotationMatrixY(angleRad)

def RotationMatrixZ(angleRad):
    """compute rotation matrix w.r.t. Z-axis (third axis); computed in C++ by exudyn.cUtilities.RotationMatrixZ

    Args:
        angle around Z-axis in radiant

    Returns:
        3x3 rotation matrix as np.array
    """
    return cu.RotationMatrixZ(angleRad)

def RotationMatrix2D(angleRad):
    """compute 2D rotation matrix; computed in C++ by exudyn.cUtilities.RotationMatrix2D

    Args:
        angle around out-of-plane axis in radiant

    Returns:
        2x2 rotation matrix as np.array
    """
    return cu.RotationMatrix2D(angleRad)

    
#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#functions for homogeneous transformations (HT)
def HomogeneousTransformation(A, r):
    """compute [HT](#HT) matrix from rotation matrix A and translation vector r, as a 4x4 numpy array;
    exudyn.HT is the C++ class of the same transformation, faster in products, inverses and transformed points:
    exudyn.HT(rotation=A, translation=r) (#2780)
    """
    T = np.zeros((4,4))
    T[0:3,0:3] = A
    T[0:3,3] = r
    T[3,3] = 1
    return T


def HTtranslate(r):
    """[HT](#HT) for translation with vector r
    """
    T = np.eye(4)
    T[0:3,3] = r
    return T

def HTtranslateX(x):
    """[HT](#HT) for translation along x axis with value x
    """
    T = np.eye(4)
    T[0,3] = x
    return T

def HTtranslateY(y):
    """[HT](#HT) for translation along y axis with value y
    """
    T = np.eye(4)
    T[1,3] = y
    return T

def HTtranslateZ(z):
    """[HT](#HT) for translation along z axis with value z
    """
    T = np.eye(4)
    T[2,3] = z
    return T

def HT0():
    """identity [HT](#HT):
    """
    return np.eye(4)

def HTrotateX(angle):
    """[HT](#HT) for rotation around axis X (first axis)
    """
    T = np.eye(4)
    T[0:3,0:3] = RotationMatrixX(angle)
    return T
    
def HTrotateY(angle):
    """[HT](#HT) for rotation around axis X (first axis)
    """
    T = np.eye(4)
    T[0:3,0:3] = RotationMatrixY(angle)
    return T
    
def HTrotateZ(angle):
    """[HT](#HT) for rotation around axis X (first axis)
    """
    T = np.eye(4)
    T[0:3,0:3] = RotationMatrixZ(angle)
    return T

def HT2translation(T):
    """return translation part of [HT](#HT); T is a 4x4 array or an exudyn.HT
    """
    return np.asarray(T)[0:3,3]

def HT2rotationMatrix(T):
    """return rotation matrix of [HT](#HT); T is a 4x4 array or an exudyn.HT
    """
    return np.asarray(T)[0:3,0:3]

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def InverseHT(T):
    """return inverse [HT](#HT) such that inv(T)*T = np.eye(4); T is a 4x4 array or an exudyn.HT
    """
    T = np.asarray(T)
    Tinv = np.eye(4)
    Ainv = T[0:3,0:3].T #inverse rotation part
    Tinv[0:3,0:3] = Ainv
    r = T[0:3,3]        #translation part
    Tinv[0:3,3]  = -Ainv @ r       #inverse translation part
    return Tinv

################################################################################
#Test (compared with Robotcs, Vision and Control book of P. Corke:
#T=HTtranslate([1,0,0]) @ HTrotateX(np.pi/2) @ HTtranslate([0,1,0])
#exu.Print("T=",T.round(8))
#
#R = RotationMatrixZ(0.1) @ RotationMatrixY(0.2) @ RotationMatrixZ(0.3) 
#exu.Print("R=",R.round(4))

################################################################################

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#functions for 6x6 coordinate transformation matrices (\ac{T66}), see Featherstone / Handbook of robotics \cite{Siciliano2016}
def RotationX2T66(angle):
    """compute 6x6 coordinate transformation matrix for rotation around X axis; output: first 3 components for rotation, second 3 components for translation! See Featherstone / Handbook of robotics [Siciliano2016]
    """
    c = cos(angle);
    s = sin(angle);
    return np.array(
        [[1,  0,  0,  0,  0,  0],
         [0,  c, -s,  0,  0,  0],
         [0,  s,  c,  0,  0,  0],
         [0,  0,  0,  1,  0,  0],
         [0,  0,  0,  0,  c, -s],
         [0,  0,  0,  0,  s,  c]])

def RotationY2T66(angle):
    """compute 6x6 transformation matrix for rotation around Y axis; output: first 3 components for rotation, second 3 components for translation
    """
    c = cos(angle);
    s = sin(angle);
    return np.array(
        [[c,  0,  s,  0,  0,  0],
         [0,  1,  0,  0,  0,  0],
         [-s, 0,  c,  0,  0,  0],
         [0,  0,  0,  c,  0,  s],
         [0,  0,  0,  0,  1,  0],
         [0,  0,  0, -s,  0,  c]])

def RotationZ2T66(angle):
    """compute 6x6 transformation matrix for rotation around Z axis; output: first 3 components for rotation, second 3 components for translation
    """
    c = cos(angle);
    s = sin(angle);
    return np.array(
        [[ c, -s,  0,  0,  0,  0],
         [ s,  c,  0,  0,  0,  0],
         [ 0,  0,  1,  0,  0,  0],
         [ 0,  0,  0,  c, -s,  0],
         [ 0,  0,  0,  s,  c,  0],
         [ 0,  0,  0,  0,  0,  1]])

def Translation2T66(translation3D):
    """compute 6x6 transformation matrix for translation according to 3D vector translation3D; output: first 3 components for rotation, second 3 components for translation!
    """
    t = translation3D
    return np.array(
        [[    1,    0,    0,  0,  0,  0],
         [    0,    1,    0,  0,  0,  0],
         [    0,    0,    1,  0,  0,  0],
         [    0, t[2],-t[1],  1,  0,  0],
         [-t[2],    0, t[0],  0,  1,  0],
         [ t[1],-t[0],    0,  0,  0,  1]])

def TranslationX2T66(translation):
    """compute 6x6 transformation matrix for translation along X axis; output: first 3 components for rotation, second 3 components for translation!
    """
    return Translation2T66([translation,0,0])

def TranslationY2T66(translation):
    """compute 6x6 transformation matrix for translation along Y axis; output: first 3 components for rotation, second 3 components for translation!
    """
    return Translation2T66([0,translation,0])

def TranslationZ2T66(translation):
    """compute 6x6 transformation matrix for translation along Z axis; output: first 3 components for rotation, second 3 components for translation!
    """
    return Translation2T66([0,0,translation])

def T66toRotationTranslation(T66):
    """convert 6x6 coordinate transformation (Plücker transform) into rotation and translation

    Args:
        T66 given as  6x6 numpy array

    Returns:
        [A, v] with 3x3 rotation matrix A and 3D translation vector v
    """
    A = T66[0:3,0:3]
    v = Skew2Vec(T66[3:6,0:3]@A.T) #this leads to identical backtransformation
    return [A, v] 

def InverseT66toRotationTranslation(T66):
    """convert inverse 6x6 coordinate transformation (Plücker transform) into rotation and translation

    Args:
        inverse T66 given as  6x6 numpy array

    Returns:
        [A, v] with 3x3 rotation matrix A and 3D translation vector v
    """
    A = (T66[0:3,0:3]).T
    v = -Skew2Vec(A@T66[3:6,0:3])
    return [A, v] 

def RotationTranslation2T66(A, v):
    """convert rotation and translation into 6x6 coordinate transformation (Plücker transform)

    Args:
        A: 3x3 rotation matrix A
        v: 3D translation vector v

    Returns:
        return 6x6 transformation matrix 'T66'
    """
    return np.block([
        [A, np.zeros((3,3))], 
        [Skew(v)@A, A]]) 

def RotationTranslation2T66Inverse(A, v):
    """convert rotation and translation into INVERSE 6x6 coordinate transformation (Plücker transform)

    Args:
        A: 3x3 rotation matrix A
        v: 3D translation vector v

    Returns:
        return 6x6 transformation matrix 'T66'
    """
    return np.block([
        [A.T, np.zeros((3,3))], 
        [-A.T@Skew(v), A.T]]) 

def T66Inverse(T66):
    """compute inverse of 6x6 coordinate transformation (Plücker transform)

    Args:
        T66: 6x6 coordinate transformation (Plücker transform)

    Returns:
        return inverse 6x6 transformation matrix 'T66'

    Note:
        Skew(A@v) = A@Skew(v)@A.T; v=ApB: -BRA@Skew(ApB) = Skew(BpA)@BRA
    """
    A = T66[0:3,0:3] #BRA in Handbook of robotics
    v = Skew2Vec(T66[3:6,0:3]@A.T) #v=BpA in in Handbook of robotics ==> ApB=-BRA.T@BpA = -A.T@v
        
    return np.block([
        [         A.T, np.zeros((3,3))], 
        [-A.T@Skew(v), A.T            ]])
# #identical (using an inverse representation of v):
#     A = T66[0:3,0:3] #BRA in Handbook of robotics
#     v = -Skew2Vec(A.T @ T66[3:6,0:3]) #v=ApB in in Handbook of robotics ==> BpA=-BRA@ApB = -A@v
        
#     return np.block([
#         [A.T, np.zeros((3,3))], 
#         [A.T@Skew(A@v), A.T]])

def T66toHT(T66):
    """convert 6x6 coordinate transformation (Plücker transform) into 4x4 homogeneous transformation; NOTE that the homogeneous transformation is the inverse of what is computed in function pluho() of Featherstone

    Args:
        T66 given as 6x6 numpy array

    Returns:
        homogeneous transformation (4x4 numpy array)
    """
    A = T66[0:3,0:3]
    T = np.zeros((4,4))
    T[0:3,0:3] = A
    T[0:3,3] = Skew2Vec(T66[3:6,0:3] @ A.T)
    T[3,3] = 1
    return T

def HT2T66Inverse(T):
    """convert 4x4 homogeneous transformation into 6x6 coordinate transformation (Plücker transform); NOTE that the homogeneous transformation is the inverse of what is computed in function pluho() of Featherstone

    Args:
        T: 4x4 homogeneous transformation (numpy array or exudyn.HT)

    Returns:
        T66 (6x6 numpy array)
    """
    T = np.asarray(T)
    A = T[0:3,0:3].T 
    v = T[0:3,3]
    return np.block([
        [A, np.zeros((3,3))],
        [-A@Skew(v), A]])

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#inertia 6D functions

def InertiaTensor2Inertia6D(inertiaTensor):
    """convert a 3x3 matrix (list or numpy array) into a list with 6 inertia components, sorted as J00, J11, J22, J12, J02, J01
    """
    J = np.array(inertiaTensor)
    return [J[0,0], J[1,1], J[2,2],  J[1,2], J[0,2], J[0,1]]

def Inertia6D2InertiaTensor(inertia6D):
    """convert a list or numpy array with 6 inertia components (sorted as [J00, J11, J22, J12, J02, J01]) (list or numpy array) into a 3x3 matrix (np.array)
    """
    J = inertia6D
    return np.array([[J[0],J[5],J[4]],
                     [J[5],J[1],J[3]],
                     [J[4],J[3],J[2]]])


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class TreeLink:
    """helper class for CreateKinematicTree, representing a link on a joint within a kinematic tree

    Example:
        link3 = TreeLink(linkInertia = InertiaCuboid(2800, [0.25,0.08,0.08]).Translated([0.125,0,0]),
                         jointType = exu.JointType.RevoluteZ,
                         parent = 1,
                         graphicsDataList = [graphics.Brick(centerPoint=[0.125,0,0], size=[0.25,0.08,0.08],
                                                            color=graphics.color.blue)],
                         )
    """
    def __init__(self, linkInertia,
                 jointType=exu.JointType.RevoluteZ,
                 jointHT=None,
                 parent=None,
                 PDcontrol=None,
                 graphicsDataList=None):
        """a link of a kinematic tree and the joint that connects it to its parent

        Args:
            linkInertia: RigidBodyInertia class, containing mass, inertia, and COM, in the frame of this link's joint
            jointType: the joint between the parent and this link, an exu.JointType: RevoluteX, RevoluteY, RevoluteZ (a rotation about the local axis) or PrismaticX, PrismaticY, PrismaticZ (a translation along it); the axis is that of the joint frame given by jointHT
            jointHT: transformation from previous link to this link's joint, an exu.HT or a 4x4 matrix; None for the identity
            parent: index to parent link; if parent link is ground, use -1; if all parents in a serial kinematic tree are None, parent indices are computed automatically
            PDcontrol: None, or a tuple (P, D) of the proportional and the derivative gain of the joint control
            graphicsDataList: list of graphics data of the link, in the frame of its joint; None automatically adds a suitable graphical object from next joint to this joint; use empty list [] to add no graphics for link
        """
        self.jointType = jointType
        self.linkInertia = linkInertia
        self.jointHT = exu.HT() if jointHT is None else exu.HT(jointHT) #an exu.HT (#2824)
        self.parent = parent
        self.PDcontrol = PDcontrol
        self.graphicsDataList = graphicsDataList


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the inertia with numbers or with exudyn.symbolic values (#3159): symbolic values are kept as numpy arrays of
#exudyn.symbolic.Real components, so that every component is an expression of the named variables, and the products are
#formed component by component - an operation of a number array with a symbolic Real gives an esym.Matrix otherwise
def _IsSymbolic(x):
    """true, if x or one of its components is an exudyn.symbolic value"""
    if isinstance(x, (exu.symbolic.Real, exu.symbolic.Vector, exu.symbolic.Matrix)):
        return True
    if isinstance(x, np.ndarray):
        return x.dtype == object and any(isinstance(v, exu.symbolic.Real) for v in x.flat)
    if isinstance(x, (list, tuple)):
        return any(_IsSymbolic(v) for v in x)
    return False

def _InertiaArray(x):
    """a float array of numbers, or an object array of the components of symbolic values"""
    if isinstance(x, exu.symbolic.Matrix):
        return np.array([[x.Get(i, j) for j in range(x.NumberOfColumns())] for i in range(x.NumberOfRows())], dtype=object)
    if isinstance(x, exu.symbolic.Vector):
        return np.array([x[i] for i in range(len(x))], dtype=object)
    if _IsSymbolic(x):
        return np.array([_InertiaArray(v) if isinstance(v, (list, tuple, np.ndarray)) else v for v in x], dtype=object)
    return np.array(x, dtype=float)

def _Scaled(factor, x):
    """factor times the array x, component by component for symbolic values"""
    x = _InertiaArray(x)
    if not (_IsSymbolic(factor) or _IsSymbolic(x)):
        return factor*x
    return np.array([factor*v for v in x.flat], dtype=object).reshape(x.shape)

def _Numbers(x):
    """the values of numbers or symbolic values, for the checks and the drawing"""
    if isinstance(x, exu.symbolic.Real):
        return x.Evaluate()
    if isinstance(x, (list, tuple, np.ndarray)):
        return np.array([_Numbers(v) for v in x], dtype=float) if np.ndim(x) <= 1 else np.array([_Numbers(v) for v in x], dtype=float)
    return x

def _ParallelAxis(mass, com):
    """mass Skew(com)^T Skew(com), the term of the parallel axis theorem"""
    if not (_IsSymbolic(mass) or _IsSymbolic(com)):
        return mass*np.dot(Skew(com).transpose(), Skew(com))
    c = _InertiaArray(com)
    S = np.array([[0, -c[2], c[1]], [c[2], 0, -c[0]], [-c[1], c[0], 0]], dtype=object)
    return _Scaled(mass, np.dot(S.transpose(), S))


class RigidBodyInertia:
    """helper class for rigid body inertia (see also derived classes Inertia...).
    Provides a structure to define mass, inertia and center of mass (COM) of a rigid body.
    The inertia tensor and center of mass must correspond when initializing the body!

    Note:
        in the default mode, inertiaTensorAtCOM = False, the inertia tensor must be provided with respect to the reference point; otherwise, it is given at COM; internally, the inertia tensor is always with respect to the reference point, not w.r.t. to COM!
        The mass, the inertia tensor and the center of mass may be exudyn.symbolic values - expressions of named variables, e.g. of mbs.symbolicVariables -, also through the shapes, InertiaCuboid(density=rho, sideLengths=[L, 0.1, 0.1]); the inertia tensor and the center of mass are then numpy arrays of exudyn.symbolic.Real, their checks use the present values (#3159)

    Example:
        i0 = RigidBodyInertia(10,np.diag([1,2,3]))
        i1 = i0.Rotated(RotationMatrixX(np.pi/2))
        i2 = i1.Translated([1,0,0])
    """
    def __init__(self, mass=0, inertiaTensor=np.zeros([3,3]), com=np.zeros(3), inertiaTensorAtCOM = False):
        """initialize RigidBodyInertia with scalar mass, 3x3 inertiaTensor (w.r.t. reference point!!!) and center of mass com

        Args:
            mass: mass of rigid body (dimensions need to be consistent, should be in SI-units)
            inertiaTensor: tensor given w.r.t. reference point, NOT w.r.t. center of mass!
            com: center of mass relative to reference point, in same coordinate system as inertiaTensor
            inertiaTensorAtCOM: bool flag: if False (default), the inertiaTensor has to be provided w.r.t. the reference point; if True, it has to be provided at the center of mass
        """
        
        if not isinstance(inertiaTensorAtCOM, bool) and not isinstance(inertiaTensorAtCOM, int): 
            raise ValueError('RigidBodyInertia: inertiaTensorAtCOM must be bool or int (0/1), but received '+str(inertiaTensorAtCOM))
        inertiaTensor = _InertiaArray(inertiaTensor) #numbers, or the components of symbolic values (#3159)
        com = _InertiaArray(com)
        if inertiaTensor.shape != (3,3): #shape is a tuple
            raise ValueError('RigidBodyInertia: inertiaTensor must have shape (3,3), but received '+str(inertiaTensor.shape))
        if com.shape != (3,): #shape is a tuple
            raise ValueError('RigidBodyInertia: com must have 3 components, but received '+str(com.shape))

        #default values for graphics
        self._nTilesGraphics = 16       #for spheres; for cylinders factor is multiplied by 2
        self._roundnessGraphics = 0.    #for InertiaCuboid, make it round

        self.data = {'type':'RigidBodyInertia'} #special data, like radius, etc. (used for drawing)
        
        #further checks if inertia tensor makes sense, with the present values of symbolic ones...
        inertiaValues = _Numbers(inertiaTensor)
        Ix = inertiaValues[0,0]
        Iy = inertiaValues[1,1]
        Iz = inertiaValues[2,2]
        if (Ix + Iy < Iz) or (Ix + Iz < Iy) or (Iy + Iz < Ix):
            exu.diagnostics.Warn('rigidBody.inertiaTriangleInequality', 'RigidBodyInertia: inertiaTensor does not fulfill triangle inequality! This may lead to unphysical and numerically unstable results!')

        norm = cMath.norm(inertiaValues)
        if norm != 0: #in case of mass point, this shall be possible
            if cMath.norm(inertiaValues - inertiaValues.T)/norm > 1e-14:
                exu.diagnostics.Warn('rigidBody.inertiaUnsymmetric', 'RigidBodyInertia: inertiaTensor seems to be unsymmetric; This may lead to unphysical and numerically unstable results!')
            
        self.mass = mass
        self.inertiaTensor = inertiaTensor
        self.com = com
        if inertiaTensorAtCOM:
            self.inertiaTensor = self.inertiaTensor + _ParallelAxis(self.mass, self.com)
        
    def __add__(self, otherBodyInertia):
        """add (+) operator allows adding another inertia information with SAME local coordinate system and reference point!
        only inertias with same center of rotation can be added!

        Example:
            J = InertiaSphere(2,0.1) + InertiaRodX(1,2)
        """
        sumMass = self.mass + otherBodyInertia.mass
        return RigidBodyInertia(mass=sumMass,
                                inertiaTensor = self.inertiaTensor + otherBodyInertia.inertiaTensor,
                                com=_Scaled(1./sumMass, _Scaled(self.mass, self.com) + _Scaled(otherBodyInertia.mass, otherBodyInertia.com)))

    def __iadd__(self, otherBodyInertia):
        """+= operator allows adding another inertia information with SAME local coordinate system and reference point!
        only inertias with same center of rotation can be added!

        Example:
            J = InertiaSphere(2,0.1)
            J += InertiaRodX(1,2)
        """
        self = self + otherBodyInertia
        return self
        
    def SetWithCOMinertia(self, mass, inertiaTensorCOM, com):
        """set RigidBodyInertia with scalar mass, 3x3 inertiaTensor (w.r.t. com) and center of mass com

        Args:
            mass: mass of rigid body (dimensions need to be consistent, should be in SI-units)
            inertiaTensorCOM: tensor given w.r.t. reference point, NOT w.r.t. center of mass!
            com: center of mass relative to reference point, in same coordinate system as inertiaTensor
        """
        inertiaTensorCOM = _InertiaArray(inertiaTensorCOM)
        com = _InertiaArray(com)
        if inertiaTensorCOM.shape != (3,3): #shape is a tuple
            raise ValueError('RigidBodyInertia: inertiaTensorCOMmust have shape (3,3), but received '+str(inertiaTensorCOM.shape))
        if com.shape != (3,): #shape is a tuple
            raise ValueError('RigidBodyInertia: com must have 3 components, but received '+str(com.shape))
        self.mass = mass
        self.com = com
        self.inertiaTensor = inertiaTensorCOM + _ParallelAxis(self.mass, self.com)
        
        
    def Inertia(self):
        """returns 3x3 inertia tensor with respect to chosen reference point (not necessarily COM)
        """
        return self.inertiaTensor

    def InertiaCOM(self):
        """returns 3x3 inertia tensor with respect to COM
        """
        return self.inertiaTensor - _ParallelAxis(self.mass, self.com)

    def COM(self):
        """returns center of mass (COM) w.r.t. chosen reference point
        """
        return self.com

    def Mass(self):
        """returns mass
        """
        return self.mass

    def Translated(self, vec):
        r"""returns a RigidBodyInertia with center of mass com shifted by vec; $\ra$ transforms the returned inertiaTensor to the new center of rotation
        """
        #transform inertia to com=[0,0,0]
        inertiaCOM = self.inertiaTensor - _ParallelAxis(self.mass, self.com)
        try:
            newCOM = self.com + _InertiaArray(vec)
        except (ValueError, TypeError):
            raise ValueError("ERROR in RigidBodyInertia.Translated(vec): vec must be a vector with 3 components")
        inertiaCOM = inertiaCOM + _ParallelAxis(self.mass, newCOM)
        rbi = RigidBodyInertia(mass=self.mass, 
                               inertiaTensor=inertiaCOM,
                               com=newCOM)
        rbi.data.update(self.data)
        if 'HT' in self.data:
            rbi.data['HT'] = self.data['HT'] @ HTtranslate(_Numbers(vec))
        else:
            rbi.data['HT'] = HTtranslate(_Numbers(vec))
        return rbi

    def Rotated(self, rot):
        """returns a RigidBodyInertia rotated by 3x3 rotation matrix rot, such that for a given J, the new inertia tensor reads Jnew = rot*J*rot.T

        Note:
            only allowed if COM=0 !
        """
        if cMath.norm(_Numbers(self.com)) != 0:
            raise ValueError('RigidBodyInertia.Rotated: only allowed in case of com=0; use the inertia at the center of mass')
        try:
            inertia = np.dot(np.array(rot),np.dot(self.inertiaTensor,rot.transpose()))
        except (ValueError, TypeError, AttributeError):
            raise ValueError("ERROR in RigidBodyInertia.Rotated(rot): rot must be a 3x3 rotation matrix")
        return RigidBodyInertia(mass=self.mass, 
                                inertiaTensor=inertia,
                                com=self.com)

    def Transformed(self, HT):
        """return rigid body inertia transformed by homogeneous transformation HT
        """
        A = HT2rotationMatrix(HT)
        v = HT2translation(HT)
        
        inertiaCOM = self.inertiaTensor - _ParallelAxis(self.mass, self.com)
        inertiaCOM = A @ inertiaCOM @ A.T #tested with general rigid body and shifted reference point

        newCOM = A @ self.com + v

        inertiaCOM = inertiaCOM + _ParallelAxis(self.mass, newCOM)
        rbi = RigidBodyInertia(mass=self.mass, 
                                inertiaTensor=inertiaCOM,
                                com=newCOM)
        rbi.data.update(self.data)
        if 'HT' in self.data:
            rbi.data['HT'] = self.data['HT'] @ HT
        else:
            rbi.data['HT'] = HT
        return rbi
    
    def GetInertia6D(self):
        """get vector with 6 inertia components (Jxx, Jyy, Jzz, Jyz, Jxz, Jxy) w.r.t. to reference point (not necessarily the COM), as needed in ObjectRigidBody
        """
        return InertiaTensor2Inertia6D(self.inertiaTensor)
        # J = self.inertiaTensor
        # return [J[0][0], J[1][1], J[2][2],  J[1][2], J[0][2], J[0][1]]

    def GetTypeName(self):
        """which returns str of type ('InertiaCylinder', 'InertiaCuboid', ...)
        """
        return self.__class__.__name__

    def GetSpecialData(self):
        """returns dictionary with further data of inertia, like cylinder radius, etc.
        """
        return self.data


    def GetGraphics(self, color, nTiles=None, roundness=None):
        """get graphicsData object from inertia; this simplifies the rigid body creation process and allows to check for consistency; currently does not include HT-rotations!
        """
    
        color0 = color
        if color[0] == -1:
            color0 = graphics.color.defaultBody #default body color; otherwise not visible
        
        nTiles = self._nTilesGraphics if nTiles is None else nTiles
        roundness = self._roundnessGraphics if roundness is None else roundness

        com = _Numbers(self.COM()) #the present values of symbolic ones (#3159)
        typeName = self.data['type']
        #++++++++++++++++++++++++++++++++++++++++++++++
        if typeName == 'InertiaCylinder':
            length=_Numbers(self.data['length'])
            outerRadius=_Numbers(self.data['outerRadius'])
            innerRadius=_Numbers(self.data['innerRadius'])
            axis=self.data['axis']
            axisVector = np.array([0,0,0])
            axisVector[axis] = 1
            gData = graphics.Cylinder(pAxis=-0.5*length*axisVector+com,
                                      vAxis=length*axisVector,
                                      radius=outerRadius,
                                      color=color0,
                                      nTiles=nTiles*2,
                                      radiusInner=innerRadius if innerRadius>0 else None
                                      )
        elif typeName == 'InertiaCuboid':
            sideLengths=_Numbers(self.data['sideLengths'])
            gData = graphics.Brick(centerPoint=com, size=sideLengths, color=color0,
                                   roundness=roundness)
    
        elif typeName == 'InertiaRodX':
            length=_Numbers(self.data['length'])
            gData = graphics.Brick(centerPoint=com, size=[length, length*0.01, length*0.01], 
                                   color=color0, roundness=roundness)
    
        elif typeName == 'InertiaMassPoint':
            mass=_Numbers(self.data['mass'])
            #V=4./3.*np.pi*r**3 => m/rho = V => r
            r = cbrt(mass/2000*0.75/np.pi) #approximation for radius with rho=2000
            gData = graphics.Sphere(point=com, radius=r, nTiles=nTiles, color=color0) #size is not known
    
        elif typeName == 'InertiaSphere':
            radius=_Numbers(self.data['radius'])
            gData = graphics.Sphere(point=com, radius=radius, nTiles=nTiles, color=color0) #size is not known
    
        elif typeName == 'InertiaSphere' or typeName == 'InertiaHollowSphere':
            radius=_Numbers(self.data['radius'])
            gData = graphics.Sphere(point=com, radius=radius, nTiles=nTiles, color=color0) #size is not known

        else:
            return None #signals that no graphics data could be extracted
        return gData


    def __str__(self):
        s = 'mass = ' + str(self.mass)
        s += '\nCOM = ' + str(self.com)
        s += '\ninertiaTensorAtOrigin = \n' + str(self.inertiaTensor)
        s += '\ninertiaTensorAtCOM = \n' + str(self.InertiaCOM())
        return s
    def __repr__(self):
        return str(self)


class InertiaCuboid(RigidBodyInertia):
    """create RigidBodyInertia with moment of inertia and mass of a cuboid with density and side lengths sideLengths along local axes 1, 2, 3; inertia w.r.t. center of mass, com=[0,0,0]

    Example:
        InertiaCuboid(density=1000,sideLengths=[1,0.1,0.1])
    """
    def __init__(self, density, sideLengths):
        """initialize inertia
        """
        L1=sideLengths[0]
        L2=sideLengths[1]
        L3=sideLengths[2]
        newMass=density*L1*L2*L3
        RigidBodyInertia.__init__(self, mass=newMass,
                                  inertiaTensor=_Scaled(newMass/12., np.diag([(L2**2 + L3**2),(L1**2 + L3**2),(L1**2 + L2**2)])),
                                  com=np.zeros(3))
        self.data = {'type':'InertiaCuboid', 'density':density, 'sideLengths':sideLengths}

class InertiaRodX(RigidBodyInertia):
    """create RigidBodyInertia with moment of inertia and mass of a rod with mass m and length L in local 1-direction (x-direction); inertia w.r.t. center of mass, com=[0,0,0]
    """
    def __init__(self, mass, length):
        """initialize inertia with mass and length of rod
        """
        RigidBodyInertia.__init__(self, mass=mass,
                                  inertiaTensor=_Scaled(mass/12., np.diag([0.,length**2,length**2])),
                                  com=np.zeros(3))
        self.data = {'type':'InertiaRodX', 'mass':mass, 'length':length}
        
class InertiaMassPoint(RigidBodyInertia):
    """create RigidBodyInertia with moment of inertia and mass of mass point with given 'mass'; inertia w.r.t. center of mass, com=[0,0,0]; note that the inertia tensor gives zero and cannot be directly used in rigid bodies, however, it can be used to be added to another inertia tensor (e.g. to add unbalance)
    """
    def __init__(self, mass):
        """initialize inertia with mass of point
        """
        RigidBodyInertia.__init__(self, mass=mass,
                                  inertiaTensor=np.zeros([3,3]),
                                  com=np.zeros(3))
        self.data = {'type':'InertiaMassPoint', 'mass':mass}

class InertiaSphere(RigidBodyInertia):
    """create RigidBodyInertia with moment of inertia and mass of sphere with mass and radius; inertia w.r.t. center of mass, com=[0,0,0]
    """
    def __init__(self, mass=None, radius=None, density=None):
        """initialize inertia with mass and radius of sphere
        """
        volume = 4./3. * np.pi * radius**3
        if density is None and mass is not None:
            density = mass / volume if _Numbers(volume)!=0 else 0 #to ignore cases where someone likes to use radius=0
        elif density is not None and mass is None:
            mass = density * volume
        else:
            raise ValueError('InertiaSphere: invalid args provided: either mass is a float number, then density has to be None, or density is a float number, then mass has to be None!')

        J = 2.*mass/5.*radius**2
        RigidBodyInertia.__init__(self, mass=mass,
                                  inertiaTensor=_InertiaArray(np.diag([J,J,J])),
                                  com=np.zeros(3))
        self.data = {'type':'InertiaSphere', 'mass':mass, 'radius':radius, 'density':density, 'volume':volume}
        
class InertiaHollowSphere(RigidBodyInertia):
    """create RigidBodyInertia with moment of inertia and mass of hollow sphere with mass (concentrated at circumference) and radius; inertia w.r.t. center of mass, com=0
    """
    def __init__(self, mass, radius):
        """initialize inertia with mass and (inner==outer) radius of hollow sphere
        """
        J = 2.*mass/3.*radius**2
        RigidBodyInertia.__init__(self, mass=mass,
                                  inertiaTensor=_InertiaArray(np.diag([J,J,J])),
                                  com=np.zeros(3))
        self.data = {'type':'InertiaHollowSphere', 'mass':mass, 'radius':radius}

class InertiaCylinder(RigidBodyInertia):
    """create RigidBodyInertia with moment of inertia and mass of cylinder with density, length and outerRadius; axis defines the orientation of the cylinder axis (0=x-axis, 1=y-axis, 2=z-axis); for hollow cylinder use innerRadius != 0; inertia w.r.t. center of mass, com=[0,0,0]
    """
    def __init__(self, density, length, outerRadius, axis, innerRadius=0):
        """initialize inertia with density, length, outer radius, axis (0=x-axis, 1=y-axis, 2=z-axis) and optional inner radius (for hollow cylinder)
        """
        m = density*length*np.pi*(outerRadius**2-innerRadius**2)
        Jaxis = 0.5*m*(outerRadius**2+innerRadius**2)
        Jtt = 1./12.*m*(3*(outerRadius**2+innerRadius**2)+length**2)

        if axis==0:
            RigidBodyInertia.__init__(self, mass=m,
                                      inertiaTensor=_InertiaArray(np.diag([Jaxis,Jtt,Jtt])),
                                      com=np.zeros(3))
        elif axis==1:
            RigidBodyInertia.__init__(self, mass=m,
                                      inertiaTensor=_InertiaArray(np.diag([Jtt,Jaxis,Jtt])),
                                      com=np.zeros(3))
        elif axis==2:
            RigidBodyInertia.__init__(self, mass=m,
                                      inertiaTensor=_InertiaArray(np.diag([Jtt,Jtt,Jaxis])),
                                      com=np.zeros(3))
        else:
            raise ValueError("InertiaCylinder: axis must be 0, 1 or 2!")

        self.data = {'type':'InertiaCylinder', 
                     'density':density, 'length':length, 'axis':axis, 
                     'outerRadius':outerRadius, 'innerRadius':innerRadius}
        

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class JointAxisFeatures:
    """the drive, limits, backlash and friction of the free axis of a joint, the argument axisFeatures of
    mbs.CreateRevoluteJoint, mbs.CreatePrismaticJoint and mbs.CreateGenericJoint (and of AddJointAxisFeatures); the
    Create function adds the joint coordinate (MarkerBodiesRelativeRotationCoordinate or
    MarkerBodiesRelativeTranslationCoordinate between two bodies, MarkerRelativeRotationCoordinate or
    MarkerRelativeTranslationCoordinate where a rigid marker is given, with a data node continuing the angle), one ObjectConnectorCoordinateSpringDamperExt between it and a ground coordinate for the
    spring-damper, the limits, the backlash and the friction, and an ObjectConnectorCoordinate for the servo constraint;
    the field names are those of the joint, each names the parameter of the item it sets; the values are checked as the
    items check them

    Example:
        #a PD servo with limits and friction: stiffness and damping, the set value in the offset of the connector
        axis = JointAxisFeatures(stiffness=1e3, damping=20., limitsLower=-0.5*pi, limitsUpper=0.5*pi, limitsStiffness=1e5,
                                 limitsDamping=1e2, dynamicFriction=1.5, stickingStiffness=1e4)
        oJoint = mbs.CreateRevoluteJoint(name='hinge', itemNumbers=[oGround, b0], position=[0,0,0], axis=[0,0,1],
                                         axisFeatures=axis)
        oConnector = oJoint.createInfo.axisConnectorNumber #its Force is the torque about the axis
        def PreStepUserFunction(mbs, t):
            mbs.SetObjectParameter(oConnector, 'offset', 0.4*sin(2*pi*t)) #the set angle
            mbs.SetObjectParameter(oConnector, 'velocityOffset', 0.8*pi*cos(2*pi*t))
            return True
        mbs.SetPreStepUserFunction(PreStepUserFunction)
    """
    def __init__(self, stiffness=0., damping=0., offset=0., velocityOffset=0.,
                 limitsLower=None, limitsUpper=None, limitsStiffness=0., limitsDamping=0.,
                 backlash=0., backlashStiffness=0., backlashDamping=0.,
                 impactModel=exu.ContactImpactModel.Linear, restitutionCoefficient=1., minimumImpactVelocity=0.,
                 dynamicFriction=0., staticFriction=0., viscousFriction=0., exponentialDecayStatic=1e-3,
                 frictionProportionalZone=0., stickingStiffness=0., stickingDamping=0.,
                 servoOffsetUserFunction=0, servoOffsetUserFunction_t=0):
        """the features of one joint axis; the joint coordinate q is the angle (revolute) or the translation
        (prismatic) of body 1 or marker 1 relative to body 0 or marker 0, 0 in the reference configuration

        Args:
            stiffness: the stiffness of the axis, acting against q - offset (connector: stiffness)
            damping: the damping of the axis, acting against the velocity of q less velocityOffset (connector: damping)
            offset: the set value of q of the spring-damper, the set value of a PD servo with stiffness and damping, changed e.g. in a PreStepUserFunction by mbs.SetObjectParameter on the connector (connector: offset)
            velocityOffset: the set value of the velocity of q of the damper (connector: velocityOffset)
            limitsLower: the lower limit of q, None for none; a limit on one side only is given by the other None, which the connector gets as -exudyn.cMath.maxFloat (connector: limitStopsLower, useLimitStops)
            limitsUpper: the upper limit of q, None for none; None with limitsLower is exudyn.cMath.maxFloat for the connector (connector: limitStopsUpper)
            limitsStiffness: the contact stiffness of the limits, larger than 0 with limits (connector: limitStopsStiffness)
            limitsDamping: the contact damping of the limits (connector: limitStopsDamping)
            backlash: the width of a play about the offset, 0 for none (connector: backlash)
            backlashStiffness: the contact stiffness of the flanks of the play, larger than 0 with a backlash (connector: backlashStiffness)
            backlashDamping: the contact damping of the flanks (connector: backlashDamping)
            impactModel: the contact law of the limits and the flanks, an exu.ContactImpactModel or 0, 1, 2 (connector: impactModel)
            restitutionCoefficient: the coefficient of restitution of the impact models, 0 < value <= 1 (connector: restitutionCoefficient)
            minimumImpactVelocity: the lower bound of the impact velocity of the impact models (connector: minimumImpactVelocity)
            dynamicFriction: the dry friction force or torque when sliding (connector: dynamicFrictionForce)
            staticFriction: the static friction offset, added to dynamicFriction at rest (connector: staticFrictionOffsetForce)
            viscousFriction: the viscous friction factor when sliding, with dynamicFriction, staticFriction or frictionProportionalZone; alone it is the damping (connector: viscousFrictionFactor)
            exponentialDecayStatic: the velocity of the exponential decay of staticFriction (connector: exponentialDecayStatic)
            frictionProportionalZone: 0 for the bristle model with stickingStiffness (for implicit solvers), else the regularized friction of this velocity zone (connector: frictionProportionalZone)
            stickingStiffness: the stiffness of the bristle model when sticking, larger than 0 with dry friction and frictionProportionalZone=0 (connector: stickingStiffness)
            stickingDamping: the damping of the bristle model when sticking (connector: stickingDamping)
            servoOffsetUserFunction: a function UF(mbs, t, itemNumber, offset) of the set value of q, which adds a servo constraint holding q at UF; its Lagrange multiplier is the drive force or torque; not with limits or backlash (constraint: offsetUserFunction)
            servoOffsetUserFunction_t: the time derivative of servoOffsetUserFunction, for the velocity level of the solvers (constraint: offsetUserFunction_t)
        """
        self.stiffness = stiffness
        self.damping = damping
        self.offset = offset
        self.velocityOffset = velocityOffset
        self.limitsLower = limitsLower
        self.limitsUpper = limitsUpper
        self.limitsStiffness = limitsStiffness
        self.limitsDamping = limitsDamping
        self.backlash = backlash
        self.backlashStiffness = backlashStiffness
        self.backlashDamping = backlashDamping
        self.impactModel = impactModel
        self.restitutionCoefficient = restitutionCoefficient
        self.minimumImpactVelocity = minimumImpactVelocity
        self.dynamicFriction = dynamicFriction
        self.staticFriction = staticFriction
        self.viscousFriction = viscousFriction
        self.exponentialDecayStatic = exponentialDecayStatic
        self.frictionProportionalZone = frictionProportionalZone
        self.stickingStiffness = stickingStiffness
        self.stickingDamping = stickingDamping
        self.servoOffsetUserFunction = servoOffsetUserFunction
        self.servoOffsetUserFunction_t = servoOffsetUserFunction_t
        self.Check('JointAxisFeatures')

    def __repr__(self):
        return 'JointAxisFeatures(' + ', '.join(name + '=' + repr(value) for (name, value) in self.__dict__.items()) + ')'

    def Check(self, where):
        """the checks of the fields, as the items check their parameters: a TypeError for a wrong type, a ValueError
        for a wrong value or combination, naming the field; called by the constructor and by the Create functions"""
        for name in ['stiffness', 'damping', 'offset', 'velocityOffset', 'viscousFriction']:
            if not IsValidRealInt(getattr(self, name)):
                RaiseTypeError(where=where, argumentName=name, received=getattr(self, name), expectedType=ExpectedType.Real)
        for name in ['limitsStiffness', 'limitsDamping', 'backlash', 'backlashStiffness', 'backlashDamping',
                     'minimumImpactVelocity', 'dynamicFriction', 'staticFriction', 'frictionProportionalZone',
                     'stickingStiffness', 'stickingDamping']:
            if not IsValidURealInt(getattr(self, name)):
                RaiseTypeError(where=where, argumentName=name, received=getattr(self, name), expectedType=ExpectedType.UReal)
        if not IsValidPRealInt(self.exponentialDecayStatic):
            RaiseTypeError(where=where, argumentName='exponentialDecayStatic', received=self.exponentialDecayStatic, expectedType=ExpectedType.PReal)
        if not IsValidRealInt(self.restitutionCoefficient) or not (0 < self.restitutionCoefficient <= 1):
            raise ValueError('ERROR in ' + where + ' in argument restitutionCoefficient: expected 0 < restitutionCoefficient <= 1, received ' + str(self.restitutionCoefficient))
        if not (isinstance(self.impactModel, exu.ContactImpactModel) or (IsInteger(self.impactModel) and self.impactModel in (0, 1, 2))):
            RaiseTypeError(where=where, argumentName='impactModel', received=self.impactModel, expectedType='exu.ContactImpactModel or 0, 1, 2')
        for name in ['limitsLower', 'limitsUpper']:
            if getattr(self, name) is not None and not IsValidRealInt(getattr(self, name)):
                RaiseTypeError(where=where, argumentName=name, received=getattr(self, name), expectedType='a real number or None')
        if self.limitsLower is not None and self.limitsUpper is not None:
            if self.limitsLower > self.limitsUpper:
                raise ValueError('ERROR in ' + where + ' in arguments limitsLower and limitsUpper: limitsLower (' + str(self.limitsLower)
                                 + ') must not be larger than limitsUpper (' + str(self.limitsUpper) + ')')
        for name in ['servoOffsetUserFunction', 'servoOffsetUserFunction_t']:
            uf = getattr(self, name)
            if not (uf is None or (IsInteger(uf) and uf == 0) or callable(uf)):
                RaiseTypeError(where=where, argumentName=name, received=uf, expectedType='a Python function or 0')
        if self.HasServo():
            if self.HasLimits():
                raise ValueError('ERROR in ' + where + ' in argument servoOffsetUserFunction: a servo constraint and limits fight at the limit; '
                                 'use a PD servo (stiffness, damping and offset) with limits, or no limits')
            if self.backlash != 0:
                raise ValueError('ERROR in ' + where + ' in argument servoOffsetUserFunction: a servo constraint has no play; '
                                 'a backlash needs the PD servo (stiffness, damping and offset), whose set value the play surrounds')
        elif self.servoOffsetUserFunction_t not in (None, 0):
            raise ValueError('ERROR in ' + where + ' in argument servoOffsetUserFunction_t: it needs servoOffsetUserFunction')
        if self.HasLimits() and self.limitsStiffness == 0:
            raise ValueError('ERROR in ' + where + ' in argument limitsStiffness: limits need a contact stiffness larger than 0')
        if self.backlash != 0 and self.backlashStiffness == 0:
            raise ValueError('ERROR in ' + where + ' in argument backlashStiffness: a backlash needs a contact stiffness of its flanks larger than 0')
        dryFriction = self.dynamicFriction != 0 or self.staticFriction != 0
        if dryFriction and self.frictionProportionalZone == 0 and self.stickingStiffness == 0:
            raise ValueError('ERROR in ' + where + ' in argument stickingStiffness: the bristle friction model (frictionProportionalZone=0) '
                             'needs stickingStiffness larger than 0')
        if self.viscousFriction != 0 and not dryFriction and self.frictionProportionalZone == 0:
            raise ValueError('ERROR in ' + where + ' in argument viscousFriction: the viscous friction acts together with the dry friction '
                             '(dynamicFriction or staticFriction) or with frictionProportionalZone larger than 0; a viscous friction alone is the damping')

    def HasLimits(self):
        """True, if the axis has a limit on one side or on both"""
        return self.limitsLower is not None or self.limitsUpper is not None

    def HasServo(self):
        """True, if the axis has a servo constraint, by servoOffsetUserFunction"""
        return self.servoOffsetUserFunction not in (None, 0)

    def HasConnector(self):
        """True, if the axis needs the ObjectConnectorCoordinateSpringDamperExt: a spring-damper, limits, backlash or
        friction"""
        return (self.stiffness != 0 or self.damping != 0 or self.HasLimits() or self.backlash != 0
                or self.dynamicFriction != 0 or self.staticFriction != 0 or self.viscousFriction != 0)

    def NumberOfDataCoordinates(self):
        """the size of the data node of the connector, 0 if it needs none: 3 for the bristle friction or the limits, 4
        with backlash, 6 with an impact model of the limits or the backlash"""
        stops = self.HasLimits() or self.backlash != 0
        bristle = self.frictionProportionalZone == 0 and (self.dynamicFriction != 0 or self.staticFriction != 0)
        if stops and int(self.impactModel) != 0:
            return 6
        if self.backlash != 0:
            return 4
        return 3 if (stops or bristle) else 0

    def ConnectorParameters(self):
        """the parameters of the ObjectConnectorCoordinateSpringDamperExt of the axis, as a dict, without its markers
        and data node: the one place of the mapping of the fields to the item"""
        parameters = {'stiffness': self.stiffness, 'damping': self.damping, 'offset': self.offset,
                      'velocityOffset': self.velocityOffset,
                      'dynamicFrictionForce': self.dynamicFriction, 'staticFrictionOffsetForce': self.staticFriction,
                      'viscousFrictionFactor': self.viscousFriction, 'exponentialDecayStatic': self.exponentialDecayStatic,
                      'frictionProportionalZone': self.frictionProportionalZone,
                      'stickingStiffness': self.stickingStiffness, 'stickingDamping': self.stickingDamping,
                      'backlash': self.backlash, 'backlashStiffness': self.backlashStiffness,
                      'backlashDamping': self.backlashDamping,
                      'impactModel': self.impactModel, 'restitutionCoefficient': self.restitutionCoefficient,
                      'minimumImpactVelocity': self.minimumImpactVelocity}
        if self.HasLimits():
            lower = -exu.cMath.maxFloat if self.limitsLower is None else self.limitsLower #a limit on one side
            upper = exu.cMath.maxFloat if self.limitsUpper is None else self.limitsUpper
            parameters.update({'useLimitStops': True, 'limitStopsLower': lower, 'limitStopsUpper': upper,
                               'limitStopsStiffness': self.limitsStiffness, 'limitStopsDamping': self.limitsDamping})
        return parameters


def StrNodeType2NodeType(sNodeType):
    """convert string into exudyn.NodeType; call e.g. with 'NodeType.RotationEulerParameters' or 'RotationEulerParameters'

    Note:
        function is not very fast, so should be avoided in time-critical situations
    """
    s = str(sNodeType) #if called with type
    s = s.replace('NodeType.','')
    nodeTypes = exu.NodeType.__members__
    if s in nodeTypes:
        return nodeTypes[s]
    else:
        raise ValueError('StrNodeType2NodeType: no valid NodeType: "'+s+'"')
    # for key in nodeTypes:
    #     if s == str(key) or s == str(nodeTypes[key]):
    #         return int(nodeTypes[key])
    
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def GetRigidBodyNode(nodeType, 
                 position=[0,0,0], 
                 velocity=[0,0,0], 
                 rotationMatrix= [],
                 rotationParameters = [],
                 angularVelocity=[0,0,0]):
    """get node item interface according to nodeType, using initialization with position, velocity, angularVelocity and rotationMatrix

    Args:
        nodeType: a node type according to exudyn.NodeType, or a string of it, e.g., 'NodeType.RotationEulerParameters' (fastest, but additional algebraic constraint equation), 'NodeType.RotationRxyz' (Tait-Bryan angles, singularity for second angle at +/- 90 degrees), 'NodeType.RotationRotationVector' (used for Lie group integration)
        position: reference position as list or numpy array with 3 components (in global/world frame)
        velocity: initial translational velocity as list or numpy array with 3 components (in global/world frame)
        rotationMatrix: 3x3 list or numpy matrix to define reference rotation; use EITHER rotationMatrix=[[...],[...],[...]] (while rotationParameters=[]) or rotationParameters=[...] (while rotationMatrix=[])
        rotationParameters: reference rotation parameters; use EITHER rotationMatrix=[[...],[...],[...]] (while rotationParameters=[]) or rotationParameters=[...] (while rotationMatrix=[])
        angularVelocity: initial angular velocity as list or numpy array with 3 components (in global/world frame)

    Returns:
        returns list containing node number and body number: [nodeNumber, bodyNumber]
    """

    rotationMatrixNew = copy.copy(rotationMatrix)
    if len(rotationMatrixNew) != 0 and len(rotationParameters) != 0:
        raise ValueError('GetRigidBodyNode: either rotationMatrixNew or rotationParameters must empty!')
    if len(rotationMatrixNew) == 0 and len(rotationParameters) == 0:
        rotationMatrixNew=np.eye(3)

    strNodeType = str(nodeType) #works both for nodeType and for strings (if exudyn not available)

    nodeItem = []
    if strNodeType == 'NodeType.RotationEulerParameters':
        if len(rotationParameters) == 0:
            ep0 = RotationMatrix2EulerParameters(rotationMatrixNew)
        else:
            ep0 = rotationParameters
           
        ep_t0 = AngularVelocity2EulerParameters_t(angularVelocity, ep0)
        nodeItem = eii.NodeRigidBodyEP(referenceCoordinates=list(position)+list(ep0),
                                   initialVelocities=list(velocity)+list(ep_t0))       
    elif strNodeType == 'NodeType.RotationRxyz':
        if len(rotationParameters) == 0:
            rot0 = RotationMatrix2RotXYZ(rotationMatrixNew)
        else:
            rot0 = rotationParameters

        rot_t0 = AngularVelocity2RotXYZ_t(angularVelocity, rot0)
        nodeItem = eii.NodeRigidBodyRxyz(referenceCoordinates=list(position)+list(rot0),
                                     initialVelocities=list(velocity)+list(rot_t0))
    elif strNodeType == 'NodeType.RotationRotationVector':
        if len(rotationParameters) == 0:
            #raise ValueError('NodeType.RotationRotationVector not implemented!')
            rot0 = RotationMatrix2RotationVector(rotationMatrixNew)
        else:
            rot0 = rotationParameters
        
        rotMatrix = RotationVector2RotationMatrix(rot0) #rotationMatrixNew needed!
        angularVelocityLocal = np.dot(rotMatrix.transpose(),angularVelocity)
            
        nodeItem = eii.NodeRigidBodyRotVecLG(referenceCoordinates=list(position) + list(rot0), 
                                         initialVelocities=list(velocity)+list(angularVelocityLocal))
        
    elif strNodeType == 'NodeType.LieGroupWithDirectUpdate':
        if len(rotationParameters) == 0:
            #raise ValueError('NodeType.RotationRotationVector not implemented!')
            rot0 = RotationMatrix2RotationVector(rotationMatrixNew)
        else:
            rot0 = rotationParameters
        
        rotMatrix = RotationVector2RotationMatrix(rot0) #rotationMatrixNew needed!
        angularVelocityLocal = np.dot(rotMatrix.transpose(),angularVelocity)
            
        nodeItem = eii.NodeRigidBodyRotVecLG(referenceCoordinates=list(position) + list(rot0), 
                                         initialVelocities=list(velocity)+list(angularVelocityLocal))  
        
    # elif strNodeType == 'NodeType.LieGroupWithDataCoordinates':
    #     if len(rotationParameters) == 0:
    #         #raise ValueError('NodeType.RotationRotationVector not implemented!')
    #         rot0 = RotationMatrix2RotationVector(rotationMatrixNew)
    #     else:
    #         rot0 = rotationParameters
        
    #     rotMatrix = RotationVector2RotationMatrix(rot0) #rotationMatrixNew needed!
    #     angularVelocityLocal = np.dot(rotMatrix.transpose(),angularVelocity)
            
    #     nodeItem = eii.NodeRigidBodyRotVecDataLG(referenceCoordinates=list(position) + list(rot0),
    #                                                     initialCoordinates=list(position)+list(rot0), #initializes data coordinates
    #                                                     initialVelocities=list(velocity)+list(angularVelocityLocal))  
        
    else:
        raise ValueError("GetRigidBodyNode: invalid node type:"+strNodeType)

    return nodeItem

#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
@Deprecated('1.11.0', 2029, use='mbs.CreateRigidBody')
def AddRigidBody(mainSys, inertia, 
                 nodeType = exu.NodeType.RotationEulerParameters, 
                 position=[0,0,0], velocity=[0,0,0], 
                 rotationMatrix= [],
                 rotationParameters = [],
                 angularVelocity=[0,0,0],
                 gravity=[0,0,0],
                 graphicsDataList=[]):
    """DEPRECATED: adds a node (with str(exu.NodeType. ...)) and body for a given rigid body; all quantities (esp. velocity and angular velocity) are given in global coordinates!

    Args:
        inertia: an inertia object as created by class RigidBodyInertia; containing mass, COM and inertia
        nodeType: a node type according to exudyn.NodeType, or a string of it, e.g., 'NodeType.RotationEulerParameters' (fastest, but additional algebraic constraint equation), 'NodeType.RotationRxyz' (Tait-Bryan angles, singularity for second angle at +/- 90 degrees), 'NodeType.RotationRotationVector' (used for Lie group integration)
        position: reference position as list or numpy array with 3 components (in global/world frame)
        velocity: initial translational velocity as list or numpy array with 3 components (in global/world frame)
        rotationMatrix: 3x3 list or numpy matrix to define reference rotation; use EITHER rotationMatrix=[[...],[...],[...]] (while rotationParameters=[]) or rotationParameters=[...] (while rotationMatrix=[])
        rotationParameters: reference rotation parameters; use EITHER rotationMatrix=[[...],[...],[...]] (while rotationParameters=[]) or rotationParameters=[...] (while rotationMatrix=[])
        angularVelocity: initial angular velocity as list or numpy array with 3 components (in global/world frame)
        gravity: if provided as list or numpy array with 3 components, it adds gravity force to the body at the COM, i.e., fAdd = m*gravity
        graphicsDataList: list of graphicsData objects to define appearance of body

    Returns:
        returns list containing node number and body number: [nodeNumber, bodyNumber]

    Note:
        DEPRECATED and will be removed; use MainSystem.CreateRigidBody(...) instead!
    """

    rotationMatrixNew = copy.copy(rotationMatrix)

    if not isinstance(inertia, RigidBodyInertia): #do not use 'exu.rigidBodyUtilities.' in front, even not outside of module!
        RaiseTypeError(where='AddRigidBody', argumentName='inertia', received = inertia, expectedType = ExpectedType.RigidBodyInertia, dim=None)
    #MISSING: check for nodeType
    if not IsVector(position, 3):
        RaiseTypeError(where='AddRigidBody', argumentName='position', received = position, expectedType = ExpectedType.Vector, dim=3)
    if not IsVector(velocity, 3):
        RaiseTypeError(where='AddRigidBody', argumentName='velocity', received = velocity, expectedType = ExpectedType.Vector, dim=3)
    if not IsVector(angularVelocity, 3):
        RaiseTypeError(where='AddRigidBody', argumentName='angularVelocity', received = angularVelocity, expectedType = ExpectedType.Vector, dim=3)
    if not IsVector(gravity, 3):
        RaiseTypeError(where='AddRigidBody', argumentName='gravity', received = gravity, expectedType = ExpectedType.Vector, dim=3)

    if type(graphicsDataList) != list:
        raise ValueError('AddRigidBody: graphicsDataList must be a (possibly empty) list of dictionaries of graphics data!')


    if not IsSquareMatrix(rotationMatrixNew):
        raise ValueError('AddRigidBody: rotationMatrix must be a (possibly empty) list or numpy array!')
    if not IsVector(rotationParameters):
        raise ValueError('AddRigidBody: rotationParameters must be a (possibly empty) list or numpy array!')
    
    if len(rotationMatrixNew) != 0 and len(rotationParameters) != 0:
        raise ValueError('AddRigidBody: either rotationMatrix or rotationParameters must be empty list or numpy array!')
    if len(rotationMatrixNew) == 0 and len(rotationParameters) == 0:
        rotationMatrixNew=np.eye(3)
    else:
        if len(rotationMatrixNew) == 0:
            expectedSize = 3
            if str(nodeType) == 'NodeType.RotationEulerParameters': 
                expectedSize = 4
            if not IsVector(rotationParameters, expectedSize):
                RaiseTypeError(where='AddRigidBody', argumentName='rotationParameters', received = rotationParameters, expectedType = ExpectedType.Vector, dim=expectedSize)
        else:
            if not IsSquareMatrix(rotationMatrixNew, 3):
                RaiseTypeError(where='AddRigidBody', argumentName='rotationMatrix', received = rotationMatrixNew, expectedType = ExpectedType.Matrix, dim=3)
            
            
    nodeItem = GetRigidBodyNode(nodeType, position, velocity, rotationMatrixNew, rotationParameters, angularVelocity)
    nodeNumber = mainSys.AddNode(nodeItem)
    
    bodyNumber = mainSys.AddObject(eii.ObjectRigidBody(mass=inertia.mass, inertia=inertia.GetInertia6D(), 
                                                   centerOfMass=inertia.com,
                                                   nodeNumber=nodeNumber, 
                                                   visualization=eii.VObjectRigidBody(graphicsData=graphicsDataList)))
    
    if cMath.norm(gravity) != 0.:
        markerNumber = mainSys.AddMarker(eii.MarkerBodyMass(bodyNumber=bodyNumber))
        mainSys.AddLoad(eii.LoadMassProportional(markerNumber=markerNumber, loadVector=gravity))
    
    return [nodeNumber, bodyNumber]


@docmeta(public=False)
def _MarkerWithRotation(mbs, marker, rotation):
    """a marker whose frame is the frame of the given marker turned by rotation, so that a joint takes no deprecated
    rotationMarker0/1 (#2745, #2804); returns (marker, rotationMarker): the marker itself and the unit matrix for a unit
    rotation, a copy with the composed localHT and the unit matrix for a rigid marker with localHT, and the marker with
    the rotation only for a marker without localHT"""
    if cMath.norm(np.array(rotation) - np.eye(3)) == 0:
        return (marker, np.eye(3))
    data = mbs.GetMarker(marker)
    if 'localHT' not in data:
        return (marker, np.array(rotation))
    data = {key: value for (key, value) in data.items() if key not in ['name', 'localPosition', 'offset'] and key[0] != 'V'}
    data['localHT'] = exu.HT(data['localHT']) * exu.HT(rotation=rotation)
    return (mbs.AddMarker(data), np.eye(3))


@docmeta(public=False)
def _RotationMarkerArgs(rotation0, rotation1):
    """the deprecated rotationMarker0/1 of a joint as keyword arguments, only for a rotation that is not the unit matrix -
    which _MarkerWithRotation leaves only for a marker without localHT; the joint then takes its frames from its markers
    alone (#2820)"""
    args = {}
    for (name, rotation) in [('rotationMarker0', rotation0), ('rotationMarker1', rotation1)]:
        if cMath.norm(np.array(rotation) - np.eye(3)) != 0:
            args[name] = rotation
    return args


@Deprecated('1.11.0', 2029, use='mbs.CreateRevoluteJoint')
def AddRevoluteJoint(mbs, body0, body1, point, axis, useGlobalFrame=True, 
                     showJoint=True, axisRadius=0.1, axisLength=0.4):
    """DEPRECATED (use MainSystem function instead): add revolute joint between two bodies; definition of joint position and axis in global coordinates (alternatively in body0 local coordinates) for reference configuration of bodies; all markers, markerRotation and other quantities are automatically computed

    Args:
        mbs: the MainSystem to which the joint and markers shall be added
        body0: a object number for body0, must be rigid body or ground object
        body1: a object number for body1, must be rigid body or ground object
        point: a 3D vector as list or np.array containing the global center point of the joint in reference configuration
        axis: a 3D vector as list or np.array containing the global rotation axis of the joint in reference configuration
        useGlobalFrame: if False, the point and axis vectors are defined in the local coordinate system of body0

    Returns:
        returns list [oJoint, mBody0, mBody1], containing the joint object number, and the two rigid body markers on body0/1 for the joint

    Note:
        DEPRECATED and will be removed; use MainSystem.CreateRevoluteJoint(...) instead!
    """

    
    #perform some checks:
    if not IsValidObjectIndex(body0):
        RaiseTypeError(where='AddRevoluteJoint', argumentName='body0', received = body0, expectedType = ExpectedType.ObjectIndex)
    if not IsValidObjectIndex(body1):
        RaiseTypeError(where='AddRevoluteJoint', argumentName='body1', received = body1, expectedType = ExpectedType.ObjectIndex)
        
    if not IsVector(point, 3):
        RaiseTypeError(where='AddRevoluteJoint', argumentName='point', received = point, expectedType = ExpectedType.Vector, dim=3)
    if not IsVector(axis, 3):
        RaiseTypeError(where='AddRevoluteJoint', argumentName='axis', received = axis, expectedType = ExpectedType.Vector, dim=3)

    if not IsValidBool(useGlobalFrame):
        RaiseTypeError(where='AddRevoluteJoint', argumentName='useGlobalFrame', received = useGlobalFrame, expectedType = ExpectedType.Bool)
    if not IsValidBool(showJoint):
        RaiseTypeError(where='AddRevoluteJoint', argumentName='showJoint', received = showJoint, expectedType = ExpectedType.Bool)

    if not IsValidRealInt(axisRadius):
        RaiseTypeError(where='AddRevoluteJoint', argumentName='axisRadius', received = axisRadius, expectedType = ExpectedType.Real)
    if not IsValidRealInt(axisLength):
        RaiseTypeError(where='AddRevoluteJoint', argumentName='axisLength', received = axisLength, expectedType = ExpectedType.Real)

    p0 = mbs.GetObjectOutputBody(body0,exu.OutputVariableType.Position,
                                 localPosition=[0,0,0],
                                 configuration=exu.ConfigurationType.Reference)
    A0 = mbs.GetObjectOutputBody(body0,exu.OutputVariableType.RotationMatrix,
                                 localPosition=[0,0,0],
                                 configuration=exu.ConfigurationType.Reference).reshape((3,3))
    p1 = mbs.GetObjectOutputBody(body1,exu.OutputVariableType.Position,
                                 localPosition=[0,0,0],
                                 configuration=exu.ConfigurationType.Reference)
    A1 = mbs.GetObjectOutputBody(body1,exu.OutputVariableType.RotationMatrix,
                                 localPosition=[0,0,0],
                                 configuration=exu.ConfigurationType.Reference).reshape((3,3))

    if useGlobalFrame:
        pJoint = point
        vAxis = copy.copy(axis)
    else: #transform into global coordinates, then everything works same
        pJoint = A0 @ point + p0
        vAxis = A0 @ axis

    #compute joint frame (not unique, only rotation axis must coincide)
    B = ComputeOrthonormalBasis(vAxis) #axis = x-axis
    #interchange z and x axis (needs sign change, otherwise det(A)=-1)
    AJ = np.eye(3)
    AJ[:,0]=-B[:,2]
    AJ[:,1]= B[:,1]
    AJ[:,2]= B[:,0] #axis ==> rotation axis z for revolute joint ... 
    
    #compute joint position and axis in body0 / 1 coordinates:
    pJ0 = A0.T @ (np.array(pJoint) - p0)
    pJ1 = A1.T @ (np.array(pJoint) - p1)

    #compute joint marker orientations:
    MR0 = A0.T @ AJ  
    MR1 = A1.T @ AJ  
    
    #the rotations are the markers' (#2745)
    mBody0 = mbs.AddMarker(eii.MarkerBodyRigid(bodyNumber=body0, localHT=HomogeneousTransformation(MR0, pJ0)))
    mBody1 = mbs.AddMarker(eii.MarkerBodyRigid(bodyNumber=body1, localHT=HomogeneousTransformation(MR1, pJ1)))
    
    oJoint = mbs.AddObject(eii.ObjectJointRevoluteZ(markerNumbers=[mBody0,mBody1],
             visualization=eii.VRevoluteJointZ(show=showJoint, axisRadius=axisRadius, axisLength=axisLength) ))

    return [oJoint, mBody0, mBody1]


@Deprecated('1.11.0', 2029, use='mbs.CreatePrismaticJoint')
def AddPrismaticJoint(mbs, body0, body1, point, axis, useGlobalFrame=True, 
                     showJoint=True, axisRadius=0.1, axisLength=0.4):
    """DEPRECATED (use MainSystem function instead): add prismatic joint between two bodies; definition of joint position and axis in global coordinates (alternatively in body0 local coordinates) for reference configuration of bodies; all markers, markerRotation and other quantities are automatically computed

    Args:
        mbs: the MainSystem to which the joint and markers shall be added
        body0: a object number for body0, must be rigid body or ground object
        body1: a object number for body1, must be rigid body or ground object
        point: a 3D vector as list or np.array containing the global center point of the joint in reference configuration
        axis: a 3D vector as list or np.array containing the global translation axis of the joint in reference configuration
        useGlobalFrame: if False, the point and axis vectors are defined in the local coordinate system of body0

    Returns:
        returns list [oJoint, mBody0, mBody1], containing the joint object number, and the two rigid body markers on body0/1 for the joint

    Note:
        DEPRECATED and will be removed; use MainSystem.CreatePrismaticJoint(...) instead!
    """

        
    if not IsValidObjectIndex(body0):
        RaiseTypeError(where='AddPrismaticJoint', argumentName='body0', received = body0, expectedType = ExpectedType.ObjectIndex)
    if not IsValidObjectIndex(body1):
        RaiseTypeError(where='AddPrismaticJoint', argumentName='body1', received = body1, expectedType = ExpectedType.ObjectIndex)
        
    if not IsVector(point, 3):
        RaiseTypeError(where='AddPrismaticJoint', argumentName='point', received = point, expectedType = ExpectedType.Vector, dim=3)
    if not IsVector(axis, 3):
        RaiseTypeError(where='AddPrismaticJoint', argumentName='axis', received = axis, expectedType = ExpectedType.Vector, dim=3)

    if not IsValidBool(useGlobalFrame):
        RaiseTypeError(where='AddPrismaticJoint', argumentName='useGlobalFrame', received = useGlobalFrame, expectedType = ExpectedType.Bool)
    if not IsValidBool(showJoint):
        RaiseTypeError(where='AddPrismaticJoint', argumentName='showJoint', received = showJoint, expectedType = ExpectedType.Bool)

    if not IsValidRealInt(axisRadius):
        RaiseTypeError(where='AddPrismaticJoint', argumentName='axisRadius', received = axisRadius, expectedType = ExpectedType.Real)
    if not IsValidRealInt(axisLength):
        RaiseTypeError(where='AddPrismaticJoint', argumentName='axisLength', received = axisLength, expectedType = ExpectedType.Real)

    p0 = mbs.GetObjectOutputBody(body0,exu.OutputVariableType.Position,
                                 localPosition=[0,0,0],
                                 configuration=exu.ConfigurationType.Reference)
    A0 = mbs.GetObjectOutputBody(body0,exu.OutputVariableType.RotationMatrix,
                                 localPosition=[0,0,0],
                                 configuration=exu.ConfigurationType.Reference).reshape((3,3))
    p1 = mbs.GetObjectOutputBody(body1,exu.OutputVariableType.Position,
                                 localPosition=[0,0,0],
                                 configuration=exu.ConfigurationType.Reference)
    A1 = mbs.GetObjectOutputBody(body1,exu.OutputVariableType.RotationMatrix,
                                 localPosition=[0,0,0],
                                 configuration=exu.ConfigurationType.Reference).reshape((3,3))

    if useGlobalFrame:
        pJoint = point
        vAxis = copy.copy(axis)
    else: #transform into global coordinates, then everything works same
        pJoint = A0 @ point + p0
        vAxis = A0 @ axis

    #compute joint frame (not unique, only rotation axis must coincide)
    AJ = ComputeOrthonormalBasis(vAxis) #axis = x-axis
    
    #compute joint position and axis in body0 / 1 coordinates:
    pJ0 = A0.T @ (np.array(pJoint) - p0)
    pJ1 = A1.T @ (np.array(pJoint) - p1)

    #compute joint marker orientations:
    MR0 = A0.T @ AJ  
    MR1 = A1.T @ AJ  
    
    #the rotations are the markers' (#2745)
    mBody0 = mbs.AddMarker(eii.MarkerBodyRigid(bodyNumber=body0, localHT=HomogeneousTransformation(MR0, pJ0)))
    mBody1 = mbs.AddMarker(eii.MarkerBodyRigid(bodyNumber=body1, localHT=HomogeneousTransformation(MR1, pJ1)))
    
    oJoint = mbs.AddObject(eii.ObjectJointPrismaticX(markerNumbers=[mBody0,mBody1],
             visualization=eii.VPrismaticJointX(show=showJoint, axisRadius=axisRadius, axisLength=axisLength) ))

    return [oJoint, mBody0, mBody1]




