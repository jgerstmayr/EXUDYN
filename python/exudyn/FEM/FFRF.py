#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The full floating frame of reference formulation with Python user functions (ObjectFFRFinterface), the
#           research file of exudyn.FEM.
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2020-03-10 (created as FEM.py), 2026-11-25 (the package exudyn.FEM)
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn.itemInterface as eii
from exudyn.rigidBodyUtilities import AngularVelocity2EulerParameters_t, ComputeSkewMatrix, EulerParameters2GLocal, RotationVector2GLocal, RotXYZ2GLocal, RotXYZ2GLocal_t, Skew, eulerParameters0
import numpy as np
from .misc import _VectorDiadicUnitMatrix3D

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'ObjectFFRFinterface',
    ]

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#+++++          ObjectFFRF                               ++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class ObjectFFRFinterface:
    """compute terms necessary for ObjectFFRF
    class used internally in FEMmodel to compute ObjectFFRF object
    this class holds all data for ObjectFFRF user functions
    """
    def __init__(self, femInterface):
        """initialize ObjectFFRFinterface with FEMmodel class
        initializes the ObjectFFRFinterface with nodes, modes, surface description and systemmatrices from FEMmodel
        data is then transfered to mbs object with classFunction AddObjectFFRF(...)
        """
        self.modeBasis = femInterface.modeBasis['matrix']
        self.nodeArray = femInterface.GetNodePositionsAsArray()
        self.trigList = femInterface.GetSurfaceFaceNodes().tolist() #the faces drawn, curved where the mesh is quadratic
        self.faceColors = femInterface.GetSurfaceFaceColors() #a color per material, or no rows

        #self.massMatrixCSR = CSRtoScipySparseCSR(femInterface.GetMassMatrix(sparse=True)) #for multiplications
        #stiffnessMatrixCSR = CSRtoScipySparseCSR(femInterface.GetStiffnessMatrix(sparse=True))
        self.massMatrixSparse = femInterface.GetMassMatrix(sparse=True)
        self.stiffnessMatrixSparse = femInterface.GetStiffnessMatrix(sparse=True)

        #new coordinates:
        self.nNodes = len(self.nodeArray)                   #stored in nNodes x 3 np-array
        self.dim3D = len(self.nodeArray[0])                 #dimension of position, assuming that one node exists ....
        self.nODE2rot = 4                                   #dimension of rotation parameters; fixed to 4 for now!
        self.nODE2rigid = self.dim3D + self.nODE2rot
        self.nODE2FF = self.nNodes * self.dim3D
        self.nODE2FFRF = self.nODE2rigid + self.nODE2FF
        # nNodesFFRF = self.nNodes+1                          #including rigid body node

        #self.massMatrixFFRF = np.zeros((self.nODE2FFRF,self.nODE2FFRF)) #create larger FFRF mass matrix
        #self.stiffnessMatrixFFRF = np.zeros((self.nODE2FFRF,self.nODE2FFRF)) #create larger FFRF mass matrix

        #+++++++++++++++++++++++++++++++++++++++++++++++++++++++
        #FFRFreduced constant matrices:
        self.Phit = np.kron(np.ones(self.nNodes),np.eye(3)).T
        self.PhitTM = self.Phit.T @ self.massMatrixSparse #LARGE MATRIX COMPUTATION
        self.xRef = self.nodeArray.flatten()                     #node reference values in single vector (can be added then to q[7:])
        self.xRefTilde = ComputeSkewMatrix(self.xRef) #rfTilde without q    

        #not needed, but may be interesting for checks:
        self.inertiaLocal = self.xRefTilde.T @ self.massMatrixSparse @ self.xRefTilde #LARGE MATRIX COMPUTATION


    def AddObjectFFRF(self, exu, mbs, 
                      positionRef=(0,0,0), eulerParametersRef=(1,0,0,0), 
                      initialVelocity=(0,0,0), initialAngularVelocity=(0,0,0),
                      gravity=(0,0,0),
                      constrainRigidBodyMotion=True, 
                      massProportionalDamping = 0, stiffnessProportionalDamping = 0,
                      color=(0.1,0.9,0.1,1.)):
        """add according nodes, objects and constraints for FFRF object to MainSystem mbs; the reference frame is a
        NodeRigidBodyEP (Euler parameters); ObjectFFRF also takes a frame node on Tait-Bryan angles (NodeRigidBodyRxyz),
        added by hand

        Args:
              exu: the exudyn module
              mbs: a MainSystem object
              positionRef: reference position of created ObjectFFRF (set in rigid body node underlying to ObjectFFRF)
              eulerParametersRef: reference euler parameters of created ObjectFFRF (set in rigid body node underlying to ObjectFFRF)
              initialVelocity: initial velocity of created ObjectFFRF (set in rigid body node underlying to ObjectFFRF)
              initialAngularVelocity: initial angular velocity of created ObjectFFRF (set in rigid body node underlying to ObjectFFRF)
              gravity: set [0,0,0] if no gravity shall be applied, or to the gravity vector otherwise; it is a
                LoadMassProportional on a MarkerBodyMass of the ObjectFFRF, 'loadGravity' in the returned dictionary
              constrainRigidBodyMotion: set True in order to add constraint (Tisserand frame) in order to suppress rigid motion of mesh nodes
              color: provided as list of 4 RGBA values
            add object to mbs as well as according nodes
        """

        self.gravity = gravity

        #compute initial euler parameter velocities from angular velocity vector
        self.eulerParameters_t0 = AngularVelocity2EulerParameters_t(initialAngularVelocity, eulerParametersRef)
        self.eulerParameters0 = eulerParametersRef

        #rigid body node for ObjectFFRF
        self.nRigidBody = mbs.AddNode(eii.NodeRigidBodyEP(referenceCoordinates=list(positionRef)+list(eulerParametersRef), 
                                            initialVelocities=list(initialVelocity)+list(self.eulerParameters_t0)))

        self.nodeList = [] #list of nodenumbers in mbs
        for node in self.nodeArray:
            nMBS = mbs.AddNode(eii.Point(referenceCoordinates = list(node), visualization=eii.VNodePoint(show = False))) 
            self.nodeList += [nMBS]

        stiffnessMatrixMC = exu.MatrixContainer()
        #stiffnessMatrixMC.SetWithSparseMatrixCSR(self.nODE2FF, self.nODE2FF, self.stiffnessMatrixSparse,useDenseMatrix=False)
        #OLD: stiffnessMatrixMC.SetWithDenseMatrix(CompressedRowSparseToDenseMatrix(self.stiffnessMatrixSparse),useDenseMatrix=False)
        stiffnessMatrixMC.SetWithSparseMatrix(self.stiffnessMatrixSparse,useDenseMatrix=False)

        massMatrixMC = exu.MatrixContainer()
        #massMatrixMC.SetWithSparseMatrixCSR(self.nODE2FF, self.nODE2FF, self.massMatrixSparse,useDenseMatrix=False)
        #OLD: massMatrixMC.SetWithDenseMatrix(CompressedRowSparseToDenseMatrix(self.massMatrixSparse),useDenseMatrix=False)
        massMatrixMC.SetWithSparseMatrix(self.massMatrixSparse,useDenseMatrix=False)

        if (massProportionalDamping != 0 or massProportionalDamping != 0):
            dampingMatrixMC = exu.MatrixContainer()
            dampingMatrixMC.SetWithSparseMatrix(massProportionalDamping*self.massMatrixSparse+
                                               stiffnessProportionalDamping*self.stiffnessMatrixSparse,
                                               useDenseMatrix=False)
        else:
            dampingMatrixMC=[]
        
        #add body for FFRF-Object:
        self.oFFRF = mbs.AddObject(eii.ObjectFFRF(nodeNumbers = [self.nRigidBody] + self.nodeList, 
                                                            massMatrixFF=massMatrixMC,
                                                            stiffnessMatrixFF=stiffnessMatrixMC, 
                                                            dampingMatrixFF=dampingMatrixMC,
                                                            #dampingMatrixFF=emptyMC,
                                                            #forceVector=fNew,
                                                            #forceUserFunction=UFforce,
                                                            #computeFFRFterms=True,
                                                            #massMatrixUserFunction=UFmassGenericODE2,
                                                            visualization=eii.VObjectFFRF(triangleMesh = self.trigList, faceColors=self.faceColors,
                                                                                      color=color,
                                                                                      showNodes = True)))


        self.oRigidBodyConstraint = -1
        if constrainRigidBodyMotion:
            mObjectCoordinates = mbs.AddMarker(eii.MarkerObjectODE2Coordinates(objectNumber=self.oFFRF))
            nGround = mbs.AddNode(eii.NodePointGround(referenceCoordinates=[0,0,0], 
                                                      visualization = eii.VNodePointGround(show=False))) #ground node for coordinate constraint
            mGroundCoordinate = mbs.AddMarker(eii.MarkerNodeCoordinates(nodeNumber = nGround)) #Ground node ==> no action

            X1 = np.zeros((6, self.nODE2FFRF))
            X1rot = ComputeSkewMatrix(self.xRef).T @ self.massMatrixSparse
            X1[0:3,self.nODE2rigid:] = self.PhitTM
            X1[3:6,self.nODE2rigid:] = X1rot
            offset = np.zeros(6)
            offset[0:3] = self.PhitTM @ self.xRef #constrain current COM to reference COM

            #add constraint: X1*qObjectFFRF - offset = 0
            self.oRigidBodyConstraint = mbs.AddObject(eii.CoordinateVectorConstraint(markerNumbers=[mGroundCoordinate, mObjectCoordinates], 
                                                                                 scalingMarker1 = X1, offset=offset))

        self.loadGravity = -1
        if np.array(gravity) @ np.array(gravity) != 0.: #on all coordinates of the body (#3404)
            mBody = mbs.AddMarker(eii.MarkerBodyMass(bodyNumber=self.oFFRF))
            self.loadGravity = mbs.AddLoad(eii.LoadMassProportional(markerNumber=mBody, loadVector=list(gravity)))

        dictReturn = {'nRigidBody':self.nRigidBody,
                      'nodeList':self.nodeList,
                      'oFFRF':self.oFFRF,
                      'oRigidBodyConstraint':self.oRigidBodyConstraint,
                      'loadGravity':self.loadGravity}

        return dictReturn

    def UFforce(self, exu, mbs, t, q, q_t):
        """optional forceUserFunction for ObjectFFRF (per default, this user function is ignored)
        """
        exu.Print("UFforce: not tested and not integrated in to FFRFinterface!")

        force = np.zeros(self.nODE2FFRF)
        Avec = mbs.GetNodeOutput(self.nRigidBody,  exu.OutputVariableType.RotationMatrix)
        A = Avec.reshape((3,3))

        #implementation for Euler Parameters (Glocal_t*theta_t=0)
        ep = np.array(q[self.dim3D:self.nODE2rigid]) + eulerParameters0 #add reference values, q are only the change w.r.t. reference values!
        G = EulerParameters2GLocal(ep)
    
        cF_t = np.array(q_t[self.nODE2rigid:])         #velocities of flexible coordinates

        rF = self.xRef + np.array(q[self.nODE2rigid:]) #nodal position

        omega3D = G @ np.array(q_t[self.dim3D:self.nODE2rigid])
        omega3Dtilde = Skew(omega3D)
        #omega = np.array(list(omega3D)*self.nNodes)
        omegaTilde = np.kron(np.eye(self.nNodes),omega3Dtilde)

        #squared angul. vel. matrix:
        omega3Dtilde2 = Skew(omega3D) @ Skew(omega3D)
        omegaTilde2 = np.kron(np.eye(self.nNodes),omega3Dtilde2)

        #these 2 terms are computationally costly:
        rfTilde = ComputeSkewMatrix(rF) #rfTilde
        cF_tTilde = ComputeSkewMatrix(cF_t) 

        fTrans = A @ (omega3Dtilde @ self.PhitTM @ rfTilde @ omega3D + 2*self.PhitTM @ cF_tTilde @ omega3D)
        force[0:self.dim3D] = fTrans

        fRot = -G.T@(omega3Dtilde @ rfTilde.T @ self.massMatrixSparse @ rfTilde @ omega3D + 
                        2*rfTilde.T @ self.massMatrixSparse @ cF_tTilde @ omega3D)
        force[self.dim3D:self.nODE2rigid] = fRot
    
        fFlex = -self.massMatrixSparse @ (omegaTilde2 @ rF + 2*(omegaTilde @ cF_t))
        force[self.nODE2rigid:] = fFlex

        #add gravity:
        # if False:
        #     fGrav = np.array(fGravRigid + list(self.PhitTM.T @ (A.T @ self.gravity)) ) #only local vector, without rotation
        #     force += fGrav

        return force

    def UFmassGenericODE2(self, exu, mbs, t, q, q_t):
        """optional massMatrixUserFunction for ObjectFFRF (per default, this user function is ignored)
        """
        exu.Print("UFmassGenericODE2: not tested and not integrated into FFRFinterface!")
        Avec = mbs.GetNodeOutput(self.nRigidBody,  exu.OutputVariableType.RotationMatrix)
        A = Avec.reshape((3,3))
        ep = q[self.dim3D:self.nODE2rigid] + eulerParameters0 #add reference values, q are only the change w.r.t. reference values!
        G = EulerParameters2GLocal(ep)

        rF = self.xRef + q[self.nODE2rigid:] #nodal position
        rfTilde = ComputeSkewMatrix(rF) #rfTilde
        
        Mnew = np.zeros((len(q), len(q)))

        #Mtr:
        Mtr = -A @ self.PhitTM @ rfTilde @ G
        Mnew[0:self.dim3D, self.dim3D:self.dim3D+self.nODE2rot] = Mtr
        Mnew[self.dim3D:self.dim3D+self.nODE2rot, 0:self.dim3D] = Mtr.T
        #Mtf:
        Mtf = A @ self.PhitTM
        Mnew[0:self.dim3D, self.nODE2rigid:] = Mtf
        Mnew[self.nODE2rigid:, 0:self.dim3D] = Mtf.T
        #Mrf:
        Mrf = -G.T @ rfTilde.T @ self.massMatrixSparse
        Mnew[self.dim3D:self.dim3D+self.nODE2rot, self.nODE2rigid:] = Mrf
        Mnew[self.nODE2rigid:, self.dim3D:self.dim3D+self.nODE2rot] = Mrf.T
        #Mrr:
        Mnew[self.dim3D:self.dim3D+self.nODE2rot, self.dim3D:self.dim3D+self.nODE2rot] = -Mrf @ rfTilde @ G   #G.T @ rfTilde.T @ massMatrix @ rfTilde @ G

        return Mnew

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the user-function path of the reduced-order FFRF: the methods AddObjectFFRFreducedOrderWithUserFunctions,
#UFmassFFRFreducedOrder and UFforceFFRFreducedOrder of ObjectFFRFreducedOrderInterface (exudyn.FEM.CMS), which document
#the arguments, call these functions with the interface as first argument

def _AddObjectFFRFreducedOrderWithUserFunctions(interface, exu, mbs, positionRef, initialVelocity, rotationMatrixRef,
                                                initialAngularVelocity, gravity, UFforce, UFmassMatrix,
                                                massProportionalDamping, stiffnessProportionalDamping, color,
                                                eulerParametersRef, name):
    interface._AddNodes(mbs, positionRef, initialVelocity, rotationMatrixRef, initialAngularVelocity, name,
                        eulerParametersRef)
    interface.gravity = gravity
    interface.loadGravity = None #only defined if LoadMassProportional is added
    [outputVariableModeBasis, outputVariableTypeModeBasis] = interface._OutputVariableModeBasis()
    [stiffnessMatrixMC, massMatrixMC, dampingMatrixMC] = interface._MatrixContainers(massProportionalDamping,
                                                                                     stiffnessProportionalDamping)

    #the constant parts of the mass matrix of UFmassFFRFreducedOrder, filled once:
    interface.massMatrixFFRFreduced = np.zeros((interface.nODE2FFRFreduced,interface.nODE2FFRFreduced))
    interface.massMatrixFFRFreduced[0:3,0:3] = interface.Mtt
    interface.massMatrixFFRFreduced[interface.nODE2rigid:,interface.nODE2rigid:] = interface.massMatrixReduced

    #add generic body for FFRF-Object:
    if UFmassMatrix == 0 or UFforce == 0:
        
        interface.oFFRFreducedOrder = mbs.AddObject(eii.ObjectFFRFreducedOrder(name=name,
                                                                          nodeNumbers = [interface.nRigidBody, interface.nGenericODE2], 
                                                                        stiffnessMatrixReduced=stiffnessMatrixMC, 
                                                                        massMatrixReduced=massMatrixMC,
                                                                        dampingMatrixReduced=dampingMatrixMC,
                                                                        modeBasis=interface.modeBasis,
                                                                        referencePositions = interface.xRef,
                                                                        mass=interface.totalMass,
                                                                        inertia=interface.inertiaLocal,
                                                                        centerOfMass=interface.chiU,
                                                                        mPsiTildePsi = interface.mPsiTildePsi,
                                                                        mPsiTildePsiTilde = interface.mPsiTildePsiTilde,
                                                                        mPhitTPsi = interface.mPhitTPsi,
                                                                        mPhitTPsiTilde = interface.mPhitTPsiTilde,
                                                                        mXRefTildePsi = interface.mXRefTildePsi,
                                                                        mXRefTildePsiTilde = interface.mXRefTildePsiTilde,
                                                                        outputVariableModeBasis = outputVariableModeBasis,
                                                                        outputVariableTypeModeBasis = outputVariableTypeModeBasis,
                                                                        #
                                                                        forceUserFunction=UFforce,
                                                                        massMatrixUserFunction=UFmassMatrix,
                                                                        computeFFRFterms=True, #only compute user function, no internal components ...
                                                                        visualization=eii.VObjectFFRF(triangleMesh = interface.trigList,
                                                                                                    faceColors=getattr(interface, 'faceColors', np.zeros((0, 4))),
                                                                                                    color=color,
                                                                                                    showNodes = True)))

        if np.array(gravity) @ np.array(gravity) != 0.:
            mBody = mbs.AddMarker(eii.MarkerBodyMass(bodyNumber=interface.oFFRFreducedOrder))
            interface.loadGravity = mbs.AddLoad(eii.LoadMassProportional(markerNumber=mBody, loadVector= gravity))

    else:
        interface.oFFRFreducedOrder = mbs.AddObject(eii.ObjectFFRFreducedOrder(name=name,
                                                                          nodeNumbers = [interface.nRigidBody, interface.nGenericODE2], 
                                                            stiffnessMatrixReduced=stiffnessMatrixMC, 
                                                            massMatrixReduced=massMatrixMC,
                                                            dampingMatrixReduced=dampingMatrixMC,
                                                            modeBasis=interface.modeBasis,
                                                            referencePositions = interface.xRef,
                                                            forceUserFunction=UFforce,
                                                            massMatrixUserFunction=UFmassMatrix,
                                                            computeFFRFterms=False, #only compaute user function, no internal components ...
                                                            visualization=eii.VObjectFFRF(triangleMesh = interface.trigList,
                                                                                                    faceColors=getattr(interface, 'faceColors', np.zeros((0, 4))),
                                                                                        color=color,
                                                                                        showNodes = True)))

    return interface._ItemNumbers()

def _UFmassFFRFreducedOrder(interface, exu, mbs, t, qReduced, qReduced_t):

    Avec = mbs.GetNodeOutput(interface.nRigidBody,  exu.OutputVariableType.RotationMatrix)
    A = Avec.reshape((3,3))
    #compute rotation parameters including reference values:
    rp = np.array(qReduced[interface.dim3D:interface.nODE2rigid]) + np.array(interface.rotationParameters0) #add reference values, q are only the change w.r.t. reference values!
    if interface.rigidBodyNodeType == exu.NodeType.RotationEulerParameters:
        G = EulerParameters2GLocal(rp)
    elif interface.rigidBodyNodeType == exu.NodeType.RotationRotationVector:
        G = RotationVector2GLocal(rp)
    elif interface.rigidBodyNodeType ==exu.NodeType.RotationRxyz:
        G = RotXYZ2GLocal(rp)
    else:
        raise ValueError('UFmassFFRFreducedOrder: rotation parameterization not implemented')
    

    zetaI = _VectorDiadicUnitMatrix3D(qReduced[interface.nODE2rigid:])
    #zeta_tI = _VectorDiadicUnitMatrix3D(qReduced_t[interface.nODE2rigid:]) #not needed

    #exu.Print("Mtt=",interface.massMatrixFFRFreduced[0:3,0:3])
    #exu.Print("Mff=",interface.massMatrixFFRFreduced[interface.nODE2rigid:,interface.nODE2rigid:])
    #Mtt and Mff already filled into massMatrixFFRFreduced
    #Mtr:
    Mtr = -A @ (interface.totalMass*interface.chiUtilde + interface.mPhitTPsiTilde @ zetaI) @ G
    interface.massMatrixFFRFreduced[0:interface.dim3D, interface.dim3D:interface.dim3D+interface.nODE2rot] = Mtr
    interface.massMatrixFFRFreduced[interface.dim3D:interface.dim3D+interface.nODE2rot, 0:interface.dim3D] = Mtr.T

    #Mtf:
    Mtf = A @ interface.mPhitTPsi
    interface.massMatrixFFRFreduced[0:interface.dim3D, interface.nODE2rigid:] = Mtf 
    interface.massMatrixFFRFreduced[interface.nODE2rigid:, 0:interface.dim3D] = Mtf.T

    #Mrf:
    Mrf = -G.T @ (interface.mXRefTildePsi + zetaI.T @ interface.mPsiTildePsi)
    interface.massMatrixFFRFreduced[interface.dim3D:interface.nODE2rigid, interface.nODE2rigid:] = Mrf
    interface.massMatrixFFRFreduced[interface.nODE2rigid:, interface.dim3D:interface.nODE2rigid] = Mrf.T

    #Mrr:
    interface.massMatrixFFRFreduced[interface.dim3D:interface.nODE2rigid, interface.dim3D:interface.nODE2rigid] = G.T@(interface.inertiaLocal + interface.mXRefTildePsiTilde @ zetaI + 
                                                                        zetaI.T @ interface.mXRefTildePsiTilde.T + 
                                                                        zetaI.T @ interface.mPsiTildePsiTilde @ zetaI)@G

    #exu.Print("Mtr=",Mtr)
    #exu.Print("Mtf=",Mtf)
    #exu.Print("Mrf=",Mrf)
    #exu.Print("Mrr=",interface.massMatrixFFRFreduced[interface.dim3D:interface.nODE2rigid, interface.dim3D:interface.nODE2rigid])

    return interface.massMatrixFFRFreduced

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

def _UFforceFFRFreducedOrder(interface, exu, mbs, t, qReduced, qReduced_t):
    force = np.zeros(interface.nODE2FFRFreduced)

    Avec = mbs.GetNodeOutput(interface.nRigidBody,  exu.OutputVariableType.RotationMatrix)
    A = Avec.reshape((3,3))

    #compute rotation parameters including reference values:
    rp = np.array(qReduced[interface.dim3D:interface.nODE2rigid]) + np.array(interface.rotationParameters0) #add reference values, q are only the change w.r.t. reference values!
    # if len(ep) != 4: 
    #     exu.Print("ERROR: equations only implemented for Euler parameters case (terms missing for other formulations)"); exit()

    if interface.rigidBodyNodeType == exu.NodeType.RotationEulerParameters:
        G = EulerParameters2GLocal(rp)
    elif interface.rigidBodyNodeType == exu.NodeType.RotationRotationVector:
        G = RotationVector2GLocal(rp)
    elif interface.rigidBodyNodeType ==exu.NodeType.RotationRxyz:
        G = RotXYZ2GLocal(rp)
        #time derivatives:
        rp_t = np.array(qReduced_t[interface.dim3D:interface.nODE2rigid])
        G_t = RotXYZ2GLocal_t(rp, rp_t)
        G_tRp_t = G_t @ rp_t
    else:
        raise ValueError('UFforceFFRFreducedOrder: rotation parameterization not implemented')

    zetaI = _VectorDiadicUnitMatrix3D(qReduced[interface.nODE2rigid:])
    zeta_tI = _VectorDiadicUnitMatrix3D(qReduced_t[interface.nODE2rigid:])

    omega3D = G @ np.array(qReduced_t[interface.dim3D:interface.nODE2rigid])
    omega3Dtilde = Skew(omega3D)
    IZetadiadicOmega = np.kron(np.eye(interface.nModes), np.array(omega3D)).T

    qReducedFF = np.array(qReduced[interface.nODE2rigid:])
    qReduced_tFF = np.array(qReduced_t[interface.nODE2rigid:])

    #CMS:
    force[0:interface.dim3D] = (A @ omega3Dtilde @ (interface.totalMass*interface.chiUtilde + interface.mPhitTPsiTilde @ zetaI) @ omega3D + 
                           2*A @ interface.mPhitTPsiTilde @ zeta_tI @ omega3D) #identical to FFRF up to 1e-16

    force[interface.dim3D:interface.nODE2rigid] = (-G.T @ omega3Dtilde @ (interface.inertiaLocal + interface.mXRefTildePsiTilde @ zetaI + 
                                                                zetaI.T @ interface.mXRefTildePsiTilde.T + 
                                                                zetaI.T @ interface.mPsiTildePsiTilde @ zetaI ) @ omega3D - 
                               2*G.T @ (interface.mXRefTildePsiTilde @ zeta_tI + zetaI.T @ interface.mPsiTildePsiTilde @ zeta_tI ) @ omega3D)  #identical to FFRF up to 1e-16
    
    force[interface.nODE2rigid:] = (IZetadiadicOmega.T @ (interface.mXRefTildePsiTilde.T + interface.mPsiTildePsiTilde @ zetaI) @ omega3D + 
                               2 * interface.mPsiTildePsi.T @ zeta_tI @ omega3D #identical to FFRF up to 1e-16
                               - interface.stiffnessMatrixReduced @ qReducedFF  #stiffness term added to user function, for better distinguishing with internal FFRF
                               - interface.dampingMatrixReduced @ qReduced_tFF) #damping term added to user function, for better distinguishing with internal FFRF

    #exu.Print("fQV=", force)
    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #additional terms for Euler angles:
    if interface.rigidBodyNodeType == exu.NodeType.RotationRxyz:
        force[0:interface.dim3D] += A @ (interface.totalMass*interface.chiUtilde + interface.mPhitTPsiTilde @ zetaI) @ G_tRp_t
        
        force[interface.dim3D:interface.nODE2rigid] += -G.T @ (interface.inertiaLocal + interface.mXRefTildePsiTilde @ zetaI + 
                                                     zetaI.T @ interface.mXRefTildePsiTilde.T + 
                                                     zetaI.T @ interface.mPsiTildePsiTilde @ zetaI ) @ G_tRp_t
        
        force[interface.nODE2rigid:] += (interface.mXRefTildePsi.T + interface.mPsiTildePsi.T @ zetaI) @ G_tRp_t

    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #add gravity (needs to be tested):
    if True:
        force[0:interface.dim3D] += interface.totalMass*np.array(interface.gravity)
        force[interface.dim3D:interface.nODE2rigid] += G.T @ (Skew(interface.chiU) @ (interface.totalMass*A.T @ np.array(interface.gravity)))
        force[interface.nODE2rigid:] += interface.mPhitTPsi.T @ (A.T @ np.array(interface.gravity))

        #force[nODE2rigid:] += modeBasis.T @ PhitTM.T @ (A.T @ g)

    return force
