/** ***********************************************************************************************
* @class	    CObjectBody
* @brief		
* @details		Details:
 				- base class for computational body
*
* @author		Gerstmayr Johannes (Original implementation / Maintainer / Prompting)
* @AI-use		Modified by Anthropic Claude Code
* @date			2018-05-17 (generated)
* @pre			...
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
* @note			Bug reports, support and further information:
* 				- email: johannes.gerstmayr@uibk.ac.at
* 				- weblink: https://github.com/jgerstmayr/EXUDYN
* 				
*
* *** Example code ***
*
************************************************************************************************ */
#ifndef COBJECTBODY__H
#define COBJECTBODY__H

#include "Utilities/ReleaseAssert.h"
#include <initializer_list>
#include "Utilities/BasicDefinitions.h" //defines Real
#include "Utilities/ResizableArray.h" 
#include "Linalg/MatrixContainer.h" 

#include "Main/OutputVariable.h" 
#include "System/CObject.h" 

#include "Main/MarkerData.h"
#include "System/SuperElementMarkerInterface.h" //the interface of the superelement markers (#3450)

//! the energies are one value for the whole item: a local position would suggest that they depend on it (#2202)
inline void CheckEnergyLocalPosition(const Vector3D& localPosition, const char* itemName)
{
	if (localPosition[0] != 0. || localPosition[1] != 0. || localPosition[2] != 0.)
	{
		PyError(STDstring(itemName) + ": the energy is one value for the whole item; localPosition must be [0,0,0]",
			PyErrorType::valueError);
	}
}

//! an item whose force law is given by a user function cannot say what its potential energy is (#2202)
inline void EnergyNotAvailable(const char* itemName, const char* reason)
{
	PyError(STDstring(itemName) + ": no PotentialEnergy, " + reason, PyErrorType::notImplementedError);
}

////! flags that are transferred during mass matrix computation
//namespace MassMatrixFlags {
//	//! used mainly to show which jacobians are available analytically in objects; can be combined binary to see, which jacobian is available
//	enum Type {
//		_None = 0,						//marks that no flag is added
//		PREFER_DENSE_MATRIX = 1 << 1,	//dense matrix computation preferred; otherwise sparse matrix is preferred
//	};
//}
//

class CNode;
class DistributedLoadField; //System/CLoad.h, the field of a LoadDistributed (#3600)

//! raised by an access function a body does not provide (#2744)
inline void AccessFunctionNotProvided(const char* accessName)
{
	CHECKandTHROWstring(STDstring("this body provides no ") + accessName, ExudynNotImplementedError);
}

class CObjectBody: public CObject
{
protected:
	//ResizableArray<Index> nodes; //done in every object; body has single or several nodes

public:
    //! get an exact clone of *this, must be implemented in all derived classes! Necessary for better handling in ObjectContainer
    virtual CObjectBody* GetClone() const override { return new CObjectBody(*this); }

    virtual CObjectType GetType() const override { return CObjectType::Body; }

	virtual void Print(std::ostream& os) const override;

	//! local to global coordinates are available in CSystemData
	virtual void GetODE2LocalToGlobalCoordinates(ArrayIndex& ltg) const;

	//! the ODE2 coordinates of the nodes, in the order of the nodes, and their velocities in a configuration; with
	//! addReference, the reference coordinates are added (the total coordinates); in the reference configuration the
	//! coordinates are the reference coordinates (or zero) and the velocities zero (#2995)
	void GatherCoordinates(VectorBase<Real>& coordinates, VectorBase<Real>& coordinates_t, ConfigurationType configuration,
		bool addReference) const;

	//!compute local coordinate index (within body coordinates) for a certain local node number
	//!this is inefficient for objects with many nodes and needs to be reimplemented, e.g., in ObjectGenericODE2
	virtual Index GetLocalODE2CoordinateIndexPerNode(Index localNode) const
	{
		Index nn = GetNumberOfNodes();
		Index localCoordinate = 0;
		for (Index i = 0; i < nn; i++)
		{
			if (localNode == i) { return localCoordinate; }
			localCoordinate += GetCNode(i)->GetNumberOfODE2Coordinates();
		}
		CHECKandTHROWstring("CObjectBody::GetLocalCoordinateIndexPerNode: invalid localNode number");
		return 0;
	}

	// ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    // ACCESS FUNCTIONS
    // ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

	//the access functions of a body (#2744): the Jacobians with respect to the body's n ODE2 coordinates, at
	//localPosition in the body frame; a body provides those that GetAccessFunctionTypes declares, the others raise
	//(Assemble() refuses a marker that needs one of them)

	//! the position Jacobian J_pos = d(v)/d(q_t) at localPosition, 3 x n; v = J_pos q_t is the global velocity there
	virtual void GetPositionJacobian(const Vector3D& localPosition, Matrix& value) const { AccessFunctionNotProvided("position Jacobian"); }
	//! the rotation Jacobian J_rot = d(omega)/d(q_t), 3 x n, with omega the global angular velocity at localPosition
	virtual void GetRotationJacobian(const Vector3D& localPosition, Matrix& value) const { AccessFunctionNotProvided("rotation Jacobian"); }
	//! the mass-weighted position Jacobian int(rho J_pos dV), 3 x n: the generalized force of a load per unit mass
	//! (LoadMassProportional) is its transpose times the load vector
	virtual void GetMassWeightedPositionJacobian(Matrix& value) const { AccessFunctionNotProvided("mass-weighted position Jacobian"); }
	//! true if the body integrates the field of a LoadDistributed on its MarkerBodyMass (#3600)
	virtual bool HasDistributedLoad() const { return false; }
	//! the generalized forces Q = int(N^T b dV) of the field b of a LoadDistributed, one per ODE2 coordinate, ADDED (#3600)
	virtual void ComputeDistributedLoad(const DistributedLoadField& field, Vector& generalizedLoad) const { AccessFunctionNotProvided("distributed load"); }
	//! factorODE2 dQ/dq + factorODE2_t dQ/dq_t of ComputeDistributedLoad, appended to triplets with the global indices ltg (#3600)
	virtual void ComputeDistributedLoadJacobian(const DistributedLoadField& field, Real factorODE2, Real factorODE2_t, const ArrayIndex& ltg,
		SparseTripletVector& triplets) const { AccessFunctionNotProvided("distributed load"); }
	//! the derivative d(J_pos^T force + J_rot^T torque)/dq at localPosition, n x n, with forceTorque = [force; torque] global;
	//! returns false if it is zero, and value is then not set
	virtual bool GetJacobianTransposedTimesVectorDerivative(const Vector3D& localPosition, const Vector6D& forceTorque, Matrix& value) const
	{
		AccessFunctionNotProvided("derivative of the transposed Jacobian times a vector"); return false;
	}
	//! dv/dq at localPosition and domega/dq, omega global, at fixed velocities, 3 x n each (#3201): for the connectors
	//! that request them; false if the body does not provide them
	virtual bool GetVelocity_q(const Vector3D& localPosition, Matrix& velocity_q, Matrix& angularVelocity_q) const { return false; }
	//! the derivative of the position at localPosition and of the rotation matrix along the Euler parameters, and the row
	//! radial_q of that direction (#3201, CMarker::GetRadialKinematics); false if the body has no such direction
	virtual bool GetRadialKinematics(const Vector3D& localPosition, Vector3D& position_r, Matrix3D& rotation_r, Vector& radial_q) const { return false; }
	//! false if the access functions are not defined at localPosition, with the reason; checked at Assemble()
	virtual bool IsValidLocalPosition(const Vector3D& localPosition, STDstring& reason) const { return true; }
	//! the output variable at the integration points of the body, one row per point - for a mesh the points of its
	//! elements in their order (#3597); false if the body does not provide this variable at its points
	virtual bool GetOutputVariableIntegrationPoints(OutputVariableType variableType, ConfigurationType configuration, Matrix& value) const { return false; }

    virtual void GetOutputVariableBody(OutputVariableType variableType, const Vector3D& localPosition, 
									   ConfigurationType configuration, Vector& value) const {
		CHECKandTHROWstring("ERROR: illegal call to CObjectBody::GetOutputVariableBody");
	}

    //! basic access function position, which are available in every body; used for connectors
    virtual Vector3D GetPosition(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const {
		CHECKandTHROWstring("ERROR: illegal call to CObjectBody::GetPosition");
        return Vector3D({ 0., 0., 0. });
    }

	//! basic access function velocity, which are available in every body; used for connectors
	virtual Vector3D GetVelocity(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const {
		CHECKandTHROWstring("ERROR: illegal call to CObjectBody::GetVelocity");
		return Vector3D({ 0., 0., 0. });
	}

	//! basic access function displacement, which are available in every body; used for connectors
	virtual Vector3D GetDisplacement(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const {
		CHECKandTHROWstring("ERROR: illegal call to CObjectBody::GetDisplacement");
		return Vector3D({ 0., 0., 0. });
    }

	//! basic access function for rotation of node; returns always a 3D Vector; for rigid bodies, the argument localPosition has no effect
	virtual Matrix3D GetRotationMatrix(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const {
		CHECKandTHROWstring("ERROR: illegal call to CObjectBody::GetRotationMatrix");
		return Matrix3D();
	}

	//! basic access function for angular velocity of node; returns always a 3D Vector; for rigid bodies, the argument localPosition has no effect
	virtual Vector3D GetAngularVelocity(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const {
		CHECKandTHROWstring("ERROR: illegal call to CObjectBody::GetAngularVelocity");
		return Vector3D();
	}

	//! basic access function for angular velocity of node; returns always a 3D Vector; for rigid bodies, the argument localPosition has no effect
	virtual Vector3D GetAngularVelocityLocal(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const {
		CHECKandTHROWstring("ERROR: illegal call to CObjectBody::GetAngularVelocityLocal");
		return Vector3D();
	}

	//return center of mass --> necessary for RigidBody
	virtual Vector3D GetLocalCenterOfMass() const {
		CHECKandTHROWstring("ERROR: illegal call to CObjectBody::GetLocalCenterOfMass");
		return Vector3D({ 0., 0., 0. });
	}

	//! speedup function for rigid body marker access
	virtual void ComputeRigidBodyMarkerData(const Vector3D& localPosition, bool computeJacobian, MarkerData& markerData) const {
		//CHECKandTHROWstring("ERROR: illegal call to CObjectBody::ComputeRigidBodyMarkerData");
		
		markerData.position = GetPosition(localPosition, ConfigurationType::Current);
		markerData.velocity = GetVelocity(localPosition, ConfigurationType::Current);

		markerData.orientation = GetRotationMatrix(localPosition, ConfigurationType::Current);
		markerData.angularVelocityLocal = GetAngularVelocityLocal(localPosition, ConfigurationType::Current);
		markerData.velocityAvailable = true;

		if (computeJacobian)
		{
			GetPositionJacobian(localPosition, markerData.positionJacobian);
			GetRotationJacobian(localPosition, markerData.rotationJacobian);
		}

	}

	// ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	// Computation FUNCTIONS

	//! compute object massmatrix to massMatrix; offers interface to dense and sparse mass matrix computation; standard is dense mode; ltg only used in sparse mode; only possible for bodies
	virtual void ComputeMassMatrix(EXUmath::MatrixContainer& massMatrix, const ArrayIndex& ltg, bool computeInverse=false) const { CHECKandTHROWstring("ERROR: illegal call to CObjectBody::ComputeMassMatrix"); }

	//! add M q_tt of the body to localODE2Lhs, with q_tt taken from systemAccelerations by ltg, without forming M; false:
	//! not available, the caller multiplies the matrix of ComputeMassMatrix (#3500)
	virtual bool AddMassTimesAcceleration(const Vector& systemAccelerations, const ArrayIndex& ltg, Vector& localODE2Lhs) const { return false; }

	//! task 'task' of the mass matrix of a body with NumberOfTasks() > 1, APPENDED to triplets in the global indices of
	//! ltg (#3530); the inverse is computed by ComputeMassMatrix of the whole body
	virtual void ComputeMassMatrixTask(Index task, const ArrayIndex& ltg, SparseTripletVector& triplets) const { CHECKandTHROWstring("ERROR: illegal call to CObjectBody::ComputeMassMatrixTask"); }

	//! add J_pos^T force at localPosition to ode2Lhs, the body's coordinates (#2745); the default forms the Jacobian of the
	//! access function, a body may project without forming it
	virtual void AddPositionForce(const Vector3D& localPosition, const Vector3D& force, ResizableMatrix& tempMatrix, LinkedDataVector& ode2Lhs) const
	{
		GetPositionJacobian(localPosition, tempMatrix);
		EXUmath::MultMatrixTransposedVectorAdd(tempMatrix, force, ode2Lhs);
	}

	//! frame and velocities at localPosition for a rigid marker (#2745); a body may keep in temp what AddForceTorque needs
	virtual void GetKinematicsRigid(const Vector3D& localPosition, MarkerRigid<Real>& kinematics, MarkerTemp& temp) const
	{
		TemporaryMarkerDataStructure temporary;
		temporary.Get().SetNumberOfMarkerData(1);
		MarkerData& markerData = temporary.Get().GetMarkerData(0);
		ComputeRigidBodyMarkerData(localPosition, false, markerData);
		kinematics.frame = HomogeneousTransformation(markerData.orientation, markerData.position);
		kinematics.velocity = markerData.velocity;
		kinematics.angularVelocityLocal = markerData.angularVelocityLocal;
	}

	//! add J_pos^T force + J_rot^T torque at localPosition to ode2Lhs, the body's coordinates (#2745); force and torque global;
	//! after GetKinematicsRigid with the same temp
	virtual void AddForceTorque(const Vector3D& localPosition, const Vector3D& force, const Vector3D& torque, MarkerTemp& temp,
		LinkedDataVector& ode2Lhs) const
	{
		AddPositionForce(localPosition, force, temp.tempMatrix, ode2Lhs);
		GetRotationJacobian(localPosition, temp.tempMatrix);
		EXUmath::MultMatrixTransposedVectorAdd(temp.tempMatrix, torque, ode2Lhs);
	}

	//! the kinetic energy 1/2 q_t^T M q_t, from the mass matrix of the body and the velocities of its nodes; the mass
	//! matrix is the one of the current state, so the current configuration only (#2202)
	Real ComputeKineticEnergyFromMassMatrix(ConfigurationType configuration, const char* itemName) const;
	//old: virtual void ComputeMassMatrix(Matrix& massMatrix) const { CHECKandTHROWstring("ERROR: illegal call to CObjectBody::ComputeMassMatrix"); }

	//! return true if object has time and coordinate independent (=constant) mass matrix; used by solver
	virtual bool HasConstantMassMatrix() const { CHECKandTHROWstring("ERROR: illegal call to CObjectBody::HasConstantMassMatrix"); return false; }

}; //CObjectBody



//! an element with more access functions than CObjectBody; may be slower
class CObjectSuperElement : public CObjectBody
{
//protected:

public:
	static const Index nDim3D = 3;
	//! get an exact clone of *this, must be implemented in all derived classes! Necessary for better handling in ObjectContainer
	virtual CObjectSuperElement* GetClone() const override { return new CObjectSuperElement(*this); }

	virtual CObjectType GetType() const override { return (CObjectType)((Index)CObjectType::Body + (Index)CObjectType::SuperElement); }

	//virtual void Print(std::ostream& os) const;

	// ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	// ACCESS FUNCTIONS
	// ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++


	//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//+++++++++++++++     MESH NODE FUNCTIONS      ++++++++++++++++++++++++++++++++++++++++++++++++
	//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
		
	//+++++++++++++++     THE INTERFACE OF THE SUPERELEMENT MARKERS      ++++++++++++++++++++++++++++++
	//MarkerSuperElementPosition and MarkerSuperElementRigid on the mesh nodes i (meshNodeNumbers) with the weights w_i
	//(weightingFactors); the sums and the weighted rotation are those of SuperElementMarkerInterface (#3450)

	//! compute the part of the marker interface that depends only on the reference configuration; computeRotation for
	//! MarkerSuperElementRigid, with its rotationMode as rotationApproach (0: standard, 1: alternative,
	//! 2: best fit, #3606); ObjectFFRFreducedOrder adds the modal matrices (#2184)
	virtual void InitializeMarkerInterface(const ArrayIndex& meshNodeNumbers, const Vector& weightingFactors, bool computeRotation,
		Index rotationApproach, SuperElementMarkerInterface& markerInterface) const;

	//! the best-fit rotation R of the mesh nodes in the body frame, the rotation of the polar decomposition H = R S of
	//! H = sum_i w_i (x_i - sum_j w_j x_j) (p_i^ref - p_0)^T, and Minv = (tr(S) I - R S R^T)^{-1}, with which the angular
	//! velocity is Minv sum_i w_i (R (p_i^ref - p_0)) x (v_i - sum_j w_j v_j) (#3606); ObjectFFRFreducedOrder forms H
	//! from its modal matrices (#3612)
	virtual void GetMarkerLocalBestFitRotation(const SuperElementMarkerInterface& markerInterface, const ArrayIndex& meshNodeNumbers,
		const Vector& weightingFactors, ConfigurationType configuration, Matrix3D& rotation, Matrix3D& weightingInverse) const;

	//! R and Minv of GetMarkerLocalBestFitRotation from the matrix H (#3612)
	static void BestFitRotationOfMatrix(const Matrix3D& H, Matrix3D& rotation, Matrix3D& weightingInverse);

	//! the angular velocity of the best-fit rotation in the body frame (#3606)
	virtual Vector3D GetMarkerLocalBestFitAngularVelocity(const SuperElementMarkerInterface& markerInterface, const ArrayIndex& meshNodeNumbers,
		const Vector& weightingFactors, ConfigurationType configuration) const;

	//! sum_i w_i * (local position of mesh node i), in the body frame
	virtual Vector3D GetMarkerLocalPosition(const SuperElementMarkerInterface& markerInterface, const ArrayIndex& meshNodeNumbers,
		const Vector& weightingFactors, ConfigurationType configuration) const;

	//! sum_i w_i * (local velocity of mesh node i), in the body frame
	virtual Vector3D GetMarkerLocalVelocity(const SuperElementMarkerInterface& markerInterface, const ArrayIndex& meshNodeNumbers,
		const Vector& weightingFactors, ConfigurationType configuration) const;

	//! the weighted rotation of the mesh nodes in the body frame, W^{-1} sum_i w_i (p_i^ref - p_0) x (u_i - sum_j w_j u_j)
	virtual Vector3D GetMarkerLocalRotation(const SuperElementMarkerInterface& markerInterface, const ArrayIndex& meshNodeNumbers,
		const Vector& weightingFactors, ConfigurationType configuration) const;

	//! the weighted angular velocity of the mesh nodes in the body frame: the rotation with the velocities
	virtual Vector3D GetMarkerLocalAngularVelocity(const SuperElementMarkerInterface& markerInterface, const ArrayIndex& meshNodeNumbers,
		const Vector& weightingFactors, ConfigurationType configuration) const;

	//! the Jacobian of the marker, 3 x GetODE2Size(): for TranslationalVelocity_qt+SuperElement the derivative of the
	//! global velocity of the point localOffset + sum_i w_i (local position of mesh node i) of the body frame, for
	//! AngularVelocity_qt+SuperElement the derivative of the global angular velocity of the weighted rotation;
	//! rotTangentCorrection (the tangent operator TexpSO3 of a Lie group rotation) multiplies W^{-1} in the alternative approach
	virtual void GetAccessFunctionSuperElement(AccessFunctionType accessType, const SuperElementMarkerInterface& markerInterface,
		const ArrayIndex& meshNodeNumbers, const Vector& weightingFactors, const Vector3D& localOffset,
		const Matrix3D& rotTangentCorrection, Matrix& value) const;

	//! the position, rotation, velocity and local angular velocity of the floating frame of the superelement, or of the
	//! global frame if it has none
	void GetReferenceFrame(Vector3D& framePosition, Matrix3D& frameRotationMatrix, Vector3D& frameVelocity,
		Vector3D& frameAngularVelocityLocal, ConfigurationType configuration) const;

	//! the derivative along the Euler parameters of a reference frame on an Euler parameter node, for a marker on the
	//! mesh nodes (CMarker::GetRadialKinematics): of the point frame position + A localVector and of the frame rotation A,
	//! dA/de e = 2 (A - I); radial_q in the columns of the marker's Jacobians; false without such a frame
	bool GetMarkerRadialKinematics(const SuperElementMarkerInterface& markerInterface, const Vector3D& localVector,
		Vector3D& position_r, Matrix3D& frameRotation_r, Vector& radial_q) const;

	//! get extended output variable types for multi-nodal objects with mesh nodes
	virtual OutputVariableType GetOutputVariableTypesSuperElement(Index meshNodeNumber) const
	{ CHECKandTHROWstring("ERROR: illegal call to CObjectSuperElement::GetOutputVariableTypesSuperElement"); return OutputVariableType::_None;}

	//! get extended output variables for multi-nodal objects with mesh nodes
	virtual void GetOutputVariableSuperElement(OutputVariableType variableType, Index meshNodeNumber,
		ConfigurationType configuration, Vector& value) const {
		CHECKandTHROWstring("ERROR: illegal call to CObjectSuperElement::GetOutputVariableSuperElement");
	}

	//! return true, if SuperElement has reference frame node; node number returned in referenceFrameNode, if available
	virtual bool HasReferenceFrame(Index& referenceFrameNode) const
	{
		return false;
	}

	//! the coordinates a marker on the mesh nodes meshNodeNumbers depends on and acts on, into the coordinate lists of
	//! markerInterface: those of the reference frame and of the mesh nodes, in this order; the lists stay empty (all
	//! coordinates of the object) if the mesh nodes are not nodes of the object, as the modes of ObjectFFRFreducedOrder,
	//! or if a mesh node is given twice; needs the global coordinates of the nodes
	void InitializeMarkerCoordinates(const ArrayIndex& meshNodeNumbers, SuperElementMarkerInterface& markerInterface) const;

	//! return the number of mesh nodes, which may be different from number of nodes
	virtual Index GetNumberOfMeshNodes() const
	{
		CHECKandTHROWstring("ERROR: illegal call to CObjectSuperElement::GetNumberOfMeshNodes");
		return 0;
	}

	//! return the number of mesh nodes, which may be different from number of nodes
	virtual CNodeODE2* GetMeshNode(Index meshNodeNumber) const
	{
		CHECKandTHROWstring("ERROR: illegal call to CObjectSuperElement::GetMeshNode");
		return nullptr;
	}

	//does not make sense, because inconsistent with node functions (only position, but no displacements)
	//basic access function to reference (body-fixed) mesh position of a node, which is available in every superelement; meshNodeNumber is the local node number of the (underlying) mesh
	//virtual Vector3D GetMeshNodeReferencePosition(Index meshNodeNumber) const {
	//	CHECKandTHROWstring("ERROR: illegal call to CObjectSuperElement::GetMeshNodeLocalPosition");
	//	return Vector3D({ 0., 0., 0. });
	//}

	//! return the (local) position of a mesh node according to configuration type; use Configuration.Reference to access the mesh reference position; meshNodeNumber is the local node number of the (underlying) mesh
	virtual Vector3D GetMeshNodeLocalPosition(Index meshNodeNumber, ConfigurationType configuration = ConfigurationType::Current) const {
		CHECKandTHROWstring("ERROR: illegal call to CObjectSuperElement::GetMeshNodeLocalPosition");
		return Vector3D({ 0., 0., 0. });
	}

	//! the local position of a mesh node as the superelement draws it: the Visualization configuration with the
	//! deformation scaled by deformationScaleFactor (visualizationSettings.bodies), so that markers follow the body (#1813)
	Vector3D GetMeshNodeLocalPositionVisualization(Index meshNodeNumber, Real deformationScaleFactor) const
	{
		Vector3D position = GetMeshNodeLocalPosition(meshNodeNumber, ConfigurationType::Visualization);
		if (deformationScaleFactor == 1.) { return position; }
		Vector3D referencePosition = GetMeshNodeLocalPosition(meshNodeNumber, ConfigurationType::Reference);
		return referencePosition + deformationScaleFactor * (position - referencePosition);
	}

	//! the global position of a mesh node as the superelement draws it: GetMeshNodeLocalPositionVisualization in the
	//! floating frame, if the superelement has one (#1813)
	Vector3D GetMeshNodePositionVisualization(Index meshNodeNumber, Real deformationScaleFactor) const;

	//! return the (local) velocity of a mesh node according to configuration type; meshNodeNumber is the local node number of the (underlying) mesh
	virtual Vector3D GetMeshNodeLocalVelocity(Index meshNodeNumber, ConfigurationType configuration = ConfigurationType::Current) const {
		CHECKandTHROWstring("ERROR: illegal call to CObjectSuperElement::GetMeshNodeLocalVelocity");
		return Vector3D({ 0., 0., 0. });
	}

	//! return the (local) acceleration of a mesh node according to configuration type; meshNodeNumber is the local node number of the (underlying) mesh
	virtual Vector3D GetMeshNodeLocalAcceleration(Index meshNodeNumber, ConfigurationType configuration = ConfigurationType::Current) const {
		CHECKandTHROWstring("ERROR: illegal call to CObjectSuperElement::GetMeshNodeLocalAcceleration");
		return Vector3D({ 0., 0., 0. });
	}

	//! return the (global) position of a mesh node according to configuration type; this is the node position transformed by the motion of the reference frame; meshNodeNumber is the local node number of the (underlying) mesh
	virtual Vector3D GetMeshNodePosition(Index meshNodeNumber, ConfigurationType configuration = ConfigurationType::Current) const {
		CHECKandTHROWstring("ERROR: illegal call to CObjectSuperElement::GetMeshNodePosition");
		return Vector3D({ 0., 0., 0. });
	}

	//! return the (global) velocity of a mesh node according to configuration type; this is the node position transformed by the motion of the reference frame; meshNodeNumber is the local node number of the (underlying) mesh
	virtual Vector3D GetMeshNodeVelocity(Index meshNodeNumber, ConfigurationType configuration = ConfigurationType::Current) const {
		CHECKandTHROWstring("ERROR: illegal call to CObjectSuperElement::GetMeshNodeVelocity");
		return Vector3D({ 0., 0., 0. });
	}

	//! return the (global) acceleration of a mesh node according to configuration type; this is the node position transformed by the motion of the reference frame; meshNodeNumber is the local node number of the (underlying) mesh
	virtual Vector3D GetMeshNodeAcceleration(Index meshNodeNumber, ConfigurationType configuration = ConfigurationType::Current) const {
		CHECKandTHROWstring("ERROR: illegal call to CObjectSuperElement::GetMeshNodeAcceleration");
		return Vector3D({ 0., 0., 0. });
	}

	//@TODO ObjectSuperElement:
	// - AddMassMatrixSparse(GeneralMatrix& systemMassMatrix, const ArrayIndex& ltgRows, const ArrayIndex& ltgColumns, Real factor)
	// //! Add jacobians and jacobians_t to system jacobian; useful for large problems; Jac and Jac_t only computed if factors!=0
	// - AddJacobianSparse(GeneralMatrix& systemJacobian, const ArrayIndex& ltgRows, const ArrayIndex& ltgColumns, 
	//                     Real factorJac, Real factorJac_t)
	// - 
	// - 
};

//! dv/dq of the point at localPosition of a rigid body node and domega/dq, omega global, by the node's coordinates at
//! fixed velocities, 3 x n each (#3201): the 2D node in closed form; Euler parameters and Tait-Bryan angles by forward
//! differences of the rotation parameters, from the rotation matrix and Glocal of RigidBodyMath, which the node's velocities
//! use; no system state is touched; false for the other nodes (the Lie group nodes)
bool RigidBodyNodeVelocity_q(const CNodeODE2& node, const Vector3D& localPosition, Matrix& velocity_q, Matrix& angularVelocity_q);

//! the derivative of the point at localPosition of an Euler parameter node and of its rotation matrix along the Euler
//! parameters e (#3201): A - I is quadratic in e, so dA/de e = 2 (A - I) and d(A p)/de e = 2 (A - I) p; radial_q = e^T/(e^T e)
//! at the rotation parameters gives the part of a change of the coordinates along e. The rotation Jacobian A Glocal has
//! no such direction (Glocal e = 0), while the system differentiates A(e) off the unit sphere too, where the predictor of
//! the time integration puts e; false for the other nodes, whose rotation matrix stays orthogonal
bool RigidBodyNodeRadialKinematics(const CNodeODE2& node, const Vector3D& localPosition, Vector3D& position_r, Matrix3D& rotation_r, Vector& radial_q);

#endif
