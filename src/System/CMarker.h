/** ***********************************************************************************************
* @class        CMarker
* @brief        A marker is the interface between forces and their application (body, node, etc.) as well as the interface between the Sensor and the sensor position; this means, forces are applied to markers and they know how to apply the force to the body or node
*
* @author       Gerstmayr Johannes (Original implementation / Maintainer / Prompting)
* @AI-use       Modified by Anthropic Claude Code
* @date         2018-05-18 (generated)
* @date         2019-05-07 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
				- email: johannes.gerstmayr@uibk.ac.at
				- weblink: https://github.com/jgerstmayr/EXUDYN
				
************************************************************************************************ */
#ifndef CMARKER__H
#define CMARKER__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "Main/MarkerData.h" 


class UserFunctionBase;

class CMarker // 
{
protected: // 

public: // 

	virtual ~CMarker() {} //added for correct deletion of derived classes
	// access functions
  //! clone object; specifically for copying instances of derived class, for automatic memory management e.g. in ObjectContainer
	virtual CMarker* GetClone() const { return new CMarker(*this); }

	//! determine type of marker in order to decide according action in assembly; to be filled in derived class
	virtual Marker::Type GetType() const {
		CHECKandTHROWstring("Invalid call to CMarker::Type");
		return Marker::_None;
	}

	//! if body marker: get object number (otherwise exception)
	virtual Index GetObjectNumber(Index localIndex = 0) const {
		CHECKandTHROWstring("Invalid call to CMarker::GetObjectNumber");
		return EXUstd::InvalidIndex;
	}

	//! if body marker: get object number (otherwise exception)
	virtual void SetObjectNumber(Index objectNumber, Index localIndex = 0) {
		CHECKandTHROWstring("Invalid call to CMarker::SetObjectNumber");
	}

	//! if body marker: get object number (otherwise exception)
	virtual Index GetNumberOfObjects() const { CHECKandTHROWstring("Invalid call to CMarker::GetNumberOfObjects"); return 1; }

	//! if node marker: get node number (otherwise exception); localIndex for a marker on several nodes (#3236)
	virtual Index GetNodeNumber(Index localIndex = 0) const {
		CHECKandTHROWstring("Invalid call to CMarker::GetNodeNumber");
		return EXUstd::InvalidIndex;
	}

	//! if node marker: change the node number (otherwise exception); localIndex for a marker on several nodes (#3236)
	virtual void SetNodeNumber(Index nodeNumber, Index localIndex = 0) {
		CHECKandTHROWstring("Invalid call to CMarker::SetNodeNumber");
	}

	//! the number of nodes of a node marker: 1, more for MarkerNodeUser (#3236)
	virtual Index GetNumberOfNodes() const { return 1; }

	//! if marker is of coordinate type: return coordinate of node or body
	//! the local position on the body, for markers that have one (#2744); false otherwise
	virtual bool GetLocalPosition(Vector3D& localPosition) const { return false; }

	virtual Index GetCoordinateNumber() const {
		CHECKandTHROWstring("Invalid call to CMarker::GetCoordinateNumber");
		return EXUstd::InvalidIndex;
	}

	//! compute current position of marker in global frame; some position should always be available for marker (also temperatur ...)
	virtual void GetPosition(const CSystemData& cSystemData, Vector3D& position, ConfigurationType configuration = ConfigurationType::Current) const {
		CHECKandTHROWstring("Invalid call to CMarker::GetPosition");
	}

	//! compute current velocity of marker in global frame; this function could be erased from CMarker (CAUTION: derived class CMarkerPosition uses override)
	virtual void GetVelocity(const CSystemData& cSystemData, Vector3D& velocity, ConfigurationType configuration = ConfigurationType::Current) const {
		CHECKandTHROWstring("Invalid call to CMarker::GetVelocity");
	}

	//! return configuration dependent rotation matrix of node; returns always a 3D Matrix
	virtual void GetRotationMatrix(const CSystemData& cSystemData, Matrix3D& rotationMatrix, ConfigurationType configuration = ConfigurationType::Current) const {
		CHECKandTHROWstring("Invalid call to CMarker::GetRotationMatrix");
	}

	//! return configuration dependent angular velocity of node; returns always a 3D Vector
	virtual void GetAngularVelocity(const CSystemData& cSystemData, Vector3D& angularVelocity, ConfigurationType configuration = ConfigurationType::Current) const {
		CHECKandTHROWstring("Invalid call to CMarker::GetAngularVelocity");
	}

	//! return configuration dependent angular velocity of node; returns always a 3D Vector
	virtual void GetAngularVelocityLocal(const CSystemData& cSystemData, Vector3D& angularVelocity, ConfigurationType configuration = ConfigurationType::Current) const {
		CHECKandTHROWstring("Invalid call to CMarker::GetAngularVelocity");
	}

	virtual void PostNewtonStep(CSystemData& cSystemData, const MarkerData& markerData) {
		CHECKandTHROWstring("Invalid call to CMarker::PostNewtonStep");
	}

	//! a parameter of the marker was changed through the Python interface (#3450)
	virtual void ParametersHaveChanged() {}
	//! operations done after Assemble(), after those of the objects, if the system is consistent (#3450)
	virtual void PostAssemble(const CSystemData& cSystemData) {}
	//! operations done when the coordinates of the system are assembled, before the coordinate lists of the connectors
	//! and loads
	virtual void AssembleCoordinates(const CSystemData& cSystemData) {}
	//! the global ODE2 coordinates of a marker on an object that depends on a part of the coordinates of the object only,
	//! in the order of the columns of its Jacobians; nullptr: all coordinates of its objects
	virtual const ArrayIndex* GetODE2CoordinateSubset() const { return nullptr; }

	//! true if the marker calls Python user functions itself (MarkerBodyUser, #3065): it and what depends on it are drawn in
	//! the main thread (#3003)
	virtual bool AccessFunctionsCallUserFunctions() const { return false; }
	//! the derivative of the Jacobian is given, as the type says, unless the marker knows better from the system, e.g.
	//! MarkerKinematicTreeRigid on a tree with a floating base (#1549)
	virtual bool HasJacobianDerivative(const CSystemData& cSystemData) const { return (GetType() & Marker::JacobianDerivativeAvailable) != 0; }
	//! the user functions of the item, for the lists of the parallel loops (#2978); the generated items with user functions list them
	virtual void GetUserFunctions(ResizableArray<const UserFunctionBase*>& list) const {}

	//should be filled directly into markerdata
	////! Jacobian of position with respect to all body/node DOF
	//virtual void GetPositionJacobian(const CSystemData& cSystemData, Matrix& jacobian) const {
	//	CHECKandTHROWstring("Invalid call to CMarker::GetPositionJacobian");
	//}

	//! compute markerdata: fill in according data, which is used by force or constraint; some computations could be saved, if constraint::GetRequestedMarkerType would be used
	virtual void ComputeMarkerData(const CSystemData& cSystemData, bool computeJacobian, MarkerData& markerData) const {
		CHECKandTHROWstring("Invalid call to CMarker::ComputeMarkerData");
	}

	//! compute markerdata: fill in according data for derivative of jacobian times 6D vector v6D, e.g.: d(Jpos.T @ v6D[0:3])/dq
	//! L0 of the connector interface (#2745): position and velocity only; every position marker has GetPosition and GetVelocity
	virtual void GetKinematicsPosition(const CSystemData& cSystemData, MarkerPosition<Real>& kinematics) const
	{
		Vector3D p, v;
		GetPosition(cSystemData, p);
		GetVelocity(cSystemData, v);
		kinematics.position = p;
		kinematics.velocity = v;
	}

	//! L0 with the Jacobians, for the Jacobian chains (#2745): the kinematics of a position marker, and its position
	//! Jacobian in temp.positionJacobian; the default computes the marker data, in a structure of the thread's pool
	virtual void GetKinematicsJacobianPosition(const CSystemData& cSystemData, MarkerPosition<Real>& kinematics, MarkerTemp& temp) const
	{
		TemporaryMarkerDataStructure temporary;
		const MarkerData& markerData = ComputeMarkerDataInto(cSystemData, temporary);
		kinematics.position = markerData.position;
		kinematics.velocity = markerData.velocity;
		temp.positionJacobian.CopyFrom(markerData.positionJacobian);
	}

	//! L0 with the Jacobians of a rigid marker: frame and velocities, and the position and rotation Jacobians in temp
	virtual void GetKinematicsJacobianRigid(const CSystemData& cSystemData, MarkerRigid<Real>& kinematics, MarkerTemp& temp) const
	{
		TemporaryMarkerDataStructure temporary;
		const MarkerData& markerData = ComputeMarkerDataInto(cSystemData, temporary);
		CHECKandTHROW(markerData.velocityAvailable, "CMarker::GetKinematicsJacobianRigid: the marker provides no velocity", ExudynModelError);
		kinematics.frame = HomogeneousTransformation(markerData.orientation, markerData.position);
		kinematics.velocity = markerData.velocity;
		kinematics.angularVelocityLocal = markerData.angularVelocityLocal;
		temp.positionJacobian.CopyFrom(markerData.positionJacobian);
		temp.rotationJacobian.CopyFrom(markerData.rotationJacobian);
	}

	//! L0 with the Jacobian of a coordinate marker: value and time derivative, and the 1 x n Jacobian in temp.coordinateJacobian
	virtual void GetKinematicsJacobianCoordinate(const CSystemData& cSystemData, MarkerCoordinate<Real>& kinematics, MarkerTemp& temp) const
	{
		TemporaryMarkerDataStructure temporary;
		const MarkerData& markerData = ComputeMarkerDataInto(cSystemData, temporary);
		CHECKandTHROW(markerData.velocityAvailable, "CMarker::GetKinematicsJacobianCoordinate: the marker provides no velocity", ExudynModelError);
		kinematics.value = markerData.vectorValue[0];
		kinematics.value_t = markerData.vectorValue_t[0];
		temp.coordinateJacobian.CopyFrom(markerData.jacobian);
	}

	//! number of ODE2 coordinates the marker acts on: the columns of its position Jacobian; the default forms the Jacobian
	//! into temp, which the default AddGeneralizedForce then uses
	virtual Index GetODE2Size(const CSystemData& cSystemData, MarkerTemp& temp) const
	{
		MarkerPosition<Real> kinematics;
		GetKinematicsJacobianPosition(cSystemData, kinematics, temp);
		return temp.positionJacobian.NumberOfColumns();
	}

	//! add J_pos^T force to ode2Lhs, the marker's part of the connector's vector (#2745); after GetODE2Size with the same temp
	virtual void AddGeneralizedForce(const CSystemData& cSystemData, const Vector3D& force, MarkerTemp& temp, LinkedDataVector& ode2Lhs) const
	{
		EXUmath::MultMatrixTransposedVectorAdd(temp.positionJacobian, force, ode2Lhs);
	}

	//! L0 of a rigid marker (#2745): its frame and velocities; returns the number of ODE2 coordinates it acts on; the default
	//! is the L0 with the Jacobians, which AddGeneralizedForceTorque then uses
	virtual Index GetKinematicsRigid(const CSystemData& cSystemData, MarkerRigid<Real>& kinematics, MarkerTemp& temp) const
	{
		GetKinematicsJacobianRigid(cSystemData, kinematics, temp);
		return temp.rotationJacobian.NumberOfColumns();
	}

	//! add J_pos^T force + J_rot^T torque (both global) to ode2Lhs (#2745); after GetKinematicsRigid with the same temp
	virtual void AddGeneralizedForceTorque(const CSystemData& cSystemData, const Vector3D& force, const Vector3D& torque, MarkerTemp& temp,
		LinkedDataVector& ode2Lhs) const
	{
		if (temp.positionJacobian.NumberOfColumns() != 0)
		{
			EXUmath::MultMatrixTransposedVectorAdd(temp.positionJacobian, force, ode2Lhs);
		}
		EXUmath::MultMatrixTransposedVectorAdd(temp.rotationJacobian, torque, ode2Lhs);
	}

	//! L0 of a coordinate marker (#2745): its value and time derivative; returns the number of ODE2 coordinates it acts on;
	//! the default is the L0 with the Jacobian, which AddGeneralizedForceCoordinate then uses
	virtual Index GetKinematicsCoordinate(const CSystemData& cSystemData, MarkerCoordinate<Real>& kinematics, MarkerTemp& temp) const
	{
		GetKinematicsJacobianCoordinate(cSystemData, kinematics, temp);
		return temp.coordinateJacobian.NumberOfColumns();
	}

	//! add J^T force to ode2Lhs, the marker's part of the connector's vector (#2745); after GetKinematicsCoordinate with the same temp
	virtual void AddGeneralizedForceCoordinate(const CSystemData& cSystemData, Real force, MarkerTemp& temp, LinkedDataVector& ode2Lhs) const
	{
		const ResizableMatrix& jacobian = temp.coordinateJacobian;
		for (Index i = 0; i < jacobian.NumberOfColumns(); i++) { ode2Lhs[i] += jacobian(0, i) * force; }
	}

	//! add factor * d(J^T v6D)/dq of the marker to jacobian at (offset, offset), for the Jacobian chains (#2745); nothing
	//! where the derivative is zero
	void AddJacobianDerivative(const CSystemData& cSystemData, const Vector6D& v6D, Real factor, Index offset, ResizableMatrix& jacobian) const
	{
		TemporaryMarkerDataStructure temporary;
		temporary.Get().SetNumberOfMarkerData(1);
		MarkerData& markerData = temporary.Get().GetMarkerData(0);
		ComputeMarkerDataJacobianDerivative(cSystemData, v6D, markerData);
		if (markerData.jacobianDerivative.NumberOfRows() != 0)
		{
			jacobian.AddSubmatrix(markerData.jacobianDerivative, offset, offset, factor);
		}
	}

	//! the marker data with the Jacobians, computed into a structure of the thread's pool, which lives as long as temporary
	const MarkerData& ComputeMarkerDataInto(const CSystemData& cSystemData, TemporaryMarkerDataStructure& temporary) const
	{
		temporary.Get().SetNumberOfMarkerData(1);
		MarkerData& markerData = temporary.Get().GetMarkerData(0);
		ComputeMarkerData(cSystemData, true, markerData);
		return markerData;
	}

	virtual void ComputeMarkerDataJacobianDerivative(const CSystemData& cSystemData, const Vector6D& v6D, MarkerData& markerData) const {
		CHECKandTHROWstring("Invalid call to CMarker::ComputeMarkerDataJacobianDerivative");
	}

	//! dv/dq and domega/dq (#3201): the derivatives of the marker's velocity and of its global angular velocity by its
	//! ODE2 coordinates at fixed velocities, 3 x n each, in the columns of its Jacobians; for a coordinate marker the
	//! 1 x n derivative of value_t and angularVelocity_q 0 x 0; false if the marker does not provide them
	virtual bool GetVelocity_q(const CSystemData& cSystemData, Matrix& velocity_q, Matrix& angularVelocity_q) const { return false; }

	//! the derivative of the marker's position and rotation matrix along the Euler parameters of its node (#3201), the
	//! direction which its rotation Jacobian lacks (G e = 0) and which the system differentiates, and the row radial_q
	//! (n entries, in the columns of its Jacobians) that gives the part of a change of the coordinates along it; false if
	//! the marker has no such direction
	virtual bool GetRadialKinematics(const CSystemData& cSystemData, Vector3D& position_r, Matrix3D& rotation_r, Vector& radial_q) const { return false; }

	//! the curve of a curve marker (type Curve) at segment and s, internals/curves.md section 3; the Jacobians only for
	//! the current configuration
	virtual void ComputeCurveData(const CSystemData& cSystemData, Index segment, Real s, bool computeJacobian, CurveMarkerData& curveData,
		ConfigurationType configuration) const {
		CHECKandTHROWstring("Invalid call to CMarker::ComputeCurveData");
	}
	//! the segment that contains s, of a curve marker
	virtual Index FindCurveSegment(Real s) const { CHECKandTHROWstring("Invalid call to CMarker::FindCurveSegment"); return 0; }
	//! the active segment of a curve marker after a converged step: the segment that contains s if s has left segment
	//! by more than hysteresis, else segment; jumps is the number of segments passed
	virtual Index SwitchCurveSegment(Index segment, Real s, Real hysteresis, Index& jumps) const { CHECKandTHROWstring("Invalid call to CMarker::SwitchCurveSegment"); return 0; }
	//! the marker whose coordinates and frame this marker uses (a curve on a rigid marker), or invalid: the lists of
	//! the coordinates of a connector take those of that marker
	virtual Index GetCarrierMarkerNumber() const { return EXUstd::InvalidIndex; }
	//! the number of the markers this marker is made of (the two rigid markers of a relative coordinate marker); 0 for
	//! a marker on objects or nodes
	virtual Index GetNumberOfMarkers() const { return 0; }
	//! the marker localIndex of the markers this marker is made of
	virtual Index GetMarkerNumber(Index localIndex) const { CHECKandTHROWstring("Invalid call to CMarker::GetMarkerNumber"); return EXUstd::InvalidIndex; }
	//! appends the ODE2 coordinates of a curve marker on which the curve at segment depends, in the order of the columns
	//! of its Jacobians; segment = -1: all coordinates of the curve
	virtual void GetCurveODE2Coordinates(const CSystemData& cSystemData, Index segment, ArrayIndex& ltgODE2) const { CHECKandTHROWstring("Invalid call to CMarker::GetCurveODE2Coordinates"); }
	//! the range of the curve parameter of a curve marker and its number of segments; periodic: a closed curve, of the
	//! period sEnd - sStart
	virtual void GetCurveRange(Real& sStart, Real& sEnd, Index& numberOfSegments, bool& periodic) const { CHECKandTHROWstring("Invalid call to CMarker::GetCurveRange"); }
	//! the range of the curve parameter of a segment of a curve marker (#3699)
	virtual void GetCurveSegmentRange(Index segment, Real& sStart, Real& sEnd) const { CHECKandTHROWstring("Invalid call to CMarker::GetCurveSegmentRange"); }
	//! true if the coordinates of a curve marker depend on the segment, so that a user updates its lists with the segment
	virtual bool CurveCoordinatesDependOnSegment() const { return false; }
	//! the change of a curve marker at fixed segment and s with its coordinates, for the analytic Jacobian of a user
	//! (#3698): forceJacobian_q = d(J_pos^T force)/dq, the change of the force it distributes to its coordinates, and
	//! velocity_q = d(velocity)/dq at fixed velocity coordinates, in the coordinates of the segment; false if the
	//! marker does not give them
	virtual bool ComputeCurveJacobianDerivative(const CSystemData& cSystemData, Index segment, Real s, const Vector3D& force,
		ResizableMatrix& forceJacobian_q, ResizableMatrix& velocity_q) const { return false; }

	//! the surface of a surface marker (type Surface) at patch and (u, v), internals/surfaces.md section 3; the Jacobians only
	//! for the current configuration
	virtual void ComputeSurfaceData(const CSystemData& cSystemData, Index patch, Real u, Real v, bool computeJacobian,
		SurfaceMarkerData& surfaceData, ConfigurationType configuration) const {
		CHECKandTHROWstring("Invalid call to CMarker::ComputeSurfaceData");
	}
	//! the closest point of a surface marker to the global point x: on patch, started at (u, v), or with allPatches over
	//! the patches whose boxes are closer to x than searchDistance; returns false if the iteration did not converge
	virtual bool ClosestSurfacePoint(const CSystemData& cSystemData, const Vector3D& x, Index& patch, Real& u, Real& v,
		bool allPatches, Real searchDistance, ConfigurationType configuration) const {
		CHECKandTHROWstring("Invalid call to CMarker::ClosestSurfacePoint"); return false;
	}
	//! the number of patches of a surface marker
	virtual Index NumberOfSurfacePatches() const { CHECKandTHROWstring("Invalid call to CMarker::NumberOfSurfacePatches"); return 0; }
	//! appends the ODE2 coordinates of a surface marker on which the surface at patch depends, in the order of the
	//! columns of its Jacobians; patch = -1: all coordinates of the surface
	virtual void GetSurfaceODE2Coordinates(const CSystemData& cSystemData, Index patch, ArrayIndex& ltgODE2) const { CHECKandTHROWstring("Invalid call to CMarker::GetSurfaceODE2Coordinates"); }
	//! true if the coordinates of a surface marker depend on the patch, so that a user updates its lists with the patch
	virtual bool SurfaceCoordinatesDependOnPatch() const { return false; }
	//! the patches of a surface marker across the four edges u = 0, u = 1, v = 0, v = 1 of patch, -1 where there is
	//! none (a free edge, the collapsed edge of a triangle); built at Assemble
	virtual void SurfacePatchNeighbours(Index patch, Index neighbours[4]) const { for (Index k = 0; k < 4; k++) { neighbours[k] = -1; } }

	//! true if a surface marker gives the forces of a pressure on its faces in the mode, ComputeSurfacePressure; false
	//! with the reason in errorString
	virtual bool GivesSurfacePressure(const CSystemData& cSystemData, PressureMode mode, STDstring& errorString) const {
		errorString = "the marker does not give the forces of a surface pressure"; return false;
	}
	//! the generalized forces of a pressure on the faces of a surface marker, positive against their outward normals, on
	//! the coordinates of GetSurfaceODE2Coordinates(-1), into generalizedLoad if not nullptr; with jacobian, factor times
	//! their derivative by these coordinates appended to jacobian, with the global indices ltg of these coordinates
	virtual void ComputeSurfacePressure(const CSystemData& cSystemData, Real pressure, PressureMode mode, Vector* generalizedLoad,
		SparseTripletVector* jacobian, const ArrayIndex* ltg, Real factor) const {
		CHECKandTHROWstring("Invalid call to CMarker::ComputeSurfacePressure");
	}
	//! the positions of the nodes of a face of a surface marker in the configuration, the displacements of the
	//! Visualization configuration scaled by deformationScaleFactor; returns the number of nodes of the face
	virtual Index GetSurfaceFacePositions(const CSystemData& cSystemData, Index face, ConfigurationType configuration,
		Real deformationScaleFactor, Vector3D* positions) const {
		CHECKandTHROWstring("Invalid call to CMarker::GetSurfaceFacePositions"); return 0;
	}

	//! GetOutputVariable with type; writes values into value and returns true, if successful
	virtual bool GetOutputVariable(const CSystemData& cSystemData, OutputVariableType variableType, ConfigurationType configuration, Vector& value) const;

	virtual OutputVariableType GetOutputVariableTypes() const;
	//! the output variable types with the accelerations, where the marker provides them for its body or node
	OutputVariableType GetOutputVariableTypes(const CSystemData& cSystemData) const;
	//! true if GetAcceleration gives the acceleration (or angular acceleration) of this marker
	bool ProvidesAcceleration(const CSystemData& cSystemData, OutputVariableType variableType) const;
	//! the acceleration or angular acceleration of the marker from its body or node, or from its Jacobian and GetVelocity_q; false if not available
	bool GetAcceleration(const CSystemData& cSystemData, OutputVariableType variableType, ConfigurationType configuration, Vector& value) const;

	//! dimension, which an according connector would have
	virtual Index GetDimension(const CSystemData& cSystemData) const {
		CHECKandTHROWstring("Invalid call to CMarker::Dimension");
		return EXUstd::InvalidIndex;
	}

	virtual void Print(std::ostream& os) const
	{
		os << "CMarker";
		os << "\n";
	}

	friend std::ostream& operator<<(std::ostream& os, const CMarker& object)
	{
		object.Print(os);
		return os;
	}

};


#endif
