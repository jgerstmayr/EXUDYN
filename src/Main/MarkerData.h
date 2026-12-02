/** ***********************************************************************************************
* @class        MarkerData
* @brief        A data structure used to transferdata between markers and connectors/loads during computation
*
* @author       Gerstmayr Johannes
* @date         2018-06-13 (generated)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN
                
************************************************************************************************ */
#ifndef MARKERDATA__H
#define MARKERDATA__H

#include "Utilities/ReleaseAssert.h"
#include <initializer_list>
#include "Utilities/BasicDefinitions.h" //defines Real
#include "Utilities/FlatArray.h"
#include "Utilities/ResizableArray.h" 
#include "Linalg/ResizableMatrix.h"
#include "Utilities/AutomaticDifferentiation.h"
#include "Linalg/RigidBodyMath.h" 


//! a structure, which contains temporary data from markers (position, orientation, velocity, Jacobians, ...)
class MarkerData
{
public:
	Vector3D position;			//position of marker
	Vector3D velocity;			//velocity of marker
	Matrix3D orientation;//rotation matrix describing orientation of marker
	//ResizableMatrix orientation;//rotation matrix describing orientation of marker
	Vector3D angularVelocityLocal;	//local (=body fixed) angular velocity of marker

	ResizableMatrix positionJacobian;	//d(pos)/dq
	ResizableMatrix rotationJacobian;	//d(omega)/dq_t
	ResizableMatrix jacobian;	//general jacobian, e.g. for coordinate marker; ?d(Rotv123)/dq for rigid bodies?

	//ResizableMatrix positionJacobianDerivative;	//d(d(pos)/dq*v)/dq //depends on connector configuration!!!
	//ResizableMatrix rotationJacobianDerivative;	//d(d(omega)/dq_t*v)/dq //depends on connector configuration!!!
	ResizableMatrix jacobianDerivative;	//general d(jacobian*v)/dq; has always (size of q) x (size of q)

	//removed and replaced by vectorValue! Real value;					//general value, e.g. for coordinate marker
	//removed and replaced by vectorValue_t! Real value_t;				//general value at velocity level, e.g. for coordinate marker
	ResizableVector vectorValue;//general vector value, e.g. for ANCF shape marker; changed from Vector to ResizableVector to avoid memory allocation
	ResizableVector vectorValue_t;		//general vector value at velocity level, e.g. for ANCF shape marker; changed from Vector to ResizableVector to avoid memory allocation

	bool velocityAvailable;		//used for value/value_t, vectorValue/vectorValue_t, position/velocity, ... to determine, if velocities are available

	//! helper function for e.g. CMarkerBodyCable2DCoordinates:
	const Real& GetHelper() const { return angularVelocityLocal[0]; }
	Real& GetHelper() { return angularVelocityLocal[0]; }
	const Real& GetHelper2() const { return angularVelocityLocal[1]; }
	Real& GetHelper2() { return angularVelocityLocal[1]; }
	const ResizableMatrix& GetHelperMatrix() const { return jacobianDerivative; }
	ResizableMatrix& GetHelperMatrix() { return jacobianDerivative; }
};

//! the data of a curve marker at a curve parameter s, all global (internals/curves.md section 3): the position r and its
//! derivatives by s, the frame [t, n, b] and the curvature vector with its derivative, the velocity and the angular
//! velocity of the curve point at fixed s, and with the Jacobians their derivatives by the velocity coordinates of the
//! marker and the derivative of the position Jacobian by s; a user that moves along the curve adds r' s_t
class CurveMarkerData
{
public:
	Vector3D position[4];			//!< r, r', r'', r''' by s
	Matrix3D frame;					//!< the columns t, n, b
	Vector3D curvature;				//!< kappa, frame' = kappa~ frame
	Vector3D curvature_s;			//!< the derivative of kappa by s
	Vector3D velocity;				//!< the velocity of the point at fixed s
	Vector3D angularVelocity;		//!< the angular velocity of the frame at fixed s
	bool frameValid;				//!< false where the director of the curve is parallel to the tangent
	ResizableMatrix positionJacobian;	//!< d(velocity)/d(q_t), at fixed s
	ResizableMatrix rotationJacobian;	//!< d(angularVelocity)/d(q_t)
	ResizableMatrix positionJacobian_s;	//!< the derivative of positionJacobian by s
	ResizableMatrix curvatureJacobian;	//!< the derivative of the curvature vector by the coordinates, at fixed s
};

//! the data of a surface marker at the parameters (u, v) of a patch, all global (internals/surfaces.md section 3): the
//! position r, its derivatives by u and v to the second order, the unit normal and its derivatives, the velocity and
//! the angular velocity of the surface point at fixed (u, v), and with the Jacobians their derivatives by the velocity
//! coordinates of the marker
class SurfaceMarkerData
{
public:
	Vector3D position;				//!< r
	Vector3D r_u, r_v;				//!< the tangents
	Vector3D r_uu, r_uv, r_vv;		//!< the second derivatives
	Vector3D normal;				//!< the unit normal
	Vector3D normal_u, normal_v;	//!< the derivatives of the normal by u and v
	Vector3D velocity;				//!< the velocity of the point at fixed (u, v)
	Vector3D angularVelocity;		//!< the angular velocity of the surface at the point
	bool normalValid;				//!< false where the tangents are parallel
	bool twoSided = false;			//!< the mid-surface of a layer, contacts on both sides; false: on the side of the normal
	Real halfThickness = 0.;		//!< half the thickness of the layer of a two-sided surface
	ResizableMatrix positionJacobian;	//!< d(velocity)/d(q_t), at fixed (u, v)
	ResizableMatrix rotationJacobian;	//!< d(angularVelocity)/d(q_t)
};

//this class contains several MarkerData structures ==> derive from this class for special connectors
class MarkerDataStructure
{
public:
	static const Index staticNumberOfMarkerData = 2; //! this is the absolute minimum of MarkerData; some functions access first markerData without checks (as it is always possible)
private:
	MarkerData markerDataStatic[staticNumberOfMarkerData]; //!< for 0-2 markerData, otherwise use dynamic array !
	MarkerData* markerData;					//!< dynamic marker data
	Index numberOfMarkerData;				//!< currently operated marker data size; to check inconsistencies
	Index allocatedMarkerDataSize;			//!< size of allocated data; either 0 or larger than staticNumberOfMarkerData
	
	//further transmitted data:
	Real t;									//!< add time for user functions or time in constraints, because they do not have nodes
	LinkedDataVector lagrangeMultipliers;	//!< for constraint equation evaluation; WORKAROUND, in order not to access system coordinates in ComputeAlgebraicEquations

public:
	//! initialize with static markerdata; works as in old case with static data; no memory allocation
	MarkerDataStructure()
	{
		//pout << "MarkerDataStructure()\n";
		//this is the standard:
		allocatedMarkerDataSize = 0;
		ResetMarkerData();
	};

	//! copy constructor; needed, because linking of markerData needs to be assigned to copied data!
	MarkerDataStructure(const MarkerDataStructure& data)
	{
		CopyFrom(data);
	}

	//! copy data from other object, do not delete local data
	void CopyFrom(const MarkerDataStructure& data)
	{
		for (Index i = 0; i < staticNumberOfMarkerData; i++)
		{
			markerDataStatic[i] = data.markerDataStatic[i];
		}

		numberOfMarkerData = data.numberOfMarkerData;
		allocatedMarkerDataSize = data.allocatedMarkerDataSize;
		t = data.t;
		lagrangeMultipliers = data.lagrangeMultipliers;

		if (allocatedMarkerDataSize == 0)
		{
			markerData = &markerDataStatic[0];
		}
		else
		{
			markerData = new MarkerData[allocatedMarkerDataSize](); //() adds initialization (needed for ResizableVector, etc.)
			for (Index i = 0; i < allocatedMarkerDataSize; i++) //initialize data
			{
				markerData[i] = data.markerData[i];
			}
		}
	}

	//! remove move constructor as this needs to be designed specially
	MarkerDataStructure(MarkerDataStructure&& other) = delete;

	//! special assignment operator as with copy constructor
	MarkerDataStructure& operator=(const MarkerDataStructure& data)
	{
		if (this == &data) { return *this; }

		ResetMarkerData();
		CopyFrom(data);
		return *this;
	}
	//! reset function if reset for temporary data needed
	void ResetMarkerData()
	{
		if (allocatedMarkerDataSize)
		{
			delete[] markerData;
			allocatedMarkerDataSize = 0;
		}
		markerData = &markerDataStatic[0];
		numberOfMarkerData = staticNumberOfMarkerData;
	}

	//! adjust memory to larger number of MarkerData if needed
	void SetNumberOfMarkerData(Index size)
	{
		//pout << "SetNumberOfMarkerData: " << size << "()\n";
		//CHECKandTHROW(size == 2, "MarkerDataStructure::SetNumberOfMarkerData called with size != 2");
		if (size > staticNumberOfMarkerData && size > allocatedMarkerDataSize)
		{
			//in this case, we need (possibly more) allocated data
			if (allocatedMarkerDataSize)
			{
				delete[] markerData;
			}
			markerData = new MarkerData[size](); //() adds initialization (needed for ResizableVector, etc.)
			//for (Index i = 0; i < size; i++) //initialize data
			//{
			//	markerData[i] = MarkerData();
			//}
			allocatedMarkerDataSize = size;
		}

		numberOfMarkerData = size;
	}

	virtual ~MarkerDataStructure()
	{
		if (allocatedMarkerDataSize)
		{
			delete[] markerData;
		}
	}

	static Index GetMaxNumberOfMarkerData() { return EXUstd::MAXINDEX; }
	
	//! get number of marker Data structures ==> for conventional connectors it is 2, but could be different for complex joints (e.g. sliding joint)
	Index GetNumberOfMarkerData() const { return numberOfMarkerData; }

	//! read access to markerData
	const MarkerData& GetMarkerData(const Index& i) const { 
		CHECKandTHROW(i < numberOfMarkerData, "GetMarkerData const: invalid index");
		return markerData[i]; 
	}
	//! write access to markerData
	MarkerData& GetMarkerData(const Index& i) { 
		CHECKandTHROW(i < numberOfMarkerData, "GetMarkerData: invalid index");
		return markerData[i];
	}

	//! write access to time t
	void SetTime(Real time) { t = time; }
	//! write access to time t
	Real GetTime() const { return t; }

	//! read access to lagrangeMultipliers
	const LinkedDataVector& GetLagrangeMultipliers() const { return lagrangeMultipliers; }
	//! write access to lagrangeMultipliers
	LinkedDataVector& GetLagrangeMultipliers() { return lagrangeMultipliers; }

	////! read access to connectorForceJac
	//const ResizableVector& GetConnectorForceJac() const { return connectorForceJac; }
	////! write access to connectorForceJac
	//ResizableVector& GetConnectorForceJac() { return connectorForceJac; }
};

//! a MarkerDataStructure for one evaluation outside the system loop - an output variable, a sensor, the physics of a
//! contact connector -, taken from a pool per thread, so that its vectors are allocated once (#2745); a level per nested
//! use, as a Python user function may evaluate another connector meanwhile; deeper than the pool, it owns one
class TemporaryMarkerDataStructure
{
	static const Index poolSize = 4;
	static Index& Depth() { static thread_local Index depth = 0; return depth; }
	static MarkerDataStructure* Pool() { static thread_local MarkerDataStructure pool[poolSize]; return pool; }
	Index level;
	MarkerDataStructure* owned = nullptr;
public:
	TemporaryMarkerDataStructure() : level(Depth()++) { if (level >= poolSize) { owned = new MarkerDataStructure(); } }
	~TemporaryMarkerDataStructure() { delete owned; Depth()--; }
	TemporaryMarkerDataStructure(const TemporaryMarkerDataStructure&) = delete;
	TemporaryMarkerDataStructure& operator=(const TemporaryMarkerDataStructure&) = delete;
	MarkerDataStructure& Get() { return owned ? *owned : Pool()[level]; }
};


//DELETE:
//OLD const-sized MarkerData:
//this class contains several MarkerData structures ==> derive from this class for special connectors
//class MarkerDataStructure
//{
//public:
//	//static const Index numberOfMarkerData = 2;
//	Index GetMaxNumberOfMarkerData() const { return 2; }
//private:
//	MarkerData markerData[numberOfMarkerData]; //for 0-2 markerData, otherwise use dynamic array !
//	Real t; //!< add time for user functions or time in constraints, because they do not have nodes
//	LinkedDataVector lagrangeMultipliers; //for constraint equation evaluation; WORKAROUND, in order not to access system coordinates in ComputeAlgebraicEquations
//	//ResizableVector connectorForceJac; //for computation of connector jacobian; WORKAROUND; needs to be filled by connector on ComputeODE2LHS
//
//public:
//	//! get number of marker Data structures ==> for conventional connectors it is 2, but could be different for complex joints (e.g. sliding joint)
//	Index GetNumberOfMarkerData() const { return numberOfMarkerData; }
//	//! read access to markerData
//	const MarkerData& GetMarkerData(const Index& i) const { return markerData[i]; }
//	//! write access to markerData
//	MarkerData& GetMarkerData(const Index& i) { return markerData[i]; }
//
//	//! write access to time t
//	void SetTime(Real time) { t = time; }
//	//! write access to time t
//	Real GetTime() const { return t; }
//
//	//! read access to lagrangeMultipliers
//	const LinkedDataVector& GetLagrangeMultipliers() const { return lagrangeMultipliers; }
//	//! write access to lagrangeMultipliers
//	LinkedDataVector& GetLagrangeMultipliers() { return lagrangeMultipliers; }
//
//	////! read access to connectorForceJac
//	//const ResizableVector& GetConnectorForceJac() const { return connectorForceJac; }
//	////! write access to connectorForceJac
//	//ResizableVector& GetConnectorForceJac() { return connectorForceJac; }
//};


//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//THE CONNECTOR INTERFACE OF RG14 (#2745): a connector reads only the kinematics of its markers (L0), computes its
//force from them alone (L1, the connector) and the system projects it (L2, CSystem, one function per marker kind);
//nothing is stored per item, the temporaries are per thread

//! position and velocity of a marker, global; templated so that automatic differentiation can carry them
template<class TReal>
class MarkerPosition
{
public:
	SlimVectorBase<TReal, 3> position;
	SlimVectorBase<TReal, 3> velocity;
};

//! the number type of the Jacobian of a connector on two position markers (#2745): the 3 directions of marker 0 and the 3
//! of marker 1; a position is seeded with factorODE2 and the velocity with factorODE2_t in the same direction, so one
//! pass gives factorODE2*dF/dp_k + factorODE2_t*dF/dv_k
typedef EXUmath::AutoDiff<6, Real> DRealPositionMarkers;

//! the largest number of algebraic equations of a constraint on the connector interface (#2745)
const Index maxConstraintEquations = 6;

//! frame and velocities of a rigid marker (#2745): the frame as a homogeneous transformation (rotation local to global,
//! position global), the velocity global and the angular velocity in the marker's frame - what the bodies deliver
//! without an extra product, and what the marker data structure holds
template<class TReal>
class MarkerRigid
{
public:
	HomogeneousTransformationBase<TReal> frame;
	SlimVectorBase<TReal, 3> velocity;
	SlimVectorBase<TReal, 3> angularVelocityLocal;
};

//! the rotation of the frame of a rigid marker (#2795): the marker frame is the frame of its body or node times the
//! rotation of its localHT, which turns the rotation matrix and the local angular velocity; the Jacobians are global and
//! stay; nothing to do for a localHT without rotation
inline void ApplyMarkerLocalRotation(const HomogeneousTransformation& localHT, Matrix3D& rotation)
{
	if (!localHT.HasNoRotation()) { rotation = rotation * localHT.GetRotation(); }
}

inline void ApplyMarkerLocalRotationToAngularVelocity(const HomogeneousTransformation& localHT, Vector3D& angularVelocityLocal)
{
	if (!localHT.HasNoRotation()) { angularVelocityLocal = localHT.RotateVectorTransposed(angularVelocityLocal); }
}

inline void ApplyMarkerLocalRotation(const HomogeneousTransformation& localHT, MarkerData& markerData)
{
	ApplyMarkerLocalRotation(localHT, markerData.orientation);
	ApplyMarkerLocalRotationToAngularVelocity(localHT, markerData.angularVelocityLocal);
}

inline void ApplyMarkerLocalRotation(const HomogeneousTransformation& localHT, MarkerRigid<Real>& kinematics)
{
	if (localHT.HasNoRotation()) { return; }
	Matrix3D rotation = kinematics.frame.GetRotation();
	ApplyMarkerLocalRotation(localHT, rotation);
	kinematics.frame.SetRotationMatrix(rotation);
	ApplyMarkerLocalRotationToAngularVelocity(localHT, kinematics.angularVelocityLocal);
}

//! the value and its time derivative of a coordinate marker
template<class TReal>
class MarkerCoordinate
{
public:
	TReal value;
	TReal value_t;
};

//! the number type of the Jacobian of a connector on two coordinate markers (#2745): one direction per marker, the value
//! seeded with factorODE2 and its time derivative with factorODE2_t
typedef EXUmath::AutoDiff<2, Real> DRealCoordinateMarkers;

//! the number type of the Jacobian of a connector on two rigid markers (#2745): per marker 3 translations and 3 rotation
//! increments, global; the position and rotation seeded with factorODE2, the velocity and angular velocity with
//! factorODE2_t in the same directions
typedef EXUmath::AutoDiff<12, Real> DRealRigidMarkers;

//! the derivatives of the equations of a constraint on two rigid markers in the 12 directions of DRealRigidMarkers - the
//! variations [dp0, dtheta0, dp1, dtheta1] of the two frames -, a row per equation (#2884)
typedef ConstSizeMatrix<maxConstraintEquations * 12> RigidMarkersDerivatives;

//! a matrix of Real in the number type of a connector's physics (#2745)
template<class TReal>
inline Matrix3DBase<TReal> Matrix3DAs(const Matrix3D& matrix)
{
	Matrix3DBase<TReal> result(3, 3);
	for (Index i = 0; i < 3; i++)
	{
		for (Index j = 0; j < 3; j++) { result(i, j) = matrix(i, j); }
	}
	return result;
}

//! true if a 3x3 matrix is exactly the unit matrix - a rotationMarker0/1 of a joint that is not given (#2745)
inline bool IsUnitMatrix3D(const Matrix3D& A)
{
	const Real* a = A.GetDataPointer();
	return a[0] == 1. && a[1] == 0. && a[2] == 0. && a[3] == 0. && a[4] == 1. && a[5] == 0. && a[6] == 0. && a[7] == 0. && a[8] == 1.;
}

//! A*rotationMarker, the frame of a joint on a marker; the product only for a deprecated rotationMarker0/1 that is not
//! the unit matrix, as the markers carry their rotation in localHT (#2745)
template<class TReal>
inline Matrix3DBase<TReal> ApplyRotationMarker(const Matrix3DBase<TReal>& A, const Matrix3D& rotationMarker)
{
	if (IsUnitMatrix3D(rotationMarker)) { return A; }
	return A * Matrix3DAs<TReal>(rotationMarker);
}

//! temporaries of one marker on the connector interface, per thread (TemporaryComputationData), kept between its L0
//! and L1 functions (#2745)
class MarkerTemp
{
public:
	//! the state of a rigid frame of a rigid body or rigid body node: its rotation and the matrices G (global) and
	//! G_local of its rotation parameters; fixed in size
	Matrix3D rotation;
	ConstSizeMatrix<RigidBodyMath::maxRotCoordinates * 3> G;
	ConstSizeMatrix<RigidBodyMath::maxRotCoordinates * 3> Glocal;
	//! a position or rotation Jacobian of a flexible body, a stacked Jacobian of the chains
	ResizableMatrix tempMatrix;
	//! the Jacobians of the marker: filled by the L0 functions with Jacobians, for the Jacobian chains, and by the
	//! default L0 for its L1 (CMarker); for a coordinate marker the 1 x n Jacobian of its coordinate
	ResizableMatrix positionJacobian;
	ResizableMatrix rotationJacobian;
	ResizableMatrix coordinateJacobian;
	//! dv/dq and domega/dq of the marker (CMarker::GetVelocity_q), for the connectors that request them (#3201)
	ResizableMatrix velocity_q;
	ResizableMatrix angularVelocity_q;
	//! the row that gives the part of a change of the coordinates along the Euler parameters (CMarker::GetRadialKinematics)
	ResizableVector radial_q;
};

//! the marker data structure from the kinematics of the connector interface (#2745): position, orientation and
//! velocities, no Jacobians - for connectors whose physics read a MarkerDataStructure (the contact connectors)
inline void MarkerDataFromKinematics(const MarkerRigid<Real>& kinematics, MarkerData& markerData)
{
	markerData.position = kinematics.frame.GetTranslation();
	markerData.orientation = kinematics.frame.GetRotation();
	markerData.velocity = kinematics.velocity;
	markerData.angularVelocityLocal = kinematics.angularVelocityLocal;
	markerData.velocityAvailable = true;
}

//! the same for position markers: the orientation is the unit matrix and the angular velocity zero, as the contact
//! connectors read them only for friction, which needs rigid markers
inline void MarkerDataFromKinematics(const MarkerPosition<Real>& kinematics, MarkerData& markerData)
{
	markerData.position = kinematics.position;
	markerData.orientation = EXUmath::unitMatrix3D;
	markerData.velocity = kinematics.velocity;
	markerData.angularVelocityLocal.SetAll(0.);
	markerData.velocityAvailable = true;
}

//! the marker data structure of the two markers of a connector from their kinematics, at time t
template<class TMarker>
inline void MarkerDataFromKinematics(FlatArray<const TMarker> markers, Real t, MarkerDataStructure& markerData)
{
	markerData.SetNumberOfMarkerData(2);
	markerData.SetTime(t);
	MarkerDataFromKinematics(markers[0], markerData.GetMarkerData(0));
	MarkerDataFromKinematics(markers[1], markerData.GetMarkerData(1));
}

//! the kinematics of the two rigid markers of a connector from the marker data structure (#2745)
inline void GetMarkersRigid(const MarkerDataStructure& markerData, MarkerRigid<Real>* markers)
{
	for (Index k = 0; k < 2; k++)
	{
		const MarkerData& data = markerData.GetMarkerData(k);
		markers[k].frame = HomogeneousTransformation(data.orientation, data.position);
		markers[k].velocity = data.velocity;
		markers[k].angularVelocityLocal = data.angularVelocityLocal;
	}
}

#endif
