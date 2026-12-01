/** ***********************************************************************************************
* @brief		The parts shared by the contacts with surface markers and by the line contacts of curves: the closest
*				point and its gap, the switch of the patch after a step, the coordinates of several patches, the state
*				of a contact point after a step and the Jacobian of a contact point
* @details		Details:
*				- ObjectContactSphereSurface, ObjectContactCurveSurface, ObjectContactSurfaceSurface and
*				  ObjectContactCurveTriangle (internals/surfaces.md sections 5 and 6)
*				- include after Main/CSystemData.h
*
* @author		Gerstmayr Johannes
* @date			2026-12-01
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
*
************************************************************************************************ */
#ifndef SURFACECONTACT__H
#define SURFACECONTACT__H

#include <unordered_map>
#include <vector>

//! the closest point of the surface marker to x: on patch from (u, v), or over all patches if patch < 0, patch then
//! the one found; the surface data there; false if the iteration did not converge
inline bool SurfaceClosestPoint(const CSystemData& systemData, const CMarker& surfaceMarker, const Vector3D& x, Index& patch, Real& u,
	Real& v, bool computeJacobian, ConfigurationType configuration, SurfaceMarkerData& surface)
{
	const bool converged = (patch < 0) ? surfaceMarker.ClosestSurfacePoint(systemData, x, patch, u, v, true, EXUstd::MAXREAL, configuration)
		: surfaceMarker.ClosestSurfacePoint(systemData, x, patch, u, v, false, 0., configuration);
	surfaceMarker.ComputeSurfaceData(systemData, patch, u, v, computeJacobian, surface, configuration);
	return converged;
}

//! the gap of a sphere of the radius about x (0: the point x) against the closest point of the surface, the contact
//! normal from x towards the surface and the contact point: inside the patch the distance vector is along the normal
//! of the surface and the side of the normal decides; at an edge or a corner the distance to it, a rounded edge
inline void SurfaceGap(const Vector3D& x, Real radius, const SurfaceMarkerData& surface, Real& gap, Vector3D& normal, Vector3D& contactPoint)
{
	const Vector3D d = x - surface.position;
	const Real distance = d.GetL2Norm();
	const Real normalDistance = d * surface.normal;
	if ((d - normalDistance * surface.normal).GetL2Norm() <= 1e-8 * (distance + radius) || !(distance > 0.))
	{
		normal = -1. * surface.normal;
		gap = normalDistance - radius;
	}
	else
	{
		normal = (-1. / distance) * d;
		gap = distance - radius;
	}
	contactPoint = x + (radius + 0.5 * gap) * normal;
}

//! after a step: the closest point to x over the patches whose boxes are closer to x than the point of patch at (u, v);
//! patch, u and v are switched to a closer point; returns the decrease of the distance, 0 without a switch; scale: the
//! size of the contact (a radius) for the tolerance
inline Real SwitchSurfacePatch(const CSystemData& systemData, const CMarker& surfaceMarker, const Vector3D& x, Index& patch, Real& u,
	Real& v, Real scale)
{
	if (surfaceMarker.NumberOfSurfacePatches() <= 1) { return 0.; }
	SurfaceMarkerData surface;
	surfaceMarker.ComputeSurfaceData(systemData, patch, u, v, false, surface, ConfigurationType::Current);
	const Real distance = (x - surface.position).GetL2Norm();
	Index found = patch;
	Real uFound = u, vFound = v;
	if (surfaceMarker.ClosestSurfacePoint(systemData, x, found, uFound, vFound, true, distance, ConfigurationType::Current) && found != patch)
	{
		SurfaceMarkerData next;
		surfaceMarker.ComputeSurfaceData(systemData, found, uFound, vFound, false, next, ConfigurationType::Current);
		const Real nextDistance = (x - next.position).GetL2Norm();
		if (nextDistance < distance - 1e-12 * (distance + scale)) //a closer point: switched
		{
			patch = found;
			u = uFound;
			v = vFound;
			return distance - nextDistance;
		}
	}
	return 0.;
}

//! the coordinates of a surface marker that the contact points of a connector use: coordinates, the union of the
//! coordinates of the patches, and per patch the columns of its coordinates among them; on a surface whose
//! coordinates do not depend on the patch all its coordinates, the columns under the key -1 for every patch
inline void BuildSurfaceColumns(const CSystemData& systemData, const CMarker& surfaceMarker, const std::vector<Index>& patches,
	ArrayIndex& coordinates, std::unordered_map<Index, std::vector<Index>>& patchColumns)
{
	coordinates.SetNumberOfItems(0);
	patchColumns.clear();
	std::unordered_map<Index, Index> column; //the global coordinate to its column
	ArrayIndex ofPatch;
	auto Add = [&](Index patch)
	{
		if (patchColumns.count(patch)) { return; }
		ofPatch.SetNumberOfItems(0);
		surfaceMarker.GetSurfaceODE2Coordinates(systemData, patch, ofPatch);
		std::vector<Index>& columns = patchColumns[patch];
		for (Index c : ofPatch)
		{
			auto it = column.find(c);
			if (it == column.end())
			{
				it = column.emplace(c, coordinates.NumberOfItems()).first;
				coordinates.Append(c);
			}
			columns.push_back(it->second);
		}
	};
	if (!surfaceMarker.SurfaceCoordinatesDependOnPatch()) { Add(-1); return; }
	for (Index patch : patches) { Add(patch); }
}

//! the columns of the coordinates of patch among those of BuildSurfaceColumns
inline const std::vector<Index>& SurfacePatchColumns(const CMarker& surfaceMarker, const std::unordered_map<Index, std::vector<Index>>& patchColumns,
	Index patch)
{
	auto it = patchColumns.find(surfaceMarker.SurfaceCoordinatesDependOnPatch() ? patch : -1);
	if (it == patchColumns.end()) { SysError("SurfacePatchColumns: the coordinates of patch " + EXUstd::ToString(patch) + " are not in the lists of the connector"); }
	return it->second;
}

//! the coordinates of a curve marker, all of them, and per segment the columns of its coordinates among them
inline void BuildCurveColumns(const CSystemData& systemData, const CMarker& curveMarker, Index numberOfSegments, ArrayIndex& coordinates,
	std::vector<std::vector<Index>>& segmentColumns)
{
	coordinates.SetNumberOfItems(0);
	curveMarker.GetCurveODE2Coordinates(systemData, -1, coordinates);
	std::unordered_map<Index, Index> column; //the global coordinate to the column of the curve
	for (Index c = 0; c < coordinates.NumberOfItems(); c++) { column[coordinates[c]] = c; }
	segmentColumns.assign(numberOfSegments, std::vector<Index>());
	ArrayIndex ofSegment;
	for (Index segment = 0; segment < numberOfSegments; segment++)
	{
		ofSegment.SetNumberOfItems(0);
		curveMarker.GetCurveODE2Coordinates(systemData, segment, ofSegment);
		for (Index c : ofSegment) { segmentColumns[segment].push_back(column[c]); }
	}
}

//! after a step: the state of a contact point into the data, at iGap its gap, then the norm of its tangential
//! velocity and its impact velocity; returns the error of a switch of its contact or of its friction regime, the
//! forces times weight; normalForce: the normal component of the force of the point (per weight)
template<class TParameters>
Real UpdateContactPointState(const TParameters& parameters, Real weight, Real currentGap, Real vGap, Real vTangent, Real normalForce,
	LinkedDataVector& data, const LinkedDataVector& dataStartOfStep, Index iGap, PostNewtonFlags::Type& flags)
{
	Real error = 0.;
	const Real lastGap = data[iGap];
	const Real startOfStepGap = dataStartOfStep[iGap];
	const Real lastVtangent = data[iGap + 1];
	data[iGap] = currentGap;
	data[iGap + 1] = vTangent;
	if ((currentGap > 0 && lastGap <= 0) || (currentGap <= 0 && lastGap > 0)) //the contact of the point switched
	{
		error += fabs(currentGap * parameters.contactStiffness * weight); //no step size: the points switch at many instants
		flags = (PostNewtonFlags::Type)(flags | PostNewtonFlags::UpdateJacobian);
	}
	if (currentGap < 0 && parameters.frictionProportionalZone != 0.) //the friction regime switched
	{
		if ((vTangent < parameters.frictionProportionalZone && lastVtangent > parameters.frictionProportionalZone) ||
			(vTangent > parameters.frictionProportionalZone && lastVtangent < parameters.frictionProportionalZone))
		{
			error += fabs((parameters.dynamicFriction * normalForce * weight / parameters.frictionProportionalZone) *
				(vTangent - parameters.frictionProportionalZone));
		}
	}
	//the impact velocity, if the point hit in this step; else that of the start of the step
	if (startOfStepGap > 0 && currentGap <= 0) { data[iGap + 2] = -vGap; }
	else { data[iGap + 2] = dataStartOfStep[iGap + 2]; }
	return error;
}

//! the derivatives K[0] = factorODE2 weight df/dx and K[1] = factorODE2_t weight df/dv of the force f of a contact
//! point by the position x and the velocity v of its point on side 0, by central differences of Force(x, v, f); scale:
//! the size of the contact for the step in x
template<class TForce>
void ContactForceDerivatives(const TForce& Force, const Vector3D& x, const Vector3D& v, Real scale, Real weight, Real factorODE2,
	Real factorODE2_t, Matrix3D* K)
{
	Vector3D fPlus, fMinus;
	K[0].SetAll(0.);
	K[1].SetAll(0.);
	for (Index which = 0; which < 2; which++)
	{
		const Real factor = (which == 0) ? factorODE2 : factorODE2_t;
		if (factor == 0.) { continue; }
		const Real epsilon = (which == 0) ? 1e-7 * scale : 1e-7 * EXUstd::Maximum(1., v.GetL2Norm());
		for (Index b = 0; b < 3; b++)
		{
			Vector3D xP(x), vP(v);
			Vector3D& perturbed = (which == 0) ? xP : vP;
			perturbed[b] += epsilon;
			Force(xP, vP, fPlus);
			perturbed[b] -= 2. * epsilon;
			Force(xP, vP, fMinus);
			for (Index a = 0; a < 3; a++) { K[which](a, b) += factor * weight * (fPlus[a] - fMinus[a]) / (2. * epsilon); }
		}
	}
}

//! one side of a contact point for its Jacobian: the columns of the item of its coordinates (columns plus offset), the
//! position and the rotation Jacobian of its point, the lever from it to the contact point (the rotation part only if
//! rotation) and the sign of the force on it; P(c) the derivative of the position of the point by coordinate c, V(c) that
//! of the velocity of the contact point by the velocity of c
class ContactSide
{
public:
	const std::vector<Index>* columns;
	Index offset;
	const ResizableMatrix* J;
	const ResizableMatrix* Jr;
	Vector3D lever;
	bool rotation;
	Real sign;
	Vector3D P(Index c) const { return Vector3D({ (*J)(0, c), (*J)(1, c), (*J)(2, c) }); }
	Vector3D V(Index c) const
	{
		Vector3D m = P(c);
		if (rotation) { m -= lever.CrossProduct(Vector3D({ (*Jr)(0, c), (*Jr)(1, c), (*Jr)(2, c) })); }
		return m;
	}
};

//! adds the Jacobian of the force of a contact point to the local Jacobian: the force f(x, v) of ContactForceDerivatives
//! acts with the sign of each side, its generalized force sign_s V_s^T f; side 0 moves the point x and the velocity v
//! of the relative motion by P_0 dq and V_0 dq_t, side 1 by -P_1 dq and -V_1 dq_t (sign -1), so that the left-hand
//! side changes by d(LHS_s) = -sign_s V_s^T sum_t sign_t (K[0] P_t + K[1] V_t); without the derivatives of the
//! Jacobians, of the torques and of the closest point by the coordinates of side 1
inline void AddContactPointJacobian(ResizableMatrix& localJacobian, const ContactSide* sides, Index numberOfSides, const Matrix3D* K)
{
	for (Index t = 0; t < numberOfSides; t++)
	{
		const ContactSide& sideT = sides[t];
		for (Index c = 0; c < (Index)sideT.columns->size(); c++)
		{
			const Vector3D KPV = K[0] * sideT.P(c) + K[1] * sideT.V(c);
			const Index column = sideT.offset + (*sideT.columns)[c];
			for (Index s = 0; s < numberOfSides; s++)
			{
				const ContactSide& sideS = sides[s];
				const Real sign = -sideS.sign * sideT.sign;
				for (Index r = 0; r < (Index)sideS.columns->size(); r++)
				{
					localJacobian(sideS.offset + (*sideS.columns)[r], column) += sign * (sideS.V(r) * KPV);
				}
			}
		}
	}
}

#endif
