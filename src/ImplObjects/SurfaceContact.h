/** ***********************************************************************************************
* @brief		The parts shared by the contacts with surface markers and by the line contacts of curves: the closest
*				point, continued across the edges of the patches, and its gap, the switch of the patch after a step, the
*				coordinates of several patches, the generalized force of a point, the Gauss points of a curve, the state
*				of a contact point after a step and the Jacobian of a contact point
* @details		Details:
*				- ObjectContactSphereSurface, ObjectContactCurveSurface, ObjectContactSurfaceSurface and
*				  ObjectContactCurveTriangle (internals/surfaces.md sections 5 and 6)
*				- include after Main/CSystemData.h
*
* @author		Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use		Implemented by Anthropic Claude Code
* @date			2026-12-01
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
*
************************************************************************************************ */
#ifndef SURFACECONTACT__H
#define SURFACECONTACT__H

#include <unordered_map>
#include <vector>
#include "Linalg/GeometrySurface.h"

//! per patch the columns of its coordinates among the coordinates of a surface marker that a connector has
typedef std::unordered_map<Index, std::vector<Index>> SurfacePatchColumnsMap;

//! the most patches the closest point continues onto across edges in one evaluation
constexpr Index surfaceWalkSteps = 3;

//! the edges of its patch at which the closest point (u, v) of x stops, the distance decreasing outward: the edges
//! u = 0, u = 1, v = 0, v = 1 as the bits 1, 2, 4, 8; a decrease below 1e-10 of the distance along the tangent counts
//! as none, a point exactly over an edge stays on its patch; where a tangent vanishes at the point (the collapsed edge
//! of a triangle, the pole of an ellipsoid), the point is on the two edges of the other parameter as well
inline Index SurfaceEdgesOfPoint(const Vector3D& x, Real u, Real v, const SurfaceMarkerData& surface)
{
	const Vector3D d = surface.position - x;
	const Real tolerance = 1e-10 * d.GetL2Norm();
	const Real lengthU = surface.r_u.GetL2Norm(), lengthV = surface.r_v.GetL2Norm();
	const Real gU = d * surface.r_u, gV = d * surface.r_v; //the gradient of half the squared distance
	Index edges = 0;
	if (u <= 0. && gU > tolerance * lengthU) { edges |= 1; }
	if (u >= 1. && gU < -tolerance * lengthU) { edges |= 2; }
	if (v <= 0. && gV > tolerance * lengthV) { edges |= 4; }
	if (v >= 1. && gV < -tolerance * lengthV) { edges |= 8; }
	const Real scale = lengthU + lengthV;
	if ((edges & 12) && lengthU <= 1e-12 * scale) { edges |= 3; }
	if ((edges & 3) && lengthV <= 1e-12 * scale) { edges |= 12; }
	return edges;
}

//! the closest point of the surface marker to x and the surface data there: on patch from (u, v), continued across the
//! edges where it stops with the distance decreasing outward (SurfaceEdgesOfPoint) - on the neighbour across the edge
//! (SurfacePatchNeighbours), from its point closest to the edge point, if its closest point is closer to x -, at most
//! surfaceWalkSteps times; over all patches if patch < 0; patch, u, v are then those of the point found; reachable:
//! where the coordinates depend on the patch, the patches whose coordinates the user has (nullptr: all); false if an
//! iteration did not converge
inline bool SurfaceClosestPoint(const CSystemData& systemData, const CMarker& surfaceMarker, const Vector3D& x, Index& patch, Real& u,
	Real& v, bool computeJacobian, ConfigurationType configuration, SurfaceMarkerData& surface, const SurfacePatchColumnsMap* reachable = nullptr)
{
	if (patch < 0)
	{
		const bool converged = surfaceMarker.ClosestSurfacePoint(systemData, x, patch, u, v, true, EXUstd::MAXREAL, configuration);
		surfaceMarker.ComputeSurfaceData(systemData, patch, u, v, computeJacobian, surface, configuration);
		return converged;
	}
	bool converged = surfaceMarker.ClosestSurfacePoint(systemData, x, patch, u, v, false, 0., configuration);
	surfaceMarker.ComputeSurfaceData(systemData, patch, u, v, computeJacobian, surface, configuration);
	Index edges = SurfaceEdgesOfPoint(x, u, v, surface);
	if (edges == 0) { return converged; }

	const bool restricted = reachable != nullptr && surfaceMarker.SurfaceCoordinatesDependOnPatch();
	Real distance = (x - surface.position).GetL2Norm();
	bool walked = false;
	SurfaceMarkerData next;
	for (Index step = 0; step < surfaceWalkSteps && edges != 0; step++)
	{
		Index neighbours[4];
		surfaceMarker.SurfacePatchNeighbours(patch, neighbours);
		Index best = -1;
		Real uBest = 0., vBest = 0., bestDistance = distance * (1. - 1e-12); //a closer point only: no walk back and forth
		bool convergedBest = true;
		for (Index e = 0; e < 4; e++)
		{
			Index n = neighbours[e]; //not changed by ClosestSurfacePoint on one patch
			if (!(edges & (1 << e)) || n < 0 || (restricted && reachable->count(n) == 0)) { continue; }
			//on the neighbour from the point of its edge to patch at the edge point - the parameter along the edge, or
			//its reverse, whichever is closer: the edges are paired in either direction -, its point at the edge
			//point, then the closest point; from the middle of the edge the first iteration may pass a pole on the
			//edge and end on the edge it came from, at the seam of a sphere (#3889)
			Index across[4];
			surfaceMarker.SurfacePatchNeighbours(n, across);
			Real uN = 0.5, vN = 0.5;
			const Real s = (e < 2) ? v : u; //the parameter along the edge e
			for (Index f = 0; f < 4; f++)
			{
				if (across[f] == patch && !(n == patch && f == e))
				{
					Real uR, vR;
					EGeometry::Surface::EdgeParameters(f, s, uN, vN);
					EGeometry::Surface::EdgeParameters(f, 1. - s, uR, vR);
					surfaceMarker.ComputeSurfaceData(systemData, n, uN, vN, false, next, configuration);
					const Real distanceS = (next.position - surface.position).GetL2NormSquared();
					surfaceMarker.ComputeSurfaceData(systemData, n, uR, vR, false, next, configuration);
					if ((next.position - surface.position).GetL2NormSquared() < distanceS) { uN = uR; vN = vR; }
					break;
				}
			}
			bool ok = surfaceMarker.ClosestSurfacePoint(systemData, surface.position, n, uN, vN, false, 0., configuration);
			ok = surfaceMarker.ClosestSurfacePoint(systemData, x, n, uN, vN, false, 0., configuration) && ok;
			surfaceMarker.ComputeSurfaceData(systemData, n, uN, vN, false, next, configuration);
			const Real nextDistance = (x - next.position).GetL2Norm();
			if (nextDistance < bestDistance) { best = n; uBest = uN; vBest = vN; bestDistance = nextDistance; convergedBest = ok; }
		}
		if (best < 0) { break; }
		patch = best;
		u = uBest;
		v = vBest;
		distance = bestDistance;
		converged = convergedBest;
		walked = true;
		surfaceMarker.ComputeSurfaceData(systemData, patch, u, v, false, surface, configuration);
		edges = SurfaceEdgesOfPoint(x, u, v, surface);
	}
	if (walked && computeJacobian) { surfaceMarker.ComputeSurfaceData(systemData, patch, u, v, true, surface, configuration); }
	return converged;
}

//! the gap of a sphere of the radius about x (0: the point x) against the closest point of the surface, the contact
//! normal from x towards the surface and the contact point: inside the patch - (u, v) of the closest point inside
//! (0, 1)^2, or the distance vector along the normal of the surface - the side of the normal decides; at an edge or a
//! corner the distance to it, a rounded edge; a two-sided surface is the mid-surface of a layer of the thickness 2
//! halfThickness, whose side is that of x. Inside by (u, v), as the distance vector of a point that has passed the
//! surface by little has a tangential part of the size of the round-off of the closest point, which would count as
//! an edge and give the gap its distance with the wrong sign (#3841)
inline void SurfaceGap(const Vector3D& x, Real radius, const SurfaceMarkerData& surface, Real u, Real v, Real& gap, Vector3D& normal,
	Vector3D& contactPoint)
{
	const Vector3D d = x - surface.position;
	const Real distance = d.GetL2Norm();
	const Real side = (surface.twoSided && d * surface.normal < 0.) ? -1. : 1.;
	const Real normalDistance = side * (d * surface.normal);
	const Real halfThickness = surface.twoSided ? surface.halfThickness : 0.;
	const bool inside = u > 0. && u < 1. && v > 0. && v < 1.;
	if (inside || (d - normalDistance * side * surface.normal).GetL2Norm() <= 1e-8 * (distance + radius) || !(distance > 0.))
	{
		normal = -side * surface.normal;
		gap = normalDistance - halfThickness - radius;
	}
	else
	{
		normal = (-1. / distance) * d;
		gap = distance - halfThickness - radius;
	}
	contactPoint = x + (radius + 0.5 * gap) * normal;
}

//! after a step: the closest point to x over the patches whose boxes are closer to x than the point of patch at (u, v)
//! and than twice the size of the contact, scale (a radius) - a part of the surface farther away does not touch within
//! a step, and the search over the patches of a far point would cost most of the time -; patch, u and v are switched to
//! a closer point; returns the decrease of the distance, 0 without a switch
inline Real SwitchSurfacePatch(const CSystemData& systemData, const CMarker& surfaceMarker, const Vector3D& x, Index& patch, Real& u,
	Real& v, Real scale)
{
	if (surfaceMarker.NumberOfSurfacePatches() <= 1) { return 0.; }
	SurfaceMarkerData surface;
	surfaceMarker.ComputeSurfaceData(systemData, patch, u, v, false, surface, ConfigurationType::Current);
	const Real distance = (x - surface.position).GetL2Norm();
	Index found = patch;
	Real uFound = u, vFound = v;
	const Real reach = EXUstd::Minimum(distance, 2. * scale);
	if (surfaceMarker.ClosestSurfacePoint(systemData, x, found, uFound, vFound, true, reach, ConfigurationType::Current) && found != patch)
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
//! coordinates of the patches - withNeighbours also of their neighbours, so that the closest point continues across
//! the edges of its patch with the coordinates the connector has -, and per patch the columns of its coordinates
//! among them; on a surface whose coordinates do not depend on the patch all its coordinates, the columns under the
//! key -1 for every patch
inline void BuildSurfaceColumns(const CSystemData& systemData, const CMarker& surfaceMarker, const std::vector<Index>& patches,
	bool withNeighbours, ArrayIndex& coordinates, SurfacePatchColumnsMap& patchColumns)
{
	coordinates.SetNumberOfItems(0);
	patchColumns.clear();
	std::unordered_map<Index, Index> column; //the global coordinate to its column
	thread_local ArrayIndex ofPatch; //kept: the lists are built again after every switch of a patch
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
	if (!withNeighbours) { return; }
	Index neighbours[4];
	for (Index patch : patches)
	{
		surfaceMarker.SurfacePatchNeighbours(patch, neighbours);
		for (Index n : neighbours) { if (n >= 0) { Add(n); } }
	}
}

//! the columns of the coordinates of patch among those of BuildSurfaceColumns
inline const std::vector<Index>& SurfacePatchColumns(const CMarker& surfaceMarker, const SurfacePatchColumnsMap& patchColumns,
	Index patch)
{
	auto it = patchColumns.find(surfaceMarker.SurfaceCoordinatesDependOnPatch() ? patch : -1);
	if (it == patchColumns.end()) { SysError("SurfacePatchColumns: the coordinates of patch " + EXUstd::ToString(patch) + " are not in the lists of the connector"); }
	return it->second;
}

//! adds the generalized force of fVec acting at contactPoint on a point of a surface or a curve into lhs, in the columns
//! of its coordinates plus offset: J^T f, and with the rotation Jacobian (if rotation) the torque about the point; sign
//! -1 for the left-hand side of the force on the point, +1 for that of its reaction
inline void AddPointForce(Vector& lhs, Index offset, const std::vector<Index>& columns, const ResizableMatrix& positionJacobian,
	const ResizableMatrix& rotationJacobian, const Vector3D& point, bool rotation, const Vector3D& contactPoint, const Vector3D& fVec, Real sign)
{
	const Vector3D torque = (contactPoint - point).CrossProduct(fVec);
	for (Index c = 0; c < (Index)columns.size(); c++)
	{
		Real value = 0.;
		for (Index a = 0; a < 3; a++)
		{
			value += positionJacobian(a, c) * fVec[a];
			if (rotation) { value += rotationJacobian(a, c) * torque[a]; }
		}
		lhs[offset + columns[c]] += sign * value;
	}
}

//! AddPointForce for the point of a surface, with its torque where the surface has a rotation Jacobian
inline void AddSurfaceForce(Vector& lhs, Index offset, const std::vector<Index>& columns, const SurfaceMarkerData& surface,
	const Vector3D& contactPoint, const Vector3D& fVec, Real sign)
{
	AddPointForce(lhs, offset, columns, surface.positionJacobian, surface.rotationJacobian, surface.position,
		surface.rotationJacobian.NumberOfColumns() == surface.positionJacobian.NumberOfColumns(), contactPoint, fVec, sign);
}

//! the number of segments of the curve of the marker markerNumber; 0 before the system is assembled or if it is not a
//! curve marker
inline Index CurveSegmentCount(const CSystemData* systemData, Index markerNumber)
{
	if (systemData == nullptr) { return 0; }
	const ResizableArray<CMarker*>& markers = systemData->GetCMarkers();
	if (!EXUstd::IndexIsInRange(markerNumber, 0, markers.NumberOfItems()) || !(markers[markerNumber]->GetType() & Marker::Curve)) { return 0; }
	Real sStart, sEnd;
	Index numberOfSegments;
	bool periodic;
	markers[markerNumber]->GetCurveRange(sStart, sEnd, numberOfSegments, periodic);
	return numberOfSegments;
}

//! the curve data at the Gauss point g of the 4 of a segment of the curve marker and its weight 0.5 (s1 - s0) w_g |r'|,
//! the length of the curve the point stands for
inline void CurveGaussPoint(const CSystemData& systemData, const CMarker& curveMarker, Index segment, Index g, bool computeJacobian,
	ConfigurationType configuration, CurveMarkerData& curve, Real& weight)
{
	Real s0, s1;
	curveMarker.GetCurveSegmentRange(segment, s0, s1);
	const Real s = 0.5 * (s0 + s1) + 0.5 * (s1 - s0) * EXUmath::gaussRuleOrder7Points[g];
	curveMarker.ComputeCurveData(systemData, segment, s, computeJacobian, curve, configuration);
	weight = 0.5 * (s1 - s0) * EXUmath::gaussRuleOrder7Weights[g] * curve.position[1].GetL2Norm();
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
