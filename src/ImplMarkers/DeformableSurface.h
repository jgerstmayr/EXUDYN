/** ***********************************************************************************************
* @brief        The surface data of a deformable patch: the normal, its derivatives, the angular velocity and the
*               Jacobians from the position on natural coordinates (xi, eta), the patch parameters (u, v) and an offset
*               along the normal; the closest point over the patches
* @details      Details:
*               - used by MarkerShellSurface (the elements of ObjectANCFThinPlate) and MarkerSuperElementSurface (the
*                 triangles of a mesh), internals/surfaces.md section 4
*               - the patch is r(xi, eta), its natural coordinates a map of (u, v) in [0, 1]^2: the plate xi = 2u - 1,
*                 eta = 2v - 1; a triangle the collapsed square xi = u (1 - v), eta = v, whose edge v = 1 is the corner 2
*               - the normal n = a/|a| of a = r_xi x r_eta, also at the collapsed edge; with the offset c the surface is
*                 r + c n, parallel to it with the same normal; its second derivatives are those of r
*               - the angular velocity of the surface is n x n_t and its Jacobian n~ J_n, so that a force at the point
*                 r + delta n acts by J_pos + delta J_n, as the rigid surfaces do with their rotation Jacobian
*               - the neighbours of the patches from the nodes they share at their edges
*
* @author       Gerstmayr Johannes
* @date         2026-11-26
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
*
************************************************************************************************ */
#ifndef DEFORMABLESURFACE__H
#define DEFORMABLESURFACE__H

#include <map>
#include <array>
#include "Main/MarkerData.h"
#include "Linalg/GeometrySurface.h"

namespace DeformableSurface {

	//! the position of a patch and its velocity on the natural coordinates (xi, eta)
	struct NaturalPoint
	{
		Vector3D r, r_xi, r_eta, r_xixi, r_xieta, r_etaeta;	//!< the position and its derivatives
		Vector3D v, v_xi, v_eta;							//!< the velocity and its derivatives
	};

	//! the map of (u, v) to (xi, eta): its first derivatives and the mixed second derivatives (the others are zero)
	struct PatchMap
	{
		Real xi_u = 1., xi_v = 0., eta_u = 0., eta_v = 1.;
		Real xi_uv = 0., eta_uv = 0.;
	};

	//! the map of an element of a plate, (xi, eta) in [-1, 1]^2
	inline PatchMap PlateMap() { PatchMap map; map.xi_u = 2.; map.eta_v = 2.; return map; }
	inline void PlateNatural(Real u, Real v, Real& xi, Real& eta) { xi = 2. * u - 1.; eta = 2. * v - 1.; }

	//! the map of a triangle, (xi, eta) the coordinates along the edges 0-1 and 0-2: the collapsed square
	inline PatchMap TriangleMap(Real u, Real v)
	{
		PatchMap map;
		map.xi_u = 1. - v; map.xi_v = -u; map.eta_u = 0.; map.eta_v = 1.;
		map.xi_uv = -1.;
		return map;
	}
	inline void TriangleNatural(Real u, Real v, Real& xi, Real& eta) { xi = u * (1. - v); eta = v; }

	//! the derivative by u or v (k = 0, 1) of a quantity with the natural derivatives f_xi, f_eta
	inline Vector3D Chain(const PatchMap& map, Index k, const Vector3D& f_xi, const Vector3D& f_eta)
	{
		return (k == 0) ? (map.xi_u * f_xi + map.eta_u * f_eta) : (map.xi_v * f_xi + map.eta_v * f_eta);
	}

	//! the part of w normal to the unit vector n, divided by length: the change of n = a/|a| with a change w of a
	inline Vector3D NormalChange(const Vector3D& n, Real length, const Vector3D& w)
	{
		return (1. / length) * (w - (n * w) * n);
	}

	//! the geometry and the velocities of SurfaceMarkerData at (u, v) of a patch of map from the natural point p, with the
	//! offset along the normal; returns false where the tangents are parallel (then the normal is that of the
	//! last valid point, or zero)
	inline bool SurfaceData(const NaturalPoint& p, const PatchMap& map, Real offset, bool withVelocity, SurfaceMarkerData& s)
	{
		const Vector3D a = p.r_xi.CrossProduct(p.r_eta);
		const Real length = a.GetL2Norm();
		s.normalValid = length > 1e-14 * (p.r_xi.GetL2NormSquared() + p.r_eta.GetL2NormSquared());
		s.normal = s.normalValid ? (1. / length) * a : Vector3D(0.);
		Vector3D n_xi(0.), n_eta(0.), n_t(0.);
		if (s.normalValid)
		{
			n_xi = NormalChange(s.normal, length, p.r_xixi.CrossProduct(p.r_eta) + p.r_xi.CrossProduct(p.r_xieta));
			n_eta = NormalChange(s.normal, length, p.r_xieta.CrossProduct(p.r_eta) + p.r_xi.CrossProduct(p.r_etaeta));
			if (withVelocity) { n_t = NormalChange(s.normal, length, p.v_xi.CrossProduct(p.r_eta) + p.r_xi.CrossProduct(p.v_eta)); }
		}
		s.normal_u = Chain(map, 0, n_xi, n_eta);
		s.normal_v = Chain(map, 1, n_xi, n_eta);

		//the chain rule; the maps have constant first derivatives along their own parameter and only mixed second ones
		const Real xu = map.xi_u, xv = map.xi_v, eu = map.eta_u, ev = map.eta_v;
		s.position = p.r + offset * s.normal;
		s.r_u = Chain(map, 0, p.r_xi, p.r_eta) + offset * s.normal_u;
		s.r_v = Chain(map, 1, p.r_xi, p.r_eta) + offset * s.normal_v;
		s.r_uu = (xu * xu) * p.r_xixi + (2. * xu * eu) * p.r_xieta + (eu * eu) * p.r_etaeta;
		s.r_vv = (xv * xv) * p.r_xixi + (2. * xv * ev) * p.r_xieta + (ev * ev) * p.r_etaeta;
		s.r_uv = (xu * xv) * p.r_xixi + (xu * ev + xv * eu) * p.r_xieta + (eu * ev) * p.r_etaeta + map.xi_uv * p.r_xi + map.eta_uv * p.r_eta;

		s.velocity = withVelocity ? p.v + offset * n_t : Vector3D(0.);
		s.angularVelocity = s.normal.CrossProduct(n_t);
		return s.normalValid;
	}

	//! the Jacobians of SurfaceMarkerData from the Jacobians J, J_xi, J_eta (3 x n) of the natural point and its
	//! derivatives, after SurfaceData: the position Jacobian J + c J_n and the rotation Jacobian n~ J_n
	inline void SurfaceJacobians(const NaturalPoint& p, Real offset, const ResizableMatrix& J, const ResizableMatrix& J_xi,
		const ResizableMatrix& J_eta, SurfaceMarkerData& s)
	{
		const Index columns = J.NumberOfColumns();
		s.positionJacobian = J;
		s.rotationJacobian.SetNumberOfRowsAndColumns(3, columns);
		s.rotationJacobian.SetAll(0.);
		if (!s.normalValid) { return; }
		const Real length = p.r_xi.CrossProduct(p.r_eta).GetL2Norm();
		for (Index c = 0; c < columns; c++)
		{
			Vector3D dr_xi({ J_xi(0, c), J_xi(1, c), J_xi(2, c) });
			Vector3D dr_eta({ J_eta(0, c), J_eta(1, c), J_eta(2, c) });
			Vector3D dn = NormalChange(s.normal, length, dr_xi.CrossProduct(p.r_eta) + p.r_xi.CrossProduct(dr_eta));
			Vector3D omega = s.normal.CrossProduct(dn);
			for (Index i = 0; i < 3; i++)
			{
				s.positionJacobian(i, c) += offset * dn[i];
				s.rotationJacobian(i, c) = omega[i];
			}
		}
	}

	//! the closest point to x over the patches: on patch from (u, v), or with allPatches over the patches whose boxes
	//! (Box(patch, pMin, pMax)) are closer to x than searchDistance, each from the middle; Evaluate(patch, u, v,
	//! SurfacePoint&) evaluates a patch; returns false if no patch is in reach or the iteration did not converge
	template<class TEvaluate, class TBox>
	bool ClosestPoint(const TEvaluate& Evaluate, const TBox& Box, Index numberOfPatches, const Vector3D& x, Index& patch,
		Real& u, Real& v, bool allPatches, Real searchDistance)
	{
		auto OnPatch = [&](Index i, Real& ui, Real& vi)
		{
			return EGeometry::ClosestPointOnPatch([&](Real uj, Real vj, EGeometry::SurfacePoint& point) { Evaluate(i, uj, vj, point); },
				x, ui, vi);
		};
		if (!allPatches) { return OnPatch(patch, u, v) >= 0; }

		Real best = -1.;
		bool converged = true;
		std::vector<std::pair<Real, Index>> candidates; //the box distance and the patch, nearest first
		for (Index i = 0; i < numberOfPatches; i++)
		{
			Vector3D pMin, pMax;
			Box(i, pMin, pMax);
			const Real boxDistance = EGeometry::Surface::BoxDistance(x, pMin, pMax);
			if (boxDistance <= searchDistance) { candidates.push_back({ boxDistance, i }); }
		}
		std::sort(candidates.begin(), candidates.end());
		for (const std::pair<Real, Index>& candidate : candidates)
		{
			if (best >= 0. && candidate.first > best) { break; } //the box, and the patch in it, is farther than the best point
			const Index i = candidate.second;
			Real ui = 0.5, vi = 0.5;
			bool ok = OnPatch(i, ui, vi) >= 0;
			EGeometry::SurfacePoint point;
			Evaluate(i, ui, vi, point);
			Real distance = (point.position - x).GetL2Norm();
			if (best < 0. || distance < best) { best = distance; patch = i; u = ui; v = vi; converged = ok; }
		}
		return best >= 0. && converged;
	}

	//! the patches across the four edges u = 0, u = 1, v = 0, v = 1 of each of numberOfPatches patches, from the nodes at
	//! the ends of the edges: EdgeNodes(patch, edge, a, b) gives them, false for an edge without neighbour (the
	//! collapsed edge of a triangle); two patches are neighbours across an edge whose two nodes they share, if no third
	//! patch shares them; -1: none
	template<class TEdgeNodes>
	void NeighboursOfSharedEdges(Index numberOfPatches, const TEdgeNodes& EdgeNodes, std::vector<std::array<Index, 4>>& neighbours)
	{
		neighbours.assign(numberOfPatches, { -1, -1, -1, -1 });
		std::map<std::pair<Index, Index>, std::vector<std::pair<Index, Index>>> edges; //the nodes of an edge, ordered, to its patches and edges
		for (Index patch = 0; patch < numberOfPatches; patch++)
		{
			for (Index edge = 0; edge < 4; edge++)
			{
				Index a, b;
				if (!EdgeNodes(patch, edge, a, b)) { continue; }
				edges[{ EXUstd::Minimum(a, b), EXUstd::Maximum(a, b) }].push_back({ patch, edge });
			}
		}
		for (const auto& item : edges)
		{
			const std::vector<std::pair<Index, Index>>& sides = item.second;
			if (sides.size() != 2) { continue; }
			neighbours[sides[0].first][sides[0].second] = sides[1].first;
			neighbours[sides[1].first][sides[1].second] = sides[0].first;
		}
	}

	//! the box of points, enlarged by margin times its diagonal plus extra on every side
	inline void BoxOfPoints(const Vector3D* points, Index numberOfPoints, Real margin, Real extra, Vector3D& pMin, Vector3D& pMax)
	{
		pMin = points[0];
		pMax = points[0];
		for (Index k = 1; k < numberOfPoints; k++)
		{
			for (Index i = 0; i < 3; i++)
			{
				pMin[i] = EXUstd::Minimum(pMin[i], points[k][i]);
				pMax[i] = EXUstd::Maximum(pMax[i], points[k][i]);
			}
		}
		Real enlarge = margin * (pMax - pMin).GetL2Norm() + extra;
		for (Index i = 0; i < 3; i++) { pMin[i] -= enlarge; pMax[i] += enlarge; }
	}

	//! the SurfacePoint of the closest point iteration from SurfaceMarkerData
	inline void ToSurfacePoint(const SurfaceMarkerData& s, EGeometry::SurfacePoint& point)
	{
		point.position = s.position;
		point.r_u = s.r_u;
		point.r_v = s.r_v;
		point.r_uu = s.r_uu;
		point.r_uv = s.r_uv;
		point.r_vv = s.r_vv;
		point.normal = s.normal;
		point.normal_u = s.normal_u;
		point.normal_v = s.normal_v;
	}

} //namespace DeformableSurface

#endif
