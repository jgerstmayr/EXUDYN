/** ***********************************************************************************************
* @brief        The integration rules of the solid elements, keyed by the element type (its number of nodes) and
*               the number of points; docs/dev/internals/solidTetrahedra.md
*
* @author       Gerstmayr Johannes
* @date         2026-12-08 (created)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
* @note         Bug reports, support and further information:
*               - email: johannes.gerstmayr@uibk.ac.at
*               - weblink: https://github.com/jgerstmayr/EXUDYN
*
************************************************************************************************ */
#ifndef SOLIDINTEGRATIONRULES__H
#define SOLIDINTEGRATIONRULES__H

#include <vector>
#include "Solids/SolidElementTypes.h"

namespace Solids
{
	//! an integration rule: the points in natural coordinates and their weights; on the unit tetrahedron the points
	//! (L1, L2, L3) of the barycentric (L0, L1, L2, L3), the weights summing to 1/6
	struct Rule
	{
		std::vector<Vector3D> points; //natural coordinates
		std::vector<Real> weights;
		void AddPermutations(Real a, Real b, Real weight) //tetrahedron: one barycentric coordinate a, the others b
		{
			for (Index k = 0; k < 4; k++)
			{
				Real L[4] = { b, b, b, b };
				L[k] = a;
				points.push_back(Vector3D({ L[1], L[2], L[3] }));
				weights.push_back(weight);
			}
		}
	};

	//! the rule of the tetrahedra: the forces (1, 4 or 5 points), or the mass (degree 2 for TET4, degree 5 with 14 points
	//! for TET10)
	inline Rule TetrahedronRule(Index numberOfPoints)
	{
		Rule rule;
		switch (numberOfPoints)
		{
		case 1:
			rule.points.push_back(Vector3D({ 0.25, 0.25, 0.25 }));
			rule.weights.push_back(1. / 6.);
			break;
		case 4: //degree 2
			rule.AddPermutations(0.5854101966249685, 0.1381966011250105, 1. / 24.);
			break;
		case 5: //degree 3, a negative weight at the centroid
			rule.points.push_back(Vector3D({ 0.25, 0.25, 0.25 }));
			rule.weights.push_back(-2. / 15.);
			rule.AddPermutations(0.5, 1. / 6., 3. / 40.);
			break;
		case 14: //degree 5 (Walkington), for the mass of TET10
		{
			rule.AddPermutations(0.7217942490673264, 0.0927352503108912, 0.01224884051939366);
			rule.AddPermutations(0.0673422422100982, 0.3108859192633006, 0.01878132095300264);
			const Real c = 0.4544962958743504, d = 0.0455037041256496;
			static const Index pairs[6][2] = { {0, 1}, {0, 2}, {0, 3}, {1, 2}, {1, 3}, {2, 3} };
			for (Index e = 0; e < 6; e++)
			{
				Real L[4] = { d, d, d, d };
				L[pairs[e][0]] = c;
				L[pairs[e][1]] = c;
				rule.points.push_back(Vector3D({ L[1], L[2], L[3] }));
				rule.weights.push_back(0.007091003462846911);
			}
			break;
		}
		default:
			CHECKandTHROWstring(("solid tetrahedra: numberOfIntegrationPoints must be 0, 1, 4 or 5, but received "
				+ EXUstd::ToString(numberOfPoints)).c_str(), ExudynValueError);
		}
		return rule;
	}

	//! the Gauss rule of n x n x n points on [-1, 1]^3 of the hexahedra, xi running fastest; 8 points (n = 2) for the
	//! forces, exact for the trilinear stiffness of a parallelepiped, or 27 (n = 3) for the forces and the mass
	inline Rule HexahedronRule(Index numberOfPoints)
	{
		const Index n = (numberOfPoints == 8) ? 2 : ((numberOfPoints == 27) ? 3 : 0);
		CHECKandTHROW(n != 0, ("solid hexahedra: numberOfIntegrationPoints must be 0, 8 or 27, but received "
			+ EXUstd::ToString(numberOfPoints)).c_str(), ExudynValueError);
		ConstSizeVector<EXUmath::maxIntegrationPoints> x, w;
		EXUmath::SetGaussIntegrationRule(2 * n - 1, x, w);
		Rule rule;
		for (Index c = 0; c < n; c++)
		{
			for (Index b = 0; b < n; b++)
			{
				for (Index a = 0; a < n; a++)
				{
					rule.points.push_back(Vector3D({ x[a], x[b], x[c] }));
					rule.weights.push_back(w[a] * w[b] * w[c]);
				}
			}
		}
		return rule;
	}

	//! the rule of the wedges, a rule of the triangle (L1, L2) = (xi, eta) times the Gauss rule along zeta in [-1, 1],
	//! the triangle running fastest: 2 points (1 of the triangle times 2), 6 (3 times 2), 9 (3 times 3) or 18 (6 times 3);
	//! the triangle rules of degree 1, 2 and 4 (Dunavant), the weights summing to 1/2
	inline Rule WedgeRule(Index numberOfPoints)
	{
		Index nTriangle = 0, nLine = 0;
		switch (numberOfPoints)
		{
		case 2: nTriangle = 1; nLine = 2; break;
		case 6: nTriangle = 3; nLine = 2; break;
		case 9: nTriangle = 3; nLine = 3; break;
		case 18: nTriangle = 6; nLine = 3; break;
		default:
			CHECKandTHROWstring(("solid wedges: numberOfIntegrationPoints must be 0, 2 or 6 (Wedge6), 0, 6, 9 or 18 (Wedge15), but received "
				+ EXUstd::ToString(numberOfPoints)).c_str(), ExudynValueError);
		}
		std::vector<Real> a, b, wTriangle; //L1, L2 and the weight of the points of the triangle
		if (nTriangle == 1) { a = { 1. / 3. }; b = { 1. / 3. }; wTriangle = { 0.5 }; }
		else if (nTriangle == 3) { a = { 1. / 6., 2. / 3., 1. / 6. }; b = { 1. / 6., 1. / 6., 2. / 3. }; wTriangle = { 1. / 6., 1. / 6., 1. / 6. }; }
		else
		{
			const Real a1 = 0.44594849091596488632, w1 = 0.5 * 0.22338158967801146570; //degree 4
			const Real a2 = 0.091576213509770743460, w2 = 0.5 * 0.10995174365532186764;
			a = { a1, 1. - 2. * a1, a1, a2, 1. - 2. * a2, a2 };
			b = { a1, a1, 1. - 2. * a1, a2, a2, 1. - 2. * a2 };
			wTriangle = { w1, w1, w1, w2, w2, w2 };
		}
		ConstSizeVector<EXUmath::maxIntegrationPoints> x, w;
		EXUmath::SetGaussIntegrationRule(2 * nLine - 1, x, w);
		Rule rule;
		for (Index c = 0; c < nLine; c++)
		{
			for (Index t = 0; t < nTriangle; t++)
			{
				rule.points.push_back(Vector3D({ a[t], b[t], x[c] }));
				rule.weights.push_back(wTriangle[t] * w[c]);
			}
		}
		return rule;
	}

	//! the rule of numberOfPoints points of an element of nNodes nodes: of the forces (the point counts of the type) or of
	//! the mass (its massPoints)
	inline Rule IntegrationRule(Index nNodes, Index numberOfPoints)
	{
		switch (ElementInfo(nNodes).type)
		{
		case SolidElementType::Tet4:
		case SolidElementType::Tet10:
			return TetrahedronRule(numberOfPoints);
		case SolidElementType::Hex8:
		case SolidElementType::Hex20:
		case SolidElementType::Pyramid5: //the collapsed hexahedron, Gauss in (a, b, c)
			return HexahedronRule(numberOfPoints);
		case SolidElementType::Wedge6:
		case SolidElementType::Wedge15:
			return WedgeRule(numberOfPoints);
		default:
			CHECKandTHROWstring(("solid elements: no integration rule for the element type " + STDstring(ElementInfo(nNodes).name)).c_str(), ExudynNotImplementedError);
		}
		return Rule();
	}

	//! the rule of the mass and of the distributed loads of the type of nNodes nodes, computed once per type; static,
	//! whose initialization is thread-safe
	inline const Rule& MassRule(Index nNodes)
	{
		static const std::vector<Rule> rules = []()
		{
			std::vector<Rule> list;
			for (Index k = 0; k < numberOfBuiltTypes; k++) { list.push_back(IntegrationRule(builtTypes[k]->numberOfNodes, builtTypes[k]->massPoints)); }
			return list;
		}();
		ElementInfo(nNodes); //raises for a number of nodes without a type
		return rules[TypeIndex(nNodes)];
	}

	//! the number of integration points of the forces: the parameter if not 0, else with reducedIntegration the reduced
	//! rule of the type (reducedPoints of its table, raising for a type without one), else the default, the full rule
	//! (defaultPoints)
	inline Index NumberOfPoints(Index nNodes, Index numberOfIntegrationPoints, bool reducedIntegration = false)
	{
		if (numberOfIntegrationPoints != 0) { return numberOfIntegrationPoints; }
		const SolidElementInfo& info = ElementInfo(nNodes);
		if (!reducedIntegration) { return info.defaultPoints; }
		CHECKandTHROW(info.reducedPoints != 0, ("solid elements: " + STDstring(info.name)
			+ " has no reduced integration rule; its rule of one point would need an hourglass control").c_str(), ExudynNotImplementedError);
		return info.reducedPoints;
	}
}

#endif
