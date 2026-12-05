/** ***********************************************************************************************
* @brief        The element formulas of the solid tetrahedra TET4 and TET10, total Lagrangian, shared by
*               ObjectSolidTetrahedron (one element) and ObjectSolidFEM (a mesh): shape functions, integration rules,
*               the reference data, the forces with their analytic Jacobian, the strain energy and the strains and
*               stresses at a point (#3453, #3529); docs/dev/internals/solidTetrahedra.md
*
* @author       Gerstmayr Johannes
* @date         2026-11-16 (created)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
* @note         Bug reports, support and further information:
*               - email: johannes.gerstmayr@uibk.ac.at
*               - weblink: https://github.com/jgerstmayr/EXUDYN
*
************************************************************************************************ */
#ifndef SOLIDTETRAHEDRONKERNEL__H
#define SOLIDTETRAHEDRONKERNEL__H

#include <vector>
#include "System/CMaterialSolid.h" //the material and its solid laws (#3522)

namespace SolidTetrahedron
{
	static constexpr Index maxNodes = 10;		//!< TET10
	static constexpr Index maxCoordinates = 30;	//!< 3 per node
	static constexpr Index maxPoints = 5;		//!< the most integration points of the forces
	typedef ConstSizeMatrix<maxCoordinates * maxCoordinates> ElementMatrix;
	typedef ConstSizeVector<maxCoordinates> ElementVector;

	//! the shape functions N and their derivatives dN/d(xi, eta, zeta) at natural coordinates p, for 4 or 10 nodes;
	//! barycentric L1 = xi, L2 = eta, L3 = zeta, L0 = 1 - xi - eta - zeta; TET10 in the order of Abaqus C3D10: the
	//! corners, then the mid nodes of the edges 0-1, 1-2, 2-0, 0-3, 1-3, 2-3
	inline void ShapeFunctions(Index nNodes, const Vector3D& p, Real* N, Real dN[][3])
	{
		const Real L[4] = { 1. - p[0] - p[1] - p[2], p[0], p[1], p[2] };
		const Real dL[4][3] = { {-1., -1., -1.}, {1., 0., 0.}, {0., 1., 0.}, {0., 0., 1.} };
		if (nNodes == 4)
		{
			for (Index k = 0; k < 4; k++)
			{
				N[k] = L[k];
				for (Index d = 0; d < 3; d++) { dN[k][d] = dL[k][d]; }
			}
			return;
		}
		for (Index k = 0; k < 4; k++)
		{
			N[k] = L[k] * (2. * L[k] - 1.);
			for (Index d = 0; d < 3; d++) { dN[k][d] = (4. * L[k] - 1.) * dL[k][d]; }
		}
		static const Index edges[6][2] = { {0, 1}, {1, 2}, {2, 0}, {0, 3}, {1, 3}, {2, 3} };
		for (Index e = 0; e < 6; e++)
		{
			const Index a = edges[e][0], b = edges[e][1];
			N[4 + e] = 4. * L[a] * L[b];
			for (Index d = 0; d < 3; d++) { dN[4 + e][d] = 4. * (dL[a][d] * L[b] + L[a] * dL[b][d]); }
		}
	}

	//! the natural coordinates of node i of an element of nNodes nodes
	inline Vector3D NodeLocalPosition(Index nNodes, Index i)
	{
		static const Real corners[4][3] = { {0., 0., 0.}, {1., 0., 0.}, {0., 1., 0.}, {0., 0., 1.} };
		static const Index edges[6][2] = { {0, 1}, {1, 2}, {2, 0}, {0, 3}, {1, 3}, {2, 3} };
		if (i < 4) { return Vector3D({ corners[i][0], corners[i][1], corners[i][2] }); }
		const Index a = edges[i - 4][0], b = edges[i - 4][1];
		return Vector3D({ 0.5 * (corners[a][0] + corners[b][0]), 0.5 * (corners[a][1] + corners[b][1]), 0.5 * (corners[a][2] + corners[b][2]) });
	}

	//! an integration rule on the unit tetrahedron, the points as barycentric (L0, L1, L2, L3), the weights summing to 1/6
	struct Rule
	{
		std::vector<Vector3D> points; //natural coordinates (L1, L2, L3)
		std::vector<Real> weights;
		void AddPermutations(Real a, Real b, Real weight) //one barycentric coordinate a, the others b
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

	//! the rule of the forces (1, 4 or 5 points), or of the mass (degree 2 for TET4, degree 5 with 14 points for TET10)
	inline Rule IntegrationRule(Index numberOfPoints)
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

	//! the number of integration points of the forces: the parameter, or 0 for the default, 1 (TET4) or 4 (TET10)
	inline Index NumberOfPoints(Index nNodes, Index numberOfIntegrationPoints)
	{
		return numberOfIntegrationPoints != 0 ? numberOfIntegrationPoints : (nNodes == 4 ? 1 : 4);
	}

	//! the shape functions at the integration points of the forces, nPoints x nNodes, computed once per rule; static
	//! tables, whose initialization is thread-safe
	inline const Real* PointShapeFunctions(Index nNodes, Index nPoints)
	{
		auto Table = [](Index nodes, Index points)
		{
			std::vector<Real> table(points * nodes);
			const Rule rule = IntegrationRule(points);
			Real N[10], dN[10][3];
			for (Index g = 0; g < points; g++)
			{
				ShapeFunctions(nodes, rule.points[g], N, dN);
				for (Index i = 0; i < nodes; i++) { table[g * nodes + i] = N[i]; }
			}
			return table;
		};
		static const std::vector<Real> tables[2][3] = { { Table(4, 1), Table(4, 4), Table(4, 5) },
														 { Table(10, 1), Table(10, 4), Table(10, 5) } };
		const Index column = (nPoints == 1) ? 0 : ((nPoints == 4) ? 1 : 2);
		return tables[nNodes == 4 ? 0 : 1][column].data();
	}

	//! the thermal stretch 1 + alpha_T (T - T0) of the material at the temperature T; 1 without thermal expansion (#3533)
	inline Real ThermalStretch(const CMaterial& material, Real temperature)
	{
		if (!MaterialIsGroupActive(material, MaterialGroup::ThermalExpansion)) { return 1.; }
		return 1. + material.thermalExpansionCoefficient * (temperature - material.referenceTemperature);
	}

	//! the thermal stretch at the integration point g of the nodal temperatures (nullptr: 1)
	inline Real PointThermalStretch(const CMaterial& material, Index nNodes, Index nPoints, Index g, const Real* temperatures)
	{
		if (temperatures == nullptr || !MaterialIsGroupActive(material, MaterialGroup::ThermalExpansion)) { return 1.; }
		const Real* N = PointShapeFunctions(nNodes, nPoints) + g * nNodes;
		Real temperature = 0.;
		for (Index i = 0; i < nNodes; i++) { temperature += N[i] * temperatures[i]; }
		return ThermalStretch(material, temperature);
	}

	//! the second Piola-Kirchhoff stress S (Voigt) and, if computeTangent, D = dS/dE of the deformation gradient F with
	//! the thermal stretch theta: the solid law of the elastic part Fe = F / theta, S = theta S(Fe), D = D(Fe) / theta;
	//! the strain energy density per reference volume is theta^3 psi(Fe) (#3533)
	inline void ThermoelasticStress(const CMaterial& material, const Matrix3D& F, Real theta, Vector6D& S, Matrix6D& D, bool computeTangent)
	{
		Matrix3D Stensor;
		if (theta == 1.)
		{
			MaterialSolid::Stress(material, F, Stensor, D, computeTangent);
			MaterialSolid::ToVoigt(Stensor, S);
			return;
		}
		Matrix3D Fe = F;
		Fe *= 1. / theta;
		MaterialSolid::Stress(material, Fe, Stensor, D, computeTangent);
		MaterialSolid::ToVoigt(Stensor, S);
		S *= theta;
		if (computeTangent) { D *= 1. / theta; }
	}

	//! the stress S (Voigt) of the user law of MaterialSolidUser and, if computeTangent, D = dS/dE and D_t = dS/dE_t, of the
	//! strain E and its rate E_t (Voigt, engineering shear) with the thermal stretch theta: the law of the elastic strain
	//! E_e = (C/theta^2 - I)/2 and its rate E_t/theta^2, S = theta S_u, D = D_u/theta, D_t = D_t,u/theta (#3688); X the
	//! reference position of the point
	inline void UserLawStress(const CMaterial& material, const MaterialSolid::UserLawContext& context, const Vector3D& X,
		const Real* pointValues, const Real* h0, const Real* h, Real* h1, const Vector6D& E, const Vector6D& E_t, Real theta,
		Vector6D& S, Matrix6D& D, Matrix6D& D_t, bool computeTangent)
	{
		if (theta == 1.)
		{
			MaterialSolid::UserStress(material, context, X, pointValues, h0, h, h1, E, E_t, S, computeTangent ? &D : nullptr, computeTangent ? &D_t : nullptr);
			return;
		}
		const Real factor = 1. / (theta * theta);
		Vector6D elasticStrain, elasticStrain_t;
		for (Index I = 0; I < 6; I++)
		{
			elasticStrain[I] = (I < 3) ? (E[I] + 0.5) * factor - 0.5 : E[I] * factor;
			elasticStrain_t[I] = E_t[I] * factor;
		}
		MaterialSolid::UserStress(material, context, X, pointValues, h0, h, h1, elasticStrain, elasticStrain_t, S, computeTangent ? &D : nullptr, computeTangent ? &D_t : nullptr);
		S *= theta;
		if (computeTangent) { D *= 1. / theta; D_t *= 1. / theta; }
	}

	//! the postNewtonUserFunction of MaterialSolidUser at a point (#3691), with the strain and its rate as the
	//! stressUserFunction gets them (the elastic part with the thermal stretch theta); h the history h1 of the converged
	//! Newton solve, hNew the new history
	inline void UserLawPostNewton(const CMaterial& material, const MaterialSolid::UserLawContext& context, const Vector3D& X,
		const Real* pointValues, const Real* h0, const Real* h, Real* hNew, const Vector6D& E, const Vector6D& E_t, Real theta,
		MaterialSolid::UserPostNewtonResult& result)
	{
		const Real factor = 1. / (theta * theta);
		Vector6D elasticStrain(E), elasticStrain_t(E_t);
		if (theta != 1.)
		{
			for (Index I = 0; I < 6; I++)
			{
				elasticStrain[I] = (I < 3) ? (E[I] + 0.5) * factor - 0.5 : E[I] * factor;
				elasticStrain_t[I] = E_t[I] * factor;
			}
		}
		MaterialSolid::UserPostNewton(material, context, X, pointValues, h0, h, hNew, elasticStrain, elasticStrain_t, result);
	}

	//! the values of a point for a recorded user law (#3689), MaterialSolid::userLawPointValuesSize: the temperature of the
	//! nodal temperatures (nullptr: the reference temperature of the material), the position X + u, the displacement u and
	//! the velocity (v nullptr: 0), interpolated by the shape functions N
	inline void UserLawPointValues(const CMaterial& material, Index nNodes, const Real* N, const Vector3D& X, const ElementVector& u,
		const ElementVector* v, const Real* temperatures, Real* values)
	{
		values[0] = material.referenceTemperature;
		if (temperatures)
		{
			values[0] = 0.;
			for (Index i = 0; i < nNodes; i++) { values[0] += N[i] * temperatures[i]; }
		}
		for (Index a = 0; a < 3; a++)
		{
			Real displacement = 0., velocity = 0.;
			for (Index i = 0; i < nNodes; i++)
			{
				displacement += N[i] * u[3 * i + a];
				if (v) { velocity += N[i] * (*v)[3 * i + a]; }
			}
			values[1 + a] = X[a] + displacement;
			values[4 + a] = displacement;
			values[7 + a] = velocity;
		}
	}

	//! the reference position of the integration point g of an element, of the reference positions of its nodes
	inline Vector3D PointReferencePosition(Index nNodes, Index nPoints, Index g, const Real* referencePositions)
	{
		const Real* N = PointShapeFunctions(nNodes, nPoints) + g * nNodes;
		Vector3D X(0.);
		for (Index i = 0; i < nNodes; i++) { for (Index a = 0; a < 3; a++) { X[a] += N[i] * referencePositions[3 * i + a]; } }
		return X;
	}

	//! the user law of the element (#3688): the context of the stressUserFunction, no stiffness-proportional damping - the
	//! law gives the damping as a stress of the strain rate -, no Maxwell branches; plasticity and mean dilatation refuse
	//! the law themselves
	inline void CheckUserLaw(const CMaterial& material, const MaterialSolid::UserLawContext* context, bool hasHistory = true)
	{
		CHECKandTHROW(context != nullptr && context->system != nullptr, "MaterialSolidUser: the element gives no context to the stressUserFunction here", ExudynModelError);
		CHECKandTHROW(material.userHistorySize == 0 || hasHistory, "MaterialSolidUser with numberOfHistoryVariables needs the data node of the element "
			"for the history (dataNodeNumber, dataNodeNumbers)", ExudynModelError);
		CHECKandTHROW(!material.hasPostNewtonUserFunction || material.userHistorySize != 0, "MaterialSolidUser: the postNewtonUserFunction "
			"needs numberOfHistoryVariables > 0, the history into which it writes its switches", ExudynModelError);
		CHECKandTHROW(!(material.dampingLaw == MaterialDampingLaw::Rayleigh && material.dampingBeta != 0.), "MaterialSolidUser: damping.beta is not available; "
			"the stressUserFunction gives the damping as a stress of the strain rate E_t", ExudynModelError);
		CHECKandTHROW(!MaterialIsGroupActive(material, MaterialGroup::Viscoelasticity), "MaterialSolidUser: the group viscoelasticity is not available; "
			"the stressUserFunction gives the viscous stress", ExudynModelError);
	}

	//! the linearized strain (Voigt, engineering shear) of the displacement gradient H, minus the thermal strain
	//! (theta - 1) I of the linear limit
	inline Vector6D LinearStrain(const Matrix3D& H, Real theta)
	{
		const Real thermal = theta - 1.;
		return Vector6D({ H(0, 0) - thermal, H(1, 1) - thermal, H(2, 2) - thermal, H(1, 2) + H(2, 1), H(0, 2) + H(2, 0), H(0, 1) + H(1, 0) });
	}

	//! the reference gradients dN/dX of the shape functions at natural coordinates p and det J0, of the reference positions X
	inline Real ReferenceGradients(Index nNodes, const Vector3D& p, const ElementVector& X, Real* N, Real gradients[][3])
	{
		Real dN[10][3];
		ShapeFunctions(nNodes, p, N, dN);
		Matrix3D J0(3, 3, 0.); //J0(a, b) = dX_a/dxi_b
		for (Index i = 0; i < nNodes; i++)
		{
			for (Index a = 0; a < 3; a++)
			{
				for (Index b = 0; b < 3; b++) { J0(a, b) += X[3 * i + a] * dN[i][b]; }
			}
		}
		const Real det = J0.GetDeterminant();
		CHECKandTHROW(det > 0., "solid tetrahedra: the reference configuration is inverted or degenerate at an integration point; the nodes must be in the order of Abaqus C3D4/C3D10, the corners positively oriented", ExudynModelError);
		const Matrix3D inverse = J0.GetInverse();
		for (Index i = 0; i < nNodes; i++)
		{
			for (Index b = 0; b < 3; b++) //dN/dX_b = sum_a dN/dxi_a dxi_a/dX_b
			{
				gradients[i][b] = 0.;
				for (Index a = 0; a < 3; a++) { gradients[i][b] += dN[i][a] * inverse(a, b); }
			}
		}
		return det;
	}

	//! the matrix B (6 x 3n) of the variation of the Green-Lagrange strain, engineering shear, for the deformation gradient F
	inline void StrainOperator(Index nNodes, const Real* gradients, const Matrix3D& F, Real B[6][30])
	{
		for (Index i = 0; i < nNodes; i++)
		{
			const Real* g = gradients + 3 * i;
			for (Index k = 0; k < 3; k++)
			{
				const Index c = 3 * i + k;
				B[0][c] = F(k, 0) * g[0];
				B[1][c] = F(k, 1) * g[1];
				B[2][c] = F(k, 2) * g[2];
				B[3][c] = F(k, 1) * g[2] + F(k, 2) * g[1];
				B[4][c] = F(k, 0) * g[2] + F(k, 2) * g[0];
				B[5][c] = F(k, 0) * g[1] + F(k, 1) * g[0];
			}
		}
	}

	//! the gradient sum_i u_i (x) g_i of nodal vectors u (3 per node) with the reference gradients g
	inline Matrix3D NodalGradient(Index nNodes, const Real* gradients, const ElementVector& u)
	{
		Matrix3D H(3, 3, 0.);
		for (Index i = 0; i < nNodes; i++)
		{
			for (Index a = 0; a < 3; a++)
			{
				for (Index b = 0; b < 3; b++) { H(a, b) += u[3 * i + a] * gradients[3 * i + b]; }
			}
		}
		return H;
	}

	//! a symmetric tensor from its Voigt vector (stress-like)
	inline Matrix3D FromVoigt(const Vector6D& v)
	{
		return Matrix3D(3, 3, { v[0], v[5], v[4], v[5], v[1], v[3], v[4], v[3], v[2] }); //row by row
	}

	//! the Voigt vector of a symmetric strain-like tensor, engineering shear
	inline Vector6D StrainToVoigt(const Matrix3D& E)
	{
		return Vector6D({ E(0, 0), E(1, 1), E(2, 2), 2. * E(1, 2), 2. * E(0, 2), 2. * E(0, 1) });
	}

	//! the reference data of an element of the reference positions X: per integration point of the forces the gradients
	//! dN/dX (nNodes x 3, point by point) and the weight times det J0; the nodal mass matrix m (nNodes x nNodes, row by
	//! row), exact for straight edges, consistent or lumped (TET4: the row sums, rho V/4; TET10: the diagonal scaled to
	//! the mass, HRZ); the mass integrals int rho N_i dV; the volume
	inline void ReferenceData(Index nNodes, const ElementVector& X, Index nPoints, Real density, bool lumpedMass,
		Real* gradients, Real* weights, Real* nodalMass, Real* massIntegrals, Real& volume)
	{
		const Rule rule = IntegrationRule(nPoints);
		Real N[10];
		for (size_t g = 0; g < rule.points.size(); g++)
		{
			Real grad[10][3];
			weights[g] = rule.weights[g] * ReferenceGradients(nNodes, rule.points[g], X, N, grad);
			for (Index i = 0; i < nNodes; i++) { for (Index b = 0; b < 3; b++) { gradients[(g * nNodes + i) * 3 + b] = grad[i][b]; } }
		}

		const Rule massRule = IntegrationRule(nNodes == 4 ? 4 : 14);
		for (Index k = 0; k < nNodes * nNodes; k++) { nodalMass[k] = 0.; }
		for (Index i = 0; i < nNodes; i++) { massIntegrals[i] = 0.; }
		volume = 0.;
		for (size_t g = 0; g < massRule.points.size(); g++)
		{
			Real grad[10][3];
			const Real w = massRule.weights[g] * ReferenceGradients(nNodes, massRule.points[g], X, N, grad);
			volume += w;
			for (Index i = 0; i < nNodes; i++)
			{
				massIntegrals[i] += density * w * N[i];
				for (Index j = 0; j < nNodes; j++) { nodalMass[i * nNodes + j] += density * w * N[i] * N[j]; }
			}
		}
		if (lumpedMass)
		{
			Real diagonal = 0.;
			for (Index i = 0; i < nNodes; i++) { diagonal += nodalMass[i * nNodes + i]; }
			const Real mass = density * volume;
			for (Index i = 0; i < nNodes; i++)
			{
				const Real lumped = (diagonal != 0.) ? nodalMass[i * nNodes + i] * mass / diagonal : 0.;
				for (Index j = 0; j < nNodes; j++) { nodalMass[i * nNodes + j] = 0.; }
				nodalMass[i * nNodes + i] = lumped;
			}
		}
	}

	//! mean dilatation (#3544): the volumetric energy U = K/2 (theta - 1)^2 of the element is taken with the mean
	//! dilatation theta = v / V of the element (v the current, V the reference volume) instead of J at each point, the
	//! isochoric part of the law at the points; this needs a law with these parts apart, Mooney-Rivlin
	inline void CheckMeanDilatation(const CMaterial& material, const Real* temperatures)
	{
		CHECKandTHROW(material.solidLaw == MaterialSolidLaw::MooneyRivlin, "meanDilatation needs a material with an isochoric and a volumetric part: MaterialSolidMooneyRivlin (c01 = 0 is the incompressible Neo-Hooke law)", ExudynModelError);
		CHECKandTHROW(temperatures == nullptr, "meanDilatation is not available together with the temperature of the nodes", ExudynModelError);
	}

	//! the number of history values per integration point of J2 plasticity: the plastic strain (Voigt, engineering
	//! shear) and the equivalent plastic strain (#3545)
	static constexpr Index historyJ2 = materialHistoryJ2;
	//! the relative distance to the yield surface below which a point counts as elastic: round-off of the stress (#3570)
	static constexpr Real yieldTolerance = 1e-10;

	//! J2 plasticity of the element (#3545): MaterialSolidBasic, without temperature and mean dilatation, with the
	//! history of the start of the step
	inline void CheckPlasticity(const CMaterial& material, const Real* temperatures, bool meanDilatation, const Real* history)
	{
		CHECKandTHROW(material.solidLaw == MaterialSolidLaw::Basic, "LawPlasticityJ2 needs MaterialSolidBasic, whose stress is linear in the elastic Green-Lagrange strain", ExudynModelError);
		CHECKandTHROW(temperatures == nullptr, "LawPlasticityJ2 is not available together with the temperature of the nodes", ExudynModelError);
		CHECKandTHROW(!meanDilatation, "LawPlasticityJ2 is not available together with meanDilatation", ExudynModelError);
		CHECKandTHROW(history != nullptr, "LawPlasticityJ2 needs the data node of the element for its history (dataNodeNumber)", ExudynModelError);
	}

	//! the most branches of the Maxwell law, and the most history values per integration point (#3551)
	static constexpr Index maxMaxwellBranches = materialMaxMaxwellBranches;
	static constexpr Index maxHistory = materialMaxHistory;

	//! the generalized Maxwell law of the element (#3551): branches and relaxation times of the same number, at most
	//! maxMaxwellBranches, relaxation times positive; not with plasticity, temperature and mean dilatation; the history
	inline void CheckViscoelasticity(const CMaterial& material, const Real* temperatures, bool meanDilatation, const Real* history)
	{
		CHECKandTHROW(material.maxwellShearModuli.size() == material.maxwellRelaxationTimes.size(), "LawViscoelasticMaxwell: shearModuli and relaxationTimes must have the same length", ExudynModelError);
		CHECKandTHROW((Index)material.maxwellShearModuli.size() <= maxMaxwellBranches, "LawViscoelasticMaxwell: at most 8 branches", ExudynModelError);
		for (Real tau : material.maxwellRelaxationTimes) { CHECKandTHROW(tau > 0., "LawViscoelasticMaxwell: the relaxationTimes must be positive", ExudynModelError); }
		CHECKandTHROW(!MaterialIsGroupActive(material, MaterialGroup::Plasticity), "LawViscoelasticMaxwell is not available together with LawPlasticityJ2", ExudynModelError);
		CHECKandTHROW(temperatures == nullptr, "LawViscoelasticMaxwell is not available together with the temperature of the nodes", ExudynModelError);
		CHECKandTHROW(!meanDilatation, "LawViscoelasticMaxwell is not available together with meanDilatation", ExudynModelError);
		CHECKandTHROW(history != nullptr, "LawViscoelasticMaxwell needs the data node of the element for its history (dataNodeNumber, dataNodeNumbers)", ExudynModelError);
	}

	//! the Maxwell branches (#3551): to the stress S (Voigt) of the strain E (Voigt, engineering shear) the stress of each
	//! branch i, 2 G_i (dev E - E_v,i), with the viscous strain of the backward Euler step of tau_i dE_v/dt = dev E - E_v
	//! from the history h0 of the start of the step over timeStep; with computeTangent its tangent added to D; with h1
	//! the updated history
	inline void MaxwellBranches(const CMaterial& material, const Vector6D& E, const Real* h0, Real timeStep,
		Vector6D& S, Matrix6D& D, bool computeTangent, Real* h1)
	{
		Vector6D deviator(E);
		const Real trace = E[0] + E[1] + E[2];
		for (Index I = 0; I < 3; I++) { deviator[I] -= trace / 3.; }
		for (size_t i = 0; i < material.maxwellShearModuli.size(); i++)
		{
			const Real G = material.maxwellShearModuli[i];
			const Real tau = material.maxwellRelaxationTimes[i];
			const Real c = tau / (tau + timeStep); //dev E - E_v,new = c (dev E - E_v,old)
			const Real* Ev = &h0[6 * i];
			for (Index I = 0; I < 6; I++)
			{
				const Real a = c * (deviator[I] - Ev[I]);
				S[I] += 2. * G * a * (I < 3 ? 1. : 0.5); //the tensor shear is half the engineering shear
				if (h1) { h1[6 * i + I] = deviator[I] - a; }
			}
			if (computeTangent) //2 G c times the deviatoric projector, strain (engineering) to stress
			{
				for (Index I = 0; I < 6; I++)
				{
					for (Index J = 0; J < 6; J++)
					{
						Real Id = 0.;
						if (I < 3 && J < 3) { Id = (I == J ? 2. / 3. : -1. / 3.); }
						else if (I == J) { Id = 0.5; }
						D(I, J) += 2. * G * c * Id;
					}
				}
			}
		}
	}

	//! the energy stored in the Maxwell branches per volume, sum G_i (dev E - E_v,i) : (dev E - E_v,i), of the strain E
	//! (Voigt, engineering shear) and the history h of the viscous strains (#3551)
	inline Real MaxwellEnergy(const CMaterial& material, const Vector6D& E, const Real* h)
	{
		const Real trace = E[0] + E[1] + E[2];
		Real energy = 0.;
		for (size_t i = 0; i < material.maxwellShearModuli.size(); i++)
		{
			for (Index I = 0; I < 6; I++)
			{
				const Real a = E[I] - (I < 3 ? trace / 3. : 0.) - h[6 * i + I];
				energy += material.maxwellShearModuli[i] * a * a * (I < 3 ? 1. : 0.5);
			}
		}
		return energy;
	}

	//! the strain of the history laws: linearized, or Green-Lagrange, in Voigt form with engineering shear
	inline Vector6D HistoryStrain(bool linear, const Matrix3D& H)
	{
		if (linear) { return LinearStrain(H, 1.); }
		Matrix3D F = H;
		for (Index a = 0; a < 3; a++) { F(a, a) += 1.; }
		Matrix3D E = F.GetTransposed() * F;
		for (Index a = 0; a < 3; a++) { E(a, a) -= 1.; }
		E *= 0.5;
		return StrainToVoigt(E);
	}

	//! the radial return of J2 plasticity with linear isotropic hardening, additive in the strain (#3545): the stress S
	//! (Voigt) of the strain E (Voigt, engineering shear) and the history h0 of the start of the step (Ep, alpha); with
	//! computeTangent the consistent tangent D; with h1 the updated history; with S0 (Voigt; nullptr: none) the initial
	//! stress in the trial stress, so that the yield limit sees it (#3597)
	inline void ReturnMappingJ2(const CMaterial& material, const Matrix6D& D0, const Vector6D& E, const Real* h0,
		Vector6D& S, Matrix6D& D, bool computeTangent, Real* h1, const Real* S0 = nullptr)
	{
		Real lambda, mu;
		MaterialSolid::LameConstants(material, lambda, mu);
		Vector6D Ee;
		for (Index I = 0; I < 6; I++) { Ee[I] = E[I] - h0[I]; }
		S = D0 * Ee; //the trial stress
		if (S0) { for (Index I = 0; I < 6; I++) { S[I] += S0[I]; } }
		const Real alpha0 = h0[6];
		const Real pressure = (S[0] + S[1] + S[2]) / 3.;
		Vector6D s(S);
		for (Index I = 0; I < 3; I++) { s[I] -= pressure; }
		const Real normS = std::sqrt(s[0] * s[0] + s[1] * s[1] + s[2] * s[2] + 2. * (s[3] * s[3] + s[4] * s[4] + s[5] * s[5]));
		const Real q = std::sqrt(1.5) * normS;
		const Real H = material.hardeningModulus;
		const Real yieldLimit = material.yieldStress + H * alpha0;
		const Real f = q - yieldLimit;
		if (computeTangent) { D = D0; }
		if (h1) { for (Index k = 0; k < historyJ2; k++) { h1[k] = h0[k]; } }
		//elastic, also on the yield surface within round-off: a point that yielded in the last step starts the next one
		//with the elastic tangent, which is exact for unloading; with the plastic one, Newton cycles there (#3570)
		if (f <= yieldTolerance * yieldLimit || normS == 0.) { return; }

		const Real deltaGamma = f / (3. * mu + H);
		const Real factor = 1.5 * deltaGamma / q; //S = S_trial - 2 mu factor s
		for (Index I = 0; I < 6; I++) { S[I] -= 2. * mu * factor * s[I]; }
		if (h1)
		{
			for (Index I = 0; I < 6; I++) { h1[I] = h0[I] + factor * s[I] * (I < 3 ? 1. : 2.); } //engineering shear
			h1[6] = alpha0 + deltaGamma;
		}
		if (computeTangent) //D0 - 6 mu^2 dgamma/q Id + 6 mu^2 (dgamma/q - 1/(3 mu + H)) N (x) N, N = s/|s|
		{
			const Real c1 = 6. * mu * mu * deltaGamma / q;
			const Real c2 = 6. * mu * mu * (deltaGamma / q - 1. / (3. * mu + H));
			for (Index I = 0; I < 6; I++)
			{
				for (Index J = 0; J < 6; J++)
				{
					Real Id = 0.; //the deviatoric projector, strain (engineering) to stress
					if (I < 3 && J < 3) { Id = (I == J ? 2. / 3. : -1. / 3.); }
					else if (I == J) { Id = 0.5; }
					D(I, J) += -c1 * Id + c2 * (s[I] / normS) * (s[J] / normS);
				}
			}
		}
	}

	//! the element forces (elastic and damping, left-hand side) of the nodal displacements u and velocities v (3 per
	//! node), with the reference data of ReferenceData; with computeJacobian the derivatives by the positions
	//! (jacobianX) and by v (jacobianV). The displacements are the coordinates of the nodes, not differences of
	//! positions, which would cancel digits and leave a residual of round-off far above that of the displacements;
	//! temperatures: the nodal temperatures for the thermal strain, or nullptr (#3533); history: the history of the
	//! start of the step, historyOut: the updated one or nullptr, timeStep: the size of the step, for the Maxwell law;
	//! initialStress: the initial stress S0 (Voigt) of the points, 6 values per point, or nullptr (#3597); userContext: what
	//! the stressUserFunction of MaterialSolidUser gets, nullptr for the other materials (#3688); postNewton: with
	//! historyOut, the postNewtonUserFunction of MaterialSolidUser replaces historyOut by its new history and adds its
	//! error and step size, nullptr: not called (#3691); jacobianT: with computeJacobian the derivative of the forces by
	//! the nodal temperatures, 3 nNodes x nNodes, zero without thermal expansion, or nullptr (#3916)
	inline void ElementForces(const CMaterial& material, Index nNodes, Index nPoints, const Real* gradients, const Real* weights,
		const Real* nodalMass, bool linear, bool meanDilatation, const ElementVector& u, const ElementVector& v, const Real* temperatures,
		ElementVector& forces, bool computeJacobian, ElementMatrix& jacobianX, ElementMatrix& jacobianV,
		const Real* history = nullptr, Real* historyOut = nullptr, Real timeStep = 0., const Real* initialStress = nullptr,
		const MaterialSolid::UserLawContext* userContext = nullptr, MaterialSolid::UserPostNewtonResult* postNewton = nullptr,
		ElementMatrix* jacobianT = nullptr)
	{
		const Index n = 3 * nNodes;
		const bool thermalJacobian = computeJacobian && jacobianT != nullptr; //the derivative by the temperatures (#3916)
		const bool thermal = thermalJacobian && temperatures != nullptr && MaterialIsGroupActive(material, MaterialGroup::ThermalExpansion);
		if (thermalJacobian)
		{
			jacobianT->SetNumberOfRowsAndColumns(n, nNodes);
			jacobianT->SetAll(0.);
		}
		const bool userLaw = material.solidLaw == MaterialSolidLaw::User; //the stress of a user function (#3688)
		if (userLaw) { CheckUserLaw(material, userContext, history != nullptr); }
		const bool plastic = MaterialIsGroupActive(material, MaterialGroup::Plasticity); //(#3545)
		if (plastic) { CheckPlasticity(material, temperatures, meanDilatation, history); }
		const bool viscous = MaterialIsGroupActive(material, MaterialGroup::Viscoelasticity); //(#3551)
		if (viscous) { CheckViscoelasticity(material, temperatures, meanDilatation, history); }
		const Index nHistory = MaterialNumberOfHistoryVariables(material);
		const Real alpha = (material.dampingLaw == MaterialDampingLaw::Rayleigh) ? material.dampingAlpha : 0.;
		const Real beta = (material.dampingLaw == MaterialDampingLaw::Rayleigh) ? material.dampingBeta : 0.;
		Matrix6D D0;
		MaterialSolid::LinearElasticity(material, D0);

		forces.SetNumberOfItems(n);
		forces.SetAll(0.);
		if (computeJacobian)
		{
			jacobianX.SetNumberOfRowsAndColumns(n, n);
			jacobianX.SetAll(0.);
			jacobianV.SetNumberOfRowsAndColumns(n, n);
			jacobianV.SetAll(0.);
		}
		Real B[6][30], Bdot[6][30];
		//mean dilatation (#3544): the law without its volumetric part at the points, the volume and its derivatives
		const bool dilatation = meanDilatation && !linear;
		CMaterial isochoricMaterial(material);
		if (dilatation) { CheckMeanDilatation(material, temperatures); isochoricMaterial.bulkModulus = 0.; }
		const CMaterial& pointMaterial = dilatation ? isochoricMaterial : material;
		Real referenceVolume = 0., volume = 0.;
		Real volume_q[30]; //dv/dq
		Real volume_qq[30][30]; //d^2 v/dq^2, only with the Jacobian
		if (dilatation)
		{
			for (Index c = 0; c < n; c++) { volume_q[c] = 0.; }
			if (computeJacobian) { for (Index r = 0; r < n; r++) { for (Index c = 0; c < n; c++) { volume_qq[r][c] = 0.; } } }
		}
		for (Index g = 0; g < nPoints; g++)
		{
			const Real* grad = &gradients[g * nNodes * 3];
			const Real w = weights[g];
			Matrix3D H = NodalGradient(nNodes, grad, u);
			Matrix3D F = H;
			for (Index a = 0; a < 3; a++) { F(a, a) += 1.; }
			const Real theta = PointThermalStretch(material, nNodes, nPoints, g, temperatures);
			Vector6D S;
			Matrix6D D, D_t; //D_t = dS/dE_t of the user law
			Vector6D S_theta(0.); //with thermal: dS/dtheta of the law (#3916)
			const Vector6D unitVoigt({ 1., 1., 1., 0., 0., 0. });
			StrainOperator(nNodes, grad, linear ? EXUmath::unitMatrix3D : F, B);
			if (userLaw) //the strain, its rate B v and the stress of the user function (#3688)
			{
				Vector6D strainRate(0.);
				for (Index I = 0; I < 6; I++) { for (Index c = 0; c < n; c++) { strainRate[I] += B[I][c] * v[c]; } }
				const Vector3D X = PointReferencePosition(nNodes, nPoints, g, userContext->referencePositions);
				Real pointValues[MaterialSolid::userLawPointValuesSize];
				UserLawPointValues(material, nNodes, PointShapeFunctions(nNodes, nPoints) + g * nNodes, X, u, &v, temperatures, pointValues);
				const bool pointHistory = nHistory != 0 && history; //h0 of the start of the step, h as stored now, h1 the update (#3690)
				const Real* h0 = pointHistory ? &history[g * nHistory] : nullptr;
				const Real* h = (pointHistory && userContext->history) ? &userContext->history[g * nHistory] : h0;
				const Vector6D strain = linear ? LinearStrain(H, theta) : HistoryStrain(false, H);
				UserLawStress(material, *userContext, X, pointValues, h0, h, (pointHistory && historyOut) ? &historyOut[g * nHistory] : nullptr,
					strain, strainRate, linear ? 1. : theta, S, D, D_t, computeJacobian);
				if (thermal && linear) { S_theta = -1. * (D * unitVoigt); } //the strain minus (theta - 1) I
				else if (thermal) //S = theta S_u(E_e, E_t,e) with E_e = (C/theta^2 - I)/2, E_t,e = E_t/theta^2
				{
					S_theta = S - D * (2. * strain + unitVoigt) - 2. * (D_t * strainRate);
					S_theta *= 1. / theta;
				}
				if (postNewton && pointHistory && historyOut && material.hasPostNewtonUserFunction) //the switches of the point (#3691)
				{
					Real h1[maxHistory];
					for (Index k = 0; k < nHistory; k++) { h1[k] = historyOut[g * nHistory + k]; }
					UserLawPostNewton(material, *userContext, X, pointValues, h0, h1, &historyOut[g * nHistory], strain, strainRate,
						linear ? 1. : theta, *postNewton);
				}
			}
			else if (linear)
			{
				S = D0 * LinearStrain(H, theta);
				D = D0;
				if (thermal) { S_theta = -1. * (D0 * unitVoigt); }
			}
			else
			{
				ThermoelasticStress(pointMaterial, F, theta, S, D, computeJacobian);
				if (thermal) //S = theta S(F/theta), dS/dtheta = (S - D C)/theta, C = 2 E + I
				{
					S_theta = S - D * (2. * HistoryStrain(false, H) + unitVoigt);
					S_theta *= 1. / theta;
				}
			}
			if (thermal) //df_c/dT_j = w B_c^T dS/dtheta alpha_T N_j (#3916)
			{
				const Real* N = PointShapeFunctions(nNodes, nPoints) + g * nNodes;
				for (Index c = 0; c < n; c++)
				{
					Real value = 0.;
					for (Index I = 0; I < 6; I++) { value += B[I][c] * S_theta[I]; }
					value *= w * material.thermalExpansionCoefficient;
					for (Index j = 0; j < nNodes; j++) { (*jacobianT)(c, j) += value * N[j]; }
				}
			}
			const Real* S0 = initialStress ? &initialStress[g * 6] : nullptr; //S = S(E) + S0, D unchanged (#3597)
			if (plastic) //the stress and the tangent of the return mapping from the history of the start of the step (#3545)
			{
				ReturnMappingJ2(material, D0, HistoryStrain(linear, H), &history[g * nHistory], S, D, computeJacobian,
					historyOut ? &historyOut[g * nHistory] : nullptr, S0);
			}
			else if (S0) { for (Index I = 0; I < 6; I++) { S[I] += S0[I]; } }
			if (viscous) //the stresses of the Maxwell branches from the history of the start of the step (#3551)
			{
				MaxwellBranches(material, HistoryStrain(linear, H), &history[g * nHistory], timeStep, S, D, computeJacobian,
					historyOut ? &historyOut[g * nHistory] : nullptr);
			}
			if (dilatation) //v = sum w J, dJ/dq_ia = J (F^-T g_i)_a, d^2J/dq_ia dq_jb = J (h_ia h_jb - h_ib h_ja), h_i = F^-T g_i
			{
				const Real J = F.GetDeterminant();
				const Matrix3D FinvT = F.GetInverse().GetTransposed();
				Real h[10][3];
				for (Index i = 0; i < nNodes; i++)
				{
					for (Index a = 0; a < 3; a++)
					{
						h[i][a] = 0.;
						for (Index b = 0; b < 3; b++) { h[i][a] += FinvT(a, b) * grad[3 * i + b]; }
						volume_q[3 * i + a] += w * J * h[i][a];
					}
				}
				referenceVolume += w;
				volume += w * J;
				if (computeJacobian)
				{
					for (Index i = 0; i < nNodes; i++) { for (Index a = 0; a < 3; a++) {
						for (Index j = 0; j < nNodes; j++) { for (Index b = 0; b < 3; b++) {
							volume_qq[3 * i + a][3 * j + b] += w * J * (h[i][a] * h[j][b] - h[i][b] * h[j][a]);
						} }
					} }
				}
			}
			Vector6D Sdamping(0.);
			if (beta != 0.) //Kelvin-Voigt: beta D0 Edot, Edot = B v
			{
				Vector6D strainRate(0.);
				for (Index I = 0; I < 6; I++) { for (Index c = 0; c < n; c++) { strainRate[I] += B[I][c] * v[c]; } }
				Sdamping = D0 * strainRate;
				Sdamping *= beta;
			}
			const Vector6D Stotal = S + Sdamping;
			for (Index c = 0; c < n; c++)
			{
				Real value = 0.;
				for (Index I = 0; I < 6; I++) { value += B[I][c] * Stotal[I]; }
				forces[c] += w * value;
			}
			if (!computeJacobian) { continue; }

			//the material part B^T D B, the damping part beta B^T D0 B by the velocities
			Real DB[6][30], D0B[6][30];
			for (Index I = 0; I < 6; I++)
			{
				for (Index c = 0; c < n; c++)
				{
					DB[I][c] = 0.;
					D0B[I][c] = 0.;
					for (Index J = 0; J < 6; J++) { DB[I][c] += D(I, J) * B[J][c]; D0B[I][c] += D0(I, J) * B[J][c]; }
				}
			}
			for (Index r = 0; r < n; r++)
			{
				for (Index c = 0; c < n; c++)
				{
					Real stiffness = 0., damping = 0.;
					for (Index I = 0; I < 6; I++) { stiffness += B[I][r] * DB[I][c]; damping += B[I][r] * D0B[I][c]; }
					jacobianX(r, c) += w * stiffness;
					if (beta != 0.) { jacobianV(r, c) += w * beta * damping; }
				}
			}
			if (userLaw) //the stress of the strain rate B v: B^T D_t B by the velocities, B^T D_t B(Fdot) by the positions (#3688)
			{
				if (!linear) { StrainOperator(nNodes, grad, NodalGradient(nNodes, grad, v), Bdot); }
				for (Index I = 0; I < 6; I++)
				{
					for (Index c = 0; c < n; c++)
					{
						DB[I][c] = 0.;
						D0B[I][c] = 0.;
						for (Index J = 0; J < 6; J++) { DB[I][c] += D_t(I, J) * B[J][c]; if (!linear) { D0B[I][c] += D_t(I, J) * Bdot[J][c]; } }
					}
				}
				for (Index r = 0; r < n; r++)
				{
					for (Index c = 0; c < n; c++)
					{
						Real damping = 0., rateStiffness = 0.;
						for (Index I = 0; I < 6; I++) { damping += B[I][r] * DB[I][c]; rateStiffness += B[I][r] * D0B[I][c]; }
						jacobianV(r, c) += w * damping;
						if (!linear) { jacobianX(r, c) += w * rateStiffness; }
					}
				}
			}
			if (linear) { continue; } //no geometric terms

			//the geometric stiffness of the total stress, g_i^T S g_j on the diagonal of each 3 x 3 block
			const Matrix3D St = FromVoigt(Stotal);
			for (Index i = 0; i < nNodes; i++)
			{
				for (Index j = 0; j < nNodes; j++)
				{
					Real gSg = 0.;
					for (Index a = 0; a < 3; a++) { for (Index b = 0; b < 3; b++) { gSg += grad[3 * i + a] * St(a, b) * grad[3 * j + b]; } }
					for (Index k = 0; k < 3; k++) { jacobianX(3 * i + k, 3 * j + k) += w * gSg; }
				}
			}
			if (beta != 0.) //the strain rate B(F) v by the positions: B of the velocity gradient
			{
				const Matrix3D Fdot = NodalGradient(nNodes, grad, v);
				StrainOperator(nNodes, grad, Fdot, Bdot);
				for (Index r = 0; r < n; r++)
				{
					for (Index c = 0; c < n; c++)
					{
						Real value = 0.;
						for (Index I = 0; I < 6; I++)
						{
							Real D0Bdot = 0.;
							for (Index J = 0; J < 6; J++) { D0Bdot += D0(I, J) * Bdot[J][c]; }
							value += B[I][r] * D0Bdot;
						}
						jacobianX(r, c) += w * beta * value;
					}
				}
			}
		}
		if (dilatation) //the pressure p = U'(theta) = K (theta - 1), f += p dv/dq, K_v = K/V dv/dq dv/dq^T + p d^2v/dq^2
		{
			const Real K = material.bulkModulus;
			const Real pressure = K * (volume / referenceVolume - 1.);
			for (Index c = 0; c < n; c++) { forces[c] += pressure * volume_q[c]; }
			if (computeJacobian)
			{
				for (Index r = 0; r < n; r++)
				{
					for (Index c = 0; c < n; c++) { jacobianX(r, c) += K / referenceVolume * volume_q[r] * volume_q[c] + pressure * volume_qq[r][c]; }
				}
			}
		}
		if (alpha != 0.) //mass-proportional damping alpha M v, M = m (x) I
		{
			for (Index i = 0; i < nNodes; i++)
			{
				for (Index j = 0; j < nNodes; j++)
				{
					const Real m = nodalMass[i * nNodes + j];
					for (Index a = 0; a < 3; a++)
					{
						forces[3 * i + a] += alpha * m * v[3 * j + a];
						if (computeJacobian) { jacobianV(3 * i + a, 3 * j + a) += alpha * m; }
					}
				}
			}
		}
	}

	//! the Jacobians of ElementForces by central differences of the forces, a check of the analytic ones
	inline void ElementJacobianNumerical(const CMaterial& material, Index nNodes, Index nPoints, const Real* gradients,
		const Real* weights, const Real* nodalMass, bool linear, bool meanDilatation, const ElementVector& X, const ElementVector& u,
		const ElementVector& v, const Real* temperatures, ElementMatrix& jacobianX, ElementMatrix& jacobianV,
		const Real* history = nullptr, Real timeStep = 0., const Real* initialStress = nullptr,
		const MaterialSolid::UserLawContext* userContext = nullptr)
	{
		const Index n = 3 * nNodes;
		jacobianX.SetNumberOfRowsAndColumns(n, n);
		jacobianV.SetNumberOfRowsAndColumns(n, n);
		Real scale = 0.;
		for (Index c = 0; c < n; c++) { scale = EXUstd::Maximum(scale, std::fabs(X[c])); }
		ElementVector plus, minus;
		ElementMatrix unused;
		for (Index c = 0; c < n; c++)
		{
			for (Index which = 0; which < 2; which++)
			{
				ElementVector uu(u), vv(v);
				ElementVector& perturbed = (which == 0) ? uu : vv;
				const Real epsilon = 1e-6 * EXUstd::Maximum(1e-3, which == 0 ? scale : 1.);
				const Real value = perturbed[c];
				perturbed[c] = value + epsilon;
				ElementForces(material, nNodes, nPoints, gradients, weights, nodalMass, linear, meanDilatation, uu, vv, temperatures, plus, false, unused, unused, history, nullptr, timeStep, initialStress, userContext);
				perturbed[c] = value - epsilon;
				ElementForces(material, nNodes, nPoints, gradients, weights, nodalMass, linear, meanDilatation, uu, vv, temperatures, minus, false, unused, unused, history, nullptr, timeStep, initialStress, userContext);
				ElementMatrix& jacobian = (which == 0) ? jacobianX : jacobianV;
				for (Index r = 0; r < n; r++) { jacobian(r, c) = (plus[r] - minus[r]) / (2. * epsilon); }
			}
		}
	}

	//! the strain energy of an element, integrated with the rule of the forces; with the initial stress S0 of the points
	//! (nullptr: none) plus S0 : E, the potential of its forces (#3597)
	inline Real StrainEnergy(const CMaterial& material, Index nNodes, Index nPoints, const Real* gradients, const Real* weights,
		bool linear, bool meanDilatation, const ElementVector& u, const Real* temperatures, const Real* history = nullptr,
		const Real* initialStress = nullptr)
	{
		CHECKandTHROW(material.solidLaw != MaterialSolidLaw::User, "MaterialSolidUser has no strain energy: the potential energy of an element with it is not available", ExudynModelError);
		Matrix6D D0;
		MaterialSolid::LinearElasticity(material, D0);
		Real energy = 0.;
		const bool dilatation = meanDilatation && !linear; //the isochoric energy at the points, K/2 (theta - 1)^2 V (#3544)
		CMaterial isochoricMaterial(material);
		if (dilatation) { CheckMeanDilatation(material, temperatures); isochoricMaterial.bulkModulus = 0.; }
		Real referenceVolume = 0., volume = 0.;
		for (Index g = 0; g < nPoints; g++)
		{
			const Matrix3D H = NodalGradient(nNodes, &gradients[g * nNodes * 3], u);
			const Real theta = PointThermalStretch(material, nNodes, nPoints, g, temperatures);
			const Index nHistory = MaterialNumberOfHistoryVariables(material);
			if (initialStress) //S0 : E with the Voigt vectors, engineering shear in E (#3597)
			{
				const Vector6D strain = HistoryStrain(linear, H);
				for (Index I = 0; I < 6; I++) { energy += weights[g] * initialStress[g * 6 + I] * strain[I]; }
			}
			if (history && MaterialIsGroupActive(material, MaterialGroup::Viscoelasticity)) //the energy of the branches (#3551)
			{
				energy += weights[g] * MaxwellEnergy(material, HistoryStrain(linear, H), &history[g * nHistory]);
			}
			if (history && MaterialIsGroupActive(material, MaterialGroup::Plasticity)) //the elastic part of the strain (#3545)
			{
				Vector6D strain = HistoryStrain(linear, H);
				for (Index I = 0; I < 6; I++) { strain[I] -= history[g * nHistory + I]; }
				energy += weights[g] * 0.5 * (strain * (D0 * strain));
			}
			else if (linear)
			{
				const Vector6D epsilon = LinearStrain(H, theta);
				energy += weights[g] * 0.5 * (epsilon * (D0 * epsilon));
			}
			else
			{
				Matrix3D F = H;
				for (Index a = 0; a < 3; a++) { F(a, a) += 1.; }
				F *= 1. / theta; //the elastic part, its energy per volume of the stress-free state, theta^3 per reference volume
				energy += weights[g] * theta * theta * theta * MaterialSolid::StrainEnergyDensity(dilatation ? isochoricMaterial : material, F);
				referenceVolume += weights[g];
				volume += weights[g] * F.GetDeterminant();
			}
		}
		if (dilatation && referenceVolume != 0.)
		{
			const Real thetaMean = volume / referenceVolume;
			energy += 0.5 * material.bulkModulus * (thetaMean - 1.) * (thetaMean - 1.) * referenceVolume;
		}
		return energy;
	}

	//! the deformation gradient at natural coordinates p, of the reference positions X and the nodal displacements u
	inline Matrix3D DeformationGradient(Index nNodes, const Vector3D& p, const ElementVector& X, const ElementVector& u)
	{
		Real N[10], grad[10][3];
		ReferenceGradients(nNodes, p, X, N, grad);
		Matrix3D F(EXUmath::unitMatrix3D);
		for (Index i = 0; i < nNodes; i++)
		{
			for (Index a = 0; a < 3; a++) { for (Index b = 0; b < 3; b++) { F(a, b) += u[3 * i + a] * grad[i][b]; } }
		}
		return F;
	}

	//! 6 values (Voigt) at natural coordinates p from their values at the nPoints integration points, the values of point
	//! g at values[g * stride]: the value of the one point, else the linear field fitted to the points by least squares,
	//! which passes through the 4 points of TET10; so that the nodes see the field of the points, not their mean (#3596)
	inline void PointFieldAt(const Real* values, Index stride, Index nPoints, const Vector3D& p, Real* result)
	{
		if (nPoints == 1)
		{
			for (Index I = 0; I < 6; I++) { result[I] = values[I]; }
			return;
		}
		const Rule rule = IntegrationRule(nPoints);
		Real A[4][4] = {}, b[4][6] = {}; //the normal equations of v = c0 + c1 p0 + c2 p1 + c3 p2
		for (Index g = 0; g < nPoints; g++)
		{
			const Real basis[4] = { 1., rule.points[g][0], rule.points[g][1], rule.points[g][2] };
			for (Index r = 0; r < 4; r++)
			{
				for (Index c = 0; c < 4; c++) { A[r][c] += basis[r] * basis[c]; }
				for (Index I = 0; I < 6; I++) { b[r][I] += basis[r] * values[g * stride + I]; }
			}
		}
		for (Index k = 0; k < 4; k++) //Gauss elimination; A is symmetric positive definite for points not in a plane
		{
			for (Index r = k + 1; r < 4; r++)
			{
				const Real f = A[r][k] / A[k][k];
				for (Index c = k; c < 4; c++) { A[r][c] -= f * A[k][c]; }
				for (Index I = 0; I < 6; I++) { b[r][I] -= f * b[k][I]; }
			}
		}
		Real coefficients[4][6];
		for (Index r = 3; r >= 0; r--)
		{
			for (Index I = 0; I < 6; I++)
			{
				Real value = b[r][I];
				for (Index c = r + 1; c < 4; c++) { value -= A[r][c] * coefficients[c][I]; }
				coefficients[r][I] = value / A[r][r];
			}
		}
		for (Index I = 0; I < 6; I++) { result[I] = coefficients[0][I] + coefficients[1][I] * p[0] + coefficients[2][I] * p[1] + coefficients[3][I] * p[2]; }
	}

	//! true for the output variables an element gives at its integration points (#3597)
	inline bool IsIntegrationPointVariable(OutputVariableType variableType)
	{
		return variableType == OutputVariableType::Position || variableType == OutputVariableType::Displacement ||
			variableType == OutputVariableType::StrainLocal || variableType == OutputVariableType::StressLocal ||
			variableType == OutputVariableType::Strain || variableType == OutputVariableType::Stress ||
			variableType == OutputVariableType::StrainPlasticLocal;
	}

	//! the plastic strain (Voigt, engineering shear) at natural coordinates p from the history of J2 at the points (#3596)
	inline void PlasticStrainAt(const Real* history, Index nPoints, const Vector3D& p, Real* plasticStrain)
	{
		PointFieldAt(history, historyJ2, nPoints, p, plasticStrain);
	}

	//! an output at the natural coordinates p, of the reference positions X and the nodal displacements u, as Voigt
	//! vector with engineering shear strains: StrainLocal and StressLocal (Green-Lagrange, second Piola-Kirchhoff),
	//! Strain and Stress (Euler-Almansi, Cauchy), StrainPlasticLocal the plasticStrain given (#3575). The strains are the
	//! total ones; the stresses are those of the elastic law without damping:
	//! - with the nodal temperatures (nullptr: none) of the elastic part;
	//! - with plasticStrain (nullptr: none) of MaterialSolidBasic of the strain minus the plastic strain (#3550);
	//! - with initialStress (nullptr: none) including the initial stress at p (#3597);
	//! - with userContext of MaterialSolidUser at the strain rate 0 (#3688), with userHistory as its history h0 and h
	//!   (nullptr: zeros, #3690)
	inline Vector6D StrainOrStress(OutputVariableType variableType, const CMaterial& material, Index nNodes, bool linear,
		const ElementVector& X, const ElementVector& u, const Vector3D& p, const Real* temperatures, const Real* plasticStrain = nullptr,
		const Real* initialStress = nullptr, const MaterialSolid::UserLawContext* userContext = nullptr, const Real* userHistory = nullptr)
	{
		const bool userLaw = material.solidLaw == MaterialSolidLaw::User;
		if (userLaw) { CheckUserLaw(material, userContext); }
		const Matrix3D F = DeformationGradient(nNodes, p, X, u);
		Matrix3D H = F;
		for (Index a = 0; a < 3; a++) { H(a, a) -= 1.; }
		Real theta = 1.; //the thermal stretch at p
		if (temperatures != nullptr)
		{
			Real N[10], dN[10][3];
			ShapeFunctions(nNodes, p, N, dN);
			Real temperature = 0.;
			for (Index i = 0; i < nNodes; i++) { temperature += N[i] * temperatures[i]; }
			theta = ThermalStretch(material, temperature);
		}
		Matrix3D S, E;
		if (plasticStrain) //J2 plasticity: MaterialSolidBasic, no temperature (CheckPlasticity)
		{
			E = 0.5 * (linear ? (H + H.GetTransposed()) : (F.GetTransposed() * F - EXUmath::unitMatrix3D));
			Matrix6D D0;
			MaterialSolid::LinearElasticity(material, D0);
			Vector6D elasticStrain = StrainToVoigt(E);
			for (Index I = 0; I < 6; I++) { elasticStrain[I] -= plasticStrain[I]; }
			S = FromVoigt(D0 * elasticStrain);
		}
		else if (userLaw) //the stress at the strain rate 0 (#3688)
		{
			E = linear ? 0.5 * (H + H.GetTransposed()) : 0.5 * (F.GetTransposed() * F - EXUmath::unitMatrix3D);
			Real N[10], dN[10][3];
			ShapeFunctions(nNodes, p, N, dN);
			Vector3D Xp(0.);
			for (Index i = 0; i < nNodes; i++) { for (Index a = 0; a < 3; a++) { Xp[a] += N[i] * X[3 * i + a]; } }
			Vector6D SVoigt;
			Matrix6D unused, unused_t;
			Real pointValues[MaterialSolid::userLawPointValuesSize]; //the velocity 0, as the strain rate
			UserLawPointValues(material, nNodes, N, Xp, u, nullptr, temperatures, pointValues);
			UserLawStress(material, *userContext, Xp, pointValues, userHistory, userHistory, nullptr, linear ? LinearStrain(H, theta) : StrainToVoigt(E),
				Vector6D(0.), linear ? 1. : theta, SVoigt, unused, unused_t, false);
			S = FromVoigt(SVoigt);
		}
		else if (linear)
		{
			E = 0.5 * (H + H.GetTransposed());
			Matrix6D D0;
			MaterialSolid::LinearElasticity(material, D0);
			S = FromVoigt(D0 * LinearStrain(H, theta));
		}
		else
		{
			E = 0.5 * (F.GetTransposed() * F);
			for (Index a = 0; a < 3; a++) { E(a, a) -= 0.5; }
			Matrix6D unused;
			Vector6D SVoigt;
			ThermoelasticStress(material, F, theta, SVoigt, unused, false);
			S = FromVoigt(SVoigt);
		}
		if (initialStress) { S += FromVoigt(Vector6D({ initialStress[0], initialStress[1], initialStress[2], initialStress[3], initialStress[4], initialStress[5] })); }
		Vector6D result;
		if (variableType == OutputVariableType::StrainPlasticLocal) //zero without plasticity (#3575)
		{
			for (Index I = 0; I < 6; I++) { result[I] = plasticStrain ? plasticStrain[I] : 0.; }
		}
		else if (variableType == OutputVariableType::StrainLocal) { result = StrainToVoigt(E); }
		else if (variableType == OutputVariableType::StressLocal) { MaterialSolid::ToVoigt(S, result); }
		else if (variableType == OutputVariableType::Strain) //Euler-Almansi
		{
			const Matrix3D Finv = F.GetInverse();
			Matrix3D e = Finv.GetTransposed() * Finv;
			e *= -0.5;
			for (Index a = 0; a < 3; a++) { e(a, a) += 0.5; }
			result = StrainToVoigt(e);
		}
		else //Cauchy
		{
			Matrix3D sigma = F * S * F.GetTransposed();
			sigma *= 1. / F.GetDeterminant();
			MaterialSolid::ToVoigt(sigma, result);
		}
		return result;
	}

	//! the strain or stress output of StrainOrStress at natural coordinates p of an element with the history of its nPoints
	//! integration points (nullptr: none, or no plasticity) and the initial stress of the points (nullptr: none); the
	//! plastic strain and the initial stress at p from the field of the points; with plastic history, the stresses are the
	//! field of the stresses of the points: at a node, the strain from the displacements minus the fitted plastic strain is
	//! no elastic strain of the material, and its stress exceeds the yield stress there (#3598)
	inline Vector6D StrainOrStressAt(OutputVariableType variableType, const CMaterial& material, Index nNodes, Index nPoints,
		bool linear, const ElementVector& X, const ElementVector& u, const Vector3D& p, const Real* temperatures,
		const Real* history, const Real* initialStress, const MaterialSolid::UserLawContext* userContext = nullptr)
	{
		Vector6D result;
		const bool userLaw = material.solidLaw == MaterialSolidLaw::User; //its history is no plastic strain (#3690)
		const Index nHistory = MaterialNumberOfHistoryVariables(material);
		if (history && nHistory && (variableType == OutputVariableType::StressLocal || variableType == OutputVariableType::Stress))
		{
			const Rule rule = IntegrationRule(nPoints);
			Real values[maxPoints * 6];
			for (Index g = 0; g < nPoints; g++)
			{
				const Vector6D v = StrainOrStress(variableType, material, nNodes, linear, X, u, rule.points[g], temperatures,
					userLaw ? nullptr : &history[g * nHistory], initialStress ? &initialStress[g * 6] : nullptr, userContext,
					userLaw ? &history[g * nHistory] : nullptr);
				for (Index I = 0; I < 6; I++) { values[g * 6 + I] = v[I]; }
			}
			PointFieldAt(values, 6, nPoints, p, result.GetDataPointer());
			return result;
		}
		Real plasticStrain[6], S0[6];
		const bool plastic = history && !userLaw;
		if (plastic) { PlasticStrainAt(history, nPoints, p, plasticStrain); }
		if (initialStress) { PointFieldAt(initialStress, 6, nPoints, p, S0); }
		return StrainOrStress(variableType, material, nNodes, linear, X, u, p, temperatures, plastic ? plasticStrain : nullptr,
			initialStress ? S0 : nullptr, userContext);
	}

	//! the output variable of an element at its integration points into the rows firstRow, firstRow + 1, ... of value:
	//! Position and Displacement 3 columns, the strains and stresses 6 (Voigt), from the history and the initial stress of
	//! the points themselves (#3597)
	inline void IntegrationPointValues(OutputVariableType variableType, const CMaterial& material, Index nNodes, Index nPoints, bool linear,
		const ElementVector& X, const ElementVector& u, const Real* temperatures, const Real* history, const Real* initialStress,
		Index firstRow, Matrix& value, const MaterialSolid::UserLawContext* userContext = nullptr)
	{
		const Rule rule = IntegrationRule(nPoints);
		const bool plastic = history && MaterialIsGroupActive(material, MaterialGroup::Plasticity);
		const bool userHistory = history && material.solidLaw == MaterialSolidLaw::User; //(#3690)
		const Index nHistory = MaterialNumberOfHistoryVariables(material);
		for (Index g = 0; g < nPoints; g++)
		{
			const Vector3D& p = rule.points[g];
			if (variableType == OutputVariableType::Position || variableType == OutputVariableType::Displacement)
			{
				Real N[10], dN[10][3];
				ShapeFunctions(nNodes, p, N, dN);
				for (Index a = 0; a < 3; a++)
				{
					Real x = 0.;
					for (Index i = 0; i < nNodes; i++) { x += N[i] * (u[3 * i + a] + (variableType == OutputVariableType::Position ? X[3 * i + a] : 0.)); }
					value(firstRow + g, a) = x;
				}
			}
			else
			{
				const Vector6D v = StrainOrStress(variableType, material, nNodes, linear, X, u, p, temperatures,
					plastic ? &history[g * nHistory] : nullptr, initialStress ? &initialStress[g * 6] : nullptr, userContext,
					userHistory ? &history[g * nHistory] : nullptr);
				for (Index I = 0; I < 6; I++) { value(firstRow + g, I) = v[I]; }
			}
		}
	}

	//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//HEAT EQUATION (#3916)

	//! the conduction matrix of an element, K_ij = int k grad N_i . grad N_j dV with the rule of the forces (exact for
	//! TET4 and TET10 with straight edges), nNodes x nNodes row by row, with the reference data of ReferenceData
	inline void ConductionMatrix(Index nNodes, Index nPoints, const Real* gradients, const Real* weights, Real conductivity,
		Real* conduction)
	{
		for (Index k = 0; k < nNodes * nNodes; k++) { conduction[k] = 0.; }
		for (Index g = 0; g < nPoints; g++)
		{
			const Real* grad = &gradients[g * nNodes * 3];
			const Real w = weights[g] * conductivity;
			for (Index i = 0; i < nNodes; i++)
			{
				for (Index j = 0; j < nNodes; j++)
				{
					conduction[i * nNodes + j] += w * (grad[3 * i] * grad[3 * j] + grad[3 * i + 1] * grad[3 * j + 1] + grad[3 * i + 2] * grad[3 * j + 2]);
				}
			}
		}
	}

	//! the volume of the element lumped to its nodes as its mass is (HRZ: the diagonal of the consistent matrix scaled to
	//! the volume), so that a uniform field has the same share at every point of the element; of the reference positions X
	inline void LumpedVolumes(Index nNodes, const ElementVector& X, Real* volumes)
	{
		Real gradients[maxNodes * 3], weights[1], nodalVolume[maxNodes * maxNodes], integrals[maxNodes];
		Real volume;
		ReferenceData(nNodes, X, 1, 1., true, gradients, weights, nodalVolume, integrals, volume);
		for (Index i = 0; i < nNodes; i++) { volumes[i] = nodalVolume[i * nNodes + i]; }
	}

	//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//SURFACE PRESSURE (#3559)

	static constexpr Index maxFaceNodes = 6;	//!< a face of TET10
	static constexpr Index maxFaceCoordinates = 18;	//!< 3 per face node

	//! the element nodes of a local face 0..3, the faces of Abaqus C3D4/C3D10 (S1..S4): face 0 the corners 0, 1, 2, face 1
	//! 0, 1, 3, face 2 1, 2, 3, face 3 0, 2, 3; the corners ordered so that (x1-x0) x (x2-x0) points out of a positively
	//! oriented element, then (TET10) the mid nodes of the face edges 0-1, 1-2, 2-0; returns the number of face nodes
	inline Index FaceNodes(Index nNodes, Index face, Index* faceNodes)
	{
		static const Index corners[4][3] = { {0, 2, 1}, {0, 1, 3}, {1, 2, 3}, {0, 3, 2} };
		static const Index edges[6][2] = { {0, 1}, {1, 2}, {2, 0}, {0, 3}, {1, 3}, {2, 3} };
		for (Index k = 0; k < 3; k++) { faceNodes[k] = corners[face][k]; }
		if (nNodes == 4) { return 3; }
		for (Index k = 0; k < 3; k++)
		{
			const Index a = faceNodes[k], b = faceNodes[(k + 1) % 3];
			for (Index e = 0; e < 6; e++)
			{
				if ((edges[e][0] == a && edges[e][1] == b) || (edges[e][0] == b && edges[e][1] == a)) { faceNodes[3 + k] = 4 + e; }
			}
		}
		return 6;
	}

	//! the shape functions of a triangle of 3 or 6 nodes and their derivatives by (xi, eta), the corners at (0,0), (1,0),
	//! (0,1), the mid nodes of the edges 0-1, 1-2, 2-0
	inline void FaceShapeFunctions(Index nf, Real xi, Real eta, Real* N, Real* dNxi, Real* dNeta)
	{
		const Real L[3] = { 1. - xi - eta, xi, eta };
		const Real dLxi[3] = { -1., 1., 0. };
		const Real dLeta[3] = { -1., 0., 1. };
		if (nf == 3)
		{
			for (Index k = 0; k < 3; k++) { N[k] = L[k]; dNxi[k] = dLxi[k]; dNeta[k] = dLeta[k]; }
			return;
		}
		for (Index k = 0; k < 3; k++)
		{
			N[k] = L[k] * (2. * L[k] - 1.);
			dNxi[k] = (4. * L[k] - 1.) * dLxi[k];
			dNeta[k] = (4. * L[k] - 1.) * dLeta[k];
			const Index l = (k + 1) % 3;
			N[3 + k] = 4. * L[k] * L[l];
			dNxi[3 + k] = 4. * (dLxi[k] * L[l] + L[k] * dLxi[l]);
			dNeta[3 + k] = 4. * (dLeta[k] * L[l] + L[k] * dLeta[l]);
		}
	}

	//! the 6 points of degree 4 of a triangle (Dunavant): the natural coordinates and the weights, summing to 1/2
	static const Real facePointsA1 = 0.445948490915965, faceWeight1 = 0.5 * 0.223381589678011;
	static const Real facePointsA2 = 0.091576213509771, faceWeight2 = 0.5 * 0.109951743655322;
	static const Real facePoints6[6][3] = { {facePointsA1, facePointsA1, faceWeight1}, {1. - 2. * facePointsA1, facePointsA1, faceWeight1},
		{facePointsA1, 1. - 2. * facePointsA1, faceWeight1}, {facePointsA2, facePointsA2, faceWeight2},
		{1. - 2. * facePointsA2, facePointsA2, faceWeight2}, {facePointsA2, 1. - 2. * facePointsA2, faceWeight2} };

	//! the matrix int N_i N_j dA of a face of nf = 3 or 6 nodes at the positions x (3 per face node), nf x nf row by row,
	//! with the 6 points of degree 4, exact for flat faces; for the convection on the faces (#3916)
	inline void FaceMassMatrix(Index nf, const Real* x, Real* matrix)
	{
		for (Index k = 0; k < nf * nf; k++) { matrix[k] = 0.; }
		for (Index g = 0; g < 6; g++)
		{
			Real N[maxFaceNodes], dNxi[maxFaceNodes], dNeta[maxFaceNodes];
			FaceShapeFunctions(nf, facePoints6[g][0], facePoints6[g][1], N, dNxi, dNeta);
			Vector3D xXi(0.), xEta(0.);
			for (Index j = 0; j < nf; j++)
			{
				for (Index a = 0; a < 3; a++) { xXi[a] += dNxi[j] * x[3 * j + a]; xEta[a] += dNeta[j] * x[3 * j + a]; }
			}
			const Real w = facePoints6[g][2] * xXi.CrossProduct(xEta).GetL2Norm();
			for (Index i = 0; i < nf; i++) { for (Index j = 0; j < nf; j++) { matrix[i * nf + j] += w * N[i] * N[j]; } }
		}
	}

	//! the nodal forces of a pressure p on a face of nf = 3 or 6 nodes at the positions x (3 per face node),
	//! f_i = -p int N_i (x_xi x x_eta) dxi deta, a positive pressure pushing into the body (the face oriented outward);
	//! exact for the flat 3-node face (1 point) and the 6-node face (6 points, degree 4); with stiffness != nullptr also
	//! df_i/dx_j, 3nf x 3nf row by row, from d(a x b) = -[b]x da + [a]x db
	inline void FacePressureForces(Index nf, const Real* x, Real p, Real* f, Real* stiffness)
	{
		static const Real points1[1][3] = { {1. / 3., 1. / 3., 0.5} };
		const Index nPoints = (nf == 3) ? 1 : 6;
		const Real(*points)[3] = (nf == 3) ? points1 : facePoints6;
		const Index n = 3 * nf;
		for (Index k = 0; k < n; k++) { f[k] = 0.; }
		if (stiffness) { for (Index k = 0; k < n * n; k++) { stiffness[k] = 0.; } }
		for (Index g = 0; g < nPoints; g++)
		{
			Real N[maxFaceNodes], dNxi[maxFaceNodes], dNeta[maxFaceNodes];
			FaceShapeFunctions(nf, points[g][0], points[g][1], N, dNxi, dNeta);
			Vector3D xXi(0.), xEta(0.);
			for (Index j = 0; j < nf; j++)
			{
				for (Index a = 0; a < 3; a++) { xXi[a] += dNxi[j] * x[3 * j + a]; xEta[a] += dNeta[j] * x[3 * j + a]; }
			}
			const Vector3D normal = xXi.CrossProduct(xEta); //|normal| dxi deta = dA
			const Real w = -p * points[g][2];
			for (Index i = 0; i < nf; i++)
			{
				for (Index a = 0; a < 3; a++) { f[3 * i + a] += w * N[i] * normal[a]; }
			}
			if (!stiffness) { continue; }
			Matrix3D skewXi, skewEta; //[v]x w = v x w
			skewXi.SetSkewMatrix(xXi);
			skewEta.SetSkewMatrix(xEta);
			for (Index i = 0; i < nf; i++)
			{
				for (Index j = 0; j < nf; j++)
				{
					const Real cEta = w * N[i] * dNeta[j]; //[x_xi]x dx_j N_j,eta
					const Real cXi = -w * N[i] * dNxi[j]; //-[x_eta]x dx_j N_j,xi
					for (Index a = 0; a < 3; a++)
					{
						for (Index b = 0; b < 3; b++)
						{
							stiffness[(3 * i + a) * n + 3 * j + b] += cEta * skewXi(a, b) + cXi * skewEta(a, b);
						}
					}
				}
			}
		}
	}

	//! the generalized forces of a distributed load (#3600), ADDED to Q (3 per node): Q_i = sum_g w_g N_i b(x_g, X_g, v_g,
	//! density) at the points of the mass rule, exact for a field linear in the position; field(x, X, v, density, b, b_x,
	//! b_v) evaluates b and, if b_x and b_v are not nullptr, its derivatives; with jacobianX and jacobianV (sized and set
	//! to zero by the caller), ADDS dQ/dq = sum_g w_g N_i N_j b_x and dQ/dq_t alike
	template<class TField>
	inline void AddDistributedLoad(Index nNodes, const ElementVector& X, const ElementVector& u, const ElementVector& v, Real density,
		const TField& field, Real* Q, ElementMatrix* jacobianX, ElementMatrix* jacobianV)
	{
		static const Rule rule4 = IntegrationRule(4), rule14 = IntegrationRule(14); //thread-safe initialization
		const Rule& rule = nNodes == 4 ? rule4 : rule14;
		const bool jacobian = jacobianX != nullptr;
		for (size_t g = 0; g < rule.points.size(); g++)
		{
			Real N[10];
			Real grad[10][3];
			const Real w = rule.weights[g] * ReferenceGradients(nNodes, rule.points[g], X, N, grad);
			Vector3D Xg(0.), xg(0.), vg(0.);
			for (Index i = 0; i < nNodes; i++)
			{
				for (Index a = 0; a < 3; a++)
				{
					Xg[a] += N[i] * X[3 * i + a];
					xg[a] += N[i] * (X[3 * i + a] + u[3 * i + a]);
					vg[a] += N[i] * v[3 * i + a];
				}
			}
			Vector3D b;
			Matrix3D b_x, b_v;
			field(xg, Xg, vg, density, b, jacobian ? &b_x : nullptr, jacobian ? &b_v : nullptr);
			for (Index i = 0; i < nNodes; i++)
			{
				for (Index a = 0; a < 3; a++) { Q[3 * i + a] += w * N[i] * b[a]; }
			}
			if (!jacobian) { continue; }
			for (Index i = 0; i < nNodes; i++)
			{
				for (Index j = 0; j < nNodes; j++)
				{
					const Real wNN = w * N[i] * N[j];
					for (Index a = 0; a < 3; a++)
					{
						for (Index c = 0; c < 3; c++)
						{
							(*jacobianX)(3 * i + a, 3 * j + c) += wNN * b_x(a, c);
							if (jacobianV) { (*jacobianV)(3 * i + a, 3 * j + c) += wNN * b_v(a, c); }
						}
					}
				}
			}
		}
	}

	//! subtracts the forces of a pressure p on the local face of an element of nNodes nodes, at the nodal positions x
	//! (3 per node), from lhs (3 per node); with jacobian != nullptr, adds factor times the derivative of -f by x, the
	//! follower stiffness, analytic or, with numerical, by central differences of the face forces (#3559, #3599)
	template<class TMatrix>
	inline void AddFacePressure(Index nNodes, Index face, Real p, const Real* x, Real* lhs, TMatrix* jacobian, Real factor,
		bool numerical = false)
	{
		Index faceNodes[maxFaceNodes];
		Real xFace[maxFaceCoordinates], fFace[maxFaceCoordinates], kFace[maxFaceCoordinates * maxFaceCoordinates];
		const Index nf = FaceNodes(nNodes, face, faceNodes);
		const Index nfc = 3 * nf;
		for (Index i = 0; i < nf; i++) { for (Index a = 0; a < 3; a++) { xFace[3 * i + a] = x[3 * faceNodes[i] + a]; } }
		FacePressureForces(nf, xFace, p, fFace, (jacobian && !numerical) ? kFace : nullptr);
		for (Index i = 0; i < nf; i++) { for (Index a = 0; a < 3; a++) { lhs[3 * faceNodes[i] + a] -= fFace[3 * i + a]; } }
		if (!jacobian) { return; }
		if (numerical) //the derivative of the face forces by the coordinates of the face nodes, a check of the analytic one
		{
			Real fPlus[maxFaceCoordinates], fMinus[maxFaceCoordinates];
			for (Index c = 0; c < nfc; c++)
			{
				const Real xc = xFace[c];
				const Real h = 1e-6 * EXUstd::Maximum(1., fabs(xc));
				xFace[c] = xc + h; FacePressureForces(nf, xFace, p, fPlus, nullptr);
				xFace[c] = xc - h; FacePressureForces(nf, xFace, p, fMinus, nullptr);
				xFace[c] = xc;
				for (Index r = 0; r < nfc; r++) { kFace[r * nfc + c] = (fPlus[r] - fMinus[r]) / (2. * h); }
			}
		}
		for (Index i = 0; i < nf; i++)
		{
			for (Index j = 0; j < nf; j++)
			{
				for (Index a = 0; a < 3; a++)
				{
					for (Index b = 0; b < 3; b++)
					{
						(*jacobian)(3 * faceNodes[i] + a, 3 * faceNodes[j] + b) -= factor * kFace[(3 * i + a) * nfc + 3 * j + b];
					}
				}
			}
		}
	}
}

#endif
