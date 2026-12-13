/** ***********************************************************************************************
* @brief        The solid laws of CMaterial (#3453, #3522): the second Piola-Kirchhoff stress S, the material tangent
*               D = dS/dE in Voigt form and the strain energy density, for a deformation gradient F, total
*               Lagrangian; St. Venant-Kirchhoff (MaterialSolidBasic), compressible Neo-Hooke and compressible
*               Mooney-Rivlin, the hyperelastic laws by the invariants of C = F^T F (docs/dev/internals/materials.md,
*               docs/dev/internals/solidTetrahedra.md section 3). Voigt order xx, yy, zz, yz, xz, xy; strains with the engineering
*               shear 2 E_yz, ...
*
* @author       Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use       Implemented by Anthropic Claude Code
* @date         2026-11-16 (created)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
* @note         Bug reports, support and further information:
*               - email: johannes.gerstmayr@uibk.ac.at
*               - weblink: https://github.com/jgerstmayr/EXUDYN
*
************************************************************************************************ */
#ifndef CMATERIALSOLID__H
#define CMATERIALSOLID__H

#include <cmath>
#include "Linalg/BasicLinalg.h"
#include "Utilities/MathFunctions.h" //EM::Pow, EM::Log (#2953)
#include "System/CMaterial.h"

class MainSystemBase;

namespace MaterialSolid
{
	//! what an element gives the stressUserFunction of MaterialSolidUser (#3688): the system, the time, the number of the
	//! object and the reference positions of its nodes, 3 per node
	struct UserLawContext
	{
		const MainSystemBase* system = nullptr;
		Real time = 0.;
		Index itemNumber = -1;
		const Real* referencePositions = nullptr;
		const Real* history = nullptr; //!< the history of the points of the element as stored now, h (#3690); nullptr: that of the start of the step
	};

	//! the values of the integration point that a recorded law reads by mbs.GetObjectOutputBody(itemNumber, type, X)
	//! (#3689): the temperature, the position, the displacement and the velocity, in this order (10 values)
	static const Index userLawPointValuesSize = 10;

	//! the stress S (Voigt) of the stressUserFunction of the material at the point X for the strain E and its rate E_t
	//! (Voigt, engineering shear); with D and D_t not nullptr its derivatives by E and by E_t: of a symbolic function by
	//! the derivative of its recording, of a Python function by central differences; pointValues (userLawPointValuesSize)
	//! are read by the recording; h0, h the history of the point at the start of the step and as stored now, h1 the
	//! updated history (nullptr: not needed), each material.userHistorySize values (#3690); in evaluateUserFunctions.cpp (#3688)
	void UserStress(const CMaterial& material, const UserLawContext& context, const Vector3D& X, const Real* pointValues,
		const Real* h0, const Real* h, Real* h1, const Vector6D& E, const Vector6D& E_t, Vector6D& S, Matrix6D* D, Matrix6D* D_t);

	//! what the postNewtonUserFunction of the points of an element gives (#3691): the largest error and the smallest
	//! recommended step size (-1: none)
	struct UserPostNewtonResult
	{
		Real error = 0.;
		Real recommendedStepSize = -1.;
	};

	//! the postNewtonUserFunction of the material at the point X after a converged Newton solve, of the same arguments as
	//! the stressUserFunction, h the history h1 of that solve: writes the new history hNew (material.userHistorySize
	//! values) and adds its error and recommended step size to result; in evaluateUserFunctions.cpp (#3691)
	void UserPostNewton(const CMaterial& material, const UserLawContext& context, const Vector3D& X, const Real* pointValues,
		const Real* h0, const Real* h, Real* hNew, const Vector6D& E, const Vector6D& E_t, UserPostNewtonResult& result);

	//! the index pairs of the Voigt components
	static const Index voigtI[6] = { 0, 1, 2, 1, 0, 0 };
	static const Index voigtJ[6] = { 0, 1, 2, 2, 2, 1 };

	//! the Lame constants of the small-strain limit of the solid law: lambda, mu
	inline void LameConstants(const CMaterial& material, Real& lambda, Real& mu)
	{
		if (material.solidLaw == MaterialSolidLaw::MooneyRivlin)
		{
			mu = 2. * (material.c10 + material.c01);
			lambda = material.bulkModulus - 2. / 3. * mu;
		}
		else
		{
			const Real E = material.youngsModulus;
			const Real nu = material.poissonsRatio;
			lambda = E * nu / ((1. + nu) * (1. - 2. * nu));
			mu = E / (2. * (1. + nu));
		}
	}

	//! the linear elasticity tensor of the small-strain limit, Voigt 6 x 6, engineering shear strains
	inline void LinearElasticity(const CMaterial& material, Matrix6D& D0)
	{
		Real lambda, mu;
		LameConstants(material, lambda, mu);
		D0.SetAll(0.);
		for (Index i = 0; i < 3; i++)
		{
			for (Index j = 0; j < 3; j++) { D0(i, j) = lambda; }
			D0(i, i) += 2. * mu;
			D0(i + 3, i + 3) = mu;
		}
	}

	//! a symmetric 3 x 3 tensor as its Voigt vector (stress-like: no factor 2)
	inline void ToVoigt(const Matrix3D& T, Vector6D& v)
	{
		for (Index I = 0; I < 6; I++) { v[I] = T(voigtI[I], voigtJ[I]); }
	}

	//! the Voigt tangent of the derivatives psi_a = d psi/d I_a and psi_ab of an energy psi(I1, I2, I3) of the
	//! invariants of C: S = 2 sum_a psi_a dI_a/dC, D = 4 d^2 psi/dC dC
	inline void InvariantLaw(const Matrix3D& C, Real psi1, Real psi2, Real psi3, const Real psi[3][3],
		Matrix3D& S, Matrix6D& D, bool computeTangent)
	{
		const Real I1 = C.Trace();
		const Real I3 = C.GetDeterminant();
		const Matrix3D Cinv = C.GetInverse();
		Matrix3D dI[3]; //dI_a/dC
		for (Index i = 0; i < 3; i++)
		{
			for (Index j = 0; j < 3; j++)
			{
				const Real delta = (i == j) ? 1. : 0.;
				dI[0](i, j) = delta;
				dI[1](i, j) = I1 * delta - C(i, j);
				dI[2](i, j) = I3 * Cinv(i, j);
			}
		}
		for (Index i = 0; i < 3; i++)
		{
			for (Index j = 0; j < 3; j++) { S(i, j) = 2. * (psi1 * dI[0](i, j) + psi2 * dI[1](i, j) + psi3 * dI[2](i, j)); }
		}
		if (!computeTangent) { return; }
		for (Index I = 0; I < 6; I++)
		{
			const Index a = voigtI[I], b = voigtJ[I];
			for (Index J = 0; J < 6; J++)
			{
				const Index c = voigtI[J], d = voigtJ[J];
				Real value = 0.;
				for (Index k = 0; k < 3; k++)
				{
					for (Index l = 0; l < 3; l++) { value += psi[k][l] * dI[k](a, b) * dI[l](c, d); }
				}
				//d^2 I2/dC dC = I x I - sym identity; d(I3 C^-1)/dC = I3 (C^-1 x C^-1 - sym product of C^-1)
				const Real deltaAB = (a == b) ? 1. : 0., deltaCD = (c == d) ? 1. : 0.;
				const Real symIdentity = 0.5 * (((a == c) && (b == d) ? 1. : 0.) + ((a == d) && (b == c) ? 1. : 0.));
				const Real symCinv = 0.5 * (Cinv(a, c) * Cinv(b, d) + Cinv(a, d) * Cinv(b, c));
				value += psi2 * (deltaAB * deltaCD - symIdentity) + psi3 * I3 * (Cinv(a, b) * Cinv(c, d) - symCinv);
				D(I, J) = 4. * value;
			}
		}
	}

	//! the second Piola-Kirchhoff stress S of the deformation gradient F and, if computeTangent, the material tangent
	//! D = dS/dE (Voigt, engineering shear strains); the solid law of the material
	inline void Stress(const CMaterial& material, const Matrix3D& F, Matrix3D& S, Matrix6D& D, bool computeTangent)
	{
		const Matrix3D C = F.GetTransposed() * F;
		Real lambda, mu;
		LameConstants(material, lambda, mu);
		switch (material.solidLaw)
		{
		case MaterialSolidLaw::Basic: //St. Venant-Kirchhoff: S = lambda tr(E) I + 2 mu E
		{
			Matrix3D E = C;
			for (Index i = 0; i < 3; i++) { E(i, i) -= 1.; }
			E *= 0.5;
			const Real trace = E.Trace();
			S = E;
			S *= 2. * mu;
			for (Index i = 0; i < 3; i++) { S(i, i) += lambda * trace; }
			if (computeTangent) { LinearElasticity(material, D); }
			break;
		}
		case MaterialSolidLaw::NeoHooke: //psi = mu/2 (I1 - 3) - mu ln J + lambda/2 (ln J)^2, ln J = ln(I3)/2
		{
			const Real I3 = C.GetDeterminant();
			CHECKandTHROW(I3 > 0., "MaterialSolid::Stress: the deformation gradient has a non-positive determinant (an inverted element)", ExudynModelError);
			const Real lnJ = 0.5 * EM::Log(I3);
			const Real psi3 = (-mu + lambda * lnJ) / (2. * I3);
			const Real psi33 = (mu + 0.5 * lambda - lambda * lnJ) / (2. * I3 * I3);
			const Real psi[3][3] = { {0., 0., 0.}, {0., 0., 0.}, {0., 0., psi33} };
			InvariantLaw(C, 0.5 * mu, 0., psi3, psi, S, D, computeTangent);
			break;
		}
		case MaterialSolidLaw::MooneyRivlin: //psi = c10 (I1 I3^-1/3 - 3) + c01 (I2 I3^-2/3 - 3) + K/2 (J - 1)^2
		{
			const Real I1 = C.Trace();
			const Real I2 = 0.5 * (I1 * I1 - (C * C).Trace());
			const Real I3 = C.GetDeterminant();
			CHECKandTHROW(I3 > 0., "MaterialSolid::Stress: the deformation gradient has a non-positive determinant (an inverted element)", ExudynModelError);
			const Real c10 = material.c10, c01 = material.c01, K = material.bulkModulus;
			const Real J = std::sqrt(I3);
			const Real psi1 = c10 * EM::Pow(I3, -1. / 3.);
			const Real psi2 = c01 * EM::Pow(I3, -2. / 3.);
			const Real psi3 = -c10 / 3. * I1 * EM::Pow(I3, -4. / 3.) - 2. / 3. * c01 * I2 * EM::Pow(I3, -5. / 3.)
				+ 0.5 * K * (J - 1.) / J;
			const Real psi13 = -c10 / 3. * EM::Pow(I3, -4. / 3.);
			const Real psi23 = -2. / 3. * c01 * EM::Pow(I3, -5. / 3.);
			const Real psi33 = 4. / 9. * c10 * I1 * EM::Pow(I3, -7. / 3.) + 10. / 9. * c01 * I2 * EM::Pow(I3, -8. / 3.)
				+ 0.25 * K / I3 - 0.25 * K * (J - 1.) / (I3 * J);
			const Real psi[3][3] = { {0., 0., psi13}, {0., 0., psi23}, {psi13, psi23, psi33} };
			InvariantLaw(C, psi1, psi2, psi3, psi, S, D, computeTangent);
			break;
		}
		default:
			CHECKandTHROWstring("MaterialSolid::Stress: the material has no solid law", ExudynModelError);
		}
	}

	//! the strain energy density psi of the deformation gradient F
	inline Real StrainEnergyDensity(const CMaterial& material, const Matrix3D& F)
	{
		const Matrix3D C = F.GetTransposed() * F;
		Real lambda, mu;
		LameConstants(material, lambda, mu);
		switch (material.solidLaw)
		{
		case MaterialSolidLaw::Basic:
		{
			Matrix3D E = C;
			for (Index i = 0; i < 3; i++) { E(i, i) -= 1.; }
			E *= 0.5;
			Real EE = 0.;
			for (Index i = 0; i < 3; i++) { for (Index j = 0; j < 3; j++) { EE += E(i, j) * E(i, j); } }
			return 0.5 * lambda * E.Trace() * E.Trace() + mu * EE;
		}
		case MaterialSolidLaw::NeoHooke:
		{
			const Real lnJ = 0.5 * EM::Log(C.GetDeterminant());
			return 0.5 * mu * (C.Trace() - 3.) - mu * lnJ + 0.5 * lambda * lnJ * lnJ;
		}
		case MaterialSolidLaw::MooneyRivlin:
		{
			const Real I1 = C.Trace();
			const Real I2 = 0.5 * (I1 * I1 - (C * C).Trace());
			const Real I3 = C.GetDeterminant();
			const Real J = std::sqrt(I3);
			return material.c10 * (I1 * EM::Pow(I3, -1. / 3.) - 3.) + material.c01 * (I2 * EM::Pow(I3, -2. / 3.) - 3.)
				+ 0.5 * material.bulkModulus * (J - 1.) * (J - 1.);
		}
		default:
			return 0.;
		}
	}
}

#endif
