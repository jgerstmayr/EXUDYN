/** ***********************************************************************************************
* @class        CMaterial
* @brief        The computational material: one class for all material types (#3522, docs/dev/internals/materials.md
*               M12). It holds the density and, per group, the law type and the parameters of the laws of that group;
*               MainMaterial converts the dictionary of a material type into it. A change counter is incremented by
*               every change, so that an object that precomputes from the material can see that it changed (M5).
*
* @author       Gerstmayr Johannes (Original implementation / Maintainer / Prompting)
* @AI-use       Modified by Anthropic Claude Code
* @date         2018-05-17 (created as an empty stub); 2026-11-16 (the material category)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
* @note         Bug reports, support and further information:
*               - email: johannes.gerstmayr@uibk.ac.at
*               - weblink: https://github.com/jgerstmayr/EXUDYN
*
************************************************************************************************ */
#ifndef CMATERIAL__H
#define CMATERIAL__H

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h" //Real, Index
#include <vector>
#include <memory>

//! the law of the group solid; the material type chooses it; User: the stressUserFunction of MaterialSolidUser (#3688)
enum class MaterialSolidLaw { None = 0, Basic = 1, NeoHooke = 2, MooneyRivlin = 3, User = 4 };
//! the law of the group damping
enum class MaterialDampingLaw { None = 0, Rayleigh = 1 };
//! the law of the group thermalExpansion
enum class MaterialThermalExpansionLaw { None = 0, Isotropic = 1 };
//! the law of the group plasticity (#3545)
enum class MaterialPlasticityLaw { None = 0, J2 = 1 };
//! the law of the group viscoelasticity (#3551)
enum class MaterialViscoelasticityLaw { None = 0, Maxwell = 1 };
//! the law of the group thermalConduction (#3916)
enum class MaterialThermalConductionLaw { None = 0, Isotropic = 1 };
//! the law of the group thermalCapacity (#3916)
enum class MaterialThermalCapacityLaw { None = 0, Constant = 1 };
//! the groups of a material, for MaterialIsGroupActive
enum class MaterialGroup { Solid = 0, Damping = 1, ThermalExpansion = 2, Plasticity = 3, Viscoelasticity = 4, ThermalConduction = 5,
	ThermalCapacity = 6 };

//! the user function of MaterialSolidUser, in CMaterialUser.h, which needs pybind11 (#3688)
class MaterialUserLaw;

class CMaterial
{
public:
	Real density = 0.;                                 //!< density [SI:kg/m^3], of every material

	MaterialSolidLaw solidLaw = MaterialSolidLaw::None; //!< the solid law, given by the material type
	Real youngsModulus = 0.;                           //!< Young's modulus [SI:N/m^2] of Basic and NeoHooke
	Real poissonsRatio = 0.;                           //!< Poisson's ratio of Basic and NeoHooke
	Real c10 = 0.;                                     //!< first Mooney-Rivlin constant [SI:N/m^2]
	Real c01 = 0.;                                     //!< second Mooney-Rivlin constant [SI:N/m^2]
	Real bulkModulus = 0.;                             //!< bulk modulus [SI:N/m^2] of Mooney-Rivlin
	std::vector<Real> userParameters;                  //!< the parameters of the user law (#3688)
	std::shared_ptr<MaterialUserLaw> userLaw;          //!< the user function of the law User; shared, so that a copy of the material does not copy Python objects
	bool hasStressUserFunction = false;                //!< true if userLaw holds a stressUserFunction
	bool hasPostNewtonUserFunction = false;            //!< true if userLaw holds a postNewtonUserFunction (#3691)
	Index userHistorySize = 0;                         //!< the number of history variables per point of the user law (#3690)

	MaterialDampingLaw dampingLaw = MaterialDampingLaw::Rayleigh; //!< the damping law
	Real dampingAlpha = 0.;                            //!< Rayleigh damping, mass-proportional [SI:1/s]
	Real dampingBeta = 0.;                             //!< Rayleigh damping, stiffness-proportional [SI:s]

	MaterialThermalExpansionLaw thermalExpansionLaw = MaterialThermalExpansionLaw::Isotropic; //!< the thermal expansion law
	Real thermalExpansionCoefficient = 0.;             //!< linear coefficient of thermal expansion [SI:1/K]
	Real referenceTemperature = 0.;                    //!< the temperature without thermal strain [SI:K]

	MaterialPlasticityLaw plasticityLaw = MaterialPlasticityLaw::J2; //!< the plasticity law (#3545)
	Real yieldStress = 0.;                             //!< initial yield stress [SI:N/m^2]; 0: elastic
	Real hardeningModulus = 0.;                        //!< linear isotropic hardening modulus [SI:N/m^2]

	MaterialViscoelasticityLaw viscoelasticityLaw = MaterialViscoelasticityLaw::Maxwell; //!< the viscoelasticity law (#3551)
	std::vector<Real> maxwellShearModuli;              //!< the shear moduli of the Maxwell branches [SI:N/m^2]; empty: elastic
	std::vector<Real> maxwellRelaxationTimes;          //!< the relaxation times of the Maxwell branches [SI:s]

	MaterialThermalConductionLaw thermalConductionLaw = MaterialThermalConductionLaw::Isotropic; //!< the heat conduction law (#3916)
	Real thermalConductivity = 0.;                     //!< isotropic thermal conductivity [SI:W/(m K)]

	MaterialThermalCapacityLaw thermalCapacityLaw = MaterialThermalCapacityLaw::Constant; //!< the heat capacity law (#3916)
	Real specificHeat = 0.;                            //!< specific heat capacity [SI:J/(kg K)]

	Index changeCounter = 0;                           //!< incremented by every change of the material (M5)

	virtual ~CMaterial() {}
	//! an exact clone of *this, as the other items have
	virtual CMaterial* GetClone() const { return new CMaterial(*this); }

	friend std::ostream& operator<<(std::ostream& os, const CMaterial& material)
	{
		os << "CMaterial(density=" << material.density << ", solidLaw=" << (int)material.solidLaw
			<< ", youngsModulus=" << material.youngsModulus << ", poissonsRatio=" << material.poissonsRatio
			<< ", changeCounter=" << material.changeCounter << ")";
		return os;
	}
};

//! true if a group of the material is considered by its users: the rule each law declares, its defining parameters
//! non-zero (M8): the solid law Basic or NeoHooke if youngsModulus != 0, MooneyRivlin if c10 or c01 != 0, User if it has
//! a stressUserFunction; Rayleigh damping if alpha or beta != 0; thermal expansion if its coefficient != 0; J2
//! plasticity if yieldStress != 0; Maxwell viscoelasticity if a branch has a shear modulus != 0; thermal conduction if
//! its conductivity != 0; thermal capacity if its specific heat != 0
inline bool MaterialIsGroupActive(const CMaterial& material, MaterialGroup group)
{
	switch (group)
	{
	case MaterialGroup::Solid:
		switch (material.solidLaw)
		{
		case MaterialSolidLaw::Basic:
		case MaterialSolidLaw::NeoHooke: return material.youngsModulus != 0.;
		case MaterialSolidLaw::MooneyRivlin: return material.c10 != 0. || material.c01 != 0.;
		case MaterialSolidLaw::User: return material.hasStressUserFunction;
		default: return false;
		}
	case MaterialGroup::Damping:
		return material.dampingLaw == MaterialDampingLaw::Rayleigh && (material.dampingAlpha != 0. || material.dampingBeta != 0.);
	case MaterialGroup::ThermalExpansion:
		return material.thermalExpansionLaw == MaterialThermalExpansionLaw::Isotropic && material.thermalExpansionCoefficient != 0.;
	case MaterialGroup::Plasticity:
		return material.plasticityLaw == MaterialPlasticityLaw::J2 && material.yieldStress != 0.;
	case MaterialGroup::Viscoelasticity:
		if (material.viscoelasticityLaw != MaterialViscoelasticityLaw::Maxwell) { return false; }
		for (Real G : material.maxwellShearModuli) { if (G != 0.) { return true; } }
		return false;
	case MaterialGroup::ThermalConduction:
		return material.thermalConductionLaw == MaterialThermalConductionLaw::Isotropic && material.thermalConductivity != 0.;
	case MaterialGroup::ThermalCapacity:
		return material.thermalCapacityLaw == MaterialThermalCapacityLaw::Constant && material.specificHeat != 0.;
	default: return false;
	}
}

//! the history per integration point: J2 plasticity (the plastic strain in Voigt form and the equivalent plastic
//! strain), a branch of the Maxwell law (its viscous strain in Voigt form), the most branches, and the largest history
//! of a point - the bound of the buffers of the elements and of numberOfHistoryVariables of the user law (#3709)
static constexpr Index materialHistoryJ2 = 7;
static constexpr Index materialHistoryMaxwellBranch = 6;
static constexpr Index materialMaxMaxwellBranches = 8;
static constexpr Index materialMaxHistory = materialHistoryMaxwellBranch * materialMaxMaxwellBranches;

//! the number of history variables per integration point of the material: of J2 plasticity, of the Maxwell branches,
//! numberOfHistoryVariables of the user law, 0 without history; plasticity, Maxwell and the user law exclude each other
inline Index MaterialNumberOfHistoryVariables(const CMaterial& material)
{
	Index n = MaterialIsGroupActive(material, MaterialGroup::Plasticity) ? materialHistoryJ2 : 0;
	if (material.solidLaw == MaterialSolidLaw::User) { n += material.userHistorySize; }
	if (MaterialIsGroupActive(material, MaterialGroup::Viscoelasticity)) { n += materialHistoryMaxwellBranch * (Index)material.maxwellShearModuli.size(); }
	return n;
}

//! true if the material is linear in the linearized strain and its rate and has no state: no history (plasticity,
//! Maxwell branches) and no user law; with the linearized strain its stress is that of the linear elasticity of the
//! small-strain limit and of the Rayleigh damping, so that an element has a constant stiffness and damping (#3857)
inline bool MaterialIsLinearForLinearStrain(const CMaterial& material)
{
	return material.solidLaw != MaterialSolidLaw::User && MaterialNumberOfHistoryVariables(material) == 0;
}

#endif
