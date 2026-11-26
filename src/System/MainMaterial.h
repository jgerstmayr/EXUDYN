/** ***********************************************************************************************
* @class        MainMaterial
* @brief        The material item of a MainSystem (#3522): its name, its material type and the dictionary interface,
*               converted to and from the one computational class CMaterial (docs/dev/internals/materials.md M9, M12).
* @details      The material types are named by their solid law: 'SolidBasic' (isotropic, St. Venant-Kirchhoff in a
*               nonlinear element, Hooke's law in a linear one), 'SolidNeoHooke' (compressible Neo-Hooke) and
*               'SolidMooneyRivlin', 'SolidUser' (a stressUserFunction, #3688); every type has the density and the groups
*               damping, thermalExpansion, plasticity and viscoelasticity, each a dictionary such as
*               {'lawType': 'DampingRayleigh', 'alpha': ..., 'beta': ...}. A key not given keeps its value, an unknown
*               key or an invalid value is refused with the material named.
*
* @author       Gerstmayr Johannes
* @date         2018-05-17 (created as an empty stub); 2026-11-16 (the material category)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
* @note         Bug reports, support and further information:
*               - email: johannes.gerstmayr@uibk.ac.at
*               - weblink: https://github.com/jgerstmayr/EXUDYN
*
************************************************************************************************ */
#ifndef MAINMATERIAL__H
#define MAINMATERIAL__H

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/CMaterial.h"
#include "System/CMaterialUser.h" //the stressUserFunction of SolidUser (#3688)
#include <algorithm>

#include <pybind11/pybind11.h>      //! include pybind for dictionary access
#include <pybind11/stl.h>           //! needed for stl-casts; otherwise py::cast with std::vector<Real> crashes!!!
namespace py = pybind11;            //! "py" used throughout in code

class MainMaterial
{
protected:
	STDstring name;
	STDstring materialType;  //!< 'SolidBasic', 'SolidNeoHooke', 'SolidMooneyRivlin' or 'SolidUser'
	CMaterial* cMaterial = nullptr; //!< the computational material, owned by CSystemData

public:
	virtual ~MainMaterial() {}

	//! the material types and their solid laws
	static const std::vector<STDstring>& MaterialTypes()
	{
		static const std::vector<STDstring> types = { "SolidBasic", "SolidNeoHooke", "SolidMooneyRivlin", "SolidUser" };
		return types;
	}
	//! the solid law of a material type; throws for an unknown type
	static MaterialSolidLaw SolidLaw(const STDstring& type)
	{
		if (type == "SolidBasic") { return MaterialSolidLaw::Basic; }
		if (type == "SolidNeoHooke") { return MaterialSolidLaw::NeoHooke; }
		if (type == "SolidMooneyRivlin") { return MaterialSolidLaw::MooneyRivlin; }
		if (type == "SolidUser") { return MaterialSolidLaw::User; }
		STDstring types;
		for (const STDstring& t : MaterialTypes()) { types += (types.size() ? ", " : "") + t; }
		CHECKandTHROWstring(("material: unknown materialType '" + type + "'; the material types: " + types).c_str(), ExudynValueError);
		return MaterialSolidLaw::None;
	}

	virtual STDstring GetName() const { return name; }
	virtual void SetName(const STDstring& nameInit) { name = nameInit; }
	const STDstring& GetMaterialType() const { return materialType; }
	CMaterial* GetCMaterial() const { return cMaterial; }
	//! set the computational material and the type; the defaults of the type, zero parameters
	void SetCMaterial(CMaterial* material, const STDstring& type)
	{
		cMaterial = material;
		materialType = type;
		cMaterial->solidLaw = SolidLaw(type);
	}

	//! the parameter names of the solid law of the type
	std::vector<STDstring> SolidParameterNames() const
	{
		if (materialType == "SolidMooneyRivlin") { return { "c10", "c01", "bulkModulus" }; }
		if (materialType == "SolidUser") { return { "stressUserFunction", "postNewtonUserFunction", "userParameters", "numberOfHistoryVariables" }; }
		return { "youngsModulus", "poissonsRatio" };
	}

	//! the dictionary of the material, as GetMaterial returns it
	py::dict GetDictionary() const
	{
		py::dict d;
		d["materialType"] = materialType;
		d["name"] = name;
		d["density"] = cMaterial->density;
		if (materialType == "SolidMooneyRivlin")
		{
			d["c10"] = cMaterial->c10;
			d["c01"] = cMaterial->c01;
			d["bulkModulus"] = cMaterial->bulkModulus;
		}
		else if (materialType == "SolidUser")
		{
			d["stressUserFunction"] = cMaterial->userLaw ? (py::object)cMaterial->userLaw->stressUserFunction : py::cast((Index)0);
			d["postNewtonUserFunction"] = cMaterial->userLaw ? (py::object)cMaterial->userLaw->postNewtonUserFunction : py::cast((Index)0);
			d["userParameters"] = py::cast(cMaterial->userParameters);
			d["numberOfHistoryVariables"] = cMaterial->userHistorySize;
		}
		else
		{
			d["youngsModulus"] = cMaterial->youngsModulus;
			d["poissonsRatio"] = cMaterial->poissonsRatio;
		}
		py::dict damping;
		damping["lawType"] = "DampingRayleigh";
		damping["alpha"] = cMaterial->dampingAlpha;
		damping["beta"] = cMaterial->dampingBeta;
		d["damping"] = damping;
		py::dict thermalExpansion;
		thermalExpansion["lawType"] = "ThermalExpansion";
		thermalExpansion["coefficient"] = cMaterial->thermalExpansionCoefficient;
		thermalExpansion["referenceTemperature"] = cMaterial->referenceTemperature;
		d["thermalExpansion"] = thermalExpansion;
		py::dict plasticity;
		plasticity["lawType"] = "PlasticityJ2";
		plasticity["yieldStress"] = cMaterial->yieldStress;
		plasticity["hardeningModulus"] = cMaterial->hardeningModulus;
		d["plasticity"] = plasticity;
		py::dict viscoelasticity;
		viscoelasticity["lawType"] = "ViscoelasticMaxwell";
		viscoelasticity["shearModuli"] = py::cast(cMaterial->maxwellShearModuli);
		viscoelasticity["relaxationTimes"] = py::cast(cMaterial->maxwellRelaxationTimes);
		d["viscoelasticity"] = viscoelasticity;
		return d;
	}

	//! a non-negative number of the dictionary, refused with the material and the key named
	Real ReadReal(const py::handle& value, const STDstring& key, bool positiveOrZero = true) const
	{
		Real x = 0.;
		try { x = py::cast<Real>(value); }
		catch (const std::exception&)
		{
			CHECKandTHROWstring(("material '" + name + "' (" + materialType + "): " + key + " must be a number, but received '"
				+ STDstring(py::str(value)) + "'").c_str(), ExudynValueError);
		}
		CHECKandTHROW(!positiveOrZero || x >= 0., ("material '" + name + "' (" + materialType + "): " + key
			+ " must be zero or positive, but received " + EXUstd::ToString(x)).c_str(), ExudynValueError);
		return x;
	}

	//! set the material from a dictionary; keys not given keep their values; increments the change counter
	void SetWithDictionary(const py::dict& d)
	{
		if (d.contains("name")) { name = py::cast<STDstring>(d["name"]); }
		if (d.contains("materialType"))
		{
			STDstring type = py::cast<STDstring>(d["materialType"]);
			CHECKandTHROW(type == materialType, ("material '" + name + "': the materialType '" + type
				+ "' differs from the type of the material, '" + materialType + "'").c_str(), ExudynValueError);
		}
		std::vector<STDstring> solid = SolidParameterNames();
		for (auto item : d)
		{
			STDstring key = py::cast<STDstring>(item.first);
			if (key == "name" || key == "materialType") { continue; }
			if (key == "density") { cMaterial->density = ReadReal(item.second, key); }
			else if (key == "damping") { SetDamping(item.second); }
			else if (key == "thermalExpansion") { SetThermalExpansion(item.second); }
			else if (key == "plasticity") { SetPlasticity(item.second); }
			else if (key == "viscoelasticity") { SetViscoelasticity(item.second); }
			else if (std::find(solid.begin(), solid.end(), key) != solid.end())
			{
				if (key == "youngsModulus") { cMaterial->youngsModulus = ReadReal(item.second, key); }
				else if (key == "poissonsRatio")
				{
					Real nu = ReadReal(item.second, key, false);
					CHECKandTHROW(nu > -1. && nu < 0.5, ("material '" + name + "' (" + materialType
						+ "): poissonsRatio must be in (-1, 0.5), but received " + EXUstd::ToString(nu)).c_str(), ExudynValueError);
					cMaterial->poissonsRatio = nu;
				}
				else if (key == "c10") { cMaterial->c10 = ReadReal(item.second, key, false); }
				else if (key == "c01") { cMaterial->c01 = ReadReal(item.second, key, false); }
				else if (key == "bulkModulus") { cMaterial->bulkModulus = ReadReal(item.second, key); }
				else if (key == "userParameters") { cMaterial->userParameters = ReadRealList(item.second, key, false); }
				else if (key == "numberOfHistoryVariables")
				{
					Real n = ReadReal(item.second, key);
					CHECKandTHROW(n == (Real)(Index)n && n <= (Real)materialMaxHistory, ("material '" + name + "' (" + materialType
						+ "): numberOfHistoryVariables must be an integer from 0 to " + EXUstd::ToString(materialMaxHistory) + ", but received " + EXUstd::ToString(n)).c_str(), ExudynValueError);
					cMaterial->userHistorySize = (Index)n;
				}
				else if (key == "stressUserFunction")
				{
					if (!cMaterial->userLaw) { cMaterial->userLaw = std::make_shared<MaterialUserLaw>(); }
					cMaterial->userLaw->stressUserFunction = py::reinterpret_borrow<py::object>(item.second);
					cMaterial->hasStressUserFunction = cMaterial->userLaw->stressUserFunction.IsValid();
				}
				else if (key == "postNewtonUserFunction")
				{
					if (!cMaterial->userLaw) { cMaterial->userLaw = std::make_shared<MaterialUserLaw>(); }
					cMaterial->userLaw->postNewtonUserFunction = py::reinterpret_borrow<py::object>(item.second);
					cMaterial->hasPostNewtonUserFunction = cMaterial->userLaw->postNewtonUserFunction.IsValid();
				}
			}
			else
			{
				STDstring keys = "name, density, damping, thermalExpansion, plasticity, viscoelasticity";
				for (const STDstring& s : solid) { keys += ", " + s; }
				CHECKandTHROWstring(("material '" + name + "' (" + materialType + "): unknown parameter '" + key
					+ "'; the parameters: " + keys).c_str(), ExudynValueError);
			}
		}
		cMaterial->changeCounter++;
	}

	//! the group damping from its dictionary
	void SetDamping(const py::handle& value)
	{
		CHECKandTHROW(py::isinstance<py::dict>(value), ("material '" + name + "' (" + materialType
			+ "): damping must be a dictionary {'lawType': 'DampingRayleigh', 'alpha': ..., 'beta': ...}").c_str(), ExudynValueError);
		py::dict damping = py::cast<py::dict>(value);
		for (auto item : damping)
		{
			STDstring key = py::cast<STDstring>(item.first);
			if (key == "lawType")
			{
				STDstring law = py::cast<STDstring>(item.second);
				CHECKandTHROW(law == "DampingRayleigh", ("material '" + name + "': damping lawType '" + law
					+ "' is unknown; the damping laws: DampingRayleigh").c_str(), ExudynValueError);
			}
			else if (key == "alpha") { cMaterial->dampingAlpha = ReadReal(item.second, "damping.alpha"); }
			else if (key == "beta") { cMaterial->dampingBeta = ReadReal(item.second, "damping.beta"); }
			else
			{
				CHECKandTHROWstring(("material '" + name + "' (" + materialType + "): unknown parameter 'damping." + key
					+ "'; the parameters of damping: lawType, alpha, beta").c_str(), ExudynValueError);
			}
		}
	}

	//! the group thermalExpansion from its dictionary (#3522)
	void SetThermalExpansion(const py::handle& value)
	{
		CHECKandTHROW(py::isinstance<py::dict>(value), ("material '" + name + "' (" + materialType
			+ "): thermalExpansion must be a dictionary {'lawType': 'ThermalExpansion', 'coefficient': ..., 'referenceTemperature': ...}").c_str(), ExudynValueError);
		py::dict thermalExpansion = py::cast<py::dict>(value);
		for (auto item : thermalExpansion)
		{
			STDstring key = py::cast<STDstring>(item.first);
			if (key == "lawType")
			{
				STDstring law = py::cast<STDstring>(item.second);
				CHECKandTHROW(law == "ThermalExpansion", ("material '" + name + "': thermalExpansion lawType '" + law
					+ "' is unknown; the thermal expansion laws: ThermalExpansion").c_str(), ExudynValueError);
			}
			else if (key == "coefficient") { cMaterial->thermalExpansionCoefficient = ReadReal(item.second, "thermalExpansion.coefficient", false); }
			else if (key == "referenceTemperature") { cMaterial->referenceTemperature = ReadReal(item.second, "thermalExpansion.referenceTemperature", false); }
			else
			{
				CHECKandTHROWstring(("material '" + name + "' (" + materialType + "): unknown parameter 'thermalExpansion." + key
					+ "'; the parameters of thermalExpansion: lawType, coefficient, referenceTemperature").c_str(), ExudynValueError);
			}
		}
	}

	//! the group plasticity from its dictionary (#3545)
	void SetPlasticity(const py::handle& value)
	{
		CHECKandTHROW(py::isinstance<py::dict>(value), ("material '" + name + "' (" + materialType
			+ "): plasticity must be a dictionary {'lawType': 'PlasticityJ2', 'yieldStress': ..., 'hardeningModulus': ...}").c_str(), ExudynValueError);
		py::dict plasticity = py::cast<py::dict>(value);
		for (auto item : plasticity)
		{
			STDstring key = py::cast<STDstring>(item.first);
			if (key == "lawType")
			{
				STDstring law = py::cast<STDstring>(item.second);
				CHECKandTHROW(law == "PlasticityJ2", ("material '" + name + "': plasticity lawType '" + law
					+ "' is unknown; the plasticity laws: PlasticityJ2").c_str(), ExudynValueError);
			}
			else if (key == "yieldStress") { cMaterial->yieldStress = ReadReal(item.second, "plasticity.yieldStress"); }
			else if (key == "hardeningModulus") { cMaterial->hardeningModulus = ReadReal(item.second, "plasticity.hardeningModulus"); }
			else
			{
				CHECKandTHROWstring(("material '" + name + "' (" + materialType + "): unknown parameter 'plasticity." + key
					+ "'; the parameters of plasticity: lawType, yieldStress, hardeningModulus").c_str(), ExudynValueError);
			}
		}
	}

	//! a list of numbers of the dictionary, with positiveOrZero non-negative, refused with the material and the key named
	std::vector<Real> ReadRealList(const py::handle& value, const STDstring& key, bool positiveOrZero = true) const
	{
		std::vector<Real> list;
		try { list = py::cast<std::vector<Real>>(value); }
		catch (const std::exception&)
		{
			CHECKandTHROWstring(("material '" + name + "' (" + materialType + "): " + key + " must be a list of numbers, but received '"
				+ STDstring(py::str(value)) + "'").c_str(), ExudynValueError);
		}
		for (Real x : list)
		{
			CHECKandTHROW(!positiveOrZero || x >= 0., ("material '" + name + "' (" + materialType + "): " + key
				+ " must have values zero or positive, but has " + EXUstd::ToString(x)).c_str(), ExudynValueError);
		}
		return list;
	}

	//! the group viscoelasticity from its dictionary (#3551)
	void SetViscoelasticity(const py::handle& value)
	{
		CHECKandTHROW(py::isinstance<py::dict>(value), ("material '" + name + "' (" + materialType
			+ "): viscoelasticity must be a dictionary {'lawType': 'ViscoelasticMaxwell', 'shearModuli': [...], 'relaxationTimes': [...]}").c_str(), ExudynValueError);
		py::dict viscoelasticity = py::cast<py::dict>(value);
		for (auto item : viscoelasticity)
		{
			STDstring key = py::cast<STDstring>(item.first);
			if (key == "lawType")
			{
				STDstring law = py::cast<STDstring>(item.second);
				CHECKandTHROW(law == "ViscoelasticMaxwell", ("material '" + name + "': viscoelasticity lawType '" + law
					+ "' is unknown; the viscoelasticity laws: ViscoelasticMaxwell").c_str(), ExudynValueError);
			}
			else if (key == "shearModuli") { cMaterial->maxwellShearModuli = ReadRealList(item.second, "viscoelasticity.shearModuli"); }
			else if (key == "relaxationTimes") { cMaterial->maxwellRelaxationTimes = ReadRealList(item.second, "viscoelasticity.relaxationTimes"); }
			else
			{
				CHECKandTHROWstring(("material '" + name + "' (" + materialType + "): unknown parameter 'viscoelasticity." + key
					+ "'; the parameters of viscoelasticity: lawType, shearModuli, relaxationTimes").c_str(), ExudynValueError);
			}
		}
	}

	//! a parameter by its path, 'youngsModulus' or 'damping.beta'
	py::object GetParameter(const STDstring& parameterName) const
	{
		py::dict d = GetDictionary();
		size_t dot = parameterName.find('.');
		STDstring first = parameterName.substr(0, dot);
		CHECKandTHROW(d.contains(first.c_str()), ("material '" + name + "' (" + materialType + "): no parameter '"
			+ parameterName + "'").c_str(), ExudynValueError);
		py::object value = d[first.c_str()];
		if (dot == STDstring::npos) { return value; }
		STDstring second = parameterName.substr(dot + 1);
		py::dict group = py::cast<py::dict>(value);
		CHECKandTHROW(group.contains(second.c_str()), ("material '" + name + "' (" + materialType + "): no parameter '"
			+ parameterName + "'").c_str(), ExudynValueError);
		return group[second.c_str()];
	}

	//! set a parameter by its path, 'youngsModulus' or 'damping.beta'; increments the change counter
	void SetParameter(const STDstring& parameterName, const py::object& value)
	{
		size_t dot = parameterName.find('.');
		py::dict d;
		if (dot == STDstring::npos) { d[parameterName.c_str()] = value; }
		else
		{
			py::dict group;
			group[parameterName.substr(dot + 1).c_str()] = value;
			d[parameterName.substr(0, dot).c_str()] = group;
		}
		SetWithDictionary(d);
	}
};

#endif
