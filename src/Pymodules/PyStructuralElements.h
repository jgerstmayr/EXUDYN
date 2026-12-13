/** ***********************************************************************************************
* @brief        The Python classes of the section data of structural elements: BeamSection, BeamSectionGeometry and
*               PlateSection, with their constructors of keyword arguments, the dict conversion and pickling; bound
*               through definitions/pybindStructuralElements.py. The C++ data is in
*               Main/StructuralElementsDataStructures.h.
*
* @author       Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use       Implemented by Anthropic Claude Code
* @date         2026-11-25 (created; before generated from the structure definitions)
*
* @copyright    This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
				- email: johannes.gerstmayr@uibk.ac.at
				- weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ **/

#ifndef PYSTRUCTURALELEMENTS__H
#define PYSTRUCTURALELEMENTS__H

#include "Main/StructuralElementsDataStructures.h"
#include "Pymodules/PybindUtilities.h"
#include "Pymodules/PyMatrixVector.h"

namespace PyStructuralElements
{
	//! the keys of a dict that are not members of the class raise a ValueError naming them
	inline void CheckKeys(const py::dict& d, const std::vector<STDstring>& keys, const char* className)
	{
		for (auto item : d)
		{
			STDstring key = py::cast<STDstring>(py::str(item.first));
			if (std::find(keys.begin(), keys.end(), key) == keys.end())
			{
				STDstring names;
				for (const STDstring& k : keys) { names += (names.size() ? ", " : "") + k; }
				PyError(STDstring(className) + ": unknown member '" + key + "'; the members are " + names, PyErrorType::valueError);
			}
		}
	}

	//! the constructor call of a class from its dict, with lists instead of numpy arrays: eval-able
	inline STDstring Representation(const py::dict& d, const char* className)
	{
		STDstring s = STDstring(className) + "(";
		bool first = true;
		for (auto item : d)
		{
			py::object value = py::reinterpret_borrow<py::object>(item.second);
			STDstring text;
			if (py::isinstance<py::list>(value)) //a list of vectors or matrices
			{
				py::list values;
				for (auto entry : py::cast<py::list>(value))
				{
					values.append(py::hasattr(entry, "tolist") ? entry.attr("tolist")() : py::reinterpret_borrow<py::object>(entry));
				}
				text = py::cast<STDstring>(py::repr(values));
			}
			else if (py::hasattr(value, "tolist")) { text = py::cast<STDstring>(py::repr(value.attr("tolist")())); }
			else if (py::isinstance<py::float_>(value)) { text = py::cast<STDstring>(py::repr(value)); }
			else { text = py::cast<STDstring>(py::str(value)); } //an enum value: CrossSectionType.Tube
			s += (first ? "" : ", ") + py::cast<STDstring>(py::str(item.first)) + "=" + text;
			first = false;
		}
		return s + ")";
	}
}

//! BeamSection in Python
class PyBeamSection : public BeamSection
{
public:
	PyBeamSection() : BeamSection() {}
	PyBeamSection(const BeamSection& other) : BeamSection(other) {}

	//! the members given, the others zero
	PyBeamSection(const py::object& stiffnessMatrix, const py::object& dampingMatrix, const py::object& massPerLength,
		const py::object& inertia) : BeamSection()
	{
		if (!stiffnessMatrix.is_none()) { PySetStiffnessMatrix(stiffnessMatrix); }
		if (!dampingMatrix.is_none()) { PySetDampingMatrix(dampingMatrix); }
		if (!massPerLength.is_none()) { PySetMassPerLength(massPerLength); }
		if (!inertia.is_none()) { PySetInertia(inertia); }
	}

	void PySetDampingMatrix(const py::object& value) { EPyUtils::FromPython<Real, 6, 6>(value, dampingMatrix); }
	py::array_t<Real> PyGetDampingMatrix() const { return EPyUtils::ToPython(dampingMatrix); }

	void PySetInertia(const py::object& value) { EPyUtils::FromPython<Real, 3, 3>(value, inertia); }
	py::array_t<Real> PyGetInertia() const { return EPyUtils::ToPython(inertia); }

	void PySetMassPerLength(const py::object& value) { EPyUtils::FromPython(value, massPerLength, EPyUtils::RangeCheck::nonNegative, "BeamSection.massPerLength"); }
	Real PyGetMassPerLength() const { return massPerLength; }

	void PySetStiffnessMatrix(const py::object& value) { EPyUtils::FromPython<Real, 6, 6>(value, stiffnessMatrix); }
	py::array_t<Real> PyGetStiffnessMatrix() const { return EPyUtils::ToPython(stiffnessMatrix); }

	py::dict GetDictionary() const
	{
		py::dict d;
		d["stiffnessMatrix"] = PyGetStiffnessMatrix();
		d["dampingMatrix"] = PyGetDampingMatrix();
		d["massPerLength"] = PyGetMassPerLength();
		d["inertia"] = PyGetInertia();
		return d;
	}

	//! the members of the dict; the others stay
	void SetDictionary(const py::dict& d)
	{
		PyStructuralElements::CheckKeys(d, { "stiffnessMatrix", "dampingMatrix", "massPerLength", "inertia" }, "BeamSection");
		if (d.contains("stiffnessMatrix")) { PySetStiffnessMatrix(d["stiffnessMatrix"]); }
		if (d.contains("dampingMatrix")) { PySetDampingMatrix(d["dampingMatrix"]); }
		if (d.contains("massPerLength")) { PySetMassPerLength(d["massPerLength"]); }
		if (d.contains("inertia")) { PySetInertia(d["inertia"]); }
	}
};

//! BeamSectionGeometry in Python: the class is bound directly, these are its Python functions
namespace PyStructuralElements
{
	inline void SetPolygonalPoints(BeamSectionGeometry& geometry, const py::object& value)
	{
		geometry.polygonalPoints = (const Vector2DList&)PyVector2DList(value);
	}
	inline PyVector2DList GetPolygonalPoints(const BeamSectionGeometry& geometry) { return PyVector2DList(geometry.polygonalPoints); }

	inline void SetCrossSectionType(BeamSectionGeometry& geometry, const py::object& value)
	{
		EPyUtils::EnumFromPython(value, geometry.crossSectionType, (Index)CrossSectionType::Tube, "BeamSectionGeometry.crossSectionType");
	}

	inline void SetReal(Real& destination, const py::object& value, const char* context)
	{
		EPyUtils::FromPython(value, destination, EPyUtils::RangeCheck::nonNegative, context);
	}

	inline py::dict GetDictionary(const BeamSectionGeometry& geometry)
	{
		py::dict d;
		d["crossSectionType"] = geometry.crossSectionType;
		d["crossSectionRadiusY"] = geometry.crossSectionRadiusY;
		d["crossSectionRadiusZ"] = geometry.crossSectionRadiusZ;
		d["innerRadius"] = geometry.innerRadius;
		d["polygonalPoints"] = GetPolygonalPoints(geometry).GetPythonObject();
		return d;
	}

	inline void SetDictionary(BeamSectionGeometry& geometry, const py::dict& d)
	{
		CheckKeys(d, { "crossSectionType", "crossSectionRadiusY", "crossSectionRadiusZ", "innerRadius", "polygonalPoints" }, "BeamSectionGeometry");
		if (d.contains("crossSectionType")) { SetCrossSectionType(geometry, d["crossSectionType"]); }
		if (d.contains("crossSectionRadiusY")) { SetReal(geometry.crossSectionRadiusY, d["crossSectionRadiusY"], "BeamSectionGeometry.crossSectionRadiusY"); }
		if (d.contains("crossSectionRadiusZ")) { SetReal(geometry.crossSectionRadiusZ, d["crossSectionRadiusZ"], "BeamSectionGeometry.crossSectionRadiusZ"); }
		if (d.contains("innerRadius")) { SetReal(geometry.innerRadius, d["innerRadius"], "BeamSectionGeometry.innerRadius"); }
		if (d.contains("polygonalPoints")) { SetPolygonalPoints(geometry, d["polygonalPoints"]); }
	}

	//! the members given, the others as the default
	inline BeamSectionGeometry CreateBeamSectionGeometry(const py::object& crossSectionType, const py::object& crossSectionRadiusY,
		const py::object& crossSectionRadiusZ, const py::object& innerRadius, const py::object& polygonalPoints)
	{
		BeamSectionGeometry geometry;
		py::dict d;
		if (!crossSectionType.is_none()) { d["crossSectionType"] = crossSectionType; }
		if (!crossSectionRadiusY.is_none()) { d["crossSectionRadiusY"] = crossSectionRadiusY; }
		if (!crossSectionRadiusZ.is_none()) { d["crossSectionRadiusZ"] = crossSectionRadiusZ; }
		if (!innerRadius.is_none()) { d["innerRadius"] = innerRadius; }
		if (!polygonalPoints.is_none()) { d["polygonalPoints"] = polygonalPoints; }
		SetDictionary(geometry, d);
		return geometry;
	}
}

//! PlateSection in Python
class PyPlateSection : public PlateSection
{
public:
	PyPlateSection() : PlateSection() {}

	//! the members given, the others as the default
	PyPlateSection(const py::object& thickness, const py::object& density, const py::object& strainCoefficients,
		const py::object& curvatureCoefficients, const py::object& massProportionalDamping,
		const py::object& stiffnessProportionalDamping, const py::object& bendingStiffnessProportionalDamping) : PlateSection()
	{
		py::dict d;
		if (!thickness.is_none()) { d["thickness"] = thickness; }
		if (!density.is_none()) { d["density"] = density; }
		if (!strainCoefficients.is_none()) { d["strainCoefficients"] = strainCoefficients; }
		if (!curvatureCoefficients.is_none()) { d["curvatureCoefficients"] = curvatureCoefficients; }
		if (!massProportionalDamping.is_none()) { d["massProportionalDamping"] = massProportionalDamping; }
		if (!stiffnessProportionalDamping.is_none()) { d["stiffnessProportionalDamping"] = stiffnessProportionalDamping; }
		if (!bendingStiffnessProportionalDamping.is_none()) { d["bendingStiffnessProportionalDamping"] = bendingStiffnessProportionalDamping; }
		SetDictionary(d);
	}

	//! 1, 4 or 12 values, as ObjectANCFThinPlate takes them
	void PySetThickness(const py::object& value)
	{
		Vector values;
		EPyUtils::FromPython(value, values);
		if (values.NumberOfItems() != 1 && values.NumberOfItems() != 4 && values.NumberOfItems() != 12)
		{
			PyError("PlateSection.thickness: expected 1, 4 or 12 values, but received " + EXUstd::ToString(values.NumberOfItems()), PyErrorType::valueError);
			return;
		}
		thickness = values;
	}
	py::array_t<Real> PyGetThickness() const { return EPyUtils::ToPython(thickness); }

	void PySetStrainCoefficients(const py::object& value) { strainCoefficients = (const Matrix3DList&)PyMatrix3DList(value); }
	py::object PyGetStrainCoefficients() const { return PyMatrix3DList(strainCoefficients).GetPythonObject(); }

	void PySetCurvatureCoefficients(const py::object& value) { curvatureCoefficients = (const Matrix3DList&)PyMatrix3DList(value); }
	py::object PyGetCurvatureCoefficients() const { return PyMatrix3DList(curvatureCoefficients).GetPythonObject(); }

	py::dict GetDictionary() const
	{
		py::dict d;
		d["thickness"] = PyGetThickness();
		d["density"] = density;
		d["strainCoefficients"] = PyGetStrainCoefficients();
		d["curvatureCoefficients"] = PyGetCurvatureCoefficients();
		d["massProportionalDamping"] = massProportionalDamping;
		d["stiffnessProportionalDamping"] = stiffnessProportionalDamping;
		d["bendingStiffnessProportionalDamping"] = bendingStiffnessProportionalDamping;
		return d;
	}

	//! the members of the dict; the others stay
	void SetDictionary(const py::dict& d)
	{
		PyStructuralElements::CheckKeys(d, { "thickness", "density", "strainCoefficients", "curvatureCoefficients",
			"massProportionalDamping", "stiffnessProportionalDamping", "bendingStiffnessProportionalDamping" }, "PlateSection");
		if (d.contains("thickness")) { PySetThickness(d["thickness"]); }
		if (d.contains("density")) { EPyUtils::FromPython(d["density"], density, EPyUtils::RangeCheck::nonNegative, "PlateSection.density"); }
		if (d.contains("strainCoefficients")) { PySetStrainCoefficients(d["strainCoefficients"]); }
		if (d.contains("curvatureCoefficients")) { PySetCurvatureCoefficients(d["curvatureCoefficients"]); }
		if (d.contains("massProportionalDamping")) { EPyUtils::FromPython(d["massProportionalDamping"], massProportionalDamping, "PlateSection.massProportionalDamping"); }
		if (d.contains("stiffnessProportionalDamping")) { EPyUtils::FromPython(d["stiffnessProportionalDamping"], stiffnessProportionalDamping, "PlateSection.stiffnessProportionalDamping"); }
		if (d.contains("bendingStiffnessProportionalDamping")) { EPyUtils::FromPython(d["bendingStiffnessProportionalDamping"], bendingStiffnessProportionalDamping, "PlateSection.bendingStiffnessProportionalDamping"); }
	}
};

#endif //#ifdef include once...
