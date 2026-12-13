/** ***********************************************************************************************
* @brief		class PySurface: the surface of EGeometry::Surface for exudyn.cUtilities
* @details		Details:
*				- a Surface is created from the matrix of its patches, one row per patch (GeometrySurface.h); data
*				  that the surface refuses raises a ValueError
*				- the evaluation, the boxes and the closest point of the C++ surface, which the surface markers use;
*				  the Python constructors of exudyn.surfaces write the matrix
*				- bound in definitions/pybindCUtilities.py
*
* @author		Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use		Implemented by Anthropic Claude Code
* @date			2026-11-26
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
*
************************************************************************************************ */
#ifndef PYSURFACE__H
#define PYSURFACE__H

#include "Linalg/GeometrySurface.h"
#include "Pymodules/PyCUtilities.h"

class PySurface : public EGeometry::Surface
{
public:
	//! the surface of the matrix patches, one row per patch
	PySurface(const py::object& patchesInit)
	{
		PyCUtilities::ArrayReal array = PyCUtilities::ToArray(patchesInit, "Surface", "patches");
		if (array.ndim() != 2)
		{
			PyError("Surface: patches must be a matrix with one row per patch; received shape " + PyCUtilities::ShapeString(array), PyErrorType::valueError);
		}
		Matrix data((Index)array.shape(0), (Index)array.shape(1));
		for (Index i = 0; i < data.NumberOfRows(); i++)
		{
			for (Index j = 0; j < data.NumberOfColumns(); j++) { data(i, j) = array.data()[i * data.NumberOfColumns() + j]; }
		}
		STDstring error = Initialize(data);
		if (error.size()) { PyError("Surface: " + error, PyErrorType::valueError); }
	}

	//! Surface() without arguments is refused: a surface needs its patches
	static PySurface* ForbidConstructor()
	{
		PyError("exudyn.cUtilities.Surface() needs patches, a matrix with one row per patch", PyErrorType::typeError);
		return nullptr; //never reached
	}

	void CheckPatch(Index patch, const char* functionName) const
	{
		if (patch < 0 || patch >= NumberOfPatches())
		{
			PyError(STDstring("Surface.") + functionName + ": patch must be in [0, " + EXUstd::ToString(NumberOfPatches() - 1) + "], not "
				+ EXUstd::ToString(patch), PyErrorType::indexError);
		}
	}

	py::dict EvaluatePy(Index patch, Real u, Real v) const
	{
		CheckPatch(patch, "Evaluate");
		EGeometry::SurfacePoint point;
		if (!Evaluate(patch, u, v, point))
		{
			PyError("Surface.Evaluate: the tangents are parallel at (u, v) = (" + EXUstd::ToString(u) + ", " + EXUstd::ToString(v)
				+ "), the normal is not defined", PyErrorType::valueError);
		}
		py::dict d;
		d["position"] = PyCUtilities::ToNumPy(point.position);
		d["r_u"] = PyCUtilities::ToNumPy(point.r_u);
		d["r_v"] = PyCUtilities::ToNumPy(point.r_v);
		d["r_uu"] = PyCUtilities::ToNumPy(point.r_uu);
		d["r_uv"] = PyCUtilities::ToNumPy(point.r_uv);
		d["r_vv"] = PyCUtilities::ToNumPy(point.r_vv);
		d["normal"] = PyCUtilities::ToNumPy(point.normal);
		d["normal_u"] = PyCUtilities::ToNumPy(point.normal_u);
		d["normal_v"] = PyCUtilities::ToNumPy(point.normal_v);
		return d;
	}

	py::array_t<Real> PositionPy(Index patch, Real u, Real v) const
	{
		CheckPatch(patch, "Position");
		return PyCUtilities::ToNumPy(Position(patch, u, v));
	}

	py::tuple BoundingBoxPy(Index patch) const
	{
		CheckPatch(patch, "BoundingBox");
		Vector3D pMin, pMax;
		BoundingBox(patch, pMin, pMax);
		return py::make_tuple(PyCUtilities::ToNumPy(pMin), PyCUtilities::ToNumPy(pMax));
	}

	py::tuple ClosestPointPy(const py::object& point, Index patch, Real u, Real v, Real tolerance, Index maxIterations) const
	{
		CheckPatch(patch, "ClosestPoint");
		Vector3D x = PyCUtilities::GetVector<3>(point, "Surface.ClosestPoint", "point");
		Index iterations = ClosestPoint(x, patch, u, v, tolerance, maxIterations);
		return py::make_tuple(u, v, iterations);
	}

	py::tuple FindClosestPointPy(const py::object& point, Real searchDistance) const
	{
		Vector3D x = PyCUtilities::GetVector<3>(point, "Surface.FindClosestPoint", "point");
		Index patch;
		Real u = 0., v = 0.;
		bool converged;
		Real distance = FindClosestPoint(x, searchDistance, patch, u, v, converged);
		return py::make_tuple(patch, u, v, distance);
	}

	STDstring ToString() const
	{
		return "Surface(" + EXUstd::ToString(NumberOfPatches()) + " patches)";
	}
};

#endif
