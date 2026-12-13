/** ***********************************************************************************************
* @brief		class PyCurve: the curve of EGeometry::Curve for exudyn.cUtilities
* @details		Details:
*				- a Curve is created from the matrix of its segments, one row per segment (GeometryCurve.h); data
*				  that the curve refuses raises a ValueError
*				- the evaluation, the boxes, the closest point and the switch of the segment of the C++ curve, which
*				  the curve markers use; the Python constructors of exudyn.curves write the matrix
*				- bound in definitions/pybindCUtilities.py
*
* @author		Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use		Implemented by Anthropic Claude Code
* @date			2026-11-22
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
*
************************************************************************************************ */
#ifndef PYCURVE__H
#define PYCURVE__H

#include "Linalg/GeometryCurve.h"
#include "Pymodules/PyCUtilities.h"

class PyCurve : public EGeometry::Curve
{
public:
	//! the curve of the matrix segments, one row per segment
	PyCurve(const py::object& segmentsInit)
	{
		PyCUtilities::ArrayReal array = PyCUtilities::ToArray(segmentsInit, "Curve", "segments");
		if (array.ndim() != 2)
		{
			PyError("Curve: segments must be a matrix with one row per segment; received shape " + PyCUtilities::ShapeString(array), PyErrorType::valueError);
		}
		Matrix data((Index)array.shape(0), (Index)array.shape(1));
		for (Index i = 0; i < data.NumberOfRows(); i++)
		{
			for (Index j = 0; j < data.NumberOfColumns(); j++) { data(i, j) = array.data()[i * data.NumberOfColumns() + j]; }
		}
		STDstring error = Initialize(data);
		if (error.size()) { PyError("Curve: " + error, PyErrorType::valueError); }
	}

	//! Curve() without arguments is refused: a curve needs its segments
	static PyCurve* ForbidConstructor()
	{
		PyError("exudyn.cUtilities.Curve() needs segments, a matrix with one row per segment", PyErrorType::typeError);
		return nullptr; //never reached
	}

	void CheckSegment(Index segment, const char* functionName) const
	{
		if (segment < 0 || segment >= NumberOfSegments())
		{
			PyError(STDstring("Curve.") + functionName + ": segment must be in [0, " + EXUstd::ToString(NumberOfSegments() - 1) + "], not "
				+ EXUstd::ToString(segment), PyErrorType::indexError);
		}
	}

	py::tuple SegmentRange(Index segment) const
	{
		CheckSegment(segment, "SegmentRange");
		return py::make_tuple(SegmentStart(segment), SegmentEnd(segment));
	}

	py::tuple SwitchSegmentPy(Index current, Real s, Real hysteresis) const
	{
		CheckSegment(current, "SwitchSegment");
		Index jumps;
		Index segment = SwitchSegment(current, s, hysteresis, jumps);
		return py::make_tuple(segment, jumps);
	}

	py::dict EvaluatePy(Index segment, Real s) const
	{
		CheckSegment(segment, "Evaluate");
		EGeometry::CurvePoint point;
		if (!Evaluate(segment, s, point))
		{
			PyError("Curve.Evaluate: the director is parallel to the tangent at s = " + EXUstd::ToString(s), PyErrorType::valueError);
		}
		py::dict d;
		py::array_t<Real> positions({ (py::ssize_t)4, (py::ssize_t)3 });
		for (Index i = 0; i < 4; i++) { for (Index k = 0; k < 3; k++) { positions.mutable_at(i, k) = point.position[i][k]; } }
		d["position"] = positions;
		d["frame"] = PyCUtilities::ToNumPy(point.frame);
		Matrix3D frame_s;
		for (Index i = 0; i < 3; i++) { frame_s.SetColumnVector(i, point.frame_s[i]); }
		d["frame_s"] = PyCUtilities::ToNumPy(frame_s);
		d["curvature"] = PyCUtilities::ToNumPy(point.curvature);
		d["curvature_s"] = PyCUtilities::ToNumPy(point.curvature_s);
		return d;
	}

	py::array_t<Real> PositionPy(Index segment, Real s) const
	{
		CheckSegment(segment, "Position");
		return PyCUtilities::ToNumPy(Position(segment, s));
	}

	py::tuple BoundingBoxPy(Index segment) const
	{
		CheckSegment(segment, "BoundingBox");
		Vector3D pMin, pMax;
		BoundingBox(segment, pMin, pMax);
		return py::make_tuple(PyCUtilities::ToNumPy(pMin), PyCUtilities::ToNumPy(pMax));
	}

	Real JointJumpPy(Index segment, Index derivative) const
	{
		if (segment < 0 || segment >= NumberOfSegments() - 1)
		{
			PyError("Curve.JointJump: segment must be in [0, " + EXUstd::ToString(NumberOfSegments() - 2) + "], the joint with the next segment, not "
				+ EXUstd::ToString(segment), PyErrorType::indexError);
		}
		if (derivative < 0 || derivative > 3) { PyError("Curve.JointJump: derivative must be in [0, 3]", PyErrorType::valueError); }
		return JointJump(segment, derivative);
	}

	py::tuple ClosestPointPy(const py::object& point, Index segment, Real s, Real tolerance, Index maxIterations) const
	{
		CheckSegment(segment, "ClosestPoint");
		Vector3D x = PyCUtilities::GetVector<3>(point, "Curve.ClosestPoint", "point");
		Index iterations = ClosestPoint(x, segment, s, tolerance, maxIterations);
		return py::make_tuple(segment, s, iterations);
	}

	STDstring ToString() const
	{
		return "Curve(" + EXUstd::ToString(NumberOfSegments()) + " segments, s in [0, " + EXUstd::ToString(Length()) + "])";
	}
};

#endif
