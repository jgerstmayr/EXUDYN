/** ***********************************************************************************************
* @brief		exudyn.cFEM.ShapeFunctions, FaceShapeFunctions, LocalPosition, FaceClosestPoint and
*				ElementTypeInfo: the shape functions of the solid elements and of their faces
*				(Solids/SolidShapeFunctions.h, Solids/SolidFaces.h) for Python, and their inverse maps, the natural
*				coordinates of a point in an element and the closest point of a face; the table of an element type
*				(Solids/SolidElementTypes.h)
* @details		Details:
*				- stateless: the node positions in, the natural coordinates out; no MainSystem
*				- bound in definitions/pybindCFEM.py; FEMmodel.GetEmbeddedPoint and FEMmodel.TieSurfaces call them
*
* @author		Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use		Implemented by Anthropic Claude Code
* @date			2026-12-09
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
*
************************************************************************************************ */
#ifndef PYSOLIDSHAPEFUNCTIONS__H
#define PYSOLIDSHAPEFUNCTIONS__H

#include "Pymodules/PyCUtilities.h"
#include "Solids/SolidShapeFunctions.h"
#include "Solids/SolidFaces.h"

namespace PyCUtilities {

	//! the number of nodes of an element type, or raises
	inline void CheckElementNodes(Index nNodes, const char* where)
	{
		if (Solids::TypeIndex(nNodes) < 0)
		{
			PyError(STDstring(where) + ": an element has 4 (Tet4), 5 (Pyramid5), 6 (Wedge6), 8 (Hex8), 10 (Tet10), 15 (Wedge15) or 20 (Hex20) nodes, not "
				+ EXUstd::ToString(nNodes), PyErrorType::valueError);
		}
	}

	//! the number of nodes of a face, or raises
	inline void CheckFaceNodes(Index nNodes, const char* where)
	{
		if (nNodes != 3 && nNodes != 4 && nNodes != 6 && nNodes != 8)
		{
			PyError(STDstring(where) + ": a face has 3 (Tri3), 4 (Quad4), 6 (Tri6) or 8 (Quad8) nodes, not " + EXUstd::ToString(nNodes), PyErrorType::valueError);
		}
	}

	//! the node positions of one element (n x 3) or of several elements of the same type (m x n x 3); returns m, n and
	//! whether one element was given
	inline ArrayReal NodePositionsOfElements(const py::object& nodePositions, Index& m, Index& n, bool& single, const char* where)
	{
		ArrayReal X = ToArray(nodePositions, where, "nodePositions");
		single = (X.ndim() == 2);
		if ((X.ndim() != 2 && X.ndim() != 3) || X.shape(X.ndim() - 1) != 3)
		{
			PyError(STDstring(where) + ": nodePositions must have the shape (nodes, 3) or (elements, nodes, 3); received shape " + ShapeString(X),
				PyErrorType::valueError);
		}
		m = single ? 1 : (Index)X.shape(0);
		n = (Index)X.shape(X.ndim() - 2);
		return X;
	}

	//! the table of the element type of numberOfNodes nodes (Solids::SolidElementInfo) as a dict
	inline py::dict SolidElementTypeInfo(Index numberOfNodes)
	{
		CheckElementNodes(numberOfNodes, "ElementTypeInfo");
		const Solids::SolidElementInfo& info = Solids::ElementInfo(numberOfNodes);
		py::dict d;
		d["name"] = STDstring(info.name);
		d["abaqusName"] = STDstring(info.abaqusName);
		d["numberOfNodes"] = info.numberOfNodes;
		d["numberOfCorners"] = info.numberOfCorners;
		py::array_t<Real> nodes(std::vector<py::ssize_t>({ (py::ssize_t)info.numberOfNodes, (py::ssize_t)3 }), &info.nodes[0][0]);
		d["nodes"] = nodes;
		py::list faces;
		for (Index f = 0; f < info.numberOfFaces; f++)
		{
			py::list face;
			for (Index k = 0; k < info.faceNumberOfNodes[f]; k++) { face.append(info.faces[f][k]); }
			faces.append(face);
		}
		d["faces"] = faces;
		d["defaultPoints"] = info.defaultPoints;
		d["fullPoints"] = info.fullPoints;
		d["massPoints"] = info.massPoints;
		py::list pointCounts;
		for (Index k = 0; k < info.numberOfPointCounts; k++) { pointCounts.append(info.pointCounts[k]); }
		d["pointCounts"] = pointCounts;
		d["plasticityAllowed"] = info.plasticityAllowed;
		d["historyAllowed"] = info.historyAllowed;
		return d;
	}

	//! the shape functions N (n,) and their derivatives dN/d(xi, eta, zeta) (n, 3) of an element of n nodes at its natural
	//! coordinates localPosition
	inline py::tuple SolidShapeFunctions(Index numberOfNodes, const py::object& localPosition)
	{
		const char* where = "ShapeFunctions";
		CheckElementNodes(numberOfNodes, where);
		const Vector3D p = GetVector<3>(localPosition, where, "localPosition");
		Real N[Solids::typeMaxNodes], dN[Solids::typeMaxNodes][3];
		Solids::ShapeFunctions(numberOfNodes, p, N, dN);
		py::array_t<Real> resultN(numberOfNodes, N);
		py::array_t<Real> resultdN(std::vector<py::ssize_t>({ (py::ssize_t)numberOfNodes, (py::ssize_t)3 }), &dN[0][0]);
		return py::make_tuple(resultN, resultdN);
	}

	//! the shape functions N (n,) and their derivatives dN/d(xi, eta) (n, 2) of a face of n nodes at its natural
	//! coordinates localPosition
	inline py::tuple SolidFaceShapeFunctions(Index numberOfNodes, const py::object& localPosition)
	{
		const char* where = "FaceShapeFunctions";
		CheckFaceNodes(numberOfNodes, where);
		const Vector2D p = GetVector<2>(localPosition, where, "localPosition");
		Real N[Solids::maxFaceNodes], dNxi[Solids::maxFaceNodes], dNeta[Solids::maxFaceNodes], dN[Solids::maxFaceNodes][2];
		Solids::FaceShapeFunctions(numberOfNodes, p[0], p[1], N, dNxi, dNeta);
		for (Index k = 0; k < numberOfNodes; k++) { dN[k][0] = dNxi[k]; dN[k][1] = dNeta[k]; }
		py::array_t<Real> resultN(numberOfNodes, N);
		py::array_t<Real> resultdN(std::vector<py::ssize_t>({ (py::ssize_t)numberOfNodes, (py::ssize_t)2 }), &dN[0][0]);
		return py::make_tuple(resultN, resultdN);
	}

	//! the largest distance of the nodes X (n x 3) from the first one, the length scale of the tolerances
	inline Real ElementSize(const Real* X, Index n)
	{
		Real size = 0.;
		for (Index i = 1; i < n; i++)
		{
			Vector3D d({ X[3 * i] - X[0], X[3 * i + 1] - X[1], X[3 * i + 2] - X[2] });
			size = EXUstd::Maximum(size, d.GetL2Norm());
		}
		return size;
	}

	//! the natural coordinates p of point in the element of the n nodes X (n x 3), by Newton from the centroid of the
	//! element; the coordinates relative to the first node, so that the rounding is that of the element size; once the
	//! residual is below tolerance times the size of the element one more step, which brings it to the rounding; returns
	//! the iterations, -1 if the residual is not below the tolerance in maxIterations or the Jacobian is singular before
	inline Index LocalPositionOfPoint(const Real* X, Index n, const Vector3D& point, Real tolerance, Index maxIterations, Vector3D& p)
	{
		const Real size = ElementSize(X, n);
		const Vector3D x0({ X[0], X[1], X[2] });
		const Vector3D target = point - x0;
		p = Solids::LocalCentroid(n);
		Real N[Solids::typeMaxNodes], dN[Solids::typeMaxNodes][3];
		bool converged = false;
		for (Index iteration = 0; iteration <= maxIterations; iteration++)
		{
			Solids::ShapeFunctions(n, p, N, dN);
			Vector3D r = -target;
			Vector3D J[3] = { Vector3D(0.), Vector3D(0.), Vector3D(0.) }; //the columns dx/dxi, dx/deta, dx/dzeta
			for (Index i = 0; i < n; i++)
			{
				const Vector3D Xi({ X[3 * i] - x0[0], X[3 * i + 1] - x0[1], X[3 * i + 2] - x0[2] });
				r += N[i] * Xi;
				for (Index d = 0; d < 3; d++) { J[d] += dN[i][d] * Xi; }
			}
			if (converged) { return iteration; }
			converged = (r.GetL2Norm() <= tolerance * size);
			if (iteration == maxIterations) { return converged ? iteration : -1; }
			//J dp = r by Cramer's rule, the rows of the inverse the cross products of the columns
			const Vector3D c0 = J[1].CrossProduct(J[2]), c1 = J[2].CrossProduct(J[0]), c2 = J[0].CrossProduct(J[1]);
			const Real det = J[0] * c0;
			if (std::fabs(det) <= 1e-14 * size * size * size) { return converged ? iteration : -1; } //e.g. at the apex of a pyramid
			p -= (1. / det) * Vector3D({ c0 * r, c1 * r, c2 * r });
			if (p.GetL2Norm() > 1e3) { return -1; } //far outside, diverging
		}
		return -1;
	}

	//! the natural coordinates of a point in elements of one type: the local positions (m x 3), their depths (m) and the
	//! Newton iterations (m), or for nodePositions of one element a tuple (localPosition, depth, iterations)
	inline py::tuple SolidLocalPosition(const py::object& nodePositions, const py::object& point, Real tolerance, Index maxIterations)
	{
		const char* where = "LocalPosition";
		Index m, n;
		bool single;
		ArrayReal X = NodePositionsOfElements(nodePositions, m, n, single, where);
		CheckElementNodes(n, where);
		const Vector3D x = GetVector<3>(point, where, "point");
		py::array_t<Real> local(std::vector<py::ssize_t>({ (py::ssize_t)m, (py::ssize_t)3 }));
		py::array_t<Real> depth(m);
		py::array_t<Index> iterations(m);
		for (Index e = 0; e < m; e++)
		{
			Vector3D p;
			iterations.mutable_data()[e] = LocalPositionOfPoint(X.data() + 3 * n * e, n, x, tolerance, maxIterations, p);
			for (Index d = 0; d < 3; d++) { local.mutable_data()[3 * e + d] = p[d]; }
			depth.mutable_data()[e] = Solids::LocalDepth(n, p);
		}
		if (single)
		{
			return py::make_tuple(py::array_t<Real>(3, local.data()), depth.data()[0], iterations.data()[0]);
		}
		return py::make_tuple(local, depth, iterations);
	}

	//! the natural coordinates (xi, eta) moved into the face: [-1, 1]^2 for a quadrilateral, the triangle xi, eta >= 0,
	//! xi + eta <= 1 by the nearest point in (xi, eta)
	inline void IntoFace(Index nf, Real& xi, Real& eta)
	{
		if (nf == 4 || nf == 8)
		{
			xi = EXUstd::Minimum(1., EXUstd::Maximum(-1., xi));
			eta = EXUstd::Minimum(1., EXUstd::Maximum(-1., eta));
			return;
		}
		if (xi + eta > 1.)
		{
			const Real s = EXUstd::Minimum(1., EXUstd::Maximum(0., 0.5 * (xi - eta + 1.)));
			xi = s;
			eta = 1. - s;
		}
		xi = EXUstd::Maximum(0., xi);
		eta = EXUstd::Maximum(0., eta);
	}

	//! the natural coordinates (xi, eta) of the point of the face of nf nodes X (nf x 3) closest to point, by Gauss-Newton
	//! from the centre of the face, each step moved into the face; the step limited to 1; returns the iterations until
	//! the step is below tolerance, -1 if not in maxIterations; distance the distance of the point from the face point
	inline Index FaceClosestPoint(const Real* X, Index nf, const Vector3D& point, Real tolerance, Index maxIterations,
		Real& xi, Real& eta, Real& distance)
	{
		const Vector3D x0({ X[0], X[1], X[2] });
		const Vector3D target = point - x0;
		const bool quad = (nf == 4 || nf == 8);
		xi = quad ? 0. : 1. / 3.;
		eta = xi;
		Real N[Solids::maxFaceNodes], dNxi[Solids::maxFaceNodes], dNeta[Solids::maxFaceNodes];
		Index result = -1;
		for (Index iteration = 0; iteration <= maxIterations; iteration++)
		{
			Solids::FaceShapeFunctions(nf, xi, eta, N, dNxi, dNeta);
			Vector3D r = -target, a(0.), b(0.); //the residual and the tangents dx/dxi, dx/deta
			for (Index k = 0; k < nf; k++)
			{
				const Vector3D Xk({ X[3 * k] - x0[0], X[3 * k + 1] - x0[1], X[3 * k + 2] - x0[2] });
				r += N[k] * Xk;
				a += dNxi[k] * Xk;
				b += dNeta[k] * Xk;
			}
			distance = r.GetL2Norm();
			if (result >= 0 || iteration == maxIterations) { break; } //the distance at the converged point
			const Real aa = a * a, ab = a * b, bb = b * b;
			const Real det = aa * bb - ab * ab;
			if (det <= 1e-28 * aa * bb) { break; } //a degenerate face
			Real dxi = (bb * (a * r) - ab * (b * r)) / det;
			Real deta = (aa * (b * r) - ab * (a * r)) / det;
			const Real step = std::sqrt(dxi * dxi + deta * deta);
			if (step > 1.) { dxi /= step; deta /= step; }
			const Real xiOld = xi, etaOld = eta;
			xi -= dxi;
			eta -= deta;
			IntoFace(nf, xi, eta);
			if (std::sqrt((xi - xiOld) * (xi - xiOld) + (eta - etaOld) * (eta - etaOld)) <= tolerance) { result = iteration + 1; }
		}
		return result;
	}

	//! the points of faces of one size closest to a point: the local positions (m x 2), the distances (m) and the
	//! iterations (m), or for nodePositions of one face a tuple (localPosition, distance, iterations)
	inline py::tuple SolidFaceClosestPoint(const py::object& nodePositions, const py::object& point, Real tolerance, Index maxIterations)
	{
		const char* where = "FaceClosestPoint";
		Index m, n;
		bool single;
		ArrayReal X = NodePositionsOfElements(nodePositions, m, n, single, where);
		CheckFaceNodes(n, where);
		const Vector3D x = GetVector<3>(point, where, "point");
		py::array_t<Real> local(std::vector<py::ssize_t>({ (py::ssize_t)m, (py::ssize_t)2 }));
		py::array_t<Real> distance(m);
		py::array_t<Index> iterations(m);
		for (Index e = 0; e < m; e++)
		{
			Real xi, eta, d;
			iterations.mutable_data()[e] = FaceClosestPoint(X.data() + 3 * n * e, n, x, tolerance, maxIterations, xi, eta, d);
			local.mutable_data()[2 * e] = xi;
			local.mutable_data()[2 * e + 1] = eta;
			distance.mutable_data()[e] = d;
		}
		if (single)
		{
			return py::make_tuple(py::array_t<Real>(2, local.data()), distance.data()[0], iterations.data()[0]);
		}
		return py::make_tuple(local, distance, iterations);
	}

} //namespace PyCUtilities

#endif
