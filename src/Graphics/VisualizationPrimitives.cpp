/** ***********************************************************************************************
* @class        VisualizationPrimitives implementation
* @brief		
*
* @author		Gerstmayr Johannes (Original implementation / Maintainer / Prompting)
* @AI-use		Modified by Anthropic Claude Code
* @date			2020-02-08 (generated)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
* @note			Bug reports, support and further information:
* 				- email: johannes.gerstmayr@uibk.ac.at
* 				- weblink: https://github.com/jgerstmayr/EXUDYN
* 				
*
* *** Example code ***
*
************************************************************************************************ */

#include <unordered_map>
#include "Linalg/RigidBodyMath.h"
#include "Graphics/VisualizationSystemContainer.h"
#include "Graphics/VisualizationPrimitives.h"
#include "Main/Experimental.h" //pySpecial.renderer.useMeshInstances (#4179)
#include <map>
#include <mutex>
extern PySpecial pySpecial;

#include <stdio.h>

//! class used to define standard colors
namespace EXUvis {

	//! the color of the color bar at the normalized value s (#3539)
	Float4 ContourColorBarColor(const VisualizationSettings& visualizationSettings, float s, float alpha)
	{
		const VSettingsContourAdvanced& advanced = visualizationSettings.contour.advanced;
		const Float4& color0 = advanced.contourColor0;
		const Float4& color1 = advanced.contourColor1;
		const Float4& color2 = advanced.contourColor2;
		const Float4& color3 = advanced.contourColor3;
		const Float4& color4 = advanced.contourColor4;
		float v = s;
		//a value interpolated between vertices at the end of the range is off by round-off, which must not give the
		//colors outside the range (#3541)
		const float tolerance = 1e-5f;
		if (v < 0.f && v >= -tolerance) { v = 0.f; }
		else if (v > 1.f && v <= 1.f + tolerance) { v = 1.f; }

		if (v < 0.f)
		{
			Float4 colorMin = advanced.contourColorMin;
			colorMin[3] = alpha;
			return colorMin;
		}
		else if (v < 0.25f) { return Float4({ EXUstd::LinearInterpolate(color0[0],color1[0],0.00f,0.25f, v),EXUstd::LinearInterpolate(color0[1],color1[1],0.00f,0.25f, v),EXUstd::LinearInterpolate(color0[2],color1[2],0.00f,0.25f, v), alpha }); }
		else if (v < 0.50f) { return Float4({ EXUstd::LinearInterpolate(color1[0],color2[0],0.25f,0.50f, v),EXUstd::LinearInterpolate(color1[1],color2[1],0.25f,0.50f, v),EXUstd::LinearInterpolate(color1[2],color2[2],0.25f,0.50f, v), alpha }); }
		else if (v < 0.75f) { return Float4({ EXUstd::LinearInterpolate(color2[0],color3[0],0.50f,0.75f, v),EXUstd::LinearInterpolate(color2[1],color3[1],0.50f,0.75f, v),EXUstd::LinearInterpolate(color2[2],color3[2],0.50f,0.75f, v), alpha }); }
		else if (v <= 1.00f) { return Float4({ EXUstd::LinearInterpolate(color3[0],color4[0],0.75f,1.00f, v),EXUstd::LinearInterpolate(color3[1],color4[1],0.75f,1.00f, v),EXUstd::LinearInterpolate(color3[2],color4[2],0.75f,1.00f, v), alpha }); }

		Float4 colorMax = advanced.contourColorMax;
		colorMax[3] = alpha;
		return colorMax;
	}

	//! get color from index; used e.g. for axes numeration
	const Float4& GetColor(Index i)
	{
		switch (i)
		{
		case 0: return red;
		case 1: return green;
		case 2: return blue;
		case 3: return cyan;
		case 4: return magenta;
		case 5: return yellow;
		case 6: return black;
		case 7: return orange;
		case 8: return lila;
		case 9: return grey2;
		default: return rose; //any other number gives this color
		}
	}

	//! true only for the identity: the rotation of the drawing is skipped then. The diagonal alone does not say it:
	//! for a small rotation, cos(angle) is 1.f in single precision while the off-diagonal terms are not zero (#2764)
	inline bool IsIdentityRotation(const Matrix3DF& rotation)
	{
		for (Index i = 0; i < 3; i++)
		{
			for (Index j = 0; j < 3; j++)
			{
				if (rotation(i, j) != (i == j ? 1.f : 0.f)) { return false; }
			}
		}
		return true;
	}

	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//the 6-node triangle (#2709)

	//! the quadratic shape functions at (u,v), corners at (0,0), (1,0), (0,1), and their derivatives
	inline void Triangle6ShapeFunctions(float u, float v, std::array<float, 6>& N, std::array<float, 6>& Nu, std::array<float, 6>& Nv)
	{
		float w = 1.f - u - v;
		N = { w*(2.f*w - 1.f), u*(2.f*u - 1.f), v*(2.f*v - 1.f), 4.f*w*u, 4.f*u*v, 4.f*v*w };
		Nu = { -(4.f*w - 1.f), 4.f*u - 1.f, 0.f, 4.f*(w - u), 4.f*v, -4.f*v };
		Nv = { -(4.f*w - 1.f), 0.f, 4.f*v - 1.f, -4.f*u, 4.f*u, 4.f*(w - v) };
	}

	//! the normal of the triangle's geometry at (u,v), normalized; for corners counter-clockwise seen from outside, outward
	inline Float3 Triangle6GeometricNormal(const GLTriangle6& triangle, const std::array<float, 6>& Nu, const std::array<float, 6>& Nv)
	{
		Float3 pu(0.f), pv(0.f);
		for (Index k = 0; k < 6; k++) { pu += Nu[k] * triangle.points[k]; pv += Nv[k] * triangle.points[k]; }
		Float3 n = pu.CrossProduct(pv);
		n.NormalizeSafe();
		return n;
	}

	void SplitTriangles6(const ResizableArray<GLTriangle6>& triangles6, const VisualizationSettings& visualizationSettings,
		ResizableArray<GLTriangle>& triangles, ResizableArray<GLLine>* faceEdges, ResizableArray<GLLine>* meshEdges)
	{
		triangles.SetNumberOfItems(0);
		if (faceEdges) { faceEdges->SetNumberOfItems(0); }
		if (meshEdges) { meshEdges->SetNumberOfItems(0); }
		const float tilingAngle = visualizationSettings.openGL.advanced.curvedTriangleTilingAngle;
		const Index maxTiling = visualizationSettings.openGL.advanced.curvedTriangleMaxTiling;
		const Index contourTiling = ContourMinTiling(visualizationSettings);
		for (const GLTriangle6& triangle : triangles6)
		{
			SplitTriangle6(triangle, tilingAngle, maxTiling, triangles, triangle.isFiniteElement ? meshEdges : faceEdges,
				IsContourColor(triangle.colors[0]) ? contourTiling : 1);
		}
	}

	//! the settings of the split, as GraphicsData::splitKey stores them
	inline std::array<float, 3> SplitKey(const VisualizationSettings& visualizationSettings)
	{
		return { visualizationSettings.openGL.advanced.curvedTriangleTilingAngle,
			(float)visualizationSettings.openGL.advanced.curvedTriangleMaxTiling,
			(float)visualizationSettings.openGL.advanced.curvedTriangleContourMinTiling };
	}

	//! true if the split of graphicsData was made with the settings of now and has the edges asked for
	inline bool SplitIsCurrent(const GraphicsData& graphicsData, const VisualizationSettings& visualizationSettings, bool faceEdges, bool meshEdges)
	{
		return graphicsData.splitValid && graphicsData.splitKey == SplitKey(visualizationSettings)
			&& (!faceEdges || graphicsData.splitFaceEdges) && (!meshEdges || graphicsData.splitMeshEdges);
	}

	void SplitCurvedIfChanged(GraphicsData& graphicsData, const VisualizationSettings& visualizationSettings, bool faceEdges, bool meshEdges)
	{
		if (SplitIsCurrent(graphicsData, visualizationSettings, faceEdges, meshEdges)) { return; }
		graphicsData.LockData(); //against another renderer that re-splits the same data
		if (!SplitIsCurrent(graphicsData, visualizationSettings, faceEdges, meshEdges))
		{
			if (graphicsData.splitValid && graphicsData.splitKey == SplitKey(visualizationSettings))
			{	//the same split, with the edges of the other views kept
				faceEdges = faceEdges || graphicsData.splitFaceEdges;
				meshEdges = meshEdges || graphicsData.splitMeshEdges;
			}
			SplitTriangles6(graphicsData.glTriangles6, visualizationSettings, graphicsData.triangles6Split,
				faceEdges ? &graphicsData.triangles6FaceEdges : nullptr, meshEdges ? &graphicsData.triangles6MeshEdges : nullptr);
			SplitLines3(graphicsData.glLines3, visualizationSettings, graphicsData.lines3Split);
			graphicsData.splitKey = SplitKey(visualizationSettings);
			graphicsData.splitValid = true;
			graphicsData.splitFaceEdges = faceEdges;
			graphicsData.splitMeshEdges = meshEdges;
		}
		graphicsData.ClearLock();
	}

	//! the angle between two vectors, in degrees; exact and cheap; 0 if one of them is zero
	inline float AngleDegrees(const Float3& a, const Float3& b)
	{
		return (float)(180. / EXUstd::pi) * atan2(a.CrossProduct(b).GetL2Norm(), a * b);
	}

	//! the number of subdivisions for an angle in degrees; a curved element gets at least 2, so that a primitive of
	//! nTiles/2 quadratic elements never looks coarser than one of nTiles flat segments (#2709)
	inline Index Tiling(float angleDegrees, float tilingAngleDegrees, Index maxTiling, Index minTiling = 1)
	{
		Index n = 1;
		if (tilingAngleDegrees > 0.f)
		{
			n = (Index)ceil(angleDegrees / tilingAngleDegrees);
			if (angleDegrees > 0.01f) { n = EXUstd::Maximum(n, (Index)2); }
		}
		n = EXUstd::Maximum(n, minTiling); //the contour colors (#3540)
		return EXUstd::Clamp(n, (Index)1, EXUstd::Maximum((Index)1, maxTiling));
	}

	Index ContourMinTiling(const VisualizationSettings& visualizationSettings)
	{
		return EXUstd::Minimum(visualizationSettings.openGL.advanced.curvedTriangleContourMinTiling,
			visualizationSettings.openGL.advanced.curvedTriangleMaxTiling);
	}

	//! the angle between the end tangents of the quadratic curve p0, p1 with mid node m, in degrees (#2709)
	inline float QuadraticCurveAngleDegrees(const Float3& p0, const Float3& p1, const Float3& m)
	{
		Float3 t0 = 4.f*m - 3.f*p0 - p1;
		Float3 t1 = 3.f*p1 + p0 - 4.f*m;
		return AngleDegrees(t0, t1);
	}

	void Triangle6NodeNormals(const GLTriangle6& triangle, std::array<Float3, 6>& nodeNormals)
	{
		const float nodeU[6] = { 0.f, 1.f, 0.f, 0.5f, 0.5f, 0.f };
		const float nodeV[6] = { 0.f, 0.f, 1.f, 0.f, 0.5f, 0.5f };
		std::array<float, 6> N, Nu, Nv;
		for (Index k = 0; k < 6; k++)
		{
			if (triangle.hasNormals) { nodeNormals[k] = triangle.normals[k]; nodeNormals[k].NormalizeSafe(); }
			else
			{
				Triangle6ShapeFunctions(nodeU[k], nodeV[k], N, Nu, Nv);
				nodeNormals[k] = Triangle6GeometricNormal(triangle, Nu, Nv);
			}
		}
	}

	//! the corner and mid nodes of the three edges of a 6-node triangle, in the order of its corners
	const Index triangle6EdgeNodes[3][3] = { {0, 1, 3}, {1, 2, 4}, {2, 0, 5} };

	Index Triangle6EdgeTiling(const GLTriangle6& triangle, Index edge, float tilingAngleDegrees, Index maxTiling, Index minTiling)
	{
		const Index* e = triangle6EdgeNodes[edge];
		float angle = QuadraticCurveAngleDegrees(triangle.points[e[0]], triangle.points[e[1]], triangle.points[e[2]]);
		if (triangle.hasNormals) //the given normals of the edge's nodes, which a smooth neighbour shares
		{
			Float3 n[3] = { triangle.normals[e[0]], triangle.normals[e[1]], triangle.normals[e[2]] };
			angle = EXUstd::Maximum(angle, EXUstd::Maximum(AngleDegrees(n[0], n[1]), EXUstd::Maximum(AngleDegrees(n[0], n[2]), AngleDegrees(n[1], n[2]))));
		}
		return Tiling(angle, tilingAngleDegrees, maxTiling, minTiling);
	}

	//! the point k of n on the quadratic edge pa, pb with mid node pm, evaluated in an order that does not depend on the
	//! triangle: two neighbours that run along their shared edge in opposite directions get the same float values, so the
	//! surface has no cracks (#2787)
	inline Float3 QuadraticEdgePoint(const Float3& pa, const Float3& pb, const Float3& pm, Index k, Index n)
	{
		bool swap = (pb[0] < pa[0]) || (pb[0] == pa[0] && (pb[1] < pa[1] || (pb[1] == pa[1] && pb[2] < pa[2])));
		const Float3& p0 = swap ? pb : pa;
		const Float3& p1 = swap ? pa : pb;
		if (swap) { k = n - k; }
		float s = (float)k / (float)n;
		return ((1.f - s)*(1.f - 2.f*s))*p0 + (s*(2.f*s - 1.f))*p1 + (4.f*s*(1.f - s))*pm;
	}

	void SplitTriangle6(const GLTriangle6& triangle, float tilingAngleDegrees, Index maxTiling,
		ResizableArray<GLTriangle>& triangles, ResizableArray<GLLine>* edges, Index minTiling)
	{
		const Index nEdge[3] = { Triangle6EdgeTiling(triangle, 0, tilingAngleDegrees, maxTiling, minTiling),
			Triangle6EdgeTiling(triangle, 1, tilingAngleDegrees, maxTiling, minTiling), Triangle6EdgeTiling(triangle, 2, tilingAngleDegrees, maxTiling, minTiling) };
		SplitTriangle6Anisotropic(triangle, nEdge, triangles, edges);
	}

	void SplitTriangle6Anisotropic(const GLTriangle6& triangle, const Index nEdge[3],
		ResizableArray<GLTriangle>& triangles, ResizableArray<GLLine>* edges)
	{
		std::array<float, 6> N, Nu, Nv;
		std::array<Float3, 6> nodeNormals;
		if (triangle.hasNormals) { Triangle6NodeNormals(triangle, nodeNormals); }
		const float cornerU[3] = { 0.f, 1.f, 0.f };
		const float cornerV[3] = { 0.f, 0.f, 1.f };

		//the vertices: the corners, the points inside the edges, then the points inside the triangle; per thread, so that
		//a split of many triangles allocates once
		thread_local std::vector<Float3> points, normals;
		thread_local std::vector<Float4> colors;
		thread_local std::vector<float> us, vs;
		points.clear(); normals.clear(); colors.clear(); us.clear(); vs.clear();
		auto AddVertex = [&](float u, float v, const Float3* point)
		{
			Triangle6ShapeFunctions(u, v, N, Nu, Nv);
			Float3 p(0.f), normal(0.f);
			Float4 color(0.f);
			for (Index k = 0; k < 6; k++)
			{
				p += N[k] * triangle.points[k];
				if (triangle.hasNormals) { normal += N[k] * nodeNormals[k]; }
				color += N[k] * triangle.colors[k];
			}
			if (triangle.hasNormals) { normal.NormalizeSafe(); }
			else { normal = Triangle6GeometricNormal(triangle, Nu, Nv); }
			for (Index c = 0; c < 3; c++) { color[c] = EXUstd::Clamp(color[c], 0.f, 1.f); }
			color[3] = triangle.colors[0][3]; //the alpha channel may carry a material index: not interpolated
			points.push_back(point ? *point : p);
			normals.push_back(normal);
			colors.push_back(color);
			us.push_back(u);
			vs.push_back(v);
			return (Index)points.size() - 1;
		};
		for (Index c = 0; c < 3; c++) { AddVertex(cornerU[c], cornerV[c], &triangle.points[c]); }
		Index edgeStart[3];
		for (Index e = 0; e < 3; e++)
		{
			const Index* nodes = triangle6EdgeNodes[e];
			edgeStart[e] = (Index)points.size();
			for (Index k = 1; k < nEdge[e]; k++)
			{
				float s = (float)k / (float)nEdge[e];
				Float3 p = QuadraticEdgePoint(triangle.points[nodes[0]], triangle.points[nodes[1]], triangle.points[nodes[2]], k, nEdge[e]);
				AddVertex((1.f - s)*cornerU[nodes[0]] + s * cornerU[nodes[1]], (1.f - s)*cornerV[nodes[0]] + s * cornerV[nodes[1]], &p);
			}
		}
		//the vertex k of edge e, counted from its first corner
		auto EdgeVertex = [&](Index e, Index k)
		{
			if (k == 0) { return triangle6EdgeNodes[e][0]; }
			if (k == nEdge[e]) { return triangle6EdgeNodes[e][1]; }
			return edgeStart[e] + k - 1;
		};

		GLTriangle flat;
		flat.itemID = triangle.itemID;
		flat.isFiniteElement = triangle.isFiniteElement;
		//three points on one edge are on a straight line in (u,v), but not in space, where the edge is curved
		auto AreaUV = [&](Index a, Index b, Index c) { return (us[b] - us[a])*(vs[c] - vs[a]) - (vs[b] - vs[a])*(us[c] - us[a]); };
		const float areaTolerance = 1e-6f;
		auto AddFlat = [&](Index a, Index b, Index c)
		{
			if (a == b || b == c || c == a) { return; } //where a row ends in the same edge point as the next
			float area = AreaUV(a, b, c);
			if (fabs(area) <= areaTolerance) //a sliver along a curved edge, which the strip could not avoid: oriented
			{                                //as the normal of its first point
				Float3 normal = (points[b] - points[a]).CrossProduct(points[c] - points[a]);
				if (normal.GetL2NormSquared() == 0.f) { return; }
				area = normal * normals[a];
			}
			if (area < 0.f) { EXUstd::Swap(b, c); } //counter-clockwise as the 6-node triangle
			flat.points = { points[a], points[b], points[c] };
			flat.normals = { normals[a], normals[b], normals[c] };
			flat.colors = { colors[a], colors[b], colors[c] };
			triangles.Append(flat);
		};

		//rows from the corner P opposite the least subdivided edge to that edge, each a straight line in (u,v) between
		//the edges PQ and RP; a cylinder patch, curved one way, gets 2n flat triangles instead of n^2 (#2709)
		Index pCorner = 0;
		for (Index c = 1; c < 3; c++) { if (nEdge[(c + 1) % 3] < nEdge[(pCorner + 1) % 3]) { pCorner = c; } }
		const Index ePQ = pCorner, eQR = (pCorner + 1) % 3, eRP = (pCorner + 2) % 3;
		const Index na = nEdge[ePQ], nb = nEdge[eRP], nc = nEdge[eQR];
		const Index nRows = EXUstd::Maximum(na, nb);
		thread_local std::vector<Index> rowA, rowB;
		rowA.clear();
		rowA.push_back(pCorner);
		for (Index s = 1; s <= nRows; s++)
		{
			Index ia = (Index)floor((float)(s * na) / (float)nRows + 0.5f); //along PQ from P
			Index ib = (Index)floor((float)(s * nb) / (float)nRows + 0.5f); //along RP from P
			Index left = EdgeVertex(ePQ, ia);
			Index right = EdgeVertex(eRP, nb - ib);
			rowB.clear();
			if (s == nRows)
			{
				for (Index k = 0; k <= nc; k++) { rowB.push_back(EdgeVertex(eQR, k)); }
			}
			else
			{
				Index r = EXUstd::Maximum((Index)1, (Index)floor((float)(s * nc) / (float)nRows + 0.5f));
				rowB.push_back(left);
				for (Index j = 1; j < r; j++)
				{
					float t = (float)j / (float)r;
					rowB.push_back(AddVertex((1.f - t)*us[left] + t * us[right], (1.f - t)*vs[left] + t * vs[right], nullptr));
				}
				rowB.push_back(right);
			}
			//the strip between the two rows, closing the triangle whose next point is nearer along the rows, unless that
			//triangle has three points on one edge (a row ending in P lies on the edge) and the other one has not
			Index p = (Index)rowA.size() - 1, q = (Index)rowB.size() - 1;
			Index i = 0, j = 0;
			while (i < p || j < q)
			{
				bool advanceA = (j == q || (i < p && (float)(i + 1) * (float)q <= (float)(j + 1) * (float)p));
				if (i < p && j < q)
				{
					bool degenerateA = fabs(AreaUV(rowA[i], rowA[i + 1], rowB[j])) <= areaTolerance;
					bool degenerateB = fabs(AreaUV(rowA[i], rowB[j + 1], rowB[j])) <= areaTolerance;
					if (advanceA && degenerateA && !degenerateB) { advanceA = false; }
					else if (!advanceA && degenerateB && !degenerateA) { advanceA = true; }
				}
				if (advanceA)
				{
					AddFlat(rowA[i], rowA[i + 1], rowB[j]);
					i++;
				}
				else
				{
					AddFlat(rowA[i], rowB[j + 1], rowB[j]);
					j++;
				}
			}
			rowA.swap(rowB);
		}

		if (edges) //the three curved edges, split as the triangle, so that they lie on its boundary
		{
			GLLine3 edge;
			edge.itemID = triangle.itemID;
			for (Index e = 0; e < 3; e++)
			{
				if (triangle.hiddenEdges & (1 << e)) { continue; }
				for (Index k = 0; k < 3; k++)
				{
					edge.points[k] = triangle.points[triangle6EdgeNodes[e][k]];
					edge.colors[k] = triangle.colors[triangle6EdgeNodes[e][k]];
				}
				SplitLine3Uniform(edge, nEdge[e], *edges);
			}
		}
	}

	Index Triangle6Tiling(const GLTriangle6& triangle, float tilingAngleDegrees, Index maxTiling)
	{
		//the normals at the nodes, given or of the geometry, decide the tiling
		std::array<Float3, 6> nodeNormals;
		Triangle6NodeNormals(triangle, nodeNormals);
		float maxAngle = 0.f;
		for (Index i = 0; i < 6; i++)
		{
			for (Index j = i + 1; j < 6; j++)
			{
				maxAngle = EXUstd::Maximum(maxAngle, AngleDegrees(nodeNormals[i], nodeNormals[j]));
			}
		}
		//and the edges: a flat triangle with a curved edge (the cap of a cylinder) is split as its curved neighbour
		const Index edgeNodes[3][3] = { {0, 1, 3}, {1, 2, 4}, {2, 0, 5} };
		for (const auto& e : edgeNodes)
		{
			maxAngle = EXUstd::Maximum(maxAngle, QuadraticCurveAngleDegrees(triangle.points[e[0]], triangle.points[e[1]], triangle.points[e[2]]));
		}
		return Tiling(maxAngle, tilingAngleDegrees, maxTiling);
	}

	void SplitTriangle6Uniform(const GLTriangle6& triangle, Index n,
		ResizableArray<GLTriangle>& triangles, ResizableArray<GLLine>* edges)
	{
		n = EXUstd::Maximum((Index)1, n);
		std::array<float, 6> N, Nu, Nv;
		std::array<Float3, 6> nodeNormals;
		if (triangle.hasNormals) { Triangle6NodeNormals(triangle, nodeNormals); }

		//the vertices of the subdivision, row by row in v
		auto VertexIndex = [n](Index i, Index j) { return j * (n + 1) - (j * (j - 1)) / 2 + i; }; //i along u, j along v, i + j <= n
		ResizableArray<Float3> points((n + 1)*(n + 2) / 2);
		ResizableArray<Float3> normals((n + 1)*(n + 2) / 2);
		ResizableArray<Float4> colors((n + 1)*(n + 2) / 2);
		points.SetNumberOfItems((n + 1)*(n + 2) / 2);
		normals.SetNumberOfItems((n + 1)*(n + 2) / 2);
		colors.SetNumberOfItems((n + 1)*(n + 2) / 2);
		for (Index j = 0; j <= n; j++)
		{
			for (Index i = 0; i + j <= n; i++)
			{
				float u = (float)i / (float)n;
				float v = (float)j / (float)n;
				Triangle6ShapeFunctions(u, v, N, Nu, Nv);
				Float3 p(0.f), normal(0.f);
				Float4 color(0.f);
				for (Index k = 0; k < 6; k++)
				{
					p += N[k] * triangle.points[k];
					if (triangle.hasNormals) { normal += N[k] * nodeNormals[k]; }
					color += N[k] * triangle.colors[k];
				}
				if (triangle.hasNormals) { normal.NormalizeSafe(); }
				else { normal = Triangle6GeometricNormal(triangle, Nu, Nv); }
				for (Index c = 0; c < 3; c++) { color[c] = EXUstd::Clamp(color[c], 0.f, 1.f); }
				color[3] = triangle.colors[0][3]; //the alpha channel may carry a material index: not interpolated
				Index index = VertexIndex(i, j);
				points[index] = p;
				normals[index] = normal;
				colors[index] = color;
			}
		}

		GLTriangle flat;
		flat.itemID = triangle.itemID;
		flat.isFiniteElement = triangle.isFiniteElement;
		auto AddFlat = [&](Index a, Index b, Index c, GLhiddenEdges hiddenEdges)
		{
			flat.points = { points[a], points[b], points[c] };
			flat.normals = { normals[a], normals[b], normals[c] };
			flat.colors = { colors[a], colors[b], colors[c] };
			flat.hiddenEdges = hiddenEdges;
			triangles.Append(flat);
		};
		//the edges inside the triangle are hidden, those on its edges as the edges of the triangle
		auto Hidden = [&](bool onEdge, Index edge) { return (GLhiddenEdges)((!onEdge || (triangle.hiddenEdges & (1 << edge))) ? 1 : 0); };
		for (Index j = 0; j < n; j++)
		{
			for (Index i = 0; i + j < n; i++)
			{
				AddFlat(VertexIndex(i, j), VertexIndex(i + 1, j), VertexIndex(i, j + 1),
					Hidden(j == 0, 0) | (Hidden(i + j + 1 == n, 1) << 1) | (Hidden(i == 0, 2) << 2));
				if (i + j < n - 1) { AddFlat(VertexIndex(i + 1, j), VertexIndex(i + 1, j + 1), VertexIndex(i, j + 1), 7); }
			}
		}

		if (edges) //the three curved edges, split as the triangle, so that they lie on its boundary
		{
			const Index edgeNodes[3][3] = { {0, 1, 3}, {1, 2, 4}, {2, 0, 5} };
			GLLine3 edge;
			edge.itemID = triangle.itemID;
			for (Index e = 0; e < 3; e++)
			{
				if (triangle.hiddenEdges & (1 << e)) { continue; }
				for (Index k = 0; k < 3; k++)
				{
					edge.points[k] = triangle.points[edgeNodes[e][k]];
					edge.colors[k] = triangle.colors[edgeNodes[e][k]];
				}
				SplitLine3Uniform(edge, n, *edges);
			}
		}
	}

	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//the quadratic line (#2709)

	void SplitLine3Uniform(const GLLine3& line, Index n, ResizableArray<GLLine>& lines)
	{
		n = EXUstd::Maximum((Index)1, n);
		GLLine straight;
		straight.itemID = line.itemID;
		auto Evaluate = [&line](float s, Float3& p, Float4& color)
		{
			const float N[3] = { (1.f - s)*(1.f - 2.f*s), s*(2.f*s - 1.f), 4.f*s*(1.f - s) };
			p = N[0] * line.points[0] + N[1] * line.points[1] + N[2] * line.points[2];
			color = N[0] * line.colors[0] + N[1] * line.colors[1] + N[2] * line.colors[2];
			for (Index c = 0; c < 3; c++) { color[c] = EXUstd::Clamp(color[c], 0.f, 1.f); }
			color[3] = line.colors[0][3]; //not interpolated, as for the triangles
		};
		Evaluate(0.f, straight.point2, straight.color2);
		for (Index k = 1; k <= n; k++)
		{
			straight.point1 = straight.point2;
			straight.color1 = straight.color2;
			Evaluate((float)k / (float)n, straight.point2, straight.color2);
			lines.Append(straight);
		}
	}

	void SplitLine3(const GLLine3& line, float tilingAngleDegrees, Index maxTiling, ResizableArray<GLLine>& lines, Index minTiling)
	{
		//the tangents at the end points of p(s) = N0 p0 + N1 p1 + N2 m
		SplitLine3Uniform(line, Tiling(QuadraticCurveAngleDegrees(line.points[0], line.points[1], line.points[2]), tilingAngleDegrees, maxTiling, minTiling), lines);
	}

	void SplitLines3(const ResizableArray<GLLine3>& lines3, const VisualizationSettings& visualizationSettings,
		ResizableArray<GLLine>& lines)
	{
		lines.SetNumberOfItems(0);
		const Index contourTiling = ContourMinTiling(visualizationSettings);
		for (const GLLine3& line : lines3)
		{
			SplitLine3(line, visualizationSettings.openGL.advanced.curvedTriangleTilingAngle,
				visualizationSettings.openGL.advanced.curvedTriangleMaxTiling, lines, IsContourColor(line.colors[0]) ? contourTiling : 1);
		}
	}

	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//! copy bodyGraphicsData (of body) into global graphicsData (of system)
	//! the contour color of a point of a body that moves rigidly (#2709): locPoint in the body frame, point its current
	//! position; the values as AddBodyGraphicsDataColored computes them for its flat triangles
	inline void ContourColorOfBodyPoint(const Float3& locPoint, const Float3& point, const Float3& position, const Matrix3DF& rotation,
		const Float3& refPosition, const Matrix3DF& refRotation, const Float3& velocity, const Float3& angularVelocity, bool applyRotation,
		const VisualizationSettings& visualizationSettings, Float4& color)
	{
		Float3 value;
		Float3 pRef;
		switch (visualizationSettings.contour.outputVariable)
		{
		case OutputVariableType::Position: value = point; break;
		case OutputVariableType::Displacement: //the reference position of this point of the body, also without rotation (#2877)
			EXUmath::RigidBodyTransformation(refRotation, refPosition, locPoint, pRef); value = point - pRef;
			break;
		case OutputVariableType::Velocity:
			value = applyRotation ? velocity + angularVelocity.CrossProduct(rotation * locPoint) : velocity; break;
		case OutputVariableType::VelocityLocal:
			value = applyRotation ? (velocity + angularVelocity.CrossProduct(rotation * locPoint)) * rotation : velocity; break;
		case OutputVariableType::AngularVelocity:
			if (applyRotation) { value = angularVelocity; } else { value.SetAll(0); }
			break;
		case OutputVariableType::AngularVelocityLocal:
			if (applyRotation) { value = angularVelocity * rotation; } else { value.SetAll(0); }
			break;
		default: value.SetAll(0); break;
		}
		EXUvis::ComputeContourColor(value, visualizationSettings.contour.outputVariable, visualizationSettings.contour.outputVariableComponent, color);
	}

	//! the triangles of body graphics, moved to the position and rotation of the body
	template<class TTriangle>
	void AppendMovedTriangles(const ResizableArray<TTriangle>& source, ResizableArray<TTriangle>& target, bool applyRotation,
		const Float3& position, const Matrix3DF& rotation, Index itemID)
	{
		for (const TTriangle& item : source) { target.Append(MovedTriangle(item, applyRotation, position, rotation, itemID)); }
	}

	void AddMeshFace(Index nFaceNodes, const Vector3D* points, const Float4* colors, GraphicsData& graphicsData, Index itemID,
		GLisFiniteElement isFiniteElement)
	{
		CHECKandTHROW(nFaceNodes == 3 || nFaceNodes == 4 || nFaceNodes == 6 || nFaceNodes == 8, "AddMeshFace: a face has 3, 4, 6 or 8 nodes");
		const GLhiddenEdges hiddenEdge2 = 1 << 2, hiddenEdge0 = 1 << 0; //the diagonal 0-2: the edge 2 of the first triangle, the edge 0 of the second
		if (nFaceNodes == 3 || nFaceNodes == 4)
		{
			Index first = graphicsData.AddTriangle(std::array<Vector3D, 3>({ points[0], points[1], points[2] }),
				std::array<Float4, 3>({ colors[0], colors[1], colors[2] }), itemID, isFiniteElement);
			if (nFaceNodes == 4)
			{
				graphicsData.glTriangles[first].hiddenEdges = hiddenEdge2;
				Index second = graphicsData.AddTriangle(std::array<Vector3D, 3>({ points[0], points[2], points[3] }),
					std::array<Float4, 3>({ colors[0], colors[2], colors[3] }), itemID, isFiniteElement);
				graphicsData.glTriangles[second].hiddenEdges = hiddenEdge0;
			}
			return;
		}
		GLTriangle6 trig6;
		trig6.itemID = itemID;
		trig6.hasNormals = false; //the normals of the geometry, computed by the split
		trig6.isFiniteElement = isFiniteElement;
		auto AddTriangle6 = [&](const std::array<const Vector3D*, 6>& nodes, const std::array<const Float4*, 6>& nodeColors, GLhiddenEdges hiddenEdges)
		{
			for (Index j = 0; j < 6; j++)
			{
				trig6.points[j] = Float3({ (float)(*nodes[j])[0], (float)(*nodes[j])[1], (float)(*nodes[j])[2] });
				trig6.normals[j] = Float3({ 0.f, 0.f, 0.f });
				trig6.colors[j] = *nodeColors[j];
			}
			trig6.hiddenEdges = hiddenEdges;
			graphicsData.glTriangles6.Append(trig6);
		};
		const Vector3D* p = points;
		const Float4* c = colors;
		if (nFaceNodes == 6)
		{
			AddTriangle6({ &p[0], &p[1], &p[2], &p[3], &p[4], &p[5] }, { &c[0], &c[1], &c[2], &c[3], &c[4], &c[5] }, 0);
			return;
		}
		//the serendipity face at its centre: N = -1/4 at the corners, 1/2 at the mid nodes
		Vector3D centre = -0.25 * (p[0] + p[1] + p[2] + p[3]) + 0.5 * (p[4] + p[5] + p[6] + p[7]);
		//a contour color holds the raw value, normalized later: not clamped (#4021)
		Float4 centreColor = c[0];
		const bool contour = c[0][3] == VisualizationSystem::GetContourPlotFlag();
		for (Index k = 0; k < 3; k++)
		{
			float value = -0.25f * (c[0][k] + c[1][k] + c[2][k] + c[3][k]) + 0.5f * (c[4][k] + c[5][k] + c[6][k] + c[7][k]);
			centreColor[k] = contour ? value : EXUstd::Clamp(value, 0.f, 1.f);
		}
		AddTriangle6({ &p[0], &p[1], &p[2], &p[4], &p[5], &centre }, { &c[0], &c[1], &c[2], &c[4], &c[5], &centreColor }, hiddenEdge2);
		AddTriangle6({ &p[0], &p[2], &p[3], &centre, &p[6], &p[7] }, { &c[0], &c[2], &c[3], &centreColor, &c[6], &c[7] }, hiddenEdge0);
	}

	void AddBodyGraphicsDataColored(const BodyGraphicsData& bodyGraphicsData, GraphicsData& graphicsData,
		const Float3& position,const Matrix3DF& rotation, const Float3& refPosition, const Matrix3DF& refRotation, const Float3& velocity, const Float3& angularVelocity,
		Index itemID, const VisualizationSettings& visualizationSettings, bool contourColor)
	{
		bool applyRotation = !IsIdentityRotation(rotation);
		const GraphicsMesh& mesh = bodyGraphicsData.Mesh();

		for (GLLine item : mesh.glLines) //copy objects, because we also need the transformed objects
		{
			item.itemID = itemID;
			if (applyRotation)
			{
				EXUmath::RigidBodyTransformation(rotation, position, item.point1, item.point1);
				EXUmath::RigidBodyTransformation(rotation, position, item.point2, item.point2);
			}
			else
			{
				item.point1 += position;
				item.point2 += position;
			}
			graphicsData.glLines.Append(item);
		}

		for (GLCircleXY item : mesh.glCirclesXY) //copy objects
		{
			item.itemID = itemID;
			if (applyRotation)
			{
				EXUmath::RigidBodyTransformation(rotation, position, item.point, item.point);
			}
			else
			{
				item.point += position;
			}
			graphicsData.glCirclesXY.Append(item);
		}

		for (GLSphere item : mesh.glSpheres) //copy objects; the radius does not change (#2709)
		{
			item.itemID = itemID;
			Float3 locPoint = item.point;
			if (applyRotation)
			{
				EXUmath::RigidBodyTransformation(rotation, position, item.point, item.point);
			}
			else
			{
				item.point += position;
			}
			//one color for the sphere, the one of its center (#2877)
			if (contourColor) { ContourColorOfBodyPoint(locPoint, item.point, position, rotation, refPosition, refRotation, velocity, angularVelocity, applyRotation, visualizationSettings, item.color); }
			graphicsData.glSpheres.Append(item);
		}

		for (GLTriangle6 item : mesh.glTriangles6) //copy objects (#2709)
		{
			item.itemID = itemID;
			for (Index i = 0; i < 6; i++)
			{
				Float3 locPoint = item.points[i];
				if (applyRotation)
				{
					EXUmath::RigidBodyTransformation(rotation, position, item.points[i], item.points[i]);
					item.normals[i] = rotation * item.normals[i];
				}
				else { item.points[i] += position; }
				if (contourColor) { ContourColorOfBodyPoint(locPoint, item.points[i], position, rotation, refPosition, refRotation, velocity, angularVelocity, applyRotation, visualizationSettings, item.colors[i]); }
			}
			graphicsData.glTriangles6.Append(item);
		}

		for (GLLine3 item : mesh.glLines3) //copy objects (#2709)
		{
			item.itemID = itemID;
			for (Float3& point : item.points)
			{
				if (applyRotation) { EXUmath::RigidBodyTransformation(rotation, position, point, point); }
				else { point += position; }
			}
			graphicsData.glLines3.Append(item);
		}

		for (GLText item : mesh.glTexts) //copy objects, the text into the arena of graphicsData
		{
			item.itemID = itemID;
			if (applyRotation)
			{
				EXUmath::RigidBodyTransformation(rotation, position, item.point, item.point);
			}
			else
			{
				item.point += position;
			}

			item.textOffset = graphicsData.textArena.Add(mesh.TextOf(item));
			graphicsData.glTexts.Append(item);
		}

		if (!contourColor)
		{
			AppendMovedTriangles(mesh.glTriangles, graphicsData.glTriangles, applyRotation, position, rotation, itemID);
			AppendMovedTriangles(mesh.glTexturedTriangles, graphicsData.glTexturedTriangles, applyRotation, position, rotation, itemID);
		}
		else
		{
			OutputVariableType outputVariable = visualizationSettings.contour.outputVariable;
			Index outputVariableComponent = visualizationSettings.contour.outputVariableComponent;
			//Float4 currentColor(defaultColorBlue4);
			Float3 value; //this is the computed value per triangle vertex (node)
			Float3 pRef;

			//the textured triangles with the contour colors instead of their texture (#3030)
			Index nTriangles = mesh.glTriangles.NumberOfItems();
			for (Index iItem = 0; iItem < nTriangles + mesh.glTexturedTriangles.NumberOfItems(); iItem++)
			{
				GLTriangle item = iItem < nTriangles ? mesh.glTriangles[iItem]
					: (const GLTriangle&)mesh.glTexturedTriangles[iItem - nTriangles]; //copy objects, then modify some data
				item.itemID = itemID;
				if (applyRotation)
				{
					for (Index i = 0; i < 3; i++)
					{
						Float3 locPoint = item.points[i];
						EXUmath::RigidBodyTransformation(rotation, position, locPoint, item.points[i]);
						item.normals[i] = rotation * item.normals[i];

						switch (outputVariable)
						{
						case OutputVariableType::Position:
							value = item.points[i];
							break;
						case OutputVariableType::Displacement:
						{
							//reference rotation may be different from zero!
							EXUmath::RigidBodyTransformation(refRotation, refPosition, locPoint, pRef);
							value = item.points[i] - pRef;
							break;
						}
						case OutputVariableType::DisplacementLocal:
						{
							value.SetAll(0);
							break;
						}
						case OutputVariableType::Velocity:
						{
							//reference rotation may be different from zero!
							value = velocity + angularVelocity.CrossProduct(rotation*locPoint);
							break;
						}
						case OutputVariableType::VelocityLocal:
						{
							//reference rotation may be different from zero!
							value = (velocity + (angularVelocity).CrossProduct(rotation*locPoint))*rotation; //this is (A^T * v)
							break;
						}
						case OutputVariableType::AngularVelocity:
						{
							value = angularVelocity;
							break;
						}
						case OutputVariableType::AngularVelocityLocal:
						{
							value = angularVelocity * rotation;
							break;
						}
						default:
							value.SetAll(0);
							break;
						}
						EXUvis::ComputeContourColor(value, outputVariable, outputVariableComponent, item.colors[i]);
					}
				}
				else //without rotation
				{
					for (Index i = 0; i < 3; i++)
					{
						Float3 locPoint = item.points[i];
						item.points[i] += position;
						switch (outputVariable)
						{
						case OutputVariableType::Position:
							value = item.points[i];
							break;
						case OutputVariableType::Displacement: //the reference position of this point; it was the body's (#2877)
							EXUmath::RigidBodyTransformation(refRotation, refPosition, locPoint, pRef);
							value = item.points[i] - pRef;
							break;
						case OutputVariableType::DisplacementLocal:
							value.SetAll(0);
							break;
						case OutputVariableType::Velocity:
						{
							value = velocity; //no rotation
							break;
						}
						case OutputVariableType::VelocityLocal:
						{
							value = velocity; //no rotation
							break;
						}
						case OutputVariableType::AngularVelocity:
							value.SetAll(0);
							break;
						case OutputVariableType::AngularVelocityLocal:
							value.SetAll(0);
							break;
						default:
							value.SetAll(0);
							break;
						}
						EXUvis::ComputeContourColor(value, outputVariable, outputVariableComponent, item.colors[i]);
					}
				}
				graphicsData.glTriangles.Append(item);
			}
		}

	}

	//! copy bodyGraphicsData (of body) into global graphicsData (of system)
	void AddBodyGraphicsData(const BodyGraphicsData& bodyGraphicsData, GraphicsData& graphicsData, const Float3& position,
		const Matrix3DF& rotation, Index itemID)
	{
		bool applyRotation = !IsIdentityRotation(rotation);
		const GraphicsMesh& mesh = bodyGraphicsData.Mesh();

		for (GLLine item : mesh.glLines) //copy objects, because we also need the transformed objects
		{
			item.itemID = itemID;
			if (applyRotation)
			{
				EXUmath::RigidBodyTransformation(rotation, position, item.point1, item.point1);
				EXUmath::RigidBodyTransformation(rotation, position, item.point2, item.point2);
			}
			else
			{
				item.point1 += position;
				item.point2 += position;
			}
			graphicsData.glLines.Append(item);
		}

		for (GLCircleXY item : mesh.glCirclesXY) //copy objects
		{
			item.itemID = itemID;
			if (applyRotation)
			{
				EXUmath::RigidBodyTransformation(rotation, position, item.point, item.point);
			}
			else
			{
				item.point += position;
			}
			graphicsData.glCirclesXY.Append(item);
		}

		for (GLSphere item : mesh.glSpheres) //copy objects; the radius does not change (#2709)
		{
			item.itemID = itemID;
			if (applyRotation)
			{
				EXUmath::RigidBodyTransformation(rotation, position, item.point, item.point);
			}
			else
			{
				item.point += position;
			}
			graphicsData.glSpheres.Append(item);
		}

		for (GLTriangle6 item : mesh.glTriangles6) //copy objects (#2709)
		{
			item.itemID = itemID;
			for (Index i = 0; i < 6; i++)
			{
				if (applyRotation)
				{
					EXUmath::RigidBodyTransformation(rotation, position, item.points[i], item.points[i]);
					item.normals[i] = rotation * item.normals[i];
				}
				else { item.points[i] += position; }
			}
			graphicsData.glTriangles6.Append(item);
		}

		for (GLLine3 item : mesh.glLines3) //copy objects (#2709)
		{
			item.itemID = itemID;
			for (Float3& point : item.points)
			{
				if (applyRotation) { EXUmath::RigidBodyTransformation(rotation, position, point, point); }
				else { point += position; }
			}
			graphicsData.glLines3.Append(item);
		}

		for (GLText item : mesh.glTexts) //copy objects, the text into the arena of graphicsData
		{
			item.itemID = itemID;
			if (applyRotation)
			{
				EXUmath::RigidBodyTransformation(rotation, position, item.point, item.point);
			}
			else
			{
				item.point += position;
			}

			item.textOffset = graphicsData.textArena.Add(mesh.TextOf(item));
			graphicsData.glTexts.Append(item);
		}

		if (pySpecial.renderer.useMeshInstances && !mesh.transient && mesh.glTriangles.NumberOfItems() != 0)
		{	//the triangles as an instance of the mesh (#4179): nothing copied, the legacy renderer draws a display list
			graphicsData.AddInstance(bodyGraphicsData.MeshPointer(), position, rotation, applyRotation, itemID);
		}
		else
		{
			AppendMovedTriangles(mesh.glTriangles, graphicsData.glTriangles, applyRotation, position, rotation, itemID);
		}
		AppendMovedTriangles(mesh.glTexturedTriangles, graphicsData.glTexturedTriangles, applyRotation, position, rotation, itemID);
	}

	void FlattenInstancesIfNeeded(GraphicsData& graphicsData)
	{
		if (graphicsData.instancesFlattened) { return; }
		graphicsData.LockData(); //against another reader that flattens the same data
		if (!graphicsData.instancesFlattened)
		{
			graphicsData.instanceTriangles.SetNumberOfItems(0);
			for (GLInstance& instance : graphicsData.glInstances)
			{
				instance.flattenedOffset = graphicsData.instanceTriangles.NumberOfItems();
				for (const GLTriangle& trig : instance.mesh->glTriangles) { graphicsData.instanceTriangles.Append(MovedTriangle(trig, instance)); }
			}
			graphicsData.instancesFlattened = true;
		}
		graphicsData.ClearLock();
	}

	//! the triangles of body graphics, every point mapped, the normals from the mapped points (#3064)
	template<class TTriangle>
	void AppendMappedTriangles(const ResizableArray<TTriangle>& source, ResizableArray<TTriangle>& target,
		const std::function<Float3(const Float3&)>& map, Index itemID)
	{
		for (TTriangle item : source) //copy objects
		{
			item.itemID = itemID;
			for (Float3& point : item.points) { point = map(point); }
			ComputeTriangleNormals(item.points, item.normals);
			target.Append(item);
		}
	}

	void AddBodyGraphicsDataMapped(const BodyGraphicsData& bodyGraphicsData, GraphicsData& graphicsData,
		const std::function<Float3(const Float3&)>& map, Index itemID)
	{
		const GraphicsMesh& mesh = bodyGraphicsData.Mesh();
		for (GLLine item : mesh.glLines)
		{
			item.itemID = itemID;
			item.point1 = map(item.point1);
			item.point2 = map(item.point2);
			graphicsData.glLines.Append(item);
		}
		for (GLCircleXY item : mesh.glCirclesXY)
		{
			item.itemID = itemID;
			item.point = map(item.point);
			graphicsData.glCirclesXY.Append(item);
		}
		for (GLSphere item : mesh.glSpheres)
		{
			item.itemID = itemID;
			item.point = map(item.point);
			graphicsData.glSpheres.Append(item);
		}
		for (GLTriangle6 item : mesh.glTriangles6) //the normals of the mapped geometry, computed by the split
		{
			item.itemID = itemID;
			for (Float3& point : item.points) { point = map(point); }
			for (Float3& normal : item.normals) { normal = Float3(0.f); }
			item.hasNormals = false;
			graphicsData.glTriangles6.Append(item);
		}
		for (GLLine3 item : mesh.glLines3)
		{
			item.itemID = itemID;
			for (Float3& point : item.points) { point = map(point); }
			graphicsData.glLines3.Append(item);
		}
		for (GLText item : mesh.glTexts) //copy objects, the text into the arena of graphicsData
		{
			item.itemID = itemID;
			item.point = map(item.point);
			item.textOffset = graphicsData.textArena.Add(mesh.TextOf(item));
			graphicsData.glTexts.Append(item);
		}
		AppendMappedTriangles(mesh.glTriangles, graphicsData.glTriangles, map, itemID);
		AppendMappedTriangles(mesh.glTexturedTriangles, graphicsData.glTexturedTriangles, map, itemID);
	}

	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//! draw a simple spring in 2D with given endpoints p0,p1 a width, a (normalized) normal vector for the width drawing and number of spring points numberOfPoints
	void DrawSpring2D(const Vector3D& p0, const Vector3D& p1, const Vector3D& vN, Index numberOfPoints, Real halfWidth, const Float4& color, 
		GraphicsData& graphicsData, Index itemID)
	{
		//2D drawing in XY plane
		Vector3D v0 = p1 - p0;

		Real L = v0.GetL2Norm(); //length of spring
		Real d = L / (Real)numberOfPoints; //split spring into pieces: shaft, (n-2) parts, end
		if (L != 0.f) { v0 /= L; }

		Vector3D pLast; //for last drawn point
		for (Index i = 0; i <= numberOfPoints; i++)
		{
			Vector3D pAct = p0 + v0 * (float)i*d;
			Real sign = (Real)(i % 2); //sign
			if (i > 1 && i < numberOfPoints - 1) { pAct += halfWidth * (sign*2.f - 1.f)* vN; }

			if (i > 0)
			{
				graphicsData.AddLine(pLast, pAct, color, color, itemID);
			}

			pLast = pAct;
		}

	}

	//! draw a spring in 3D with given endpoints p0,p1, a width, windings and tiling
	void DrawSpring(const Vector3D& p0, const Vector3D& p1, Index numberOfWindings, Index nTilesPerWinding,
		Real radius, const Float4& color, GraphicsData& graphicsData, Index itemID, Real wireRadius, Index nTilesWire)
	{
		Vector3D v0 = p1 - p0;

		Real L = v0.GetL2Norm(); //length of spring
		Real d = L / (Real)numberOfWindings; //split spring into pieces: shaft, (n-2) parts, end
		if (L != 0.f)
		{
			v0 /= L;
			Vector3D n1, n2;
			EXUmath::ComputeOrthogonalBasisVectors(v0, n1, n2, true);

			std::vector<Vector3D> points;
			points.push_back(p0);
			for (Index i = 0; i < numberOfWindings; i++)
			{
				for (Index j = 0; j < nTilesPerWinding; j++)
				{
					Real phi = 2 * EXUstd::pi * j / (Real)nTilesPerWinding;
					points.push_back(p0 + d * ((Real)i + j / (Real)nTilesPerWinding)*v0 + radius*sin(phi)*n1 + radius*cos(phi)*n2);
				}
			}
			points.push_back(p1);

			if (wireRadius > 0.)
			{
				DrawTube(points, wireRadius, color, graphicsData, itemID, nTilesWire);
			}
			else
			{
				for (size_t i = 1; i < points.size(); i++)
				{
					graphicsData.AddLine(points[i - 1], points[i], color, color, itemID);
				}
			}
		}
	}

	void DrawConnectorSpring(const Vector3D& p0, const Vector3D& p1, Real radius, const Float4& color, GraphicsData& graphicsData,
		Index itemID, const VisualizationSettings& visualizationSettings)
	{
		const VSettingsConnectors& connectors = visualizationSettings.connectors;
		DrawSpring(p0, p1, connectors.springNumberOfWindings, connectors.curveTiling, radius, color, graphicsData, itemID,
			connectors.drawSimplified ? 0. : 0.1 * radius, visualizationSettings.general.cylinderTiling);
	}

	void DrawTube(const std::vector<Vector3D>& points, Real radius, const Float4& color, GraphicsData& graphicsData, Index itemID,
		Index nTiles, bool closeEnds)
	{
		if (nTiles < 3) { nTiles = 3; }
		if (radius <= 0.) { return; }

		//the points without the ones that coincide with their predecessor: a segment needs a direction
		std::vector<Vector3D> p;
		for (const Vector3D& point : points)
		{
			if (p.size() == 0 || (point - p.back()).GetL2Norm() > 1e-6 * radius) { p.push_back(point); }
		}
		Index n = (Index)p.size();
		if (n < 2) { return; }

		std::array<Vector3D, 3> trigPoints;
		std::array<Vector3D, 3> normals;
		std::array<Float4, 3> colors = { {color,color,color} };

		//the ring of the previous point: its vertices and their (radial) normals
		std::vector<Vector3D> ring0(nTiles), ring1(nTiles), normal0(nTiles), normal1(nTiles);
		Vector3D n1, n2; //basis of the ring plane, carried from point to point
		for (Index i = 0; i < n; i++)
		{
			//the direction at the point: the mean of the directions of its segments
			Vector3D direction;
			if (i == 0) { direction = p[1] - p[0]; }
			else if (i == n - 1) { direction = p[n - 1] - p[n - 2]; }
			else
			{
				Vector3D s0 = p[i] - p[i - 1];
				Vector3D s1 = p[i + 1] - p[i];
				s0.Normalize();
				s1.Normalize();
				direction = s0 + s1;
				if (direction.GetL2Norm() < 1e-8) { direction = s1; } //the curve turns back
			}
			direction.Normalize();

			if (i == 0) { EXUmath::ComputeOrthogonalBasisVectors(direction, n1, n2, true); }
			else
			{
				//no twist: the previous n1 projected into the new ring plane
				n1 -= (n1 * direction) * direction;
				if (n1.GetL2Norm() < 1e-8) { EXUmath::ComputeOrthogonalBasisVectors(direction, n1, n2, true); }
				n1.Normalize();
				n2 = direction.CrossProduct(n1);
			}

			for (Index k = 0; k < nTiles; k++)
			{
				Real phi = 2. * EXUstd::pi * k / (Real)nTiles;
				normal1[k] = sin(phi) * n1 + cos(phi) * n2;
				ring1[k] = p[i] + radius * normal1[k];
			}

			if (i != 0)
			{
				for (Index k = 0; k < nTiles; k++)
				{
					Index k1 = (k + 1) % nTiles;
					trigPoints = { ring0[k], ring1[k1], ring1[k] };
					normals = { normal0[k], normal1[k1], normal1[k] };
					graphicsData.AddTriangle(trigPoints, normals, colors, itemID);
					trigPoints = { ring0[k], ring0[k1], ring1[k1] };
					normals = { normal0[k], normal0[k1], normal1[k1] };
					graphicsData.AddTriangle(trigPoints, normals, colors, itemID);
				}
			}

			if (closeEnds && (i == 0 || i == n - 1))
			{
				Vector3D faceNormal = (i == 0) ? -direction : direction;
				normals = { faceNormal, faceNormal, faceNormal };
				for (Index k = 0; k < nTiles; k++)
				{
					Index k1 = (k + 1) % nTiles;
					if (i == 0) { trigPoints = { p[i], ring1[k1], ring1[k] }; }
					else { trigPoints = { p[i], ring1[k], ring1[k1] }; }
					graphicsData.AddTriangle(trigPoints, normals, colors, itemID);
				}
			}
			std::swap(ring0, ring1);
			std::swap(normal0, normal1);
		}
	}

	////! draw number for item at selected position and with label, such as 'N' for nodes, etc.
	//void DrawItemNumberWithoutID(const Float3& pos, VisualizationSystem* vSystem, Index itemNumber, const char* label, const Float4& color)
	//{
	//	float offx = 0.25f; //in text coordinates, relative to textsize
	//	float offy = 0.25f; //in text coordinates, relative to textsize
	//	float textSize = 0.f; //use default value
	//	vSystem->graphicsData.AddText(pos, color, label + EXUstd::ToString(itemNumber), textSize, offx, offy, Index2ItemID(-1, ItemType::_None, 0));
	//}

	//! draw number for item at selected position and with label, such as 'N' for nodes, etc.
	void DrawItemNumber(const Float3& pos, VisualizationSystem* vSystem, Index itemID, const char* label, const Float4& color)
	{
		float offx = 0.25f; //in text coordinates, relative to textsize
		float offy = 0.25f; //in text coordinates, relative to textsize
		float textSize = 0.f; //use default value
		Index itemNumber;
		ItemType itemType;
		Index mbsNumber;
		ItemID2IndexType(itemID, itemNumber, itemType, mbsNumber);
        //Float4 colorAlt = color;
        //if (colorAlt[0] + colorAlt[1] + colorAlt[2] > 0.7)
        //{
        //    colorAlt[0] *= 0.5f; //make this color slightly darker
        //    colorAlt[1] *= 0.5f;
        //    colorAlt[2] *= 0.5f;
        //}
        //else
        //{
        //    colorAlt[0] += 0.3f; //make lighter (this will always work
        //    colorAlt[1] += 0.3f;
        //    colorAlt[2] += 0.3f;
        //}
        vSystem->graphicsData.AddText(pos, EXUvis::AltColor(color), label + EXUstd::ToString(itemNumber), textSize, offx, offy, itemID);
	}


	//! add a 3D circle to graphicsData with reference point (pMid) and rotation matrix rot, which serves as a transformation;
	//! points for circles are computed in x/y plane and hereafter rotated by rotation matrix rot
	void DrawCircle(const Vector3D& pMid, const Matrix3D& rot, Real radius, const Float4& color, GraphicsData& graphicsData, Index itemID, Index nTiles)
	{
		if (nTiles < 2) { nTiles = 2; } //less than 2 tiles makes no sense
		if (radius <= 0.) { return; } //just a line

		Real fact = (Real)(nTiles - 1) / (2.*EXUstd::pi);
		for (Index i = 0; i < nTiles+1; i++)
		{
			Real phi0 = i / fact;
			Real phi1 = (i + 1) / fact;

			Real x0 = radius*sin(phi0);
			Real y0 = radius * cos(phi0);
			Real x1 = radius * sin(phi1);
			Real y1 = radius * cos(phi1);

			graphicsData.AddLine(pMid + rot * Vector3D({ x0,y0,0. }), pMid + rot * Vector3D({ x1,y1,0. }), color, color, itemID);
		}
	}


	//! add a cylinder to graphicsData with reference point (pAxis0), axis vector (vAxis) and radius using triangle representation
	//! angleRange is used to draw only part of the cylinder; 
	//! if lastFace=true, a closing face is drawn in case of limited angle; 
	//! cutPlain=true: a plain cut through cylinder is made; false: draw the cake shape ...
	//! innerRadius: if > 0, then this is a cylinder with a hole
	//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//the shared unit meshes of the small shapes (#4185): a cylinder and a cone along z with the radius 1 and the length 1,
	//the cube of side 1 about the origin, built by the tessellation below the first time a tiling is asked for and kept
	//for the process (their display lists are keyed by the mesh); a shape is an instance of its unit mesh with the
	//scaling, the rotation and the color of the shape - nothing is tessellated or copied in an update. The rotation
	//takes the basis of ComputeOrthogonalBasisVectors(z) to the basis of the axis of the shape, so the triangles are those
	//of the direct tessellation to round-off
	static std::mutex unitMeshMutex;
	static std::map<Index, std::shared_ptr<const GraphicsMesh>> unitCylinders;
	static std::map<Index, std::shared_ptr<const GraphicsMesh>> unitCones;
	static std::shared_ptr<const GraphicsMesh> unitCube;
	static const Vector3D unitAxis({ 0., 0., 1. });
	static const Float4 unitColor({ 1.f, 1.f, 1.f, 1.f });

	//! the unit meshes are used: the switch, and only for a data whose readers know the instances (the build of a
	//! system; not an overlay or the temporary data of BuildUnitMesh, read as triangles only)
	static bool UseUnitMeshes(const GraphicsData& graphicsData) { return pySpecial.renderer.useMeshInstances && graphicsData.acceptsInstances; }

	//! a unit mesh from the tessellation draw(graphicsData), under the mutex
	static std::shared_ptr<const GraphicsMesh> BuildUnitMesh(const std::function<void(GraphicsData&)>& draw)
	{
		GraphicsData data; //accepts no instances: the tessellation itself
		draw(data);
		std::shared_ptr<GraphicsMesh> mesh = std::make_shared<GraphicsMesh>(false); //not counted: numberOfMeshes counts the meshes of the items, as for the shared empty mesh
		mesh->glTriangles = data.glTriangles;
		mesh->uniformColor = true;
		return mesh;
	}

	static std::shared_ptr<const GraphicsMesh> UnitCylinderMesh(Index nTiles)
	{
		std::lock_guard<std::mutex> lock(unitMeshMutex);
		std::shared_ptr<const GraphicsMesh>& mesh = unitCylinders[nTiles];
		if (!mesh) { mesh = BuildUnitMesh([nTiles](GraphicsData& data) { DrawCylinder(Vector3D(0.), unitAxis, 1., unitColor, data, 0, nTiles); }); }
		return mesh;
	}

	static std::shared_ptr<const GraphicsMesh> UnitConeMesh(Index nTiles)
	{
		std::lock_guard<std::mutex> lock(unitMeshMutex);
		std::shared_ptr<const GraphicsMesh>& mesh = unitCones[nTiles];
		if (!mesh) { mesh = BuildUnitMesh([nTiles](GraphicsData& data) { DrawCone(Vector3D(0.), unitAxis, 1., unitColor, data, 0, nTiles); }); }
		return mesh;
	}

	static std::shared_ptr<const GraphicsMesh> UnitCubeMesh()
	{
		std::lock_guard<std::mutex> lock(unitMeshMutex);
		if (!unitCube) { unitCube = BuildUnitMesh([](GraphicsData& data) { DrawOrthoCube(Vector3D(0.), Vector3D(1.), unitColor, data, 0); }); }
		return unitCube;
	}

	//! the rotation that takes the unit shape along z, tessellated in the basis of ComputeOrthogonalBasisVectors(z), to
	//! the axis vAxis and its basis
	static Matrix3DF UnitShapeRotation(const Vector3D& vAxis)
	{
		Vector3D axis = vAxis;
		axis.Normalize();
		Vector3D n1, n2, u1, u2;
		EXUmath::ComputeOrthogonalBasisVectors(vAxis, n1, n2, false);
		EXUmath::ComputeOrthogonalBasisVectors(unitAxis, u1, u2, true);
		const Vector3D* shape[3] = { &n1, &n2, &axis }; //the columns of the basis of the shape
		const Vector3D* unit[3] = { &u1, &u2, &unitAxis }; //of the unit shape
		Matrix3DF rotation(3, 3); //shape * unit^T
		for (Index i = 0; i < 3; i++)
		{
			for (Index j = 0; j < 3; j++)
			{
				Real value = 0.;
				for (Index k = 0; k < 3; k++) { value += (*shape[k])[i] * (*unit[k])[j]; }
				rotation(i, j) = (float)value;
			}
		}
		return rotation;
	}

	inline Float3 ToFloat3(const Vector3D& v) { return Float3({ (float)v[0], (float)v[1], (float)v[2] }); }
	//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

	void DrawCylinder(const Vector3D& pAxis0, const Vector3D& vAxis, Real radius, const Float4& color, GraphicsData& graphicsData, Index itemID,
		Index nTiles, Real innerRadius, Vector2D angleRange, bool lastFace, bool cutPlain, bool drawSmooth, Real radiusEnd)
	{
		if (nTiles < 2) { nTiles = 2; } //less than 2 tiles makes no sense
		if (radius <= 0.) { return; } //just a line
		if (radiusEnd < 0.) { radiusEnd = radius; } //a cylinder; else a truncated cone with radiusEnd at pAxis0+vAxis
		if (vAxis.GetL2NormSquared() == 0.) { return; } //too short

		//a plain smooth cylinder as an instance of the unit cylinder (#4185)
		if (UseUnitMeshes(graphicsData) && innerRadius == 0. && radiusEnd == radius && drawSmooth && angleRange[0] == 0. && angleRange[1] == 2. * EXUstd::pi)
		{
			graphicsData.AddInstance(UnitCylinderMesh(nTiles), ToFloat3(pAxis0), UnitShapeRotation(vAxis), true,
				Float3({ (float)radius, (float)radius, (float)vAxis.GetL2Norm() }), color, itemID);
			return;
		}

		//create points at left and right face
		//points0 = copy.deepcopy(pAxis) #[pAxis[0], pAxis[1], pAxis[2]] #avoid change of pAxis
		Vector3D pAxis1 = pAxis0 + vAxis;

		Vector3D basisN1, basisN2;
		EXUmath::ComputeOrthogonalBasisVectors(vAxis, basisN1, basisN2, false);

		//#create normals at left and right face(pointing inwards)
		Real alpha = angleRange[1] - angleRange[0]; //angular range
		Real alpha0 = angleRange[0];

		Real fact = (Real)nTiles; //#create correct part of cylinder (closed/not closed
		if (alpha < 2.*EXUstd::pi) { fact = (Real)(nTiles - 1); }

		std::array<Vector3D, 3> points;
		std::array<Vector3D, 3> normals;
		std::array<Float4, 3> colors = { {color,color,color} }; //std::array has no real initializer list==>use {{}}; all triangles have same color

		//each triangle with the winding that agrees with its outward normal, as the triangles of exudyn.graphics (#3330)
		auto AddOutward = [&](const std::array<Vector3D, 3>& p, const std::array<Vector3D, 3>& n)
		{
			graphicsData.AddTriangle(std::array<Vector3D, 3>({ p[0], p[2], p[1] }), std::array<Vector3D, 3>({ n[0], n[2], n[1] }), colors, itemID);
		};

		Vector3D nF1 = vAxis;
		nF1.Normalize();
		const Vector3D nF1Axis = nF1;

#ifdef FLIP_NORMALS
		nF1 = -nF1;
#endif

		std::array<Vector3D, 3> normalsFace1 = { { nF1,nF1,nF1 } };
		nF1 = -nF1;
		std::array<Vector3D, 3> normalsFace0 = { { nF1,nF1,nF1 } };
		Vector3D n0(0);
		Vector3D n1(0);


		for (Index i = 0; i < nTiles; i++)
		{
			Real phi0 = alpha0 + i * alpha / fact;
			Real phi1 = alpha0 + (i+1) * alpha / fact;

			Real x0 = sin(phi0);
			Real y0 = cos(phi0);
			Real x1 = sin(phi1);
			Real y1 = cos(phi1);
			Vector3D vv0 = x0 * basisN1 + y0 * basisN2;
			Vector3D vv1 = x1 * basisN1 + y1 * basisN2;
			Vector3D pzL0 = pAxis0 + radius * vv0;
			Vector3D pzL1 = pAxis0 + radius * vv1;
			Vector3D pzR0 = pAxis1 + radiusEnd * vv0;
			Vector3D pzR1 = pAxis1 + radiusEnd * vv1;
			if (drawSmooth)
			{
#ifdef FLIP_NORMALS
				n0 = -vv0;
				n1 = -vv1;
#else
				n0 = vv0;
				n1 = vv1;
#endif
				if (radiusEnd != radius) //the normal of the cone: tilted towards the smaller end
				{
					Real slope = (radius - radiusEnd) / vAxis.GetL2Norm();
					n0 += slope * nF1Axis;
					n1 += slope * nF1Axis;
				}
				n0.Normalize();
				n1.Normalize();
			}

			//+++++++++++++++++++++++++++++++
			//circumference:
			normals[0] = n0;
			normals[1] = n1;
			normals[2] = n0;
			points[0] = pzL0;
			points[1] = pzR1;
			points[2] = pzR0;
			AddOutward(points, normals);

			//normals[0] = n0;
			//normals[1] = n1;
			normals[2] = n1;
			//points[0] = pzL0;
			points[1] = pzL1;
			points[2] = pzR1;
			AddOutward(points, normals);

			if (innerRadius > 0.)
			{
				Vector3D pzL0i = pAxis0 + innerRadius * vv0;
				Vector3D pzL1i = pAxis0 + innerRadius * vv1;
				Real innerRadiusEnd = innerRadius * radiusEnd / radius; //the inner radius scales as the outer one, a wall of constant ratio
				Vector3D pzR0i = pAxis1 + innerRadiusEnd * vv0;
				Vector3D pzR1i = pAxis1 + innerRadiusEnd * vv1;

				//+++++++++++++++++++++++++++++++
				//circumference:
				normals[0] = -n0;
				normals[1] = -n1;
				normals[2] = -n0;
				points[0] = pzL0i;
				points[1] = pzR0i;
				points[2] = pzR1i;
				AddOutward(points, normals);

				//normals[0] = -n0;
				//normals[1] = -n1;
				normals[2] = -n1;
				//points[0] = pzL0i;
				points[1] = pzR1i;
				points[2] = pzL1i;
				AddOutward(points, normals);

				//+++++++++++++++++++++++++++++++
				//side faces:
				points[0] = pzL0i;
				points[1] = pzL1;
				points[2] = pzL0;
				AddOutward(points, normalsFace0);
				points[0] = pzL0i;
				points[1] = pzL1i;
				points[2] = pzL1;
				AddOutward(points, normalsFace0);

				points[0] = pzR0i;
				points[1] = pzR0;
				points[2] = pzR1;
				AddOutward(points, normalsFace1);

				points[0] = pzR1i;
				points[1] = pzR0i;
				points[2] = pzR1;
				AddOutward(points, normalsFace1);
			}
			else
			{
				//+++++++++++++++++++++++++++++++
				//side faces:
				points[0] = pAxis0;
				points[1] = pzL1;
				points[2] = pzL0;
				AddOutward(points, normalsFace0);

				if (radiusEnd > 0.) //no end face for a pointed cone
				{
					points[0] = pAxis1;
					points[1] = pzR0;
					points[2] = pzR1;
					AddOutward(points, normalsFace1);
				}
			}
		}
	}

	//! draw a sphere with center at p, radius and color; nTiles are in 2 dimensions (8 tiles gives 8x8 x 2 faces)
	void DrawSphere(const Vector3D& p, Real radius, const Float4& color, GraphicsData& graphicsData, Index itemID,
		Index nTiles, bool drawSmooth)
	{
		if (radius <= 0.) { return; } //not visible
		if (drawSmooth) //a GLSphere: no triangles, and the same in the raytracer (#2877)
		{
			graphicsData.AddSphere(p, color, itemID, (float)radius, TilingToBitResolution(EXUstd::Maximum(nTiles, (Index)2)));
			return;
		}
		DrawSphereTriangles(p, radius, color, graphicsData, itemID, nTiles, drawSmooth);
	}

	void DrawSphereTriangles(const Vector3D& p, Real radius, const Float4& color, GraphicsData& graphicsData, Index itemID,
		Index nTiles, bool drawSmooth)
	{
		if (nTiles < 2) { nTiles = 2; } //less than 2 tiles makes no sense
		if (radius <= 0.) { return; } //not visible

		//drawSmooth = false;
#ifdef FLIP_TRIANGLES  
		const Index trigOff = 1;
#else
		const Index trigOff = 0;
#endif
#ifdef FLIP_NORMALS
		const Real flipFact = -1.;
#else
		const Real flipFact = 1.;
#endif

		std::array<Vector3D, 3> points;
		std::array<Vector3D, 3> normals; // = { Vector3D(0), Vector3D(0), Vector3D(0) };
		std::array<Float4, 3> colors = { { color,color,color } }; //all triangles have same color

		Index nTiles2 = 2 * nTiles;
		//create points for circles around z - axis with tiling
		for (Index i0 = 0; i0 < nTiles; i0++) //nTiles+1 in python, when generating points
		{
			for (Index iphi = 0; iphi < nTiles2; iphi++)
			{
				Real z0 = -radius * cos(EXUstd::pi * (Real)i0 / (Real)nTiles);    //runs from - r ..r(this is the coordinate of the axis of circles)
				Real fact0 = sin(EXUstd::pi*(Real)i0 / (Real)nTiles);
				Real z1 = -radius * cos(EXUstd::pi * (Real)(i0+1) / (Real)nTiles);    //runs from - r ..r(this is the coordinate of the axis of circles)
				Real fact1 = sin(EXUstd::pi*(Real)(i0 + 1) / (Real)nTiles);

				Real phiA = 2. * EXUstd::pi * (Real)iphi / (Real)nTiles2; //angle
				Real phiB = 2. * EXUstd::pi * (Real)(iphi+1) / (Real)nTiles2; //angle

				Real x0A = fact0 * radius * sin(phiA);
				Real y0A = fact0 * radius * cos(phiA);
				Real x1A = fact1 * radius * sin(phiA);
				Real y1A = fact1 * radius * cos(phiA);
				Real x0B = fact0 * radius * sin(phiB);
				Real y0B = fact0 * radius * cos(phiB);
				Real x1B = fact1 * radius * sin(phiB);
				Real y1B = fact1 * radius * cos(phiB);

				Vector3D v0A({ x0A, y0A, z0 });
				Vector3D v1A({ x1A, y1A, z1 });
				Vector3D v0B({ x0B, y0B, z0 });
				Vector3D v1B({ x1B, y1B, z1 });

				points[0] = p + v0A;
				points[1+trigOff] = p + v1A;
				points[2-trigOff] = p + v1B;

				//triangle1: 0A, 1B, 1A
				if (drawSmooth)
				{
					normals[0] = flipFact * v0A;
					normals[1+ trigOff] = flipFact * v1A;
					normals[2- trigOff] = flipFact * v1B;
					normals[0].Normalize();
					normals[1].Normalize();
					normals[2].Normalize();
				}
				else
				{
					ComputeTriangleNormals(points, normals);
				}
				graphicsData.AddTriangle(points, normals, colors, itemID);

				points[0] = p + v0A;
				points[2 - trigOff] = p + v0B;
				points[1 + trigOff] = p + v1B;
				//triangle1: 0A, 0B, 1B
				if (drawSmooth)
				{
					normals[0] = flipFact * v0A;
					normals[2- trigOff] = flipFact * v0B;
					normals[1+ trigOff] = flipFact * v1B;

					normals[0].Normalize();
					normals[1].Normalize();
					normals[2].Normalize();
				}
				else
				{
					ComputeTriangleNormals(points, normals);
				}
				graphicsData.AddTriangle(points, normals, colors, itemID);
			}
		}
	}

	//! draw cube with midpoint and size in x,y and z direction
	void DrawOrthoCube(const Vector3D& midPoint, const Vector3D& size, const Float4& color, GraphicsData& graphicsData, 
		Index itemID, bool showFaces, bool showEdges)
	{
		Real x = 0.5*size[0];
		Real y = 0.5*size[1];
		Real z = 0.5*size[2];

		SlimVectorBase<Vector3D, 8> pc = { Vector3D({-x,-y,-z}), Vector3D({ x,-y,-z}), Vector3D({ x, y,-z}), Vector3D({-x, y,-z}),
										   Vector3D({-x,-y, z}), Vector3D({ x,-y, z}), Vector3D({ x, y, z}), Vector3D({-x, y, z}) }; //cube corner points

		for (Vector3D& point : pc)
		{
			point += midPoint;
		}

		if (showEdges)
		{
			graphicsData.AddLine(pc[0], pc[1], color, color, itemID);
			graphicsData.AddLine(pc[1], pc[2], color, color, itemID);
			graphicsData.AddLine(pc[2], pc[3], color, color, itemID);
			graphicsData.AddLine(pc[3], pc[0], color, color, itemID);
			graphicsData.AddLine(pc[4], pc[5], color, color, itemID);
			graphicsData.AddLine(pc[5], pc[6], color, color, itemID);
			graphicsData.AddLine(pc[6], pc[7], color, color, itemID);
			graphicsData.AddLine(pc[7], pc[4], color, color, itemID);
			graphicsData.AddLine(pc[0], pc[4], color, color, itemID);
			graphicsData.AddLine(pc[1], pc[5], color, color, itemID);
			graphicsData.AddLine(pc[2], pc[6], color, color, itemID);
			graphicsData.AddLine(pc[3], pc[7], color, color, itemID);
		}

		if (showFaces && UseUnitMeshes(graphicsData)) //the faces as an instance of the unit cube (#4185)
		{
			graphicsData.AddInstance(UnitCubeMesh(), ToFloat3(midPoint), Matrix3DF(3, 3, 0.f), false, ToFloat3(size), color, itemID);
		}
		else if (showFaces)
		{
			//sketch of cube: (z goes upwards from node 1 to node 5)
			// bottom :         top:
			// ^ y				^ y
			// |				|
			// 3---2			7---6
			// |   |			|   |
			// |   |			|   |
			// 0---1--> x		4---5--> x

			//std::array<SlimArray<Index,3>, 12> //does not work with recursive initializer list
			const Index nTrigs = 12;
			//Index trigList[nTrigs][3] = { {0, 1, 2}, {0, 2, 3},  {6, 5, 4}, {6, 4, 7},  {0, 4, 1}, {1, 4, 5},  {1, 5, 2}, {2, 5, 6},  {2, 6, 3}, {3, 6, 7},  {3, 7, 0}, {0, 7, 4} };

			SlimVectorBase<Index, 12 * 3> trigList = { 0, 1, 2, 0, 2, 3, 6, 5, 4, 6, 4, 7, 0, 4, 1, 1, 4, 5, 1, 5, 2, 2, 5, 6, 2, 6, 3, 3, 6, 7, 3, 7, 0, 0, 7, 4 };

			std::array<Vector3D, 3> points;
			std::array<Vector3D, 3> normals = { Vector3D(0), Vector3D(0), Vector3D(0) };
			SlimVectorBase<Float4, 3> colors({ color,color,color }); //all triangles have same color
			//std::array<Vector3D, 8> pc = { Vector3D({-x,-y,-z}), Vector3D({ x,-y,-z}), Vector3D({ x, y,-z}), Vector3D({-x, y,-z}),
			//							   Vector3D({-x,-y, z}), Vector3D({ x,-y, z}), Vector3D({ x, y, z}), Vector3D({-x, y, z}) }; //cube corner points

			//std::array<Vector3D, 3> points;
			//std::array<Vector3D, 3> normals = { Vector3D(0), Vector3D(0), Vector3D(0) };
			//std::array<Float4, 3> colors({ color,color,color }); //all triangles have same color

			for (Index i = 0; i < nTrigs; i++)
			{
				points[0] = pc[trigList[i * 3 + 0]];
				points[1] = pc[trigList[i * 3 + 1]];
				points[2] = pc[trigList[i * 3 + 2]];
				//points[0] = pc[trigList[i][0]];
				//points[1] = pc[trigList[i][1]];
				//points[2] = pc[trigList[i][2]];
				ComputeTriangleNormals(points, normals);
				graphicsData.AddTriangle(points, normals, colors, itemID);
			}
		}

	}


	//! add a cone to graphicsData with reference point (pAxis0), axis vector (vAxis) and radius using triangle representation
	//! cone starts at pAxis0, tip is at pAxis0+vAxis0
	void DrawCone(const Vector3D& pAxis0, const Vector3D& vAxis, Real radius, const Float4& color, GraphicsData& graphicsData, Index itemID,
		Index nTiles, bool drawSmooth)
	{
		if (nTiles < 2) { nTiles = 2; } //less than 2 tiles makes no sense
		if (radius <= 0.) { return; } //just a line
		Real axisLength = vAxis.GetL2Norm();
		if (axisLength == 0.) { return; } //too short

		//a smooth cone as an instance of the unit cone (#4185)
		if (UseUnitMeshes(graphicsData) && drawSmooth)
		{
			graphicsData.AddInstance(UnitConeMesh(nTiles), ToFloat3(pAxis0), UnitShapeRotation(vAxis), true,
				Float3({ (float)radius, (float)radius, (float)axisLength }), color, itemID);
			return;
		}

		//create points at left and right face
		//points0 = copy.deepcopy(pAxis) #[pAxis[0], pAxis[1], pAxis[2]] #avoid change of pAxis
		Vector3D pAxis1 = pAxis0 + vAxis;

		Vector3D basisN1, basisN2;
		EXUmath::ComputeOrthogonalBasisVectors(vAxis, basisN1, basisN2, false);

		//#create normals at left and right face(pointing inwards)
		Real alpha = 2.*EXUstd::pi;

		Real fact = (Real)nTiles; //#create correct part of cylinder (closed/not closed

		std::array<Vector3D, 3> points;
		std::array<Vector3D, 3> normals = { Vector3D(0), Vector3D(0), Vector3D(0) };
		std::array<Float4, 3> colors = { color,color,color }; //all triangles have same color

		//each triangle with the winding that agrees with its outward normal, as the triangles of exudyn.graphics (#3330)
		auto AddOutward = [&](const std::array<Vector3D, 3>& p, const std::array<Vector3D, 3>& n)
		{
			graphicsData.AddTriangle(std::array<Vector3D, 3>({ p[0], p[2], p[1] }), std::array<Vector3D, 3>({ n[0], n[2], n[1] }), colors, itemID);
		};

		Vector3D nF0 = vAxis;
		nF0.Normalize();

#ifdef FLIP_NORMALS
		std::array<Vector3D, 3> normalsFace0 = { nF0,nF0,nF0 };
#else
		std::array<Vector3D, 3> normalsFace0 = { -nF0,-nF0,-nF0 };
#endif
		for (Index i = 0; i < nTiles; i++)
		{
			Real phi0 = i * alpha / fact;
			Real phi1 = (i + 1) * alpha / fact;

			Real x0 = radius * sin(phi0);
			Real y0 = radius * cos(phi0);
			Real x1 = radius * sin(phi1);
			Real y1 = radius * cos(phi1);
			Vector3D vv0 = x0 * basisN1 + y0 * basisN2;
			Vector3D vv1 = x1 * basisN1 + y1 * basisN2;
			Vector3D pzL0 = pAxis0 + vv0;
			Vector3D pzL1 = pAxis0 + vv1;

			//+++++++++++++++++++++++++++++++
			//circumference:
			if (drawSmooth)
			{
				//normal to cone surface:
				Vector3D n0 = (axisLength / radius)*vv0 + radius * nF0;
				Vector3D n1 = (axisLength / radius)*vv1 + radius * nF0;
				n0.Normalize();
				n1.Normalize();
#ifdef FLIP_NORMALS
				normals[0] = -n0;
				normals[1] = -n1;
				normals[2] = -n1;
#else
				normals[0] = n0;
				normals[1] = n1;
				normals[2] = n1;
#endif
			}
			points[0] = pzL0;
			points[1] = pzL1;
			points[2] = pAxis1;
			AddOutward(points, normals);

			//+++++++++++++++++++++++++++++++
			//side faces:
			points[0] = pAxis0;
			points[1] = pzL1;
			points[2] = pzL0;
			AddOutward(points, normalsFace0);
		}
	}

	//! draw orthonormal basis at point p using a rotation matrix, which transforms local to global coordinates
	//! red=axisX, green=axisY, blue=axisZ
	//! length defines the length of each axis; radius is the radius of the shaft; arrowSize is diameter relative to radius
	//! colorfactor: 1=rgb color, 0=grey color (and any value between)
	void DrawOrthonormalBasis(const Vector3D& p, const Matrix3D& rot, Real length, Real radius, 
		GraphicsData& graphicsData, Index itemID, float colorFactor, bool draw3D, Index nTiles, Real arrowSizeRelative, Index showNumber, const char* preText,
		Real headLengthFactor)
	{

		for (Index i = 0; i < 3; i++)
		{
			Vector3D v = rot.GetColumnVector<3>(i);
			Float4 color(ModifyColor(GetColor(i), colorFactor));
			if (draw3D)
			{
				DrawCylinder(p, length*v, radius, color, graphicsData, itemID, nTiles);
				DrawCone(p + length * v, (radius*arrowSizeRelative * 3 * headLengthFactor)*v, arrowSizeRelative*radius, color, graphicsData, itemID, nTiles);
			} else //draw as simple line
			{
				graphicsData.AddLine(p, p + length * v, color, color, itemID);
			}
			if (showNumber != EXUstd::InvalidIndex || preText != nullptr)
			{
				STDstring textStr;
				if (preText != nullptr) { textStr = preText; }
				if (showNumber != EXUstd::InvalidIndex)
				{ 
					textStr += EXUstd::ToString(showNumber);
				}
				graphicsData.AddText(p + (length + radius * arrowSizeRelative * 3) * v, color, textStr, 0.f, 0.25f, 0.25f, itemID);
			}
		}
	}
	void DrawNodalSlopes(const Vector3D& p, const Vector3D* slopes, const Index* axes, Index numberOfSlopes, Real length, Real radius,
		GraphicsData& graphicsData, Index itemID, bool draw3D, Index nTiles, Real arrowSizeRelative)
	{
		for (Index k = 0; k < numberOfSlopes; k++)
		{
			const Vector3D& v = slopes[k];
			Real norm = v.GetL2Norm();
			if (norm == 0.) { continue; }
			Float4 color(GetColor(axes[k]));
			if (draw3D)
			{
				DrawCylinder(p, length*v, radius, color, graphicsData, itemID, nTiles);
				DrawCone(p + length * v, (radius*arrowSizeRelative * 3 / norm)*v, arrowSizeRelative*radius, color, graphicsData, itemID, nTiles);
			}
			else
			{
				graphicsData.AddLine(p, p + length * v, color, color, itemID);
			}
		}
	}

	void DrawArrow(const Vector3D& p, const Vector3D& v, Real radius, const Float4& color, GraphicsData& graphicsData, Index itemID,
		Index nTiles, bool doubleArrow, bool draw3D)
	{
		Real arrowSizeRelative = 2.5;
		Real len = v.GetL2Norm();

		if (len != 0)
		{
			Vector3D v0 = (1. / len)*v;

			if (!draw3D) //draw simplified vector
			{
				Vector3D v1 = (len - 3 * radius * arrowSizeRelative)*v0;
				Vector3D n1, n2;
				EXUmath::ComputeOrthogonalBasisVectors(v0, n1, n2, true);

				graphicsData.AddLine(p, p + v, color, color, itemID);
				graphicsData.AddLine(p + v, p + v1 + radius * n1, color, color, itemID);
				graphicsData.AddLine(p + v, p + v1 - radius * n1, color, color, itemID);
				graphicsData.AddLine(p + v, p + v1 + radius * n2, color, color, itemID);
				graphicsData.AddLine(p + v, p + v1 - radius * n2, color, color, itemID);

				if (doubleArrow)
				{
					Vector3D v2 = (len - 2*3 * radius * arrowSizeRelative)*v0;

					graphicsData.AddLine(p + v1, p + v2 + radius * n1, color, color, itemID);
					graphicsData.AddLine(p + v1, p + v2 - radius * n1, color, color, itemID);
					graphicsData.AddLine(p + v1, p + v2 + radius * n2, color, color, itemID);
					graphicsData.AddLine(p + v1, p + v2 - radius * n2, color, color, itemID);
				}
			}
			else
			{
				if (!doubleArrow)
				{
					Vector3D v1 = (len - 3 * radius * arrowSizeRelative)*v0;
					DrawCylinder(p, v1, radius, color, graphicsData, itemID, nTiles);
					DrawCone(p + v1, (3 * radius * arrowSizeRelative) * v0, arrowSizeRelative*radius, color, graphicsData, itemID, nTiles);
				}
				else
				{
					Vector3D v1 = (len - 2 * 3 * radius * arrowSizeRelative)*v0;
					DrawCylinder(p, v1, radius, color, graphicsData, itemID, nTiles);
					DrawCone(p + v1, (3 * radius * arrowSizeRelative) * v0, arrowSizeRelative*radius, color, graphicsData, itemID, nTiles);
					DrawCone(p + v1 + (3 * radius * arrowSizeRelative) * v0, (3 * radius * arrowSizeRelative) * v0, arrowSizeRelative*radius, 
						color, graphicsData, itemID, nTiles);
				}
			}
		}
	}

	void DrawContactForce(const Vector3D& contactPoint, const Vector3D& force0, Real factor, Real radius, GraphicsData& graphicsData,
		Index itemID, Index nTiles)
	{
		Vector3D v = factor * force0;
		Real length = v.GetL2Norm();
		if (length == 0.) { return; }
		Real r = EXUstd::Minimum(radius, 0.1 * length); //the head is 7.5 radii long
		DrawArrow(contactPoint - v, v, r, Float4({ 0.9f, 0.1f, 0.1f, 1.f }), graphicsData, itemID, nTiles);
		DrawArrow(contactPoint + v, -1. * v, r, Float4({ 0.1f, 0.75f, 0.1f, 1.f }), graphicsData, itemID, nTiles);
	}

	//! draw node either with 3 circles or with sphere at given point and with given radius
	void DrawNode(const Vector3D& p, Real radius, const Float4& color, GraphicsData& graphicsData, Index itemID, bool draw3D, Index nTiles)
	{
		if (radius == 0) { return; } //this is for the special case where the node is not shown, but the basis vectors shall be drawn!
		if (nTiles == 0)
		{
			graphicsData.AddSphere(p, color, itemID);
		}
		else if (draw3D)
		{
			Index bitTiling = TilingToBitResolution(nTiles);
			graphicsData.AddSphere(p, color, itemID, (float)radius, bitTiling);
			//DrawSphere(p, radius, color, graphicsData, itemID, nTiles); //slow!
		}
		else
		{
			Vector3D pPrevious[3]; //end points of previous segment
			Vector3D pAct[3];
			for (Index i = 0; i <= 2*nTiles; i++)
			{
				Real phi = (Real)i / (Real)nTiles * EXUstd::pi;
				Real x = radius * sin(phi);
				Real y = radius * cos(phi);

				pAct[0] = p + Vector3D({ 0,x,y });
				pAct[1] = p + Vector3D({ x,0,y });
				pAct[2] = p + Vector3D({ x,y,0 });

				if (i > 0)
				{
					for (Index j = 0; j < 3; j++)
					{
						graphicsData.AddLine(pAct[j],pPrevious[j],color,color, itemID);
					}
				}
				for (Index j = 0; j < 3; j++)
				{
					pPrevious[j] = pAct[j];
				}
			}
		}
	}

	//! draw marker either with 3 crosses or with cube at given point and with given size
	void DrawMarker(const Vector3D& p, Real size, const Float4& color, GraphicsData& graphicsData, Index itemID, bool draw3D)
	{
		if (draw3D)
		{
			DrawOrthoCube(p, Vector3D({ size,size,size }), color, graphicsData, itemID);
			//DrawSphere(p, size, color, graphicsData, 2, false); //draw coarse and with flat shading
		}
		else
		{
			Real s = 0.5*size;
			graphicsData.AddLine(p + Vector3D({ s,s,0 }), p - Vector3D({ s,s,0 }), color, color, itemID);
			graphicsData.AddLine(p + Vector3D({ -s,s,0 }), p - Vector3D({ -s,s,0 }), color, color, itemID);

			graphicsData.AddLine(p + Vector3D({ s,0,s }), p - Vector3D({ s,0,s }), color, color, itemID);
			graphicsData.AddLine(p + Vector3D({ -s,0,s }), p - Vector3D({ -s,0,s }), color, color, itemID);

			graphicsData.AddLine(p + Vector3D({ 0,s,s }), p - Vector3D({ 0,s,s }), color, color, itemID);
			graphicsData.AddLine(p + Vector3D({ 0,-s,s }), p - Vector3D({ 0,-s,s }), color, color, itemID);

		}
	}

	//! draw sensor as diamond
	void DrawSensor(const Vector3D& p, Real radius, const Float4& color, GraphicsData& graphicsData, Index itemID, bool draw3D)
	{
		if (draw3D)
		{
			DrawSphere(p, radius, color, graphicsData, itemID, 2, false); //draw coarse and with flat shading
		}
		else
		{
			Real s = radius;
			graphicsData.AddLine(p + Vector3D({ s,0,0 }),  p - Vector3D({ 0, s,0 }), color, color, itemID);
			graphicsData.AddLine(p + Vector3D({ s,0,0 }),  p - Vector3D({ 0,-s,0 }), color, color, itemID);
			graphicsData.AddLine(p + Vector3D({ -s,0,0 }), p - Vector3D({ 0, s,0 }), color, color, itemID);
			graphicsData.AddLine(p + Vector3D({ -s,0,0 }), p - Vector3D({ 0,-s,0 }), color, color, itemID);

			graphicsData.AddLine(p + Vector3D({ s,0,0 }), p - Vector3D({ 0,0, s }), color, color, itemID);
			graphicsData.AddLine(p + Vector3D({ s,0,0 }), p - Vector3D({ 0,0,-s }), color, color, itemID);
			graphicsData.AddLine(p + Vector3D({-s,0,0 }), p - Vector3D({ 0,0, s }), color, color, itemID);
			graphicsData.AddLine(p + Vector3D({-s,0,0 }), p - Vector3D({ 0,0,-s }), color, color, itemID);

			graphicsData.AddLine(p + Vector3D({ 0, s,0 }), p - Vector3D({ 0,0, s }), color, color, itemID);
			graphicsData.AddLine(p + Vector3D({ 0, s,0 }), p - Vector3D({ 0,0,-s }), color, color, itemID);
			graphicsData.AddLine(p + Vector3D({ 0,-s,0 }), p - Vector3D({ 0,0, s }), color, color, itemID);
			graphicsData.AddLine(p + Vector3D({ 0,-s,0 }), p - Vector3D({ 0,0,-s }), color, color, itemID);
		}
	}

};
