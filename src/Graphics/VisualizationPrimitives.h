/** ***********************************************************************************************
* @class        VisualizationPrimitives
* @brief		
* @details		Details:
 				- helper classes to draw primitives such as springs, cynlinders, arrows, etc.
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
#ifndef VISUALIZATIONPRIMITIVES__H
#define VISUALIZATIONPRIMITIVES__H

#include "Graphics/VisualizationBasics.h" //for colors
#include <functional>

class VisualizationSystem; //avoid including Visualization classes

namespace EXUvis {

	//! compute normalized normal from triangle points; for function with single normal see Geometry.h
	template<class TReal>
	void ComputeTriangleNormals(const std::array<SlimVectorBase<TReal, 3>, 3>& trigPoints, std::array<SlimVectorBase<TReal, 3>, 3>& normals)
	{
		//SlimVectorBase<TReal, 3> v1 = trigPoints[1] - trigPoints[0];
		//SlimVectorBase<TReal, 3> v2 = trigPoints[2] - trigPoints[0];
		//SlimVectorBase<TReal, 3> n = v1.CrossProduct(v2); //@todo: need to check correct outward normal direction in openGL
		//TReal len = n.GetL2Norm();
		//if (len != 0.f) { n *= 1.f / len; }
		SlimVectorBase<TReal, 3> n = EXUmath::ComputeTriangleNormal(trigPoints[0], trigPoints[1], trigPoints[2]);

		normals[0] = n;
		normals[1] = n;
		normals[2] = n;
	}

	template<class TVector>
	void ComputeContourColor(const TVector& value, OutputVariableType outputVariableType, SignedIndex outputVariableComponent, Float4& contourColor)
	{
		if (outputVariableComponent == VisualizationSystem::GetContourPlotNormFlag())
		{
			const bool strain = outputVariableType == OutputVariableType::StrainLocal || outputVariableType == OutputVariableType::Strain ||
				outputVariableType == OutputVariableType::StrainPlasticLocal;
			if (strain && value.NumberOfItems() == 6) //the equivalent strain sqrt(2/3 e':e') of a Voigt vector with engineering shear (#3575)
			{
				Real d01 = value[0] - value[1], d12 = value[1] - value[2], d20 = value[2] - value[0];
				Real contourValue = sqrt(fabs((2. / 9.) * (d01 * d01 + d12 * d12 + d20 * d20) +
					(1. / 3.) * (value[3] * value[3] + value[4] * value[4] + value[5] * value[5])));
				contourColor = Float4({ (float)contourValue, 0.,0., VisualizationSystem::GetContourPlotFlag() });
			}
			else if (!(outputVariableType == OutputVariableType::RotationMatrix || strain)) //the Mises norm of a stress (#3453)
			{
				Real contourValue = 0;
				if ((outputVariableType == OutputVariableType::StressLocal || outputVariableType == OutputVariableType::Stress) && value.NumberOfItems() == 6)
				{
					Real Sx = value[0];
					Real Sy = value[1];
					Real Sz = value[2];
					Real Syz = value[3];
					Real Sxz = value[4];
					Real Sxy = value[5];
					//add fabs, if there are small roundoff errors which may lead to negative values in sqrt
					contourValue = sqrt(fabs(Sx*Sx + Sy * Sy + Sz * Sz - Sx * Sy - Sx * Sz - Sy * Sz + 3.*(Sxy*Sxy + Sxz * Sxz + Syz * Syz)));
				}
				else
				{
					contourValue = value.GetL2Norm();
				}
				contourColor = Float4({ (float)contourValue, 0.,0., VisualizationSystem::GetContourPlotFlag() });
			}
		}
		else if (outputVariableComponent >= 0 && outputVariableComponent < value.NumberOfItems())
		{
			float contourValue = (float)value[outputVariableComponent];
			contourColor = Float4({ contourValue, 0.,0., VisualizationSystem::GetContourPlotFlag() });
		}
	}

	//! a contour color in the graphics data after the contour range is known (#3539): R the value normalized to the range,
	//! not clamped, A = contourColorEncoded - alpha with alpha in [0,1]; the renderers interpolate R between the vertices,
	//! so the value is interpolated, and look up the color bar afterwards (DecodeContourColor)
	const float contourColorEncoded = -3.f;

	//! true if color is an encoded contour color (#3539)
	inline bool IsContourColor(const Float4& color) { return color[3] <= contourColorEncoded; }

	//! the encoded contour color of the normalized value s with transparency alpha in [0,1] (#3539)
	inline Float4 EncodeContourColor(float s, float alpha)
	{
		return Float4({ s, 0.f, 0.f, contourColorEncoded - EXUstd::Minimum(EXUstd::Maximum(alpha, 0.f), 1.f) });
	}

	//! the color of the color bar of visualizationSettings.contour at the normalized value s, with transparency alpha;
	//! below 0 contourColorMin, above 1 contourColorMax
	Float4 ContourColorBarColor(const VisualizationSettings& visualizationSettings, float s, float alpha);

	//! the RGBA color of color: the color bar color of an encoded contour color, any other color as it is (#3539)
	inline Float4 DecodeContourColor(const Float4& color, const VisualizationSettings& visualizationSettings)
	{
		if (!IsContourColor(color)) { return color; }
		return ContourColorBarColor(visualizationSettings, color[0], contourColorEncoded - color[3]);
	}

	//! the normals at the six nodes of a 6-node triangle: the given ones, normalized, or those of its geometry (#2709)
	void Triangle6NodeNormals(const GLTriangle6& triangle, std::array<Float3, 6>& nodeNormals);

	//! split a 6-node triangle into n*n flat triangles, appended to triangles (#2709); with edges, its three curved edges are
	//! appended as n lines each (SplitLine3Uniform)
	void SplitTriangle6Uniform(const GLTriangle6& triangle, Index n,
		ResizableArray<GLTriangle>& triangles, ResizableArray<GLLine>* edges = nullptr);

	//! split a 6-node triangle into flat triangles, appended to triangles (#2709); each edge is split by its own count
	//! (Triangle6EdgeTiling), the inside triangulated to match the three; with edges, its three curved edges are appended
	//! as lines
	void SplitTriangle6(const GLTriangle6& triangle, float tilingAngleDegrees, Index maxTiling,
		ResizableArray<GLTriangle>& triangles, ResizableArray<GLLine>* edges = nullptr, Index minTiling = 1);

	//! the number of subdivisions of the edge 0 (nodes 0, 1, 3), 1 (nodes 1, 2, 4) or 2 (nodes 2, 0, 5) of a 6-node triangle:
	//! the angle between the tangents at its ends, and between the given normals of its three nodes, against
	//! tilingAngleDegrees, at most maxTiling - what two neighbours share, so that they split their common edge alike
	Index Triangle6EdgeTiling(const GLTriangle6& triangle, Index edge, float tilingAngleDegrees, Index maxTiling, Index minTiling = 1);

	//! the minimum number of subdivisions per edge of a 6-node triangle or quadratic line with a contour color (#3540):
	//! openGL.advanced.curvedTriangleContourMinTiling, at most curvedTriangleMaxTiling
	Index ContourMinTiling(const VisualizationSettings& visualizationSettings);

	//! split a 6-node triangle with nEdge[e] subdivisions of its edge e: rows from the corner opposite the least subdivided
	//! edge, a curved strip of n rows gets about 2n flat triangles where a uniform split has n^2 (#2709)
	void SplitTriangle6Anisotropic(const GLTriangle6& triangle, const Index nEdge[3],
		ResizableArray<GLTriangle>& triangles, ResizableArray<GLLine>* edges = nullptr);

	//! the number of subdivisions per edge SplitTriangle6 chooses for a triangle
	Index Triangle6Tiling(const GLTriangle6& triangle, float tilingAngleDegrees, Index maxTiling);

	//! split a quadratic line into n straight lines, appended to lines (#2709)
	void SplitLine3Uniform(const GLLine3& line, Index n, ResizableArray<GLLine>& lines);

	//! split a quadratic line into straight lines, appended to lines (#2709); the number of segments follows the angle between
	//! the tangents at its end points against tilingAngleDegrees, at most maxTiling - it depends on the three points only, so
	//! two triangles sharing the edge split it alike
	void SplitLine3(const GLLine3& line, float tilingAngleDegrees, Index maxTiling, ResizableArray<GLLine>& lines, Index minTiling = 1);

	//! split all quadratic lines of a list with visualizationSettings.openGL.advanced (curvedTriangleTilingAngle,
	//! curvedTriangleMaxTiling); lines is reset first; what the renderers draw (#2709)
	void SplitLines3(const ResizableArray<GLLine3>& lines3, const VisualizationSettings& visualizationSettings,
		ResizableArray<GLLine>& lines);

	//! split all 6-node triangles of a list with visualizationSettings.openGL.advanced (curvedTriangleTilingAngle,
	//! curvedTriangleMaxTiling); triangles and edges are reset first; what the renderers draw (#2709); the curved edges
	//! into faceEdges for the triangles that are not finite elements and into meshEdges for those of finite elements
	//! (nullptr: not computed); each edge is split by what its two triangles share, at the same points on both sides,
	//! so the surface has no cracks (#2787)
	void SplitTriangles6(const ResizableArray<GLTriangle6>& triangles6, const VisualizationSettings& visualizationSettings,
		ResizableArray<GLTriangle>& triangles, ResizableArray<GLLine>* faceEdges = nullptr, ResizableArray<GLLine>* meshEdges = nullptr);

	//! the split of the 6-node triangles and the quadratic lines of graphicsData into its split arrays, with the
	//! settings of now, which are stored in its splitKey, and with the curved edges a renderer asks for (faceEdges,
	//! meshEdges) - once per build: only if no split was made since the build, the settings changed since or edges are
	//! asked for that were not computed; takes the data lock meanwhile; called by a renderer holding a read guard,
	//! before it draws the split arrays (GetGraphicsData, which refines uniformly, does not need it)
	void SplitCurvedIfChanged(GraphicsData& graphicsData, const VisualizationSettings& visualizationSettings, bool faceEdges, bool meshEdges);

	//! a face of a mesh of nFaceNodes = 3, 4, 6 or 8 nodes into graphicsData - the flat triangle, the quadrilateral, the
	//! 6-node triangle and the 8-node quadrilateral, the corners counterclockwise seen from outside, then the mid nodes of
	//! the edges 0-1, 1-2, ...: a quadrilateral as two triangles with their diagonal 0-2 hidden, as only the edges of the
	//! mesh are drawn; of 8 nodes as two 6-node triangles, the mid node of the diagonal and its color those of the
	//! serendipity face at its centre, so that the outer edges are the quadratic edges of the face (#4014)
	void AddMeshFace(Index nFaceNodes, const Vector3D* points, const Float4* colors, GraphicsData& graphicsData, Index itemID,
		GLisFiniteElement isFiniteElement = true);

	//! copy bodyGraphicsData (of body) into global graphicsData (of system)
	void AddBodyGraphicsDataColored(const BodyGraphicsData& bodyGraphicsData, GraphicsData& graphicsData, 
		const Float3& position, const Matrix3DF& rotation, const Float3& refPosition, const Matrix3DF& refRotation, const Float3& velocity, const Float3& angularVelocity,
		Index itemID, const VisualizationSettings& visualizationSettings, bool contourColor);

	//! copy bodyGraphicsData (of body) into global graphicsData (of system)
	void AddBodyGraphicsData(const BodyGraphicsData& bodyGraphicsData, GraphicsData& graphicsData, const Float3& position,
		const Matrix3DF& rotation, Index itemID);

	//! copy bodyGraphicsData in local coordinates into graphicsData, every point mapped by map - a general, also nonlinear,
	//! map such as the position of a deformable body; the normals of the triangles are computed from the mapped points,
	//! the radii of spheres and circles are kept (#3064)
	void AddBodyGraphicsDataMapped(const BodyGraphicsData& bodyGraphicsData, GraphicsData& graphicsData,
		const std::function<Float3(const Float3&)>& map, Index itemID);

	//! the triangles of the instances of graphicsData moved to their bodies, into graphicsData.instanceTriangles (#4179),
	//! once per build: for the raytracer, GetGraphicsData and the OpenGL renderer where a display list does not do;
	//! takes the data lock meanwhile; called by a reader holding a read guard
	void FlattenInstancesIfNeeded(GraphicsData& graphicsData);

	//! a triangle of a mesh moved to the position and rotation of its body
	template<class TTriangle>
	inline TTriangle MovedTriangle(const TTriangle& source, bool applyRotation, const Float3& position, const Matrix3DF& rotation, Index itemID)
	{
		TTriangle item = source;
		item.itemID = itemID;
		for (Index i = 0; i < 3; i++)
		{
			if (applyRotation)
			{
				EXUmath::RigidBodyTransformation(rotation, position, item.points[i], item.points[i]);
				item.normals[i] = rotation * item.normals[i];
			}
			else { item.points[i] += position; }
		}
		return item;
	}

	//! a triangle of a mesh as its instance draws it: scaled (the normals by the inverse of the scaling, normalized),
	//! rotated and moved, with the color of the instance if it has one (#4185)
	template<class TTriangle>
	inline TTriangle MovedTriangle(const TTriangle& source, const GLInstance& instance)
	{
		TTriangle item = source;
		item.itemID = instance.itemID;
		for (Index i = 0; i < 3; i++)
		{
			Float3 p = item.points[i];
			if (instance.applyScale)
			{
				Float3 n = item.normals[i];
				for (Index k = 0; k < 3; k++) { p[k] *= instance.scale[k]; n[k] /= instance.scale[k]; }
				n.NormalizeSafe();
				item.normals[i] = n;
			}
			if (instance.applyRotation)
			{
				EXUmath::RigidBodyTransformation(instance.rotation, instance.position, p, item.points[i]);
				item.normals[i] = instance.rotation * item.normals[i];
			}
			else { item.points[i] = p + instance.position; }
			if (instance.applyColor) { item.colors[i] = instance.color; }
		}
		return item;
	}

	//! f(const GLTriangle&) for the plain triangles of graphicsData and those of its instances, moved on the fly, in
	//! the order of the items - as they were before the instances; the output of GetGraphicsData (#4179)
	template<class TFunction>
	void ForEachTriangleInOrder(const GraphicsData& graphicsData, TFunction f)
	{
		Index next = 0; //the next triangle of glTriangles
		for (const GLInstance& instance : graphicsData.glInstances) //in the order added: trianglesBefore ascending
		{
			for (; next < instance.trianglesBefore; next++) { f(graphicsData.glTriangles[next]); }
			for (const GLTriangle& trig : instance.mesh->glTriangles)
			{
				f(MovedTriangle(trig, instance));
			}
		}
		for (; next < graphicsData.glTriangles.NumberOfItems(); next++) { f(graphicsData.glTriangles[next]); }
	}
	//{
	//	AddBodyGraphicsDataColored(bodyGraphicsData, graphicsData, position, rotation, Float3(), Matrix3DF(), Float3(), Float3(), itemID, visualizationSettings, false);
	//}

	//! draw a simple spring in 2D with given endpoints p0,p1 a width (=2*halfWidth), a (normalized) normal vector for the width drawing and number of spring points numberOfPoints
	void DrawSpring2D(const Vector3D& p0, const Vector3D& p1, const Vector3D& vN, Index numberOfPoints, Real halfWidth, 
		const Float4& color, GraphicsData& graphicsData, Index itemID);

	//! draw a spring in 3D with given endpoints p0,p1, a width, windings and tiling; as lines, or as a tube of
	//! wireRadius with nTilesWire segments around it if wireRadius > 0
	void DrawSpring(const Vector3D& p0, const Vector3D& p1, Index numberOfWindings, Index nTilesPerWinding,
		Real radius, const Float4& color, GraphicsData& graphicsData, Index itemID, Real wireRadius = 0., Index nTilesWire = 12);

	//! draw the spring of a connector as all connectors draw it: connectors.springNumberOfWindings windings of
	//! connectors.curveTiling segments, as lines or, without connectors.drawSimplified, as a tube (#2839, #2843)
	void DrawConnectorSpring(const Vector3D& p0, const Vector3D& p1, Real radius, const Float4& color, GraphicsData& graphicsData,
		Index itemID, const VisualizationSettings& visualizationSettings);

	//! draw a watertight tube of radius along the polyline points: one ring of nTiles vertices per point, perpendicular
	//! to the mean of its two segments and shared by both, carried along the curve without twist; points closer than
	//! a millionth of the radius to the previous one are skipped; closeEnds draws the two end faces (#2839)
	void DrawTube(const std::vector<Vector3D>& points, Real radius, const Float4& color, GraphicsData& graphicsData, Index itemID,
		Index nTiles = 12, bool closeEnds = true);

	//! draw number for item at selected position and with label, such as 'N' for nodes, etc.
	void DrawItemNumber(const Float3& pos, VisualizationSystem* vSystem, Index itemID, const char* label = "", const Float4& color = Float4({ 0.f,0.f,0.f,1.f }));
	
	//! draw number for item at selected position and with label, such as 'N' for nodes, etc.
	inline void DrawItemNumber(const Vector3D& pos, VisualizationSystem* vSystem, Index itemID, const char* label = "", const Float4& color = Float4({ 0.f,0.f,0.f,1.f }))
	{
		DrawItemNumber(Float3({ (float)pos[0],(float)pos[1],(float)pos[2] }), vSystem, itemID, label, color);
	}

	////! draw number for item at selected position and with label, such as 'N' for nodes, etc.
	//void DrawItemNumber(const Vector3D& pos, VisualizationSystem* vSystem, Index itemNumber, const char* label = "", const Float4& color = Float4({ 0.f,0.f,0.f,1.f }));

	//! draw cube with midpoint and size in x,y and z direction
	void DrawOrthoCube(const Vector3D& midPoint, const Vector3D& size, const Float4& color, GraphicsData& graphicsData, 
		Index itemID, bool showFaces=true, bool showEdges=false);

	//! add a 3D circle to graphicsData with reference point (pMid) and rotation matrix rot, which serves as a transformation;
	//! points for circles are computed in x/y plane and hereafter rotated by rotation matrix rot
	void DrawCircle(const Vector3D& pMid, const Matrix3D& rot, Real radius, const Float4& color, GraphicsData& graphicsData, Index itemID, Index nTiles);

	//! add a cylinder to graphicsData with reference point (pAxis0), axis vector (vAxis) and radius using triangle representation
	//! angleRange is used to draw only part of the cylinder; 
	//! if lastFace=true, a closing face is drawn in case of limited angle; 
	//! cutPlain=true: a plain cut through cylinder is made; false: draw the cake shape ...
	//! radiusEnd >= 0: the radius at pAxis0+vAxis, a truncated cone (0: pointed); the inner radius scales as the outer one
	void DrawCylinder(const Vector3D& pAxis0, const Vector3D& vAxis, Real radius, const Float4& color, GraphicsData& graphicsData, Index itemID,
		Index nTiles = 12, Real innerRadius = 0, Vector2D angleRange = Vector2D({ 0., 2 * EXUstd::pi }), bool lastFace = true, bool cutPlain = true, bool drawSmooth = true, Real radiusEnd = -1.);

	//! add a cone to graphicsData with reference point (pAxis0), axis vector (vAxis) and radius using triangle representation
	//! cone starts at pAxis0, tip is at pAxis0+vAxis0
	void DrawCone(const Vector3D& pAxis0, const Vector3D& vAxis, Real radius, const Float4& color, GraphicsData& graphicsData, 
		Index itemID, Index nTiles = 12, bool drawSmooth = true);

	//! draw a sphere with center at p, radius and color; drawSmooth: as GLSphere, which the renderer draws from a display
	//! list and the raytracer intersects exactly (#2877); else as triangles with flat shading; nTiles are in 2 dimensions
	void DrawSphere(const Vector3D& p, Real radius, const Float4& color, GraphicsData& graphicsData, 
		Index itemID, Index nTiles = 8, bool drawSmooth = true);

	//! a sphere as triangles; drawSmooth: normals of the sphere, else of the triangles (8 tiles gives 8x8 x 2 faces)
	void DrawSphereTriangles(const Vector3D& p, Real radius, const Float4& color, GraphicsData& graphicsData,
		Index itemID, Index nTiles, bool drawSmooth);

	//! the resolution of a GLSphere when it is drawn: its own, or general.sphereTiling (#2877)
	inline Index SphereResolution(const GLSphere& sphere, const VisualizationSettings& settings)
	{
		return sphere.resolution == glSphereResolutionFromSettings ? TilingToBitResolution(settings.general.sphereTiling) : sphere.resolution;
	}

	//! draw orthonormal basis using a rotation matrix, which transforms local to global coordinates
	//! red=axisX, green=axisY, blue=axisZ
	//! length defines the length of each axis; radius is the radius of the shaft; arrowSize is diameter relative to radius
	//! colorfactor: 1=rgb color, 0=grey color (and any value between)
	//! headLengthFactor scales the length of the arrow heads (0.5 for the frame of a marker, #2791)
	void DrawOrthonormalBasis(const Vector3D& p, const Matrix3D& rot, Real length, Real radius, GraphicsData& graphicsData, Index itemID,
		float colorFactor = 1.f, bool draw3D = true, Index nTiles = 12, Real arrowSizeRelative = 2.5, Index showNumber = EXUstd::InvalidIndex, const char* preText = nullptr,
		Real headLengthFactor = 1.);

	//! the slope vectors of a node, as the axes of DrawOrthonormalBasis: slopes[k] (not normalized, so that strains
	//! show) of length times its length, in the color of its axis axes[k] (red=x, green=y, blue=z); arrows or lines
	void DrawNodalSlopes(const Vector3D& p, const Vector3D* slopes, const Index* axes, Index numberOfSlopes, Real length, Real radius,
		GraphicsData& graphicsData, Index itemID, bool draw3D = true, Index nTiles = 12, Real arrowSizeRelative = 2.5);

	//! draw arraw (for forces, etc.); doubleArrow for torques
	void DrawArrow(const Vector3D& p, const Vector3D& v, Real radius, const Float4& color, GraphicsData& graphicsData, Index itemID,
		Index nTiles = 12, bool doubleArrow = false, bool draw3D = true);

	//! the force of a contact point: the force on marker 0 (force0) as a red 3D arrow and its negative, on marker 1, as
	//! a green one, both scaled by factor, their heads meeting at the contact point; the radius at most 1/10 of the
	//! length, so that short arrows keep their heads (#3339)
	void DrawContactForce(const Vector3D& contactPoint, const Vector3D& force0, Real factor, Real radius, GraphicsData& graphicsData,
		Index itemID, Index nTiles = 12);

	//! draw node either with 3 circles or with sphere at given point and with given radius
	void DrawNode(const Vector3D& p, Real radius, const Float4& color, GraphicsData& graphicsData, 
		Index itemID, bool draw3D = true, Index nTiles = 12);
	//! draw marker either with 3 crosses or with cube at given point and with given size
	void DrawMarker(const Vector3D& p, Real size, const Float4& color, GraphicsData& graphicsData, 
		Index itemID, bool draw3D = true);
	//! draw sensor as diamond
	void DrawSensor(const Vector3D& p, Real radius, const Float4& color, GraphicsData& graphicsData, 
		Index itemID, bool draw3D = true);

} //EXUvis

#endif
