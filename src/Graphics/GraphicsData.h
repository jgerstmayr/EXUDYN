/** ***********************************************************************************************
* @class        GraphicsData
* @brief        Data for 3D graphics; interface between visualization and OpenGL rendering engine
*			    This is a very simple prototype for graphics visulization to be extended to
*				OpenGL vertex shaders
*
* @author       Gerstmayr Johannes (Original implementation / Maintainer / Prompting)
* @AI-use       Modified by Anthropic Claude Code
* @date         2019-05-24 (generated)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN
                
************************************************************************************************ */
#ifndef GRAPHICSDATA__H
#define GRAPHICSDATA__H

#include <ostream>

#include "Linalg/BasicLinalg.h"	
#include "Linalg/SearchTree.h"	
#include "Main/OutputVariable.h"		//for ItemType conversion, used in GlfwClient and others

#include <array>						//std::array

typedef SlimArray<float, 16> hMatrix4f; //introduce this typedef to enable switch to other matrix representations
typedef bool GLisFiniteElement; //may be changed in future to enum, if needed
typedef unsigned char GLhiddenEdges; //the bits 0, 1, 2 of the edges of a triangle that are not drawn as edges

//! convert tiling (e.g., 100) for circles or spheres into bit-based tiling using i interpreted as 2^i numbers for tiling
inline Index TilingToBitResolution(Index tiling)
{
	//if (tiling <= 1) { return 0; }

	Index bitTiling = 0;
	while (tiling > 1) //
	{
		bitTiling++;
		tiling >>= 1; //divide by 2
	}
	return bitTiling;
}


//! structure for colored line
class GLLine
{
public:
	Index itemID;			//!< itemID according to ItemType and index, see Index2ItemID(...)
	Float3 point1;			//!< 3D point coordinates
	Float3 point2;			//!< 3D point coordinates

	Float4 color1;			//!< RGBA color in range 0.f - 1.f; A ... alpha
	Float4 color2;			//!< RGBA color in range 0.f - 1.f; A ... alpha
};

//! structure for a quadratic (3-node) line (#2709): the end points 0 and 1, then the mid node 2; kept as it is, the renderers
//! split it into straight lines when they draw (EXUvis::SplitLines3), with visualizationSettings.openGL.advanced.curvedTriangleTilingAngle
class GLLine3
{
public:
	Index itemID;					//!< itemID according to ItemType and index, see Index2ItemID(...)
	std::array<Float3, 3> points;	//!< 3D point coordinates: end points, then mid node
	std::array<Float4, 3> colors;	//!< RGBA color in range 0.f - 1.f; A ... alpha
};

//! the resolution of a GLSphere that takes visualizationSettings.general.sphereTiling when it is drawn (#2877)
const Index glSphereResolutionFromSettings = -2;

//! structure for a point (node); drawing might be realized as point, circle or sphere
class GLSphere
{
public:
	Index itemID;			//!< itemID according to ItemType and index, see Index2ItemID(...)
	Float3 point;			//!< 3D point coordinates
	Float4 color;			//!< RGBA color in range 0.f - 1.f; A ... alpha
	float radius;			//!< when drawn as sphere
	Index resolution;		//!< resolution when drawn as sphere, indicates 2^i number of triangles along halfcircle, currently limited between i=0 and i=7; -1: drawn as point; glSphereResolutionFromSettings: general.sphereTiling
};

//! structure for a circle in XY-plane with radius
class GLCircleXY
{
public:
	Index itemID;			//!< itemID according to ItemType and index, see Index2ItemID(...)
	Float3 point;			//!< 3D point coordinates
	Float4 color;			//!< RGBA color in range 0.f - 1.f; A ... alpha
	float radius;			//!< circle radius
	Index numberOfSegments; //!< set to 0 to use default number of segments
};

//! structure for colored text at position
class GLText
{
public:
	Index itemID;			//!< itemID according to ItemType and index, see Index2ItemID(...)
	Float3 point;			//!< 3D point coordinates
	Float4 color;			//!< RGBA color in range 0.f - 1.f; A ... alpha
	float fontSize;			//!< size of text; if size==0 --> use default text size
	float offsetX;			//!< offset of text in x-direction relative to textsize; not corotated with model
	float offsetY;			//!< offset of text in y-direction relative to textsize; not corotated with model
	char* text;				//!< pointer to 0-terminated string
};

//! structure for colored triangle: points, normals and colors per triangle node point
//! 
//! local indices: triangle viewd from outside (counter-clockwise local numbering)
//! 3
//! |\
//! | \
//! |  \
//! 1---2
//! 
class GLTriangle
{
public:
	Index itemID;						//!< itemID according to ItemType and index, see Index2ItemID(...)
	std::array< Float3, 3> points;		//!< 3D point coordinates
	std::array< Float3, 3> normals;		//!< 3D normal coordinates, pointing outwards; [0,0,0] if unused
	std::array< Float4, 3> colors;		//!< RGBA color in range 0.f - 1.f; A ... alpha
	GLisFiniteElement isFiniteElement;	//!< true, if finite element with different handling of edge drawing, etc.
	GLhiddenEdges hiddenEdges = 0;		//!< bit k set: the edge k from point k to point k+1 is not drawn as an edge, e.g. the diagonal of a quadrilateral (#4014)
};

//! a triangle with a texture (#3030): the number of the texture in the TextureStore and the texture coordinates (u, v) of
//! its points; kept in an array of its own, so that the triangles without texture keep their size and their path
class GLTexturedTriangle : public GLTriangle
{
public:
	Index textureID;								//!< number in the TextureStore
	std::array< Float2, 3> textureCoordinates;		//!< (u, v) per point; (0,0) is the bottom left of the image
};

//! structure for a 6-node quadratic triangle (#2709): corners 0,1,2 counter-clockwise seen from outside, then the mid-side
//! nodes 3 (between 0 and 1), 4 (between 1 and 2) and 5 (between 2 and 0); points, normals and colors per node, the points
//! duplicated per triangle as for GLTriangle; kept as they are, the renderers split them into flat triangles when they draw
//! (EXUvis::SplitTriangles6), with the current visualizationSettings.openGL.advanced.curvedTriangleTilingAngle
class GLTriangle6
{
public:
	Index itemID;						//!< itemID according to ItemType and index, see Index2ItemID(...)
	std::array< Float3, 6> points;		//!< 3D point coordinates
	std::array< Float3, 6> normals;		//!< 3D normals, pointing outwards; used if hasNormals, else the normals of the geometry
	std::array< Float4, 6> colors;		//!< RGBA color in range 0.f - 1.f; A ... alpha (or material index)
	bool hasNormals;					//!< true, if normals are given
	GLisFiniteElement isFiniteElement;	//!< true, if finite element with different handling of edge drawing, etc.
	GLhiddenEdges hiddenEdges = 0;		//!< bit k set: the edge k (corners k, k+1 and mid node k+3) is not drawn as an edge (#4014)
};

//!interface for system graphics data
// data is read by glfwClient (other thread) and Visualization
class GraphicsData
{
public:
	ResizableArray<GLLine> glLines;				//!< lines to be displayed
	ResizableArray<GLLine3> glLines3;			//!< quadratic lines, split by the renderers when they draw (#2709)
	ResizableArray<GLSphere> glSpheres;			//!< points to be displayed
	ResizableArray<GLCircleXY> glCirclesXY;		//!< circles to be displayed
	ResizableArray<GLText> glTexts;				//!< texts to be displayed
	ResizableArray<GLTriangle> glTriangles;		//!< triangles to be displayed
	ResizableArray<GLTriangle6> glTriangles6;	//!< 6-node triangles, split by the renderers when they draw (#2709)
	ResizableArray<GLTexturedTriangle> glTexturedTriangles;	//!< triangles with a texture (#3030)

	//bool isStatic;				//!< true, if object is fixed to world-frame (e.g. background or groundObject)
	//bool isRigid;				//!< signals that after creation of the object, all points just undergo a rigidbody transformation
	//hMatrix4f transformation;	//!< used for rigidbody transformation, if object is rigid

private:
	mutable std::atomic_flag lock;
	uint64_t visualizationCounter;
	//bool updateGraphicsDataNow;		//! flag set by Renderer to recompute graphics data (e.g. when settings changed)
	float contourCurrentMinValue;	//! current minimum value for contour plot
	float contourCurrentMaxValue;	//! current maximum value for contour plot
	//! the color bar of an item that colors its own quantity with the contour colors (the pressure of a journal bearing,
	//! #4117), shown if no contour.outputVariable is selected: a string literal (read by the render thread without a
	//! lock, so not a string that is rebuilt), nullptr for none; set while drawing, reset by FlushData
	const char* itemColorBarTitle;
	float itemColorBarMinValue;
	float itemColorBarMaxValue;

public:
	GraphicsData()
	{
		contourCurrentMinValue = EXUstd::_MAXFLOAT;
		contourCurrentMaxValue = EXUstd::_MINFLOAT;
		itemColorBarTitle = nullptr;
		itemColorBarMinValue = 0.f;
		itemColorBarMaxValue = 0.f;
		visualizationCounter = 0;
		ClearLock();
	}
	//! Aquire lock for data, such that computation / visualization thread does not access data at the same time
	void LockData() const
	{
		EXUstd::WaitAndLockSemaphore(lock);
		//now data is locked until it is cleared!!!
		//hereafter, lock must be cleared, otherwise, a new lock is not possible
	}
	//! Release the lock of a previous LockData()
	void ClearLock() const
	{
		EXUstd::ReleaseSemaphore(lock);
	}

	virtual ~GraphicsData()
	{
		FlushData();
	}

	const uint64_t& GetVisualizationCounter() const { return visualizationCounter; };
	uint64_t& GetVisualizationCounter() { return visualizationCounter; };

	//const bool& GetUpdateGraphicsDataNow() const { return updateGraphicsDataNow; };
	//bool& GetUpdateGraphicsDataNow() { return updateGraphicsDataNow; };

	const float& GetContourCurrentMinValue() const { return contourCurrentMinValue; };
	float& GetContourCurrentMinValue() { return contourCurrentMinValue; };

	const float& GetContourCurrentMaxValue() const { return contourCurrentMaxValue; };
	float& GetContourCurrentMaxValue() { return contourCurrentMaxValue; };

	//! the title of the color bar of an item, nullptr for none
	const char* GetItemColorBarTitle() const { return itemColorBarTitle; }
	float GetItemColorBarMinValue() const { return itemColorBarMinValue; }
	float GetItemColorBarMaxValue() const { return itemColorBarMaxValue; }
	//! an item colors its quantity in the range [minValue, maxValue] with the contour colors; the range of several items
	//! with the same title is joined for the color bar; title must be a string literal
	void SetItemColorBar(const char* title, float minValue, float maxValue)
	{
		if (itemColorBarTitle == title)
		{
			minValue = EXUstd::Minimum(minValue, itemColorBarMinValue);
			maxValue = EXUstd::Maximum(maxValue, itemColorBarMaxValue);
		}
		itemColorBarMinValue = minValue;
		itemColorBarMaxValue = maxValue;
		itemColorBarTitle = title;
	}

	//! clear lists (keep allocated data) and deallocate data of texts, allocated with new
	void FlushData()
	{
		LockData();
		itemColorBarTitle = nullptr;
		for (auto item : glTexts)
		{
			delete[] item.text;
		}
		glLines.SetNumberOfItems(0);
		glLines3.SetNumberOfItems(0);
		glSpheres.SetNumberOfItems(0);
		glCirclesXY.SetNumberOfItems(0);
		glTexts.SetNumberOfItems(0);
		glTriangles.SetNumberOfItems(0);
		glTriangles6.SetNumberOfItems(0);
		glTexturedTriangles.SetNumberOfItems(0);

		ClearLock();
	}

	//! the box of the graphics data in the view; with onlyItemID, only the elements that this item drew (#3027)
	Box3DF ComputeMaxScene(const Matrix3DF& rotationMV, const Float3& translationMV, bool transform = true,
		Index onlyItemID = itemIDinvalidValue) const
	{
		LockData();

		//max scene size from current line data:
		Box3DF box;
		if (translationMV == Float3(0) && rotationMV == EXUmath::unitMatrix3DF) { transform = false; }

		auto Transform = [&](const Float3& p) -> Float3 {
			if (transform) {
				return rotationMV * p + translationMV;
			}
			else {
				return p;
			}
		};

		for (const GLLine& item : glLines)
		{
			if (onlyItemID != itemIDinvalidValue && item.itemID != onlyItemID) { continue; }
			box.Add(Transform(item.point1));
			box.Add(Transform(item.point2));
		}
		for (const GLLine3& item : glLines3)
		{
			if (onlyItemID != itemIDinvalidValue && item.itemID != onlyItemID) { continue; }
			for (const Float3& point : item.points) { box.Add(Transform(point)); }
		}
		for (const GLText& item : glTexts)
		{
			if (onlyItemID != itemIDinvalidValue && item.itemID != onlyItemID) { continue; }
			box.Add(Transform(item.point));
		}
		for (const GLSphere& item : glSpheres)
		{
			if (onlyItemID != itemIDinvalidValue && item.itemID != onlyItemID) { continue; }
			Box3DF sphere(Transform(item.point), EXUstd::Maximum(item.radius,0.f) ); //avoid negative radius
			box.Add(sphere);
		}
		for (const GLCircleXY& item : glCirclesXY)
		{
			if (onlyItemID != itemIDinvalidValue && item.itemID != onlyItemID) { continue; }
			Box3DF circle(Transform(item.point), EXUstd::Maximum(item.radius, 0.f)); //avoid negative radius
			box.Add(circle);
		}
		for (const GLTriangle& item : glTriangles)
		{
			if (onlyItemID != itemIDinvalidValue && item.itemID != onlyItemID) { continue; }
			for (const Float3& point : item.points)
			{
				box.Add(Transform(point));
			}
		}
		for (const GLTriangle6& item : glTriangles6)
		{
			if (onlyItemID != itemIDinvalidValue && item.itemID != onlyItemID) { continue; }
			for (const Float3& point : item.points)
			{
				box.Add(Transform(point));
			}
		}
		for (const GLTexturedTriangle& item : glTexturedTriangles)
		{
			if (onlyItemID != itemIDinvalidValue && item.itemID != onlyItemID) { continue; }
			for (const Float3& point : item.points)
			{
				box.Add(Transform(point));
			}
		}

		ClearLock();
		return box;
	}

	//! hiddenSystems: the indices in graphicsDataList left out, the hideMbs of a view (#3442)
	static Box3DF ComputeMaxScene(ResizableArray<GraphicsData*>* graphicsDataList, 
		const Matrix3DF& rotationMV, const Float3& translationMV,
		float minSceneSize, float emptySceneSize = 1.f, const ArrayIndex* hiddenSystems = nullptr)
	{
		Box3DF box;
		if (graphicsDataList != nullptr)// && state != nullptr && visSettings != nullptr)
		{
			for (Index system = 0; system < graphicsDataList->NumberOfItems(); system++)
			{
				if (hiddenSystems && hiddenSystems->GetIndexOfItem(system) != EXUstd::InvalidIndex) { continue; }
				box.Add((*graphicsDataList)[system]->ComputeMaxScene( rotationMV.GetTransposed(), -translationMV)); //inverted transformation, as OpenGL works "inverted" here
			}
		}
		if (box.Empty() || box.Radius() == 0.f)
		{
			box = Box3DF(Float3(0.f), 0.5f); //box with radius 0.5 / size 1
		}
		else if (box.Radius() * 2.f < minSceneSize)
		{
			float r = box.Radius();
			box.InflateFactor(0.5f * minSceneSize / r); //inflate all axes to exactly obtain minSceneSize
		}
		return box;
	}

	template<class TPoint>
	Index AddLine(const TPoint& point1, const TPoint& point2, const Float4& color1, const Float4& color2,
		Index itemID)
	{
		GLLine line;
		line.itemID = itemID;
		line.point1 = Float3({ (float)point1[0],(float)point1[1],(float)point1[2] });
		line.point2 = Float3({ (float)point2[0],(float)point2[1],(float)point2[2] });
		line.color1 = color1;
		line.color2 = color2;
		return glLines.Append(line);
	}

	Index AddSphere(const Vector3D& point, const Float4& color, Index itemID, 
		float radius=-1.f, Index resolution=-1)
	{
		GLSphere glSphere;
		glSphere.itemID = itemID;
		glSphere.point = Float3({ (float)point[0],(float)point[1],(float)point[2] });
		glSphere.color = color;
		glSphere.radius = radius;
		glSphere.resolution = resolution;

		return glSpheres.Append(glSphere);
	}

	//! create circle i XY-plane with centerPoint, radius, color and numberOfSegments (0 ... use default value)
	//Index AddCircleXY(const Vector3D& centerPoint, float radius, const Float4& color, Index numberOfSegments = 0, Index index, ItemType itemType)
	Index AddCircleXY(const Vector3D& centerPoint, float radius, const Float4& color, Index numberOfSegments, 
		Index itemID)
	{
		GLCircleXY circle;
		circle.itemID = itemID;
		circle.point = Float3({ (float)centerPoint[0],(float)centerPoint[1],(float)centerPoint[2] });
		circle.radius = radius;
		circle.color = color;
		circle.numberOfSegments = numberOfSegments;
		return glCirclesXY.Append(circle);
	}

	//! create a triangle with local colors; normals not considered in this call!
	Index AddTriangle(const std::array<Float3, 3>& points, const std::array<Float4, 3>& colors,
		Index itemID, GLisFiniteElement isFiniteElement=false)
	{
		GLTriangle trig;
		trig.itemID = itemID;
		trig.isFiniteElement = isFiniteElement;

		for (Index i = 0; i < (Index)points.size(); i++)
		{
			trig.points[i] = points[i];
			trig.normals[i] = Float3({ 0.,0.,0. });
			trig.colors[i] = colors[i];
		}
		return glTriangles.Append(trig);
	}

	//! create a triangle with local colors; normals not considered in this call!
	Index AddTriangle(const std::array<Float3, 3>& points, const std::array<Float3, 3>& normals, const std::array<Float4, 3>& colors,
		Index itemID, GLisFiniteElement isFiniteElement = false)
	{
		GLTriangle trig;
		trig.itemID = itemID;
		trig.isFiniteElement = isFiniteElement;

		for (Index i = 0; i < (Index)points.size(); i++)
		{
			trig.points[i] = points[i];
			trig.normals[i] = normals[i];
			trig.colors[i] = colors[i];
		}
		return glTriangles.Append(trig);
	}

	//! create a triangle with local colors; normals not considered in this call!
	Index AddTriangle(const std::array<Vector3D, 3>& points, const std::array<Float4, 3>& colors, 
		Index itemID, GLisFiniteElement isFiniteElement = false)
	{
		GLTriangle trig;
		trig.itemID = itemID;
		trig.isFiniteElement = isFiniteElement;

		Vector3D normal = EXUmath::ComputeTriangleNormal(points[0], points[1], points[2]);

		for (Index i = 0; i < (Index)points.size(); i++)
		{
			trig.points[i] = Float3({ (float)(points[i][0]), (float)(points[i][1]), (float)(points[i][2]) });
			trig.normals[i] = Float3({ (float)(normal[0]), (float)(normal[1]), (float)(normal[2]) });
			trig.colors[i] = colors[i];
		}
		return glTriangles.Append(trig);
	}

	//! create a triangle with local colors; normals not considered in this call!
	Index AddTriangle(const std::array<Vector3D, 3>& points, const std::array<Vector3D, 3>& normals, const std::array<Float4, 3>& colors, 
		Index itemID, GLisFiniteElement isFiniteElement = false)
	{
		GLTriangle trig;
		trig.itemID = itemID;
		trig.isFiniteElement = isFiniteElement;

		for (Index i = 0; i < (Index)points.size(); i++)
		{
			trig.points[i] = Float3({ (float)(points[i][0]), (float)(points[i][1]), (float)(points[i][2]) });
			trig.normals[i] = Float3({ (float)(normals[i][0]), (float)(normals[i][1]), (float)(normals[i][2]) });;
			trig.colors[i] = colors[i];
		}
		return glTriangles.Append(trig);
	}

	//! create a quad with local colors; normals not considered in this call!
	template<class TPoint>
	void AddQuad(const std::array<TPoint, 4>& points, const std::array<Float4, 4>& colors,
		Index itemID, GLisFiniteElement isFiniteElement = false)
	{
		GLTriangle trig;
		trig.itemID = itemID;
		trig.isFiniteElement = isFiniteElement;

		TPoint normal = EXUmath::ComputeTriangleNormal(points[0], points[1], points[2]);

		for (Index i = 0; i < 3; i++)
		{
			trig.points[i] = Float3({ (float)(points[i][0]), (float)(points[i][1]), (float)(points[i][2]) });
			trig.normals[i] = Float3({ (float)(normal[0]), (float)(normal[1]), (float)(normal[2]) });
			trig.colors[i] = colors[i];
		}
		glTriangles.Append(trig);
		for (Index i = 0; i < 3; i++)
		{
			Index ii = i;
			if (i > 0) { ii++; }
			trig.points[i] = Float3({ (float)(points[ii][0]), (float)(points[ii][1]), (float)(points[ii][2]) });
			trig.normals[i] = Float3({ (float)(normal[0]), (float)(normal[1]), (float)(normal[2]) });;
			trig.colors[i] = colors[ii];
		}
		glTriangles.Append(trig);
	}

	//! create a quad with points, normals and colors
	template<class TPoint>
	void AddQuad(const std::array<TPoint, 4>& points, const std::array<TPoint, 4>& normals, const std::array<Float4, 4>& colors,
		Index itemID, GLisFiniteElement isFiniteElement = false)
	{
		GLTriangle trig;
		trig.itemID = itemID;
		trig.isFiniteElement = isFiniteElement;

		for (Index i = 0; i < 3; i++)
		{
			trig.points[i] = Float3({ (float)(points[i][0]), (float)(points[i][1]), (float)(points[i][2]) });
			trig.normals[i] = Float3({ (float)(normals[i][0]), (float)(normals[i][1]), (float)(normals[i][2]) });
			trig.colors[i] = colors[i];
		}
		glTriangles.Append(trig);
		for (Index i = 0; i < 3; i++)
		{
			Index ii = i;
			if (i > 0) { ii++; }
			trig.points[i] = Float3({ (float)(points[ii][0]), (float)(points[ii][1]), (float)(points[ii][2]) });
			trig.normals[i] = Float3({ (float)(normals[ii][0]), (float)(normals[ii][1]), (float)(normals[ii][2]) });
			trig.colors[i] = colors[ii];
		}
		glTriangles.Append(trig);
	}

	//! create text from string with 3D-point, color and size (0 ... use default text size)
	//Index AddText(const Vector3D& point, const Float4& color, const STDstring& text, float size = 0.f, float offsetX = 0.f, float offsetY = 0.f, Index index, ItemType itemType)
	Index AddText(const Vector3D& point, const Float4& color, const STDstring& text, float fontSize, float offsetX, float offsetY, 
		Index itemID)
	{
		return AddText(Float3({ (float)point[0],(float)point[1],(float)point[2] }), color, text, fontSize, offsetX, offsetY, itemID);
	}

	//! create text from string with 3D-point, color and size (0 ... use default text size)
	//Index AddText(const Vector3D& point, const Float4& color, const STDstring& text, float size = 0.f, float offsetX = 0.f, float offsetY = 0.f, Index index, ItemType itemType)
	Index AddText(const Float3& point, const Float4& color, const STDstring& text, float fontSize, float offsetX, float offsetY, 
		Index itemID)
	{
		GLText glText;
		glText.itemID = itemID;

		glText.point = point;
		glText.color = color;
		glText.fontSize = fontSize;
		glText.offsetX = offsetX;
		glText.offsetY = offsetY;

		int len = (int)text.size();
		glText.text = new char[len + 1]; //will be deleted in destructor of GraphicsData
		//strcpy_s(glText.text, len + 1, text.c_str()); //not working with gcc
		strcpy(glText.text, text.c_str());

		return glTexts.Append(glText);
	}

	virtual void Print(std::ostream& os) const
	{
		os << "GraphicsData:\n";
		os << "  number of lines  = " << glLines.NumberOfItems() << "\n";
		os << "  number of points = " << glSpheres.NumberOfItems() << "\n";
		os << "  number of circles= " << glCirclesXY.NumberOfItems() << "\n";
		os << "  number of texts  = " << glTexts.NumberOfItems() << "\n";
		os << "  number of trigs  = " << glTriangles.NumberOfItems() << "\n";
		os << "  number of textured trigs = " << glTexturedTriangles.NumberOfItems() << "\n";

		os << "\n";
	}

	friend std::ostream& operator<<(std::ostream& os, const GraphicsData& object)
	{
		object.Print(os);
		return os;
	}


};

#endif
