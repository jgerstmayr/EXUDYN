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
#include <atomic>
#include <cstring>						//strlen
#include <memory>						//std::shared_ptr
#include <vector>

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

//! the characters of the texts of a GraphicsData or BodyGraphicsData, 0-terminated one after the other; a GLText holds
//! the offset of its text, so that the texts are plain data, copied with the arrays and cleared with them, with no
//! allocation per text
class GLTextArena
{
	std::vector<char> chars;
public:
	//! append a 0-terminated text and return its offset
	Index Add(const char* text)
	{
		Index offset = (Index)chars.size();
		chars.insert(chars.end(), text, text + strlen(text) + 1);
		return offset;
	}
	Index Add(const STDstring& text) { return Add(text.c_str()); }
	//! the text at an offset returned by Add
	const char* Get(Index offset) const { return chars.data() + offset; }
	void Clear() { chars.clear(); }	//!< keeps the capacity
	void Swap(GLTextArena& other) { chars.swap(other.chars); }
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
	Index textOffset;		//!< the text in the GLTextArena of the data that holds this GLText: TextOf(...) of the data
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

//! the primitives of a body in its own coordinates: built once from Python (PyWriteBodyGraphicsDataList), immutable
//! afterwards and shared by the item that holds it and the instances that draw it (#4179); a new graphicsData from
//! Python is a new mesh, the old one lives until the last instance that refers to it is dropped
class GraphicsMesh
{
public:
	ResizableArray<GLLine> glLines;				//!< lines to be displayed
	ResizableArray<GLCircleXY> glCirclesXY;		//!< circles to be displayed
	ResizableArray<GLText> glTexts;				//!< texts to be displayed; the characters in textArena
	ResizableArray<GLTriangle> glTriangles;		//!< triangles to be displayed; drawn as an instance of the mesh
	ResizableArray<GLSphere> glSpheres;			//!< spheres of the type 'Spheres' (#2709)
	ResizableArray<GLTriangle6> glTriangles6;	//!< 6-node triangles of the key 'triangles6' of a TriangleList (#2709)
	ResizableArray<GLLine3> glLines3;			//!< quadratic lines: Lines with shape 'quadratic', the key 'edges3' of a TriangleList (#2709)
	ResizableArray<GLTexturedTriangle> glTexturedTriangles;	//!< triangles of a TriangleList with the key 'texture' (#3030)
	GLTextArena textArena;						//!< the characters of glTexts
	Index meshID;								//!< process-unique; the renderers key their display lists by it
	bool transient;								//!< built for one update (a graphics user function): drawn as a copy, never as an instance
	bool counted;								//!< in numberOfMeshes; not the shared empty mesh
	bool uniformColor;							//!< the triangles carry no color of their own: every instance gives its color (the unit meshes of the small shapes, #4185)

	static inline std::atomic<Index> nextMeshID{ 1 };
	static inline std::atomic<Index> numberOfMeshes{ 0 };	//!< the meshes alive, for tests

	explicit GraphicsMesh(bool counted = true) : meshID(nextMeshID++), transient(false), counted(counted), uniformColor(false) { if (counted) { numberOfMeshes++; } }
	GraphicsMesh(const GraphicsMesh&) = delete;
	GraphicsMesh& operator=(const GraphicsMesh&) = delete;
	~GraphicsMesh() { if (counted) { numberOfMeshes--; } }

	//! the text of a GLText of this mesh
	const char* TextOf(const GLText& text) const { return textArena.Get(text.textOffset); }

	//! clear lists (keep allocated data) and the texts
	void FlushData()
	{
		glLines.SetNumberOfItems(0);
		glSpheres.SetNumberOfItems(0);
		glTriangles6.SetNumberOfItems(0);
		glLines3.SetNumberOfItems(0);
		glCirclesXY.SetNumberOfItems(0);
		glTexts.SetNumberOfItems(0);
		glTriangles.SetNumberOfItems(0);
		glTexturedTriangles.SetNumberOfItems(0);
		textArena.Clear();
	}
};

//! a body drawn by a reference to its mesh (#4179): the plain triangles of the mesh in body coordinates and the
//! transformation to global coordinates; the other primitives of the mesh are copied into the arrays, as before.
//! A small shape - a cylinder, a cone, a cube - is an instance of a shared unit mesh with a scaling and its color (#4185)
class GLInstance
{
public:
	Index itemID;								//!< as for every primitive
	std::shared_ptr<const GraphicsMesh> mesh;	//!< kept alive by the instance while a frame draws it
	Matrix3DF rotation;							//!< body to global
	Float3 position;
	Float3 scale;								//!< applied before the rotation; the normals by its inverse, normalized
	Float4 color;								//!< the color of all vertices, if applyColor
	bool applyRotation;							//!< false: rotation is the identity
	bool applyScale;							//!< false: scale is 1
	bool applyColor;							//!< true: color replaces the colors of the mesh
	Index trianglesBefore;						//!< the number of glTriangles when the instance was added: the place of its triangles in the order of the items
	Index flattenedOffset;						//!< the start of its triangles in instanceTriangles, once flattened
};

//! the primitives of one system, as the renderers draw them. A VisualizationSystem holds two: the one being built by
//! UpdateGraphicsData and the one shown, which the renderers, GetGraphicsData and ComputeMaxScene read; the builder
//! fills its own under LockData() and exchanges the two with Swap() at the end, which waits until no reader holds a
//! read guard (BeginRead/EndRead, GraphicsDataReadGuard) - so a frame never sees a half-built scene, also when the
//! Python thread rebuilds while a render window runs
class GraphicsData
{
public:
	ResizableArray<GLLine> glLines;				//!< lines to be displayed
	ResizableArray<GLLine3> glLines3;			//!< quadratic lines, drawn as lines3Split (#2709)
	ResizableArray<GLSphere> glSpheres;			//!< points to be displayed
	ResizableArray<GLCircleXY> glCirclesXY;		//!< circles to be displayed
	ResizableArray<GLText> glTexts;				//!< texts to be displayed; the characters in textArena
	ResizableArray<GLTriangle> glTriangles;		//!< triangles to be displayed
	ResizableArray<GLTriangle6> glTriangles6;	//!< 6-node triangles, drawn as triangles6Split (#2709)
	ResizableArray<GLTexturedTriangle> glTexturedTriangles;	//!< triangles with a texture (#3030)
	GLTextArena textArena;						//!< the characters of glTexts

	//! the split of the 6-node triangles and the quadratic lines into flat ones, made by the first renderer that draws
	//! a build (EXUvis::SplitCurvedIfChanged, with visualizationSettings.openGL.advanced, which stores the settings it
	//! used in splitKey) and kept for every further view and frame of the build, until these settings change
	ResizableArray<GLTriangle> triangles6Split;		//!< the flat triangles of glTriangles6
	ResizableArray<GLLine> triangles6FaceEdges;		//!< the curved edges of the 6-node triangles that are not finite elements, for showFaceEdges
	ResizableArray<GLLine> triangles6MeshEdges;		//!< the curved edges of the 6-node triangles of finite elements, for showMeshEdges
	ResizableArray<GLLine> lines3Split;				//!< the straight lines of glLines3
	std::array<float, 3> splitKey;					//!< curvedTriangleTilingAngle, curvedTriangleMaxTiling, curvedTriangleContourMinTiling of the split
	bool splitValid;								//!< false after FlushData, true after a split
	bool splitFaceEdges, splitMeshEdges;			//!< the edges computed with the split: only those a renderer asked for

	//! the bodies drawn as instances of their meshes (#4179), in the order of the items; their triangles in global
	//! coordinates are made by the first reader that needs them as such (EXUvis::FlattenInstancesIfNeeded: the
	//! raytracer, GetGraphicsData, the OpenGL renderer where a display list does not do) and kept for the build
	std::vector<GLInstance> glInstances;
	ResizableArray<GLTriangle> instanceTriangles;	//!< the triangles of glInstances, moved to the bodies, each instance at its flattenedOffset
	bool instancesFlattened;						//!< instanceTriangles are those of glInstances
	bool acceptsInstances;							//!< the primitives may draw the small shapes as instances (#4185): true for the build of a system, whose readers know glInstances; false for an overlay or a temporary data, read as triangles only

private:
	mutable std::atomic_flag lock;			//!< held by the builder while it fills the data, and by a renderer while it re-splits
	mutable std::atomic<Index> readers;		//!< the holders of a read guard; -1 while Swap exchanges the data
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
		splitKey = { 0.f, 0.f, 0.f };
		splitValid = false;
		splitFaceEdges = false;
		splitMeshEdges = false;
		instancesFlattened = false;
		acceptsInstances = false;
		readers = 0;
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

	//! hold the data for reading until EndRead(); may be nested; waits only while a Swap is in progress
	void BeginRead() const
	{
		Index r = readers.load(std::memory_order_acquire);
		while (true)
		{
			if (r < 0) { r = readers.load(std::memory_order_acquire); continue; }
			if (readers.compare_exchange_weak(r, r + 1, std::memory_order_acq_rel)) { break; }
		}
	}
	void EndRead() const { readers.fetch_sub(1, std::memory_order_acq_rel); }

	//! exchange the content with other, without copying: the built data becomes the shown one; waits until no reader
	//! holds this data, and holds off new readers meanwhile; the locks and the readers of both stay as they are
	void Swap(GraphicsData& other)
	{
		Index expected = 0;
		while (!readers.compare_exchange_weak(expected, -1, std::memory_order_acq_rel)) { expected = 0; }
		glLines.Swap(other.glLines);
		glLines3.Swap(other.glLines3);
		glSpheres.Swap(other.glSpheres);
		glCirclesXY.Swap(other.glCirclesXY);
		glTexts.Swap(other.glTexts);
		glTriangles.Swap(other.glTriangles);
		glTriangles6.Swap(other.glTriangles6);
		glTexturedTriangles.Swap(other.glTexturedTriangles);
		textArena.Swap(other.textArena);
		triangles6Split.Swap(other.triangles6Split);
		triangles6FaceEdges.Swap(other.triangles6FaceEdges);
		triangles6MeshEdges.Swap(other.triangles6MeshEdges);
		lines3Split.Swap(other.lines3Split);
		std::swap(splitKey, other.splitKey);
		std::swap(splitValid, other.splitValid);
		std::swap(splitFaceEdges, other.splitFaceEdges);
		std::swap(splitMeshEdges, other.splitMeshEdges);
		glInstances.swap(other.glInstances);
		instanceTriangles.Swap(other.instanceTriangles);
		std::swap(instancesFlattened, other.instancesFlattened);
		std::swap(contourCurrentMinValue, other.contourCurrentMinValue);
		std::swap(contourCurrentMaxValue, other.contourCurrentMaxValue);
		std::swap(itemColorBarTitle, other.itemColorBarTitle);
		std::swap(itemColorBarMinValue, other.itemColorBarMinValue);
		std::swap(itemColorBarMaxValue, other.itemColorBarMaxValue);
		readers.store(0, std::memory_order_release);
	}

	virtual ~GraphicsData() {}

	//! the text of a GLText of this data
	const char* TextOf(const GLText& text) const { return textArena.Get(text.textOffset); }

	//! take the contour range of other, from which the next build starts (the range of the previous frame, for contour.reduceRange)
	void SetContourRange(const GraphicsData& other)
	{
		contourCurrentMinValue = other.contourCurrentMinValue;
		contourCurrentMaxValue = other.contourCurrentMaxValue;
	}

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

	//! clear lists (keep allocated data), the texts and the split
	void FlushData()
	{
		LockData();
		itemColorBarTitle = nullptr;
		glLines.SetNumberOfItems(0);
		glLines3.SetNumberOfItems(0);
		glSpheres.SetNumberOfItems(0);
		glCirclesXY.SetNumberOfItems(0);
		glTexts.SetNumberOfItems(0);
		glTriangles.SetNumberOfItems(0);
		glTriangles6.SetNumberOfItems(0);
		glTexturedTriangles.SetNumberOfItems(0);
		textArena.Clear();
		triangles6Split.SetNumberOfItems(0);
		triangles6FaceEdges.SetNumberOfItems(0);
		triangles6MeshEdges.SetNumberOfItems(0);
		lines3Split.SetNumberOfItems(0);
		splitValid = false;
		glInstances.clear();
		instanceTriangles.SetNumberOfItems(0);
		instancesFlattened = false;

		ClearLock();
	}

	//! a body as an instance of its mesh: its triangles are drawn from the mesh with the transformation
	void AddInstance(const std::shared_ptr<const GraphicsMesh>& mesh, const Float3& position, const Matrix3DF& rotation,
		bool applyRotation, Index itemID)
	{
		GLInstance instance;
		instance.itemID = itemID;
		instance.mesh = mesh;
		instance.position = position;
		instance.rotation = rotation;
		instance.scale = Float3({ 1.f, 1.f, 1.f });
		instance.color = Float4({ 1.f, 1.f, 1.f, 1.f });
		instance.applyRotation = applyRotation;
		instance.applyScale = false;
		instance.applyColor = false;
		instance.trianglesBefore = glTriangles.NumberOfItems();
		instance.flattenedOffset = 0;
		glInstances.push_back(instance);
	}

	//! a shape as an instance of a unit mesh (#4185): scaled, rotated, moved and colored
	void AddInstance(const std::shared_ptr<const GraphicsMesh>& mesh, const Float3& position, const Matrix3DF& rotation,
		bool applyRotation, const Float3& scale, const Float4& color, Index itemID)
	{
		AddInstance(mesh, position, rotation, applyRotation, itemID);
		GLInstance& instance = glInstances.back();
		instance.scale = scale;
		instance.color = color;
		instance.applyScale = true;
		instance.applyColor = true;
	}

	//! the number of triangles of the instances
	Index NumberOfInstanceTriangles() const
	{
		Index n = 0;
		for (const GLInstance& instance : glInstances) { n += instance.mesh->glTriangles.NumberOfItems(); }
		return n;
	}

	//! the box of the graphics data in the view; with onlyItemID, only the elements that this item drew (#3027)
	Box3DF ComputeMaxScene(const Matrix3DF& rotationMV, const Float3& translationMV, bool transform = true,
		Index onlyItemID = itemIDinvalidValue) const
	{
		BeginRead();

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
		for (const GLInstance& instance : glInstances) //every point, as for the copied triangles: the same box
		{
			if (onlyItemID != itemIDinvalidValue && instance.itemID != onlyItemID) { continue; }
			Float3 p;
			for (const GLTriangle& item : instance.mesh->glTriangles)
			{
				for (const Float3& point : item.points)
				{
					Float3 q = point;
					if (instance.applyScale) { for (Index k = 0; k < 3; k++) { q[k] *= instance.scale[k]; } }
					if (instance.applyRotation) { EXUmath::RigidBodyTransformation(instance.rotation, instance.position, q, p); }
					else { p = q + instance.position; }
					box.Add(Transform(p));
				}
			}
		}

		EndRead();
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
		glText.textOffset = textArena.Add(text);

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

//! holds the graphics data of all systems of a list for reading while it lives (a frame, a selection, GetGraphicsData);
//! may be nested; a Swap of the builder waits until the guards are gone
class GraphicsDataListReadGuard
{
	const ResizableArray<GraphicsData*>* list;
	Index count;	//!< the systems held, in case the list grows meanwhile
public:
	GraphicsDataListReadGuard(const ResizableArray<GraphicsData*>* listInit) : list(listInit), count(0)
	{
		if (list == nullptr) { return; }
		count = list->NumberOfItems();
		for (Index i = 0; i < count; i++) { (*list)[i]->BeginRead(); }
	}
	~GraphicsDataListReadGuard()
	{
		for (Index i = 0; i < count; i++) { (*list)[i]->EndRead(); }
	}
	GraphicsDataListReadGuard(const GraphicsDataListReadGuard&) = delete;
	GraphicsDataListReadGuard& operator=(const GraphicsDataListReadGuard&) = delete;
};

#endif
