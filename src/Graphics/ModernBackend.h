/** ***********************************************************************************************
* @brief        The modern renderer (RG28): ModernBackend draws the scene of a view with sokol_gfx in the context
*               the views share - the bodies as instances of their meshes, the per-frame primitives from stream
*               buffers, four lights per pixel, the gradient background, the camera of the RenderState, the texts
*               from an atlas of the bitmap font or as line glyphs, the static overlay and the pixel overlays
*               (scopes, controls, icon bar), the highlight of an item, the clipping plane cut in the shaders, the
*               shadows of the lights from shadow maps, the depth sorting of the faces, the normals of the faces,
*               and picks the item under the mouse from an ID target and draws images into an offscreen target of
*               any size. Compiled with EXUDYN_MODERN_RENDERER (the default build); the renderer of the process
*               unless exudyn.special.renderer.useModern is False before renderer.Start(), with the OpenGL renderer
*               as the fallback below OpenGL 4.1
*
* @author       Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use       Implemented by Anthropic Claude Code
* @date         2026-12-14 (generated)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */
#ifndef MODERNBACKEND__H
#define MODERNBACKEND__H

#include "Graphics/GlfwClient.h"

#if defined(USE_GLFW_GRAPHICS) && defined(EXUDYN_MODERN_RENDERER)

#include "Graphics/ModernGL.h"
#include "sokol_gfx.h"
#include <unordered_map>
#include <cstring>

//! the modern renderer behind the RenderBackend interface, see the file header. One for all views, as the
//! LegacyGLBackend; all sg_* calls in the render thread with the context of the main window current
class ModernBackend : public RenderBackend
{
public:
	RendererService& service;
	ViewWindowList& renderViews;
	const VisualizationSettings*& visSettings;
	VisualizationSystemContainerBase*& basicVisualizationSystemContainer;
	ResizableArray<GraphicsData*>*& graphicsDataList;

	//! the uniform block of the vertex shaders (std140): the projection, the model view and the size of the viewport
	struct VertexUniforms
	{
		float projection[16];
		float modelView[16];
		float viewportInfo[4];	//!< width, height, 0, 0
	};
	//! the uniform block of the fragment shaders (std140): the four lights in eye coordinates, the material, the
	//! flags, the clipping plane and the colors of the contour color bar
	struct FragmentUniforms
	{
		float lightPosition[MAX_LIGHTS_GLFW][4];	//!< in eye coordinates; w = 0: directional
		float lightParams[MAX_LIGHTS_GLFW][4];		//!< diffuse, specular, enabled, 0
		float lightAttenuation[MAX_LIGHTS_GLFW][4];	//!< constant, linear, quadratic, 0
		float ambient[4];							//!< lightModelAmbient
		float materialSpecular[4];					//!< rgb, shininess
		float flags[4];								//!< lighting on, two-sided, local viewer, texture mode (0 none, 1 modulate, 2 replace; +4 mask)
		float colorOverride[4];						//!< rgba; a < 0: the colors of the vertices
		float options[4];							//!< x: the alpha of the faces is at most x if x >= 0 (facesTransparent); z: the clipping plane cuts; y, w unused
		float clipPlane[4];							//!< normal and distance of the clipping plane: what lies beyond is cut
		float contourColors[7][4];					//!< the colors 0-4 of the color bar, below the range, above the range
		float lightMatrix[MAX_LIGHTS_GLFW][16];		//!< world to the texture coordinates and depth of the shadow map of the light
		float shadowParams[MAX_LIGHTS_GLFW][4];		//!< strength of the shadow, 1 if the light casts one, the size of a texel, the depth bias
	};
	//! one instance of a mesh as the GPU reads it: the rows of the 3x4 transformation and of the normal matrix,
	//! the color and the flags
	struct InstanceData
	{
		float r0[4], r1[4], r2[4];	//!< body to global, rows: [R*S | p]
		float n0[4], n1[4], n2[4];	//!< the normals: R * S^-1, rows
		float color[4];
		float params[4];			//!< x: 1 if color replaces the colors of the vertices; y, z: the itemID in two halves of 16 bits; w: 1 if the itemID is the instance's
	};
	//! the vertices of the primitives; the itemID in two halves of 16 bits (exact in floats)
	struct MeshVertex { float position[3]; float normal[3]; float color[4]; float itemID[2]; };
	struct TexturedVertex { float position[3]; float normal[3]; float color[4]; float uv[2]; float itemID[2]; };
	struct LineVertex { float position[3]; float color[4]; float itemID[2]; };
	//! a corner of a character cell: the anchor in the model, the offset in eye coordinates, the atlas coordinates
	//! (u < 0: the background cell in the color)
	struct TextVertex { float anchor[3]; float offset[3]; float uv[2]; float color[4]; float itemID[2]; };
	struct BackgroundVertex { float position[2]; float color[4]; };
	//! a vertex of the pixel overlay (u < 0: no texture)
	struct OverlayVertex { float position[2]; float uv[2]; float color[4]; };

	//! the GPU buffers of a GraphicsMesh: the faces as MeshVertex, the edges as LineVertex (SG_PRIMITIVETYPE_LINES)
	struct GpuMesh
	{
		sg_buffer buffer{};						//!< the faces (MeshVertex) followed by the edges (LineVertex); invalid if the buffer pool is exhausted
		int faceVertices = 0;
		int edgeOffset = 0;						//!< the byte offset of the edges in the buffer
		int edgeVertices = 0;
		std::weak_ptr<const GraphicsMesh> mesh;	//!< expired: the mesh died, the buffers are released at the next frame
	};
	//! a texture of the TextureStore on the GPU
	struct GpuTexture
	{
		sg_image image{};
		sg_view view{};
		sg_sampler sampler{};
		uint64_t version = 0;
		bool valid = false;
		bool replace = false;
		bool mask = false;
	};
	//! a buffer written per frame (sokol: write_transient) and the bytes written in the frame of the view
	struct StreamBuffer
	{
		sg_buffer buffer{};
		size_t capacity = 0;
		size_t written = 0;
		//! a buffer that holds bytes, created anew if the one of before is smaller; outside a pass
		void Reserve(size_t bytes, const char* label);
		//! write data at the end; the byte offset of it
		int Write(const void* data, size_t bytes);
		void Release();
	};
	//! a range of a stream buffer to draw with one texture
	struct TexturedRange { Index textureID; int firstVertex; int vertices; };
	//! the pipelines of the scene: the frame on the swapchain, or the ID pass on the offscreen target; textLine draws
	//! the line glyphs of general.useBitmapText = False with the text shader
	struct PipelineSet { sg_pipeline mesh{}, textured{}, line{}, text{}, textLine{}; };
	//! the offscreen target of the ID pass: the itemID and the depth of the nearest primitive per pixel (RGBA32UI)
	struct IdTarget { sg_image color{}, depth{}; sg_view colorView{}, depthView{}; int width = 0, height = 0; };
	//! a run of the pixel overlay drawn with one pipeline, texture and line width
	struct OverlayBatch { bool lines; sg_view view; sg_sampler sampler; float width; int first; int count; };
	//! the shadow map of a light: a depth image drawn from the light, sampled with the comparison sampler
	struct ShadowMap { sg_image image{}; sg_view attachmentView{}, textureView{}; int size = 0; };
	//! the offscreen target of an image: the color (multisampled as the window), its resolve and the depth
	struct ImageTarget { sg_image color{}, resolve{}, depth{}; sg_view colorView{}, resolveView{}, depthView{}; int width = 0, height = 0; bool active = false; };

	ModernBackend(RendererService& serviceInit);
	~ModernBackend();
	//! sg_setup in the context of the main window, the shaders, the pipelines, the sphere meshes, the font atlas
	void Initialize(Index viewID) override;
	//! the scene of a view and its static overlay in a sokol pass
	void RenderView(Index viewID, int width, int height) override;
	//! the resources and sg_shutdown; the context must be current
	void Shutdown() override;
	//! the pixel overlay (scopes, controls, icon bar) over the frame, in a pass that keeps the frame
	void DrawOverlay(int width, int height, const OverlayGraphics& overlay, bool smoothLines) override;
	//! the item under the mouse: the scene drawn into the ID target, the pixels around the mouse read back; the
	//! nearest to the mouse of the types interactive.advanced.selectionLeftMouseItemTypes, its depth in zDepth
	void SelectItem(Index viewID, Index mouseX, Index mouseY, Index& itemID, float& zDepth) override;
	//! the frame of a view drawn into an offscreen target of width x height; the pixel overlays drawn after it by
	//! DrawOverlay go into the target until EndImage
	bool BeginImage(Index viewID, int width, int height) override;
	//! the pixels of the target of BeginImage: RGB, the rows from the bottom as glReadPixels gives them
	bool EndImage(ResizableArray<uint8_t>& rgb) override;

	Index NumberOfGpuMeshes() const { return (Index)gpuMeshes.size(); }

private:
	bool initialized = false;
	bool bufferPoolWarned = false;						//!< the warning of an exhausted buffer pool, once per renderer
	static constexpr int maxGpuBuffers = 16384;			//!< the buffer pool of sokol: one buffer per mesh, the streams and the sphere meshes
	int sampleCount = 1;				//!< of the default framebuffer, from GL_SAMPLES
	sg_shader meshShader{}, texturedShader{}, lineShader{}, textShader{}, backgroundShader{}, overlayShader{};
	sg_shader meshIdShader{}, lineIdShader{}, textIdShader{}, meshShadowShader{};
	PipelineSet framePipelines, idPipelines, shadowPipelines;	//!< shadowPipelines: mesh and textured only, depth-only
	ShadowMap shadowMaps[MAX_LIGHTS_GLFW];
	sg_sampler shadowSampler{};							//!< the comparison sampler of the shadow maps
	ImageTarget imageTarget;
	sg_pipeline backgroundPipeline{}, overlayPipeline{}, overlayLinePipeline{};
	StreamBuffer instanceStream, triangleStream, texturedStream, lineStream, textStream, backgroundStream, overlayStream;
	std::unordered_map<Index, GpuMesh> gpuMeshes;	//!< by meshID
	static constexpr Index maxSphereResolutions = 8;	//!< as the display lists of the legacy renderer: 2^i tiles
	sg_buffer sphereMeshes[maxSphereResolutions] = {};
	int sphereVertices[maxSphereResolutions] = {};
	std::vector<GpuTexture> textures;					//!< by the number of the TextureStore
	sg_buffer identityInstance{};						//!< one instance with the identity, for the primitives of the frame
	//the atlas of the bitmap font of the legacy backend: the characters in a grid of fontColumns columns
	sg_image fontImage{};
	sg_view fontView{};
	sg_sampler fontSampler{};
	static constexpr int fontColumns = 16;
	int fontCellWidth = 0, fontCellHeight = 0, fontAtlasWidth = 0, fontAtlasHeight = 0;
	IdTarget idTarget;
	//scratch of the frame, kept to save the allocation
	std::vector<InstanceData> instanceScratch;
	//! the instances of one mesh, in the order of the items
	struct InstanceGroup { const GLInstance* first = nullptr; std::vector<InstanceData> instances; };
	std::vector<InstanceGroup> instanceGroups;
	std::unordered_map<Index, size_t> groupOfMesh;
	std::vector<MeshVertex> triangleScratch;
	std::vector<unsigned char> meshBytes;				//!< the faces and edges of a mesh, concatenated for its buffer
	std::vector<TexturedVertex> texturedScratch;
	std::vector<LineVertex> lineScratch;
	std::vector<TextVertex> textScratch;
	std::vector<TextVertex> textLineScratch;			//!< the line glyphs of general.useBitmapText = False
	std::vector<OverlayVertex> overlayScratch;
	std::vector<OverlayBatch> overlayBatches;
	std::vector<TexturedRange> texturedRanges;
	ResizableArray<GLLine> traceLines;
	GraphicsData graphicsDataStatic;					//!< the static overlay of the view being drawn
	VertexUniforms vertexUniforms{};
	FragmentUniforms fragmentUniforms{};
	//the frame being drawn
	const PipelineSet* pipelines = nullptr;				//!< framePipelines, idPipelines in the ID pass or shadowPipelines in a shadow pass
	bool idPass = false;
	bool shadowPass = false;							//!< the depth of the faces from a light: no lines, edges or texts
	std::vector<float> depthScratch;					//!< the depths of the triangles of the frame for the depth sorting
	std::vector<Index> orderScratch;
	bool highlight = false;								//!< an item is highlighted: its color and the color of the others, for faces and for lines and texts
	Index highlightID = 0;
	Float4 highlightColor, otherColor, highlightColor2, otherColor2;
	bool fillEdges = false;								//!< FillInstance fills for the edges (the colors of lines)

	void MakeShaders();
	//! the pipelines of a pass: 0 the frame, 1 the ID pass, 2 the shadow pass (depth only, mesh and textured)
	void MakePipelines(PipelineSet& set, int mode);
	void MakeSphereMeshes();
	void MakeFontAtlas();
	//! the ID target in the size of the view, made anew if the size changed
	void EnsureIdTarget(int width, int height);
	void ReleaseIdTarget();
	//! the shadow map of a light with size pixels in each direction, made anew if the size changed
	void EnsureShadowMap(Index lightID, int size);
	void ReleaseShadowMaps();
	//! the offscreen target of an image, made anew if the size changed
	void EnsureImageTarget(int width, int height);
	void ReleaseImageTarget();
	//! the pass of the frame or of an overlay: on the swapchain of the window, or on the image target while it is active
	sg_pass FramePass(int width, int height, bool clear);
	//! the shadow maps of the lights with a shadow drawn from the lights, their matrices and parameters into the
	//! fragment uniforms; outside a pass, before the pass of the frame
	void RenderShadowMaps(Index viewID, const float* modelView);
	//! the frame of a view - the background, the scene and the static overlay - into the pass of FramePass
	void RenderFrame(Index viewID, int width, int height);
	//! the views of the shadow maps and their sampler into the bindings of a draw of the frame
	void BindShadowMaps(sg_bindings& bindings) const;
	//! the buffers of the mesh of an instance, made at the first use
	const GpuMesh& GpuMeshOf(const GLInstance& instance);
	void PurgeGpuMeshes();
	//! the textures of the TextureStore that changed since the last frame
	void UpdateTextures();
	void ReleaseTextures();

	//! the projection as the legacy renderer sets it (LegacyGLBackend::SetProjection), column-major
	void ComputeProjection(Index viewID, float ratio, float zoom, float* projection);
	//! the model view as the legacy renderer sets it (SetModelRotationTranslation), column-major
	void ComputeModelView(Index viewID, float* modelView);
	//! the lights and the material into the fragment uniforms
	void SetLights(Index viewID, const float* modelView);
	//! the highlight of the frame from the settings and the selection, as the legacy renderer takes it
	void SetHighlight();
	//! the clipping plane of the view into the fragment uniforms
	void SetClipping(Index viewID);
	void ApplyUniforms();
	//! the itemID into two halves of 16 bits
	static void SetItemID(float* target, Index itemID);
	//! the instance data of a GLInstance, with the highlight
	void FillInstance(const GLInstance& instance, InstanceData& data) const;
	//! the instances of data grouped by mesh into instanceGroups, in the order of the first instance of each mesh
	void GroupInstances(const GraphicsData& data);
	//! the instance data of a sphere: scaled by the radius, moved, colored, with the highlight
	void FillSphereInstance(const GLSphere& sphere, InstanceData& data) const;
	//! the color of a primitive of an item in the frame: the highlight or its own
	Float4 FaceColor(Index itemID, const Float4& own) const { return highlight ? (itemID == highlightID ? highlightColor : otherColor) : own; }
	Float4 LineColor(Index itemID, const Float4& own) const { return highlight ? (itemID == highlightID ? highlightColor2 : otherColor2) : own; }
	//! the mesh vertices of triangles that pass the filter of showFaces and showMeshFaces
	template<class TTriangle>
	void AppendTriangles(const ResizableArray<TTriangle>& triangles, bool showFaces, bool showMeshFaces);
	//! the edges of triangles that pass the filter of showFaceEdges and showMeshEdges, without the hidden ones
	template<class TTriangle>
	void AppendEdges(const ResizableArray<TTriangle>& triangles, bool faceEdges, bool meshEdges, const Float4& edgeColor);
	void AppendLines(const ResizableArray<GLLine>& lines, float offsetZ = 0.f);
	//! the normals of triangles as lines (openGL.drawFaceNormals from the center of a face, openGL.drawVertexNormals
	//! at its points), in the colors of the legacy renderer
	void AppendNormals(const ResizableArray<GLTriangle>& triangles);
	//! the character cells of a text as the bitmap font lays them out: for every character the cell in font pixels
	//! times scale and the atlas coordinates of its glyph, emit(x0, y0, x1, y1, u0, v0, u1, v1)
	template<class TEmit>
	void LayoutText(const char* text, float scale, TEmit&& emit);
	//! a text of the scene or of the static overlay at anchor, facing the viewer in the size of fontSize pixels at
	//! the zoom of a view of windowHeight pixels, moved by offsetX and offsetY characters and offsetZ towards the
	//! viewer, as LegacyGLBackend::DrawString lays it out: the cells of the bitmap font (not transparent: the cells in
	//! the color, the glyphs black) or, with general.useBitmapText = False, the line glyphs of OpenGLText
	void AppendText(const char* text, const Float3& anchor, float fontSize, float zoom, float windowHeight,
		float offsetX, float offsetY, float offsetZ, Float4 color, bool transparent, Index itemID);
	//! draw the scratch arrays: the instances of a mesh, the triangles, lines and texts of the frame
	void DrawInstances(const GpuMesh& mesh, bool edges, const std::vector<InstanceData>& instances);
	void DrawTriangleScratch();
	void DrawTexturedScratch();
	void DrawLineScratch(const Float4* colorOverride);
	//! the cells of the bitmap texts, then the line glyphs with openGL.advanced.textLineWidth
	void DrawTextScratch();
	void DrawBackground();
	//! the width of the lines drawn from now on, in pixels (the line width of the context; M8 draws lines as quads)
	void SetLineWidth(float width);
	//! the triangles of the frame sorted back to front by their depth in the eye frame (openGL.advanced.depthSorting)
	void SortTriangleScratch();
	//! the scene of one system; in a shadow pass its faces only
	void DrawSystem(Index viewID, GraphicsData* data);
	//! the texts of one system, after its faces and lines
	void DrawSystemTexts(Index viewID, GraphicsData* data);
	//! the systems of the view with the sensor traces, in the pass begun by the caller
	void DrawScene(Index viewID);
	//! the static overlay (OverlayBuilder::GetGraphicsDataStatic) in the orthographic frame: the texts, the lines, the
	//! shaded and unshaded triangles with the light of the legacy renderer
	void DrawStaticOverlay(Index viewID, int width, int height, float ratio, float zoom);
	//! the legacy state of the context before a pass
	void PrepareContextState(bool smoothLines);
};

#endif //USE_GLFW_GRAPHICS && EXUDYN_MODERN_RENDERER
#endif //MODERNBACKEND__H
