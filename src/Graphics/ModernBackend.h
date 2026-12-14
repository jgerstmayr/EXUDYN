/** ***********************************************************************************************
* @brief        The modern renderer (RG28, in construction): ModernBackend draws the scene of a view with sokol_gfx
*               in the context the views share - the bodies as instances of their meshes, the per-frame primitives
*               from stream buffers, four lights per pixel, the gradient background, the camera of the RenderState -
*               and leaves the static overlay, the texts and the pixel overlays to the legacy drawing after its pass
*               (the hand-over of ModernGL). Compiled only with EXUDYN_MODERN_RENDERER; chosen for the process by
*               exudyn.special.renderer.useModern before renderer.Start()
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
	//! flags and the colors of the contour color bar
	struct FragmentUniforms
	{
		float lightPosition[MAX_LIGHTS_GLFW][4];	//!< in eye coordinates; w = 0: directional
		float lightParams[MAX_LIGHTS_GLFW][4];		//!< diffuse, specular, enabled, 0
		float lightAttenuation[MAX_LIGHTS_GLFW][4];	//!< constant, linear, quadratic, 0
		float ambient[4];							//!< lightModelAmbient
		float materialSpecular[4];					//!< rgb, shininess
		float flags[4];								//!< lighting on, two-sided, local viewer, texture mode (0 none, 1 modulate, 2 replace; +4 mask)
		float colorOverride[4];						//!< rgba; a < 0: the colors of the vertices
		float options[4];							//!< x: the alpha of the faces is at most x if x >= 0 (facesTransparent); y, z, w unused
		float contourColors[7][4];					//!< the colors 0-4 of the color bar, below the range, above the range
	};
	//! one instance of a mesh as the GPU reads it: the rows of the 3x4 transformation and of the normal matrix,
	//! the color and the flags
	struct InstanceData
	{
		float r0[4], r1[4], r2[4];	//!< body to global, rows: [R*S | p]
		float n0[4], n1[4], n2[4];	//!< the normals: R * S^-1, rows
		float color[4];
		float params[4];			//!< x: 1 if color replaces the colors of the vertices
	};
	struct MeshVertex { float position[3]; float normal[3]; float color[4]; };
	struct TexturedVertex { float position[3]; float normal[3]; float color[4]; float uv[2]; };
	struct LineVertex { float position[3]; float color[4]; };
	struct BackgroundVertex { float position[2]; float color[4]; };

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

	ModernBackend(RendererService& serviceInit);
	~ModernBackend();
	//! sg_setup in the context of the main window, the shaders, the pipelines, the sphere meshes
	void Initialize(Index viewID) override;
	//! the scene of a view in a sokol pass, then the static overlay by the legacy drawing
	void RenderView(Index viewID, int width, int height) override;
	//! the resources and sg_shutdown; the context must be current
	void Shutdown() override;

	Index NumberOfGpuMeshes() const { return (Index)gpuMeshes.size(); }

private:
	bool initialized = false;
	bool bufferPoolWarned = false;						//!< the warning of an exhausted buffer pool, once per renderer
	static constexpr int maxGpuBuffers = 16384;			//!< the buffer pool of sokol: one buffer per mesh, the streams and the sphere meshes
	int sampleCount = 1;				//!< of the default framebuffer, from GL_SAMPLES
	sg_shader meshShader{}, texturedShader{}, lineShader{}, backgroundShader{};
	sg_pipeline meshPipeline{}, texturedPipeline{}, linePipeline{}, backgroundPipeline{};
	StreamBuffer instanceStream, triangleStream, texturedStream, lineStream, backgroundStream;
	std::unordered_map<Index, GpuMesh> gpuMeshes;	//!< by meshID
	static constexpr Index maxSphereResolutions = 8;	//!< as the display lists of the legacy renderer: 2^i tiles
	sg_buffer sphereMeshes[maxSphereResolutions] = {};
	int sphereVertices[maxSphereResolutions] = {};
	std::vector<GpuTexture> textures;					//!< by the number of the TextureStore
	sg_buffer identityInstance{};						//!< one instance with the identity, for the primitives of the frame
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
	std::vector<TexturedRange> texturedRanges;
	ResizableArray<GLLine> traceLines;
	VertexUniforms vertexUniforms{};
	FragmentUniforms fragmentUniforms{};

	void MakeShaders();
	void MakePipelines();
	void MakeSphereMeshes();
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
	void ApplyUniforms();
	//! the instance data of a GLInstance
	static void FillInstance(const GLInstance& instance, InstanceData& data);
	//! the instances of data grouped by mesh into instanceGroups, in the order of the first instance of each mesh
	void GroupInstances(const GraphicsData& data);
	//! the instance data of a sphere: scaled by the radius, moved, colored
	static void FillSphereInstance(const GLSphere& sphere, InstanceData& data);
	//! the mesh vertices of triangles that pass the filter of showFaces and showMeshFaces
	template<class TTriangle>
	void AppendTriangles(const ResizableArray<TTriangle>& triangles, bool showFaces, bool showMeshFaces);
	//! the edges of triangles that pass the filter of showFaceEdges and showMeshEdges, without the hidden ones
	template<class TTriangle>
	void AppendEdges(const ResizableArray<TTriangle>& triangles, bool faceEdges, bool meshEdges);
	void AppendLines(const ResizableArray<GLLine>& lines);
	//! draw the scratch arrays: the instances of a mesh, the triangles and lines of the frame
	void DrawInstances(const GpuMesh& mesh, bool edges, const std::vector<InstanceData>& instances);
	void DrawTriangleScratch();
	void DrawTexturedScratch();
	void DrawLineScratch(const Float4* colorOverride);
	void DrawBackground();
	//! the scene of one system
	void DrawSystem(Index viewID, GraphicsData* data);
};

#endif //USE_GLFW_GRAPHICS && EXUDYN_MODERN_RENDERER
#endif //MODERNBACKEND__H
