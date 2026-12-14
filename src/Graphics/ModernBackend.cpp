/** ***********************************************************************************************
* @brief        The modern renderer: the frame of a view with sokol_gfx, see ModernBackend.h. Compiled only with
*               EXUDYN_MODERN_RENDERER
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

#include "Graphics/ModernBackend.h"

#if defined(USE_GLFW_GRAPHICS) && defined(EXUDYN_MODERN_RENDERER)

#include "Graphics/VisualizationSystemContainer.h"
#include "Graphics/VisualizationPrimitives.h"
#include "Graphics/TextureStore.h"
#include "Graphics/OverlayBuilder.h"

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//the shaders: GLSL 410, hand-written for the GL backend (design note, decision 5); the uniform blocks are reflected
//by hand in MakeShaders and must agree with VertexUniforms and FragmentUniforms
namespace
{
	//! the vertex uniforms, the same in every vertex shader
	const char* vertexUniformsGLSL =
		"uniform mat4 projection;\n"
		"uniform mat4 modelView;\n"
		"uniform vec4 viewportInfo;\n";

	//! the fragment uniforms and the functions of every fragment shader: the contour colors decoded as the legacy
	//! renderer decodes them (EXUvis::DecodeContourColor), the lighting as the fixed function pipeline lights with
	//! GL_COLOR_MATERIAL = GL_AMBIENT_AND_DIFFUSE, per pixel
	const char* fragmentCommonGLSL =
		"uniform vec4 lightPosition[4];\n"
		"uniform vec4 lightParams[4];\n"
		"uniform vec4 lightAttenuation[4];\n"
		"uniform vec4 ambient;\n"
		"uniform vec4 materialSpecular;\n"
		"uniform vec4 flags;\n"
		"uniform vec4 colorOverride;\n"
		"uniform vec4 options;\n"
		"uniform vec4 contourColors[7];\n"
		"vec4 Decode(vec4 c) {\n"
		"  if (c.a > -3.0) { return c; }\n"
		"  float s = c.r; float alpha = -3.0 - c.a;\n"
		"  if (s < 0.0 && s >= -1e-5) { s = 0.0; } else if (s > 1.0 && s <= 1.0 + 1e-5) { s = 1.0; }\n"
		"  if (s < 0.0) { return vec4(contourColors[5].rgb, alpha); }\n"
		"  if (s > 1.0) { return vec4(contourColors[6].rgb, alpha); }\n"
		"  float t = s * 4.0; int i = int(min(floor(t), 3.0)); float f = t - float(i);\n"
		"  return vec4(mix(contourColors[i].rgb, contourColors[i + 1].rgb, f), alpha);\n"
		"}\n"
		"vec4 DecodeColor(vec4 c) {\n"
		"  if (colorOverride.a >= 0.0) { return colorOverride; }\n"
		"  vec4 d = Decode(c);\n"
		"  if (options.x >= 0.0) { d.a = min(d.a, options.x); }\n"
		"  return d;\n"
		"}\n"
		"vec4 Lighting(vec4 color, vec3 positionEye, vec3 normalEye) {\n"
		"  if (flags.x == 0.0) { return color; }\n"
		"  vec3 n = normalize(normalEye);\n"
		"  if (flags.y != 0.0 && !gl_FrontFacing) { n = -n; }\n"
		"  vec3 v = flags.z != 0.0 ? normalize(-positionEye) : vec3(0.0, 0.0, 1.0);\n"
		"  vec3 result = ambient.rgb * color.rgb;\n"
		"  for (int i = 0; i < 4; i++) {\n"
		"    if (lightParams[i].z == 0.0) { continue; }\n"
		"    vec3 l; float attenuation = 1.0;\n"
		"    if (lightPosition[i].w == 0.0) { l = normalize(lightPosition[i].xyz); }\n"
		"    else {\n"
		"      vec3 d = lightPosition[i].xyz / lightPosition[i].w - positionEye; float dist = length(d); l = d / max(dist, 1e-12);\n"
		"      attenuation = 1.0 / (lightAttenuation[i].x + lightAttenuation[i].y * dist + lightAttenuation[i].z * dist * dist);\n"
		"    }\n"
		"    float nl = dot(n, l);\n"
		"    if (nl <= 0.0) { continue; }\n"
		"    vec3 h = normalize(l + v);\n"
		"    float nh = max(dot(n, h), 0.0);\n"
		"    float specular = materialSpecular.w > 0.0 ? pow(nh, materialSpecular.w) : 1.0;\n"
		"    result += attenuation * (lightParams[i].x * nl * color.rgb + lightParams[i].y * specular * materialSpecular.rgb);\n"
		"  }\n"
		"  return vec4(clamp(result, 0.0, 1.0), color.a);\n"
		"}\n";

	//! the instances: the rows of the transformation and of the normal matrix, the color and the flags
	const char* instanceAttributesGLSL =
		"layout(location=4) in vec4 r0;\n"
		"layout(location=5) in vec4 r1;\n"
		"layout(location=6) in vec4 r2;\n"
		"layout(location=7) in vec4 n0;\n"
		"layout(location=8) in vec4 n1;\n"
		"layout(location=9) in vec4 n2;\n"
		"layout(location=10) in vec4 instanceColor;\n"
		"layout(location=11) in vec4 instanceParams;\n";

	const char* meshVertexGLSL =
		"layout(location=0) in vec3 position;\n"
		"layout(location=1) in vec3 normal;\n"
		"layout(location=2) in vec4 color;\n"
		"layout(location=3) in vec2 uv;\n"
		"out vec3 vPosition;\n"
		"out vec3 vNormal;\n"
		"out vec4 vColor;\n"
		"out vec2 vUv;\n"
		"void main() {\n"
		"  vec4 p = vec4(position, 1.0);\n"
		"  vec3 world = vec3(dot(r0, p), dot(r1, p), dot(r2, p));\n"
		"  vec3 n = vec3(dot(n0.xyz, normal), dot(n1.xyz, normal), dot(n2.xyz, normal));\n"
		"  vec4 eye = modelView * vec4(world, 1.0);\n"
		"  vPosition = eye.xyz;\n"
		"  vNormal = mat3(modelView) * n;\n"
		"  vColor = instanceParams.x != 0.0 ? instanceColor : color;\n"
		"  vUv = uv;\n"
		"  gl_Position = projection * eye;\n"
		"}\n";

	const char* meshFragmentGLSL =
		"in vec3 vPosition;\n"
		"in vec3 vNormal;\n"
		"in vec4 vColor;\n"
		"in vec2 vUv;\n"
		"layout(location=0) out vec4 fragColor;\n"
		"void main() {\n"
		"  fragColor = Lighting(DecodeColor(vColor), vPosition, vNormal);\n"
		"}\n";

	//! the textured triangles: the modes of the legacy renderer, GL_MODULATE or GL_REPLACE, and the alpha test of a mask
	const char* texturedFragmentGLSL =
		"in vec3 vPosition;\n"
		"in vec3 vNormal;\n"
		"in vec4 vColor;\n"
		"in vec2 vUv;\n"
		"uniform sampler2D sceneTexture;\n"
		"layout(location=0) out vec4 fragColor;\n"
		"void main() {\n"
		"  vec4 t = texture(sceneTexture, vUv);\n"
		"  float mode = flags.w;\n"
		"  if (mode >= 4.0) { mode -= 4.0; if (t.a <= 0.5) { discard; } }\n"
		"  vec4 c = DecodeColor(vColor);\n"
		"  if (mode == 2.0) { fragColor = t; }\n"
		"  else { fragColor = Lighting(c, vPosition, vNormal) * t; }\n"
		"}\n";

	const char* lineVertexGLSL = //its instance attributes at the locations 2-9: sokol binds the attributes up to the first unset one
		"layout(location=2) in vec4 r0;\n"
		"layout(location=3) in vec4 r1;\n"
		"layout(location=4) in vec4 r2;\n"
		"layout(location=5) in vec4 n0;\n"
		"layout(location=6) in vec4 n1;\n"
		"layout(location=7) in vec4 n2;\n"
		"layout(location=8) in vec4 instanceColor;\n"
		"layout(location=9) in vec4 instanceParams;\n"
		"layout(location=0) in vec3 position;\n"
		"layout(location=1) in vec4 color;\n"
		"out vec4 vColor;\n"
		"void main() {\n"
		"  vec4 p = vec4(position, 1.0);\n"
		"  vec3 world = vec3(dot(r0, p), dot(r1, p), dot(r2, p));\n"
		"  vColor = instanceParams.x != 0.0 ? instanceColor : color;\n"
		"  gl_Position = projection * (modelView * vec4(world, 1.0));\n"
		"}\n";

	const char* lineFragmentGLSL =
		"in vec4 vColor;\n"
		"layout(location=0) out vec4 fragColor;\n"
		"void main() { fragColor = DecodeColor(vColor); }\n";

	const char* backgroundVertexGLSL =
		"#version 410\n"
		"layout(location=0) in vec2 position;\n"
		"layout(location=1) in vec4 color;\n"
		"out vec4 vColor;\n"
		"void main() { vColor = color; gl_Position = vec4(position, 0.0, 1.0); }\n";

	const char* backgroundFragmentGLSL =
		"#version 410\n"
		"in vec4 vColor;\n"
		"layout(location=0) out vec4 fragColor;\n"
		"void main() { fragColor = vColor; }\n";

	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//matrices as OpenGL holds them: column-major, m[column*4 + row]
	void Identity(float* m) { for (int i = 0; i < 16; i++) { m[i] = (i % 5 == 0) ? 1.f : 0.f; } }
	//! c = a * b
	void Multiply(const float* a, const float* b, float* c)
	{
		float r[16];
		for (int col = 0; col < 4; col++)
		{
			for (int row = 0; row < 4; row++)
			{
				r[col * 4 + row] = a[row] * b[col * 4] + a[4 + row] * b[col * 4 + 1] + a[8 + row] * b[col * 4 + 2] + a[12 + row] * b[col * 4 + 3];
			}
		}
		for (int i = 0; i < 16; i++) { c[i] = r[i]; }
	}
	void Ortho(float left, float right, float bottom, float top, float zNear, float zFar, float* m)
	{
		Identity(m);
		m[0] = 2.f / (right - left);
		m[5] = 2.f / (top - bottom);
		m[10] = -2.f / (zFar - zNear);
		m[12] = -(right + left) / (right - left);
		m[13] = -(top + bottom) / (top - bottom);
		m[14] = -(zFar + zNear) / (zFar - zNear);
	}
	void Frustum(float left, float right, float bottom, float top, float zNear, float zFar, float* m)
	{
		for (int i = 0; i < 16; i++) { m[i] = 0.f; }
		m[0] = 2.f * zNear / (right - left);
		m[5] = 2.f * zNear / (top - bottom);
		m[8] = (right + left) / (right - left);
		m[9] = (top + bottom) / (top - bottom);
		m[10] = -(zFar + zNear) / (zFar - zNear);
		m[11] = -1.f;
		m[14] = -2.f * zFar * zNear / (zFar - zNear);
	}
	void Translation(float x, float y, float z, float* m) { Identity(m); m[12] = x; m[13] = y; m[14] = z; }
	//! m * (x, y, z, w)
	void Transform(const float* m, const float* v, float* out)
	{
		for (int row = 0; row < 4; row++) { out[row] = m[row] * v[0] + m[4 + row] * v[1] + m[8 + row] * v[2] + m[12 + row] * v[3]; }
	}

	void SetFloat4(float* target, const Float4& color) { for (Index i = 0; i < 4; i++) { target[i] = color[i]; } }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//the stream buffers
void ModernBackend::StreamBuffer::Reserve(size_t bytes, const char* label)
{
	if (bytes <= capacity) { return; }
	Release();
	capacity = EXUstd::Maximum(bytes, (size_t)65536);
	sg_buffer_desc desc{};
	desc.size = capacity;
	desc.usage.vertex_buffer = true;
	desc.usage.write_transient = true;
	desc.label = label;
	buffer = sg_make_buffer(&desc);
}

int ModernBackend::StreamBuffer::Write(const void* data, size_t bytes)
{
	CHECKandTHROW(written + bytes <= capacity, "ModernBackend::StreamBuffer::Write: the buffer is too small");
	sg_write_buffer_desc desc{};
	desc.src.data.ptr = data;
	desc.src.data.size = bytes;
	desc.dst.buffer = buffer;
	desc.dst.offset = written;
	sg_write_buffer_transient(&desc);
	int offset = (int)written;
	written += bytes;
	return offset;
}

void ModernBackend::StreamBuffer::Release()
{
	if (buffer.id != 0) { sg_destroy_buffer(buffer); }
	buffer = sg_buffer{};
	capacity = 0;
	written = 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
ModernBackend::ModernBackend(RendererService& serviceInit) : service(serviceInit), renderViews(serviceInit.renderViews),
	visSettings(serviceInit.visSettings), basicVisualizationSystemContainer(serviceInit.basicVisualizationSystemContainer),
	graphicsDataList(serviceInit.graphicsDataList)
{
}

ModernBackend::~ModernBackend()
{
}

void ModernBackend::Initialize(Index)
{
	ModernGL::ContextInfo info = ModernGL::Info();
	sampleCount = info.samples > 1 ? info.samples : 1;
	ModernGL::ResetSokolLog();
	sg_desc desc{};
	desc.environment.defaults.color_format = SG_PIXELFORMAT_RGBA8;
	desc.environment.defaults.depth_format = SG_PIXELFORMAT_DEPTH_STENCIL;
	desc.environment.defaults.sample_count = sampleCount;
	desc.logger.func = ModernGL::SokolLog;
	desc.buffer_pool_size = maxGpuBuffers; //one buffer per mesh; the pools of sokol do not grow
	desc.image_pool_size = 1024;
	desc.view_pool_size = 1024;
	desc.sampler_pool_size = 256;
	sg_setup(&desc);
	if (!sg_isvalid()) { SysError("ModernBackend::Initialize: sg_setup failed; " + ModernGL::SokolLogSummary()); }
	MakeShaders();
	MakePipelines();
	MakeSphereMeshes();
	InstanceData identity{};
	identity.r0[0] = identity.r1[1] = identity.r2[2] = 1.f;
	identity.n0[0] = identity.n1[1] = identity.n2[2] = 1.f;
	identity.color[0] = identity.color[1] = identity.color[2] = identity.color[3] = 1.f;
	sg_buffer_desc bufferDesc{};
	bufferDesc.data = SG_RANGE(identity);
	bufferDesc.label = "identity-instance";
	identityInstance = sg_make_buffer(&bufferDesc);
	initialized = true;
	if (service.Verbose()) { service.PrintDelayed("ModernBackend::Initialize: sokol_gfx set up, samples " + EXUstd::ToString(sampleCount)); }
}

void ModernBackend::Shutdown()
{
	if (!initialized) { return; }
	for (auto& entry : gpuMeshes) { sg_destroy_buffer(entry.second.buffer); }
	gpuMeshes.clear();
	for (Index i = 0; i < maxSphereResolutions; i++) { sg_destroy_buffer(sphereMeshes[i]); sphereMeshes[i] = sg_buffer{}; }
	ReleaseTextures();
	instanceStream.Release(); triangleStream.Release(); texturedStream.Release(); lineStream.Release(); backgroundStream.Release();
	sg_destroy_buffer(identityInstance);
	sg_destroy_pipeline(meshPipeline); sg_destroy_pipeline(texturedPipeline); sg_destroy_pipeline(linePipeline); sg_destroy_pipeline(backgroundPipeline);
	sg_destroy_shader(meshShader); sg_destroy_shader(texturedShader); sg_destroy_shader(lineShader); sg_destroy_shader(backgroundShader);
	sg_shutdown();
	initialized = false;
	ModernGL::LogCounters counters = ModernGL::SokolLogCounters();
	if (service.Verbose() || counters.errors || counters.panics) { service.PrintDelayed("ModernBackend::Shutdown: " + ModernGL::SokolLogSummary()); }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void ModernBackend::MakeShaders()
{
	STDstring meshVertex = STDstring("#version 410\n") + vertexUniformsGLSL + instanceAttributesGLSL + meshVertexGLSL;
	STDstring meshFragment = STDstring("#version 410\n") + fragmentCommonGLSL + meshFragmentGLSL;
	STDstring texturedFragment = STDstring("#version 410\n") + fragmentCommonGLSL + texturedFragmentGLSL;
	STDstring lineVertex = STDstring("#version 410\n") + vertexUniformsGLSL + lineVertexGLSL;
	STDstring lineFragment = STDstring("#version 410\n") + fragmentCommonGLSL + lineFragmentGLSL;

	auto SceneShaderDesc = [](const STDstring& vertex, const STDstring& fragment, int attributes, const char* label)
	{
		sg_shader_desc desc{};
		desc.vertex_func.source = vertex.c_str();
		desc.fragment_func.source = fragment.c_str();
		for (int i = 0; i < attributes; i++) { desc.attrs[i].base_type = SG_SHADERATTRBASETYPE_FLOAT; }
		desc.uniform_blocks[0].stage = SG_SHADERSTAGE_VERTEX;
		desc.uniform_blocks[0].size = sizeof(VertexUniforms);
		desc.uniform_blocks[0].layout = SG_UNIFORMLAYOUT_STD140;
		desc.uniform_blocks[0].glsl_uniforms[0] = { SG_UNIFORMTYPE_MAT4, 0, "projection" };
		desc.uniform_blocks[0].glsl_uniforms[1] = { SG_UNIFORMTYPE_MAT4, 0, "modelView" };
		desc.uniform_blocks[0].glsl_uniforms[2] = { SG_UNIFORMTYPE_FLOAT4, 0, "viewportInfo" };
		desc.uniform_blocks[1].stage = SG_SHADERSTAGE_FRAGMENT;
		desc.uniform_blocks[1].size = sizeof(FragmentUniforms);
		desc.uniform_blocks[1].layout = SG_UNIFORMLAYOUT_STD140;
		desc.uniform_blocks[1].glsl_uniforms[0] = { SG_UNIFORMTYPE_FLOAT4, MAX_LIGHTS_GLFW, "lightPosition" };
		desc.uniform_blocks[1].glsl_uniforms[1] = { SG_UNIFORMTYPE_FLOAT4, MAX_LIGHTS_GLFW, "lightParams" };
		desc.uniform_blocks[1].glsl_uniforms[2] = { SG_UNIFORMTYPE_FLOAT4, MAX_LIGHTS_GLFW, "lightAttenuation" };
		desc.uniform_blocks[1].glsl_uniforms[3] = { SG_UNIFORMTYPE_FLOAT4, 0, "ambient" };
		desc.uniform_blocks[1].glsl_uniforms[4] = { SG_UNIFORMTYPE_FLOAT4, 0, "materialSpecular" };
		desc.uniform_blocks[1].glsl_uniforms[5] = { SG_UNIFORMTYPE_FLOAT4, 0, "flags" };
		desc.uniform_blocks[1].glsl_uniforms[6] = { SG_UNIFORMTYPE_FLOAT4, 0, "colorOverride" };
		desc.uniform_blocks[1].glsl_uniforms[7] = { SG_UNIFORMTYPE_FLOAT4, 0, "options" };
		desc.uniform_blocks[1].glsl_uniforms[8] = { SG_UNIFORMTYPE_FLOAT4, 7, "contourColors" };
		desc.label = label;
		return desc;
	};
	{
		sg_shader_desc desc = SceneShaderDesc(meshVertex, meshFragment, 12, "mesh-shader");
		meshShader = sg_make_shader(&desc);
	}
	{
		sg_shader_desc desc = SceneShaderDesc(meshVertex, texturedFragment, 12, "textured-shader");
		desc.views[0].texture.stage = SG_SHADERSTAGE_FRAGMENT;
		desc.views[0].texture.image_type = SG_IMAGETYPE_2D;
		desc.views[0].texture.sample_type = SG_IMAGESAMPLETYPE_FLOAT;
		desc.samplers[0].stage = SG_SHADERSTAGE_FRAGMENT;
		desc.samplers[0].sampler_type = SG_SAMPLERTYPE_FILTERING;
		desc.texture_sampler_pairs[0].stage = SG_SHADERSTAGE_FRAGMENT;
		desc.texture_sampler_pairs[0].view_slot = 0;
		desc.texture_sampler_pairs[0].sampler_slot = 0;
		desc.texture_sampler_pairs[0].glsl_name = "sceneTexture";
		texturedShader = sg_make_shader(&desc);
	}
	{
		sg_shader_desc desc = SceneShaderDesc(lineVertex, lineFragment, 10, "line-shader");
		lineShader = sg_make_shader(&desc);
	}
	{
		sg_shader_desc desc{};
		desc.vertex_func.source = backgroundVertexGLSL;
		desc.fragment_func.source = backgroundFragmentGLSL;
		desc.attrs[0].base_type = SG_SHADERATTRBASETYPE_FLOAT;
		desc.attrs[1].base_type = SG_SHADERATTRBASETYPE_FLOAT;
		desc.label = "background-shader";
		backgroundShader = sg_make_shader(&desc);
	}
}

void ModernBackend::MakePipelines()
{
	auto Common = [this](sg_shader shader, const char* label)
	{
		sg_pipeline_desc desc{};
		desc.shader = shader;
		desc.depth.compare = SG_COMPAREFUNC_LESS_EQUAL;
		desc.depth.write_enabled = true;
		desc.depth.pixel_format = SG_PIXELFORMAT_DEPTH_STENCIL;
		desc.color_count = 1;
		desc.colors[0].pixel_format = SG_PIXELFORMAT_RGBA8;
		desc.colors[0].blend.enabled = true;
		desc.colors[0].blend.src_factor_rgb = SG_BLENDFACTOR_SRC_ALPHA;
		desc.colors[0].blend.dst_factor_rgb = SG_BLENDFACTOR_ONE_MINUS_SRC_ALPHA;
		desc.colors[0].blend.src_factor_alpha = SG_BLENDFACTOR_ONE;
		desc.colors[0].blend.dst_factor_alpha = SG_BLENDFACTOR_ONE_MINUS_SRC_ALPHA;
		desc.sample_count = sampleCount;
		desc.cull_mode = SG_CULLMODE_NONE;
		desc.face_winding = SG_FACEWINDING_CCW;
		desc.label = label;
		//the instance attributes, buffer 1
		desc.layout.buffers[1].stride = sizeof(InstanceData);
		desc.layout.buffers[1].step_func = SG_VERTEXSTEP_PER_INSTANCE;
		for (int i = 0; i < 8; i++) { desc.layout.attrs[4 + i] = { 1, i * 16, SG_VERTEXFORMAT_FLOAT4 }; }
		return desc;
	};
	{
		sg_pipeline_desc desc = Common(meshShader, "mesh-pipeline");
		desc.layout.buffers[0].stride = sizeof(MeshVertex);
		desc.layout.attrs[0] = { 0, 0, SG_VERTEXFORMAT_FLOAT3 };
		desc.layout.attrs[1] = { 0, 12, SG_VERTEXFORMAT_FLOAT3 };
		desc.layout.attrs[2] = { 0, 24, SG_VERTEXFORMAT_FLOAT4 };
		desc.layout.attrs[3] = { 0, 0, SG_VERTEXFORMAT_FLOAT2 }; //unused by the shader, bound to the position
		desc.depth.bias = 1.f; //the faces behind their edges and lines, as glPolygonOffset of the legacy renderer
		desc.depth.bias_slope_scale = 1.f;
		meshPipeline = sg_make_pipeline(&desc);
	}
	{
		sg_pipeline_desc desc = Common(texturedShader, "textured-pipeline");
		desc.layout.buffers[0].stride = sizeof(TexturedVertex);
		desc.layout.attrs[0] = { 0, 0, SG_VERTEXFORMAT_FLOAT3 };
		desc.layout.attrs[1] = { 0, 12, SG_VERTEXFORMAT_FLOAT3 };
		desc.layout.attrs[2] = { 0, 24, SG_VERTEXFORMAT_FLOAT4 };
		desc.layout.attrs[3] = { 0, 40, SG_VERTEXFORMAT_FLOAT2 };
		desc.depth.bias = 1.f;
		desc.depth.bias_slope_scale = 1.f;
		texturedPipeline = sg_make_pipeline(&desc);
	}
	{
		sg_pipeline_desc desc = Common(lineShader, "line-pipeline");
		desc.primitive_type = SG_PRIMITIVETYPE_LINES;
		desc.layout.buffers[0].stride = sizeof(LineVertex);
		desc.layout.attrs[0] = { 0, 0, SG_VERTEXFORMAT_FLOAT3 };
		desc.layout.attrs[1] = { 0, 12, SG_VERTEXFORMAT_FLOAT4 };
		for (int i = 0; i < 8; i++) { desc.layout.attrs[2 + i] = { 1, i * 16, SG_VERTEXFORMAT_FLOAT4 }; } //the instance attributes follow without a gap
		for (int i = 10; i < 12; i++) { desc.layout.attrs[i] = {}; }
		linePipeline = sg_make_pipeline(&desc);
	}
	{
		sg_pipeline_desc desc{};
		desc.shader = backgroundShader;
		desc.depth.compare = SG_COMPAREFUNC_ALWAYS;
		desc.depth.write_enabled = false;
		desc.depth.pixel_format = SG_PIXELFORMAT_DEPTH_STENCIL;
		desc.color_count = 1;
		desc.colors[0].pixel_format = SG_PIXELFORMAT_RGBA8;
		desc.sample_count = sampleCount;
		desc.cull_mode = SG_CULLMODE_NONE;
		desc.layout.buffers[0].stride = sizeof(BackgroundVertex);
		desc.layout.attrs[0] = { 0, 0, SG_VERTEXFORMAT_FLOAT2 };
		desc.layout.attrs[1] = { 0, 8, SG_VERTEXFORMAT_FLOAT4 };
		desc.label = "background-pipeline";
		backgroundPipeline = sg_make_pipeline(&desc);
	}
}

void ModernBackend::MakeSphereMeshes()
{
	GraphicsData graphicsData; //temporary, as the display lists of the legacy renderer are made
	std::vector<MeshVertex> vertices;
	for (Index resolution = 0; resolution < maxSphereResolutions; resolution++)
	{
		Index nTiles = (Index)1 << resolution;
		graphicsData.FlushData();
		EXUvis::DrawSphereTriangles(Vector3D(0.), 1., EXUvis::grey2, graphicsData, 0, nTiles, true);
		vertices.clear();
		for (const GLTriangle& trig : graphicsData.glTriangles)
		{
			for (Index i = 0; i < 3; i++)
			{
				MeshVertex v;
				for (Index k = 0; k < 3; k++) { v.position[k] = trig.points[i][k]; v.normal[k] = trig.normals[i][k]; }
				SetFloat4(v.color, EXUvis::grey2);
				vertices.push_back(v);
			}
		}
		sg_buffer_desc desc{};
		desc.data.ptr = vertices.data();
		desc.data.size = vertices.size() * sizeof(MeshVertex);
		desc.label = "sphere-mesh";
		sphereMeshes[resolution] = sg_make_buffer(&desc);
		sphereVertices[resolution] = (int)vertices.size();
	}
}

const ModernBackend::GpuMesh& ModernBackend::GpuMeshOf(const GLInstance& instance)
{
	auto found = gpuMeshes.find(instance.mesh->meshID);
	if (found != gpuMeshes.end()) { return found->second; }

	GpuMesh gpuMesh;
	gpuMesh.mesh = instance.mesh;
	triangleScratch.clear();
	lineScratch.clear();
	for (const GLTriangle& trig : instance.mesh->glTriangles)
	{
		for (Index i = 0; i < 3; i++)
		{
			MeshVertex v;
			for (Index k = 0; k < 3; k++) { v.position[k] = trig.points[i][k]; v.normal[k] = trig.normals[i][k]; }
			SetFloat4(v.color, trig.colors[i]);
			triangleScratch.push_back(v);
			if (!(trig.hiddenEdges & (1 << i))) //the edge from point i
			{
				LineVertex l0, l1;
				for (Index k = 0; k < 3; k++) { l0.position[k] = trig.points[i][k]; l1.position[k] = trig.points[(i + 1) % 3][k]; }
				SetFloat4(l0.color, EXUvis::white);
				SetFloat4(l1.color, EXUvis::white);
				lineScratch.push_back(l0);
				lineScratch.push_back(l1);
			}
		}
	}
	gpuMesh.faceVertices = (int)triangleScratch.size();
	gpuMesh.edgeVertices = (int)lineScratch.size();
	const size_t faceBytes = triangleScratch.size() * sizeof(MeshVertex);
	const size_t edgeBytes = lineScratch.size() * sizeof(LineVertex);
	gpuMesh.edgeOffset = (int)faceBytes;
	if (faceBytes + edgeBytes > 0)
	{
		meshBytes.resize(faceBytes + edgeBytes);
		if (faceBytes) { memcpy(meshBytes.data(), triangleScratch.data(), faceBytes); }
		if (edgeBytes) { memcpy(meshBytes.data() + faceBytes, lineScratch.data(), edgeBytes); }
		sg_buffer_desc desc{};
		desc.data.ptr = meshBytes.data();
		desc.data.size = meshBytes.size();
		desc.label = "mesh";
		gpuMesh.buffer = sg_make_buffer(&desc);
		if (gpuMesh.buffer.id == SG_INVALID_ID && !bufferPoolWarned)
		{
			bufferPoolWarned = true;
			service.PrintDelayed("WARNING: the modern renderer holds at most " + EXUstd::ToString(maxGpuBuffers)
				+ " meshes on the GPU; the bodies beyond are not drawn");
		}
	}
	triangleScratch.clear(); //the scratch is the frame's, which must not draw the mesh at the origin
	lineScratch.clear();
	return gpuMeshes[instance.mesh->meshID] = gpuMesh;
}

void ModernBackend::PurgeGpuMeshes()
{
	for (auto it = gpuMeshes.begin(); it != gpuMeshes.end(); )
	{
		if (it->second.mesh.expired())
		{
			sg_destroy_buffer(it->second.buffer);
			it = gpuMeshes.erase(it);
		}
		else { ++it; }
	}
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void ModernBackend::UpdateTextures()
{
	textureStore.LockData();
	Index n = textureStore.NumberOfEntries();
	if ((Index)textures.size() < n) { textures.resize(n); }
	std::vector<unsigned char> rgba;
	for (Index id = 0; id < n; id++)
	{
		const Texture& texture = textureStore.GetTexture(id);
		GpuTexture& gpuTexture = textures[id];
		if (gpuTexture.version == texture.version) { continue; }
		gpuTexture.version = texture.version;
		if (gpuTexture.view.id) { sg_destroy_view(gpuTexture.view); gpuTexture.view = sg_view{}; }
		if (gpuTexture.image.id) { sg_destroy_image(gpuTexture.image); gpuTexture.image = sg_image{}; }
		if (gpuTexture.sampler.id) { sg_destroy_sampler(gpuTexture.sampler); gpuTexture.sampler = sg_sampler{}; }
		gpuTexture.valid = texture.valid && texture.width > 0 && texture.height > 0;
		if (!gpuTexture.valid) { continue; }
		//RGBA8 for every interpretation: grey and RGB are expanded
		rgba.resize((size_t)texture.width * texture.height * 4);
		const unsigned char* source = texture.data.data();
		for (size_t pixel = 0; pixel < (size_t)texture.width * texture.height; pixel++)
		{
			unsigned char* target = &rgba[pixel * 4];
			if (texture.channels == 1) { target[0] = target[1] = target[2] = source[pixel]; target[3] = 255; }
			else if (texture.channels == 3) { target[0] = source[pixel * 3]; target[1] = source[pixel * 3 + 1]; target[2] = source[pixel * 3 + 2]; target[3] = 255; }
			else { for (Index k = 0; k < 4; k++) { target[k] = source[pixel * 4 + k]; } }
		}
		sg_image_desc imageDesc{};
		imageDesc.width = (int)texture.width;
		imageDesc.height = (int)texture.height;
		imageDesc.pixel_format = SG_PIXELFORMAT_RGBA8;
		imageDesc.data.ptr = rgba.data();
		imageDesc.data.size = rgba.size();
		imageDesc.label = "scene-texture";
		gpuTexture.image = sg_make_image(&imageDesc);
		sg_view_desc viewDesc{};
		viewDesc.texture.image = gpuTexture.image;
		gpuTexture.view = sg_make_view(&viewDesc);
		sg_sampler_desc samplerDesc{};
		sg_filter filter = texture.HasFlag(TextureFlags::Nearest) ? SG_FILTER_NEAREST : SG_FILTER_LINEAR;
		sg_wrap wrap = texture.HasFlag(TextureFlags::Clamp) ? SG_WRAP_CLAMP_TO_EDGE : SG_WRAP_REPEAT;
		samplerDesc.min_filter = filter;
		samplerDesc.mag_filter = filter;
		samplerDesc.wrap_u = wrap;
		samplerDesc.wrap_v = wrap;
		gpuTexture.sampler = sg_make_sampler(&samplerDesc);
		gpuTexture.replace = texture.HasFlag(TextureFlags::Replace);
		gpuTexture.mask = texture.interpretation == TextureInterpretation::RGBAMask;
	}
	textureStore.ClearLock();
}

void ModernBackend::ReleaseTextures()
{
	for (GpuTexture& gpuTexture : textures)
	{
		if (gpuTexture.view.id) { sg_destroy_view(gpuTexture.view); }
		if (gpuTexture.image.id) { sg_destroy_image(gpuTexture.image); }
		if (gpuTexture.sampler.id) { sg_destroy_sampler(gpuTexture.sampler); }
	}
	textures.clear();
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//the camera and the lights
void ModernBackend::ComputeProjection(Index viewID, float ratio, float zoom, float* projection)
{
	RenderState* state = renderViews.State(viewID);
	const VSettingsView& settingsView = GetSettingsView(viewID, *visSettings);
	const Matrix4DF& P = state->projectionMatrix;
	float maxSize = state->maxSceneSize;
	float perspective = settingsView.camera.perspective;
	float zFactor = visSettings->openGL.zMaxSceneFactor;
	float ortho[16];
	Ortho(-ratio * zoom, ratio * zoom, -zoom, zoom, -zFactor * 2.f * maxSize, zFactor * 2.f * maxSize, ortho);

	if (P(0, 0) == 1.f && P(1, 1) == 1.f && P(2, 2) == 1.f && P(3, 3) == 1.f) //no projection given from outside
	{
		Float3 nearFar = settingsView.camera.nearFarPlaneOffset;
		float zNear = -zFactor * 2.f * maxSize;
		float zFar = zFactor * 2.f * maxSize;
		if (perspective <= 0)
		{
			if (nearFar[2] == 1.f) { zNear = nearFar[0]; zFar = nearFar[1]; }
			Ortho(-ratio * zoom, ratio * zoom, -zoom, zoom, zNear, zFar, projection);
		}
		else
		{
			Matrix3DF rotationMV;
			Float3 translationMV;
			state->GetRotationTranslationFWithMarker(rotationMV, translationMV, basicVisualizationSystemContainer, settingsView);
			float eyeZ, tanHalfAngle;
			state->ComputePerspectiveFrustum(settingsView, zFactor, translationMV, zoom, eyeZ, zNear, zFar, tanHalfAngle);
			float top = tanHalfAngle * zNear;
			Frustum(-ratio * top, ratio * top, -top, top, zNear, zFar, projection);
			if (eyeZ != 0.f)
			{
				float t[16];
				Translation(0.f, 0.f, -eyeZ, t);
				Multiply(projection, t, projection);
			}
		}
	}
	else //a projection matrix given through SetState
	{
		if (state->projectionInfo == 1) { for (int i = 0; i < 16; i++) { projection[i] = P.GetDataPointer()[i]; } }
		else { Multiply(ortho, P.GetDataPointer(), projection); }
	}
}

void ModernBackend::ComputeModelView(Index viewID, float* modelView)
{
	RenderState* state = renderViews.State(viewID);
	const VSettingsView& settingsView = GetSettingsView(viewID, *visSettings);
	Matrix3DF rotationMV;
	Float3 translationMV;
	state->GetRotationTranslationFWithMarker(rotationMV, translationMV, basicVisualizationSystemContainer, settingsView);
	Matrix4DF A = state->modelRotation;
	A.SetSubmatrix(rotationMV, 0, 0);
	float t[16];
	Translation(-translationMV[0], -translationMV[1], -translationMV[2], t);
	Multiply(t, A.GetDataPointer(), modelView);
}

void ModernBackend::SetLights(Index viewID, const float* modelView)
{
	FragmentUniforms& u = fragmentUniforms;
	for (Index lightID = 0; lightID < MAX_LIGHTS_GLFW; lightID++)
	{
		const VSettingsLight& light = GetSettingsLight(lightID, *visSettings);
		float position[4] = { light.position[0], light.position[1], light.position[2], light.position[3] };
		if (!light.useCameraFrame) { Transform(modelView, position, u.lightPosition[lightID]); } //a light of the model moves with it
		else { for (Index k = 0; k < 4; k++) { u.lightPosition[lightID][k] = position[k]; } }
		u.lightParams[lightID][0] = light.diffuse;
		u.lightParams[lightID][1] = light.specular;
		u.lightParams[lightID][2] = light.enable ? 1.f : 0.f;
		u.lightParams[lightID][3] = 0.f;
		u.lightAttenuation[lightID][0] = light.constantAttenuation;
		u.lightAttenuation[lightID][1] = light.linearAttenuation;
		u.lightAttenuation[lightID][2] = light.quadraticAttenuation;
		u.lightAttenuation[lightID][3] = 0.f;
	}
	SetFloat4(u.ambient, visSettings->openGL.lightModelAmbient);
	SetFloat4(u.materialSpecular, visSettings->openGL.materialSpecular);
	u.materialSpecular[3] = visSettings->openGL.materialShininess;
	u.flags[0] = visSettings->openGL.advanced.enableLighting ? 1.f : 0.f;
	u.flags[1] = visSettings->openGL.advanced.lightModelTwoSide ? 1.f : 0.f;
	u.flags[2] = visSettings->openGL.advanced.lightModelLocalViewer ? 1.f : 0.f;
	u.flags[3] = 0.f;
	u.colorOverride[3] = -1.f;
	for (Index k = 0; k < 4; k++) { u.options[k] = -1.f; }
	const VSettingsContourAdvanced& contour = visSettings->contour.advanced;
	SetFloat4(u.contourColors[0], contour.contourColor0);
	SetFloat4(u.contourColors[1], contour.contourColor1);
	SetFloat4(u.contourColors[2], contour.contourColor2);
	SetFloat4(u.contourColors[3], contour.contourColor3);
	SetFloat4(u.contourColors[4], contour.contourColor4);
	SetFloat4(u.contourColors[5], contour.contourColorMin);
	SetFloat4(u.contourColors[6], contour.contourColorMax);
}

void ModernBackend::ApplyUniforms()
{
	sg_range vertexRange = SG_RANGE(vertexUniforms);
	sg_range fragmentRange = SG_RANGE(fragmentUniforms);
	sg_apply_uniforms(0, &vertexRange);
	sg_apply_uniforms(1, &fragmentRange);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//the data of the frame
void ModernBackend::FillInstance(const GLInstance& instance, InstanceData& data)
{
	float* rows[3] = { data.r0, data.r1, data.r2 };
	float* normalRows[3] = { data.n0, data.n1, data.n2 };
	for (Index i = 0; i < 3; i++)
	{
		for (Index j = 0; j < 3; j++)
		{
			float r = instance.applyRotation ? instance.rotation(i, j) : (i == j ? 1.f : 0.f);
			float s = instance.applyScale ? instance.scale[j] : 1.f;
			rows[i][j] = r * s;
			normalRows[i][j] = s != 0.f ? r / s : r;
		}
		rows[i][3] = instance.position[i];
		normalRows[i][3] = 0.f;
	}
	SetFloat4(data.color, instance.color);
	data.params[0] = instance.applyColor ? 1.f : 0.f;
	data.params[1] = data.params[2] = data.params[3] = 0.f;
}

void ModernBackend::FillSphereInstance(const GLSphere& sphere, InstanceData& data)
{
	float* rows[3] = { data.r0, data.r1, data.r2 };
	float* normalRows[3] = { data.n0, data.n1, data.n2 };
	for (Index i = 0; i < 3; i++)
	{
		for (Index j = 0; j < 4; j++) { rows[i][j] = 0.f; normalRows[i][j] = 0.f; }
		rows[i][i] = sphere.radius;
		normalRows[i][i] = 1.f;
		rows[i][3] = sphere.point[i];
	}
	SetFloat4(data.color, sphere.color);
	data.params[0] = 1.f;
	data.params[1] = data.params[2] = data.params[3] = 0.f;
}

void ModernBackend::GroupInstances(const GraphicsData& data)
{
	for (InstanceGroup& group : instanceGroups) { group.instances.clear(); group.first = nullptr; }
	groupOfMesh.clear();
	size_t used = 0;
	for (const GLInstance& instance : data.glInstances)
	{
		auto found = groupOfMesh.find(instance.mesh->meshID);
		size_t index;
		if (found == groupOfMesh.end())
		{
			index = used++;
			if (instanceGroups.size() < used) { instanceGroups.emplace_back(); }
			instanceGroups[index].first = &instance;
			groupOfMesh[instance.mesh->meshID] = index;
		}
		else { index = found->second; }
		instanceGroups[index].instances.emplace_back();
		FillInstance(instance, instanceGroups[index].instances.back());
	}
	instanceGroups.resize(used);
}

template<class TTriangle>
void ModernBackend::AppendTriangles(const ResizableArray<TTriangle>& triangles, bool showFaces, bool showMeshFaces)
{
	for (const TTriangle& trig : triangles)
	{
		if (!(trig.isFiniteElement ? showMeshFaces : showFaces)) { continue; }
		for (Index i = 0; i < 3; i++)
		{
			MeshVertex v;
			for (Index k = 0; k < 3; k++) { v.position[k] = trig.points[i][k]; v.normal[k] = trig.normals[i][k]; }
			SetFloat4(v.color, trig.colors[i]);
			triangleScratch.push_back(v);
		}
	}
}

template<class TTriangle>
void ModernBackend::AppendEdges(const ResizableArray<TTriangle>& triangles, bool faceEdges, bool meshEdges)
{
	for (const TTriangle& trig : triangles)
	{
		if (!(trig.isFiniteElement ? meshEdges : faceEdges)) { continue; }
		for (Index i = 0; i < 3; i++)
		{
			if (trig.hiddenEdges & (1 << i)) { continue; }
			LineVertex l0, l1;
			for (Index k = 0; k < 3; k++) { l0.position[k] = trig.points[i][k]; l1.position[k] = trig.points[(i + 1) % 3][k]; }
			SetFloat4(l0.color, EXUvis::white);
			SetFloat4(l1.color, EXUvis::white);
			lineScratch.push_back(l0);
			lineScratch.push_back(l1);
		}
	}
}

void ModernBackend::AppendLines(const ResizableArray<GLLine>& lines)
{
	for (const GLLine& line : lines)
	{
		LineVertex l0, l1;
		for (Index k = 0; k < 3; k++) { l0.position[k] = line.point1[k]; l1.position[k] = line.point2[k]; }
		SetFloat4(l0.color, line.color1);
		SetFloat4(l1.color, line.color2);
		lineScratch.push_back(l0);
		lineScratch.push_back(l1);
	}
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//the draw calls
void ModernBackend::DrawInstances(const GpuMesh& mesh, bool edges, const std::vector<InstanceData>& instances)
{
	if (instances.empty()) { return; }
	const int vertices = edges ? mesh.edgeVertices : mesh.faceVertices;
	if (vertices == 0 || mesh.buffer.id == SG_INVALID_ID) { return; }
	instanceStream.Reserve(instanceStream.written + instances.size() * sizeof(InstanceData), "instances");
	int offset = instanceStream.Write(instances.data(), instances.size() * sizeof(InstanceData));
	sg_bindings bindings{};
	bindings.vertex_buffers[0] = mesh.buffer;
	bindings.vertex_buffer_offsets[0] = edges ? mesh.edgeOffset : 0;
	bindings.vertex_buffers[1] = instanceStream.buffer;
	bindings.vertex_buffer_offsets[1] = offset;
	sg_apply_bindings(&bindings);
	sg_draw(0, vertices, (int)instances.size());
}

void ModernBackend::DrawTriangleScratch()
{
	if (triangleScratch.empty()) { return; }
	const size_t bytes = triangleScratch.size() * sizeof(MeshVertex);
	triangleStream.Reserve(triangleStream.written + bytes, "triangles");
	int offset = triangleStream.Write(triangleScratch.data(), bytes);
	sg_apply_pipeline(meshPipeline);
	ApplyUniforms();
	sg_bindings bindings{};
	bindings.vertex_buffers[0] = triangleStream.buffer;
	bindings.vertex_buffer_offsets[0] = offset;
	bindings.vertex_buffers[1] = identityInstance;
	sg_apply_bindings(&bindings);
	sg_draw(0, (int)triangleScratch.size(), 1);
	triangleScratch.clear();
}

void ModernBackend::DrawTexturedScratch()
{
	if (texturedScratch.empty()) { return; }
	const size_t bytes = texturedScratch.size() * sizeof(TexturedVertex);
	texturedStream.Reserve(texturedStream.written + bytes, "textured-triangles");
	int offset = texturedStream.Write(texturedScratch.data(), bytes);
	sg_apply_pipeline(texturedPipeline);
	for (const TexturedRange& range : texturedRanges)
	{
		const GpuTexture& gpuTexture = textures[range.textureID];
		fragmentUniforms.flags[3] = (gpuTexture.replace ? 2.f : 1.f) + (gpuTexture.mask ? 4.f : 0.f);
		ApplyUniforms();
		sg_bindings bindings{};
		bindings.vertex_buffers[0] = texturedStream.buffer;
		bindings.vertex_buffer_offsets[0] = offset;
		bindings.vertex_buffers[1] = identityInstance;
		bindings.views[0] = gpuTexture.view;
		bindings.samplers[0] = gpuTexture.sampler;
		sg_apply_bindings(&bindings);
		sg_draw(range.firstVertex, range.vertices, 1);
	}
	fragmentUniforms.flags[3] = 0.f;
	texturedScratch.clear();
	texturedRanges.clear();
}

void ModernBackend::DrawLineScratch(const Float4* colorOverride)
{
	if (lineScratch.empty()) { return; }
	const size_t bytes = lineScratch.size() * sizeof(LineVertex);
	lineStream.Reserve(lineStream.written + bytes, "lines");
	int offset = lineStream.Write(lineScratch.data(), bytes);
	sg_apply_pipeline(linePipeline);
	if (colorOverride != nullptr) { SetFloat4(fragmentUniforms.colorOverride, *colorOverride); }
	ApplyUniforms();
	fragmentUniforms.colorOverride[3] = -1.f;
	sg_bindings bindings{};
	bindings.vertex_buffers[0] = lineStream.buffer;
	bindings.vertex_buffer_offsets[0] = offset;
	bindings.vertex_buffers[1] = identityInstance;
	sg_apply_bindings(&bindings);
	sg_draw(0, (int)lineScratch.size(), 1);
	lineScratch.clear();
}

void ModernBackend::DrawBackground()
{
	if (!visSettings->general.useGradientBackground) { return; }
	const Float4& top = visSettings->general.backgroundColor;
	const Float4& bottom = visSettings->general.backgroundColorBottom;
	BackgroundVertex vertices[6];
	const float corners[6][2] = { {-1.f, -1.f}, {1.f, -1.f}, {1.f, 1.f}, {-1.f, -1.f}, {1.f, 1.f}, {-1.f, 1.f} };
	for (int i = 0; i < 6; i++)
	{
		vertices[i].position[0] = corners[i][0];
		vertices[i].position[1] = corners[i][1];
		const Float4& color = corners[i][1] < 0.f ? bottom : top;
		vertices[i].color[0] = color[0]; vertices[i].color[1] = color[1]; vertices[i].color[2] = color[2]; vertices[i].color[3] = 1.f;
	}
	backgroundStream.Reserve(backgroundStream.written + sizeof(vertices), "background");
	int offset = backgroundStream.Write(vertices, sizeof(vertices));
	sg_apply_pipeline(backgroundPipeline);
	sg_bindings bindings{};
	bindings.vertex_buffers[0] = backgroundStream.buffer;
	bindings.vertex_buffer_offsets[0] = offset;
	sg_apply_bindings(&bindings);
	sg_draw(0, 6, 1);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void ModernBackend::DrawSystem(Index viewID, GraphicsData* data)
{
	const VSettingsView& settingsView = GetSettingsView(viewID, *visSettings);
	const bool showFaces = settingsView.scene.showFaces;
	const bool showMeshFaces = settingsView.scene.showMeshFaces;
	const bool showFaceEdges = settingsView.scene.showFaceEdges;
	const bool showMeshEdges = settingsView.scene.showMeshEdges;
	//the 6-node triangles and quadratic lines as their split, made with the build or again if the settings changed
	EXUvis::SplitCurvedIfChanged(*data, *visSettings, showFaceEdges, showMeshEdges);

	//the faces: the instances of every mesh, the spheres as instances of the sphere meshes, the triangles of the frame
	if (showFaces || showMeshFaces)
	{
		fragmentUniforms.options[0] = settingsView.scene.facesTransparent ? visSettings->openGL.faceTransparencyGlobal : -1.f;
		sg_apply_pipeline(meshPipeline);
		ApplyUniforms();
		if (showFaces)
		{
			//the instances grouped by mesh, in the order of the first instance of each mesh: one draw per mesh
			GroupInstances(*data);
			for (const InstanceGroup& group : instanceGroups)
			{
				const GpuMesh& gpuMesh = GpuMeshOf(*group.first);
				DrawInstances(gpuMesh, false, group.instances);
			}
			//the spheres with faces, by resolution
			for (Index resolution = 0; resolution < maxSphereResolutions; resolution++)
			{
				instanceScratch.clear();
				for (const GLSphere& sphere : data->glSpheres)
				{
					Index r = EXUvis::SphereResolution(sphere, *visSettings);
					if (r < 1 || sphere.radius <= 0.f) { continue; }
					if (EXUstd::Minimum(r, maxSphereResolutions - 1) != resolution) { continue; }
					instanceScratch.emplace_back();
					FillSphereInstance(sphere, instanceScratch.back());
				}
				if (instanceScratch.empty()) { continue; }
				GpuMesh sphereMesh;
				sphereMesh.buffer = sphereMeshes[resolution];
				sphereMesh.faceVertices = sphereVertices[resolution];
				DrawInstances(sphereMesh, false, instanceScratch);
			}
		}
		//the triangles of the frame
		AppendTriangles(data->glTriangles, showFaces, showMeshFaces);
		AppendTriangles(data->triangles6Split, showFaces, showMeshFaces);
		const bool useTextures = visSettings->openGL.showTextures;
		for (const GLTexturedTriangle& trig : data->glTexturedTriangles)
		{
			if (!(trig.isFiniteElement ? showMeshFaces : showFaces)) { continue; }
			const bool textured = useTextures && trig.textureID >= 0 && trig.textureID < (Index)textures.size() && textures[trig.textureID].valid;
			if (!textured)
			{
				for (Index i = 0; i < 3; i++)
				{
					MeshVertex v;
					for (Index k = 0; k < 3; k++) { v.position[k] = trig.points[i][k]; v.normal[k] = trig.normals[i][k]; }
					SetFloat4(v.color, trig.colors[i]);
					triangleScratch.push_back(v);
				}
				continue;
			}
			if (texturedRanges.empty() || texturedRanges.back().textureID != trig.textureID)
			{
				texturedRanges.push_back({ trig.textureID, (int)texturedScratch.size(), 0 });
			}
			for (Index i = 0; i < 3; i++)
			{
				TexturedVertex v;
				for (Index k = 0; k < 3; k++) { v.position[k] = trig.points[i][k]; v.normal[k] = trig.normals[i][k]; }
				SetFloat4(v.color, trig.colors[i]);
				v.uv[0] = trig.textureCoordinates[i][0];
				v.uv[1] = trig.textureCoordinates[i][1];
				texturedScratch.push_back(v);
			}
			texturedRanges.back().vertices += 3;
		}
		DrawTriangleScratch();
		DrawTexturedScratch();
		fragmentUniforms.options[0] = -1.f; //the lines and edges keep their alpha
	}

	//the lines: the spheres drawn as points, the circles, the lines and the split quadratic lines
	for (const GLSphere& sphere : data->glSpheres)
	{
		Index r = EXUvis::SphereResolution(sphere, *visSettings);
		if (showFaces && r >= 1 && sphere.radius > 0.f) { continue; }
		const float d = visSettings->general.pointSize;
		for (Index axis = 0; axis < 3; axis++)
		{
			LineVertex l0, l1;
			for (Index k = 0; k < 3; k++) { l0.position[k] = sphere.point[k]; l1.position[k] = sphere.point[k]; }
			l0.position[axis] += d;
			l1.position[axis] -= d;
			SetFloat4(l0.color, sphere.color);
			SetFloat4(l1.color, sphere.color);
			lineScratch.push_back(l0);
			lineScratch.push_back(l1);
		}
	}
	for (const GLCircleXY& circle : data->glCirclesXY)
	{
		float nSeg = (float)circle.numberOfSegments;
		if (nSeg == 0.f) { nSeg = (float)visSettings->general.circleTiling; }
		LineVertex last{};
		bool hasLast = false;
		for (float phi = 0; phi <= 2.f * EXUstd::pi_f + 1e-5; phi += 2.f * EXUstd::pi_f / nSeg)
		{
			LineVertex v;
			v.position[0] = circle.point[0] + circle.radius * sinf(phi);
			v.position[1] = circle.point[1] + circle.radius * cosf(phi);
			v.position[2] = circle.point[2];
			SetFloat4(v.color, circle.color);
			if (hasLast) { lineScratch.push_back(last); lineScratch.push_back(v); }
			last = v;
			hasLast = true;
		}
	}
	if (settingsView.scene.showLines)
	{
		AppendLines(data->glLines);
		AppendLines(data->lines3Split);
	}
	DrawLineScratch(nullptr);

	//the edges: of the instances from their edge buffers, of the triangles of the frame, the curved edges of the 6-node triangles
	if (showFaceEdges || showMeshEdges)
	{
		const Float4& edgeColor = visSettings->openGL.faceEdgesColor;
		if (showFaceEdges && !data->glInstances.empty())
		{
			sg_apply_pipeline(linePipeline);
			SetFloat4(fragmentUniforms.colorOverride, edgeColor);
			ApplyUniforms();
			fragmentUniforms.colorOverride[3] = -1.f;
			GroupInstances(*data);
			for (const InstanceGroup& group : instanceGroups)
			{
				const GpuMesh& gpuMesh = GpuMeshOf(*group.first);
				DrawInstances(gpuMesh, true, group.instances);
			}
		}
		AppendEdges(data->glTriangles, showFaceEdges, showMeshEdges);
		AppendEdges(data->glTexturedTriangles, showFaceEdges, showMeshEdges);
		if (showFaceEdges) { AppendLines(data->triangles6FaceEdges); }
		if (showMeshEdges) { AppendLines(data->triangles6MeshEdges); }
		DrawLineScratch(&edgeColor);
	}
}

//! the frame of a view: the sokol pass with the scene, then the legacy drawing of the static overlay - the texts,
//! the coordinate system, the color bar - after the hand-over; the pixel overlays are drawn by the service after
//! this call, as for the legacy backend
void ModernBackend::RenderView(Index viewID, int width, int height)
{
	RenderState* state = renderViews.State(viewID);
	state->currentWindowSize[0] = width;
	state->currentWindowSize[1] = height;
	const float ratio = width / (float)height;
	const float zoom = state->zoom;

	UpdateTextures();
	PurgeGpuMeshes();
	ComputeProjection(viewID, ratio, zoom, vertexUniforms.projection);
	ComputeModelView(viewID, vertexUniforms.modelView);
	vertexUniforms.viewportInfo[0] = (float)width;
	vertexUniforms.viewportInfo[1] = (float)height;
	vertexUniforms.viewportInfo[2] = vertexUniforms.viewportInfo[3] = 0.f;
	SetLights(viewID, vertexUniforms.modelView);

	//the state of the legacy renderer before the pass; the line width of the GL backend is that of the context, which
	//sokol does not set (a width in pixels needs lines drawn as quads, for the D3D11 and Metal backends)
	glViewport(0, 0, width, height);
	glLineWidth(visSettings->openGL.lineWidth);
	glPolygonMode(GL_FRONT_AND_BACK, GL_FILL); //the legacy state the pass needs (ModernGL.h)
	glDisable(GL_ALPHA_TEST);
	glDisable(GL_COLOR_LOGIC_OP);
	if (visSettings->openGL.advanced.lineSmooth) { glEnable(GL_LINE_SMOOTH); } else { glDisable(GL_LINE_SMOOTH); }

	ModernGL::BeginSokolPass();
	instanceStream.written = triangleStream.written = texturedStream.written = lineStream.written = backgroundStream.written = 0;
	sg_pass pass{};
	const Float4& bg = visSettings->general.backgroundColor;
	pass.action.colors[0].load_action = SG_LOADACTION_CLEAR;
	pass.action.colors[0].clear_value = { bg[0], bg[1], bg[2], bg[3] };
	pass.action.depth.load_action = SG_LOADACTION_CLEAR;
	pass.action.depth.clear_value = 1.f;
	pass.action.stencil.load_action = SG_LOADACTION_CLEAR;
	pass.swapchain.width = width;
	pass.swapchain.height = height;
	pass.swapchain.sample_count = sampleCount;
	pass.swapchain.color_format = SG_PIXELFORMAT_RGBA8;
	pass.swapchain.depth_format = SG_PIXELFORMAT_DEPTH_STENCIL;
	pass.swapchain.gl.framebuffer = 0;
	sg_begin_pass(&pass);
	DrawBackground();

	if (graphicsDataList)
	{
		GraphicsDataListReadGuard readGuard(graphicsDataList);
		//the sensor traces, as the legacy renderer draws them before the scene
		if (visSettings->sensors.traces.showPositionTrace || visSettings->sensors.traces.showVectors || visSettings->sensors.traces.showTriads)
		{
			OverlayBuilder::SensorTraceLines(basicVisualizationSystemContainer, *visSettings, traceLines, viewID);
			AppendLines(traceLines);
			DrawLineScratch(nullptr);
		}
		for (Index system = 0; system < graphicsDataList->NumberOfItems(); system++)
		{
			if (SystemHiddenInView(viewID, system, *visSettings)) { continue; }
			DrawSystem(viewID, (*graphicsDataList)[system]);
		}
	}
	sg_end_pass();
	sg_commit();
	ModernGL::EndSokolPass();

	//the static overlay by the legacy drawing, in the state it expects after Render3Dobjects
	glEnable(GL_DEPTH_TEST);
	glEnable(GL_BLEND);
	glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
	glDepthMask(GL_TRUE);
	glFrontFace(GL_CCW);
	service.glBackend.RenderStaticOverlay(viewID, width, height);
}

#endif //USE_GLFW_GRAPHICS && EXUDYN_MODERN_RENDERER
