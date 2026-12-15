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
#include "Graphics/GlfwClientText.h" //the line glyphs of general.useBitmapText = False
#include "Linalg/Geometry.h"
#include <algorithm>

//the GL enums of the read-back of the ID target (GL 3.0), where the GL header of the platform lacks them
#ifndef GL_READ_FRAMEBUFFER
#define GL_READ_FRAMEBUFFER 0x8CA8
#endif
#ifndef GL_COLOR_ATTACHMENT0
#define GL_COLOR_ATTACHMENT0 0x8CE0
#endif
#ifndef GL_RGBA_INTEGER
#define GL_RGBA_INTEGER 0x8D99
#endif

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
	//! GL_COLOR_MATERIAL = GL_AMBIENT_AND_DIFFUSE, per pixel, the clipping plane as an exact cut
	const char* fragmentCommonGLSL =
		"uniform vec4 lightPosition[4];\n"
		"uniform vec4 lightParams[4];\n"
		"uniform vec4 lightAttenuation[4];\n"
		"uniform vec4 ambient;\n"
		"uniform vec4 materialSpecular;\n"
		"uniform vec4 flags;\n"
		"uniform vec4 colorOverride;\n"
		"uniform vec4 options;\n"
		"uniform vec4 clipPlane;\n"
		"uniform vec4 contourColors[7];\n"
		"uniform mat4 lightMatrix[4];\n"
		"uniform vec4 shadowParams[4];\n"
		"void Clip(vec3 world) {\n"
		"  if (options.z > 0.5 && dot(world, clipPlane.xyz) > clipPlane.w) { discard; }\n"
		"}\n"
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
		"  vec3 n;\n"
		"  if (options.y > 0.5) { n = normalize(cross(dFdx(positionEye), dFdy(positionEye))); }\n" //flat: the normal of the face, towards the viewer
		"  else { n = normalize(normalEye); if (flags.y != 0.0 && !gl_FrontFacing) { n = -n; } }\n"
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

	//! the shadows of the frame: the shadow map of every light with a shadow sampled with the comparison sampler at
	//! the fragment's place in the light's frame, 3x3 texels (PCF); the strength of the light's shadow darkens the
	//! fragment where it lies in shadow, the lights accumulate as the shadow planes of the legacy renderer do
	const char* shadowGLSL =
		"uniform sampler2DShadow shadowMap0;\n"
		"uniform sampler2DShadow shadowMap1;\n"
		"uniform sampler2DShadow shadowMap2;\n"
		"uniform sampler2DShadow shadowMap3;\n"
		"float ShadowOf(sampler2DShadow map, int i, vec3 world) {\n"
		"  if (shadowParams[i].y == 0.0) { return 1.0; }\n"
		"  vec4 lc = lightMatrix[i] * vec4(world, 1.0);\n"
		"  vec3 p = lc.xyz / lc.w;\n"
		"  if (p.x < 0.0 || p.x > 1.0 || p.y < 0.0 || p.y > 1.0 || p.z > 1.0) { return 1.0; }\n"
		"  float texel = shadowParams[i].z; float lit = 0.0;\n"
		"  for (int dx = -1; dx <= 1; dx++) { for (int dy = -1; dy <= 1; dy++) {\n"
		"    lit += texture(map, vec3(p.xy + vec2(float(dx), float(dy)) * texel, p.z - shadowParams[i].w));\n"
		"  } }\n"
		"  return 1.0 - shadowParams[i].x * (1.0 - lit / 9.0);\n"
		"}\n"
		"float Shadow(vec3 world) {\n"
		"  return ShadowOf(shadowMap0, 0, world) * ShadowOf(shadowMap1, 1, world) * ShadowOf(shadowMap2, 2, world) * ShadowOf(shadowMap3, 3, world);\n"
		"}\n";

	//! the depth of the faces from a light, for the shadow map
	const char* shadowFragmentGLSL =
		"in vec3 vWorld;\n"
		"void main() { Clip(vWorld); }\n";

	//! the instances: the rows of the transformation and of the normal matrix, the color and the flags, at the
	//! locations from base on (sokol binds the vertex attributes up to the first unset one: no gap)
	STDstring InstanceAttributesGLSL(int base)
	{
		const char* names[8] = { "r0", "r1", "r2", "n0", "n1", "n2", "instanceColor", "instanceParams" };
		STDstring s;
		for (int i = 0; i < 8; i++) { s += "layout(location=" + EXUstd::ToString(base + i) + ") in vec4 " + names[i] + ";\n"; }
		return s;
	}

	const char* meshVertexGLSL =
		"layout(location=0) in vec3 position;\n"
		"layout(location=1) in vec3 normal;\n"
		"layout(location=2) in vec4 color;\n"
		"layout(location=3) in vec2 uv;\n"
		"layout(location=4) in vec2 id;\n"
		"out vec3 vPosition;\n"
		"out vec3 vNormal;\n"
		"out vec4 vColor;\n"
		"out vec2 vUv;\n"
		"out vec3 vWorld;\n"
		"flat out vec2 vItemID;\n"
		"void main() {\n"
		"  vec4 p = vec4(position, 1.0);\n"
		"  vec3 world = vec3(dot(r0, p), dot(r1, p), dot(r2, p));\n"
		"  vec3 n = vec3(dot(n0.xyz, normal), dot(n1.xyz, normal), dot(n2.xyz, normal));\n"
		"  vec4 eye = modelView * vec4(world, 1.0);\n"
		"  vPosition = eye.xyz;\n"
		"  vNormal = mat3(modelView) * n;\n"
		"  vColor = instanceParams.x != 0.0 ? instanceColor : color;\n"
		"  vUv = uv;\n"
		"  vWorld = world;\n"
		"  vItemID = instanceParams.w != 0.0 ? instanceParams.yz : id;\n"
		"  gl_Position = projection * eye;\n"
		"}\n";

	const char* meshFragmentGLSL =
		"in vec3 vPosition;\n"
		"in vec3 vNormal;\n"
		"in vec4 vColor;\n"
		"in vec2 vUv;\n"
		"in vec3 vWorld;\n"
		"layout(location=0) out vec4 fragColor;\n"
		"void main() {\n"
		"  Clip(vWorld);\n"
		"  fragColor = Lighting(DecodeColor(vColor), vPosition, vNormal);\n"
		"  fragColor.rgb *= Shadow(vWorld);\n"
		"}\n";

	//! the textured triangles: the modes of the legacy renderer, GL_MODULATE (the lit color times the texel) or
	//! GL_REPLACE, and the alpha test of a mask
	const char* texturedFragmentGLSL =
		"in vec3 vPosition;\n"
		"in vec3 vNormal;\n"
		"in vec4 vColor;\n"
		"in vec2 vUv;\n"
		"in vec3 vWorld;\n"
		"uniform sampler2D sceneTexture;\n"
		"layout(location=0) out vec4 fragColor;\n"
		"void main() {\n"
		"  Clip(vWorld);\n"
		"  vec4 t = texture(sceneTexture, vUv);\n"
		"  float mode = flags.w;\n"
		"  if (mode >= 4.0) { mode -= 4.0; if (t.a <= 0.5) { discard; } }\n"
		"  vec4 c = DecodeColor(vColor);\n"
		"  if (mode == 2.0) { fragColor = t; }\n"
		"  else { fragColor = Lighting(c, vPosition, vNormal) * t; }\n"
		"  fragColor.rgb *= Shadow(vWorld);\n"
		"}\n";

	const char* lineVertexGLSL =
		"layout(location=0) in vec3 position;\n"
		"layout(location=1) in vec4 color;\n"
		"layout(location=2) in vec2 id;\n"
		"out vec4 vColor;\n"
		"out vec3 vWorld;\n"
		"flat out vec2 vItemID;\n"
		"void main() {\n"
		"  vec4 p = vec4(position, 1.0);\n"
		"  vec3 world = vec3(dot(r0, p), dot(r1, p), dot(r2, p));\n"
		"  vColor = instanceParams.x != 0.0 ? instanceColor : color;\n"
		"  vWorld = world;\n"
		"  vItemID = instanceParams.w != 0.0 ? instanceParams.yz : id;\n"
		"  gl_Position = projection * (modelView * vec4(world, 1.0));\n"
		"}\n";

	const char* lineFragmentGLSL =
		"in vec4 vColor;\n"
		"in vec3 vWorld;\n"
		"layout(location=0) out vec4 fragColor;\n"
		"void main() { Clip(vWorld); fragColor = DecodeColor(vColor); }\n";

	//! the texts: the cell corners at the anchor moved in eye coordinates, so that the text faces the viewer in the
	//! size of the font pixels; u < 0 marks the background cell in the color (a text with background)
	const char* textVertexGLSL =
		"layout(location=0) in vec3 anchor;\n"
		"layout(location=1) in vec3 offset;\n"
		"layout(location=2) in vec2 uv;\n"
		"layout(location=3) in vec4 color;\n"
		"layout(location=4) in vec2 id;\n"
		"out vec2 vUv;\n"
		"out vec4 vColor;\n"
		"flat out vec2 vItemID;\n"
		"void main() {\n"
		"  vec4 eye = modelView * vec4(anchor, 1.0);\n"
		"  eye.xyz += offset;\n"
		"  vUv = uv;\n"
		"  vColor = color;\n"
		"  vItemID = id;\n"
		"  gl_Position = projection * eye;\n"
		"}\n";

	const char* textFragmentGLSL =
		"in vec2 vUv;\n"
		"in vec4 vColor;\n"
		"uniform sampler2D fontAtlas;\n"
		"layout(location=0) out vec4 fragColor;\n"
		"void main() { fragColor = vUv.x < 0.0 ? vColor : vColor * texture(fontAtlas, vUv); }\n";

	//! the ID pass: the itemID of the primitive and the depth of the fragment, into an RGBA32UI target
	const char* idFragmentGLSL =
		"flat in vec2 vItemID;\n"
		"in vec3 vWorld;\n"
		"layout(location=0) out uvec4 fragID;\n"
		"void main() {\n"
		"  Clip(vWorld);\n"
		"  uint id = uint(vItemID.x + 0.5) + (uint(vItemID.y + 0.5) << 16u);\n"
		"  fragID = uvec4(id, floatBitsToUint(gl_FragCoord.z), 0u, 1u);\n"
		"}\n";

	const char* textIdFragmentGLSL =
		"flat in vec2 vItemID;\n"
		"in vec2 vUv;\n"
		"uniform sampler2D fontAtlas;\n"
		"layout(location=0) out uvec4 fragID;\n"
		"void main() {\n"
		"  if (vUv.x >= 0.0 && texture(fontAtlas, vUv).a < 0.5) { discard; }\n"
		"  uint id = uint(vItemID.x + 0.5) + (uint(vItemID.y + 0.5) << 16u);\n"
		"  fragID = uvec4(id, floatBitsToUint(gl_FragCoord.z), 0u, 1u);\n"
		"}\n";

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

	//! the pixel overlay: positions in pixels through the orthographic projection; u < 0: the color alone, else the
	//! color times the texel (an image of the TextureStore, or the font atlas with white glyphs)
	const char* overlayVertexGLSL =
		"layout(location=0) in vec2 position;\n"
		"layout(location=1) in vec2 uv;\n"
		"layout(location=2) in vec4 color;\n"
		"out vec2 vUv;\n"
		"out vec4 vColor;\n"
		"void main() { gl_Position = projection * vec4(position, 0.0, 1.0); vUv = uv; vColor = color; }\n";

	const char* overlayFragmentGLSL =
		"#version 410\n"
		"in vec2 vUv;\n"
		"in vec4 vColor;\n"
		"uniform sampler2D overlayTexture;\n"
		"layout(location=0) out vec4 fragColor;\n"
		"void main() { fragColor = vUv.x < 0.0 ? vColor : vColor * texture(overlayTexture, vUv); }\n";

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
	const Float4 blackColor({ 0.f, 0.f, 0.f, 1.f });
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
	MakePipelines(framePipelines, 0);
	MakePipelines(idPipelines, 1);
	MakePipelines(shadowPipelines, 2);
	MakeSphereMeshes();
	MakeFontAtlas();
	{
		sg_sampler_desc desc{};
		desc.min_filter = SG_FILTER_LINEAR; //the comparison of the 2x2 texels around the sample, bilinear (hardware PCF)
		desc.mag_filter = SG_FILTER_LINEAR;
		desc.wrap_u = SG_WRAP_CLAMP_TO_EDGE;
		desc.wrap_v = SG_WRAP_CLAMP_TO_EDGE;
		desc.compare = SG_COMPAREFUNC_LESS_EQUAL;
		desc.label = "shadow-sampler";
		shadowSampler = sg_make_sampler(&desc);
	}
	for (Index lightID = 0; lightID < MAX_LIGHTS_GLFW; lightID++) { EnsureShadowMap(lightID, 16); } //bound by every draw of the frame, used by a light with a shadow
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
	ReleaseIdTarget();
	ReleaseShadowMaps();
	ReleaseImageTarget();
	sg_destroy_view(fontView); sg_destroy_image(fontImage); sg_destroy_sampler(fontSampler); sg_destroy_sampler(shadowSampler);
	fontView = sg_view{}; fontImage = sg_image{}; fontSampler = sg_sampler{}; shadowSampler = sg_sampler{};
	instanceStream.Release(); triangleStream.Release(); texturedStream.Release(); lineStream.Release();
	textStream.Release(); backgroundStream.Release(); overlayStream.Release();
	sg_destroy_buffer(identityInstance);
	for (PipelineSet* set : { &framePipelines, &idPipelines, &shadowPipelines })
	{
		sg_destroy_pipeline(set->mesh); sg_destroy_pipeline(set->textured);
		if (set->line.id) { sg_destroy_pipeline(set->line); }
		if (set->text.id) { sg_destroy_pipeline(set->text); }
		*set = PipelineSet{};
	}
	sg_destroy_pipeline(backgroundPipeline); sg_destroy_pipeline(overlayPipeline); sg_destroy_pipeline(overlayLinePipeline);
	for (sg_shader* shader : { &meshShader, &texturedShader, &lineShader, &textShader, &backgroundShader, &overlayShader, &meshIdShader, &lineIdShader, &textIdShader, &meshShadowShader })
	{
		sg_destroy_shader(*shader);
		*shader = sg_shader{};
	}
	sg_shutdown();
	initialized = false;
	ModernGL::LogCounters counters = ModernGL::SokolLogCounters();
	if (service.Verbose() || counters.errors || counters.panics) { service.PrintDelayed("ModernBackend::Shutdown: " + ModernGL::SokolLogSummary()); }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void ModernBackend::MakeShaders()
{
	const STDstring version = "#version 410\n";
	STDstring meshVertex = version + vertexUniformsGLSL + InstanceAttributesGLSL(5) + meshVertexGLSL;
	STDstring meshFragment = version + fragmentCommonGLSL + shadowGLSL + meshFragmentGLSL;
	STDstring texturedFragment = version + fragmentCommonGLSL + shadowGLSL + texturedFragmentGLSL;
	STDstring shadowFragment = version + fragmentCommonGLSL + shadowFragmentGLSL;
	STDstring lineVertex = version + vertexUniformsGLSL + InstanceAttributesGLSL(3) + lineVertexGLSL;
	STDstring lineFragment = version + fragmentCommonGLSL + lineFragmentGLSL;
	STDstring textVertex = version + vertexUniformsGLSL + textVertexGLSL;
	STDstring textFragment = version + fragmentCommonGLSL + textFragmentGLSL;
	STDstring idFragment = version + fragmentCommonGLSL + idFragmentGLSL;
	STDstring textIdFragment = version + fragmentCommonGLSL + textIdFragmentGLSL;
	STDstring overlayVertex = version + vertexUniformsGLSL + overlayVertexGLSL;

	//the vertex block of every shader; the fragment block of the scene shaders
	auto VertexBlock = [](sg_shader_desc& desc)
	{
		desc.uniform_blocks[0].stage = SG_SHADERSTAGE_VERTEX;
		desc.uniform_blocks[0].size = sizeof(VertexUniforms);
		desc.uniform_blocks[0].layout = SG_UNIFORMLAYOUT_STD140;
		desc.uniform_blocks[0].glsl_uniforms[0] = { SG_UNIFORMTYPE_MAT4, 0, "projection" };
		desc.uniform_blocks[0].glsl_uniforms[1] = { SG_UNIFORMTYPE_MAT4, 0, "modelView" };
		desc.uniform_blocks[0].glsl_uniforms[2] = { SG_UNIFORMTYPE_FLOAT4, 0, "viewportInfo" };
	};
	auto SceneShaderDesc = [&VertexBlock](const STDstring& vertex, const STDstring& fragment, int attributes, const char* label)
	{
		sg_shader_desc desc{};
		desc.vertex_func.source = vertex.c_str();
		desc.fragment_func.source = fragment.c_str();
		for (int i = 0; i < attributes; i++) { desc.attrs[i].base_type = SG_SHADERATTRBASETYPE_FLOAT; }
		VertexBlock(desc);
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
		desc.uniform_blocks[1].glsl_uniforms[8] = { SG_UNIFORMTYPE_FLOAT4, 0, "clipPlane" };
		desc.uniform_blocks[1].glsl_uniforms[9] = { SG_UNIFORMTYPE_FLOAT4, 7, "contourColors" };
		desc.uniform_blocks[1].glsl_uniforms[10] = { SG_UNIFORMTYPE_MAT4, MAX_LIGHTS_GLFW, "lightMatrix" };
		desc.uniform_blocks[1].glsl_uniforms[11] = { SG_UNIFORMTYPE_FLOAT4, MAX_LIGHTS_GLFW, "shadowParams" };
		desc.label = label;
		return desc;
	};
	//the shadow maps at the view slots 1-4 with the comparison sampler at slot 1 (slot 0 is the scene texture)
	auto WithShadowMaps = [](sg_shader_desc& desc)
	{
		const char* names[MAX_LIGHTS_GLFW] = { "shadowMap0", "shadowMap1", "shadowMap2", "shadowMap3" };
		desc.samplers[1].stage = SG_SHADERSTAGE_FRAGMENT;
		desc.samplers[1].sampler_type = SG_SAMPLERTYPE_COMPARISON;
		for (int i = 0; i < MAX_LIGHTS_GLFW; i++)
		{
			desc.views[1 + i].texture.stage = SG_SHADERSTAGE_FRAGMENT;
			desc.views[1 + i].texture.image_type = SG_IMAGETYPE_2D;
			desc.views[1 + i].texture.sample_type = SG_IMAGESAMPLETYPE_DEPTH;
			desc.texture_sampler_pairs[1 + i].stage = SG_SHADERSTAGE_FRAGMENT;
			desc.texture_sampler_pairs[1 + i].view_slot = 1 + i;
			desc.texture_sampler_pairs[1 + i].sampler_slot = 1;
			desc.texture_sampler_pairs[1 + i].glsl_name = names[i];
		}
	};
	auto WithTexture = [](sg_shader_desc& desc, const char* glslName)
	{
		desc.views[0].texture.stage = SG_SHADERSTAGE_FRAGMENT;
		desc.views[0].texture.image_type = SG_IMAGETYPE_2D;
		desc.views[0].texture.sample_type = SG_IMAGESAMPLETYPE_FLOAT;
		desc.samplers[0].stage = SG_SHADERSTAGE_FRAGMENT;
		desc.samplers[0].sampler_type = SG_SAMPLERTYPE_FILTERING;
		desc.texture_sampler_pairs[0].stage = SG_SHADERSTAGE_FRAGMENT;
		desc.texture_sampler_pairs[0].view_slot = 0;
		desc.texture_sampler_pairs[0].sampler_slot = 0;
		desc.texture_sampler_pairs[0].glsl_name = glslName;
	};
	{
		sg_shader_desc desc = SceneShaderDesc(meshVertex, meshFragment, 13, "mesh-shader");
		WithShadowMaps(desc);
		meshShader = sg_make_shader(&desc);
	}
	{
		sg_shader_desc desc = SceneShaderDesc(meshVertex, texturedFragment, 13, "textured-shader");
		WithTexture(desc, "sceneTexture");
		WithShadowMaps(desc);
		texturedShader = sg_make_shader(&desc);
	}
	{
		sg_shader_desc desc = SceneShaderDesc(meshVertex, shadowFragment, 13, "mesh-shadow-shader");
		meshShadowShader = sg_make_shader(&desc);
	}
	{
		sg_shader_desc desc = SceneShaderDesc(lineVertex, lineFragment, 11, "line-shader");
		lineShader = sg_make_shader(&desc);
	}
	{
		sg_shader_desc desc = SceneShaderDesc(textVertex, textFragment, 5, "text-shader");
		WithTexture(desc, "fontAtlas");
		textShader = sg_make_shader(&desc);
	}
	{
		sg_shader_desc desc = SceneShaderDesc(meshVertex, idFragment, 13, "mesh-id-shader");
		meshIdShader = sg_make_shader(&desc);
	}
	{
		sg_shader_desc desc = SceneShaderDesc(lineVertex, idFragment, 11, "line-id-shader");
		lineIdShader = sg_make_shader(&desc);
	}
	{
		sg_shader_desc desc = SceneShaderDesc(textVertex, textIdFragment, 5, "text-id-shader");
		WithTexture(desc, "fontAtlas");
		textIdShader = sg_make_shader(&desc);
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
	{
		sg_shader_desc desc{};
		desc.vertex_func.source = overlayVertex.c_str();
		desc.fragment_func.source = overlayFragmentGLSL;
		for (int i = 0; i < 3; i++) { desc.attrs[i].base_type = SG_SHADERATTRBASETYPE_FLOAT; }
		VertexBlock(desc);
		WithTexture(desc, "overlayTexture");
		desc.label = "overlay-shader";
		overlayShader = sg_make_shader(&desc);
	}
}

void ModernBackend::MakePipelines(PipelineSet& set, int mode)
{
	const bool forIdPass = mode == 1;
	const bool forShadowPass = mode == 2;
	//the target: the swapchain with blending, the ID target without, or the depth of a shadow map alone
	auto Target = [this, forIdPass, forShadowPass](sg_pipeline_desc& desc)
	{
		desc.depth.compare = SG_COMPAREFUNC_LESS_EQUAL;
		desc.depth.write_enabled = true;
		desc.sample_count = (forIdPass || forShadowPass) ? 1 : sampleCount;
		desc.cull_mode = SG_CULLMODE_NONE;
		desc.face_winding = SG_FACEWINDING_CCW;
		if (forShadowPass)
		{
			desc.depth.pixel_format = SG_PIXELFORMAT_DEPTH;
			desc.color_count = 0; //depth only
			desc.depth.bias = 2.f; //against the acne of a face shadowing itself
			desc.depth.bias_slope_scale = 3.f;
			return;
		}
		desc.depth.pixel_format = SG_PIXELFORMAT_DEPTH_STENCIL;
		desc.color_count = 1;
		desc.colors[0].pixel_format = forIdPass ? SG_PIXELFORMAT_RGBA32UI : SG_PIXELFORMAT_RGBA8;
		desc.colors[0].blend.enabled = !forIdPass;
		desc.colors[0].blend.src_factor_rgb = SG_BLENDFACTOR_SRC_ALPHA;
		desc.colors[0].blend.dst_factor_rgb = SG_BLENDFACTOR_ONE_MINUS_SRC_ALPHA;
		desc.colors[0].blend.src_factor_alpha = SG_BLENDFACTOR_ONE;
		desc.colors[0].blend.dst_factor_alpha = SG_BLENDFACTOR_ONE_MINUS_SRC_ALPHA;
	};
	//the instance attributes in buffer 1, from attribute instanceBase on
	auto Instanced = [](sg_pipeline_desc& desc, int instanceBase)
	{
		desc.layout.buffers[1].stride = sizeof(InstanceData);
		desc.layout.buffers[1].step_func = SG_VERTEXSTEP_PER_INSTANCE;
		for (int i = 0; i < 8; i++) { desc.layout.attrs[instanceBase + i] = { 1, i * 16, SG_VERTEXFORMAT_FLOAT4 }; }
	};
	{
		sg_pipeline_desc desc{};
		desc.shader = forShadowPass ? meshShadowShader : (forIdPass ? meshIdShader : meshShader);
		desc.label = forShadowPass ? "mesh-shadow-pipeline" : (forIdPass ? "mesh-id-pipeline" : "mesh-pipeline");
		Target(desc);
		desc.layout.buffers[0].stride = sizeof(MeshVertex);
		desc.layout.attrs[0] = { 0, 0, SG_VERTEXFORMAT_FLOAT3 };
		desc.layout.attrs[1] = { 0, 12, SG_VERTEXFORMAT_FLOAT3 };
		desc.layout.attrs[2] = { 0, 24, SG_VERTEXFORMAT_FLOAT4 };
		desc.layout.attrs[3] = { 0, 0, SG_VERTEXFORMAT_FLOAT2 }; //unused by the shader, bound to the position
		desc.layout.attrs[4] = { 0, 40, SG_VERTEXFORMAT_FLOAT2 };
		Instanced(desc, 5);
		if (!forShadowPass)
		{
			desc.depth.bias = 1.f; //the faces behind their edges and lines, as glPolygonOffset of the legacy renderer
			desc.depth.bias_slope_scale = 1.f;
		}
		set.mesh = sg_make_pipeline(&desc);
	}
	{
		sg_pipeline_desc desc{};
		desc.shader = forShadowPass ? meshShadowShader : (forIdPass ? meshIdShader : texturedShader);
		desc.label = forShadowPass ? "textured-shadow-pipeline" : (forIdPass ? "textured-id-pipeline" : "textured-pipeline");
		Target(desc);
		desc.layout.buffers[0].stride = sizeof(TexturedVertex);
		desc.layout.attrs[0] = { 0, 0, SG_VERTEXFORMAT_FLOAT3 };
		desc.layout.attrs[1] = { 0, 12, SG_VERTEXFORMAT_FLOAT3 };
		desc.layout.attrs[2] = { 0, 24, SG_VERTEXFORMAT_FLOAT4 };
		desc.layout.attrs[3] = { 0, 40, SG_VERTEXFORMAT_FLOAT2 };
		desc.layout.attrs[4] = { 0, 48, SG_VERTEXFORMAT_FLOAT2 };
		Instanced(desc, 5);
		if (!forShadowPass)
		{
			desc.depth.bias = 1.f;
			desc.depth.bias_slope_scale = 1.f;
		}
		set.textured = sg_make_pipeline(&desc);
	}
	if (forShadowPass) { return; } //no lines or texts in a shadow map
	{
		sg_pipeline_desc desc{};
		desc.shader = forIdPass ? lineIdShader : lineShader;
		desc.label = forIdPass ? "line-id-pipeline" : "line-pipeline";
		Target(desc);
		desc.primitive_type = SG_PRIMITIVETYPE_LINES;
		desc.layout.buffers[0].stride = sizeof(LineVertex);
		desc.layout.attrs[0] = { 0, 0, SG_VERTEXFORMAT_FLOAT3 };
		desc.layout.attrs[1] = { 0, 12, SG_VERTEXFORMAT_FLOAT4 };
		desc.layout.attrs[2] = { 0, 28, SG_VERTEXFORMAT_FLOAT2 };
		Instanced(desc, 3);
		set.line = sg_make_pipeline(&desc);
	}
	{
		sg_pipeline_desc desc{};
		desc.shader = forIdPass ? textIdShader : textShader;
		desc.label = forIdPass ? "text-id-pipeline" : "text-pipeline";
		Target(desc);
		desc.depth.write_enabled = forIdPass; //the texts of the frame do not hide each other
		desc.layout.buffers[0].stride = sizeof(TextVertex);
		desc.layout.attrs[0] = { 0, 0, SG_VERTEXFORMAT_FLOAT3 };
		desc.layout.attrs[1] = { 0, 12, SG_VERTEXFORMAT_FLOAT3 };
		desc.layout.attrs[2] = { 0, 24, SG_VERTEXFORMAT_FLOAT2 };
		desc.layout.attrs[3] = { 0, 32, SG_VERTEXFORMAT_FLOAT4 };
		desc.layout.attrs[4] = { 0, 48, SG_VERTEXFORMAT_FLOAT2 };
		set.text = sg_make_pipeline(&desc);
		desc.primitive_type = SG_PRIMITIVETYPE_LINES; //the line glyphs: the same shader with u < 0, the color alone
		desc.label = forIdPass ? "text-line-id-pipeline" : "text-line-pipeline";
		set.textLine = sg_make_pipeline(&desc);
	}
	if (forIdPass) { return; }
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
	for (int lines = 0; lines < 2; lines++) //the pixel overlay: over everything, blended
	{
		sg_pipeline_desc desc{};
		desc.shader = overlayShader;
		Target(desc);
		desc.depth.compare = SG_COMPAREFUNC_ALWAYS;
		desc.depth.write_enabled = false;
		desc.primitive_type = lines ? SG_PRIMITIVETYPE_LINES : SG_PRIMITIVETYPE_TRIANGLES;
		desc.layout.buffers[0].stride = sizeof(OverlayVertex);
		desc.layout.attrs[0] = { 0, 0, SG_VERTEXFORMAT_FLOAT2 };
		desc.layout.attrs[1] = { 0, 8, SG_VERTEXFORMAT_FLOAT2 };
		desc.layout.attrs[2] = { 0, 16, SG_VERTEXFORMAT_FLOAT4 };
		desc.label = lines ? "overlay-line-pipeline" : "overlay-pipeline";
		(lines ? overlayLinePipeline : overlayPipeline) = sg_make_pipeline(&desc);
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
				v.itemID[0] = v.itemID[1] = 0.f;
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

//! the atlas of the bitmap font of the legacy backend (made before this backend): the characters in a grid, each in
//! its cell of characterByteWidth * 8 pixels, white with the glyph in the alpha
void ModernBackend::MakeFontAtlas()
{
	BitmapFont& font = service.glBackend.bitmapFont;
	fontCellWidth = (int)font.characterByteWidth * 8;
	fontCellHeight = (int)font.characterHeight;
	const int rows = ((int)font.nCharacters + fontColumns - 1) / fontColumns;
	fontAtlasWidth = fontColumns * fontCellWidth;
	fontAtlasHeight = rows * fontCellHeight;
	std::vector<unsigned char> rgba((size_t)fontAtlasWidth * fontAtlasHeight * 4, 0);
	for (guint iChar = 0; iChar < font.nCharacters; iChar++)
	{
		gchar* character = font.GetRGBAFontCharacter(iChar, true);
		const int col = (int)iChar % fontColumns;
		const int row = (int)iChar / fontColumns;
		for (int y = 0; y < fontCellHeight; y++)
		{
			memcpy(&rgba[(((size_t)row * fontCellHeight + y) * fontAtlasWidth + (size_t)col * fontCellWidth) * 4],
				character + (size_t)y * fontCellWidth * 4, (size_t)fontCellWidth * 4);
		}
		delete[] character;
	}
	sg_image_desc imageDesc{};
	imageDesc.width = fontAtlasWidth;
	imageDesc.height = fontAtlasHeight;
	imageDesc.pixel_format = SG_PIXELFORMAT_RGBA8;
	imageDesc.data.ptr = rgba.data();
	imageDesc.data.size = rgba.size();
	imageDesc.label = "font-atlas";
	fontImage = sg_make_image(&imageDesc);
	sg_view_desc viewDesc{};
	viewDesc.texture.image = fontImage;
	fontView = sg_make_view(&viewDesc);
	sg_sampler_desc samplerDesc{};
	samplerDesc.min_filter = SG_FILTER_LINEAR; //linear gives nicer results than nearest, as the legacy renderer found
	samplerDesc.mag_filter = SG_FILTER_LINEAR;
	samplerDesc.wrap_u = SG_WRAP_CLAMP_TO_EDGE;
	samplerDesc.wrap_v = SG_WRAP_CLAMP_TO_EDGE;
	fontSampler = sg_make_sampler(&samplerDesc);
}

void ModernBackend::EnsureIdTarget(int width, int height)
{
	if (idTarget.width == width && idTarget.height == height && idTarget.color.id != 0) { return; }
	ReleaseIdTarget();
	sg_image_desc colorDesc{};
	colorDesc.usage.color_attachment = true;
	colorDesc.width = width;
	colorDesc.height = height;
	colorDesc.pixel_format = SG_PIXELFORMAT_RGBA32UI;
	colorDesc.sample_count = 1;
	colorDesc.label = "id-target";
	idTarget.color = sg_make_image(&colorDesc);
	sg_image_desc depthDesc{};
	depthDesc.usage.depth_stencil_attachment = true;
	depthDesc.width = width;
	depthDesc.height = height;
	depthDesc.pixel_format = SG_PIXELFORMAT_DEPTH_STENCIL;
	depthDesc.sample_count = 1;
	depthDesc.label = "id-depth";
	idTarget.depth = sg_make_image(&depthDesc);
	sg_view_desc colorView{};
	colorView.color_attachment.image = idTarget.color;
	idTarget.colorView = sg_make_view(&colorView);
	sg_view_desc depthView{};
	depthView.depth_stencil_attachment.image = idTarget.depth;
	idTarget.depthView = sg_make_view(&depthView);
	idTarget.width = width;
	idTarget.height = height;
}

void ModernBackend::ReleaseIdTarget()
{
	if (idTarget.colorView.id) { sg_destroy_view(idTarget.colorView); }
	if (idTarget.depthView.id) { sg_destroy_view(idTarget.depthView); }
	if (idTarget.color.id) { sg_destroy_image(idTarget.color); }
	if (idTarget.depth.id) { sg_destroy_image(idTarget.depth); }
	idTarget = IdTarget{};
}

void ModernBackend::EnsureShadowMap(Index lightID, int size)
{
	ShadowMap& map = shadowMaps[lightID];
	if (map.size == size && map.image.id != 0) { return; }
	if (map.attachmentView.id) { sg_destroy_view(map.attachmentView); }
	if (map.textureView.id) { sg_destroy_view(map.textureView); }
	if (map.image.id) { sg_destroy_image(map.image); }
	map = ShadowMap{};
	sg_image_desc imageDesc{};
	imageDesc.usage.depth_stencil_attachment = true;
	imageDesc.width = size;
	imageDesc.height = size;
	imageDesc.pixel_format = SG_PIXELFORMAT_DEPTH;
	imageDesc.sample_count = 1;
	imageDesc.label = "shadow-map";
	map.image = sg_make_image(&imageDesc);
	sg_view_desc attachmentDesc{};
	attachmentDesc.depth_stencil_attachment.image = map.image;
	map.attachmentView = sg_make_view(&attachmentDesc);
	sg_view_desc textureDesc{};
	textureDesc.texture.image = map.image;
	map.textureView = sg_make_view(&textureDesc);
	map.size = size;
}

void ModernBackend::ReleaseShadowMaps()
{
	for (ShadowMap& map : shadowMaps)
	{
		if (map.attachmentView.id) { sg_destroy_view(map.attachmentView); }
		if (map.textureView.id) { sg_destroy_view(map.textureView); }
		if (map.image.id) { sg_destroy_image(map.image); }
		map = ShadowMap{};
	}
}

void ModernBackend::EnsureImageTarget(int width, int height)
{
	if (imageTarget.width == width && imageTarget.height == height && imageTarget.color.id != 0) { return; }
	ReleaseImageTarget();
	sg_image_desc colorDesc{};
	colorDesc.usage.color_attachment = true;
	colorDesc.width = width;
	colorDesc.height = height;
	colorDesc.pixel_format = SG_PIXELFORMAT_RGBA8;
	colorDesc.sample_count = sampleCount;
	colorDesc.label = "image-color";
	imageTarget.color = sg_make_image(&colorDesc);
	sg_view_desc colorView{};
	colorView.color_attachment.image = imageTarget.color;
	imageTarget.colorView = sg_make_view(&colorView);
	if (sampleCount > 1) //the multisampled color is resolved into a plain image, which is read back
	{
		sg_image_desc resolveDesc = colorDesc;
		resolveDesc.usage = sg_image_usage{};
		resolveDesc.usage.resolve_attachment = true;
		resolveDesc.sample_count = 1;
		resolveDesc.label = "image-resolve";
		imageTarget.resolve = sg_make_image(&resolveDesc);
		sg_view_desc resolveView{};
		resolveView.resolve_attachment.image = imageTarget.resolve;
		imageTarget.resolveView = sg_make_view(&resolveView);
	}
	sg_image_desc depthDesc{};
	depthDesc.usage.depth_stencil_attachment = true;
	depthDesc.width = width;
	depthDesc.height = height;
	depthDesc.pixel_format = SG_PIXELFORMAT_DEPTH_STENCIL;
	depthDesc.sample_count = sampleCount;
	depthDesc.label = "image-depth";
	imageTarget.depth = sg_make_image(&depthDesc);
	sg_view_desc depthView{};
	depthView.depth_stencil_attachment.image = imageTarget.depth;
	imageTarget.depthView = sg_make_view(&depthView);
	imageTarget.width = width;
	imageTarget.height = height;
}

void ModernBackend::ReleaseImageTarget()
{
	for (sg_view* view : { &imageTarget.colorView, &imageTarget.resolveView, &imageTarget.depthView }) { if (view->id) { sg_destroy_view(*view); } }
	for (sg_image* image : { &imageTarget.color, &imageTarget.resolve, &imageTarget.depth }) { if (image->id) { sg_destroy_image(*image); } }
	imageTarget = ImageTarget{};
}

sg_pass ModernBackend::FramePass(int width, int height, bool clear)
{
	sg_pass pass{};
	const sg_load_action load = clear ? SG_LOADACTION_CLEAR : SG_LOADACTION_LOAD;
	const Float4& bg = visSettings->general.backgroundColor;
	pass.action.colors[0].load_action = load;
	pass.action.colors[0].clear_value = { bg[0], bg[1], bg[2], bg[3] };
	pass.action.depth.load_action = load;
	pass.action.depth.clear_value = 1.f;
	pass.action.stencil.load_action = load;
	if (imageTarget.active)
	{
		pass.attachments.colors[0] = imageTarget.colorView;
		pass.attachments.resolves[0] = imageTarget.resolveView;
		pass.attachments.depth_stencil = imageTarget.depthView;
		pass.label = "image-pass";
		return pass;
	}
	pass.swapchain.width = width;
	pass.swapchain.height = height;
	pass.swapchain.sample_count = sampleCount;
	pass.swapchain.color_format = SG_PIXELFORMAT_RGBA8;
	pass.swapchain.depth_format = SG_PIXELFORMAT_DEPTH_STENCIL;
	pass.swapchain.gl.framebuffer = 0;
	return pass;
}

void ModernBackend::BindShadowMaps(sg_bindings& bindings) const
{
	if (pipelines != &framePipelines) { return; } //the ID and shadow shaders have no shadow maps
	for (Index lightID = 0; lightID < MAX_LIGHTS_GLFW; lightID++) { bindings.views[1 + lightID] = shadowMaps[lightID].textureView; }
	bindings.samplers[1] = shadowSampler;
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
			v.itemID[0] = v.itemID[1] = 0.f; //the itemID is the instance's
			triangleScratch.push_back(v);
			if (!(trig.hiddenEdges & (1 << i))) //the edge from point i
			{
				LineVertex l0, l1;
				for (Index k = 0; k < 3; k++) { l0.position[k] = trig.points[i][k]; l1.position[k] = trig.points[(i + 1) % 3][k]; }
				SetFloat4(l0.color, EXUvis::white);
				SetFloat4(l1.color, EXUvis::white);
				l0.itemID[0] = l0.itemID[1] = l1.itemID[0] = l1.itemID[1] = 0.f;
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
//the camera, the lights, the highlight and the clipping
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
	for (Index k = 0; k < 4; k++) { u.options[k] = -1.f; u.clipPlane[k] = 0.f; }
	u.options[2] = 0.f;
	for (Index lightID = 0; lightID < MAX_LIGHTS_GLFW; lightID++) { for (Index k = 0; k < 4; k++) { u.shadowParams[lightID][k] = 0.f; } } //no shadow until RenderShadowMaps
	const VSettingsContourAdvanced& contour = visSettings->contour.advanced;
	SetFloat4(u.contourColors[0], contour.contourColor0);
	SetFloat4(u.contourColors[1], contour.contourColor1);
	SetFloat4(u.contourColors[2], contour.contourColor2);
	SetFloat4(u.contourColors[3], contour.contourColor3);
	SetFloat4(u.contourColors[4], contour.contourColor4);
	SetFloat4(u.contourColors[5], contour.contourColorMin);
	SetFloat4(u.contourColors[6], contour.contourColorMax);
}

//! as LegacyGLBackend::RenderGraphicsData takes the highlight: the item of interactive.highlightItem*, or the item
//! selected with the mouse while its highlight lasts; the colors for faces, and brighter and dimmer ones for lines
//! and texts
void ModernBackend::SetHighlight()
{
	const VSettingsInteractive& interactive = visSettings->interactive;
	highlightColor = interactive.advanced.highlightColor;
	otherColor = interactive.advanced.highlightOtherColor;
	highlightColor2 = highlightColor;
	otherColor2 = otherColor;
	Index highlightIndex = interactive.highlightItemIndex;
	ItemType highlightType = interactive.highlightItemType;
	Index highlightMbsNumber = interactive.highlightMbsNumber;
	SelectionState& selection = service.selection;
	if (interactive.advanced.selectionHighlights && selection.highlightIndex != EXUstd::InvalidIndex)
	{
		if (selection.highlightTimeout != 0. && selection.highlightTimeout < EXUstd::GetTimeInSeconds())
		{
			selection.highlightIndex = EXUstd::InvalidIndex; //from now on, no further highlighting
		}
		else
		{
			highlightIndex = selection.highlightIndex;
			highlightType = selection.highlightType;
			highlightMbsNumber = selection.highlightMbsNumber;
		}
	}
	highlightID = Index2ItemID(highlightIndex, highlightType, highlightMbsNumber);
	highlight = (highlightIndex >= 0 && highlightType != ItemType::_None);
	if (highlight)
	{
		highlightColor2 = Float4({ EXUstd::Minimum(1.f, highlightColor[0] * 1.2f), EXUstd::Minimum(1.f, highlightColor[1] * 1.2f),
			EXUstd::Minimum(1.f, highlightColor[2] * 1.2f), highlightColor[3] });
		otherColor2 = Float4({ otherColor[0] * 0.5f, otherColor[1] * 0.5f, otherColor[2] * 0.5f, EXUstd::Minimum(0.8f, otherColor[3] * 1.5f) });
	}
}

void ModernBackend::SetClipping(Index viewID)
{
	const VSettingsView& settingsView = GetSettingsView(viewID, *visSettings);
	Float3 normal = settingsView.camera.clippingPlaneNormal;
	const bool useClipping = !(normal == 0);
	fragmentUniforms.options[2] = useClipping ? 1.f : 0.f;
	if (!useClipping) { return; }
	normal.NormalizeSafe(); //the legacy renderer normalizes the setting with a message; the cut is the same
	for (Index k = 0; k < 3; k++) { fragmentUniforms.clipPlane[k] = normal[k]; }
	fragmentUniforms.clipPlane[3] = settingsView.camera.clippingPlaneDistance;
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
void ModernBackend::SetItemID(float* target, Index itemID)
{
	const unsigned int id = itemID < 0 ? 0u : (unsigned int)itemID;
	target[0] = (float)(id & 0xFFFFu);
	target[1] = (float)((id >> 16) & 0xFFFFu);
}

void ModernBackend::FillInstance(const GLInstance& instance, InstanceData& data) const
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
	if (highlight)
	{
		SetFloat4(data.color, fillEdges ? LineColor(instance.itemID, instance.color) : FaceColor(instance.itemID, instance.color));
		data.params[0] = 1.f;
	}
	else
	{
		SetFloat4(data.color, instance.color);
		data.params[0] = instance.applyColor ? 1.f : 0.f;
	}
	SetItemID(&data.params[1], instance.itemID);
	data.params[3] = 1.f;
}

void ModernBackend::FillSphereInstance(const GLSphere& sphere, InstanceData& data) const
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
	SetFloat4(data.color, LineColor(sphere.itemID, sphere.color)); //the legacy renderer colors a highlighted sphere as a line
	data.params[0] = 1.f;
	SetItemID(&data.params[1], sphere.itemID);
	data.params[3] = 1.f;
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
			SetFloat4(v.color, FaceColor(trig.itemID, trig.colors[i]));
			SetItemID(v.itemID, trig.itemID);
			triangleScratch.push_back(v);
		}
	}
}

template<class TTriangle>
void ModernBackend::AppendEdges(const ResizableArray<TTriangle>& triangles, bool faceEdges, bool meshEdges, const Float4& edgeColor)
{
	for (const TTriangle& trig : triangles)
	{
		if (!(trig.isFiniteElement ? meshEdges : faceEdges)) { continue; }
		const Float4 color = (highlight && trig.itemID == highlightID) ? highlightColor : edgeColor;
		for (Index i = 0; i < 3; i++)
		{
			if (trig.hiddenEdges & (1 << i)) { continue; }
			LineVertex l0, l1;
			for (Index k = 0; k < 3; k++) { l0.position[k] = trig.points[i][k]; l1.position[k] = trig.points[(i + 1) % 3][k]; }
			SetFloat4(l0.color, color);
			SetFloat4(l1.color, color);
			SetItemID(l0.itemID, trig.itemID);
			SetItemID(l1.itemID, trig.itemID);
			lineScratch.push_back(l0);
			lineScratch.push_back(l1);
		}
	}
}

void ModernBackend::AppendLines(const ResizableArray<GLLine>& lines, float offsetZ)
{
	for (const GLLine& line : lines)
	{
		LineVertex l0, l1;
		for (Index k = 0; k < 3; k++) { l0.position[k] = line.point1[k]; l1.position[k] = line.point2[k]; }
		l0.position[2] += offsetZ;
		l1.position[2] += offsetZ;
		SetFloat4(l0.color, LineColor(line.itemID, line.color1));
		SetFloat4(l1.color, LineColor(line.itemID, line.color2));
		SetItemID(l0.itemID, line.itemID);
		SetItemID(l1.itemID, line.itemID);
		lineScratch.push_back(l0);
		lineScratch.push_back(l1);
	}
}

template<class TEmit>
void ModernBackend::LayoutText(const char* text, float scale, TEmit&& emit)
{
	BitmapFont& font = service.glBackend.bitmapFont;
	const float w = (float)font.characterWidth * scale;
	const float h = (float)font.characterHeight * scale;
	guint index = 0;
	int column = 0;
	float lineOffset = 0.f;
	gchar c = font.GetUnicodeCharacterFromUTF8(text, index);
	while (c != 0)
	{
		if (c == (gchar)'\n') { column = 0; lineOffset -= h; }
		else
		{
			const guint iChar = ((guint)c >= font.characterOffset && (guint)c < font.nCharacters + font.characterOffset) ? (guint)c - font.characterOffset : 0;
			const int col = (int)iChar % fontColumns;
			const int row = (int)iChar / fontColumns;
			//0.001 of the cell at both sides against the artifacts of the interpolation, as the legacy renderer does
			const float u0 = ((float)col * fontCellWidth + 0.001f * fontCellWidth) / (float)fontAtlasWidth;
			const float u1 = ((float)col * fontCellWidth + (float)font.characterWidth - 0.001f * fontCellWidth) / (float)fontAtlasWidth;
			const float v0 = ((float)row * fontCellHeight) / (float)fontAtlasHeight;
			const float v1 = ((float)(row + 1) * fontCellHeight) / (float)fontAtlasHeight;
			emit((float)column * w, lineOffset, (float)column * w + w, lineOffset + h, u0, v0, u1, v1);
			column++;
		}
		c = font.GetUnicodeCharacterFromUTF8(text, index);
	}
}

void ModernBackend::AppendText(const char* text, const Float3& anchor, float fontSize, float zoom, float windowHeight,
	float offsetX, float offsetY, float offsetZ, Float4 color, bool transparent, Index itemID)
{
	if (!visSettings->general.useBitmapText)
	{
		//the line glyphs of OpenGLText::DrawString: a character 0.5 wide and 1 high at scale 1, 0.7 per column and
		//1.4 per line, the strokes of GetCharacterLines scaled by 1/4; the vertices as the corners of the bitmap
		//cells, the anchor moved in eye coordinates; no background, the color as given
		const float scale = 2.f * fontSize * zoom / windowHeight;
		const Float3 offset({ 0.7f * scale * offsetX, 1.4f * scale * offsetY, offsetZ });
		auto Vertex = [&](float x, float y)
		{
			TextVertex v;
			for (Index k = 0; k < 3; k++) { v.anchor[k] = anchor[k]; v.offset[k] = offset[k]; }
			v.offset[0] += x;
			v.offset[1] += y;
			v.uv[0] = v.uv[1] = -1.f;
			SetFloat4(v.color, color);
			SetItemID(v.itemID, itemID);
			return v;
		};
		OpenGLText::Vec lines;
		bool broken = false;
		Index line = 0, column = 0;
		for (Index i = 0; text[i] != (char)0; i++)
		{
			if (text[i] == '\n') { line++; column = 0; continue; }
			OpenGLText::GetCharacterLines(text[i], lines, broken);
			const Index nPoints = lines.NumberOfItems() / 2;
			if (!broken && nPoints < 2) { column++; continue; } //a space
			for (Index j = 0; j < nPoints; j++)
			{
				const float x = scale * 0.25f * (float)lines[2 * j] + (float)column * 0.7f * scale;
				const float y = scale * 0.25f * (float)lines[2 * j + 1] - (float)line * 1.4f * scale;
				if (broken) //pairs of points
				{
					textLineScratch.push_back(Vertex(x, y));
				}
				else if (j > 0) //a strip: every point after the first closes a segment and opens the next
				{
					textLineScratch.push_back(Vertex(x, y));
					if (j + 1 < nPoints) { textLineScratch.push_back(Vertex(x, y)); }
				}
				else { textLineScratch.push_back(Vertex(x, y)); }
			}
			if (broken && (nPoints % 2) != 0) { textLineScratch.pop_back(); } //an odd point has no partner
			column++;
		}
		return;
	}
	const BitmapFont& font = service.glBackend.bitmapFont;
	const float scale = 2.f * fontSize * zoom / (windowHeight * (float)font.fontSize);
	const Float3 offset({ scale * (float)font.characterWidth * offsetX, scale * (float)font.characterHeight * offsetY, offsetZ });
	if (!transparent) //very dark colors are not visible on the background cell, as the legacy renderer brightens them
	{
		float avColor = 3.f * (color[0] + color[1] + color[2]);
		if (avColor < 0.5f)
		{
			for (Index k = 0; k < 3; k++) { color[k] = EXUstd::Minimum(1.f, color[k] + 1.f - avColor); }
		}
	}
	auto Quad = [&](float x0, float y0, float x1, float y1, float u0, float v0, float u1, float v1, const Float4& c)
	{
		const float corners[6][4] = { {x0, y0, u0, v0}, {x1, y0, u1, v0}, {x1, y1, u1, v1}, {x0, y0, u0, v0}, {x1, y1, u1, v1}, {x0, y1, u0, v1} };
		for (int i = 0; i < 6; i++)
		{
			TextVertex v;
			for (Index k = 0; k < 3; k++) { v.anchor[k] = anchor[k]; v.offset[k] = offset[k]; }
			v.offset[0] += corners[i][0];
			v.offset[1] += corners[i][1];
			v.uv[0] = corners[i][2];
			v.uv[1] = corners[i][3];
			SetFloat4(v.color, c);
			SetItemID(v.itemID, itemID);
			textScratch.push_back(v);
		}
	};
	LayoutText(text, scale, [&](float x0, float y0, float x1, float y1, float u0, float v0, float u1, float v1)
	{
		if (transparent) { Quad(x0, y0, x1, y1, u0, v0, u1, v1, color); }
		else
		{
			Quad(x0, y0, x1, y1, -1.f, -1.f, -1.f, -1.f, color); //the cell in the color, the glyph black on it
			Quad(x0, y0, x1, y1, u0, v0, u1, v1, blackColor);
		}
	});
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
	if (!edges) { BindShadowMaps(bindings); }
	sg_apply_bindings(&bindings);
	sg_draw(0, vertices, (int)instances.size());
}

void ModernBackend::DrawTriangleScratch()
{
	if (triangleScratch.empty()) { return; }
	const size_t bytes = triangleScratch.size() * sizeof(MeshVertex);
	triangleStream.Reserve(triangleStream.written + bytes, "triangles");
	int offset = triangleStream.Write(triangleScratch.data(), bytes);
	sg_apply_pipeline(pipelines->mesh);
	ApplyUniforms();
	sg_bindings bindings{};
	bindings.vertex_buffers[0] = triangleStream.buffer;
	bindings.vertex_buffer_offsets[0] = offset;
	bindings.vertex_buffers[1] = identityInstance;
	BindShadowMaps(bindings);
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
	sg_apply_pipeline(pipelines->textured);
	for (const TexturedRange& range : texturedRanges)
	{
		const GpuTexture& gpuTexture = textures[range.textureID];
		fragmentUniforms.flags[3] = (gpuTexture.replace ? 2.f : 1.f) + (gpuTexture.mask ? 4.f : 0.f);
		ApplyUniforms();
		sg_bindings bindings{};
		bindings.vertex_buffers[0] = texturedStream.buffer;
		bindings.vertex_buffer_offsets[0] = offset;
		bindings.vertex_buffers[1] = identityInstance;
		if (pipelines == &framePipelines) //the ID and shadow shaders have no texture
		{
			bindings.views[0] = gpuTexture.view;
			bindings.samplers[0] = gpuTexture.sampler;
			BindShadowMaps(bindings);
		}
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
	sg_apply_pipeline(pipelines->line);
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

void ModernBackend::DrawTextScratch()
{
	for (int lines = 0; lines < 2; lines++)
	{
		std::vector<TextVertex>& scratch = lines ? textLineScratch : textScratch;
		if (scratch.empty()) { continue; }
		const size_t bytes = scratch.size() * sizeof(TextVertex);
		textStream.Reserve(textStream.written + bytes, "texts");
		int offset = textStream.Write(scratch.data(), bytes);
		sg_apply_pipeline(lines ? pipelines->textLine : pipelines->text);
		ApplyUniforms();
		sg_bindings bindings{};
		bindings.vertex_buffers[0] = textStream.buffer;
		bindings.vertex_buffer_offsets[0] = offset;
		bindings.views[0] = fontView;
		bindings.samplers[0] = fontSampler;
		sg_apply_bindings(&bindings);
		const bool textSmooth = visSettings->openGL.advanced.textLineSmooth;
		const bool lineSmooth = visSettings->openGL.advanced.lineSmooth;
		if (lines)
		{
			SetLineWidth(visSettings->openGL.advanced.textLineWidth);
			if (textSmooth != lineSmooth) { if (textSmooth) { glEnable(GL_LINE_SMOOTH); } else { glDisable(GL_LINE_SMOOTH); } }
		}
		sg_draw(0, (int)scratch.size(), 1);
		if (lines)
		{
			SetLineWidth(visSettings->openGL.lineWidth);
			if (textSmooth != lineSmooth) { if (lineSmooth) { glEnable(GL_LINE_SMOOTH); } else { glDisable(GL_LINE_SMOOTH); } }
		}
		scratch.clear();
	}
}

void ModernBackend::SetLineWidth(float width)
{
	glLineWidth(EXUstd::Maximum(width, 1.f));
}

void ModernBackend::AppendNormals(const ResizableArray<GLTriangle>& triangles)
{
	const float len = visSettings->openGL.drawNormalsLength;
	const bool faceNormals = visSettings->openGL.drawFaceNormals;
	const bool vertexNormals = visSettings->openGL.drawVertexNormals;
	Float4 faceColor = visSettings->openGL.advanced.faceNormalsColor;
	faceColor[0] += 0.5f;
	Float4 vertexColor = visSettings->openGL.advanced.vertexNormalsColor;
	vertexColor[2] += 0.5f;
	auto Segment = [&](const Float3& p0, const Float3& p1, const Float4& color, Index itemID)
	{
		LineVertex l0, l1;
		for (Index k = 0; k < 3; k++) { l0.position[k] = p0[k]; l1.position[k] = p1[k]; }
		SetFloat4(l0.color, color);
		SetFloat4(l1.color, color);
		SetItemID(l0.itemID, itemID);
		SetItemID(l1.itemID, itemID);
		lineScratch.push_back(l0);
		lineScratch.push_back(l1);
	};
	for (const GLTriangle& trig : triangles)
	{
		if (faceNormals)
		{
			const Float3 mid = (trig.points[0] + trig.points[1] + trig.points[2]) * (1.f / 3.f);
			Segment(mid, mid + len * EGeometry::ComputeTriangleNormalTemplate<float, std::array<Float3, 3>>(trig.points), faceColor, trig.itemID);
		}
		if (vertexNormals)
		{
			for (Index i = 0; i < 3; i++) { Segment(trig.points[i], trig.points[i] + len * trig.normals[i], vertexColor, trig.itemID); }
		}
	}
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
	//the 6-node triangles and quadratic lines are drawn as their split, made with the build or again if the settings changed
	EXUvis::SplitCurvedIfChanged(*data, *visSettings, showFaceEdges, showMeshEdges);

	//the texts before the faces of a transparent scene, so that they show through, as the legacy renderer draws them
	if (settingsView.scene.facesTransparent && !shadowPass) { DrawSystemTexts(viewID, data); }

	//the faces: the instances of every mesh, the spheres as instances of the sphere meshes, the triangles of the frame
	if (showFaces || showMeshFaces)
	{
		//the depth sorting draws the instances as their triangles, sorted with the triangles of the frame
		const bool depthSorting = visSettings->openGL.advanced.depthSorting && !shadowPass && !idPass;
		fragmentUniforms.options[0] = settingsView.scene.facesTransparent ? visSettings->openGL.faceTransparencyGlobal : -1.f;
		sg_apply_pipeline(pipelines->mesh);
		ApplyUniforms();
		if (showFaces && !depthSorting)
		{
			//the instances grouped by mesh, in the order of the first instance of each mesh: one draw per mesh
			fillEdges = false;
			GroupInstances(*data);
			for (const InstanceGroup& group : instanceGroups)
			{
				const GpuMesh& gpuMesh = GpuMeshOf(*group.first);
				DrawInstances(gpuMesh, false, group.instances);
			}
		}
		if (showFaces && depthSorting && !data->glInstances.empty())
		{
			EXUvis::FlattenInstancesIfNeeded(*data);
			AppendTriangles(data->instanceTriangles, showFaces, showMeshFaces);
		}
		if (showFaces)
		{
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
		const bool useTextures = visSettings->openGL.showTextures && !shadowPass; //a shadow map needs the depth alone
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
					SetFloat4(v.color, FaceColor(trig.itemID, trig.colors[i]));
					SetItemID(v.itemID, trig.itemID);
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
				SetFloat4(v.color, FaceColor(trig.itemID, trig.colors[i]));
				v.uv[0] = trig.textureCoordinates[i][0];
				v.uv[1] = trig.textureCoordinates[i][1];
				SetItemID(v.itemID, trig.itemID);
				texturedScratch.push_back(v);
			}
			texturedRanges.back().vertices += 3;
		}
		if (depthSorting) { SortTriangleScratch(); }
		DrawTriangleScratch();
		DrawTexturedScratch();
		fragmentUniforms.options[0] = -1.f; //the lines and edges keep their alpha
	}
	if (shadowPass) { return; } //no lines, edges or texts in a shadow map

	//the lines: the spheres drawn as points, the circles, the lines and the split quadratic lines
	for (const GLSphere& sphere : data->glSpheres)
	{
		Index r = EXUvis::SphereResolution(sphere, *visSettings);
		if (showFaces && r >= 1 && sphere.radius > 0.f) { continue; }
		const float d = visSettings->general.pointSize;
		const Float4 color = LineColor(sphere.itemID, sphere.color);
		for (Index axis = 0; axis < 3; axis++)
		{
			LineVertex l0, l1;
			for (Index k = 0; k < 3; k++) { l0.position[k] = sphere.point[k]; l1.position[k] = sphere.point[k]; }
			l0.position[axis] += d;
			l1.position[axis] -= d;
			SetFloat4(l0.color, color);
			SetFloat4(l1.color, color);
			SetItemID(l0.itemID, sphere.itemID);
			SetItemID(l1.itemID, sphere.itemID);
			lineScratch.push_back(l0);
			lineScratch.push_back(l1);
		}
	}
	for (const GLCircleXY& circle : data->glCirclesXY)
	{
		float nSeg = (float)circle.numberOfSegments;
		if (nSeg == 0.f) { nSeg = (float)visSettings->general.circleTiling; }
		const Float4 color = LineColor(circle.itemID, circle.color);
		LineVertex last{};
		bool hasLast = false;
		for (float phi = 0; phi <= 2.f * EXUstd::pi_f + 1e-5; phi += 2.f * EXUstd::pi_f / nSeg)
		{
			LineVertex v;
			v.position[0] = circle.point[0] + circle.radius * sinf(phi);
			v.position[1] = circle.point[1] + circle.radius * cosf(phi);
			v.position[2] = circle.point[2];
			SetFloat4(v.color, color);
			SetItemID(v.itemID, circle.itemID);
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
			sg_apply_pipeline(pipelines->line);
			if (!highlight) { SetFloat4(fragmentUniforms.colorOverride, edgeColor); } //else the colors of the instances
			ApplyUniforms();
			fragmentUniforms.colorOverride[3] = -1.f;
			fillEdges = true;
			GroupInstances(*data);
			fillEdges = false;
			for (const InstanceGroup& group : instanceGroups)
			{
				const GpuMesh& gpuMesh = GpuMeshOf(*group.first);
				DrawInstances(gpuMesh, true, group.instances);
			}
		}
		AppendEdges(data->glTriangles, showFaceEdges, showMeshEdges, edgeColor);
		AppendEdges(data->glTexturedTriangles, showFaceEdges, showMeshEdges, edgeColor);
		if (showFaceEdges) { AppendLines(data->triangles6FaceEdges); }
		if (showMeshEdges) { AppendLines(data->triangles6MeshEdges); }
		DrawLineScratch(nullptr);
	}

	//the normals of the faces, for debugging; the instances as their triangles
	if (visSettings->openGL.drawFaceNormals || visSettings->openGL.drawVertexNormals)
	{
		if (!data->glInstances.empty()) { EXUvis::FlattenInstancesIfNeeded(*data); }
		AppendNormals(data->glTriangles);
		AppendNormals(data->instanceTriangles);
		AppendNormals(data->triangles6Split);
		DrawLineScratch(nullptr);
	}

	if (!settingsView.scene.facesTransparent) { DrawSystemTexts(viewID, data); }
}

//! as LegacyGLBackend::ComputeSortedTriangleDepthIndices: the depth of a triangle is the mean of its points in the
//! eye frame; the farthest first, so that the transparent faces blend in the order of their depth
void ModernBackend::SortTriangleScratch()
{
	const size_t n = triangleScratch.size() / 3;
	if (n < 2) { return; }
	const float* m = vertexUniforms.modelView;
	depthScratch.resize(n);
	orderScratch.resize(n);
	for (size_t t = 0; t < n; t++)
	{
		float depth = 0.f;
		for (size_t i = 0; i < 3; i++)
		{
			const float* p = triangleScratch[3 * t + i].position;
			depth += m[2] * p[0] + m[6] * p[1] + m[10] * p[2] + m[14];
		}
		depthScratch[t] = depth;
		orderScratch[t] = (Index)t;
	}
	std::sort(orderScratch.begin(), orderScratch.end(), [this](Index a, Index b) { return depthScratch[a] < depthScratch[b]; }); //the most negative eye z is the farthest
	std::vector<MeshVertex> sorted(triangleScratch.size());
	for (size_t t = 0; t < n; t++)
	{
		for (size_t i = 0; i < 3; i++) { sorted[3 * t + i] = triangleScratch[3 * orderScratch[t] + i]; }
	}
	triangleScratch.swap(sorted);
}

//! the texts of a system as LegacyGLBackend::RenderGraphicsDataText draws them: facing the viewer at the point of
//! the item, in the size of the font pixels at the zoom of the view, moved by the offsets in characters and, in front
//! of everything in an orthographic view, by general.textOffsetFactor or openGL.zMaxSceneFactor of the scene size
void ModernBackend::DrawSystemTexts(Index viewID, GraphicsData* data)
{
	if (data->glTexts.NumberOfItems() == 0) { return; }
	RenderState* state = renderViews.State(viewID);
	const VSettingsView& settingsView = GetSettingsView(viewID, *visSettings);
	const float textHeight = settingsView.window.globalFontSize;
	const float displayScaling = state->displayScaling;
	const float windowHeight = (float)EXUstd::Maximum(1, state->currentWindowSize[1]);
	float offsetZ = visSettings->general.textOffsetFactor;
	if (visSettings->general.textAlwaysInFront && settingsView.camera.perspective == 0) { offsetZ = visSettings->openGL.zMaxSceneFactor; }
	const bool transparent = !visSettings->general.textHasBackground;
	for (const GLText& text : data->glTexts)
	{
		const float fontSize = text.fontSize ? text.fontSize * displayScaling : textHeight * displayScaling;
		AppendText(data->TextOf(text), text.point, fontSize, state->zoom, windowHeight, text.offsetX, text.offsetY,
			state->maxSceneSize * offsetZ, LineColor(text.itemID, text.color), transparent, text.itemID);
	}
	DrawTextScratch();
}

//! the systems of the view with the sensor traces, in the pass begun by the caller; the uniforms of the camera and
//! the lights are set, the highlight and the clipping are taken here
void ModernBackend::DrawScene(Index viewID)
{
	if (graphicsDataList == nullptr) { return; }
	SetHighlight();
	SetClipping(viewID);
	GraphicsDataListReadGuard readGuard(graphicsDataList);
	//the sensor traces, as the legacy renderer draws them before the scene
	if (!shadowPass && (visSettings->sensors.traces.showPositionTrace || visSettings->sensors.traces.showVectors || visSettings->sensors.traces.showTriads))
	{
		OverlayBuilder::SensorTraceLines(basicVisualizationSystemContainer, *visSettings, traceLines, viewID);
		AppendLines(traceLines);
		SetLineWidth(visSettings->sensors.traces.lineWidth);
		DrawLineScratch(nullptr);
		SetLineWidth(visSettings->openGL.lineWidth);
	}
	for (Index system = 0; system < graphicsDataList->NumberOfItems(); system++)
	{
		if (SystemHiddenInView(viewID, system, *visSettings)) { continue; }
		DrawSystem(viewID, (*graphicsDataList)[system]);
	}
	fragmentUniforms.options[2] = 0.f; //the static overlay is not clipped
}

//! as LegacyGLBackend::RenderStaticOverlay draws it: in the orthographic frame of the view, the texts in front of
//! everything, the lines and the triangles moved to the front by offsetZ except the world basis and the bounding box
//! (itemIDstaticObjectWithoutZoff), the triangles of the arrows (itemIDstaticObjectShaded and below) lit by the one
//! light of the legacy overlay, the others unlit
void ModernBackend::DrawStaticOverlay(Index viewID, int width, int height, float ratio, float zoom)
{
	RenderState* state = renderViews.State(viewID);
	const VSettingsView& settingsView = GetSettingsView(viewID, *visSettings);
	const bool colorBar = visSettings->contour.advanced.showColorBar && (visSettings->contour.outputVariable != OutputVariableType::_None
		|| OverlayBuilder::ItemColorBarData(basicVisualizationSystemContainer, *visSettings));
	if (!(settingsView.window.showComputationInfo || settingsView.window.showMouseCoordinates || settingsView.window.showRenderStateInfo
		|| colorBar || settingsView.scene.drawCoordinateSystem)) { return; }
	OverlayBuilder::GetGraphicsDataStatic(viewID, basicVisualizationSystemContainer, *visSettings, graphicsDataStatic,
		renderViews.View(viewID).input, service.selection, true);
	if (graphicsDataList && graphicsDataList->NumberOfItems() > 1 && visSettings->contour.advanced.showColorBar
		&& visSettings->contour.outputVariable != OutputVariableType::_None)
	{
		service.ShowMessage("WARNING: contour plot color bar only works for one single MainSystem (mbs)");
	}

	const float zFactor = visSettings->openGL.zMaxSceneFactor;
	const float maxSize = state->maxSceneSize;
	Ortho(-ratio * zoom, ratio * zoom, -zoom, zoom, -zFactor * 2.f * maxSize, zFactor * 2.f * maxSize, vertexUniforms.projection);
	Identity(vertexUniforms.modelView);
	const float offsetZ = 0.95f * zFactor * 2.f * maxSize; //the lines and triangles in front of the scene
	const float offsetZrelative = 0.95f * zFactor * 2.f;   //the texts, relative to the scene size

	//the texts
	const float windowHeight = (float)EXUstd::Maximum(1, height);
	for (const GLText& text : graphicsDataStatic.glTexts)
	{
		const float fontSize = text.fontSize ? text.fontSize * state->displayScaling : settingsView.window.globalFontSize * state->displayScaling;
		AppendText(graphicsDataStatic.TextOf(text), text.point, fontSize, zoom, windowHeight, text.offsetX, text.offsetY,
			maxSize * offsetZrelative, text.color, true, 0);
	}
	DrawTextScratch();

	//the lines
	for (const GLLine& line : graphicsDataStatic.glLines)
	{
		LineVertex l0, l1;
		for (Index k = 0; k < 3; k++) { l0.position[k] = line.point1[k]; l1.position[k] = line.point2[k]; }
		l0.position[2] += offsetZ;
		l1.position[2] += offsetZ;
		SetFloat4(l0.color, line.color1);
		SetFloat4(l1.color, line.color2);
		l0.itemID[0] = l0.itemID[1] = l1.itemID[0] = l1.itemID[1] = 0.f;
		lineScratch.push_back(l0);
		lineScratch.push_back(l1);
	}
	DrawLineScratch(nullptr);

	//the triangles: the light of the legacy overlay, from the viewer, with the material of the legacy overlay
	FragmentUniforms& u = fragmentUniforms;
	const float lightPosition[4] = { 0.f, 0.f, -10.f, 0.f };
	for (Index k = 0; k < 4; k++) { u.lightPosition[0][k] = lightPosition[k]; }
	u.lightParams[0][0] = 0.9f; u.lightParams[0][1] = 0.5f; u.lightParams[0][2] = 1.f;
	u.lightAttenuation[0][0] = 1.f; u.lightAttenuation[0][1] = 0.f; u.lightAttenuation[0][2] = 0.f;
	for (Index lightID = 1; lightID < MAX_LIGHTS_GLFW; lightID++) { u.lightParams[lightID][2] = 0.f; }
	u.materialSpecular[0] = u.materialSpecular[1] = u.materialSpecular[2] = 0.7f;
	u.materialSpecular[3] = 32.f;
	u.flags[1] = 1.f; //two-sided
	u.flags[2] = 1.f; //local viewer
	for (Index lightID = 0; lightID < MAX_LIGHTS_GLFW; lightID++) { u.shadowParams[lightID][1] = 0.f; } //no shadow on the overlay
	const bool lighting = visSettings->openGL.advanced.enableLighting;
	for (int group = 0; group < 3; group++) //the unshaded ones in front, the shaded arrows in front, the shaded ones at their depth
	{
		for (const GLTriangle& trig : graphicsDataStatic.glTriangles)
		{
			const bool shaded = trig.itemID <= itemIDstaticObjectShaded;
			const bool withOffset = trig.itemID != itemIDstaticObjectWithoutZoff;
			const int trigGroup = !shaded ? 0 : (withOffset ? 1 : 2);
			if (trigGroup != group) { continue; }
			for (Index i = 0; i < 3; i++)
			{
				MeshVertex v;
				for (Index k = 0; k < 3; k++) { v.position[k] = trig.points[i][k]; v.normal[k] = trig.normals[i][k]; }
				if (withOffset) { v.position[2] += offsetZ; }
				SetFloat4(v.color, trig.colors[i]);
				v.itemID[0] = v.itemID[1] = 0.f;
				triangleScratch.push_back(v);
			}
		}
		u.flags[0] = (lighting && group > 0) ? 1.f : 0.f;
		DrawTriangleScratch();
	}
}

void ModernBackend::PrepareContextState(bool smoothLines)
{
	glPolygonMode(GL_FRONT_AND_BACK, GL_FILL); //the legacy state the pass needs (ModernGL.h)
	glDisable(GL_ALPHA_TEST);
	glDisable(GL_COLOR_LOGIC_OP);
	if (smoothLines) { glEnable(GL_LINE_SMOOTH); } else { glDisable(GL_LINE_SMOOTH); }
}

//! the shadow maps: for every enabled light with light*.shadow > 0 the depth of the faces of the scene from the
//! light - a directional light looks along its direction with an orthographic box around the center of the view,
//! a positional light from its position with a frustum around that center; the box and the frustum cover a sphere
//! of twice the scene size around the center, what lies outside casts no shadow. The lights as
//! LegacyGLBackend::DrawTrianglesWithShadow takes them: the position in the frame of the camera (useCameraFrame)
//! turned back into the model with the model view
void ModernBackend::RenderShadowMaps(Index viewID, const float* modelView)
{
	FragmentUniforms& u = fragmentUniforms;
	const VSettingsView& settingsView = GetSettingsView(viewID, *visSettings);
	if (!settingsView.scene.showFaces && !settingsView.scene.showMeshFaces) { return; }
	RenderState* state = renderViews.State(viewID);
	const float maxSize = state->maxSceneSize;
	const float radius = EXUstd::Maximum(1e-6f, 2.f * maxSize);
	//the center of the view in the model: the point at the origin of the eye frame
	float center[3];
	for (Index i = 0; i < 3; i++) { center[i] = -(modelView[i * 4] * modelView[12] + modelView[i * 4 + 1] * modelView[13] + modelView[i * 4 + 2] * modelView[14]); }
	const int size = EXUstd::Clamp((int)visSettings->openGL.advanced.shadowMapResolution, 256, 8192);

	float cameraProjection[16], cameraModelView[16];
	for (int i = 0; i < 16; i++) { cameraProjection[i] = vertexUniforms.projection[i]; cameraModelView[i] = vertexUniforms.modelView[i]; }
	for (Index lightID = 0; lightID < MAX_LIGHTS_GLFW; lightID++)
	{
		const VSettingsLight& light = GetSettingsLight(lightID, *visSettings);
		const float shadow = EXUstd::Clamp(light.shadow, 0.f, 1.f);
		if (!light.enable || shadow == 0.f) { continue; }
		//the light in the model
		float position[4] = { light.position[0], light.position[1], light.position[2], light.position[3] };
		if (light.useCameraFrame)
		{
			float p[3] = { position[0], position[1], position[2] };
			if (position[3] != 0.f) { for (Index i = 0; i < 3; i++) { p[i] -= position[3] * modelView[12 + i]; } }
			for (Index i = 0; i < 3; i++) { position[i] = modelView[i * 4] * p[0] + modelView[i * 4 + 1] * p[1] + modelView[i * 4 + 2] * p[2]; }
		}
		//the frame of the light: forward towards the center, up and right from it
		float forward[3], eye[3];
		bool directional = position[3] == 0.f;
		if (directional)
		{
			float norm = sqrtf(position[0] * position[0] + position[1] * position[1] + position[2] * position[2]);
			if (norm == 0.f) { continue; }
			for (Index i = 0; i < 3; i++) { forward[i] = -position[i] / norm; eye[i] = center[i] - 2.f * radius * forward[i]; }
		}
		else
		{
			for (Index i = 0; i < 3; i++) { eye[i] = position[i] / position[3]; forward[i] = center[i] - eye[i]; }
			float distance = sqrtf(forward[0] * forward[0] + forward[1] * forward[1] + forward[2] * forward[2]);
			if (distance < 1e-6f * radius) { continue; } //the light at the center sees nothing
			for (Index i = 0; i < 3; i++) { forward[i] /= distance; }
		}
		float up[3] = { 0.f, 0.f, 1.f };
		if (fabs(forward[2]) > 0.9f) { up[0] = 0.f; up[1] = 1.f; up[2] = 0.f; }
		float right[3] = { forward[1] * up[2] - forward[2] * up[1], forward[2] * up[0] - forward[0] * up[2], forward[0] * up[1] - forward[1] * up[0] };
		float rightNorm = sqrtf(right[0] * right[0] + right[1] * right[1] + right[2] * right[2]);
		for (Index i = 0; i < 3; i++) { right[i] /= rightNorm; }
		up[0] = right[1] * forward[2] - right[2] * forward[1];
		up[1] = right[2] * forward[0] - right[0] * forward[2];
		up[2] = right[0] * forward[1] - right[1] * forward[0];
		float view[16];
		Identity(view);
		for (Index i = 0; i < 3; i++) { view[i * 4] = right[i]; view[i * 4 + 1] = up[i]; view[i * 4 + 2] = -forward[i]; }
		view[12] = -(right[0] * eye[0] + right[1] * eye[1] + right[2] * eye[2]);
		view[13] = -(up[0] * eye[0] + up[1] * eye[1] + up[2] * eye[2]);
		view[14] = (forward[0] * eye[0] + forward[1] * eye[1] + forward[2] * eye[2]);
		float projection[16];
		if (directional) { Ortho(-radius, radius, -radius, radius, 0.f, 4.f * radius, projection); }
		else
		{
			const float distance = sqrtf((center[0] - eye[0]) * (center[0] - eye[0]) + (center[1] - eye[1]) * (center[1] - eye[1]) + (center[2] - eye[2]) * (center[2] - eye[2]));
			float zNear, zFar, halfSize;
			if (distance > 1.1f * radius) //the frustum around the sphere of the scene
			{
				zNear = distance - radius;
				zFar = distance + radius;
				halfSize = zNear * radius / sqrtf(distance * distance - radius * radius);
			}
			else //the light inside the scene: a wide frustum, what lies behind the light casts no shadow
			{
				zNear = 0.01f * radius;
				zFar = distance + radius;
				halfSize = zNear * 5.f;
			}
			Frustum(-halfSize, halfSize, -halfSize, halfSize, zNear, zFar, projection);
		}
		//the matrix of the fragment shader: world to the texture coordinates and the depth of the map
		float lightMatrix[16], bias[16];
		Identity(bias);
		bias[0] = bias[5] = bias[10] = 0.5f;
		bias[12] = bias[13] = bias[14] = 0.5f;
		Multiply(projection, view, lightMatrix);
		Multiply(bias, lightMatrix, u.lightMatrix[lightID]);
		u.shadowParams[lightID][0] = shadow;
		u.shadowParams[lightID][1] = 1.f;
		u.shadowParams[lightID][2] = 1.f / (float)size;
		u.shadowParams[lightID][3] = 0.0015f;

		//the depth of the faces from the light
		EnsureShadowMap(lightID, size);
		for (int i = 0; i < 16; i++) { vertexUniforms.projection[i] = projection[i]; vertexUniforms.modelView[i] = view[i]; }
		pipelines = &shadowPipelines;
		shadowPass = true;
		sg_pass pass{};
		pass.action.depth.load_action = SG_LOADACTION_CLEAR;
		pass.action.depth.clear_value = 1.f;
		pass.attachments.depth_stencil = shadowMaps[lightID].attachmentView;
		pass.label = "shadow-pass";
		sg_begin_pass(&pass);
		DrawScene(viewID);
		sg_end_pass();
		shadowPass = false;
		pipelines = &framePipelines;
	}
	for (int i = 0; i < 16; i++) { vertexUniforms.projection[i] = cameraProjection[i]; vertexUniforms.modelView[i] = cameraModelView[i]; }
}

//! the frame of a view: the shadow maps, then one sokol pass with the background, the scene and the static
//! overlay, on the swapchain or on the image target; the pixel overlays are drawn by the service through
//! DrawOverlay after this call
void ModernBackend::RenderFrame(Index viewID, int width, int height)
{
	RenderState* state = renderViews.State(viewID);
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
	fragmentUniforms.options[1] = visSettings->openGL.advanced.shadeModelSmooth ? 0.f : 1.f; //flat: the normal of the face per pixel
	pipelines = &framePipelines;
	idPass = false;
	shadowPass = false;

	//the state of the legacy renderer before the pass; the line width of the GL backend is that of the context, which
	//sokol does not set (a width in pixels needs lines drawn as quads, for the D3D11 and Metal backends)
	glViewport(0, 0, width, height);
	SetLineWidth(visSettings->openGL.lineWidth);
	PrepareContextState(visSettings->openGL.advanced.lineSmooth);

	ModernGL::BeginSokolPass();
	instanceStream.written = triangleStream.written = texturedStream.written = lineStream.written = textStream.written = backgroundStream.written = 0;
	RenderShadowMaps(viewID, vertexUniforms.modelView);
	sg_pass pass = FramePass(width, height, true);
	sg_begin_pass(&pass);
	DrawBackground();
	DrawScene(viewID);
	DrawStaticOverlay(viewID, width, height, ratio, zoom);
	sg_end_pass();
	sg_commit();
	ModernGL::EndSokolPass();

	//the legacy state the service expects after a frame
	glEnable(GL_DEPTH_TEST);
	glEnable(GL_BLEND);
	glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
	glDepthMask(GL_TRUE);
	glFrontFace(GL_CCW);
}

void ModernBackend::RenderView(Index viewID, int width, int height)
{
	RenderState* state = renderViews.State(viewID);
	state->currentWindowSize[0] = width;
	state->currentWindowSize[1] = height;
	imageTarget.active = false;
	RenderFrame(viewID, width, height);
}

//! an image of a view at any size: the frame into the image target, which the overlays drawn until EndImage join
bool ModernBackend::BeginImage(Index viewID, int width, int height)
{
	if (!initialized || width <= 0 || height <= 0 || !renderViews.IsValidWindow(viewID)) { return false; }
	service.MakeContextCurrent(viewID);
	EnsureImageTarget(width, height);
	imageTarget.active = true;
	RenderFrame(viewID, width, height);
	return true;
}

//! the pixels of the image target read back through a framebuffer object of the context from the resolved image
//! (sokol has no read-back), RGB with the rows from the bottom
bool ModernBackend::EndImage(ResizableArray<uint8_t>& rgb)
{
	if (!imageTarget.active) { return false; }
	imageTarget.active = false;
	const int width = imageTarget.width, height = imageTarget.height;
	rgb.SetNumberOfItems(width * height * 3);
	const sg_image source = sampleCount > 1 ? imageTarget.resolve : imageTarget.color;
	ModernGL::BeginSokolPass();
	sg_gl_image_info info = sg_gl_query_image_info(source);
	ModernGL::Functions& gl = ModernGL::GL();
	GLuint framebuffer = 0;
	gl.GenFramebuffers(1, &framebuffer);
	gl.BindFramebuffer(GL_READ_FRAMEBUFFER, framebuffer);
	gl.FramebufferTexture2D(GL_READ_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, info.tex[info.active_slot], 0);
	glPixelStorei(GL_PACK_ALIGNMENT, 1);
	glReadPixels(0, 0, width, height, GL_RGB, GL_UNSIGNED_BYTE, rgb.GetDataPointer());
	glPixelStorei(GL_PACK_ALIGNMENT, 4);
	gl.BindFramebuffer(GL_READ_FRAMEBUFFER, 0);
	gl.DeleteFramebuffers(1, &framebuffer);
	ModernGL::EndSokolPass();
	ModernGL::DrainErrors();
	return true;
}

//! the pixel overlay as LegacyGLBackend::DrawOverlay draws it: the items in their order over the frame, without
//! depth test, in pixels from the bottom left; the lines in runs of one width, the texts from the font atlas
void ModernBackend::DrawOverlay(int width, int height, const OverlayGraphics& overlay, bool smoothLines)
{
	if (!initialized || overlay.items.empty() || width <= 0 || height <= 0) { return; }
	overlayScratch.clear();
	overlayBatches.clear();
	auto Batch = [this](bool lines, sg_view view, sg_sampler sampler, float lineWidth) -> OverlayBatch&
	{
		if (!overlayBatches.empty())
		{
			OverlayBatch& last = overlayBatches.back();
			if (last.lines == lines && last.view.id == view.id && last.sampler.id == sampler.id && last.width == lineWidth) { return last; }
		}
		overlayBatches.push_back({ lines, view, sampler, lineWidth, (int)overlayScratch.size(), 0 });
		return overlayBatches.back();
	};
	auto Push = [this](OverlayBatch& batch, float x, float y, float u, float v, const Float4& c)
	{
		OverlayVertex o;
		o.position[0] = x; o.position[1] = y; o.uv[0] = u; o.uv[1] = v;
		SetFloat4(o.color, c);
		overlayScratch.push_back(o);
		batch.count++;
	};
	//a quad from its four corners counter-clockwise, with the texture coordinates of the corners
	auto Quad = [&Push](OverlayBatch& batch, const float corners[4][2], const float uv[4][2], const Float4& c)
	{
		const int order[6] = { 0, 1, 2, 0, 2, 3 };
		for (int i = 0; i < 6; i++) { Push(batch, corners[order[i]][0], corners[order[i]][1], uv[order[i]][0], uv[order[i]][1], c); }
	};
	const float noUV[4][2] = { {-1.f, -1.f}, {-1.f, -1.f}, {-1.f, -1.f}, {-1.f, -1.f} };
	const BitmapFont& font = service.glBackend.bitmapFont;
	for (const OverlayItem& item : overlay.items)
	{
		const Float4& c = item.color;
		if (item.type == OverlayItemType::Line)
		{
			OverlayBatch& batch = Batch(true, fontView, fontSampler, item.width);
			Push(batch, item.p0[0], item.p0[1], -1.f, -1.f, c);
			Push(batch, item.p1[0], item.p1[1], -1.f, -1.f, c);
		}
		else if (item.type == OverlayItemType::Rectangle)
		{
			const float corners[4][2] = { {item.p0[0], item.p0[1]}, {item.p1[0], item.p0[1]}, {item.p1[0], item.p1[1]}, {item.p0[0], item.p1[1]} };
			Quad(Batch(false, fontView, fontSampler, 0.f), corners, noUV, c);
		}
		else if (item.type == OverlayItemType::Image) //of the TextureStore, with its bottom row at p0
		{
			const Index id = item.textureID;
			if (id < 0 || id >= (Index)textures.size() || !textures[id].valid) { continue; }
			const float corners[4][2] = { {item.p0[0], item.p0[1]}, {item.p1[0], item.p0[1]}, {item.p1[0], item.p1[1]}, {item.p0[0], item.p1[1]} };
			const float uv[4][2] = { {0.f, 0.f}, {1.f, 0.f}, {1.f, 1.f}, {0.f, 1.f} };
			Quad(Batch(false, textures[id].view, textures[id].sampler, 0.f), corners, uv, c);
		}
		else //a text from the bottom left of its first character cell; a vertical one turned by 90 degrees about p0, reading upwards
		{
			OverlayBatch& batch = Batch(false, fontView, fontSampler, 0.f);
			const float scale = item.width / (float)font.fontSize;
			const bool vertical = item.vertical;
			LayoutText(item.text.c_str(), scale, [&](float x0, float y0, float x1, float y1, float u0, float v0, float u1, float v1)
			{
				const float local[4][2] = { {x0, y0}, {x1, y0}, {x1, y1}, {x0, y1} };
				float corners[4][2];
				for (int i = 0; i < 4; i++)
				{
					corners[i][0] = item.p0[0] + (vertical ? -local[i][1] : local[i][0]);
					corners[i][1] = item.p0[1] + (vertical ? local[i][0] : local[i][1]);
				}
				const float uv[4][2] = { {u0, v0}, {u1, v0}, {u1, v1}, {u0, v1} };
				Quad(batch, corners, uv, c);
			});
		}
	}
	if (overlayScratch.empty()) { return; }

	PrepareContextState(smoothLines);
	ModernGL::BeginSokolPass();
	overlayStream.written = 0;
	const size_t bytes = overlayScratch.size() * sizeof(OverlayVertex);
	overlayStream.Reserve(bytes, "overlay");
	int offset = overlayStream.Write(overlayScratch.data(), bytes);
	sg_pass pass = FramePass(width, height, false); //over the frame, on the window or on the image target
	sg_begin_pass(&pass);
	Ortho(0.f, (float)width, 0.f, (float)height, -1.f, 1.f, vertexUniforms.projection); //y up, as the primitives
	Identity(vertexUniforms.modelView);
	sg_range vertexRange = SG_RANGE(vertexUniforms);
	for (const OverlayBatch& batch : overlayBatches)
	{
		if (batch.count == 0) { continue; }
		sg_apply_pipeline(batch.lines ? overlayLinePipeline : overlayPipeline);
		sg_apply_uniforms(0, &vertexRange);
		if (batch.lines) { glLineWidth(batch.width); }
		sg_bindings bindings{};
		bindings.vertex_buffers[0] = overlayStream.buffer;
		bindings.vertex_buffer_offsets[0] = offset;
		bindings.views[0] = batch.view;
		bindings.samplers[0] = batch.sampler;
		sg_apply_bindings(&bindings);
		sg_draw(batch.first, batch.count, 1);
	}
	sg_end_pass();
	sg_commit();
	ModernGL::EndSokolPass();
}

//! the selection by the ID target: the scene drawn once more into an offscreen target that holds per pixel the
//! itemID and the depth of the nearest primitive, then the pixels around the mouse read back through a framebuffer
//! object of the context (sokol has no read-back); the pixel nearest to the mouse with an item of the types asked
//! for wins, as the legacy GL_SELECT in its area of 3 pixels
void ModernBackend::SelectItem(Index viewID, Index mouseX, Index mouseY, Index& itemID, float& zDepth)
{
	itemID = 0;
	zDepth = 0.f;
	if (!initialized || !renderViews.IsValidWindow(viewID)) { return; }
	service.MakeContextCurrent(viewID);
	GLFWwindow* window = renderViews.GetWindow(viewID);
	RenderState* state = renderViews.State(viewID);
	int width, height;
	glfwGetFramebufferSize(window, &width, &height);
	if (width <= 0 || height <= 0) { return; }
	state->currentWindowSize[0] = width;
	state->currentWindowSize[1] = height;
	service.SetRenderStateScreenSize(viewID, width, height);
	const float ratio = width / (float)height;

	EnsureIdTarget(width, height);
	ComputeProjection(viewID, ratio, state->zoom, vertexUniforms.projection);
	ComputeModelView(viewID, vertexUniforms.modelView);
	vertexUniforms.viewportInfo[0] = (float)width;
	vertexUniforms.viewportInfo[1] = (float)height;
	SetLights(viewID, vertexUniforms.modelView);
	pipelines = &idPipelines;
	idPass = true;
	shadowPass = false;

	glLineWidth(1.f);
	PrepareContextState(false);
	ModernGL::BeginSokolPass();
	instanceStream.written = triangleStream.written = texturedStream.written = lineStream.written = textStream.written = 0;
	sg_pass pass{};
	pass.action.colors[0].load_action = SG_LOADACTION_CLEAR;
	pass.action.colors[0].clear_value = { 0.f, 0.f, 0.f, 0.f };
	pass.action.depth.load_action = SG_LOADACTION_CLEAR;
	pass.action.depth.clear_value = 1.f;
	pass.action.stencil.load_action = SG_LOADACTION_CLEAR;
	pass.attachments.colors[0] = idTarget.colorView;
	pass.attachments.depth_stencil = idTarget.depthView;
	pass.label = "id-pass";
	sg_begin_pass(&pass);
	DrawScene(viewID);
	sg_end_pass();
	sg_commit();
	pipelines = &framePipelines;
	idPass = false;

	//the pixels around the mouse: the area of the legacy selection
	const int radius = 2;
	const int x0 = EXUstd::Maximum(0, (int)mouseX - radius);
	const int y0 = EXUstd::Maximum(0, height - (int)mouseY - radius);
	const int x1 = EXUstd::Minimum(width - 1, (int)mouseX + radius);
	const int y1 = EXUstd::Minimum(height - 1, height - (int)mouseY + radius);
	const int nx = x1 - x0 + 1, ny = y1 - y0 + 1;
	std::vector<unsigned int> pixels;
	if (nx > 0 && ny > 0)
	{
		pixels.resize((size_t)nx * ny * 4, 0u);
		sg_gl_image_info info = sg_gl_query_image_info(idTarget.color);
		ModernGL::Functions& gl = ModernGL::GL();
		GLuint framebuffer = 0;
		gl.GenFramebuffers(1, &framebuffer);
		gl.BindFramebuffer(GL_READ_FRAMEBUFFER, framebuffer);
		gl.FramebufferTexture2D(GL_READ_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, info.tex[info.active_slot], 0);
		glPixelStorei(GL_PACK_ALIGNMENT, 4);
		glReadPixels(x0, y0, nx, ny, GL_RGBA_INTEGER, GL_UNSIGNED_INT, pixels.data());
		gl.BindFramebuffer(GL_READ_FRAMEBUFFER, 0);
		gl.DeleteFramebuffers(1, &framebuffer);
	}
	ModernGL::EndSokolPass();
	ModernGL::DrainErrors();

	//the nearest pixel to the mouse with an item of the types asked for
	const int centerX = (int)mouseX - x0, centerY = (height - (int)mouseY) - y0;
	int bestDistance = -1;
	for (int iy = 0; iy < ny; iy++)
	{
		for (int ix = 0; ix < nx; ix++)
		{
			const unsigned int* pixel = &pixels[((size_t)iy * nx + ix) * 4];
			if (pixel[0] == 0u) { continue; }
			const int distance = (ix - centerX) * (ix - centerX) + (iy - centerY) * (iy - centerY);
			if (bestDistance >= 0 && distance >= bestDistance) { continue; }
			const Index candidate = (Index)pixel[0];
			Index index, mbsNumber;
			ItemType type;
			ItemID2IndexType(candidate, index, type, mbsNumber);
			Index typeIndex = (Index)type;
			typeIndex = typeIndex == 0 ? 0 : 1 << (typeIndex - 1); //the binary flags of the setting
			if (!EXUstd::IsOfTypeAndNotNone(visSettings->interactive.advanced.selectionLeftMouseItemTypes, typeIndex)) { continue; }
			bestDistance = distance;
			itemID = candidate;
			unsigned int depthBits = pixel[1];
			float depth;
			memcpy(&depth, &depthBits, sizeof(float));
			zDepth = depth;
		}
	}
}

#endif //USE_GLFW_GRAPHICS && EXUDYN_MODERN_RENDERER
