/** ***********************************************************************************************
* @brief        The self-test of the modern renderer's first step (ModernGL::SelfTest, M0 of RG28): the hand-over
*               sequence between the legacy fixed-function drawing and a sokol_gfx pass in one context and one
*               frame, measured by the prototype of the design and kept here as a test; a second window drawn
*               with the context of the first. Compiled only with EXUDYN_MODERN_RENDERER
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

#include "Graphics/ModernGL.h"

#if defined(EXUDYN_MODERN_RENDERER) && !defined(EXUDYN_MODERN_D3D11) && !defined(EXUDYN_MODERN_METAL) //the self-tests of D3D11 and Metal are in ModernD3D11.cpp and ModernMetal.mm

#include "Utilities/BasicFunctions.h" //EXUstd::ToString
#include "sokol_gfx.h"
#include <chrono>
#include <cstdlib>

namespace
{
	const int width = 320, height = 240;

	//! a part of the frame: where it is read (fractions of the window) and the color it must have
	struct Region { const char* name; float x, y; unsigned char r, g, b; };
	//A: legacy glBegin before the sokol pass, B: the sokol quad, C: a legacy display list made before sg_setup,
	//D: legacy glBegin after the pass, E: a legacy client vertex array after the pass (breaks if a buffer stays bound)
	const Region regions[] = {
		{ "A legacy glBegin before", 0.175f, 0.5f, 255, 0, 0 },
		{ "B sokol", 0.5f, 0.5f, 0, 255, 0 },
		{ "C legacy display list after", 0.825f, 0.7f, 0, 0, 255 },
		{ "D legacy glBegin after", 0.825f, 0.275f, 255, 0, 255 },
		{ "E legacy client array after", 0.5f, 0.05f, 0, 255, 255 },
		{ "background", 0.5f, 0.96f, 64, 64, 64 },
	};
	const int numberOfRegions = 6;

	//! the uniform block of the shader, std140
	struct Uniforms { float mvp[16]; float color[4]; };

	const char* vertexSource =
		"#version 410\n"
		"layout(location=0) in vec3 pos;\n"
		"uniform mat4 mvp;\n"
		"uniform vec4 color;\n"
		"out vec4 vColor;\n"
		"void main() { gl_Position = mvp * vec4(pos, 1.0); vColor = color; }\n";
	const char* fragmentSource =
		"#version 410\n"
		"in vec4 vColor;\n"
		"layout(location=0) out vec4 fragColor;\n"
		"void main() { fragColor = vColor; }\n";

	double Now() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//the legacy drawing, as the OpenGL 1.x renderer draws
	void LegacyClear()
	{
		glDisable(GL_SCISSOR_TEST);
		glColorMask(1, 1, 1, 1);
		glDepthMask(GL_TRUE);
		glClearColor(0.25f, 0.25f, 0.25f, 1.f);
		glClearDepth(1.0);
		glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
	}

	void LegacyOrtho()
	{
		glMatrixMode(GL_PROJECTION); glLoadIdentity(); glOrtho(0, 1, 0, 1, -1, 1);
		glMatrixMode(GL_MODELVIEW); glLoadIdentity();
		GLfloat ambient[4] = { 0.2f, 0.2f, 0.2f, 1 }, diffuse[4] = { 0.8f, 0.8f, 0.8f, 1 }, position[4] = { 0, 0, 1, 0 };
		glLightfv(GL_LIGHT0, GL_AMBIENT, ambient); glLightfv(GL_LIGHT0, GL_DIFFUSE, diffuse); glLightfv(GL_LIGHT0, GL_POSITION, position);
		glEnable(GL_LIGHTING); glEnable(GL_LIGHT0); glEnable(GL_COLOR_MATERIAL); glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
		glEnable(GL_NORMALIZE); glShadeModel(GL_SMOOTH);
		glEnable(GL_DEPTH_TEST); glDepthFunc(GL_LEQUAL); glDepthMask(GL_TRUE);
		glFrontFace(GL_CCW); //sokol leaves GL_CW
	}

	void LegacyQuad(float x0, float y0, float x1, float y1, float r, float g, float b)
	{
		glColor3f(r, g, b);
		glBegin(GL_TRIANGLES);
		glNormal3f(0, 0, 1);
		glVertex3f(x0, y0, 0); glVertex3f(x1, y0, 0); glVertex3f(x1, y1, 0);
		glVertex3f(x0, y0, 0); glVertex3f(x1, y1, 0); glVertex3f(x0, y1, 0);
		glEnd();
	}

	void LegacyClientArrayQuad(float x0, float y0, float x1, float y1, float r, float g, float b)
	{
		const GLfloat v[18] = { x0,y0,0, x1,y0,0, x1,y1,0, x0,y0,0, x1,y1,0, x0,y1,0 };
		glColor3f(r, g, b); glNormal3f(0, 0, 1);
		glEnableClientState(GL_VERTEX_ARRAY);
		glVertexPointer(3, GL_FLOAT, 0, v); //client memory: breaks if a GL_ARRAY_BUFFER is still bound
		glDrawArrays(GL_TRIANGLES, 0, 6);
		glDisableClientState(GL_VERTEX_ARRAY);
	}

	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//the sokol side
	struct SokolQuad { sg_shader shader{}; sg_pipeline pipeline{}; sg_buffer vertices{}, indices{}; };

	SokolQuad MakeSokolQuad(float x0, float y0, float x1, float y1, int sampleCount)
	{
		SokolQuad q;
		sg_shader_desc shaderDesc{};
		shaderDesc.vertex_func.source = vertexSource;
		shaderDesc.fragment_func.source = fragmentSource;
		shaderDesc.attrs[0].base_type = SG_SHADERATTRBASETYPE_FLOAT;
		shaderDesc.uniform_blocks[0].stage = SG_SHADERSTAGE_VERTEX;
		shaderDesc.uniform_blocks[0].size = sizeof(Uniforms);
		shaderDesc.uniform_blocks[0].layout = SG_UNIFORMLAYOUT_STD140;
		shaderDesc.uniform_blocks[0].glsl_uniforms[0] = { SG_UNIFORMTYPE_MAT4, 0, "mvp" };
		shaderDesc.uniform_blocks[0].glsl_uniforms[1] = { SG_UNIFORMTYPE_FLOAT4, 0, "color" };
		shaderDesc.label = "selftest-shader";
		q.shader = sg_make_shader(&shaderDesc);

		sg_pipeline_desc pipelineDesc{};
		pipelineDesc.shader = q.shader;
		pipelineDesc.layout.attrs[0] = { 0, 0, SG_VERTEXFORMAT_FLOAT3 };
		pipelineDesc.index_type = SG_INDEXTYPE_UINT16;
		pipelineDesc.depth.compare = SG_COMPAREFUNC_LESS_EQUAL;
		pipelineDesc.depth.write_enabled = true;
		pipelineDesc.depth.pixel_format = SG_PIXELFORMAT_DEPTH_STENCIL;
		pipelineDesc.color_count = 1;
		pipelineDesc.colors[0].pixel_format = SG_PIXELFORMAT_RGBA8;
		pipelineDesc.sample_count = sampleCount;
		pipelineDesc.cull_mode = SG_CULLMODE_NONE;
		pipelineDesc.label = "selftest-pipeline";
		q.pipeline = sg_make_pipeline(&pipelineDesc);

		const float vertices[12] = { x0,y0,0, x1,y0,0, x1,y1,0, x0,y1,0 };
		const uint16_t indices[6] = { 0, 1, 2, 0, 2, 3 };
		sg_buffer_desc vertexDesc{}; vertexDesc.usage.vertex_buffer = true; vertexDesc.data = SG_RANGE(vertices); vertexDesc.label = "selftest-vertices";
		q.vertices = sg_make_buffer(&vertexDesc);
		sg_buffer_desc indexDesc{}; indexDesc.usage.index_buffer = true; indexDesc.data = SG_RANGE(indices); indexDesc.label = "selftest-indices";
		q.indices = sg_make_buffer(&indexDesc);
		return q;
	}

	//! the sokol pass of a frame on the default framebuffer, between the hand-over calls: loads what the legacy
	//! drawing left and draws the quad in green
	void SokolPass(const SokolQuad& quad, int frameWidth, int frameHeight, int sampleCount)
	{
		ModernGL::BeginSokolPass();
		sg_pass pass{};
		pass.action.colors[0].load_action = SG_LOADACTION_LOAD;
		pass.action.depth.load_action = SG_LOADACTION_LOAD;
		pass.action.stencil.load_action = SG_LOADACTION_LOAD;
		pass.swapchain.width = frameWidth;
		pass.swapchain.height = frameHeight;
		pass.swapchain.sample_count = sampleCount;
		pass.swapchain.color_format = SG_PIXELFORMAT_RGBA8;
		pass.swapchain.depth_format = SG_PIXELFORMAT_DEPTH_STENCIL;
		pass.swapchain.gl.framebuffer = 0;
		sg_begin_pass(&pass);
		sg_apply_pipeline(quad.pipeline);
		sg_bindings bindings{};
		bindings.vertex_buffers[0] = quad.vertices;
		bindings.index_buffer = quad.indices;
		sg_apply_bindings(&bindings);
		Uniforms uniforms{};
		//column-major: x and y from [0,1] to [-1,1], z from [-1,1] to [-1,1] (depth 0.5 at z = 0)
		uniforms.mvp[0] = 2.f; uniforms.mvp[5] = 2.f; uniforms.mvp[10] = -1.f; uniforms.mvp[12] = -1.f; uniforms.mvp[13] = -1.f; uniforms.mvp[15] = 1.f;
		uniforms.color[1] = 1.f; uniforms.color[3] = 1.f;
		sg_range range = SG_RANGE(uniforms);
		sg_apply_uniforms(0, &range);
		sg_draw(0, 6, 1);
		sg_end_pass();
		sg_commit();
		ModernGL::EndSokolPass();
	}

	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//the frame and its check
	bool Near(const unsigned char* pixel, const Region& region)
	{
		return std::abs((int)pixel[0] - region.r) < 40 && std::abs((int)pixel[1] - region.g) < 40 && std::abs((int)pixel[2] - region.b) < 40;
	}

	//! read the pixel at a fraction of the window from the back buffer
	void ReadPixel(float x, float y, unsigned char* rgba)
	{
		if (ModernGL::GL().loaded) { ModernGL::GL().BindFramebuffer(GL_READ_FRAMEBUFFER, 0); }
		glReadBuffer(GL_BACK);
		glPixelStorei(GL_PACK_ALIGNMENT, 1);
		glReadPixels((int)(x * width), (int)(y * height), 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, rgba);
	}

	//! one frame: A, the sokol pass with the hand-over, C (a display list made before sg_setup), D, E; then the
	//! regions read back; the wrong regions in a string, empty if all are right
	STDstring Frame(const SokolQuad& quad, GLuint displayList, int sampleCount, float& depthB)
	{
		glViewport(0, 0, width, height);
		LegacyClear();
		LegacyOrtho();
		LegacyQuad(0.05f, 0.1f, 0.30f, 0.9f, 1, 0, 0);
		SokolPass(quad, width, height, sampleCount);
		glCallList(displayList);
		LegacyQuad(0.70f, 0.1f, 0.95f, 0.45f, 1, 0, 1);
		LegacyClientArrayQuad(0.40f, 0.02f, 0.60f, 0.08f, 0, 1, 1);
		glFinish();
		STDstring wrong;
		for (int i = 0; i < numberOfRegions; i++)
		{
			unsigned char pixel[4] = { 0, 0, 0, 0 };
			ReadPixel(regions[i].x, regions[i].y, pixel);
			if (!Near(pixel, regions[i]))
			{
				wrong += STDstring(wrong.empty() ? "" : ", ") + regions[i].name + " = (" + EXUstd::ToString((Index)pixel[0]) + ","
					+ EXUstd::ToString((Index)pixel[1]) + "," + EXUstd::ToString((Index)pixel[2]) + ")";
			}
		}
		depthB = -1.f;
		if (ModernGL::GL().loaded) { ModernGL::GL().BindFramebuffer(GL_READ_FRAMEBUFFER, 0); }
		glReadPixels((int)(0.5f * width), (int)(0.5f * height), 1, 1, GL_DEPTH_COMPONENT, GL_FLOAT, &depthB);
		return wrong;
	}
}

namespace ModernGL
{
	std::vector<std::pair<STDstring, STDstring>> SelfTest()
	{
		std::vector<std::pair<STDstring, STDstring>> results;
		auto Result = [&results](const STDstring& key, const STDstring& value) { results.push_back({ key, value }); };
#if defined(__APPLE__)
		Result("context", "not available on macOS: no compatibility profile above GL 2.1, the legacy and the modern renderer cannot share a context");
		return results;
#else
		if (!glfwInit()) { Result("context", "glfwInit failed"); return results; }

		//the window and the context as the renderer creates them: no version hints (the highest compatibility
		//context the driver gives), multisampling 4, hidden
		glfwDefaultWindowHints();
		glfwWindowHint(GLFW_SAMPLES, 4);
		glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
		GLFWwindow* window = glfwCreateWindow(width, height, "Exudyn modern renderer self-test", nullptr, nullptr);
		if (window == nullptr) { glfwTerminate(); Result("context", "glfwCreateWindow failed"); return results; }
		glfwMakeContextCurrent(window);
		glfwSwapInterval(0);
		const bool loaded = Load();
		ContextInfo info = Info();
		const int sampleCount = info.samples > 1 ? info.samples : 1;
		Result("context", info.version + " / " + info.renderer + " / " + (info.core ? "core" : "compatibility") + " / samples " + EXUstd::ToString(info.samples)
			+ (loaded ? "" : " / entry points of GL 3.3 missing"));
		if (!loaded || info.major < 4 || (info.major == 4 && info.minor < 1) || info.core)
		{
			Result("sequence", "not available: the context is below GL 4.1 or a core profile");
			glfwDestroyWindow(window);
			glfwTerminate();
			return results;
		}

		//a display list made before sg_setup, drawn after the pass (C)
		GLuint displayList = glGenLists(1);
		glNewList(displayList, GL_COMPILE);
		LegacyQuad(0.70f, 0.5f, 0.95f, 0.9f, 0, 0, 1);
		glEndList();

		ResetSokolLog();
		sg_desc desc{};
		desc.environment.defaults.color_format = SG_PIXELFORMAT_RGBA8;
		desc.environment.defaults.depth_format = SG_PIXELFORMAT_DEPTH_STENCIL;
		desc.environment.defaults.sample_count = sampleCount;
		desc.logger.func = SokolLog;
		double start = Now();
		LegacyOrtho();
		sg_setup(&desc);
		Result("sgSetup", EXUstd::ToString(1000. * (Now() - start)) + " ms, valid=" + EXUstd::ToString((Index)sg_isvalid())
			+ ", backend=" + EXUstd::ToString((Index)sg_query_backend()) + " (GLCORE=" + EXUstd::ToString((Index)SG_BACKEND_GLCORE) + ")");
		if (!sg_isvalid())
		{
			Result("sequence", "not available: sg_setup failed; " + SokolLogSummary());
			glfwDestroyWindow(window);
			glfwTerminate();
			return results;
		}

		SokolQuad quad = MakeSokolQuad(0.375f, 0.1f, 0.625f, 0.9f, sampleCount);
		STDstring wrong;
		float depthB = -1.f;
		for (int k = 0; k < 4; k++) { wrong = Frame(quad, displayList, sampleCount, depthB); glfwSwapBuffers(window); glfwPollEvents(); }
		const bool depthOk = depthB > 0.45f && depthB < 0.55f;
		Result("sequence", wrong.empty() && depthOk ? "ok" : ("WRONG: " + wrong + (depthOk ? "" : " depth of B " + EXUstd::ToString(depthB))));
		Result("depthB", EXUstd::ToString(depthB));
		Result("glErrors", EXUstd::ToString(DrainErrors()));
		Result("sokolLog", SokolLogSummary());

		//a second window drawn with the context of the first, created as the renderer creates the windows of the views 1-3
		if (!SharedContextAvailable()) { Result("secondWindow", "not available: no shared context on this platform"); }
		else
		{
			const bool withoutContext = ViewWindowWithoutContext();
			glfwWindowHint(GLFW_CLIENT_API, withoutContext ? GLFW_NO_API : GLFW_OPENGL_API);
			glfwWindowHint(GLFW_SAMPLES, sampleCount);
			glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
			GLFWwindow* second = glfwCreateWindow(width, height, "Exudyn modern renderer self-test, view 1", nullptr, withoutContext ? nullptr : window);
			glfwDefaultWindowHints();
			STDstring error;
			if (second == nullptr) { Result("secondWindow", STDstring("WRONG: glfwCreateWindow ") + (withoutContext ? "with GLFW_NO_API" : "with a shared context") + " failed"); }
			else if (!AttachWindowToContext(window, second, error)) { Result("secondWindow", "WRONG: " + error); }
			else if (!MakeContextCurrent(window, second)) { Result("secondWindow", "WRONG: the context could not be made current on the second window"); }
			else
			{
				STDstring wrongSecond;
				float depthSecond = -1.f;
				for (int k = 0; k < 2; k++) { wrongSecond = Frame(quad, displayList, sampleCount, depthSecond); SwapBuffers(second); glfwPollEvents(); }
				Index errors = DrainErrors();
				Result("secondWindow", wrongSecond.empty() && errors == 0 ? "ok" : ("WRONG: " + wrongSecond + " GL errors " + EXUstd::ToString(errors)));
				MakeContextCurrent(window, nullptr);
			}
			if (second != nullptr) { glfwDestroyWindow(second); }
		}

		//the cost of the hand-over
		{
			const int n = 2000;
			double t = Now();
			for (int i = 0; i < n; i++) { sg_reset_state_cache(); }
			glFinish();
			double reset = (Now() - t) / n;
			t = Now();
			for (int i = 0; i < n; i++) { glPushAttrib(GL_ALL_ATTRIB_BITS); glPushClientAttrib(GL_CLIENT_ALL_ATTRIB_BITS); glPopClientAttrib(); glPopAttrib(); }
			glFinish();
			double pushPop = (Now() - t) / n;
			Result("cost", "sg_reset_state_cache " + EXUstd::ToString(1e6 * reset) + " us, push/pop of the legacy state " + EXUstd::ToString(1e6 * pushPop) + " us");
		}

		sg_destroy_buffer(quad.indices);
		sg_destroy_buffer(quad.vertices);
		sg_destroy_pipeline(quad.pipeline);
		sg_destroy_shader(quad.shader);
		sg_shutdown();
		glDeleteLists(displayList, 1);
		glfwDestroyWindow(window);
		glfwTerminate();
		return results;
#endif
	}
}

#endif //EXUDYN_MODERN_RENDERER
