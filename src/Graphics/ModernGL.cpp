/** ***********************************************************************************************
* @brief        The GL side of the modern renderer: the entry points, the context info, the hand-over sequence
*               between the legacy drawing and a sokol_gfx pass, the one context for all views (WGL on Windows,
*               GLX on X11), the hooks of sokol_gfx (ModernGL.h); and the ModernPlatform functions of the GL
*               backend (ModernPlatform.h), compiled without EXUDYN_MODERN_D3D11 and EXUDYN_MODERN_METAL; with
*               Metal only the hooks and the answers on the one context. Compiled only with EXUDYN_MODERN_RENDERER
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

#ifdef EXUDYN_MODERN_RENDERER

#include "Utilities/BasicFunctions.h" //EXUstd::ToString
#include "sokol_gfx.h" //the API; the implementation is SokolImpl.cpp
#include <mutex>
#include <deque>

#if defined(_WIN32)
	#ifndef WIN32_LEAN_AND_MEAN
	#define WIN32_LEAN_AND_MEAN
	#endif
	#ifndef NOMINMAX
	#define NOMINMAX
	#endif
	#define GLFW_EXPOSE_NATIVE_WIN32
	#define GLFW_EXPOSE_NATIVE_WGL
	#include <GLFW/glfw3native.h> //last: windows.h
#elif defined(__EXUDYN__LINUX__) && !defined(__APPLE__)
	//not glfw3native.h, which includes X11/extensions/Xrandr.h (libxrandr-dev) that nothing here needs: the three
	//functions of it used here are declared below (#4238)
	#include <GLFW/glfw3.h>
	#include <X11/Xlib.h>
	#include <GL/glx.h> //last: Xlib.h defines None, Status, ...
	extern "C"
	{
		Display* glfwGetX11Display(void);
		Window glfwGetX11Window(GLFWwindow* window);
		GLXContext glfwGetGLXContext(GLFWwindow* window);
	}
#endif

namespace ModernGL
{
#ifndef EXUDYN_MODERN_METAL //the GL of the modern renderer; a Metal build has its GL windows for the legacy renderer only
	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//the entry points
	Functions& GL()
	{
		static Functions functions;
		return functions;
	}

	bool Load()
	{
		Functions& f = GL();
		f.GenFramebuffers = (PFNGLGENFRAMEBUFFERSPROC)glfwGetProcAddress("glGenFramebuffers");
		f.DeleteFramebuffers = (PFNGLDELETEFRAMEBUFFERSPROC)glfwGetProcAddress("glDeleteFramebuffers");
		f.BindFramebuffer = (PFNGLBINDFRAMEBUFFERPROC)glfwGetProcAddress("glBindFramebuffer");
		f.FramebufferTexture2D = (PFNGLFRAMEBUFFERTEXTURE2DPROC)glfwGetProcAddress("glFramebufferTexture2D");
		f.CheckFramebufferStatus = (PFNGLCHECKFRAMEBUFFERSTATUSPROC)glfwGetProcAddress("glCheckFramebufferStatus");
		f.UseProgram = (PFNGLUSEPROGRAMPROC)glfwGetProcAddress("glUseProgram");
		f.BindVertexArray = (PFNGLBINDVERTEXARRAYPROC)glfwGetProcAddress("glBindVertexArray");
		f.BindBuffer = (PFNGLBINDBUFFERPROC)glfwGetProcAddress("glBindBuffer");
		f.BindSampler = (PFNGLBINDSAMPLERPROC)glfwGetProcAddress("glBindSampler");
		f.ActiveTexture = (PFNGLACTIVETEXTUREPROC)glfwGetProcAddress("glActiveTexture");
		f.loaded = f.GenFramebuffers && f.DeleteFramebuffers && f.BindFramebuffer && f.FramebufferTexture2D
			&& f.CheckFramebufferStatus && f.UseProgram && f.BindVertexArray && f.BindBuffer && f.BindSampler && f.ActiveTexture;
		return f.loaded;
	}

	ContextInfo Info()
	{
		ContextInfo info;
		const char* version = (const char*)glGetString(GL_VERSION);
		const char* renderer = (const char*)glGetString(GL_RENDERER);
		info.version = version ? version : "";
		info.renderer = renderer ? renderer : "";
		GLint major = 0, minor = 0, mask = 0, samples = 0;
		glGetIntegerv(GL_MAJOR_VERSION, &major);	//an error below GL 3.0: the values stay 0
		glGetIntegerv(GL_MINOR_VERSION, &minor);
		glGetIntegerv(GL_CONTEXT_PROFILE_MASK, &mask);
		glGetIntegerv(GL_SAMPLES, &samples);
		DrainErrors();
		info.major = major;
		info.minor = minor;
		info.core = (mask & GL_CONTEXT_CORE_PROFILE_BIT) != 0;
		info.samples = samples;
		return info;
	}

	Index DrainErrors()
	{
		Index n = 0;
		while (glGetError() != GL_NO_ERROR && n < 1000) { n++; }
		return n;
	}

	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//the hand-over sequence
	void BeginSokolPass()
	{
		glPushAttrib(GL_ALL_ATTRIB_BITS);
		glPushClientAttrib(GL_CLIENT_ALL_ATTRIB_BITS);
		sg_reset_state_cache();
	}

	void EndSokolPass()
	{
		glPopClientAttrib();
		glPopAttrib();
		const Functions& f = GL();
		if (f.loaded)
		{
			f.UseProgram(0);
			f.BindVertexArray(0);
			f.BindBuffer(GL_ARRAY_BUFFER, 0);
			f.BindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
			f.BindFramebuffer(GL_FRAMEBUFFER, 0);
			for (GLuint unit = 0; unit < 4; unit++) { f.BindSampler(unit, 0); }
			f.ActiveTexture(GL_TEXTURE0);
		}
	}
#endif //!EXUDYN_MODERN_METAL

	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//the one context for all views
#if defined(_WIN32)
	bool SharedContextAvailable() { return true; }
	bool ViewWindowWithoutContext() { return true; }

	bool AttachWindowToContext(GLFWwindow* mainWindow, GLFWwindow* window, STDstring& error)
	{
		HDC mainDC = GetDC(glfwGetWin32Window(mainWindow)); //GLFW windows own their DC (CS_OWNDC): no release
		HDC dc = GetDC(glfwGetWin32Window(window));
		if (!mainDC || !dc) { error = "no device context"; return false; }
		int pixelFormat = GetPixelFormat(mainDC);
		PIXELFORMATDESCRIPTOR descriptor;
		if (pixelFormat == 0 || !DescribePixelFormat(mainDC, pixelFormat, sizeof(descriptor), &descriptor))
		{
			error = "the pixel format of the main window is unknown"; return false;
		}
		if (!SetPixelFormat(dc, pixelFormat, &descriptor))
		{
			error = "SetPixelFormat failed for pixel format " + EXUstd::ToString(pixelFormat); return false;
		}
		return true;
	}

	bool MakeContextCurrent(GLFWwindow* mainWindow, GLFWwindow* window)
	{
		if (window == nullptr) { glfwMakeContextCurrent(mainWindow); return true; }
		HDC dc = GetDC(glfwGetWin32Window(window));
		return wglMakeCurrent(dc, glfwGetWGLContext(mainWindow)) != 0;
	}

	void SwapBuffers(GLFWwindow* window)
	{
		::SwapBuffers(GetDC(glfwGetWin32Window(window)));
	}
#elif defined(__EXUDYN__LINUX__) && !defined(__APPLE__)
	bool SharedContextAvailable() { return glfwGetX11Display() != nullptr; }
	bool ViewWindowWithoutContext() { return false; }

	bool AttachWindowToContext(GLFWwindow* mainWindow, GLFWwindow* window, STDstring& error)
	{
		Display* display = glfwGetX11Display();
		::Window x11Window = glfwGetX11Window(window);
		GLXContext context = glfwGetGLXContext(mainWindow);
		if (display == nullptr || x11Window == 0 || context == nullptr) { error = "no X11 window or GLX context (Wayland without XWayland?)"; return false; }

		int configID = 0;
		glXQueryContext(display, context, GLX_FBCONFIG_ID, &configID);
		int attributes[] = { GLX_FBCONFIG_ID, configID, None };
		int count = 0;
		GLXFBConfig* configs = glXChooseFBConfig(display, DefaultScreen(display), attributes, &count);
		if (configs == nullptr || count == 0) { error = "the framebuffer configuration of the context was not found"; return false; }
		XVisualInfo* visual = glXGetVisualFromFBConfig(display, configs[0]);
		XFree(configs);
		if (visual == nullptr) { error = "the framebuffer configuration of the context has no visual"; return false; }
		VisualID contextVisual = visual->visualid;
		XFree(visual);

		XWindowAttributes windowAttributes;
		XGetWindowAttributes(display, x11Window, &windowAttributes);
		if (windowAttributes.visual == nullptr || windowAttributes.visual->visualid != contextVisual)
		{
			error = "the visual of the window (" + EXUstd::ToString(windowAttributes.visual ? (Index)windowAttributes.visual->visualid : 0)
				+ ") is not that of the context (" + EXUstd::ToString((Index)contextVisual) + ")";
			return false;
		}
		return true;
	}

	bool MakeContextCurrent(GLFWwindow* mainWindow, GLFWwindow* window)
	{
		if (window == nullptr) { glfwMakeContextCurrent(mainWindow); return true; }
		return glXMakeCurrent(glfwGetX11Display(), glfwGetX11Window(window), glfwGetGLXContext(mainWindow)) == True;
	}

	void SwapBuffers(GLFWwindow* window)
	{
		glXSwapBuffers(glfwGetX11Display(), glfwGetX11Window(window));
	}
#else
	bool SharedContextAvailable() { return false; }
	bool ViewWindowWithoutContext() { return true; }
	bool AttachWindowToContext(GLFWwindow*, GLFWwindow*, STDstring& error) { error = "not available on this platform"; return false; }
	bool MakeContextCurrent(GLFWwindow* mainWindow, GLFWwindow* window) { if (window == nullptr) { glfwMakeContextCurrent(mainWindow); return true; } return false; }
	void SwapBuffers(GLFWwindow*) {}
#endif

	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//the hooks of sokol_gfx
	void SokolAssertFailed(const char* condition, const char* file, int line)
	{
		const char* name = file ? file : "";
		for (const char* c = name; *c; c++) { if (*c == '/' || *c == '\\') { name = c + 1; } }
		SysError(STDstring("sokol_gfx: the assertion '") + (condition ? condition : "") + "' failed (" + name + ":" + EXUstd::ToString(line) + ")");
	}

	static std::mutex logMutex;
	static LogCounters logCounters;
	static std::deque<STDstring> logMessages; //the last ones
	static const size_t logMessagesKept = 8;

	void SokolLog(const char* tag, uint32_t level, uint32_t item, const char* message, uint32_t line, const char* file, void*)
	{
		std::lock_guard<std::mutex> lock(logMutex);
		switch (level)
		{
		case 0: logCounters.panics++; break;
		case 1: logCounters.errors++; break;
		case 2: logCounters.warnings++; break;
		default: logCounters.infos++; break;
		}
		const char* levelName = level == 0 ? "panic" : level == 1 ? "error" : level == 2 ? "warning" : "info";
		STDstring text = STDstring(tag ? tag : "sg") + " " + levelName + " " + EXUstd::ToString((Index)item);
		if (message) { text += ": " + STDstring(message); }
		if (line) { text += " (" + STDstring(file ? file : "sokol_gfx.h") + ":" + EXUstd::ToString((Index)line) + ")"; }
		logMessages.push_back(text);
		if (logMessages.size() > logMessagesKept) { logMessages.pop_front(); }
	}

	LogCounters SokolLogCounters()
	{
		std::lock_guard<std::mutex> lock(logMutex);
		return logCounters;
	}

	void ResetSokolLog()
	{
		std::lock_guard<std::mutex> lock(logMutex);
		logCounters = LogCounters();
		logMessages.clear();
	}

	STDstring SokolLogSummary()
	{
		std::lock_guard<std::mutex> lock(logMutex);
		STDstring s = "panics=" + EXUstd::ToString(logCounters.panics) + " errors=" + EXUstd::ToString(logCounters.errors)
			+ " warnings=" + EXUstd::ToString(logCounters.warnings) + " infos=" + EXUstd::ToString(logCounters.infos);
		for (const STDstring& message : logMessages) { s += "; " + message; }
		return s;
	}
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//the platform functions of the GL backend: the context of the main window, shared by all views
#if !defined(EXUDYN_MODERN_D3D11) && !defined(EXUDYN_MODERN_METAL)
#include "Graphics/ModernPlatform.h"

//the GL enums of the read-back (GL 3.0), where the GL header of the platform lacks them
#ifndef GL_READ_FRAMEBUFFER
#define GL_READ_FRAMEBUFFER 0x8CA8
#endif
#ifndef GL_COLOR_ATTACHMENT0
#define GL_COLOR_ATTACHMENT0 0x8CE0
#endif
#ifndef GL_RGBA_INTEGER
#define GL_RGBA_INTEGER 0x8D99
#endif

namespace ModernPlatform
{
	namespace
	{
		int sampleCount = 1;

		//! the pixels of an image read through a framebuffer object of the context (sokol has no read-back)
		void ReadPixels(sg_image image, int x0, int y0, int nx, int ny, GLenum format, GLenum type, int packAlignment, void* pixels)
		{
			ModernGL::BeginSokolPass();
			sg_gl_image_info info = sg_gl_query_image_info(image);
			ModernGL::Functions& gl = ModernGL::GL();
			GLuint framebuffer = 0;
			gl.GenFramebuffers(1, &framebuffer);
			gl.BindFramebuffer(GL_READ_FRAMEBUFFER, framebuffer);
			gl.FramebufferTexture2D(GL_READ_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, info.tex[info.active_slot], 0);
			glPixelStorei(GL_PACK_ALIGNMENT, packAlignment);
			glReadPixels(x0, y0, nx, ny, format, type, pixels);
			glPixelStorei(GL_PACK_ALIGNMENT, 4);
			gl.BindFramebuffer(GL_READ_FRAMEBUFFER, 0);
			gl.DeleteFramebuffers(1, &framebuffer);
			ModernGL::EndSokolPass();
			ModernGL::DrainErrors();
		}
	}

	const char* BackendName() { return "opengl"; }
	bool WindowsWithoutAPI() { return false; }

	bool Initialize(GLFWwindow*, bool, int, STDstring& info, STDstring& error)
	{
		const bool loaded = ModernGL::Load();
		ModernGL::ContextInfo context = ModernGL::Info();
		info = context.version + " / " + context.renderer;
		const bool sufficient = loaded && !context.core && (context.major > 4 || (context.major == 4 && context.minor >= 1));
		if (!sufficient)
		{
			error = "the modern renderer needs OpenGL 4.1 in a compatibility context, this context is '" + context.version + (context.core ? "' (core profile)" : "'");
			return false;
		}
		sampleCount = context.samples > 1 ? context.samples : 1;
		return true;
	}

	void Shutdown() {}

	sg_environment Environment()
	{
		sg_environment environment{};
		environment.defaults.color_format = SG_PIXELFORMAT_RGBA8;
		environment.defaults.depth_format = SG_PIXELFORMAT_DEPTH_STENCIL;
		environment.defaults.sample_count = sampleCount;
		return environment;
	}

	int SampleCount() { return sampleCount; }
	sg_pixel_format ColorFormat() { return SG_PIXELFORMAT_RGBA8; }
	bool SoftwareDevice() { return false; }
	bool OriginTopLeft() { return false; }

	bool AttachWindow(GLFWwindow* mainWindow, GLFWwindow* window, STDstring& error)
	{
		if (window == mainWindow || !ModernGL::SharedContextAvailable()) { return true; } //the main window, or a view with a shared context of its own (macOS)
		return ModernGL::AttachWindowToContext(mainWindow, window, error);
	}

	void DetachWindow(GLFWwindow*) {}

	void MakeCurrent(GLFWwindow* mainWindow, GLFWwindow* window)
	{
		if (window == mainWindow || !ModernGL::SharedContextAvailable()) { glfwMakeContextCurrent(window); }
		else { ModernGL::MakeContextCurrent(mainWindow, window); }
	}

	void WindowTarget(sg_pass& pass, int width, int height, int samples)
	{
		pass.swapchain.width = width;
		pass.swapchain.height = height;
		pass.swapchain.sample_count = samples;
		pass.swapchain.color_format = SG_PIXELFORMAT_RGBA8;
		pass.swapchain.depth_format = SG_PIXELFORMAT_DEPTH_STENCIL;
		pass.swapchain.gl.framebuffer = 0;
	}

	void Present(GLFWwindow* window)
	{
		if (glfwGetWindowAttrib(window, GLFW_CLIENT_API) == GLFW_NO_API) { ModernGL::SwapBuffers(window); } //glfwSwapBuffers refuses a window without context
		else { glfwSwapBuffers(window); }
	}

	void BeginPasses() { ModernGL::BeginSokolPass(); }
	void EndPasses() { ModernGL::EndSokolPass(); }

	void PrepareFrameState()
	{
		glPolygonMode(GL_FRONT_AND_BACK, GL_FILL); //the legacy state the pass needs (ModernGL.h)
		glDisable(GL_ALPHA_TEST);
		glDisable(GL_COLOR_LOGIC_OP);
	}

	void RestoreFrameState()
	{
		glEnable(GL_DEPTH_TEST);
		glEnable(GL_BLEND);
		glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
		glDepthMask(GL_TRUE);
		glFrontFace(GL_CCW);
	}

	bool ReadImageRGB(sg_image image, int width, int height, uint8_t* rgb)
	{
		ReadPixels(image, 0, 0, width, height, GL_RGB, GL_UNSIGNED_BYTE, 1, rgb);
		return true;
	}

	bool ReadImageUInt(sg_image image, int, int x0, int y0, int nx, int ny, unsigned int* pixels)
	{
		ReadPixels(image, x0, y0, nx, ny, GL_RGBA_INTEGER, GL_UNSIGNED_INT, 4, pixels);
		return true;
	}

	std::vector<std::pair<STDstring, STDstring>> SelfTest(bool) { return ModernGL::SelfTest(); } //no software device on OpenGL
}
#endif //!EXUDYN_MODERN_D3D11 && !EXUDYN_MODERN_METAL

#endif //EXUDYN_MODERN_RENDERER
