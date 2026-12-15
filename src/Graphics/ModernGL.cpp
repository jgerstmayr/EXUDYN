/** ***********************************************************************************************
* @brief        The GL side of the modern renderer: the entry points, the context info, the hand-over sequence
*               between the legacy drawing and a sokol_gfx pass, the one context for all views (WGL on Windows,
*               GLX on X11), the hooks of sokol_gfx; declared in ModernGL.h. Compiled only with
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
	#define GLFW_EXPOSE_NATIVE_X11
	#define GLFW_EXPOSE_NATIVE_GLX
	#include <GLFW/glfw3native.h> //last: Xlib.h defines None, Status, ...
#endif

namespace ModernGL
{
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

#endif //EXUDYN_MODERN_RENDERER
