/** ***********************************************************************************************
* @brief        The GL side of the modern renderer (RG28): the entry points beyond GL 1.1 that Exudyn's own code
*               calls, loaded through glfwGetProcAddress; the one GL context for all views (a window without a
*               context of its own, drawn with the context of the main window: WGL on Windows, GLX on X11); the
*               hand-over between the legacy fixed-function drawing and a sokol_gfx pass in one context; the hooks
*               of sokol_gfx (assert, log - of all backends); the self-test of the first step (M0). The
*               ModernPlatform functions of the GL backend (ModernPlatform.h) are in ModernGL.cpp, used in a build
*               without EXUDYN_MODERN_D3D11 and EXUDYN_MODERN_METAL (Linux; Windows with exudev build --modern-gl).
*               A Metal build (macOS) has only the hooks of sokol_gfx and the answers on the one context. Compiled
*               only with EXUDYN_MODERN_RENDERER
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
#ifndef MODERNGL__H
#define MODERNGL__H

#include "Utilities/BasicDefinitions.h"

#ifdef EXUDYN_MODERN_RENDERER

#ifndef EXUDYN_MODERN_METAL
#define GLFW_INCLUDE_GLEXT
#endif
#include <GLFW/glfw3.h>
#include <cstdint>
#include <string>
#include <vector>
#include <utility>

namespace ModernGL
{
#ifndef EXUDYN_MODERN_METAL
	//! the GL entry points beyond GL 1.1 that Exudyn's own code calls: the framebuffer objects of the read-back, and
	//! what the hand-over to the legacy drawing unbinds. sokol_gfx loads its own entry points (on Windows in sg_setup,
	//! on Linux and macOS the prototypes of the system headers), so these are only Exudyn's. Loaded by Load() with a
	//! current context; the context is one for all views, so one set serves the process
	struct Functions
	{
		PFNGLGENFRAMEBUFFERSPROC GenFramebuffers = nullptr;
		PFNGLDELETEFRAMEBUFFERSPROC DeleteFramebuffers = nullptr;
		PFNGLBINDFRAMEBUFFERPROC BindFramebuffer = nullptr;
		PFNGLFRAMEBUFFERTEXTURE2DPROC FramebufferTexture2D = nullptr;
		PFNGLCHECKFRAMEBUFFERSTATUSPROC CheckFramebufferStatus = nullptr;
		PFNGLUSEPROGRAMPROC UseProgram = nullptr;
		PFNGLBINDVERTEXARRAYPROC BindVertexArray = nullptr;
		PFNGLBINDBUFFERPROC BindBuffer = nullptr;
		PFNGLBINDSAMPLERPROC BindSampler = nullptr;
		PFNGLACTIVETEXTUREPROC ActiveTexture = nullptr;
		bool loaded = false;	//!< every entry point found
	};
	Functions& GL();		//!< the entry points of the process
	bool Load();			//!< load the entry points through glfwGetProcAddress; false if one is missing (a context below GL 3.3)

	//! what the current context is
	struct ContextInfo
	{
		int major = 0, minor = 0;	//!< GL_MAJOR_VERSION, GL_MINOR_VERSION (0 below GL 3.0)
		bool core = false;			//!< a core profile (no fixed-function drawing: the legacy renderer cannot draw in it)
		int samples = 0;			//!< GL_SAMPLES of the default framebuffer
		STDstring version;			//!< GL_VERSION
		STDstring renderer;			//!< GL_RENDERER
	};
	ContextInfo Info();
	Index DrainErrors();	//!< the number of pending glGetError codes; cleared

	//! the hand-over sequence between the legacy fixed-function drawing and a sokol_gfx pass in one compatibility
	//! context, as the prototype of the design measured it (docs/dev/design/modernRenderer.md section 1, decision 2):
	//! before the pass the legacy state is pushed and sokol's state cache reset (the legacy drawing changed GL state
	//! sokol believes it knows); after it the legacy state is popped and sokol's program, vertex array, buffers,
	//! framebuffer, samplers and active texture are unbound (the legacy drawing would otherwise draw with sokol's
	//! program - nothing drawn, GL errors, once a driver crash). The legacy side must not leave glPolygonMode(GL_LINE),
	//! GL_ALPHA_TEST or GL_COLOR_LOGIC_OP enabled before a pass, and sets its own glFrontFace: sokol leaves GL_CW
	void BeginSokolPass();
	void EndSokolPass();
#endif //!EXUDYN_MODERN_METAL

	//! the one GL context for all views: sokol_gfx keeps one vertex array, its framebuffers and one state cache, which
	//! the shared contexts of GLFW do not carry (the GL specification does not share them); so the windows of the
	//! views 1-3 are drawn with the context of the main window. On Windows the window is created with GLFW_NO_API,
	//! gets the pixel format of the main window and wglMakeCurrent takes the context to it; on X11 the window is
	//! created with a context of its own, which is never used, because only so it gets the visual of the main
	//! context (a GLFW_NO_API window has the default visual of the screen, which differs from a multisampled one), and
	//! glXMakeCurrent takes the main context to it; not on macOS, where the modern renderer draws with Metal
	bool SharedContextAvailable();
	//! true where the window of a view 1-3 is created with GLFW_NO_API (Windows); false where it needs a context of
	//! its own for its visual, shared with the main window and never used (X11)
	bool ViewWindowWithoutContext();
	//! prepare window (created as ViewWindowWithoutContext() says) to be drawn with the context of mainWindow; false
	//! with the reason in error
	bool AttachWindowToContext(GLFWwindow* mainWindow, GLFWwindow* window, STDstring& error);
	//! make the context of mainWindow current on window (prepared by AttachWindowToContext); window == nullptr: on
	//! mainWindow itself, through GLFW
	bool MakeContextCurrent(GLFWwindow* mainWindow, GLFWwindow* window);
	//! swap the buffers of a window drawn with the context of the main window (glfwSwapBuffers refuses a GLFW_NO_API window)
	void SwapBuffers(GLFWwindow* window);

	//! SOKOL_ASSERT of SokolImpl.cpp: raises the Exudyn error with the condition and the place, instead of ending the process
	void SokolAssertFailed(const char* condition, const char* file, int line);
	//! the logger given to sg_setup: counts by level, keeps the last messages
	void SokolLog(const char* tag, uint32_t level, uint32_t item, const char* message, uint32_t line, const char* file, void* user);
	struct LogCounters { Index panics = 0, errors = 0, warnings = 0, infos = 0; };
	LogCounters SokolLogCounters();
	void ResetSokolLog();
	STDstring SokolLogSummary();	//!< the counts and the last messages, one line

#if !defined(EXUDYN_MODERN_D3D11) && !defined(EXUDYN_MODERN_METAL)
	//! the self-test of M0 (ModernPlatform::SelfTest of the GL backend, python: exudyn.special.renderer.ModernRendererSelfTest()):
	//! a hidden window with the context as Exudyn creates it, sg_setup in it, the hand-over sequence with the legacy
	//! drawing before and after a sokol pass in one frame (the pixels of every part read back), a second window
	//! drawn with the same context, the cost of the hand-over; the renderer must not run. Returns key-value pairs:
	//! "context", "sgSetup", "sequence" ("ok" or what is wrong), "depthB", "glErrors", "sokolLog", "secondWindow"
	//! ("ok", "not available: ..." or what is wrong), "cost"
	std::vector<std::pair<STDstring, STDstring>> SelfTest();
#endif
}

#endif //EXUDYN_MODERN_RENDERER
#endif //MODERNGL__H
