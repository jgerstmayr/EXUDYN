/** ***********************************************************************************************
* @brief        The implementation of sokol_gfx.h (include/sokol) with its OpenGL core backend, one instance per
*               process; its assertions raise the Exudyn error (ModernGL::SokolAssertFailed), its log goes to the
*               logger given at sg_setup (ModernGL::SokolLog). No GL header before it: on Windows sokol_gfx loads
*               the GL entry points itself. Compiled only with EXUDYN_MODERN_RENDERER; with EXUDYN_MODERN_METAL the
*               implementation is in ModernMetal.mm, as the Metal backend of sokol_gfx is Objective-C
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

#include "Utilities/BasicDefinitions.h" //EXUDYN_MODERN_RENDERER

#if defined(EXUDYN_MODERN_RENDERER) && !defined(EXUDYN_MODERN_METAL)

namespace ModernGL { void SokolAssertFailed(const char* condition, const char* file, int line); } //ModernGL.h, which brings GL headers

#define SOKOL_IMPL
#if defined(EXUDYN_MODERN_D3D11)
	#define SOKOL_D3D11 //the Direct3D 11 backend (ModernD3D11.cpp): the HLSL of the generated shaders is compiled by d3dcompiler_47.dll at the first start
#else
	#define SOKOL_GLCORE
#endif
#if defined(_DEBUG) || defined(_MYDEBUG)
	#define SOKOL_DEBUG //the validation layer and glGetError after the GL calls, in debug builds only
#endif
#define SOKOL_ASSERT(c) do { if (!(c)) { ModernGL::SokolAssertFailed(#c, __FILE__, __LINE__); } } while (0)
#include "sokol_gfx.h"

#endif //EXUDYN_MODERN_RENDERER && !EXUDYN_MODERN_METAL
