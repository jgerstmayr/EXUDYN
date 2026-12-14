/** ***********************************************************************************************
* @brief        The interface of what draws the scene of a view into its window: the legacy OpenGL renderer or
*               the raytracer, chosen per view (#4183)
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
#ifndef RENDERBACKEND__H
#define RENDERBACKEND__H

#include "Utilities/BasicDefinitions.h"

//! what draws the scene of a view into the window of the view: the legacy OpenGL renderer (LegacyGLBackend) or the
//! raytracer (RaytraceBackend), chosen per view by view*.camera.useRaytracer. The renderer calls it with the context of
//! the window current, then draws the pixel overlays over its frame, saves the image and swaps the buffers; the
//! selection by the mouse and the read-back of the frame are not its part
class RenderBackend
{
public:
	virtual ~RenderBackend() = default;
	//! create what the backend needs in the context the views share (fonts, display lists), once when the renderer
	//! starts; viewID is the view whose window made the context
	virtual void Initialize(Index viewID) = 0;
	//! the scene of a view with its static overlay into the current context; width and height of the frame buffer
	virtual void RenderView(Index viewID, int width, int height) = 0;
	//! release what Initialize created; the context must be current
	virtual void Shutdown() = 0;
};

#endif
