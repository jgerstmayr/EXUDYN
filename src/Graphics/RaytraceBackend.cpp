/** ***********************************************************************************************
* @brief        The raytracer behind the RenderBackend interface (#4183): the frame of the raytracer shown in
*               the window of the view; declared in GlfwClient.h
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

#include "Graphics/GlfwClient.h"
#include "Graphics/Raytracing.h"

#ifdef USE_GLFW_GRAPHICS

RaytraceBackend::RaytraceBackend(RendererService& serviceInit) : service(serviceInit), raytracer(std::make_unique<Raytracer>()) {}
RaytraceBackend::~RaytraceBackend() {}

void RaytraceBackend::RenderView(Index viewID, int width, int height)
{
	raytracer->keepWindowAlive = []() { GlfwPollEvents(); }; //the events of the window during a long frame (raytracer.keepWindowActive)
	raytracer->SoftwareRenderer(viewID, service.basicVisualizationSystemContainer, *service.visSettings, service.renderViews.View(viewID).input, service.selection);
	raytracer->keepWindowAlive = nullptr;

	Index imageWidth, imageHeight;
	const ResizableArray<unsigned char>* image = raytracer->LastImage(imageWidth, imageHeight);
	if (image != nullptr) { service.RealtimeBackend().PresentImage(viewID, *image, imageWidth, imageHeight, width, height); } //drawn by the backend of the run: the window may have no GL context
}

#endif //USE_GLFW_GRAPHICS
