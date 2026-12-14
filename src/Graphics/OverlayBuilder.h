/** ***********************************************************************************************
* @brief        The parts of the overlay of a view that both renderers build on the CPU as scene items: the static
*               overlay (texts, coordinate system, color bar, ruler, mouse cross) and the sensor traces; the pixel
*               overlays - scopes, controls, icon bar - are built into OverlayGraphics by their own builders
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
#ifndef OVERLAYBUILDER__H
#define OVERLAYBUILDER__H

#include "Graphics/GlfwClientBase.h" //GraphicsData, ViewInput, SelectionState, VisualizationSystemContainerBase

namespace OverlayBuilder
{
	//! the static overlay of a view as graphics data in the modelview coordinates of the orthographic frame: the
	//! computation info and the version, the status message with the mouse coordinates and the render state, the
	//! ruler, the color bar, the coordinate system, the world basis and the bounding box; the items carry
	//! itemIDstaticObject (drawn in front, not transformed), the shaded arrows itemIDstaticObjectShaded, the world basis
	//! and the bounding box itemIDstaticObjectWithoutZoff; flushData=false appends to graphicsData
	void GetGraphicsDataStatic(Index viewID, VisualizationSystemContainerBase* basicVisualizationSystemContainer,
		const VisualizationSettings& settings, GraphicsData& graphicsData, const ViewInput& input, const SelectionState& selection, bool flushData = true);

	//! the graphics data (of the first system) whose item color bar is shown, if no contour.outputVariable is selected;
	//! nullptr if none
	const GraphicsData* ItemColorBarData(VisualizationSystemContainerBase* basicVisualizationSystemContainer, const VisualizationSettings& settings);

	//! the sensor traces of visualizationSettings.sensors.traces as lines - position trace, vectors and triads -, global,
	//! each with the itemID of the sensor that drew it; the OpenGL renderer, the raytracer and GetGraphicsData use the same lines (#2877, #4142)
	//! viewID >= 0: none if the system of the traces is hidden in that view (#3442)
	void SensorTraceLines(VisualizationSystemContainerBase* visualizationSystemContainer, const VisualizationSettings& visSettings,
		ResizableArray<GLLine>& lines, Index viewID = -1);
}

#endif
