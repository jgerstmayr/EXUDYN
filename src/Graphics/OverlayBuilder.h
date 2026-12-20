/** ***********************************************************************************************
* @brief        The parts of the overlay of a view that both renderers build on the CPU as scene items: the static
*               overlay (texts, coordinate system, color bar, ruler, mouse cross), the sensor traces and the renderer
*               diagnosis (CTRL+F2); the pixel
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

	//! the primitives the real-time renderers draw for the scene of a view, each once (no shadow or selection pass), the
	//! static overlay not counted
	struct ScenePrimitiveCounts
	{
		Index triangles = 0;			//!< all faces: the triangles, the split 6-node triangles, the textured triangles, the triangles of the instances and of the spheres
		Index instanceTriangles = 0;	//!< of which the triangles of the instances (bodies drawn from their meshes, the small shapes)
		Index sphereTriangles = 0;		//!< of which the triangles of the spheres, at their resolution
		Index lines = 0;				//!< the lines, the split quadratic lines, the segments of the circles, the edges of the faces, the sensor traces, the spheres drawn as points (3 each)
		Index texts = 0;				//!< the texts of the items
		Index spheres = 0;				//!< the spheres, also those drawn as points
		Index instances = 0;			//!< the instances
	};

	//! the counts of ScenePrimitiveCounts for view viewID, by the switches of its scene (showFaces, showMeshFaces,
	//! showFaceEdges, showMeshEdges, showLines, hideMbs) as both renderers apply them; makes the split of the curved
	//! shapes as a renderer does; holds a read guard of the graphics data meanwhile
	ScenePrimitiveCounts CountScenePrimitives(Index viewID, VisualizationSystemContainerBase* basicVisualizationSystemContainer,
		const VisualizationSettings& settings);

	//! the renderer diagnosis of a view (CTRL+F2): what draws, the rates and the scene
	struct RendererDiagnosis
	{
		bool shown = false;				//!< window.showRendererDiagnosis of the view (CTRL+F2): the lines are shown in the status line
		STDstring drawingMode;			//!< the renderer and its device, e.g. 'modern renderer: Direct3D 11 (feature level 11.1) / <adapter> / samples 4'
		float framesPerSecond = 0.f;	//!< the frames of the view per second, over at least diagnosisInterval
		float drawTime = 0.f;			//!< the mean time in seconds the CPU takes to draw the scene of a frame (the backend's RenderView)
		float updatesPerSecond = 0.f;	//!< the builds of the graphics data per second, of all systems, over at least diagnosisInterval
		float buildTime = 0.f;			//!< the mean time in seconds of a build of the graphics data in the render loop
		Index width = 0, height = 0;	//!< the size of the frame in pixels
		float displayScaling = 1.f;		//!< the display scaling of the window
		ScenePrimitiveCounts counts;
	};
	constexpr double diagnosisInterval = 0.5;	//!< seconds over which the rates of the diagnosis are measured

	//! the lines of the diagnosis as the status line shows them
	STDstring RendererDiagnosisText(const RendererDiagnosis& diagnosis);
}

#endif
