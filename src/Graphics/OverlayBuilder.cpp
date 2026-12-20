/** ***********************************************************************************************
* @brief        The static overlay of a view and the sensor traces, built on the CPU for both renderers; the
*               declarations in OverlayBuilder.h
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

#include "Graphics/OverlayBuilder.h"
#include "Graphics/VisualizationSystemContainer.h" //BodyGraphicsData of the primitives
#include "Graphics/VisualizationPrimitives.h" //the arrows of the coordinate system, the world basis
#include "System/versionCpp.h"

#include <cmath>
#include <cstdio>
#include <unordered_map>

namespace OverlayBuilder
{

	//! the sensor traces as lines, see OverlayBuilder.h
	void SensorTraceLines(VisualizationSystemContainerBase* visualizationSystemContainer, const VisualizationSettings& visSettings,
		ResizableArray<GLLine>& lines, Index viewID)
	{
		lines.SetNumberOfItems(0);
		const VSettingsTraces& traces = visSettings.sensors.traces;
		if (!traces.showPositionTrace && !traces.showVectors && !traces.showTriads) { return; }
		if (SystemHiddenInView(viewID, traces.sensorsMbsNumber, visSettings)) { return; } //view[viewID].scene.hideMbs (#3442)

		const ArrayIndex& positionSensors = traces.listOfPositionSensors;
		const ArrayIndex& vectorSensors = traces.listOfVectorSensors;
		const ArrayIndex& triadSensors = traces.listOfTriadSensors;
		Index positionsShowEvery = EXUstd::Maximum(1, traces.positionsShowEvery); //max in order to avoid crash in case of 0 or negative numbers
		Index vectorsShowEvery = EXUstd::Maximum(1, traces.vectorsShowEvery);
		Index triadsShowEvery = EXUstd::Maximum(1, traces.triadsShowEvery);
		const ArrayFloat& edgeColors = traces.traceColors;
		bool showVectors = traces.showVectors && (positionSensors.NumberOfItems() == vectorSensors.NumberOfItems());
		bool showTriads = traces.showTriads && (positionSensors.NumberOfItems() == triadSensors.NumberOfItems());
		float vectorScaling = traces.vectorScaling;
		float triadSize = traces.triadSize;

		Vector3DList positions;
		Vector3DList vectors;
		Matrix3DList triads;
		Vector values;
		GLLine line;
		auto Add = [&lines, &line, &traces](const Float3& p0, const Float3& p1, const Float4& color, Index sensorNumber)
		{
			line.itemID = Index2ItemID(sensorNumber, ItemType::Sensor, traces.sensorsMbsNumber); //the sensor that drew the line
			line.point1 = p0; line.point2 = p1; line.color1 = color; line.color2 = color;
			lines.Append(line);
		};

		//if there is no list of position sensors, all sensors are taken as long as there are any
		Index i = 0;
		bool further = true;
		while ((positionSensors.NumberOfItems() > 0 && i < positionSensors.NumberOfItems()) || (positionSensors.NumberOfItems() == 0 && further))
		{
			Float4 color({ 0.f, 0.f, 0.f, 1.f });
			if (edgeColors.NumberOfItems() >= (i + 1) * 4)
			{
				for (Index j = 0; j < 4; j++) { color[j] = edgeColors[i * 4 + j]; }
			}
			Index positionSensorIndex = i < positionSensors.NumberOfItems() ? positionSensors[i] : i;
			Index vectorSensorIndex = (i < vectorSensors.NumberOfItems() && showVectors) ? vectorSensors[i] : -1;
			Index triadSensorIndex = (i < triadSensors.NumberOfItems() && showTriads) ? triadSensors[i] : -1;

			further = visualizationSystemContainer->GetSensorsPositionsVectorsLists(traces.sensorsMbsNumber, positionSensorIndex,
				vectorSensorIndex, triadSensorIndex, positions, vectors, triads, values, traces);

			auto P = [&positions](Index j) { return Float3({ (float)positions[j][0], (float)positions[j][1], (float)positions[j][2] }); };
			Index n = positions.NumberOfItems();
			if (traces.showPositionTrace)
			{
				Index jLast = -1;
				for (Index j = 0; j < n; j++)
				{
					if (j % positionsShowEvery == 0 || j == n - 1)
					{
						if (jLast != -1) { Add(P(jLast), P(j), color, positionSensorIndex); }
						jLast = j;
					}
				}
			}
			for (Index j = 0; j < n; j++)
			{
				if (j < vectors.NumberOfItems() && (j % vectorsShowEvery == 0 || j == vectors.NumberOfItems() - 1))
				{
					const Vector3D& v = vectors[j];
					Add(P(j), P(j) + vectorScaling * Float3({ (float)v[0], (float)v[1], (float)v[2] }), color, vectorSensorIndex);
				}
				if (j < triads.NumberOfItems() && (j % triadsShowEvery == 0 || j == triads.NumberOfItems() - 1))
				{
					const Matrix3D& m = triads[j];
					for (Index k = 0; k < 3; k++)
					{
						Float4 axisColor({ k == 0 ? 1.f : 0.f, k == 1 ? 1.f : 0.f, k == 2 ? 1.f : 0.f, color[3] });
						Add(P(j), P(j) + triadSize * Float3({ (float)m(0, k), (float)m(1, k), (float)m(2, k) }), axisColor, triadSensorIndex);
					}
				}
			}
			i++;
		}
	}

	//! the distance of the major ticks of the ruler: 1, 2 or 5 times a power of 10, at least minimumPixels apart (#2244)
	static Real RulerTickSpacing(Real unitsPerPixel, Real minimumPixels)
	{
		Real target = unitsPerPixel * minimumPixels;
		if (!(target > 0.)) { return 1.; }
		Real power = std::pow(10., std::floor(std::log10(target)));
		for (Real factor : { 1., 2., 5., 10. })
		{
			if (factor * power >= target * (1. - 1e-12)) { return factor * power; }
		}
		return 10. * power;
	}

	//! a ruler along the bottom and the left border, in model units of the orthographic view: major ticks with labels and four
	//! minor ticks between them; the labels are the coordinates of the view (as the mouse coordinates) or, with
	//! showCoordinates=false, the distance from the left or bottom end; the mouse position is marked (#2244)
	static void AddRuler(VisualizationSystemContainerBase* container, GraphicsData& graphicsData, const RenderState& state,
		float fontSize, const Float4& color, bool showCoordinates, bool markMouse, Index itemID)
	{
		const Index width = state.currentWindowSize[0];
		const Index height = state.currentWindowSize[1];
		if (width <= 0 || height <= 0 || !(state.zoom > 0.f)) { return; }
		const Real scaling = state.displayScaling > 0.f ? state.displayScaling : 1.;
		const Real unitsPerPixel = 2. * (Real)state.zoom / (Real)height;
		const Real spacing = RulerTickSpacing(unitsPerPixel, 80. * scaling);
		const Real majorLength = 10. * scaling; //pixels
		const Real minorLength = 5. * scaling;
		const Real cornerPixels = 2.5 * fontSize * scaling; //no label near the corner, where the two rulers meet

		//pixel (from bottom/left) to the 3D modelview coordinates of the overlay
		auto Point = [&](Real px, Real py) { return Vector3D({ (Real)container->PixelsToModelViewCoordinates2D((float)px, (float)py, width, height, state.zoom)[0],
			(Real)container->PixelsToModelViewCoordinates2D((float)px, (float)py, width, height, state.zoom)[1], 0. }); };
		auto Label = [](Real value, Real step)
		{
			char buffer[32];
			int digits = (int)EXUstd::Maximum(0., -std::floor(std::log10(step) + 1e-9));
			if (std::fabs(value) < 1e-9 * step) { value = 0.; }
			snprintf(buffer, sizeof(buffer), "%.*f", digits, value);
			return STDstring(buffer);
		};

		//the coordinates of the view at the bottom left corner; with showCoordinates=false the rulers start at 0
		Vector2D corner({ 0., 0. });
		if (showCoordinates) { corner = container->PixelsToOpenGLCoordinates2D(0., (double)height, state); } //y of the pixels from the top
		for (Index direction = 0; direction < 2; direction++) //0: horizontal ruler at the bottom, 1: vertical at the left
		{
			Index pixels = direction == 0 ? width : height;
			Real start = corner[direction];
			graphicsData.AddLine(direction == 0 ? Point(0, 0.5) : Point(0.5, 0), direction == 0 ? Point(width, 0.5) : Point(0.5, height),
				color, color, itemID);
			Real minor = spacing / 5.;
			Index first = (Index)std::ceil(start / minor - 1e-9);
			for (Index k = first; (k * minor - start) / unitsPerPixel <= (Real)pixels; k++)
			{
				Real value = k * minor;
				Real p = (value - start) / unitsPerPixel; //pixel along the ruler
				bool major = (k % 5 == 0);
				Real length = major ? majorLength : minorLength;
				graphicsData.AddLine(direction == 0 ? Point(p, 0) : Point(0, p), direction == 0 ? Point(p, length) : Point(length, p),
					color, color, itemID);
				if (major && p > cornerPixels && p < (Real)pixels - cornerPixels)
				{
					STDstring text = Label(value, spacing);
					if (direction == 0) { graphicsData.AddText(Point(p, length), color, text, fontSize * fontSmallFactor, -0.5f * (float)text.size(), 0.2f, itemID); }
					else { graphicsData.AddText(Point(length + 2. * scaling, p), color, text, fontSize * fontSmallFactor, 0.f, -0.3f, itemID); }
				}
			}
		}
		if (markMouse) //the mouse position on both rulers
		{
			Float4 markColor({ 0.3f, 0.9f, 0.3f, 1.f });
			Real px = (state.openGLcoordinates[0] - corner[0]) / unitsPerPixel;
			Real py = (state.openGLcoordinates[1] - corner[1]) / unitsPerPixel;
			graphicsData.AddLine(Point(px, 0), Point(px, 2. * majorLength), markColor, markColor, itemID);
			graphicsData.AddLine(Point(0, py), Point(2. * majorLength, py), markColor, markColor, itemID);
		}
	}

	const GraphicsData* ItemColorBarData(VisualizationSystemContainerBase* basicVisualizationSystemContainer, const VisualizationSettings& settings)
	{
		if (settings.contour.outputVariable != OutputVariableType::_None) { return nullptr; }
		ResizableArray<GraphicsData*>& graphicsDataList = basicVisualizationSystemContainer->GetGraphicsDataList();
		if (graphicsDataList.NumberOfItems() == 0 || graphicsDataList[0]->GetItemColorBarTitle() == nullptr) { return nullptr; }
		return graphicsDataList[0];
	}

	//! the static overlay of a view, see OverlayBuilder.h
	void GetGraphicsDataStatic(Index viewID, VisualizationSystemContainerBase* basicVisualizationSystemContainer,
		const VisualizationSettings& settings, GraphicsData& graphicsData, const ViewInput& input, const SelectionState& selection, bool flushData)
	{
		const VisualizationSettings* visSettings = &settings;
		RenderState* state = &basicVisualizationSystemContainer->GetRenderState(viewID);
		const VSettingsView& settingsView = GetSettingsView(viewID, *visSettings);

		if (flushData) { graphicsData.FlushData(); } //erase old data

		Matrix3DF rotationMV;
		Float3 translationMV;
		//get modelview transformation for this renderState
		//DELETE: state->GetRotationTranslationF(rotationMV, translationMV, false); //false=row-major
		state->GetRotationTranslationFWithMarker(rotationMV, translationMV,
			basicVisualizationSystemContainer, settingsView, false);

		Index drawCoordinateSystem = settingsView.scene.drawCoordinateSystem;

		Index itemID = itemIDstaticObject; //for raytracer, static objects are not transformed and always on top!
		float fontSize = settingsView.window.globalFontSize;
		float fontSizeScaled = fontSize * state->displayScaling; //for dimensions relative to font size; fontSize is scaled in DrawString functions later on!
	
		int width = state->currentWindowSize[0];
		int height = state->currentWindowSize[1];
		float zoom = state->zoom;

		const int textIndentPixels = 10; //left indentation for text
		const int textBottomPixels = 6; //bottom indentation for text
		Float4 textColor = visSettings->general.textColor;

		Index computationMessageNumberOfLines = 0; //compute offset for contour plot

		Index precision = EXUstd::Maximum(0, EXUstd::Minimum(visSettings->general.rendererPrecision-1, 16)); //reduce precision for smaller sceens

		// lambda function to convert float to string using captured precision and internal buffer
		auto F2Str = [&](double val) {
			const Index nCharMax = 24;
			char buf[nCharMax];
			snprintf(buf, nCharMax, "%7.*g", precision, val);
			return STDstring(buf);
			};

		//compute common coordinates in MODELVIEW:
		Float3 pTopLeft3D = basicVisualizationSystemContainer->PixelsToModelViewCoordinates((float)textIndentPixels,
			(float)(height), width, height, zoom); //fixed position, very top left window position
		Float3 pBottomRight3D = basicVisualizationSystemContainer->PixelsToModelViewCoordinates((float)width,
			(float)textBottomPixels, width, height, zoom); //fixed position, very bottom right window position
		Float3 pBottomLeft3D({ pTopLeft3D[0], pBottomRight3D[1], 0 });

		Float2 onePixel = basicVisualizationSystemContainer->PixelsToModelViewCoordinates2D(1, 1, width, height, zoom) -
			basicVisualizationSystemContainer->PixelsToModelViewCoordinates2D(0, 0, width, height, zoom);

		if (settingsView.window.showComputationInfo)
		{
			graphicsData.AddText(pTopLeft3D, textColor, "EXUDYN", fontSize * fontLargeFactor, 0, -0.95f, itemID);

			std::string message = basicVisualizationSystemContainer->GetComputationMessage(visSettings->general.showSolverInformation,
				visSettings->general.showSolutionInformation, visSettings->general.showSolverTime);
			if (visSettings->general.renderWindowString.size() != 0)
			{
				message = visSettings->general.renderWindowString + '\n' + message;
			}
			computationMessageNumberOfLines = EXUstd::Count(message, '\n');

			graphicsData.AddText(pTopLeft3D, textColor, message.c_str(), fontSize, 0, -(fontLargeFactor+0.85f), itemID);

			//+++++++++++++++++++
			//Exudyn version bottom-leftmost:
			STDstring versionString = STDstring("version ") + EXUstd::exudynVersion;
			graphicsData.AddText(pBottomRight3D, textColor, versionString.c_str(), fontSize * fontSmallFactor,
				-(float)versionString.size() - 1, 0, itemID);
		}

		//	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
		STDstring statusMessage = selection.rendererMessage;

		if (settingsView.window.showMouseCoordinates)
		{
			if (statusMessage.size() != 0) { statusMessage += "\n"; }

			Vector2D centerPoint({ (double)state->centerPoint[0], (double)state->centerPoint[1] });

			Vector2D lastPressedCoords = basicVisualizationSystemContainer->PixelsToOpenGLCoordinates2D(
				input.lastMousePressedX, input.lastMousePressedY, *state);

			if (basicVisualizationSystemContainer->IsAxisAlignedView(*state) && 
				settingsView.camera.perspective == 0 &&
				settingsView.camera.trackMarker < 0)
			{
				statusMessage += STDstring("mouse=(") + F2Str(state->openGLcoordinates[0]) + "," + F2Str(state->openGLcoordinates[1]) + ")";

				if (input.hasLastMousePressed)
				{
					statusMessage += ", last=(" + F2Str(lastPressedCoords[0]) + "," + F2Str(lastPressedCoords[1]) + "), dist=" +
						F2Str((state->openGLcoordinates - lastPressedCoords).GetL2Norm());
				}
				if (!settingsView.camera.useRaytracer)
				{
					float ratio = width / (float)height;
					Float4 colorCrossline = Float4({ 0.f,0.f,0.f,1.f });
					Vector3D pCenter({ state->openGLcoordinates[0] - centerPoint[0], state->openGLcoordinates[1] - centerPoint[1], 0. });
					Vector3D dX({ 2. * (Real)(state->zoom * ratio),0.,0. });
					Vector3D dY({ 0., 2. * (Real)state->zoom,0. });
					Real offCenter = 8. / (Real)state->currentWindowSize[1]; //do not show exact center

					for (Index i = 0; i < 1+Index(input.hasLastMousePressed); i++)
					{
						if (i == 1)
						{
							colorCrossline = Float4({ 0.3f,0.9f,0.3f,1.f });
							pCenter = Vector3D({ lastPressedCoords[0] - centerPoint[0], lastPressedCoords[1] - centerPoint[1], 0. });
						}
						graphicsData.AddLine(pCenter + offCenter * dX, pCenter + dX, colorCrossline, colorCrossline, itemID);
						graphicsData.AddLine(pCenter - offCenter * dX, pCenter - dX, colorCrossline, colorCrossline, itemID);
						graphicsData.AddLine(pCenter + offCenter * dY, pCenter + dY, colorCrossline, colorCrossline, itemID);
						graphicsData.AddLine(pCenter - offCenter * dY, pCenter - dY, colorCrossline, colorCrossline, itemID);
					}
				}
			}
			else
			{
				statusMessage += STDstring("mouse coordinates only shown in axis-aligned view with perspective=0 and not tracked marker");
			}

		}
		if (settingsView.window.showRenderStateInfo)
		{
			if (statusMessage.size() != 0) { statusMessage += "\n"; }

			//includes marker information
			Vector3D rotationVector = state->GetRotationVector(basicVisualizationSystemContainer, settingsView, true);
			//translationMV = state->centerPoint if trackMarker is deactivated!
			statusMessage += STDstring("modelview: zoom=") + F2Str(state->zoom) + 
				", rot=[" + F2Str(rotationVector[0]) + "," + F2Str(rotationVector[1]) + "," + F2Str(rotationVector[2]) + "]" +
				", center=[" + F2Str(translationMV[0]) + "," + F2Str(translationMV[1]) + "]";
		}
		if (state->rendererDiagnosis.size() != 0) //CTRL+F2
		{
			if (statusMessage.size() != 0) { statusMessage += "\n"; }
			statusMessage += state->rendererDiagnosis;
		}


		if (statusMessage.size() != 0)
		{
			graphicsData.AddText(pBottomLeft3D, textColor, statusMessage.c_str(), fontSize* fontSmallFactor,
				0, (float)EXUstd::Count(statusMessage, '\n'), itemID);
		}

		//the ruler, in orthographic views only (#2244)
		if (settingsView.window.showRuler && settingsView.camera.perspective == 0)
		{
			bool coordinates = basicVisualizationSystemContainer->IsAxisAlignedView(*state) && settingsView.camera.trackMarker < 0;
			AddRuler(basicVisualizationSystemContainer, graphicsData, *state, fontSize, textColor, coordinates,
				coordinates && settingsView.window.showMouseCoordinates && !settingsView.camera.useRaytracer, itemID);
		}

		const GraphicsData* itemColorBar = ItemColorBarData(basicVisualizationSystemContainer, settings); //the pressure of journal bearings (#4117)
		if (visSettings->contour.advanced.showColorBar && (visSettings->contour.outputVariable != OutputVariableType::_None || itemColorBar))
		{
			Float3 p0 = basicVisualizationSystemContainer->PixelsToModelViewCoordinates((float)textIndentPixels,
				(float)height - fontSizeScaled * (fontLargeFactor*1.5f + 1.54f*(3.f + (float)computationMessageNumberOfLines)), //values for compatibility with previous modes
				width, height, zoom, 0); //offsetZ added later!

			float dBasic = 1.6f * 2.f * fontSizeScaled * zoom / ((float)height); //field is 1.6 characters high

			float minVal = 0;
			float maxVal = 1;
			ResizableArray<GraphicsData*>* graphicsDataList = &basicVisualizationSystemContainer->GetGraphicsDataList();
			STDstring contourStr;
			if (itemColorBar)
			{
				minVal = itemColorBar->GetItemColorBarMinValue();
				maxVal = itemColorBar->GetItemColorBarMaxValue();
				contourStr = STDstring(itemColorBar->GetItemColorBarTitle());
			}
			else
			{
				if (graphicsDataList)
				{
					minVal = graphicsDataList->GetItem(0)->GetContourCurrentMinValue();
					maxVal = graphicsDataList->GetItem(0)->GetContourCurrentMaxValue();
				}
				contourStr = STDstring("contour plot: ") + GetOutputVariableTypeString(visSettings->contour.outputVariable) +
					"\ncomponent=" + EXUstd::ToString(visSettings->contour.outputVariableComponent);
			}
			contourStr += "\nmin=" + EXUstd::Num2String(minVal, visSettings->contour.advanced.colorBarPrecision) + ",max=" + EXUstd::Num2String(maxVal, visSettings->contour.advanced.colorBarPrecision);

			graphicsData.AddText(p0, textColor, contourStr.c_str(), fontSize,
				0, 0, itemID);
			p0 += Float3({ 0.f,-2.5f * dBasic,0.f });

			//now draw boxes for contour plot colors and add texts
			float n = (float)visSettings->contour.advanced.colorBarTiling;
			float alphaTransparency = (float)visSettings->contour.alphaTransparency;
			float range = maxVal - minVal;
			const float sizeX = 1.25f * dBasic;
			const float sizeY = dBasic;

			Float3 dX = Float3({ sizeX,0.f,0.f });
			Float3 dY = Float3({ 0.f,sizeY,0.f });

			for (float i = 0; i < n; i++)
			{
				float value = i / n * range + minVal;

				Float4 colorQuad = basicVisualizationSystemContainer->ColorBarColor(minVal, maxVal, value, alphaTransparency); //alpha=1
				Float4 colorLine = Float4({ 0.1f,0.1f,0.1f,1.f });

				std::array<Float3, 4> points = { p0, p0 - dY, p0 + dX - dY, p0 + dX };
				std::array<Float4, 4> colors = { colorQuad, colorQuad, colorQuad, colorQuad };
				graphicsData.AddQuad(points, colors, itemID);

				graphicsData.AddLine(p0, p0 + dX, colorLine, colorLine, itemID);
				graphicsData.AddLine(p0, p0 - dY, colorLine, colorLine, itemID);
				graphicsData.AddLine(p0 + dX, p0 + dX - dY, colorLine, colorLine, itemID);
				graphicsData.AddLine(p0 - dY, p0 + dX - dY, colorLine, colorLine, itemID);

				graphicsData.AddText(p0 + Float3({ 1.2f * sizeX,-0.85f * sizeY,0 }), textColor, 
					EXUstd::Num2String(value, visSettings->contour.advanced.colorBarPrecision).c_str(), fontSize * fontSmallFactor,
					0, (float)EXUstd::Count(statusMessage, '\n'), itemID);

				p0 += Float3({ 0.f,-sizeY,0.f });
			}
		}

		if (drawCoordinateSystem) //draw coordinate system (any settings)
		{
			float dPixels = fontSize * state->displayScaling * visSettings->general.coordinateSystemSize;
			float textOffset = 0.25; //relative to font size

			Float3 p0 = basicVisualizationSystemContainer->PixelsToModelViewCoordinates(1*dPixels, 1*dPixels, width, height, zoom);
			float d = onePixel[0] * dPixels;

			Float3 p1 = p0 + rotationMV * Float3({ d,  0.f,0.f });
			Float3 p2 = p0 + rotationMV * Float3({ 0.f,  d,0.f });
			Float3 p3 = p0 + rotationMV * Float3({ 0.f,0.f,  d });

			GLLine line;
			Float4 colorCS({ 0.3f,0.3f,0.3f,1 });

			bool cs3Dpossible = !(settingsView.camera.perspective && settingsView.camera.useRaytracer);

			if (drawCoordinateSystem == 1 ||
				(drawCoordinateSystem >= 2 && !cs3Dpossible) )
			{
				line.color1 = colorCS;
				line.color2 = colorCS;
				line.itemID = itemID;
				line.point1 = p0;
				line.point2 = p1;
				graphicsData.glLines.Append(line); //line is only visible if no faces shown
				line.point2 = p2;
				graphicsData.glLines.Append(line);
				line.point2 = p3;
				graphicsData.glLines.Append(line);
			}

			if (drawCoordinateSystem >= 2 && cs3Dpossible)
			{
				Real radius = (Real)d * 0.05;
				Index tiling = 24;
				Real factLength = 1.;
				EXUvis::DrawArrow(Vector3D({ (Real)p0[0], (Real)p0[1], (Real)p0[2] }),
					factLength * Vector3D({ (Real)(p1 - p0)[0], (Real)(p1 - p0)[1], (Real)(p1 - p0)[2] }), //make arrow a little bit longer than line to hide line
					radius, EXUvis::red, graphicsData, itemIDstaticObjectShaded, tiling);
				EXUvis::DrawArrow(Vector3D({ (Real)p0[0], (Real)p0[1], (Real)p0[2] }),
					factLength * Vector3D({ (Real)(p2 - p0)[0], (Real)(p2 - p0)[1], (Real)(p2 - p0)[2] }),
					radius, EXUvis::green, graphicsData, itemIDstaticObjectShaded, tiling);
				EXUvis::DrawArrow(Vector3D({ (Real)p0[0], (Real)p0[1], (Real)p0[2] }),
					factLength * Vector3D({ (Real)(p3 - p0)[0], (Real)(p3 - p0)[1], (Real)(p3 - p0)[2] }),
					radius, EXUvis::blue, graphicsData, itemIDstaticObjectShaded, tiling);
			}

			if (drawCoordinateSystem == 1 || drawCoordinateSystem >= 3 || (drawCoordinateSystem == 2 && !cs3Dpossible) )
			{
				graphicsData.AddText(p1, colorCS, "X(0)", fontSize, textOffset, textOffset, itemID);
				graphicsData.AddText(p2, colorCS, "Y(1)", fontSize, textOffset, textOffset, itemID);
				graphicsData.AddText(p3, colorCS, "Z(2)", fontSize, textOffset, textOffset, itemID);
			}
		}
		if (settingsView.scene.drawWorldBasis) //draw world basis coordinate system (at [0,0,0] in scene)
		{

			//compensate for center point shift:
			Vector3D p0({ -(Real)translationMV[0], -(Real)translationMV[1], -(Real)translationMV[2] });
			Matrix3D rot3D;
			rot3D.CopyFrom(rotationMV);

			EXUvis::DrawOrthonormalBasis(p0, rot3D, settingsView.scene.worldBasisSize,
				0.005* settingsView.scene.worldBasisSize, graphicsData, itemIDstaticObjectWithoutZoff);
		}

		if (visSettings->openGL.advanced.showBoundingBox && !settingsView.camera.perspective) //does not work with perspective
		{
			//draw bounding box
			//NOTE: state->boundingBox uses screen coordinates
			//NOTE: state->boundingBox is only updated on ZoomAll or at startup!

			Float4 colorBB({ 0.9f,0.2f,0.2f, 1 });

			Box3DF box = state->boundingBox;
			Float3 p0 = -translationMV + box.Center(); //compensate for center point shift
			Float3 dX = Float3({ 0.5f * box.SizeX(), 0.f, 0.f });
			Float3 dY = Float3({ 0.f, 0.5f * box.SizeY(), 0.f });
			Float3 dZ = Float3({ 0.f, 0.f, 0.5f * box.SizeZ() });

			for (Index i=0; i <= 2; i++)
			{
				float fact1 = (i != 1) ? -1.f : 1.f;
				float fact2 = (i == 0) ? -1.f : 1.f;
			
				//NOTE: only flat rectangle is visible due to hidden lines, drawn in sceen coordinates!!
				graphicsData.AddLine(p0 - dX + dY + fact1 * dZ, p0 + dX + dY + fact2 * dZ, colorBB, colorBB, itemIDstaticObjectWithoutZoff);
				graphicsData.AddLine(p0 - dX - dY + fact1 * dZ, p0 + dX - dY + fact2 * dZ, colorBB, colorBB, itemIDstaticObjectWithoutZoff);
				graphicsData.AddLine(p0 + dX - dY + fact1 * dZ, p0 + dX + dY + fact2 * dZ, colorBB, colorBB, itemIDstaticObjectWithoutZoff);
				graphicsData.AddLine(p0 - dX - dY + fact1 * dZ, p0 - dX + dY + fact2 * dZ, colorBB, colorBB, itemIDstaticObjectWithoutZoff);
			}

		}

	}

	//! the number of segments of a circle, as the renderers step around it
	inline Index CircleSegments(const GLCircleXY& circle, const VisualizationSettings& settings)
	{
		float nSeg = (float)circle.numberOfSegments;
		if (nSeg == 0.f) { nSeg = (float)settings.general.circleTiling; }
		Index points = 0;
		for (float phi = 0; phi <= 2.f * EXUstd::pi_f + 1e-5; phi += 2.f * EXUstd::pi_f / nSeg) { points++; }
		return EXUstd::Maximum((Index)0, points - 1);
	}

	//! the edges of a triangle that are drawn as edges: those not hidden
	inline Index VisibleEdges(const GLTriangle& trig)
	{
		Index n = 0;
		for (Index i = 0; i < 3; i++) { if (!(trig.hiddenEdges & (1 << i))) { n++; } }
		return n;
	}

	//! the counts of the scene of a view, see OverlayBuilder.h
	ScenePrimitiveCounts CountScenePrimitives(Index viewID, VisualizationSystemContainerBase* basicVisualizationSystemContainer,
		const VisualizationSettings& settings)
	{
		ScenePrimitiveCounts counts;
		if (basicVisualizationSystemContainer == nullptr) { return counts; }
		const VSettingsView& settingsView = GetSettingsView(viewID, settings);
		const bool showFaces = settingsView.scene.showFaces;
		const bool showMeshFaces = settingsView.scene.showMeshFaces;
		const bool showFaceEdges = settingsView.scene.showFaceEdges;
		const bool showMeshEdges = settingsView.scene.showMeshEdges;
		//a face or its edges is drawn by the switch of its kind, the finite elements by the mesh switches
		auto FaceShown = [&](const GLTriangle& trig) { return trig.isFiniteElement ? showMeshFaces : showFaces; };
		auto EdgesShown = [&](const GLTriangle& trig) { return trig.isFiniteElement ? showMeshEdges : showFaceEdges; };

		//the triangles of a sphere at resolution r: 2^r tiles along the half circle, two triangles per tile (EXUvis::DrawSphereTriangles)
		const Index maxSphereResolution = 7; //the largest of the display lists and of the meshes of the modern renderer
		auto SphereTriangles = [](Index resolution) { Index n = (Index)1 << resolution; return 4 * n * n; };

		ResizableArray<GraphicsData*>& graphicsDataList = basicVisualizationSystemContainer->GetGraphicsDataList();
		GraphicsDataListReadGuard readGuard(&graphicsDataList);
		for (Index system = 0; system < graphicsDataList.NumberOfItems(); system++)
		{
			if (SystemHiddenInView(viewID, system, settings)) { continue; }
			GraphicsData& data = *graphicsDataList[system];
			EXUvis::SplitCurvedIfChanged(data, settings, showFaceEdges, showMeshEdges); //as the renderers draw them

			for (const ResizableArray<GLTriangle>* list : { &data.glTriangles, &data.triangles6Split })
			{
				for (const GLTriangle& trig : *list) { if (FaceShown(trig)) { counts.triangles++; } }
			}
			for (const GLTexturedTriangle& trig : data.glTexturedTriangles) { if (FaceShown(trig)) { counts.triangles++; } }
			for (const GLTriangle& trig : data.glTriangles) { if (EdgesShown(trig)) { counts.lines += VisibleEdges(trig); } }
			for (const GLTexturedTriangle& trig : data.glTexturedTriangles) { if (EdgesShown(trig)) { counts.lines += VisibleEdges(trig); } }
			if (showFaceEdges) { counts.lines += data.triangles6FaceEdges.NumberOfItems(); }
			if (showMeshEdges) { counts.lines += data.triangles6MeshEdges.NumberOfItems(); }

			//the instances: their faces with showFaces, their edges with showFaceEdges; counted once per mesh
			std::unordered_map<const GraphicsMesh*, std::pair<Index, Index>> meshCounts; //faces, edges
			for (const GLInstance& instance : data.glInstances)
			{
				auto found = meshCounts.find(instance.mesh.get());
				if (found == meshCounts.end())
				{
					std::pair<Index, Index> faceEdges(0, 0);
					for (const GLTriangle& trig : instance.mesh->glTriangles)
					{
						if (FaceShown(trig)) { faceEdges.first++; }
						faceEdges.second += VisibleEdges(trig);
					}
					found = meshCounts.emplace(instance.mesh.get(), faceEdges).first;
				}
				counts.instances++;
				counts.instanceTriangles += found->second.first;
				if (showFaceEdges) { counts.lines += found->second.second; }
			}
			for (const GLSphere& sphere : data.glSpheres)
			{
				counts.spheres++;
				Index resolution = EXUvis::SphereResolution(sphere, settings);
				if (showFaces && resolution >= 1 && sphere.radius > 0.f) { counts.sphereTriangles += SphereTriangles(EXUstd::Minimum(resolution, maxSphereResolution)); }
				else { counts.lines += 3; } //drawn as a point: a cross of 3 lines
			}
			for (const GLCircleXY& circle : data.glCirclesXY) { counts.lines += CircleSegments(circle, settings); }
			if (settingsView.scene.showLines) { counts.lines += data.glLines.NumberOfItems() + data.lines3Split.NumberOfItems(); }
			counts.texts += data.glTexts.NumberOfItems();
		}
		counts.triangles += counts.instanceTriangles + counts.sphereTriangles;

		ResizableArray<GLLine> traceLines;
		SensorTraceLines(basicVisualizationSystemContainer, settings, traceLines, viewID);
		counts.lines += traceLines.NumberOfItems();
		return counts;
	}

	//! the lines of the diagnosis, see OverlayBuilder.h
	STDstring RendererDiagnosisText(const RendererDiagnosis& diagnosis)
	{
		const Index nCharMax = 160;
		char buffer[nCharMax];
		STDstring text = "renderer: " + diagnosis.drawingMode;
		if (diagnosis.width > 0)
		{
			std::snprintf(buffer, nCharMax, "; window %dx%d, scaling %.2g", (int)diagnosis.width, (int)diagnosis.height, diagnosis.displayScaling);
			text += buffer;
		}
		std::snprintf(buffer, nCharMax, "\nframes/s: %.1f (draw %.2f ms), graphics updates/s: %.1f (build %.2f ms)",
			diagnosis.framesPerSecond, 1000.f * diagnosis.drawTime, diagnosis.updatesPerSecond, 1000.f * diagnosis.buildTime);
		text += buffer;
		const ScenePrimitiveCounts& counts = diagnosis.counts;
		text += "\nscene: " + EXUstd::ToString(counts.triangles) + " triangles (instances " + EXUstd::ToString(counts.instanceTriangles) +
			", spheres " + EXUstd::ToString(counts.sphereTriangles) + "), " + EXUstd::ToString(counts.lines) + " lines, " +
			EXUstd::ToString(counts.texts) + " texts, " + EXUstd::ToString(counts.instances) + " instances";
		return text;
	}

}
