/** ***********************************************************************************************
* @brief        Implementation of extended functions for GlfwClient (bitmap, texture, ...)
*
* @author       Gerstmayr Johannes (Original implementation / Maintainer / Prompting)
* @AI-use       Modified by Anthropic Claude Code
* @date         2020-12-29 (generated)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN
                
************************************************************************************************ */

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "Utilities/AdvancedStuff.h"

#include "Utilities/SlimArray.h"
#include "Utilities/SlimArray.h"

//the following is used for Sphere generation, could be replaced!
#include "Linalg/RigidBodyMath.h"
#include "Graphics/VisualizationSystemContainer.h"
#include "Graphics/VisualizationPrimitives.h"

#ifdef USE_GLFW_GRAPHICS

#include <ostream>
#include <array>
#include <vector>
 
//different gllists for nodes/etc
//clean up texture extensions

#include "Graphics/GlfwClient.h"
#include "Graphics/characterBitmap.h"
#include "Graphics/IconBar.h"
#include "Graphics/ScopePlot.h"
#include "Graphics/TextureStore.h"


//for GetItemInformation, MainSystem*
#include "Main/MainSystemData.h"
#include "Main/MainSystem.h"
#include <pybind11/stl.h>
#include <pybind11/stl_bind.h>
#include <pybind11/operators.h>
#include <pybind11/numpy.h>       //interface to numpy
#include <pybind11/buffer_info.h> //passing reference to matrix to numpy
#include <pybind11/embed.h>       //scoped interpreter
#include <pybind11/cast.h> //for arguments

extern void PyWriteToSysDictionary(const STDstring& key, py::object item);


//! write dictionary for selected item; return true if success; MAY ONLY BE CALLED FROM PYTHON THREAD!!!
bool RendererService::PySetRendererSelectionDict(Index itemID)
{
	Index itemIndex;
	ItemType itemType;
	Index mbsNumber;
	ItemID2IndexType(itemID, itemIndex, itemType, mbsNumber);
	if (mbsNumber >= basicVisualizationSystemContainer->NumberOFMainSystemsBacklink()) { return false; }
	MainSystem* mainSystem = basicVisualizationSystemContainer->GetMainSystemBacklink(mbsNumber);
	py::dict itemDict;
	switch (itemType)
	{
	case ItemType::_None:
		return false; break;
	case ItemType::Node:
		if (itemIndex < mainSystem->mainSystemData.GetMainNodes().NumberOfItems()) {
			itemDict = mainSystem->mainSystemData.GetMainNodes().GetItem(itemIndex)->GetDictionary();
		}
		else { return false; }
		break;
	case ItemType::Object:
		if (itemIndex < mainSystem->mainSystemData.GetMainObjects().NumberOfItems()) {
			itemDict = mainSystem->mainSystemData.GetMainObjects().GetItem(itemIndex)->GetDictionary(visSettings->interactive.advanced.selectionRightMouseGraphicsData);
		}
		else { return false; }
		break;
	case ItemType::Marker:
		if (itemIndex < mainSystem->mainSystemData.GetMainMarkers().NumberOfItems()) {
			itemDict = mainSystem->mainSystemData.GetMainMarkers().GetItem(itemIndex)->GetDictionary();
		}
		else { return false; }
		break;
	case ItemType::Load:
		if (itemIndex < mainSystem->mainSystemData.GetMainLoads().NumberOfItems()) {
			itemDict = mainSystem->mainSystemData.GetMainLoads().GetItem(itemIndex)->GetDictionary();
		}
		else { return false; }
		break;
	case ItemType::Sensor:
		if (itemIndex < mainSystem->mainSystemData.GetMainSensors().NumberOfItems()) {
			itemDict = mainSystem->mainSystemData.GetMainSensors().GetItem(itemIndex)->GetDictionary();
		}
		else { return false; }
		break;
	default:
		return false;
		break;
	}
	PyWriteToSysDictionary("currentRendererSelectionDict", itemDict);
	return true;
}

//! retrieve basic item information from MainSystemBacklink; return true if success; thread safe (no Python calls)
bool RendererService::GetItemInformation(Index itemID, STDstring& itemTypeName, STDstring& itemName)//, STDstring& itemInfo)
{
	Index itemIndex;
	ItemType itemType;
	Index mbsNumber;
	ItemID2IndexType(itemID, itemIndex, itemType, mbsNumber);
	if (mbsNumber >= basicVisualizationSystemContainer->NumberOFMainSystemsBacklink()) { return false; }
	MainSystem* mainSystem = basicVisualizationSystemContainer->GetMainSystemBacklink(mbsNumber);
	switch (itemType)
	{
	case ItemType::_None:
		return false; break;
	case ItemType::Node:
		if (itemIndex < mainSystem->mainSystemData.GetMainNodes().NumberOfItems()) {
			itemTypeName = STDstring("Node") + mainSystem->mainSystemData.GetMainNodes().GetItem(itemIndex)->GetTypeName();
			itemName = mainSystem->mainSystemData.GetMainNodes().GetItem(itemIndex)->GetName();
			return true;
		}
		break;
	case ItemType::Object:
		if (itemIndex < mainSystem->mainSystemData.GetMainObjects().NumberOfItems()) {
			itemTypeName = STDstring("Object") + mainSystem->mainSystemData.GetMainObjects().GetItem(itemIndex)->GetTypeName();
			itemName = mainSystem->mainSystemData.GetMainObjects().GetItem(itemIndex)->GetName();
			return true;
		}
		break;
	case ItemType::Marker:
		if (itemIndex < mainSystem->mainSystemData.GetMainMarkers().NumberOfItems()) {
			itemTypeName = STDstring("Marker") + mainSystem->mainSystemData.GetMainMarkers().GetItem(itemIndex)->GetTypeName();
			itemName = mainSystem->mainSystemData.GetMainMarkers().GetItem(itemIndex)->GetName();
			return true;
		}
		break;
	case ItemType::Load:
		if (itemIndex < mainSystem->mainSystemData.GetMainLoads().NumberOfItems()) {
			itemTypeName = STDstring("Load") + mainSystem->mainSystemData.GetMainLoads().GetItem(itemIndex)->GetTypeName();
			itemName = mainSystem->mainSystemData.GetMainLoads().GetItem(itemIndex)->GetName();
			return true;
		}
		break;
	case ItemType::Sensor:
		if (itemIndex < mainSystem->mainSystemData.GetMainSensors().NumberOfItems()) {
			itemTypeName = STDstring("Sensor") + mainSystem->mainSystemData.GetMainSensors().GetItem(itemIndex)->GetTypeName();
			itemName = mainSystem->mainSystemData.GetMainSensors().GetItem(itemIndex)->GetName();
			return true;
		}
		break;
	default:
		break;
	}
	return false; //nothing found, succuess=false
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//+++++++++++++++++++++++++++++++++                        ICON BAR                            +++++++++++++++++++++++++++++++++
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//the icon bar (#3026): folds in from the right border when the mouse comes near it without a button pressed; each icon
//does what a key does - the key is sent to key_callback, so that a key and its icon do the same - or switches a setting
//of the scene; drawn after the frame is saved, so not part of saved images


//! icon size, gap and the width of the bar, in pixels of the frame buffer
void RendererService::IconBarGeometry(Index viewID, int height, float& iconSize, float& gap, float& barWidth)
{
	RenderState* state = renderViews.State(viewID);
	float scaling = EXUstd::Maximum(0.1f, visSettings->general.iconBar.scaling)*(state->displayScaling > 0.f ? state->displayScaling : 1.f);
	Index n = IconBar::NumberOfIcons();
	gap = 4.f*scaling;
	iconSize = 54.f*scaling;
	if (n*(iconSize + gap) + gap > (float)height) //shrunk to the height of the window
	{
		iconSize = EXUstd::Maximum(8.f, ((float)height - gap*(n + 1))/(float)n);
	}
	barWidth = iconSize + 2.f*gap;
}

//! the icon at a mouse position in pixels of the frame buffer from the top left, or -1
Index RendererService::IconBarIconAt(Index viewID, int width, int height, double x, double y)
{
	const IconBarState& bar = renderViews.View(viewID).iconBarState;
	if (bar.visible <= 0.f) { return -1; }
	float iconSize, gap, barWidth;
	IconBarGeometry(viewID, height, iconSize, gap, barWidth);
	float x0 = (float)width - barWidth*bar.visible;
	if (x < x0 + gap || x > x0 + gap + iconSize) { return -1; }
	Index icon = (Index)std::floor((y - gap)/(iconSize + gap));
	if (icon < 0 || icon >= IconBar::NumberOfIcons() || y - gap - icon*(iconSize + gap) > iconSize) { return -1; }
	return icon;
}

//! the mouse position in pixels of the frame buffer, which is larger than the window on a retina display
void RendererService::IconBarMouse(GLFWwindow* window, int width, int height, double& x, double& y)
{
	int windowWidth = 1, windowHeight = 1;
	glfwGetWindowSize(window, &windowWidth, &windowHeight);
	glfwGetCursorPos(window, &x, &y);
	x *= (double)width/(double)EXUstd::Maximum(1, windowWidth);
	y *= (double)height/(double)EXUstd::Maximum(1, windowHeight);
}

//! the scopes as one list of primitives in pixels, drawn in modelview coordinates of the overlay without depth test;
//! the raytracer draws the same list into its image (#3237)
void RendererService::RenderScopes(Index viewID, int width, int height)
{
	const VSettingsView& settingsView = GetSettingsView(viewID, *visSettings);
	if (!settingsView.window.showScopes) { return; }
	RenderState* state = renderViews.State(viewID);
	float fontSize = settingsView.window.globalFontSize * state->displayScaling; //scaled by sensors.scopes.fontSizeFactor
	ScopePlot::BuildScopes(*basicVisualizationSystemContainer, *visSettings, viewID, width, height, fontSize, overlayGraphics);
	if (ScopePlot::MessageIsNew(overlayGraphics.message))
	{
		ShowMessage(overlayGraphics.message, 30.);
		PrintDelayed(overlayGraphics.message);
	}
	OverlayBackend(viewID).DrawOverlay(width, height, overlayGraphics, visSettings->openGL.advanced.lineSmooth);
}

//! true, if an icon is pressed (shown as pressed in the bar)
bool RendererService::IconBarIconIsOn(Index viewID, Index icon)
{
	const VSettingsView& view = GetSettingsView(viewID, *visSettings);
	switch ((IconBar::Icon)icon)
	{
	case IconBar::Icon::Ruler: return view.window.showRuler;
	case IconBar::Icon::MouseCoordinates: return view.window.showMouseCoordinates;
	case IconBar::Icon::Contour: return visSettings->contour.outputVariable != OutputVariableType::_None;
	case IconBar::Icon::Nodes: return visSettings->nodes.show;
	case IconBar::Icon::Bodies: return visSettings->bodies.show;
	case IconBar::Icon::Connectors: return visSettings->connectors.show;
	case IconBar::Icon::Markers: return visSettings->markers.show;
	case IconBar::Icon::Loads: return visSettings->loads.show;
	case IconBar::Icon::Sensors: return visSettings->sensors.show;
	case IconBar::Icon::Scope: return view.window.showScopes;
	default: return false;
	}
}

//! true if a light that is on casts a shadow
bool RendererService::IconBarShadowIsOn()
{
	const VSettingsOpenGL& gl = visSettings->openGL;
	return (gl.light0.enable && gl.light0.shadow > 0.f) || (gl.light1.enable && gl.light1.shadow > 0.f) ||
		(gl.light2.enable && gl.light2.shadow > 0.f) || (gl.light3.enable && gl.light3.shadow > 0.f);
}

//! the graphics update intervals the icon cycles through: those of the keys 1 to 5 and, sorted in, the interval the
//! model set when the bar was first drawn
std::vector<float> RendererService::IconBarUpdateIntervals()
{
	std::vector<float> intervals = { 0.02f, 0.1f, 0.5f, 2.f, 100.f };
	float standard = iconBarStandardUpdateInterval;
	if (standard >= 0.f && std::find_if(intervals.begin(), intervals.end(),
		[standard](float value) { return std::fabs(standard - value) <= 1e-6f*value; }) == intervals.end())
	{
		intervals.insert(std::upper_bound(intervals.begin(), intervals.end(), standard), standard);
	}
	return intervals;
}

//! the index in IconBarUpdateIntervals() of the graphics update interval that is set; -1 for another value
Index RendererService::IconBarUpdateInterval()
{
	std::vector<float> intervals = IconBarUpdateIntervals();
	for (Index k = 0; k < (Index)intervals.size(); k++)
	{
		if (std::fabs(visSettings->general.graphicsUpdateInterval - intervals[k]) <= 1e-6f*intervals[k]) { return k; }
	}
	return -1;
}

//! the tooltip of an icon; the one of the update interval lists the intervals
STDstring RendererService::IconBarTooltip(Index icon)
{
	STDstring text = IconBar::Tooltip(icon);
	if ((IconBar::Icon)icon == IconBar::Icon::UpdateSpeed)
	{
		STDstring values;
		for (float value : IconBarUpdateIntervals()) { values += (values.size() ? ", " : "") + EXUstd::Num2String(value, 4); }
		text = "graphics update interval: " + values + " s (keys 1 to 5)";
	}
	return text;
}

//! the text written over an icon: the number of the update interval, # for shown item numbers; the contour icons
//! write their choice in DrawIconBar
STDstring RendererService::IconBarIconText(Index viewID, Index icon, bool control)
{
	switch ((IconBar::Icon)icon)
	{
	case IconBar::Icon::UpdateSpeed: return IconBarUpdateInterval() >= 0 ? EXUstd::ToString(IconBarUpdateInterval() + 1) : "";
	case IconBar::Icon::Nodes: return visSettings->nodes.showNumbers ? "#" : "";
	case IconBar::Icon::Bodies: return visSettings->bodies.showNumbers ? "#" : "";
	case IconBar::Icon::Connectors: return visSettings->connectors.showNumbers ? "#" : "";
	case IconBar::Icon::Markers: return visSettings->markers.showNumbers ? "#" : "";
	case IconBar::Icon::Loads: return visSettings->loads.showNumbers ? "#" : "";
	case IconBar::Icon::Sensors: return visSettings->sensors.showNumbers ? "#" : "";
	case IconBar::Icon::Config0: case IconBar::Icon::Config1: case IconBar::Icon::Config2: case IconBar::Icon::Config3:
		return "CFG" + EXUstd::ToString(icon - (Index)IconBar::Icon::Config0);
	default: return "";
	}
}

//! open the dialog of the visualization settings in the Python thread; groups: -1 all, 0 the contour group, 1 + viewID
//! the camera, scene and window of that view, the others closed
void RendererService::OpenVisualizationSettingsDialog(GLFWwindow* window, Index groups)
{
	if (PyGetRendererPythonCommandLock())
	{
		ShowMessage("edit VisualizationSettings not possible; other dialog already running", 5);
		return;
	}
	ShowMessage("edit VisualizationSettings (see other window)", 2);
	UpdateGraphicsDataNow();
	Render(window);
	//queue process and execute as soon as possible in Python (main) thread
	PySetRendererMultiThreadedDialogs(visSettings->dialogs.multiThreadedDialogs);
	PyQueuePythonProcess(ProcessID::ShowVisualizationSettingsDialog, groups);
	UpdateGraphicsDataNow();
}

//! the action of an icon; SHIFT and CTRL as described in its tooltip
void RendererService::IconBarExecute(GLFWwindow* window, Index viewID, Index icon, int mods)
{
	const VSettingsView& view = GetSettingsView(viewID, *visSettings);
	bool shift = (mods & GLFW_MOD_SHIFT) != 0;
	bool control = (mods & GLFW_MOD_CONTROL) != 0;
	auto Key = [&](int key, int keyMods) { key_callback(window, key, 0, GLFW_PRESS, keyMods); };
	switch ((IconBar::Icon)icon)
	{
	case IconBar::Icon::Quit: Key(GLFW_KEY_ESCAPE, 0); break;
	case IconBar::Icon::Settings: Key(GLFW_KEY_V, 0); break;
	case IconBar::Icon::ZoomAll: Key(GLFW_KEY_A, 0); break;
	case IconBar::Icon::ZoomRegion: //the next two clicks are the corners of the region
		renderViews.View(viewID).iconBarState.regionStep = (renderViews.View(viewID).iconBarState.regionStep == 0) ? 1 : 0;
		ShowMessage(renderViews.View(viewID).iconBarState.regionStep ? "zoom to a region: click two of its corners (right mouse button: cancel; or SHIFT+drag)" : "", 5);
		break;
	case IconBar::Icon::View: break; //its choices are in the second layer
	case IconBar::Icon::Display: OpenVisualizationSettingsDialog(window, 1 + viewID); break; //the settings behind its choices
	case IconBar::Icon::Contour: OpenVisualizationSettingsDialog(window, 0); break;
	case IconBar::Icon::ContourComponent: //the next component
	{
		std::vector<IconBarChoice> choices = IconBarChoices(icon);
		if (choices.size() == 0) { ShowMessage("contour plot: choose an output variable first", 3); break; }
		size_t next = 0;
		for (size_t k = 0; k < choices.size(); k++) { if (choices[k].value == visSettings->contour.outputVariableComponent) { next = (k + 1) % choices.size(); } }
		IconBarExecuteChoice(window, viewID, icon, choices[next], mods);
		break;
	}
	case IconBar::Icon::Ruler: Key(GLFW_KEY_F5, 0); break;
	case IconBar::Icon::MouseCoordinates: //the function keys macOS takes for itself are reached here as well
		if (control) { Key(GLFW_KEY_F2, GLFW_MOD_CONTROL); }
		else if (shift) { Key(GLFW_KEY_F3, GLFW_MOD_CONTROL); }
		else { Key(GLFW_KEY_F3, 0); }
		break;
	case IconBar::Icon::UpdateSpeed: { //the next interval; the keys 1 to 5 do not reach the interval of the model
		std::vector<float> intervals = IconBarUpdateIntervals();
		float interval = intervals[(size_t)((IconBarUpdateInterval() + 1) % (Index)intervals.size())];
		ChangeSettings([interval](VisualizationSettings& s) { s.general.graphicsUpdateInterval = interval; });
		ShowMessage("Visualization update: " + EXUstd::Num2String(interval, 4) + "s", 2);
		break;
	}
	case IconBar::Icon::Nodes: Key(GLFW_KEY_N, shift ? GLFW_MOD_CONTROL : 0); break;
	case IconBar::Icon::Bodies: Key(GLFW_KEY_B, shift ? GLFW_MOD_CONTROL : 0); break;
	case IconBar::Icon::Connectors: Key(GLFW_KEY_C, shift ? GLFW_MOD_CONTROL : 0); break;
	case IconBar::Icon::Markers: Key(GLFW_KEY_M, shift ? GLFW_MOD_CONTROL : 0); break;
	case IconBar::Icon::Loads: Key(GLFW_KEY_L, shift ? GLFW_MOD_CONTROL : 0); break;
	case IconBar::Icon::Sensors: Key(GLFW_KEY_S, shift ? GLFW_MOD_CONTROL : 0); break;
	case IconBar::Icon::Scope: ChangeViewSettings(viewID, [](VSettingsView& v) { v.window.showScopes = !v.window.showScopes; }); break;
	case IconBar::Icon::Config0: case IconBar::Icon::Config1: case IconBar::Icon::Config2: case IconBar::Icon::Config3:
	{
		//in the Python thread, as the dialogs: the configurations are in config.json, which Python reads and writes (#3043)
		STDstring number = EXUstd::ToString(icon - (Index)IconBar::Icon::Config0);
		STDstring call = control ? "StoreVisualizationSettings(CFG=" + number + ", storeSettings=True, storeModelView=True)" :
			"ApplyStoredVisualizationSettings(CFG=" + number + ")";
		PyQueueExecutableString("__import__('exudyn.misc.GUI', fromlist=['GUI'])." + call + "\n");
		ShowMessage(control ? "store the visualization settings and the model view as configuration CFG" + number :
			"switch to configuration CFG" + number, 3);
		break;
	}
	default: break;
	}
	SetCallBackRefreshSignal();
}

namespace
{
	struct IconBarContourVariable { OutputVariableType type; const char* text; const char* superscript; };
	//! the output variables the icon Contour offers, with their symbols; b: in the body frame (#3593)
	const IconBarContourVariable iconBarContourVariables[] = {
		{ OutputVariableType::_None, "none", "" }, { OutputVariableType::Position, "p", "" },
		{ OutputVariableType::Displacement, "u", "" }, { OutputVariableType::DisplacementLocal, "u", "b" },
		{ OutputVariableType::Velocity, "v", "" }, { OutputVariableType::Acceleration, "a", "" },
		{ OutputVariableType::CurvatureLocal, "\xCE\xBA", "b" },	//kappa
		{ OutputVariableType::ForceLocal, "f", "b" }, { OutputVariableType::TorqueLocal, "\xCF\x84", "b" },	//tau
		{ OutputVariableType::StressLocal, "\xCF\x83", "b" }, { OutputVariableType::StrainLocal, "\xCE\xB5", "b" } };	//sigma, epsilon
	const Index iconBarNumberOfContourVariables = (Index)(sizeof(iconBarContourVariables)/sizeof(iconBarContourVariables[0]));

	//! the components of a contour plot of an output variable: -1 for the norm, the Mises stress or the equivalent strain
	//! (ComputeContourColor), then 0, 1, ... named by the kind of the variable; none for _None
	void IconBarContourComponents(OutputVariableType type, std::vector<std::pair<Index, STDstring>>& components, STDstring& normName)
	{
		using O = OutputVariableType;
		components.clear();
		if (type == O::_None) { return; }
		std::vector<STDstring> names;
		bool stress = type == O::Stress || type == O::StressLocal;
		bool strain = type == O::Strain || type == O::StrainLocal || type == O::StrainPlasticLocal;
		bool vector3D = type == O::Position || type == O::Displacement || type == O::DisplacementLocal || type == O::Velocity ||
			type == O::VelocityLocal || type == O::Acceleration || type == O::AccelerationLocal || type == O::Rotation ||
			type == O::AngularVelocity || type == O::AngularVelocityLocal || type == O::AngularAcceleration ||
			type == O::AngularAccelerationLocal || type == O::Force || type == O::ForceLocal || type == O::Torque ||
			type == O::TorqueLocal || type == O::CurvatureLocal || type == O::Director1 || type == O::Director2 || type == O::Director3;
		bool coordinates = type == O::Coordinates || type == O::Coordinates_t || type == O::Coordinates_tt || type == O::CoordinatesTotal;
		if (stress || strain) { names = { "xx", "yy", "zz", "yz", "xz", "xy" }; } //the Voigt order
		else if (vector3D) { names = { "x", "y", "z" }; }
		else if (coordinates) { names = { "0", "1", "2", "3", "4", "5" }; }
		else { names = { "0 / x", "1 / y", "2 / z", "3", "4", "5" }; } //the kind is not clear
		normName = stress ? "Mises" : (strain ? "eq" : "norm");
		components.push_back({ -1, normName });
		for (Index k = 0; k < (Index)names.size(); k++) { components.push_back({ k, names[k] }); }
	}
}

//! the choices of the second layer of an icon; none for an icon without one
std::vector<RendererService::IconBarChoice> RendererService::IconBarChoices(Index icon)
{
	using IconBar::Icon;
	std::vector<IconBarChoice> choices;
	switch ((Icon)icon)
	{
	case Icon::View: //the keys CTRL+1 to CTRL+7
	{
		const char* planes[6] = { "XY", "YX", "YZ", "ZY", "XZ", "ZX" };
		const char* keys[6] = { "1", "4", "3", "6", "2", "5" };
		for (Index k = 0; k < 6; k++)
		{
			choices.push_back({ (Index)Icon::ViewPlane, k, planes[k], "", STDstring("view in the plane ") + planes[k] + " (CTRL+" + keys[k] + "; SHIFT: from behind)" });
		}
		choices.push_back({ (Index)Icon::ViewIsometric, 6, "", "", "3D view (CTRL+7)" });
		break;
	}
	case Icon::Display:
		choices.push_back({ (Index)Icon::Lines, 0, "", "", "show lines" });
		choices.push_back({ (Index)Icon::Edges, 1, "", "", "show edges of faces and meshes" });
		choices.push_back({ (Index)Icon::Faces, 2, "", "", "show faces" });
		choices.push_back({ (Index)Icon::Transparency, 3, "", "", "transparent faces" });
		choices.push_back({ (Index)Icon::Shadow, 4, "", "", "shadow: 0.25 for light0, or none for all lights" });
		break;
	case Icon::Contour:
		for (Index k = 0; k < iconBarNumberOfContourVariables; k++)
		{
			const IconBarContourVariable& variable = iconBarContourVariables[k];
			choices.push_back({ (Index)Icon::Label, k, variable.text, variable.superscript, k == 0 ? STDstring("no contour plot") :
				STDstring("contour plot of ") + GetOutputVariableTypeString(variable.type) });
		}
		break;
	case Icon::ContourComponent:
	{
		std::vector<std::pair<Index, STDstring>> components;
		STDstring normName;
		IconBarContourComponents(visSettings->contour.outputVariable, components, normName);
		for (const auto& component : components)
		{
			STDstring tooltip = "component " + EXUstd::ToString(component.first) + ": " + (component.first >= 0 ? component.second :
				(normName == "Mises" ? STDstring("the Mises stress") : (normName == "eq" ? STDstring("the equivalent strain") : STDstring("the norm"))));
			choices.push_back({ (Index)Icon::Label, component.first, component.second, "", tooltip });
		}
		break;
	}
	default: break;
	}
	return choices;
}

//! true, if a choice is set: a switch of Display that is on, the output variable or the component of the contour plot
bool RendererService::IconBarChoiceIsOn(Index viewID, Index icon, const IconBarChoice& choice)
{
	const VSettingsView& view = GetSettingsView(viewID, *visSettings);
	switch ((IconBar::Icon)icon)
	{
	case IconBar::Icon::Display:
		switch (choice.value)
		{
		case 0: return view.scene.showLines;
		case 1: return view.scene.showFaceEdges;
		case 2: return view.scene.showFaces;
		case 3: return view.scene.facesTransparent;
		case 4: return IconBarShadowIsOn();
		default: return false;
		}
	case IconBar::Icon::Contour: return choice.value > 0 && iconBarContourVariables[choice.value].type == visSettings->contour.outputVariable;
	case IconBar::Icon::ContourComponent: return choice.value == visSettings->contour.outputVariableComponent;
	default: return false;
	}
}

//! the action of a choice of the second layer of an icon; SHIFT for a view from behind
void RendererService::IconBarExecuteChoice(GLFWwindow* window, Index viewID, Index icon, const IconBarChoice& choice, int mods)
{
	const VSettingsView& view = GetSettingsView(viewID, *visSettings);
	bool shift = (mods & GLFW_MOD_SHIFT) != 0;
	auto Key = [&](int key, int keyMods) { key_callback(window, key, 0, GLFW_PRESS, keyMods); };
	//a new output variable or component: the range of the contour plot starts anew, also without contour.reduceRange
	auto ResetContourRange = [&]()
	{
		if (graphicsDataList == nullptr) { return; }
		for (GraphicsData* data : *graphicsDataList)
		{
			data->GetContourCurrentMinValue() = EXUstd::_MAXFLOAT;
			data->GetContourCurrentMaxValue() = EXUstd::_MINFLOAT;
		}
	};
	switch ((IconBar::Icon)icon)
	{
	case IconBar::Icon::View:
	{
		const int keys[7] = { GLFW_KEY_1, GLFW_KEY_4, GLFW_KEY_3, GLFW_KEY_6, GLFW_KEY_2, GLFW_KEY_5, GLFW_KEY_7 };
		Key(keys[choice.value], GLFW_MOD_CONTROL + (shift && choice.value < 6 ? GLFW_MOD_SHIFT : 0));
		break;
	}
	case IconBar::Icon::Display:
		switch (choice.value)
		{
		case 0: ChangeViewSettings(viewID, [](VSettingsView& v) { v.scene.showLines = !v.scene.showLines; }); break;
		case 1: ChangeViewSettings(viewID, [](VSettingsView& v) { v.scene.showFaceEdges = !v.scene.showFaceEdges; v.scene.showMeshEdges = v.scene.showFaceEdges; }); break;
		case 2: ChangeViewSettings(viewID, [](VSettingsView& v) { v.scene.showFaces = !v.scene.showFaces; v.scene.showMeshFaces = v.scene.showFaces; }); break;
		case 3: ChangeViewSettings(viewID, [](VSettingsView& v) { v.scene.facesTransparent = !v.scene.facesTransparent; }); break;
		case 4: //light0 casts 0.25, or no light casts one (#3044)
		{
			bool on = !IconBarShadowIsOn();
			ChangeSettings([on](VisualizationSettings& s) {
				s.openGL.light0.shadow = on ? 0.25f : 0.f;
				if (!on) { s.openGL.light1.shadow = s.openGL.light2.shadow = s.openGL.light3.shadow = 0.f; }
				if (on) { s.openGL.light0.enable = true; }
				});
			break;
		}
		default: break;
		}
		UpdateGraphicsDataNow();
		break;
	case IconBar::Icon::Contour:
	{
		OutputVariableType type = iconBarContourVariables[choice.value].type;
		ChangeSettings([type](VisualizationSettings& s) { s.contour.outputVariable = type; });
		std::vector<std::pair<Index, STDstring>> components;
		STDstring normName;
		IconBarContourComponents(type, components, normName);
		bool available = false; //a component the variable does not have becomes -1
		for (const auto& component : components) { if (component.first == visSettings->contour.outputVariableComponent) { available = true; } }
		if (!available && components.size()) { ChangeSettings([](VisualizationSettings& s) { s.contour.outputVariableComponent = -1; }); }
		ResetContourRange();
		UpdateGraphicsDataNow();
		break;
	}
	case IconBar::Icon::ContourComponent:
		ChangeSettings([&](VisualizationSettings& s) { s.contour.outputVariableComponent = choice.value; });
		ResetContourRange();
		UpdateGraphicsDataNow();
		break;
	default: break;
	}
	SetCallBackRefreshSignal();
}

//! the second layer of an icon: a row left of the bar at the height of the icon, in pixels of the frame buffer from
//! the top left; false if it has no choices or the window is too narrow for it
bool RendererService::IconBarRow(Index viewID, int width, int height, Index icon, Index numberOfChoices, float& x0, float& y0, float& x1, float& y1)
{
	float iconSize, gap, barWidth;
	IconBarGeometry(viewID, height, iconSize, gap, barWidth);
	x1 = (float)width - barWidth*renderViews.View(viewID).iconBarState.visible;
	x0 = x1 - (float)numberOfChoices*(iconSize + gap) - gap;
	y0 = (float)icon*(iconSize + gap) + 0.5f*gap;
	y1 = y0 + iconSize + gap;
	return numberOfChoices > 0 && x0 >= 0.f;
}

//! the choice of the open second layer at a mouse position in pixels of the frame buffer from the top left, or -1
Index RendererService::IconBarChoiceAt(Index viewID, int width, int height, double x, double y)
{
	const IconBarState& bar = renderViews.View(viewID).iconBarState;
	if (bar.openGroup < 0 || bar.visible < 1.f) { return -1; }
	Index n = (Index)IconBarChoices(bar.openGroup).size();
	float x0, y0, x1, y1, iconSize, gap, barWidth;
	if (!IconBarRow(viewID, width, height, bar.openGroup, n, x0, y0, x1, y1)) { return -1; }
	if (x < x0 || x >= x1 || y < y0 || y >= y1) { return -1; }
	IconBarGeometry(viewID, height, iconSize, gap, barWidth);
	return EXUstd::Minimum(n - 1, EXUstd::Maximum((Index)0, (Index)std::floor((x - x0 - 0.5f*gap)/(iconSize + gap))));
}

//! a click on the bar: the action of the icon on press; the press and its release do not reach the selection and the
//! rotation of the model; the corners of the region of the icon zoomRegion, or SHIFT+drag with the left button for
//! the same zoom, also with the bar off; true if the bar took the event
bool RendererService::IconBarMouseButton(GLFWwindow* window, Index viewID, int button, int action, int mods)
{
	IconBarState& bar = renderViews.View(viewID).iconBarState;
	int width, height;
	GetWindowSize(window, width, height);
	double x, y;
	IconBarMouse(window, width, height, x, y);
	if (action == GLFW_RELEASE && bar.pressed)
	{
		bar.pressed = false;
		if (bar.regionStep == 3) //the end of SHIFT+drag; a click without drag does nothing
		{
			bar.regionStep = 0;
			if (std::fabs(x - bar.regionX) >= 3. || std::fabs(y - bar.regionY) >= 3.) { IconBarZoomToRegion(viewID, bar.regionX, bar.regionY, x, y); }
		}
		return true;
	}
	if (action != GLFW_PRESS) { return false; }
	float iconSize, gap, barWidth;
	IconBarGeometry(viewID, height, iconSize, gap, barWidth);
	bool showBar = GetSettingsView(viewID, *visSettings).window.showIconBar;
	bool onBar = showBar && bar.visible >= 0.5f && x >= (double)width - barWidth*bar.visible;
	Index choice = showBar ? IconBarChoiceAt(viewID, width, height, x, y) : -1; //on the open second layer (#3592)
	if (choice >= 0)
	{
		bar.pressed = true;
		if (button == GLFW_MOUSE_BUTTON_LEFT) { IconBarExecuteChoice(window, viewID, bar.openGroup, IconBarChoices(bar.openGroup)[(size_t)choice], mods); }
		return true;
	}
	if (bar.regionStep == 0 && !onBar && button == GLFW_MOUSE_BUTTON_LEFT && mods == GLFW_MOD_SHIFT) //SHIFT+drag
	{
		bar.pressed = true;
		bar.regionX = x;
		bar.regionY = y;
		bar.regionStep = 3;
		return true;
	}
	if (bar.regionStep != 0 && !onBar) //the corners of the region to zoom to
	{
		bar.pressed = true;
		if (button != GLFW_MOUSE_BUTTON_LEFT) { bar.regionStep = 0; ShowMessage("", 0); return true; } //cancelled
		if (bar.regionStep == 1)
		{
			bar.regionX = x;
			bar.regionY = y;
			bar.regionStep = 2;
		}
		else
		{
			bar.regionStep = 0;
			ShowMessage("", 0);
			IconBarZoomToRegion(viewID, bar.regionX, bar.regionY, x, y);
		}
		return true;
	}
	if (!onBar) { return false; }
	bar.pressed = true;
	Index icon = IconBarIconAt(viewID, width, height, x, y);
	if (icon >= 0 && button == GLFW_MOUSE_BUTTON_LEFT) { IconBarExecute(window, viewID, icon, mods); }
	return true;
}

//! the region between two corners, in pixels of the frame buffer, fills the window: its center becomes the center of
//! the view, the zoom shrinks by the larger of its relative width and height
void RendererService::IconBarZoomToRegion(Index viewID, double x0, double y0, double x1, double y1)
{
	RenderState* state = renderViews.State(viewID);
	double width = (double)EXUstd::Maximum((Index)1, state->currentWindowSize[0]);
	double height = (double)EXUstd::Maximum((Index)1, state->currentWindowSize[1]);
	double factor = EXUstd::Maximum(std::fabs(x1 - x0)/width, std::fabs(y1 - y0)/height);
	if (factor*height < 3.) { ShowMessage("zoom to a region: the region is too small", 3); return; }
	Vector2D center = basicVisualizationSystemContainer->PixelsToOpenGLCoordinates2D(0.5*(x0 + x1), 0.5*(y0 + y1), *state);
	state->centerPoint[0] = (float)center[0];
	state->centerPoint[1] = (float)center[1];
	state->zoom *= (float)factor;
	renderViews.View(viewID).input.hasLastMousePressed = 0;
	SetCallBackRefreshSignal();
}

//! draw the bar in pixels of the frame buffer; it slides in and out over iconBarFoldTime seconds
void RendererService::DrawIconBar(GLFWwindow* window, Index viewID, int width, int height)
{
	IconBarState& bar = renderViews.View(viewID).iconBarState;
	if (iconBarStandardUpdateInterval < 0.f) { iconBarStandardUpdateInterval = visSettings->general.graphicsUpdateInterval; }
	bool showBar = GetSettingsView(viewID, *visSettings).window.showIconBar;
	if (!showBar) { bar.visible = 0.f; bar.openGroup = -1; }
	if ((!showBar && bar.regionStep < 2) || height <= 0) { return; }
	if (bar.textureIDs.size() == 0) //the images of the icons are in the TextureStore (CreateFontTextures)
	{
		for (Index icon = 0; icon < IconBar::NumberOfImages(); icon++) { bar.textureIDs.push_back(textureStore.GetID(STDstring("exudyn.icon.") + IconBar::Name(icon))); }
	}

	float iconSize, gap, barWidth;
	IconBarGeometry(viewID, height, iconSize, gap, barWidth);
	double x, y;
	IconBarMouse(window, width, height, x, y);
	bool hovered = false;
	{
		KeepXErrorHandler keepXErrorHandler; //GLFW 3.3 resets the X error handler in it (#3778)
		hovered = glfwGetWindowAttrib(window, GLFW_HOVERED) != 0;
	}
	bool buttonPressed = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS || glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
	float foldDistance = visSettings->general.iconBar.foldDistance*(renderViews.State(viewID)->displayScaling > 0.f ? renderViews.State(viewID)->displayScaling : 1.f);
	Index choiceAt = hovered ? IconBarChoiceAt(viewID, width, height, x, y) : -1; //the mouse on the open second layer keeps the bar
	bool show = showBar && hovered && bar.regionStep != 3 && (choiceAt >= 0 || (!buttonPressed && x >= (double)width - foldDistance) ||
		(bar.visible > 0.f && x >= (double)width - barWidth - 2.f*gap));

	//slide in or out; after the mouse left, the bar stays general.iconBar.timeout
	double now = EXUstd::GetTimeInSeconds();
	if (bar.startShownUntil < 0.) { bar.startShownUntil = now + 0.001*(double)visSettings->general.iconBar.startTime; }
	if (show) { bar.lastShownTime = now; }
	else if (showBar && bar.visible > 0.f && now - bar.lastShownTime < 0.001*(double)visSettings->general.iconBar.timeout)
	{
		show = true;
		SetCallBackRefreshSignal(); //the next frame checks again
	}
	else if (showBar && now < bar.startShownUntil) //shown when the window opens, so that it is seen where it is (#3396)
	{
		show = true;
		SetCallBackRefreshSignal();
	}
	float step = (float)((now - bar.lastTime)/iconBarFoldTime);
	bar.lastTime = now;
	float target = show ? 1.f : 0.f;
	if (GetSettingsView(viewID, *visSettings).camera.useRaytracer) { bar.visible = target; } //a raytraced frame is slow: no animation (#3050)
	if (bar.visible != target)
	{
		step = EXUstd::Minimum(EXUstd::Maximum(step, 0.f), 0.25f);
		bar.visible = show ? EXUstd::Minimum(1.f, bar.visible + step) : EXUstd::Maximum(0.f, bar.visible - step);
		SetCallBackRefreshSignal(); //the next frame continues the animation
	}

	//the second layer (#3592): it opens when the mouse stays iconBarOpenDelay on its icon, closes at once when the mouse
	//goes to another icon of the bar, and iconBarCloseDelay after it left the icon and the layer elsewhere
	Index hover = (bar.visible >= 1.f && hovered) ? IconBarIconAt(viewID, width, height, x, y) : -1;
	auto HasChoices = [](Index icon) { return icon == (Index)IconBar::Icon::View || icon == (Index)IconBar::Icon::Display ||
		icon == (Index)IconBar::Icon::Contour || icon == (Index)IconBar::Icon::ContourComponent; };
	if (bar.visible < 1.f || bar.regionStep != 0) { bar.openGroup = -1; bar.hoverIcon = -1; }
	else if (hover >= 0)
	{
		if (hover != bar.hoverIcon) { bar.hoverIcon = hover; bar.hoverStart = now; }
		if (hover != bar.openGroup)
		{
			bar.openGroup = -1;
			if (HasChoices(hover))
			{
				if (now - bar.hoverStart >= iconBarOpenDelay) { bar.openGroup = hover; }
				else { SetCallBackRefreshSignal(); } //the next frame checks the delay again
			}
		}
		bar.groupLastInside = now;
	}
	else
	{
		bar.hoverIcon = -1;
		if (bar.openGroup >= 0)
		{
			if (choiceAt >= 0) { bar.groupLastInside = now; }
			else if (now - bar.groupLastInside > iconBarCloseDelay) { bar.openGroup = -1; }
			else { SetCallBackRefreshSignal(); }
		}
	}
	choiceAt = hovered ? IconBarChoiceAt(viewID, width, height, x, y) : -1;

	bool drawRegion = (bar.regionStep >= 2);
	if (bar.visible <= 0.f && !drawRegion) { return; }
	bool control = glfwGetKey(window, GLFW_KEY_LEFT_CONTROL) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_RIGHT_CONTROL) == GLFW_PRESS;
	IconBarBuild(viewID, width, height, (float)x, (float)y, hover, choiceAt, control, overlayGraphics);
	OverlayBackend(viewID).DrawOverlay(width, height, overlayGraphics, false);
}

//! the icon bar as pixel primitives, y up from the bottom left (#4182): the bar at the right border with its icons
//! and their texts, the open second layer, the tooltip and the region to zoom to; (x, y) is the mouse in pixels from
//! the top left, as the layout of IconBarIconAt, hover the icon under the mouse, choiceAt the choice of the open layer
//! under it, control true while a control key is pressed (the texts of the icons change)
void RendererService::IconBarBuild(Index viewID, int width, int height, float x, float y, Index hover, Index choiceAt, bool control, OverlayGraphics& overlay)
{
	IconBarState& bar = renderViews.View(viewID).iconBarState;
	overlay.Clear();
	float iconSize, gap, barWidth;
	IconBarGeometry(viewID, height, iconSize, gap, barWidth);
	const float H = (float)height; //the layout is from the top left as the mouse, the primitives from the bottom left
	auto Quad = [&](float x0, float y0, float x1, float y1, const Float4& color)
	{
		overlay.AddRectangle(Float2({ EXUstd::Minimum(x0, x1), H - EXUstd::Maximum(y0, y1) }), Float2({ EXUstd::Maximum(x0, x1), H - EXUstd::Minimum(y0, y1) }), color);
	};
	auto Line = [&](float x0, float y0, float x1, float y1, const Float4& color, float lineWidth)
	{
		overlay.AddLine(Float2({ x0, H - y0 }), Float2({ x1, H - y1 }), color, lineWidth);
	};
	//the width of a text of the bitmap font in pixels, by its characters, not its UTF-8 bytes
	auto TextWidth = [&](const STDstring& text, float pixels)
	{
		Index n = 0;
		for (unsigned char c : text) { if ((c & 0xC0) != 0x80) { n++; } }
		return pixels/(float)glBackend.bitmapFont.fontSize*(float)glBackend.bitmapFont.characterWidth*(float)n;
	};
	//a text from its left end at its baseline
	auto Text = [&](const STDstring& text, float textX, float textY, float pixels, const Float4& color)
	{
		overlay.AddText(Float2({ textX, H - textY }), text, color, pixels);
	};
	//a symbol with a superscript at its top left, e.g. b for a local quantity, centered at (cx, cy) and made smaller to fit maxWidth
	auto Label = [&](const STDstring& superscript, const STDstring& text, float cx, float cy, float pixels, float maxWidth, const Float4& color)
	{
		float superPixels = 0.6f*pixels;
		float textWidth = TextWidth(text, pixels) + TextWidth(superscript, superPixels);
		if (textWidth > maxWidth && textWidth > 0.f)
		{
			pixels *= maxWidth/textWidth;
			superPixels *= maxWidth/textWidth;
			textWidth = maxWidth;
		}
		float textX = cx - 0.5f*textWidth;
		float baseline = cy + 0.45f*pixels;
		if (superscript.size())
		{
			Text(superscript, textX, baseline - 0.5f*pixels, superPixels, color);
			textX += TextWidth(superscript, superPixels);
		}
		Text(text, textX, baseline, pixels, color);
	};
	//an image of the TextureStore in a square of iconSize at (ix, iy)
	auto Image = [&](Index image, float ix, float iy)
	{
		Index id = (image >= 0 && image < (Index)bar.textureIDs.size()) ? bar.textureIDs[image] : -1;
		if (id < 0) { return; }
		overlay.AddImage(Float2({ ix, H - iy - iconSize }), Float2({ ix + iconSize, H - iy }), id);
	};
	//the background of an icon that is on, or under the mouse
	auto Highlight = [&](bool on, bool mouse, float ix, float iy)
	{
		if (!on && !mouse) { return; }
		Quad(ix - 0.5f*gap, iy - 0.5f*gap, ix + iconSize + 0.5f*gap, iy + iconSize + 0.5f*gap,
			on ? Float4({ 0.68f, 0.8f, 0.97f, 1.f }) : Float4({ 0.84f, 0.86f, 0.9f, 1.f }));
	};
	//a tooltip in the font size of the version string, at the display scaling, ending at tx1 and centered at ty
	auto Tooltip = [&](const STDstring& text, float tx1, float ty)
	{
		float tipFont = GetSettingsView(viewID, *visSettings).window.globalFontSize*fontSmallFactor*GetFontScaling(viewID);
		float textWidth = TextWidth(text, tipFont);
		float margin = 0.4f*tipFont;
		float tx0 = EXUstd::Maximum(0.f, tx1 - textWidth - 2.f*margin);
		tx1 = tx0 + textWidth + 2.f*margin;
		Quad(tx0, ty - 1.12f*tipFont, tx1, ty + 0.64f*tipFont, Float4({ 1.f, 1.f, 0.88f, 0.95f }));
		Text(text, tx0 + margin, ty + 0.45f*tipFont, tipFont, Float4({ 0.1f, 0.1f, 0.1f, 1.f }));
	};
	const Float4 textColor({ 0.7f, 0.1f, 0.1f, 1.f });
	const Float4 labelColor({ 0.1f, 0.15f, 0.3f, 1.f });
	const Float4 frameColor({ 0.6f, 0.62f, 0.66f, 1.f });

	if (bar.regionStep >= 2) //the region to zoom to, from its first corner to the mouse (#3026)
	{
		float rx0 = (float)bar.regionX, ry0 = (float)bar.regionY, rx1 = x, ry1 = y;
		Quad(rx0, ry0, rx1, ry1, Float4({ 0.15f, 0.42f, 0.8f, 0.15f }));
		const Float4 regionColor({ 0.15f, 0.42f, 0.8f, 1.f });
		Line(rx0, ry0, rx1, ry0, regionColor, 1.5f);
		Line(rx1, ry0, rx1, ry1, regionColor, 1.5f);
		Line(rx1, ry1, rx0, ry1, regionColor, 1.5f);
		Line(rx0, ry1, rx0, ry0, regionColor, 1.5f);
	}
	if (bar.visible > 0.f)
	{
		float x0 = (float)width - barWidth*bar.visible;
		Quad(x0, 0.f, x0 + barWidth, H, Float4({ 0.93f, 0.94f, 0.96f, 0.92f }));
		Line(x0 + 0.5f, 0.f, x0 + 0.5f, H, frameColor, 1.f);

		float fontPixels = 0.3f*iconSize;
		for (Index icon = 0; icon < IconBar::NumberOfIcons(); icon++)
		{
			float ix = x0 + gap;
			float iy = gap + icon*(iconSize + gap);
			Highlight(IconBarIconIsOn(viewID, icon), icon == hover || icon == bar.openGroup, ix, iy);
			Image(icon, ix, iy);
			if (icon == (Index)IconBar::Icon::Contour) //the symbol of the output variable at the top right
			{
				for (const IconBarChoice& choice : IconBarChoices(icon))
				{
					if (IconBarChoiceIsOn(viewID, icon, choice))
					{
						float w = TextWidth(choice.text, fontPixels) + TextWidth(choice.superscript, 0.6f*fontPixels);
						Label(choice.superscript, choice.text, ix + iconSize - 0.5f*w - 0.5f*gap, iy + 0.6f*fontPixels, fontPixels, iconSize, textColor);
					}
				}
			}
			else if (icon == (Index)IconBar::Icon::ContourComponent) //the component right of the color bar
			{
				for (const IconBarChoice& choice : IconBarChoices(icon))
				{
					if (IconBarChoiceIsOn(viewID, icon, choice)) { Label("", choice.text, ix + 0.68f*iconSize, iy + 0.5f*iconSize, 0.4f*iconSize, 0.58f*iconSize, textColor); }
				}
			}
			STDstring text = IconBarIconText(viewID, icon, control);
			if (text.size())
			{
				bool config = icon >= (Index)IconBar::Icon::Config0;
				float textWidth = TextWidth(text, fontPixels);
				float textX = config ? ix + 0.5f*(iconSize - textWidth) : ix + iconSize - textWidth - 0.5f*gap; //CFG0 ... centered on the button
				float textY = config ? iy + 0.42f*iconSize : iy + 1.1f*fontPixels; //CFG0 ... inside the button
				Text(text, textX, textY, fontPixels, config ? labelColor : textColor);
			}
		}

		//the open second layer: a row left of the bar at the height of its icon
		std::vector<IconBarChoice> choices;
		float rx0 = 0.f, ry0 = 0.f, rx1 = 0.f, ry1 = 0.f;
		bool rowShown = false;
		if (bar.openGroup >= 0)
		{
			choices = IconBarChoices(bar.openGroup);
			rowShown = IconBarRow(viewID, width, height, bar.openGroup, (Index)choices.size(), rx0, ry0, rx1, ry1);
		}
		if (rowShown)
		{
			Quad(rx0, ry0, rx1, ry1, Float4({ 0.93f, 0.94f, 0.96f, 0.95f }));
			Line(rx1, ry0 + 0.5f, rx0 + 0.5f, ry0 + 0.5f, frameColor, 1.f);
			Line(rx0 + 0.5f, ry0 + 0.5f, rx0 + 0.5f, ry1 - 0.5f, frameColor, 1.f);
			Line(rx0 + 0.5f, ry1 - 0.5f, rx1, ry1 - 0.5f, frameColor, 1.f);
			for (Index k = 0; k < (Index)choices.size(); k++)
			{
				const IconBarChoice& choice = choices[k];
				float ix = rx0 + gap + k*(iconSize + gap);
				float iy = ry0 + 0.5f*gap;
				Highlight(IconBarChoiceIsOn(viewID, bar.openGroup, choice), k == choiceAt, ix, iy);
				Image(choice.image, ix, iy);
				if (choice.image == (Index)IconBar::Icon::Label) //the symbol or component, as large as it fits
				{
					Label(choice.superscript, choice.text, ix + 0.5f*iconSize, iy + 0.5f*iconSize, 0.5f*iconSize, 0.84f*iconSize, labelColor);
				}
				else if (choice.text.size()) //the axes of a view at the top right
				{
					Text(choice.text, ix + iconSize - TextWidth(choice.text, fontPixels) - 0.5f*gap, iy + 1.1f*fontPixels, fontPixels, textColor);
				}
			}
		}

		//the tooltip: below the choice under the mouse, or left of the icon of the bar
		if (rowShown && choiceAt >= 0 && choiceAt < (Index)choices.size())
		{
			float tipFont = GetSettingsView(viewID, *visSettings).window.globalFontSize*fontSmallFactor*GetFontScaling(viewID);
			float ty = ry1 + 0.5f*gap + 1.12f*tipFont;
			if (ty + 0.64f*tipFont > H) { ty = ry0 - 0.5f*gap - 0.64f*tipFont; } //above the row at the bottom of the window
			Tooltip(choices[(size_t)choiceAt].tooltip, rx0 + gap + (float)(choiceAt + 1)*(iconSize + gap) - gap, ty);
		}
		else if (rowShown && hover == bar.openGroup) //the mouse on the icon of the open row: its tooltip above the row
		{
			float tipFont = GetSettingsView(viewID, *visSettings).window.globalFontSize*fontSmallFactor*GetFontScaling(viewID);
			float ty = ry0 - 0.5f*gap - 0.64f*tipFont;
			if (ty - 1.12f*tipFont < 0.f) { ty = ry1 + 0.5f*gap + 1.12f*tipFont; } //below the row at the top of the window
			Tooltip(IconBarTooltip(hover), rx1, ty);
		}
		else if (hover >= 0 && !(rowShown && hover == bar.openGroup))
		{
			STDstring text = IconBarTooltip(hover);
			if (hover == bar.openGroup) //the layer is not shown
			{
				text += choices.size() ? " - the window is too narrow for the choices" : " - choose an output variable first";
			}
			Tooltip(text, x0 - gap, gap + hover*(iconSize + gap) + 0.5f*iconSize);
		}
	}
}


//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//the buttons, sliders and labels of the render window (#3400): drawn as the icon bar in pixels of the frame buffer, the mouse
//after the icon bar and before the scopes and the view; a change of a state goes to PyQueueRendererControl, which the
//main thread passes to the user function

namespace
{
	//! the value of a slider at the mouse position x; offset is interactive.controls.offset
	Real SliderValueAt(const RendererControls::Control& control, int width, int height, const Float2& offset, double x)
	{
		float x0, y0, x1, y1, xa, xb, yTrack, knob;
		RendererControls::ControlRectangle(control, width, height, offset, x0, y0, x1, y1);
		RendererControls::SliderTrack(x0, y0, x1, y1, xa, xb, yTrack, knob);
		return control.SliderValue(xb > xa ? ((Real)x - xa) / (Real)(xb - xa) : 0.);
	}

	//! the drag of all elements with CTRL + left mouse button, which writes interactive.controls.offset (#4154)
	struct ControlsDragState
	{
		bool active = false;
		Index viewID = -1;
		double mouseX = 0., mouseY = 0.;	//!< the mouse at the press, in pixels from the top left
		Float2 offset;						//!< the offset at the press
		Float2 lower, upper;				//!< the range of the offset, so that a part of the elements stays in the window
	};
	ControlsDragState controlsDrag;
}

//! the index of the element at a mouse position in pixels of the frame buffer, the last added on top; -1 for none; a
//! label takes the mouse only withLabels; the caller holds the lock of the list
Index RendererService::ControlIndexAt(const RendererControls::ControlList& controls, Index viewID, int width, int height, double x, double y, bool withLabels)
{
	const Float2 offset = visSettings->interactive.controls.offset;
	for (Index i = (Index)controls.items.size() - 1; i >= 0; i--)
	{
		const RendererControls::Control& control = controls.items[i];
		if (control.view != viewID || (control.type == RendererControls::ControlType::Label && !withLabels)) { continue; }
		float x0, y0, x1, y1;
		RendererControls::ControlRectangle(control, width, height, offset, x0, y0, x1, y1);
		if (x >= x0 && x <= x1 && y >= y0 && y <= y1) { return i; }
	}
	return -1;
}

//! a press on an element starts it, the release ends it: a button sends its state when released over it, a slider its
//! value while it is dragged; CTRL + left mouse button over any element drags all elements instead; true if the mouse
//! acted on an element
bool RendererService::ControlsMouseButton(GLFWwindow* window, Index viewID, int button, int action, int mods)
{
	if (basicVisualizationSystemContainer == nullptr) { return false; }
	RendererControls::ControlList& controls = basicVisualizationSystemContainer->GetRendererControls();
	int width, height;
	GetWindowSize(window, width, height);
	double x, y;
	IconBarMouse(window, width, height, x, y);
	bool used = false;
	Index queueID = -1;
	Real queueState = 0.;
	if (action == GLFW_RELEASE && controlsDrag.active) //the end of a drag of all elements
	{
		controlsDrag.active = false;
		return true;
	}
	EXUstd::WaitAndLockSemaphore(controls.lock);
	if (action == GLFW_PRESS && button == GLFW_MOUSE_BUTTON_LEFT && (mods & GLFW_MOD_CONTROL) && width > 0 && height > 0
		&& ControlIndexAt(controls, viewID, width, height, x, y, true) >= 0)
	{
		//the range of the offset: at least a margin of the box of the elements of the view stays in the window
		const float margin = 0.02f;
		Float2 boxMin({ 1.f, 1.f }), boxMax({ 0.f, 0.f });
		for (const RendererControls::Control& control : controls.items)
		{
			if (control.view != viewID) { continue; }
			for (Index j = 0; j < 2; j++)
			{
				boxMin[j] = EXUstd::Minimum(boxMin[j], (float)EXUstd::Minimum(control.location[0][j], control.location[1][j]));
				boxMax[j] = EXUstd::Maximum(boxMax[j], (float)EXUstd::Maximum(control.location[0][j], control.location[1][j]));
			}
		}
		controlsDrag.active = true;
		controlsDrag.viewID = viewID;
		controlsDrag.mouseX = x;
		controlsDrag.mouseY = y;
		controlsDrag.offset = visSettings->interactive.controls.offset;
		controlsDrag.lower = Float2({ margin - boxMax[0], margin - boxMax[1] });
		controlsDrag.upper = Float2({ 1.f - margin - boxMin[0], 1.f - margin - boxMin[1] });
		used = true; //no element acts and the view does not move
	}
	else if (action == GLFW_RELEASE)
	{
		Index i = controls.Find(controls.activeID);
		if (i >= 0)
		{
			RendererControls::Control& control = controls.items[i];
			control.pressed = false;
			if (control.type == RendererControls::ControlType::Button && ControlIndexAt(controls, viewID, width, height, x, y) == i)
			{
				if (control.toggle) { control.state = (control.state == 0.) ? 1. : 0.; queueState = control.state; }
				else { queueState = 1.; } //a push button sends 1 and stays 0
				queueID = control.id;
			}
			used = true;
		}
		controls.activeID = -1;
	}
	else if (action == GLFW_PRESS)
	{
		Index i = ControlIndexAt(controls, viewID, width, height, x, y);
		if (i >= 0)
		{
			used = true; //no button of the mouse acts on the view through an element
			RendererControls::Control& control = controls.items[i];
			if (button == GLFW_MOUSE_BUTTON_LEFT)
			{
				control.pressed = true;
				controls.activeID = control.id;
				if (control.type == RendererControls::ControlType::Slider)
				{
					Real value = SliderValueAt(control, width, height, visSettings->interactive.controls.offset, x);
					if (value != control.state) { control.state = value; queueID = control.id; queueState = value; }
				}
			}
		}
	}
	EXUstd::ReleaseSemaphore(controls.lock);
	if (queueID >= 0) { PyQueueRendererControl(queueID, queueState); }
	if (used) { SetCallBackRefreshSignal(); }
	return used;
}

//! a slider follows the mouse while it is dragged, all elements while they are dragged with CTRL; true while an element
//! is active or the elements are dragged, so that the view does not move
bool RendererService::ControlsCursor(GLFWwindow* window, Index viewID)
{
	if (basicVisualizationSystemContainer == nullptr) { return false; }
	RendererControls::ControlList& controls = basicVisualizationSystemContainer->GetRendererControls();
	bool dragAll = controlsDrag.active && controlsDrag.viewID == viewID;
	if (controls.activeID < 0 && !dragAll) { return false; }
	int width, height;
	GetWindowSize(window, width, height);
	double x, y;
	IconBarMouse(window, width, height, x, y);
	if (dragAll) //the offset written into the setting, read by the next frame
	{
		if (width > 0 && height > 0)
		{
			Float2 offset;
			offset[0] = EXUstd::Clamp(controlsDrag.offset[0] + (float)((x - controlsDrag.mouseX) / width), controlsDrag.lower[0], controlsDrag.upper[0]);
			offset[1] = EXUstd::Clamp(controlsDrag.offset[1] + (float)((y - controlsDrag.mouseY) / height), controlsDrag.lower[1], controlsDrag.upper[1]);
			ChangeSettings([offset](VisualizationSettings& s) { s.interactive.controls.offset = offset; });
			SetCallBackRefreshSignal();
		}
		return true;
	}
	const Float2 offset = visSettings->interactive.controls.offset;
	Index queueID = -1;
	Real queueState = 0.;
	EXUstd::WaitAndLockSemaphore(controls.lock);
	Index i = controls.Find(controls.activeID);
	if (i >= 0 && controls.items[i].type == RendererControls::ControlType::Slider)
	{
		RendererControls::Control& control = controls.items[i];
		Real value = SliderValueAt(control, width, height, offset, x);
		if (value != control.state) { control.state = value; queueID = control.id; queueState = value; }
	}
	bool active = (i >= 0);
	EXUstd::ReleaseSemaphore(controls.lock);
	if (queueID >= 0) { PyQueueRendererControl(queueID, queueState); }
	return active;
}

//! the mouse wheel over a slider moves it by 1/100 of its track per step, with CTRL by 1/1000; true if it did
bool RendererService::ControlsScroll(GLFWwindow* window, Index viewID, double yoffset)
{
	if (basicVisualizationSystemContainer == nullptr) { return false; }
	RendererControls::ControlList& controls = basicVisualizationSystemContainer->GetRendererControls();
	int width, height;
	GetWindowSize(window, width, height);
	double x, y;
	IconBarMouse(window, width, height, x, y);
	bool ctrl = glfwGetKey(window, GLFW_KEY_LEFT_CONTROL) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_RIGHT_CONTROL) == GLFW_PRESS;
	Index queueID = -1;
	Real queueState = 0.;
	EXUstd::WaitAndLockSemaphore(controls.lock);
	Index i = ControlIndexAt(controls, viewID, width, height, x, y);
	bool used = (i >= 0 && controls.items[i].type == RendererControls::ControlType::Slider);
	if (used)
	{
		RendererControls::Control& control = controls.items[i];
		Real value = control.SliderValue(control.SliderPosition() + yoffset * (ctrl ? 0.001 : 0.01));
		if (value != control.state) { control.state = value; queueID = control.id; queueState = value; }
	}
	EXUstd::ReleaseSemaphore(controls.lock);
	if (queueID >= 0) { PyQueueRendererControl(queueID, queueState); }
	if (used) { SetCallBackRefreshSignal(); }
	return used;
}

//! draw the elements of the view: the primitives of RendererControls::BuildControls, which the raytracer draws as well
//! (#4127), in pixels of the frame buffer from the bottom left
void RendererService::DrawControls(GLFWwindow* window, Index viewID, int width, int height)
{
	if (basicVisualizationSystemContainer == nullptr || width <= 0 || height <= 0) { return; }
	RendererControls::BuildControls(basicVisualizationSystemContainer->GetRendererControls(), viewID, width, height,
		visSettings->interactive.controls.offset, GetFontScaling(viewID), glBackend.bitmapFont, overlayGraphics);
	OverlayBackend(viewID).DrawOverlay(width, height, overlayGraphics, false);
}

//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//the zoom and drag of the scopes while the simulation is idle (#3401): the mouse over the plot area of a scope changes
//the override of its ranges in the render state (RenderState::scopeViews), which BuildScopes draws; after the buttons
//and sliders and before the view


//! the simulation is idle: paused, or no new state for scopeIdleTime seconds; a new state resets the zoom of the scopes
bool RendererService::ScopesIdle(Index viewID)
{
	if (basicVisualizationSystemContainer == nullptr) { return false; }
	ScopeMouseState& mouse = renderViews.View(viewID).scopeMouseState;
	uint64_t counter = basicVisualizationSystemContainer->StateUpdateCounter();
	double now = EXUstd::GetTimeInSeconds();
	if (counter != mouse.lastCounter) //the simulation continues
	{
		mouse.lastCounter = counter;
		mouse.lastCounterChange = now;
		mouse.dragScope = -1;
		RenderState* state = renderViews.State(viewID);
		for (RenderState::ScopeView& view : state->scopeViews) { view.active = false; }
	}
	return basicVisualizationSystemContainer->SimulationIsPaused() || now - mouse.lastCounterChange > scopeIdleTime;
}

//! the scope whose plot area contains the mouse at (x, y), in pixels of the frame buffer from the top left, or -1
Index RendererService::ScopeAt(Index viewID, int height, double x, double y)
{
	if (!GetSettingsView(viewID, *visSettings).window.showScopes) { return -1; }
	RenderState* state = renderViews.State(viewID);
	double yb = (double)height - y; //the plot area is from the bottom left
	for (Index j = 0; j < (Index)state->scopeViews.size(); j++)
	{
		const RenderState::ScopeView& view = state->scopeViews[j];
		if (view.drawn && x >= view.box[0] && x <= view.box[2] && yb >= view.box[1] && yb <= view.box[3]) { return j; }
	}
	return -1;
}

//! the settings of scope j of a view
static const VSettingsScope& ScopeSettings(const VSettingsWindow& window, Index j)
{
	return j == 0 ? window.scope0 : (j == 1 ? window.scope1 : window.scope2);
}

//! a left click on a scope while idle starts to drag its lines, a double click resets its ranges; true if it acted
bool RendererService::ScopesMouseButton(GLFWwindow* window, Index viewID, int button, int action, int mods)
{
	ScopeMouseState& mouse = renderViews.View(viewID).scopeMouseState;
	if (action == GLFW_RELEASE)
	{
		bool dragging = mouse.dragScope >= 0;
		mouse.dragScope = -1;
		return dragging;
	}
	if (action != GLFW_PRESS || button != GLFW_MOUSE_BUTTON_LEFT || !ScopesIdle(viewID)) { return false; }
	int width, height;
	GetWindowSize(window, width, height);
	double x, y;
	IconBarMouse(window, width, height, x, y);
	Index j = ScopeAt(viewID, height, x, y);
	if (j < 0) { return false; }
	RenderState::ScopeView& view = renderViews.State(viewID)->scopeViews[j];
	double now = EXUstd::GetTimeInSeconds();
	if (mouse.lastClickScope == j && IsDoubleClick(mouse.lastClickTime, mouse.lastClickX, mouse.lastClickY, now, x, y))
	{
		view.active = false; //a double click: the ranges of the settings again
		mouse.lastClickScope = -1;
		mouse.dragScope = -1;
		SetCallBackRefreshSignal();
		return true;
	}
	mouse.lastClickScope = j;
	mouse.lastClickTime = now;
	mouse.lastClickX = x;
	mouse.lastClickY = y;
	mouse.dragScope = j;
	mouse.dragRange = view.active ? view.range : view.drawnRange;
	mouse.dragBox = view.box;
	return true;
}

//! the lines of the dragged scope follow the mouse; true while a scope is dragged
bool RendererService::ScopesCursor(GLFWwindow* window, Index viewID)
{
	ScopeMouseState& mouse = renderViews.View(viewID).scopeMouseState;
	if (mouse.dragScope < 0) { return false; }
	int width, height;
	GetWindowSize(window, width, height);
	double x, y;
	IconBarMouse(window, width, height, x, y);
	RenderState::ScopeView& view = renderViews.State(viewID)->scopeViews[mouse.dragScope];
	const std::array<float, 4>& box = mouse.dragBox;
	if (!(box[2] > box[0] && box[3] > box[1])) { return true; }
	if (!view.active && std::fabs(x - mouse.lastClickX) < 2. && std::fabs(y - mouse.lastClickY) < 2.) { return true; } //a click is not a drag
	const std::array<Real, 4>& r = mouse.dragRange;
	Real dx = (x - mouse.lastClickX) / (Real)(box[2] - box[0]) * (r[1] - r[0]);
	Real dy = -(y - mouse.lastClickY) / (Real)(box[3] - box[1]) * (r[3] - r[2]);
	view.range = { r[0] - dx, r[1] - dx, r[2] - dy, r[3] - dy };
	view.settings = ScopePlot::ScopeViewSettings(ScopeSettings(GetSettingsView(viewID, *visSettings).window, mouse.dragScope));
	view.active = true;
	SetCallBackRefreshSignal();
	return true;
}

//! the wheel over a scope while idle zooms about the mouse, with SHIFT only the horizontal axis, with CTRL only the
//! vertical one; true if it acted
bool RendererService::ScopesScroll(GLFWwindow* window, Index viewID, double yoffset)
{
	if (!ScopesIdle(viewID)) { return false; }
	int width, height;
	GetWindowSize(window, width, height);
	double x, y;
	IconBarMouse(window, width, height, x, y);
	Index j = ScopeAt(viewID, height, x, y);
	if (j < 0) { return false; }
	RenderState::ScopeView& view = renderViews.State(viewID)->scopeViews[j];
	const std::array<float, 4>& box = view.box;
	std::array<Real, 4> r = view.active ? view.range : view.drawnRange;
	bool shift = glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;
	bool ctrl = glfwGetKey(window, GLFW_KEY_LEFT_CONTROL) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_RIGHT_CONTROL) == GLFW_PRESS;
	Real factor = std::pow(0.85, yoffset); //a step of the wheel up zooms in
	Real xc = r[0] + (x - box[0]) / (Real)(box[2] - box[0]) * (r[1] - r[0]); //the values at the mouse stay where they are
	Real yc = r[2] + ((Real)height - y - box[1]) / (Real)(box[3] - box[1]) * (r[3] - r[2]);
	if (!ctrl) { r[0] = xc + (r[0] - xc) * factor; r[1] = xc + (r[1] - xc) * factor; }
	if (!shift) { r[2] = yc + (r[2] - yc) * factor; r[3] = yc + (r[3] - yc) * factor; }
	if (!(r[1] - r[0] > 1e-12 * (std::fabs(r[0]) + std::fabs(r[1]) + 1e-300) && r[3] - r[2] > 1e-12 * (std::fabs(r[2]) + std::fabs(r[3]) + 1e-300))) { return true; } //at the resolution of the numbers
	view.range = r;
	view.settings = ScopePlot::ScopeViewSettings(ScopeSettings(GetSettingsView(viewID, *visSettings).window, j));
	view.active = true;
	SetCallBackRefreshSignal();
	return true;
}


#endif //USE_GLFW_GRAPHICS
