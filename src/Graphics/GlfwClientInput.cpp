/** ***********************************************************************************************
* @brief        The input of the render window: the key table and its actions, the mouse and the joystick
*
* @author       Gerstmayr Johannes (Original implementation / Maintainer / Prompting)
* @AI-use       Implemented by Anthropic Claude Code
* @date         2026-12-14 (generated)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#include "Graphics/GlfwClient.h"

#ifdef USE_GLFW_GRAPHICS

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//the key table
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

//! the items of one kind (numbers=false) or their numbers, which also shows the items
template<class TSettings>
void RendererService::KeyToggleShow(KeyEvent& e, TSettings VisualizationSettings::* member, const char* name, bool numbers)
{
	ChangeSettings([&](VisualizationSettings& s) {
		TSettings& settings = s.*member;
		if (numbers)
		{
			settings.showNumbers = !settings.showNumbers;
			if (settings.showNumbers) { settings.show = true; }
		}
		else { settings.show = !settings.show; }
		});
	const TSettings& settings = visSettings->*member;
	UpdateGraphicsDataNow();
	ShowMessage(STDstring("show ") + name + (numbers ? " numbers: " : "s: ") + OnOffFromBool(numbers ? settings.showNumbers : settings.show), keyMessageTimeout);
}

//! one row per binding: the key, the modifiers it needs, the modifiers it ignores (CONTROL for a small step), whether
//! it repeats while the key is held, its scope and its action; tools/generators/keyBindingsEmitter.py reads these
//! rows and compares them with the documented bindings of python/exudyn/misc/keyBindings.py, so a row starts with
//! the key and the two modifier columns on one line; ESCAPE, Q and F2 are handled in OnKey before the table
InputController::InputController()
{
	const bool Once = false;	//the key acts when pressed
	const bool Repeat = true;	//and again while it is held
	const KeyScope Regular = KeyScope::Regular;
	const KeyScope View = KeyScope::View;
	using R = RendererService;
	using E = KeyEvent;

	bindings = {
		//the simulation and the status line:
		{ GLFW_KEY_SPACE, 0, 0, Repeat, Regular, [](R& r, E& e) { r.KeyPause(e); } },
		{ GLFW_KEY_F3, 0, 0, Once, Regular, [](R& r, E& e) { r.KeyShowMouseCoordinates(e); } },
		{ GLFW_KEY_F3, GLFW_MOD_CONTROL, 0, Once, Regular, [](R& r, E& e) { r.KeyShowRenderStateInfo(e); } },
		{ GLFW_KEY_F2, GLFW_MOD_CONTROL, 0, Once, Regular, [](R& r, E& e) { r.KeyRendererDiagnosis(e); } },
		{ GLFW_KEY_F5, 0, 0, Once, Regular, [](R& r, E& e) { r.KeyShowRuler(e); } },
		{ GLFW_KEY_R, 0, 0, Once, Regular, [](R& r, E& e) { r.KeyAutoRotate(e); } },
		{ GLFW_KEY_R, GLFW_MOD_CONTROL, 0, Once, Regular, [](R& r, E& e) { r.KeyRaytracer(e); } },
		//what is shown:
		{ GLFW_KEY_N, 0, 0, Once, Regular, [](R& r, E& e) { r.KeyToggleShow(e, &VisualizationSettings::nodes, "node", false); } },
		{ GLFW_KEY_B, 0, 0, Once, Regular, [](R& r, E& e) { r.KeyToggleShow(e, &VisualizationSettings::bodies, "body", false); } },
		{ GLFW_KEY_C, 0, 0, Once, Regular, [](R& r, E& e) { r.KeyToggleShow(e, &VisualizationSettings::connectors, "connector", false); } },
		{ GLFW_KEY_M, 0, 0, Once, Regular, [](R& r, E& e) { r.KeyToggleShow(e, &VisualizationSettings::markers, "marker", false); } },
		{ GLFW_KEY_L, 0, 0, Once, Regular, [](R& r, E& e) { r.KeyToggleShow(e, &VisualizationSettings::loads, "load", false); } },
		{ GLFW_KEY_S, 0, 0, Once, Regular, [](R& r, E& e) { r.KeyToggleShow(e, &VisualizationSettings::sensors, "sensor", false); } },
		{ GLFW_KEY_N, GLFW_MOD_CONTROL, 0, Once, Regular, [](R& r, E& e) { r.KeyToggleShow(e, &VisualizationSettings::nodes, "node", true); } },
		{ GLFW_KEY_B, GLFW_MOD_CONTROL, 0, Once, Regular, [](R& r, E& e) { r.KeyToggleShow(e, &VisualizationSettings::bodies, "body", true); } },
		{ GLFW_KEY_C, GLFW_MOD_CONTROL, 0, Once, Regular, [](R& r, E& e) { r.KeyToggleShow(e, &VisualizationSettings::connectors, "connector", true); } },
		{ GLFW_KEY_M, GLFW_MOD_CONTROL, 0, Once, Regular, [](R& r, E& e) { r.KeyToggleShow(e, &VisualizationSettings::markers, "marker", true); } },
		{ GLFW_KEY_L, GLFW_MOD_CONTROL, 0, Once, Regular, [](R& r, E& e) { r.KeyToggleShow(e, &VisualizationSettings::loads, "load", true); } },
		{ GLFW_KEY_S, GLFW_MOD_CONTROL, 0, Once, Regular, [](R& r, E& e) { r.KeyToggleShow(e, &VisualizationSettings::sensors, "sensor", true); } },
		{ GLFW_KEY_T, 0, 0, Once, Regular, [](R& r, E& e) { r.KeyFacesMode(e); } },
		//the dialogs and the further views:
		{ GLFW_KEY_X, 0, 0, Once, Regular, [](R& r, E& e) { r.KeyPythonCommand(e); } },
		{ GLFW_KEY_V, 0, 0, Once, Regular, [](R& r, E& e) { r.OpenVisualizationSettingsDialog(e.window, -1); } },
		{ GLFW_KEY_V, GLFW_MOD_CONTROL, 0, Once, Regular, [](R& r, E& e) { r.KeyOpenView(e); } },
		{ GLFW_KEY_H, 0, 0, Once, Regular, [](R& r, E& e) { r.KeyHelp(e); } },
		//the graphics update interval:
		{ GLFW_KEY_1, 0, 0, Once, Regular, [](R& r, E& e) { r.KeyUpdateInterval(e, 0.02f, "20ms"); } },
		{ GLFW_KEY_2, 0, 0, Once, Regular, [](R& r, E& e) { r.KeyUpdateInterval(e, 0.1f, "100ms"); } },
		{ GLFW_KEY_3, 0, 0, Once, Regular, [](R& r, E& e) { r.KeyUpdateInterval(e, 0.5f, "0.5s"); } },
		{ GLFW_KEY_4, 0, 0, Once, Regular, [](R& r, E& e) { r.KeyUpdateInterval(e, 2.f, "2s"); } },
		{ GLFW_KEY_5, 0, 0, Once, Regular, [](R& r, E& e) { r.KeyUpdateInterval(e, 100.f, "100s"); } },
		//the view: rotate about an axis of the screen (CONTROL: small step)
		{ GLFW_KEY_KP_2, 0, GLFW_MOD_CONTROL, Repeat, View, [](R& r, E& e) { r.KeyRotate(e, 0, 1.f); } },
		{ GLFW_KEY_KP_8, 0, GLFW_MOD_CONTROL, Repeat, View, [](R& r, E& e) { r.KeyRotate(e, 0, -1.f); } },
		{ GLFW_KEY_KP_4, 0, GLFW_MOD_CONTROL, Repeat, View, [](R& r, E& e) { r.KeyRotate(e, 1, 1.f); } },
		{ GLFW_KEY_KP_6, 0, GLFW_MOD_CONTROL, Repeat, View, [](R& r, E& e) { r.KeyRotate(e, 1, -1.f); } },
		{ GLFW_KEY_KP_7, 0, GLFW_MOD_CONTROL, Repeat, View, [](R& r, E& e) { r.KeyRotate(e, 2, 1.f); } },
		{ GLFW_KEY_KP_9, 0, GLFW_MOD_CONTROL, Repeat, View, [](R& r, E& e) { r.KeyRotate(e, 2, -1.f); } },
		{ GLFW_KEY_UP, GLFW_MOD_SHIFT, GLFW_MOD_CONTROL | GLFW_MOD_ALT | GLFW_MOD_SUPER, Repeat, View, [](R& r, E& e) { r.KeyRotate(e, 0, 1.f); } },
		{ GLFW_KEY_DOWN, GLFW_MOD_SHIFT, GLFW_MOD_CONTROL | GLFW_MOD_ALT | GLFW_MOD_SUPER, Repeat, View, [](R& r, E& e) { r.KeyRotate(e, 0, -1.f); } },
		{ GLFW_KEY_LEFT, GLFW_MOD_SHIFT, GLFW_MOD_CONTROL | GLFW_MOD_ALT | GLFW_MOD_SUPER, Repeat, View, [](R& r, E& e) { r.KeyRotate(e, 1, 1.f); } },
		{ GLFW_KEY_RIGHT, GLFW_MOD_SHIFT, GLFW_MOD_CONTROL | GLFW_MOD_ALT | GLFW_MOD_SUPER, Repeat, View, [](R& r, E& e) { r.KeyRotate(e, 1, -1.f); } },
		{ GLFW_KEY_LEFT, GLFW_MOD_ALT, GLFW_MOD_CONTROL | GLFW_MOD_SHIFT | GLFW_MOD_SUPER, Repeat, View, [](R& r, E& e) { r.KeyRotate(e, 2, 1.f); } },
		{ GLFW_KEY_RIGHT, GLFW_MOD_ALT, GLFW_MOD_CONTROL | GLFW_MOD_SHIFT | GLFW_MOD_SUPER, Repeat, View, [](R& r, E& e) { r.KeyRotate(e, 2, -1.f); } },
		//the view: the coordinate planes and the 3D view (SHIFT: seen from the other side)
		{ GLFW_KEY_1, GLFW_MOD_CONTROL, 0, Once, View, [](R& r, E& e) { r.KeySetView(e, 1, false); } },
		{ GLFW_KEY_2, GLFW_MOD_CONTROL, 0, Once, View, [](R& r, E& e) { r.KeySetView(e, 2, false); } },
		{ GLFW_KEY_3, GLFW_MOD_CONTROL, 0, Once, View, [](R& r, E& e) { r.KeySetView(e, 3, false); } },
		{ GLFW_KEY_4, GLFW_MOD_CONTROL, 0, Once, View, [](R& r, E& e) { r.KeySetView(e, 4, false); } },
		{ GLFW_KEY_5, GLFW_MOD_CONTROL, 0, Once, View, [](R& r, E& e) { r.KeySetView(e, 5, false); } },
		{ GLFW_KEY_6, GLFW_MOD_CONTROL, 0, Once, View, [](R& r, E& e) { r.KeySetView(e, 6, false); } },
		{ GLFW_KEY_7, GLFW_MOD_CONTROL, 0, Once, View, [](R& r, E& e) { r.KeySetView(e, 7, false); } },
		{ GLFW_KEY_1, GLFW_MOD_CONTROL | GLFW_MOD_SHIFT, 0, Once, View, [](R& r, E& e) { r.KeySetView(e, 1, true); } },
		{ GLFW_KEY_2, GLFW_MOD_CONTROL | GLFW_MOD_SHIFT, 0, Once, View, [](R& r, E& e) { r.KeySetView(e, 2, true); } },
		{ GLFW_KEY_3, GLFW_MOD_CONTROL | GLFW_MOD_SHIFT, 0, Once, View, [](R& r, E& e) { r.KeySetView(e, 3, true); } },
		{ GLFW_KEY_4, GLFW_MOD_CONTROL | GLFW_MOD_SHIFT, 0, Once, View, [](R& r, E& e) { r.KeySetView(e, 4, true); } },
		{ GLFW_KEY_5, GLFW_MOD_CONTROL | GLFW_MOD_SHIFT, 0, Once, View, [](R& r, E& e) { r.KeySetView(e, 5, true); } },
		{ GLFW_KEY_6, GLFW_MOD_CONTROL | GLFW_MOD_SHIFT, 0, Once, View, [](R& r, E& e) { r.KeySetView(e, 6, true); } },
		//the view: move (CONTROL: small step), zoom (CONTROL: small step), zoom all, zoom to the selection, the center of rotation
		{ GLFW_KEY_UP, 0, GLFW_MOD_CONTROL | GLFW_MOD_SUPER, Repeat, View, [](R& r, E& e) { r.KeyTranslate(e, 1, -1.f); } },
		{ GLFW_KEY_DOWN, 0, GLFW_MOD_CONTROL | GLFW_MOD_SUPER, Repeat, View, [](R& r, E& e) { r.KeyTranslate(e, 1, 1.f); } },
		{ GLFW_KEY_LEFT, 0, GLFW_MOD_CONTROL | GLFW_MOD_SUPER, Repeat, View, [](R& r, E& e) { r.KeyTranslate(e, 0, 1.f); } },
		{ GLFW_KEY_RIGHT, 0, GLFW_MOD_CONTROL | GLFW_MOD_SUPER, Repeat, View, [](R& r, E& e) { r.KeyTranslate(e, 0, -1.f); } },
		{ GLFW_KEY_KP_SUBTRACT, 0, GLFW_MOD_CONTROL, Repeat, View, [](R& r, E& e) { r.KeyZoom(e, false); } },
		{ GLFW_KEY_COMMA, 0, GLFW_MOD_CONTROL, Repeat, View, [](R& r, E& e) { r.KeyZoom(e, false); } },
		{ GLFW_KEY_KP_ADD, 0, GLFW_MOD_CONTROL, Repeat, View, [](R& r, E& e) { r.KeyZoom(e, true); } },
		{ GLFW_KEY_PERIOD, 0, GLFW_MOD_CONTROL, Repeat, View, [](R& r, E& e) { r.KeyZoom(e, true); } },
		{ GLFW_KEY_A, 0, 0, Once, View, [](R& r, E& e) { r.ZoomAll(e.viewID); } },
		{ GLFW_KEY_A, GLFW_MOD_CONTROL, 0, Once, View, [](R& r, E& e) { r.KeyZoomToSelection(e); } },
		{ GLFW_KEY_O, 0, 0, Once, View, [](R& r, E& e) { r.KeyRotationCenter(e); } },
	};
}

//! every binding that matches acts, as the key tests did one after the other; true if one did
bool InputController::Dispatch(RendererService& renderer, KeyEvent& event) const
{
	bool acted = false;
	for (const KeyBinding& binding : bindings)
	{
		if (binding.Matches(event.key, event.action, event.mods) && binding.scope <= event.scope)
		{
			binding.action(renderer, event);
			if (binding.scope == KeyScope::View) { event.viewChanged = true; }
			acted = true;
		}
	}
	return acted;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//the key callback
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

//! the quit of Q (stop the simulation) or ESCAPE (also close the renderer) (#3772)
void RendererService::QuitFromKey(bool escape)
{
	basicVisualizationSystemContainer->StopSimulation();		//stop solver if running
	if (escape) //escape does more than Q
	{
		basicVisualizationSystemContainer->ForceQuitSimulation();	//if solver is not running, also tell that it shall be shut down if started
		stopRenderer = true;
	}
}

//! ESCAPE, Q and F2 act before the table, as they act with interactive.ignoreKeys as well; then the key press user
//! function, then the table
void RendererService::OnKey(GLFWwindow* window, int key, int scancode, int action, int mods)
{
	ViewWindow& view = ViewWindow::Of(window);
	Index viewID = view.ViewID();
	auto stateLock = LockState(viewID);
	RenderState* state = renderViews.State(viewID);
	const VSettingsView& settingsView = GetSettingsView(viewID, *visSettings);

	if (PyGetRendererCallbackLock()) { return; }
	SetCallBackRefreshSignal();

	//Q does not close the window, but stops simulation! ESCAPE stops renderer
	if ((key == GLFW_KEY_ESCAPE && action == GLFW_PRESS) ||
        (key == GLFW_KEY_Q && action == GLFW_PRESS && mods == 0))
	{
		if (viewID == mainViewID)
		{
			bool escape = (key == GLFW_KEY_ESCAPE);
			//check long-time runs as key affects all windows (in fact the simulation); the question is about stopping
			//a running simulation, so it is not asked when none runs (#3779):
			if ((EXUstd::GetTimeInSeconds() - rendererStartTime > visSettings->general.reallyQuitTimeLimit) &&
				basicVisualizationSystemContainer->SimulationIsRunning())
			{
				//the question is queued and answered in the Python thread, which quits on Yes (QuitFromKey); the key
				//callback does not wait for it: a tkinter dialog opened inside the key event of GLFW took over the text
				//input of the window on macOS, and the next key crashed in Tk after the dialog was gone (#3772);
				//a second key within 2 s quits without the question, also without tkinter
				if (EXUstd::GetTimeInSeconds() - lastTryCloseWindow > 2 && !PyGetRendererPythonCommandLock()) //not while a dialog is open
				{
					lastTryCloseWindow = EXUstd::GetTimeInSeconds();
					ShowMessage("To really quit, answer the question, or press Q or Escape a second time", 8);
					UpdateGraphicsDataNow();
					PyQueuePythonProcess(ProcessID::AskYesNo, escape ? 1 : 0);
					return; //don't process keys or call user function
				}
			}
			QuitFromKey(escape);
			if (escape) { return; } //don't process keys or call user function
		}
		else
		{
			glfwSetWindowShouldClose(window, GL_TRUE); //notify that window shall be closed for this view; same as closing window itself
			return; //don't process keys or call user function for this window
		}
	}

	//switch ignore keys functionality
	if (key == GLFW_KEY_F2 && action == GLFW_PRESS && mods == 0)
	{
		ChangeSettings([](VisualizationSettings& s) { s.interactive.ignoreKeys = !s.interactive.ignoreKeys; });
		ShowMessage("ignore keys mode switched " + OnOffFromBool(visSettings->interactive.ignoreKeys), keyMessageTimeout);
		UpdateGraphicsDataNow(); //a redraw, so that the message is shown (#2877)
	}

	//do this first, as key may still have time to complete action
	if (visSettings->interactive.ignoreKeys)
	{
		//keyPressUserFunction uses the pybind interface and thus causes crashes when set or copied (Python thread!):
		PyQueueKeyPressed(key, action, mods); //call python user function
		return; //the table is ignored
	}

	KeyEvent event;
	event.viewID = viewID;
	event.window = window;
	event.state = state;
	event.settingsView = &settingsView;
	event.key = key;
	event.action = action;
	event.mods = mods;
	event.scope = settingsView.window.lockModelView ? KeyScope::Regular : KeyScope::View;
	inputController.Dispatch(*this, event);

	if (event.viewChanged) //do not show mouse coordinates/last point; it is invalid
	{
		view.input.hasLastMousePressed = 0;
		if (settingsView.window.showMouseCoordinates)
		{
			ShowMessage("show mouse coordinates turned of due to change of view", keyMessageTimeout);
		}
		ChangeViewSettings(viewID, [](VSettingsView& v) { v.window.showMouseCoordinates = false; });
	}
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//the key actions
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

void RendererService::KeyPause(KeyEvent&)
{
	if (visSettings->interactive.advanced.pauseWithSpacebar)
	{
		ShowMessage("SPACE pressed: switch pause on/off", keyMessageTimeout);
		basicVisualizationSystemContainer->SwitchPauseSimulation();
	}
	else //only continue, but no pause:
	{
		basicVisualizationSystemContainer->ContinueSimulation();
	}
}

void RendererService::KeyShowMouseCoordinates(KeyEvent& e)
{
	ChangeViewSettings(e.viewID, [](VSettingsView& v) { v.window.showMouseCoordinates = !v.window.showMouseCoordinates; });
	selection.rendererMessage = "";
}

//! the ruler (#2244)
void RendererService::KeyShowRuler(KeyEvent& e)
{
	ChangeViewSettings(e.viewID, [](VSettingsView& v) { v.window.showRuler = !v.window.showRuler; });
}

void RendererService::KeyShowRenderStateInfo(KeyEvent& e)
{
	ChangeViewSettings(e.viewID, [](VSettingsView& v) { v.window.showRenderStateInfo = !v.window.showRenderStateInfo; });

	if (e.settingsView->window.showRenderStateInfo) //if switched on:
	{
		//without trackMarker, as user wants to know how to set view relative to marker
		Float3 translationMV = e.state->GetTranslationF();

		STDstring str = "Set current view: SC.renderer.SetModelView(zoom=" + EXUstd::ToString(e.state->zoom, 7) + ",rotationVector=";
		str += EXUstd::ToString(e.state->GetRotationVector(basicVisualizationSystemContainer, *e.settingsView, false), 7) + ",centerPoint=";
		str += EXUstd::ToString(translationMV, 7) + ")";
		PrintDelayed(str);
	}
	selection.rendererMessage = "";
}

//! the renderer diagnosis in the status line of every view: the drawing mode, the frames and the graphics updates per
//! second, the triangles and lines of the scene; a state of the renderer, not a visualization setting
void RendererService::KeyRendererDiagnosis(KeyEvent&)
{
	showDiagnosis = !showDiagnosis;
	ForEachWindowOpen([&](Index viewID) { renderViews.View(viewID).diagnosisFrames.countsValid = false; });
	selection.rendererMessage = "";
	UpdateGraphicsDataNow(); //a redraw, so that the lines appear or go
}

void RendererService::KeyRaytracer(KeyEvent& e)
{
	ChangeViewSettings(e.viewID, [](VSettingsView& v) { v.camera.useRaytracer = !v.camera.useRaytracer; });
	ShowMessage(STDstring("CTRL-R pressed: switched raytracing ") + OnOffFromBool(e.settingsView->camera.useRaytracer) + " for view " + EXUstd::ToString(e.viewID),
		keyMessageTimeout);
}

void RendererService::KeyAutoRotate(KeyEvent&)
{
	ChangeSettings([](VisualizationSettings& s) { s.interactive.autoRotateModelView = !s.interactive.autoRotateModelView; });
	ShowMessage(STDstring("autorotation ") + OnOffFromBool(visSettings->interactive.autoRotateModelView), keyMessageTimeout);
}

//! the cycle faces / faces transparent + edges / faces transparent / only face edges / full faces with edges / faces with mesh edges
void RendererService::KeyFacesMode(KeyEvent& e)
{
	//the cycle, applied to the container's settings and to the snapshot (#4184)
	auto cycle = [](VSettingsView& settingsView)
	{
		if (!settingsView.scene.facesTransparent && settingsView.scene.showFaces && !settingsView.scene.showFaceEdges && settingsView.scene.showMeshFaces && settingsView.scene.showMeshEdges)
		{
			settingsView.scene.facesTransparent = false;
			settingsView.scene.showFaces = true;
			settingsView.scene.showFaceEdges = false;
			settingsView.scene.showMeshFaces = true;
			settingsView.scene.showMeshEdges = false;
		}
		else if (!settingsView.scene.facesTransparent && settingsView.scene.showFaces && !settingsView.scene.showFaceEdges && settingsView.scene.showMeshFaces && !settingsView.scene.showMeshEdges)
		{
			settingsView.scene.facesTransparent = true;
			settingsView.scene.showFaces = true;
			settingsView.scene.showFaceEdges = true;
			settingsView.scene.showMeshFaces = true;
			settingsView.scene.showMeshEdges = true;
		}
		else if (settingsView.scene.facesTransparent && settingsView.scene.showFaces && settingsView.scene.showFaceEdges && settingsView.scene.showMeshFaces && settingsView.scene.showMeshEdges)
		{
			settingsView.scene.facesTransparent = true;
			settingsView.scene.showFaces = true;
			settingsView.scene.showFaceEdges = false;
			settingsView.scene.showMeshFaces = true;
			settingsView.scene.showMeshEdges = true;
		}
		else if (settingsView.scene.facesTransparent && settingsView.scene.showFaces && !settingsView.scene.showFaceEdges && settingsView.scene.showMeshFaces && settingsView.scene.showMeshEdges)
		{
			settingsView.scene.facesTransparent = false;
			settingsView.scene.showFaces = true;
			settingsView.scene.showFaceEdges = true;
			settingsView.scene.showMeshFaces = true;
			settingsView.scene.showMeshEdges = true;
		}
		else if (!settingsView.scene.facesTransparent && settingsView.scene.showFaces && settingsView.scene.showFaceEdges && settingsView.scene.showMeshFaces && settingsView.scene.showMeshEdges)
		{
			settingsView.scene.facesTransparent = false;
			settingsView.scene.showFaces = false;
			settingsView.scene.showFaceEdges = true;
			settingsView.scene.showMeshFaces = false;
			settingsView.scene.showMeshEdges = true;
		}
		else if (!settingsView.scene.facesTransparent && !settingsView.scene.showFaces && settingsView.scene.showFaceEdges && !settingsView.scene.showMeshFaces && settingsView.scene.showMeshEdges)
		{
			settingsView.scene.facesTransparent = false;
			settingsView.scene.showFaces = false;
			settingsView.scene.showFaceEdges = true;
			settingsView.scene.showMeshFaces = true;
			settingsView.scene.showMeshEdges = true;
		}
		else
		{
			settingsView.scene.facesTransparent = false;
			settingsView.scene.showFaces = true;
			settingsView.scene.showFaceEdges = false;
			settingsView.scene.showMeshFaces = true;
			settingsView.scene.showMeshEdges = true;
		}

	};
	ChangeViewSettings(e.viewID, cycle);
	const VSettingsView& settingsView = *e.settingsView;
	UpdateGraphicsDataNow();
	ShowMessage("faces transparent=" + OnOffFromBool(settingsView.scene.facesTransparent) +
		", faces=" + OnOffFromBool(settingsView.scene.showFaces) +
		", face edges=" + OnOffFromBool(settingsView.scene.showFaceEdges) +
		", mesh faces=" + OnOffFromBool(settingsView.scene.showMeshFaces) +
		", mesh edges=" + OnOffFromBool(settingsView.scene.showMeshEdges)
		, keyMessageTimeout);
}

//! a dialog of the Python thread: the message, a frame that shows it, and the process queued
void RendererService::QueueDialog(GLFWwindow* window, ProcessID::Type processID, const char* name)
{
	if (PyGetRendererPythonCommandLock())
	{
		ShowMessage(STDstring(name) + " not possible; other dialog already running", 5);
	}
	else
	{
		ShowMessage(STDstring(name) + " (see other window)", 2);
		UpdateGraphicsDataNow();
		Render(window);
		//queue process and execute as soon as possible in Python (main) thread
		PySetRendererMultiThreadedDialogs(visSettings->dialogs.multiThreadedDialogs);
		PyQueuePythonProcess(processID);
	}
}

void RendererService::KeyPythonCommand(KeyEvent& e)
{
	QueueDialog(e.window, ProcessID::ShowPythonCommandDialog, "execute command");
}

void RendererService::KeyHelp(KeyEvent& e)
{
	QueueDialog(e.window, ProcessID::ShowHelpDialog, "show help information");
}

//! the window of the next view that is configured but has none yet
void RendererService::KeyOpenView(KeyEvent&)
{
	for (Index viewID = 1; viewID < renderViews.NumberOfViews(); viewID++)
	{
		if (!renderViews.IsValidWindow(viewID))
		{
			renderViews.SetWindowShouldBeCreated(viewID, true);
			PrintDelayed(STDstring("Creating window for view " + EXUstd::ToString(viewID)));
			break;
		}
	}
}

void RendererService::KeyUpdateInterval(KeyEvent&, float interval, const char* text)
{
	ChangeSettings([interval](VisualizationSettings& s) { s.general.graphicsUpdateInterval = interval; });
	ShowMessage(STDstring("Visualization update: ") + text, keyMessageTimeout);
}

//! the rotation of the view of a key: the new model view replaces the old one, and the center point follows, so that
//! the view turns about the center of rotation
void RendererService::ApplyKeyRotation(RenderState* state, const HomogeneousTransformationF& previousModelView, const HomogeneousTransformationF& newModelView)
{
	state->modelRotation = newModelView.GetHT44().GetTransposed();
	//update centerPoint accordingly (looks like rotation around rotationCenterPoint):
	state->CenterPointUpdateFromRotationChange(previousModelView.GetRotation(), newModelView.GetRotation(), false);//false=use row-major
}

//! rotate about the screen axis 0, 1 or 2 by interactive.advanced.keypressRotationStep (CONTROL: a tenth)
void RendererService::KeyRotate(KeyEvent& e, Index axis, float sign)
{
	float rotStep = visSettings->interactive.advanced.keypressRotationStep; //degrees
	if ((e.mods & GLFW_MOD_CONTROL) != 0) { rotStep *= 0.1f; }
	Float3 incRot({ 0.f,0.f,0.f });
	incRot[axis] = sign * rotStep;

	HomogeneousTransformationF previousModelView;
	previousModelView.SetHT44(e.state->modelRotation.GetTransposed());
	HomogeneousTransformationF newModelView;
	newModelView.SetRotation(EXUstd::degree2radF * incRot);
	newModelView = newModelView * previousModelView; //first multiply with newModelView to keep key-rotations aligned with screen axes
	ApplyKeyRotation(e.state, previousModelView, newModelView);
}

//! the views 1 to 6 are the coordinate planes, 7 is the 3D view; mirrored: seen from the other side
void RendererService::KeySetView(KeyEvent& e, Index view, bool mirrored)
{
	HomogeneousTransformationF previousModelView;
	previousModelView.SetHT44(e.state->modelRotation.GetTransposed());
	HomogeneousTransformationF newModelView;
	HomogeneousTransformationF tempRot;
	STDstring name;

	switch (view)
	{
	case 1:
		if (!mirrored) { newModelView.SetIdentity(); }
		else { newModelView.SetRotation(EXUstd::degree2radF * Float3({ 0, 180 ,0 })); }
		name = "View 1: 1-2-plane";
		break;
	case 2:
		newModelView.SetRotation(EXUstd::degree2radF * Float3({ -90,0,0 }));
		if (mirrored)
		{
			tempRot.SetRotation(EXUstd::degree2radF * Float3({ 0,0,180 }));
			newModelView = newModelView * tempRot;
		}
		name = "View 2: 1-3-plane";
		break;
	case 3:
		newModelView.SetRotation(EXUstd::degree2radF * Float3({ 0,-90,0 }));
		tempRot.SetRotation(EXUstd::degree2radF * Float3({ -90,0,0 }));
		newModelView = newModelView * tempRot;
		if (mirrored)
		{
			tempRot.SetRotation(EXUstd::degree2radF * Float3({ 0,0,180 }));
			newModelView = newModelView * tempRot;
		}
		name = "View 3: 2-3-plane";
		break;
	case 4:
		if (!mirrored)
		{
			newModelView.SetRotation(EXUstd::degree2radF * Float3({ 0,180,0 }));
			tempRot.SetRotation(EXUstd::degree2radF * Float3({ 0,0,90 }));
			newModelView = newModelView * tempRot;
		}
		else { newModelView.SetRotation(EXUstd::degree2radF * Float3({ 0, 0, 90 })); }
		name = "View 4: 2-1-plane";
		break;
	case 5:
		if (!mirrored)
		{
			newModelView.SetRotation(EXUstd::degree2radF * Float3({ 0,90.f,0 }));
			tempRot.SetRotation(EXUstd::degree2radF * Float3({ 0,0,90.f }));
		}
		else
		{
			newModelView.SetRotation(EXUstd::degree2radF * Float3({ -90,0,0 }));
			tempRot.SetRotation(EXUstd::degree2radF * Float3({ 0,-90,0 }));
		}
		newModelView = newModelView * tempRot;
		name = "View 5: 3-1-plane";
		break;
	case 6:
		if (!mirrored) { newModelView.SetRotation(EXUstd::degree2radF * Float3({ 0, 90 ,0 })); }
		else { newModelView.SetRotation(EXUstd::degree2radF * Float3({ 0, -90 ,0 })); }
		name = "View 6: 3-2-plane";
		break;
	default:
		newModelView.SetRotation((52 * EXUstd::degree2radF) * Float3({ -0.82f, 0.25f, 0.51487863f }));
		name = "View 7: 3D view 1";
		break;
	}
	if (mirrored) { name += " mirrored about vertical axis"; }
	ShowMessage(name, keyMessageTimeout);
	ApplyKeyRotation(e.state, previousModelView, newModelView);
}

//! move the view along the screen axis 0 or 1 by interactive.advanced.keypressTranslationStep (CONTROL: a tenth)
void RendererService::KeyTranslate(KeyEvent& e, Index axis, float sign)
{
	float transStep = visSettings->interactive.advanced.keypressTranslationStep * e.state->zoom;
	if ((e.mods & GLFW_MOD_CONTROL) != 0) { transStep *= 0.1f; }
	e.state->centerPoint[axis] += sign * transStep;
}

//! zoom in or out by interactive.advanced.zoomStepFactor (CONTROL: a small step)
void RendererService::KeyZoom(KeyEvent& e, bool zoomIn)
{
	float zoomStep = visSettings->interactive.advanced.zoomStepFactor;
	if ((e.mods & GLFW_MOD_CONTROL) != 0 && zoomStep > 0) { zoomStep = pow(zoomStep, 0.1f); } //small zoom step
	if (zoomIn) { e.state->zoom /= zoomStep; }
	else { e.state->zoom *= zoomStep; }
}

//! zoom to the item selected by a double click (#3027)
void RendererService::KeyZoomToSelection(KeyEvent& e)
{
	if (e.state->mouseSelectionItemType != ItemType::_None && e.state->mouseSelectionItemID != EXUstd::InvalidIndex)
	{
		ZoomToItem(e.viewID, Index2ItemID(e.state->mouseSelectionItemID, e.state->mouseSelectionItemType, e.state->mouseSelectionMbsNumber));
	}
	else { ShowMessage("CTRL+A zooms to the selected item: select one by a double click with the left mouse button first", 3); }
}

//! the center of rotation becomes the center of the window, in the plane of the screen
void RendererService::KeyRotationCenter(KeyEvent& e)
{
	RenderState* state = e.state;
	const float* A = state->modelRotation.GetDataPointer();
	Matrix3DF rotationMV(3, 3, { A[0], A[1], A[2],  A[4], A[5], A[6],  A[8], A[9], A[10] });

	//we only update rotation center in sceen plane, but keep "Z" coordinate unchanged
	Float3 oldRotationCenterProjected = state->rotationCenterPoint * rotationMV;
	oldRotationCenterProjected[0] = 0; //this part is updated!
	oldRotationCenterProjected[1] = 0; //this part is updated!
	state->rotationCenterPoint = rotationMV * (state->centerPoint + oldRotationCenterProjected);

	Index precision = visSettings->general.rendererPrecision;
	ShowMessage(STDstring("Set rotationCenterPoint to current center: p=[") +
		EXUstd::Num2String(state->rotationCenterPoint[0], precision) + "," +
		EXUstd::Num2String(state->rotationCenterPoint[1], precision) + "," +
		EXUstd::Num2String(state->rotationCenterPoint[2], precision) +
		"]", keyMessageTimeout);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//the mouse
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

void RendererService::OnScroll(GLFWwindow* window, double xoffset, double yoffset)
{
	ViewWindow& view = ViewWindow::Of(window);
	Index viewID = view.ViewID();
	auto stateLock = LockState(viewID);
	RenderState* state = renderViews.State(viewID);

	if (PyGetRendererCallbackLock()) { return; }
	if (ControlsScroll(window, viewID, yoffset)) { return; } //the wheel over a slider (#3400)
	if (ScopesScroll(window, viewID, yoffset)) { return; } //the wheel over a scope while idle (#3401)
	if (GetSettingsView(viewID, *visSettings).window.lockModelView) { return; }
	SetCallBackRefreshSignal();
	view.input.hasLastMousePressed = 0;

	bool ctrl = glfwGetKey(window, GLFW_KEY_LEFT_CONTROL) == GLFW_PRESS ||
		glfwGetKey(window, GLFW_KEY_RIGHT_CONTROL) == GLFW_PRESS;

	float zoomStep = visSettings->interactive.advanced.zoomStepFactor;
	if (ctrl) { zoomStep = pow(fabs(zoomStep), 0.1f); } //small zoom step

	if (yoffset*(double)zoomStep > 0) { state->zoom /= pow(fabs(zoomStep), fabs((float)yoffset)); }
	if (yoffset*(double)zoomStep < 0) { state->zoom *= pow(fabs(zoomStep), fabs((float)yoffset)); }
}

void RendererService::OnMouseButton(GLFWwindow* window, int button, int action, int mods)
{
	ViewWindow& view = ViewWindow::Of(window);
	Index viewID = view.ViewID();
	auto stateLock = LockState(viewID);
	ViewInput& input = view.input;
	RenderState* state = renderViews.State(viewID);

	if (PyGetRendererCallbackLock()) { return; }
	SetCallBackRefreshSignal();
	if (IconBarMouseButton(window, viewID, button, action, mods)) { return; } //a click on the icon bar (#3026)
	if (ControlsMouseButton(window, viewID, button, action, mods)) { return; } //a button or slider of the window (#3400)
	if (ScopesMouseButton(window, viewID, button, action, mods)) { return; } //a scope while idle (#3401)

	//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//STATE MACHINE MOUSE MOVE
	if (button == GLFW_MOUSE_BUTTON_LEFT && action == GLFW_PRESS)
	{
		bool isOrthoAxisAligned = (basicVisualizationSystemContainer->IsAxisAlignedView(*state) && GetSettingsView(viewID, *visSettings).camera.perspective == 0);

		if (isOrthoAxisAligned)
		{
			if (GetSettingsView(viewID, *visSettings).window.showMouseCoordinates)
			{
				Vector2D lastMouseOpenGL = basicVisualizationSystemContainer->PixelsToOpenGLCoordinates2D(
					input.lastMousePressedX, input.lastMousePressedY, *state);
				double dist = (state->openGLcoordinates - lastMouseOpenGL).GetL2Norm();
				Index prec = 4;
				STDstring s = "p" + EXUstd::ToString(int(input.hasLastMousePressed)) + //print index for better measuring
					": pos=[" + EXUstd::Num2String(state->openGLcoordinates[0], prec, true) +
					"," + EXUstd::Num2String(state->openGLcoordinates[1], prec, true) + "]";
				if (input.hasLastMousePressed)
				{
					s += ", lastPos=[" + EXUstd::Num2String(lastMouseOpenGL[0], prec, true) + "," + EXUstd::Num2String(lastMouseOpenGL[1], prec, true) +
						"], dist=" + EXUstd::Num2String(dist, prec, false);
					input.hasLastMousePressed++; //increment as long as it is active!
				}
				else { input.hasLastMousePressed = 1; }
				if (visSettings->interactive.logMouseCoordinates) { PrintDelayed(s); }
			}
		}

		input.lastMousePressedX = input.mousePositionX;
		input.lastMousePressedY = input.mousePositionY; //now see if the mouse moves, then switch to move mode!
		input.mouseLeftPressed = true;
		state->mouseLeftPressed = true;
	}
	if (button == GLFW_MOUSE_BUTTON_LEFT && action == GLFW_RELEASE)
	{
		//check, if it was a regular mouse press without moving
		if (input.lastMousePressedX == input.mousePositionX &&
			input.lastMousePressedY == input.mousePositionY &&
			visSettings->interactive.advanced.selectionLeftMouse &&
			!GetSettingsView(viewID, *visSettings).window.showMouseCoordinates) //but not done if mouse coordinates shown
		{
			//a double click selects; a single click only activates the window, e.g. when coming back from the solution viewer;
			//with selectionDoubleClick=False a single click selects
			double now = EXUstd::GetTimeInSeconds();
			if (!visSettings->interactive.advanced.selectionDoubleClick ||
				(input.lastLeftClickTime >= 0. && IsDoubleClick(input.lastLeftClickTime, input.lastLeftClickX,
					input.lastLeftClickY, now, input.mousePositionX, input.mousePositionY)))
			{
				input.lastLeftClickTime = -1.; //a third click starts a new double click
				Index itemID;
				MouseSelect(viewID, (Index)state->mouseCoordinates[0], (Index)state->mouseCoordinates[1], itemID);
			}
			else
			{
				input.lastLeftClickTime = now;
				input.lastLeftClickX = input.mousePositionX;
				input.lastLeftClickY = input.mousePositionY;
			}
		}

		input.mouseLeftPressed = false;
		state->mouseLeftPressed = false;
	}

	//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	if (button == GLFW_MOUSE_BUTTON_RIGHT && action == GLFW_PRESS && !input.mouseLeftPressed)
	{
		input.mouseRightPressed = true;
		input.lastMousePressedX = input.mousePositionX;
		input.lastMousePressedY = input.mousePositionY; //now see if the mouse moves, then switch to move mode!
	}
	if (button == GLFW_MOUSE_BUTTON_RIGHT && action == GLFW_RELEASE)
	{
		//check, if it was a regular mouse press without moving
		if (input.lastMousePressedX == input.mousePositionX &&
			input.lastMousePressedY == input.mousePositionY &&
			visSettings->interactive.advanced.selectionRightMouse &&
			!PyGetRendererPythonCommandLock())
		{
			Index itemID;
			bool success = MouseSelect(viewID, (Index)state->mouseCoordinates[0], (Index)state->mouseCoordinates[1], itemID);

			if (success)
			{
				ShowMessage("show item properties (see other window)", 2);
				UpdateGraphicsDataNow();
				Render(window);
				//queue process and execute as soon as possible in Python (main) thread
				PySetRendererMultiThreadedDialogs(visSettings->dialogs.multiThreadedDialogs);
				PyQueuePythonProcess(ProcessID::ShowRightMouseSelectionDialog, itemID);
			}
		}

		input.mouseRightPressed = false;
	}

	if (button == GLFW_MOUSE_BUTTON_RIGHT && action == GLFW_PRESS)
	{
		state->mouseRightPressed = true;
	}
	if (button == GLFW_MOUSE_BUTTON_RIGHT && action == GLFW_RELEASE)
	{
		state->mouseRightPressed = false;
	}

	if (button == GLFW_MOUSE_BUTTON_MIDDLE && action == GLFW_PRESS)
	{
		state->mouseMiddlePressed = true;
	}
	if (button == GLFW_MOUSE_BUTTON_MIDDLE && action == GLFW_RELEASE)
	{
		state->mouseMiddlePressed = false;
	}
}

void RendererService::OnCursorPosition(GLFWwindow* window, double xpos, double ypos)
{
	ViewWindow& view = ViewWindow::Of(window);
	Index viewID = view.ViewID();
	auto stateLock = LockState(viewID);
	ViewInput& input = view.input;
	RenderState* state = renderViews.State(viewID);

	if (PyGetRendererCallbackLock()) { return; }
	SetCallBackRefreshSignal();
	input.mousePositionX = xpos;
	input.mousePositionY = ypos;

	float height = (float)state->currentWindowSize[1];
	float factor = 2.f*state->zoom / height;

	state->mouseCoordinates = Vector2D({ xpos, ypos });
	state->openGLcoordinates = basicVisualizationSystemContainer->PixelsToOpenGLCoordinates2D(xpos, ypos, *state);
	if (ControlsCursor(window, viewID)) { return; } //a slider is dragged (#3400)
	if (ScopesCursor(window, viewID)) { return; } //a scope is dragged (#3401)

	//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//MOUSE MOVE state machine:
	//check if one should switch to mouse move mode:
	double minMove = 2;
	if (input.mouseLeftPressed && input.mode == RendererMode::_None)
	{
		if (fabs(input.lastMousePressedX - xpos) >= minMove || fabs(input.lastMousePressedY - ypos) >= minMove)
		{
			input.mode = RendererMode::Move;
			input.storedCenterPointX = state->centerPoint[0];
			input.storedCenterPointY = state->centerPoint[1];
		}
	}

	if (input.mode == RendererMode::Move)
	{
		input.hasLastMousePressed = 0; //do not show last point; it is invalid

		if (input.mouseLeftPressed && !GetSettingsView(viewID, *visSettings).window.lockModelView)
		{
			state->centerPoint[0] = input.storedCenterPointX - (float)(xpos - input.lastMousePressedX) * factor;
			state->centerPoint[1] = input.storedCenterPointY + (float)(ypos - input.lastMousePressedY) * factor;
		}
		else { input.mode = RendererMode::_None; } //finish move operation if button is released!
	}

	//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//ROTATE state machine:
	//check if one should switch to mouse move mode:
	minMove = 2; //for rotation
	if (input.mouseRightPressed && input.mode == RendererMode::_None)
	{
		input.hasLastMousePressed = 0; //do not show last point; it is invalid
		if (fabs(input.lastMousePressedX - xpos) >= minMove || fabs(input.lastMousePressedY - ypos) >= minMove)
		{
			input.mode = RendererMode::Rotate;
			input.storedModelRotation = state->modelRotation; //now store the current rotation of the modelview
		}
	}

	if (input.mode == RendererMode::Rotate)
	{
		input.hasLastMousePressed = 0; //do not show last point; it is invalid
		if (input.mouseRightPressed && !GetSettingsView(viewID, *visSettings).window.lockModelView)
		{
			//rotation shall be proportional to pixels
			float deltaX = (float)(xpos - input.lastMousePressedX);
			float deltaY = (float)(ypos - input.lastMousePressedY);
			float rotationFactor = visSettings->interactive.advanced.mouseMoveRotationFactor;

			//apply incremental rotation
			HomogeneousTransformationF previousModelView;
			previousModelView.SetHT44(input.storedModelRotation.GetTransposed());
			HomogeneousTransformationF newModelView;
			newModelView.SetRotation(EXUstd::degree2radF * Float3({ deltaY * rotationFactor, deltaX * rotationFactor, 0}) );
			newModelView *= previousModelView;

			//now store rotation in modelView and update centerPoint:
			//compute rotationCenterPoint update: only compute changes from previous modelRotation,
			//  rest is already updated in centerPoint!!!
			previousModelView.SetHT44(state->modelRotation.GetTransposed());

			state->modelRotation = newModelView.GetHT44().GetTransposed(); //only contains rotation

			state->CenterPointUpdateFromRotationChange(previousModelView.GetRotation(), newModelView.GetRotation(), false); //false=use row-major

		}
		else { input.mode = RendererMode::_None; } //finish move operation if button is released!
	}
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//the joystick
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

//! return true, if joystick available and updated values are available; if joystickNumber==EXUstd::InvalidIndex, chose a joystick;
//! if joystickNumber!=EXUstd::InvalidIndex, it uses the fixed joystick until end of Renderer
bool RendererService::GetJoystickValues(ViewInput& input, Vector3D& position, Vector3D& rotation, Index& joystickNumber)
{
	bool initFirst = false; //if initialized first, also store the first values in the input of the view
	if (joystickNumber == EXUstd::InvalidIndex)
	{
		//check if joystick available
		for (Index i = 0; i <= GLFW_JOYSTICK_LAST - GLFW_JOYSTICK_1; i++)
		{
			if (glfwJoystickPresent(GLFW_JOYSTICK_1 + i))
			{
				int count;
				glfwGetJoystickAxes(GLFW_JOYSTICK_1 + i, &count);
				if (count == 6)
				{
					initFirst = true;
					joystickNumber = i;
					ShowMessage("found 6-axis joystick with ID " + EXUstd::ToString(i)+"; using for translation/rotation input", 5);
					break;
				}
			}
		}
	}

	if (joystickNumber >= 0)
	{
		int count;
		const float* axes = glfwGetJoystickAxes(GLFW_JOYSTICK_1 + joystickNumber, &count);
		if (count == 6) //ignore all other joysticks!
		{
			for (Index j = 0; j < 3; j++)
			{
				position[j] = axes[j];
				rotation[j] = axes[j + 3];
			}
		}
		if (initFirst)
		{
			input.storedJoystickPosition = position;
			input.storedJoystickRotation = rotation;
		}
		return true;
	}
	return false;
}

//! read joystick values; if changed, send refresh signal for graphics
void RendererService::ProcessJoystick()
{
	//joysticks only affect opened windows which have focus
	ForEachWindowOpen([&](Index viewID)
		{
			auto stateLock = LockState(viewID);
			RenderState* state = renderViews.State(viewID);
			ViewInput& input = renderViews.View(viewID).input;
			GLFWwindow* window = renderViews.GetWindow(viewID);
			bool focused = false;
			{
				KeepXErrorHandler keepXErrorHandler; //(#3778)
				focused = glfwGetWindowAttrib(window, GLFW_FOCUSED);
			}
			if (focused)
			{

				if (visSettings->interactive.useJoystickInput &&
					input.mode == RendererMode::_None && //only if no other move/zoom action ongoing!
					GetJoystickValues(input, state->joystickPosition, state->joystickRotation, state->joystickAvailable))
				{
					Vector3D diffPos = state->joystickPosition - input.storedJoystickPosition;
					Vector3D diffRot = state->joystickRotation - input.storedJoystickRotation;
					input.storedJoystickPosition = state->joystickPosition;
					input.storedJoystickRotation = state->joystickRotation;

					if (GetSettingsView(viewID, *visSettings).window.lockModelView) { return; }

					if (!(diffPos == 0. && diffRot == 0.))
					{
						SetCallBackRefreshSignal();
					}
					if (!(diffPos == 0.))
					{
						float fact = 2.f * state->zoom * visSettings->interactive.advanced.joystickScaleTranslation; //add more weight to translation in plane
						state->centerPoint[0] -= fact * (float)diffPos[0];
						state->centerPoint[1] += fact * (float)diffPos[1];

						state->zoom *= (1.f + visSettings->interactive.advanced.joystickScaleTranslation * (float)diffPos[2]);
					}
					if (!(diffRot == 0.))
					{
						diffRot *= visSettings->interactive.advanced.joystickScaleRotation;

						//the incremental rotations about x, y and z in front of the model rotation, as the mouse rotation
						//composes them (without the GL matrix stack: a window of the modern renderer may have no context)
						HomogeneousTransformationF rotationX, rotationY, rotationZ, previousModelView;
						rotationX.SetRotationX(EXUstd::degree2radF * (float)diffRot[0]);
						rotationY.SetRotationY(-EXUstd::degree2radF * (float)diffRot[1]);
						rotationZ.SetRotationZ(-EXUstd::degree2radF * (float)diffRot[2]);
						previousModelView.SetHT44(state->modelRotation.GetTransposed());
						HomogeneousTransformationF newModelView = rotationX * rotationY * rotationZ * previousModelView;
						state->modelRotation = newModelView.GetHT44().GetTransposed(); //store rotation in modelRotation, applied in model rendering
					}
				}
			}
		}
	);
}

#endif //USE_GLFW_GRAPHICS
