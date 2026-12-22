/** ***********************************************************************************************
* @brief        Implementation of GlfwClient
*
* @author       Gerstmayr Johannes (Original implementation / Maintainer / Prompting)
* @AI-use       Modified by Anthropic Claude Code
* @date         2019-05-24 (generated)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN
                
************************************************************************************************ */

#include "Graphics/GlfwClient.h"
#include "Utilities/SlimArray.h"
#include "Linalg/Geometry.h"
#include "Linalg/BoundingBox.h"

#include "Graphics/Raytracing.h"
#include "Graphics/TextureStore.h"
#include "Graphics/ScopePlot.h"
#ifdef EXUDYN_MODERN_RENDERER
#include "Graphics/ModernBackend.h" //the modern renderer, chosen by exudyn.special.renderer.useModern (RG28)
#endif


#ifdef USE_GLFW_GRAPHICS

#define GlfwRendererUsePNG //deactivate this flag for compatibility; switches to .TGA image output

//we need to exclude Python36 (in fact Ubuntu18.04, where glfw is not available with stb_image_write.h
#if (defined(__EXUDYN__LINUX__) && defined(__EXUDYN__PYTHON36))
#undef GlfwRendererUsePNG 
#endif

//GlfwRendererUsePNG only makes sense if GLFW_GRAPHICS is available
#ifdef GlfwRendererUsePNG
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "deps/stb_image_write.h" //for save image as .PNG
#endif

using namespace std::string_literals; // enables s-suffix for std::string literals

#include <ostream>
#include <array>
#include <vector>
#include <stdio.h>
#include <fstream> //for image save to file

#include <chrono> //sleep_for()

#include "Graphics/GlfwClient.h"

#ifndef GL_SAMPLES
#define GL_SAMPLES 0x80A9 //OpenGL 1.3; the gl.h of Windows has OpenGL 1.1
#endif

extern bool globalPyRuntimeErrorFlag; //stored in Stdoutput.cpp; set true by StopRendererOnError() where an error ends a run; this causes to shut down secondary processes, such as graphics, etc.

#if defined(__EXUDYN__APPLE__)
#include <objc/runtime.h>
#include <objc/message.h>
//THE ACTIVATION GOES BACK WHEN THE RENDERER CLOSES (macOS): a Python that stays the active app without an event loop
//of its own (Spyder with the Inline backend) lets a click into another app wait for seconds (beachball). Becoming an
//accessory gives the activation back; only the change from regular to accessory does, so the renderer makes the
//process regular at every start. With figures of matplotlib open, the process stays the regular app (#3851)
namespace
{
	const long activationPolicyRegular = 0;	//NSApplicationActivationPolicyRegular: Dock icon, may be the active app
	const long activationPolicyAccessory = 1;	//NSApplicationActivationPolicyAccessory: no Dock icon, gives up the activation

	//! NSApplication called through the Objective-C runtime, as this file is C++; Cocoa is linked for GLFW
	id SharedApplication()
	{
		return ((id(*)(Class, SEL))objc_msgSend)(objc_getClass("NSApplication"), sel_registerName("sharedApplication"));
	}

	bool GetBool(id object, const char* selector)
	{
		return ((BOOL(*)(id, SEL))objc_msgSend)(object, sel_registerName(selector));
	}

	void SetActivationPolicy(long policy)
	{
		((BOOL(*)(id, SEL, long))objc_msgSend)(SharedApplication(), sel_registerName("setActivationPolicy:"), policy);
	}

	//! true if the process has windows of another library, e.g. figures of matplotlib, on the screen or in the Dock; not
	//! those of Tk, as a dialog of Exudyn (SolutionViewer) may still be open when the renderer closes
	bool HasForeignWindows()
	{
		id windows = ((id(*)(id, SEL))objc_msgSend)(SharedApplication(), sel_registerName("windows"));
		const unsigned long numberOfWindows = ((unsigned long(*)(id, SEL))objc_msgSend)(windows, sel_registerName("count"));
		for (unsigned long i = 0; i < numberOfWindows; i++)
		{
			id window = ((id(*)(id, SEL, unsigned long))objc_msgSend)(windows, sel_registerName("objectAtIndex:"), i);
			const bool isTkWindow = STDstring(object_getClassName(window)).find("TK") != STDstring::npos; //TKWindow, TKPanel, ...
			if (!isTkWindow && (GetBool(window, "isVisible") || GetBool(window, "isMiniaturized"))) { return true; }
		}
		return false;
	}

	//! gives the activation back to the previous app (Spyder, VS Code); waitForHandOff: process the events until it is gone
	void HandOffActivation(bool waitForHandOff)
	{
		//an accessory would lose the Dock icon of the figures and put them behind the previous app. Not regular again
		//after the hand-off: the Dock keeps a dead icon if Python ends right after it
		if (HasForeignWindows()) { return; }
		SetActivationPolicy(activationPolicyAccessory);
		const int maxWaitSteps = 50; //0.5 s at most
		for (int i = 0; waitForHandOff && i < maxWaitSteps && GetBool(SharedApplication(), "isActive"); i++)
		{
			glfwWaitEventsTimeout(0.01); //the activation is given up only when the events are processed
		}
	}
}
#endif
//output of the renderer thread goes through PrintDelayed(...) or ShowMessage(...): pout is not thread safe and std::cout does not work in Spyder

//++++++++++++++++++++++++++++++++++++++++++
//GlfwPlatform
void GlfwPlatform::SetMultiThreaded(bool flag)
{
	multiThreaded = flag;
#if defined(__EXUDYN__APPLE__)
	multiThreaded = false;
#endif
}

bool GlfwPlatform::Init()
{
	glfwSetErrorCallback(error_callback);
	if (!glfwInit()) { return false; }
#if defined(__EXUDYN__APPLE__)
	SetActivationPolicy(activationPolicyRegular); //Dock icon while the renderer is open
#endif
	return true;
}

void GlfwPlatform::Terminate(bool waitForHandOff)
{
#if defined(__EXUDYN__APPLE__)
	glfwPollEvents(); //Cocoa removes the destroyed windows from the screen only when it processes its events (#2906)
	HandOffActivation(waitForHandOff); //before glfwTerminate(), as it processes events
#endif
	glfwTerminate(); //should be called from main thread, but also works from the render thread
}

void GlfwPlatform::PollEvents()
{
	KeepXErrorHandler keepXErrorHandler; //(#3778)
	glfwPollEvents();
}

void GlfwPlatform::WaitEventsTimeout(double seconds)
{
	KeepXErrorHandler keepXErrorHandler; //(#3778)
	glfwWaitEventsTimeout(seconds);
}

void GlfwPlatform::PostEmptyEvent()
{
	glfwPostEmptyEvent();
}
//++++++++++++++++++++++++++++++++++++++++++

RendererService rendererService;

void RendererService::SnapshotSettings()
{
	if (basicVisualizationSystemContainer == nullptr) { return; }
	std::lock_guard<std::mutex> lock(settingsMutex);
	settingsSnapshot = basicVisualizationSystemContainer->GetVisualizationSettings();
}

void RendererService::ChangeSettings(const std::function<void(VisualizationSettings&)>& change)
{
	std::lock_guard<std::mutex> lock(settingsMutex);
	if (basicVisualizationSystemContainer != nullptr) { change(basicVisualizationSystemContainer->GetVisualizationSettings()); }
	change(settingsSnapshot);
}

void RendererService::ChangeViewSettings(Index viewID, const std::function<void(VSettingsView&)>& change)
{
	ChangeSettings([&](VisualizationSettings& settings) { change(GetSettingsView(viewID, settings)); });
}

RendererService::RendererService() : glBackend(*this), raytraceBackend(*this)
{
	renderViews.SetService(this); //the views find their renderer by it, the callbacks their view
	ResetInput();
#ifdef EXUDYN_MODERN_RENDERER
	modernBackend.reset(new ModernBackend(*this));
#endif
};

Index RendererService::NumberOfModernMeshes()
{
#ifdef EXUDYN_MODERN_RENDERER
	return static_cast<ModernBackend*>(modernBackend.get())->NumberOfGpuMeshes();
#else
	return 0;
#endif
}

Index RendererService::NumberOfGpuSortedTriangles()
{
#ifdef EXUDYN_MODERN_RENDERER
	return static_cast<ModernBackend*>(modernBackend.get())->NumberOfGpuSortedTriangles();
#else
	return 0;
#endif
}

void RendererService::MakeContextCurrent(Index viewID)
{
	GLFWwindow* window = renderViews.GetWindow(viewID);
#ifdef EXUDYN_MODERN_RENDERER
	if (modernRendererActive || modernWindowsWithoutAPI) //the platform of the modern renderer: its device, or the one context of the main window
	{
		ModernPlatform::MakeCurrent(renderViews.GetWindow(mainViewID), window);
		return;
	}
#endif
	glfwMakeContextCurrent(window);
}

void RendererService::SwapBuffers(Index viewID)
{
	GLFWwindow* window = renderViews.GetWindow(viewID);
#ifdef EXUDYN_MODERN_RENDERER
	if (modernRendererActive || modernWindowsWithoutAPI)
	{
		ModernPlatform::Present(window);
		return;
	}
#endif
	glfwSwapBuffers(window);
}

RenderBackend& RendererService::OverlayBackend(Index viewID)
{
	if (visSettings != nullptr && GetSettingsView(viewID, *visSettings).camera.useRaytracer) { return RealtimeBackend(); } //the realtime backend of the run shows the image and draws over it
	return RealtimeBackend();
}


//! show an RGBA image of imageWidth x imageHeight pixels, its bottom row first, filling the window (#4183)
void ViewWindow::PresentImage(const ResizableArray<unsigned char>& pixelsRGBA, Index imageWidth, Index imageHeight, Index windowWidth, Index windowHeight)
{
	const Index RTcolorDepth = 4;
	if (imageWidth <= 0 || imageHeight <= 0 || pixelsRGBA.NumberOfItems() < imageWidth * imageHeight * RTcolorDepth) { return; }
	glPushAttrib(GL_ENABLE_BIT | GL_TEXTURE_BIT);
	glPushClientAttrib(GL_CLIENT_ALL_ATTRIB_BITS);

	//coherent with Render3Dobjects:
	glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
	glStencilMask(~0); //make sure that all stencil bits are cleared
	glClearStencil(0);

	glDisable(GL_DEPTH_TEST);
	glDisable(GL_LIGHTING);
	glDisable(GL_BLEND);
	glEnable(GL_TEXTURE_2D);
	glColor3f(1.0f, 1.0f, 1.0f);  // Don't modulate texture color

	//the texture of the view: made at the first frame and when the size changes, else refilled
	bool newTexture = (imageTexture == 0 || imageWidth != imageTextureWidth || imageHeight != imageTextureHeight);
	if (newTexture)
	{
		DeleteImageTexture();
		glGenTextures(1, &imageTexture);
		imageTextureWidth = imageWidth;
		imageTextureHeight = imageHeight;
	}
	glBindTexture(GL_TEXTURE_2D, imageTexture);
	if (newTexture)
	{
		glTexImage2D(GL_TEXTURE_2D, 0, RTcolorDepth, imageWidth, imageHeight, 0,
			GL_RGBA, GL_UNSIGNED_BYTE, pixelsRGBA.GetDataPointer()); //only GL_RGBD with 4 colors seems to work properly
		glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
		glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
	}
	else
	{
		glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, imageWidth, imageHeight, GL_RGBA, GL_UNSIGNED_BYTE, pixelsRGBA.GetDataPointer());
	}

	// --- Set up exact pixel-space orthographic projection
	glMatrixMode(GL_PROJECTION);
	glPushMatrix();
	glLoadIdentity();
	glOrtho(0.0, windowWidth, 0.0, windowHeight, -1.0, 1.0);

	glMatrixMode(GL_MODELVIEW);
	glPushMatrix();
	glLoadIdentity();

	glViewport(0, 0, windowWidth, windowHeight);

	// --- Draw full-screen textured quad
	glBindTexture(GL_TEXTURE_2D, imageTexture);


	glBegin(GL_QUADS);
	glTexCoord2f(0.0f, 0.0f); glVertex2i(0, 0);
	glTexCoord2f(1.0f, 0.0f); glVertex2i(windowWidth, 0);
	glTexCoord2f(1.0f, 1.0f); glVertex2i(windowWidth, windowHeight);
	glTexCoord2f(0.0f, 1.0f); glVertex2i(0, windowHeight);
	glEnd();

	// --- Restore matrices
	glMatrixMode(GL_MODELVIEW);
	glPopMatrix();
	glMatrixMode(GL_PROJECTION);
	glPopMatrix();

	glPopClientAttrib();
	glPopAttrib();
}

void ViewWindow::DeleteImageTexture()
{
	if (imageTexture != 0 && glIsTexture(imageTexture)) { glDeleteTextures(1, &imageTexture); } //0 where the modern renderer showed the images
	imageTexture = 0;
	imageTextureWidth = 0;
	imageTextureHeight = 0;
}

void RendererService::ResetInput()
{
	for (Index viewID = 0; viewID < renderViews.NumberOfViews(); viewID++) { renderViews.View(viewID).input.Reset(); }
	selection.Reset();
}

//! add status message, e.g., if button is pressed
void RendererService::ShowMessage(const STDstring& str, Real timeout)
{
	EXUstd::WaitAndLockSemaphore(showMessageSemaphore); 
	selection.rendererMessage = str;
	if (timeout != 0)
	{
		selection.renderMessageTimeout = EXUstd::GetTimeInSeconds() + timeout;
	}
	else
	{
		selection.renderMessageTimeout = 0;
	}
	EXUstd::ReleaseSemaphore(showMessageSemaphore); 
}

//! called when according key has been pressed to close window, etc.
void RendererService::OnWindowClose(GLFWwindow* window)
{
	Index viewID = ViewWindow::Of(window).ViewID();
	if (viewID == mainViewID) //no action on other windows, as they will be closed in DoRendererTasks()
	{
		if (PyGetRendererCallbackLock()) {
			glfwSetWindowShouldClose(window, GL_FALSE);
			return;
		}

		bool reallyQuit = true;

		const Real timeoutCloseWindow = 8;
		if ((EXUstd::GetTimeInSeconds() - rendererStartTime > visSettings->general.reallyQuitTimeLimit) &&
			basicVisualizationSystemContainer->SimulationIsRunning() && //only while a simulation runs (#3779)
			(EXUstd::GetTimeInSeconds() - lastTryCloseWindow > 2)) //hardcoded, 2 seconds
		{
			reallyQuit = false;
			ShowMessage("To really close window, click twice on icon", timeoutCloseWindow);
			if (verboseRenderer) { PrintDelayed("Long running simulation: requires second click to close window!"); }
			glfwSetWindowShouldClose(window, GL_FALSE);
		}

		lastTryCloseWindow = EXUstd::GetTimeInSeconds();
		if (reallyQuit)
		{
			ShowMessage("closing renderer ..."); //in regular cases this is not visible
			basicVisualizationSystemContainer->StopSimulation();		//stop solver if running
			basicVisualizationSystemContainer->ForceQuitSimulation();	//if solver is not running, also tell that it shall be shut down if started

			glfwSetWindowShouldClose(window, GL_FALSE);
			stopRenderer = true;
		}
	}
}

void RendererService::OnContentScale(GLFWwindow* window, float xscale, float yscale) 
{ 
	Index viewID = ViewWindow::Of(window).ViewID();
	auto stateLock = LockState(viewID);
	SetContentScaling(viewID, xscale, yscale); 
}


//! Zoom all for OpenGL renderer
void RendererService::ZoomAll(Index viewID, bool updateGraphicsData, bool computeMaxScene, bool render)
{
	auto stateLock = LockState(viewID);
	RenderState* state = renderViews.State(viewID);

	if (updateGraphicsData) { UpdateGraphicsDataNow(); }
	if (computeMaxScene) 
	{ 
		state->ComputeMaxSceneSize(*visSettings, graphicsDataList, basicVisualizationSystemContainer, viewID);
	}
	renderViews.View(viewID).input.hasLastMousePressed = 0;
	Float3 cameraPosition = GetSettingsView(viewID, *visSettings).camera.cameraPosition;
	state->ComputeZoomAll(*visSettings, basicVisualizationSystemContainer, viewID, &cameraPosition);
	ChangeViewSettings(viewID, [&](VSettingsView& v) { v.camera.cameraPosition = cameraPosition; }); //moved by a camera-centric perspective view (#3000)

	//a view enabled without a window (the raytracer of renderer.EnableView(viewID, createWindow=False)) is zoomed, not drawn (#4015)
	if (render && renderViews.IsValidWindow(viewID)) { Render(renderViews.GetWindow(viewID)); }
}

void RendererService::ZoomToItem(Index viewID, Index itemID)
{
	auto stateLock = LockState(viewID);
	RenderState* state = renderViews.State(viewID);
	renderViews.View(viewID).input.hasLastMousePressed = 0;
	Float3 cameraPosition = GetSettingsView(viewID, *visSettings).camera.cameraPosition;
	if (!state->ComputeZoomToItem(*visSettings, graphicsDataList, basicVisualizationSystemContainer, viewID, itemID, &cameraPosition))
	{
		ShowMessage("zoom to item: the item draws nothing", 3);
	}
	ChangeViewSettings(viewID, [&](VSettingsView& v) { v.camera.cameraPosition = cameraPosition; }); //moved by a camera-centric perspective view (#3000)
}

void RendererService::DoAutoRotation(Index viewID)
{
	auto stateLock = LockState(viewID);
	RenderState* state = renderViews.State(viewID);

	if (visSettings->interactive.autoRotateModelView && !doAutoRotate)
	{
		lastTimeAutoRotate = EXUstd::GetTimeInSeconds();
	}
	doAutoRotate = visSettings->interactive.autoRotateModelView;
	Float3 rot = visSettings->interactive.autoRotationVelocity;

	Real dt = EXUstd::GetTimeInSeconds() - lastTimeAutoRotate;
	if (doAutoRotate && dt > 0.001)
	{
		lastTimeAutoRotate = EXUstd::GetTimeInSeconds();
		Matrix3DF incRot = EXUlie::ExpSO3((float)dt * rot);
		Matrix4DF transform;
		transform.SetScalarMatrix(4, 1.f);
		transform.SetSubmatrix(incRot, 0, 0);
		state->modelRotation = transform * state->modelRotation;
	}
}

//! select the item at the pixel (mouseX, mouseY) of the window, show a message and highlight it; true if an item was selected
bool RendererService::MouseSelect(Index viewID, Index mouseX, Index mouseY, Index& itemID)
{
	RenderState* state = renderViews.State(viewID);

	//the highlight of an earlier selection ends first: the item is picked as after the highlight period (#3804)
	selection.highlightIndex = EXUstd::InvalidIndex;
	selection.highlightTimeout = 0.;

	float zDepth;
	std::array<double, 3> position = { 0., 0., 0. };
	bool hasPosition = false;
	RealtimeBackend().SelectItem(viewID, mouseX, mouseY, itemID, zDepth, position, hasPosition);

	const Real timeOutHighlightItem = 2.; //long enough to see which item it is (#2877)
	ItemID2IndexType(itemID, selection.highlightIndex, selection.highlightType, selection.highlightMbsNumber);

	state->mouseSelectionMbsNumber = selection.highlightMbsNumber;
	state->mouseSelectionItemType = selection.highlightType;
	state->mouseSelectionItemID = selection.highlightIndex;
	state->mouseSelectionZdepth = zDepth;
	state->mouseSelectionHasPosition = hasPosition && itemID != 0;
	state->mouseSelectionPosition = Vector3D({ position[0], position[1], position[2] });

	if (selection.highlightType != ItemType::_None && selection.highlightIndex != EXUstd::InvalidIndex)
	{
		selection.highlightTimeout = EXUstd::GetTimeInSeconds() + timeOutHighlightItem;

		STDstring itemTypeName;
		STDstring itemName;
		bool rv = GetItemInformation(itemID, itemTypeName, itemName);

		if (rv)
		{
			ShowMessage("Selected item: " + itemTypeName +
				", index = " + EXUstd::ToString(selection.highlightIndex) + " (" + itemName + ")", 0);
		}
		return true;
	}
	else
	{
		ShowMessage("no item selected", 2);
		return false;
	}
}

//! start renderer
//! called from main Python thread
bool RendererService::StartRenderer(Index verbose, bool hidden, bool useModern, bool useSoftwareDevice)
{
	//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//initializat and detect running renderer
	verboseRenderer = verbose;
	rendererTasksCount = 0;
	modernRendererRequested = useModern && modernBackend != nullptr; //read by the render thread at the first window
	modernSoftwareDevice = useSoftwareDevice;
	if (useModern && modernBackend == nullptr && !rendererActive)
	{
		PyWarning("renderer.noModernRenderer", "exudyn.special.renderer.useModern: this build has no modern renderer (exudev build --modern-renderer); the OpenGL renderer draws");
	}

	lastGraphicsUpdate = EXUstd::GetTimeInSeconds() - 1000.; //do some update at beginning
	lastEventUpdate = lastGraphicsUpdate;
    rendererStartTime = EXUstd::GetTimeInSeconds();
    lastTryCloseWindow = rendererStartTime - 1000; //
    iconBarStandardUpdateInterval = -1.f; //taken when the icon bar is drawn first (#3026)
	for (Index viewID = 0; viewID < renderViews.NumberOfViews(); viewID++) { renderViews.View(viewID).iconBarState.startShownUntil = -1.; } //shown again when the window opens (#3396)
	{
		std::lock_guard<std::mutex> lock(diagnosisMutex); //the rates of this run
		for (Index viewID = 0; viewID < renderViews.NumberOfViews(); viewID++) { renderViews.View(viewID).diagnosisFrames = ViewWindow::DiagnosisFrames(); }
		diagnosisBuildStart = 0.;
		diagnosisUpdatesPerSecond = 0.f;
		diagnosisBuildTime = 0.f;
	}

	globalPyRuntimeErrorFlag = false; //if previous renderer crashed, this allows to relase this error even if the old renderer is still running

	if (!rendererActive) { ShutdownWindowless(); } //the render thread sets up the device of the modern renderer anew
	if (rendererActive)//check that renderer is not already running and that link to SystemContainer exists
	{
		PyWarning("renderer.alreadyActive", "OpenGL renderer already active");
		return false;
	}
	else if (basicVisualizationSystemContainer != nullptr) //check that renderer is not already running and that link to SystemContainer exists
	{
		PySetRendererCallbackLock(false); //reset callback lock if still set from earlier run (for safety ...)
		PySetRendererPythonCommandLock(false); //reset command callback lock if still set from earlier run (for safety ...)
		SnapshotSettings(); //the settings as Python set them before Start (#4184)

		// initializes renderState - now with settings already given; 
		// this is done to make OpenGL zoom and maxSceneCoordinates work; 
		// MUST always be done due to conformity with earlier functionality 
		// otherwise, would not reset model rotation, etc.; 
		// if user likes to preserve renderstate->copy before and set after start!
		basicVisualizationSystemContainer->InitializeRenderState(true); 

		//*** further initialization ***
		basicVisualizationSystemContainer->SetComputeMaxSceneRequest(true); //computes maxSceneCoordinates for perspective and shadow
		for (Index viewID = 0; viewID < renderViews.NumberOfViews(); ++viewID)
		{
			basicVisualizationSystemContainer->SetZoomAllRequest(viewID, visSettings->general.autoFitScene);
		}
		basicVisualizationSystemContainer->ForceQuitSimulation(false);	//reset flag if set from earlier simulations
		basicVisualizationSystemContainer->StopSimulation(false);		//reset flag if set from earlier simulations; the SC and all mbs stop flags are set true only at exit of renderer, therefore must be reset when restarting!

		platform.error = 0; 
		hiddenWindows = hidden; //read by the render thread when it creates a window

		if (platform.ThreadJoinable()) //thread is still running from previous call ...
		{
			platform.JoinThread();
		}

		//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
		//now we startup new thread
		if (verboseRenderer) { pout << "Setup OpenGL renderer ...\n"; } //still thread-safe

		platform.SetMultiThreaded(visSettings->general.useMultiThreadedRendering);
		ChangeSettings([&](VisualizationSettings& s) { s.general.useMultiThreadedRendering = platform.multiThreaded; }); //macOS renders single-threaded: also in the settings

		if (visSettings->general.showHelpOnStartup > 0) {
			ShowMessage("press H for help on keyboard and mouse functionality", visSettings->general.showHelpOnStartup);
		}

		if (platform.multiThreaded)
		{
			platform.StartThread([this]() { InitCreateWindow(); });
			Index timeOut = visSettings->general.rendererStartupTimeout / 10;

			Index i = 0;
			while (i++ < timeOut && !(rendererActive || platform.error > 0)) //wait 5 seconds for thread to answer; usually 150ms in Release and 500ms in debug mode
			{
				std::this_thread::sleep_for(std::chrono::milliseconds(10));
			}
			if (verboseRenderer) { pout << "waited for " << i * 10 << " milliseconds \n"; }
			if (rendererActive)
			{
				if (verboseRenderer) { pout << "OpenGL renderer started!\n"; }
				UpdateGraphicsDataNow(); //in case of previous run, otherwise old state will be shown
				//SetVisualizationIsRunning is set by the renderer thread through its backlink
				return true;
			}
			else
			{
				if (platform.error == 1)
				{
					//here we are still in the main Python thread, so we can call SysError
					SysError("Start of OpenGL renderer failed: glfwInit() failed");
				}
				else if (platform.error == 2)
				{
					SysError("Start of OpenGL renderer failed: glfwCreateWindow() failed");
				}
				else
				{
					StopRendererOnError(); //a window the render thread opens after the timeout closes at once
					SysError("Start of OpenGL renderer failed: timeout");
				}
				return false;
			}
		}
		else
		{
			//do all initialization for start of renderer
			InitCreateWindow();
			if (rendererActive)
			{
				if (verboseRenderer) { pout << "Single-threaded OpenGL renderer started!\n"; }
				UpdateGraphicsDataNow(); //in case of previous run, otherwise old state will be shown
				return true;
			}
			else
			{
				if (platform.error == 1)
				{
					SysError("Start of Single-threaded OpenGL renderer failed: glfwInit() failed");
				}
				else if (platform.error == 2)
				{
					SysError("Start of Single-threaded OpenGL renderer failed: glfwCreateWindow() failed");
				}
				else { SysError("Start of Single-threaded OpenGL renderer failed"); }
				return false;
			}
		}
	}
	else
	{
		PyError("No SystemContainer has been attached to renderer (or it has been detached). Renderer cannot be started without SystemContainer.", PyErrorType::modelError);
		return false;
	}
	return false; //not needed, but to suppress warnings
}

//! stop the renderer engine and its thread
//! called from main Python thread
void RendererService::StopRenderer()
{
	if (renderViews.GetWindow(0, false)) //only first window needed
	{
		stopRenderer = true;
		glfwSetWindowShouldClose(renderViews.GetWindow(mainViewID, false), GL_TRUE); //only main window is ok

		if (platform.multiThreaded)
		{
			Index timeOut = 100; //1 second (can also hang longer ...)
			bool raytracerEnabled = false;
			ForEachEnabledView([&](Index viewID) {
				if (GetSettingsView(viewID, *visSettings).camera.useRaytracer) { raytracerEnabled = true; }
				});
			if (raytracerEnabled) {timeOut = 2000;} //2026-01-03: increased to 20s for raytracer, which should capture most scenarios

			Index i = 0;
			while (i++ < timeOut && rendererActive) //wait 5 seconds for thread to answer
			{
				std::this_thread::sleep_for(std::chrono::milliseconds(10));
			}

			if (rendererActive) { SysError("OpenGL Renderer could not be stopped safely\n"); }

			//the windows are destroyed in the renderer thread (FinishRunLoop), as GLFW requires

			renderViews.SetWindow(0, nullptr); //this is used to identify if window has already been generated

			//after this command, this thread is terminated! ==> nothing will be done any more
			if (platform.ThreadJoinable()) //thread is still running from previous call ...
			{
				if (verboseRenderer) { outputBuffer.WriteVisualization("renderer.Stop(): second thread join main thread ...\n"); }

				platform.JoinThread();
				if (verboseRenderer) { outputBuffer.WriteVisualization("  ... joined\n"); }
			}
		}
		else
		{
			FinishRunLoop(); //shut down manually
		}
	}
	else
	{
		if (platform.multiThreaded)
		{
			if (platform.ThreadJoinable()) //thread is still running from previous call ...
			{
				if (verboseRenderer) { outputBuffer.WriteVisualization("renderer.Stop(): window already closed; now second thread join main thread ...\n"); }
				platform.JoinThread();
				if (verboseRenderer) { outputBuffer.WriteVisualization("  ... joined\n"); }
			}
		}
	}
}

//! WHERE THE WINDOW WAS, written back into the settings of its view (#2689), so that
//! "store settings" in the visualization settings dialog - or
//! overrideSettings.Store(SC) - keeps a render window where the user left it.
//!
//! Nothing happens unless view*.window.storeRenderWindowGeometry is True, and it is False by
//! default: a settings structure that changed by itself would make the dialog's "diff to
//! default" report a window size and position after every run, and a user storing settings for
//! an unrelated reason would pin their window without meaning to. That is the same reason
//! visualizationSettings.dialogs.storeDialogPositions exists for the dialogs.
//!
//! glfwGetWindowPos and glfwSetWindowPos are both about the CONTENT area, so what is written
//! here is what CreateViewWindow reads back - unlike a tkinter geometry string, which carries
//! the frame.
void RendererService::RecordWindowGeometry(Index viewID)
{
	const VisualizationSettings* settings = visSettings;
	ViewWindowList* views = &renderViews;
	if (settings == nullptr || !views->IsValidWindow(viewID)) { return; }
	if (!GetSettingsView(viewID, *settings).window.storeRenderWindowGeometry) { return; }

	//WHAT THE RENDER STATE SAYS, which is refreshed on every Render: one place knows
	//where the window is, and this reads it
	const RenderState* state = views->State(viewID);
	if (state == nullptr || state->currentWindowSize[0] <= 0 || state->currentWindowSize[1] <= 0)
	{
		return;                                  //an iconified window reports nothing usable
	}

	ChangeViewSettings(viewID, [state](VSettingsView& v) {
		v.window.renderWindowSize = state->currentWindowSize;
		v.window.renderWindowPosition = state->currentWindowPosition;
		});
}

//! THE OPEN WINDOW TAKES THE SIZE AND POSITION of the settings of its view (#3774), which
//! renderer.SetState - and so RestoreSavedState - has just written; the same values and the same
//! sentinel as when CreateViewWindow places a new window
void RendererService::ApplyWindowGeometry(Index viewID, GLFWwindow* window)
{
	const VisualizationSettings* settings = visSettings;
	if (settings == nullptr || window == nullptr) { return; }
	const VSettingsWindow& windowSettings = GetSettingsView(viewID, *settings).window;

	const Index2& size = windowSettings.renderWindowSize;
	if (size[0] >= 2 && size[1] >= 2) { glfwSetWindowSize(window, (int)size[0], (int)size[1]); }
	const Index2& position = windowSettings.renderWindowPosition;
	if (position[0] >= 0 && position[1] >= 0) { glfwSetWindowPos(window, (int)position[0], (int)position[1]); }
}

//! Initializes and starts viewID=0, 1, 2, ...; HAS TO BE CALLED FROM GLFWClient THREAD
bool RendererService::CreateViewWindow(Index viewID)
{
	KeepXErrorHandler keepXErrorHandler; //(#3772)
	//NOTE: view 0 may only be called from InitCreateWindow!!!

	//window hints stay set for the next window, so these are set for every window
	int multiSamples = 0; //no multisampling
#ifndef __EXUDYN__APPLE__
	const Index multiSampling = visSettings->openGL.multiSampling;
	if ((multiSampling >= 2 && multiSampling <= 4) || multiSampling == 8 || multiSampling == 16) //the values the setting allows; otherwise no multisampling
	{
		multiSamples = (int)multiSampling; //multisampling=4, means 4 times larger buffers! but leads to smoother graphics
	}
#endif
	glfwWindowHint(GLFW_SAMPLES, multiSamples);
	glfwWindowHint(GLFW_VISIBLE, hiddenWindows ? GLFW_FALSE : GLFW_TRUE);
	glfwWindowHint(GLFW_DECORATED, hiddenWindows ? GLFW_FALSE : GLFW_TRUE); //a hidden window has the size asked for: the title bar of a decorated window sets a minimum width, 348 pixels at 300 % display scaling (#4286)

	const bool alwaysOnTop = GetSettingsView(viewID, *visSettings).window.alwaysOnTop;
	glfwWindowHint(GLFW_FLOATING, alwaysOnTop ? GLFW_TRUE : GLFW_FALSE); //floating above other windows; set for every window, which views 1-3 otherwise inherit from view 0 (#4204)
	if (alwaysOnTop)
	{
		if (verboseRenderer) { PrintDelayed("enable GLFW_FLOATING"); }
	}

	const int minWidth = 2; //avoid zero size
	const int minHeight = 2; //avoid zero size
	const int maxWidth = 2 * 8192; //limit upper size to 16K, 16:9 for now ...
	const int maxHeight = 2 * 4608; //limit upper size to 16K, 16:9 for now ...

	int sizex = EXUstd::Clamp((int)renderViews.State(viewID)->currentWindowSize[0], minWidth, maxWidth);
	int sizey = EXUstd::Clamp((int)renderViews.State(viewID)->currentWindowSize[1], minHeight, maxHeight);

	STDstring title = (viewID == mainViewID) ? "Exudyn OpenGL Main View 0" : STDstring("Exudyn View ") + EXUstd::ToString(viewID);

	GLFWwindow* parentWindow = (viewID == mainViewID) ? NULL : renderViews.GetWindow(mainViewID);
	//the modern renderer draws every window through its platform (ModernPlatform): with Direct3D 11 the windows have
	//no API of their own and get a swapchain each; with OpenGL the views 1-3 are drawn with the context of the main
	//window, where the platform allows it - their windows get no context of their own on Windows, an unused one on
	//X11 (for its visual)
	bool withoutContext = false;
#ifdef EXUDYN_MODERN_RENDERER
	const bool withMainContext = modernRendererActive && viewID != mainViewID && ModernGL::SharedContextAvailable();
	const bool attachToPlatform = modernWindowsWithoutAPI || withMainContext;
	withoutContext = modernWindowsWithoutAPI || (withMainContext && ModernGL::ViewWindowWithoutContext());
	glfwWindowHint(GLFW_CLIENT_API, withoutContext ? GLFW_NO_API : GLFW_OPENGL_API);
#endif
	GLFWwindow* window = glfwCreateWindow(sizex, sizey, title.c_str(), NULL, withoutContext ? NULL : parentWindow); //GLFW refuses a share for a window without context
#ifdef EXUDYN_MODERN_RENDERER
	glfwWindowHint(GLFW_CLIENT_API, GLFW_OPENGL_API);
	if (window != nullptr && attachToPlatform)
	{
		STDstring error;
		if (!ModernPlatform::AttachWindow(viewID == mainViewID ? window : renderViews.GetWindow(mainViewID), window, error))
		{
			PrintDelayed("WARNING: the window of view " + EXUstd::ToString(viewID) + " cannot be drawn by the modern renderer: " + error);
			glfwDestroyWindow(window);
			window = nullptr;
		}
	}
#endif

	if (!window)
	{
		PrintDelayed(STDstring("GLFWRenderer::CreateViewWindow: window could not be created for view ")+EXUstd::ToString(viewID));
		renderViews.SetWindow(viewID, NULL);
		renderViews.State(viewID)->windowOpen = false;
		renderViews.State(viewID)->viewEnabled = false;
		return false;
	}
	else
	{
		if (verboseRenderer) { PrintDelayed(STDstring("glfwCreateWindow(...) successful for view ") + EXUstd::ToString(viewID)); }
		renderViews.SetWindow(viewID, window);
		renderViews.State(viewID)->windowOpen = true;
		renderViews.State(viewID)->viewEnabled = true;

		//WHERE THE WINDOW GOES, if it was asked for (#2689). The
		//default is (-1,-1) and a negative coordinate means "wherever the window manager puts it",
		//which is what happened before this setting existed - so a window is placed only on purpose,
		//by a script or by ~/.exudyn/config.json, and every view has its own. The maintainer measured
		//that a GLFW window position is always positive, which is what makes a negative one free as
		//the sentinel
		const Index2& windowPosition = GetSettingsView(viewID, *visSettings).window.renderWindowPosition;
		if (windowPosition[0] >= 0 && windowPosition[1] >= 0)
		{
			glfwSetWindowPos(window, (int)windowPosition[0], (int)windowPosition[1]);
			if (verboseRenderer)
			{
				PrintDelayed(STDstring("window of view ") + EXUstd::ToString(viewID) + " placed at ("
					+ EXUstd::ToString(windowPosition[0]) + "," + EXUstd::ToString(windowPosition[1]) + ")");
			}
		}
	}


	//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	// determine the windows scale; 
	float xWindowScale = 1;
	float yWindowScale = 1;
#if GLFW_CONTENT_SCALE_AVAILABLE
	if (!hiddenWindows) //a hidden window is on no display: its images do not depend on the display scaling of the system
	{
		glfwGetWindowContentScale(window, &xWindowScale, &yWindowScale);
		if (verboseRenderer) { PrintDelayed("display scaling of the system (glfwGetWindowContentScale) = " + EXUstd::ToString(xWindowScale) + ", " + EXUstd::ToString(yWindowScale)); }
	}
#endif
	SetContentScaling(viewID, xWindowScale, yWindowScale, false); //must be done before initialization of fonts; no message, which would hide the help hint (#3771)

	//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//allow for very small windows, but never get 0 ...; x-size anyway limited due to windows buttons
	glfwSetWindowSizeLimits(window, 2, 2, maxWidth, maxHeight);
	if (!visSettings->general.limitWindowToScreenSize)
	{
		glfwSetWindowSize(window, sizex, sizey); //this call ensures that window size is really the requested size; tested on windows
	}

	if (verboseRenderer) { PrintDelayed("glfwSetWindowSizeLimits(...) successful"); }

	//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//set keyback functions
	glfwSetKeyCallback(window, key_callback);			//keyboard input
	glfwSetScrollCallback(window, scroll_callback);		//mouse wheel input
	glfwSetMouseButtonCallback(window, mouse_button_callback);
	glfwSetCursorPosCallback(window, cursor_position_callback);
	if (verboseRenderer) { PrintDelayed("mouse and key callbacks successful"); }

	glfwSetWindowCloseCallback(window, window_close_callback);
	glfwSetWindowRefreshCallback(window, window_refresh_callback);
#if GLFW_CONTENT_SCALE_AVAILABLE
	glfwSetWindowContentScaleCallback(window, window_content_scale_callback);
#endif
	if (verboseRenderer) { PrintDelayed("window callbacks successful"); }
	//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++


	//Needed here (otherwise no overlay text ...):
	MakeContextCurrent(viewID); //seems to be required to activate content upon window creation ...?
	if (verboseRenderer) { PrintDelayed("glfwMakeContextCurrent(...) successful"); }
	if (!modernWindowsWithoutAPI) //the GL state of a window with a context; a window of the Direct3D 11 backend has none
	{
		if (multiSamples != 0)
		{
			glEnable(GL_MULTISAMPLE); //usually activated by default, but better to have it anyway; needs the context of the window
			if (verboseRenderer) { PrintDelayed("enable GL_MULTISAMPLE"); }
		}

		//+++++++++++++++++
		//initialization of important global OpenGL parameters once every view:
		glClearDepth(1.0f); //depth cleared to far plane
		glEnable(GL_DEPTH_TEST); //enables depth, which is default to draw objects behind others
		glEnable(GL_NORMALIZE);  //for normals that are not normalized ... adjusts them to avoid strange light effects (performance issue, but not for modern GPUs)
		//+++++++++++++++++
	}

	//+++++++++++++++++++++++++++++++++
	//joystick
	renderViews.State(viewID)->joystickAvailable = EXUstd::InvalidIndex; //this causes to search for new joystick and, if found, store its first values in the input of the view
	{
		//the message and its timeout survive, so that the help hint of Start() goes away after its time (#3773)
		Real messageTimeout = selection.renderMessageTimeout;
		renderViews.View(viewID).input.Reset(); //the input of the new view, and the selection
		selection.Reset();
		selection.renderMessageTimeout = messageTimeout;
	}

	return true;
}

//! Stops and removes a viewID=1,2, ...; MAY BE CALLED FROM ANY THREAD
void RendererService::CloseViewWindow(Index viewID)
{
	if (renderViews.GetWindow(viewID, false))
	{
		if (viewID == mainViewID) { stopRenderer = true; } //the window of another view is destroyed by the render loop, which goes on (#4169)
		glfwSetWindowShouldClose(renderViews.GetWindow(viewID, false), GL_TRUE); //causes window to be closed
	}
	if (renderViews.IsEnabledView(viewID))
	{
		renderViews.SetEnabledView(viewID, false); //this causes the view to get inactive
	}
}



void RendererService::SetContentScaling(Index viewID, float xScale, float yScale, bool showMessage)
{
	if (viewID < MAX_VIEWS_GLFW) { renderViews.View(viewID).contentScaling = 0.5f*(xScale + yScale); } //simplified for now!
	ApplyDisplayScaling(viewID, showMessage);
}

void RendererService::ApplyDisplayScaling(Index viewID, bool showMessage)
{
	//called by every Render(), so that general.displayScaleFactor acts while the renderer runs (#2893);
	//the display scaling of the system times displayScaleFactor (#2898)
	float fontScaleOld = GetFontScaling(viewID);
	float scaling = 1.f;
	if (viewID < MAX_VIEWS_GLFW && renderViews.View(viewID).contentScaling > 0.f)
	{
		scaling = renderViews.View(viewID).contentScaling;
	}
	if (visSettings->general.displayScaleFactor > 0.f)
	{
		scaling *= visSettings->general.displayScaleFactor;
	}
	SetFontScaling(viewID, scaling);

	if (showMessage && GetFontScaling(viewID) != fontScaleOld)
	{
		ShowMessage(STDstring("Font scaling of view ") + EXUstd::ToString(viewID) + ": " + EXUstd::ToString(GetFontScaling(viewID)), 3.);
	}
}

float RendererService::GetFontScaling(Index viewID)
{
	if (renderViews.State(viewID, false) != nullptr)
	{
		return renderViews.State(viewID, true)->displayScaling;
	}
	else { return 1; }
}

void RendererService::SetFontScaling(Index viewID, float scaling)
{
    if (renderViews.State(viewID,false) != nullptr)
    {
		renderViews.State(viewID, false)->displayScaling = scaling;
    }
}

//! this is the create function for window0/view0
void RendererService::InitCreateWindow()
{
	try
	{
		//glfwInit, the window and its context; the handler is restored at the end of this block, before RunLoop():
		//a dialog opened while the renderer runs installs the handler of Tk, and a restore after the loop removed it,
		//so that the next BadWindow of Tk ended the process when the renderer stopped (#3772)
		KeepXErrorHandler keepXErrorHandler;
		Index viewID = mainViewID;
		
		//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
		// common GLFW startup

		//this is now running in separate thread, can only output to rendererOut.
		if (verboseRenderer) { PrintDelayed("InitCreateWindow"); }
		if (!platform.Init())
		{
			if (verboseRenderer) { PrintDelayed("glfwInit failed"); }

			platform.error = 1; //StartRenderer, which waits for this, raises the error in the Python thread (#4184)
			return;
		}

		//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

		//special behavior for main view:
		modernRendererActive = false; //decided below, with the device or the context of the main window
		{
			std::lock_guard<std::mutex> lock(diagnosisMutex);
			modernPlatformInfo.clear();
			legacyGLInfo.clear(); //read at the first frame of the legacy renderer
		}
		modernWindowsWithoutAPI = false;
#ifdef EXUDYN_MODERN_RENDERER
		//a backend with a device of its own (Direct3D 11) is set up before the first window, which is then created
		//without an API; if it fails, the legacy renderer draws in GL windows, with a warning (design note, section 9)
		STDstring platformInfo, platformError;
		if (modernRendererRequested && ModernPlatform::WindowsWithoutAPI())
		{
			if (ModernPlatform::Initialize(nullptr, modernSoftwareDevice, (int)visSettings->openGL.multiSampling, platformInfo, platformError)) { modernWindowsWithoutAPI = true; }
			else
			{
				PrintDelayed(STDstring("WARNING: the modern renderer could not set up ") + ModernPlatform::BackendName() + ": " + platformError + "; the OpenGL renderer draws");
				modernRendererRequested = false;
			}
		}
#endif
		if (!CreateViewWindow(viewID))
		{
			platform.error = 2; //StartRenderer raises the error in the Python thread, in both modes (#4184)
#ifdef EXUDYN_MODERN_RENDERER
			ModernPlatform::Shutdown();
#endif
			platform.Terminate();
			return;
		}
		GLFWwindow* window = renderViews.GetWindow(viewID, false);

		Real timeFont = EXUstd::GetTimeInSeconds();
		if (modernWindowsWithoutAPI) { glBackend.InitializeWithoutContext(); } //the bitmap font and the icons for the modern renderer; no GL context exists
		else { glBackend.Initialize(viewID); } //the fonts and the display lists, in the context the views share
		timeFont = EXUstd::GetTimeInSeconds() - timeFont;
		if (verboseRenderer) { PrintDelayed("LegacyGLBackend::Initialize successful (took "+EXUstd::ToString(std::round(timeFont*1000.)/1000.)+" seconds)"); }

#ifdef EXUDYN_MODERN_RENDERER
		//the GL backend needs GL 4.1 in a compatibility context (the legacy drawing stays beside it), checked with
		//the context of the main window; else the legacy renderer draws, with a warning
		if (modernRendererRequested)
		{
			const bool sufficient = modernWindowsWithoutAPI || ModernPlatform::Initialize(window, modernSoftwareDevice, (int)visSettings->openGL.multiSampling, platformInfo, platformError);
			if (sufficient)
			{
				modernBackend->Initialize(viewID);
				modernRendererActive = true;
				{
					std::lock_guard<std::mutex> lock(diagnosisMutex);
					modernPlatformInfo = platformInfo;
				}
				if (verboseRenderer) { PrintDelayed(STDstring("modern renderer active (") + ModernPlatform::BackendName() + "): " + platformInfo); }
			}
			else
			{
				PrintDelayed("WARNING: " + platformError + "; the OpenGL renderer draws");
			}
		}
		if (modernRendererActive) { drawSamples = ModernPlatform::SampleCount(); }
		else
#endif
		{
			//what the window got, which may be less than asked for: a virtual display (Xvfb) has no multisampling
			GLint samples = 0;
			glGetIntegerv(GL_SAMPLES, &samples);
			drawSamples = samples > 1 ? samples : 1;
		}

		//+++++++++++++++++++++++++++++++++
		//depending on flags, do some changes to window
		if (!hiddenWindows) //iconify and maximize would show a hidden window
		{
			if (GetSettingsView(viewID, *visSettings).window.showWindow)
			{
				glfwShowWindow(window); //show the window when created ... should by anyway done, but did not work in Spyder so far
			}
			else
			{
				glfwIconifyWindow(window); //iconify window
			}
			if (GetSettingsView(viewID, *visSettings).window.maximize)
			{
				glfwMaximizeWindow(window);
			}
		}

		//+++++++++++++++++++++++++++++++++
		//do this just before RunLoop, all initialization finished ...
		ScopePlot::ResetMessage(); //the message of a scope comes once per start (#3237)
		rendererActive = true; //this is still threadsafe, because main thread waits for this signal!
		//+++++++++++++++++++++++++++++++++
	}
	catch (const std::exception& e) // reference to the base of a polymorphic object
	{
		outputBuffer.WriteVisualization(STDstring("Exception in GLFW::InitCreateWindow:\n") + e.what() + "\n");
		return;
	}
	catch (...)
	{
		outputBuffer.WriteVisualization("Unknown Exception in GLFW::InitCreateWindow\n");
		return;
	}

	//exceptions starting from here are catched in RunLoop before FinishRunLoop (which stops thread...)
	if (platform.multiThreaded)
	{
		if (verboseRenderer) { PrintDelayed("InitCreateWindow finished: Starting renderer loop"); }
		RunLoop();
	}
	else
	{
		if (verboseRenderer) { PrintDelayed("InitCreateWindow finished: Ready to update window using renderer.DoIdleTasks(...)"); }
	}
}

void RendererService::RunLoop()
{
	try
	{
		while (rendererActive && 
			!glfwWindowShouldClose(renderViews.GetWindow(mainViewID)) && //loop ends when main window is closed ...
			!stopRenderer && !globalPyRuntimeErrorFlag)
		{
			DoRendererTasks();
		}
	}
	catch (const std::exception& e) // reference to the base of a polymorphic object
	{
		outputBuffer.WriteVisualization(STDstring("Exception in Renderer loop:\n") + e.what() + "\nclosing renderer.\n");
	}
	catch (...)
	{

		outputBuffer.WriteVisualization("Unknown Exception in Renderer loop\nclosing renderer.\n");
	}
	EXUstd::ReleaseSemaphore(renderFunctionRunning); //in case that it crashed after lock
	EXUstd::ReleaseSemaphore(showMessageSemaphore); //in case that it crashed after lock
	for (auto data : *graphicsDataList) //lock prevents from closing renderer consistently!
	{
		data->ClearLock();
	}

	FinishRunLoop();
}

void RendererService::DoRendererTasks(bool graphicsUpdateAndRender)
{
	SnapshotSettings(); //the pass reads one consistent set of settings (#4184)
	Real updateInterval = (Real)(visSettings->general.graphicsUpdateInterval);
	Real time = EXUstd::GetTimeInSeconds();

	if (!platform.multiThreaded) //do this before rendering ...
	{
		//ONLY THE OUTERMOST IDLE OPERATION PUMPS (#2643): a nested one would run a second
		//event loop inside the first - fatal on macOS - and would start the next queued Python
		//while the previous one is still on the stack. It renders instead, which is what the
		//settings dialog wants from it when dialogs.multiThreadedDialogs is set.
		if (idleOperationDepth <= 1 && time >= lastEventUpdate + 0.01) //should be very responsive - 100Hz is ok
		{
			if (pollEventsInIdleTasks) { platform.PollEvents(); } //do not wait, just do tasks if they are there
			lastEventUpdate = time;
			PyProcessExecuteQueue(); //if still some elements open in queue; MAY ONLY BE DONE IN SINGLE-THREADED MODE
			ProcessJoystick(); //done per view
        }
	}

	//in any case multithreaded or not:
	for (Index viewID = 1; viewID < renderViews.NumberOfViews(); viewID++)
	{
		if (renderViews.IsValidWindow(viewID) && glfwWindowShouldClose(renderViews.GetWindow(viewID)))
		{
			RecordWindowGeometry(viewID); //before it is gone, see above
#ifdef EXUDYN_MODERN_RENDERER
			if (modernRendererActive) { MakeContextCurrent(mainViewID); ModernPlatform::DetachWindow(renderViews.GetWindow(viewID)); } //the one context leaves the window before it goes, its swapchain is released
#endif
			glfwDestroyWindow(renderViews.GetWindow(viewID)); //should be called from main thread, but also works this way!
			renderViews.SetWindow(viewID, nullptr);
			renderViews.State(viewID)->windowOpen = false;
			//now we still can use the view, similarly to main view after renderer.Stop(); DON'T SET: renderViews.State(viewID)->viewEnabled = false;
			if (verboseRenderer) { PrintDelayed(STDstring("Close window of view ")+EXUstd::ToString(viewID)); }
		}
		if (renderViews.GetWindowShouldBeCreated(viewID))
		{
			if (renderViews.IsValidWindow(viewID))
			{
				PrintDelayed(STDstring("Received GetWindowShouldBeCreated signal while window already exists for view ") + EXUstd::ToString(viewID));
			}
			else
			{
				bool success = CreateViewWindow(viewID); //CreateViewWindow already does the error-message
				renderViews.SetWindowShouldBeCreated(viewID, false);
				if (verboseRenderer && success) { PrintDelayed(STDstring("Created window for view ") + EXUstd::ToString(viewID)); }
			}
		}
	}

	ForEachWindowOpen([&](Index viewID) {
		if (basicVisualizationSystemContainer->GetAndResetWindowGeometryRequest(viewID))
		{
			ApplyWindowGeometry(viewID, renderViews.GetWindow(viewID));
		}
		});

	if (platform.multiThreaded ||
		(time >= lastGraphicsUpdate + updateInterval) ||
		GetCallBackRefreshSignal() ||
		graphicsUpdateAndRender)
	{
		const uint64_t buildsBefore = basicVisualizationSystemContainer->GraphicsDataBuildCounter();
		const double buildStart = EXUstd::GetTimeInSeconds();
		basicVisualizationSystemContainer->UpdateGraphicsData(*visSettings); //the build reads the snapshot (#4184)
		DiagnosisCountBuild(basicVisualizationSystemContainer->GraphicsDataBuildCounter() != buildsBefore, EXUstd::GetTimeInSeconds() - buildStart);
		bool maxSceneComputed = false;
		if (basicVisualizationSystemContainer->GetComputeMaxSceneRequest())
		{
			ForEachEnabledView([&](Index viewID) {
				auto stateLock = LockState(viewID);
				RenderState* state = renderViews.State(viewID);
				state->ComputeMaxSceneSize(*visSettings, graphicsDataList, basicVisualizationSystemContainer, viewID);
				});

			maxSceneComputed = true;
			basicVisualizationSystemContainer->SetComputeMaxSceneRequest(false);
		}
		ForEachEnabledView([&](Index viewID) {
				if (basicVisualizationSystemContainer->GetAndResetZoomAllRequest(viewID))
				{
					ZoomAll(viewID, false, !maxSceneComputed, false);
				}
				Index itemID = basicVisualizationSystemContainer->GetAndResetZoomToItemRequest(viewID);
				if (itemID != itemIDinvalidValue) { ZoomToItem(viewID, itemID); }
			});
		DoAutoRotation(mainViewID); //currently available only for main view
		
		{
			GraphicsDataListReadGuard readGuard(graphicsDataList); //every view of this frame draws the same build
			ForEachWindowOpen([&](Index viewID) {
				GLFWwindow* window = renderViews.GetWindow(viewID);
				Index selectX, selectY;
				if (basicVisualizationSystemContainer->GetAndResetSelectRequest(viewID, selectX, selectY)) //a selection asked for by Python, as a click
				{
					Index itemID;
					MakeContextCurrent(viewID);
					MouseSelect(viewID, selectX, selectY, itemID);
				}
				Render(window); //saves the frame to an image file, in case of the flag
				});
			//an enabled view without a window: its image drawn offscreen by the modern renderer when asked for, at the
			//size of its window settings, e.g. the cameras of a robot (#4234)
			if (modernRendererActive)
			{
				ForEachEnabledView([&](Index viewID) {
					if (renderViews.IsWindowOpen(viewID) || !basicVisualizationSystemContainer->SaveImageRequest(viewID)) { return; }
					const auto& size = GetSettingsView(viewID, *visSettings).window.renderWindowSize;
					SetRenderStateScreenSize(viewID, (int)size[0], (int)size[1]);
					SaveImage(viewID);
					});
			}
		}

		lastGraphicsUpdate = time;
		SetCallBackRefreshSignal(false);
	}

	if (platform.multiThreaded)
	{
		platform.WaitEventsTimeout((double)updateInterval); //wait x seconds for next event
		ProcessJoystick();
    }
	rendererTasksCount++;
}

void RendererService::FinishRunLoop()
{
	KeepXErrorHandler keepXErrorHandler; //the windows destroyed (#3772)
	if (verboseRenderer) { outputBuffer.WriteVisualization("Finish renderer loop ...\n"); }

	if (globalPyRuntimeErrorFlag)
	{
		PrintDelayed("render window stopped because of error");
	}
	if (basicVisualizationSystemContainer)
	{
		basicVisualizationSystemContainer->StopSimulation(); //if user waits for termination of render engine, it tells that window is closed
	}
	JoinImageWriter(); //the last PNG is on disk when the renderer has stopped

	if (renderViews.HasValidWindows())
	{
		//the GL names of the fonts, the sphere lists and the scene textures belong to the context the views share, which
		//is gone with the windows: deleted while it is current (#4171)
		GLFWwindow* mainWindow = renderViews.GetWindow(mainViewID, false);
		if (mainWindow != nullptr)
		{
			MakeContextCurrent(mainViewID);
			if (!modernWindowsWithoutAPI) { glBackend.Shutdown(); } //no GL names were made without a context
			if (modernRendererActive) { modernBackend->Shutdown(); }
			for (Index viewID = 0; viewID < renderViews.NumberOfViews(); viewID++) { renderViews.View(viewID).DeleteImageTexture(); }
		}
		//! first close sub-views
		for (Index viewID = 1; viewID < renderViews.NumberOfViews(); viewID++)
		{
			if (renderViews.IsValidWindow(viewID))
			{
				RecordWindowGeometry(viewID); //before it is gone, see above
#ifdef EXUDYN_MODERN_RENDERER
				ModernPlatform::DetachWindow(renderViews.GetWindow(viewID));
#endif
				glfwDestroyWindow(renderViews.GetWindow(viewID)); //should be called from main thread, but also works this way!
				renderViews.SetWindow(viewID, nullptr);
			}
		}
		RecordWindowGeometry(mainViewID);
#ifdef EXUDYN_MODERN_RENDERER
		ModernPlatform::DetachWindow(renderViews.GetWindow(mainViewID));
#endif
		glfwDestroyWindow(renderViews.GetWindow(mainViewID)); //HAS TO BE CALLED FROM GLFWClient THREAD
		renderViews.SetWindow(mainViewID, nullptr);
	}
#ifdef EXUDYN_MODERN_RENDERER
	ModernPlatform::Shutdown(); //the device, after its windows
#endif
	rendererActive = false; //for new startup of renderer
	stopRenderer = false;	//if stopped by user
	modernRendererActive = false;
	modernWindowsWithoutAPI = false;
	platform.Terminate(pollEventsInIdleTasks); //a tkinter mainloop that called us processes the events itself (#2878)

	glBackend.sceneTextures.clear(); //uploaded again by the next renderer, also where no context was left to delete them in
	if (verboseRenderer) { outputBuffer.WriteVisualization("  ... renderer loop finished\n"); }
}

//! run renderer idle for certain amount of time; use this for single-threaded, interactive animations; waitSeconds==-1 waits forever
void RendererService::DoRendererIdleTasks(Real waitSeconds, bool graphicsUpdateAndRender)
{
	Real time = EXUstd::GetTimeInSeconds();
	bool continueTask = true;
	if (IsGlfwInitAndRendererActive()) //in case that renderer is not running, the following should not be processed (MacOS!)
	{
		while (rendererActive &&
			!glfwWindowShouldClose(renderViews.GetWindow(mainViewID)) && //only check for main window
			!stopRenderer &&
			!globalPyRuntimeErrorFlag &&
			continueTask)
		{
			if (!platform.multiThreaded)
			{
				DoRendererTasks(graphicsUpdateAndRender);
			}
			else
			{
				basicVisualizationSystemContainer->DoSingleIdleOperation(); //this calls the Python functions, which is ok, because DoRendererIdleTasks() called from Python!
			}

            if (waitSeconds != -1. && EXUstd::GetTimeInSeconds() > time + waitSeconds)
			{
				continueTask = false;
			}
			else
			{
				//wait small amount of time, not fully blocking CPU ==> only done, if called directly with DoRendererIdleTasks(100)
				std::this_thread::sleep_for(std::chrono::milliseconds(5));
			}
		}

		if (!(rendererActive &&
			!glfwWindowShouldClose(renderViews.GetWindow(mainViewID)) && //only check for main window
			!stopRenderer &&
			!globalPyRuntimeErrorFlag))
		{
			FinishRunLoop();
		}
	}
}

void RendererService::Render(GLFWwindow* window)
{
	Index viewID = ViewWindow::Of(window).ViewID();
	auto stateLock = LockState(viewID); //for the frame; a raytraced frame holds it for its duration
	RenderState* state = renderViews.State(viewID);

	if (PyGetRendererCallbackLock()) { return; }
	EXUstd::WaitAndLockSemaphore(renderFunctionRunning); //lock Render(...) function, no second call possible
	ApplyDisplayScaling(viewID);

	//+++++++++++++++++
	//activate openGL context
	MakeContextCurrent(viewID);
	if (!modernRendererActive) { glBackend.UpdateSceneTextures(); } //the contexts of the views share their textures; the modern renderer uploads its own

	int width, height;

	GetWindowSize(window, width, height);
	SetRenderStateScreenSize(viewID, width, height);
	SetRenderStateWindowPosition(viewID, window);
	height = height ? height : 1;

	const bool useRaytracer = GetSettingsView(viewID, *visSettings).camera.useRaytracer;
	const bool controlsInImages = visSettings->interactive.controls.showInImages; //the controls and the scopes (#4144)
	//the scene and the static overlay by the backend of the view (#4183); no second Render from the events a long
	//frame polls (the raytracer with keepWindowActive)
	RenderBackend& backend = useRaytracer ? static_cast<RenderBackend&>(raytraceBackend) : RealtimeBackend();
	if (!modernRendererActive && legacyGLInfo.empty()) //the context of the legacy renderer is current
	{
		const char* version = (const char*)glGetString(GL_VERSION);
		const char* renderer = (const char*)glGetString(GL_RENDERER);
		std::lock_guard<std::mutex> lock(diagnosisMutex);
		legacyGLInfo = STDstring(version ? version : "?") + " / " + (renderer ? renderer : "?");
	}
	DiagnosisUpdateText(viewID);
	glfwSetWindowRefreshCallback(window, NULL);
	const double drawStart = EXUstd::GetTimeInSeconds();
	backend.RenderView(viewID, width, height);
	DiagnosisCountFrame(viewID, EXUstd::GetTimeInSeconds() - drawStart);
	glfwSetWindowRefreshCallback(window, window_refresh_callback);
	if (controlsInImages && !useRaytracer) { RenderScopes(viewID, width, height); } //the raytracer draws them into its image

	//this only has to be done in GlfwClient
	if (selection.renderMessageTimeout != 0. &&
		selection.renderMessageTimeout < EXUstd::GetTimeInSeconds() &&
		selection.rendererMessage.size())
	{
		selection.rendererMessage = "";
		UpdateGraphicsDataNow(); //the texts are drawn from the graphics data: without it, the message stays until the next update (#3771)
	}

	//the frame is read from the back buffer before the swap: after it the back buffer is undefined, and the
	//front buffer reads black under a compositor or a remote desktop (#2881)
	ScopesIdle(viewID); //a new state of the simulation resets the zoom of the scopes (#3401)
	//the scopes, the buttons, sliders and the icon bar are drawn before the frame is saved if they are in the images, else after (#3400, #4143)
	const bool iconBarInImages = visSettings->general.iconBar.showInImages;
	if (controlsInImages) { DrawControls(window, viewID, width, height); }
	if (iconBarInImages) { DrawIconBar(window, viewID, width, height); }
	SaveImage(viewID); //in case of flag, save frame to image file
	if (!controlsInImages && !useRaytracer) { RenderScopes(viewID, width, height); } //the raytracer draws them into its frame
	if (!controlsInImages) { DrawControls(window, viewID, width, height); }
	if (!iconBarInImages) { DrawIconBar(window, viewID, width, height); }
	SwapBuffers(viewID);

	//++++++++++++++++++++++++++++++++++++++++++
	EXUstd::ReleaseSemaphore(renderFunctionRunning);

}

//! the frame of a view for the diagnosis, see GlfwClient.h
void RendererService::DiagnosisCountFrame(Index viewID, double drawSeconds)
{
	std::lock_guard<std::mutex> lock(diagnosisMutex);
	ViewWindow::DiagnosisFrames& frames = renderViews.View(viewID).diagnosisFrames;
	const double now = EXUstd::GetTimeInSeconds();
	if (frames.start == 0.) { frames.start = now; } //the first frame begins the count
	frames.frames++;
	frames.drawSeconds += drawSeconds;
	if (now - frames.start >= OverlayBuilder::diagnosisInterval)
	{
		frames.framesPerSecond = (float)(frames.frames / (now - frames.start));
		frames.drawTime = (float)(frames.drawSeconds / frames.frames);
		frames.start = now;
		frames.frames = 0;
		frames.drawSeconds = 0.;
		frames.countsValid = false; //the scene is counted again
	}
}

//! a build of the render loop for the diagnosis, see GlfwClient.h
void RendererService::DiagnosisCountBuild(bool built, double buildSeconds)
{
	std::lock_guard<std::mutex> lock(diagnosisMutex);
	const double now = EXUstd::GetTimeInSeconds();
	if (diagnosisBuildStart == 0.)
	{
		diagnosisBuildStart = now;
		diagnosisBuildCounter = basicVisualizationSystemContainer->GraphicsDataBuildCounter();
		diagnosisBuildsTimed = 0;
		diagnosisBuildSeconds = 0.;
		return;
	}
	if (built)
	{
		diagnosisBuildsTimed++;
		diagnosisBuildSeconds += buildSeconds;
	}
	if (now - diagnosisBuildStart >= OverlayBuilder::diagnosisInterval)
	{
		const uint64_t counter = basicVisualizationSystemContainer->GraphicsDataBuildCounter();
		diagnosisUpdatesPerSecond = (float)((double)(counter - diagnosisBuildCounter) / (now - diagnosisBuildStart));
		diagnosisBuildTime = diagnosisBuildsTimed ? (float)(diagnosisBuildSeconds / diagnosisBuildsTimed) : 0.f;
		diagnosisBuildStart = now;
		diagnosisBuildCounter = counter;
		diagnosisBuildsTimed = 0;
		diagnosisBuildSeconds = 0.;
	}
}

//! the diagnosis of a view, see GlfwClient.h
OverlayBuilder::RendererDiagnosis RendererService::Diagnosis(Index viewID)
{
	OverlayBuilder::RendererDiagnosis diagnosis;
	std::lock_guard<std::mutex> lock(diagnosisMutex);
	if (viewID < 0 || viewID >= renderViews.NumberOfViews() || !IsGlfwInitAndRendererActive() || basicVisualizationSystemContainer == nullptr)
	{
		diagnosis.drawingMode = "no render window";
		return diagnosis;
	}
	const RenderState& state = basicVisualizationSystemContainer->GetRenderState(viewID);
	if (visSettings && GetSettingsView(viewID, *visSettings).camera.useRaytracer) { diagnosis.drawingMode = "raytracer"; }
	else if (modernRendererActive) { diagnosis.drawingMode = "modern renderer, " + modernPlatformInfo; }
	else { diagnosis.drawingMode = "OpenGL 1.x renderer, " + legacyGLInfo; }
	const ViewWindow::DiagnosisFrames& frames = renderViews.View(viewID).diagnosisFrames;
	diagnosis.framesPerSecond = frames.framesPerSecond;
	diagnosis.drawTime = frames.drawTime;
	diagnosis.updatesPerSecond = diagnosisUpdatesPerSecond;
	diagnosis.buildTime = diagnosisBuildTime;
	diagnosis.width = state.currentWindowSize[0];
	diagnosis.height = state.currentWindowSize[1];
	diagnosis.displayScaling = state.displayScaling;
	return diagnosis;
}

//! the lines of the diagnosis of a view in its RenderState, see GlfwClient.h; in the render thread, the state locked
void RendererService::DiagnosisUpdateText(Index viewID)
{
	RenderState* state = renderViews.State(viewID);
	ViewWindow::DiagnosisFrames& frames = renderViews.View(viewID).diagnosisFrames;
	if (!GetSettingsView(viewID, *visSettings).window.showRendererDiagnosis)
	{
		state->rendererDiagnosis.clear();
		frames.countsValid = false; //counted anew when it is switched on
		return;
	}
	OverlayBuilder::RendererDiagnosis diagnosis = Diagnosis(viewID);
	diagnosis.shown = true;
	if (!frames.countsValid) //once per interval: the count visits every triangle of the meshes
	{
		frames.counts = OverlayBuilder::CountScenePrimitives(viewID, basicVisualizationSystemContainer, *visSettings);
		frames.countsValid = true;
	}
	diagnosis.counts = frames.counts;
	state->rendererDiagnosis = OverlayBuilder::RendererDiagnosisText(diagnosis);
}

bool RendererService::DrawImageWithoutWindow(Index viewID, bool useSoftwareDevice, STDstring& error)
{
#ifdef EXUDYN_MODERN_RENDERER
	if (rendererActive || modernBackend == nullptr || basicVisualizationSystemContainer == nullptr)
	{
		error = "the renderer runs or is not linked to a SystemContainer";
		return false;
	}
	if (!ModernPlatform::WindowsWithoutAPI())
	{
		error = STDstring("the modern renderer with ") + ModernPlatform::BackendName() + " needs the context of a window: "
			"call SC.renderer.Start() with exudyn.special.userInterface.hiddenRenderWindow = True";
		return false;
	}
	SnapshotSettings(); //the settings as Python set them now, as a pass of the render loop reads them (#4184)
	const Index samples = (Index)visSettings->openGL.multiSampling;
	if (windowlessModern && (windowlessSoftware != useSoftwareDevice || windowlessSamples != samples)) { ShutdownWindowless(); }
	if (!windowlessModern)
	{
		STDstring info;
		if (!ModernPlatform::Initialize(nullptr, useSoftwareDevice, (int)samples, info, error)) { return false; }
		glBackend.InitializeWithoutContext(); //the bitmap font of the texts
		windowlessModern = true; //before Initialize: the backend draws through RealtimeBackend
		windowlessSoftware = useSoftwareDevice;
		windowlessSamples = samples;
		modernBackend->Initialize(viewID);
		drawSamples = ModernPlatform::SampleCount();
		if (verboseRenderer) { PrintDelayed(STDstring("modern renderer without a window (") + ModernPlatform::BackendName() + "): " + info); }
	}
	const Index2& size = GetSettingsView(viewID, *visSettings).window.renderWindowSize;
	SetRenderStateScreenSize(viewID, (int)EXUstd::Maximum(size[0], (Index)1), (int)EXUstd::Maximum(size[1], (Index)1));
	SaveSceneToFile(viewID, "");
	return true;
#else
	error = "this build has no modern renderer";
	return false;
#endif
}

void RendererService::ShutdownWindowless()
{
#ifdef EXUDYN_MODERN_RENDERER
	if (!windowlessModern) { return; }
	modernBackend->Shutdown();
	ModernPlatform::Shutdown();
	windowlessModern = false;
#endif
}

void RendererService::SetRenderStateScreenSize(Index viewID, int screenWidth, int screenHeight)
{
	RenderState* state = renderViews.State(viewID);
	state->currentWindowSize[0] = screenWidth;
	state->currentWindowSize[1] = screenHeight;
}

//! WHERE THE WINDOW IS, in the render state beside its size (#2694).
//! It is asked of GLFW wherever the size is - every Render - rather than through a window-move
//! callback: the size is refreshed that way already, one glfwGetWindowPos costs nothing next to a
//! redraw, and there is then one place where the state learns about the window instead of two.
void RendererService::SetRenderStateWindowPosition(Index viewID, GLFWwindow* window)
{
	if (window == nullptr) { return; }
	int positionX = 0, positionY = 0;
	glfwGetWindowPos(window, &positionX, &positionY);
	RenderState* state = renderViews.State(viewID);
	state->currentWindowPosition[0] = positionX;
	state->currentWindowPosition[1] = positionY;
}

void RendererService::SaveImage(Index viewID)
{
	//at this time, the scene must have been rendered (called directly from render loop after Render() )
	if (basicVisualizationSystemContainer->SaveImageRequest(viewID))
	{
		//RedrawAndGetImage() keeps the frame in memory: no file name, no frame number and no message (#2887)
		if (basicVisualizationSystemContainer->SaveImageAsData(viewID))
		{
			SaveSceneToFile(viewID, "");
			basicVisualizationSystemContainer->SaveImageFinished(viewID);
			return;
		}

		//exudyn.config.outputDirectory applies to images as well (#2418)
		STDstring filename = ResolveOutputFileName(visSettings->exportImages.saveImageFileName);

		if (!visSettings->exportImages.saveImageSingleFile)
		{
			char num[100];
			sprintf(num, "%05d", (int)visSettings->exportImages.saveImageFileCounter);

			filename += num;
			ChangeSettings([](VisualizationSettings& s) { s.exportImages.saveImageFileCounter++; }); //the settings keep the current value for consecutive simulations
		}

#ifdef GlfwRendererUsePNG
		bool pngAvailable = true;
#else
		bool pngAvailable = false;
#endif
		if (visSettings->exportImages.saveImageFormat == "PNG" && pngAvailable)
		{
			filename += ".png"; //image format ending
		}
		else if (visSettings->exportImages.saveImageFormat == "TGA" || !pngAvailable)
		{
			filename += ".tga"; //image format ending
		}
		else
		{
			PrintDelayed("SaveImage ERROR: exportImages.saveImageFormat='" + visSettings->exportImages.saveImageFormat
				+ "' is not a format; use 'PNG' or 'TGA'; no file written");
			//SaveSceneToFile will do nothing
		}

		//the first frame of a recording says where the frames go, as an absolute path: a relative file name is
		//relative to the current directory of Python, which need not be the directory of the script (#2881)
		if (visSettings->exportImages.saveImageSingleFile || visSettings->exportImages.saveImageFileCounter == 1)
		{
			PrintDelayed("SaveImage: writing <" + AbsoluteFileName(filename) + ">", true, true);
		}

		SaveSceneToFile(viewID, filename);

		basicVisualizationSystemContainer->SaveImageFinished(viewID);
	}
}

void RendererService::ReportImageWriteFailure(const STDstring& filename)
{
	//in the console and in the render window, which a user recording frames is looking at (#2881)
	STDstring message = "SaveImage: failed to write image file <" + AbsoluteFileName(filename) + ">";
	PrintDelayed(message, true, true);
	ShowMessage(message, 5.);
}

void RendererService::JoinImageWriter()
{
	if (imageWriter.joinable()) { imageWriter.join(); }
	if (!imageWriterFailure.empty())
	{
		ReportImageWriteFailure(imageWriterFailure); //said, not silent (#2877, #2881)
		imageWriterFailure.clear();
	}
}

void RendererService::SaveSceneToFile(Index viewID, const STDstring& filename)
{
	RenderState* state = renderViews.State(viewID);

	if (!windowlessModern) { MakeContextCurrent(renderViews.IsValidWindow(viewID) ? viewID : mainViewID); } //a view without a window: the context of the main window

#ifdef GlfwRendererUsePNG
	const bool pngAvailable = true;
#else
	const bool pngAvailable = false;
#endif
	const bool asData = basicVisualizationSystemContainer->SaveImageAsData(viewID);
	const bool png = !asData && visSettings->exportImages.saveImageFormat == "PNG" && pngAvailable;
	const bool tga = !asData && !png && (visSettings->exportImages.saveImageFormat == "TGA" || !pngAvailable);
	if (!asData && !png && !tga) { return; } //no format: said by SaveImage

	Index windowWidth = state->currentWindowSize[0]; //this is the size at which the renderer created buffer last time ...
	Index windowHeight = state->currentWindowSize[1];
	const Index nrChannels = 3;

	//the pixels, RGB with the rows from the bottom: the modern renderer draws them into an offscreen target of
	//exportImages.imageSize (the size of the window if 0) with the overlays of the images, a raytraced view as its
	//image fills the window (the window may have no GL context to read); else the window is read
	ResizableArray<uint8_t> pixelBuffer;
	bool offscreen = false;
	if (modernRendererActive || windowlessModern)
	{
		const bool raytraced = GetSettingsView(viewID, *visSettings).camera.useRaytracer;
		const Index2& size = visSettings->exportImages.imageSize;
		const Index width = size[0] > 0 && !raytraced ? size[0] : windowWidth;
		const Index height = size[1] > 0 && !raytraced ? size[1] : windowHeight;
		if (RealtimeBackend().BeginImage(viewID, (int)width, (int)height, raytraced))
		{
			GLFWwindow* window = renderViews.GetWindow(viewID, false); //nullptr for a view without a window: no controls, no icon bar
			windowWidth = width;
			windowHeight = height;
			if (visSettings->interactive.controls.showInImages)
			{
				if (!raytraced) { RenderScopes(viewID, (int)width, (int)height); } //the raytracer draws them into its image
				if (window) { DrawControls(window, viewID, (int)width, (int)height); }
			}
			if (window && visSettings->general.iconBar.showInImages) { DrawIconBar(window, viewID, (int)width, (int)height); }
			offscreen = RealtimeBackend().EndImage(pixelBuffer);
		}
	}
	const Index stride = nrChannels * windowWidth;
	if (!offscreen)
	{
		pixelBuffer.SetNumberOfItems(windowHeight * stride);
		glPixelStorei(GL_PACK_ALIGNMENT, 1);
		glReadBuffer(GL_BACK);
		glReadPixels(0, 0, (GLsizei)windowWidth, (GLsizei)windowHeight, GL_RGB, GL_UNSIGNED_BYTE, pixelBuffer.GetDataPointer());
	}

	//the width and height of a file aligned, which helps the video converters (the data of RedrawAndGetImage not)
	Index widthAlignment = visSettings->exportImages.widthAlignment; //1, 2, 4 or 8
	Index heightAlignment = visSettings->exportImages.heightAlignment;
	if (asData) { widthAlignment = 1; heightAlignment = 1; }
	if (tga) { widthAlignment = 4; heightAlignment = 1; }
	if (widthAlignment != 1 && widthAlignment != 2 && widthAlignment != 4 && widthAlignment != 8)
	{
		widthAlignment = 4;
		PrintDelayed("SaveImage ERROR: exportImages.widthAlignment illegal: must be 1, 2, 4 or 8; defaulting to 4");
	}
	if (heightAlignment != 1 && heightAlignment != 2 && heightAlignment != 4 && heightAlignment != 8)
	{
		heightAlignment = 2;
		PrintDelayed("SaveImage ERROR: exportImages.heightAlignment illegal: must be 1, 2, 4 or 8; defaulting to 2");
	}
	const Index width = widthAlignment * (windowWidth / widthAlignment);
	const Index height = heightAlignment * (windowHeight / heightAlignment);
	const Index outStride = nrChannels * width;

	if (tga) //BGR with the rows from the bottom, written at once
	{
		std::vector<char> bgr((size_t)height * outStride);
		for (Index i = 0; i < height; i++)
		{
			for (Index j = 0; j < width; j++)
			{
				const uint8_t* source = &pixelBuffer[i * stride + j * nrChannels];
				char* target = &bgr[(size_t)i * outStride + j * nrChannels];
				target[0] = (char)source[2]; target[1] = (char)source[1]; target[2] = (char)source[0];
			}
		}
		std::ofstream imageFile;
		if (CheckPathAndCreateDirectories(filename))
		{
			imageFile.open(filename, std::ofstream::out | std::ofstream::binary);
		}
		if (!imageFile.is_open()) //failed to open file ...  e.g. invalid file name
		{
			ReportImageWriteFailure(filename); //not thread/Python safe: PyWarning(...)
		}
		else
		{
			short header[] = { 0, 2, 0, 0, 0, 0, (short)width, (short)height, 24 }; //file header for .tga (targa) images
			imageFile.write((const char*)(&header), sizeof(header));
			imageFile.write(bgr.data(), (std::streamsize)bgr.size());
			imageFile.close();
		}
		return;
	}

	//the rows from the top, into the image data of the container: returned by RedrawAndGetImage, or written as PNG
	ResizableArray<uint8_t>* pixelBufferFlip = basicVisualizationSystemContainer->ImageData(viewID);
	pixelBufferFlip->SetNumberOfItems(height * outStride);
	SlimVectorBase<Index, 2>* imageSize = basicVisualizationSystemContainer->GetImageDataSize(viewID);
	(*imageSize)[0] = width;
	(*imageSize)[1] = height;
	for (Index i = 0; i < height; i++)
	{
		memcpy(&(*pixelBufferFlip)[(height - i - 1) * outStride], &pixelBuffer[i * stride], (size_t)outStride);
	}
	if (asData) { return; }

#ifdef GlfwRendererUsePNG
	//the PNG is encoded and written in a worker thread, one at a time: the frame before must be on disk first
	JoinImageWriter();
	if (!CheckPathAndCreateDirectories(filename))
	{
		ReportImageWriteFailure(filename);
	}
	else
	{
		std::vector<uint8_t> pixels(pixelBufferFlip->begin(), pixelBufferFlip->end());
		imageWriter = std::thread([this, filename, width, height, outStride, pixels = std::move(pixels)]() {
			if (!stbi_write_png(filename.c_str(), (int)width, (int)height, 3, pixels.data(), (int)outStride)) { imageWriterFailure = filename; }
			});
	}
	pixelBufferFlip->Flush(); //not stored to preserve earlier functionality
#endif
}

#endif //USE_GLFW_GRAPHICS




