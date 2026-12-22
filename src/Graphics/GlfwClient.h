/** ***********************************************************************************************
* @class        GlfwClient
* @brief        Hub to glfw class for 3D visualization using OpenGL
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
#ifndef GLFWCLIENT__H
#define GLFWCLIENT__H

#include "Graphics/GlfwClientBase.h" //part which does not require GLFW and OpenGL

#include "Main/rendererPythonInterface.h"
#include "Graphics/RendererControls.h"
#include "Graphics/ScopePlot.h" //the scopes of a frame
#include "Graphics/OverlayGraphics.h" //the pixel overlays of a frame
#include "Graphics/OverlayBuilder.h" //the static overlay and the traces
#include "Graphics/RenderBackend.h" //the interface of the legacy renderer and the raytracer

#ifdef USE_GLFW_GRAPHICS

#define GLFW_INCLUDE_GLEXT
//#define GL_GLEXT_PROTOTYPES OpenGL3.2
#include <GLFW/glfw3.h>
#include <unordered_map>
#include <functional> //the actions of the key table
#include <mutex> //the settings snapshot and the RenderState locks (#4184)
#include <memory>

//glfwGetWindowContentScale: on Linux only from GLFW 3.3.6 on - with older versions (Ubuntu 18.04 and 20.04) it crashed (#2277, #2893)
#if !defined(__EXUDYN__LINUX__) || (GLFW_VERSION_MAJOR*10000 + GLFW_VERSION_MINOR*100 + GLFW_VERSION_REVISION >= 30306)
#define GLFW_CONTENT_SCALE_AVAILABLE 1
#else
#define GLFW_CONTENT_SCALE_AVAILABLE 0
#endif

//DELETE: #define USE_TEXTURED_BITMAP_FONTS //!< textured based fonts with glLists are standard with no alternative
#define NUMBER_OF_TEXTUREFONT_LISTS 2 //1 is standard; 2 are created to switch between transparent and font with background

//the error handler of Xlib is one for the whole process; GLFW 3.3 sets it to the default handler after its own
//calls (XSetErrorHandler(NULL)), which removed the handler of tkinter: an X error that Tk expects and ignores -
//BadWindow of XQueryTree when a dialog closes - then ended the process (#3772). GLFW 3.3 does so also in the
//render loop, in glfwGetWindowAttrib (GLFW_HOVERED) and in its event processing (#3778). The handler before a GLFW
//call is restored after it; declared here, as X11/Xlib.h defines None, Bool, Status, ... as macros
#if defined(__EXUDYN__LINUX__) && !defined(__EXUDYN__APPLE__)
extern "C" { typedef int (*ExuXErrorHandler)(void*, void*); ExuXErrorHandler XSetErrorHandler(ExuXErrorHandler handler); }
struct KeepXErrorHandler
{
	ExuXErrorHandler previous;
	//! the default handler of Xlib, which XSetErrorHandler(NULL) installs
	static ExuXErrorHandler DefaultHandler()
	{
		static ExuXErrorHandler defaultHandler = []() { ExuXErrorHandler current = XSetErrorHandler(nullptr); return XSetErrorHandler(current); }();
		return defaultHandler;
	}
	KeepXErrorHandler() { DefaultHandler(); previous = XSetErrorHandler(nullptr); XSetErrorHandler(previous); }
	//! a handler installed meanwhile, as the one of Tk at its first window, is kept; only the default handler that GLFW set is replaced
	~KeepXErrorHandler()
	{
		ExuXErrorHandler now = XSetErrorHandler(previous);
		if (now != DefaultHandler() && now != previous) { XSetErrorHandler(now); }
	}
};
#else
struct KeepXErrorHandler {};
#endif

#include "Graphics/GlfwClientBitmapText.h"

class Raytracer;
class RendererService;

//! the render thread: a script that ends without SC.renderer.Stop() leaves it joinable, and the destructor of a joinable
//! std::thread at the exit of the process calls std::terminate, which ends the process with an abort instead of the exit
//! code of Python (#4094); it is detached instead and ends with the process
struct RendererThread : public std::thread
{
	using std::thread::thread;
	//! the move assignment written out: a using-declaration of std::thread::operator= fails with the libc++ of Apple clang,
	//! which declares the copy assignment private
	RendererThread& operator=(std::thread&& other) noexcept { std::thread::operator=(std::move(other)); return *this; }
	RendererThread() = default;
	~RendererThread() { if (joinable()) { detach(); } }
};

//! GLFW itself: its initialization and termination, the event pump with the X error handler kept (#3778), the render
//! thread, and the rules of macOS: single-threaded, the activation policy of the process (#2906 and the Dock icon)
class GlfwPlatform
{
public:
	bool multiThreaded = false;		//!< the render loop runs in its own thread; from general.useMultiThreadedRendering, always false on macOS
	Index error = 0;				//!< 0 no error, 1 glfwInit() failed, 2 glfwCreateWindow() failed, 3 other error
	RendererThread thread;			//!< the thread of the render loop, if multiThreaded

	//! macOS renders single-threaded whatever the settings say
	void SetMultiThreaded(bool flag);
	//! the error callback, glfwInit() and the activation policy; false if glfwInit() failed
	bool Init();
	//! glfwTerminate(); on macOS the events are processed first, as Cocoa removes the destroyed windows from the screen
	//! only then (#2906), and the activation goes back to the previous app, unless other
	//! windows are open, e.g. of matplotlib; waitForHandOff: process the events until it did
	void Terminate(bool waitForHandOff = true);
	//! glfwPollEvents() with the X error handler kept
	void PollEvents();
	//! glfwWaitEventsTimeout() with the X error handler kept
	void WaitEventsTimeout(double seconds);
	//! glfwPostEmptyEvent(): WaitEventsTimeout() of the render thread returns at once; callable from any thread
	void PostEmptyEvent();

	//! true while the thread of the call before still runs
	bool ThreadJoinable() const { return thread.joinable(); }
	void JoinThread() { if (thread.joinable()) { thread.join(); } }
	template<typename Func>
	void StartThread(Func&& func) { thread = std::thread(std::forward<Func>(func)); }

private:
	static void error_callback(int error, const char* description)
	{
		std::cout << description << "\n";
	}
};

//! the state of the icon bar of a view (#3026)
struct IconBarState
{
	float visible = 0.f;			//!< 0: folded out, 1: in
	double lastTime = 0.;			//!< time of the last frame, for the animation
	bool pressed = false;			//!< a mouse button was pressed on the bar: its release is the bar's as well
	double lastShownTime = 0.;		//!< the last time the mouse was at the bar: it stays general.iconBar.timeout longer
	double startShownUntil = -1.;	//!< the bar is shown until this time after the window opened; -1: not yet drawn (#3396)
	Index regionStep = 0;			//!< zoom to a region: 0 off, 1 waiting for the first corner, 2 for the second, 3 SHIFT+drag
	double regionX = 0., regionY = 0.;	//!< the first corner, in pixels of the frame buffer
	std::vector<Index> textureIDs;	//!< the numbers of the images of the icons in the TextureStore
	Index openGroup = -1;			//!< the icon whose second layer is open; -1: none (#3592)
	Index hoverIcon = -1;			//!< the icon of the bar under the mouse, since hoverStart
	double hoverStart = 0.;			//!< the time the mouse came onto hoverIcon: a second layer opens iconBarOpenDelay later
	double groupLastInside = 0.;	//!< the last time the mouse was on the open group: it stays iconBarCloseDelay longer
};

//! the zoom and drag of the scopes of a view while the simulation is idle (#3401), see GlfwClientExtended.cpp
struct ScopeMouseState
{
	Index dragScope = -1;			//!< the scope whose lines are dragged, -1 for none
	std::array<Real, 4> dragRange = { 0., 1., 0., 1. };	//!< its ranges when the drag began
	std::array<float, 4> dragBox = {};	//!< its plot area when the drag began
	Index lastClickScope = -1;		//!< the scope of the last click, for a double click
	double lastClickTime = -1.;
	double lastClickX = 0.;
	double lastClickY = 0.;
	uint64_t lastCounter = 0;		//!< the update counter of the states at the last check
	double lastCounterChange = 0.;	//!< the time it changed
};

//! the window of one view: its GLFWwindow, the link to its RenderState in the VisualizationSystemContainer, and the
//! state that belongs to the view alone; the user pointer of the GLFWwindow points at it, so that a callback finds
//! its view without a search
class ViewWindow
{
private:
	GLFWwindow* window;			//!< the window pointer after creation; otherwise nullptr
	RenderState* renderState;   //!< the link to the renderState in VSC; otherwise nullptr
	bool windowShouldBeCreated;	//!< true, if window should be opened at next possible event
	Index viewID;				//!< the view this window shows, set once by the list
	RendererService* service;	//!< the renderer the view belongs to, set once by the list

public:
	float contentScaling = 0.f;	//!< the display scaling the system reports; 0 until the window reports it (#2893)
	IconBarState iconBarState;
	ScopeMouseState scopeMouseState;
	ViewInput input;			//!< the mouse and joystick state of the view: its drag and what it started from
	GLuint imageTexture = 0;	//!< the texture that shows the frame of the raytracer, made at the first PresentImage (#4183)
	Index imageTextureWidth = 0;
	Index imageTextureHeight = 0;
	//! the frames of the view for the renderer diagnosis (CTRL+F2), counted over at least OverlayBuilder::diagnosisInterval
	struct DiagnosisFrames
	{
		double start = 0.;				//!< the time the count began
		Index frames = 0;				//!< the frames since
		double drawSeconds = 0.;		//!< the time their scenes took to draw
		float framesPerSecond = 0.f;	//!< of the last interval
		float drawTime = 0.f;			//!< the mean draw time of a frame of the last interval
		bool countsValid = false;		//!< counts are those of the last interval
		OverlayBuilder::ScenePrimitiveCounts counts;	//!< the scene, counted once per interval while the diagnosis is shown
	};
	DiagnosisFrames diagnosisFrames;

	ViewWindow() : window(nullptr), renderState(nullptr), windowShouldBeCreated(false), viewID(0), service(nullptr) {}
	//! the window, the state link and the flag; the view number, the renderer and the per-view states stay
	void Reset() { window = nullptr; renderState = nullptr; windowShouldBeCreated = false; }
	void SetViewAndService(Index viewIDInit, RendererService* serviceInit) { viewID = viewIDInit; service = serviceInit; }
	Index ViewID() const { return viewID; }
	RendererService& Service() const { return *service; }
	//! the view of a window, from the user pointer the window got at its creation; for the GLFW callbacks
	static ViewWindow& Of(GLFWwindow* window)
	{
		ViewWindow* view = (ViewWindow*)glfwGetWindowUserPointer(window);
		//at this point, we cannot do more! Python (PyError) would crash at this point:
		CHECKandTHROW(view != nullptr, "ViewWindow::Of: received unknown window");
		return *view;
	}

	//! check if window is active; note: in this case, state is also active!
	bool IsValidWindow() const { return window != nullptr; }
	//! checkif state is active; window might not be active
	bool IsValidState() const { return renderState != nullptr; }
	//! checkif state is active; window might not be active
	bool GetWindowShouldBeCreated() const { return windowShouldBeCreated; }
	void SetWindowShouldBeCreated(bool flag) { windowShouldBeCreated = flag; }

	const GLFWwindow* GetWindow(bool raiseError = true) const
	{
		if (raiseError && window == nullptr) { CHECKandTHROWstring("ViewWindow::GetWindow const: not yet set; initialize renderer first (renderer.Start())", ExudynModelError); }
		return window;
	}
	GLFWwindow* GetWindow(bool raiseError = true)
	{
		if (raiseError && window == nullptr) { CHECKandTHROWstring("ViewWindow::GetWindow: not yet set; initialize renderer first (renderer.Start())", ExudynModelError); }
		return window;
	}
	//! the window after its creation, with its user pointer set to this view; nullptr when it is destroyed
	void SetWindow(GLFWwindow* windowInit)
	{
		window = windowInit;
		if (window != nullptr) { glfwSetWindowUserPointer(window, this); }
	}

	const RenderState* GetRenderState(bool raiseError = true) const
	{
		if (raiseError && renderState == nullptr) { CHECKandTHROWstring("ViewWindow::RenderState const: not yet set; initialize renderer first (renderer.Start())", ExudynModelError); }
		return renderState;
	}
	RenderState* GetRenderState(bool raiseError = true)
	{
		if (raiseError && renderState == nullptr) { CHECKandTHROWstring("ViewWindow::RenderState: not yet set; initialize renderer first (renderer.Start())", ExudynModelError); }
		return renderState;
	}
	void SetRenderState(RenderState* renderStateInit)
	{
		renderState = renderStateInit;
	}
	//! show an RGBA image of imageWidth x imageHeight pixels, its bottom row first, filling the window: the frame of the
	//! raytracer; the texture of the view is made at the first call and when the size changes, else refilled (#4183)
	void PresentImage(const ResizableArray<unsigned char>& pixelsRGBA, Index imageWidth, Index imageHeight, Index windowWidth, Index windowHeight);
	//! delete the texture of PresentImage; the context must be current
	void DeleteImageTexture();
};

//! the views of the renderer, by viewID
class ViewWindowList
{
private:
	std::array<ViewWindow, MAX_VIEWS_GLFW> viewArray; //!< link to GLFWwindow, RenderState and more
public:
	ViewWindowList()
	{
		for (ViewWindow& view : viewArray) { view.Reset(); }
	}
	//! the views learn their number and their renderer once
	void SetService(RendererService* service)
	{
		for (Index i = 0; i < (Index)viewArray.size(); i++) { viewArray[i].SetViewAndService(i, service); }
	}

	Index NumberOfViews() const { return (Index)viewArray.size(); }

	void Reset() { for (ViewWindow& view : viewArray) { view.Reset(); } }

	const ViewWindow& View(Index viewID) const { return viewArray[viewID]; }
	ViewWindow& View(Index viewID) { return viewArray[viewID]; }

	//! check if window is active; note: in this case, state is also active!
	bool IsValidWindow(Index viewID) const { return viewArray[viewID].IsValidWindow(); }
	//! check for any valid window (e.g. to be closed)
	bool HasValidWindows() const
	{
		for (const ViewWindow& view : viewArray) { if (view.IsValidWindow()) { return true; }; }
		return false;
	}

	//! checkif state is active; window might not be active
	bool IsValidState(Index viewID) const { return viewArray[viewID].IsValidState(); }

	//! check if view is enabled by user => additional operations to be done for view (max scene size, etc.)
	bool IsEnabledView(Index viewID) const
	{
		return viewArray[viewID].IsValidState() && viewArray[viewID].GetRenderState()->viewEnabled;
	}

	//! check if view is enabled by user => additional operations to be done for view (max scene size, etc.)
	void SetEnabledView(Index viewID, bool enable)
	{
		CHECKandTHROW(viewArray[viewID].IsValidState(), "ViewWindowList::SetEnabledView: renderstate invalid!");
		viewArray[viewID].GetRenderState()->viewEnabled = enable;
	}

	//! check if view is currenly opened and enabled by user
	//! => additional operations to be done for view (max scene size, etc.)
	//! may be different from IsValidWindow in future?
	bool IsWindowOpen(Index viewID) const
	{
		return viewArray[viewID].IsValidWindow(); //this is synchronized with RenderState viewEnabled & windowOpen
	}

	bool GetWindowShouldBeCreated(Index viewID) const
	{
		bool flag = viewArray[viewID].GetWindowShouldBeCreated();
		CHECKandTHROW(!(flag && IsWindowOpen(viewID)), "ViewWindowList::GetWindowShouldBeCreated: inconsistent flags");
		CHECKandTHROW(viewID != 0, "ViewWindowList::GetWindowShouldBeCreated: not possible for main view 0", ExudynValueError);
		return flag;
	}

	void SetWindowShouldBeCreated(Index viewID, bool flag)
	{
		CHECKandTHROW(viewID != 0, "ViewWindowList::SetWindowShouldBeCreated: not possible for main view 0", ExudynValueError);
		viewArray[viewID].SetWindowShouldBeCreated(flag);
	}

	const RenderState* State(Index viewID, bool raiseError = true) const
	{
		CHECKandTHROW(viewID < MAX_VIEWS_GLFW, "GetRenderState const: illegal viewID");
		return viewArray[viewID].GetRenderState(raiseError);
	}

	RenderState* State(Index viewID, bool raiseError = true)
	{
		CHECKandTHROW(viewID < MAX_VIEWS_GLFW, "GetRenderState: illegal viewID");
		return viewArray[viewID].GetRenderState(raiseError);
	}

	void SetRenderState(Index viewID, RenderState* renderState)
	{
		CHECKandTHROW(viewID < MAX_VIEWS_GLFW, "SetRenderState: illegal viewID");
		viewArray[viewID].SetRenderState(renderState);
	}

	const GLFWwindow* GetWindow(Index viewID, bool raiseError = true) const
	{
		return viewArray[viewID].GetWindow(raiseError);
	}
	GLFWwindow* GetWindow(Index viewID, bool raiseError = true)
	{
		return viewArray[viewID].GetWindow(raiseError);
	}
	//! set window
	void SetWindow(Index viewID, GLFWwindow* window)
	{
		viewArray[viewID].SetWindow(window);
	}
	bool WindowHasFocus(Index viewID) //has to be checked for joystick!!!
	{
		if (IsValidWindow(viewID))
		{
			return glfwGetWindowAttrib(GetWindow(viewID), GLFW_FOCUSED);
		}
		return false;
	}

};

//! where a binding acts: Regular unless interactive.ignoreKeys, View also only unless window.lockModelView
enum class KeyScope { Regular, View };

//! the view and the event a key action acts on
struct KeyEvent
{
	Index viewID = 0;
	GLFWwindow* window = nullptr;
	RenderState* state = nullptr;
	const VSettingsView* settingsView = nullptr;	//!< of the snapshot; an action writes through ChangeViewSettings
	int key = 0;
	int action = 0;						//!< GLFW_PRESS or GLFW_REPEAT
	int mods = 0;
	KeyScope scope = KeyScope::View;	//!< the widest scope that may act: Regular while the model view is locked
	bool viewChanged = false;			//!< set when a binding of the View scope acted: the last mouse point of the status line is invalid then
};

//! one binding of the key table: the key, the modifiers it needs and those it ignores (CONTROL where it makes the step
//! small), whether it acts again while the key is held, its scope and its action
struct KeyBinding
{
	int key;
	int modsRequired;
	int modsIgnored;
	bool repeat;
	KeyScope scope;
	std::function<void(RendererService&, KeyEvent&)> action;

	bool Matches(int keyIn, int actionIn, int modsIn) const
	{
		return key == keyIn && (actionIn == GLFW_PRESS || (repeat && actionIn == GLFW_REPEAT)) &&
			(modsIn & ~modsIgnored) == modsRequired;
	}
};

//! the key table of the render window (GlfwClientInput.cpp), read by OnKey and by tools/generators/keyBindingsEmitter.py,
//! which compares it with the documented bindings of python/exudyn/misc/keyBindings.py
class InputController
{
private:
	std::vector<KeyBinding> bindings;
public:
	InputController();
	const std::vector<KeyBinding>& Bindings() const { return bindings; }
	//! every binding that matches the event and fits its scope acts; true if one did
	bool Dispatch(RendererService& renderer, KeyEvent& event) const;
};

//! the renderer: the views and their windows, the render loop, the links to the settings and the graphics data of the
//! attached SystemContainer, and the OpenGL drawing; one instance, rendererService, which GlfwPlatform serves
//! the legacy OpenGL renderer (#4183): the fixed-function drawing of the graphics data and the static overlay, the
//! fonts, the display lists, the textures of the TextureStore in OpenGL and the selection by the mouse through the
//! selection buffer; one for all views, which share their context. It reads the views, the settings, the container
//! and the selection of the service it belongs to, by reference under their names
class LegacyGLBackend : public RenderBackend
{
public:
	RendererService& service;
	ViewWindowList& renderViews;
	const VisualizationSettings*& visSettings;
	VisualizationSystemContainerBase*& basicVisualizationSystemContainer;
	ResizableArray<GraphicsData*>*& graphicsDataList;
	SelectionState& selection;

	LegacyGLBackend(RendererService& serviceInit);
	//! the bitmap font in the size of the view and the display lists of the spheres
	void Initialize(Index viewID) override;
	//! what the modern renderer takes from this backend without a GL context (the Direct3D 11 backend): the bitmap
	//! font and the icons of the icon bar in the TextureStore; also the first part of Initialize
	void InitializeWithoutContext();
	//! the image of the raytracer as a textured quad of the legacy drawing (ViewWindow::PresentImage)
	void PresentImage(Index viewID, const ResizableArray<unsigned char>& pixelsRGBA, Index imageWidth, Index imageHeight, int windowWidth, int windowHeight) override;
	//! the scene (Render3Dobjects) and the static overlay (RenderStaticOverlay)
	void RenderView(Index viewID, int width, int height) override;
	//! the static overlay (OverlayBuilder::GetGraphicsDataStatic) - the texts, the lines and the triangles of the
	//! coordinate system, the color bar - in the orthographic frame, in front of the scene by offsetZ; also called by the
	//! modern renderer after its pass, until it draws texts itself
	void RenderStaticOverlay(Index viewID, int width, int height);
	//! the fonts, the display lists and the textures
	void Shutdown() override;

	BitmapFont bitmapFont;				//!< bitmap font for regular texts and for textured fonts, initialized upon start of renderer

	//+++ for textures with glLists +++:
    bool depthMask = true;                      //!< used for font drawing; current state of depth mask; as OpenGL starts (#3543)

	GLuint textureNumberRGBbitmap[256*NUMBER_OF_TEXTUREFONT_LISTS];	//!< store texture numbers for every character of bitmap font
	//! a texture of the TextureStore in OpenGL (#3032)
	struct SceneTexture
	{
		GLuint name = 0;			//!< OpenGL name; 0: none
		uint64_t version = 0;		//!< the version of the TextureStore entry uploaded
		bool replace = false;		//!< TextureFlags::Replace
		bool mask = false;			//!< TextureInterpretation::RGBAMask
	};
	std::vector<SceneTexture> sceneTextures;	//!< by the number of the TextureStore

    GLuint bitmapFontListBase = 0;			//!< starting index for GLlists for font bitmap textured quads
	ResizableArray<GLubyte> charBuffer;	//!< buffer for converstion of UTF8 into internal unicode-like format

	GLuint spheresListBase = 0;				//!< starting index for GLlists for spheres
	static constexpr Index maxSpheresLists = 8; //!< max. number of GLlists for spheres (with resolution 2,4,8,16, etc.
	GraphicsData graphicsDataStatic;		//!< the overlay of the view being drawn (info, Exudyn, etc.)
	//scratch arrays of the frame being drawn, kept to save their allocation:
	ResizableArray<GLLine> traceLines;				//!< the sensor traces (#2877)
	ResizableArray<GLTriangle> sphereShadowTriangles;	//!< the GLSpheres cast shadows too (#2879)
	//! the display lists of a mesh drawn as instances (#4179): faces with colors and normals, edges with edge flags
	struct MeshDisplayLists
	{
		GLuint faces;
		GLuint edges;
		std::weak_ptr<const GraphicsMesh> mesh;	//!< expired: the mesh died, the lists are deleted at the next frame
	};
	std::unordered_map<Index, MeshDisplayLists> meshDisplayLists;	//!< by meshID; the lists belong to the context the views share

	//! Render 3D scence function called from Render(), containing 3D model without additional text, etc.; projection is supplied
	void Render3Dobjects(Index viewID, int screenWidth, int screenHeight, float screenRatio, float zoom);

	//! draw sphere or simple representation for sphere
	void DrawSphere(const GLSphere& item, bool highlight, Index highlightID, const Float4& otherColor2, const Float4& highlightColor2, bool showFaces);

	//! zoom in to mouse position, used to render that area lateron (replacement for gluPickMatrix(...)
	void SetViewOnMouseCursor(GLdouble x, GLdouble y, GLdouble deltax, GLdouble deltay, GLint viewport[4]);
	
	//! function to evaluate selection of items
	void MouseSelectOpenGL(Index viewID, Index mouseX, Index mouseY, Index& itemID, float& zDepth, std::array<double, 3>& position, bool& hasPosition);
	void SelectItem(Index viewID, Index mouseX, Index mouseY, Index& itemID, float& zDepth, std::array<double, 3>& position, bool& hasPosition) override
	{
		MouseSelectOpenGL(viewID, mouseX, mouseY, itemID, zDepth, position, hasPosition);
	}

	//! set background for scene (gradient background)
	void AddGradientBackground(float zoom, float ratio);
	
	//! load GL_PROJECTION and set according to zoom, perspective, etc.; one function for render and mouse select
	void SetProjection(Index viewID, int width, int height, float ratio, float zoom);

	//! set model view rotation and translation, unified for Render and mouse select
	void SetModelRotationTranslation(Index viewID);
	
    //! Render particulary the graphics data of multibody system; selectionMode==true adds names
    void RenderGraphicsData(Index viewID, bool selectionMode = false);

       //! render sensor traces if activated and available
    void RenderSensorTraces(Index viewID);

    //! Render particulary the text of multibody system; selectionMode==true adds names
    void RenderGraphicsDataText(Index viewID, GraphicsData* data, Index lastItemID, bool highlight, Index highlightID, Float4 highlightColor2, Float4 otherColor2, bool selectionMode=false);

	//! Render triangles with stencil shadow method (slow, but accurate and should be sufficient for some animations)
	void DrawTrianglesWithShadow(Index viewID, GraphicsData* data, const ResizableArray<GLTriangle>& instanceTriangles);
	
    //! Set all light functions for openGL
    void SetGLLights(Index viewID);

    //! Set depth mask and track its state; used to track current state for font drawing
    void SetGLdepthMask(bool flag) { depthMask = flag; glDepthMask(flag); };

    //! get internally stored state of depth mask
    bool GetGLdepthMask() { return depthMask; };

	//! check whether a point is clipped (not visible due to clipping plane
	//! function assumes that valid index is already checked before!
	bool IsClipped(Index viewID, const Float3& p)
	{
		return (p * GetSettingsView(viewID, *visSettings).camera.clippingPlaneNormal) > GetSettingsView(viewID, *visSettings).camera.clippingPlaneDistance;
	}

	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//FONTS
	//! initialize bitmap for bitmap font (loaded from characterBitmap.h
	void InitFontBitmap(guint fontSize);// , guint fontSizeSmall, guint fontSizeLarge, guint fontSizeHuge);

	//! initialize some GLlists, e.g., for spheres
	void InitGLlists();
	//! delete the GLlists of InitGLlists and the display lists of the meshes; the context of the views must be current
	void DeleteGLlists();
	//! the display lists of the mesh of an instance, compiled at the first use (#4179); a context must be current
	const MeshDisplayLists& MeshListsOf(const GLInstance& instance);
	//! delete the display lists of the meshes that died; a context must be current
	void PurgeMeshDisplayLists();
	//! draw the instances of data from their display lists: the faces, or with edges the edges in GL_LINE polygon mode
	void DrawInstances(const GraphicsData* data, bool edges);
	//! true if a light casts a shadow, which needs the triangles of the instances
	bool AnyLightHasShadow();

	//! draw a 0-terminated text string with fontSize, including monitor scaling factor; (for line-characters: size=1: height=1; width=0.5 for one character; distance = 0.25)
	//! switches to strings drawn by textures (default) or lines
	//! offset is given relative to character width, height and scene max size; offset is not rotated
	void DrawString(Index viewID, const char* text, float fontSizeScaled, const Float3& p, const Float3& offset, Float4 color, bool transparent = true);

	//! draw string with scalable bitmap fonts, using textures
	void DrawStringWithTextures(const char* text, float fontSizeScaled, const Float3& p, const Float4& color,
		BitmapFont& font, ResizableArray<GLubyte>& charBuffer, GLuint listBase, bool transparent = true);

	//! create glTexImage2D objects for font characters, stored in textureNumberRGBbitmap
	void CreateFontTextures();

	//! create glLists for texture with textureNumber
	void CreateTexturedQuadsLists(GLuint& listBase, GLuint* textureNumber,
		guint nCharacters, guint wCharacter8, guint wCharacter, guint hCharacter, bool itemTags = false);

	//draw string with GLlists, previously created by CreateTexturedQuadsLists
	void DrawStringWithGLlistTextures(const Float3& p, float fontSizeScaled, GLuint listBase, GLubyte *string, guint stringLen, GLuint listOffset);

	//! delete the textures and GLlists of the fonts; the context of the views must be current
	void DeleteFonts();
	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

	//! transform vertex 'in' with modelViewMatrix to only Z-coordinate
	static float TransformVertexZ(const Float3& in, const Matrix4DF& modelViewMatrix)
	{
		//state->modelRotation.GetDataPointer()
		const float* modelview = modelViewMatrix.GetDataPointer();
		return modelview[2] * in[0] + modelview[6] * in[1] + modelview[10] * in[2] + modelview[14];
	}


	template<class TTriangle>
	static void ComputeSortedTriangleDepthIndices(const ResizableArray<TTriangle>& triangles, ResizableArray<Index>& trigIndices,
		const Matrix4DF& modelViewMatrix)
	{
		Index nt = triangles.NumberOfItems();
		ResizableArray<float> depths(nt);
		trigIndices.SetMaxNumberOfItems(nt);
		trigIndices.SetNumberOfItems(0);
		Index cnt = 0;
		for (const GLTriangle& trig : triangles)
		{
			float depth = 0;
			for (Index i = 0; i < 3; i++)
			{
				depth += TransformVertexZ_CM(trig.points[i], modelViewMatrix);
			}
			depth *= 1.f / 3.f;
			trigIndices.Append(cnt++);
			depths.Append(depth);
		}
		EXUstd::QuickSortIndexed(trigIndices, depths, false);
	}

	//! transform vertex 'in' with modelViewMatrix
	static void TransformVertex(const Float3& in, const Matrix4DF& modelViewMatrix, Float3& out)
	{
		//state->modelRotation.GetDataPointer()
		const float* modelview = modelViewMatrix.GetDataPointer();
		float x = in[0];
		float y = in[1];
		float z = in[2];
		out[0] = modelview[0] * x + modelview[4] * y + modelview[8] * z + modelview[12];
		out[1] = modelview[1] * x + modelview[5] * y + modelview[9] * z + modelview[13];
		out[2] = modelview[2] * x + modelview[6] * y + modelview[10] * z + modelview[14];
	}
	//! draw an overlay over everything in pixels of the window, y up from its bottom left corner (#4182): the rectangles,
	//! the lines (smoothed if smoothLines), the texts of the bitmap font and the images of the TextureStore
	void DrawOverlay(int width, int height, const OverlayGraphics& overlay, bool smoothLines) override;
	//! upload the textures of the TextureStore that changed since the last frame; in the render thread (#3032)
	void UpdateSceneTextures();
	//! delete the OpenGL textures of the TextureStore, when the renderer stops
	void DeleteSceneTextures();
	//! bind a texture for the following triangles, if it changed; boundTexture is the number bound, -1 for none
	void BindSceneTexture(Index textureID, Index& boundTexture);
	//! unbind the texture of BindSceneTexture
	void UnbindSceneTexture(Index& boundTexture);

	//! the RGBA color of a color of the graphics data: an encoded contour color decoded with the color bar (#3539)
	Float4 DecodedColor(const Float4& color);
	//! glColor4fv of DecodedColor(color)
	void SetGLColor(const Float4& color);

	//! template function for drawing triangles and triangle outlines; GLTexturedTriangle draws with their texture, unless
	//! highlighted, in selection or edge mode, or with openGL.showTextures=False (#3032)
	template<bool highlight, bool transparent, bool edgeMode, class TTriangle = GLTriangle>
	void DrawTriangles(const ResizableArray<TTriangle>& triangles,
		const Float4& highlightColor,
		const Float4& otherColor,
		bool selectionMode,
		Index& lastItemID,
		Index highlightID,
		bool useClipping,
		Index viewID)
	{
		const VSettingsView& settingsView = GetSettingsView(viewID, *visSettings);

		if (edgeMode) {
			glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
		}
		const bool sortTriangles = visSettings->openGL.advanced.depthSorting;
		ResizableArray<Index> trigIndices;
		if (sortTriangles)
		{
			ComputeSortedTriangleDepthIndices(triangles, trigIndices, renderViews.State(viewID)->modelRotation);
		}
		constexpr bool textured = std::is_same<TTriangle, GLTexturedTriangle>::value;
		const bool useTextures = textured && !highlight && !edgeMode && !selectionMode && visSettings->openGL.showTextures;
		Index boundTexture = -1;
		for (Index k=0; k < triangles.NumberOfItems(); k++)
		{
			const TTriangle& trig = sortTriangles ? triangles[trigIndices[k]] : triangles[k];

			if (selectionMode && trig.itemID != lastItemID) {
				glLoadName(trig.itemID);
				lastItemID = trig.itemID;
			}

			bool showFace = (settingsView.scene.showFaces && !trig.isFiniteElement) ||
				(settingsView.scene.showMeshFaces && trig.isFiniteElement);
			bool showEdge = (settingsView.scene.showFaceEdges && !trig.isFiniteElement) ||
				(settingsView.scene.showMeshEdges && trig.isFiniteElement);

			if (!(edgeMode ? showEdge : showFace)) { continue; }

			if (useClipping && IsClipped(viewID, trig.points[0]) && IsClipped(viewID, trig.points[1]) && IsClipped(viewID, trig.points[2])) {
				{ continue; }
			}

			if constexpr (edgeMode) {
				if constexpr (!highlight) {
					Float4 edgeColor = visSettings->openGL.faceEdgesColor;
					glColor4f(edgeColor[0], edgeColor[1], edgeColor[2], edgeColor[3]);
				}
				else {
					glColor4fv((trig.itemID != highlightID ? otherColor : highlightColor).GetDataPointer());
				}
			}

			if constexpr (textured) { if (useTextures) { BindSceneTexture(trig.textureID, boundTexture); } }

			glBegin(GL_TRIANGLES);
			for (Index i = 0; i < 3; i++) {
				if constexpr (textured) { if (boundTexture >= 0) { glTexCoord2fv(trig.textureCoordinates[i].GetDataPointer()); } }
				if constexpr (highlight && !edgeMode) {
					glColor4fv((trig.itemID != highlightID ? otherColor : highlightColor).GetDataPointer());
				}
				else if constexpr (!highlight && !transparent && !edgeMode) {
					SetGLColor(trig.colors[i]);
				}
				else if constexpr (transparent) {
					Float4 col = DecodedColor(trig.colors[i]);
					if (col[3] > visSettings->openGL.faceTransparencyGlobal) { col[3] = visSettings->openGL.faceTransparencyGlobal; }
					glColor4fv(col.GetDataPointer());
				}

				if constexpr (edgeMode) { glEdgeFlag((trig.hiddenEdges & (1 << i)) ? GL_FALSE : GL_TRUE); } //the edge from point i
				glNormal3fv(trig.normals[i].GetDataPointer());
				glVertex3fv(trig.points[i].GetDataPointer());
			}
			glEnd();
		}
		if constexpr (textured) { UnbindSceneTexture(boundTexture); }
		if (edgeMode) {
			glEdgeFlag(GL_TRUE);
			glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
		}
	}

};

//! the raytracer as a backend (#4183): it renders the view into its image, which the window shows as a texture
//! (ViewWindow::PresentImage); the events of the window are polled from the raytracer's progress callback while
//! raytracer.keepWindowActive
class RaytraceBackend : public RenderBackend
{
public:
	RendererService& service;
	std::unique_ptr<Raytracer> raytracer;	//!< the raytracer of the render thread; the Python thread has the global one (#4184)

	RaytraceBackend(RendererService& serviceInit);
	~RaytraceBackend();
	void Initialize(Index) override {}
	void RenderView(Index viewID, int width, int height) override;
	void Shutdown() override {}
};

class RendererService
{
	friend class InputController; //its key table calls the key actions and reads the settings
	friend class LegacyGLBackend; //the backends read the views, the settings and the container
	friend class RaytraceBackend;
	friend class ModernBackend;
private:
	std::atomic<bool> rendererActive{ false };	//!< signal that shows that renderer is active
	std::atomic<bool> stopRenderer{ false };	//!< signal that shows that renderer should quit
	GlfwPlatform platform;			//!< GLFW, the render thread and the rules of the platform
    Real lastGraphicsUpdate = 0.;		//!< time of last graphics update
    Real lastTryCloseWindow = 0.;		//!< time of last trial to close window (for security closing)
    Real lastEventUpdate = 0.;		//!< time of last event polling
    Real rendererStartTime = 0.;      //!< time when renderer was started; used to check if quit requires security question
	bool callBackRefreshSignal = false;			//!< for single threaded applications, react if callback is sent=> update graphics immediately
	Index rendererTasksCount = 0;		//!< this counts is increased as soon as DoRendererTasks() has finished, and is reset on startup; can be used to check if first frame has been drawn

	Real lastTimeAutoRotate = 0.;     //!< time when last autorotation was applied (EXUstd::GetTimeInSeconds)
	bool doAutoRotate = false;			//!< internal flag, knowing if autorotation was already activated or not

	static constexpr Index mainViewID = 0;		//!< main view ID, used for special operations only applicable to main view (or during initialization)
	ViewWindowList renderViews; //!< the views: GLFWwindow, RenderState and the state per view

	SelectionState selection;		//!< the item highlighted by a mouse selection and the message of the status line, for all views
	InputController inputController;	//!< the key table
	LegacyGLBackend glBackend;			//!< the OpenGL renderer: the scene of a view, the pixel overlays, the selection (#4183)
	RaytraceBackend raytraceBackend;	//!< the raytracer, for the views with camera.useRaytracer
	//! the modern renderer (ModernBackend): exists in a build with EXUDYN_MODERN_RENDERER, else nullptr; requested by
	//! exudyn.special.renderer.useModern at Start, active from the first window on if its backend could be set up
	//! (ModernPlatform: the Direct3D 11 device, or a GL 4.1 context) - else the legacy renderer draws, with a warning.
	//! With Direct3D 11 every window is created without an API of its own (modernWindowsWithoutAPI) and gets a
	//! swapchain; with OpenGL the windows of the views 1-3 are drawn with the context of the main window (ModernGL)
	std::unique_ptr<RenderBackend> modernBackend;
	bool modernRendererRequested = false;
	bool modernSoftwareDevice = false;	//!< exudyn.special.renderer.useSoftwareDevice at Start: WARP instead of the GPU
	bool modernRendererActive = false;
	bool modernWindowsWithoutAPI = false;	//!< the windows of this run have no GL context: the modern renderer draws them through its device
	bool windowlessModern = false;			//!< the modern renderer is set up in the calling thread for DrawImageWithoutWindow, no renderer runs
	bool windowlessSoftware = false;		//!< the software device and the samples it was set up with
	Index windowlessSamples = 0;
	std::atomic<Index> drawSamples{ 0 };	//!< the samples per pixel of the last start or windowless image; read by NumberOfSamples from the Python thread
	Index verboseRenderer = 0;        //!< initialized in StartRenderer(bool verbose): output helpful information; 0=False, 1=True (main output), 2=more info, 3=debug
	bool hiddenWindows = false;           //!< set by StartRenderer: the windows of all views are created hidden and never shown, e.g. for image tests
	std::atomic_flag renderFunctionRunning = ATOMIC_FLAG_INIT;  //!< semaphore to check if Render(...)  function is currently running (prevent from calling twice)
	std::atomic_flag showMessageSemaphore = ATOMIC_FLAG_INIT;   //!< semaphore to prevent calling ShowMessage twice

	//the renderer diagnosis (CTRL+F2), measured always, shown in the status line of a view with window.showRendererDiagnosis
	std::mutex diagnosisMutex;					//!< held while the rates are written by the render thread or read by Diagnosis
	STDstring modernPlatformInfo;				//!< the device of the modern renderer of this run, as ModernPlatform::Initialize describes it
	STDstring legacyGLInfo;						//!< the version and the renderer string of the OpenGL context of the legacy renderer, read at its first frame
	double diagnosisBuildStart = 0.;			//!< the time the count of the builds of the graphics data began
	uint64_t diagnosisBuildCounter = 0;			//!< GraphicsDataBuildCounter() then
	Index diagnosisBuildsTimed = 0;				//!< the builds of the render loop since, which are timed
	double diagnosisBuildSeconds = 0.;			//!< the time they took
	float diagnosisUpdatesPerSecond = 0.f;		//!< the builds per second of the last interval, of the render loop and of the Python thread
	float diagnosisBuildTime = 0.f;				//!< the mean time of a build of the render loop in the last interval


	//! a choice of the second layer of an icon (#3592, #3593)
	struct IconBarChoice
	{
		Index image;					//!< the image, IconBar::Icon
		Index value;					//!< what it sets: the view, the switch of Display, the OutputVariableType or the component
		STDstring text;					//!< written over the image
		STDstring superscript;			//!< written small at the top left of text, b for a local quantity
		STDstring tooltip;
	};
	static constexpr double iconBarOpenDelay = 0.3;		//!< seconds the mouse stays on an icon before its second layer opens
	static constexpr double iconBarCloseDelay = 0.3;	//!< seconds a second layer stays after the mouse left it, not onto the bar
	static constexpr double iconBarFoldTime = 0.15; //!< seconds to fold in or out
	float iconBarStandardUpdateInterval = -1.f;	//!< general.graphicsUpdateInterval when the bar was first drawn; -1 before
	OverlayGraphics overlayGraphics;				//!< the scopes, the controls or the icon bar of the view, built and drawn in turn (#4182)
	//+++++++++++++++++++++++++++++++++++++++++
	//link to GraphicsData and Settings:
	ResizableArray<GraphicsData*>* graphicsDataList = nullptr;					//!< link to graphics data; only works for one MainSystem, but could also be realized for several systems
	VisualizationSettings settingsSnapshot;			//!< the copy of the container's settings that a pass of the loop reads (#4184), see SnapshotSettings
	std::mutex settingsMutex;						//!< held while the snapshot is copied or changed
	const VisualizationSettings* visSettings = nullptr;  //!< the settings the renderer reads: the snapshot while a container is linked, else nullptr; written only through ChangeSettings
	VisualizationSystemContainerBase* basicVisualizationSystemContainer = nullptr;
    //+++++++++++++++++++++++++++++++++++++++++
public:
	//! the quit of Q (stop the simulation) or ESCAPE (also close the renderer); called by the key and by the answer of
	//! the question in a long running simulation (#3772)
	void QuitFromKey(bool escape);
	//! HOW MANY IDLE OPERATIONS ARE ON THE STACK (#2643). The
	//! single-threaded renderer - which is what macOS always is - polls events and runs the
	//! queued Python from inside DoIdleTasks(). A dialog opened by that queue can call
	//! DoIdleTasks() again, and a second event pump inside the first is fatal on macOS:
	//! glfwPollEvents() runs the shared Cocoa run loop, which redraws the tkinter dialog and
	//! calls back into Python where the GIL bookkeeping of _tkinter no longer holds. Only
	//! depth 1 pumps; a nested operation renders and returns.
	Index idleOperationDepth = 0;
	//! false while DoIdleTasks(pollEvents=False) runs: the idle operation renders and processes the queue, but leaves the
	//! events to the event loop that called it - a tkinter mainloop on macOS, where glfwPollEvents() would dispatch the
	//! dialog's own events inside its callback (#2878)
	bool pollEventsInIdleTasks = true;

	RendererService();
	~RendererService() {};
	RendererService(const RendererService&) = delete;
	RendererService& operator=(const RendererService&) = delete;

	//! initialize and start the renderer, in its own thread unless single-threaded; raises the Exudyn error if the
	//! GLFW library or the window fails; hidden: the windows are created hidden and never shown, they draw and their
	//! images are read back; useModern: the modern renderer for the views of this run (exudyn.special.renderer.useModern),
	//! useSoftwareDevice: on the software rasterizer of the platform (exudyn.special.renderer.useSoftwareDevice)
	bool StartRenderer(Index verbose = 0, bool hidden = false, bool useModern = false, bool useSoftwareDevice = false);

	//! true while the modern renderer draws the views of this run
	bool ModernRendererActive() const { return modernRendererActive; }
	//! the backend of the real-time views of this run: the modern renderer while it is active or draws an image
	//! without a window, else the legacy renderer
	RenderBackend& RealtimeBackend() { return (modernRendererActive || windowlessModern) ? *modernBackend : static_cast<RenderBackend&>(glBackend); }
	//! the image of a view drawn by the modern renderer without Start(), without a window and without the render thread,
	//! in the calling thread, into the image data of the view (SaveSceneToFile as data): the device is set up at the
	//! first image and kept until Start() or a change of useSoftwareDevice or openGL.multiSampling. Only where the
	//! backend needs no window (Direct3D 11, Metal); false with the reason in error
	bool DrawImageWithoutWindow(Index viewID, bool useSoftwareDevice, STDstring& error);
	//! the device and the resources of DrawImageWithoutWindow released; in the thread that made them, before Start()
	void ShutdownWindowless();
	//! the backend that draws the pixel overlays of a view: the legacy renderer for a raytraced view, else RealtimeBackend
	RenderBackend& OverlayBackend(Index viewID);
	//! ask the next frame of a view to select the item at the pixel (x, y) from the top left of the window, as a click
	//! does (MouseSelect; the result in the render state); false if the renderer does not run
	bool RequestSelection(Index viewID, Index x, Index y)
	{
		if (!IsGlfwInitAndRendererActive() || basicVisualizationSystemContainer == nullptr) { return false; }
		basicVisualizationSystemContainer->SetSelectRequest(viewID, x, y);
		return true;
	}
	//! the meshes the modern renderer holds buffers of, for tests; 0 without it
	Index NumberOfModernMeshes();
	//! the transparent triangles the last frame of the modern renderer sorted on the graphics card, for the tests
	Index NumberOfGpuSortedTriangles();
	//! the renderer diagnosis of a view (CTRL+F2): the drawing mode, the rates and the size of the window; the counts of
	//! the scene are not part of it (OverlayBuilder::CountScenePrimitives); for the Python thread as well
	OverlayBuilder::RendererDiagnosis Diagnosis(Index viewID);
	//! the samples per pixel the views of the last start were drawn with (1: no multisampling); 0 before the first start
	Index NumberOfSamples() const { return drawSamples; }
	//! make the context of a view current: its own, or with the modern renderer the one of the main window on the
	//! window of the view
	void MakeContextCurrent(Index viewID);
	//! swap the buffers of the window of a view
	void SwapBuffers(Index viewID);

	//! stop the renderer and its thread
	void StopRenderer();

	//! Opens window for additional viewID=1,2, ...; write window into renderViews[viewID]; return false in case of error
	bool CreateViewWindow(Index viewID);

	//! Close the window of viewID; only closing the window of the main view stops the renderer
	void CloseViewWindow(Index viewID);


    //! return copy of renderState object
    RenderState State(Index viewID) { return *renderViews.State(viewID); }

	//static const RenderState* GetRenderStatePtr() { return state; }

	//! the views, for the Python interface
	ViewWindowList* GetRenderViews() { return &renderViews; }

	//! get index
	Index GetRendererTasksCount() { return rendererTasksCount; }

    //! the settings the renderer reads (the snapshot)
    const VisualizationSettings* GetVisualizationSettings() const { return visSettings; }

	//! copy the settings of the container into the snapshot the renderer reads (#4184): at Start and at the start of
	//! every pass of the loop, so that a pass reads one consistent set while Python writes the container's settings,
	//! which takes no lock - a torn read affects one pass at most
	void SnapshotSettings();
	//! a write of the renderer into the settings - a key or icon toggle, the image counter, the update interval -
	//! applied to the container's settings and to the snapshot under the settings lock
	void ChangeSettings(const std::function<void(VisualizationSettings&)>& change);
	//! ChangeSettings for the settings of one view
	void ChangeViewSettings(Index viewID, const std::function<void(VSettingsView&)>& change);
	//! the lock of the RenderState of a view (#4184): held for a frame, a zoom or an input action, while the Python
	//! thread may read or set the state; recursive, so that a frame drawn from inside an action locks again
	std::unique_lock<std::recursive_mutex> LockState(Index viewID) { return std::unique_lock<std::recursive_mutex>(basicVisualizationSystemContainer->GetRenderStateMutex(viewID)); }

	VisualizationSystemContainerBase* GetVisualizationSystemContainer() { return basicVisualizationSystemContainer; }

	//! reset the input of every view and the selection
	void ResetInput();

	bool IsGlfwInitAndRendererActive()
	{
		//only check for main window 0
		if (renderViews.GetWindow(mainViewID, false) && rendererActive) { return true; }
		else { return false; }
	}

	//! return verbose flag for outside; can be 0, 1 or larger
	Index Verbose() { return verboseRenderer; }

	//! Links the Renderer to a specific GraphicsData/settings; 
	//! Only one data linked at one time
	//! Returns true on success and false, if data is already linked (==> call DetachVisualizationSystem first)
	bool LinkVisualizationSystem(VisualizationSystemContainerBase* basicVisualizationSystemContainerInit)
	{
		if (basicVisualizationSystemContainer == nullptr)
		{
			basicVisualizationSystemContainer = basicVisualizationSystemContainerInit;

			graphicsDataList = &basicVisualizationSystemContainer->GetGraphicsDataList();
			SnapshotSettings();
			visSettings = &settingsSnapshot;
			
			//link renderstates, they are kept as long as VSC is linked!
			for (Index viewID = 0; viewID < renderViews.NumberOfViews(); viewID++)
			{
				renderViews.SetRenderState(viewID, &basicVisualizationSystemContainer->GetRenderState(viewID));
			}
			basicVisualizationSystemContainer->SetComputeMaxSceneRequest(true); //computes maxSceneCoordinates for perspective and shadow; ok if done here, because needed for startup

			return true;
		}
		else { return false; }
	}

	//! Detach the GraphicsData/settings; enables the visualization of different MainSystems; return true on success
	bool DetachVisualizationSystem(VisualizationSystemContainerBase* detachingVisualizationSystemContainer)
	{
		//only detach, if detachingVisualizationSystemContainer is still linked to GLFWrenderer
		if (detachingVisualizationSystemContainer == nullptr || basicVisualizationSystemContainer == detachingVisualizationSystemContainer)
		{
			StopRenderer();

			if (graphicsDataList == nullptr) { return false; }//this just shows that no system was linked yet
			else
			{
				graphicsDataList = nullptr;
				visSettings = nullptr;

				renderViews.Reset();

				basicVisualizationSystemContainer = nullptr;

				return true;
			}
		}
		return false;
	}

	void UpdateGraphicsDataNow()
	{
		if (basicVisualizationSystemContainer)
		{
			basicVisualizationSystemContainer->UpdateGraphicsDataNow();
		}
	}

	//! write dictionary for selected item; return true if success; MAY ONLY BE CALLED FROM PYTHON THREAD!!!
	bool PySetRendererSelectionDict(Index itemID);

	//! retrieve basic item information from MainSystemBacklink; return true if success; renderer thread safe (no Python calls)
	bool GetItemInformation(Index itemID, STDstring& itemTypeName, STDstring& itemName);// , STDstring& itemInfo);

	//! print delayed via safe communication with main thread
	void PrintDelayed(const STDstring& str, bool lineFeed = true, bool flush = false) 
	{
		if (platform.multiThreaded)
		{
			if (lineFeed)
			{
				outputBuffer.WriteVisualization(str+'\n'); 
			}
			else
			{
				outputBuffer.WriteVisualization(str); 
			}
		}
		else
		{
			pout << str;
			if (lineFeed) { pout << "\n"; }
			if (flush) { outputBuffer.overflowFlush(0, true, false); }
		}
	};

	static STDstring OnOffFromBool(bool flag) { if (flag) { return "on"; } else { return "off"; } }

	//! add status message, e.g., if button is pressed
	void ShowMessage(const STDstring& str, Real timeout = 0);

	//! run renderer idle for certain amount of time; use this for single-threaded, interactive animations; waitSeconds==-1 waits forever
	void DoRendererIdleTasks(Real waitSeconds, bool graphicsUpdateAndRender=false);

	//! check if separate thread used:
	bool UseMultiThreadedRendering() const { return platform.multiThreaded; }

	//! the render thread draws its next frame now instead of after general.graphicsUpdateInterval, e.g. for an image
	//! asked for by Python (#4227)
	void WakeRenderThread() { if (platform.multiThreaded && rendererActive) { platform.PostEmptyEvent(); } }

	//! the user function of the buttons, sliders and labels of the attached SystemContainer (#3400); empty if there is none
	std::function<void(Index, std::vector<Real>)> GetControlUserFunction()
	{
		std::function<void(Index, std::vector<Real>)> function;
		if (basicVisualizationSystemContainer == nullptr) { return function; }
		RendererControls::ControlList& controls = basicVisualizationSystemContainer->GetRendererControls();
		EXUstd::WaitAndLockSemaphore(controls.lock);
		function = controls.userFunction;
		EXUstd::ReleaseSemaphore(controls.lock);
		return function;
	}

	//! the IDs of the labels, if a label was drawn since the last call; empty otherwise (#4101)
	std::vector<Index> GetLabelsToUpdate()
	{
		std::vector<Index> labels;
		if (basicVisualizationSystemContainer == nullptr) { return labels; }
		RendererControls::ControlList& controls = basicVisualizationSystemContainer->GetRendererControls();
		EXUstd::WaitAndLockSemaphore(controls.lock);
		if (controls.labelsDrawn)
		{
			for (const RendererControls::Control& control : controls.items)
			{
				if (control.type == RendererControls::ControlType::Label) { labels.push_back(control.id); }
			}
			controls.labelsDrawn = false;
		}
		EXUstd::ReleaseSemaphore(controls.lock);
		return labels;
	}

	//! access keypress user function from current SC; only available if SC linked:
	std::function<bool(int, int, int)> GetKeyPressUserFunction() 
	{ 
		if (IsGlfwInitAndRendererActive() && visSettings != nullptr)
		{
			return visSettings->interactive.keyPressUserFunction;
		}
		else
		{
			return 0;
		}
	}

	//! get current glfw window size
	static void GetWindowSize(GLFWwindow* window, int& width, int& height)
	{
		glfwGetFramebufferSize(window, &width, &height);
	}

	//! unified function to get screen ratio and zoom
	void SetRenderStateScreenSize(Index viewID, int screenWidth, int screenHeight);
	//! the position of the window of a view into its render state; asked of GLFW where the size is
	void SetRenderStateWindowPosition(Index viewID, GLFWwindow* window);

	const ResizableArray<GraphicsData*>* GetGraphicsDataList() { return graphicsDataList; }

	//DELETE: static GLFWwindow* GetGlfwWindow() { return window; }

private: //to be called internally only!
	//! lambda function to call something for all active windows
	//! ForEachOpenWindow([&](Index viewID) {this->UpdateCamera(viewID);});
	template<typename Func>
	void ForEachWindowOpen(Func&& func) 
	{
		for (Index i = 0; i < renderViews.NumberOfViews(); ++i) 
		{
			if (renderViews.IsWindowOpen(i)) 
			{
				func(i);
			}
		}
	}

	//! lambda function to call something for all active windows
	//! ForEachEnabledView([&](Index viewID) {this->UpdateCamera(viewID);});
	template<typename Func>
	void ForEachEnabledView(Func&& func)
	{
		for (Index i = 0; i < renderViews.NumberOfViews(); ++i)
		{
			if (renderViews.IsEnabledView(i))
			{
				func(i);
			}
		}
	}

	//! the GLFW callbacks: each finds its view by the user pointer of the window and calls the member function of the
	//! view's renderer
	static void key_callback(GLFWwindow* window, int key, int scancode, int action, int mods) { ViewWindow::Of(window).Service().OnKey(window, key, scancode, action, mods); }
	static void scroll_callback(GLFWwindow* window, double xoffset, double yoffset) { ViewWindow::Of(window).Service().OnScroll(window, xoffset, yoffset); }
	static void mouse_button_callback(GLFWwindow* window, int button, int action, int mods) { ViewWindow::Of(window).Service().OnMouseButton(window, button, action, mods); }
	static void cursor_position_callback(GLFWwindow* window, double xpos, double ypos) { ViewWindow::Of(window).Service().OnCursorPosition(window, xpos, ypos); }
	static void window_close_callback(GLFWwindow* window) { ViewWindow::Of(window).Service().OnWindowClose(window); }
	static void window_content_scale_callback(GLFWwindow* window, float xscale, float yscale) { ViewWindow::Of(window).Service().OnContentScale(window, xscale, yscale); }
	static void window_refresh_callback(GLFWwindow* window) { ViewWindow::Of(window).Service().Render(window); }
	void OnKey(GLFWwindow* window, int key, int scancode, int action, int mods);
	void OnScroll(GLFWwindow* window, double xoffset, double yoffset);
	void OnMouseButton(GLFWwindow* window, int button, int action, int mods);
	void OnCursorPosition(GLFWwindow* window, double xpos, double ypos);
	void OnWindowClose(GLFWwindow* window);
	void OnContentScale(GLFWwindow* window, float xscale, float yscale);

	//! the key actions of the key table (GlfwClientInput.cpp); each gets the view and the event it acts on
	static constexpr Real keyMessageTimeout = 2.;	//!< seconds a message of a key stays in the status line
	void KeyPause(KeyEvent&);
	void KeyShowMouseCoordinates(KeyEvent& e);
	void KeyShowRuler(KeyEvent& e);
	void KeyShowRenderStateInfo(KeyEvent& e);
	void KeyRendererDiagnosis(KeyEvent& e);
	void KeyRaytracer(KeyEvent& e);
	void KeyAutoRotate(KeyEvent&);
	//! the items of one kind (numbers=false) or their numbers, which also shows the items
	template<class TSettings>
	void KeyToggleShow(KeyEvent& e, TSettings VisualizationSettings::* member, const char* name, bool numbers);
	void KeyFacesMode(KeyEvent& e);
	//! a dialog of the Python thread: the message, a frame that shows it, and the process queued
	void QueueDialog(GLFWwindow* window, ProcessID::Type processID, const char* name);
	void KeyPythonCommand(KeyEvent& e);
	void KeyHelp(KeyEvent& e);
	void KeyOpenView(KeyEvent&);
	void KeyUpdateInterval(KeyEvent&, float interval, const char* text);
	void ApplyKeyRotation(RenderState* state, const HomogeneousTransformationF& previousModelView, const HomogeneousTransformationF& newModelView);
	void KeyRotate(KeyEvent& e, Index axis, float sign);
	void KeySetView(KeyEvent& e, Index view, bool mirrored);
	void KeyTranslate(KeyEvent& e, Index axis, float sign);
	void KeyZoom(KeyEvent& e, bool zoomIn);
	void KeyZoomToSelection(KeyEvent& e);
	void KeyRotationCenter(KeyEvent& e);

	//! compute unified content scaling based on values provided by GLFW
	void SetContentScaling(Index viewID, float xScale, float yScale, bool showMessage = true);
	//! the font scaling of a view from the display scaling the system reported and the settings (#2893)
	void ApplyDisplayScaling(Index viewID, bool showMessage = true);
	float GetFontScaling(Index viewID);
    void SetFontScaling(Index viewID, float scaling);

	//! return true, if joystick available and updated values are available; if joystickNumber==invalidIndex, chose a joystick; 
	//! if joystickNumber!=invalidIndex, it uses the fixed joystick until end of Renderer
	bool GetJoystickValues(ViewInput& input, Vector3D& position, Vector3D& rotation, Index& joystickNumber);
	
	//! read joystick values; apply only to window which has focus; if changed, send refresh signal for graphics
	void ProcessJoystick();
	//! perform autorotation if enabled
	void DoAutoRotation(Index viewID);

	//! if callback function like mousemove is called, immediately refresh graphics independently of graphicsUpdateInterval
	void SetCallBackRefreshSignal(bool flag = true) { callBackRefreshSignal = flag; }
	bool GetCallBackRefreshSignal() { return callBackRefreshSignal; }
	
	//! a click within doubleClickTime seconds and doubleClickDistance pixels of the click before is a double click, in
	//! the render window and on the scopes
	static constexpr double doubleClickTime = 0.4;
	static constexpr double doubleClickDistance = 5.;
	static bool IsDoubleClick(double lastTime, double lastX, double lastY, double now, double x, double y)
	{
		return now - lastTime < doubleClickTime && std::fabs(x - lastX) < doubleClickDistance && std::fabs(y - lastY) < doubleClickDistance;
	}

	//! select the item at the pixel (mouseX, mouseY) of the window (pixel coordinates from the top left, as state->mouseCoordinates); return true, if an item was selected
	bool MouseSelect(Index viewID, Index mouseX, Index mouseY, Index& itemID);

	//! GlfwInit and glfw->CreateWindow() calls; returns false, if functions fail
	void InitCreateWindow();

	//! loop which checks for keyboard/mouse input; check for visualization updates (new data, window size changed, zoom, mouse move, etc.) and calls Render()
	void RunLoop();

	//! tasks which are regularly called by RunLoop(), used if no separate thread used in GLFW; use wait in seconds to do this 
	//! for single-threaded renderer, an immediate rendering can be requested
	void DoRendererTasks(bool graphicsUpdateAndRender = false);

	//! tasks which are done if renderer is shut down
	void FinishRunLoop();

	//! Render function called for every update of OpenGl window
	void Render(GLFWwindow* window);
	//! the frame of a view and the time its scene took to draw, for the diagnosis; at the end of an interval its rates
	void DiagnosisCountFrame(Index viewID, double drawSeconds);
	//! a pass of the render loop that updated the graphics data (built: GraphicsDataBuildCounter() changed), for the diagnosis
	void DiagnosisCountBuild(bool built, double buildSeconds);
	//! the lines of the diagnosis in the RenderState of the view, for its status line; cleared if the diagnosis is off
	void DiagnosisUpdateText(Index viewID);

	//! where the window was, written back into the settings of its view when it closes (#2689), see GlfwClient.cpp
	void RecordWindowGeometry(Index viewID);
	//! the open window takes the size and position of the settings of its view (#3774)
	void ApplyWindowGeometry(Index viewID, GLFWwindow* window);

	//! check if frame shall be grabed and saved to file using visualization options
	void SaveImage(Index viewID);

	//! a failed image write, in the console and as a message in the render window (#2881)
	void ReportImageWriteFailure(const STDstring& filename);

	//! the frame of a view as an image: read from the window, or drawn by the modern renderer into an offscreen target
	//! of exportImages.imageSize; kept as data (RedrawAndGetImage) or written to filename as PNG (in the worker
	//! thread imageWriter, one file at a time) or TGA
	void SaveSceneToFile(Index viewID, const STDstring& filename);
	RendererThread imageWriter;			//!< writes the PNG of the last frame while the renderer goes on
	STDstring imageWriterFailure;		//!< the file the writer could not write, reported at the next join
	//! wait for the PNG of the frame before, and report its failure
	void JoinImageWriter();

	//! the scopes of the view over the overlay, before the image is saved (#3237)
	void RenderScopes(Index viewID, int width, int height);

	//! Zoom all graphics objects (for current configuration)
	void ZoomAll(Index viewID, bool updateGraphicsData=true, bool computeMaxScene=true, bool render=true);
	//! zoom to the graphics of one item, itemID as Index2ItemID gives it; a message if it draws nothing (#3027)
	void ZoomToItem(Index viewID, Index itemID);

public:	
	//! the meshes with display lists, for tests (#4179)
	Index NumberOfMeshDisplayLists() { return (Index)glBackend.meshDisplayLists.size(); }

	//! the icon bar (#3026), see GlfwClientExtended.cpp
	void IconBarGeometry(Index viewID, int height, float& iconSize, float& gap, float& barWidth);
	Index IconBarIconAt(Index viewID, int width, int height, double x, double y);
	void IconBarMouse(GLFWwindow* window, int width, int height, double& x, double& y);
	bool IconBarIconIsOn(Index viewID, Index icon);
	bool IconBarShadowIsOn();
	std::vector<float> IconBarUpdateIntervals();
	Index IconBarUpdateInterval();
	STDstring IconBarTooltip(Index icon);
	STDstring IconBarIconText(Index viewID, Index icon, bool control);
	void IconBarExecute(GLFWwindow* window, Index viewID, Index icon, int mods);
	//! open the dialog of the visualization settings, as the key V; groups as the info of
	//! PyProcessShowVisualizationSettingsDialog: -1 all, 0 the contour group, 1 + viewID the camera, scene and window of the view
	void OpenVisualizationSettingsDialog(GLFWwindow* window, Index groups);
	std::vector<IconBarChoice> IconBarChoices(Index icon);
	bool IconBarChoiceIsOn(Index viewID, Index icon, const IconBarChoice& choice);
	void IconBarExecuteChoice(GLFWwindow* window, Index viewID, Index icon, const IconBarChoice& choice, int mods);
	bool IconBarRow(Index viewID, int width, int height, Index icon, Index numberOfChoices, float& x0, float& y0, float& x1, float& y1);
	Index IconBarChoiceAt(Index viewID, int width, int height, double x, double y);
	bool IconBarMouseButton(GLFWwindow* window, Index viewID, int button, int action, int mods);
	void IconBarZoomToRegion(Index viewID, double x0, double y0, double x1, double y1);
	void DrawIconBar(GLFWwindow* window, Index viewID, int width, int height);
	void IconBarBuild(Index viewID, int width, int height, float x, float y, Index hover, Index choiceAt, bool control, OverlayGraphics& overlay);
	//! the buttons, sliders and labels of the render window (#3400), see GlfwClientExtended.cpp
	Index ControlIndexAt(const RendererControls::ControlList& controls, Index viewID, int width, int height, double x, double y, bool withLabels = false);
	bool ControlsMouseButton(GLFWwindow* window, Index viewID, int button, int action, int mods);
	bool ControlsCursor(GLFWwindow* window, Index viewID);
	bool ControlsScroll(GLFWwindow* window, Index viewID, double yoffset);
	void DrawControls(GLFWwindow* window, Index viewID, int width, int height);

	//! the zoom and drag of the scopes while the simulation is idle (#3401), see GlfwClientExtended.cpp
	static constexpr double scopeIdleTime = 0.3; //!< seconds without a new state after which the simulation is idle
	bool ScopesIdle(Index viewID);
	Index ScopeAt(Index viewID, int height, double x, double y);
	bool ScopesMouseButton(GLFWwindow* window, Index viewID, int button, int action, int mods);
	bool ScopesCursor(GLFWwindow* window, Index viewID);
	bool ScopesScroll(GLFWwindow* window, Index viewID, double yoffset);


};

extern RendererService rendererService; //!< the one renderer of the process

//! count one idle operation for the length of a scope; a counter that is decremented by hand
//! would stay up when the queued Python throws, and the renderer would stop polling (#2643)
class ScopedIdleOperation
{
public:
	ScopedIdleOperation() { rendererService.idleOperationDepth++; }
	~ScopedIdleOperation() { rendererService.idleOperationDepth--; }
};



#endif //USE_GLFW_GRAPHICS
#endif //include once
