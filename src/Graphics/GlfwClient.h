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

#ifdef USE_GLFW_GRAPHICS

#define GLFW_INCLUDE_GLEXT
//#define GL_GLEXT_PROTOTYPES OpenGL3.2
#include <GLFW/glfw3.h>
#include <unordered_map>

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

#include "Graphics/GlfwClientText.h" //link to external library; include only if copyright is appropriate
#include "Graphics/GlfwClientBitmapText.h"

//#if !defined(__EXUDYN__APPLE__) && !defined(__EXUDYN__LINUX__ARM__) //would not work with APPLE
class Raytracer;

//! a class that contains all information on window, RenderState, etc. used for a single window/view in GLFWClient
class RenderView
{
private:
	GLFWwindow* window;			//!< the window pointer after creation; otherwise nullptr
	RenderState* renderState;   //!< the link to the renderState in VSC; otherwise nullptr
	bool windowShouldBeCreated;	//!< true, if window should be opened at next possible event

public:
	void Reset() { window = nullptr; renderState = nullptr; windowShouldBeCreated = false; }
	//! check if window is active; note: in this case, state is also active!
	bool IsValidWindow() const { return window != nullptr; }
	//! checkif state is active; window might not be active
	bool IsValidState() const { return renderState != nullptr; }
	//! checkif state is active; window might not be active
	bool GetWindowShouldBeCreated() const { return windowShouldBeCreated; }
	void SetWindowShouldBeCreated(bool flag) { windowShouldBeCreated = flag; }

	const GLFWwindow* GetWindow(bool raiseError = true) const
	{
		if (raiseError && window == nullptr) { CHECKandTHROWstring("RenderView::GetWindow const: not yet set; initialize renderer first (renderer.Start())", ExudynModelError); }
		return window;
	}
	GLFWwindow* GetWindow(bool raiseError = true)
	{
		if (raiseError && window == nullptr) { CHECKandTHROWstring("RenderView::GetWindow: not yet set; initialize renderer first (renderer.Start())", ExudynModelError); }
		return window;
	}
	void SetWindow(GLFWwindow* windowInit)
	{ 
		window = windowInit;
	}

	const RenderState* GetRenderState(bool raiseError = true) const
	{
		if (raiseError && renderState == nullptr) { CHECKandTHROWstring("RenderView::RenderState const: not yet set; initialize renderer first (renderer.Start())", ExudynModelError); }
		return renderState;
	}
	RenderState* GetRenderState(bool raiseError = true)
	{
		if (raiseError && renderState == nullptr) { CHECKandTHROWstring("RenderView::RenderState: not yet set; initialize renderer first (renderer.Start())", ExudynModelError); }
		return renderState;
	}
	void SetRenderState(RenderState* renderStateInit)
	{ 
		renderState = renderStateInit;
	}
};

class RenderViewList
{
private:
	std::array<RenderView, MAX_VIEWS_GLFW> renderViewArray; //!< link to GLFWwindow, RenderState and more
public:
	RenderViewList()
	{
		for (RenderView& rv : renderViewArray) { rv.Reset(); }
	}

	Index NumberOfViews() const { return (Index)renderViewArray.size(); }

	void Reset() { for (RenderView& rv : renderViewArray) { rv.Reset(); } }

	const RenderView& GetRenderView(Index viewID) const { return renderViewArray[viewID]; }
	RenderView& GetRenderView(Index viewID) { return renderViewArray[viewID]; }

	//! check if window is active; note: in this case, state is also active!
	bool IsValidWindow(Index viewID) const { return renderViewArray[viewID].IsValidWindow(); }
	//! check for any valid window (e.g. to be closed)
	bool HasValidWindows() const
	{
		for (const RenderView& rv : renderViewArray) { if (rv.IsValidWindow()) { return true; }; }
		return false;
	}

	//! checkif state is active; window might not be active
	bool IsValidState(Index viewID) const { return renderViewArray[viewID].IsValidState(); }

	//! check if view is enabled by user => additional operations to be done for view (max scene size, etc.)
	bool IsEnabledView(Index viewID) const 
	{ 
		return renderViewArray[viewID].IsValidState() && renderViewArray[viewID].GetRenderState()->viewEnabled;
	}

	//! check if view is enabled by user => additional operations to be done for view (max scene size, etc.)
	void SetEnabledView(Index viewID, bool enable)
	{
		CHECKandTHROW(renderViewArray[viewID].IsValidState(), "RenderViewList::SetEnabledView: renderstate invalid!");
		renderViewArray[viewID].GetRenderState()->viewEnabled = enable;
	}

	//! check if view is currenly opened and enabled by user 
	//! => additional operations to be done for view (max scene size, etc.)
	//! may be different from IsValidWindow in future?
	bool IsWindowOpen(Index viewID) const
	{
		return (renderViewArray[viewID].IsValidWindow() //this is synchronized with RenderState viewEnabled & windowOpen
			//renderViewArray[viewID].GetRenderState()->viewEnabled &&
			//renderViewArray[viewID].GetRenderState()->windowOpen
			);
	}

	bool GetWindowShouldBeCreated(Index viewID) const 
	{ 
		bool flag = renderViewArray[viewID].GetWindowShouldBeCreated();
		CHECKandTHROW(!(flag && IsWindowOpen(viewID)), "RenderViewList::GetWindowShouldBeCreated: inconsistent flags");
		CHECKandTHROW(viewID != 0, "RenderViewList::GetWindowShouldBeCreated: not possible for main view 0", ExudynValueError);
		return flag;
	}

	void SetWindowShouldBeCreated(Index viewID, bool flag) 
	{ 
		CHECKandTHROW(viewID != 0, "RenderViewList::SetWindowShouldBeCreated: not possible for main view 0", ExudynValueError);
		renderViewArray[viewID].SetWindowShouldBeCreated(flag);
	}

	const RenderState* State(Index viewID, bool raiseError = true) const
	{
		CHECKandTHROW(viewID < MAX_VIEWS_GLFW, "GetRenderState const: illegal viewID");
		return renderViewArray[viewID].GetRenderState(raiseError);
	}

	RenderState* State(Index viewID, bool raiseError = true)
	{
		CHECKandTHROW(viewID < MAX_VIEWS_GLFW, "GetRenderState: illegal viewID");
		return renderViewArray[viewID].GetRenderState(raiseError);
	}

	void SetRenderState(Index viewID, RenderState* renderState)
	{
		CHECKandTHROW(viewID < MAX_VIEWS_GLFW, "SetRenderState: illegal viewID");
		renderViewArray[viewID].SetRenderState(renderState);
	}

	//get viewID from window; this is not very efficient, but we have only 1-4 (future maybe 8) windows ...
	Index GetViewID(GLFWwindow* window)
	{
		for (Index i=0; i < (Index)renderViewArray.size(); i++)
		{ 
			if (renderViewArray[i].GetWindow() == window)
			{
				return i;
			}
		}
		//at this point, we cannot do more! Python (PyError) would crash at this point:
		CHECKandTHROWstring("RenderViewList::GetViewID: received unknown window");
		return 0;
	}

	const GLFWwindow* GetWindow(Index viewID, bool raiseError = true) const 
	{ 
		return renderViewArray[viewID].GetWindow(raiseError); 
	}
	GLFWwindow* GetWindow(Index viewID, bool raiseError = true) 
	{ 
		return renderViewArray[viewID].GetWindow(raiseError); 
	}
	//! set window
	void SetWindow(Index viewID, GLFWwindow* window) 
	{ 
		renderViewArray[viewID].SetWindow(window); 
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

//! the render thread: a script that ends without SC.renderer.Stop() leaves it joinable, and the destructor of a joinable
//! std::thread at the exit of the process calls std::terminate, which ends the process with an abort instead of the exit
//! code of Python (#4094); it is detached instead and ends with the process
struct RendererThread : public std::thread
{
	using std::thread::thread;
	using std::thread::operator=;
	RendererThread() = default;
	~RendererThread() { if (joinable()) { detach(); } }
};


//! this is the rendering module for displaying 3D model data
class GlfwRenderer
{
private:
	//static RenderState state;
	static bool rendererActive;			//!< signal that shows that renderer is active
	static bool stopRenderer;			//!< signal that shows that renderer should quit
	static bool useMultiThreadedRendering;		//!< according to visualizationSettings.general; always false for MACOS (__EXUDYN__APPLE__)
    static Real lastGraphicsUpdate;		//!< time of last graphics update
    static Real lastTryCloseWindow;		//!< time of last trial to close window (for security closing)
    static Real lastEventUpdate;		//!< time of last event polling
    static Real rendererStartTime;      //!< time when renderer was started; used to check if quit requires security question
	static bool callBackRefreshSignal;			//!< for single threaded applications, react if callback is sent=> update graphics immediately
	static Index rendererTasksCount;		//!< this counts is increased as soon as DoRendererTasks() has finished, and is reset on startup; can be used to check if first frame has been drawn

	static Real lastTimeAutoRotate;     //!< time when last autorotation was applied (EXUstd::GetTimeInSeconds)
	static bool doAutoRotate;			//!< internal flag, knowing if autorotation was already activated or not

	static constexpr Index mainViewID = 0;		//!< main view ID, used for special operations only applicable to main view (or during initialization)
	static RenderViewList renderViews; //!< link to GLFWwindow, RenderState and more

	static RenderStateMachine stateMachine; //!< all variables (mouse, keyboard, ...) used for state machine (zoom, zoom-view, move, ...)
	static RendererThread rendererThread;	//!< the render thread of the multi-threaded renderer
	static Index rendererError;			//!< 0 ... no error, 1 ... glfwInit() failed, 2 ... glfwCreateWindow failed, 3 ... other error
	static Index verboseRenderer;        //!< initialized in StartRenderer(bool verbose): output helpful information
	static bool hiddenWindows;           //!< set by StartRenderer: the windows of all views are created hidden and never shown, e.g. for image tests
	//static Index firstRun; //zoom all in first run
	static std::atomic_flag renderFunctionRunning;  //!< semaphore to check if Render(...)  function is currently running (prevent from calling twice)
	static std::atomic_flag showMessageSemaphore;   //!< semaphore to prevent calling ShowMessage twice


	//+++++++++++++++++++++++++++++++++++++++++
	static BitmapFont bitmapFont;				//!< bitmap font for regular texts and for textured fonts, initialized upon start of renderer

	//+++ for textures with glLists +++:
    static bool depthMask;                      //!< used for font drawing; current state of depth mask

public:
	static GLuint textureNumberRGBbitmap[256*NUMBER_OF_TEXTUREFONT_LISTS];	//!< store texture numbers for every character of bitmap font
private:
	//! a texture of the TextureStore in OpenGL (#3032)
	struct SceneTexture
	{
		GLuint name = 0;			//!< OpenGL name; 0: none
		uint64_t version = 0;		//!< the version of the TextureStore entry uploaded
		bool replace = false;		//!< TextureFlags::Replace
		bool mask = false;			//!< TextureInterpretation::RGBAMask
	};
	static std::vector<SceneTexture> sceneTextures;	//!< by the number of the TextureStore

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
	static IconBarState iconBarStates[MAX_VIEWS_GLFW];
	static constexpr double iconBarFoldTime = 0.15; //!< seconds to fold in or out
	static float iconBarStandardUpdateInterval;	//!< general.graphicsUpdateInterval when the bar was first drawn; -1 before
    static GLuint bitmapFontListBase;			//!< starting index for GLlists for font bitmap textured quads
	static ResizableArray<GLubyte> charBuffer;	//!< buffer for converstion of UTF8 into internal unicode-like format

	static GLuint spheresListBase;				//!< starting index for GLlists for spheres
	static constexpr Index maxSpheresLists = 8; //!< max. number of GLlists for spheres (with resolution 2,4,8,16, etc.
	static GraphicsData graphicsDataStatic;		//!< static GraphicsData objects (info, Exudyn, etc.)
	//! the display lists of a mesh drawn as instances (#4179): faces with colors and normals, edges with edge flags
	struct MeshDisplayLists
	{
		GLuint faces;
		GLuint edges;
		std::weak_ptr<const GraphicsMesh> mesh;	//!< expired: the mesh died, the lists are deleted at the next frame
	};
	static std::unordered_map<Index, MeshDisplayLists> meshDisplayLists;	//!< by meshID; the lists belong to the context the views share
	//+++++++++++++++++++++++++++++++++++++++++
	//link to GraphicsData and Settings:
	static ResizableArray<GraphicsData*>* graphicsDataList;					//!< link to graphics data; only works for one MainSystem, but could also be realized for several systems
	static VisualizationSettings* visSettings;  //!< link to visualization settings
	static VisualizationSystemContainerBase* basicVisualizationSystemContainer;
    //+++++++++++++++++++++++++++++++++++++++++
    //for sensor traces:
    //+++++++++++++++++++++++++++++++++++++++++

	//static Raytracer raytracer;
public:
	//! the quit of Q (stop the simulation) or ESCAPE (also close the renderer); called by the key and by the answer of
	//! the question in a long running simulation (#3772)
	static void QuitFromKey(bool escape);
	//! HOW MANY IDLE OPERATIONS ARE ON THE STACK (#2643). The
	//! single-threaded renderer - which is what macOS always is - polls events and runs the
	//! queued Python from inside DoIdleTasks(). A dialog opened by that queue can call
	//! DoIdleTasks() again, and a second event pump inside the first is fatal on macOS:
	//! glfwPollEvents() runs the shared Cocoa run loop, which redraws the tkinter dialog and
	//! calls back into Python where the GIL bookkeeping of _tkinter no longer holds. Only
	//! depth 1 pumps; a nested operation renders and returns.
	static Index idleOperationDepth;
	//! false while DoIdleTasks(pollEvents=False) runs: the idle operation renders and processes the queue, but leaves the
	//! events to the event loop that called it - a tkinter mainloop on macOS, where glfwPollEvents() would dispatch the
	//! dialog's own events inside its callback (#2878)
	static bool pollEventsInIdleTasks;

	GlfwRenderer();
	~GlfwRenderer() 
	{	
		//glfwTerminate(); //move to destructor
	};

	//! Initializes and starts the Renderer in a separate thread;
	//  Returns false, if problems with glfw library or windows creation, otherwise true; 
	//  @todo test with apple and linux
	//  hidden: the windows are created hidden and never shown; they draw, and their images are read back
	static bool StartRenderer(Index verbose = 0, bool hidden = false);

	//! stop the renderer engine and its thread; @todo StopRenderer currently also stops also main thread (python)
	static void StopRenderer();

	//! Opens window for additional viewID=1,2, ...; write window into renderViews[viewID]; return false in case of error
	static bool CreateViewWindow(Index viewID);

	//! Close the window of viewID; only closing the window of the main view stops the renderer
	static void CloseViewWindow(Index viewID);


    //! return copy of renderState object
    static RenderState State(Index viewID) { return *renderViews.State(viewID); }

	//static const RenderState* GetRenderStatePtr() { return state; }

	//! return copy of renderState object
	static RenderViewList* GetRenderViews() { return &renderViews; }

	//! get index
	static Index GetRendererTasksCount() { return rendererTasksCount; }

    //! return renderState object
    static VisualizationSettings* GetVisualizationSettings() { return visSettings; }
    //static const VisualizationSettings& GetVisualizationSettings() const { return *visSettings; }

	static VisualizationSystemContainerBase* GetVisualizationSystemContainer() { return basicVisualizationSystemContainer; }

	//! reset some state machines, e.g., left mouse click, item select, etc.
	static void ResetStateMachine();

	static bool IsGlfwInitAndRendererActive()
	{
		//only check for main window 0
		if (renderViews.GetWindow(mainViewID, false) && rendererActive) { return true; }
		else { return false; }
	}

	//! return verbose flag for outside; can be 0, 1 or larger
	static Index Verbose() { return verboseRenderer; }

	//! Links the Renderer to a specific GraphicsData/settings; 
	//! Only one data linked at one time
	//! Returns true on success and false, if data is already linked (==> call DetachVisualizationSystem first)
	static bool LinkVisualizationSystem(VisualizationSystemContainerBase* basicVisualizationSystemContainerInit)
	{
		if (basicVisualizationSystemContainer == nullptr)
		{
			basicVisualizationSystemContainer = basicVisualizationSystemContainerInit;

			graphicsDataList = &basicVisualizationSystemContainer->GetGraphicsDataList();
			visSettings = &basicVisualizationSystemContainer->GetVisualizationSettings();
			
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
	static bool DetachVisualizationSystem(VisualizationSystemContainerBase* detachingVisualizationSystemContainer)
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

	static void UpdateGraphicsDataNow()
	{
		if (basicVisualizationSystemContainer)
		{
			basicVisualizationSystemContainer->UpdateGraphicsDataNow();
		}
	}

	//! write dictionary for selected item; return true if success; MAY ONLY BE CALLED FROM PYTHON THREAD!!!
	static bool PySetRendererSelectionDict(Index itemID);

	//! retrieve basic item information from MainSystemBacklink; return true if success; renderer thread safe (no Python calls)
	static bool GetItemInformation(Index itemID, STDstring& itemTypeName, STDstring& itemName);// , STDstring& itemInfo);

	//! print delayed via safe communication with main thread
	static void PrintDelayed(const STDstring& str, bool lineFeed = true, bool flush = false) 
	{
		if (useMultiThreadedRendering)
		{
			if (lineFeed)
			{
				//PyQueueExecutableString("print('" + str + "')\n");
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
	static void ShowMessage(const STDstring& str, Real timeout = 0);

	//! run renderer idle for certain amount of time; use this for single-threaded, interactive animations; waitSeconds==-1 waits forever
	static void DoRendererIdleTasks(Real waitSeconds, bool graphicsUpdateAndRender=false);

	//! check if separate thread used:
	static bool UseMultiThreadedRendering() { return useMultiThreadedRendering; }

	//! the user function of the buttons, sliders and labels of the attached SystemContainer (#3400); empty if there is none
	static std::function<void(Index, std::vector<Real>)> GetControlUserFunction()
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
	static std::vector<Index> GetLabelsToUpdate()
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
	static std::function<bool(int, int, int)> GetKeyPressUserFunction() 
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
	static void SetRenderStateScreenSize(Index viewID, int screenWidth, int screenHeight);
	//! the position of the window of a view into its render state; asked of GLFW where the size is
	static void SetRenderStateWindowPosition(Index viewID, GLFWwindow* window);

	//! Render 3D scence function called from Render(), containing 3D model without additional text, etc.; projection is supplied
	static void Render3Dobjects(Index viewID, int screenWidth, int screenHeight, float screenRatio, float zoom);

	//! draw sphere or simple representation for sphere
	static void DrawSphere(const GLSphere& item, bool highlight, Index highlightID, const Float4& otherColor2, const Float4& highlightColor2, bool showFaces);

	static const ResizableArray<GraphicsData*>* GetGraphicsDataList() { return graphicsDataList; }

	//DELETE: static GLFWwindow* GetGlfwWindow() { return window; }

private: //to be called internally only!
	static void error_callback(int error, const char* description)
	{
		std::cout << description << "\n";
	}

	//! lambda function to call something for all active windows
	//! ForEachOpenWindow([&](Index viewID) {this->UpdateCamera(viewID);});
	template<typename Func>
	static void ForEachWindowOpen(Func&& func) 
	{
		// Assuming renderViews is a static member of GlfwRenderer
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
	static void ForEachEnabledView(Func&& func)
	{
		// Assuming renderViews is a static member of GlfwRenderer
		for (Index i = 0; i < renderViews.NumberOfViews(); ++i)
		{
			if (renderViews.IsEnabledView(i))
			{
				func(i);
			}
		}
	}

	//! GLFW callback functions:
	static void key_callback(GLFWwindow* window, int key, int scancode, int action, int mods);
	static void scroll_callback(GLFWwindow* window, double xoffset, double yoffset);
	static void mouse_button_callback(GLFWwindow* window, int button, int action, int mods);
	static void cursor_position_callback(GLFWwindow* window, double xpos, double ypos);
	static void window_close_callback(GLFWwindow* window);
	static void window_content_scale_callback(GLFWwindow* window, float xscale, float yscale);

	//! compute unified content scaling based on values provided by GLFW
	static void SetContentScaling(Index viewID, float xScale, float yScale, bool showMessage = true);
	//! the font scaling of a view from the display scaling the system reported and the settings (#2893)
	static void ApplyDisplayScaling(Index viewID, bool showMessage = true);
	static std::array<float, MAX_VIEWS_GLFW> contentScaling; //!< the display scaling the system reports, per view
	static float GetFontScaling(Index viewID);
    static void SetFontScaling(Index viewID, float scaling);

	//! return true, if joystick available and updated values are available; if joystickNumber==invalidIndex, chose a joystick; 
	//! if joystickNumber!=invalidIndex, it uses the fixed joystick until end of Renderer
	static bool GetJoystickValues(Vector3D& position, Vector3D& rotation, Index& joystickNumber);
	
	//! read joystick values; apply only to window which has focus; if changed, send refresh signal for graphics
	static void ProcessJoystick();
	//! perform autorotation if enabled
	static void DoAutoRotation(Index viewID);

	//! if callback function like mousemove is called, immediately refresh graphics independently of graphicsUpdateInterval
	static void SetCallBackRefreshSignal(bool flag = true) { callBackRefreshSignal = flag; }
	static bool GetCallBackRefreshSignal() { return callBackRefreshSignal; }
	
	//! zoom in to mouse position, used to render that area lateron (replacement for gluPickMatrix(...)
	static void SetViewOnMouseCursor(GLdouble x, GLdouble y, GLdouble deltax, GLdouble deltay, GLint viewport[4]);
	
	//! a click within doubleClickTime seconds and doubleClickDistance pixels of the click before is a double click, in
	//! the render window and on the scopes
	static constexpr double doubleClickTime = 0.4;
	static constexpr double doubleClickDistance = 5.;
	static bool IsDoubleClick(double lastTime, double lastX, double lastY, double now, double x, double y)
	{
		return now - lastTime < doubleClickTime && std::fabs(x - lastX) < doubleClickDistance && std::fabs(y - lastY) < doubleClickDistance;
	}

	//! function to evaluate selection of items
	static void MouseSelectOpenGL(Index viewID, Index mouseX, Index mouseY, Index& itemID, float& zDepth);

	//! select the item at the pixel (mouseX, mouseY) of the window (pixel coordinates from the top left, as state->mouseCoordinates); return true, if an item was selected
	static bool MouseSelect(Index viewID, Index mouseX, Index mouseY, Index& itemID);

	//! GlfwInit and glfw->CreateWindow() calls; returns false, if functions fail
	static void InitCreateWindow();

	//! loop which checks for keyboard/mouse input; check for visualization updates (new data, window size changed, zoom, mouse move, etc.) and calls Render()
	static void RunLoop();

	//! tasks which are regularly called by RunLoop(), used if no separate thread used in GLFW; use wait in seconds to do this 
	//! for single-threaded renderer, an immediate rendering can be requested
	static void DoRendererTasks(bool graphicsUpdateAndRender = false);

	//! tasks which are done if renderer is shut down
	static void FinishRunLoop();

	//! Render function called for every update of OpenGl window
	static void Render(GLFWwindow* window); //GLFWwindow* needed in argument, because of glfwSetWindowRefreshCallback

	//! set background for scene (gradient background)
	static void AddGradientBackground(float zoom, float ratio);
	
	//! load GL_PROJECTION and set according to zoom, perspective, etc.; one function for render and mouse select
	static void SetProjection(Index viewID, int width, int height, float ratio, float zoom);

	//! set model view rotation and translation, unified for Render and mouse select
	static void SetModelRotationTranslation(Index viewID);
	
	//! check if frame shall be grabed and saved to file using visualization options
	static void SaveImage(Index viewID);

	//! a failed image write, in the console and as a message in the render window (#2881)
	static void ReportImageWriteFailure(const STDstring& filename);

	//! save scene to a file with filename
	static void SaveSceneToFile(Index viewID, const STDstring& filename);
	
    //! Render particulary the graphics data of multibody system; selectionMode==true adds names
    static void RenderGraphicsData(Index viewID, bool selectionMode = false);

       //! render sensor traces if activated and available
    static void RenderSensorTraces(Index viewID);

	//! the scopes of the view over the overlay, before the image is saved (#3237)
	static void RenderScopes(Index viewID, int width, int height);

    //! Render particulary the text of multibody system; selectionMode==true adds names
    static void RenderGraphicsDataText(Index viewID, GraphicsData* data, Index lastItemID, bool highlight, Index highlightID, Float4 highlightColor2, Float4 otherColor2, bool selectionMode=false);

	//! Render triangles with stencil shadow method (slow, but accurate and should be sufficient for some animations)
	static void DrawTrianglesWithShadow(Index viewID, GraphicsData* data, const ResizableArray<GLTriangle>& instanceTriangles);
	
	//! Zoom all graphics objects (for current configuration)
	static void ZoomAll(Index viewID, bool updateGraphicsData=true, bool computeMaxScene=true, bool render=true);
	//! zoom to the graphics of one item, itemID as Index2ItemID gives it; a message if it draws nothing (#3027)
	static void ZoomToItem(Index viewID, Index itemID);

    //! Set all light functions for openGL
    static void SetGLLights(Index viewID);

    //! Set depth mask and track its state; used to track current state for font drawing
    static void SetGLdepthMask(bool flag) { depthMask = flag; glDepthMask(flag); };

    //! get internally stored state of depth mask
    static bool GetGLdepthMask() { return depthMask; };

	//! check whether a point is clipped (not visible due to clipping plane
	//! function assumes that valid index is already checked before!
	static bool IsClipped(Index viewID, const Float3& p)
	{
		return (p * GetSettingsView(viewID, *visSettings).camera.clippingPlaneNormal) > GetSettingsView(viewID, *visSettings).camera.clippingPlaneDistance;
	}

	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//FONTS
	//! initialize bitmap for bitmap font (loaded from characterBitmap.h
	static void InitFontBitmap(guint fontSize);// , guint fontSizeSmall, guint fontSizeLarge, guint fontSizeHuge);

	//! initialize some GLlists, e.g., for spheres
	static void InitGLlists();
	//! delete the GLlists of InitGLlists and the display lists of the meshes; the context of the views must be current
	static void DeleteGLlists();
	//! the display lists of the mesh of an instance, compiled at the first use (#4179); a context must be current
	static const MeshDisplayLists& MeshListsOf(const GLInstance& instance);
	//! delete the display lists of the meshes that died; a context must be current
	static void PurgeMeshDisplayLists();
	//! draw the instances of data from their display lists: the faces, or with edges the edges in GL_LINE polygon mode
	static void DrawInstances(const GraphicsData* data, bool edges);
	//! true if a light casts a shadow, which needs the triangles of the instances
	static bool AnyLightHasShadow();

	//! draw a 0-terminated text string with fontSize, including monitor scaling factor; (for line-characters: size=1: height=1; width=0.5 for one character; distance = 0.25)
	//! switches to strings drawn by textures (default) or lines
	//! offset is given relative to character width, height and scene max size; offset is not rotated
	static void DrawString(Index viewID, const char* text, float fontSizeScaled, const Float3& p, const Float3& offset, Float4 color, bool transparent = true);

	//! draw string with scalable bitmap fonts, using textures
	static void DrawStringWithTextures(const char* text, float fontSizeScaled, const Float3& p, const Float4& color,
		BitmapFont& font, ResizableArray<GLubyte>& charBuffer, GLuint listBase, bool transparent = true);

	//! create glTexImage2D objects for font characters, stored in textureNumberRGBbitmap
	static void CreateFontTextures();

	//! create glLists for texture with textureNumber
	static void CreateTexturedQuadsLists(GLuint& listBase, GLuint* textureNumber,
		guint nCharacters, guint wCharacter8, guint wCharacter, guint hCharacter, bool itemTags = false);

	//draw string with GLlists, previously created by CreateTexturedQuadsLists
	static void DrawStringWithGLlistTextures(const Float3& p, float fontSizeScaled, GLuint listBase, GLubyte *string, guint stringLen, GLuint listOffset);

	//! delete the textures and GLlists of the fonts; the context of the views must be current
	static void DeleteFonts();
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
		//pout << "indices=" << trigIndices << ", depths=" << depths << "\n" << std::flush;
	}

public:	
	//! the meshes with display lists, for tests (#4179)
	static Index NumberOfMeshDisplayLists() { return (Index)meshDisplayLists.size(); }

	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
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
	//! the icon bar (#3026), see GlfwClientExtended.cpp
	static void IconBarGeometry(Index viewID, int height, float& iconSize, float& gap, float& barWidth);
	static Index IconBarIconAt(Index viewID, int width, int height, double x, double y);
	static void IconBarMouse(GLFWwindow* window, int width, int height, double& x, double& y);
	static bool IconBarIconIsOn(Index viewID, Index icon);
	static bool IconBarShadowIsOn();
	static std::vector<float> IconBarUpdateIntervals();
	static Index IconBarUpdateInterval();
	static STDstring IconBarTooltip(Index icon);
	static STDstring IconBarIconText(Index viewID, Index icon, bool control);
	static void IconBarExecute(GLFWwindow* window, Index viewID, Index icon, int mods);
	//! open the dialog of the visualization settings, as the key V; groups as the info of
	//! PyProcessShowVisualizationSettingsDialog: -1 all, 0 the contour group, 1 + viewID the camera, scene and window of the view
	static void OpenVisualizationSettingsDialog(GLFWwindow* window, Index groups);
	static std::vector<IconBarChoice> IconBarChoices(Index icon);
	static bool IconBarChoiceIsOn(Index viewID, Index icon, const IconBarChoice& choice);
	static void IconBarExecuteChoice(GLFWwindow* window, Index viewID, Index icon, const IconBarChoice& choice, int mods);
	static bool IconBarRow(Index viewID, int width, int height, Index icon, Index numberOfChoices, float& x0, float& y0, float& x1, float& y1);
	static Index IconBarChoiceAt(Index viewID, int width, int height, double x, double y);
	static bool IconBarMouseButton(GLFWwindow* window, Index viewID, int button, int action, int mods);
	static void IconBarZoomToRegion(Index viewID, double x0, double y0, double x1, double y1);
	static void DrawIconBar(GLFWwindow* window, Index viewID, int width, int height);
	//! the buttons, sliders and labels of the render window (#3400), see GlfwClientExtended.cpp
	static Index ControlIndexAt(const RendererControls::ControlList& controls, Index viewID, int width, int height, double x, double y, bool withLabels = false);
	static bool ControlsMouseButton(GLFWwindow* window, Index viewID, int button, int action, int mods);
	static bool ControlsCursor(GLFWwindow* window, Index viewID);
	static bool ControlsScroll(GLFWwindow* window, Index viewID, double yoffset);
	static void DrawControls(GLFWwindow* window, Index viewID, int width, int height);

	//! the zoom and drag of the scopes while the simulation is idle (#3401), see GlfwClientExtended.cpp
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
	static ScopeMouseState scopeMouseStates[MAX_VIEWS_GLFW];
	static constexpr double scopeIdleTime = 0.3; //!< seconds without a new state after which the simulation is idle
	static bool ScopesIdle(Index viewID);
	static Index ScopeAt(Index viewID, int height, double x, double y);
	static bool ScopesMouseButton(GLFWwindow* window, Index viewID, int button, int action, int mods);
	static bool ScopesCursor(GLFWwindow* window, Index viewID);
	static bool ScopesScroll(GLFWwindow* window, Index viewID, double yoffset);

	//! upload the textures of the TextureStore that changed since the last frame; in the render thread (#3032)
	static void UpdateSceneTextures();
	//! delete the OpenGL textures of the TextureStore, when the renderer stops
	static void DeleteSceneTextures();
	//! bind a texture for the following triangles, if it changed; boundTexture is the number bound, -1 for none
	static void BindSceneTexture(Index textureID, Index& boundTexture);
	//! unbind the texture of BindSceneTexture
	static void UnbindSceneTexture(Index& boundTexture);

	//! the RGBA color of a color of the graphics data: an encoded contour color decoded with the color bar (#3539)
	static Float4 DecodedColor(const Float4& color);
	//! glColor4fv of DecodedColor(color)
	static void SetGLColor(const Float4& color);

	//! template function for drawing triangles and triangle outlines; GLTexturedTriangle draws with their texture, unless
	//! highlighted, in selection or edge mode, or with openGL.showTextures=False (#3032)
	template<bool highlight, bool transparent, bool edgeMode, class TTriangle = GLTriangle>
	static void DrawTriangles(const ResizableArray<TTriangle>& triangles,
		const Float4& highlightColor,
		const Float4& otherColor,
		bool selectionMode,
		Index& lastItemID,
		Index highlightID,
		bool useClipping,
		GLFWwindow* window)
	{
		Index viewID = renderViews.GetViewID(window);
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
			//pout << "trigIndices[k]=" << trigIndices[k] << ", k=" << k << "\n" << std::flush;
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

extern GlfwRenderer glfwRenderer; //this is the (static) location of the renderer class; could also be made dynamic

//! count one idle operation for the length of a scope; a counter that is decremented by hand
//! would stay up when the queued Python throws, and the renderer would stop polling (#2643)
class ScopedIdleOperation
{
public:
	ScopedIdleOperation() { GlfwRenderer::idleOperationDepth++; }
	~ScopedIdleOperation() { GlfwRenderer::idleOperationDepth--; }
};



#endif //USE_GLFW_GRAPHICS
#endif //include once
