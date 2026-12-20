/** ***********************************************************************************************
* @class        MainSystemContainer
* @brief		MainSystemContainer contains a list of MainSystems for managing by Python
*
* @author		Gerstmayr Johannes (Original implementation / Maintainer / Prompting)
* @AI-use		Modified by Anthropic Claude Code
* @date			2019-05-02 (generated)
* @pre			...
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
* @note			Bug reports, support and further information:
* 				- email: johannes.gerstmayr@uibk.ac.at
* 				- weblink: https://github.com/jgerstmayr/EXUDYN
* 				
*
* *** Example code ***
*
************************************************************************************************ */
#ifndef MAINSYSTEMCONTAINER__H
#define MAINSYSTEMCONTAINER__H

//! a container for handling the materials
//! substructure of MainRenderer
//! preserving consistency with visualizationSettings material0-material9
class MainGraphicsMaterialList
{
private:
	static const Index minNumberOfMaterials = 10;
	MainSystemContainer* mainSystemContainer;	//!< access back via main system
	//std::vector<VSettingsMaterial> data;			//!< moved to VisualizationSystemContainer
public:
	static MainGraphicsMaterialList* ForbidConstructor()
	{
		CHECKandTHROWstring("constructor GraphicsMaterialList() may not be called. It is automatically created inside Renderer and other usage of this class is not possible.", ExudynModelError);
		return new MainGraphicsMaterialList(); //this is never called
	}
	void Initialize(MainSystemContainer* backlink) 
	{
		mainSystemContainer = backlink;
		Reset(); //create default materials
	}
	//- read / write access with[i]

	//! reset with default materials
	void Reset();

	//! helper
	Index IndexOrName2Index(py::object indexOrName) const;

	VSettingsMaterial NewMaterial() const { return VSettingsMaterial(); };

	//! read/write access
	const VSettingsMaterial& GetMaterial(py::object indexOrName) const;
	//don't allow reference access, as sync with visSettings would be lost!: VSettingsMaterial& GetMaterial(py::object indexOrName);
	py::dict PyGetMaterialDict(py::object indexOrName) const;

	//! set material i
	void SetMaterial(Index i, const VSettingsMaterial& material);

	//!access with dictionary or SettingsMaterial
	void PySetMaterial(py::object indexOrName, py::object material);

	//! copying from/to visualizationSettings; the first ten materials ARE raytracer.material0-9, so every access
	//! reads them from there first, as they may have been changed in the settings (#3490)
	void CopyFromVisSettings() const;
	void CopyToVisSettings() const;

	//! get available number of materials
	Index NumberOfItems() const;

	//! append material
	//void Append(const VSettingsMaterial& material);
	Index PyAppend(py::object material);

	virtual void Print(std::ostream& os) const;

	friend std::ostream& operator<<(std::ostream& os, const MainGraphicsMaterialList& object)
	{
		object.Print(os);
		return os;
	}

};

//! substructure for rendering tasks with backlink to MainSystemContainer; 
//! serves as unified access to rendering in Exudyn
//! the static items of the scopes, SC.renderer.scopes (#3237): lines, texts and points in the coordinates of the graph
//! of a scope, in one list of dicts with the view and the scope of each item
class MainRendererScopes
{
private:
	MainSystemContainer* mainSystemContainer = nullptr;
public:
	static MainRendererScopes* ForbidConstructor()
	{
		CHECKandTHROWstring("constructor RendererScopes() may not be called. It is automatically created inside Renderer and other usage of this class is not possible.", ExudynModelError);
		return new MainRendererScopes(); //this is never called
	}
	void Initialize(MainSystemContainer* backlink) { mainSystemContainer = backlink; }

	//! replace the items by a list of dicts
	void PySetGraphics(const py::object& items);
	//! append a dict or a list of dicts
	void PyAddGraphics(const py::object& items);
	//! the items as dicts with all their keys
	py::list PyGetGraphics() const;
	//! remove the items of a view and a scope; -1: of all views or all scopes
	void ClearGraphics(Index view = -1, Index scope = -1);
};

//! substructure for rendering tasks with backlink to MainSystemContainer, unified access to rendering in Exudyn
class MainRenderer
{
private:
	MainSystemContainer* mainSystemContainer;
	//! the graphics data of the current state of all systems, built in the calling thread without a window
	void UpdateGraphicsDataWithoutWindow();
	//! UpdateGraphicsDataWithoutWindow and the scene size of the view, for the clipping planes and the zoom
	void ComputeSceneSizeWithoutWindow(Index viewID);
	//! the label functions of the view called for their texts, for an image without a window
	void UpdateLabelsWithoutWindow(Index viewID);
public:
	//public access to alleviate pybind interface:
	MainGraphicsMaterialList materials;			//!< also accessible with Pybind11
	MainRendererScopes scopes;					//!< the static items of the scopes (#3237)

	static MainRenderer* ForbidConstructor()
	{
		CHECKandTHROWstring("constructor Renderer() may not be called. It is automatically created inside SystemContainer and other usage of this class is not possible.", ExudynModelError);
		return new MainRenderer(); //this is never called
	}

	void Initialize(MainSystemContainer* backlink) 
	{
		mainSystemContainer = backlink; 
		materials.Initialize(backlink);
		scopes.Initialize(backlink);
	}

	void DeprecationWarning(const STDstring& oldFunctionName, const STDstring& newFunctionName) const
	{
		PyDeprecated("functions", "SystemContainer." + oldFunctionName, "The call to SystemContainer function " + oldFunctionName +
			" is deprecated. For SystemContainer SC use SC.renderer." + newFunctionName + " instead!");
	}

	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//these functions are directly mapped to RendererService:
	//! start render engine
	bool Start(Index verbose = true);
	//! stop render engine
	void Stop();
	//! check if render engine is activated
	bool IsActive() const;
	//! attach render engine to SystemContainer (automatically done for current (=newest) SystemContainer)
	bool Attach();
	//! detach render engine from SystemContainer
	bool Detach();

	//! what closing the render window does to a simulation, callable from Python (#2674): stop the
	//! running one, and with forceQuit also one that starts later
	void StopSimulation(bool forceQuit = true);

	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//functions that previously existed in MainSystemContainer
	//! generic function to wait for continue, stop or just process tasks
	//! if -1, it waits for continue/stop; otherwise wait milliseconds (0=no wait)
	bool DoIdleTasks(Real waitSeconds = -1., bool printPauseMessage = true, bool pollEvents = true);

	//! send zoom all request for next scene redraw:
	void ZoomAll(bool computeMaxScene = true, Index viewID = VisualizationSystemContainer::mainViewID);

	//! zoom to the graphics of one item, centered and filling the window (#3027)
	bool ZoomToItem(const py::object& itemIndex, Index mbsNumber = 0, Index viewID = VisualizationSystemContainer::mainViewID);

	//! set model view with zoom for window height, (rotationVector & centerPoint) for model view
	void SetModelView(float zoom, const std::vector<Real>& rotationVector, const std::vector<Real>& centerPoint,
		Index viewID = VisualizationSystemContainer::mainViewID);

	//! add subview which is either only activated (for raytracing), or activated and visible
	void EnableView(Index viewID = VisualizationSystemContainer::mainViewID, bool visible = true);

	//! remove/close subview
	void DisableView(Index viewID = VisualizationSystemContainer::mainViewID);

	//! redraw current view and save image
	void RedrawAndSaveImage(Index viewID);

	//! redraw current view and get image
	py::array_t<uint8_t> RedrawAndGetImage(bool useRaytracer = false, Index viewID = VisualizationSystemContainer::mainViewID);

	//! the drawing elements of the scene as a dictionary of numpy arrays, built without a window (#2700)
	py::dict GetGraphicsData(bool flatShapes = false);

	//! the renderer diagnosis of a view (CTRL+F2) as a dictionary: the lines of the status line, the drawing mode, the
	//! rates and the counts of the scene; the counts also without a window
	py::dict GetDiagnosis(Index viewID = VisualizationSystemContainer::mainViewID);

	//! get render state dictionary
	py::dict GetState(Index viewID = VisualizationSystemContainer::mainViewID) const;

	//! what the renderer holds besides visualizationSettings, as a dictionary (#2075): the materials, the static
	//! graphics of the scopes, the buttons, sliders and labels (#3400) and the render states of the enabled views
	py::dict GetDictionary() const;
	//! set what GetDictionary gives; a key left out stays as it is, an unknown key raises
	void SetDictionary(const py::dict& d);

	//! set render state dictionary
	void SetState(py::dict renderState, bool waitForRendererFullStartup = false,
		Index viewID = VisualizationSystemContainer::mainViewID);

	//! restore the render state that exudyn.sys holds, saved there by the last renderer.Stop()
	bool RestoreSavedState(Index viewID = VisualizationSystemContainer::mainViewID);

	//! get OpenGL coordinates as list, faster than using render state
	py::list GetMouseCoordinates(bool useOpenGLcoordinates = false, Index viewID = VisualizationSystemContainer::mainViewID) const;

	//! get infor about item selection and reset selection if flag is set true
	py::list GetItemSelection(bool resetSelection = true, Index viewID = VisualizationSystemContainer::mainViewID);

	//! the point [x, y, z] in global coordinates on the surface of the last selected item, or None
	py::object GetSelectionPosition(Index viewID = VisualizationSystemContainer::mainViewID);

	//! renderer functionality, to allow user to reset the RenderState using visulizationSettings
	void ResetState();

	//! send redraw signal for renderer (e.g. if no simulaiton runs, but graphicsData has changed)
	void SendRedrawSignal();

	//! retrieve number of redraws, can be used to see whether renderer is fully started and first image drawn (zoom all)
	Index GetRedrawCount() const;

	//! add a texture to the store shared by all SystemContainers, or replace the image of a name (#3029)
	void AddTexture(const STDstring& name, const py::object& image, TextureInterpretation interpretation = TextureInterpretation::RGBA,
		Index flags = 0);
	//! remove a texture; false for an unknown name
	bool RemoveTexture(const STDstring& name);
	//! the names of the textures
	std::vector<STDstring> GetTextureNames() const;
	//! a texture as a dict, see PyGetTexture (#3268)
	py::dict GetTexture(const STDstring& name) const;

	//! the buttons, sliders and labels of the render window (#3400): add one from the dict of its keys, returns its ID
	Index AddControl(const py::dict& d, const STDstring& function);
	//! add a button; None for the default location, and for the font size and colors of visualizationSettings.interactive.controls
	Index AddButton(const STDstring& text, const py::object& location, bool toggle, Real state, const py::object& fontSize,
		const py::object& color, const py::object& backgroundColor, Index view);
	//! add a slider; value None: minMax[0]; log: the position is the logarithm of the value
	Index AddSlider(const STDstring& text, const py::object& location, const py::object& minMax, const py::object& value,
		const STDstring& format, const py::object& fontSize, const py::object& color, const py::object& backgroundColor, Index view, bool log);
	//! add a label, a text without state that takes no mouse
	Index AddLabel(const STDstring& text, const py::object& location, const py::object& fontSize, const py::object& color,
		const py::object& backgroundColor, Index view);
	//! set the text of an element; a redraw only if it changed
	void SetControlText(Index controlID, const STDstring& text);
	//! set the state of an element, data = state or [state, ...]; with callUserFunction, call the user function as a click does
	void SetControlState(Index controlID, const py::object& data, bool callUserFunction = false);
	//! the state of an element as [state, 0, 0]
	std::vector<Real> GetControlState(Index controlID) const;
	//! remove an element
	void DeleteControl(Index controlID);
	//! remove all elements
	void ClearControls();
	//! the elements as dicts with all their keys and their IDs
	py::list GetControls() const;
	//! replace the elements by dicts of GetControls, with their IDs (SetDictionary)
	void SetControls(const py::object& items);
	//! the user function f(id, data) of all elements; None removes it
	void SetControlUserFunction(const py::object& function);

	//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

	//! check if renderer is active; if not, write error message
	void RendererInActiveError(const char* functionName) const
	{
		if (!IsActive())
		{
			PyError(STDstring("Renderer function '") + functionName + "' has been called, but renderer was not active (call renderer.Start() first!)", PyErrorType::modelError);
		}
	}

	//! check if renderer is active; if not, write error message
	//! implementation after definition of MainSystemContainer
	void ViewDisabledError(Index viewID, const char* functionName) const;
};

//! add a texture to the TextureStore from a numpy image (#3029); allowReserved: also names starting with 'exudyn.'
void PyAddTexture(const STDstring& name, const py::object& image, TextureInterpretation interpretation,
	Index flags, bool allowReserved);
//! a texture of the TextureStore as a dict of its name, image, interpretation and flags (#3268)
py::dict PyGetTexture(const STDstring& name);
//! add a texture from a dict of PyGetTexture (#3268); also names starting with 'exudyn.'
void PySetTexture(const py::object& textureDict);
//! all textures of the TextureStore as a list of dicts of PyGetTexture (#3268)
py::list PyGetTextures();

//! This is the extension of SystemContainer, which contains all objects needed for management and in the Python world.
//  The System objects have their corresponding python object, which contains a pointer to the system (main) objects.
//  Thus, any object list in SystemContainer is doubled by its Main correspondent
class MainSystemContainer // : public SystemContainer
{
protected:
	ResizableArray<MainSystem*> mainSystems;			//!< contains one or a set of complete multibody/finite element systems

	//! a system added with AppendSystem belongs to Python or to another container: Reset() does not delete it but gives
	//! it back the container and index it had before (#2842)
	struct AppendedSystem
	{
		MainSystem* mainSystem;
		MainSystemContainer* previousContainer;
		Index previousIndex;
	};
	std::vector<AppendedSystem> appendedSystems;
	VisualizationSystemContainer visualizationSystems;  //!< contains all linking to visualization
	//should be after visualizationSystems due to initialization
	MainRenderer renderer;								//!< substructure mainly for Python: in Python this represents the substructure which handles all rendering tasks
public:
	//! attachToRenderer=false: a container only to compute, which leaves the renderer with the container it is
	//! attached to (#2259)
	MainSystemContainer(bool attachToRenderer = true)
	{
		renderer.Initialize(this);
		if (attachToRenderer) { AttachToRenderEngineInternal(); } //also sets currentRendererContainer
	}

	//! delete all systems (otherwise they could do illegal operations)
	virtual ~MainSystemContainer()
	{
		Reset(); //delete operator needs to delete all systems (otherwise they could do illegal operations)
	}

	//! THE CONTAINER THE RENDERER IS ATTACHED TO, or nullptr: GLFW can hold one at a time, so this
	//! is module-wide (#2692). It used to be the dictionary entry
	//! exu.sys['currentRendererSystemContainer'], which nothing could keep honest about its type -
	//! and #2691 was exactly that: a Python subclass under the module's own name made an
	//! isinstance() of the reader False and every dialog that needs the container stopped working.
	//! A RAW POINTER, never a Python object: nothing is kept alive by it and nothing has to be
	//! released after the interpreter has finalized. It is cleared by Reset(), so a container that
	//! is destroyed leaves a nullptr here instead of a pointer to freed memory - which the
	//! dictionary entry did NOT do (#2623, #2676 guarded the reader against exactly that).
	static MainSystemContainer* currentRendererContainer;

	//! function for getting all data and state; for pickling
	py::dict GetDictionary() const;
	//! function for setting all data from dict; for pickling
	void SetDictionary(const py::dict& d);



	//! Write (Reference) access to:contains one or a set of complete multibody/finite element systems
	ResizableArray<MainSystem*>& GetMainSystems() { return mainSystems; }
	//! Read (Reference) access to:contains one or a set of complete multibody/finite element systems
	const ResizableArray<MainSystem*>& GetMainSystems() const { return mainSystems; }

	const VisualizationSettings& PyGetVisualizationSettings() const { return visualizationSystems.settings; }
	void PySetVisualizationSettings(const VisualizationSettings& visualizationSettings) { visualizationSystems.settings = visualizationSettings; }

	const MainRenderer& PyGetRenderer() const { return renderer; }
	void PySetRenderer(const MainRenderer& rendererInit) { renderer = rendererInit; }

	const VisualizationSystemContainer& GetVisualizationSystemContainer() const { return visualizationSystems; }
	VisualizationSystemContainer& GetVisualizationSystemContainer() { return visualizationSystems; }

	//! this function links the VisualizationSystemContainer to a render engine, such that the changes in the graphics structure drawn upon updates, etc.
	bool AttachToRenderEngine();
	
	//! internal function with option for warning
	bool AttachToRenderEngineInternal(bool warnNoRenderer = false);

	//! this function releases the VisualizationSystemContainer from the render engine;
	bool DetachFromRenderEngine();

	//! internal function with option for warning
	bool DetachFromRenderEngineInternal(bool warnNoRenderer = false);

	//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//! DEPRECATED, DO NOT USE! USE renderer functions
	//! this function waits for the stop flag in the render engine;
	bool WaitForRenderEngineStopFlag();
	
	//! DEPRECATED
	//! send renderer zoom all request
	void PyZoomAll();
	
	//! DEPRECATED
	//! redraw current view and save image
	void RedrawAndSaveImage();

	//can be also used outside MainSystemContainer
	static py::dict RenderState2PyDict(const RenderState& state);

	//! DEPRECATED
	//! return current render state to a dictionary; can be used afterwards for initilization of modelview matrix
	py::dict PyGetRenderState() const;

	//! DEPRECATED
	//! set current render state with a dictionary
	void PySetRenderState(py::dict renderState, bool waitForRendererFullStartup=false);

	//! DEPRECATED
	//! get OpenGL coordinates as list, faster than using render state
	py::list PyGetCurrentMouseCoordinates(bool useOpenGLcoordinates = false) const;

	//! DEPRECATED
	//! send redraw signal for renderer (e.g. if no simulaiton runs, but graphicsData has changed)
	void SendRedrawSignal();

	//*********************************************************************
	//object factory functions

	//!Add a MainSystem (and its according CSystem) to the system container
	MainSystem& AddMainSystem();

	//! append an existing mainSystem, which is already initialized to SystemContainer
	Index AppendMainSystem(MainSystem& mainSystem);

	//! link a mainSystem into the container (the part of AddMainSystem and AppendMainSystem they share)
	Index LinkMainSystem(MainSystem& mainSystem);

	//! delete all MainSystems, detach render engine from main systems and and, delete all VisualizationSystems
	void Reset();

	//! return reference to a MainSystem
	MainSystem& GetMainSystem(Index systemNumber);
};

inline void MainRenderer::ViewDisabledError(Index viewID, const char* functionName) const
{
	VisualizationSystemContainer& VSC = mainSystemContainer->GetVisualizationSystemContainer();
	if (!VSC.GetRenderViewData(viewID).renderState.viewEnabled)
	{
		PyError(STDstring("Renderer function '") + functionName + "' has been called for view " + EXUstd::ToString(viewID) + ", view is not enabled (call renderer.EnableView(...) first)", PyErrorType::modelError);
	}
}


#endif
