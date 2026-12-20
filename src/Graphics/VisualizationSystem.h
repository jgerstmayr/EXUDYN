/** ***********************************************************************************************
* @class        VisualizationSystem
* @brief		
* @details		Details:
 				- a visualization system, containing data and functions for visualization
*
* @author		Gerstmayr Johannes (Original implementation / Maintainer / Prompting)
* @AI-use		Modified by Anthropic Claude Code
* @date			2019-05-24 (generated)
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
#ifndef VISUALIZATIONSYSTEM__H
#define VISUALIZATIONSYSTEM__H

//the members postProcessData and systemData used to be free rides on the include list of
//VisualizationSystemContainer.h, the only header that includes this one; neither of these two
//headers includes pybind11
#include "Main/CSystemData.h"       //for the member systemData; also for CSystemState, which
#include "Graphics/PostProcessData.h" //  PostProcessData uses without including anything itself



class VisualizationSystemContainer; //for UpdateGraphics(...) function
class MainSystem; //for backlink

class VisualizationSystem //: public VisualizationSystemBase
{
public: //declared as public for direct access via pybind
	VisualizationSystemData vSystemData;//!< data structure containing the visualization items
    GraphicsData graphicsData;			//!< the graphics data being built: the items draw into it in UpdateGraphicsData
	GraphicsData graphicsDataShown;		//!< the graphics data the renderers read, linked into the list of the container; exchanged with graphicsData at the end of every build (GraphicsData::Swap)
	uint64_t graphicsDataCounter = 0;	//!< the updateCounter of postProcessData at the last build; a new build only for a higher one
	std::atomic<uint64_t> numberOfBuilds{ 0 };	//!< the builds of the graphics data, for the rate of the renderer diagnosis (CTRL+F2)
	PostProcessData* postProcessData;	//!< link to postProcessData of CSystem ==> communication between the two threads
	CSystemData* systemData;			//!< REMOVE: link to CSystemData; this is a temporary access, before visualization objects are introduced

	const float contourPlotFlag = -2.f;	//!< this is the value of transparency used to identify contour plot values in GraphicsData items
	//static constexpr float contourPlotFlag = -2.f;	//!< needs C++17 and is therefore avoided ...
	Vector tempVector;					//!< temporary vector e.g. during drawing for GetOutputVariable

private:
	//additional data for user functions
	MainSystem* mainSystemUF;						//!< REMOVE: this is a temporary access to mainSystem for user functions
	bool renderingActive;				//!< flag, which indicates that this system shall be drawn (true) or hidden (false)
	//accessible through mainSytemUF: VisualizationSettings* visualizationSettingsUF; //!< REMOVE: set when setting postProcessData->requestUserFunctionDrawing; this is a temporary access to visualizationSettings for user functions

public:
	VisualizationSystem() { graphicsData.acceptsInstances = true; graphicsDataShown.acceptsInstances = true; } //the renderers read the instances of the build (#4179, #4185)
	virtual ~VisualizationSystem() {}	//added for correct deletion of derived classes

	//! systemHasChanged is used to signal GLFWclient to compute new maxSceneSize and center
	void SetSystemHasChanged(bool flag) { postProcessData->systemHasChanged = flag; }
	bool GetSystemHasChanged() { return postProcessData->systemHasChanged; }

	//! the graphics data of the last build, read by the renderers
	GraphicsData& GetGraphicsDataShown() { return graphicsDataShown; }
	const GraphicsData& GetGraphicsDataShown() const { return graphicsDataShown; }

	VisualizationSystemData& GetVisualizationSystemData() { return vSystemData; }
	const VisualizationSystemData& GetVisualizationSystemData() const { return vSystemData; }

	//VisualizationSettings& GetVisualizationSettings() { return settings; }
    //const VisualizationSettings& GetVisualizationSettings() const { return settings; }

	static const float GetContourPlotFlag() { return -2.f; }
	static const SignedIndex GetContourPlotNormFlag() { return -1; }
	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//SYSTEM FUNCTIONS

	//! links to systemData of cSystem (should be REMOVED)
	void LinkToSystemData(CSystemData* systemDataInit);
	//! back link to mainSystem for user functions; (should be REMOVED)
	void LinkToMainSystem(MainSystem* mainSystemInit);
	//! link to postProcessData, which is the communication way of graphics to the computational system
	void LinkPostProcessData(PostProcessData* postProcessDataInit);
	//! set rendering true/false
	void ActivateRendering(bool flag) { renderingActive = flag; }
	//! check if rendering shall be done
	bool IsRenderingActive() { return renderingActive; }

	//! return ID of mainSystem in MainSystemContainer
	Index GetSystemID() const;

	//! get backlink to MainSystem, needed for user functions and other specialized graphics operations
	MainSystem* GetMainSystemBacklink();

	//! reset all visualization functions for new system (but keep render engine linked)
	void Reset();

	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//GRAPHICS FUNCTIONS

	//! OpenGL renderer calls UpdateGraphicsData (different thread) to update graphics data; update is only done, if current state has higher counter than already existing state
	//! settings: what the build reads - the snapshot of the render thread, the live settings of the main thread (#4184)
	virtual void UpdateGraphicsData(VisualizationSystemContainer& visualizationSystemContainer, const VisualizationSettings& settings);
	//! true in the thread that builds the graphics without a window: an error of UpdateGraphicsData, such as one of a
	//! graphics user function, goes to its caller instead of to the output of the render window (#4092)
	static inline thread_local bool rethrowUpdateErrors = false;

	//! Renderer reports to CSystem that simulation shall be interrupted
	virtual void StopSimulation();

	//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//THE ITEMS DRAWN IN THE MAIN THREAD (#3003)
	//the render thread may not call Python, and a symbolic user function is evaluated by one thread at a time: an
	//object whose access functions are user functions (ObjectUserBody), the markers on it, the connectors, loads and
	//sensors on these markers or on it, and a load with a user function are drawn in the main thread, together with the
	//graphics user functions of the objects; the same for a node with user functions (NodeUser, #2974) and the objects,
	//markers and sensors on it; true per item, computed when the system has changed
	std::vector<bool> mainThreadNodes, mainThreadObjects, mainThreadMarkers, mainThreadLoads, mainThreadSensors;
	bool hasMainThreadItems = false;		//!< one of the lists has an item
	bool mainThreadItemsValid = false;		//!< false: the lists are computed again before the next drawing

	//! compute the lists of the items drawn in the main thread
	void UpdateMainThreadItems();
	//! draw the items of the lists; called in the main thread, while the render thread waits, as the graphics user functions
	void UpdateMainThreadGraphics(const VisualizationSettings& visualizationSettings);
	//! draw marker itemNumber with its frame
	void DrawMarker(const VisualizationSettings& visualizationSettings, Index itemNumber);

	//! any multi-line text message from computation to be shown in renderer (e.g. time, solver, ...)
	virtual std::string GetComputationMessage(bool solverInformation = true, bool solutionInformation = true, bool solverTime = true);

	virtual void Print(std::ostream& os) const
	{
		os << "VisualizationCSystem:\n";
		os << "  VisualizationSystemData = \n" << vSystemData << "\n";
		os << "  graphicsData = \n" << graphicsDataShown << "\n";
		os << "\n";
	}

	friend std::ostream& operator<<(std::ostream& os, const VisualizationSystem& object)
	{
		object.Print(os);
		return os;
	}



};

#endif
