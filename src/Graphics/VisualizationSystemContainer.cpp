/** ***********************************************************************************************
* @brief		Implementation of class VisualizationSystemContainer
* @details		Details:
 				- a visualization system container; links to OpenGL renderer and contains several visualization systems
*
* @author		Gerstmayr Johannes (Original implementation / Maintainer / Prompting)
* @AI-use		Modified by Anthropic Claude Code
* @date			2019-06-11 (generated)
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

#include "Utilities/ExceptionsTemplates.h" //for exceptions in solver steps
#include "Graphics/VisualizationSystemContainer.h"
#include "Graphics/VisualizationPrimitives.h"

#include "Graphics/GlfwClient.h" //in order to link to graphics engine
#include "Main/MainSystem.h" //for MainSystemBacklink
#include "Graphics/BodyGraphicsDataPython.h"
#include "Graphics/TextureStore.h"

//#ifdef USE_GLFW_GRAPHICS
//#endif

TextureStore textureStore; //the textures of all SystemContainers (#3029)

bool VisualizationSystemContainer::AttachToRenderEngine(bool warnNoRenderer)
{
#ifdef USE_GLFW_GRAPHICS

	rendererService.DetachVisualizationSystem(nullptr); //nullptr means, that every new systemcontainer links to the render engine and the old container is lost; necessary if an old systemcontainer is still linked

	if (!rendererService.LinkVisualizationSystem(this))
	{
		//should never happen:
		SysError("VisualizationSystemContainer::AttachToRenderEngine: Renderer cannot be linked to several SystemContainers at the same time; detach other SystemContainer first!");
		return false;
	}
	return true;
#else
	if (warnNoRenderer)
	{
		PyWarning("renderer.noGraphicsModule", "AttachToRenderEngine(): has no effect as GLFW_GRAPHICS is deactivated in your exudyn module (needs recompile or another version)");
	}
	return false;
#endif
}

bool VisualizationSystemContainer::DetachFromRenderEngine(VisualizationSystemContainer* detachingVisualizationSystemContainer, bool warnNoRenderer)
{
#ifdef USE_GLFW_GRAPHICS
	return rendererService.DetachVisualizationSystem(detachingVisualizationSystemContainer);
#else
	if (warnNoRenderer)
	{
		PyWarning("renderer.noGraphicsModule", "DetachFromRenderEngine(): has no effect as GLFW_GRAPHICS is deactivated in your exudyn module (needs recompile or another version)");
	}
	return false;
#endif
	
}


//! OpenGL renderer sends message that graphics shall be updated ==> update graphics data
void VisualizationSystemContainer::UpdateGraphicsData(const VisualizationSettings& settings)
{
	if (updateGraphicsDataNow) { updateGraphicsDataNowInternal = true; updateGraphicsDataNow = false; } //enables immediate new set of updateGraphicsDataNow
	
	for (Index viewID = 0; viewID < (Index)renderViewDataArray.size(); viewID++)
	{
		if (renderViewDataArray[viewID].saveImage) { renderViewDataArray[viewID].saveImageOpenGL = true; } //as graphics are updated now, the saveImageOpenGL flag can be set
	}

	//Index cnt = 0;
	for (auto item : visualizationSystems)
	{
		item->UpdateGraphicsData(*this, settings);
	}

	updateGraphicsDataNowInternal = false; //only valid for one run; may not be earlier, as item->UpdateGraphicsData(...) needs this flag!
}

Index globalTimeOutVisualizationContainer = 30000; //the default of exportImages.saveImageTimeOut

// put this to SystemContainer ...
//! perform render update and save the current openGL window to file using the visualization settings
void VisualizationSystemContainer::RedrawAndSaveImage(Index viewID)
{
	//now a new saveImage message can be sent
	renderViewDataArray[viewID].saveImage = true;			//flag initiates saveImageOpenGL at next UpdateGraphicsData() called from Renderer
	renderViewDataArray[viewID].saveImageOpenGL = false;	//after graphics update, the scene is saved and flags (saveImage, saveImageOpenGL) are set to false
	UpdateGraphicsDataNow();	//if a current redraw is performed, it will also initiate a second redraw operation ...

	globalTimeOutVisualizationContainer = settings.exportImages.saveImageTimeOut; //used in CSystem, as it is not available there!
	//the frame is asked for every millisecond, so that an image costs about the time of a frame (#4227)
	const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(settings.exportImages.saveImageTimeOut);

#ifdef USE_GLFW_GRAPHICS
	bool useMultiThreadedRendering = rendererService.UseMultiThreadedRendering();
#if defined(__EXUDYN__APPLE__)
	useMultiThreadedRendering = false;
#endif

	if (!useMultiThreadedRendering) //otherwise, user functions are anyway processed
	{
		//in this case, we need to update graphics, otherwise it is not saved

		rendererService.DoRendererIdleTasks(0., true); //request immediate redraw
		//now image should be saved ...
	}
	else
	{
		rendererService.WakeRenderThread(); //not after graphicsUpdateInterval (#4227)
	}
#endif

	//now wait until the saveImage flag has been deleted by the current redraw operation
	while ((renderViewDataArray[viewID].saveImageOpenGL || renderViewDataArray[viewID].saveImage) && std::chrono::steady_clock::now() < deadline)
	{
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
#ifdef USE_GLFW_GRAPHICS
		if (useMultiThreadedRendering) //otherwise, user functions are anyway processed
		{
			//Needed ?: PyProcessExecuteQueue(); //use time to execute incoming python tasks
			//process user functions
			for (auto item : visualizationSystems)
			{
				item->postProcessData->ProcessUserFunctionDrawing(); //check if user functions to be drawn and do user function evaluations
			}
		}
#endif
	}
	if (renderViewDataArray[viewID].saveImageOpenGL || renderViewDataArray[viewID].saveImage)
	{
		PyWarning("renderer.saveImageTimeout", "save frame to image file did not finish; increase timeout parameter");
	}
}


//! Renderer reports to simulation that simulation shall be interrupted
void VisualizationSystemContainer::StopSimulation(bool flag)
{
	//as we do not know, which simulation is executed, all system computations are interrupted
	stopSimulationFlagSC = flag; //tell also VisualizationSystemContainer
	for (auto item : visualizationSystems)
	{
		item->postProcessData->stopSimulation = flag;
	}

}

//! Renderer reports to simulation that simulation shall be interrupted
void VisualizationSystemContainer::ForceQuitSimulation(bool flag)
{
	//as we do not know, which simulation is executed, all system computations are interrupted
	for (auto item : visualizationSystems)
	{
		item->postProcessData->forceQuitSimulation = flag;
	}

}


//! Renderer reports to simulation that simulation can be continued
void VisualizationSystemContainer::ContinueSimulation()
{
	//as we do not know, which simulation is executed, all system computations are interrupted
	for (auto item : visualizationSystems)
	{
		item->postProcessData->simulationPaused = false;
	}

}

//! Renderer reports to simulation that pause flag shall be switched
void VisualizationSystemContainer::SwitchPauseSimulation()
{
    //as we do not know, which simulation is executed, all system computations are interrupted
    bool isPaused = true; //if flag is cleared, if any pause is false (this means, as soon as any pause in mbs is released, all pauses are released)
    for (auto item : visualizationSystems)
    {
        if (!item->postProcessData->simulationPaused) { isPaused = false; }
    }

    for (auto item : visualizationSystems)
    {
        item->postProcessData->simulationPaused = !isPaused; //use !isPaused, as we would like to switch from current state
    }

}

//not needed any more, as visualizationSystem has backlink possibility to VisualizationSystemContainer; 
//==> VisualizationSystemContainer has RendererIsRunning()
////! renderer signals that visualizationIsRunning flag should be set to "flag"
//void VisualizationSystemContainer::SetVisualizationIsRunning(bool flag)
//{
//	//as we do not know, which simulation is executed, all system computations are interrupted
//	for (auto item : visualizationSystems)
//	{
//		item->postProcessData->visualizationIsRunning = flag;
//	}
//}

bool VisualizationSystemContainer::ModernRendererActive() const
{
#ifdef USE_GLFW_GRAPHICS
	return rendererService.ModernRendererActive();
#else
	return false;
#endif
}

bool VisualizationSystemContainer::DrawImageWithoutWindow(Index viewID, bool useSoftwareDevice, STDstring& error)
{
#ifdef USE_GLFW_GRAPHICS
	return rendererService.DrawImageWithoutWindow(viewID, useSoftwareDevice, error);
#else
	error = "this build has no renderer";
	return false;
#endif
}

//! the renderer diagnosis of a view without the counts, see VisualizationSystemContainer.h
void VisualizationSystemContainer::GetRendererDiagnosis(Index viewID, OverlayBuilder::RendererDiagnosis& diagnosis) const
{
#ifdef USE_GLFW_GRAPHICS
	diagnosis = rendererService.Diagnosis(viewID);
#else
	diagnosis = OverlayBuilder::RendererDiagnosis();
	diagnosis.drawingMode = "no render window";
#endif
	diagnosis.shown = GetSettingsView(viewID, settings).window.showRendererDiagnosis;
}

//! check GLFW if renderer is running
bool VisualizationSystemContainer::RendererIsRunning() const
{
#ifdef USE_GLFW_GRAPHICS
	return rendererService.IsGlfwInitAndRendererActive();
#else
	return false;
#endif
}


//! update materials from visualizationSettings
void VisualizationSystemContainer::CopyMaterialsFromVisualizationSettings()
{
	const VSettingsRaytracer& raytracer = settings.raytracer;
	materials[0] = raytracer.material0;
	materials[1] = raytracer.material1;
	materials[2] = raytracer.material2;
	materials[3] = raytracer.material3;
	materials[4] = raytracer.material4;
	materials[5] = raytracer.material5;
	materials[6] = raytracer.material6;
	materials[7] = raytracer.material7;
	materials[8] = raytracer.material8;
	materials[9] = raytracer.material9;
}




//! this function does any idle operations (execute some python commands) and returns false if stop flag in the render engine, otherwise true;
bool VisualizationSystemContainer::DoSingleIdleOperation()
{
#ifdef USE_GLFW_GRAPHICS
	if (!stopSimulationFlagSC && RendererIsRunning())
	{
		//the dialogs this queue opens can call DoIdleTasks() again, and the queue may not be
		//entered from inside itself (#2643)
		ScopedIdleOperation idleOperation;
		if (rendererService.idleOperationDepth <= 1)
		{
			PyProcessExecuteQueue(); //use time to execute incoming python tasks
		}
		for (auto item : visualizationSystems)
		{
			item->postProcessData->ProcessUserFunctionDrawing(); //check if user functions to be drawn and do user function evaluations
		}
		RendererDoSingleThreadedIdleTasks();
		return true;
	}
	else
	{
		stopSimulationFlagSC = false; //initialize the flag, if used several times; this is thread safe
		//StopSimulation(false); //also reset all simulation stop flags?
	}
#endif
	return false;
}


//! this function waits for the stop flag in the render engine; or for given time
bool VisualizationSystemContainer::DoIdleTasks(Real waitSeconds, bool printPauseMessage, bool pollEvents)
{
#ifdef USE_GLFW_GRAPHICS
	//the events are left to the calling event loop while this runs (#2878)
	struct ScopedPollEvents
	{
		bool previous;
		ScopedPollEvents(bool poll) : previous(rendererService.pollEventsInIdleTasks) { rendererService.pollEventsInIdleTasks = poll && previous; }
		~ScopedPollEvents() { rendererService.pollEventsInIdleTasks = previous; }
	} scopedPollEvents(pollEvents);
	Real time = EXUstd::GetTimeInSeconds();
	STDstring strSolver;
	bool simulationPaused = false;

	if (waitSeconds == -1. && !(visualizationSystems[0]->postProcessData->simulationFinished))
	{
		simulationPaused = true;
		for (auto item : visualizationSystems)
		{
			item->postProcessData->simulationPaused = true;
		}

		strSolver = visualizationSystems[0]->postProcessData->GetSolverMessage();

		visualizationSystems[0]->postProcessData->SetSolverMessage("Computation paused... (press SPACE to continue / Q to quit)");
		if (printPauseMessage)
		{
			pout << "Computation paused... (press SPACE in render window to continue / Q to quit)\n";
		}

	}
	else if (waitSeconds == -1. && visualizationSystems[0]->postProcessData->simulationFinished)
	{
		//a Q that stopped the simulation before is used up: Q stops the simulation, not the wait after it (#3771)
		stopSimulationFlagSC = false;
	}
	bool pauseFlag = simulationPaused;

	while (DoSingleIdleOperation() 
		&& (waitSeconds == -1. || EXUstd::GetTimeInSeconds() < time + waitSeconds) 
		&& (pauseFlag == simulationPaused) ) //if this switches, Space has been pressed
	{
		std::this_thread::sleep_for(std::chrono::milliseconds(20));
		for (auto item : visualizationSystems)
		{
			pauseFlag &= item->postProcessData->simulationPaused;
		}
	}

	if (simulationPaused)
	{
		for (auto item : visualizationSystems)
		{
			item->postProcessData->simulationPaused = false;

		}
		visualizationSystems[0]->postProcessData->SetSolverMessage(strSolver); //restore solver message
	}
#endif
	return true;
}

//! if the system has changed or loaded, compute maximum box of all items and reset scene to the maximum box
void VisualizationSystemContainer::InitializeRenderState(bool validInitialization, bool initializeOnlyIfInvalid)
{
	for (Index viewID=0; viewID < (Index)renderViewDataArray.size(); viewID++)
	{
		RenderViewDataVSC& renderViewData = renderViewDataArray[viewID];
		RenderState& renderState = renderViewData.renderState;

		if (initializeOnlyIfInvalid && renderState.validInitialization) { continue; } //no initialization needed

		renderState.viewEnabled = (viewID == 0); //view 0 enabled by default; this should be synced with settings!
		renderState.windowOpen = false; //set when renderer is started

		renderViewData.zoomAllRequest = false;
		renderViewData.zoomToItemRequest = itemIDinvalidValue;
		renderViewData.selectRequest = SlimVectorBase<Index, 2>({ -1, -1 });
		renderViewData.windowGeometryRequest = false;
		renderViewData.saveImage = false;
		renderViewData.saveImageOpenGL = false;
		renderViewData.saveImageAsData = false; //#2887

		renderState.validInitialization = validInitialization; //not valid at SystemContainer instantiation (only default VisualizationSettings used)
		//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
		renderState.zoom = settings.openGL.advanced.initialZoom;
		renderState.maxSceneSize = settings.openGL.advanced.initialMaxSceneSize;
		renderState.centerPoint = settings.openGL.advanced.initialCenterPoint; //this is the initial centerPoint; hereafter it can be changed!
		renderState.boundingBox = Box3DF(Float3(0), 1.f); //initialize to valid size

		renderState.rotationCenterPoint.SetAll(0);
		renderState.displayScaling = 1;

		renderState.currentWindowSize = GetSettingsView(viewID, settings).window.renderWindowSize;
		renderState.currentWindowPosition = GetSettingsView(viewID, settings).window.renderWindowPosition;
		if (renderState.currentWindowSize[0] < 1) { renderState.currentWindowSize[0] = 1; } //avoid division by zero
		if (renderState.currentWindowSize[1] < 1) { renderState.currentWindowSize[1] = 1; } //avoid division by zero

		//set modelRotation to identity matrix (4x4); Use rotation part only from Float9 initialModelRotation
		renderState.modelRotation.SetScalarMatrix(4, 1.f);
		for (Index i = 0; i < 3; i++)
		{
			for (Index j = 0; j < 3; j++)
			{
				renderState.modelRotation(i, j) = settings.openGL.advanced.initialModelRotation[i][j];
			}
		}

		renderState.projectionMatrix.SetScalarMatrix(4, 1.f);
		renderState.projectionInfo = 0;
		//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
		//moved here from GlfwClient:
		renderState.mouseCoordinates.SetAll(0.);
		renderState.openGLcoordinates.SetAll(0.);
		renderState.mouseLeftPressed = false;
		renderState.mouseRightPressed = false;
		renderState.mouseMiddlePressed = false;
		renderState.joystickPosition.SetAll(0.);
		renderState.joystickRotation.SetAll(0.);
		renderState.joystickAvailable = -1; //GlfwClient::invalidIndex
		renderState.displayScaling = 1;

		renderState.mouseSelectionMbsNumber = 0;
		renderState.mouseSelectionItemType = ItemType::_None;
		renderState.mouseSelectionItemID = 0;
		renderState.mouseSelectionZdepth = 0.f;
		renderState.mouseSelectionPosition.SetAll(0.);
		renderState.mouseSelectionHasPosition = false;

		//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	}
}

//! any multi-line text message from computation to be shown in renderer (e.g. time, solver, ...)
std::string VisualizationSystemContainer::GetComputationMessage(bool solverInformation, bool solutionInformation, bool solverTime)
{
	//workaround: take message of first system to be shown
	if (visualizationSystems.NumberOfItems())
	{
		return visualizationSystems[0]->GetComputationMessage(solverInformation, solutionInformation, solverTime);
	}
	return std::string();
}

//get marker position and orientation
void VisualizationSystemContainer::GetMarkerPositionOrientation(Index markerNumber, Index mbsNumber, Vector3D& position, Matrix3D& orientation, bool& hasPosition, bool& hasOrientation)
{
	position = Vector3D(0);
	orientation = EXUmath::unitMatrix3D;
	hasPosition = false;
	hasOrientation = false;
	if (mbsNumber >= 0 && mbsNumber < NumberOFMainSystemsBacklink())
	{
		const CSystem& cSystem = GetMainSystemBacklink(mbsNumber)->GetCSystem();
		if (markerNumber >= 0 && markerNumber < cSystem.GetSystemData().GetCMarkers().NumberOfItems())
		{
			const CMarker& marker = cSystem.GetSystemData().GetCMarker(markerNumber);
			if (EXUstd::IsOfType(marker.GetType(), Marker::Position))
			{
				marker.GetPosition(cSystem.GetSystemData(), position, ConfigurationType::Visualization);
				hasPosition = true;
			}
			if (EXUstd::IsOfType(marker.GetType(), Marker::Orientation))
			{
				marker.GetRotationMatrix(cSystem.GetSystemData(), orientation, ConfigurationType::Visualization);
				hasOrientation = true;
			}
		}
	}
	//no error, as this is inside graphics ...
}

bool UseTraceData(const VSettingsTraces& traces, const ResizableMatrix& data, Real time, Index i)
{
	if (traces.timeSpan != 0 && 
		((traces.showPast && data(i, 0) <= time - traces.timeSpan) ||
			(traces.showFuture && data(i, 0) > time + traces.timeSpan))
		)
	{
			return 0;
	}
	return ((traces.showPast && data(i, 0) <= time) ||
		(traces.showFuture && data(i, 0) > time) ||
		(traces.showCurrent && fabs(data(i, 0) - time) < 1e-10)//needed for current vectors
		);
}

//get sensor data list (if available)
bool VisualizationSystemContainer::GetSensorsPositionsVectorsLists(Index mbsNumber, Index positionSensorIndex, Index vectorSensorIndex, Index triadSensorIndex,
    Vector3DList& sensorTracePositions, Vector3DList& sensorTraceVectors, Matrix3DList& sensorTraceTriads, Vector sensorTraceValues, 
    const VSettingsTraces& traces)
{
    sensorTracePositions.SetNumberOfItems(0);
    sensorTraceVectors.SetNumberOfItems(0);
    sensorTraceTriads.SetNumberOfItems(0);

    //bool showVectors, bool showTriads, bool showPast, bool showFuture, bool showCurrent

    if (mbsNumber >= 0 && mbsNumber < NumberOFMainSystemsBacklink())
    {
		SystemAccessGuard systemAccess(*GetMainSystemBacklink(mbsNumber)->GetCSystem().GetPostProcessData(), false); //the sensors stay (#3239)
		const CSystem& cSystem = GetMainSystemBacklink(mbsNumber)->GetCSystem();
        Real time = cSystem.GetSystemData().GetCData().GetVisualization().GetTime();
        if (positionSensorIndex >= 0 && positionSensorIndex < cSystem.GetSystemData().GetCSensors().NumberOfItems())
        {
            const CSensor& sensor = *cSystem.GetSystemData().GetCSensors()[positionSensorIndex];
            //a listed sensor of any type is drawn if its rows have 3 values, e.g. a SensorUserFunction (#4135);
            //without a list, the Position sensors only
            bool isListed = traces.listOfPositionSensors.NumberOfItems() != 0;
            if (isListed || EXUstd::IsOfType(sensor.GetOutputVariableType(), OutputVariableType::Position))
            {
                sensor.LockInternalStorage(); //the solver appends rows while this thread reads them (#3237)
                const ResizableMatrix& data = sensor.GetInternalStorage();
                if (data.NumberOfRows() > 0 and data.NumberOfColumns() == 4) //must be position compatible data
                {
                    for (Index i = 0; i < data.NumberOfRows(); i++)
                    {
						if (UseTraceData(traces, data, time, i))
                        {
                            Vector3D v({ data(i,1), data(i,2), data(i,3) }); //time not used
                            sensorTracePositions.Append(v);
                        }
                    }
                }
                sensor.ReleaseInternalStorage();

                if (traces.showVectors && vectorSensorIndex >= 0 && vectorSensorIndex < cSystem.GetSystemData().GetCSensors().NumberOfItems())
                {
                    const CSensor& vectorSensor = *cSystem.GetSystemData().GetCSensors()[vectorSensorIndex];
                    vectorSensor.LockInternalStorage();
                    const ResizableMatrix& data = vectorSensor.GetInternalStorage();
                    if (data.NumberOfRows() > 0 && data.NumberOfColumns() == 4) //must be Vector3D data
                    {
                        for (Index i = 0; i < data.NumberOfRows(); i++)
                        {
							if (UseTraceData(traces, data, time, i))
                            {
                                Vector3D v({ data(i,1), data(i,2), data(i,3) }); //time not used
                                sensorTraceVectors.Append(v);
                            }
                        }
                    }
                    vectorSensor.ReleaseInternalStorage();
                }
                if (traces.showTriads && triadSensorIndex >= 0 && triadSensorIndex < cSystem.GetSystemData().GetCSensors().NumberOfItems())
                {
                    //std::cout << "A," << GetOutputVariableTypeString(triadSensor.GetOutputVariableType()) << ";\n";
                    const CSensor& triadSensor = *cSystem.GetSystemData().GetCSensors()[triadSensorIndex];
                    bool isRotationMatrix = EXUstd::IsOfType(triadSensor.GetOutputVariableType(), OutputVariableType::RotationMatrix); //before the lock, as it may raise
                    triadSensor.LockInternalStorage();
                    const ResizableMatrix& data = triadSensor.GetInternalStorage();
                    if (data.NumberOfRows() > 0 && data.NumberOfColumns() == 10 && isRotationMatrix) //must be Matrix3D data
                    {
                        for (Index i = 0; i < data.NumberOfRows(); i++)
                        {
							if (UseTraceData(traces, data, time, i))
							{
                                Matrix3D m(3, 3, { data(i,1), data(i,2), data(i,3),
                                data(i,4), data(i,5), data(i,6),
                                data(i,7), data(i,8), data(i,9) }); //time not used
                                sensorTraceTriads.Append(m);
                                //std::cout << "out";
                            }
                        }
                    }
                    triadSensor.ReleaseInternalStorage();
                }
            }
        }
        if (positionSensorIndex < cSystem.GetSystemData().GetCSensors().NumberOfItems()-1)
        {
            return true;
        }
    }
    return false;
}

//! REMOVE: get backlink of ith main system (0 if not existing), temporary for selection
MainSystem* VisualizationSystemContainer::GetMainSystemBacklink(Index iSystem)
{
	if (iSystem < visualizationSystems.NumberOfItems())
	{
		return visualizationSystems[iSystem]->GetMainSystemBacklink();
	}
	else
	{
		return nullptr;
	}
}

Index VisualizationSystemContainer::NumberOFMainSystemsBacklink() const
{
	return visualizationSystems.NumberOfItems();
}


//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//! read numbers given flat or as rows - a list, a list of lists, a 1D or 2D numpy array - into a flat vector; false if
//! the value is none of these or ragged (#2709)
template<typename T>
static bool PyReadNumbers(const py::object& value, std::vector<T>& values)
{
	if (!EPyUtils::IsPyTypeListOrArray(value)) { return false; }
	auto array = py::array_t<T, py::array::c_style | py::array::forcecast>::ensure(value);
	if (!array) { return false; }
	values.assign(array.data(), array.data() + array.size());
	return true;
}

//the item whose graphics data is read, and the entry of its list that is read (#2304); one Python call at a time
static STDstring graphicsDataContext;
static Index graphicsDataEntry = -1;

GraphicsDataContext::GraphicsDataContext(const STDstring& context) : previous(graphicsDataContext) { graphicsDataContext = context; }
GraphicsDataContext::~GraphicsDataContext() { graphicsDataContext = previous; }

//! an error in graphics data, with the item and the entry of the list it is in
static void GraphicsDataError(const STDstring& message, PyErrorType errorType)
{
	STDstring where = graphicsDataContext;
	if (graphicsDataEntry >= 0) { where += (where.empty() ? "" : ", ") + STDstring("graphicsData[") + EXUstd::ToString(graphicsDataEntry) + "]"; }
	PyError((where.empty() ? STDstring() : where + ": ") + message, errorType);
}

//! false if a point of the graphics data is not-a-number or infinite (#2305)
static bool GraphicsPointsAreFinite(const std::vector<float>& values)
{
	for (float value : values) { if (!std::isfinite(value)) { return false; } }
	return true;
}

//! the value of the graphics data in the dictionary of an item got without addGraphicsData
static const char* graphicsDataNotRequested = "<not requested>";

//! the graphics data of GetObject without addGraphicsData, [{'graphicsData': '<not requested>'}], in place of the
//! graphics data; given back to ModifyObject or SetObjectParameter, it keeps the graphics data of the item (#4081)
static py::list GraphicsDataPlaceholder()
{
	py::dict d;
	d["graphicsData"] = std::string(graphicsDataNotRequested);
	py::list list;
	list.append(d);
	return list;
}

//! true for the placeholder of GraphicsDataPlaceholder()
static bool IsGraphicsDataPlaceholder(const py::object& object)
{
	if (!py::isinstance<py::list>(object)) { return false; }
	const py::list list = py::reinterpret_borrow<py::list>(object);
	if (list.size() != 1 || !py::isinstance<py::dict>(list[0])) { return false; }
	const py::dict d = py::reinterpret_borrow<py::dict>(list[0]);
	return d.size() == 1 && d.contains("graphicsData") && py::isinstance<py::str>(d["graphicsData"])
		&& py::cast<std::string>(d["graphicsData"]) == graphicsDataNotRequested;
}

//! object graphics data for ground objects, rigid bodies and mass points
bool PyWriteBodyGraphicsDataList(const py::dict& d, const char* item, BodyGraphicsData& data)
{
	if (d.contains(item) && IsGraphicsDataPlaceholder(d[item])) { return true; } //keeps the graphics data
	data.FlushData(); //this is the body data, which cannot be filled incrementally; a new mesh if the item has one
	if (d.contains(item))
	{
		GenericExceptionHandling([&]
		{
			py::object other = d[item]; //this is necessary to make isinstance work
			return PyWriteBodyGraphicsDataList(other, data, false);
		}, "Exception raised when writing BodyGraphicsData: check format");

	}//if "GraphicsData" does not exist, no error is displayed
	return true;
}
//! python function to read BodyGraphicsData from py::object, which must be a list of graphicsData dictionaries
bool PyWriteBodyGraphicsDataList(const py::object object, BodyGraphicsData& bodyData, bool eraseData, bool transient)
{
	graphicsDataEntry = -1;
	if (IsGraphicsDataPlaceholder(object)) { return true; } //keeps the graphics data
	GraphicsMesh& data = bodyData.BeginBuild(transient); //always anew: the mesh of a body is immutable (#4179)
	struct FinishBuild { BodyGraphicsData& bodyData; ~FinishBuild() { bodyData.FinishBuild(); } } finishBuild{ bodyData }; //on every return

	if (EPyUtils::IsPyTypeListOrArray(object)) //must be a list of graphicsData dictionaries
	{
		py::list list = (py::list)(object);

		graphicsDataEntry = -1;
		for (auto graphicsItem : list)
		{
			graphicsDataEntry++;
			//now read out dictionaries, containing graphics structures:
			//{'type':'Line', 'color':[1,0,0,1], 'data':[x1,y1,z1, x2,y2,z2, ...]}
			//{'type':'Circle', 'color':[1,0,0,1], 'radius': r, 'position': [x,y,z], 'normal': [x,y,z]}
			//{'type':'Text', 'color':[1,0,0,1], 'text':"sample text", 'position':[x,y,z]}
			//{'type':'TriangleList', ...}

			if (py::isinstance<py::dict>(graphicsItem)) //must be a dictionary of graphicsData
			{
				const py::dict& gDict = (py::dict&)graphicsItem;
				if (gDict.contains("type"))
				{
					py::object pyType = gDict["type"]; //this is necessary to make isinstance work
					if (py::isinstance<py::str>(pyType))
					{
						std::string pyTypeStr = py::cast<std::string>(pyType); //! read out dictionary and cast to C++ type

						//add lines, circles, text, and triangles ....
						if (pyTypeStr == "Line")
						{

							GLLine line; line.itemID = -1;
							line.color1 = line.color2 = EXUvis::defaultColorFloat4;
							if (gDict.contains("color"))
							{
								py::object gColor = gDict["color"]; //this is necessary to make isinstance work
								if (EPyUtils::IsPyTypeListOrArray(gColor)) 
								{
									std::vector<float> stdColorList; //flat, or as rows (#2709)
									if (!PyReadNumbers(gColor, stdColorList)) { GraphicsDataError("GraphicsData: expected a list or numpy array of numbers, flat or as rows", PyErrorType::valueError); return false; }

									if (stdColorList.size() == 4)
									{
										line.color1 = line.color2 = Float4(stdColorList);
									}
									else { GraphicsDataError("GraphicsData Line: color must be a float list or numpy array with 4 components", PyErrorType::valueError); return false; }
								}
								else { GraphicsDataError("GraphicsData Line: color must be a float list or numpy array with 4 components", PyErrorType::valueError); return false; }
							}
							if (gDict.contains("data"))
							{
								py::object gData = gDict["data"]; //this is necessary to make isinstance work
								if (EPyUtils::IsPyTypeListOrArray(gData)) 
								{
									std::vector<float> gd; //flat, or as rows (#2709)
									if (!PyReadNumbers(gData, gd)) { GraphicsDataError("GraphicsData: expected a list or numpy array of numbers, flat or as rows", PyErrorType::valueError); return false; }

									Index n = (Index)gd.size() / 3;
									if (n * 3 != (Index)gd.size() || n < 2)
									{
										GraphicsDataError("GraphicsData Line: data must be a float list or numpy array with exactly 3*n components and n > 1", PyErrorType::valueError); return false;
									}
									if (!GraphicsPointsAreFinite(gd)) { GraphicsDataError("GraphicsData Line: data contains not-a-number (nan) or infinity", PyErrorType::valueError); return false; }

									for (Index k = 1; k < n; k++)
									{
										line.point1 = Float3({ gd[3 * (k - 1)],gd[3 * (k - 1) + 1] ,gd[3 * (k - 1) + 2] });
										line.point2 = Float3({ gd[3 * k],gd[3 * k + 1] ,gd[3 * k + 2] });
										data.glLines.Append(line);
									}
								}
								else { GraphicsDataError("GraphicsData Line: data must be a float list or numpy array with 3*n components", PyErrorType::valueError); return false; }

							}
							else { GraphicsDataError("GraphicsData Line: must contain 'data' with (x1,y1,z1,...) line coordinates ", PyErrorType::valueError); return false; }
						} //+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
						else if (pyTypeStr == "Lines")
						{
							//shape 'linear' (the default): 2 points per line; 'quadratic': 3, the end points and then the mid node (#2709)
							Index nPointsPerLine = 2;
							if (gDict.contains("shape"))
							{
								STDstring shape = py::cast<std::string>(gDict["shape"]);
								if (shape == "quadratic") { nPointsPerLine = 3; }
								else if (shape != "linear")
								{
									GraphicsDataError("GraphicsData Lines: shape must be 'linear' or 'quadratic', but got '" + shape + "'", PyErrorType::valueError); return false;
								}
							}
							STDstring perLine = EXUstd::ToString(nPointsPerLine);

							std::vector<float> stdPointsList;
							std::vector<float> stdColorsList;
							if (!gDict.contains("points"))
							{
								GraphicsDataError("GraphicsData Lines: must contain 'points', " + perLine + " points per line", PyErrorType::valueError); return false;
							}
							if (!PyReadNumbers(gDict["points"], stdPointsList))
							{
								GraphicsDataError("GraphicsData Lines: points must be a float list or numpy array, with rows of 3 floats or flat", PyErrorType::valueError); return false;
							}
							Index nLines = (Index)stdPointsList.size() / (3 * nPointsPerLine);
							if (nLines * 3 * nPointsPerLine != (Index)stdPointsList.size() || nLines < 1)
							{
								GraphicsDataError("GraphicsData Lines: for n lines, points must contain " + perLine + "*n points of 3 floats, n > 0", PyErrorType::valueError); return false;
							}
							if (!GraphicsPointsAreFinite(stdPointsList)) { GraphicsDataError("GraphicsData Lines: points contain not-a-number (nan) or infinity", PyErrorType::valueError); return false; }

							if (!gDict.contains("colors"))
							{
								GraphicsDataError("GraphicsData Lines: must contain 'colors', 4 floats per point", PyErrorType::valueError); return false;
							}
							if (!PyReadNumbers(gDict["colors"], stdColorsList) || (Index)stdColorsList.size() != nLines * nPointsPerLine * 4)
							{
								GraphicsDataError("GraphicsData Lines: for n lines, colors must contain " + perLine + "*n colors of 4 floats, with rows of 4 floats or flat", PyErrorType::valueError); return false;
							}

							auto Point = [&stdPointsList](Index i) { return Float3({ stdPointsList[3 * i], stdPointsList[3 * i + 1], stdPointsList[3 * i + 2] }); };
							auto Color = [&stdColorsList](Index i) { return Float4({ stdColorsList[4 * i], stdColorsList[4 * i + 1], stdColorsList[4 * i + 2], stdColorsList[4 * i + 3] }); };
							if (nPointsPerLine == 2)
							{
								GLLine line; line.itemID = -1;
								for (Index k = 0; k < nLines; k++)
								{
									line.point1 = Point(2 * k);
									line.point2 = Point(2 * k + 1);
									line.color1 = Color(2 * k);
									line.color2 = Color(2 * k + 1);
									data.glLines.Append(line);
								}
							}
							else
							{
								GLLine3 line; line.itemID = -1;
								for (Index k = 0; k < nLines; k++)
								{
									for (Index j = 0; j < 3; j++)
									{
										line.points[j] = Point(3 * k + j);
										line.colors[j] = Color(3 * k + j);
									}
									data.glLines3.Append(line);
								}
							}

						} //+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
						else if (pyTypeStr == "Circle")
						{
							GLCircleXY circle; circle.itemID = -1;
							circle.color = EXUvis::defaultColorFloat4;
							circle.numberOfSegments = 0; //use default

							if (gDict.contains("color"))
							{
								py::object gColor = gDict["color"]; //this is necessary to make isinstance work
								if (EPyUtils::IsPyTypeListOrArray(gColor)) 
								{
									std::vector<float> stdColorList; //flat, or as rows (#2709)
									if (!PyReadNumbers(gColor, stdColorList)) { GraphicsDataError("GraphicsData: expected a list or numpy array of numbers, flat or as rows", PyErrorType::valueError); return false; }

									if (stdColorList.size() == 4)
									{
										circle.color = Float4(stdColorList);
									}
									else { GraphicsDataError("GraphicsData Circle: color must be a float list or numpy array with 4 components", PyErrorType::valueError); return false; }
								}
								else { GraphicsDataError("GraphicsData Circle: color must be a float list or numpy array with 4 components", PyErrorType::valueError); return false; }
							}

							if (gDict.contains("radius"))
							{
								py::object gData = gDict["radius"]; //this is necessary to make isinstance work
								if (py::isinstance<py::float_>(gData) || py::isinstance<py::int_>(gData)) //must be a scalar value
								{
									circle.radius = (py::float_)(gData);
									if (!std::isfinite(circle.radius)) { GraphicsDataError("GraphicsData Circle: radius is not-a-number (nan) or infinity", PyErrorType::valueError); return false; }
								}
								else { GraphicsDataError("GraphicsData Circle: radius must be a scalar value", PyErrorType::valueError); return false; }

							}
							else { GraphicsDataError("GraphicsData Circle: must contain 'radius'", PyErrorType::valueError); return false; }

							if (gDict.contains("position"))
							{
								py::object gData = gDict["position"]; //this is necessary to make isinstance work
								if (EPyUtils::IsPyTypeListOrArray(gData))  //must be a list of 3 coordinates
								{
									std::vector<float> gd; //flat, or as rows (#2709)
									if (!PyReadNumbers(gData, gd)) { GraphicsDataError("GraphicsData: expected a list or numpy array of numbers, flat or as rows", PyErrorType::valueError); return false; }

									if (gd.size() != 3)
									{
										GraphicsDataError("GraphicsData Circle: position must be a float list or numpy array with 3 components", PyErrorType::valueError); return false;
									}

									circle.point = Float3(gd);
									if (circle.point.HasInvalid()) { GraphicsDataError("GraphicsData Circle: position contains not-a-number (nan) or infinity", PyErrorType::valueError); return false; }
								}
								else { GraphicsDataError("GraphicsData Circle: position must be a float list or numpy array with 3 components", PyErrorType::valueError); return false; }

							}
							else { GraphicsDataError("GraphicsData Circle: must contain 'position'", PyErrorType::valueError); return false; }

							data.glCirclesXY.Append(circle);

						} //+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
						else if (pyTypeStr == "Text")
						{
							GLText text;
							text.color = EXUvis::defaultColorFloat4;
							text.offsetX = 0.f;
							text.offsetY = 0.f;
							text.fontSize = 0; //indicates to use default size

							if (gDict.contains("fontSize"))
							{
								py::object gData = gDict["fontSize"]; 
								if (EPyUtils::IsPyTypeScalar(gData)) //must be a scalar value
								{
									text.fontSize = (py::float_)(gData);
								}
								else { GraphicsDataError("GraphicsData Text: 'fontSize' must be of type float or int", PyErrorType::typeError); return false; }
							}

							if (gDict.contains("offset"))
							{
								py::object gData = gDict["offset"];
								if (EPyUtils::IsPyTypeListOrArray(gData))
								{
									std::vector<float> stdOffsetList; //flat, or as rows (#2709)
									if (!PyReadNumbers(gData, stdOffsetList)) { GraphicsDataError("GraphicsData: expected a list or numpy array of numbers, flat or as rows", PyErrorType::valueError); return false; }

									if (stdOffsetList.size() == 2)
									{
										text.offsetX = stdOffsetList[0];
										text.offsetY = stdOffsetList[1];
									}
									else { GraphicsDataError("GraphicsData Text: offset must be a float list or numpy array with 2 components", PyErrorType::valueError); return false; }
								}
								else { GraphicsDataError("GraphicsData Text: offset must be a float list or numpy array with 2 components", PyErrorType::valueError); return false; }
							}

							if (gDict.contains("color"))
							{
								py::object gColor = gDict["color"]; //this is necessary to make isinstance work
								if (EPyUtils::IsPyTypeListOrArray(gColor)) 
								{
									std::vector<float> stdColorList; //flat, or as rows (#2709)
									if (!PyReadNumbers(gColor, stdColorList)) { GraphicsDataError("GraphicsData: expected a list or numpy array of numbers, flat or as rows", PyErrorType::valueError); return false; }

									if (stdColorList.size() == 4)
									{
										text.color = Float4(stdColorList);
									}
									else { GraphicsDataError("GraphicsData Text: color must be a float list or numpy array with 4 components", PyErrorType::valueError); return false; }
								}
								else { GraphicsDataError("GraphicsData Text: color must be a float list or numpy array with 4 components", PyErrorType::valueError); return false; }
							}

							if (gDict.contains("position"))
							{
								py::object gData = gDict["position"]; //this is necessary to make isinstance work
								if (EPyUtils::IsPyTypeListOrArray(gData))  //must be a list of 3 coordinates
								{
									std::vector<float> gd; //flat, or as rows (#2709)
									if (!PyReadNumbers(gData, gd)) { GraphicsDataError("GraphicsData: expected a list or numpy array of numbers, flat or as rows", PyErrorType::valueError); return false; }

									if (gd.size() != 3)
									{
										GraphicsDataError("GraphicsData Text: position must be a float list or numpy array with 3 components", PyErrorType::valueError); return false;
									}

									text.point = Float3(gd);
									if (text.point.HasInvalid()) { GraphicsDataError("GraphicsData Text: position contains not-a-number (nan) or infinity", PyErrorType::valueError); return false; }

								}
								else { GraphicsDataError("GraphicsData Text: position must be a float list or numpy array with 3 components", PyErrorType::valueError); return false; }
							}
							else { GraphicsDataError("GraphicsData Text: must contain 'position'", PyErrorType::valueError); return false; }

							if (gDict.contains("text"))
							{
								py::object gData = gDict["text"]; //this is necessary to make isinstance work
								if (py::isinstance<py::str>(gData)) //must be a scalar value
								{
									std::string gText = (py::str)(gData);
									text.textOffset = data.textArena.Add(gText);

									data.glTexts.Append(text);
								}
								else { GraphicsDataError("GraphicsData Text: 'text' must be of type string", PyErrorType::typeError); return false; }

							}
							else { GraphicsDataError("GraphicsData Text: must contain 'text' providing a string", PyErrorType::valueError); return false; }

						} //end Text ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
						else if (pyTypeStr == "Spheres")
						{
							//{'type':'Spheres', 'points':[x0,y0,z0, ...], 'radii':[r0, ...] or r, 'colors':[R0,G0,B0,A0, ...] or [R,G,B,A],
							// 'resolution': nTiles} (#2709)
							if (!gDict.contains("points")) { GraphicsDataError("GraphicsData Spheres: must contain 'points' with 3*n coordinates of the centers", PyErrorType::valueError); return false; }
							std::vector<float> points;
							if (!PyReadNumbers(gDict["points"], points)) { GraphicsDataError("GraphicsData Spheres: 'points' must be a list or numpy array, with rows of 3 floats or flat", PyErrorType::valueError); return false; }
							Index n = (Index)points.size() / 3;
							if (n * 3 != (Index)points.size()) { GraphicsDataError("GraphicsData Spheres: 'points' must have 3*n components", PyErrorType::valueError); return false; }

							std::vector<float> radii(1, 0.1f);
							if (gDict.contains("radii"))
							{
								py::object gRadii = gDict["radii"];
								if (py::isinstance<py::float_>(gRadii) || py::isinstance<py::int_>(gRadii)) { radii[0] = py::cast<float>(gRadii); }
								else if (!PyReadNumbers(gRadii, radii)) { GraphicsDataError("GraphicsData Spheres: 'radii' must be a float or a list or numpy array of floats", PyErrorType::valueError); return false; }
							}
							if (radii.size() != 1 && (Index)radii.size() != n) { GraphicsDataError("GraphicsData Spheres: 'radii' must be one value or one per point", PyErrorType::valueError); return false; }

							std::vector<float> colors({ EXUvis::defaultColorFloat4[0], EXUvis::defaultColorFloat4[1], EXUvis::defaultColorFloat4[2], EXUvis::defaultColorFloat4[3] });
							if (gDict.contains("colors") && !PyReadNumbers(gDict["colors"], colors))
							{
								GraphicsDataError("GraphicsData Spheres: 'colors' must be a list or numpy array, with rows of 4 floats or flat", PyErrorType::valueError); return false;
							}
							if (colors.size() != 4 && (Index)colors.size() != 4 * n) { GraphicsDataError("GraphicsData Spheres: 'colors' must be one RGBA color or one per point", PyErrorType::valueError); return false; }

							//a resolution < 0, the default of graphics.Spheres, takes general.sphereTiling when drawn (#2877)
							Index resolution = glSphereResolutionFromSettings;
							if (gDict.contains("resolution") && py::cast<Index>(gDict["resolution"]) >= 0)
							{
								resolution = TilingToBitResolution(EXUstd::Maximum(2, py::cast<Index>(gDict["resolution"])));
							}

							for (Index i = 0; i < n; i++)
							{
								GLSphere sphere;
								sphere.itemID = -1;
								sphere.point = Float3({ points[3 * i], points[3 * i + 1], points[3 * i + 2] });
								if (sphere.point.HasInvalid()) { GraphicsDataError("GraphicsData Spheres: 'points' contain not-a-number (nan) or infinity", PyErrorType::valueError); return false; }
								sphere.radius = radii.size() == 1 ? radii[0] : radii[i];
								if (!std::isfinite(sphere.radius)) { GraphicsDataError("GraphicsData Spheres: 'radii' contain not-a-number (nan) or infinity", PyErrorType::valueError); return false; }
								Index c = colors.size() == 4 ? 0 : 4 * i;
								sphere.color = Float4({ colors[c], colors[c + 1], colors[c + 2], colors[c + 3] });
								sphere.resolution = resolution;
								data.glSpheres.Append(sphere);
							}
						} //+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
						else if (pyTypeStr == "TriangleList")
						{
							//dataTriangleList = { 'type':'TriangleList', 
							//'points' : [x0,y0,z0, x1,y1,z1, ...],
							//'colors' : [R0,G0,B0,A0, R1,G2,B1,A1, ...],
							//'normals' : [n0x,n0y,n0z, ...],
							//'triangles' : [T0point0, T0point1, T0point2, ...] }

							ResizableArray<Float3> points; //temporary data, used during evaluation of data
							ResizableArray<Float3> normals; //temporary data, used during evaluation of data (must be size of points)
							ResizableArray<Float4> colors; //temporary data, used during evaluation of data (must be size of points)

							if (gDict.contains("points"))
							{
								py::object gDictList = gDict["points"]; //this is necessary to make isinstance work
								if (EPyUtils::IsPyTypeListOrArray(gDictList)) 
								{
									std::vector<float> stdGList; //flat, or as rows (#2709)
									if (!PyReadNumbers(gDictList, stdGList)) { GraphicsDataError("GraphicsData: expected a list or numpy array of numbers, flat or as rows", PyErrorType::valueError); return false; }

									if ((stdGList.size() % 3) == 0)
									{
										Index n = (Index)stdGList.size() / 3;
										points.SetNumberOfItems(n);
										for (Index i = 0; i < n; i++)
										{
											points[i] = Float3({ stdGList[i * 3],stdGList[i * 3 + 1],stdGList[i * 3 + 2] });
											if (points[i].HasInvalid()) { GraphicsDataError("GraphicsData::TriangleList::points contain not-a-number (nan) or infinity", PyErrorType::valueError); return false; }
											//pout << "p" << i << " = " << points[i] << "\n";
										}
									}
									else { GraphicsDataError("GraphicsData::TriangleList::points must be a float list or numpy array with 3*n components, n being the number of points", PyErrorType::valueError); return false; }
								}
								else { GraphicsDataError("GraphicsData::TriangleList::points must be a float list or numpy array", PyErrorType::valueError); return false; }
							}
							else
							{
								GraphicsDataError("GraphicsData::TriangleList must contain 'points' being a float list or numpy array with n*(x,y,z)-components, n being the number of points", PyErrorType::valueError);
							}

							if (gDict.contains("colors"))
							{
								py::object gDictList = gDict["colors"]; //this is necessary to make isinstance work
								if (EPyUtils::IsPyTypeListOrArray(gDictList)) 
								{
									std::vector<float> stdGList; //flat, or as rows (#2709)
									if (!PyReadNumbers(gDictList, stdGList)) { GraphicsDataError("GraphicsData: expected a list or numpy array of numbers, flat or as rows", PyErrorType::valueError); return false; }

									if ((stdGList.size() % 4) == 0 && (int)(stdGList.size() / 4) == points.NumberOfItems())
									{
										Index n = (Index)stdGList.size() / 4;
										colors.SetNumberOfItems(n);
										for (Index i = 0; i < n; i++)
										{
											colors[i] = Float4({ stdGList[i * 4], stdGList[i * 4 + 1], stdGList[i * 4 + 2], stdGList[i * 4 + 3] });
										}
									}
									else { GraphicsDataError("GraphicsData::TriangleList::colors must be a float list or numpy array with 4*n components (R,G,B,A), n being the identical to the number of points", PyErrorType::valueError); return false; }
								}
								else { GraphicsDataError("GraphicsData::TriangleList::colors must be a float list or numpy array", PyErrorType::valueError); return false; }
							}
							else
							{   //set default color
								colors.SetNumberOfItems(points.NumberOfItems());
								for (auto& color : colors) { color = EXUvis::defaultColorBlue4; }
							}

							bool normalsDefined = true;
							if (gDict.contains("normals"))
							{
								py::object gDictList = gDict["normals"]; //this is necessary to make isinstance work
								if (EPyUtils::IsPyTypeListOrArray(gDictList)) 
								{
									std::vector<float> stdGList; //flat, or as rows (#2709)
									if (!PyReadNumbers(gDictList, stdGList)) { GraphicsDataError("GraphicsData: expected a list or numpy array of numbers, flat or as rows", PyErrorType::valueError); return false; }

									if ((stdGList.size() % 3) == 0 && (int)(stdGList.size() / 3) == points.NumberOfItems())
									{
										Index n = (Index)stdGList.size() / 3;
										normals.SetNumberOfItems(n);
										for (Index i = 0; i < n; i++)
										{
											normals[i] = Float3({ stdGList[i * 3],stdGList[i * 3 + 1],stdGList[i * 3 + 2] });
										}
									}
									else { GraphicsDataError("GraphicsData::TriangleList::normals must be a float list or numpy array with 3*n components (nx,ny,nz), n being the identical to the number of points", PyErrorType::valueError); return false; }
								}
								else { GraphicsDataError("GraphicsData::TriangleList::normals must be a float list or numpy array", PyErrorType::valueError); return false; }
							}
							else
							{   //set default normal
								normals.SetNumberOfItems(points.NumberOfItems());
								for (auto& normal : normals) { normal = Float3({ 0,0,0 }); }
								normalsDefined = false;
							}

							//a texture of the TextureStore by name, and the texture coordinates (u, v) per point (#3030)
							Index textureID = -1;
							std::vector<float> textureCoordinates;
							if (gDict.contains("texture"))
							{
								py::object gTexture = gDict["texture"];
								if (!py::isinstance<py::str>(gTexture)) { GraphicsDataError("GraphicsData::TriangleList::texture must be the name of a texture, as a string", PyErrorType::typeError); return false; }
								STDstring name = py::cast<STDstring>(gTexture);
								textureID = textureStore.GetID(name);
								if (textureID == -1) { GraphicsDataError("GraphicsData::TriangleList::texture: there is no texture named '" + name + "'; add it with SC.renderer.AddTexture(...) before the graphics data that uses it", PyErrorType::valueError); return false; }
								if (!gDict.contains("textureCoordinates")) { GraphicsDataError("GraphicsData::TriangleList::texture needs 'textureCoordinates', the coordinates (u, v) of every point in the texture", PyErrorType::valueError); return false; }
								if (!PyReadNumbers(gDict["textureCoordinates"], textureCoordinates)) { GraphicsDataError("GraphicsData::TriangleList::textureCoordinates must be a list or numpy array of numbers, flat or as rows (u, v)", PyErrorType::valueError); return false; }
								if ((Index)textureCoordinates.size() != 2 * points.NumberOfItems()) { GraphicsDataError("GraphicsData::TriangleList::textureCoordinates must have 2*n components (u, v), n being the number of points, but has " + EXUstd::ToString((Index)textureCoordinates.size()), PyErrorType::valueError); return false; }
								for (float value : textureCoordinates) //nan: the point has none, its triangles are drawn without the texture (#3031)
								{
									if (std::isinf(value)) { GraphicsDataError("GraphicsData::TriangleList::textureCoordinates contain infinity", PyErrorType::valueError); return false; }
								}
							}
							else if (gDict.contains("textureCoordinates")) { GraphicsDataError("GraphicsData::TriangleList::textureCoordinates are given without 'texture', the name of the texture", PyErrorType::valueError); return false; }
							GLTexturedTriangle texturedTrig;
							texturedTrig.textureID = textureID;
							auto TextureCoordinate = [&textureCoordinates](Index point) { return Float2({ textureCoordinates[point * 2], textureCoordinates[point * 2 + 1] }); };
							auto HasTextureCoordinates = [&textureCoordinates](Index point) { return !std::isnan(textureCoordinates[point * 2]) && !std::isnan(textureCoordinates[point * 2 + 1]); };

							if (gDict.contains("triangles"))
							{
								py::object gDictList = gDict["triangles"]; //this is necessary to make isinstance work
								if (EPyUtils::IsPyTypeListOrArray(gDictList)) 
								{
									std::vector<Index> stdGList; //flat, or as rows (#2709)
									if (!PyReadNumbers(gDictList, stdGList)) { GraphicsDataError("GraphicsData: expected a list or numpy array of numbers, flat or as rows", PyErrorType::valueError); return false; }

									if ((stdGList.size() % 3) == 0)
									{
										Index n = (Index)stdGList.size() / 3;
										Index np = points.NumberOfItems();
										GLTriangle trig;
										trig.isFiniteElement = false;
										for (Index i = 0; i < n; i++)
										{
											Index3 pointInd = Index3({ stdGList[i * 3], stdGList[i * 3 + 1], stdGList[i * 3 + 2] });
											for (Index j = 0; j < 3; j++)
											{
												Index ind = pointInd[j];
												if (EXUstd::IndexIsInRange(ind, 0, np))
												{
													trig.points[j] = points[ind];
													trig.normals[j] = normals[ind];
													trig.colors[j] = colors[ind];
												}
												else
												{
													GraphicsDataError(STDstring("GraphicsData::TriangleList::triangles: point indices need to be in range [0, points.size()-1], but got index: ") + EXUstd::ToString(ind), PyErrorType::indexError); return false;
												}
											}
											if (!normalsDefined)
											{
												EXUvis::ComputeTriangleNormals(trig.points, trig.normals);
												//Float3 v1 = trig.points[1] - trig.points[0];
												//Float3 v2 = trig.points[2] - trig.points[0];
												//Float3 n = v1.CrossProduct(v2); //@todo: need to check correct outward normal direction in openGL
												//float len = n.GetL2Norm();
												//if (len != 0.f) { n *= 1.f/len; }
												//trig.normals[0] = n;
												//trig.normals[1] = n;
												//trig.normals[2] = n;
											}
											if (textureID == -1 || !(HasTextureCoordinates(pointInd[0]) && HasTextureCoordinates(pointInd[1]) && HasTextureCoordinates(pointInd[2])))
											{
												data.glTriangles.Append(trig);
											}
											else
											{
												(GLTriangle&)texturedTrig = trig;
												for (Index j = 0; j < 3; j++) { texturedTrig.textureCoordinates[j] = TextureCoordinate(pointInd[j]); }
												data.glTexturedTriangles.Append(texturedTrig);
											}
											//pout << "trig" << i << " = " << trig.points[0] << "," << trig.points[0] << "," << trig.points[0] << "\n";
										}
									}
									else { GraphicsDataError("GraphicsData::TriangleList::triangles must be a float list or numpy array with 3*n components, n being the number of triangles", PyErrorType::valueError); return false; }
								}
								else { GraphicsDataError("GraphicsData::TriangleList::triangles must be a float list or numpy array", PyErrorType::valueError); return false; }
							}
							else if (!gDict.contains("triangles6"))
							{
								GraphicsDataError("GraphicsData::TriangleList must contain 'triangles' being a float list or numpy array with n*(point0,point1,point2)-components, n being the number of triangles; point0, point1, point2 ... point indices of one triangle; or 'triangles6' with 6 indices per triangle", PyErrorType::valueError);
							}

							if (gDict.contains("triangles6")) //6-node quadratic triangles: corners counter-clockwise, then the mid-side nodes 01, 12, 20 (#2709)
							{
								std::vector<Index> indices;
								if (!PyReadNumbers(gDict["triangles6"], indices)) { GraphicsDataError("GraphicsData::TriangleList::triangles6 must be a list or numpy array, with rows of 6 indices or flat", PyErrorType::valueError); return false; }
								if ((indices.size() % 6) != 0) { GraphicsDataError("GraphicsData::TriangleList::triangles6 must be an int list or numpy array with 6*n components, n being the number of triangles", PyErrorType::valueError); return false; }
								Index np = points.NumberOfItems();
								GLTriangle6 trig6;
								trig6.itemID = -1;
								trig6.isFiniteElement = false;
								trig6.hasNormals = false;
								Index nTrigs6 = (Index)indices.size() / 6;
								for (Index ind : indices)
								{
									if (!EXUstd::IndexIsInRange(ind, 0, np)) { GraphicsDataError(STDstring("GraphicsData::TriangleList::triangles6: point indices need to be in range [0, points.size()-1], but got index: ") + EXUstd::ToString(ind), PyErrorType::indexError); return false; }
								}
								//without normals: at a point the mean of the normals of the geometry of the triangles that share it, so
								//that the shading is smooth across the elements, whose geometric normals jump at their edges
								std::vector<Float3> pointNormals;
								if (!normalsDefined)
								{
									pointNormals.assign(np, Float3(0.f));
									std::array<Float3, 6> nodeNormals;
									for (Index i = 0; i < nTrigs6; i++)
									{
										for (Index j = 0; j < 6; j++) { trig6.points[j] = points[indices[i * 6 + j]]; }
										EXUvis::Triangle6NodeNormals(trig6, nodeNormals);
										for (Index j = 0; j < 6; j++) { pointNormals[indices[i * 6 + j]] += nodeNormals[j]; }
									}
									for (Float3& normal : pointNormals) { normal.NormalizeSafe(); }
								}
								trig6.hasNormals = true;
								for (Index i = 0; i < nTrigs6; i++)
								{
									for (Index j = 0; j < 6; j++)
									{
										Index ind = indices[i * 6 + j];
										trig6.points[j] = points[ind];
										trig6.normals[j] = normalsDefined ? normals[ind] : pointNormals[ind];
										trig6.colors[j] = colors[ind];
									}
									bool textured = textureID != -1;
									for (Index j = 0; j < 6 && textured; j++) { textured = HasTextureCoordinates(indices[i * 6 + j]); }
									if (!textured) { data.glTriangles6.Append(trig6); }
									else //textured: the four flat triangles on the 6 nodes (#3030)
									{
										texturedTrig.itemID = -1;
										texturedTrig.isFiniteElement = false;
										for (const std::array<Index, 3>& sub : { std::array<Index, 3>({ 0, 3, 5 }), std::array<Index, 3>({ 3, 1, 4 }),
											std::array<Index, 3>({ 5, 4, 2 }), std::array<Index, 3>({ 3, 4, 5 }) })
										{
											for (Index j = 0; j < 3; j++)
											{
												texturedTrig.points[j] = trig6.points[sub[j]];
												texturedTrig.normals[j] = trig6.normals[sub[j]];
												texturedTrig.colors[j] = trig6.colors[sub[j]];
												texturedTrig.textureCoordinates[j] = TextureCoordinate(indices[i * 6 + sub[j]]);
											}
											data.glTexturedTriangles.Append(texturedTrig);
										}
									}
								}
							}

							//++++++++++++++++++++++++++++++++++++++++
							//NEW: add edges:
							Float4 edgeColor({0,0,0,1});
							if (gDict.contains("edgeColor"))
							{
								py::object gColor = gDict["edgeColor"]; //this is necessary to make isinstance work
								if (EPyUtils::IsPyTypeListOrArray(gColor)) 
								{
									std::vector<float> stdColorList; //flat, or as rows (#2709)
									if (!PyReadNumbers(gColor, stdColorList)) { GraphicsDataError("GraphicsData: expected a list or numpy array of numbers, flat or as rows", PyErrorType::valueError); return false; }

									if (stdColorList.size() == 4)
									{
										edgeColor = Float4(stdColorList);
									}
									else { GraphicsDataError("GraphicsData TriangleList: edgeColor must be a float list or numpy array with 4 components", PyErrorType::valueError); return false; }
								}
								else { GraphicsDataError("GraphicsData TriangleList: edgeColor must be a float list or numpy array with 4 components", PyErrorType::valueError); return false; }
							}

							if (gDict.contains("edges"))
							{
								std::vector<int> stdEdgesList;
								Index nEdges = 0;
								py::object gData = gDict["edges"]; //this is necessary to make isinstance work
								if (EPyUtils::IsPyTypeListOrArray(gData)) 
								{
									if (!PyReadNumbers(gData, stdEdgesList)) { GraphicsDataError("GraphicsData TriangleList: 'edges' must be a list or numpy array, with rows of 2 indices or flat", PyErrorType::valueError); return false; }

									nEdges = (Index)stdEdgesList.size() / 2;

									if (nEdges * 2 != (Index)stdEdgesList.size())
									{
										GraphicsDataError("GraphicsData TriangleList: for n edges, points must be an int vector with exactly 2*n components", PyErrorType::valueError); return false;
									}
								}
								else { GraphicsDataError("GraphicsData TriangleList: 'edges' must be a list with 2*n integer values", PyErrorType::valueError); return false; }

								GLLine line; line.itemID = -1;
								line.color1 = edgeColor;
								line.color2 = edgeColor;
								for (Index k = 0; k < nEdges; k++)
								{
									line.point1 = points[stdEdgesList[2 * k]];
									line.point2 = points[stdEdgesList[2 * k+1]];
									data.glLines.Append(line);
								}
							}

							if (gDict.contains("edges3")) //quadratic edges: the end points, then the mid node (#2709)
							{
								std::vector<int> stdEdgesList;
								if (!PyReadNumbers(gDict["edges3"], stdEdgesList) || stdEdgesList.size() % 3 != 0)
								{
									GraphicsDataError("GraphicsData TriangleList: 'edges3' must be a list or numpy array with 3*n integers, flat or with rows of 3", PyErrorType::valueError); return false;
								}
								GLLine3 edge; edge.itemID = -1;
								edge.colors = { edgeColor, edgeColor, edgeColor };
								for (Index k = 0; k < (Index)stdEdgesList.size() / 3; k++)
								{
									for (Index j = 0; j < 3; j++)
									{
										Index index = stdEdgesList[3 * k + j];
										if (!EXUstd::IndexIsInRange(index, 0, points.NumberOfItems()))
										{
											GraphicsDataError("GraphicsData TriangleList: 'edges3' contains the point index " + EXUstd::ToString(index) + ", but there are " + EXUstd::ToString(points.NumberOfItems()) + " points", PyErrorType::valueError); return false;
										}
										edge.points[j] = points[index];
									}
									data.glLines3.Append(edge);
								}
							}








						} //end triangles +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
						else
						{
							GraphicsDataError(STDstring("GraphicsData type '") + pyTypeStr + "' not supported", PyErrorType::valueError);
						}
					} //if (py::isinstance<py::str>(pyType))
				} //gDict.contains("type")
				else
				{
					GraphicsDataError("GraphicsData must contain a 'type'", PyErrorType::valueError); return false;
				}
			}
		}//for-loop graphics items
		graphicsDataEntry = -1;
	}
	else 
	{ 
		GraphicsDataError("GraphicsData must be of type list: [graphicsDict1, graphicsDict2, ...]", PyErrorType::typeError); return false; 
	}
	return true;
}

////Note 2024-11-10: (std::vector<float>)v replaced by py::array_t<float>
//template<typename TVector>
//auto FloatVector2NumPy(const TVector& v)
//{
//	return (std::vector<float>)v;
//}

//! uniquely return color, point, etc. information
template<typename TVector>
py::array_t<float> FloatVector2NumPy(const TVector& v)
{
	return py::array_t<float>(v.NumberOfItems(), v.GetDataPointer()); //copy
};

template<typename TVector>
py::array_t<int> IntVector2NumPy(const TVector& v)
{
	return py::array_t<int>(v.NumberOfItems(), v.GetDataPointer()); //copy
};

//! the values as rows of the given number of columns, the form in which GraphicsData is returned (#2709)
template<typename T>
py::array_t<T> Rows2NumPy(const ResizableArray<T>& v, Index columns)
{
	py::array_t<T> rows({ (py::ssize_t)(v.NumberOfItems() / columns), (py::ssize_t)columns });
	std::copy(v.GetDataPointer(), v.GetDataPointer() + v.NumberOfItems(), rows.mutable_data()); //copy
	return rows;
};

//! python function to write BodyGraphicsData to dictionary, e.g. for testing; 
py::list PyGetBodyGraphicsDataList(const BodyGraphicsData& bodyData, bool addGraphicsData)
{
	auto list = py::list();
	const GraphicsMesh& data = bodyData.Mesh();

	if (!addGraphicsData)
	{
		return GraphicsDataPlaceholder();
	}
	else
	{
		//CHECKandTHROWstring("PyGetBodyGraphicsDataDictionary: to be implemented");
		for (const auto& item : data.glCirclesXY)
		{
			auto d = py::dict();
			d["type"] = std::string("Circle");
			d["radius"] = item.radius;
			d["color"] = FloatVector2NumPy(item.color);
			d["position"] = FloatVector2NumPy(item.point);
			list.append(d);
		}

		for (const auto& item : data.glTexts)
		{
			auto d = py::dict();
			d["type"] = std::string("Text");
			d["text"] = std::string(data.TextOf(item));
			d["color"] = FloatVector2NumPy(item.color);
			d["position"] = FloatVector2NumPy(item.point);
			list.append(d);
		}

		Index nLines = data.glLines.NumberOfItems();
		if (nLines != 0)
		{
			auto d = py::dict();
			d["type"] = std::string("Lines");

			ResizableArray<float> colors(nLines * 8);
			ResizableArray<float> points(nLines * 6);

			for (const auto& item : data.glLines)
			{
				for (Index i = 0; i < 4; i++) { colors.Append(item.color1[i]); }
				for (Index i = 0; i < 4; i++) { colors.Append(item.color2[i]); }
				for (Index i = 0; i < 3; i++) { points.Append(item.point1[i]); }
				for (Index i = 0; i < 3; i++) { points.Append(item.point2[i]); }
			}
			d["colors"] = Rows2NumPy(colors, 4);
			d["points"] = Rows2NumPy(points, 3);
			list.append(d);
		}

		Index nLines3 = data.glLines3.NumberOfItems();
		if (nLines3 != 0) //the quadratic lines (and edges3) as Lines of shape 'quadratic' (#2709)
		{
			auto d = py::dict();
			d["type"] = std::string("Lines");
			d["shape"] = std::string("quadratic");
			ResizableArray<float> colors(nLines3 * 12);
			ResizableArray<float> points(nLines3 * 9);
			for (const auto& item : data.glLines3)
			{
				for (Index j = 0; j < 3; j++)
				{
					for (Index i = 0; i < 4; i++) { colors.Append(item.colors[j][i]); }
					for (Index i = 0; i < 3; i++) { points.Append(item.points[j][i]); }
				}
			}
			d["colors"] = Rows2NumPy(colors, 4);
			d["points"] = Rows2NumPy(points, 3);
			list.append(d);
		}

		Index nSpheres = data.glSpheres.NumberOfItems();
		if (nSpheres != 0)
		{
			auto d = py::dict();
			d["type"] = std::string("Spheres");
			ResizableArray<float> points(nSpheres * 3);
			ResizableArray<float> radii(nSpheres);
			ResizableArray<float> colors(nSpheres * 4);
			for (const auto& item : data.glSpheres)
			{
				for (Index i = 0; i < 3; i++) { points.Append(item.point[i]); }
				radii.Append(item.radius);
				for (Index i = 0; i < 4; i++) { colors.Append(item.color[i]); }
			}
			d["points"] = Rows2NumPy(points, 3);
			d["radii"] = FloatVector2NumPy(radii);
			d["colors"] = Rows2NumPy(colors, 4);
			Index resolution = data.glSpheres[0].resolution;
			d["resolution"] = resolution == glSphereResolutionFromSettings ? (Index)-1 : (Index)1 << resolution; //-1: general.sphereTiling (#2877)
			list.append(d);
		}

		Index nTrigs6 = data.glTriangles6.NumberOfItems();
		if (nTrigs6 != 0) //the 6-node triangles as given, in a TriangleList of their own (#2709)
		{
			auto d = py::dict();
			d["type"] = std::string("TriangleList");
			ResizableArray<float> points(nTrigs6 * 6 * 3);
			ResizableArray<float> colors(nTrigs6 * 6 * 4);
			ResizableArray<float> normals(nTrigs6 * 6 * 3);
			ResizableArray<int> triangles6(nTrigs6 * 6);
			bool allNormals = true;
			Index cnt = 0;
			for (const auto& item : data.glTriangles6)
			{
				allNormals &= item.hasNormals;
				for (Index j = 0; j < 6; j++)
				{
					triangles6.Append(cnt++);
					for (Index i = 0; i < 4; i++) { colors.Append(item.colors[j][i]); }
					for (Index i = 0; i < 3; i++) { points.Append(item.points[j][i]); }
					for (Index i = 0; i < 3; i++) { normals.Append(item.normals[j][i]); }
				}
			}
			d["points"] = Rows2NumPy(points, 3);
			d["colors"] = Rows2NumPy(colors, 4);
			if (allNormals) { d["normals"] = Rows2NumPy(normals, 3); }
			d["triangles6"] = Rows2NumPy(triangles6, 6);
			list.append(d);
		}

		Index nTrigs = data.glTriangles.NumberOfItems();
		if (nTrigs != 0)
		{
			auto d = py::dict();
			d["type"] = std::string("TriangleList");
			ResizableArray<float>  points(nTrigs * 3 * 3);
			ResizableArray<float>  colors(nTrigs * 4 * 3);
			ResizableArray<float> normals(nTrigs * 3 * 3);
			ResizableArray<int> triangles(nTrigs * 3);

			Index cnt = 0; //counts points
			for (const auto& item : data.glTriangles)
			{
				for (Index i = 0; i < 3; i++) { triangles.Append(cnt++); } //local indices of points
				for (Index j = 0; j < 3; j++)
				{
					for (Index i = 0; i < 4; i++) { colors.Append(item.colors[j][i]); }
					for (Index i = 0; i < 3; i++) { points.Append(item.points[j][i]); }
					for (Index i = 0; i < 3; i++) { normals.Append(item.normals[j][i]); }
				}
			}
			d["points"] = Rows2NumPy(points, 3);
			d["colors"] = Rows2NumPy(colors, 4);
			d["normals"] = Rows2NumPy(normals, 3);
			d["triangles"] = Rows2NumPy(triangles, 3);
			list.append(d);
		}

		//the textured triangles: one TriangleList per texture, in the order of their first triangle (#3030)
		std::vector<Index> textureIDs;
		for (const GLTexturedTriangle& item : data.glTexturedTriangles)
		{
			if (std::find(textureIDs.begin(), textureIDs.end(), item.textureID) == textureIDs.end()) { textureIDs.push_back(item.textureID); }
		}
		for (Index textureID : textureIDs)
		{
			auto d = py::dict();
			d["type"] = std::string("TriangleList");
			ResizableArray<float> points, colors, normals, textureCoordinates;
			ResizableArray<int> triangles;
			Index cnt = 0; //counts points
			for (const GLTexturedTriangle& item : data.glTexturedTriangles)
			{
				if (item.textureID != textureID) { continue; }
				for (Index j = 0; j < 3; j++)
				{
					triangles.Append(cnt++);
					for (Index i = 0; i < 4; i++) { colors.Append(item.colors[j][i]); }
					for (Index i = 0; i < 3; i++) { points.Append(item.points[j][i]); }
					for (Index i = 0; i < 3; i++) { normals.Append(item.normals[j][i]); }
					for (Index i = 0; i < 2; i++) { textureCoordinates.Append(item.textureCoordinates[j][i]); }
				}
			}
			d["points"] = Rows2NumPy(points, 3);
			d["colors"] = Rows2NumPy(colors, 4);
			d["normals"] = Rows2NumPy(normals, 3);
			d["triangles"] = Rows2NumPy(triangles, 3);
			d["texture"] = textureStore.GetName(textureID);
			d["textureCoordinates"] = Rows2NumPy(textureCoordinates, 2);
			list.append(d);
		}
	}
	return list;
}

//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//for BodyGraphicsData lists (KinematicTree)
//! object graphics data for ground objects, rigid bodies and mass points
bool PyWriteBodyGraphicsDataListOfLists(const py::dict& d, const char* item, BodyGraphicsDataList& data)
{
	if (d.contains(item) && IsGraphicsDataPlaceholder(d[item])) { return true; } //keeps the graphics data
	data.Flush(); //erases all objects
	if (d.contains(item))
	{
		py::object other = d[item]; //this is necessary to make isinstance work
		return PyWriteBodyGraphicsDataListOfLists(other, data);
	}//if "GraphicsDataList" does not exist, no error is displayed
	return true;
}

//! python function to read BodyGraphicsData from py::object, which must be a list of graphicsData dictionaries
bool PyWriteBodyGraphicsDataListOfLists(const py::object object, BodyGraphicsDataList& data)
{
	if (IsGraphicsDataPlaceholder(object)) { return true; } //keeps the graphics data
	if (py::isinstance<py::list>(object)) //must be a list of graphicsData dictionaries
	{
		GenericExceptionHandling([&]
		{
			data.Flush(); //erases all objects
			py::list list = (py::list)(object);

			for (auto graphicsItem : list)
			{
				const py::object& pyObject = (const py::object&)graphicsItem;
				BodyGraphicsData oneData;
				Index i = data.Append(oneData);

				GraphicsDataContext context(graphicsDataContext + (graphicsDataContext.empty() ? "" : ", ") + "link " + EXUstd::ToString(i));
				PyWriteBodyGraphicsDataList(pyObject, data[i], false);
			}
		}, "Exception raised when writing BodyGraphicsDataList: check format");
	}
	else
	{
		PyError("GraphicsDataList must be of type list: [graphicsData, graphicsData, ...]", PyErrorType::typeError); 
		return false;
	}
	return true;
}

//! the graphics data of each link as list of lists; without addGraphicsData the placeholder of the whole list
py::list PyGetBodyGraphicsDataListOfLists(const BodyGraphicsDataList& data, bool addGraphicsData)
{
	if (!addGraphicsData) { return GraphicsDataPlaceholder(); }
	auto listOfLists = py::list();
	for (auto graphicsData : data)
	{
		listOfLists.append(PyGetBodyGraphicsDataList(*graphicsData, true));
	}
	return listOfLists;
}

Float4 VisualizationSystemContainer::ColorBarColor(float minVal, float maxVal, float value, float alpha)
{
	float v = 0;
	if (maxVal != minVal) { v = (value - minVal) / (maxVal - minVal); }
	return EXUvis::ContourColorBarColor(settings, v, alpha);
}
