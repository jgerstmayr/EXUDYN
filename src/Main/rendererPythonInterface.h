/** ***********************************************************************************************
* @file         rendererPythonInterface.h
* @brief		Provides an interface between renderer thread and python
* @details		All Python functions MUST be called in the main thread; 
*				thus, tasks need to be transferred from renderer to python thread
*
* @author		Gerstmayr Johannes (Original implementation / Maintainer / Prompting)
* @AI-use		Modified by Anthropic Claude Code
* @date			2021-05-07 (generated)
* @pre			...
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
* @note			Bug reports, support and further information:
* 				- email: johannes.gerstmayr@uibk.ac.at
* 				- weblink: https://github.com/jgerstmayr/EXUDYN
* 				
*
************************************************************************************************ */
#ifndef RENDERERPYTHONINTERFACE__H
#define RENDERERPYTHONINTERFACE__H


#include "Utilities/BasicDefinitions.h" //includes stdoutput.h
#include "Utilities/BasicFunctions.h"	//includes stdoutput.h
#include "Utilities/ResizableArray.h"	
#include <atomic> //for output buffer semaphore
#include <functional>
#include <vector>

//! special enum transferred from renderer to python interface
namespace ProcessID
{
	enum Type {
		_None = 0,
		ShowVisualizationSettingsDialog = 1,
		ShowHelpDialog = 2,
		ShowPythonCommandDialog = 3,
		ShowRightMouseSelectionDialog = 4,
        AskYesNo = 5
	};
	//! transform type into string (e.g. for error messages); this is slow and cannot be used during computation!
	inline STDstring GetTypeString(Type var)
	{
		switch (var)
		{
		case _None: return "_None"; break;
		case ShowVisualizationSettingsDialog: return "ShowVisualizationSettingsDialog"; break;
		case ShowHelpDialog: return "ShowHelpDialog"; break;
		case ShowPythonCommandDialog: return "ShowPythonCommandDialog"; break;
        case ShowRightMouseSelectionDialog: return "ShowRightMouseSelectionDialog"; break;
        case AskYesNo: return "AskYesNo"; break;
        default: return "ProcessID::unknown";
		}
	}
}

//! lock renderer callbacks during critical operations 
void PySetRendererCallbackLock(bool flag);

//! get state of callback lock
bool PyGetRendererCallbackLock();

//! lock renderer Python command execution (e.g. opening of dialogs) during critical operations 
void PySetRendererPythonCommandLock(bool flag);

//! get state of Python command execution lock
bool PyGetRendererPythonCommandLock();

//the following is a workaround, because here we do not have simple access to visualizationSettings
//! set state of multithreaded dialog (interaction with renderer during settings dialogs)
void PySetRendererMultiThreadedDialogs(bool flag);

//! get state of multithreaded dialog (interaction with renderer during settings dialogs)
bool PyGetRendererMultiThreadedDialogs();

//! run the Python signal handlers (CTRL-C); true if one raised, the Python error being set
bool PyCheckSignals();

//! CTRL-C during a solve (#3628): in the main thread, Exudyn's handler of SIGINT replaces a Python handler for the time
//! of a solve; the first CTRL-C only requests a stop, a second one raises KeyboardInterrupt; nested solves keep the
//! handler of the outermost; returns true if this call installed it
bool PyInstallCtrlCHandler();
//! restore the handler that PyInstallCtrlCHandler replaced; never throws
void PyRestoreCtrlCHandler();
//! true if CTRL-C was pressed since the handler was installed
bool PyCtrlCStopRequested();
//! raise KeyboardInterrupt in Python (as a C++ exception that pybind turns into it)
void PyRaiseKeyboardInterrupt();


//! get/set result of PyProcess action
Index PyProcessGetResult();
void PyProcessSetResult(Index value);

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//FILL QUEUES

//! put process ID into queue, which is then called from main (Python) thread
void PyQueuePythonProcess(ProcessID::Type processID, Index info=-1);

//! put executable string into queue, which is then called from main (Python) thread
void PyQueueExecutableString(STDstring str); //call python function and execute string as python code

//! put executable key codes into queue, which are the processed in main (Python) thread
void PyQueueKeyPressed(int key, int action, int mods); //call python user function

//! put the new state of a button or slider of the render window into the queue, for the user function of the controls,
//! called in the main (Python) thread (#3400); a state of the same element still waiting is replaced
void PyQueueRendererControl(Index id, Real state);
//void PyQueueKeyPressed(int key, int action, int mods, std::function<bool(int, int, int)> keyPressUserFunctionInit); //call python user function

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//PROCESS QUEUES

//! function to be called from main (python) thread to process different queues
void PyProcessExecuteQueue(); 

//! process waiting queue: keys
void PyProcessPythonProcessQueue();

//! process waiting queue: strings
void PyProcessExecutableStringQueue(); //call python function, execute string as python code and run ProcessID processes

//! process waiting queue: ProcessID
void PyProcessRendererKeyQueue();

//! process waiting queue: the user function of the buttons, sliders and labels (#3400)
void PyProcessRendererControlQueue();

//! call the user function of the buttons, sliders and labels with [state, 0, 0] for each event (id, state), in the main thread
void PyCallControlUserFunction(const std::function<void(Index, std::vector<Real>)>& userFunction, const std::vector<std::pair<Index, Real>>& events);

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//! specific process called:
//! the dialog of the visualization settings; groups: -1 all, 0 the contour group, 1 + viewID the camera, scene and
//! window of that view, which are then the only groups open
void PyProcessShowVisualizationSettingsDialog(Index groups = -1);
void PyProcessShowHelpDialog();
void PyProcessShowPythonCommandDialog();
void PyProcessShowRightMouseSelectionDialog(Index itemID);
void PyProcessAskQuit(Index escape);

//! execute str as Python commands; lock Renderer during this time to prevent from further commands, Python conflicts and crashing!
//! this function MAY BE ONLY CALLED FROM PYTHON THREAD, NOT from GLFW!!:
void PyProcessExecuteStringAsPython(const STDstring& str, bool lockRendererCallbacks=true, bool lockPythonCommands=true);


//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//! perform idle tasks for single-threaded renderer
void RendererDoSingleThreadedIdleTasks(Real waitSeconds = 0.);
//! check if renderer is single-threaded
bool RendererIsSingleThreadedOrNotRunning();


#endif //RENDERERPYTHONINTERFACE__H
