/** ***********************************************************************************************
* @file         rendererPythonInterface.cpp
* @brief		Provides implementation for interaction between renderer, Python and MainSystem(Container)
* @details		All Python functions MUST be called in the main thread;
*				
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


#include "Main/rendererPythonInterface.h"

#include <pybind11/pybind11.h>
#include <pybind11/eval.h>
#include <thread>
#include <pybind11/stl.h>
#include <pybind11/functional.h> //for functions
#include <atomic> //for output buffer semaphore
#include "Graphics/GlfwClient.h"
namespace py = pybind11;

#include "Main/Experimental.h"
extern PySpecial pySpecial;			//! special features; affects exudyn globally; treat with care

#ifdef USE_GLFW_GRAPHICS
RendererService& GetRendererService() { return rendererService; }
extern Real PyReadRealFromSysDictionary(const STDstring& key);
extern void PyWriteToSysDictionary(const STDstring& key, py::object item);
#endif // USE_GLFW_GRAPHICS



namespace py = pybind11;

extern bool deactivateGlobalPyRuntimeErrorFlag;

const int queuedPythonProcessIDlistLength = 2;					//!< amount of entries
//these are global variables, as they are accessed from GLFW and from main part
std::atomic_flag queuedPythonProcessAtomicFlag = ATOMIC_FLAG_INIT;//!< flag for queued processID
ResizableArray<SlimArray<int, queuedPythonProcessIDlistLength>>  queuedPythonProcessIDlist;	//!< this queued (processID, processInformation)
bool rendererCallbackLock = false;								//!< callbacks deactivated as long as Python dialogs open (avoid crashes)
bool rendererPythonCommandLock = false;							//!< callbacks deactivated as long as Python dialogs open (avoid crashes)
bool rendererMultiThreadedDialogs = true;						//!< renderer stays interactive during rendering (immediate apply of changes, e.g., visualizationSettings)
Index processResult = 0;                                        //!< result of PyProcess (if available)

Index PyProcessGetResult() { return processResult; }
void PyProcessSetResult(Index value) { processResult = value; }


std::atomic_flag queuedPythonExecutableCodeAtomicFlag = ATOMIC_FLAG_INIT;			//!< flag for executable python code (String)
STDstring queuedPythonExecutableCodeStr;						//!< this string contains (accumulated) python code which shall be executed

std::atomic_flag queuedRendererKeyListAtomicFlag = ATOMIC_FLAG_INIT;	//!< flag for queuedRendererKeyList
ResizableArray<SlimArray<int, 3>> queuedRendererKeyList;	//!< this list contains keys that are transferred to python
std::function<int(int, int, int)> keyPressUserFunction = 0; //!< must be set by GLFW, before that nothing is done; should not be changed too often, as it is not stored in list

std::atomic_flag queuedRendererControlListAtomicFlag = ATOMIC_FLAG_INIT;	//!< flag for queuedRendererControlList
std::vector<std::pair<Index, Real>> queuedRendererControlList;	//!< the (id, state) of the buttons and sliders for their user function (#3400)

//! lock renderer callbacks during critical operations 
void PySetRendererCallbackLock(bool flag) { rendererCallbackLock = flag; }

//! get state of callback lock
bool PyGetRendererCallbackLock() { return rendererCallbackLock; }

//! lock renderer callbacks during critical operations 
void PySetRendererPythonCommandLock(bool flag) { rendererPythonCommandLock = flag; }

//! get state of callback lock
bool PyGetRendererPythonCommandLock() { return rendererPythonCommandLock; }

//! set state of multithreaded dialog (interaction with renderer during settings dialogs)
void PySetRendererMultiThreadedDialogs(bool flag) { rendererMultiThreadedDialogs = flag; }

//! get state of multithreaded dialog (interaction with renderer during settings dialogs)
bool PyGetRendererMultiThreadedDialogs() { return rendererMultiThreadedDialogs; }

//! run the Python signal handlers (CTRL-C); true if one raised, the Python error being set
bool PyCheckSignals()
{
	return (PyErr_CheckSignals() != 0);
}

//CTRL-C during a solve (#3628): Python's own handler raises KeyboardInterrupt in whatever Python code runs next - a user
//function, or the solver's check of the signals -, which ended a simulation with an error even with
//throwErrorWithCtrlC = False. For the time of a solve, Exudyn's handler only counts the presses; the solver stops at its
//next check of the signals. A console (SIGINT) and the interrupt of Spyder's kernel (SIGINT, or interrupt_main on
//Windows) both reach the Python-level handler, which runs in the main thread.
static std::atomic<int> ctrlCPresses(0);
static int ctrlCHandlerDepth = 0;		//nested solves (a solve inside a user function) keep the outer handler
static py::object* ctrlCPreviousHandler = nullptr; //never deleted: it may live until the end of Python

bool PyInstallCtrlCHandler()
{
	if (ctrlCHandlerDepth > 0) { ctrlCHandlerDepth++; return false; }
	try
	{
		py::module_ threading = py::module_::import("threading");
		if (!threading.attr("current_thread")().is(threading.attr("main_thread")())) { return false; } //handlers only in the main thread
		py::module_ signal = py::module_::import("signal");
		py::object sigint = signal.attr("SIGINT");
		py::object previous = signal.attr("getsignal")(sigint);
		if (!PyCallable_Check(previous.ptr())) { return false; } //SIG_IGN, SIG_DFL or None: Python does not handle CTRL-C here
		py::cpp_function handler([](py::object, py::object)
		{
			if (ctrlCPresses.fetch_add(1) >= 1) //the second press: at once
			{
				PyErr_SetNone(PyExc_KeyboardInterrupt);
				throw py::error_already_set();
			}
		});
		signal.attr("signal")(sigint, handler);
		if (ctrlCPreviousHandler == nullptr) { ctrlCPreviousHandler = new py::object(); }
		*ctrlCPreviousHandler = previous;
		ctrlCPresses = 0;
		ctrlCHandlerDepth = 1;
		return true;
	}
	catch (py::error_already_set&) //no handler then: CTRL-C raises KeyboardInterrupt as Python does
	{
		return false;
	}
}

void PyRestoreCtrlCHandler()
{
	if (ctrlCHandlerDepth == 0) { return; }
	if (--ctrlCHandlerDepth > 0) { return; }
	try
	{
		py::module_ signal = py::module_::import("signal");
		signal.attr("signal")(signal.attr("SIGINT"), *ctrlCPreviousHandler);
	}
	catch (py::error_already_set&) {} //called while unwinding; the handler stays, which only counts the presses
	*ctrlCPreviousHandler = py::none();
	ctrlCPresses = 0;
}

bool PyCtrlCStopRequested() { return ctrlCHandlerDepth > 0 && ctrlCPresses > 0; }

void PyRaiseKeyboardInterrupt()
{
	PyErr_SetNone(PyExc_KeyboardInterrupt);
	throw py::error_already_set();
}

//! put process ID into queue, which is then called from main (Python) thread
void PyQueuePythonProcess(ProcessID::Type processID, Index info)
{
	EXUstd::WaitAndLockSemaphore(queuedPythonProcessAtomicFlag);
	queuedPythonProcessIDlist.Append(SlimArray<int, queuedPythonProcessIDlistLength>({ processID, info}));
	EXUstd::ReleaseSemaphore(queuedPythonProcessAtomicFlag); 

    //do not process here: will not work on Apple, as it is done inside key callback function
}

//! put executable string into queue, which is then called from main (Python) thread
void PyQueueExecutableString(STDstring str) //call python function and execute string as python code
{
	EXUstd::WaitAndLockSemaphore(queuedPythonExecutableCodeAtomicFlag); //lock queuedPythonExecutableCodeStr
	queuedPythonExecutableCodeStr += '\n' + str; //for safety add a "\n", as the last command may include spaces, tabs, ... at the end
	EXUstd::ReleaseSemaphore(queuedPythonExecutableCodeAtomicFlag); //clear queuedPythonExecutableCodeStr
}

//! put executable key codes into queue, which are the processed in main (Python) thread
void PyQueueKeyPressed(int key, int action, int mods)
{
	EXUstd::WaitAndLockSemaphore(queuedRendererKeyListAtomicFlag); //lock queuedRendererKeyListAtomicFlag
	queuedRendererKeyList.Append(SlimArray<int, 3>({ key, action, mods }));
	EXUstd::ReleaseSemaphore(queuedRendererKeyListAtomicFlag); //clear queuedRendererKeyListAtomicFlag
}


//! the new state of a button or slider for the user function of the controls (#3400); while a slider is dragged, only
//! its last value waits
void PyQueueRendererControl(Index id, Real state)
{
	EXUstd::WaitAndLockSemaphore(queuedRendererControlListAtomicFlag);
	if (queuedRendererControlList.size() && queuedRendererControlList.back().first == id) { queuedRendererControlList.back().second = state; }
	else { queuedRendererControlList.push_back(std::pair<Index, Real>(id, state)); }
	EXUstd::ReleaseSemaphore(queuedRendererControlListAtomicFlag);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//function to execute regularly the queues
void PyProcessExecuteQueue() //call python function and execute string as python code
{
	PyProcessPythonProcessQueue();

	PyProcessExecutableStringQueue();

	PyProcessRendererKeyQueue();

	PyProcessRendererControlQueue();
}

//! call the user function of the controls, f(id, data) with data = [state, 0, 0], for the queued events, and with
//! data = [0, 0, 0] for each label after a label was drawn (#4101), in the main (Python) thread (#3400)
void PyProcessRendererControlQueue()
{
	EXUstd::WaitAndLockSemaphore(queuedRendererControlListAtomicFlag);
	std::vector<std::pair<Index, Real>> events = queuedRendererControlList;
	queuedRendererControlList.clear();
	EXUstd::ReleaseSemaphore(queuedRendererControlListAtomicFlag);

	std::function<void(Index, std::vector<Real>)> userFunction;
#ifdef USE_GLFW_GRAPHICS
	if (GetRendererService().IsGlfwInitAndRendererActive())
	{
		for (Index label : GetRendererService().GetLabelsToUpdate()) { events.push_back(std::pair<Index, Real>(label, 0.)); }
		if (events.size()) { userFunction = GetRendererService().GetControlUserFunction(); }
	}
#endif //USE_GLFW_GRAPHICS
	PyCallControlUserFunction(userFunction, events);
}

//! an error in the user function of the controls is a warning, as for the key press function
void PyCallControlUserFunction(const std::function<void(Index, std::vector<Real>)>& userFunction, const std::vector<std::pair<Index, Real>>& events)
{
	if (!userFunction) { return; }
	deactivateGlobalPyRuntimeErrorFlag = true; //errors will not crash the render window
	for (const std::pair<Index, Real>& event : events)
	{
		try
		{
			userFunction(event.first, std::vector<Real>({ event.second, 0., 0. }));
		}
		catch (const pybind11::error_already_set& ex)
		{
			PyWarning("renderer.callbackFailed", "Error in the user function of the buttons, sliders and labels, for the element " + EXUstd::ToString(event.first) + ":\n" + STDstring(ex.what()));
		}
		catch (const EXUexception& ex)
		{
			PyWarning("renderer.callbackFailed", "Error in the user function of the buttons, sliders and labels, for the element " + EXUstd::ToString(event.first) + ":\n" + STDstring(ex.what()));
		}
	}
	deactivateGlobalPyRuntimeErrorFlag = false;
}


//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//! process waiting queue: ProcessID
void PyProcessPythonProcessQueue()
{
	EXUstd::WaitAndLockSemaphore(queuedPythonProcessAtomicFlag); //lock queuedPythonExecutableCodeStr
	if (queuedPythonProcessIDlist.NumberOfItems() != 0)
	{
		ProcessID::Type processID = (ProcessID::Type)(queuedPythonProcessIDlist[0][0]);
		Index processInfo = queuedPythonProcessIDlist[0][1];
		queuedPythonProcessIDlist.Remove(0); //remove first index from list

		EXUstd::ReleaseSemaphore(queuedPythonProcessAtomicFlag); //clear queuedPythonExecutableCodeStr
		deactivateGlobalPyRuntimeErrorFlag = true; //errors will not crash the render window

		try //catch exceptions; user may want to continue after a illegal python command 
		{
			switch (processID)
			{
			case ProcessID::_None:
				break;
			case ProcessID::ShowVisualizationSettingsDialog:
				PyProcessShowVisualizationSettingsDialog(processInfo);  break;
			case ProcessID::ShowHelpDialog:
				PyProcessShowHelpDialog(); break;
			case ProcessID::ShowPythonCommandDialog:
				PyProcessShowPythonCommandDialog();  break;
			case ProcessID::ShowRightMouseSelectionDialog:
				PyProcessShowRightMouseSelectionDialog(processInfo);  break;
            case ProcessID::AskYesNo:
                PyProcessAskQuit(processInfo); break;
            default:
				break;
			}
		}
		//mostly catches python errors:
		catch (pybind11::error_already_set& ex)
		{
            PyProcessSetResult(-2); //error
			PyWarning("renderer.processFailed", "Error when executing process " + ProcessID::GetTypeString(processID) + ":\n" + STDstring(ex.what()) + "\n; maybe a module is missing!");
			deactivateGlobalPyRuntimeErrorFlag = false;
            // Discard the Python error using Python APIs, using the C++ magic
            // variable __func__. Python already knows the type and value and of the
            // exception object.
            ex.discard_as_unraisable(__func__); //see if this works and avoids further exceptions
		}
		catch (const EXUexception& ex)
		{
            PyProcessSetResult(-2); //error
			PyWarning("renderer.processFailed", "Error when executing process " + ProcessID::GetTypeString(processID) +
				":\n" + STDstring(ex.what()) + "\n; maybe a module is missing!!");
			deactivateGlobalPyRuntimeErrorFlag = false;
			throw; //avoid multiple exceptions trown again 
		}
		catch (...) //any other exception
		{
            PyProcessSetResult(-2); //error
			PyWarning("renderer.processFailed", "Error when executing process " + ProcessID::GetTypeString(processID) + "\nmaybe a module is missing and check your Python code!!");
		}
		deactivateGlobalPyRuntimeErrorFlag = false;
	}
	else
	{
		EXUstd::ReleaseSemaphore(queuedPythonProcessAtomicFlag); //clear queuedPythonExecutableCodeStr
	}
}

//! process waiting queue: strings
void PyProcessExecutableStringQueue()
{
	EXUstd::WaitAndLockSemaphore(queuedPythonExecutableCodeAtomicFlag); //lock queuedPythonExecutableCodeStr
	if (queuedPythonExecutableCodeStr.size())
	{
		STDstring execStr = queuedPythonExecutableCodeStr;
		queuedPythonExecutableCodeStr.clear();

		EXUstd::ReleaseSemaphore(queuedPythonExecutableCodeAtomicFlag); //clear queuedPythonExecutableCodeStr
		deactivateGlobalPyRuntimeErrorFlag = true; //errors will not crash the render window

		try //catch exceptions; user may want to continue after a illegal python command 
		{
			py::object scope = py::module::import("__main__").attr("__dict__"); //use this to enable access to mbs and other variables of global scope within test models suite
			py::exec(execStr.c_str(), scope);
		}
		//mostly catches python errors:
		catch (const pybind11::error_already_set& ex)
		{
			PyWarning("renderer.executeFailed", "Error when executing '" + STDstring(execStr) + "':\n" + STDstring(ex.what()) + "\n; maybe a module is missing!");
			deactivateGlobalPyRuntimeErrorFlag = false;
			throw; //avoid multiple exceptions trown again; see notes in pybind11: Any Python error must be thrown or cleared, or Python/pybind11 will be left in an invalid state
		}
		catch (const EXUexception& ex)
		{
			PyWarning("renderer.executeFailed", "Error when executing '" + STDstring(execStr) + "':\n" + STDstring(ex.what()) + "\n; maybe a module is missing!!");
			deactivateGlobalPyRuntimeErrorFlag = false;
			throw; //avoid multiple exceptions trown again see notes in pybind11: Any Python error must be thrown or cleared, or Python/pybind11 will be left in an invalid state
		}
		catch (...) //any other exception
		{
			PyWarning("renderer.executeFailed", "Error when executing '" + STDstring(execStr) + "'\nmaybe a module is missing and check your Python code!!");
		}
		deactivateGlobalPyRuntimeErrorFlag = false;
	}
	else
	{
		EXUstd::ReleaseSemaphore(queuedPythonExecutableCodeAtomicFlag); //clear queuedPythonExecutableCodeStr
	}

}

//! process waiting queue: keys
void PyProcessRendererKeyQueue()
{
	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//process pressed keys:
	EXUstd::WaitAndLockSemaphore(queuedRendererKeyListAtomicFlag); //lock queuedPythonExecutableCodeStr
	if (queuedRendererKeyList.NumberOfItems() != 0)
	{
		ResizableArray<SlimArray<int, 3>> keyList = queuedRendererKeyList; //immediately copy list for small interaction with graphics part
		bool glfwInitialized = false;
#ifdef USE_GLFW_GRAPHICS
		glfwInitialized = GetRendererService().IsGlfwInitAndRendererActive();
#endif //USE_GLFW_GRAPHICS
		if (glfwInitialized) //otherwise makes no sense ...! ==> ignore
		{
#ifdef USE_GLFW_GRAPHICS
			std::function<int(int, int, int)> localKeyPressUserFunction = GetRendererService().GetKeyPressUserFunction();
			queuedRendererKeyList.SetNumberOfItems(0); //clear list

			EXUstd::ReleaseSemaphore(queuedRendererKeyListAtomicFlag); //clear queuedPythonExecutableCodeStr

			deactivateGlobalPyRuntimeErrorFlag = true; //errors will not crash the render window

			if (localKeyPressUserFunction) //check if function is available!
			{
				for (auto key : keyList)
				{
					try //catch exceptions; user may want to continue after a illegal python command 
					{
						localKeyPressUserFunction(key[0], key[1], key[2]);
					}
					//mostly catches python errors:
					catch (const pybind11::error_already_set& ex)
					{
						PyWarning("renderer.keyPressCallbackFailed", "Error when executing key press function with key " + EXUstd::ToString(key) + ":\n" + STDstring(ex.what()) + "\n; check function parameters!");
						deactivateGlobalPyRuntimeErrorFlag = false;
						throw; //avoid multiple exceptions trown again (don't know why!)!
					}
					catch (const EXUexception& ex)
					{
						PyWarning("renderer.keyPressCallbackFailed", "Error when executing key press function with key " + EXUstd::ToString(key) + ":\n" + STDstring(ex.what()) + "\n; check function parameters!");
						deactivateGlobalPyRuntimeErrorFlag = false;
						throw; //avoid multiple exceptions trown again (don't know why!)!
					}
					catch (...) //any other exception
					{
						PyWarning("renderer.keyPressCallbackFailed", "Error when executing key press function with key " + EXUstd::ToString(key) + "\n; check function parameters!");
					}
				}
			}
			deactivateGlobalPyRuntimeErrorFlag = false;
#endif //USE_GLFW_GRAPHICS
		}
		else
		{
			//remove waiting items if renderer not running
			queuedRendererKeyList.SetNumberOfItems(0); //clear list
			EXUstd::ReleaseSemaphore(queuedRendererKeyListAtomicFlag); //clear queuedPythonExecutableCodeStr
		}
	}
	else
	{
		EXUstd::ReleaseSemaphore(queuedRendererKeyListAtomicFlag); //clear queuedPythonExecutableCodeStr
	}

}




//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void PyProcessShowVisualizationSettingsDialog(Index groups)
{
#ifdef USE_GLFW_GRAPHICS
    STDstring openGroups = "None";
    if (groups == 0) { openGroups = "['contour']"; }
    else if (groups > 0)
    {
        STDstring view = "'view" + EXUstd::ToString(groups - 1);
        openGroups = "[" + view + ".camera', " + view + ".scene', " + view + ".window']";
    }
    //open window to execute a python command ...
    std::string str = R"PY(
try:
    import exudyn.misc.GUI   #this may fail if tkinter is missing
    try:
        exudyn.misc.GUI.ShowVisualizationSettingsDialog(openGroups=)PY" + openGroups + R"PY()
    except Exception as exceptionVariable:
        print("edit dialog for visualizationSettings failed")
        print(exceptionVariable) #not necessary, but can help to identify reason
except ImportError:
    print("edit dialog for visualizationSettings failed: cannot import exudyn.misc.GUI / tkinter; tkinter probably missing")
)PY";
    PyProcessExecuteStringAsPython(str, !PyGetRendererMultiThreadedDialogs(), true);
#endif // USE_GLFW_GRAPHICS
}



void PyProcessShowHelpDialog()
{
#ifdef USE_GLFW_GRAPHICS

    std::string str = R"PY(
try:
    import exudyn.misc.GUI   #this may fail if tkinter is missing
    try:
        exudyn.misc.GUI.ShowHelpDialog()
    except Exception as exceptionVariable:
        print("help dialog failed")
        print(exceptionVariable) #not necessary, but can help to identify reason
except ImportError:
    print("help dialog failed: cannot import exudyn.misc.GUI / tkinter; tkinter probably missing")
)PY";
    PyProcessExecuteStringAsPython(str, !PyGetRendererMultiThreadedDialogs(), true);
#endif // USE_GLFW_GRAPHICS

}



void PyProcessShowPythonCommandDialog()
{
#ifdef USE_GLFW_GRAPHICS

    std::string str = R"PY(
try:
    import exudyn.misc.GUI   #this may fail if tkinter is missing
    try:
        exudyn.misc.GUI.ShowPythonCommandDialog()
    except Exception as exceptionVariable:
        print("command window failed")
        print(exceptionVariable) #not necessary, but can help to identify reason
except ImportError:
    print("command window failed: cannot import exudyn.misc.GUI / tkinter; tkinter probably missing")
)PY";
    PyProcessExecuteStringAsPython(str, !PyGetRendererMultiThreadedDialogs(), true);
#endif // USE_GLFW_GRAPHICS

}

void PyProcessShowRightMouseSelectionDialog(Index itemID)
{
#ifdef USE_GLFW_GRAPHICS //only works with renderer active
    GetRendererService().PySetRendererSelectionDict(itemID);
    STDstring str = R"PY(
try:
    import exudyn.misc.GUI   #this may fail if tkinter is missing
    try:
        exudyn.misc.GUI.ShowRightMouseSelectionDialog()
    except Exception as exceptionVariable:
        print("showing of dictionary failed")
        print(exceptionVariable) #not necessary, but can help to identify reason
except ImportError:
    print("showing of dictionary failed: cannot import exudyn.misc.GUI / tkinter; tkinter probably missing")
)PY";
    PyProcessExecuteStringAsPython(str, !PyGetRendererMultiThreadedDialogs(), true);
#endif // USE_GLFW_GRAPHICS

}

//! the question whether a long running simulation shall really stop; on Yes the quit of the key, Q or ESCAPE (escape=1) (#3772)
void PyProcessAskQuit(Index escape)
{
#ifdef USE_GLFW_GRAPHICS
    PyProcessSetResult(1);

    try
    {
        PyWriteToSysDictionary("quitResponse", py::cast((int)1) );

        std::string str = R"PY(
try:
    import exudyn.misc.GUI   #this may fail if tkinter is missing
    exudyn.misc.GUI.AskQuitDialog()
except Exception:
    pass #if fails, user shall not be notified
)PY";
        PyProcessExecuteStringAsPython(str, !PyGetRendererMultiThreadedDialogs(), true);
        PyProcessSetResult((Index)PyReadRealFromSysDictionary("quitResponse"));
    }
    catch (pybind11::error_already_set& ex)
    {
        ex.discard_as_unraisable(__func__); //see if this works and avoids further exceptions
        PyProcessSetResult(-2); //error
        pout << "to quit in long running simulations without tkinter, press Q twice!";
    }
    catch (...) //any other exception
    {
        PyProcessSetResult(-2); //error
    }

    if (PyProcessGetResult() == 1) { PyProcessSetResult(-2); } //this indicates that an exception occurred (tkinter not available, ...)
    if (PyProcessGetResult() == 3) { rendererService.QuitFromKey(escape != 0); }
    PyProcessSetResult(0); //default
#endif // USE_GLFW_GRAPHICS
}



void PyProcessExecuteStringAsPython(const STDstring& str, bool lockRendererCallbacks, bool lockPythonCommands)
{
    py::object scope = py::module::import("__main__").attr("__dict__"); //use this to enable access to mbs and other variables of global scope within test models suite
    PySetRendererCallbackLock(lockRendererCallbacks);
    PySetRendererPythonCommandLock(lockPythonCommands);
    py::exec(str.c_str(), scope);
    PySetRendererCallbackLock(false);
    PySetRendererPythonCommandLock(false);
}

//! check if renderer is single-threaded or not running
bool RendererIsSingleThreadedOrNotRunning()
{
#ifdef USE_GLFW_GRAPHICS //only works with renderer active
    if (!GetRendererService().UseMultiThreadedRendering() || !GetRendererService().IsGlfwInitAndRendererActive())
    {
		return true;
	}
	return false;
#else
	return true; //in case that no GLFW used, renderer behaves always like single-threaded
#endif // USE_GLFW_GRAPHICS
}

//! perform idle tasksfor single-threaded renderer
void RendererDoSingleThreadedIdleTasks(Real waitSeconds)
{
	//this may only be done from main thread; used for PrintDelayed:
	outputBuffer.overflowFlush(0, false, true); //clear buffer, in particular visualization buffer!
#ifdef USE_GLFW_GRAPHICS //only works with renderer active
	if (GetRendererService().IsGlfwInitAndRendererActive() && !GetRendererService().UseMultiThreadedRendering())
	{
		GetRendererService().DoRendererIdleTasks(waitSeconds);
	}
#endif // USE_GLFW_GRAPHICS
}

