/** ***********************************************************************************************
* @file			ExceptionTemplates.h
* @brief		This file contains templates and functions for simple handling of exceptions
*
* @author		Gerstmayr Johannes (Original implementation / Maintainer / Prompting)
* @AI-use		Modified by Anthropic Claude Code
* @date			2020-04-25 (created)
* @copyright	This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
* @note			Bug reports, support and further information:
* 				- email: johannes.gerstmayr@uibk.ac.at
* 				- weblink: https://github.com/jgerstmayr/EXUDYN
* 				
*
************************************************************************************************ */
#ifndef EXCEPTIONTEMPLATES__H
#define EXCEPTIONTEMPLATES__H

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h" //defines Real
#include "Utilities/AdvancedStuff.h" //GetTimeInSeconds, for UserFunctionTimer
#include <pybind11/pybind11.h>
namespace py = pybind11;            //! namespace 'py' used throughout in code

//THE CAUSE OF AN EXUDYN EXCEPTION (#2537).
//When a user's Python function raises, the handlers below report it as an Exudyn exception and the
//original used to survive only as words inside the message. These three carry it as an OBJECT from
//the handler that caught it to the pybind boundary, where the translator chains it with
//py::raise_from - so 'except ModelError as e: e.__cause__' IS the user's ZeroDivisionError, with
//its traceback. Defined in Stdoutput.cpp; a raw PyObject* and not a py::object, because a
//thread_local py::object destructor needs the GIL at thread exit.
void SetPendingExceptionCause(PyObject* value);  //!< store a new reference to the exception that caused what is about to be thrown
void ClearPendingExceptionCause();               //!< drop it; the translator does this whenever it runs
PyObject* PendingExceptionCause();               //!< borrowed reference, or nullptr

//! an error in the drawing of item itemNumber of kind itemKind ("object", "load", ...) in the main thread: true if the
//! caller rethrows it - an error of the model, such as of a user function, where the graphics are built without a
//! window -; otherwise the item is not drawn and the error is shown once (#4108); defined in VisualizationSystem.cpp
bool ReportVisualizationError(const char* itemKind, Index itemNumber, const char* message, bool modelError = true);

//! the drawing of an item in the main thread: an error leaves the item undrawn and is shown once; an error of the model
//! reaches the caller where the graphics are built without a window, an item that Exudyn cannot draw never stops them
template <typename Tfunction>
void VisualizationExceptionHandling(Tfunction&& f, const char* itemKind, Index itemNumber)
{
	try
	{
		f();
	}
	catch (const pybind11::error_already_set& ex)
	{
		if (ex.matches(PyExc_KeyboardInterrupt)) { throw; }
		if (ReportVisualizationError(itemKind, itemNumber, ex.what())) { throw; }
	}
	catch (const ExudynInternalError& ex) //e.g. a marker without a position in the drawing of a connector
	{
		ReportVisualizationError(itemKind, itemNumber, ex.what(), false);
	}
	catch (const ExudynNotImplementedError& ex)
	{
		ReportVisualizationError(itemKind, itemNumber, ex.what(), false);
	}
	catch (const std::exception& ex)
	{
		if (ReportVisualizationError(itemKind, itemNumber, ex.what())) { throw; }
	}
	catch (...)
	{
		if (ReportVisualizationError(itemKind, itemNumber, "unknown error")) { throw; }
	}
}


//! the time spent in user functions (#2007), which the solver reads into its timer userFunctions: summed by
//! UserFunctionExceptionHandling while active, for the outermost call only (a user function may call one); per
//! thread, the solver sets and reads it in the computation thread
struct UserFunctionTimer
{
	static inline thread_local bool active = false;
	static inline thread_local Real time = 0.;
	static inline thread_local Index depth = 0;

	//! times the scope it lives in, if it is the outermost user function
	struct Scope
	{
		bool timed;
		Scope() : timed(active && depth == 0) { depth++; if (timed) { time -= EXUstd::GetTimeInSeconds(); } }
		~Scope() { depth--; if (timed) { time += EXUstd::GetTimeInSeconds(); } }
	};
};

//! a user function is called by the solver or the renderer, so an error in it ends that run and stops the render
//! window; an error raised by a function the script calls directly does not (#4082)
template <typename Tfunction>
//void UserFunctionExceptionHandling(Tfunction&& f, STDstring functionName)
void UserFunctionExceptionHandling(Tfunction&& f, const char* functionName)
{
#ifndef __FAST_EXUDYN_LINALG
	UserFunctionTimer::Scope timerScope;
#endif
#ifdef __PYTHON_USERFUNCTION_CATCH__
	try
	{
		f();
	}
	//mostly catches python errors:
	catch (const pybind11::error_already_set& ex)
	{
		if (ex.matches(PyExc_KeyboardInterrupt)) { throw; } //CTRL-C pressed twice (#3628): KeyboardInterrupt as it is
		//up to Python 3.11 the fetched exception holds its traceback apart from the value (#4038)
		py::object valueTraceback = py::reinterpret_steal<py::object>(PyException_GetTraceback(ex.value().ptr()));
		if (ex.trace() && !valueTraceback)
		{
			PyException_SetTraceback(ex.value().ptr(), ex.trace().ptr());
		}
		//the user's own Python failed inside their own function. That is a MODEL error - a user
		//function is part of the model - and naming it as one is what keeps the solver from
		//reporting it a second time as an internal Exudyn error (#2524)
		SetPendingExceptionCause(ex.value().ptr()); //the real exception travels on as __cause__ (#2537)
		StopRendererOnError();
		PyError("Error in Python USER FUNCTION '" + STDstring(functionName) + "':\n" + STDstring(ex.what()) + "; check your Python code!",
			PyErrorType::modelError);
	}

	catch (const EXUexception& ex)
	{
		StopRendererOnError();
		PyError("Internal error in Python in USER FUNCTION '" + STDstring(functionName) + "' (referred line number my be wrong!):\n" + STDstring(ex.what()) + "; check your Python code!");
		//not needed due to change of SysError: throw(ex); //avoid multiple exceptions trown again (don't know why!)!
	}
	catch (...) //any other exception
	{
		StopRendererOnError();
		PyError("Unknown error in Python USER FUNCTION '" + STDstring(functionName) + "' (referred line number my be wrong!): check your Python code!");
	}
#else
	f();
#endif
}

//! specific template to handle exceptions catched during solver steps
template <typename Tfunction>
//void SolverExceptionHandling(Tfunction&& f, STDstring functionName)
void SolverExceptionHandling(Tfunction&& f, const char* functionName)
{
#ifdef __PYTHON_USERFUNCTION_CATCH__
	try
	{
		f();
	}
	//mostly catches python errors:
	catch (const pybind11::error_already_set& ex)
	{
		if (ex.matches(PyExc_KeyboardInterrupt)) { throw; } //CTRL-C pressed twice (#3628): KeyboardInterrupt as it is
		SetPendingExceptionCause(ex.value().ptr()); //(#2537)
		StopRendererOnError();
		PyError("Error in solver function '" + STDstring(functionName) + "' originating from Python code:\n" + STDstring(ex.what()) + "; check your Python code!",
			PyErrorType::modelError);
	}
	//ALREADY REPORTED, and with a type that says what it is: a user function that raised, a
	//parameter error, a solver failure. Reporting it again as "EXUDYN raised internal error" labels
	//a user's mistake an Exudyn bug - which is exactly what happened to every user function error
	//until #2524. These must come before catch(EXUexception): both derive from it (revision2026 fact 29)
	//
	//Every catch here stops the renderer: this is the solver boundary, where an error ends the run.
	//PyError and SysError do not, as the script may catch what they raise and go on (#2531, #4082).
	catch (const py::builtin_exception&)
	{
		StopRendererOnError();
		throw;
	}
	catch (const ExudynError&)
	{
		StopRendererOnError();
		throw;
	}
	catch (const EXUexception& ex)
	{
		StopRendererOnError();
		SysError("EXUDYN raised internal error in '" + STDstring(functionName) + "':\n" + STDstring(ex.what()));
	}
	catch (...) //any other exception
	{
		StopRendererOnError();
		SysError("Unexpected exception during '" + STDstring(functionName) + "'");
	}
#else
	f();
#endif
}

//! generic handling of exceptions for SetSafely and other data transmission
template <typename Tfunction>
void GenericExceptionHandling(Tfunction&& f, const char* placeOfException)
{
	try
	{
		f();
	}
	//mostly catches python errors:
	catch (const pybind11::error_already_set& ex)
	{
		SetPendingExceptionCause(ex.value().ptr()); //(#2537)
		PyError("Error in '" + STDstring(placeOfException) + "' (referred line number my be wrong!):\n" + STDstring(ex.what()) + "; check your Python code!");
		//not needed due to change of SysError: throw(ex); //avoid multiple exceptions trown again (don't know why!)!
	}

	//a parameter error that named its Python exception type keeps it; its message was
	//already printed where it was raised (#2432).
	//NOTE: this MUST come before catch(EXUexception), which is std::runtime_error and would
	//otherwise catch it first (ReleaseAssert.h:30) - and the same holds for the Exudyn exception
	//classes, which derive from EXUexception for exactly that reason (#2516)
	catch (const py::builtin_exception&)
	{
		throw;
	}
	catch (const ExudynError&)
	{
		throw;
	}
	catch (const EXUexception& ex)
	{
		PyError("Internal error in '" + STDstring(placeOfException) + "' (referred line number my be wrong!):\n" + STDstring(ex.what()) + "; check your Python code!");
		//not needed due to change of SysError: throw(ex); //avoid multiple exceptions trown again (don't know why!)!
	}
	catch (...) //any other exception
	{
		PyError("Unknown error in '" + STDstring(placeOfException) + "' (referred line number my be wrong!): check your Python code!");
	}
}



#endif
