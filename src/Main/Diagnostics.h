/** ***********************************************************************************************
* @class        Diagnostics
* @brief        exudyn.diagnostics: the counts and records of what happened in a run
* @details      Details: events that do not stop a simulation but explain its result - a local iteration of an
*               item that did not converge, an item outside its valid range, a fallback of the solver, the use of a
*               deprecated name, a warning. Each category counts its events by name, always; with reportLevel 1 it
*               also stores a record per event, with reportLevel 2 it also prints the first maxPrintedEvents of each
*               event; exudyn.config.suppressWarnings stops the printing of all categories, not the counting.
*               An event may come from a worker thread: the counting and the records are guarded by a mutex, which
*               only the path of an event takes, and the lines to print wait in the category until the main thread
*               prints them (FlushMessages, called by the solver after each step), as pout calls Python.
*
* @author       Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use       Implemented by Anthropic Claude Code
* @date         2026-11-22 (generated)
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
*
************************************************************************************************ */
#ifndef DIAGNOSTICS__H
#define DIAGNOSTICS__H

#include "Utilities/BasicDefinitions.h"
#include <atomic>
#include <limits>
#include <map>
#include <mutex>
#include <string>
#include <vector>

//! one event as stored with reportLevel >= 1
struct DiagnosticsRecord
{
	std::string event;      //!< the name of the event, e.g. 'maximumIterations'
	std::string item;       //!< the type of the item, e.g. 'ObjectContactConvexRoll', the source of a deprecated name, or the place 'file:line' of a warning
	Index itemNumber;       //!< the number of the item, -1 if none
	Index systemNumber;     //!< the number of the system that was solved, -1 outside a solver
	Real time;              //!< the time of the step that was computed, NaN outside a solver
	Real value0;            //!< the first value of the category (e.g. the iterations), NaN if none
	Real value1;            //!< the second value of the category (e.g. the residual), NaN if none
	std::string message;    //!< what happened, in words
};

//! one category of events with its counts, records and report settings
class DiagnosticsCategory
{
public:
	std::string name;           //!< the name of the category, e.g. 'localIterations'
	std::string description;    //!< what it counts, for the summary
	std::string value0Name;     //!< the meaning of value0 in the records, empty if unused
	std::string value1Name;     //!< the meaning of value1 in the records, empty if unused
	Index reportLevel;          //!< 0: count only; 1: also store records; 2: also print the first maxPrintedEvents of each event
	Index maxReportedRecords;   //!< records beyond this number are counted, not stored
	Index maxPrintedEvents;     //!< the lines printed per event with reportLevel 2

	DiagnosticsCategory(const std::string& nameInit, const std::string& descriptionInit, Index reportLevelDefault,
		Index maxPrintedEventsDefault, const std::string& value0NameInit = "", const std::string& value1NameInit = "",
		Index maxReportedRecordsDefault = 100000);

	//! count an event; store and print it according to reportLevel; may be called from any thread
	void Event(const std::string& event, const std::string& item, Index itemNumber, const std::string& message,
		Real value0 = std::numeric_limits<Real>::quiet_NaN(), Real value1 = std::numeric_limits<Real>::quiet_NaN());

	//! count an event and store it according to reportLevel, without printing; returns the count of this event name,
	//! for a caller that prints the event itself (PyWarning); may be called from any thread
	Index CountAndStore(const std::string& event, const std::string& item, Index itemNumber, const std::string& message,
		Real value0 = std::numeric_limits<Real>::quiet_NaN(), Real value1 = std::numeric_limits<Real>::quiet_NaN());

	//! add n to the count of event, without a record and without printing: the statistics of solverStatistics; may be
	//! called from any thread
	void AddCount(const std::string& event, Index n);

	//! the counts by event name
	std::map<std::string, Index> GetCounts() const;
	//! the stored records
	std::vector<DiagnosticsRecord> GetRecords() const;
	//! the number of events since the last Reset()
	Index NumberOfEvents() const { return numberOfEvents.load(); }
	//! the events that were counted but not stored, as maxReportedRecords was reached
	Index NumberOfDroppedRecords() const;
	//! clear counts, records and the lines to print
	void Reset();
	//! print the lines that wait; only from the main thread, as pout calls Python
	void FlushMessages();
	//! the counts as one line: "event: count, ..."; empty if there are none
	std::string CountsString() const;
	//! the default report settings of this category
	void ResetSettings();

private:
	Index reportLevelDefault;
	Index maxPrintedEventsDefault;
	Index maxReportedRecordsDefault;
	mutable std::mutex mutex;
	std::atomic<Index> numberOfEvents;
	std::atomic<bool> messagesWaiting;
	std::map<std::string, Index> counts;
	std::vector<DiagnosticsRecord> records;
	Index droppedRecords;
	std::vector<std::string> messages;  //!< the lines to print, in the order of the events
};

//! exudyn.diagnostics: the categories and the context of the events (the system and the time that are solved)
class PyDiagnostics
{
public:
	DiagnosticsCategory localIterations;  //!< iterations of an item inside its evaluation that failed
	DiagnosticsCategory itemWarnings;     //!< an item outside its valid range
	DiagnosticsCategory solver;           //!< events of the solvers: initial conditions, fallbacks
	DiagnosticsCategory deprecation;      //!< the uses of deprecated names
	DiagnosticsCategory warnings;         //!< the warnings without a category of their own, from C++ (PyWarning) and Python (diagnostics.Warn)
	DiagnosticsCategory solverStatistics; //!< the counts of the solvers - solves, steps, iterations, Jacobians; statistics, not events, so not in Categories()

	std::atomic<Index> contextSystemNumber; //!< the system of the running solver, -1 outside
	std::atomic<Real> contextTime;          //!< the time of the step being computed, NaN outside a solver
	Index eventsAtStartOfSolve;             //!< the number of events when the last solver started, for its summary

	PyDiagnostics();

	//! the categories of events, in the order of the summary; without solverStatistics
	std::vector<DiagnosticsCategory*> Categories();
	//! the number of events of all categories
	Index NumberOfEvents();
	//! clear all categories and solverStatistics
	void Reset();
	//! print the lines of all categories that wait; only from the main thread
	void FlushMessages();
	//! the non-zero counts of all categories, one line each; empty if there are none
	std::string SummaryString();
};

extern PyDiagnostics pyDiagnostics;

#endif
