/** ***********************************************************************************************
* @brief        exudyn.diagnostics: the counts and records of what happened in a run, see Diagnostics.h
*
* @author       Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use       Implemented by Anthropic Claude Code
* @date         2026-11-22 (generated)
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
*
************************************************************************************************ */

#include "Main/Diagnostics.h"
#include "Utilities/BasicFunctions.h"
#include <cmath>

PyDiagnostics pyDiagnostics;
extern bool suppressWarnings; //exudyn.config.suppressWarnings, in Stdoutput.cpp: no printing of any category

DiagnosticsCategory::DiagnosticsCategory(const std::string& nameInit, const std::string& descriptionInit,
	Index reportLevelDefaultInit, Index maxPrintedEventsDefaultInit, const std::string& value0NameInit,
	const std::string& value1NameInit, Index maxReportedRecordsDefaultInit) :
	name(nameInit), description(descriptionInit), value0Name(value0NameInit), value1Name(value1NameInit),
	reportLevelDefault(reportLevelDefaultInit), maxPrintedEventsDefault(maxPrintedEventsDefaultInit),
	maxReportedRecordsDefault(maxReportedRecordsDefaultInit), numberOfEvents(0), messagesWaiting(false), droppedRecords(0)
{
	ResetSettings();
}

void DiagnosticsCategory::ResetSettings()
{
	reportLevel = reportLevelDefault;
	maxReportedRecords = maxReportedRecordsDefault;
	maxPrintedEvents = maxPrintedEventsDefault;
}

Index DiagnosticsCategory::CountAndStore(const std::string& event, const std::string& item, Index itemNumber,
	const std::string& message, Real value0, Real value1)
{
	std::lock_guard<std::mutex> lock(mutex);
	numberOfEvents++;
	Index count = ++counts[event];
	if (reportLevel < 1) { return count; }

	if ((Index)records.size() < maxReportedRecords)
	{
		records.push_back(DiagnosticsRecord({ event, item, itemNumber, pyDiagnostics.contextSystemNumber.load(),
			pyDiagnostics.contextTime.load(), value0, value1, message }));
	}
	else { droppedRecords++; }
	return count;
}

void DiagnosticsCategory::Event(const std::string& event, const std::string& item, Index itemNumber,
	const std::string& message, Real value0, Real value1)
{
	Index count = CountAndStore(event, item, itemNumber, message, value0, value1);
	if (reportLevel >= 2 && count <= maxPrintedEvents && !suppressWarnings)
	{
		Index systemNumber = pyDiagnostics.contextSystemNumber.load();
		Real time = pyDiagnostics.contextTime.load();
		std::lock_guard<std::mutex> lock(mutex);
		std::string line = "diagnostics." + name + ": " + item;
		if (itemNumber >= 0) { line += " " + EXUstd::ToString(itemNumber); }
		if (systemNumber >= 0) { line += " of mbs " + EXUstd::ToString(systemNumber); }
		if (!std::isnan(time)) { line += " at t = " + EXUstd::ToString(time); }
		line += ": " + message;
		if (count == maxPrintedEvents) { line += " (further '" + event + "' events are only counted, see exudyn.diagnostics." + name + ")"; }
		messages.push_back(line);
		messagesWaiting = true;
	}
}

void DiagnosticsCategory::AddCount(const std::string& event, Index n)
{
	std::lock_guard<std::mutex> lock(mutex);
	numberOfEvents += n;
	counts[event] += n;
}

std::map<std::string, Index> DiagnosticsCategory::GetCounts() const
{
	std::lock_guard<std::mutex> lock(mutex);
	return counts;
}

std::vector<DiagnosticsRecord> DiagnosticsCategory::GetRecords() const
{
	std::lock_guard<std::mutex> lock(mutex);
	return records;
}

Index DiagnosticsCategory::NumberOfDroppedRecords() const
{
	std::lock_guard<std::mutex> lock(mutex);
	return droppedRecords;
}

void DiagnosticsCategory::Reset()
{
	std::lock_guard<std::mutex> lock(mutex);
	counts.clear();
	records.clear();
	messages.clear();
	droppedRecords = 0;
	numberOfEvents = 0;
	messagesWaiting = false;
}

void DiagnosticsCategory::FlushMessages()
{
	if (!messagesWaiting.load()) { return; } //the usual case: no lock
	std::vector<std::string> lines;
	{
		std::lock_guard<std::mutex> lock(mutex);
		lines.swap(messages);
		messagesWaiting = false;
	}
	for (const std::string& line : lines) { pout << line << "\n"; }
}

std::string DiagnosticsCategory::CountsString() const
{
	std::lock_guard<std::mutex> lock(mutex);
	std::string s;
	for (const auto& item : counts)
	{
		if (s.size()) { s += ", "; }
		s += item.first + ": " + EXUstd::ToString(item.second);
	}
	return s;
}

PyDiagnostics::PyDiagnostics() :
	localIterations("localIterations", "iterations of an item inside its own evaluation that did not converge; the solver continues, the force of the item is wrong in that evaluation", 0, 10, "iterations", "residual"),
	itemWarnings("itemWarnings", "an item left its valid range, e.g. a sliding joint at the end of its chain", 2, 1, "value"),
	solver("solver", "events of the solvers, e.g. initial conditions that violate the constraints, a fallback of the linear solver", 2, 1),
	deprecation("deprecation", "the uses of deprecated names, by source and name", 0, 10),
	warnings("warnings", "the warnings without a category of their own, by their class '<area>.<name>', from the C++ core and from the Python library", 2, 10, "", "", 1000),
	solverStatistics("solverStatistics", "the counts of the static and dynamic solvers: solves, steps, Newton iterations, Jacobians, discontinuous iterations, rejected steps", 0, 0),
	contextSystemNumber(-1), contextTime(std::numeric_limits<Real>::quiet_NaN()), eventsAtStartOfSolve(0)
{
}

std::vector<DiagnosticsCategory*> PyDiagnostics::Categories()
{
	return { &localIterations, &itemWarnings, &solver, &deprecation, &warnings };
}

Index PyDiagnostics::NumberOfEvents()
{
	Index n = 0;
	for (DiagnosticsCategory* category : Categories()) { n += category->NumberOfEvents(); }
	return n;
}

void PyDiagnostics::Reset()
{
	for (DiagnosticsCategory* category : Categories()) { category->Reset(); }
	solverStatistics.Reset();
}

void PyDiagnostics::FlushMessages()
{
	for (DiagnosticsCategory* category : Categories()) { category->FlushMessages(); }
}

std::string PyDiagnostics::SummaryString()
{
	std::string s;
	for (DiagnosticsCategory* category : Categories())
	{
		std::string counts = category->CountsString();
		if (counts.size()) { s += "  " + category->name + ": " + counts + "\n"; }
	}
	return s;
}
