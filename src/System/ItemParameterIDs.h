/** ***********************************************************************************************
* @brief		The parameter IDs of the items: ID = parameterIDFactor*typeNumber + number
* @details		Details:
				- every item type has a number t (typeNumber, from 1, generated in definition order);
				  its parameters are numbered from 0 (number), the visualization parameters after the others
				- the generated Main classes give their table (the names sorted, for the search by name)
				  and switch on the number in GetParameterByNumber / SetParameterByNumber
				- an ID carries its item type, so an ID of another item type is refused
				- docs/dev/internals/itemHandles.md, section 2
*
* @author		Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use		Implemented by Anthropic Claude Code
* @date			2026-12-04 (created)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
* @note			Bug reports, support and further information:
* 				- email: johannes.gerstmayr@uibk.ac.at
* 				- weblink: https://github.com/jgerstmayr/EXUDYN
*
************************************************************************************************ */
#ifndef ITEMPARAMETERIDS__H
#define ITEMPARAMETERIDS__H

#include "Utilities/BasicDefinitions.h"
#include <pybind11/pybind11.h>
namespace py = pybind11;

//! the factor of the type number in an ID; far above the number of parameters of any item
const Index parameterIDFactor = 1024;

//! a name of a parameter and its number; a deprecated name carries the message of its warning
struct ParameterIDEntry
{
	const char* name;
	Index number;
	const char* deprecation = nullptr;
};

//! the parameters of an item type, generated per type (GetParameterIDTable)
struct ParameterIDTable
{
	Index typeNumber;						//!< t of ID = parameterIDFactor*t + number
	const char* typeName;					//!< the class name, e.g. "ObjectMassPoint"
	Index numberOfParameters;				//!< numbers 0 .. numberOfParameters-1
	Index firstVisualizationParameter;		//!< the numbers from this on are the visualization parameters ('V...')
	Index numberOfEntries;					//!< the names, the deprecated ones included
	const ParameterIDEntry* entries;		//!< sorted by name
};

//! the number of the parameter given by its name (str) or its ID (int) for the item type of table; a deprecated name
//! warns; an unknown name, an ID of another item type or another kind of argument raise; where names the function
//! for the message, e.g. "GetObjectParameter"
Index ParameterNumber(const ParameterIDTable& table, const py::object& parameter, const char* where);

//! the number of the parameter with this name, -1 if there is none; a deprecated name warns
Index ParameterNumberFromName(const ParameterIDTable& table, const STDstring& name);

//! raises an ExudynValueError for a key of the dictionary d of an item that is neither a parameter of its type (table)
//! nor typeKey ("objectType", ...), with the closest names; where names the function for the message, e.g. "AddObject"
void CheckDictionaryKeys(const ParameterIDTable& table, const py::dict& d, const char* typeKey, const char* where);

//! the name of the parameter of this number
const char* ParameterName(const ParameterIDTable& table, Index number);

//! the names of the parameters, in the order of their numbers, separated by ', '; for the messages; the numbers below
//! endNumber (-1: all), with topLevelOnly not the parameters of a group (a path with '.')
STDstring ParameterNames(const ParameterIDTable& table, Index endNumber = -1, bool topLevelOnly = false);

//! the class name of a type number of the parameter IDs, "" if there is none
const char* ParameterTypeName(Index typeNumber);

//! raises: the parameter of this number cannot be read (write=false) or written (write=true)
void RaiseParameterNotAccessible(const ParameterIDTable& table, Index number, bool write);

#endif
