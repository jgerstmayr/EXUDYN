/** ***********************************************************************************************
* @class	    MainSensor
* @brief		Class for main Sensors (all handling, python interfaces, etc. to CSensors)
* @details		Details:
 				- Sensors measure OutputVariables of objects, nodes, markers and loads
*
* @author		Gerstmayr Johannes (Original implementation / Maintainer / Prompting)
* @AI-use		Modified by Anthropic Claude Code
* @date			2020-01-24 (generated)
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
#ifndef MAINSENSOR__H
#define MAINSENSOR__H

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemParameterIDs.h"

#include <pybind11/pybind11.h>      //! include pybind for dictionary access
#include <pybind11/stl.h>           //! needed for stl-casts; otherwise py::cast with std::vector<Real> crashes!!!

namespace py = pybind11;            //! "py" used throughout in code

//! this is the general CSensor interface class, needed to list all Sensor Objects
class MainSensor
{
protected:
	STDstring name;
public:
	virtual ~MainSensor() {} //added for correct deletion of derived classes
	virtual MainSensor* GetClone() const { return new MainSensor(*this); }

	virtual STDstring& GetName() { return name; }
	virtual const STDstring& GetName() const { return name; }

	virtual const char* GetTypeName() const { SysError("Invalid call to MainSensor::GetTypeName");  return "MainSensor::Invalid"; }

	virtual void SetWithDictionary(const py::dict& d) { SysError("Invalid call to MainSensor::SetWithDictionary"); }
	virtual py::dict GetDictionary() const { SysError("Invalid call to MainSensor::GetDictionary");  return py::dict(); }

	//! Get const pointer to computational base class item
	virtual CSensor* GetCSensor() const { SysError("Invalid call to MainSensor::GetCSensor");  return NULL; }
	//! Set pointer to computational base class item (do this only in object factory; type is NOT CHECKED!!!)
	virtual void SetCSensor(CSensor* pCSensor) { SysError("Invalid call to MainSensor::SetCSensor"); }

	//! Get const pointer to visualization base class item
	virtual VisualizationSensor* GetVisualizationSensor() const { SysError("Invalid call to MainSensor::GetVisualizationSensor");  return NULL; }
	//! Set pointer to computational base class item (do this only in object factory; type is NOT CHECKED!!!)
	virtual void SetVisualizationSensor(VisualizationSensor* pVisualizationSensor) { SysError("Invalid call to MainSensor::SetVisualizationSensor"); }

	//! Check consistency prior to CSystem::Assemble(); needs to find all possible violations such that Assemble() would fail; override by according classes
	virtual bool CheckPreAssembleConsistency(const MainSystem& mainSystem, STDstring& errorString) const { return true; }

	//! GetSensorOutput with configuration; copies values==>slow!; can be scalar or vector-valued! maps to CSensor GetSensorValues(...)
	virtual py::object GetSensorValues(const CSystemData& cSystemData, ConfigurationType configuration = ConfigurationType::Current) const;

	//! get stored internal sensor data (Matrix containing time and sensor values in rows)
	virtual py::array_t<Real>  GetInternalStorage();

	//! the parameters of the item type: their names, numbers and the type number of the IDs (System/ItemParameterIDs.h)
	virtual const ParameterIDTable& GetParameterIDTable() const { SysError("Invalid call to MainSensor::GetParameterIDTable"); static ParameterIDTable table{}; return table; }
	//! Get (read) the parameter of this number; the number comes from ParameterNumber(GetParameterIDTable(), ...)
	virtual py::object GetParameterByNumber(Index number) const { SysError("Invalid call to MainSensor::GetParameterByNumber"); return py::object(); }
	//! Set (write) the parameter of this number to value
	virtual void SetParameterByNumber(Index number, const py::object& value) { SysError("Invalid call to MainSensor::SetParameterByNumber"); }

};

#endif
