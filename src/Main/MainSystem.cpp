/** ***********************************************************************************************
* @class        MainSystem
* @brief		MainSystem and ObjectFactory
* @details		Details:
				- handling of CSystem
				- initialization
				- pybind11 interface
				- object factory
*
* @author		Gerstmayr Johannes (Original implementation / Maintainer / Prompting)
* @AI-use		Modified by Anthropic Claude Code
* @date			2018-05-17 (generated)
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

#include <chrono> //sleep_for()
#include <thread>

#include "Main/MainSystemData.h"
#include "Main/MainSystem.h"
#include "Pymodules/PybindUtilities.h"

#include "Pymodules/PyGeneralContact.h"
#include "Utilities/ExceptionsTemplates.h" //for exceptions in solver steps
#include "System/versionCpp.h"

#include "Main/Experimental.h"
#include "Graphics/BodyGraphicsDataPython.h" //GraphicsDataContext (#2304)
#include "Graphics/VisualizationItemHelpers.h" //VisualizationMarkerData (#4120)
#include "Main/ItemHandles.h"
extern PySpecial pySpecial;			//! special features; affects exudyn globally; treat with care

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  SYSTEM FUNCTIONS
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

//! build main system (unconventional way!)
MainSystem::MainSystem()
{
	cSystem.GetSystemData().SetMainSystemBacklink(this);
	this->mainSystemData.SetCSystemData(&(cSystem.GetSystemData()));
	this->LinkToVisualizationSystem(); //links the system to be rendered in OpenGL
	this->SetInteractiveMode(false);

	this->SetMainSystemIndex(-1); //indicates that there is no system container so far
	this->SetMainSystemContainer(nullptr);

	//=> Reset() is called in MainSystemContainer!
}



//! reset all lists and deallocate memory
void MainSystem::Reset()
{
	SystemAccessGuard systemAccess(*GetCSystem().GetPostProcessData(), true); //the render thread does not read the items meanwhile (#3239)
	mainSystemData.Reset(); //
	GetCSystem().GetSystemData().Reset();
	GetCSystem().GetPythonUserFunctions().Reset();
	GetCSystem().Initialize();
	GetCSystem().GetPostProcessData()->Reset();
	GetCSystem().ResetGeneralContacts();

	visualizationSystem.Reset();

	interactiveMode = false;
	symbolicVariables = py::none(); //a new, empty scope when used next (#3208)
	handleToken.Renew(); //the item handles of the system expire
	ClearCreateInfo();
}

//! forget what the Create functions added (createInfo of the handles, stored in systemVariables by mainSystemExtensions.py):
//! at a reset and at a deletion, which moves the numbers of the items
void MainSystem::ClearCreateInfo()
{
	if (systemVariables.contains("createInfo")) { systemVariables.attr("pop")("createInfo"); }
}

//! the scope of the named symbolic variables of the model (#3208): an exudyn.symbolic.VariableSet, created when first used
py::object MainSystem::GetSymbolicVariables()
{
	if (!symbolicVariables || symbolicVariables.is_none())
	{
		symbolicVariables = py::module_::import("exudyn").attr("symbolic").attr("VariableSet")();
	}
	return symbolicVariables;
}

void MainSystem::SystemHasChanged()
{
	if (!HasMainSystemContainer()) { PyWarning("system.noSystemContainer", "MainSystem has not been yet linked to a system container. Having a MainSystem mbs, you should do first:\nSC=exudyn.SystemContainer()\nSC.AppendSystem(mbs)\n"); }
	GetCSystem().SystemHasChanged();
	GetVisualizationSystem().SetSystemHasChanged(true);
}

//! consistent saving template; flag is related to graphicsData (objects only)
template <typename ItemType>
auto AddItemsToList = [](py::dict& dict, const STDstring& dictName, const ResizableArray<ItemType*>& items) {
	auto itemList = py::list();
	for (ItemType* item : items) {
		itemList.append(item->GetDictionary());
	}
	dict[dictName.c_str()] = itemList;
};


//! function for getting all data and state; for pickling
py::dict MainSystem::GetDictionary() const
{
	auto d = py::dict();
	d["__version__"] = EXUstd::exudynVersion;

	if (GetCSystem().GetGeneralContacts().NumberOfItems() != 0)
	{
		PyWarning("system.generalContactNotCopied", STDstring("GetDictionary (pickle/copy): MainSystem contains GeneralContact which cannot be copied!"));
	}

	//const CSystemData& csd = GetCSystem().GetSystemData();
	const MainSystemData& msd = GetMainSystemData();

	AddItemsToList<MainNode>(d, "nodeList", msd.GetMainNodes());

	//AddItemsToList<MainObject>(d, "objectList", msd.GetMainObjects());
	auto itemList = py::list();
	for (MainObject* item : msd.GetMainObjects()) 
	{
		if (item->GetCObject()->HasUserFunction())
		{
			if (pySpecial.exceptions.dictionaryNonCopyable)
			{
				PyError(STDstring("GetDictionary (pickle/copy): MainSystem object '") + item->GetName() + "' has a user function which cannot be copied!", PyErrorType::modelError);
			}
		}
		itemList.append(item->GetDictionary(true));
	}
	d["objectList"] = itemList;

	AddItemsToList<MainMarker>(d, "markerList", msd.GetMainMarkers());
	AddItemsToList<MainLoad>(d, "loadList", msd.GetMainLoads());
	AddItemsToList<MainSensor>(d, "sensorList", msd.GetMainSensors());
	py::list materialList; //the materials (#3522)
	for (const MainMaterial* material : msd.GetMainMaterials()) { materialList.append(material->GetDictionary()); }
	d["materialList"] = materialList;

	auto userFunctions = py::dict();
	userFunctions["preStepFunction"] = cSystem.GetPythonUserFunctions().preStepFunction.GetPythonDictionary();
	userFunctions["postStepFunction"] = cSystem.GetPythonUserFunctions().postStepFunction.GetPythonDictionary();
	userFunctions["postNewtonFunction"] = cSystem.GetPythonUserFunctions().postNewtonFunction.GetPythonDictionary();
	userFunctions["preNewtonResidualFunction"] = cSystem.GetPythonUserFunctions().preNewtonResidualFunction.GetPythonDictionary();
	userFunctions["preStageFunction"] = cSystem.GetPythonUserFunctions().preStageFunction.GetPythonDictionary();
	userFunctions["systemJacobianFunction"] = cSystem.GetPythonUserFunctions().systemJacobianFunction.GetPythonDictionary();
	d["userFunctions"] = userFunctions;

	auto settings = py::dict();
	settings["interactiveMode"] = interactiveMode;
	d["settings"] = settings;

	d["variables"] = variables;
	d["systemVariables"] = systemVariables;
	//the names and values of the scope of the symbolic variables (#3208)
	auto symbolic = py::list();
	if (symbolicVariables && !symbolicVariables.is_none())
	{
		for (const auto& name : symbolicVariables.attr("GetNames")())
		{
			symbolic.append(py::make_tuple(name, symbolicVariables.attr("Get")(name).attr("Evaluate")()));
		}
	}
	d["symbolicVariables"] = symbolic;

	//missing:
	//d["cSystemData"]
	//d["cData"]

	return d;
}

//! function for setting all data from dict; for pickling
void MainSystem::SetDictionary(const py::dict& d)
{
	Reset();

	if (EXUstd::exudynVersion != py::cast<STDstring>(d["__version__"]) && pySpecial.exceptions.dictionaryVersionMismatch)
	{
		PyError(STDstring("SetDictionary: Exudyn version is ") + EXUstd::exudynVersion +
			", but loaded dictionary has been built with version " + py::cast<STDstring>(d["__version__"])+"; you can disable this exception in exudyn.special.exceptions", PyErrorType::valueError);
	}

	//const MainSystemData& msd = GetMainSystemData();
	//const CSystemData& csd = GetCSystem().GetSystemData();

	py::list nodeList   = py::cast<py::list>(d["nodeList"]);
	py::list objectList = py::cast<py::list>(d["objectList"]);
	py::list markerList = py::cast<py::list>(d["markerList"]);
	py::list loadList   = py::cast<py::list>(d["loadList"]);
	py::list sensorList = py::cast<py::list>(d["sensorList"]);
	if (d.contains("materialList")) //the materials first: objects refer to them (#3522)
	{
		for (auto item : py::cast<py::list>(d["materialList"])) { PyAddMaterial(py::cast<py::dict>(item)); }
	}
	for (auto item : nodeList  ) { mainObjectFactory.AddMainNode(*this, py::cast<py::dict>(item)); }
	for (auto item : objectList) { mainObjectFactory.AddMainObject(*this, py::cast<py::dict>(item)); }
	for (auto item : markerList) { mainObjectFactory.AddMainMarker(*this, py::cast<py::dict>(item)); }
	for (auto item : loadList  ) { mainObjectFactory.AddMainLoad(*this, py::cast<py::dict>(item)); }
	for (auto item : sensorList) { mainObjectFactory.AddMainSensor(*this, py::cast<py::dict>(item)); }

	cSystem.GetPythonUserFunctions().preStepFunction.SetPythonObject(d["userFunctions"]["preStepFunction"]);
	cSystem.GetPythonUserFunctions().postStepFunction.SetPythonObject(d["userFunctions"]["postStepFunction"]);
	cSystem.GetPythonUserFunctions().postNewtonFunction.SetPythonObject(d["userFunctions"]["postNewtonFunction"]);
	cSystem.GetPythonUserFunctions().preNewtonResidualFunction.SetPythonObject(d["userFunctions"]["preNewtonResidualFunction"]);
	if (py::cast<py::dict>(d["userFunctions"]).contains("preStageFunction")) //not in the dictionaries before #3535
	{
		cSystem.GetPythonUserFunctions().preStageFunction.SetPythonObject(d["userFunctions"]["preStageFunction"]);
	}
	cSystem.GetPythonUserFunctions().systemJacobianFunction.SetPythonObject(d["userFunctions"]["systemJacobianFunction"]);

	interactiveMode = py::cast<bool>(d["settings"]["interactiveMode"]);

	variables = d["variables"];
	systemVariables = d["systemVariables"];
	if (d.contains("symbolicVariables"))
	{
		for (const auto& entry : py::cast<py::list>(d["symbolicVariables"]))
		{
			py::tuple nameValue = py::cast<py::tuple>(entry);
			GetSymbolicVariables().attr("Add")(nameValue[0], nameValue[1]);
		}
	}
}

MainSystemContainer& MainSystem::GetMainSystemContainer() 
{
	return *mainSystemContainerBacklink; 
}
const MainSystemContainer& MainSystem::GetMainSystemContainerConst() const
{ 
	return *mainSystemContainerBacklink; 
}

//!  if interAciveMode == true: causes Assemble() to be called; this guarantees that the system is always consistent to be drawn
void MainSystem::InteractiveModeActions()
{
	if (GetInteractiveMode())
	{
		GetCSystem().Assemble(*this);
		GetCSystem().GetPostProcessData()->SendRedrawSignal();
	}
}

//! set user function to be called by solvers at beginning of step (static or dynamic step)
void MainSystem::PySetPreStepUserFunction(const py::object& value)
{
    GenericExceptionHandling([&]
    {
		cSystem.GetPythonUserFunctions().preStepFunction.SetPythonUserFunction(value);

		cSystem.GetPythonUserFunctions().mainSystem = this;
    }, "MainSystem::SetPreStepUserFunction: argument must be Python function or 0");
}

//! set user function to be called by solvers at beginning of step (static or dynamic step)
py::object MainSystem::PyGetPreStepUserFunction(bool asDict)
{
	return cSystem.GetPythonUserFunctions().preStepFunction.GetPythonDictionary();
}

//! set user function to be called by solvers at end of step, just before writing results (static or dynamic step)
void MainSystem::PySetPostStepUserFunction(const py::object& value)
{
	GenericExceptionHandling([&]
		{
			cSystem.GetPythonUserFunctions().postStepFunction.SetPythonUserFunction(value);

			cSystem.GetPythonUserFunctions().mainSystem = this;
		}, "MainSystem::SetPostStepUserFunction: argument must be Python function or 0");
}

//! set user function to be called by solvers at beginning of step (static or dynamic step)
py::object MainSystem::PyGetPostStepUserFunction(bool asDict)
{
	return cSystem.GetPythonUserFunctions().postStepFunction.GetPythonDictionary();
}

//! set user function to be called immediately after Newton (after an update of the solution has been computed, but before discontinuous iteration)
void MainSystem::PySetPostNewtonUserFunction(const py::object& value)
{
    GenericExceptionHandling([&]
    {
		//cSystem.GetPythonUserFunctions().postNewtonFunction.userFunction = EPyUtils::GetSTDfunction< std::function<StdVector2D(const MainSystem & mainSystem, Real t)>>(value, "MainSystem::SetPostNewtonUserFunction");
		cSystem.GetPythonUserFunctions().postNewtonFunction.SetPythonUserFunction(value);
		
		cSystem.GetPythonUserFunctions().mainSystem = this;
    }, "MainSystem::SetPostNewtonUserFunction: argument must be Python function or 0");
}

py::object MainSystem::PyGetPostNewtonUserFunction(bool asDict)
{
	return cSystem.GetPythonUserFunctions().postNewtonFunction.GetPythonDictionary();
}

//! set user function to be called by solvers at beginning of step (static or dynamic step)
void MainSystem::PySetPreNewtonResidualUserFunction(const py::object& value)
{
	GenericExceptionHandling([&]
		{
			cSystem.GetPythonUserFunctions().preNewtonResidualFunction.SetPythonUserFunction(value);

			cSystem.GetPythonUserFunctions().mainSystem = this;
		}, "MainSystem::SetPreStepUserFunction: argument must be Python function or 0");
}

//! set user function to be called by solvers at beginning of step (static or dynamic step)
py::object MainSystem::PyGetPreNewtonResidualUserFunction(bool asDict)
{
	return cSystem.GetPythonUserFunctions().preNewtonResidualFunction.GetPythonDictionary();
}

//! set the user function called by the solvers at the time of each stage, before the system is evaluated there (#3535)
void MainSystem::PySetPreStageUserFunction(const py::object& value)
{
	GenericExceptionHandling([&]
		{
			cSystem.GetPythonUserFunctions().preStageFunction.SetPythonUserFunction(value);

			cSystem.GetPythonUserFunctions().mainSystem = this;
		}, "MainSystem::SetPreStageUserFunction: argument must be Python function or 0");
}

py::object MainSystem::PyGetPreStageUserFunction(bool asDict)
{
	return cSystem.GetPythonUserFunctions().preStageFunction.GetPythonDictionary();
}

//! set user function to be called by solvers at beginning of step (static or dynamic step)
void MainSystem::PySetSystemJacobianUserFunction(const py::object& value)
{
	GenericExceptionHandling([&]
		{
			cSystem.GetPythonUserFunctions().systemJacobianFunction.SetPythonUserFunction(value);

			cSystem.GetPythonUserFunctions().mainSystem = this;
		}, "MainSystem::SetPreStepUserFunction: argument must be Python function or 0");
}

//! set user function to be called by solvers at beginning of step (static or dynamic step)
py::object MainSystem::PyGetSystemJacobianUserFunction(bool asDict)
{
	return cSystem.GetPythonUserFunctions().systemJacobianFunction.GetPythonDictionary();
	return py::object();
}



//create a new general contact and add to system
PyGeneralContact& MainSystem::AddGeneralContact()
{
	PyGeneralContact* gContact = new PyGeneralContact();
	cSystem.GetGeneralContacts().Append((GeneralContact*)(gContact)); //(GeneralContact*)
	return (PyGeneralContact&)*cSystem.GetGeneralContacts().Last();
}

//obtain read/write access to general contact
PyGeneralContact& MainSystem::GetGeneralContact(Index generalContactNumber)
{
	if (generalContactNumber >= 0 && generalContactNumber < cSystem.GetGeneralContacts().NumberOfItems())
	{
		return (PyGeneralContact&)*cSystem.GetGeneralContacts().Last();
	}
	else
	{
		PyError("MainSystem::GeneralContact: access to invalid index " + EXUstd::ToString(generalContactNumber), PyErrorType::indexError);
		return (PyGeneralContact&)*cSystem.GetGeneralContacts().Last(); //code not reached ...
	}
}

//delete general contact, resort indices
void MainSystem::DeleteGeneralContact(Index generalContactNumber)
{
	if (generalContactNumber >= 0 && generalContactNumber < cSystem.GetGeneralContacts().NumberOfItems())
	{
		delete cSystem.GetGeneralContacts()[generalContactNumber];
		cSystem.GetGeneralContacts().Remove(generalContactNumber); //rearrange array
	}
	else
	{
		PyError("MainSystem::DeleteGeneralContact: access to invalid index " + EXUstd::ToString(generalContactNumber), PyErrorType::indexError);
	}

}

Index MainSystem::NumberOfGeneralContacts() const
{
	return cSystem.GetGeneralContacts().NumberOfItems();
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  VISUALIZATION FUNCTIONS
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

	//! set rendering true/false
void MainSystem::ActivateRendering(bool flag)
{
	visualizationSystem.ActivateRendering(flag);
}

//! this function links the VisualizationSystem to a render engine, such that the changes in the graphics structure drawn upon updates, etc.
//  This function is called on creation of a main system and automatically links to renderer
bool MainSystem::LinkToVisualizationSystem()
{
	visualizationSystem.LinkToSystemData(&GetCSystem().GetSystemData());
	visualizationSystem.LinkToMainSystem(this);
	visualizationSystem.LinkPostProcessData(GetCSystem().GetPostProcessData());
	visualizationSystem.ActivateRendering(true); //activate rendering on startup
	return true; 
}

//! for future, unregister mbs from renderer
bool MainSystem::UnlinkVisualizationSystem()
{
	return true;
}

//! interrupt further computation until user input --> 'pause' function
void MainSystem::WaitForUserToContinue(bool printMessage, bool deprecationWarning)
{ 
	if (deprecationWarning) { PyDeprecated("functions", "MainSystem.WaitForUserToContinue", "MainSystem.WaitForUserToContinue(): function is deprecated; for SystemContainer SC use set SC.renderer.DoIdleTasks() instead"); }

	GetCSystem().GetPostProcessData()->WaitForUserToContinue(printMessage);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  NODE
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

py::dict MainSystem::GetAvailableFactoryItems()
{
	return GetMainObjectFactory().GetAvailableFactoryItems();
}

//! this is the hook to the object factory, handling all kinds of objects, nodes, ...
Index MainSystem::AddMainNode(const py::dict& d)
{
	SystemAccessGuard systemAccess(*GetCSystem().GetPostProcessData(), true); //the render thread does not read the items meanwhile (#3239)
	SystemHasChanged();
	Index ind = GetMainObjectFactory().AddMainNode(*this, d);
	InteractiveModeActions();
	return ind;
};

NodeIndex MainSystem::AddMainNodePyClass(const py::object& pyObject)
{
	py::dict dictObject;
	Index itemIndex = 0;

	try
	{
		if (py::isinstance<py::dict>(pyObject))
		{
			dictObject = py::cast<py::dict>(pyObject); //convert py::object to dict
		}
		else //must be itemInterface convertable to dict ==> otherwise raises pybind error
		{
			dictObject = py::dict(pyObject); //applies dict command to pyObject ==> converts object class to dictionary
		}
		itemIndex = AddMainNode(dictObject);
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
		//will fail, if dictObject is invalid: PyError("Error in AddNode(...) with dictionary=\n" + EXUstd::ToString(dictObject) +
		PyError(STDstring("Error in AddNode(...):") +
			"\nCheck your python code (negative indices, invalid or undefined parameters, ...)\nException message=\n" + STDstring(ex.what()));
		//not needed due to change of PyError: throw(ex); //avoid multiple exceptions trown again (don't know why!)!
	}
	catch (...) //any other exception
	{
		PyError(STDstring("Error in AddNode(...):") +
			"\nCheck your python code (negative indices, invalid or undefined parameters, ...)\n");
	}
	return Handle<NodeIndex>(itemIndex);


	//if (py::isinstance<py::dict>(pyObject))
	//{
	//	py::dict dictObject = py::cast<py::dict>(pyObject); //convert py::object to dict
	//	return AddMainNode(dictObject);

	//}
	//else //must be itemInterface convertable to dict ==> otherwise raises pybind error
	//{
	//	py::dict dictObject = py::dict(pyObject); //applies dict command to pyObject ==> converts object class to dictionary
	//	return AddMainNode(dictObject);
	//}
}

//! Consistently deleta a MainNode from Python
void MainSystem::PyDeleteNode(const py::object& nodeNumber, bool suppressWarnings)
{
	SystemAccessGuard systemAccess(*GetCSystem().GetPostProcessData(), true); //the render thread does not read the items meanwhile (#3239)
	Index deleteItemNumber = EPyUtils::ItemIndexFromPython<NodeIndex>(nodeNumber);
	SystemHasChanged();
	ClearCreateInfo();
	DeleteNode(deleteItemNumber, suppressWarnings);
	InteractiveModeActions();
}

//! Consistently deleta a MainNode from Python
void MainSystem::DeleteNode(Index deleteItemNumber, bool suppressWarnings)
{
	if (EXUstd::IndexIsInRange(deleteItemNumber, 0, mainSystemData.GetMainNodes().NumberOfItems()))
	{
		//delete Node pointers:
		delete GetCSystem().GetSystemData().GetCNodes()[deleteItemNumber];
		delete GetVisualizationSystem().GetVisualizationSystemData().GetVisualizationNodes()[deleteItemNumber];
		delete GetMainSystemData().GetMainNodes()[deleteItemNumber];

		//remove item from list
		GetCSystem().GetSystemData().GetCNodes().Remove(deleteItemNumber);
		GetVisualizationSystem().GetVisualizationSystemData().GetVisualizationNodes().Remove(deleteItemNumber);
		GetMainSystemData().GetMainNodes().Remove(deleteItemNumber);

		//adapt standard names
		STDstring nodeStr = "node";

		for (Index i = deleteItemNumber; i < GetMainSystemData().GetMainNodes().NumberOfItems(); i++)
		{
			MainNode* node = GetMainSystemData().GetMainNodes()[i];
			if (node->GetName() == nodeStr + EXUstd::ToString(i + 1))
			{
				node->GetName() = nodeStr + EXUstd::ToString(i);
			}
		}

		//change indices in objects:
		Index cntObjects = 0;
		for (auto* item : GetCSystem().GetSystemData().GetCObjects())
		{
			for (Index i = 0; i < item->GetNumberOfNodes(); i++)
			{
				if (item->GetNodeNumber(i) == deleteItemNumber)
				{
					if (!suppressWarnings) {
						PyWarning("system.deleteNodeUsed", "DeleteNode: Object with ID " +
							EXUstd::ToString(cntObjects) +
							" references to deleted node " +
							EXUstd::ToString(deleteItemNumber));
					}
					item->SetNodeNumber(i, EXUstd::InvalidIndex);
				}
				else if (item->GetNodeNumber(i) > deleteItemNumber)
				{
					item->SetNodeNumber(i, item->GetNodeNumber(i) - 1);
				}
			}
			cntObjects++;
		}

		//change indices in markers:
		Index cntMarkers = 0;
		for (auto* item : GetCSystem().GetSystemData().GetCMarkers())
		{
			if (EXUstd::IsOfType(item->GetType(), Marker::Node)) //might also be Marker::Body
			{
				for (Index i = 0; i < item->GetNumberOfNodes(); i++) //several nodes: MarkerNodeUser (#3236)
				{
					if (item->GetNodeNumber(i) == deleteItemNumber) //also works for InvalidIndex
					{
						if (!suppressWarnings) {
							PyWarning("system.deleteNodeUsed", "DeleteNode: Marker with ID " +
								EXUstd::ToString(cntMarkers) +
								" references to deleted node " +
								EXUstd::ToString(deleteItemNumber));
						}
						item->SetNodeNumber(EXUstd::InvalidIndex, i);
					}
					else if (item->GetNodeNumber(i) > deleteItemNumber)
					{
						item->SetNodeNumber(item->GetNodeNumber(i) - 1, i);
					}
				}
			}
			cntMarkers++;
		}

		//change indices in sensors:
		Index cntSensors = 0;
		for (auto* item : GetCSystem().GetSystemData().GetCSensors())
		{
			//pout << "sensor" << cntSensors << ": type = " << GetSensorTypeString(item->GetType()) << "\n";
			if (EXUstd::IsOfType(item->GetType(), SensorType::Node) )
			{
				if (item->GetNodeNumber() == deleteItemNumber)
				{
					if (!suppressWarnings) {
						PyWarning("system.deleteNodeUsed", "DeleteNode: Sensor with ID " +
							EXUstd::ToString(cntSensors) +
							" references to deleted node " +
							EXUstd::ToString(deleteItemNumber));
					}
					item->SetNodeNumber(EXUstd::InvalidIndex);
				}
				else if (item->GetNodeNumber() > deleteItemNumber)
				{
					item->SetNodeNumber(item->GetNodeNumber() - 1);
				}
			}
			cntSensors++;
		}

	}
	else
	{
		PyError(STDstring("MainSystem::DeleteNode: access to invalid node number ") + EXUstd::ToString(deleteItemNumber), PyErrorType::indexError);
	}
}


//! get node's dictionary by name; does not throw a error message
NodeIndex MainSystem::PyGetNodeNumber(STDstring nodeName)
{
	Index ind = EXUstd::GetIndexByName(mainSystemData.GetMainNodes(), nodeName);

	if (ind != EXUstd::InvalidIndex)
	{
		return Handle<NodeIndex>(ind);
	}
	else
	{
		return EXUstd::InvalidIndex;
	}
}

//! hook to read node's dictionary
py::dict MainSystem::PyGetNode(const py::object& itemIndex)
{
	Index nodeNumber = EPyUtils::ItemIndexFromPython<NodeIndex>(itemIndex);
	if (EXUstd::IndexIsInRange(nodeNumber, 0, mainSystemData.GetMainNodes().NumberOfItems()) )
	{
		return mainSystemData.GetMainNodes().GetItem(nodeNumber)->GetDictionary();
	}
	else
	{
		PyError(STDstring("MainSystem::GetNode: access to invalid node number ") + EXUstd::ToString(nodeNumber), PyErrorType::indexError);
		py::dict d;
		return d;
	}
}

////! get node's dictionary by name
//py::dict MainSystem::PyGetNodeByName(STDstring nodeName)
//{
//	Index ind = (Index)PyGetNodeNumber(nodeName);
//	if (ind != EXUstd::InvalidIndex) { return PyGetNode(ind); }
//	else
//	{
//		PyError(STDstring("MainSystem::GetNode: access to invalid node '") + nodeName + "'");
//		return py::dict();
//	}
//}

//! modify node's dictionary
void MainSystem::PyModifyNode(const py::object& itemIndex, py::dict nodeDict)
{
	SystemAccessGuard systemAccess(*GetCSystem().GetPostProcessData(), true); //the render thread does not read the items meanwhile (#3239)
	Index nodeNumber = EPyUtils::ItemIndexFromPython<NodeIndex>(itemIndex);
	if (EXUstd::IndexIsInRange(nodeNumber, 0, mainSystemData.GetMainNodes().NumberOfItems()))
	{
		SystemHasChanged();
		CheckDictionaryKeys(mainSystemData.GetMainNodes().GetItem(nodeNumber)->GetParameterIDTable(), nodeDict, "nodeType", "ModifyNode");
		mainSystemData.GetMainNodes().GetItem(nodeNumber)->SetWithDictionary(nodeDict);
		InteractiveModeActions();
	}
	else
	{
		PyError(STDstring("MainSystem::ModifyNode: access to invalid node number ") + EXUstd::ToString(nodeNumber), PyErrorType::indexError);
	}
}

////! modify node's dictionary
//void MainSystem::PyModifyNode(STDstring nodeName, py::dict d)
//{
//	Index nodeNumber = PyGetNodeNumber(nodeName);
//  if (EXUstd::IndexIsInRange(nodeNumber, 0, mainSystemData.GetMainNodes().NumberOfItems()))
//	{
//		return mainSystemData.GetMainNodes().GetItem(nodeNumber)->SetWithDictionary(d);
//	}
//	else
//	{
//		PyError(STDstring("ModifyNodeDictionary: access to invalid node '") + nodeName + "'");
//	}
//}

//! get node's default values, which helps for manual writing of python input
py::dict MainSystem::PyGetNodeDefaults(STDstring typeName)
{
	py::dict d;
	if (typeName.size() == 0) //in case of empty string-->return available default names!
	{
		PyError(STDstring("MainSystem::GetNodeDefaults: typeName needed'"), PyErrorType::valueError);
		return d;
	}
	
	MainNode* node = mainObjectFactory.CreateMainNode(*this, typeName); //create node with name

	if (node)
	{
		d = node->GetDictionary();
		delete node->GetCNode();
		delete node;
	}
	else
	{
		PyError(STDstring("MainSystem::GetNodeDefaults: unknown node type '") + typeName + "'", PyErrorType::valueError);
	}
	return d;
}

py::object MainSystem::PyGetNodeOutputVariable(const py::object& itemIndex, OutputVariableType variableType, ConfigurationType configuration) const
{

	Index nodeNumber = EPyUtils::ItemIndexFromPython<NodeIndex>(itemIndex);
	if (EXUstd::IndexIsInRange(nodeNumber, 0, mainSystemData.GetMainNodes().NumberOfItems()))
	{
		GetMainSystemData().RaiseIfNotConsistentNorReference("GetNodeOutput", configuration, nodeNumber, ItemType::Node);
		GetMainSystemData().RaiseIfNotOutputVariableTypeForReferenceConfiguration("GetNodeOutput", variableType, configuration, nodeNumber, ItemType::Node);

		return mainSystemData.GetMainNodes().GetItem(nodeNumber)->GetOutputVariable(variableType, configuration);
	}
	else
	{
		PyError(STDstring("MainSystem::GetNodeOutputVariable: access to invalid node number ") + EXUstd::ToString(nodeNumber), PyErrorType::indexError);
		return py::int_(EXUstd::InvalidIndex);
		//return py::object();
	}
}

//! get index in global ODE2 coordinate vector for first node coordinate
Index MainSystem::PyGetNodeODE2Index(const py::object& itemIndex) const
{
	Index nodeNumber = EPyUtils::ItemIndexFromPython<NodeIndex>(itemIndex);
	if (EXUstd::IndexIsInRange(nodeNumber, 0, mainSystemData.GetMainNodes().NumberOfItems()))
	{
		if (EXUstd::IsOfType(mainSystemData.GetMainNodes().GetItem(nodeNumber)->GetCNode()->GetNodeGroup(), CNodeGroup::ODE2variables)) //CNodeRigidBodyEP also has AEvariables
		{
			return mainSystemData.GetMainNodes().GetItem(nodeNumber)->GetCNode()->GetGlobalODE2CoordinateIndex();
		}
		else
		{
			PyError(STDstring("MainSystem::GetNodeODE2Index: access to invalid node number ") + EXUstd::ToString(nodeNumber) + ": not an ODE2 node", PyErrorType::indexError);
			return EXUstd::InvalidIndex;
		}
	}
	else
	{
		PyError(STDstring("MainSystem::GetNodeODE2Index: access to invalid node number ") + EXUstd::ToString(nodeNumber) + " (index does not exist)", PyErrorType::indexError);
		return EXUstd::InvalidIndex;
	}
}

//! get index in global ODE1 coordinate vector for first node coordinate
Index MainSystem::PyGetNodeODE1Index(const py::object& itemIndex) const
{
	Index nodeNumber = EPyUtils::ItemIndexFromPython<NodeIndex>(itemIndex);
	if (EXUstd::IndexIsInRange(nodeNumber, 0, mainSystemData.GetMainNodes().NumberOfItems()))
	{
		if (EXUstd::IsOfType(mainSystemData.GetMainNodes().GetItem(nodeNumber)->GetCNode()->GetNodeGroup(), CNodeGroup::ODE1variables)) //CNodeRigidBodyEP also has AEvariables
		{
			return mainSystemData.GetMainNodes().GetItem(nodeNumber)->GetCNode()->GetGlobalODE1CoordinateIndex();
		}
		else
		{
			PyError(STDstring("MainSystem::GetNodeODE1Index: access to invalid node number ") + EXUstd::ToString(nodeNumber) + ": not an ODE1 node", PyErrorType::indexError);
			return EXUstd::InvalidIndex;
		}
	}
	else
	{
		PyError(STDstring("MainSystem::GetNodeODE1Index: access to invalid node number ") + EXUstd::ToString(nodeNumber) + " (index does not exist)", PyErrorType::indexError);
		return EXUstd::InvalidIndex;
	}
}

//! get index in global AE coordinate vector for first node coordinate
Index MainSystem::PyGetNodeAEIndex(const py::object& itemIndex) const
{
	Index nodeNumber = EPyUtils::ItemIndexFromPython<NodeIndex>(itemIndex);
	if (EXUstd::IndexIsInRange(nodeNumber, 0, mainSystemData.GetMainNodes().NumberOfItems()))
	{
		if (EXUstd::IsOfType(mainSystemData.GetMainNodes().GetItem(nodeNumber)->GetCNode()->GetNodeGroup(), CNodeGroup::AEvariables)) //CNodeRigidBodyEP also has AEvariables
		{
			return mainSystemData.GetMainNodes().GetItem(nodeNumber)->GetCNode()->GetGlobalAECoordinateIndex();
		}
		else
		{
			PyError(STDstring("MainSystem::GetNodeAEIndex: access to invalid node number ") + EXUstd::ToString(nodeNumber) + ": not an AE node", PyErrorType::indexError);
			return EXUstd::InvalidIndex;
		}
	}
	else
	{
		PyError(STDstring("MainSystem::GetNodeAEIndex: access to invalid node number ") + EXUstd::ToString(nodeNumber) + " (index does not exist)", PyErrorType::indexError);
		return EXUstd::InvalidIndex;
	}
}



////! call pybind object function, possibly with arguments; empty function, to be overwritten in specialized class
//py::object MainSystem::PyCallNodeFunction(Index nodeNumber, STDstring functionName, py::dict args)
//{
//	if (EXUstd::IndexIsInRange(nodeNumber, 0, mainSystemData.GetMainNodes().NumberOfItems()))
//	{
//		return mainSystemData.GetMainNodes().GetItem(nodeNumber)->CallFunction(functionName, args);
//	}
//	else
//	{
//		PyError(STDstring("MainSystem::ModifyObject: access to invalid node number ") + EXUstd::ToString(nodeNumber));
//		return py::int_(EXUstd::InvalidIndex);
//		//return py::object();
//	}
//
//}


//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//the parameters of the items, by their names or IDs (System/ItemParameterIDs.h)

//! the item itemIndex of items; raises for a number out of range; where and kind name the function and the item for the message
template<class TItemIndex, class TItems>
auto ItemOfIndex(const TItems& items, const py::object& itemIndex, const char* where, const char* kind)
{
	Index itemNumber = EPyUtils::ItemIndexFromPython<TItemIndex>(itemIndex);
	if (!EXUstd::IndexIsInRange(itemNumber, 0, items.NumberOfItems()))
	{
		PyError(STDstring("MainSystem::") + where + ": access to invalid " + kind + " number " + EXUstd::ToString(itemNumber), PyErrorType::indexError);
	}
	return items.GetItem(itemNumber);
}

//! get a parameter, given by its name or its ID, of an item; an index in it is a handle of mainSystem
template<class TItemIndex>
py::object GetItemParameter(const MainSystem& mainSystem, const py::object& itemIndex, const py::object& parameter, const char* where)
{
	MainSystem& system = const_cast<MainSystem&>(mainSystem); //the handles store a pointer to the system
	const auto* item = ItemOfIndex<TItemIndex>(ItemKind<TItemIndex>::Items(system), itemIndex, where, ItemKind<TItemIndex>::word);
	return AttachMainSystem(item->GetParameterByNumber(ParameterNumber(item->GetParameterIDTable(), parameter, where)), system);
}

//! set a parameter, given by its name or its ID, of an item
template<class TItemIndex>
void SetItemParameter(MainSystem& mainSystem, const py::object& itemIndex, const py::object& parameter, const py::object& value, const char* where)
{
	auto* item = ItemOfIndex<TItemIndex>(ItemKind<TItemIndex>::Items(mainSystem), itemIndex, where, ItemKind<TItemIndex>::word);
	SetItemParameterByNumber(mainSystem, item, EPyUtils::ItemIndexFromPython<TItemIndex>(itemIndex),
		ParameterNumber(item->GetParameterIDTable(), parameter, where), value, where, ItemKind<TItemIndex>::word);
}


//! Get (read) a parameter, given by its name or its ID, of the node itemIndex
py::object MainSystem::PyGetNodeParameter(const py::object& itemIndex, const py::object& parameter) const
{
	return GetItemParameter<NodeIndex>(*this, itemIndex, parameter, "GetNodeParameter");
}

//! Set (write) a parameter, given by its name or its ID, of the node itemIndex to value
void MainSystem::PySetNodeParameter(const py::object& itemIndex, const py::object& parameter, const py::object& value)
{
	SetItemParameter<NodeIndex>(*this, itemIndex, parameter, value, "SetNodeParameter");
}



//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  OBJECT
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

//! this is the hook to the object factory, handling all kinds of objects, nodes, ...
Index MainSystem::AddMainObject(const py::dict& d)
{
	SystemAccessGuard systemAccess(*GetCSystem().GetPostProcessData(), true); //the render thread does not read the items meanwhile (#3239)
	SystemHasChanged();
	Index ind = GetMainObjectFactory().AddMainObject(*this, d);
	InteractiveModeActions();

	return ind;
};

ObjectIndex MainSystem::AddMainObjectPyClass(const py::object& pyObject)
{
	py::dict dictObject;
	Index itemIndex = 0;
	try
	{
		if (py::isinstance<py::dict>(pyObject))
		{
			dictObject = py::cast<py::dict>(pyObject); //convert py::object to dict
		}
		else //must be itemInterface convertable to dict ==> otherwise raises pybind error
		{
			dictObject = py::dict(pyObject); //applies dict command to pyObject ==> converts object class to dictionary
		}
		itemIndex = AddMainObject(dictObject);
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
		//will fail, if dictObject is invalid: PyError("Error in AddObject(...) with dictionary=\n" + EXUstd::ToString(dictObject) +
		PyError(STDstring("Error in AddObject(...):") +
				"\nCheck your python code (negative indices, invalid or undefined parameters, ...)\nException message=\n" + STDstring(ex.what()));
		//not needed due to change of PyError: throw(ex); //avoid multiple exceptions trown again (don't know why!)!
	}
	catch (...) //any other exception
	{
		PyError(STDstring("Error in AddObject(...):") +
			"\nCheck your python code (negative indices, invalid or undefined parameters, ...)\n");
	}
	return Handle<ObjectIndex>(itemIndex);
}

//! Consistently deleta a MainObject from Python
void MainSystem::PyDeleteObject(const py::object& objectNumber, bool deleteDependentItems, bool suppressWarnings)
{
	SystemAccessGuard systemAccess(*GetCSystem().GetPostProcessData(), true); //the render thread does not read the items meanwhile (#3239)
	Index deleteItemNumber = EPyUtils::ItemIndexFromPython<ObjectIndex>(objectNumber);
	if (EXUstd::IndexIsInRange(deleteItemNumber, 0, mainSystemData.GetMainObjects().NumberOfItems()))
	{
		SystemHasChanged();
		ClearCreateInfo();
		//if deleteDependentItems
		//collect nodes
		ArrayIndex dependentNodes;
		ArrayIndex dependentMarkers;
		if (deleteDependentItems) //use if here, as it may cause problems in some cases
		{
			for (Index i=0; i < GetCSystem().GetSystemData().GetCObjects()[deleteItemNumber]->GetNumberOfNodes(); i++)
			{
				dependentNodes.Append(GetCSystem().GetSystemData().GetCObjects()[deleteItemNumber]->GetNodeNumber(i));
			}

			//collect markers in case of constraints
			if (EXUstd::IsOfType(GetMainSystemData().GetMainObjects()[deleteItemNumber]->GetCObject()->GetType(), CObjectType::Connector))
			{
				CObjectConnector* connector = ((CObjectConnector*)GetCSystem().GetSystemData().GetCObjects()[deleteItemNumber]);
				dependentMarkers = connector->GetMarkerNumbers();
			}
		}

		//delete object pointers:
		GetCSystem().GetSystemData().DeleteCObject(deleteItemNumber); //renumbers the objects after it (#3012)
		delete GetVisualizationSystem().GetVisualizationSystemData().GetVisualizationObjects()[deleteItemNumber];
		delete GetMainSystemData().GetMainObjects()[deleteItemNumber];

		//remove item from list
		GetVisualizationSystem().GetVisualizationSystemData().GetVisualizationObjects().Remove(deleteItemNumber);
		GetMainSystemData().GetMainObjects().Remove(deleteItemNumber);


		//adapt standard names
		STDstring objectStr = "object";

		for (Index i=deleteItemNumber; i < GetMainSystemData().GetMainObjects().NumberOfItems(); i++)
		{
			MainObject* object = GetMainSystemData().GetMainObjects()[i];
			if (object->GetName() == objectStr + EXUstd::ToString(i+1))
			{
				//pout << "RENAME:" << object->GetName() << " into " << objectStr + EXUstd::ToString(i) << "\n";
				object->GetName() = objectStr + EXUstd::ToString(i);
			}
		}

		//change indices in markers:
		Index cntMarkers = 0;
		for (auto* item : GetCSystem().GetSystemData().GetCMarkers())
		{
			if (EXUstd::IsOfType(item->GetType(), Marker::Object)) //might also be Marker::Body
			{
				for (Index iLocal = 0; iLocal < item->GetNumberOfObjects(); iLocal++)
				{
					if (item->GetObjectNumber(iLocal) == deleteItemNumber)
					{
						if (!suppressWarnings) {
							PyWarning("system.deleteObjectUsed", "DeleteObject: Marker with ID " +
								EXUstd::ToString(cntMarkers) +
								" references to deleted object " +
								EXUstd::ToString(deleteItemNumber));
						}
						item->SetObjectNumber(EXUstd::InvalidIndex, iLocal);
					}
					else if (item->GetObjectNumber(iLocal) > deleteItemNumber) //each body of the marker (#3012)
					{
						item->SetObjectNumber(item->GetObjectNumber(iLocal) - 1, iLocal);
					}
				}
			}
			cntMarkers++;
		}

		//change indices in sensors:
		Index cntSensors = 0;
		for (auto* item : GetCSystem().GetSystemData().GetCSensors())
		{
			if (item->HasObjectNumber())
			{
				if (item->GetObjectNumber() == deleteItemNumber)
				{
					if (!suppressWarnings) {
						PyWarning("system.deleteObjectUsed", "DeleteObject: Sensor with ID " +
							EXUstd::ToString(cntSensors) +
							" references to deleted object " +
							EXUstd::ToString(deleteItemNumber));
					}
					item->SetObjectNumber(EXUstd::InvalidIndex);
				}
				else if (item->GetObjectNumber() > deleteItemNumber)
				{
					item->SetObjectNumber(item->GetObjectNumber() - 1);
				}
			}
			cntSensors++;
		}

		if (deleteDependentItems)
		{
			//inplace sort; we need to erase items with highest index first
			EXUstd::QuickSort(dependentMarkers);
			EXUstd::QuickSort(dependentNodes);
			for (auto item : EXUstd::Reverse(dependentMarkers))
			{
				DeleteMarker(item, suppressWarnings);
			}
			for (auto item : EXUstd::Reverse(dependentNodes))
			{
				DeleteNode(item, suppressWarnings);
			}
		}
		InteractiveModeActions();
	}
	else
	{
		PyError(STDstring("MainSystem::DeleteObject: access to invalid object number ") + EXUstd::ToString(deleteItemNumber), PyErrorType::indexError);
	}
}


//! get object's dictionary by name; does not throw a error message
ObjectIndex MainSystem::PyGetObjectNumber(STDstring itemName)
{
	Index ind = EXUstd::GetIndexByName(mainSystemData.GetMainObjects(), itemName);
	if (ind != EXUstd::InvalidIndex)
	{
		return Handle<ObjectIndex>(ind);
	}
	else
	{
		return EXUstd::InvalidIndex;
	}
}

//! hook to read object's dictionary
py::dict MainSystem::PyGetObject(const py::object& itemIndex, bool addGraphicsData)
{
	Index itemNumber = EPyUtils::ItemIndexFromPython<ObjectIndex>(itemIndex);
	if (EXUstd::IndexIsInRange(itemNumber,0,mainSystemData.GetMainObjects().NumberOfItems()) )
	{
		return mainSystemData.GetMainObjects().GetItem(itemNumber)->GetDictionary(addGraphicsData);
	}
	else
	{
		PyError(STDstring("MainSystem::GetObject: access to invalid object number ") + EXUstd::ToString(itemNumber), PyErrorType::indexError);
		py::dict d;
		return d;
	}
}

////! get object's dictionary by name
//py::dict MainSystem::PyGetObjectByName(STDstring itemName)
//{
//	Index ind = (Index)PyGetObjectNumber(itemName);
//	if (ind != EXUstd::InvalidIndex) { return PyGetObject(ind); }
//	else
//	{
//		PyError(STDstring("MainSystem::GetObject: access to invalid object '") + itemName + "'");
//		return py::dict();
//	}
//}

//! modify object's dictionary
void MainSystem::PyModifyObject(const py::object& itemIndex, py::dict d)
{
	SystemAccessGuard systemAccess(*GetCSystem().GetPostProcessData(), true); //the render thread does not read the items meanwhile (#3239)
	Index itemNumber = EPyUtils::ItemIndexFromPython<ObjectIndex>(itemIndex);
	if (EXUstd::IndexIsInRange(itemNumber, 0, mainSystemData.GetMainObjects().NumberOfItems()))
	{
		SystemHasChanged();
		GraphicsDataContext context("ModifyObject (object " + EXUstd::ToString(itemNumber) + ")"); //names it in errors of its graphics data (#2304)
		CheckDictionaryKeys(mainSystemData.GetMainObjects().GetItem(itemNumber)->GetParameterIDTable(), d, "objectType", "ModifyObject");
		mainSystemData.GetMainObjects().GetItem(itemNumber)->SetWithDictionary(d);
		InteractiveModeActions();
	}
	else
	{
		PyError(STDstring("MainSystem::ModifyObject: access to invalid object number ") + EXUstd::ToString(itemNumber), PyErrorType::indexError);
	}
}

//! get object's default values, which helps for manual writing of python input
py::dict MainSystem::PyGetObjectDefaults(STDstring typeName)
{
	py::dict d;
	if (typeName.size() == 0) //in case of empty string-->return available default names!
	{
		PyError(STDstring("MainSystem::GetObjectDefaults: typeName needed'"), PyErrorType::valueError);
		return d;
	}

	MainObject* object = mainObjectFactory.CreateMainObject(*this, typeName); //create object with typeName

	if (object)
	{
		d = object->GetDictionary();
		delete object->GetCObject();
		delete object;
	}
	else
	{
		PyError(STDstring("MainSystem::GetObjectDefaults: unknown object type '") + typeName + "'", PyErrorType::valueError);
	}
	return d;
}

////! call pybind object function, possibly with arguments; empty function, to be overwritten in specialized class
//py::object MainSystem::PyCallObjectFunction(const py::object& itemIndex, STDstring functionName, py::dict args)
//{
//	if (itemNumber < mainSystemData.GetMainObjects().NumberOfItems())
//	{
//		return mainSystemData.GetMainObjects().GetItem(itemNumber)->CallFunction(functionName, args);
//	}
//	else
//	{
//		PyError(STDstring("MainSystem::ModifyObject: access to invalid object number ") + EXUstd::ToString(itemNumber));
//		return py::int_(EXUstd::InvalidIndex);
//		//return py::object();
//	}
//}

//! Get specific output variable with variable type
//! the single flags set in mask, as the members of the Python enumeration of TEnum (#2203); members that are not one bit
//! (_None) are left out, so a combination of C++ flags becomes the list a script compares against
template<class TEnum>
py::list InspectFlags(Index64 mask)
{
	py::list result;
	if (mask < 0 && mask >= INT32_MIN) { mask &= 0xFFFFFFFF; }
	py::dict members = py::type::of<TEnum>().attr("__members__");
	for (auto member : members)
	{
		Index64 value = (Index64)(member.second.cast<TEnum>());
		if (value < 0 && value >= INT32_MIN) { value &= 0xFFFFFFFF; } //a flag in bit 31 of a 32-bit enumeration, e.g. AccessFunctionType
		if (value > 0 && (value & (value - 1)) == 0 && (mask & value) == value) { result.append(member.second); }
	}
	return result;
}

//! mbs.ComputeItem (#2779): what an item computes, at the current state; the typed index says the kind of item, as for
//! mbs.Inspect, and the computation goes through the functions the solver uses
py::object MainSystem::PyComputeItem(const py::object& itemIndex, const py::object& what, const std::vector<Real>& localPositionList,
	const py::object& vector)
{
	const MainSystemData& data = GetMainSystemData();
	ItemType itemType = ItemType::_None;
	Index number = EXUstd::InvalidIndex;
	Index numberOfItems = 0;
	if (py::isinstance<ObjectIndex>(itemIndex)) { itemType = ItemType::Object; number = py::cast<ObjectIndex>(itemIndex).GetIndex(); numberOfItems = data.GetMainObjects().NumberOfItems(); }
	else if (py::isinstance<NodeIndex>(itemIndex)) { itemType = ItemType::Node; number = py::cast<NodeIndex>(itemIndex).GetIndex(); numberOfItems = data.GetMainNodes().NumberOfItems(); }
	else if (py::isinstance<MarkerIndex>(itemIndex)) { itemType = ItemType::Marker; number = py::cast<MarkerIndex>(itemIndex).GetIndex(); numberOfItems = data.GetMainMarkers().NumberOfItems(); }
	else
	{
		PyError(STDstring("ComputeItem: itemIndex must be the typed index of an object, node or marker - an ObjectIndex, NodeIndex or MarkerIndex, as mbs.AddObject(...) and the other Add functions return it; got ")
			+ STDstring(py::str(itemIndex)), PyErrorType::typeError);
		return py::none();
	}
	if (!EXUstd::IndexIsInRange(number, 0, numberOfItems))
	{
		PyError("ComputeItem: " + EXUstd::ToString(itemType) + " number " + EXUstd::ToString(number) + " does not exist", PyErrorType::indexError);
		return py::none();
	}
	data.RaiseIfNotConsistent("ComputeItem", number, itemType);
	CHECKandTHROW(localPositionList.size() == 3, "ComputeItem: localPosition must have 3 components", ExudynValueError);
	const Vector3D localPosition({ localPositionList[0], localPositionList[1], localPositionList[2] });
	CSystemData& cSystemData = GetCSystem().GetSystemData();

	//what applies to this item
	std::vector<ComputeItemType> applicable;
	CObject* object = nullptr;
	CNodeODE2* node = nullptr;
	const CMarker* marker = nullptr;
	if (itemType == ItemType::Object)
	{
		object = cSystemData.GetCObjects()[number];
		if (EXUstd::IsOfType(object->GetType(), CObjectType::Body))
		{
			Index access = (Index)object->GetAccessFunctionTypes();
			//a superelement or kinematic tree is reached through its own markers, not at a local position of the body
			const bool atLocalPosition = !(access & ((Index)AccessFunctionType::SuperElement + (Index)AccessFunctionType::KinematicTree
				+ (Index)AccessFunctionType::OwnMarkersOnly));
			if (atLocalPosition && (access & (Index)AccessFunctionType::TranslationalVelocity_qt)) { applicable.push_back(ComputeItemType::PositionJacobian); }
			if (atLocalPosition && (access & (Index)AccessFunctionType::AngularVelocity_qt)) { applicable.push_back(ComputeItemType::RotationJacobian); }
			if (atLocalPosition && (access & (Index)AccessFunctionType::JacobianTtimesVector_q)) { applicable.push_back(ComputeItemType::JacobianTTimesVectorDerivative); }
			if (access & (Index)AccessFunctionType::DisplacementMassIntegral_q) { applicable.push_back(ComputeItemType::MassWeightedPositionJacobian); }
			applicable.push_back(ComputeItemType::ODE2LHS);
			applicable.push_back(ComputeItemType::MassMatrix);
		}
		else if (EXUstd::IsOfType(object->GetType(), CObjectType::Connector)
			&& !EXUstd::IsOfType(object->GetType(), CObjectType::Constraint))
		{
			applicable.push_back(ComputeItemType::ODE2LHS);
		}
		Index jacobianTypes = (Index)object->GetAvailableJacobians();
		if (!EXUstd::IsOfType(object->GetType(), CObjectType::Constraint))
		{
			if (jacobianTypes & (Index)JacobianType::ODE2_ODE2_function) { applicable.push_back(ComputeItemType::JacobianODE2); }
			if (jacobianTypes & (Index)JacobianType::ODE2_ODE2_t_function) { applicable.push_back(ComputeItemType::JacobianODE2_t); }
		}
		if (object->GetAlgebraicEquationsSize() != 0)
		{
			applicable.push_back(ComputeItemType::AlgebraicEquations);
			applicable.push_back(ComputeItemType::AlgebraicEquations_t);
			applicable.push_back(ComputeItemType::ConstraintDrift);
			applicable.push_back(ComputeItemType::ConstraintJacobian);
			applicable.push_back(ComputeItemType::ReactionForces);
		}
	}
	else if (itemType == ItemType::Node)
	{
		CNode* cNode = cSystemData.GetCNodes()[number];
		if ((Index)cNode->GetNodeGroup() & (Index)CNodeGroup::ODE2variables)
		{
			node = (CNodeODE2*)cNode;
			if ((Index)node->GetType() & ((Index)Node::Position + (Index)Node::Position2D)) { applicable.push_back(ComputeItemType::PositionJacobian); }
			if ((Index)node->GetType() & ((Index)Node::Orientation + (Index)Node::Orientation2D))
			{
				applicable.push_back(ComputeItemType::RotationJacobian);
				if ((Index)node->GetType() & (Index)Node::Orientation) { applicable.push_back(ComputeItemType::JacobianTTimesVectorDerivative); }
			}
			if (node->GetAlgebraicEquationsSize() != 0) //the Euler parameter constraint (#565)
			{
				applicable.push_back(ComputeItemType::AlgebraicEquations);
				applicable.push_back(ComputeItemType::AlgebraicEquations_t);
				applicable.push_back(ComputeItemType::ConstraintDrift);
			}
		}
	}
	else
	{
		marker = cSystemData.GetCMarkers()[number];
		Index type = (Index)marker->GetType();
		const bool special = type & ((Index)Marker::BodyMass + (Index)Marker::Beam3DShape + (Index)Marker::Coordinates);
		if (!special)
		{
			applicable.push_back(ComputeItemType::Kinematics);
			if (type & (Index)Marker::Position) { applicable.push_back(ComputeItemType::PositionJacobian); }
			if (type & (Index)Marker::Orientation) { applicable.push_back(ComputeItemType::RotationJacobian); }
			if (type & (Index)Marker::Coordinate) { applicable.push_back(ComputeItemType::CoordinateJacobian); }
			if (type & (Index)Marker::JacobianDerivativeAvailable) { applicable.push_back(ComputeItemType::JacobianTTimesVectorDerivative); }
		}
	}

	py::list applicableList;
	STDstring applicableNames;
	for (ComputeItemType t : applicable)
	{
		applicableList.append(py::cast(t));
		applicableNames += (applicableNames.size() ? ", " : "") + STDstring("ComputeItemType.") + EXUstd::ToString(t);
	}
	if (what.is_none()) { return applicableList; }
	if (!py::isinstance<ComputeItemType>(what))
	{
		PyError("ComputeItem: what must be a member of exu.ComputeItemType or None; got " + STDstring(py::str(what)), PyErrorType::typeError);
		return py::none();
	}
	ComputeItemType computeType = py::cast<ComputeItemType>(what);
	if (std::find(applicable.begin(), applicable.end(), computeType) == applicable.end())
	{
		PyError("ComputeItem: ComputeItemType." + EXUstd::ToString(computeType) + " does not apply to " + EXUstd::ToString(itemType) + " "
			+ EXUstd::ToString(number) + "; what applies: [" + applicableNames + "]", PyErrorType::valueError);
		return py::none();
	}

	//the vector of a Jacobian derivative
	Vector6D forceTorque(0.);
	if (computeType == ComputeItemType::JacobianTTimesVectorDerivative)
	{
		std::vector<Real> values = vector.is_none() ? std::vector<Real>() : py::cast<std::vector<Real>>(vector);
		const size_t size = (itemType == ItemType::Node) ? 3 : 6;
		if (values.size() != size)
		{
			PyError("ComputeItem: JacobianTTimesVectorDerivative needs vector with " + EXUstd::ToString((Index)size)
				+ (size == 3 ? " values, the torque" : " values, the force and the torque"), PyErrorType::valueError);
			return py::none();
		}
		for (size_t i = 0; i < size; i++) { forceTorque[(Index)(i + 6 - size)] = values[i]; }
	}

	TemporaryComputationData temp;
	Matrix matrix;
	Vector local;
	if (itemType == ItemType::Object)
	{
		//a body only for a body: the cases that use it apply to bodies alone, and casting a connector to a body is
		//undefined behaviour even when the pointer is never used (#2892)
		const CObjectBody* body = EXUstd::IsOfType(object->GetType(), CObjectType::Body) ? static_cast<const CObjectBody*>(object) : nullptr;
		switch (computeType)
		{
		case ComputeItemType::PositionJacobian: body->GetPositionJacobian(localPosition, matrix); return EPyUtils::ToPython(matrix);
		case ComputeItemType::RotationJacobian: body->GetRotationJacobian(localPosition, matrix); return EPyUtils::ToPython(matrix);
		case ComputeItemType::JacobianTTimesVectorDerivative:
			if (!body->GetJacobianTransposedTimesVectorDerivative(localPosition, forceTorque, matrix)) { matrix.SetNumberOfRowsAndColumns(0, 0); }
			return EPyUtils::ToPython(matrix);
		case ComputeItemType::MassWeightedPositionJacobian: body->GetMassWeightedPositionJacobian(matrix); return EPyUtils::ToPython(matrix);
		case ComputeItemType::ODE2LHS:
			GetCSystem().ComputeObjectODE2LHS(temp, object, local);
			return EPyUtils::ToPython(local);
		case ComputeItemType::MassMatrix:
		{
			//local indices, so that the triplets of a body returning a sparse mass matrix are local as well (#2183)
			Index nODE2 = cSystemData.GetLocalToGlobalODE2()[number].NumberOfItems();
			ArrayIndex localToLocal;
			for (Index i = 0; i < nODE2; i++) { localToLocal.Append(i); }
			temp.massMatrix.ClearAllMatrices();
			temp.massMatrix.SetUseDenseMatrix(true);
			body->ComputeMassMatrix(temp.massMatrix, localToLocal);
			if (temp.massMatrix.UseDenseMatrix()) { return EPyUtils::ToPython(temp.massMatrix.GetInternalDenseMatrix()); }
			matrix.SetNumberOfRowsAndColumns(nODE2, nODE2);
			matrix.SetAll(0.);
			temp.massMatrix.GetInternalSparseTripletMatrix().AddToDenseMatrix(matrix);
			return EPyUtils::ToPython(matrix);
		}
		case ComputeItemType::AlgebraicEquations:
		case ComputeItemType::ConstraintDrift:
			GetCSystem().ComputeObjectAlgebraicEquations(temp, number, local);
			if (computeType == ComputeItemType::ConstraintDrift && EXUstd::IsOfType(object->GetType(), CObjectType::Constraint)
				&& ((const CObjectConstraint*)object)->UsesVelocityLevel()) { local.SetAll(0.); } //velocity equations, no drift (#565)
			return EPyUtils::ToPython(local);
		case ComputeItemType::AlgebraicEquations_t:
			GetCSystem().ComputeObjectAlgebraicEquations(temp, number, local, true);
			return EPyUtils::ToPython(local);
		case ComputeItemType::ConstraintJacobian:
		{
			bool usesVelocityLevel;
			JacobianType::Type filledJacobians;
			GetCSystem().ComputeObjectJacobianAE(number, temp, usesVelocityLevel, filledJacobians);
			if ((filledJacobians & JacobianType::AE_ODE2) && !usesVelocityLevel) { return EPyUtils::ToPython(temp.localJacobianAE_ODE2); }
			if (filledJacobians & JacobianType::AE_ODE2_t) { return EPyUtils::ToPython(temp.localJacobianAE_ODE2_t); }
			matrix.SetNumberOfRowsAndColumns(0, 0); //an inactive constraint: no Jacobian by the coordinates
			return EPyUtils::ToPython(matrix);
		}
		case ComputeItemType::ReactionForces:
			GetCSystem().ComputeObjectReactionForces(temp, number, local);
			return EPyUtils::ToPython(local);
		case ComputeItemType::JacobianODE2:
		case ComputeItemType::JacobianODE2_t:
		{
			const bool byVelocities = computeType == ComputeItemType::JacobianODE2_t;
			NumericalDifferentiationSettings numDiff; //the defaults: analytic Jacobians where available
			temp.jacobianODE2Container.SetUseDenseMatrix(true);
			if (!GetCSystem().ComputeObjectJacobianODE2(temp, numDiff, number, byVelocities ? 0. : 1., byVelocities ? 1. : 0.))
			{
				PyError("ComputeItem: " + EXUstd::ToString(itemType) + " " + EXUstd::ToString(number) + " has no analytic Jacobian here (a marker without the derivative of its Jacobian); "
					"exudyn.systemUtilities.NumericalJacobian of ComputeItemType.ODE2LHS gives the numerical one", PyErrorType::valueError);
				return py::none();
			}
			if (temp.jacobianODE2Container.UseDenseMatrix()) { return EPyUtils::ToPython(temp.jacobianODE2Container.GetInternalDenseMatrix()); }
			//sparse, in global indices: back to the coordinates of the object
			const ArrayIndex& ltg = cSystemData.GetLocalToGlobalODE2()[number];
			matrix.SetNumberOfRowsAndColumns(ltg.NumberOfItems(), ltg.NumberOfItems());
			matrix.SetAll(0.);
			for (const EXUmath::Triplet& item : temp.jacobianODE2Container.GetInternalSparseTripletMatrix().GetTriplets())
			{
				Index row = ltg.GetIndexOfItem(item.row());
				Index column = ltg.GetIndexOfItem(item.col());
				CHECKandTHROW(row != EXUstd::InvalidIndex && column != EXUstd::InvalidIndex, "ComputeItem: JacobianODE2 outside the coordinates of the object", ExudynIndexError);
				matrix(row, column) += item.value();
			}
			return EPyUtils::ToPython(matrix);
		}
		default: break;
		}
	}
	else if (itemType == ItemType::Node)
	{
		switch (computeType)
		{
		case ComputeItemType::PositionJacobian: node->GetPositionJacobian(matrix); return EPyUtils::ToPython(matrix);
		case ComputeItemType::RotationJacobian: node->GetRotationJacobian(matrix); return EPyUtils::ToPython(matrix);
		case ComputeItemType::JacobianTTimesVectorDerivative:
			node->GetRotationJacobianTTimesVector_q(Vector3D({ forceTorque[3], forceTorque[4], forceTorque[5] }), matrix);
			return EPyUtils::ToPython(matrix);
		case ComputeItemType::AlgebraicEquations:
		case ComputeItemType::ConstraintDrift:
		case ComputeItemType::AlgebraicEquations_t:
			node->ComputeAlgebraicEquations(local, computeType == ComputeItemType::AlgebraicEquations_t);
			return EPyUtils::ToPython(local);
		default: break;
		}
	}
	else
	{
		TemporaryMarkerDataStructure temporary;
		temporary.Get().SetNumberOfMarkerData(1);
		MarkerData& markerData = temporary.Get().GetMarkerData(0);
		marker->ComputeMarkerData(cSystemData, computeType != ComputeItemType::Kinematics, markerData);
		switch (computeType)
		{
		case ComputeItemType::Kinematics:
		{
			py::dict kinematics;
			Index type = (Index)marker->GetType();
			if (type & (Index)Marker::Position)
			{
				kinematics["position"] = EPyUtils::ToPython(markerData.position);
				kinematics["velocity"] = EPyUtils::ToPython(markerData.velocity);
			}
			if (type & (Index)Marker::Orientation)
			{
				kinematics["rotationMatrix"] = EPyUtils::ToPython(markerData.orientation);
				kinematics["angularVelocityLocal"] = EPyUtils::ToPython(markerData.angularVelocityLocal);
			}
			if (type & (Index)Marker::Coordinate)
			{
				kinematics["value"] = EPyUtils::ToPython(markerData.vectorValue);
				kinematics["value_t"] = EPyUtils::ToPython(markerData.vectorValue_t);
			}
			return kinematics;
		}
		case ComputeItemType::PositionJacobian: return EPyUtils::ToPython(markerData.positionJacobian);
		case ComputeItemType::RotationJacobian: return EPyUtils::ToPython(markerData.rotationJacobian);
		case ComputeItemType::CoordinateJacobian: return EPyUtils::ToPython(markerData.jacobian);
		case ComputeItemType::JacobianTTimesVectorDerivative:
			marker->ComputeMarkerDataJacobianDerivative(cSystemData, forceTorque, markerData);
			return EPyUtils::ToPython(markerData.jacobianDerivative);
		default: break;
		}
	}
	return py::none();
}

//! mbs.Inspect (#2203): the typed index says the kind of item; the answers are lists of the exported enumerations
py::object MainSystem::PyInspect(const py::object& itemIndex, const py::object& what) const
{
	const MainSystemData& data = GetMainSystemData();
	ItemType itemType = ItemType::_None;
	Index number = EXUstd::InvalidIndex;
	Index numberOfItems = 0;
	if (py::isinstance<ObjectIndex>(itemIndex)) { itemType = ItemType::Object; number = py::cast<ObjectIndex>(itemIndex).GetIndex(); numberOfItems = data.GetMainObjects().NumberOfItems(); }
	else if (py::isinstance<NodeIndex>(itemIndex)) { itemType = ItemType::Node; number = py::cast<NodeIndex>(itemIndex).GetIndex(); numberOfItems = data.GetMainNodes().NumberOfItems(); }
	else if (py::isinstance<MarkerIndex>(itemIndex)) { itemType = ItemType::Marker; number = py::cast<MarkerIndex>(itemIndex).GetIndex(); numberOfItems = data.GetMainMarkers().NumberOfItems(); }
	else if (py::isinstance<LoadIndex>(itemIndex)) { itemType = ItemType::Load; number = py::cast<LoadIndex>(itemIndex).GetIndex(); numberOfItems = data.GetMainLoads().NumberOfItems(); }
	else if (py::isinstance<SensorIndex>(itemIndex)) { itemType = ItemType::Sensor; number = py::cast<SensorIndex>(itemIndex).GetIndex(); numberOfItems = data.GetMainSensors().NumberOfItems(); }
	else
	{
		PyError(STDstring("Inspect: itemIndex must be the typed index of an item - an ObjectIndex, NodeIndex, MarkerIndex, LoadIndex or SensorIndex, as mbs.AddObject(...) and the other Add functions return it - because the type says the kind of item; got ")
			+ STDstring(py::str(itemIndex)) + " of type " + STDstring(py::str(itemIndex.get_type().attr("__name__"))), PyErrorType::typeError);
		return py::none();
	}
	if (!EXUstd::IndexIsInRange(number, 0, numberOfItems))
	{
		PyError("Inspect: " + EXUstd::ToString(itemType) + " number " + EXUstd::ToString(number) + " does not exist", PyErrorType::indexError);
		return py::none();
	}

	//what applies to this item
	std::vector<InspectType> applicable;
	const CObject* object = nullptr;
	if (itemType == ItemType::Object)
	{
		object = data.GetMainObjects()[number]->GetCObject();
		applicable = { InspectType::OutputVariables, InspectType::ObjectType };
		if (object->GetNumberOfNodes() != 0) { applicable.push_back(InspectType::RequestedNodeTypes); }
		if (EXUstd::IsOfType(object->GetType(), CObjectType::Connector)) { applicable.push_back(InspectType::RequestedMarkerTypes); }
		if (EXUstd::IsOfType(object->GetType(), CObjectType::Body)) { applicable.push_back(InspectType::AccessFunctions); }
	}
	else if (itemType == ItemType::Node) { applicable = { InspectType::OutputVariables, InspectType::NodeType }; }
	else if (itemType == ItemType::Marker)
	{
		applicable = { InspectType::OutputVariables, InspectType::MarkerType };
		if (data.GetMainMarkers()[number]->GetRequestedNodeTypes().size() != 0) { applicable.push_back(InspectType::RequestedNodeTypes); }
	}
	else if (itemType == ItemType::Load) { applicable = { InspectType::RequestedMarkerTypes }; }

	auto Answer = [&](InspectType inspectType) -> py::object
	{
		switch (inspectType)
		{
		case InspectType::OutputVariables:
		{
			Index64 types = 0;
			if (itemType == ItemType::Object)
			{
				types = (Index64)object->GetOutputVariableTypes();
				if (!object->PotentialEnergyAvailable()) { types &= ~(Index64)OutputVariableType::PotentialEnergy; }
			}
			else if (itemType == ItemType::Node) { types = (Index64)data.GetMainNodes()[number]->GetCNode()->GetOutputVariableTypes(); }
			else { types = (Index64)data.GetMainMarkers()[number]->GetCMarker()->GetOutputVariableTypes(GetCSystem().GetSystemData()); }
			return InspectFlags<OutputVariableType>(types);
		}
		case InspectType::ObjectType: return InspectFlags<CObjectType>((Index64)object->GetType());
		case InspectType::NodeType: return InspectFlags<Node::Type>((Index64)data.GetMainNodes()[number]->GetCNode()->GetType());
		case InspectType::MarkerType: return InspectFlags<Marker::Type>((Index64)data.GetMainMarkers()[number]->GetCMarker()->GetType());
		case InspectType::AccessFunctions: return InspectFlags<AccessFunctionType>((Index64)object->GetAccessFunctionTypes());
		case InspectType::RequestedNodeTypes:
		{
			py::list perNode;
			if (itemType == ItemType::Marker) //one node; a list of requirements, each a list of alternatives (#2817)
			{
				py::list requirements;
				for (const std::vector<Node::Type>& alternatives : data.GetMainMarkers()[number]->GetRequestedNodeTypes())
				{
					py::list members;
					for (Node::Type alternative : alternatives) { members.append(py::cast(alternative)); }
					requirements.append(members);
				}
				perNode.append(requirements);
				return perNode;
			}
			for (Index i = 0; i < object->GetNumberOfNodes(); i++)
			{
				perNode.append(InspectFlags<Node::Type>((Index64)data.GetMainObjects()[number]->GetRequestedNodeType()));
			}
			return perNode;
		}
		case InspectType::RequestedMarkerTypes:
		{
			py::list perMarker;
			if (itemType == ItemType::Load)
			{
				perMarker.append(InspectFlags<Marker::Type>((Index64)data.GetMainLoads()[number]->GetCLoad()->GetRequestedMarkerType()));
			}
			else
			{
				const CObjectConnector* connector = (const CObjectConnector*)object;
				for (Index i = 0; i < connector->GetMarkerNumbers().NumberOfItems(); i++)
				{
					perMarker.append(InspectFlags<Marker::Type>((Index64)connector->GetRequestedMarkerType()));
				}
			}
			return perMarker;
		}
		default: return py::none();
		}
	};

	if (what.is_none())
	{
		py::dict all;
		for (InspectType inspectType : applicable) { all[py::cast(inspectType)] = Answer(inspectType); }
		return all;
	}
	if (!py::isinstance<InspectType>(what))
	{
		PyError("Inspect: what must be a member of exu.InspectType or None; got " + STDstring(py::str(what)), PyErrorType::typeError);
		return py::none();
	}
	InspectType inspectType = py::cast<InspectType>(what);
	if (std::find(applicable.begin(), applicable.end(), inspectType) == applicable.end())
	{
		STDstring list;
		for (InspectType t : applicable) { list += (list.size() ? ", " : "") + STDstring("InspectType.") + EXUstd::ToString(t); }
		PyError("Inspect: InspectType." + EXUstd::ToString(inspectType) + " does not apply to " + EXUstd::ToString(itemType) + " " + EXUstd::ToString(number)
			+ "; what applies: [" + list + "]", PyErrorType::valueError);
		return py::none();
	}
	return Answer(inspectType);
}

py::object MainSystem::PyGetObjectOutputVariable(const py::object& itemIndex, OutputVariableType variableType, ConfigurationType configuration) const
{
	Index itemNumber = EPyUtils::ItemIndexFromPython<ObjectIndex>(itemIndex);
	if (EXUstd::IndexIsInRange(itemNumber, 0, mainSystemData.GetMainObjects().NumberOfItems()))
	{
		GetMainSystemData().RaiseIfNotConsistentOrIllegalConfiguration("GetObjectOutput", configuration, itemNumber, ItemType::Object);
		GetMainSystemData().RaiseIfNotOutputVariableTypeForReferenceConfiguration("GetObjectOutput", variableType, configuration, itemNumber, ItemType::Object);

		if ((Index)mainSystemData.GetMainObjects().GetItem(itemNumber)->GetCObject()->GetType() & (Index)CObjectType::Connector)
		{
			CHECKandTHROW(configuration == ConfigurationType::Current || configuration == ConfigurationType::Visualization,
				"GetObjectOutput: may only be called for connectors with Current or Visualization configuration", ExudynValueError);
			TemporaryMarkerDataStructure temporary; //no allocation per call (#2745)
			MarkerDataStructure& markerDataStructure = temporary.Get();
			const bool computeJacobian = false; //not needed for OutputVariables
			CObjectConnector* connector = (CObjectConnector*)(mainSystemData.GetMainObjects().GetItem(itemNumber)->GetCObject());
			const CSystemData& systemData = GetCSystem().GetSystemData();
			if (configuration == ConfigurationType::Current)
			{
				systemData.ComputeMarkerDataStructure(connector, computeJacobian, markerDataStructure);
			}
			else //the markers, the Lagrange multipliers and the time of the visualization state (#4120)
			{
				if (!connector->OutputVariablesInVisualization())
				{
					PyError(STDstring("GetObjectOutput: ") + mainSystemData.GetMainObjects().GetItem(itemNumber)->GetTypeName() + " " + EXUstd::ToString(itemNumber)
						+ " gives its output variables only in ConfigurationType.Current, as they depend on more than the positions, orientations and velocities of its markers",
						PyErrorType::notImplementedError);
				}
				if (variableType == OutputVariableType::ConstraintEquation) //the equations of the system read the current state
				{
					PyError("GetObjectOutput: OutputVariableType.ConstraintEquation is given only in ConfigurationType.Current", PyErrorType::notImplementedError);
				}
				VisualizationMarkerData(systemData, connector->GetMarkerNumbers(), markerDataStructure);
				if ((Index)connector->GetType() & (Index)CObjectType::Constraint)
				{
					const CObjectConstraint* constraint = (const CObjectConstraint*)connector;
					const auto& aeCoordinates = systemData.GetCData().GetVisualization().AECoords;
					CHECKandTHROW(constraint->GetGlobalAECoordinateIndex() + constraint->GetAlgebraicEquationsSize() <= aeCoordinates.NumberOfItems(),
						"GetObjectOutput: the visualization state has no algebraic coordinates of this constraint", ExudynValueError);
					markerDataStructure.GetLagrangeMultipliers().LinkDataTo(aeCoordinates,
						constraint->GetGlobalAECoordinateIndex(), constraint->GetAlgebraicEquationsSize());
				}
			}

			return mainSystemData.GetMainObjects().GetItem(itemNumber)->GetOutputVariableConnector(variableType, markerDataStructure);

		} else
		{
			return mainSystemData.GetMainObjects().GetItem(itemNumber)->GetOutputVariable(variableType, configuration);
		}
	}
	else
	{
		PyError(STDstring("MainSystem::GetObjectOutputVariable: access to invalid object number ") + EXUstd::ToString(itemNumber), PyErrorType::indexError);
		return py::int_(EXUstd::InvalidIndex);
		//return py::object();
	}
}

//! Get specific output variable with variable type; ONLY for bodies;
//py::object MainSystem::PyGetObjectOutputBody(Index objectNumber, OutputVariableType variableType,
//	const Vector3D& localPosition, ConfigurationType configuration) //no conversion from py to Vector3D!
py::object MainSystem::PyGetObjectOutputVariableBody(const py::object& itemIndex, OutputVariableType variableType,
		const std::vector<Real>& localPosition, ConfigurationType configuration) const
{

		Index itemNumber = EPyUtils::ItemIndexFromPython<ObjectIndex>(itemIndex);
		if (EXUstd::IndexIsInRange(itemNumber, 0, mainSystemData.GetMainObjects().NumberOfItems()))
		{
			GetMainSystemData().RaiseIfNotConsistentNorReference("GetObjectOutputBody", configuration, itemNumber, ItemType::Object);
			GetMainSystemData().RaiseIfNotOutputVariableTypeForReferenceConfiguration("GetObjectOutputBody", variableType, configuration, itemNumber, ItemType::Object);

			if (localPosition.size() == 3)
			{
				const MainObject* mo = mainSystemData.GetMainObjects().GetItem(itemNumber);

				return mo->GetOutputVariableBody(variableType, localPosition, configuration);
			}
			else
			{
				PyError(STDstring("MainSystem::GetOutputVariableBody: invalid localPosition: expected vector with 3 real values; object number ") +
					EXUstd::ToString(itemNumber), PyErrorType::valueError);
				return py::int_(EXUstd::InvalidIndex);
				//return py::object();
			}
		}
		else
		{
			PyError(STDstring("MainSystem::GetObjectOutputVariableBody: access to invalid object number ") + EXUstd::ToString(itemNumber), PyErrorType::typeError);
			return py::int_(EXUstd::InvalidIndex);
			//return py::object();
		}
}

//! get output variable from mesh node number of object with type SuperElement (GenericODE2, FFRF, FFRFreduced - CMS) with specific OutputVariableType
py::object MainSystem::PyGetObjectOutputVariableSuperElement(const py::object& itemIndex, OutputVariableType variableType, 
	Index meshNodeNumber, ConfigurationType configuration) const
{
	Index itemNumber = EPyUtils::ItemIndexFromPython<ObjectIndex>(itemIndex);
	if (EXUstd::IndexIsInRange(itemNumber, 0, mainSystemData.GetMainObjects().NumberOfItems()))
	{
		GetMainSystemData().RaiseIfNotConsistentNorReference("GetObjectOutputSuperElement", configuration, itemNumber, ItemType::Object);
		GetMainSystemData().RaiseIfNotOutputVariableTypeForReferenceConfiguration("GetObjectOutputVariableSuperElement", variableType, configuration, itemNumber, ItemType::Object);
		return mainSystemData.GetMainObjects().GetItem(itemNumber)->GetOutputVariableSuperElement(variableType, meshNodeNumber, configuration);
	}
	else
	{
		PyError(STDstring("MainSystem::PyGetObjectOutputVariableSuperElement: access to invalid object number ") + EXUstd::ToString(itemNumber), PyErrorType::indexError);
		return py::int_(EXUstd::InvalidIndex);
	}
}

//! the output variable at the integration points of a body, one row per point: for a mesh the points of its elements
//! in their order, the order of the parameter initialStress of ObjectSolidFEM (#3597)
py::array_t<Real> MainSystem::PyGetObjectOutputIntegrationPoints(const py::object& itemIndex, OutputVariableType variableType, ConfigurationType configuration) const
{
	Index itemNumber = EPyUtils::ItemIndexFromPython<ObjectIndex>(itemIndex);
	if (!EXUstd::IndexIsInRange(itemNumber, 0, mainSystemData.GetMainObjects().NumberOfItems()))
	{
		PyError(STDstring("MainSystem::GetObjectOutputIntegrationPoints: access to invalid object number ") + EXUstd::ToString(itemNumber), PyErrorType::indexError);
		return py::array_t<Real>();
	}
	GetMainSystemData().RaiseIfNotConsistentNorReference("GetObjectOutputIntegrationPoints", configuration, itemNumber, ItemType::Object);
	const MainObject* mainObject = mainSystemData.GetMainObjects().GetItem(itemNumber);
	Matrix value;
	if (!((Index)mainObject->GetCObject()->GetType() & (Index)CObjectType::Body) ||
		!((const CObjectBody*)mainObject->GetCObject())->GetOutputVariableIntegrationPoints(variableType, configuration, value))
	{
		PyError(STDstring("GetObjectOutputIntegrationPoints: Object") + mainObject->GetTypeName() + " gives no OutputVariableType '" +
			GetOutputVariableTypeString(variableType) + "' at integration points", PyErrorType::valueError);
		return py::array_t<Real>();
	}
	return py::array_t<Real>(std::vector<py::ssize_t>({ value.NumberOfRows(), value.NumberOfColumns() }), value.GetDataPointer());
}

//! Get (read) a parameter, given by its name or its ID, of the object itemIndex
py::object MainSystem::PyGetObjectParameter(const py::object& itemIndex, const py::object& parameter) const
{
	return GetItemParameter<ObjectIndex>(*this, itemIndex, parameter, "GetObjectParameter");
}

//! Set (write) a parameter, given by its name or its ID, of the object itemIndex to value
void MainSystem::PySetObjectParameter(const py::object& itemIndex, const py::object& parameter, const py::object& value)
{
	SetItemParameter<ObjectIndex>(*this, itemIndex, parameter, value, "SetObjectParameter");
}


//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  MARKER
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

//! this is the hook to the object factory, handling all kinds of objects, nodes, ...
Index MainSystem::AddMainMarker(const py::dict& d)
{
	SystemAccessGuard systemAccess(*GetCSystem().GetPostProcessData(), true); //the render thread does not read the items meanwhile (#3239)
	SystemHasChanged();
	Index ind = GetMainObjectFactory().AddMainMarker(*this, d);
	InteractiveModeActions();
	return ind;
};

MarkerIndex MainSystem::AddMainMarkerPyClass(const py::object& pyObject)
{
	py::dict dictObject;
	Index itemIndex = 0;

	try
	{
		if (py::isinstance<py::dict>(pyObject))
		{
			dictObject = py::cast<py::dict>(pyObject); //convert py::object to dict
		}
		else //must be itemInterface convertable to dict ==> otherwise raises pybind error
		{
			dictObject = py::dict(pyObject); //applies dict command to pyObject ==> converts object class to dictionary
		}
		itemIndex = AddMainMarker(dictObject);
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
		//will fail, if dictObject is invalid: PyError("Error in AddMarker(...) with dictionary=\n" + EXUstd::ToString(dictObject) +
		PyError(STDstring("Error in AddMarker(...):") +
			"\nCheck your python code (negative indices, invalid or undefined parameters, ...)\nException message=\n" + STDstring(ex.what()));
		//not needed due to change of PyError: throw(ex); //avoid multiple exceptions trown again (don't know why!)!
	}
	catch (...) //any other exception
	{
		PyError(STDstring("Error in AddMarker(...):") +
			"\nCheck your python code (negative indices, invalid or undefined parameters, ...)\n");
	}
	return Handle<MarkerIndex>(itemIndex);
}

//! Consistently delete a MainMarker from Python
void MainSystem::PyDeleteMarker(const py::object& markerNumber, bool suppressWarnings)
{
	SystemAccessGuard systemAccess(*GetCSystem().GetPostProcessData(), true); //the render thread does not read the items meanwhile (#3239)
	Index deleteItemNumber = EPyUtils::ItemIndexFromPython<MarkerIndex>(markerNumber);
	SystemHasChanged();
	ClearCreateInfo();
	DeleteMarker(deleteItemNumber, suppressWarnings);
	InteractiveModeActions();
}

//! Consistently delete a MainMarker from Python
void MainSystem::DeleteMarker(Index deleteItemNumber, bool suppressWarnings)
{
	if (EXUstd::IndexIsInRange(deleteItemNumber, 0, mainSystemData.GetMainMarkers().NumberOfItems()))
	{
		//delete object pointers:
		delete GetCSystem().GetSystemData().GetCMarkers()[deleteItemNumber];
		delete GetVisualizationSystem().GetVisualizationSystemData().GetVisualizationMarkers()[deleteItemNumber];
		delete GetMainSystemData().GetMainMarkers()[deleteItemNumber];

		//remove item from list
		GetCSystem().GetSystemData().GetCMarkers().Remove(deleteItemNumber);
		GetVisualizationSystem().GetVisualizationSystemData().GetVisualizationMarkers().Remove(deleteItemNumber);
		GetMainSystemData().GetMainMarkers().Remove(deleteItemNumber);

		//adapt standard names
		STDstring markerStr = "marker";
		for (Index i = deleteItemNumber; i < GetMainSystemData().GetMainMarkers().NumberOfItems(); i++)
		{
			MainMarker* marker = GetMainSystemData().GetMainMarkers()[i];
			if (marker->GetName() == markerStr + EXUstd::ToString(i + 1))
			{
				//pout << "RENAME:" << marker->GetName() << " into " << markerStr + EXUstd::ToString(i) << "\n";
				marker->GetName() = markerStr + EXUstd::ToString(i);
			}
		}

		//change indices in connectors:
		Index cntObjects = 0;
		for (auto* item : GetCSystem().GetSystemData().GetCObjects())
		{
			if (EXUstd::IsOfType(item->GetType(), CObjectType::Connector))
			{
				CObjectConnector* connector = (CObjectConnector*)item;
				const ArrayIndex& markerNumbers = connector->GetMarkerNumbers();
				for (Index i=0; i < markerNumbers.NumberOfItems(); i++)
				{
					Index marker = markerNumbers[i];
					if (marker == deleteItemNumber)
					{
						if (!suppressWarnings) {
							PyWarning("system.deleteMarkerUsed", "DeleteMarker: Object with ID " +
								EXUstd::ToString(cntObjects) +
								" references to deleted Marker " +
								EXUstd::ToString(deleteItemNumber));
						}
						connector->GetMarkerNumbers()[i] = EXUstd::InvalidIndex;
					}
					else if (marker > deleteItemNumber)
					{
						//pout << "  object " << cntObjects << ": change marker number " << marker << " to " << marker - 1 << "\n";
						connector->GetMarkerNumbers()[i] = marker - 1;
					}
				}
			}
			cntObjects++;
		}

		//change indices in loads:
		Index cntLoads = 0;
		for (CLoad* item : GetCSystem().GetSystemData().GetCLoads())
		{
			if (item->GetMarkerNumber() == deleteItemNumber)
			{
				if (!suppressWarnings) {
					PyWarning("system.deleteMarkerUsed", "DeleteMarker: Load with ID " +
						EXUstd::ToString(cntLoads) +
						" references to deleted Marker " +
						EXUstd::ToString(deleteItemNumber));
				}
				//pout << "Load " << cntLoads << ": deleted marker " << item->GetMarkerNumber() << " is invalid\n";
				item->SetMarkerNumber(EXUstd::InvalidIndex);
			}
			else if (item->GetMarkerNumber() > deleteItemNumber)
			{
				//pout << "  load " << cntLoads << ": change marker number " << item->GetMarkerNumber() << " to " << item->GetMarkerNumber() - 1 << "\n";
				item->SetMarkerNumber(item->GetMarkerNumber()-1);
			}
			cntLoads++;
		}


		//change marker indices in sensors:
		Index cntSensors = 0;
		for (auto* item : GetCSystem().GetSystemData().GetCSensors())
		{
			//pout << "sensor" << cntSensors << ": type = " << GetSensorTypeString(item->GetType()) << "\n";
			if (EXUstd::IsOfType(item->GetType(), SensorType::Marker))
			{
				if (item->GetMarkerNumber() == deleteItemNumber)
				{
					if (!suppressWarnings) {
						PyWarning("system.deleteMarkerUsed", "DeleteMarker: Sensor with ID " +
							EXUstd::ToString(cntSensors) +
							" references to deleted marker " +
							EXUstd::ToString(deleteItemNumber));
					}
					item->SetMarkerNumber(EXUstd::InvalidIndex);
				}
				else if (item->GetMarkerNumber() > deleteItemNumber)
				{
					//pout << "  sensor" << cntSensors << ": change marker " << item->GetMarkerNumber() << " to " << item->GetMarkerNumber() - 1 << "\n";
					item->SetMarkerNumber(item->GetMarkerNumber() - 1);
				}
			}
			cntSensors++;
		}
		//possibly object numbers also in other data structures (visualization, etc.?)

	}
	else
	{
		PyError(STDstring("MainSystem::DeleteMarker: access to invalid marker number ") + EXUstd::ToString(deleteItemNumber), PyErrorType::indexError);
	}
}


//! get object's dictionary by name; does not throw a error message
MarkerIndex MainSystem::PyGetMarkerNumber(STDstring itemName)
{
	Index ind = EXUstd::GetIndexByName(mainSystemData.GetMainMarkers(), itemName);
	if (ind != EXUstd::InvalidIndex)
	{
		return Handle<MarkerIndex>(ind);
	}
	else
	{
		return EXUstd::InvalidIndex;
	}
}

//! hook to read object's dictionary
py::dict MainSystem::PyGetMarker(const py::object& itemIndex)
{
	Index itemNumber = EPyUtils::ItemIndexFromPython<MarkerIndex>(itemIndex);
	if (EXUstd::IndexIsInRange(itemNumber, 0, mainSystemData.GetMainMarkers().NumberOfItems()) )
	{
		return mainSystemData.GetMainMarkers().GetItem(itemNumber)->GetDictionary();
	}
	else
	{
		PyError(STDstring("MainSystem::GetMarker: access to invalid marker number ") + EXUstd::ToString(itemNumber), PyErrorType::indexError);
		py::dict d;
		return d;
	}
}

////! get object's dictionary by name
//py::dict MainSystem::PyGetMarkerByName(STDstring itemName)
//{
//	Index ind = (Index)PyGetMarkerNumber(itemName);
//	if (ind != EXUstd::InvalidIndex) { return PyGetMarker(ind); }
//	else
//	{
//		PyError(STDstring("MainSystem::GetMarker: access to invalid object '") + itemName + "'");
//		return py::dict();
//	}
//}

//! modify object's dictionary
void MainSystem::PyModifyMarker(const py::object& itemIndex, py::dict d)
{
	SystemAccessGuard systemAccess(*GetCSystem().GetPostProcessData(), true); //the render thread does not read the items meanwhile (#3239)
	Index itemNumber = EPyUtils::ItemIndexFromPython<MarkerIndex>(itemIndex);
	if (EXUstd::IndexIsInRange(itemNumber, 0, mainSystemData.GetMainMarkers().NumberOfItems()))
	{
		SystemHasChanged();
		CheckDictionaryKeys(mainSystemData.GetMainMarkers().GetItem(itemNumber)->GetParameterIDTable(), d, "markerType", "ModifyMarker");
		mainSystemData.GetMainMarkers().GetItem(itemNumber)->SetWithDictionary(d);
		InteractiveModeActions();
	}
	else
	{
		PyError(STDstring("MainSystem::ModifyMarker: access to invalid marker number ") + EXUstd::ToString(itemNumber), PyErrorType::indexError);
	}
}

//! get marker's default values, which helps for manual writing of python input
py::dict MainSystem::PyGetMarkerDefaults(STDstring typeName)
{
	py::dict d;
	if (typeName.size() == 0) //in case of empty string-->return available default names!
	{
		PyError(STDstring("MainSystem::GetMarkerDefaults: typeName needed'"), PyErrorType::valueError);
		return d;
	}

	MainMarker* object = mainObjectFactory.CreateMainMarker(*this, typeName); //create object with typeName

	if (object)
	{
		d = object->GetDictionary();
		delete object->GetCMarker();
		delete object;
	}
	else
	{
		PyError(STDstring("MainSystem::GetMarkerDefaults: unknown object type '") + typeName + "'", PyErrorType::valueError);
	}
	return d;
}

//! Get (read) a parameter, given by its name or its ID, of the marker itemIndex
py::object MainSystem::PyGetMarkerParameter(const py::object& itemIndex, const py::object& parameter) const
{
	return GetItemParameter<MarkerIndex>(*this, itemIndex, parameter, "GetMarkerParameter");
}

//! Set (write) a parameter, given by its name or its ID, of the marker itemIndex to value
void MainSystem::PySetMarkerParameter(const py::object& itemIndex, const py::object& parameter, const py::object& value)
{
	SetItemParameter<MarkerIndex>(*this, itemIndex, parameter, value, "SetMarkerParameter");
}

//! Get specific output variable with variable type
py::object MainSystem::PyGetMarkerOutputVariable(const py::object& itemIndex, OutputVariableType variableType, ConfigurationType configuration) const
{
	Index itemNumber = EPyUtils::ItemIndexFromPython<MarkerIndex>(itemIndex);
	if (EXUstd::IndexIsInRange(itemNumber, 0, mainSystemData.GetMainMarkers().NumberOfItems()))
	{
		GetMainSystemData().RaiseIfNotConsistentNorReference("GetMarkerOutput", configuration, itemNumber, ItemType::Marker);
		GetMainSystemData().RaiseIfNotOutputVariableTypeForReferenceConfiguration("GetObjectOutputVariableSuperElement", variableType, configuration, itemNumber, ItemType::Marker);

		//the marker function itself will raise an error, if it is not able to return the according output variable
		return mainSystemData.GetMainMarkers().GetItem(itemNumber)->GetOutputVariable(GetCSystem().GetSystemData(), variableType, configuration);
	}
	else
	{
		PyError(STDstring("MainSystem::GetMarkerOutput: access to invalid marker number ") + EXUstd::ToString(itemNumber), PyErrorType::indexError);
		return py::int_(EXUstd::InvalidIndex);
	}
}

//! the curve of a curve marker at s, evaluated with segment (-1: the segment that contains s), as a dict; with
//! jacobians also the Jacobians, for the current configuration only
py::dict MainSystem::PyGetMarkerCurveOutput(const py::object& itemIndex, Real s, Index segment, ConfigurationType configuration, bool jacobians) const
{
	Index itemNumber = EPyUtils::ItemIndexFromPython<MarkerIndex>(itemIndex);
	if (!EXUstd::IndexIsInRange(itemNumber, 0, mainSystemData.GetMainMarkers().NumberOfItems()))
	{
		PyError(STDstring("MainSystem::GetMarkerCurveOutput: access to invalid marker number ") + EXUstd::ToString(itemNumber), PyErrorType::indexError);
	}
	GetMainSystemData().RaiseIfNotConsistentNorReference("GetMarkerCurveOutput", configuration, itemNumber, ItemType::Marker);
	const CMarker& marker = *GetCSystem().GetSystemData().GetCMarkers()[itemNumber];
	if (!EXUstd::IsOfType(marker.GetType(), Marker::Curve))
	{
		PyError("MainSystem::GetMarkerCurveOutput: marker " + EXUstd::ToString(itemNumber) + " is no curve marker", PyErrorType::typeError);
	}
	if (jacobians && configuration != ConfigurationType::Current)
	{
		PyError("MainSystem::GetMarkerCurveOutput: the Jacobians are available for the current configuration only", PyErrorType::valueError);
	}
	if (segment == -1) { segment = marker.FindCurveSegment(s); }
	CurveMarkerData data;
	marker.ComputeCurveData(GetCSystem().GetSystemData(), segment, s, jacobians, data, configuration);

	auto Vector = [](const Vector3D& v) { return py::array_t<Real>(3, v.GetDataPointer()); };
	auto Matrix = [](const ResizableMatrix& m) {
		return py::array_t<Real>(std::vector<py::ssize_t>({ m.NumberOfRows(), m.NumberOfColumns() }), m.GetDataPointer()); };
	py::dict d;
	d["segment"] = segment;
	py::array_t<Real> positions({ (py::ssize_t)4, (py::ssize_t)3 });
	for (Index i = 0; i < 4; i++) { for (Index k = 0; k < 3; k++) { positions.mutable_at(i, k) = data.position[i][k]; } }
	d["position"] = positions;
	d["frame"] = py::array_t<Real>(std::vector<py::ssize_t>({ 3, 3 }), data.frame.GetDataPointer());
	d["curvature"] = Vector(data.curvature);
	d["curvature_s"] = Vector(data.curvature_s);
	d["velocity"] = Vector(data.velocity);
	d["angularVelocity"] = Vector(data.angularVelocity);
	d["frameValid"] = data.frameValid;
	if (jacobians)
	{
		d["positionJacobian"] = Matrix(data.positionJacobian);
		d["positionJacobian_s"] = Matrix(data.positionJacobian_s);
		d["rotationJacobian"] = Matrix(data.rotationJacobian);
		d["curvatureJacobian"] = Matrix(data.curvatureJacobian);
		ArrayIndex coordinates;
		marker.GetCurveODE2Coordinates(GetCSystem().GetSystemData(), segment, coordinates);
		d["coordinates"] = std::vector<Index>(coordinates.begin(), coordinates.end());
	}
	return d;
}


//! the surface of a surface marker at a patch and (u, v), as a dict; with jacobians also the Jacobians, for the current
//! configuration only
py::dict MainSystem::PyGetMarkerSurfaceOutput(const py::object& itemIndex, Index patch, Real u, Real v, ConfigurationType configuration, bool jacobians) const
{
	Index itemNumber = EPyUtils::ItemIndexFromPython<MarkerIndex>(itemIndex);
	if (!EXUstd::IndexIsInRange(itemNumber, 0, mainSystemData.GetMainMarkers().NumberOfItems()))
	{
		PyError(STDstring("MainSystem::GetMarkerSurfaceOutput: access to invalid marker number ") + EXUstd::ToString(itemNumber), PyErrorType::indexError);
	}
	GetMainSystemData().RaiseIfNotConsistentNorReference("GetMarkerSurfaceOutput", configuration, itemNumber, ItemType::Marker);
	const CMarker& marker = *GetCSystem().GetSystemData().GetCMarkers()[itemNumber];
	if (!EXUstd::IsOfType(marker.GetType(), Marker::Surface))
	{
		PyError("MainSystem::GetMarkerSurfaceOutput: marker " + EXUstd::ToString(itemNumber) + " is no surface marker", PyErrorType::typeError);
	}
	if (patch < 0 || patch >= marker.NumberOfSurfacePatches())
	{
		PyError("MainSystem::GetMarkerSurfaceOutput: patch must be in [0, " + EXUstd::ToString(marker.NumberOfSurfacePatches() - 1) + "], not "
			+ EXUstd::ToString(patch), PyErrorType::indexError);
	}
	if (jacobians && configuration != ConfigurationType::Current)
	{
		PyError("MainSystem::GetMarkerSurfaceOutput: the Jacobians are available for the current configuration only", PyErrorType::valueError);
	}
	SurfaceMarkerData data;
	marker.ComputeSurfaceData(GetCSystem().GetSystemData(), patch, u, v, jacobians, data, configuration);

	auto Vector = [](const Vector3D& w) { return py::array_t<Real>(3, w.GetDataPointer()); };
	auto Matrix = [](const ResizableMatrix& m) {
		return py::array_t<Real>(std::vector<py::ssize_t>({ m.NumberOfRows(), m.NumberOfColumns() }), m.GetDataPointer()); };
	py::dict d;
	d["position"] = Vector(data.position);
	d["r_u"] = Vector(data.r_u);
	d["r_v"] = Vector(data.r_v);
	d["r_uu"] = Vector(data.r_uu);
	d["r_uv"] = Vector(data.r_uv);
	d["r_vv"] = Vector(data.r_vv);
	d["normal"] = Vector(data.normal);
	d["normal_u"] = Vector(data.normal_u);
	d["normal_v"] = Vector(data.normal_v);
	d["velocity"] = Vector(data.velocity);
	d["angularVelocity"] = Vector(data.angularVelocity);
	d["normalValid"] = data.normalValid;
	Index neighbours[4];
	marker.SurfacePatchNeighbours(patch, neighbours);
	d["neighbours"] = std::vector<Index>(neighbours, neighbours + 4);
	if (jacobians)
	{
		d["positionJacobian"] = Matrix(data.positionJacobian);
		d["rotationJacobian"] = Matrix(data.rotationJacobian);
		ArrayIndex coordinates;
		marker.GetSurfaceODE2Coordinates(GetCSystem().GetSystemData(), patch, coordinates);
		d["coordinates"] = std::vector<Index>(coordinates.begin(), coordinates.end());
	}
	return d;
}


//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  LOAD
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

//! this is the hook to the object factory, handling all kinds of objects, nodes, ...
Index MainSystem::AddMainLoad(const py::dict& d)
{
	SystemAccessGuard systemAccess(*GetCSystem().GetPostProcessData(), true); //the render thread does not read the items meanwhile (#3239)
	SystemHasChanged();
	Index ind = GetMainObjectFactory().AddMainLoad(*this, d);
	InteractiveModeActions();
	return ind;
};

LoadIndex MainSystem::AddMainLoadPyClass(const py::object& pyObject)
{
	py::dict dictObject;
	Index itemIndex = 0;

	try
	{
		if (py::isinstance<py::dict>(pyObject))
		{
			dictObject = py::cast<py::dict>(pyObject); //convert py::object to dict
		}
		else //must be itemInterface convertable to dict ==> otherwise raises pybind error
		{
			dictObject = py::dict(pyObject); //applies dict command to pyObject ==> converts object class to dictionary
		}
		itemIndex = AddMainLoad(dictObject);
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
		//will fail, if dictObject is invalid: PyError("Error in AddLoad(...) with dictionary=\n" + EXUstd::ToString(dictObject) +
		PyError(STDstring("Error in AddLoad(...):") +
			"\nCheck your python code (negative indices, invalid or undefined parameters, ...)\nException message=\n" + STDstring(ex.what()));
		//not needed due to change of PyError: throw(ex); //avoid multiple exceptions trown again (don't know why!)!
	}
	catch (...) //any other exception
	{
		PyError(STDstring("Error in AddLoad(...):") +
			"\nCheck your python code (negative indices, invalid or undefined parameters, ...)\n");
	}
	return Handle<LoadIndex>(itemIndex);
}

//! Consistently delete a MainLoad from Python
void MainSystem::PyDeleteLoad(const py::object& loadNumber, bool deleteDependentMarkers, bool suppressWarnings)
{
	SystemAccessGuard systemAccess(*GetCSystem().GetPostProcessData(), true); //the render thread does not read the items meanwhile (#3239)
	Index deleteItemNumber = EPyUtils::ItemIndexFromPython<LoadIndex>(loadNumber);
	SystemHasChanged();
	ClearCreateInfo();
	DeleteLoad(deleteItemNumber, deleteDependentMarkers, suppressWarnings);
	InteractiveModeActions();
}

//! Consistently delete a MainLoad from Python
void MainSystem::DeleteLoad(Index deleteItemNumber, bool deleteDependentMarkers, bool suppressWarnings)
{
	if (EXUstd::IndexIsInRange(deleteItemNumber, 0, mainSystemData.GetMainLoads().NumberOfItems()))
	{
		//save marker from load
		Index dependentMarkerNumber = GetCSystem().GetSystemData().GetCLoads()[deleteItemNumber]->GetMarkerNumber();

		//delete object pointers:
		delete GetCSystem().GetSystemData().GetCLoads()[deleteItemNumber];
		delete GetVisualizationSystem().GetVisualizationSystemData().GetVisualizationLoads()[deleteItemNumber];
		delete GetMainSystemData().GetMainLoads()[deleteItemNumber];

		//remove item from list
		GetCSystem().GetSystemData().GetCLoads().Remove(deleteItemNumber);
		GetVisualizationSystem().GetVisualizationSystemData().GetVisualizationLoads().Remove(deleteItemNumber);
		GetMainSystemData().GetMainLoads().Remove(deleteItemNumber);

		//adapt standard names
		STDstring loadStr = "load";
		for (Index i = deleteItemNumber; i < GetMainSystemData().GetMainLoads().NumberOfItems(); i++)
		{
			MainLoad* load = GetMainSystemData().GetMainLoads()[i];
			if (load->GetName() == loadStr + EXUstd::ToString(i + 1))
			{
				//pout << "RENAME:" << load->GetName() << " into " << loadStr + EXUstd::ToString(i) << "\n";
				load->GetName() = loadStr + EXUstd::ToString(i);
			}
		}

		//change marker indices in sensors:
		Index cntSensors = 0;
		for (auto* item : GetCSystem().GetSystemData().GetCSensors())
		{
			if (EXUstd::IsOfType(item->GetType(), SensorType::Load))
			{
				if (item->GetLoadNumber() == deleteItemNumber)
				{
					if (!suppressWarnings) {
						PyWarning("system.deleteLoadUsed", "DeleteLoad: Sensor with ID " +
							EXUstd::ToString(cntSensors) +
							" references to deleted load " +
							EXUstd::ToString(deleteItemNumber));
					}
					item->SetLoadNumber(EXUstd::InvalidIndex);
				}
				else if (item->GetLoadNumber() > deleteItemNumber)
				{
					//pout << "  sensor" << cntSensors << ": change load " << item->GetLoadNumber() << " to " << item->GetLoadNumber() - 1 << "\n";
					item->SetLoadNumber(item->GetLoadNumber() - 1);
				}
			}
			cntSensors++;
		}

		if (deleteDependentMarkers)
		{
			DeleteMarker(dependentMarkerNumber);
		}

	}
	else
	{
		PyError(STDstring("MainSystem::DeleteLoad: access to invalid load number ") + EXUstd::ToString(deleteItemNumber), PyErrorType::indexError);
	}
}





//! get object's dictionary by name; does not throw a error message
LoadIndex MainSystem::PyGetLoadNumber(STDstring itemName)
{
	Index ind = EXUstd::GetIndexByName(mainSystemData.GetMainLoads(), itemName);
	if (ind != EXUstd::InvalidIndex)
	{
		return Handle<LoadIndex>(ind);
	}
	else
	{
		return EXUstd::InvalidIndex;
	}
}

//! hook to read object's dictionary
py::dict MainSystem::PyGetLoad(const py::object& itemIndex)
{
	Index itemNumber = EPyUtils::ItemIndexFromPython<LoadIndex>(itemIndex);
	if (EXUstd::IndexIsInRange(itemNumber, 0, mainSystemData.GetMainLoads().NumberOfItems()) )
	{
		return mainSystemData.GetMainLoads().GetItem(itemNumber)->GetDictionary();
	}
	else
	{
		PyError(STDstring("MainSystem::GetLoad: access to invalid load number ") + EXUstd::ToString(itemNumber), PyErrorType::indexError);
		py::dict d;
		return d;
	}
}

////! get object's dictionary by name
//py::dict MainSystem::PyGetLoadByName(STDstring itemName)
//{
//	Index ind = (Index)PyGetLoadNumber(itemName);
//	if (ind != EXUstd::InvalidIndex) { return PyGetLoad(ind); }
//	else
//	{
//		PyError(STDstring("MainSystem::GetLoad: access to invalid object '") + itemName + "'");
//		return py::dict();
//	}
//}

//! modify object's dictionary
void MainSystem::PyModifyLoad(const py::object& itemIndex, py::dict d)
{
	SystemAccessGuard systemAccess(*GetCSystem().GetPostProcessData(), true); //the render thread does not read the items meanwhile (#3239)
	Index itemNumber = EPyUtils::ItemIndexFromPython<LoadIndex>(itemIndex);
	if (EXUstd::IndexIsInRange(itemNumber, 0, mainSystemData.GetMainLoads().NumberOfItems()))
	{
		SystemHasChanged();
		CheckDictionaryKeys(mainSystemData.GetMainLoads().GetItem(itemNumber)->GetParameterIDTable(), d, "loadType", "ModifyLoad");
		mainSystemData.GetMainLoads().GetItem(itemNumber)->SetWithDictionary(d);
		InteractiveModeActions();
	}
	else
	{
		PyError(STDstring("MainSystem::ModifyLoad: access to invalid load number ") + EXUstd::ToString(itemNumber), PyErrorType::indexError);
	}
}

//! get LoadPoint default values, which helps for manual writing of python input
py::dict MainSystem::PyGetLoadDefaults(STDstring typeName)
{
	py::dict d;
	if (typeName.size() == 0) //in case of empty string-->return available default names!
	{
		PyError(STDstring("MainSystem::GetLoadDefaults: typeName needed'"), PyErrorType::valueError);
		return d;
	}

	MainLoad* object = mainObjectFactory.CreateMainLoad(*this, typeName); //create object with typeName

	if (object)
	{
		d = object->GetDictionary();
		delete object->GetCLoad();
		delete object;
	}
	else
	{
		PyError(STDstring("MainSystem::GetLoadDefaults: unknown load type '") + typeName + "'", PyErrorType::valueError);
	}
	return d;
}

//! Get current load values, specifically if user-defined loads are used
py::object MainSystem::PyGetLoadValues(const py::object& itemIndex) const
{

	Index itemNumber = EPyUtils::ItemIndexFromPython<LoadIndex>(itemIndex);
	if (EXUstd::IndexIsInRange(itemNumber, 0, mainSystemData.GetMainLoads().NumberOfItems()))
	{
		GetMainSystemData().RaiseIfNotConsistent("GetLoadValues", itemNumber, ItemType::Load);
		Real t = GetCSystem().GetSystemData().GetCData().GetCurrent().GetTime(); //only current time available
		return mainSystemData.GetMainLoads().GetItem(itemNumber)->GetLoadValues(GetCSystem().GetSystemData().GetMainSystemBacklink(), t);
	}
	else
	{
		PyError(STDstring("MainSystem::GetLoadValues: access to invalid load number ") + EXUstd::ToString(itemNumber), PyErrorType::indexError);
		return py::int_(EXUstd::InvalidIndex);
	}
}

//! Get (read) a parameter, given by its name or its ID, of the load itemIndex
py::object MainSystem::PyGetLoadParameter(const py::object& itemIndex, const py::object& parameter) const
{
	return GetItemParameter<LoadIndex>(*this, itemIndex, parameter, "GetLoadParameter");
}

//! Set (write) a parameter, given by its name or its ID, of the load itemIndex to value
void MainSystem::PySetLoadParameter(const py::object& itemIndex, const py::object& parameter, const py::object& value)
{
	SetItemParameter<LoadIndex>(*this, itemIndex, parameter, value, "SetLoadParameter");
}


//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  SENSOR
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

//! this is the hook to the object factory, handling all kinds of objects, nodes, ...
Index MainSystem::AddMainSensor(const py::dict& d)
{
	SystemAccessGuard systemAccess(*GetCSystem().GetPostProcessData(), true); //the render thread does not read the items meanwhile (#3239)
	SystemHasChanged();
	Index ind = GetMainObjectFactory().AddMainSensor(*this, d);
	InteractiveModeActions();
	return ind;
};

SensorIndex MainSystem::AddMainSensorPyClass(const py::object& pyObject)
{
	py::dict dictObject;
	Index itemIndex = 0;

	try
	{
		if (py::isinstance<py::dict>(pyObject))
		{
			dictObject = py::cast<py::dict>(pyObject); //convert py::object to dict
		}
		else //must be itemInterface convertable to dict ==> otherwise raises pybind error
		{
			dictObject = py::dict(pyObject); //applies dict command to pyObject ==> converts object class to dictionary
		}
		itemIndex = AddMainSensor(dictObject);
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
		//will fail, if dictObject is invalid: PyError("Error in AddSensor(...) with dictionary=\n" + EXUstd::ToString(dictObject) +
		PyError(STDstring("Error in AddSensor(...):") +
			"\nCheck your python code (negative indices, invalid or undefined parameters, ...)\nException message=\n" + STDstring(ex.what()));
		//not needed due to change of PyError: throw(ex); //avoid multiple exceptions trown again (don't know why!)!
	}
	catch (...) //any other exception
	{
		PyError(STDstring("Error in AddSensor(...):") +
			"\nCheck your python code (negative indices, invalid or undefined parameters, ...)\n");
	}
	return Handle<SensorIndex>(itemIndex);
}

//! Consistently delete a MainSensor from Python
void MainSystem::PyDeleteSensor(const py::object& sensorNumber, bool suppressWarnings)
{
	SystemAccessGuard systemAccess(*GetCSystem().GetPostProcessData(), true); //the render thread does not read the items meanwhile (#3239)
	Index deleteItemNumber = EPyUtils::ItemIndexFromPython<SensorIndex>(sensorNumber);
	SystemHasChanged();
	ClearCreateInfo();
	DeleteSensor(deleteItemNumber, suppressWarnings);
	InteractiveModeActions();
}

//! Consistently delete a MainSensor from Python
void MainSystem::DeleteSensor(Index deleteItemNumber, bool suppressWarnings)
{
	if (EXUstd::IndexIsInRange(deleteItemNumber, 0, mainSystemData.GetMainSensors().NumberOfItems()))
	{
		//delete object pointers:
		delete GetCSystem().GetSystemData().GetCSensors()[deleteItemNumber];
		delete GetVisualizationSystem().GetVisualizationSystemData().GetVisualizationSensors()[deleteItemNumber];
		delete GetMainSystemData().GetMainSensors()[deleteItemNumber];

		//remove item from list
		GetCSystem().GetSystemData().GetCSensors().Remove(deleteItemNumber);
		GetVisualizationSystem().GetVisualizationSystemData().GetVisualizationSensors().Remove(deleteItemNumber);
		GetMainSystemData().GetMainSensors().Remove(deleteItemNumber);

		//adapt standard names
		STDstring sensorStr = "sensor";
		for (Index i = deleteItemNumber; i < GetMainSystemData().GetMainSensors().NumberOfItems(); i++)
		{
			MainSensor* sensor = GetMainSystemData().GetMainSensors()[i];
			if (sensor->GetName() == sensorStr + EXUstd::ToString(i + 1))
			{
				//pout << "RENAME:" << sensor->GetName() << " into " << sensorStr + EXUstd::ToString(i) << "\n";
				sensor->GetName() = sensorStr + EXUstd::ToString(i);
			}
		}

		//change marker indices in sensors:
		Index cntSensors = 0;
		for (auto* item : GetCSystem().GetSystemData().GetCSensors())
		{
			if (EXUstd::IsOfType(item->GetType(), SensorType::UserFunction))
			{
				for (Index i = 0; i < item->GetNumberOfSensors(); i++)
				{
					if (item->GetSensorNumber(i) == deleteItemNumber)
					{
						if (!suppressWarnings) {
							PyWarning("system.deleteSensorUsed", "DeleteSensor: Sensor with ID " +
								EXUstd::ToString(cntSensors) + " [" + EXUstd::ToString(i) + "]" +
								" references to deleted sensor " +
								EXUstd::ToString(deleteItemNumber));
						}
						item->SetSensorNumber(i, EXUstd::InvalidIndex);
					}
					else if (item->GetSensorNumber(i) > deleteItemNumber)
					{
						pout << "  sensor" << cntSensors << ": change sensor " << item->GetSensorNumber(i) << " [" << EXUstd::ToString(i) <<  "]" << " to " << item->GetSensorNumber(i) - 1 << "\n";
						item->SetSensorNumber(i, item->GetSensorNumber(i) - 1);
					}
				}
			}
			cntSensors++;
		}

	}
	else
	{
		PyError(STDstring("MainSystem::DeleteSensor: access to invalid sensor number ") + EXUstd::ToString(deleteItemNumber), PyErrorType::indexError);
	}
}




//! get object's dictionary by name; does not throw a error message
SensorIndex MainSystem::PyGetSensorNumber(STDstring itemName)
{
	Index ind = EXUstd::GetIndexByName(mainSystemData.GetMainSensors(), itemName);
	if (ind != EXUstd::InvalidIndex)
	{
		return Handle<SensorIndex>(ind);
	}
	else
	{
		return EXUstd::InvalidIndex;
	}
}

//! hook to read object's dictionary
py::dict MainSystem::PyGetSensor(const py::object& itemIndex)
{
	Index itemNumber = EPyUtils::ItemIndexFromPython<SensorIndex>(itemIndex);
	if (EXUstd::IndexIsInRange(itemNumber, 0, mainSystemData.GetMainSensors().NumberOfItems()) )
	{
		return mainSystemData.GetMainSensors().GetItem(itemNumber)->GetDictionary();
	}
	else
	{
		PyError(STDstring("MainSystem::GetSensor: access to invalid sensor number ") + EXUstd::ToString(itemNumber), PyErrorType::indexError);
		py::dict d;
		return d;
	}
}

////! get object's dictionary by name
//py::dict MainSystem::PyGetSensorByName(STDstring itemName)
//{
//	Index ind = (Index)PyGetSensorNumber(itemName);
//	if (ind != EXUstd::InvalidIndex) { return PyGetSensor(ind); }
//	else
//	{
//		PyError(STDstring("MainSystem::GetSensor: access to invalid object '") + itemName + "'");
//		return py::dict();
//	}
//}

//! modify object's dictionary
void MainSystem::PyModifySensor(const py::object& itemIndex, py::dict d)
{
	SystemAccessGuard systemAccess(*GetCSystem().GetPostProcessData(), true); //the render thread does not read the items meanwhile (#3239)
	Index itemNumber = EPyUtils::ItemIndexFromPython<SensorIndex>(itemIndex);
	if (EXUstd::IndexIsInRange(itemNumber, 0, mainSystemData.GetMainSensors().NumberOfItems()))
	{
		SystemHasChanged();
		CheckDictionaryKeys(mainSystemData.GetMainSensors().GetItem(itemNumber)->GetParameterIDTable(), d, "sensorType", "ModifySensor");
		mainSystemData.GetMainSensors().GetItem(itemNumber)->SetWithDictionary(d);
		InteractiveModeActions();
	}
	else
	{
		PyError(STDstring("MainSystem::ModifySensor: access to invalid sensor number ") + EXUstd::ToString(itemNumber), PyErrorType::indexError);
	}
}

//! get Sensor's default values, which helps for manual writing of python input
py::dict MainSystem::PyGetSensorDefaults(STDstring typeName)
{
	py::dict d;
	if (typeName.size() == 0) //in case of empty string-->return available default names!
	{
		PyError(STDstring("MainSystem::GetSensorDefaults: typeName needed'"), PyErrorType::valueError);
		return d;
	}

	MainSensor* object = mainObjectFactory.CreateMainSensor(*this, typeName); //create object with typeName

	if (object)
	{
		d = object->GetDictionary();
		delete object->GetCSensor();
		delete object;
	}
	else
	{
		PyError(STDstring("MainSystem::GetSensorDefaults: unknown sensor type '") + typeName + "'", PyErrorType::valueError);
	}
	return d;
}

//! get sensor's values
py::object MainSystem::PyGetSensorValues(const py::object& itemIndex, ConfigurationType configuration)
{

	Index itemNumber = EPyUtils::ItemIndexFromPython<SensorIndex>(itemIndex);
	if (EXUstd::IndexIsInRange(itemNumber, 0, mainSystemData.GetMainSensors().NumberOfItems()))
	{
		GetMainSystemData().RaiseIfNotConsistentNorReference("GetSensorValues", configuration, itemNumber, ItemType::Sensor);
		return mainSystemData.GetMainSensors().GetItem(itemNumber)->GetSensorValues(GetCSystem().GetSystemData(), configuration);
	}
	else
	{
		PyError(STDstring("MainSystem::GetSensorValues: access to invalid sensor number ") + EXUstd::ToString(itemNumber), PyErrorType::indexError);
		return py::int_(EXUstd::InvalidIndex);
	}
}

//! get sensor's stored data (if it exists ...)
py::array_t<Real> MainSystem::PyGetSensorStoredData(const py::object& itemIndex)
{

	Index itemNumber = EPyUtils::ItemIndexFromPython<SensorIndex>(itemIndex);
	if (EXUstd::IndexIsInRange(itemNumber, 0, mainSystemData.GetMainSensors().NumberOfItems()))
	{
		if (!mainSystemData.GetMainSensors().GetItem(itemNumber)->GetCSensor()->GetStoreInternalFlag())
		{
			PyError(STDstring("MainSystem::GetSensorStoredData: sensor number ") + EXUstd::ToString(itemNumber)+" has no internal data as storeInternal==False", PyErrorType::modelError);
			return py::int_(EXUstd::InvalidIndex);
		}
		return mainSystemData.GetMainSensors().GetItem(itemNumber)->GetInternalStorage();
	}
	else
	{
		PyError(STDstring("MainSystem::GetSensorStoredData: access to invalid sensor number ") + EXUstd::ToString(itemNumber), PyErrorType::indexError);
		return py::int_(EXUstd::InvalidIndex);
	}
}



//! set or append a row [time, values...] of the stored data of a sensor; the counterpart of GetSensorStoredData (#3824)
void MainSystem::PySetSensorStoredData(const py::object& itemIndex, Index index, const std::vector<Real>& row)
{
	Index itemNumber = EPyUtils::ItemIndexFromPython<SensorIndex>(itemIndex);
	if (!EXUstd::IndexIsInRange(itemNumber, 0, mainSystemData.GetMainSensors().NumberOfItems()))
	{
		PyError(STDstring("MainSystem::SetSensorStoredData: access to invalid sensor number ") + EXUstd::ToString(itemNumber), PyErrorType::indexError);
		return;
	}
	CSensor* sensor = mainSystemData.GetMainSensors().GetItem(itemNumber)->GetCSensor();
	if (!sensor->GetStoreInternalFlag())
	{
		PyError(STDstring("MainSystem::SetSensorStoredData: sensor ") + EXUstd::ToString(itemNumber) + " has storeInternal=False", PyErrorType::valueError);
		return;
	}
	if (row.size() < 2)
	{
		PyError(STDstring("MainSystem::SetSensorStoredData: the row must contain the time and the values of the sensor, [t, v0, ...]"), PyErrorType::valueError);
		return;
	}
	Vector rowVector((Index)row.size());
	for (Index i = 0; i < (Index)row.size(); i++) { rowVector[i] = row[i]; }
	sensor->SetStoredDataRow(index, rowVector);
}

//! Get (read) a parameter, given by its name or its ID, of the sensor itemIndex
py::object MainSystem::PyGetSensorParameter(const py::object& itemIndex, const py::object& parameter) const
{
	return GetItemParameter<SensorIndex>(*this, itemIndex, parameter, "GetSensorParameter");
}

//! Set (write) a parameter, given by its name or its ID, of the sensor itemIndex to value
void MainSystem::PySetSensorParameter(const py::object& itemIndex, const py::object& parameter, const py::object& value)
{
	SetItemParameter<SensorIndex>(*this, itemIndex, parameter, value, "SetSensorParameter");
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  MATERIAL (#3522)
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

//! the dictionary of a material item: a dict, or an object that dict() converts (the classes of exudyn.itemInterface)
static py::dict MaterialDictionary(const py::object& pyObject, const char* where)
{
	if (py::isinstance<py::dict>(pyObject)) { return py::cast<py::dict>(pyObject); }
	try
	{
		return py::cast<py::dict>(py::dict(pyObject));
	}
	catch (const std::exception&)
	{
		CHECKandTHROWstring((STDstring(where) + ": a material must be a dict or a material class of exudyn.itemInterface, not '"
			+ STDstring(py::str(pyObject.get_type().attr("__name__"))) + "'").c_str(), ExudynTypeError);
	}
	return py::dict();
}

MaterialIndex MainSystem::PyAddMaterial(const py::object& pyObject)
{
	SystemAccessGuard systemAccess(*GetCSystem().GetPostProcessData(), true); //the render thread does not read the items meanwhile (#3239)
	py::dict d = MaterialDictionary(pyObject, "MainSystem::AddMaterial");
	CHECKandTHROW(d.contains("materialType"), "MainSystem::AddMaterial: the material has no materialType", ExudynValueError);
	STDstring type = py::cast<STDstring>(d["materialType"]);
	MainMaterial::SolidLaw(type); //refuses an unknown type

	Index n = mainSystemData.GetMainMaterials().NumberOfItems();
	STDstring name = d.contains("name") ? py::cast<STDstring>(d["name"]) : STDstring();
	if (name.size() == 0) { name = "material" + EXUstd::ToString(n); }
	CHECKandTHROW(EXUstd::GetIndexByName(mainSystemData.GetMainMaterials(), name) == EXUstd::InvalidIndex,
		("MainSystem::AddMaterial: a material named '" + name + "' exists already").c_str(), ExudynValueError);

	CMaterial* cMaterial = new CMaterial();
	MainMaterial* mainMaterial = new MainMaterial();
	mainMaterial->SetCMaterial(cMaterial, type);
	mainMaterial->SetName(name);
	try
	{
		mainMaterial->SetWithDictionary(d);
	}
	catch (...)
	{
		delete mainMaterial;
		delete cMaterial;
		throw;
	}
	mainMaterial->SetName(name); //the default name, if d has an empty one
	SystemHasChanged();
	GetCSystem().GetSystemData().GetCMaterials().Append(cMaterial);
	mainSystemData.GetMainMaterials().Append(mainMaterial);
	InteractiveModeActions();
	return Handle<MaterialIndex>(n);
}

//! the material number, checked
Index MainSystem::MaterialNumber(const py::object& materialNumber, const char* where) const
{
	Index n = EPyUtils::ItemIndexFromPython<MaterialIndex>(materialNumber);
	CHECKandTHROW(EXUstd::IndexIsInRange(n, 0, mainSystemData.GetMainMaterials().NumberOfItems()),
		(STDstring(where) + ": invalid material number " + EXUstd::ToString(n) + "; the system has "
			+ EXUstd::ToString(mainSystemData.GetMainMaterials().NumberOfItems()) + " materials").c_str(), ExudynIndexError);
	return n;
}

void MainSystem::PyDeleteMaterial(const py::object& materialNumber)
{
	SystemAccessGuard systemAccess(*GetCSystem().GetPostProcessData(), true);
	Index n = MaterialNumber(materialNumber, "MainSystem::DeleteMaterial");
	//a material that an object uses is not deleted; the objects on the materials after it take their new numbers
	auto& mainObjects = mainSystemData.GetMainObjects();
	std::vector<ArrayIndex> objectMaterials(mainObjects.NumberOfItems()); //the material numbers of each object, materialNumber or materialNumbers (#4028)
	std::vector<STDstring> materialParameter(mainObjects.NumberOfItems());
	for (Index i = 0; i < mainObjects.NumberOfItems(); i++)
	{
		py::dict d = mainObjects[i]->GetDictionary();
		for (const char* name : { "materialNumber", "materialNumbers" })
		{
			if (!d.contains(name)) { continue; }
			materialParameter[i] = name;
			py::list numbers;
			if (py::isinstance<py::list>(d[name])) { numbers = py::reinterpret_borrow<py::list>(d[name]); }
			else { numbers.append(d[name]); }
			EPyUtils::ItemIndexFromPython<MaterialIndex>(numbers, objectMaterials[i]);
		}
		for (Index material : objectMaterials[i])
		{
			CHECKandTHROW(material != n, ("MainSystem::DeleteMaterial: material " + EXUstd::ToString(n)
				+ " is used by object " + EXUstd::ToString(i) + " ('" + mainObjects[i]->GetName()
				+ "'); give the object another material first, or delete it").c_str(), ExudynValueError);
		}
	}
	SystemHasChanged();
	auto& mainMaterials = mainSystemData.GetMainMaterials();
	auto& cMaterials = GetCSystem().GetSystemData().GetCMaterials();
	delete mainMaterials[n];
	delete cMaterials[n];
	mainMaterials.Remove(n);
	cMaterials.Remove(n);
	for (Index i = n; i < mainMaterials.NumberOfItems(); i++) //the default names follow the numbers, as for the other items
	{
		if (mainMaterials[i]->GetName() == "material" + EXUstd::ToString(i + 1))
		{
			mainMaterials[i]->SetName("material" + EXUstd::ToString(i));
		}
	}
	for (Index i = 0; i < mainObjects.NumberOfItems(); i++)
	{
		bool shifted = false;
		for (Index& material : objectMaterials[i])
		{
			if (material != EXUstd::InvalidIndex && material > n) { material--; shifted = true; }
		}
		if (!shifted) { continue; }
		const Index parameter = ParameterNumberFromName(mainObjects[i]->GetParameterIDTable(), materialParameter[i].c_str());
		if (materialParameter[i] == "materialNumber") { mainObjects[i]->SetParameterByNumber(parameter, py::cast(objectMaterials[i][0])); }
		else
		{
			py::list numbers;
			for (Index material : objectMaterials[i]) { numbers.append(material); }
			mainObjects[i]->SetParameterByNumber(parameter, numbers);
		}
	}
	InteractiveModeActions();
}

MaterialIndex MainSystem::PyGetMaterialNumber(STDstring materialName)
{
	Index n = EXUstd::GetIndexByName(mainSystemData.GetMainMaterials(), materialName);
	if (n == EXUstd::InvalidIndex) { return MaterialIndex(n); }
	return Handle<MaterialIndex>(n);
}

py::dict MainSystem::PyGetMaterial(const py::object& materialNumber) const
{
	return mainSystemData.GetMainMaterials()[MaterialNumber(materialNumber, "MainSystem::GetMaterial")]->GetDictionary();
}

void MainSystem::PyModifyMaterial(const py::object& materialNumber, const py::object& materialDict)
{
	SystemAccessGuard systemAccess(*GetCSystem().GetPostProcessData(), true);
	Index n = MaterialNumber(materialNumber, "MainSystem::ModifyMaterial");
	py::dict d = MaterialDictionary(materialDict, "MainSystem::ModifyMaterial");
	if (d.contains("name"))
	{
		STDstring name = py::cast<STDstring>(d["name"]);
		Index other = EXUstd::GetIndexByName(mainSystemData.GetMainMaterials(), name);
		CHECKandTHROW(other == EXUstd::InvalidIndex || other == n, ("MainSystem::ModifyMaterial: a material named '"
			+ name + "' exists already").c_str(), ExudynValueError);
	}
	mainSystemData.GetMainMaterials()[n]->SetWithDictionary(d); //no SystemHasChanged: the change counter (M5)
	InteractiveModeActions();
}

py::dict MainSystem::PyGetMaterialDefaults(STDstring typeName) const
{
	MainMaterial::SolidLaw(typeName); //refuses an unknown type
	CMaterial cMaterial;
	MainMaterial mainMaterial;
	mainMaterial.SetCMaterial(&cMaterial, typeName);
	return mainMaterial.GetDictionary();
}

Index MainSystem::PyGetMaterialHistorySize(const py::object& materialNumber) const
{
	return MaterialNumberOfHistoryVariables(*mainSystemData.GetMainMaterials()[MaterialNumber(materialNumber, "MainSystem::GetMaterialHistorySize")]->GetCMaterial());
}

//! the solution of the last simulation as the dictionary of LoadSolutionFile, with 'source': 'internal' for the rows kept
//! in memory, else the name of the file; 'auto' takes the rows in memory unless they stopped at the size limit, then the
//! file of the last simulation settings, then the rows up to the limit
py::dict MainSystem::PyGetSolutionData(const STDstring& source)
{
	const char* where = "MainSystem::GetSolutionData";
	if (source != "auto" && source != "internal" && source != "file")
	{
		PyError(STDstring(where) + ": source must be 'auto', 'internal' or 'file', but is '" + source + "'", PyErrorType::valueError);
	}
	const SolutionStorage& storage = GetCSystem().GetSystemData().GetSolutionStorage();
	bool hasRows = storage.NumberOfRows() != 0;
	bool hasFile = false; //the last simulation wrote a solution file
	py::object settings = py::none();
	if (systemVariables.contains("simulationSettings"))
	{
		settings = systemVariables["simulationSettings"];
		hasFile = py::cast<bool>(settings.attr("solution").attr("file").attr("write"));
	}

	bool internal = (source == "internal") || (source == "auto" && hasRows && (!storage.SizeLimitReached() || !hasFile));
	if (!internal)
	{
		if (!hasFile)
		{
			PyError(STDstring(where) + ": no solution available: the last simulation " + (settings.is_none() ? "did not run" :
				"wrote no solution file (solution.file.write = False)") + (source == "auto" ? " and no rows are stored in memory (solution.storeInternal = False)" : ""),
				PyErrorType::valueError);
		}
		py::dict solution = py::module_::import("exudyn.basicUtilities").attr("_LoadSolutionFileOfSettings")(settings);
		return solution;
	}

	if (!hasRows)
	{
		PyError(STDstring(where) + ": no rows of the solution are stored in memory; set solution.storeInternal = True before the simulation", PyErrorType::valueError);
	}
	if (source == "auto" && storage.SizeLimitReached())
	{
		PyWarning("system.solutionSizeLimit", STDstring(where) + ": the solution in memory stopped at solution.internalSizeLimit and no solution file was written; the rows up to the limit are returned");
	}

	Index nRows = storage.NumberOfRows();
	py::dict solution;
	auto Sizes = [&storage](Index row)
	{
		py::list sizes;
		for (Index size : storage.GetRowSizes(row)) { sizes.append(size); }
		return sizes;
	};
	if (storage.RowsHaveEqualSizes())
	{
		Index nColumns = storage.RowLength(0);
		py::array_t<Real> data(std::vector<py::ssize_t>{ (py::ssize_t)nRows, (py::ssize_t)nColumns });
		Real* p = data.mutable_data();
		for (Index row = 0; row < nRows; row++) { std::copy(storage.RowData(row), storage.RowData(row) + nColumns, p + (size_t)row * nColumns); }
		solution["data"] = data;
		solution["columnsExported"] = Sizes(0);
		solution["nColumns"] = nColumns - 1;
	}
	else //rows of different sizes: a list of rows and a list of their sizes
	{
		py::list data, columnsExported;
		Index nColumns = 0;
		for (Index row = 0; row < nRows; row++)
		{
			Index n = storage.RowLength(row);
			py::array_t<Real> values(n);
			std::copy(storage.RowData(row), storage.RowData(row) + n, values.mutable_data());
			data.append(values);
			columnsExported.append(Sizes(row));
			nColumns = EXUstd::Maximum(nColumns, n - 1);
		}
		solution["data"] = data;
		solution["columnsExported"] = columnsExported;
		solution["nColumns"] = nColumns;
	}
	solution["nRows"] = nRows;
	solution["source"] = "internal";
	return solution;
}

py::object MainSystem::PyGetMaterialParameter(const py::object& materialNumber, const py::object& parameter) const
{
	const char* where = "MainSystem::GetMaterialParameter";
	const MainMaterial* material = mainSystemData.GetMainMaterials()[MaterialNumber(materialNumber, where)];
	return material->GetParameterByNumber(ParameterNumber(material->GetParameterIDTable(), parameter, where));
}

void MainSystem::PySetMaterialParameter(const py::object& materialNumber, const py::object& parameter, const py::object& value)
{
	const char* where = "MainSystem::SetMaterialParameter";
	Index n = MaterialNumber(materialNumber, where);
	SetMaterialParameterByNumber(n, ParameterNumber(mainSystemData.GetMainMaterials()[n]->GetParameterIDTable(), parameter, where), value, where);
}

void MainSystem::SetMaterialParameterByNumber(Index n, Index number, const py::object& value, const char* where)
{
	SystemAccessGuard systemAccess(*GetCSystem().GetPostProcessData(), true);
	if (number == 0) //the name
	{
		Index other = EXUstd::GetIndexByName(mainSystemData.GetMainMaterials(), py::cast<STDstring>(value));
		CHECKandTHROW(other == EXUstd::InvalidIndex || other == n, (STDstring(where) + ": a material named '"
			+ py::cast<STDstring>(value) + "' exists already").c_str(), ExudynValueError);
	}
	mainSystemData.GetMainMaterials()[n]->SetParameterByNumber(number, value); //no SystemHasChanged: the change counter (M5)
}


//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//MainSystemData functions
//the checks of the user's calls throw in every module, the fast one included, which compiles CHECKandTHROW out (#3293)
void MainSystemData::RaiseIfConfigurationIllegal(const char* functionName, ConfigurationType configuration, Index itemIndex, ItemType itemType) const
{
	if ((Index)configuration <= (Index)ConfigurationType::_None)
	{
		STDstring s = STDstring("MainSystem::") + functionName;
		if (itemIndex >= 0) { s += STDstring("(") + EXUstd::ToString(itemType) + " " + EXUstd::ToString(itemIndex) + ")"; }
		s += ": called with illegal configuration ConfigurationType._None";
		ThrowPyErrorType(PyErrorType::valueError, s.c_str());
	}
	else if ((Index)configuration >= (Index)ConfigurationType::EndOfEnumList)
	{
		STDstring s = STDstring("MainSystem::") + functionName;
		if (itemIndex >= 0) { s += STDstring("(") + EXUstd::ToString(itemType) + " " + EXUstd::ToString(itemIndex) + ")"; }
		s += ": called with illegal configuration ConfigurationType.???";
		ThrowPyErrorType(PyErrorType::valueError, s.c_str());
	}
	//else if (configuration == ConfigurationType::StartOfStep) //StartOfStep currently also initialized in CSystem
	//{
	//	STDstring s = STDstring("MainSystem::") + functionName;
	//	s += ": called with illegal configuration ConfigurationType.StartOfStep";
	//	CHECKandTHROWstring(s);
	//}
}

void MainSystemData::RaiseIfNotConsistentNorReference(const char* functionName, ConfigurationType configuration, Index itemIndex, ItemType itemType) const
{
	if (!GetCSystemData().GetCData().IsSystemConsistent() && configuration != ConfigurationType::Reference)
	{
		STDstring s = STDstring("MainSystem::") + functionName;
		if (itemIndex >= 0) { s += STDstring("(") + EXUstd::ToString(itemType) + " " + EXUstd::ToString(itemIndex) + ")"; }
		s += ": called with illegal configuration for inconsistent system; it may be either called for consistent system (needs mbs.Assemble() prior to this call and not change in mbs any more) or use configuration = ConfigurationType.Reference";
		ThrowPyErrorType(PyErrorType::modelError, s.c_str());
	}
}

void MainSystemData::RaiseIfNotConsistent(const char* functionName, Index itemIndex, ItemType itemType) const
{
	if (!GetCSystemData().GetCData().IsSystemConsistent())
	{
		STDstring s = STDstring("MainSystem::") + functionName;
		if (itemIndex >= 0) { s += STDstring("(") + EXUstd::ToString(itemType) + " " + EXUstd::ToString(itemIndex) + ")"; }
		s += ": called for inconsistent system; a call to mbs.Assemble() is necessary prior to this function call (such that mbs.systemIsConsistent returns True)";
		ThrowPyErrorType(PyErrorType::modelError, s.c_str());
	}
}

void MainSystemData::RaiseIfNotConsistentOrIllegalConfiguration(const char* functionName, ConfigurationType configuration,
	Index itemIndex, ItemType itemType) const
{
	RaiseIfNotConsistent(functionName, itemIndex, itemType);
	RaiseIfConfigurationIllegal(functionName, configuration, itemIndex, itemType);
}

void MainSystemData::RaiseIfNotOutputVariableTypeForReferenceConfiguration(const char* functionName, 
	OutputVariableType variableType, ConfigurationType configuration, Index itemIndex, ItemType itemType) const
{
	if (configuration == ConfigurationType::Reference && !IsOutputVariableTypeForReferenceConfiguration(variableType))
	{
		STDstring s = functionName;
		if (itemIndex >= 0) { s += STDstring("(") + EXUstd::ToString(itemType) + " " + EXUstd::ToString(itemIndex) + ")"; }
		s += ": called with ConfigurationType.Reference is only possible with an OutputVariableType suitable for reference configuration, being Position, Displacement, Distance, Rotation or Coordinate-like, but not Velocity, Acceleration, Force, Stress, etc.";
		ThrowPyErrorType(PyErrorType::valueError, s.c_str());
	}
}

