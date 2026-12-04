/** ***********************************************************************************************
* @brief		The item handles: the attributes of the bound index classes
* @details		Details:
				- docs/dev/design/itemHandles.md, section 3
				- here: the parameters as attributes (__getattr__, __setattr__), mainSystem, typeName;
				  the functions of the handles that call MainSystem (GetDict, GetOutput, ...) are in
				  python/exudyn/misc/itemHandles.py
*
* @author		Gerstmayr Johannes
* @date			2026-12-04 (created)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
* @note			Bug reports, support and further information:
* 				- email: johannes.gerstmayr@uibk.ac.at
* 				- weblink: https://github.com/jgerstmayr/EXUDYN
*
************************************************************************************************ */

#include "Main/ItemHandles.h"
#include "Utilities/BasicFunctions.h"

namespace
{
	//! the Python types of the five index classes, looked up once
	PyTypeObject* indexTypes[5] = { nullptr, nullptr, nullptr, nullptr, nullptr };

	void InitIndexTypes()
	{
		if (indexTypes[0] != nullptr) { return; }
		indexTypes[0] = (PyTypeObject*)py::type::of<NodeIndex>().ptr();
		indexTypes[1] = (PyTypeObject*)py::type::of<ObjectIndex>().ptr();
		indexTypes[2] = (PyTypeObject*)py::type::of<MarkerIndex>().ptr();
		indexTypes[3] = (PyTypeObject*)py::type::of<LoadIndex>().ptr();
		indexTypes[4] = (PyTypeObject*)py::type::of<SensorIndex>().ptr();
	}

	//! makes item a handle of mainSystem if it is an index of the five kinds; true if it was one
	bool AttachToIndex(const py::handle& item, MainSystem& mainSystem)
	{
		PyTypeObject* type = Py_TYPE(item.ptr());
		ItemHandleBase* handle = nullptr;
		if (type == indexTypes[0]) { handle = &item.cast<NodeIndex&>(); }
		else if (type == indexTypes[1]) { handle = &item.cast<ObjectIndex&>(); }
		else if (type == indexTypes[2]) { handle = &item.cast<MarkerIndex&>(); }
		else if (type == indexTypes[3]) { handle = &item.cast<LoadIndex&>(); }
		else if (type == indexTypes[4]) { handle = &item.cast<SensorIndex&>(); }
		if (handle == nullptr) { return false; }
		handle->SetMainSystem(&mainSystem, mainSystem.handleToken.Get());
		return true;
	}

	//! the system of a handle; raises if the index has none, or if it was reset or deleted
	template<class TItemIndex>
	MainSystem& HandleSystem(const TItemIndex& handle)
	{
		if (handle.mainSystem == nullptr)
		{
			throw py::attribute_error(handle.GetTypeString() + " " + EXUstd::ToString(handle.GetIndex()) + " is a number only: the " +
				"index of an item that a MainSystem returned (mbs.Add..., mbs.Get...Number, mbs.Create...) knows its system and gives access to the item");
		}
		if (handle.token.expired())
		{
			PyError(handle.GetTypeString() + " " + EXUstd::ToString(handle.GetIndex()) + ": the system of this index was reset or deleted",
				PyErrorType::valueError);
		}
		return *handle.mainSystem;
	}

	//! the item of a handle; raises if the number is not an item of the system (any more)
	template<class TItemIndex>
	auto* HandleItem(const TItemIndex& handle)
	{
		auto& items = ItemKind<TItemIndex>::Items(HandleSystem(handle));
		if (!EXUstd::IndexIsInRange(handle.GetIndex(), 0, items.NumberOfItems()))
		{
			PyError(handle.GetTypeString() + " " + EXUstd::ToString(handle.GetIndex()) + ": the system has no " + ItemKind<TItemIndex>::word +
				" with this number (any more); it has " + EXUstd::ToString(items.NumberOfItems()), PyErrorType::indexError);
		}
		return items.GetItem(handle.GetIndex());
	}

	//! the number of the parameter name of the item, which is no visualization parameter; AttributeError else
	template<class TMainItem>
	Index AttributeParameterNumber(const TMainItem* item, const STDstring& name)
	{
		const ParameterIDTable& table = item->GetParameterIDTable();
		Index number = ParameterNumberFromName(table, name);
		if (number < 0 || number >= table.firstVisualizationParameter)
		{
			STDstring names;
			for (Index i = 0; i < table.firstVisualizationParameter; i++) { names += (i ? ", " : "") + STDstring(ParameterName(table, i)); }
			throw py::attribute_error(STDstring(table.typeName) + " has no parameter '" + name + "'; its parameters are: " + names +
				"; the visualization parameters are attributes of .visualization");
		}
		return number;
	}

	template<class TItemIndex>
	py::object HandleGetAttribute(const TItemIndex& self, const STDstring& name)
	{
		if (name.size() == 0 || name[0] == '_') //__array__, ... which Python and numpy look for
		{
			throw py::attribute_error("'" + self.GetTypeString() + "' object has no attribute '" + name + "'");
		}
		auto* item = HandleItem(self);
		return AttachMainSystem(item->GetParameterByNumber(AttributeParameterNumber(item, name)), *self.mainSystem);
	}

	template<class TItemIndex>
	void HandleSetAttribute(const TItemIndex& self, const STDstring& name, const py::object& value)
	{
		auto* item = HandleItem(self);
		Index number = AttributeParameterNumber(item, name);
		SetItemParameterByNumber(*self.mainSystem, item, self.GetIndex(), number, value, "handle", ItemKind<TItemIndex>::word);
	}

	template<class TItemIndex>
	void DefineHandle(py::module& m, const char* className)
	{
		auto c = py::reinterpret_borrow<py::class_<TItemIndex>>(m.attr(className));
		c.def("__getattr__", &HandleGetAttribute<TItemIndex>, "a parameter of the item, oBody.mass; only for an index the system returned (a handle)")
		 .def("__setattr__", &HandleSetAttribute<TItemIndex>, "set a parameter of the item, oBody.mass = 2")
		 .def("_WithSystem", [](const TItemIndex& self, MainSystem& mainSystem) { TItemIndex handle(self.GetIndex()); handle.SetMainSystem(&mainSystem, mainSystem.handleToken.Get()); return handle; },
			"internal: the handle of this number in the system, for createInfo (python/exudyn/misc/itemHandles.py)")
		 .def_property_readonly("mainSystem", [](const TItemIndex& self) { return py::cast(&HandleSystem(self), py::return_value_policy::reference); },
			"the MainSystem of the item")
		 .def_property_readonly("typeName", [](const TItemIndex& self) { return STDstring(HandleItem(self)->GetParameterIDTable().typeName); },
			"the class name of the item in exudyn.itemInterface, e.g. 'ObjectMassPoint'");
	}
}

py::object AttachMainSystem(const py::object& value, MainSystem& mainSystem)
{
	InitIndexTypes();
	if (PyList_Check(value.ptr()))
	{
		for (auto item : value)
		{
			if (!AttachToIndex(item, mainSystem)) { break; } //a list of indices or of something else
		}
	}
	else
	{
		AttachToIndex(value, mainSystem);
	}
	return value;
}

void InitItemHandles(py::module& m)
{
	DefineHandle<NodeIndex>(m, "NodeIndex");
	DefineHandle<ObjectIndex>(m, "ObjectIndex");
	DefineHandle<MarkerIndex>(m, "MarkerIndex");
	DefineHandle<LoadIndex>(m, "LoadIndex");
	DefineHandle<SensorIndex>(m, "SensorIndex");
}
