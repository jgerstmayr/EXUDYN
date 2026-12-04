/** ***********************************************************************************************
* @brief		The item handles: the attributes of the bound index classes
* @details		Details:
				- docs/dev/design/itemHandles.md, section 3
				- here: the parameters as attributes (__getattr__, __setattr__), mainSystem, typeName, ==, hash;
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

#include <cstring>
#include "Main/ItemHandles.h"
#include "Utilities/BasicFunctions.h"

namespace
{
	//! the Python types of the index classes, looked up once
	PyTypeObject* indexTypes[6] = { nullptr, nullptr, nullptr, nullptr, nullptr, nullptr };

	void InitIndexTypes()
	{
		if (indexTypes[0] != nullptr) { return; }
		indexTypes[0] = (PyTypeObject*)py::type::of<NodeIndex>().ptr();
		indexTypes[1] = (PyTypeObject*)py::type::of<ObjectIndex>().ptr();
		indexTypes[2] = (PyTypeObject*)py::type::of<MarkerIndex>().ptr();
		indexTypes[3] = (PyTypeObject*)py::type::of<LoadIndex>().ptr();
		indexTypes[4] = (PyTypeObject*)py::type::of<SensorIndex>().ptr();
		indexTypes[5] = (PyTypeObject*)py::type::of<MaterialIndex>().ptr();
	}

	//! makes item a handle of mainSystem if it is an index of one of the kinds; true if it was one
	bool AttachToIndex(const py::handle& item, MainSystem& mainSystem)
	{
		PyTypeObject* type = Py_TYPE(item.ptr());
		ItemHandleBase* handle = nullptr;
		if (type == indexTypes[0]) { handle = &item.cast<NodeIndex&>(); }
		else if (type == indexTypes[1]) { handle = &item.cast<ObjectIndex&>(); }
		else if (type == indexTypes[2]) { handle = &item.cast<MarkerIndex&>(); }
		else if (type == indexTypes[3]) { handle = &item.cast<LoadIndex&>(); }
		else if (type == indexTypes[4]) { handle = &item.cast<SensorIndex&>(); }
		else if (type == indexTypes[5]) { handle = &item.cast<MaterialIndex&>(); }
		if (handle == nullptr) { return false; }
		handle->SetMainSystem(&mainSystem, mainSystem.handleToken.Get());
		return true;
	}

	//! true if item is an index of one of the kinds
	bool IsIndexType(const py::handle& item)
	{
		InitIndexTypes();
		PyTypeObject* type = Py_TYPE(item.ptr());
		for (PyTypeObject* indexType : indexTypes) { if (type == indexType) { return true; } }
		return false;
	}

	//! a == b of an index: with an index of the same kind equal if number and system agree (two indices without
	//! system by the number), with an int by the number, with None false; everything else raises a TypeError
	template<class TItemIndex>
	bool IndexEquals(const TItemIndex& self, const py::object& other, const char* className)
	{
		if (other.is_none()) { return false; }
		if (py::isinstance<TItemIndex>(other))
		{
			const TItemIndex& index = other.cast<const TItemIndex&>();
			if ((self.mainSystem == nullptr) != (index.mainSystem == nullptr))
			{
				throw py::type_error(STDstring(className) + " == " + className + ": an index of a system and an index without system ("
					+ className + "(3)) are not compared; compare their numbers, int(a) == int(b)");
			}
			if (self.GetIndex() != index.GetIndex()) { return false; }
			//the same system: the same MainSystem and the same token, which a reset renews
			return self.mainSystem == index.mainSystem && !self.token.owner_before(index.token) && !index.token.owner_before(self.token);
		}
		if (!PyBool_Check(other.ptr()) && PyIndex_Check(other.ptr()) && !IsIndexType(other))
		{
			return self.GetIndex() == py::cast<Index>(py::int_(other));
		}
		throw py::type_error(STDstring(className) + " == " + STDstring(py::str(Py_TYPE(other.ptr())->tp_name)) +
			": an index compares with an index of the same kind (" + className + "), with an int or with None");
	}

	//! ==, != and hash of an index class; the hash is the one of the number, as an index equals its int
	template<class TItemIndex>
	void DefineComparison(py::class_<TItemIndex>& c, const char* className)
	{
		c.def("__eq__", [className](const TItemIndex& self, const py::object& other) { return IndexEquals(self, other, className); },
			"a == b: for an index of the same kind equal if the number and the system agree, for an int if the number agrees, false for None; a TypeError otherwise")
		 .def("__ne__", [className](const TItemIndex& self, const py::object& other) { return !IndexEquals(self, other, className); },
			"the negation of ==")
		 .def("__hash__", [](const TItemIndex& self) { return py::hash(py::int_(self.GetIndex())); },
			"the hash of the number");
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
		DefineComparison(c, className);
	}
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//the material handles (docs/dev/design/itemHandles.md, section 3.4): the parameters of the material as attributes,
//a group as an attribute object, MaterialGroup of exudyn.misc.materialHandles, which reads and writes the paths of
//the group by their IDs; the functions GetItemDict and __iter__ are in that module as well
namespace
{
	//! the number of a parameter or a group of the material, by the attribute name; AttributeError for another name
	Index MaterialAttributeNumber(const MainMaterial* material, const STDstring& name)
	{
		const ParameterIDTable& table = material->GetParameterIDTable();
		Index number = (name.find('.') == STDstring::npos) ? ParameterNumberFromName(table, name) : -1;
		if (number < 0)
		{
			STDstring names;
			for (Index i = 0; i < table.numberOfParameters; i++)
			{
				const char* path = ParameterName(table, i);
				if (std::strchr(path, '.') == nullptr) { names += (names.size() ? ", " : "") + STDstring(path); }
			}
			throw py::attribute_error(STDstring(table.typeName) + " has no parameter '" + name + "'; its parameters are: " + names +
				"; the parameters of a group are attributes of the group, mSteel.damping.beta");
		}
		return number;
	}

	//! a parameter of the material, mSteel.youngsModulus, or a group as a MaterialGroup, mSteel.damping
	py::object MaterialGetAttribute(const py::object& self, const STDstring& name)
	{
		const MaterialIndex& handle = self.cast<const MaterialIndex&>();
		if (name.size() == 0 || name[0] == '_') //__array__, ... which Python and numpy look for
		{
			throw py::attribute_error("'MaterialIndex' object has no attribute '" + name + "'");
		}
		const MainMaterial* material = HandleItem(handle);
		Index number = MaterialAttributeNumber(material, name);
		if (material->IsGroup(number))
		{
			//the class, kept to the end of the interpreter
			static py::object* groupClass = new py::object(py::module_::import("exudyn.misc.materialHandles").attr("MaterialGroup"));
			return (*groupClass)(self, name, parameterIDFactor * material->GetParameterIDTable().typeNumber + number);
		}
		return material->GetParameterByNumber(number);
	}

	//! set a parameter of the material, mSteel.youngsModulus = 2e11; a group is not assigned as a whole
	void MaterialSetAttribute(const MaterialIndex& handle, const STDstring& name, const py::object& value)
	{
		const MainMaterial* material = HandleItem(handle);
		Index number = MaterialAttributeNumber(material, name);
		if (material->IsGroup(number))
		{
			throw py::attribute_error(STDstring(material->GetParameterIDTable().typeName) + ": the group '" + name +
				"' is not assigned as a whole; set its parameters (material." + name + ".<parameter> = ...), or give its dict to " +
				"mbs.SetMaterialParameter(material, '" + name + "', {...}) or mbs.ModifyMaterial");
		}
		handle.mainSystem->SetMaterialParameterByNumber(handle.GetIndex(), number, value, "MaterialIndex");
	}

	void DefineMaterialHandle(py::module& m)
	{
		auto c = py::reinterpret_borrow<py::class_<MaterialIndex>>(m.attr("MaterialIndex"));
		c.def("__getattr__", &MaterialGetAttribute, "a parameter of the material, mSteel.youngsModulus, or a group, mSteel.damping; only for an index the system returned (a handle)")
		 .def("__setattr__", &MaterialSetAttribute, "set a parameter of the material, mSteel.youngsModulus = 2e11")
		 .def_property_readonly("mainSystem", [](const MaterialIndex& self) { return py::cast(&HandleSystem(self), py::return_value_policy::reference); },
			"the MainSystem of the material")
		 .def_property_readonly("typeName", [](const MaterialIndex& self) { return STDstring(HandleItem(self)->GetParameterIDTable().typeName); },
			"the class name of the material in exudyn.itemInterface, e.g. 'MaterialSolidBasic'");
		DefineComparison(c, "MaterialIndex");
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
	DefineMaterialHandle(m);
}
