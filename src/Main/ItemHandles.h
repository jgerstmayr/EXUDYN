/** ***********************************************************************************************
* @brief		The item handles: an index of a node, object, marker, load, sensor or material that knows its system
* @details		Details:
				- docs/dev/internals/itemHandles.md, section 3
				- the index classes (System/ItemIndices.h) carry the system and its token
				- MainSystem returns its indices as handles (MainSystem::Handle); the parameters of the item are
				  attributes of the handle, read and written by their numbers (System/ItemParameterIDs.h)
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
#ifndef ITEMHANDLES__H
#define ITEMHANDLES__H

#include <optional>
#include "Main/MainSystem.h"
#include "Graphics/BodyGraphicsDataPython.h" //GraphicsDataContext
#include "System/ItemParameterIDs.h"

//! the items of a kind: their container in the system and the words of the messages
template<class TItemIndex> struct ItemKind;
template<> struct ItemKind<NodeIndex>
{
	static constexpr const char* word = "node";
	static ResizableArray<MainNode*>& Items(MainSystem& mainSystem) { return mainSystem.GetMainSystemData().GetMainNodes(); }
};
template<> struct ItemKind<ObjectIndex>
{
	static constexpr const char* word = "object";
	static ResizableArray<MainObject*>& Items(MainSystem& mainSystem) { return mainSystem.GetMainSystemData().GetMainObjects(); }
};
template<> struct ItemKind<MarkerIndex>
{
	static constexpr const char* word = "marker";
	static ResizableArray<MainMarker*>& Items(MainSystem& mainSystem) { return mainSystem.GetMainSystemData().GetMainMarkers(); }
};
template<> struct ItemKind<LoadIndex>
{
	static constexpr const char* word = "load";
	static ResizableArray<MainLoad*>& Items(MainSystem& mainSystem) { return mainSystem.GetMainSystemData().GetMainLoads(); }
};
template<> struct ItemKind<SensorIndex>
{
	static constexpr const char* word = "sensor";
	static ResizableArray<MainSensor*>& Items(MainSystem& mainSystem) { return mainSystem.GetMainSystemData().GetMainSensors(); }
};
template<> struct ItemKind<MaterialIndex>
{
	static constexpr const char* word = "material";
	static ResizableArray<MainMaterial*>& Items(MainSystem& mainSystem) { return mainSystem.GetMainSystemData().GetMainMaterials(); }
};

//! set the parameter of this number of an item to value; a visualization parameter is written while the render thread
//! does not read the items (#3239), with the item named in errors of its graphics data (#2304)
template<class TMainItem>
void SetItemParameterByNumber(MainSystem& mainSystem, TMainItem* item, Index itemNumber, Index number, const py::object& value,
	const char* where, const char* kind)
{
	const ParameterIDTable& table = item->GetParameterIDTable();
	bool isVisualization = number >= table.firstVisualizationParameter;
	SystemAccessGuard systemAccess(*mainSystem.GetCSystem().GetPostProcessData(), true, isVisualization);
	std::optional<GraphicsDataContext> context;
	if (isVisualization) { context.emplace(STDstring(where) + " (" + kind + " " + EXUstd::ToString(itemNumber) + ", " + ParameterName(table, number) + ")"); }
	item->SetParameterByNumber(number, value);
}

//! value with every index in it (an index, or a list of indices) made a handle of mainSystem; returns value
py::object AttachMainSystem(const py::object& value, MainSystem& mainSystem);

//! the attributes of the handles, added to the bound index classes
void InitItemHandles(py::module& m);

#endif
