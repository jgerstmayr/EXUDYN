/** ***********************************************************************************************
* @brief        the parts of ObjectSolidFEM and ObjectSolidTetrahedron that do not depend on the object: the material
*               item, the context of a user law, its user functions, the step size of the history laws
* @details      Details:
*               - templates on the object, which has GetCSystemData(), GetObjectNumber() and, for the material
*                 functions, the parameter materialNumber (ObjectSolidTetrahedron; ObjectSolidFEM has a material per
*                 element and uses UserLawContext and StepSize); included by the two .cpp files only, after CSystemData.h
*
* @author       Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use       Implemented by Anthropic Claude Code
* @date         2026-11-24
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
*
************************************************************************************************ */
#ifndef SOLIDOBJECTS__H
#define SOLIDOBJECTS__H

#include "Main/CSystemData.h"
#include "System/CMaterialSolid.h" //MaterialSolid::UserLawContext
#include "System/CMaterialUser.h" //the stressUserFunction of MaterialSolidUser

namespace SolidObjects
{
	//! the material item of the object, checked
	template<class TObject>
	const CMaterial& Material(const TObject& object, const char* itemName)
	{
		const ResizableArray<CMaterial*>& materials = object.GetCSystemData()->GetCMaterials();
		const Index materialNumber = object.GetParameters().materialNumber;
		CHECKandTHROW(EXUstd::IndexIsInRange(materialNumber, 0, materials.NumberOfItems()),
			(STDstring(itemName) + ": materialNumber is not the number of a material").c_str(), ExudynValueError);
		return *materials[materialNumber];
	}

	//! the material item, or nullptr if materialNumber is no material (yet)
	template<class TObject>
	const CMaterial* MaterialOrNull(const TObject& object)
	{
		const ResizableArray<CMaterial*>& materials = object.GetCSystemData()->GetCMaterials();
		const Index materialNumber = object.GetParameters().materialNumber;
		return EXUstd::IndexIsInRange(materialNumber, 0, materials.NumberOfItems()) ? materials[materialNumber] : nullptr;
	}

	//! what the stressUserFunction of a MaterialSolidUser gets: the system, the current time, the number of the object
	//! and the reference positions of the nodes of an element; empty for the other laws
	template<class TObject>
	MaterialSolid::UserLawContext UserLawContext(const TObject& object, const CMaterial& material, const Real* referencePositions, const Real* history)
	{
		MaterialSolid::UserLawContext context;
		if (material.solidLaw != MaterialSolidLaw::User) { return context; }
		context.history = history;
		context.system = &object.GetCSystemData()->GetMainSystemBacklink();
		context.time = object.GetCSystemData()->GetConfigurationTime(ConfigurationType::Current);
		context.itemNumber = object.GetObjectNumber();
		context.referencePositions = referencePositions;
		return context;
	}

	//! the stressUserFunction of a MaterialSolidUser: a Python function puts the object into the main thread
	template<class TObject>
	void AddUserFunctions(const TObject& object, ResizableArray<const UserFunctionBase*>& list)
	{
		const CMaterial* material = MaterialOrNull(object);
		if (material && material->userLaw) { list.Append(&material->userLaw->stressUserFunction); }
	}

	//! true with a MaterialSolidUser: the access functions (outputs) evaluate its stress
	template<class TObject>
	bool CallsUserFunctions(const TObject& object)
	{
		const CMaterial* material = MaterialOrNull(object);
		return material && material->solidLaw == MaterialSolidLaw::User;
	}

	//! the size of the current step, current time minus the time of the start of the step, for the Maxwell law and
	//! the step size a user law reads
	inline Real StepSize(const CSystemData& systemData)
	{
		const CData& data = systemData.GetCData();
		return data.currentState.time - data.startOfStepState.time;
	}
}

#endif
