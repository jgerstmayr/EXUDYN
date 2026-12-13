/** ***********************************************************************************************
* @brief		Implementation for MainNode
*
* @author		Gerstmayr Johannes (Original implementation / Maintainer / Prompting)
* @AI-use		Modified by Anthropic Claude Code
* @date			2019-07-23 (generated)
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

#include "Main/MainSystem.h"
#include "Pymodules/PyHomogeneousTransformation.h"
#include "Linalg/RigidBodyMath.h"
//#include "Pymodules/PybindUtilities.h"



//! GetOutputVariable with type and return value; copies values==>slow!; can be scalar or vector-valued! maps to CNode GetOutputVariable(...)
py::object MainNode::GetOutputVariable(OutputVariableType variableType, ConfigurationType configuration) const
{
	Vector value;
	//check if type is valid:
	if ((Index64)GetCNode()->GetOutputVariableTypes() & (Index64)variableType)
	{
		if (variableType == OutputVariableType::HomogeneousTransformation)
		{
			OutputVariableHomogeneousTransformation([this, configuration](OutputVariableType type, Vector& v) { GetCNode()->GetOutputVariable(type, configuration, v); }, value);
		}
		else { GetCNode()->GetOutputVariable(variableType, configuration, value); }

		//now check if it is scalar or a vector-valued:
		return OutputVariableToPython(variableType, value); //exu.HT for HomogeneousTransformation (#2789)
	}
	else
	{
		PyError(STDstring("Invalid OutputVariableType in MainNode::GetOutputVariable: '") + GetOutputVariableTypeString(variableType) + 
			"'; the node '" + GetName() + "' cannot compute the requested variable type" + OutputVariableOnlyInSensors(variableType), PyErrorType::valueError);
		return py::int_(EXUstd::InvalidIndex);
		//return py::object();
	}
}

//! what a marker needs for its accelerations, for the error of an output variable it cannot compute
STDstring MarkerAccelerationNote(OutputVariableType variableType)
{
	if (variableType != OutputVariableType::Acceleration && variableType != OutputVariableType::AngularAcceleration) { return ""; }
	return "; the accelerations of a marker are those of its body at its local position or of its node, where they give "
		"them, else computed from the derivative of its velocity by the coordinates (e.g. MarkerKinematicTreeRigid), "
		"which the other markers do not provide";
}

//! GetOutputVariable with type and return value; restricted to certain number of types
py::object MainMarker::GetOutputVariable(const CSystemData& cSystemData, OutputVariableType variableType, ConfigurationType configuration) const
{
	Vector values;
	if (GetCMarker()->GetOutputVariable(cSystemData, variableType, configuration, values))
	{
		return OutputVariableToPython(variableType, values); //exu.HT (#2789); one component as float, as for nodes and objects (#3794)
	}
	else
	{
		PyError(STDstring("Invalid OutputVariableType in MainMarker::GetOutputVariable: '") + GetOutputVariableTypeString(variableType) + 
			"'; the marker '" + GetName() + "' cannot compute the requested variable type" + OutputVariableOnlyInSensors(variableType) +
			MarkerAccelerationNote(variableType), PyErrorType::valueError);
		return py::int_(EXUstd::InvalidIndex);
	}
}

//! GetOutputVariable with type; writes values into value and returns true, if successful
bool CMarker::GetOutputVariable(const CSystemData& cSystemData, OutputVariableType variableType, ConfigurationType configuration, Vector& value) const
{
	Vector3D value3D;

	bool isSuccess = true;
	if (EXUstd::IsOfType((Index64)OutputVariableType::Coordinates + (Index64)OutputVariableType::Coordinates_t, (Index64)variableType))
	{
		if (configuration != ConfigurationType::Current || 
            (((Index)GetType() & (Index)(Marker::Coordinates + Marker::Coordinate)) == 0)) //added 2023-05-01: otherwise, returns any data stored in markerData
		{
			isSuccess = false;
		}
		else
		{
			bool computeJacobian = false;
			MarkerData markerData; //slow!
			ComputeMarkerData(cSystemData, computeJacobian, markerData);

			if (variableType == OutputVariableType::Coordinates)
			{
				value.CopyFrom(markerData.vectorValue);
			}
			if (variableType == OutputVariableType::Coordinates_t)
			{
				if (!markerData.velocityAvailable) { isSuccess = false; }
				else { value.CopyFrom(markerData.vectorValue_t); }
			}
		}
		return isSuccess;
	}

	if (variableType == OutputVariableType::Acceleration || variableType == OutputVariableType::AngularAcceleration)
	{
		return GetAcceleration(cSystemData, variableType, configuration, value);
	}

	switch (variableType)
	{
	case OutputVariableType::Displacement:
	{
		if (EXUstd::IsOfType(GetType(), Marker::Position))
		{
			Vector3D refPos;
			GetPosition(cSystemData, refPos, ConfigurationType::Reference);
			GetPosition(cSystemData, value3D, configuration);
			value.CopyFrom(value3D - refPos);
		}
		else { isSuccess = false; }
		break;
	}
	case OutputVariableType::Position:
	{
		if (EXUstd::IsOfType(GetType(), Marker::Position))
		{
			GetPosition(cSystemData, value3D, configuration); value.CopyFrom(value3D);
		}
		else { isSuccess = false; }
		break;
	}
	case OutputVariableType::Velocity:
	{
		if (EXUstd::IsOfType(GetType(), Marker::Position))
		{
			GetVelocity(cSystemData, value3D, configuration); value.CopyFrom(value3D);
		}
		else { isSuccess = false; }
		break;
	}
	case OutputVariableType::AngularVelocity:
	{
		if (EXUstd::IsOfType(GetType(), Marker::Orientation))
		{
			GetAngularVelocity(cSystemData, value3D, configuration); value.CopyFrom(value3D);
		}
		else { isSuccess = false; }
		break;
	}
	case OutputVariableType::AngularVelocityLocal:
	{
		if (EXUstd::IsOfType(GetType(), Marker::Orientation))
		{
			GetAngularVelocityLocal(cSystemData, value3D, configuration); value.CopyFrom(value3D);
		}
		else { isSuccess = false; }
		break;
	}
	case OutputVariableType::RotationMatrix:
	{
		if (EXUstd::IsOfType(GetType(), Marker::Orientation))
		{
			Matrix3D rot;
			GetRotationMatrix(cSystemData, rot, configuration);
			LinkedDataVector rotVector(rot.GetDataPointer(), rot.NumberOfRows()*rot.NumberOfColumns());
			value.CopyFrom(rotVector);
		}
		else { isSuccess = false; }
		break;
	}
	case OutputVariableType::Rotation:
	{
		if (EXUstd::IsOfType(GetType(), Marker::Orientation))
		{
			Matrix3D rot;
			GetRotationMatrix(cSystemData, rot, configuration);
			Vector3D rot3D = RigidBodyMath::RotationMatrix2RotXYZ(rot);
			value.CopyFrom(rot3D);
		}
		else { isSuccess = false; }
		break;
	}
	case OutputVariableType::HomogeneousTransformation:
	{
		if (EXUstd::IsOfType(GetType(), Marker::Position) && EXUstd::IsOfType(GetType(), Marker::Orientation))
		{
			OutputVariableHomogeneousTransformation([this, &cSystemData, configuration](OutputVariableType type, Vector& v)
				{ GetOutputVariable(cSystemData, type, configuration, v); }, value);
		}
		else { isSuccess = false; }
		break;
	}
	default: {isSuccess = false; }
	}

	return isSuccess;
}

//! the acceleration or angular acceleration of the marker: the output of its body at its local position or of its
//! node where they give it; otherwise J qDDot + (dv/dq) qDot from its Jacobian and GetVelocity_q, in the current
//! configuration (e.g. a kinematic tree); false if neither is available
bool CMarker::GetAcceleration(const CSystemData& cSystemData, OutputVariableType variableType, ConfigurationType configuration, Vector& value) const
{
	const bool translation = (variableType == OutputVariableType::Acceleration);
	if (!ProvidesAcceleration(cSystemData, variableType)) { return false; }

	Vector3D localPosition;
	if (EXUstd::IsOfType(GetType(), Marker::Body) && GetLocalPosition(localPosition))
	{
		const CObject* object = cSystemData.GetCObjects()[GetObjectNumber()];
		if (((Index64)object->GetOutputVariableTypes() & (Index64)variableType) != 0)
		{
			((const CObjectBody*)object)->GetOutputVariableBody(variableType, localPosition, configuration, value);
			return true;
		}
	}
	else if (EXUstd::IsOfType(GetType(), Marker::Node) && !EXUstd::IsOfType(GetType(), Marker::Object))
	{
		const CNode* node = cSystemData.GetCNodes()[GetNodeNumber()];
		if (((Index64)node->GetOutputVariableTypes() & (Index64)variableType) != 0)
		{
			node->GetOutputVariable(variableType, configuration, value);
			return true;
		}
	}
	if (configuration != ConfigurationType::Current) { return false; }

	Matrix velocity_q, angularVelocity_q;
	if (!GetVelocity_q(cSystemData, velocity_q, angularVelocity_q)) { return false; }

	Index markerNumber = EXUstd::InvalidIndex;
	for (Index i = 0; i < cSystemData.GetCMarkers().NumberOfItems(); i++)
	{
		if (cSystemData.GetCMarkers()[i] == this) { markerNumber = i; break; }
	}
	if (markerNumber == EXUstd::InvalidIndex) { return false; }
	ArrayIndex ltg;
	cSystemData.ComputeMarkerODE2LTGarray(markerNumber, ltg);

	const CSystemState& state = cSystemData.GetCData().currentState;
	const Index n = ltg.NumberOfItems();
	Vector3D result(0.);
	if (n != 0)
	{
		if (state.ODE2Coords_t.NumberOfItems() != cSystemData.GetNumberOfCoordinatesODE2() ||
			state.ODE2Coords_tt.NumberOfItems() != cSystemData.GetNumberOfCoordinatesODE2()) { return false; }
		MarkerData markerData;
		ComputeMarkerData(cSystemData, true, markerData);
		const Matrix& jacobian = translation ? markerData.positionJacobian : markerData.rotationJacobian;
		const Matrix& jacobian_q = translation ? velocity_q : angularVelocity_q;
		if (jacobian.NumberOfColumns() != n || jacobian_q.NumberOfColumns() != n) { return false; }
		for (Index j = 0; j < n; j++)
		{
			const Real qDot = state.ODE2Coords_t[ltg[j]];
			const Real qDDot = state.ODE2Coords_tt[ltg[j]];
			for (Index i = 0; i < 3; i++) { result[i] += jacobian(i, j)*qDDot + jacobian_q(i, j)*qDot; }
		}
	}
	value.CopyFrom(result);
	return true;
}

//! the output variable types with the accelerations, where the marker provides them for its body or node
OutputVariableType CMarker::GetOutputVariableTypes(const CSystemData& cSystemData) const
{
	Index64 ovt = (Index64)GetOutputVariableTypes();
	for (OutputVariableType type : { OutputVariableType::Acceleration, OutputVariableType::AngularAcceleration })
	{
		if (ProvidesAcceleration(cSystemData, type)) { ovt |= (Index64)type; }
	}
	return (OutputVariableType)ovt;
}

//! true if GetAcceleration gives the acceleration or angular acceleration: the body at the local position or the node
//! gives it, or the marker computes it from GetVelocity_q (ground, rigid body nodes, kinematic trees)
bool CMarker::ProvidesAcceleration(const CSystemData& cSystemData, OutputVariableType variableType) const
{
	const bool translation = (variableType == OutputVariableType::Acceleration);
	if (!EXUstd::IsOfType(GetType(), translation ? Marker::Position : Marker::Orientation)) { return false; }
	Vector3D localPosition;
	if (EXUstd::IsOfType(GetType(), Marker::Body) && GetLocalPosition(localPosition))
	{
		const CObject* object = cSystemData.GetCObjects()[GetObjectNumber()];
		return ((Index64)object->GetOutputVariableTypes() & (Index64)variableType) != 0 ||
			((Index)object->GetType() & (Index)CObjectType::Ground) != 0;
	}
	if (EXUstd::IsOfType(GetType(), Marker::Node) && !EXUstd::IsOfType(GetType(), Marker::Object))
	{
		const CNode* node = cSystemData.GetCNodes()[GetNodeNumber()];
		return ((Index64)node->GetOutputVariableTypes() & (Index64)variableType) != 0 ||
			((Index)node->GetType() & (Index)Node::RigidBody) != 0;
	}
	return EXUstd::IsOfType(GetType(), Marker::KinematicTree);
}

OutputVariableType CMarker::GetOutputVariableTypes() const
{
	Index64 ovt = 0;
	//the relative coordinate markers are coordinate markers only (#2731), handled below
	if (EXUstd::IsOfType(GetType(), Marker::Position))
	{
		ovt += (Index64)OutputVariableType::Displacement + (Index64)OutputVariableType::Position + (Index64)OutputVariableType::Velocity;
	}
	if (EXUstd::IsOfType(GetType(), Marker::Orientation))
	{
		ovt += (Index64)OutputVariableType::AngularVelocity + (Index64)OutputVariableType::AngularVelocityLocal +
			(Index64)OutputVariableType::RotationMatrix + (Index64)OutputVariableType::Rotation;
		if (EXUstd::IsOfType(GetType(), Marker::Position)) { ovt += (Index64)OutputVariableType::HomogeneousTransformation; } //#2780
	}
	if (EXUstd::IsOfType(GetType(), Marker::Coordinate) || EXUstd::IsOfType(GetType(), Marker::Coordinates))
	{
		ovt += (Index64)OutputVariableType::Coordinates; //via MarkerData
		if (!EXUstd::IsOfType(GetType(), Marker::ODE1)) { ovt += (Index64)OutputVariableType::Coordinates_t; } //ODE1 coordinates have no velocity (#2768)
	}

	return (OutputVariableType)ovt;
}

