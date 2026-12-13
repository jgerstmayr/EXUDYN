/** ***********************************************************************************************
* @brief        The parts shared by the four relative coordinate markers: MarkerBodiesRelativeRotationCoordinate,
*               MarkerBodiesRelativeTranslationCoordinate, MarkerRelativeRotationCoordinate and
*               MarkerRelativeTranslationCoordinate
* @details      Details:
*               - the Jacobian of the coordinate: the position or rotation Jacobian of a side projected on the global
*                 axis, with the sign of the side
*               - the relative angle of frame A1 to frame A0 about the axis, and its continuation in the data node
*               - the drawing: the two points and the axis at the first
*
* @author       Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use       Implemented by Anthropic Claude Code
* @date         2026-12-05
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
*
************************************************************************************************ */
#ifndef RELATIVECOORDINATEMARKERS__H
#define RELATIVECOORDINATEMARKERS__H

#include "Main/CSystemData.h"
#include "Graphics/VisualizationItemHelpers.h"

namespace RelativeCoordinateMarkers {

	//! set the columns columnOffset ... columnOffset+numberOfColumns-1 of the 1-row jacobian to sign * axis^T J
	inline void SetProjectedJacobian(const ResizableMatrix& J, Index numberOfColumns, const Vector3D& axis, Real sign,
		Index columnOffset, ResizableMatrix& jacobian)
	{
		for (Index col = 0; col < numberOfColumns; col++)
		{
			Real value = 0.;
			for (Index row = 0; row < EXUstd::dim3D; row++) { value += J(row, col) * axis[row]; }
			jacobian(0, columnOffset + col) = sign * value;
		}
	}

	//! the angle of frame A1 relative to frame A0 about axis0 (local to A0), minus the offset, in -pi..+pi
	inline Real RelativeAngle(const Matrix3D& A0, const Matrix3D& A1, const Vector3D& axis0, Real offset)
	{
		Matrix3D Abasis = EXUmath::ComputeOrthogonalBasisX(axis0); //the rotation axis is the first column
		Matrix3D AbasisRel = Transposed(Abasis) * (Transposed(A0) * A1) * Abasis;
		return EM::Atan2(AbasisRel(2, 1), AbasisRel(1, 1)) - offset;
	}

	//! the angle continued from the value of the data node at the start of the step; unchanged without a node
	inline Real ContinuedAngle(const CSystemData& cSystemData, Index nodeNumber, Real angle)
	{
		if (nodeNumber == EXUstd::InvalidIndex) { return angle; }
		Real anglePrev = ((const CNodeData&)(cSystemData.GetCNode(nodeNumber))).GetCoordinateVector(ConfigurationType::StartOfStep)[0];
		return EXUmath::ContinuousAngle(angle, anglePrev);
	}

	//! the continued angle of the converged step, stored in the current state of the data node
	inline void PostNewtonStepAngle(CSystemData& cSystemData, Index nodeNumber, Real angle)
	{
		if (nodeNumber == EXUstd::InvalidIndex) { return; }
		Real& angleCurrent = ((CNodeData&)(cSystemData.GetCNode(nodeNumber))).GetCoordinateVector(ConfigurationType::Current)[0];
		angleCurrent = ContinuedAngle(cSystemData, nodeNumber, angle);
	}

	//! draw the points of the two sides and the axis at the first; the number at both points or at the first only
	inline void DrawMarker(const VisualizationSettings& visualizationSettings, VisualizationSystem* vSystem, Index itemNumber,
		const Vector3D& pos0, const Vector3D& pos1, const Vector3D& globalAxis0, bool numberAtBothPoints)
	{
		Index itemID = Index2ItemID(itemNumber, ItemType::Marker, vSystem->GetSystemID());
		Float4 currentColor = visualizationSettings.markers.defaultColor;

		float radius = 0.5f * visualizationSettings.markers.defaultSize;
		if (visualizationSettings.markers.defaultSize == -1.f) { radius = 0.5f * visualizationSettings.openGL.advanced.initialMaxSceneSize * 0.002f; }

		bool withFaces = !visualizationSettings.markers.drawSimplified && drawNodesMarkersLoadsWithFaces;
		EXUvis::DrawMarker(pos0, radius, currentColor, vSystem->graphicsData, itemID, withFaces);
		EXUvis::DrawMarker(pos1, radius, currentColor, vSystem->graphicsData, itemID, withFaces);
		Vector3D v = (radius * 10.) * globalAxis0; //the axis, scaled with the marker size
		vSystem->graphicsData.AddLine(pos0 - v, pos0 + v, currentColor, currentColor, itemID);

		if (visualizationSettings.markers.showNumbers)
		{
			EXUvis::DrawItemNumber(pos0, vSystem, itemID, "M", currentColor);
			if (numberAtBothPoints) { EXUvis::DrawItemNumber(pos1, vSystem, itemID, "M", currentColor); }
		}
	}

} //namespace RelativeCoordinateMarkers

#endif
