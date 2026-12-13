/** ***********************************************************************************************
* @brief        Implementation of VisualizationObjectSuperElement::UpdateGraphics, moved here
*               from src/Objects/VisuNodePoint.cpp (#2555). The
*               object is a base class and had no .cpp of its own until now.
*
* @author       Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use       Implemented by Anthropic Claude Code
* @date         2026-09-20 (created)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN
                
************************************************************************************************ */

#include "Main/CSystemData.h"

//for the UpdateGraphics of this item, moved here from VisuNodePoint.cpp
//(#2555):
#include "Graphics/VisualizationItemHelpers.h" //#2555

//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//VISUALIZATION
//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

void CObjectSuperElement::InitializeMarkerCoordinates(const ArrayIndex& meshNodeNumbers, SuperElementMarkerInterface& markerInterface) const
{
	markerInterface.coordinatesMeshNodes = meshNodeNumbers;
	markerInterface.globalODE2Coordinates.SetNumberOfItems(0);
	markerInterface.meshNodeColumns.SetNumberOfItems(0);

	Index frameNode = 0;
	bool hasFrame = HasReferenceFrame(frameNode);
	const Index nNodes = GetNumberOfMeshNodes() + (hasFrame ? 1 : 0); //the nodes with ODE2 coordinates come first
	if (nNodes > GetNumberOfNodes()) { return; } //mesh nodes that are not nodes, as modes
	for (Index i = nNodes; i < GetNumberOfNodes(); i++) //further nodes only without ODE2 coordinates, as data nodes (#3550)
	{
		if (GetCNode(i)->GetNumberOfODE2Coordinates() != 0) { return; }
	}
	for (Index meshNode : meshNodeNumbers)
	{
		if (meshNode < 0 || meshNode >= GetNumberOfMeshNodes()) { return; }
	}
	thread_local std::vector<bool> used; //a mesh node given twice: all coordinates, as the columns would add up
	used.assign(GetNumberOfMeshNodes(), false);
	for (Index meshNode : meshNodeNumbers)
	{
		if (used[meshNode]) { return; }
		used[meshNode] = true;
	}

	ArrayIndex& coordinates = markerInterface.globalODE2Coordinates;
	auto AddNode = [&](Index node)
	{
		const CNode* cNode = GetCNode(node);
		for (Index k = 0; k < cNode->GetNumberOfODE2Coordinates(); k++) { coordinates.Append(cNode->GetGlobalODE2CoordinateIndex() + k); }
	};
	if (hasFrame) { AddNode(frameNode); }
	for (Index meshNode : meshNodeNumbers)
	{
		markerInterface.meshNodeColumns.Append(coordinates.NumberOfItems());
		AddNode(hasFrame && meshNode >= frameNode ? meshNode + 1 : meshNode); //the mesh nodes are the other nodes, in their order
	}
	if (coordinates.NumberOfItems() == GetODE2Size()) //all coordinates: the layout of the object
	{
		coordinates.SetNumberOfItems(0);
		markerInterface.meshNodeColumns.SetNumberOfItems(0);
	}
}

Vector3D CObjectSuperElement::GetMeshNodePositionVisualization(Index meshNodeNumber, Real deformationScaleFactor) const
{
	if (deformationScaleFactor == 1.) { return GetMeshNodePosition(meshNodeNumber, ConfigurationType::Visualization); }

	Vector3D position = GetMeshNodeLocalPositionVisualization(meshNodeNumber, deformationScaleFactor);
	Index localRigidBodyNodeNumber; //local number in body!
	if (HasReferenceFrame(localRigidBodyNodeNumber))
	{
		const CNodeRigidBody* frameNode = (const CNodeRigidBody*)GetCNode(localRigidBodyNodeNumber);
		position = frameNode->GetPosition(ConfigurationType::Visualization) + frameNode->GetRotationMatrix(ConfigurationType::Visualization) * position;
	}
	return position;
}

//! Update visualizationSystem -> graphicsData for item
void VisualizationObjectSuperElement::UpdateGraphics(const VisualizationSettings& visualizationSettings, VisualizationSystem* vSystem, Index itemNumber)
{
	Index itemID = Index2ItemID(itemNumber, ItemType::Object, vSystem->GetSystemID());
	Float4 currentColor = visualizationSettings.bodies.defaultColor;
	if (GetColor()[0] != -1.f) { currentColor = GetColor(); }

	CObjectSuperElement* cObject = (CObjectSuperElement*)vSystem->systemData->GetCObjects()[itemNumber];

	Real scaleFactor = visualizationSettings.bodies.deformationScaleFactor;

	if (GetShowNodes() && visualizationSettings.nodes.show) //show nodes with correct reference frame
	{
		//node size only defined globally
		float radius = 0.5f*visualizationSettings.nodes.defaultSize;
		if (visualizationSettings.nodes.defaultSize == -1.f) { radius = 0.5f*visualizationSettings.openGL.advanced.initialMaxSceneSize * 0.002f; } //{ radius = 0.5f*vSystem->renderState.maxSceneSize * 0.002f; }

		Vector3D nodePos;

		for (Index i = 0; i < cObject->GetNumberOfMeshNodes(); i++)
		{
			nodePos = cObject->GetMeshNodePositionVisualization(i, scaleFactor);

			Index tiling = visualizationSettings.nodes.drawSimplified ? 0 : visualizationSettings.nodes.tiling;
			EXUvis::DrawNode(nodePos, radius, currentColor, vSystem->graphicsData, itemID, drawNodesMarkersLoadsWithFaces, tiling); //itemID of SuperElement object!!!

			if (visualizationSettings.nodes.showNumbers) 
			{ 
				EXUvis::DrawItemNumber(nodePos, vSystem, Index2ItemID(i, ItemType::_None, vSystem->GetSystemID()), "NF", EXUvis::grey1); //use ItemType::_None, because should not be identified as node ...
			}
		}
	}

	if (GetTriangleMesh().NumberOfRows() != 0)
	{
		//the faces of the mesh, one per row of 3, 4, 6 or 8 node numbers, a row ending at its first -1 (#2709, #4014):
		//points and contour colors at the deformed mesh nodes
		const Index nColumns = EXUstd::Minimum(GetTriangleMesh().NumberOfColumns(), (Index)8); //more are refused by the consistency check
		Vector& contourValue = vSystem->tempVector; //memory allocation only in case of contour plot, but only once for whole mesh
		std::array<Vector3D, 8> nodes;
		std::array<Float4, 8> colors;
		const Matrix& faceColors = GetFaceColors(); //one RGBA row per face, or empty (checked before)
		const bool hasFaceColors = faceColors.NumberOfRows() == GetTriangleMesh().NumberOfRows();

		for (Index i = 0; i < GetTriangleMesh().NumberOfRows(); i++)
		{
			Index nFaceNodes = 0;
			Float4 faceColor = currentColor;
			if (hasFaceColors)
			{
				for (Index k = 0; k < 4; k++) { faceColor[k] = (float)faceColors(i, k); }
			}
			for (Index j = 0; j < nColumns && GetTriangleMesh()(i, j) >= 0; j++)
			{
				colors[j] = faceColor; //set back to default if some values are invalid
				Index meshNodeIndex = (Index)GetTriangleMesh()(i, j);
				nodes[j] = cObject->GetMeshNodePositionVisualization(meshNodeIndex, scaleFactor);

				//add contour plot values to color; may NOT be called if contour.outputVariable == None (GetOutputVariable(...) fails!)
				if (EXUstd::IsOfTypeAndNotNone(cObject->GetOutputVariableTypesSuperElement(meshNodeIndex), visualizationSettings.contour.outputVariable))
				{
					cObject->GetOutputVariableSuperElement(visualizationSettings.contour.outputVariable, meshNodeIndex, ConfigurationType::Visualization, contourValue); //memory allocation!
					EXUvis::ComputeContourColor< Vector>(contourValue, visualizationSettings.contour.outputVariable,
						visualizationSettings.contour.outputVariableComponent, colors[j]);
				}
				nFaceNodes++;
			}
			EXUvis::AddMeshFace(nFaceNodes, nodes.data(), colors.data(), vSystem->graphicsData, itemID);
		}
	}


	//draw body number at reference frame node position
	if (visualizationSettings.bodies.showNumbers)
	{
		Vector3D refPos3D = cObject->GetPosition(Vector3D({ 0,0,0 }), ConfigurationType::Visualization);
		EXUvis::DrawItemNumber(refPos3D, vSystem, itemID, "RF", currentColor);
	}

}
