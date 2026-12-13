/** ***********************************************************************************************
* @brief        The single solid elements ObjectSolidTetrahedron and ObjectSolidElement: their reference data, the
*               element forces with the Jacobians, the mass matrix, the distributed loads, the interpolation, the
*               outputs and the drawing, on the kernel of Solids/SolidKernel.h; docs/dev/internals/solidTetrahedra.md
* @details      Details:
*               - templates on the object, which has GetParameters() (nodeNumbers, materialNumber,
*                 numberOfIntegrationPoints, lumpedMass, linearKinematics, meanDilatation, numericalJacobian,
*                 initialStress, activeElement), GetCNode(i), GetMaterial(), ElementData(), History(configuration),
*                 NodalTemperatures(), EnforceFullIntegration() and UserLawContext(...); what is particular to an object (the data node of
*                 the tetrahedron, its pressure faces) stays in its .cpp file
*
* @author       Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use       Implemented by Anthropic Claude Code
* @date         2026-12-08 (created)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
* @note         Bug reports, support and further information:
*               - email: johannes.gerstmayr@uibk.ac.at
*               - weblink: https://github.com/jgerstmayr/EXUDYN
*
************************************************************************************************ */
#ifndef SOLIDSINGLEELEMENT__H
#define SOLIDSINGLEELEMENT__H

#include <vector>
#include "Solids/SolidKernel.h"
#include "Solids/SolidObjects.h"
#include "System/CLoad.h" //DistributedLoadField (#3600)
#include "Graphics/VisualizationItemHelpers.h"

namespace SolidObjects
{
	typedef Solids::ElementVector ElementVector;
	typedef Solids::ElementMatrix ElementMatrix;

	typedef Solids::SingleElementData SingleElementData;

	//! the nodal positions (3 per node) in a configuration; reference: the reference positions
	template<class TObject>
	void NodalPositions(const TObject& object, ElementVector& x, ConfigurationType configuration)
	{
		const Index nNodes = object.GetParameters().nodeNumbers.NumberOfItems();
		x.SetNumberOfItems(3 * nNodes);
		for (Index i = 0; i < nNodes; i++)
		{
			const Vector3D p = ((const CNodeODE2*)object.GetCNode(i))->GetPosition(configuration);
			for (Index a = 0; a < 3; a++) { x[3 * i + a] = p[a]; }
		}
	}

	//! the displacements of the nodes, their coordinates; zero in the reference configuration
	template<class TObject>
	void NodalDisplacements(const TObject& object, ElementVector& u, ConfigurationType configuration)
	{
		const Index nNodes = object.GetParameters().nodeNumbers.NumberOfItems();
		u.SetNumberOfItems(3 * nNodes);
		u.SetAll(0.);
		if (configuration == ConfigurationType::Reference) { return; }
		for (Index i = 0; i < nNodes; i++)
		{
			const LinkedDataVector q = ((const CNodeODE2*)object.GetCNode(i))->GetCoordinateVector(configuration);
			for (Index a = 0; a < 3; a++) { u[3 * i + a] = q[a]; }
		}
	}

	//! the nodal velocities (3 per node) in a configuration
	template<class TObject>
	void NodalVelocities(const TObject& object, ElementVector& v, ConfigurationType configuration)
	{
		const Index nNodes = object.GetParameters().nodeNumbers.NumberOfItems();
		v.SetNumberOfItems(3 * nNodes);
		for (Index i = 0; i < nNodes; i++)
		{
			const Vector3D velocity = ((const CNodeODE2*)object.GetCNode(i))->GetVelocity(configuration);
			for (Index a = 0; a < 3; a++) { v[3 * i + a] = velocity[a]; }
		}
	}

	//! the initial stress of the integration points, 6 values (Voigt) per point (#3597); nullptr without it
	template<class TObject>
	const Real* InitialStress(const TObject& object)
	{
		const Vector& S0 = object.GetParameters().initialStress;
		return S0.NumberOfItems() ? S0.GetDataPointer() : nullptr;
	}

	//! the integration point data, the volume, the mass matrix and the mass integrals; again if the material changed (#3522)
	template<class TObject>
	void PreCompute(const TObject& object)
	{
		SingleElementData& data = object.ElementData();
		const CMaterial& material = object.GetMaterial();
		const auto& parameters = object.GetParameters();
		if (data.precomputed && data.precomputedMaterial == parameters.materialNumber && data.precomputedCounter == material.changeCounter) { return; }
		const Index nNodes = parameters.nodeNumbers.NumberOfItems();
		const Solids::SolidElementInfo& info = Solids::ElementInfo(nNodes);
		CHECKandTHROW(info.historyAllowed || MaterialNumberOfHistoryVariables(material) == 0, (STDstring("solid element ") + info.name
			+ ": a material with a history (plasticity, viscoelasticity, the history of MaterialSolidUser) is available for the tetrahedra only").c_str(), ExudynNotImplementedError);
		ElementVector X;
		NodalPositions(object, X, ConfigurationType::Reference);

		data.numberOfPoints = Solids::NumberOfPoints(nNodes, parameters.numberOfIntegrationPoints, object.EnforceFullIntegration());
		Solids::IntegrationRule(nNodes, data.numberOfPoints); //refuses a wrong number
		data.gradients.assign(data.numberOfPoints * nNodes * 3, 0.);
		data.weights.assign(data.numberOfPoints, 0.);
		data.nodalMass.assign(nNodes * nNodes, 0.);
		data.massIntegrals.assign(nNodes, 0.);
		Solids::ReferenceData(nNodes, X, data.numberOfPoints, material.density, parameters.lumpedMass, data.gradients.data(), data.weights.data(),
			data.nodalMass.data(), data.massIntegrals.data(), data.volume);
		data.precomputedMaterial = parameters.materialNumber;
		data.precomputedCounter = material.changeCounter;
		data.precomputed = true;
	}

	//! the elastic and the damping forces, and their derivatives by the positions and the velocities; with the history
	//! of the start of the step (#3545); with historyOut and postNewton the update of the history (#3691)
	template<class TObject>
	void ElementForces(const TObject& object, const ElementVector& u, const ElementVector& v, ElementVector& forces, bool computeJacobian,
		ElementMatrix& jacobianX, ElementMatrix& jacobianV, Real* historyOut = nullptr, MaterialSolid::UserPostNewtonResult* postNewton = nullptr)
	{
		PreCompute(object);
		const SingleElementData& data = object.ElementData();
		const auto& parameters = object.GetParameters();
		ElementVector X;
		NodalPositions(object, X, ConfigurationType::Reference);
		const MaterialSolid::UserLawContext userContext = object.UserLawContext(X.GetDataPointer(), object.History(ConfigurationType::Current));
		Solids::ElementForces(object.GetMaterial(), parameters.nodeNumbers.NumberOfItems(), data.numberOfPoints, data.gradients.data(), data.weights.data(),
			data.nodalMass.data(), parameters.linearKinematics, parameters.meanDilatation, u, v, object.NodalTemperatures(), forces, computeJacobian, jacobianX, jacobianV,
			object.History(ConfigurationType::StartOfStep), historyOut, StepSize(*object.GetCSystemData()), InitialStress(object), &userContext, postNewton);
	}

	//! the mass matrix, zero for an inactive element; with computeInverse its inverse, which needs lumpedMass
	template<class TObject>
	void MassMatrix(const TObject& object, EXUmath::MatrixContainer& massMatrixC, bool computeInverse, const char* itemName)
	{
		PreCompute(object);
		const SingleElementData& data = object.ElementData();
		const auto& parameters = object.GetParameters();
		const Index nNodes = parameters.nodeNumbers.NumberOfItems();
		const Index n = 3 * nNodes;
		massMatrixC.SetUseDenseMatrix(true);
		ResizableMatrix& m = massMatrixC.GetInternalDenseMatrix();
		m.SetNumberOfRowsAndColumns(n, n);
		for (Index r = 0; r < n; r++)
		{
			for (Index c = 0; c < n; c++) { m(r, c) = (r % 3 == c % 3 && parameters.activeElement) ? data.nodalMass[(r / 3) * nNodes + c / 3] : 0.; }
		}
		if (computeInverse)
		{
			CHECKandTHROW(parameters.activeElement, (STDstring(itemName) + ": computeMassMatrixInversePerBody is not possible for an inactive element").c_str(), ExudynValueError);
			CHECKandTHROW(parameters.lumpedMass, (STDstring(itemName) + ": computeMassMatrixInversePerBody needs lumpedMass=True").c_str(), ExudynValueError);
			for (Index r = 0; r < n; r++)
			{
				CHECKandTHROW(m(r, r) != 0., (STDstring(itemName) + ": computeMassMatrixInversePerBody needs a density different from 0").c_str(), ExudynValueError);
				m(r, r) = 1. / m(r, r);
			}
		}
	}

	//! the element forces of the current configuration, zero for an inactive element
	template<class TObject>
	void ODE2LHS(const TObject& object, ElementVector& forces)
	{
		ElementVector u, v;
		NodalDisplacements(object, u, ConfigurationType::Current);
		NodalVelocities(object, v, ConfigurationType::Current);
		ElementMatrix unused;
		if (object.GetParameters().activeElement) { ElementForces(object, u, v, forces, false, unused, unused); }
		else { forces.SetNumberOfItems(u.NumberOfItems()); forces.SetAll(0.); }
	}

	//! the derivatives of the element forces by the positions and the velocities, zero for an inactive element; with
	//! numericalJacobian by central differences of the element forces
	template<class TObject>
	void JacobiansODE2(const TObject& object, ElementMatrix& jacobianX, ElementMatrix& jacobianV)
	{
		const auto& parameters = object.GetParameters();
		const Index n = 3 * parameters.nodeNumbers.NumberOfItems();
		ElementVector u, v, forces;
		NodalDisplacements(object, u, ConfigurationType::Current);
		NodalVelocities(object, v, ConfigurationType::Current);
		if (!parameters.activeElement)
		{
			jacobianX.SetNumberOfRowsAndColumns(n, n);
			jacobianX.SetAll(0.);
			jacobianV.SetNumberOfRowsAndColumns(n, n);
			jacobianV.SetAll(0.);
		}
		else if (parameters.numericalJacobian) //central differences of the element forces
		{
			PreCompute(object);
			const SingleElementData& data = object.ElementData();
			ElementVector X;
			NodalPositions(object, X, ConfigurationType::Reference);
			const MaterialSolid::UserLawContext userContext = object.UserLawContext(X.GetDataPointer(), object.History(ConfigurationType::Current));
			Solids::ElementJacobianNumerical(object.GetMaterial(), parameters.nodeNumbers.NumberOfItems(), data.numberOfPoints, data.gradients.data(), data.weights.data(),
				data.nodalMass.data(), parameters.linearKinematics, parameters.meanDilatation, X, u, v, object.NodalTemperatures(), jacobianX, jacobianV,
				object.History(ConfigurationType::StartOfStep), StepSize(*object.GetCSystemData()), InitialStress(object), &userContext);
		}
		else
		{
			ElementForces(object, u, v, forces, true, jacobianX, jacobianV);
		}
	}

	//! factorODE2 times jacobianX plus factorODE2_t times jacobianV as the dense Jacobian of the object
	inline void SetJacobianODE2(EXUmath::MatrixContainer& jacobianODE2, Index n, Real factorODE2, Real factorODE2_t,
		const ElementMatrix& jacobianX, const ElementMatrix& jacobianV)
	{
		jacobianODE2.SetUseDenseMatrix(true);
		ResizableMatrix& jac = jacobianODE2.GetInternalDenseMatrix();
		jac.SetNumberOfRowsAndColumns(n, n);
		for (Index r = 0; r < n; r++)
		{
			for (Index c = 0; c < n; c++) { jac(r, c) = factorODE2 * jacobianX(r, c) + factorODE2_t * jacobianV(r, c); }
		}
	}

	//! the field of a LoadDistributed, integrated at the points of the mass rule (#3600); zero for an inactive element
	template<class TObject>
	void DistributedLoad(const TObject& object, const DistributedLoadField& field, Vector& generalizedLoad)
	{
		if (!object.GetParameters().activeElement) { return; }
		ElementVector X, u, v;
		NodalPositions(object, X, ConfigurationType::Reference);
		NodalDisplacements(object, u, ConfigurationType::Current);
		NodalVelocities(object, v, ConfigurationType::Current);
		auto Field = [&field](const Vector3D& x, const Vector3D& x0, const Vector3D& vp, Real density, Vector3D& b, Matrix3D* b_x, Matrix3D* b_v)
			{ field.Evaluate(x, x0, vp, density, b, b_x, b_v); };
		Solids::AddDistributedLoad(object.GetParameters().nodeNumbers.NumberOfItems(), X, u, v, object.GetMaterial().density, Field, generalizedLoad.GetDataPointer(), nullptr, nullptr);
	}

	//! the derivatives of the distributed load by the coordinates and the velocities, as triplets (#3600)
	template<class TObject>
	void DistributedLoadJacobian(const TObject& object, const DistributedLoadField& field, Real factorODE2, Real factorODE2_t,
		const ArrayIndex& ltg, SparseTripletVector& triplets)
	{
		if (!object.GetParameters().activeElement) { return; }
		const Index n = 3 * object.GetParameters().nodeNumbers.NumberOfItems();
		ElementVector X, u, v;
		NodalPositions(object, X, ConfigurationType::Reference);
		NodalDisplacements(object, u, ConfigurationType::Current);
		NodalVelocities(object, v, ConfigurationType::Current);
		ElementMatrix jacobianX, jacobianV;
		jacobianX.SetNumberOfRowsAndColumns(n, n);
		jacobianX.SetAll(0.);
		jacobianV.SetNumberOfRowsAndColumns(n, n);
		jacobianV.SetAll(0.);
		Real unused[Solids::maxCoordinates] = {};
		auto Field = [&field](const Vector3D& x, const Vector3D& x0, const Vector3D& vp, Real density, Vector3D& b, Matrix3D* b_x, Matrix3D* b_v)
			{ field.Evaluate(x, x0, vp, density, b, b_x, b_v); };
		Solids::AddDistributedLoad(object.GetParameters().nodeNumbers.NumberOfItems(), X, u, v, object.GetMaterial().density, Field, unused, &jacobianX, &jacobianV);
		for (Index r = 0; r < n; r++)
		{
			for (Index c = 0; c < n; c++)
			{
				const Real value = factorODE2 * jacobianX(r, c) + factorODE2_t * jacobianV(r, c);
				if (value != 0.) { triplets.AppendPure(SparseTriplet(ltg[r], ltg[c], value)); }
			}
		}
	}

	//! the shape functions at a local position, the natural coordinates
	template<class TObject, class TVector>
	void ShapeFunctions(const TObject& object, const Vector3D& localPosition, TVector& shapeFunctions)
	{
		const Index nNodes = object.GetParameters().nodeNumbers.NumberOfItems();
		Real N[Solids::maxNodes], dN[Solids::maxNodes][3];
		Solids::ShapeFunctions(nNodes, localPosition, N, dN);
		shapeFunctions.SetNumberOfItems(nNodes);
		for (Index i = 0; i < nNodes; i++) { shapeFunctions[i] = N[i]; }
	}

	//! the position Jacobian at a local position, 3 x n
	template<class TObject>
	void PositionJacobian(const TObject& object, const Vector3D& localPosition, Matrix& value)
	{
		ConstSizeVector<Solids::maxNodes> N;
		ShapeFunctions(object, localPosition, N);
		value.SetNumberOfRowsAndColumns(3, object.GetODE2Size());
		value.SetAll(0.);
		for (Index i = 0; i < N.NumberOfItems(); i++) { for (Index a = 0; a < 3; a++) { value(a, 3 * i + a) = N[i]; } }
	}

	//! the mass-weighted position Jacobian int(rho J_pos dV), 3 x n (#2744)
	template<class TObject>
	void MassWeightedPositionJacobian(const TObject& object, Matrix& value)
	{
		PreCompute(object);
		const std::vector<Real>& massIntegrals = object.ElementData().massIntegrals;
		value.SetNumberOfRowsAndColumns(3, object.GetODE2Size());
		value.SetAll(0.);
		for (size_t i = 0; i < massIntegrals.size(); i++) { for (Index a = 0; a < 3; a++) { value(a, 3 * (Index)i + a) = massIntegrals[i]; } }
	}

	//! the interpolated position (kind 0), velocity (1) or acceleration (2) of the nodes at a local position
	template<class TObject>
	Vector3D Interpolate(const TObject& object, const Vector3D& localPosition, ConfigurationType configuration, Index kind)
	{
		ConstSizeVector<Solids::maxNodes> N;
		ShapeFunctions(object, localPosition, N);
		Vector3D value(0.);
		for (Index i = 0; i < N.NumberOfItems(); i++)
		{
			const CNodeODE2* node = (const CNodeODE2*)object.GetCNode(i);
			value += N[i] * (kind == 0 ? node->GetPosition(configuration) : (kind == 1 ? node->GetVelocity(configuration) : node->GetAcceleration(configuration)));
		}
		return value;
	}

	//! the strain energy of the configuration, integrated with the rule of the forces
	template<class TObject>
	Real StrainEnergy(const TObject& object, ConfigurationType configuration)
	{
		PreCompute(object);
		const SingleElementData& data = object.ElementData();
		const auto& parameters = object.GetParameters();
		ElementVector u;
		NodalDisplacements(object, u, configuration);
		return Solids::StrainEnergy(object.GetMaterial(), parameters.nodeNumbers.NumberOfItems(), data.numberOfPoints, data.gradients.data(), data.weights.data(),
			parameters.linearKinematics, parameters.meanDilatation, u, object.NodalTemperatures(), object.History(configuration), InitialStress(object));
	}

	//! the output variable at the integration points, one row per point (#3597); false for a variable that is not one of
	//! the object, as StrainPlasticLocal of an object without history
	template<class TObject>
	bool OutputVariableIntegrationPoints(const TObject& object, OutputVariableType variableType, ConfigurationType configuration, Matrix& value)
	{
		if (!Solids::IsIntegrationPointVariable(variableType) || !EXUstd::IsOfType(object.GetOutputVariableTypes(), variableType)) { return false; }
		PreCompute(object);
		const SingleElementData& data = object.ElementData();
		ElementVector X, u;
		NodalPositions(object, X, ConfigurationType::Reference);
		NodalDisplacements(object, u, configuration);
		const bool vector3D = variableType == OutputVariableType::Position || variableType == OutputVariableType::Displacement;
		value.SetNumberOfRowsAndColumns(data.numberOfPoints, vector3D ? 3 : 6);
		const MaterialSolid::UserLawContext userContext = object.UserLawContext(X.GetDataPointer(), object.History(configuration));
		Solids::IntegrationPointValues(variableType, object.GetMaterial(), object.GetParameters().nodeNumbers.NumberOfItems(), data.numberOfPoints,
			object.GetParameters().linearKinematics, X, u, object.NodalTemperatures(), object.History(configuration), InitialStress(object), 0, value, &userContext);
		return true;
	}

	//! the output variables at a local position; false for a type that is not one of the single element
	template<class TObject>
	bool OutputVariableBody(const TObject& object, OutputVariableType variableType, const Vector3D& localPosition,
		ConfigurationType configuration, Vector& value, const char* itemName)
	{
		const auto& parameters = object.GetParameters();
		switch (variableType)
		{
		case OutputVariableType::Position: value.CopyFrom(Interpolate(object, localPosition, configuration, 0)); break;
		case OutputVariableType::Displacement: value.CopyFrom(Interpolate(object, localPosition, configuration, 0) - Interpolate(object, localPosition, ConfigurationType::Reference, 0)); break;
		case OutputVariableType::Velocity: value.CopyFrom(Interpolate(object, localPosition, configuration, 1)); break;
		case OutputVariableType::Acceleration: value.CopyFrom(Interpolate(object, localPosition, configuration, 2)); break;
		case OutputVariableType::StrainLocal:
		case OutputVariableType::StrainPlasticLocal:
		case OutputVariableType::StressLocal:
		case OutputVariableType::Strain:
		case OutputVariableType::Stress:
		{
			ElementVector X, u;
			NodalPositions(object, X, ConfigurationType::Reference);
			NodalDisplacements(object, u, configuration);
			PreCompute(object); //numberOfPoints
			const CMaterial& material = object.GetMaterial();
			const Real* history = object.History(configuration);
			const bool pointHistory = history && (MaterialIsGroupActive(material, MaterialGroup::Plasticity) || material.solidLaw == MaterialSolidLaw::User);
			const MaterialSolid::UserLawContext userContext = object.UserLawContext(X.GetDataPointer(), history);
			value.CopyFrom(Solids::StrainOrStressAt(variableType, material, parameters.nodeNumbers.NumberOfItems(), object.ElementData().numberOfPoints,
				parameters.linearKinematics, X, u, localPosition, object.NodalTemperatures(), pointHistory ? history : nullptr,
				InitialStress(object), &userContext)); //the fields of the points at the local position (#3550, #3596, #3597, #3598)
			break;
		}
		case OutputVariableType::Temperature: //the interpolated temperature, or the reference temperature (#3586)
		{
			Real temperature = object.GetMaterial().referenceTemperature;
			if (const Real* T = object.NodalTemperatures())
			{
				const Index nNodes = parameters.nodeNumbers.NumberOfItems();
				Real N[Solids::maxNodes], dN[Solids::maxNodes][3];
				Solids::ShapeFunctions(nNodes, localPosition, N, dN);
				temperature = 0.;
				for (Index i = 0; i < nNodes; i++) { temperature += N[i] * T[i]; }
			}
			value.SetVector({ temperature });
			break;
		}
		case OutputVariableType::KineticEnergy:
			CheckEnergyLocalPosition(localPosition, itemName);
			value.SetVector({ object.ComputeKineticEnergyFromMassMatrix(configuration, itemName) });
			break;
		case OutputVariableType::PotentialEnergy:
			CheckEnergyLocalPosition(localPosition, itemName);
			value.SetVector({ StrainEnergy(object, configuration) });
			break;
		default:
			return false;
		}
		return true;
	}

	//! draws the faces of the element of the table of its type as faces of a mesh (EXUvis::AddMeshFace), curved through
	//! their mid nodes, outward for the positive orientation, with the contour colors of the output of the element at the
	//! nodes (#3585, #4014); the nodes at their reference position plus the displacement scaled by
	//! bodies.deformationScaleFactor, as the superelements draw their mesh nodes (#4037); the contour values unscaled
	template<class TObject>
	void DrawSolidElement(const TObject& cObject, const Float4& color, const VisualizationSettings& visualizationSettings, VisualizationSystem* vSystem, Index itemNumber)
	{
		const Index itemID = Index2ItemID(itemNumber, ItemType::Object, vSystem->GetSystemID());
		Float4 currentColor = (color[0] == -1.f) ? visualizationSettings.bodies.defaultColor : color;
		const Index nNodes = cObject.GetParameters().nodeNumbers.NumberOfItems();
		const Solids::SolidElementInfo& info = Solids::ElementInfo(nNodes);
		const Index nCorners = info.numberOfCorners;
		const Real scale = visualizationSettings.bodies.deformationScaleFactor;
		Vector3D positions[Solids::typeMaxNodes];
		for (Index i = 0; i < nNodes; i++)
		{
			const CNodeODE2* node = (const CNodeODE2*)cObject.GetCNode(i);
			positions[i] = node->GetPosition(ConfigurationType::Visualization);
			if (scale != 1.)
			{
				const Vector3D reference = node->GetPosition(ConfigurationType::Reference);
				positions[i] = reference + scale * (positions[i] - reference);
			}
		}
		Float4 nodeColors[Solids::typeMaxNodes];
		for (Index i = 0; i < nNodes; i++) { nodeColors[i] = currentColor; }
		const OutputVariableType contourVariable = visualizationSettings.contour.outputVariable;
		if (EXUstd::IsOfTypeAndNotNone(cObject.GetOutputVariableTypes(), contourVariable) &&
			contourVariable != OutputVariableType::KineticEnergy && contourVariable != OutputVariableType::PotentialEnergy)
		{
			Vector& contourValue = vSystem->tempVector;
			for (Index i = 0; i < nNodes; i++)
			{
				cObject.GetOutputVariableBody(contourVariable, Solids::NodeLocalPosition(nNodes, i), ConfigurationType::Visualization, contourValue);
				EXUvis::ComputeContourColor<Vector>(contourValue, contourVariable, visualizationSettings.contour.outputVariableComponent, nodeColors[i]);
			}
		}
		for (Index f = 0; f < info.numberOfFaces; f++) //the faces as those of a mesh, curved with their mid nodes (#4014)
		{
			Index faceNodes[Solids::maxFaceNodes];
			const Index nFaceNodes = Solids::FaceNodes(nNodes, f, faceNodes); //outward
			Vector3D points[Solids::maxFaceNodes];
			Float4 colors[Solids::maxFaceNodes];
			for (Index k = 0; k < nFaceNodes; k++) { points[k] = positions[faceNodes[k]]; colors[k] = nodeColors[faceNodes[k]]; }
			EXUvis::AddMeshFace(nFaceNodes, points, colors, vSystem->graphicsData, itemID);
		}
		if (visualizationSettings.bodies.showNumbers)
		{
			Vector3D center(0.);
			for (Index i = 0; i < nCorners; i++) { center += positions[i]; }
			EXUvis::DrawItemNumber((1. / (Real)nCorners) * center, vSystem, itemID, "", currentColor);
		}
	}
}

#endif
