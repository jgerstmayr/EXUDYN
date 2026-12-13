/** ***********************************************************************************************
* @brief		exudyn.cFEM.MeshNodalOutputs: the strains or stresses at the nodes of a mesh of one solid
*				element type for many displacement fields, e.g. the postprocessing modes of a reduced body, with the
*				element formulas of ObjectSolidFEM and ObjectSolidElement (Solids/SolidKernel.h), linear kinematics,
*				averaged over the elements of a node; exudyn.cFEM.MeshJacobians: the Jacobians of the
*				elements at their corners and centroid, for FEMmodel.CheckMesh
* @details		Details:
*				- stateless: positions, elements and fields in, the nodal values out; no MainSystem
*				- parallel over the fields on threads of its own
*				- bound in definitions/pybindCFEM.py; FEMmodel.ComputePostProcessingModes calls it
*
* @author		Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use		Implemented by Anthropic Claude Code
* @date			2026-12-07
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
*
************************************************************************************************ */
#ifndef PYSOLIDMESHOUTPUTS__H
#define PYSOLIDMESHOUTPUTS__H

#include "Pymodules/PyCUtilities.h"
#include "System/MainMaterial.h"
#include "Solids/SolidKernel.h"
#include <thread>
#include <atomic>
#include <mutex>
#include <exception>
#include <memory>

namespace PyCUtilities {

	//! the computational material of a material item or its dict, in cMaterial (owned by the caller); None: SolidBasic
	//! with zero parameters, for the strains
	inline void MaterialFromPython(const py::handle& item, CMaterial& cMaterial, MainMaterial& mainMaterial, const char* where)
	{
		if (item.is_none())
		{
			mainMaterial.SetCMaterial(&cMaterial, "SolidBasic");
			return;
		}
		py::dict d;
		if (py::isinstance<py::dict>(item)) { d = py::reinterpret_borrow<py::dict>(item); }
		else
		{
			try { d = py::dict(py::reinterpret_borrow<py::object>(item)); }
			catch (const std::exception&)
			{
				PyError(STDstring(where) + ": a material must be a material item, e.g. MaterialSolidBasic, or its dict, not '"
					+ STDstring(py::str(item.get_type().attr("__name__"))) + "'", PyErrorType::typeError);
			}
		}
		if (!d.contains("materialType")) { PyError(STDstring(where) + ": the material has no materialType", PyErrorType::valueError); }
		const STDstring type = py::cast<STDstring>(d["materialType"]);
		MainMaterial::SolidLaw(type); //refuses an unknown type
		if (type == "SolidUser")
		{
			PyError(STDstring(where) + ": a SolidUser material needs the ObjectSolidFEM of its user function", PyErrorType::valueError);
		}
		mainMaterial.SetCMaterial(&cMaterial, type);
		mainMaterial.SetWithDictionary(d);
	}

	using ArrayIndex64 = py::array_t<int64_t, py::array::c_style | py::array::forcecast>;

	//! the materials of a material item or its dict, or of a list of them with elementMaterials, the index of the material
	//! of each of the nElements elements (None: all the first), into cMaterials (mainMaterials sets them) and
	//! materialOfElement
	inline void MaterialsFromPython(const py::object& material, const py::object& elementMaterials, Index nElements, const char* where,
		std::vector<std::unique_ptr<CMaterial>>& cMaterials, std::vector<std::unique_ptr<MainMaterial>>& mainMaterials,
		std::vector<Index>& materialOfElement)
	{
		materialOfElement.assign(nElements, 0);
		py::list materialItems;
		if (py::isinstance<py::list>(material) || py::isinstance<py::tuple>(material)) { materialItems = py::list(material); }
		else { materialItems.append(material); }
		for (const py::handle item : materialItems)
		{
			cMaterials.emplace_back(new CMaterial());
			mainMaterials.emplace_back(new MainMaterial());
			MaterialFromPython(item, *cMaterials.back(), *mainMaterials.back(), where);
		}
		if (cMaterials.size() == 0) { PyError(STDstring(where) + ": the list of materials is empty", PyErrorType::valueError); }
		if (!elementMaterials.is_none())
		{
			ArrayIndex64 M = ArrayIndex64::ensure(elementMaterials);
			if (!M || M.size() != nElements) { PyError(STDstring(where) + ": elementMaterials must have one material index per element", PyErrorType::valueError); }
			for (Index e = 0; e < nElements; e++)
			{
				if (M.data()[e] < 0 || M.data()[e] >= (int64_t)cMaterials.size())
				{
					PyError(STDstring(where) + ": elementMaterials of element " + EXUstd::ToString(e) + " is not an index of the materials", PyErrorType::indexError);
				}
				materialOfElement[e] = (Index)M.data()[e];
			}
		}
		else if (cMaterials.size() != 1) { PyError(STDstring(where) + ": a list of materials needs elementMaterials", PyErrorType::valueError); }
	}

	//! function(task) for task = 0 ... numberOfTasks-1 on numberOfThreads threads of their own (0: all cores), the calling
	//! thread being one of them, the tasks taken one after the other as threads become free; an exception of a thread is
	//! passed on after all threads ended; the caller releases the GIL if no Python object is touched
	template<class TFunction>
	inline void ParallelTasks(Index numberOfThreads, Index numberOfTasks, const TFunction& function)
	{
		if (numberOfThreads <= 0) { numberOfThreads = (Index)std::thread::hardware_concurrency(); }
		numberOfThreads = EXUstd::Minimum(numberOfThreads, numberOfTasks);
		if (numberOfThreads <= 1)
		{
			for (Index task = 0; task < numberOfTasks; task++) { function(task); }
			return;
		}
		std::atomic<Index> next(0);
		std::exception_ptr exception = nullptr;
		std::mutex exceptionMutex;
		auto Worker = [&]()
		{
			try { for (Index task = next++; task < numberOfTasks; task = next++) { function(task); } }
			catch (...)
			{
				std::lock_guard<std::mutex> lock(exceptionMutex);
				if (!exception) { exception = std::current_exception(); }
				next = numberOfTasks; //the other threads stop after their current task
			}
		};
		std::vector<std::thread> threads;
		for (Index i = 1; i < numberOfThreads; i++) { threads.emplace_back(Worker); }
		Worker();
		for (auto& thread : threads) { thread.join(); }
		if (exception) { std::rethrow_exception(exception); }
	}

	//! the positions (n x 3) and the elements (rows of the node numbers of one element type, in the order of Abaqus) of a
	//! solid mesh from Python, checked: the shapes, a type of the number of columns, the node numbers within the positions
	inline void MeshArrays(const py::object& positions, const py::object& elements, const char* where, ArrayReal& X, ArrayIndex64& E)
	{
		X = ToArray(positions, where, "positions");
		if (X.ndim() != 2 || X.shape(1) != 3) { PyError(STDstring(where) + ": positions must have 3 columns; received shape " + ShapeString(X), PyErrorType::valueError); }
		const Index nMeshNodes = (Index)X.shape(0);
		E = ArrayIndex64::ensure(elements);
		if (!E || E.ndim() != 2 || Solids::TypeIndex((Index)E.shape(1)) < 0)
		{
			PyError(STDstring(where) + ": elements must be an array of the node numbers of one element type per row, 4 (Tet4), 5 (Pyramid5), "
				"6 (Wedge6), 8 (Hex8), 10 (Tet10), 15 (Wedge15) or 20 (Hex20)", PyErrorType::valueError);
		}
		const Index nNodes = (Index)E.shape(1);
		const Index nElements = (Index)E.shape(0);
		for (Index i = 0; i < nElements * nNodes; i++)
		{
			if (E.data()[i] < 0 || E.data()[i] >= nMeshNodes)
			{
				PyError(STDstring(where) + ": element " + EXUstd::ToString(i / nNodes) + " has the node " + EXUstd::ToString((Index)E.data()[i])
					+ ", which is not one of the " + EXUstd::ToString(nMeshNodes) + " positions", PyErrorType::indexError);
			}
		}
	}

	//! the Jacobian J = dX/d(xi, eta, zeta) of the reference positions of each element of a mesh of one element type
	//! at its corners - without the apex of PYRAMID5, where det J = 0 for every pyramid - and at its centroid in natural
	//! coordinates (Solids::LocalCentroid), the corners first: det J and the scaled Jacobian det J/(|J_0| |J_1| |J_2|) of
	//! the columns J_k, 0 for a zero column; returns (determinants, scaledJacobians), each nElements x nPoints
	inline py::tuple SolidMeshJacobians(const py::object& positions, const py::object& elements)
	{
		ArrayReal X;
		ArrayIndex64 E;
		MeshArrays(positions, elements, "MeshJacobians", X, E);
		const Index nNodes = (Index)E.shape(1);
		const Index nElements = (Index)E.shape(0);
		const Solids::SolidElementInfo& info = Solids::ElementInfo(nNodes);
		std::vector<Vector3D> points;
		for (Index k = 0; k < info.numberOfCorners; k++)
		{
			const Vector3D p = Solids::NodeLocalPosition(nNodes, k);
			if (!Solids::IsSingularPoint(nNodes, p)) { points.push_back(p); }
		}
		points.push_back(Solids::LocalCentroid(nNodes));
		const Index nPoints = (Index)points.size();
		std::vector<Real> dNpoints(nPoints * nNodes * 3); //the derivatives of the shape functions at the points
		Real N[Solids::typeMaxNodes], dN[Solids::typeMaxNodes][3];
		for (Index g = 0; g < nPoints; g++)
		{
			Solids::ShapeFunctions(nNodes, points[g], N, dN);
			for (Index i = 0; i < nNodes; i++)
			{
				for (Index b = 0; b < 3; b++) { dNpoints[(g * nNodes + i) * 3 + b] = dN[i][b]; }
			}
		}
		const std::vector<py::ssize_t> shape({ (py::ssize_t)nElements, (py::ssize_t)nPoints });
		py::array_t<Real> determinants(shape), scaled(shape);
		Real* det = determinants.mutable_data();
		Real* scaledDet = scaled.mutable_data();
		const Real* x = X.data();
		for (Index e = 0; e < nElements; e++)
		{
			for (Index g = 0; g < nPoints; g++)
			{
				Matrix3D J(3, 3, 0.); //J(a, b) = dX_a/dxi_b
				for (Index i = 0; i < nNodes; i++)
				{
					const Index node = (Index)E.data()[e * nNodes + i];
					for (Index a = 0; a < 3; a++)
					{
						for (Index b = 0; b < 3; b++) { J(a, b) += x[3 * node + a] * dNpoints[(g * nNodes + i) * 3 + b]; }
					}
				}
				const Real value = J.GetDeterminant();
				Real lengths = 1.;
				for (Index b = 0; b < 3; b++) { lengths *= std::sqrt(J(0, b) * J(0, b) + J(1, b) * J(1, b) + J(2, b) * J(2, b)); }
				det[e * nPoints + g] = value;
				scaledDet[e * nPoints + g] = (lengths == 0.) ? 0. : value / lengths;
			}
		}
		return py::make_tuple(determinants, scaled);
	}

	//! the strains or stresses (StrainLocal, StressLocal; Voigt xx, yy, zz, yz, xz, xy) at the n nodes of a mesh of
	//! elements of one type (rows of 4, 5, 6, 8, 10, 15 or 20 node numbers in the order of Abaqus) for the m
	//! displacement fields, columns of 3n rows; linear kinematics, the default rule of the type, at each node averaged
	//! over the elements of the node of the first of their materials in elementMaterials, as the stresses jump between
	//! materials; returns n x 6m, the six values of field j in the columns 6j ... 6j+5
	inline py::array_t<Real> SolidMeshNodalOutputs(const py::object& positions, const py::object& elements,
		const py::object& displacementFields, const py::object& material, OutputVariableType outputVariableType,
		const py::object& elementMaterials, Index numberOfThreads)
	{
		const char* where = "MeshNodalOutputs";
		using namespace SolidTetrahedron;
		if (outputVariableType != OutputVariableType::StrainLocal && outputVariableType != OutputVariableType::StressLocal)
		{
			PyError(STDstring(where) + ": outputVariableType must be StrainLocal or StressLocal", PyErrorType::valueError);
		}
		ArrayReal X;
		ArrayIndex64 E;
		MeshArrays(positions, elements, where, X, E);
		const Index nMeshNodes = (Index)X.shape(0);
		const Index nNodes = (Index)E.shape(1);
		const Index nElements = (Index)E.shape(0);
		ArrayReal U = ToArray(displacementFields, where, "displacementFields");
		if (U.ndim() == 1) { U = U.reshape({ U.shape(0), (py::ssize_t)1 }); }
		if (U.ndim() != 2 || U.shape(0) != 3 * nMeshNodes)
		{
			PyError(STDstring(where) + ": displacementFields must have 3 rows per node (" + EXUstd::ToString(3 * nMeshNodes) + "); received shape "
				+ ShapeString(U), PyErrorType::valueError);
		}
		const Index nFields = (Index)U.shape(1);

		//the materials: one, or a list with the index of the material of each element
		std::vector<std::unique_ptr<CMaterial>> cMaterials;
		std::vector<std::unique_ptr<MainMaterial>> mainMaterials;
		std::vector<Index> materialOfElement;
		MaterialsFromPython(material, elementMaterials, nElements, where, cMaterials, mainMaterials, materialOfElement);

		//the elements of each node, as element*maxNodes + local node
		std::vector<Index> count(nMeshNodes + 1, 0), nodeElements(nElements * nNodes);
		for (Index i = 0; i < nElements * nNodes; i++) { count[E.data()[i] + 1]++; }
		for (Index i = 0; i < nMeshNodes; i++) { count[i + 1] += count[i]; }
		std::vector<Index> fill(count.begin(), count.end() - 1);
		for (Index e = 0; e < nElements; e++)
		{
			for (Index k = 0; k < nNodes; k++) { nodeElements[fill[E.data()[e * nNodes + k]]++] = e * maxNodes + k; }
		}

		py::array_t<Real> result(std::vector<py::ssize_t>({ (py::ssize_t)nMeshNodes, (py::ssize_t)(6 * nFields) }));
		Real* out = result.mutable_data();
		const Real* x = X.data();
		const Real* u = U.data();
		const Index nPoints = NumberOfPoints(nNodes, 0);
		auto Field = [&](Index j) //the nodal values of field j
		{
			ElementVector Xe, ue;
			Xe.SetNumberOfItems(3 * nNodes);
			ue.SetNumberOfItems(3 * nNodes);
			for (Index node = 0; node < nMeshNodes; node++)
			{
				Vector6D sum(0.);
				Index nodeMaterial = (Index)cMaterials.size(), used = 0; //the elements of the first material of the node, as in ObjectSolidFEM (#4028)
				for (Index k = count[node]; k < count[node + 1]; k++) { nodeMaterial = EXUstd::Minimum(nodeMaterial, materialOfElement[nodeElements[k] / maxNodes]); }
				for (Index k = count[node]; k < count[node + 1]; k++)
				{
					const Index e = nodeElements[k] / maxNodes;
					if (materialOfElement[e] != nodeMaterial) { continue; }
					used++;
					for (Index i = 0; i < nNodes; i++)
					{
						const Index meshNode = (Index)E.data()[e * nNodes + i];
						for (Index a = 0; a < 3; a++)
						{
							Xe[3 * i + a] = x[3 * meshNode + a];
							ue[3 * i + a] = u[(3 * meshNode + a) * nFields + j];
						}
					}
					sum += StrainOrStressAt(outputVariableType, *cMaterials[materialOfElement[e]], nNodes, nPoints, true, Xe, ue,
						NodeLocalPosition(nNodes, nodeElements[k] % maxNodes), nullptr, nullptr, nullptr);
				}
				if (used) { sum *= 1. / (Real)used; }
				for (Index I = 0; I < 6; I++) { out[node * 6 * nFields + 6 * j + I] = sum[I]; }
			}
		};

		//the fields on threads of their own, taken one after the other as threads become free
		{
			py::gil_scoped_release release; //no Python object is touched by the threads
			ParallelTasks(numberOfThreads, nFields, Field);
		}
		return result;
	}

} //namespace PyCUtilities

#endif
