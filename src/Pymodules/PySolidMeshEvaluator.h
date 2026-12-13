/** ***********************************************************************************************
* @brief		class PySolidMeshEvaluator: exudyn.cFEM.MeshEvaluator, the element formulas of ObjectSolidFEM and
*				ObjectSolidElement (Solids/SolidKernel.h) on a mesh of one solid element type without a system: the
*				internal forces, the tangent stiffness and its directional derivative, the geometric stiffness of a given
*				stress, the element forces projected on a basis, the strain energy
* @details		Details:
*				- geometrically nonlinear (total Lagrangian), elastic: no history, no damping, no temperature
*				- the reference data of the elements once in the constructor; each function is stateless
*				- the sparse matrices in the CSR arrays of one pattern of the mesh nodes, 3 x 3 blocks; the elements
*				  colored so that no two elements of a color share a node, the colors one after the other and the elements
*				  of a color on threads of their own, so that the sums do not depend on the threads
*				- bound in definitions/pybindCFEM.py; exudyn.FEM.nonlinear.MeshEvaluator holds one per element type
*
* @author		Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use		Implemented by Anthropic Claude Code
* @date			2026-12-11
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
*
************************************************************************************************ */
#ifndef PYSOLIDMESHEVALUATOR__H
#define PYSOLIDMESHEVALUATOR__H

#include "Pymodules/PySolidMeshOutputs.h"
#include <algorithm>
#include <limits>

class PySolidMeshEvaluator
{
	using ElementVector = Solids::ElementVector;
	using ElementMatrix = Solids::ElementMatrix;
	static constexpr Index chunkSize = 32; //!< the elements of a task of the threads

	Index nNodes = 0;			//!< the nodes of an element
	Index nElements = 0;
	Index nMeshNodes = 0;
	Index nPoints = 0;			//!< the integration points of an element
	bool meanDilatation = false;
	Index numberOfThreads = 0;
	Real meshSize = 0.;			//!< the largest extent of the positions along x, y, z
	std::vector<Real> positions;	//!< 3 per mesh node
	std::vector<Index> elements;	//!< nNodes per element
	std::vector<std::unique_ptr<CMaterial>> cMaterials;
	std::vector<std::unique_ptr<MainMaterial>> mainMaterials;
	std::vector<Index> materialOfElement;
	std::vector<Real> gradients;	//!< per element and point the reference gradients of the shape functions, nNodes x 3
	std::vector<Real> weights;		//!< per element and point the weight times det J0
	std::vector<Index> neighbourStart;	//!< the mesh nodes that share an element with node i, sorted: neighbours[neighbourStart[i] ... neighbourStart[i+1]-1]
	std::vector<Index> neighbours;
	std::vector<Index> colorStart;		//!< the elements of color c: colorElements[colorStart[c] ... colorStart[c+1]-1]
	std::vector<Index> colorElements;

public:
	//! the mesh of positions (n x 3) and elements (rows of the node numbers of one type, in the order of Abaqus), with a
	//! material or a list of them with elementMaterials; the integration rule of NumberOfPoints as in the objects
	PySolidMeshEvaluator(const py::object& positionsInit, const py::object& elementsInit, const py::object& material,
		const py::object& elementMaterials, Index numberOfIntegrationPoints, bool enforceFullIntegration, bool meanDilatationInit,
		Index numberOfThreadsInit)
	{
		const char* where = "MeshEvaluator";
		PyCUtilities::ArrayReal X;
		PyCUtilities::ArrayIndex64 E;
		PyCUtilities::MeshArrays(positionsInit, elementsInit, where, X, E);
		nMeshNodes = (Index)X.shape(0);
		nNodes = (Index)E.shape(1);
		nElements = (Index)E.shape(0);
		meanDilatation = meanDilatationInit;
		numberOfThreads = numberOfThreadsInit;
		positions.assign(X.data(), X.data() + 3 * nMeshNodes);
		elements.resize(nElements * nNodes);
		for (Index k = 0; k < nElements * nNodes; k++) { elements[k] = (Index)E.data()[k]; }
		PyCUtilities::MaterialsFromPython(material, elementMaterials, nElements, where, cMaterials, mainMaterials, materialOfElement);
		for (const auto& cMaterial : cMaterials)
		{
			if (MaterialNumberOfHistoryVariables(*cMaterial) != 0)
			{
				PyError(STDstring(where) + ": a material with a history (plasticity, viscoelasticity) needs the history of a system; "
					"the evaluator is for elastic laws", PyErrorType::valueError);
			}
		}
		if (!Solids::IsAllowedPointCount(Solids::ElementInfo(nNodes), numberOfIntegrationPoints))
		{
			PyError(STDstring(where) + ": numberOfIntegrationPoints " + EXUstd::ToString(numberOfIntegrationPoints) + " is not a rule of "
				+ Solids::ElementInfo(nNodes).name, PyErrorType::valueError);
		}
		nPoints = Solids::NumberOfPoints(nNodes, numberOfIntegrationPoints, enforceFullIntegration);
		for (Index a = 0; a < 3; a++)
		{
			Real lower = 0., upper = 0.;
			for (Index i = 0; i < nMeshNodes; i++)
			{
				const Real x = positions[3 * i + a];
				lower = (i == 0) ? x : EXUstd::Minimum(lower, x);
				upper = (i == 0) ? x : EXUstd::Maximum(upper, x);
			}
			meshSize = EXUstd::Maximum(meshSize, upper - lower);
		}

		//the reference data; an inverted element raises
		gradients.assign((size_t)nElements * nPoints * nNodes * 3, 0.);
		weights.assign((size_t)nElements * nPoints, 0.);
		std::vector<Real> nodalMass(nNodes * nNodes), massIntegrals(nNodes);
		ElementVector Xe;
		for (Index e = 0; e < nElements; e++)
		{
			ElementCoordinates(e, positions.data(), Xe);
			Real volume;
			Solids::ReferenceData(nNodes, Xe, nPoints, 1., false, &gradients[(size_t)e * nPoints * nNodes * 3], &weights[(size_t)e * nPoints],
				nodalMass.data(), massIntegrals.data(), volume);
		}

		//the elements of each node, the neighbours of each node
		std::vector<Index> nodeElementStart(nMeshNodes + 1, 0), nodeElements(nElements * nNodes);
		for (Index k = 0; k < nElements * nNodes; k++) { nodeElementStart[elements[k] + 1]++; }
		for (Index i = 0; i < nMeshNodes; i++) { nodeElementStart[i + 1] += nodeElementStart[i]; }
		std::vector<Index> fill(nodeElementStart.begin(), nodeElementStart.end() - 1);
		for (Index e = 0; e < nElements; e++) { for (Index k = 0; k < nNodes; k++) { nodeElements[fill[elements[e * nNodes + k]]++] = e; } }
		neighbourStart.assign(nMeshNodes + 1, 0);
		std::vector<Index> list;
		for (Index i = 0; i < nMeshNodes; i++)
		{
			list.clear();
			for (Index k = nodeElementStart[i]; k < nodeElementStart[i + 1]; k++)
			{
				const Index e = nodeElements[k];
				for (Index j = 0; j < nNodes; j++) { list.push_back(elements[e * nNodes + j]); }
			}
			std::sort(list.begin(), list.end());
			list.erase(std::unique(list.begin(), list.end()), list.end());
			neighbours.insert(neighbours.end(), list.begin(), list.end());
			neighbourStart[i + 1] = (Index)neighbours.size();
		}
		if (9 * (int64_t)neighbours.size() > (int64_t)std::numeric_limits<int32_t>::max())
		{
			PyError(STDstring(where) + ": the mesh has more than 2^31 entries of the sparse matrices", PyErrorType::valueError);
		}

		//greedy coloring: the smallest color of none of the elements that share a node with the element
		std::vector<Index> colorOfElement(nElements, -1);
		std::vector<char> used;
		Index nColors = 0;
		for (Index e = 0; e < nElements; e++)
		{
			used.assign(nColors + 1, 0);
			for (Index k = 0; k < nNodes; k++)
			{
				const Index node = elements[e * nNodes + k];
				for (Index m = nodeElementStart[node]; m < nodeElementStart[node + 1]; m++)
				{
					const Index color = colorOfElement[nodeElements[m]];
					if (color >= 0) { used[color] = 1; }
				}
			}
			Index color = 0;
			while (used[color]) { color++; }
			colorOfElement[e] = color;
			nColors = EXUstd::Maximum(nColors, color + 1);
		}
		colorStart.assign(nColors + 1, 0);
		for (Index e = 0; e < nElements; e++) { colorStart[colorOfElement[e] + 1]++; }
		for (Index c = 0; c < nColors; c++) { colorStart[c + 1] += colorStart[c]; }
		colorElements.resize(nElements);
		std::vector<Index> next(colorStart.begin(), colorStart.end() - 1);
		for (Index e = 0; e < nElements; e++) { colorElements[next[colorOfElement[e]]++] = e; }
	}

	//! MeshEvaluator() without arguments is refused: an evaluator needs its mesh
	static PySolidMeshEvaluator* ForbidConstructor()
	{
		PyError("exudyn.cFEM.MeshEvaluator() needs positions, elements and a material", PyErrorType::typeError);
		return nullptr; //never reached
	}

	Index NumberOfElements() const { return nElements; }
	Index NumberOfPoints() const { return nPoints; }

	STDstring ToString() const
	{
		return STDstring("MeshEvaluator(") + Solids::ElementInfo(nNodes).name + ", " + EXUstd::ToString(nElements) + " elements, "
			+ EXUstd::ToString(nPoints) + " points per element, " + EXUstd::ToString(nMeshNodes) + " nodes, "
			+ EXUstd::ToString((Index)colorStart.size() - 1) + " colors)";
	}

	//! the internal forces f(u) of the elements, 3 per mesh node, of the displacements u (3n, or n x 3)
	py::array_t<Real> InternalForces(const py::object& displacements) const
	{
		std::vector<Real> u = Displacements(displacements, "MeshEvaluator.InternalForces", "u");
		py::array_t<Real> result(3 * nMeshNodes);
		Real* f = result.mutable_data();
		std::fill(f, f + 3 * nMeshNodes, 0.);
		{
			py::gil_scoped_release release;
			ForEachElement(true, [&](Index e)
				{
					ElementVector ue, forces;
					ElementMatrix unused;
					ElementCoordinates(e, u.data(), ue);
					Forces(e, ue, forces, false, unused);
					for (Index i = 0; i < nNodes; i++)
					{
						for (Index a = 0; a < 3; a++) { f[3 * elements[e * nNodes + i] + a] += forces[3 * i + a]; }
					}
				});
		}
		return result;
	}

	//! the tangent stiffness K_T(u) = df/du, as the CSR arrays (data, indices, indptr)
	py::tuple TangentStiffness(const py::object& displacements) const
	{
		std::vector<Real> u = Displacements(displacements, "MeshEvaluator.TangentStiffness", "u");
		return AssembleMatrix([&](Index e, ElementMatrix& K)
			{
				ElementVector ue, forces;
				ElementCoordinates(e, u.data(), ue);
				Forces(e, ue, forces, true, K);
			});
	}

	//! d/de K_T(u + e v) at e = 0 by the central difference of the element tangents with e max|v| = 1e-4 of the size of
	//! the mesh: exact to round-off for St. Venant-Kirchhoff, whose tangent is quadratic in u; as CSR arrays
	py::tuple TangentDirectionalDerivative(const py::object& displacements, const py::object& direction) const
	{
		const char* where = "MeshEvaluator.TangentDirectionalDerivative";
		std::vector<Real> u = Displacements(displacements, where, "u");
		std::vector<Real> v = Displacements(direction, where, "v");
		Real largest = 0.;
		for (Real value : v) { largest = EXUstd::Maximum(largest, std::fabs(value)); }
		const Real epsilon = (largest == 0.) ? 0. : 1e-4 * meshSize / largest;
		return AssembleMatrix([&](Index e, ElementMatrix& K)
			{
				const Index n = 3 * nNodes;
				K.SetNumberOfRowsAndColumns(n, n);
				K.SetAll(0.);
				if (epsilon == 0.) { return; }
				ElementVector ue, ve, forces;
				ElementMatrix Kminus;
				ElementCoordinates(e, u.data(), ue);
				ElementCoordinates(e, v.data(), ve);
				ElementVector uPlus(ue), uMinus(ue);
				for (Index c = 0; c < n; c++) { uPlus[c] += epsilon * ve[c]; uMinus[c] -= epsilon * ve[c]; }
				Forces(e, uPlus, forces, true, K);
				Forces(e, uMinus, forces, true, Kminus);
				for (Index r = 0; r < n; r++) { for (Index c = 0; c < n; c++) { K(r, c) = (K(r, c) - Kminus(r, c)) / (2. * epsilon); } }
			});
	}

	//! the geometric stiffness K_G = sum_g w_g (g_i . S_g g_j) I_3 of the stress S_g (second Piola-Kirchhoff, Voigt xx,
	//! yy, zz, yz, xz, xy) of each integration point, a row of 6 per point, element by element; as CSR arrays
	py::tuple GeometricStiffness(const py::object& stress) const
	{
		const char* where = "MeshEvaluator.GeometricStiffness";
		PyCUtilities::ArrayReal S = PyCUtilities::ToArray(stress, where, "stress");
		if (S.size() != (py::ssize_t)nElements * nPoints * 6)
		{
			PyError(STDstring(where) + ": stress must have one row of 6 values per integration point, " + EXUstd::ToString(nElements * nPoints)
				+ " x 6; received shape " + PyCUtilities::ShapeString(S), PyErrorType::valueError);
		}
		const Real* s = S.data();
		return AssembleMatrix([&](Index e, ElementMatrix& K)
			{
				const Index n = 3 * nNodes;
				K.SetNumberOfRowsAndColumns(n, n);
				K.SetAll(0.);
				for (Index g = 0; g < nPoints; g++)
				{
					const Real* grad = &gradients[((size_t)e * nPoints + g) * nNodes * 3];
					const Real w = weights[(size_t)e * nPoints + g];
					const Real* sp = &s[((size_t)e * nPoints + g) * 6];
					Solids::AddGeometricStiffness(nNodes, grad, Solids::FromVoigt(Vector6D({ sp[0], sp[1], sp[2], sp[3], sp[4], sp[5] })), w, K);
				}
			});
	}

	//! the second Piola-Kirchhoff stress (Voigt) at the integration points of the displacements u, a row of 6 per point,
	//! element by element: the stress GeometricStiffness takes, the layout of initialStress of ObjectSolidFEM
	py::array_t<Real> IntegrationPointStresses(const py::object& displacements) const
	{
		std::vector<Real> u = Displacements(displacements, "MeshEvaluator.IntegrationPointStresses", "u");
		py::array_t<Real> result(std::vector<py::ssize_t>({ (py::ssize_t)nElements * nPoints, (py::ssize_t)6 }));
		Real* out = result.mutable_data();
		{
			py::gil_scoped_release release;
			ForEachElement(false, [&](Index e)
				{
					ElementVector Xe, ue;
					ElementCoordinates(e, positions.data(), Xe);
					ElementCoordinates(e, u.data(), ue);
					Matrix values(nPoints, 6);
					Solids::IntegrationPointValues(OutputVariableType::StressLocal, *cMaterials[materialOfElement[e]], nNodes, nPoints, false,
						Xe, ue, nullptr, nullptr, nullptr, 0, values);
					for (Index g = 0; g < nPoints; g++) { for (Index I = 0; I < 6; I++) { out[((size_t)e * nPoints + g) * 6 + I] = values(g, I); } }
				});
		}
		return result;
	}

	//! the reference positions of the integration points, a row of 3 per point, element by element
	py::array_t<Real> IntegrationPointPositions() const
	{
		py::array_t<Real> result(std::vector<py::ssize_t>({ (py::ssize_t)nElements * nPoints, (py::ssize_t)3 }));
		Real* out = result.mutable_data();
		ElementVector Xe;
		for (Index e = 0; e < nElements; e++)
		{
			ElementCoordinates(e, positions.data(), Xe);
			for (Index g = 0; g < nPoints; g++)
			{
				const Vector3D p = Solids::PointReferencePosition(nNodes, nPoints, g, Xe.GetDataPointer());
				for (Index a = 0; a < 3; a++) { out[((size_t)e * nPoints + g) * 3 + a] = p[a]; }
			}
		}
		return result;
	}

	//! per element e and snapshot s the element forces projected on the basis, Psi_e^T f_e(Psi_e q_s), of the basis Psi
	//! (3n x m) and the snapshots Q (m x N_s, the coordinates q_s as columns), of the elements elementNumbers (indices of
	//! the elements of the evaluator; None: all); returns one row per element, the vectors of the snapshots one after the
	//! other, entry s m + i
	py::array_t<Real> ProjectedElementForces(const py::object& basis, const py::object& snapshots, const py::object& elementNumbers) const
	{
		const char* where = "MeshEvaluator.ProjectedElementForces";
		PyCUtilities::ArrayReal Psi = PyCUtilities::ToArray(basis, where, "Psi");
		if (Psi.ndim() == 1) { Psi = Psi.reshape({ Psi.shape(0), (py::ssize_t)1 }); }
		if (Psi.ndim() != 2 || Psi.shape(0) != 3 * nMeshNodes)
		{
			PyError(STDstring(where) + ": Psi must have 3 rows per node (" + EXUstd::ToString(3 * nMeshNodes) + "); received shape "
				+ PyCUtilities::ShapeString(Psi), PyErrorType::valueError);
		}
		const Index m = (Index)Psi.shape(1);
		PyCUtilities::ArrayReal Q = PyCUtilities::ToArray(snapshots, where, "Q");
		if (Q.ndim() == 1) { Q = Q.reshape({ Q.shape(0), (py::ssize_t)1 }); }
		if (Q.ndim() != 2 || Q.shape(0) != m)
		{
			PyError(STDstring(where) + ": Q must have one row per column of Psi (" + EXUstd::ToString(m) + "); received shape "
				+ PyCUtilities::ShapeString(Q), PyErrorType::valueError);
		}
		const Index nSnapshots = (Index)Q.shape(1);
		std::vector<Index> selected; //the elements of the rows
		if (elementNumbers.is_none())
		{
			selected.resize(nElements);
			for (Index e = 0; e < nElements; e++) { selected[e] = e; }
		}
		else
		{
			PyCUtilities::ArrayIndex64 numbers = PyCUtilities::ArrayIndex64::ensure(elementNumbers);
			if (!numbers || numbers.ndim() != 1)
			{
				PyError(STDstring(where) + ": elementNumbers must be a list of element indices or None", PyErrorType::valueError);
			}
			selected.resize((size_t)numbers.size());
			for (size_t k = 0; k < selected.size(); k++)
			{
				const int64_t e = numbers.data()[k];
				if (e < 0 || e >= (int64_t)nElements)
				{
					PyError(STDstring(where) + ": elementNumbers contains " + EXUstd::ToString((Index)e) + ", which is not an index of the "
						+ EXUstd::ToString(nElements) + " elements", PyErrorType::indexError);
				}
				selected[k] = (Index)e;
			}
		}
		const Index nRows = (Index)selected.size();
		py::array_t<Real> result(std::vector<py::ssize_t>({ (py::ssize_t)nRows, (py::ssize_t)nSnapshots * m }));
		Real* out = result.mutable_data();
		const Real* psi = Psi.data();
		const Real* q = Q.data();
		{
			py::gil_scoped_release release;
			PyCUtilities::ParallelTasks(numberOfThreads, (nRows + chunkSize - 1) / chunkSize, [&](Index task)
				{
					for (Index k = task * chunkSize; k < EXUstd::Minimum(nRows, (task + 1) * chunkSize); k++)
					{
						const Index e = selected[k];
						const Index n = 3 * nNodes;
						std::vector<Real> psiE((size_t)n * m); //the rows of the element
						for (Index i = 0; i < nNodes; i++)
						{
							for (Index a = 0; a < 3; a++)
							{
								const Real* row = &psi[(size_t)(3 * elements[e * nNodes + i] + a) * m];
								std::copy(row, row + m, &psiE[(size_t)(3 * i + a) * m]);
							}
						}
						ElementVector ue, forces;
						ElementMatrix unused;
						ue.SetNumberOfItems(n);
						for (Index s = 0; s < nSnapshots; s++)
						{
							for (Index r = 0; r < n; r++)
							{
								Real value = 0.;
								for (Index j = 0; j < m; j++) { value += psiE[(size_t)r * m + j] * q[(size_t)j * nSnapshots + s]; }
								ue[r] = value;
							}
							Forces(e, ue, forces, false, unused);
							Real* target = &out[((size_t)k * nSnapshots + s) * m];
							for (Index j = 0; j < m; j++)
							{
								Real value = 0.;
								for (Index r = 0; r < n; r++) { value += psiE[(size_t)r * m + j] * forces[r]; }
								target[j] = value;
							}
						}
					}
				});
		}
		return result;
	}

	//! the strain energy of the displacements u, the sum over the elements
	Real StrainEnergy(const py::object& displacements) const
	{
		std::vector<Real> u = Displacements(displacements, "MeshEvaluator.StrainEnergy", "u");
		const Index nTasks = (nElements + chunkSize - 1) / chunkSize;
		std::vector<Real> sums(nTasks, 0.); //per task, summed in their order: independent of the threads
		{
			py::gil_scoped_release release;
			PyCUtilities::ParallelTasks(numberOfThreads, nTasks, [&](Index task)
				{
					ElementVector ue;
					for (Index e = task * chunkSize; e < EXUstd::Minimum(nElements, (task + 1) * chunkSize); e++)
					{
						ElementCoordinates(e, u.data(), ue);
						sums[task] += Solids::StrainEnergy(*cMaterials[materialOfElement[e]], nNodes, nPoints, &gradients[(size_t)e * nPoints * nNodes * 3],
							&weights[(size_t)e * nPoints], false, meanDilatation, ue, nullptr);
					}
				});
		}
		Real energy = 0.;
		for (Real value : sums) { energy += value; }
		return energy;
	}

private:
	//! the 3 values per node of the nodes of element e of a vector of 3 per mesh node
	void ElementCoordinates(Index e, const Real* values, ElementVector& result) const
	{
		result.SetNumberOfItems(3 * nNodes);
		for (Index i = 0; i < nNodes; i++)
		{
			const Index node = elements[e * nNodes + i];
			for (Index a = 0; a < 3; a++) { result[3 * i + a] = values[3 * node + a]; }
		}
	}

	//! the forces and, with computeJacobian, the tangent of element e at its displacements ue, at rest
	void Forces(Index e, const ElementVector& ue, ElementVector& forces, bool computeJacobian, ElementMatrix& jacobian) const
	{
		static const Real noMass[Solids::maxNodes * Solids::maxNodes] = {}; //the mass-proportional damping of zero velocities
		ElementVector v;
		v.SetNumberOfItems(3 * nNodes);
		v.SetAll(0.);
		ElementMatrix jacobianV;
		Solids::ElementForces(*cMaterials[materialOfElement[e]], nNodes, nPoints, &gradients[(size_t)e * nPoints * nNodes * 3],
			&weights[(size_t)e * nPoints], noMass, false, meanDilatation, ue, v, nullptr, forces, computeJacobian, jacobian, jacobianV);
	}

	//! a vector of 3 values per mesh node (3n, or n x 3), checked
	std::vector<Real> Displacements(const py::object& values, const char* where, const char* name) const
	{
		PyCUtilities::ArrayReal array = PyCUtilities::ToArray(values, where, name);
		if (array.size() != 3 * nMeshNodes || !(array.ndim() == 1 || (array.ndim() == 2 && array.shape(1) == 3)))
		{
			PyError(STDstring(where) + ": " + name + " must have 3 values per node, a vector of " + EXUstd::ToString(3 * nMeshNodes) + " or "
				+ EXUstd::ToString(nMeshNodes) + " x 3; received shape " + PyCUtilities::ShapeString(array), PyErrorType::valueError);
		}
		return std::vector<Real>(array.data(), array.data() + array.size());
	}

	//! function(e) for all elements on the threads, in chunks; colored: the colors one after the other, so that the
	//! elements running at a time share no node
	template<class TFunction>
	void ForEachElement(bool colored, const TFunction& function) const
	{
		const Index nColors = colored ? (Index)colorStart.size() - 1 : 1;
		for (Index c = 0; c < nColors; c++)
		{
			const Index first = colored ? colorStart[c] : 0;
			const Index count = (colored ? colorStart[c + 1] : nElements) - first;
			PyCUtilities::ParallelTasks(numberOfThreads, (count + chunkSize - 1) / chunkSize, [&](Index task)
				{
					for (Index k = first + task * chunkSize; k < first + EXUstd::Minimum(count, (task + 1) * chunkSize); k++)
					{
						function(colored ? colorElements[k] : k);
					}
				});
		}
	}

	//! the sparse matrix of the element matrices of elementMatrix(e, K), 3 x 3 blocks of the neighbours of each node,
	//! as the CSR arrays (data, indices, indptr)
	template<class TFunction>
	py::tuple AssembleMatrix(const TFunction& elementMatrix) const
	{
		const Index nRows = 3 * nMeshNodes;
		const size_t nnz = 9 * neighbours.size();
		py::array_t<Real> data((py::ssize_t)nnz);
		py::array_t<int32_t> indices((py::ssize_t)nnz), indptr((py::ssize_t)nRows + 1);
		Real* values = data.mutable_data();
		int32_t* columns = indices.mutable_data();
		int32_t* rowStart = indptr.mutable_data();
		rowStart[0] = 0;
		for (Index i = 0; i < nMeshNodes; i++)
		{
			const Index degree = neighbourStart[i + 1] - neighbourStart[i];
			for (Index a = 0; a < 3; a++)
			{
				const Index start = 9 * neighbourStart[i] + 3 * degree * a;
				rowStart[3 * i + a + 1] = (int32_t)(start + 3 * degree);
				for (Index k = 0; k < degree; k++) { for (Index b = 0; b < 3; b++) { columns[start + 3 * k + b] = (int32_t)(3 * neighbours[neighbourStart[i] + k] + b); } }
			}
		}
		std::fill(values, values + nnz, 0.);
		{
			py::gil_scoped_release release;
			ForEachElement(true, [&](Index e)
				{
					ElementMatrix K;
					elementMatrix(e, K);
					for (Index i = 0; i < nNodes; i++)
					{
						const Index row = elements[e * nNodes + i];
						const Index degree = neighbourStart[row + 1] - neighbourStart[row];
						const Index* rowNeighbours = &neighbours[neighbourStart[row]];
						for (Index j = 0; j < nNodes; j++)
						{
							const Index position = (Index)(std::lower_bound(rowNeighbours, rowNeighbours + degree, elements[e * nNodes + j]) - rowNeighbours);
							for (Index a = 0; a < 3; a++)
							{
								Real* target = &values[9 * neighbourStart[row] + 3 * degree * a + 3 * position];
								for (Index b = 0; b < 3; b++) { target[b] += K(3 * i + a, 3 * j + b); }
							}
						}
					}
				});
		}
		return py::make_tuple(data, indices, indptr);
	}
};

#endif
