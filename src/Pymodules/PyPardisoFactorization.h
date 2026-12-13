/** ***********************************************************************************************
* @brief		class PyPardisoFactorization: the factorization of one sparse matrix by Intel MKL PARDISO for Python,
*				with its solves for many right-hand sides; exudyn.solver.SparseFactorization takes it
* @details		Details:
*				- the matrix in compressed columns (scipy's CSC), as PardisoSolver takes it: of an unsymmetric matrix
*				  (type 11) all of it, of a symmetric one (types 2 and -2) the lower triangle with every diagonal
*				  entry, whose columns are the rows of the upper triangle that PARDISO takes
*				- the ordering and the other parameters of PARDISO as given (exudyn.solver.SparseFactorization
*				  gives METIS), on top of the defaults of PardisoSolver
*				- bound by hand in Pybind_manual_classes.cpp as the private class _PardisoFactorization
*
* @author		Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use		Implemented by Anthropic Claude Code
* @date			2026-12-09
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
*
************************************************************************************************ */
#ifndef PYPARDISOFACTORIZATION__H
#define PYPARDISOFACTORIZATION__H

#include <map>
#include <string>
#include <pybind11/pybind11.h>
#include <pybind11/numpy.h>
#include "Linalg/PardisoMKL.h"

namespace py = pybind11;

class PyPardisoFactorization
{
	PardisoSolver solver;
	int n = 0;							//!< the size of the factorized matrix, 0 before the first factorization
	int numberOfThreads = 0;			//!< threads of MKL; 0: as MKL is set
	std::map<Index, Index> parameters;	//!< iparm entries written after the defaults of PardisoSolver

	//! the text of an error code of PARDISO
	static std::string ErrorText(int error)
	{
		switch (error)
		{
		case -1: return "input inconsistent";
		case -2: return "not enough memory";
		case -3: return "reordering problem";
		case -4: return "zero pivot, numerically singular matrix (with matrix type 2: not positive definite)";
		case -5: return "unclassified internal error";
		case -6: return "reordering failed";
		case -7: return "diagonal matrix is singular";
		case -8: return "32-bit integer overflow";
		default: return "error code " + std::to_string(error);
		}
	}

public:
	PyPardisoFactorization(int matrixType, const py::dict& parametersInit, int numberOfThreadsInit)
	{
		solver.SetMatrixType(matrixType);
		for (auto item : parametersInit)
		{
			Index index = py::cast<Index>(item.first);
			if (index < 0 || index >= 64) { PyError("SparseFactorization: the index of parameters must be in 0 ... 63, got " + std::to_string(index), PyErrorType::valueError); }
			parameters[index] = py::cast<Index>(item.second);
		}
		numberOfThreads = numberOfThreadsInit;
	}

	//! the analysis (if the pattern is new) and the numerical factorization of the matrix in compressed columns
	void Factorize(const py::array_t<int, py::array::c_style | py::array::forcecast>& columnStarts,
		const py::array_t<int, py::array::c_style | py::array::forcecast>& rowIndices,
		const py::array_t<double, py::array::c_style | py::array::forcecast>& values)
	{
		if (columnStarts.ndim() != 1 || rowIndices.ndim() != 1 || values.ndim() != 1 || columnStarts.size() < 2)
		{
			PyError("SparseFactorization: the matrix needs columnStarts, rowIndices and values as vectors", PyErrorType::valueError);
		}
		int size = (int)columnStarts.size() - 1;
		const int* starts = columnStarts.data();
		const int* indices = rowIndices.data();
		if (starts[0] != 0 || starts[size] != (int)rowIndices.size() || rowIndices.size() != values.size())
		{
			PyError("SparseFactorization: columnStarts must begin with 0 and end with the number of entries of rowIndices and values", PyErrorType::valueError);
		}
		bool symmetric = solver.GetMatrixType() != 11;
		for (int i = 0; i < size; i++)
		{
			if (starts[i + 1] < starts[i]) { PyError("SparseFactorization: columnStarts must not decrease", PyErrorType::valueError); }
			for (int k = starts[i]; k < starts[i + 1]; k++)
			{
				if (indices[k] < 0 || indices[k] >= size || (k > starts[i] && indices[k] <= indices[k - 1]))
				{
					PyError("SparseFactorization: the row indices of column " + std::to_string(i) + " must be ascending, without duplicates, in 0 ... " + std::to_string(size - 1), PyErrorType::valueError);
				}
			}
			if (symmetric && (starts[i + 1] == starts[i] || indices[starts[i]] != i))
			{
				PyError("SparseFactorization: a symmetric matrix needs the lower triangle with every diagonal entry; column " + std::to_string(i) + " has no diagonal entry or one above it", PyErrorType::valueError);
			}
		}
		n = 0;
		int error = solver.Factorize(size, starts, indices, values.data(), numberOfThreads, parameters);
		if (error != 0) { PyError("SparseFactorization: the factorization by PARDISO failed: " + ErrorText(error), PyErrorType::valueError); }
		n = size;
	}

	//! the solution X of A X = B for B of n rows, a vector or a matrix of the right-hand sides as columns
	py::array Solve(const py::array_t<double, py::array::f_style | py::array::forcecast>& rhs)
	{
		if (n == 0) { PyError("SparseFactorization.Solve: the matrix is not factorized", PyErrorType::valueError); }
		if ((rhs.ndim() != 1 && rhs.ndim() != 2) || rhs.shape(0) != n)
		{
			PyError("SparseFactorization.Solve: the right-hand side must be a vector of " + std::to_string(n) + " values or a matrix of " + std::to_string(n) + " rows", PyErrorType::valueError);
		}
		int columns = rhs.ndim() == 2 ? (int)rhs.shape(1) : 1;
		py::array_t<double, py::array::f_style> solution(rhs.ndim() == 2 ? std::vector<py::ssize_t>{ (py::ssize_t)n, (py::ssize_t)columns } : std::vector<py::ssize_t>{ (py::ssize_t)n });
		if (columns == 0) { return solution; }
		int error = solver.Solve(rhs.data(), solution.mutable_data(), columns);
		if (error != 0) { PyError("SparseFactorization.Solve: the solve by PARDISO failed: " + ErrorText(error), PyErrorType::valueError); }
		return solution;
	}

	//! what PARDISO reports of the last factorization
	py::dict Info() const
	{
		py::dict d;
		d["size"] = n;
		d["matrixType"] = solver.GetMatrixType();
		d["perturbedPivots"] = solver.PerturbedPivots();
		d["nonzerosInFactors"] = solver.NonzerosInFactors();
		d["peakMemoryKB"] = solver.PeakMemoryKB();
		d["refinementSteps"] = solver.RefinementSteps(); //of the last solve
		if (solver.GetMatrixType() == -2)
		{
			d["positiveEigenvalues"] = solver.PositiveEigenvalues();
			d["negativeEigenvalues"] = solver.NegativeEigenvalues();
		}
		return d;
	}
};

#endif
