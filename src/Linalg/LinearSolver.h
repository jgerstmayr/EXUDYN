/** ***********************************************************************************************
* @brief		Include files and data strcutures linalg solvers (link to Eigen);
*				this file includes defines for activation of eigen sparse solvers (increases drastically number of include files and dependencies, compile time and size of executable!)
*
* @author		Gerstmayr Johannes (Original implementation / Maintainer / Prompting)
* @AI-use		Modified by Anthropic Claude Code
* @date			2019-11-09 (generated)
* @date			2019-11-09 (last modified)
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
*
************************************************************************************************ */
#ifndef LINEARSOLVER__H
#define LINEARSOLVER__H

//BasicLinalg provides consistent includes for BasicDefinitions, arrays, vectors and matrices
#include "Linalg/BasicLinalg.h"	
#include "Main/OutputVariable.h"
#include "Linalg/MatrixContainer.h"	
#include <vector> //for eigen triplets
#include <iostream>
#include <memory>

class PardisoSolver; //Linalg/PardisoMKL.h, MKL PARDISO loaded at run time (#3431)

#define USE_EIGEN

#ifdef EXUDYN_RELEASE
//for tests with symmetric solver:
#define EIGEN_MPL2_ONLY //add this line at the place of 'USE_EIGEN'; it guaranties to raise a compilation error, if non-MPL2 licensed parts of Eigen are used (see also LICENSE.txt file and COPYING.README of Eigen)
#else
#define USE_SYMMETRIC_SOLVER
#endif


#ifdef USE_EIGEN
    #define USE_EIGEN_SPARSE_SOLVER
    #define USE_EIGEN_DENSE_SOLVER
	//on arm64, Eigen's NEON packets fuse a*b+c into one instruction (vfmaq_f64) whatever -ffp-contract says; without
	//__ARM_FEATURE_FMA they multiply and add, as Eigen does with SSE2 on x86-64, so that the solvers give the same bits (#2990)
#if defined(__aarch64__) && defined(__ARM_FEATURE_FMA)
	#include <arm_neon.h> //first with the macro: clang's arm_neon.h declares vfmaq_f32 only with it, but uses it in any case
	#undef __ARM_FEATURE_FMA
	#define EXUDYN_RESTORE_ARM_FEATURE_FMA
#endif
	//on arm64, Eigen also sets EIGEN_HAS_SINGLE_INSTRUCTION_MADD, which changes the blocking of its matrix products and
	//the order of the sums in SparseLU; the DenseBase plugin removes it after the NEON packet math, before the products
	//(#2990)
#if defined(__aarch64__) && !defined(EIGEN_DENSEBASE_PLUGIN)
	#define EIGEN_DENSEBASE_PLUGIN "Linalg/EigenPluginNoMadd.h"
#endif
    #include "../Eigen/Sparse"
	#include "../Eigen/Dense"
	//#include "Eigen/SuperLUSupport"
	#include "../Eigen/SparseLU"
	#include "Linalg/ParallelSubstitution.h" //SparseLU with a nested-dissection ordering and a parallel substitution (#3432)
#ifdef USE_SYMMETRIC_SOLVER
	#include "../Eigen/SparseCholesky"
#endif
#ifdef EXUDYN_RESTORE_ARM_FEATURE_FMA
	#define __ARM_FEATURE_FMA 1
	#undef EXUDYN_RESTORE_ARM_FEATURE_FMA
#endif
	//#include <Eigen/Core>
//#ifdef EIGEN_HAS_OPENMP
//    #include <omp.h> //for eigen omp support
//#endif // EIGEN_HAS_OPENMP

//#define useMatrixContainerTriplets
//#ifdef useMatrixContainerTriplets
//	typedef EXUmath::Triplet SparseTriplet;						//! this is a simple (row,col,value) structure for sparse matrix non zero entries
//	typedef ResizableArray<SparseTriplet> SparseTripletVector;	//! this vector stores (dynamically!) the triplets
//#else
//	typedef Eigen::Triplet<Real> SparseTriplet;				//! this is a simple (row,col,value) structure for sparse matrix non zero entries
//	typedef std::vector<SparseTriplet> SparseTripletVector;		//! this vector stores (dynamically!) the triplets
//#endif
	typedef Eigen::SparseMatrix<Real> EigenSparseMatrix;		//! declares a column-major sparse matrix type of double
	typedef Eigen::SparseMatrix<Real>::StorageIndex StorageIndex;	//! conversion to Index necessary
#endif


//without Eigen: 47.4 (49.3) seconds compile time on Surface Pro 5: 2019-11-09 (2019-11-16)
//with    Eigen(no usage yet): 63.4 (53.6 without Eigen) seconds compile time on Surface Pro 5: 2019-11-16
//with    Eigen(no usage yet): 19.3 (15.4 without Eigen) seconds compile time on I9 / 14 core: 2019-11-18


typedef std::complex<Real> RealC;
//eigenvalue solver based on Eigen
namespace EXUmath {
	//! compute [size] eigenvalues of polynomial with [size+1] coefficients
	template<Index size>
	void PolynomialRoots(const ConstSizeVector<size+1>& coeffs,
		ConstSizeVectorBase<std::complex<Real>, size>& complexRoots)
	{
		typedef Eigen::Matrix<Eigen::dcomplex, size, size> EigMatrixC;
		EigMatrixC A;
		A.setZero();
		CHECKandTHROW(coeffs[size] != 0., "PolynomialRoots: highest coefficient may not be zero!");

		//A = [[0, 0, 0, 0, 0, -c0 / c6], 
		//	[1, 0, 0, 0, 0, -c1 / c6], 
		//	[0, 1, 0, 0, 0, -c2 / c6], 
		//	[0, 0, 1, 0, 0, -c3 / c6], 
		//	[0, 0, 0, 1, 0, -c4 / c6], 
		//	[0, 0, 0, 0, 1, -c5 / c6]]

		Real invCoeffMax = 1. / coeffs[size];
		for (Index i = 0; i < size; i++)
		{
			A(i, size - 1) = RealC(-coeffs[i] * invCoeffMax, 0);
		}
		for (Index i = 1; i < size; i++)
		{
			A(i, i - 1) = RealC(1., 0.);
		}

		Eigen::ComplexEigenSolver<EigMatrixC> ces;
		ces.compute(A, false); //17microsecs for 6x6 matrix!
		//pout << "The eigenvalues of A are:" << endl << ces.eigenvalues() << endl;

		for (Index i = 0; i < size; i++)
		{
			complexRoots[i] = ces.eigenvalues()[i];
		}
	}
};


//! container for storage of different system matrix formats; this shall grant storage-independent access and manipulation; do not access individual entries of matrix directly (may be slow)
//! counters of the factorizations and solves of a system matrix since the solver was initialized, and the outputs of
//! the sparse solvers; MainSolver.GetLinearSolverInfo() (#3542)
class LinearSolverSettings; //simulationSettings.linearSolver, read by the sparse solvers (#3633)
class Parallel;             //simulationSettings.parallel

struct LinearSolverStatistics
{
	Index factorizations = 0;           //!< all factorizations
	Index factorizationFailures = 0;    //!< factorizations that reported a singular matrix
	Index solves = 0;                   //!< all solves
	Index size = 0;                     //!< rows of the last factorized matrix
	Index nonzeros = 0;                 //!< nonzeros of the last factorized sparse matrix
	Index sparseLUFactorizations = 0;   //!< factorizations by Eigen's SparseLU, also those after a fallback of PARDISO
	Index sparseLUAnalyses = 0;         //!< analyses of the pattern by SparseLU
	Index pardisoFactorizations = 0;    //!< factorizations by PARDISO (phase 22)
	Index pardisoAnalyses = 0;          //!< analyses of the pattern by PARDISO (phase 11)
	Index pardisoChecks = 0;            //!< solves whose residual was checked
	Real pardisoResidualMax = 0;        //!< largest relative residual of a check, before the refinement
	Index pardisoRefinementSteps = 0;   //!< steps of iterative refinement after failed checks
	Index pardisoPerturbedPivotsMax = 0;  //!< largest number of perturbed pivots of a factorization (iparm[13])
	Index pardisoPerturbedPivotsLast = 0; //!< perturbed pivots of the last factorization
	Index pardisoMatrixFallbacks = 0;   //!< matrices solved with SparseLU after a failure of PARDISO
	Index pardisoFallenBack = 0;        //!< 1: the simulation continued with SparseLU
	Index pardisoNonzerosInFactors = 0; //!< nonzeros in the factors of the last factorization (iparm[17])
	Index pardisoPeakMemoryKB = 0;      //!< largest memory of PARDISO in KB (iparm[14], iparm[15] + iparm[16])
	Index parallelSubstitutionSerial = 0; //!< factorizations of special.solver.eigenSparse.parallelSubstitution solved serially (#3432)
	Index levelsForward = 0;            //!< special.solver.eigenSparse.levelSubstitution: levels of L of the last factorization (#3632)
	Index levelsBackward = 0;           //!< levels of U of the last factorization (#3632)
	Index levelsParallel = 0;           //!< levels of L and U of the last factorization solved on the threads (#3632)
	void Reset() { *this = LinearSolverStatistics(); }
};

class GeneralMatrix
{
private:
	bool matrixIsFactorized; //!< flag, which is only true, if the matrix has been previously factorized without any changes
    Real pivotThreshold;

public:
	LinearSolverStatistics statistics; //!< counters of the factorizations and solves (#3542)

	virtual ~GeneralMatrix() {} //added for correct deletion of derived classes
	//! information on storage type
	virtual LinearSolverType GetSystemMatrixType() const = 0;
	virtual bool IsMatrixIsFactorized() const { return matrixIsFactorized; };
	virtual void SetMatrixIsFactorized(bool flag) { matrixIsFactorized = flag; };

    virtual const Real& PivotThreshold() const { return pivotThreshold; };
    virtual Real& PivotThreshold() { return pivotThreshold; };

	//! functions only used for Sparse mode; no problem, if called for dense matrix
	virtual void AssumeSymmetric(bool flag = true) {};
	virtual bool IsSymmetric() const { return false; }
	virtual void SetReuseAnalyzedPattern(bool flag) { }
	virtual bool GetReuseAnalyzedPattern() const { return false; }
	//! entries at most threshold times the smaller of the largest magnitudes of their row and their column are left
	//! out by FinalizeMatrix; 0: only exact zeros (linearSolver.dropThreshold, #3448)
	virtual void SetDropThreshold(Real threshold) { }
	//! the groups of unknowns that may be coupled (the coordinates of an object), for orderings that need the
	//! structural pattern, as exact zeros are dropped (#3432)
	virtual void SetStructuralGroups(const std::vector<std::vector<int>>& groups) { }

	//don't do the following; use casting!
	////! get (read) matrix as dense exudyn Matrix; this function should be used rarly, as it disables the compatibility to other matrix formats
	//virtual const Matrix& GetMatrixEXUdense() const { CHECKandTHROWstring("GeneralMatrix::GetMatrixEXUdense const: invalid call"); return EXUmath::unitMatrix3D; }
	////! get (write) matrix as dense exudyn Matrix; also in this case, solvability may be lost; 
	////! this function should be used rarly, as it disables the compatibility to other matrix formats
	////! however, we never know what else is done with the matrix afterwards ...
	//virtual Matrix& GetMatrixEXUdense() { CHECKandTHROWstring("GeneralMatrix::GetMatrixEXUdense const: invalid call"); return EXUmath::unitMatrix3D; }

	//helper functions for matrix:
	virtual void SetNumberOfRowsAndColumns(Index numberOfRowsInit, Index numberOfColumnsInit) = 0;
	
	//! get number of columns
	virtual Index NumberOfRows() const = 0;
	//! get number of rows
	virtual Index NumberOfColumns() const = 0;

	//! set all matrix items to zero (in dense matrix, all entries are set 0, in sparse matrix, the vector of items is erased)
	virtual void SetAllZero() = 0;
	//! multiply matrix entries with factor
	virtual void MultiplyWithFactor(Real factor) = 0;

	//! set the matrix with a dense matrix
	virtual void SetMatrix(const Matrix& otherMatrix) = 0;

	//! add a diagonal (or unit) matrix located at a certain (rowOffset, columnOffset) position
	virtual void AddDiagonalMatrix(Real diagValue, Index numberOfRowsColumns, Index rowOffset = 0, Index columnOffset = 0) = 0;

	//! add (possibly) smaller factor*Matrix to this matrix, transforming the row indices of the submatrix with LTGrows and the column indices with LTGcolumns; 
	//! in case of sparse matrices, only non-zero values are considered for the triplets (row,col,value)
	//! the offsets are with respect to the indices calculated from the LTGrows/columns transformation
	virtual void AddSubmatrix(const Matrix& submatrix, Real factor, const ArrayIndex& LTGrows, const ArrayIndex& LTGcolumns, Index rowOffset = 0, Index columnOffset = 0) = 0;

	//! add sparse triplets to dense or sparse matrix
	virtual void AddSparseTriplets(const SparseTripletVector& otherTriplets) = 0;

	//! add (possibly) smaller factor*Transposed(Matrix) to this matrix, transforming the row indices of the submatrix with LTGrows and the column indices with LTGcolumns; 
	//! in case of sparse matrices, only non-zero values are considered for the triplets (row,col,value)
	//! the offsets are with respect to the indices calculated from the LTGrows/columns transformation
	virtual void AddSubmatrixTransposed(const Matrix& submatrix, Real factor, const ArrayIndex& LTGrows, const ArrayIndex& LTGcolumns, Index rowOffset = 0, Index columnOffset = 0) = 0;

	//! add possibly smaller GeneralMatrix (with same type as *this !) to *this matrix; in case of sparse matrices, only the triplets of GeneralMatrixEigenSparse are added
	virtual void AddSubmatrix(const GeneralMatrix& submatrix, Index rowOffset = 0, Index columnOffset = 0) = 0;

	//! add (possibly) smaller factor*Matrix to this matrix; 
	//! in case of sparse matrices, only non-zero values are considered for the triplets (row,col,value)
	virtual void AddSubmatrixWithFactor(const Matrix& submatrix, Real factor, Index rowOffset = 0, Index columnOffset = 0) = 0;

	//! add column 'vector' at 'column'; used to add a couple of entries during jacobian computation; filters zeros in sparse mode
	virtual void AddColumnVector(Index column, const Vector& vector, Index rowOffset = 0) = 0;

    //! add factor*(vectorAdd-vectorSub) at 'column'; used for numerical jacobians
    virtual void AddColumnVectorDiff(Index column, const Vector& vectorAdd, const Vector& vectorSub, Real factor, Index rowOffset = 0) = 0;

	//! After filling the matrix, it is finalized for further operations (matrix*vector, factorization, ...)
	//! In the dense matrix case, nothing needs to be done; in the sparse matrix case, the elements of the matrix are filled into the sparse matrix
	virtual void FinalizeMatrix() = 0;

	//! factorize matrix (invert, SparseLU, etc.)
	//! bool ignoreRedundantEquations, Index redundantEquationsStart, Real pivotThreshold
	//! return -1 if success, causing index otherwise
    virtual Index FactorizeNew() = 0; // bool ignoreRedundantEquation = false, Index redundantEquationsStart = 0) = 0;

	//! after factorization of matrix (=A), solve provides a solution vector (=x) for A*x = rhs ==> soluation = A^{-1}*rhs
	virtual void Solve(const Vector& rhs, Vector& solution) = 0;

	//! multiply matrix with vector: solution = A*x
	virtual void MultMatrixVector(const Vector& x, Vector& solution) = 0;

	//! multiply matrix with vector and add to solution: solution += A*x
	virtual void MultMatrixVectorAdd(const Vector& x, Vector& solution) = 0;

	//! multiply transposed(matrix) with vector: solution = A^T*x
	virtual void MultMatrixTransposedVector(const Vector& x, Vector& solution) = 0;

	//! return a dense matrix from any other matrix: requires a copy - SLOW!
	virtual ResizableMatrix GetEXUdenseMatrix() const = 0;

	//! the entries that are not zero, as (row, column, value), without a dense copy of a sparse matrix; a position may
	//! come more than once (triplets not yet summed up), its values then add up (#1529)
	virtual void GetSparseEntries(std::vector<Index>& rows, std::vector<Index>& columns, std::vector<Real>& values) const
	{
		ResizableMatrix dense = GetEXUdenseMatrix();
		rows.clear(); columns.clear(); values.clear();
		for (Index i = 0; i < dense.NumberOfRows(); i++)
		{
			for (Index j = 0; j < dense.NumberOfColumns(); j++)
			{
				if (dense(i, j) != 0.) { rows.push_back(i); columns.push_back(j); values.push_back(dense(i, j)); }
			}
		}
	}

	//! function overwritten in derived class to print matrix
	virtual void PrintMatrix(std::ostream& os) const = 0;

	//! ostream for general matrix; for output and for debug purposes
	friend std::ostream& operator<<(std::ostream& os, const GeneralMatrix& matrix) 
	{ 
		matrix.PrintMatrix(os);
		return os; 
	};

};


//! specialization of GeneralMatrix to exudyn dense matrix
class GeneralMatrixEXUdense : public GeneralMatrix
{
private:
    Index useEigenSolverType;                               //!< use Eigen solver
    ResizableMatrix matrix;                                 //!< internal dense matrix storage:
    //! THE TEMPORARIES OF THE FACTORIZATION (#1614): kept with the matrix, so that a repeated factorization of the same
    //! size allocates nothing - which counts for small systems; freed with the matrix, e.g. by
    //! SimulationSettings.cleanUpMemory, which replaces the solver's matrices (SolverLocalData::CleanUpMemory)
    ResizableMatrix inverseTemporary;                       //!< the unit matrix InvertSpecial starts from
    ArrayIndex rowSwapsTemporary;                           //!< the row swaps of InvertSpecial
#ifdef USE_EIGEN_DENSE_SOLVER
    Eigen::FullPivLU<Eigen::MatrixXd> eigenLUfullPivot;     //!< Full Pivot LU factorization using Eigen
    Eigen::PartialPivLU<Eigen::MatrixXd> eigenLU;           //!< LU factorization using Eigen
    static Index constexpr eigenSolverTypeLU = 1;
    static Index constexpr eigenSolverTypeFullPivotLU = 2;
    bool eigenUsesFullPivot;                                //!< set by last call of LU factorization to remember type of solver
#endif
public:
    GeneralMatrixEXUdense() { SetMatrixIsFactorized(false); UseEigenSolverType() = 0; PivotThreshold() = 0.; }

	//! information on storage type
	virtual LinearSolverType GetSystemMatrixType() const override { return (useEigenSolverType == 0) ? LinearSolverType::EXUdense : LinearSolverType::EigenDense; };

	//! get (read) matrix as dense exudyn Matrix; this function should be used rarly, as it disables the compatibility to other matrix formats
	const ResizableMatrix& GetMatrixEXUdense() const { return matrix; }
	//! get (write) matrix as dense exudyn Matrix; also in this case, solvability may be lost; 
	//! this function should be used rarly, as it disables the compatibility to other matrix formats
	//! however, we never know what else is done with the matrix afterwards ...
	ResizableMatrix& GetMatrixEXUdense() { SetMatrixIsFactorized(false); return matrix; }

    //! access function to special solver setting
    const Index& UseEigenSolverType() const { return useEigenSolverType; }
    Index& UseEigenSolverType() { return useEigenSolverType; }

	//helper functions for matrix:
	virtual void SetNumberOfRowsAndColumns(Index numberOfRowsInit, Index numberOfColumnsInit) override
	{
		SetMatrixIsFactorized(false);
		matrix.SetNumberOfRowsAndColumns(numberOfRowsInit, numberOfColumnsInit);
	}

	//! get number of columns
	virtual Index NumberOfRows() const override { return matrix.NumberOfRows(); }
	//! get number of rows
	virtual Index NumberOfColumns() const override { return matrix.NumberOfColumns(); }

	//! set all matrix items to zero (in dense matrix, all entries are set 0, in sparse matrix, the vector of items is erased)
	virtual void SetAllZero() override
	{
		SetMatrixIsFactorized(false);
		matrix.SetAll(0.);
	}
	//! multiply matrix entries with factor
	virtual void MultiplyWithFactor(Real factor) override
	{
		SetMatrixIsFactorized(false);
		matrix *= factor;
	}
	//! set the matrix with a dense matrix
	virtual void SetMatrix(const Matrix& otherMatrix) override
	{
		SetMatrixIsFactorized(false);
		matrix.CopyFrom(otherMatrix);
	}

	//! add a diagonal (or unit) matrix located at a certain (rowOffset, columnOffset) position
	virtual void AddDiagonalMatrix(Real diagValue, Index numberOfRowsColumns, Index rowOffset = 0, Index columnOffset = 0) override
	{
		SetMatrixIsFactorized(false);
		for (Index i = 0; i < numberOfRowsColumns; i++)
		{
			matrix(rowOffset + i, columnOffset + i) += diagValue;
		}
	}

	//! add (possibly) smaller factor*Matrix to this matrix, transforming the row indices of the submatrix with LTGrows and the column indices with LTGcolumns; 
	//! in case of sparse matrices, only non-zero values are considered for the triplets (row,col,value)
	//! the offsets are with respect to the indices calculated from the LTGrows/columns transformation
	virtual void AddSubmatrix(const Matrix& submatrix, Real factor, const ArrayIndex& LTGrows, const ArrayIndex& LTGcolumns, Index rowOffset = 0, Index columnOffset = 0) override
	{
		SetMatrixIsFactorized(false);
		matrix.AddSubmatrix(submatrix, factor, LTGrows, LTGcolumns, rowOffset, columnOffset);
	}

	//! add sparse triplets to dense matrix
	virtual void AddSparseTriplets(const SparseTripletVector& otherTriplets) override
	{
		SetMatrixIsFactorized(false);
		for (const SparseTriplet& triplet : otherTriplets)
		{
			matrix(triplet.row(), triplet.col()) += triplet.value();
		}
	}

	//! add (possibly) smaller factor*Transposed(Matrix) to this matrix, transforming the row indices of the submatrix with LTGrows and the column indices with LTGcolumns; 
	//! in case of sparse matrices, only non-zero values are considered for the triplets (row,col,value)
	//! the offsets are with respect to the indices calculated from the LTGrows/columns transformation
	virtual void AddSubmatrixTransposed(const Matrix& submatrix, Real factor, const ArrayIndex& LTGrows, const ArrayIndex& LTGcolumns, Index rowOffset = 0, Index columnOffset = 0) override
	{
		SetMatrixIsFactorized(false);
		matrix.AddSubmatrixTransposed(submatrix, factor, LTGrows, LTGcolumns, rowOffset, columnOffset);
	}

	//! add (possibly) smaller factor*Matrix to this matrix; 
	//! in case of sparse matrices, only non-zero values are considered for the triplets (row,col,value)
	virtual void AddSubmatrixWithFactor(const Matrix& submatrix, Real factor, Index rowOffset = 0, Index columnOffset = 0) override
	{
		SetMatrixIsFactorized(false);
		matrix.AddSubmatrix(submatrix, rowOffset, columnOffset, factor);
	}

	//! add possibly smaller matrix to this matrix; in case of sparse matrices, only the triplets (row,col,value) are added
	virtual void AddSubmatrix(const GeneralMatrix& submatrix, Index rowOffset = 0, Index columnOffset = 0) override
	{
		CHECKandTHROW((GetSystemMatrixType() == submatrix.GetSystemMatrixType()), "GeneralMatrixEXUdense::AddSubmatrix: invalid SystemMatrixType!");
		SetMatrixIsFactorized(false);
		const GeneralMatrixEXUdense& m = (const GeneralMatrixEXUdense&)submatrix;
		matrix.AddSubmatrix(m.GetMatrixEXUdense(), rowOffset, columnOffset);
	}


	//! add column 'vector' at 'column'; used to add a couple of entries during jacobian computation; filters zeros in sparse mode
	virtual void AddColumnVector(Index column, const Vector& vector, Index rowOffset = 0) override
	{
        matrix.AddColumnVector(column, vector, rowOffset);
		//if (!rowOffset)
		//{
		//	for (Index i = 0; i < vec.NumberOfItems(); i++) //i = row
		//	{
		//		matrix(i, column) += vec[i];
		//	}
		//}
		//else
		//{
		//	for (Index i = 0; i < vec.NumberOfItems(); i++) //i = row
		//	{
		//		matrix(i + rowOffset, column) += vec[i];
		//	}
		//}
	}

    //! add factor*(vectorAdd-vectorSub) at 'column'; used for numerical jacobians
    virtual void AddColumnVectorDiff(Index column, const Vector& vectorAdd, const Vector& vectorSub, Real factor, Index rowOffset = 0) override
    {
            matrix.AddColumnVectorDiff(column, vectorAdd, vectorSub, factor, rowOffset);
    }

	//! After filling the matrix, it is finalized for further operations (matrix*vector, factorization, ...)
	virtual void FinalizeMatrix() override 
	{
		SetMatrixIsFactorized(false);
	}

	//! factorize matrix (invert, SparseLU, etc.);
	//! return -1 if success, causing index otherwise
    virtual Index FactorizeNew() override; //removed 2023-06-11: switched to Eigen:FullPivLU; bool ignoreRedundantEquation = false, Index redundantEquationsStart = 0);

	//! multiply matrix with vector: solution = A*x
	virtual void MultMatrixVector(const Vector& x, Vector& solution) override
	{
		if (IsMatrixIsFactorized()) { SysError("GeneralMatrixEXUdense::MultMatrixVector(...): matrix is already factorized ==> use Solve(...)!"); }
		EXUmath::MultMatrixVector(matrix, x, solution);
	}

	//! multiply matrix with vector and add to solution: solution += A*x
	virtual void MultMatrixVectorAdd(const Vector& x, Vector& solution) override
	{
		if (IsMatrixIsFactorized()) { SysError("GeneralMatrixEXUdense::MultMatrixVectorAdd(...): matrix is already factorized ==> use Solve(...)!"); }
		EXUmath::MultMatrixVectorAdd(matrix, x, solution);
	}

	//! multiply transposed(matrix) with vector: solution = A^T*x
	virtual void MultMatrixTransposedVector(const Vector& x, Vector& solution) override
	{
		if (IsMatrixIsFactorized()) { SysError("GeneralMatrixEXUdense::MultMatrixTransposedVector(...): matrix is already factorized ==> use Solve(...)!"); }
		EXUmath::MultMatrixTransposedVector(matrix, x, solution);
	}

	//!after factorization of matrix (=A), solve provides a solution vector (=x) for A*x = rhs ==> soluation = A^{-1}*rhs
    virtual void Solve(const Vector& rhs, Vector& solution) override;

	//! return a dense matrix from any other matrix: requires a copy - SLOW!
	virtual ResizableMatrix GetEXUdenseMatrix() const override
	{
		return matrix;
	}

	//! the entries that are not zero, as (row, column, value), read from the matrix without a copy (#3287)
	virtual void GetSparseEntries(std::vector<Index>& rows, std::vector<Index>& columns, std::vector<Real>& values) const override
	{
		rows.clear(); columns.clear(); values.clear();
		for (Index i = 0; i < matrix.NumberOfRows(); i++)
		{
			for (Index j = 0; j < matrix.NumberOfColumns(); j++)
			{
				if (matrix(i, j) != 0.) { rows.push_back(i); columns.push_back(j); values.push_back(matrix(i, j)); }
			}
		}
	}

	//! function to print matrix
	virtual void PrintMatrix(std::ostream& os) const override
	{
		os << matrix;
	}
};

//! specialization of GeneralMatrix to Eigen sparse matrix
//! there are three stages: 
//! 1) The matrix is defined by Eigen Triplets; the triplets might contain duplicates of entries, e.g. item (2,3) might be filled twice
//! 2) The EigenSparseMatrix is built from the triplets; it can be used e.g. to perform matrix-vector multiplication (MultMatrixVector) (matrixBuiltFromTriplets = true)
//! 3) The EigenSparseMatrix is solved (Factorize(...) ) with the 'solver' and can be used to solve with a rhs (matrixIsFactorized = true)
#ifdef USE_EIGEN_SPARSE_SOLVER
class GeneralMatrixEigenSparse : public GeneralMatrix
{
private:
	bool isSymmetric;       //!< mode to assume symmetric matrices with faster solver
	bool matrixBuiltFromTriplets;	//!< flag is set true as soon as the matrix is built from triplets; false, as soon as the triplets are modified
	Index numberOfRows;				//!< as the triplet structure does not provide this information, it must be stored separately
	Index numberOfColumns;			//!< as the triplet structure does not provide this information, it must be stored separately

	std::vector<int> analyzedOuterIndex; //!< the column starts of the matrix whose pattern SparseLU analyzed last; empty: none (#3855)
	std::vector<int> analyzedInnerIndex; //!< the row indices of that matrix (#3855)
	bool reuseAnalyzedPattern;      //!< True: SparseLU keeps its analysis while the pattern of the matrix is the same (#3855)
	bool usePardiso;                //!< true: factorization and solve by MKL PARDISO, LinearSolverType::PardisoMKL (#3431)
	bool pardisoFallenBack;         //!< true: PARDISO failed, SparseLU is used until the solver is initialized again (#3431)
	bool pardisoMatrixBySparseLU;   //!< true: the current matrix fell back to SparseLU, the next one goes to PARDISO (#3538)
	Index pardisoMatrixFallbacks;   //!< the matrices that fell back to SparseLU since UsePardiso (#3538)
	bool pardisoCheckNextSolve;     //!< true: the next Solve checks the residual of PARDISO (#3431)
	Index pardisoFactorizations;    //!< factorizations by PARDISO since its last analysis (#3431)
	std::shared_ptr<PardisoSolver> pardisoSolver; //!< created at the first factorization with PARDISO (#3431)
	std::shared_ptr<SparseLUParallel> solverParallel; //!< SparseLU with nested dissection, special.solver.eigenSparse.parallelSubstitution (#3432)
	const LinearSolverSettings* linearSolverSettings = nullptr; //!< the settings of the solve, set by the solver; nullptr: the defaults (#3633)
	const Parallel* parallelSettings = nullptr; //!< the same for simulationSettings.parallel (#3633)
	bool parallelSubstitutionActive = false; //!< the last factorization is the one of solverParallel (#3432)
	Real dropThreshold = 0.;        //!< relative threshold of FinalizeMatrix for entries left out, 0: none (#3448)
	ResizableVector rowMaximum;     //!< the largest magnitude per row, for dropThreshold (#3448)
	ResizableVector columnMaximum;  //!< the largest magnitude per column, for dropThreshold (#3448)
	//data for Eigen sparse matrix storage:
#ifdef USE_EIGEN_SPARSE_SOLVER
	EigenSparseMatrix matrix;	 //this is the sparse matrix built from triplets
	SparseTripletVector triplets; //this contains a redundant set of matrix entries
	SparseLURows<Eigen::COLAMDOrdering<int> >   solver; //this is the solver for the matrix: Eigen's SparseLU, solved by the rows of its factors (#3441)
#ifdef USE_SYMMETRIC_SOLVER
	Eigen::SimplicialLDLT<Eigen::SparseMatrix<Real>, 1>   solverSymmetric; //this is the symmetric solver for the matrix
	//Eigen::SimplicialLLT<Eigen::SparseMatrix<Real>, 0>   solverSymmetric; //this is the symmetric solver for the matrix
#else
	Eigen::SparseLU<Eigen::SparseMatrix<Real>, Eigen::COLAMDOrdering<int> >   solverSymmetric; //replacement, for consistent functionality
#endif

#endif

public:
	GeneralMatrixEigenSparse() 
	{ 
        SetMatrixIsFactorized(false);
        PivotThreshold() = 0.;

        isSymmetric = false;
		SetMatrixBuiltFromTriplets(false);
		numberOfRows = 0;
		numberOfColumns = 0;
		reuseAnalyzedPattern = false;
		usePardiso = false;
		pardisoFallenBack = false;
		pardisoMatrixBySparseLU = false;
		pardisoMatrixFallbacks = 0;
		pardisoCheckNextSolve = false;
		pardisoFactorizations = 0;
	}

	//! information on storage type
	virtual LinearSolverType GetSystemMatrixType() const override 
	{
		if (!isSymmetric) { return LinearSolverType::EigenSparse; }
		else { return LinearSolverType::EigenSparseSymmetric; }
	};

	//! flag which help to check if invalid matrix operations are performed:
	virtual void SetMatrixBuiltFromTriplets(bool flag = true) { matrixBuiltFromTriplets = flag; }
	virtual bool IsMatrixBuiltFromTriplets() const { return matrixBuiltFromTriplets; }

	//! flag to check if is symmetric:
	virtual void AssumeSymmetric(bool flag = true) override 
	{ 
#if !defined(USE_SYMMETRIC_SOLVER)
		CHECKandTHROW(flag == false, "LinearSolver::EigenSparseSymmetric: (yet) not available; use EigenSparse");
#endif
		isSymmetric = flag; 
	}
	virtual bool IsSymmetric() const override { return isSymmetric; }

	//! keep the analysis of SparseLU while the pattern is the same; as the analysis depends on the pattern only, the factors are the same (#3855)
	virtual void SetReuseAnalyzedPattern(bool flag) override { reuseAnalyzedPattern = flag; ForgetAnalyzedPattern(); }
	virtual void SetDropThreshold(Real threshold) override { dropThreshold = threshold; }
	//! the settings read at each factorization and solve, so that a change during the simulation acts; they must live
	//! while the matrix is factorized or solved; nullptr: the defaults (#3633)
	void SetSettings(const LinearSolverSettings* linearSolver, const Parallel* parallel) { linearSolverSettings = linearSolver; parallelSettings = parallel; }
	virtual void SetStructuralGroups(const std::vector<std::vector<int>>& groups) override;
	virtual bool GetReuseAnalyzedPattern() const override { return reuseAnalyzedPattern; }

	//! factorize and solve with MKL PARDISO instead of SparseLU (LinearSolverType::PardisoMKL); resets a fallback (#3431)
	void UsePardiso(bool flag) { usePardiso = flag; pardisoFallenBack = false; pardisoMatrixBySparseLU = false; pardisoMatrixFallbacks = 0; pardisoCheckNextSolve = false; pardisoFactorizations = 0; }
	//! true if PARDISO factorizes and solves; false for SparseLU, also after a fallback (#3431)
	bool PardisoActive() const { return usePardiso && !pardisoFallenBack && !isSymmetric; }

	//! get (read) matrix as dense exudyn Matrix
	const SparseTripletVector& GetSparseTriplets() const { return triplets; }

	//! get (write) matrix as dense exudyn Matrix; also in this case, solvability may be lost; sparse matrix is invalid
	//! however, we never know what else is done with the matrix afterwards ...
	SparseTripletVector& GetSparseTriplets() { 
		SetMatrixIsFactorized(false); 
		SetMatrixBuiltFromTriplets(false);  
		return triplets; 
	}

	//helper functions for matrix:
	virtual void SetNumberOfRowsAndColumns(Index numberOfRowsInit, Index numberOfColumnsInit) override
	{
		SetMatrixIsFactorized(false);
		SetMatrixBuiltFromTriplets(false);

		numberOfRows = numberOfRowsInit;
		numberOfColumns = numberOfColumnsInit;
	}

	//! get number of columns
	virtual Index NumberOfRows() const override { return numberOfRows; }
	//! get number of rows
	virtual Index NumberOfColumns() const override { return numberOfColumns; }

	//! set all matrix items to zero (in dense matrix, all entries are set 0, in sparse matrix, the vector of items is erased)
	virtual void SetAllZero() override;

	//! reset matrices and free memory
	virtual void Reset();

	//! multiply either triplets or matrix entries with factor
	virtual void MultiplyWithFactor(Real factor) override;
	
	//! set the matrix with a dense matrix; do not use this function for computational tasks, as it will drop performance significantly
	virtual void SetMatrix(const Matrix& otherMatrix) override;

	//! add a diagonal (or unit) matrix located at a certain (rowOffset, columnOffset) position
	virtual void AddDiagonalMatrix(Real diagValue, Index numberOfRowsColumns, Index rowOffset = 0, Index columnOffset = 0) override;

	//! add (possibly) smaller factor*Matrix to this matrix, transforming the row indices of the submatrix with LTGrows and the column indices with LTGcolumns; 
	//! in case of sparse matrices, only non-zero values are considered for the triplets (row,col,value)
	//! the offsets are with respect to the indices calculated from the LTGrows/columns transformation
	virtual void AddSubmatrix(const Matrix& submatrix, Real factor, const ArrayIndex& LTGrows, const ArrayIndex& LTGcolumns, Index rowOffset = 0, Index columnOffset = 0) override;

	//! add sparse triplets to sparse matrix
	virtual void AddSparseTriplets(const SparseTripletVector& otherTriplets) override;

	//! add (possibly) smaller factor*Transposed(Matrix) to this matrix, transforming the row indices of the submatrix with LTGrows and the column indices with LTGcolumns; 
	//! in case of sparse matrices, only non-zero values are considered for the triplets (row,col,value)
	//! the offsets are with respect to the indices calculated from the LTGrows/columns transformation
	virtual void AddSubmatrixTransposed(const Matrix& submatrix, Real factor, const ArrayIndex& LTGrows, const ArrayIndex& LTGcolumns, Index rowOffset = 0, Index columnOffset = 0) override;

	//! add (possibly) smaller factor*Matrix to this matrix; 
	//! in case of sparse matrices, only non-zero values are considered for the triplets (row,col,value)
	virtual void AddSubmatrixWithFactor(const Matrix& submatrix, Real factor, Index rowOffset = 0, Index columnOffset = 0) override;

	//! add possibly GeneralMatrix to this matrix; in case of sparse matrices, only the triplets (row,col,value) are added
	//! matrix types of submatrix and *this must be same
	//! operations must be both in triplet mode!
	virtual void AddSubmatrix(const GeneralMatrix& submatrix, Index rowOffset = 0, Index columnOffset = 0) override;

	//! add column vector 'vec' at 'column'; used to add a couple of entries during jacobian computation; filters zeros in sparse mode
	virtual void AddColumnVector(Index column, const Vector& vec, Index rowOffset = 0) override;

    //! add factor*(vectorAdd-vectorSub) at 'column'; used for numerical jacobians
    virtual void AddColumnVectorDiff(Index column, const Vector& vectorAdd, const Vector& vectorSub, Real factor, Index rowOffset = 0) override;
    
    //! After filling the matrix, it is finalized for further operations (matrix*vector, factorization, ...)
	virtual void FinalizeMatrix() override;
	//! the entries left out by dropThreshold, called by FinalizeMatrix (#3448)
	void DropSmallEntries();

	//! factorize matrix (invert, SparseLU, etc.);
	//! return -1 if success, causing index otherwise
    virtual Index FactorizeNew() override; // bool ignoreRedundantEquation = false, Index redundantEquationsStart = 0);

private:
	//! true if the compressed matrix has the pattern SparseLU analyzed last (#3855)
	bool PatternIsAnalyzed() const;
	//! the next factorization analyzes the pattern again (#3855)
	void ForgetAnalyzedPattern() { analyzedOuterIndex.clear(); analyzedInnerIndex.clear(); }
	//! factorize with PARDISO; true on success, false after a fallback to SparseLU (#3431)
	bool FactorizePardiso();
	//! switch to SparseLU for the current matrix, or after linearSolver.pardiso.maximumFallbacks for the rest of the simulation,
	//! with a warning, or raise if linearSolver.pardiso.fallback is False (#3431, #3538)
	void PardisoFallBack(const std::string& reason);
public:

	//! multiply matrix with vector: solution = A*x
	//! this leads to memory allocation in case that the matrix is built from triplets
	virtual void MultMatrixVector(const Vector& x, Vector& solution) override;

	//! multiply matrix with vector and add to solution: solution += A*x
	//! this leads to memory allocation in case that the matrix is built from triplets
	virtual void MultMatrixVectorAdd(const Vector& x, Vector& solution) override;

	//! multiply transposed(matrix) with vector: solution = A^T*x
	//! this leads to memory allocation in case that the matrix is built from triplets
	virtual void MultMatrixTransposedVector(const Vector& x, Vector& solution) override;

	//! after factorization of matrix (=A), solve provides a solution vector (=x) for A*x = rhs ==> soluation = A^{-1}*rhs
	virtual void Solve(const Vector& rhs, Vector& solution) override;

	//! return a dense matrix from any other matrix: requires a copy - SLOW!
	virtual ResizableMatrix GetEXUdenseMatrix() const override;

	//! the entries of the built matrix, or the triplets before it is built (#1529)
	virtual void GetSparseEntries(std::vector<Index>& rows, std::vector<Index>& columns, std::vector<Real>& values) const override;

	//! function to print matrix
	virtual void PrintMatrix(std::ostream& os) const override
	{
		os << GetEXUdenseMatrix();
	}
};

#else
class GeneralMatrixEigenSparse : public GeneralMatrixEXUdense
{
public:
	GeneralMatrixEigenSparse() { CHECKandTHROWstring("GeneralMatrixEigenSparse:: called when Eigen was deactivated!"); }

	//! information on storage type
	virtual LinearSolverType GetSystemMatrixType() const { return LinearSolverType::EigenSparse; };
	void UsePardiso(bool flag) {}

};

#endif

#endif //include once
