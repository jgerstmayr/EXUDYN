/** ***********************************************************************************************
* @class        TemporaryComputationData
* @brief		includes temporary storage data for efficient computation
* @details		Details: 
*
* @author		Gerstmayr Johannes (Original implementation / Maintainer / Prompting)
* @AI-use		Modified by Anthropic Claude Code
* @date			2021-11-01 (generated)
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
#ifndef TEMPORARYCOMPUTATIONDATA__H
#define TEMPORARYCOMPUTATIONDATA__H

#include "Main/MarkerData.h"

//! @brief class for temporary data during computation (time integration, static solver, etc.)
//! use multiple instances for parallelization
//! only contains resizable data structures for reuse in different objects
class TemporaryComputationData
{
public:
	//ResizableMatrix localMass;          //!< body mass matrix
	EXUmath::MatrixContainer massMatrix; //!< DENSE: body mass matrix, SPARSE: (linked) system mass matrix
	EXUmath::MatrixContainer massMatrixLocal; //!< the mass matrix of one body for M q_tt in the residual (#3500)
	ArrayIndex globalToLocalODE2;			//!< the local index of a global ODE2 coordinate, -1 elsewhere; for the triplets of massMatrixLocal (#3500)
	ResizableVector localODE2LHS;       //!< body ODE2LHS vector
	ResizableVector localODE1RHS;       //!< body ODE1LHS vector
	ResizableVector localAE;			//!< object (local) algebraic equations evaluation

	ResizableMatrix localJacobian;      //!< local (object)-jacobian during numerical/automatic differentiation
	ResizableMatrix localJacobianODE1;  //!< the block of the local Jacobian of the ODE2 rows by the ODE1 coordinates (#3201)
	ResizableMatrix localJacobianODE2;  //!< the numerical block of the local Jacobian of the ODE1 rows by the ODE2 coordinates and velocities (#3201)

	JacobianTemp jacobianTemp;          //!< additional temporary data needed for jacobian computation
	//ResizableVector jacobianForce;      //!< for computation of jacobian derivative
	EXUmath::MatrixContainer jacobianODE2Container;  //!< DENSE: local object jacobian matrix, SPARSE: (linked) system jacobian

	ResizableVector generalizedLoad;    //!< generalized load vector added to ODE2 right-hand-side
	ResizableMatrix tempMatrix;         //!< a temporary matrix of a single computation (the contact of ANCF cables, GeneralContact)
	ResizableMatrix tempMatrix2;        //!< a second temporary matrix of a single computation
	ResizableMatrix localJacobianAE_ODE1;//!< local constraint Jacobian (w.r.t. ODE2 part) during constraint jacobian computation
	ResizableMatrix localJacobianAE_ODE2;    //!< local constraint Jacobian (w.r.t. ODE2 part) during constraint jacobian computation
	ResizableMatrix localJacobianAE_ODE2_t;  //!< local constraint Jacobian (w.r.t. ODE2_t part) during constraint jacobian computation
	ResizableMatrix localJacobianAE_ODE2radial; //!< the part of C_q along the Euler parameters (#3201), for the rows of the equations only - the reaction forces have no such part; 0 x 0 if none
	ResizableMatrix localJacobianAE_AE; //!< local constraint Jacobian w.r.t. algebraic variables; during constraint jacobian computation
	//ResizableMatrix localJacobianODE2;  //!< local (object) Jacobian during jacobian computation

	ResizableVector numericalJacobianf0;	//!< temporary vector for numerical differentiation
	ResizableVector numericalJacobianf1;	//!< temporary vector for numerical differentiation

    ArrayIndex tempIndex;					//!< for PostNewton ltg rebuild; e.g. for local to global coordinate mapping; JacobianODE2Loads
    ArrayIndex tempIndex2;					//!< for JacobianODE2Loads
	ArrayIndex tempIndex3;					//!< for JacobianODE2Loads
	ArrayIndex tempIndex4;					//!< for ComputeODE2SingleLoad, multi-object markers
	ArrayIndex tempIndex5;					//!< for JacobianODE1Loads: the ODE1 rows of a load
	EXUmath::SparseVector sparseVector;		//!< used for temporary assembly of ode2RHS, contact, etc.
	EXUmath::SparseVector sparseVectorLoads;	//!< the loads of a thread, kept apart from the objects (#3494)
	EXUmath::SparseVector sparseVectorReactions; //!< the reaction forces C_q^T lambda of a thread (#3494)
	EXUmath::SparseVector sparseVectorAE;	//!< the algebraic equations of a thread (#3494)

	//these sparsetriplets are either filled directly or as a buffer, if the regular section in the global sparse matrix is full
	SparseTripletVector sparseTriplets;		//!< used for temporary assembly of jacobian, mass matrix, etc.
	ArrayIndex deferredObjects;				//!< the objects a thread leaves to the serial part, e.g. of the Jacobians (#3201)
	ArrayIndex nodeLtgAE;					//!< the AE coordinates of a node with algebraic equations, as a local-to-global list (#3201)
	ArrayIndex nodeLtgODE2;					//!< the ODE2 coordinates of that node (#3201)

	MarkerDataStructure markerDataStructure;
	MarkerTemp markerTemp[2];				//!< the two markers of a connector on the new path (#2745)
	Real postNewtonError;    //!< the error of the discontinuous iteration (PostNewtonStep), per thread
	Real postNewtonStepSize; //!< the step size the discontinuous iteration recommends (PostNewtonStep), per thread
	bool postNewtonJacobianUpdate; //!< an object of the discontinuous iteration requested a Jacobian update (PostNewtonFlags::UpdateJacobian, #3574), per thread
};

//! array of temporary data used for parallelized (multithreaded) computations
class TemporaryComputationDataArray
{
private:
	ResizableArray<TemporaryComputationData*> data;

public:
	//! default constructor: 1 TemporaryComputationData for serial computation
	TemporaryComputationDataArray()
	{
		SetNumberOfItems(1); //this is the default value for serial computation
	}
	~TemporaryComputationDataArray()
	{
		EraseData();
	}

	TemporaryComputationData** begin() const { return data.begin(); }   //!< C++11 std::begin() for iterators
	TemporaryComputationData** end() const { return data.end(); }		//!< C++11 std::end() for iterators

	void EraseData()
	{
		for (Index i = 0; i < data.NumberOfItems(); i++)
		{
			delete data[i];
		}
		data.Flush();
	}

	//! obtain number of available data items
	Index NumberOfItems() const { return data.NumberOfItems(); }

	//! set new size, taking care of allocating/deallocating TemporaryComputationData
	void SetNumberOfItems(Index size)
	{
		if (size != data.NumberOfItems()) //only changed if new size requested! may be called often
		{
			CHECKandTHROW(size > 0, "TemporaryComputationDataArray::SetNumberOfItems: size must be always > 0");
			if (data.NumberOfItems()) { EraseData(); }
			data.SetNumberOfItems(size);
			for (Index i = 0; i < data.NumberOfItems(); i++)
			{
				data[i] = new TemporaryComputationData();
			}
		}
	}

	//! get write access to TemporaryComputationData with certain index
	TemporaryComputationData& operator[] (Index i)
	{
		CHECKandTHROW((i >= 0) && (i < data.NumberOfItems()), "TemporaryComputationDataArray::operator[]: index out of range");

		return *data[i];
	}

	//! get read access to TemporaryComputationData with certain index
	const TemporaryComputationData& operator[] (Index i) const
	{
		CHECKandTHROW((i >= 0) && (i < data.NumberOfItems()), "TemporaryComputationDataArray::operator[] const : index out of range");

		return *data[i];
	}

	////! call this at beginning of computation function; clears all sparseTriplets
	//void ClearSparseMatrices(Index nThreads)
	//{
	//	SetNumberOfItems(nThreads); //only affected if changed; will be moved to CSystem!

	//	for (auto item : data) 
	//	{ 
	//		item->sparseTriplets.SetNumberOfItems(0); 
	//	}

	//}
};


#endif
