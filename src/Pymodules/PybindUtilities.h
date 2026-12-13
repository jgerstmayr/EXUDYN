/** ***********************************************************************************************
* @file			PybindUtilities.h
* @brief		This file contains helper functions and utilities for pybind11 integration
* @details		Details:
* 				- Helper functions for manipulating arrays, vectors, etc.
*
* @author		Gerstmayr Johannes (Original implementation / Maintainer / Prompting)
* @AI-use		Modified by Anthropic Claude Code
* @date			2019-04-24 (created)
* @copyright	This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
* @note			Bug reports, support and further information:
* 				- email: johannes.gerstmayr@uibk.ac.at
* 				- weblink: https://github.com/jgerstmayr/EXUDYN
* 				
*
************************************************************************************************ */
#ifndef PYBINDUTILITIES__H
#define PYBINDUTILITIES__H

#include "Linalg/MatrixContainer.h"	
#include "System/ItemIndices.h"	
//#include "Pymodules/PyMatrixVector.h"
#include "Utilities/ExceptionsTemplates.h"
#include "Pymodules/PyConversion.h"  //FromPython / ToPython

#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <pybind11/stl_bind.h>
//#include <pybind11/operators.h>
#include <pybind11/numpy.h>			//interface to numpy
//#include <pybind11/cast.h>		//
#include <pybind11/functional.h>    //not sure if this is needed, but for safety as functions are converted here as well; for function handling ... otherwise gives a python error (no compilation error in C++ !)

//typedef py::array_t<Real> PyNumpyArray; //PyNumpyArray is used at some places to avoid include of pybind

namespace py = pybind11;            //! namespace 'py' used throughout in code

class ExudynConfig;                 //! declared for the two functions at the end; see Main/Config.h

//! Exudyn python utilities namespace
namespace EPyUtils {
	//! a read-only numpy array of the dimensions that views row-wise data without copying it; valid as long as the
	//! memory is. Made with the numpy C interface directly: py::array_t costs several times more, which matters for the
	//! small vectors of a user function (#3008, #3010)
	inline py::object NumpyView(const Real* data, Index numberOfDimensions, const Py_intptr_t* dimensions)
	{
		auto& api = py::detail::npy_api::get();
		PyObject* descr = api.PyArray_DescrFromType_(py::detail::npy_api::NPY_DOUBLE_); //stolen by PyArray_NewFromDescr_
		PyObject* array = api.PyArray_NewFromDescr_(api.PyArray_Type_, descr, (int)numberOfDimensions, dimensions, nullptr,
			const_cast<Real*>(data), py::detail::npy_api::NPY_ARRAY_C_CONTIGUOUS_ | py::detail::npy_api::NPY_ARRAY_ALIGNED_,
			nullptr); //without NPY_ARRAY_WRITEABLE_: read-only; no base: the memory is not owned
		if (!array) { throw py::error_already_set(); }
		return py::reinterpret_steal<py::object>(array);
	}

	//! a read-only numpy array of the dimensions that views data of the Python object owner, which it keeps alive: the
	//! parts of exu.HT and exu.Twist (#3184)
	inline py::object NumpyViewOf(const Real* data, Index numberOfDimensions, const Py_intptr_t* dimensions, const py::handle& owner)
	{
		py::object array = NumpyView(data, numberOfDimensions, dimensions);
		if (py::detail::npy_api::get().PyArray_SetBaseObject_(array.ptr(), owner.inc_ref().ptr()) != 0) { throw py::error_already_set(); }
		return array;
	}

	//! a read-only 1D numpy array that views data (#3008)
	inline py::object ToNumpyView(const Real* data, Index numberOfItems)
	{
		Py_intptr_t dimensions[1] = { (Py_intptr_t)numberOfItems };
		return NumpyView(data, 1, dimensions);
	}

	//! a read-only 2D numpy array of rows x columns that views row-wise data (#3011)
	inline py::object ToNumpyView(const Real* data, Index rows, Index columns)
	{
		Py_intptr_t dimensions[2] = { (Py_intptr_t)rows, (Py_intptr_t)columns };
		return NumpyView(data, 2, dimensions);
	}

	//! copy a vector returned by Python - a 1D numpy array in one pass, a list or tuple item by item (#3008)
	inline void CopyFromPython(const py::handle& object, std::vector<Real>& vector)
	{
		if (py::isinstance<py::array>(object))
		{
			auto array = py::array_t<Real, py::array::c_style | py::array::forcecast>::ensure(object);
			if (array && array.ndim() == 1)
			{
				vector.assign(array.data(), array.data() + array.size());
				return;
			}
		}
		vector = py::cast<std::vector<Real>>(object);
	}

	//! copy a vector returned by Python into an Exudyn vector, which keeps its memory when it has the size (#3008)
	template<class TVector>
	inline void CopyFromPython(const py::handle& object, TVector& vector)
	{
		if (py::isinstance<py::array>(object))
		{
			auto array = py::array_t<Real, py::array::c_style | py::array::forcecast>::ensure(object);
			if (array && array.ndim() == 1)
			{
				vector.SetNumberOfItems((Index)array.size());
				std::copy(array.data(), array.data() + array.size(), vector.begin());
				return;
			}
		}
		if (py::isinstance<py::list>(object) || py::isinstance<py::tuple>(object))
		{
			py::sequence sequence = py::reinterpret_borrow<py::sequence>(object);
			vector.SetNumberOfItems((Index)sequence.size());
			Index i = 0;
			for (const auto& item : sequence) { vector[i++] = py::cast<Real>(item); }
			return;
		}
		vector.CopyFrom(py::cast<std::vector<Real>>(object));
	}
 


	//! function to check if a specific item exists (but type is not checked) in the dictionary
	inline bool DictItemExists(const py::dict& d, const char* itemName)
	{
		if (d.contains(itemName)) { return true; }
		return false;
	}

	//! return true, if dictionary contains item 'itemName' with valid string
	inline bool DictItemIsValidString(const py::dict& d, const char* itemName)
	{
		if (d.contains(itemName))
		{
			py::object other = d[itemName]; //this is necessary to make isinstance work
			if (py::isinstance<py::str>(other))
			{
				return true; //yes, item is a string
			}
		}
		return false;
	}

	//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	inline bool IsPyTypeString(const py::object& pyObject)
	{
		return py::isinstance<py::str>(pyObject);
	}

	inline bool IsPyTypeReal(const py::object& pyObject)
	{
		return py::isinstance<py::float_>(pyObject);
	}

	//! check if python type is any kind of integer; np.array uses int32_t, while standard lists use int_ types
	inline bool IsPyTypeInteger(const py::object& pyObject)
	{
		return //py::isinstance<std::int64_t>(pyObject) || //may be needed by other compilers?
			//py::isinstance<std::int8_t>(pyObject) ||
			//py::isinstance<std::int16_t>(pyObject) ||
			py::isinstance<std::int32_t>(pyObject) ||
			//py::isinstance<std::int64_t>(pyObject) ||
			//py::isinstance<std::intptr_t>(pyObject) ||
			//py::isinstance<std::int_fast32_t>(pyObject) ||
			py::isinstance<py::int_>(pyObject);
	}

	inline bool IsPyTypeScalar(const py::object& pyObject)
	{
		return IsPyTypeReal(pyObject) || IsPyTypeInteger(pyObject);
	}

	//! return true if is list or numpy array
	inline bool IsPyTypeListOrArray(const py::object& pyObject)
	{
		return (py::isinstance<py::list>(pyObject) || py::isinstance<py::array>(pyObject));
	}


	


	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

	//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//! cast py::object to std::function; accept also zero
	template<typename STDfunction>
	STDfunction GetSTDfunction(const py::object& function, const char* info="GetSTDfunction")
	{
		if (py::isinstance<py::int_>(function))
		{
			Index num = py::cast<py::int_>(function);
			if (num != 0)
			{
				CHECKandTHROWstring( (STDstring(info)+": parameter must be either a Python function or 0 but received: "+EXUstd::ToString(function)).c_str() , ExudynTypeError);
			}
			else
			{
				return 0;
			}
		}
		else if (py::isinstance<py::function>(function))

		{
			return py::cast<STDfunction>(function);
		}
		else
		{
			CHECKandTHROWstring((STDstring(info) + ": parameter must be either a Python function or 0 but received '" + EXUstd::ToString(function)+"'").c_str(), ExudynTypeError);
		}
	}

	//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++


	//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//! Set a general sized Matrix from a py::object safely and return false (if failed) and true if value has been set
	inline bool SetMatrixSafely(const py::object& value, Matrix& destination)
	{
		if (py::isinstance<py::list>(value))
		{
			std::vector<py::object> stdlist = py::cast<std::vector<py::object>>(value); //! # read out dictionary and cast to C++ type
			Index rows = (Index)stdlist.size();
			Index columns;
			for (Index i = 0; i < rows; i++)
			{
				if (py::isinstance<py::list>(stdlist[i]) || py::isinstance<py::array>(stdlist[i]))
				{
					std::vector<Real> rowVector = py::cast<std::vector<Real>>(stdlist[i]);
					if (i == 0) 
					{ 
						columns = (Index)rowVector.size();
						destination.SetNumberOfRowsAndColumns(rows, columns);
					}
					if ((Index)rowVector.size() == columns)
					{
						for (Index j = 0; j < columns; j++)
						{
							destination(i, j) = rowVector[j];
						}
					}
					else
					{
						PyError("Matrix size mismatch: expected " + EXUstd::ToString(columns) + " columns in row " + EXUstd::ToString(i) + '!', PyErrorType::valueError);
					}
				}
				else
				{
					PyError("Matrix in illegal format!", PyErrorType::typeError);
				}
			}
			return true;
		}
		else if (py::isinstance<py::array>(value))
		{
			std::vector<py::object> stdlist = py::cast<std::vector<py::object>>(value); //! # read out dictionary and cast to C++ type
			Index rows = (Index)stdlist.size();
			Index columns;
			for (Index i = 0; i < rows; i++)
			{
				std::vector<Real> rowVector = py::cast<std::vector<Real>>(stdlist[i]);
				if (i == 0) 
				{ 
					columns = (Index)rowVector.size(); 
					destination.SetNumberOfRowsAndColumns(rows, columns);
				}
				if ((Index)rowVector.size() == columns)
				{
					for (Index j = 0; j < columns; j++)
					{
						destination(i, j) = rowVector[j];
					}
				}
				else
				{
					PyError("Matrix size mismatch: expected " + EXUstd::ToString(columns) + " columns in row " + EXUstd::ToString(i) + '!', PyErrorType::valueError);
				}
			}
			return true;
		}
		PyError(STDstring("failed to convert to Matrix: " + py::cast<std::string>(value)), PyErrorType::typeError);
		return false;
	}

	//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//! convert pyObject as list of lists, list of arrays or 2D numpy array into destArray; works for SlimVector and SlimArray
	//! Titem can be Real or Index
	template<class TArray, class Titem>
	inline bool SetListOfArraysSafely(const py::object& pyObject, ResizableArray<TArray>& destArray)
	{
		TArray test;
		Index columns = test.NumberOfItems();
		if (py::isinstance<py::list>(pyObject))
		{
			std::vector<py::object> stdlist = py::cast<std::vector<py::object>>(pyObject); //! # read out dictionary and cast to C++ type
			Index rows = (Index)stdlist.size();
			destArray.SetNumberOfItems(rows);
			for (Index i = 0; i < rows; i++)
			{
				if (py::isinstance<py::list>(stdlist[i]) || py::isinstance<py::array>(stdlist[i]))
				{
					std::vector<Titem> rowVector = py::cast<std::vector<Titem>>(stdlist[i]);
					if ((Index)rowVector.size() == columns)
					{
						for (Index j = 0; j < columns; j++)
						{
							destArray[i][j] = rowVector[j];
						}
					}
					else
					{
						PyError("List of arrays size mismatch: expected " + EXUstd::ToString(columns) + " columns in row " + EXUstd::ToString(i) + '!', PyErrorType::valueError);
					}
				}
				else
				{
					PyError("List of arrays with illegal format!", PyErrorType::typeError);
				}
			}
			return true;
		}
		else if (py::isinstance<py::array>(pyObject))
		{
			std::vector<py::object> stdlist = py::cast<std::vector<py::object>>(pyObject); //! # read out dictionary and cast to C++ type
			Index rows = (Index)stdlist.size();
			destArray.SetNumberOfItems(rows);
			for (Index i = 0; i < rows; i++)
			{
				std::vector<Titem> rowVector = py::cast<std::vector<Titem>>(stdlist[i]);
				if ((Index)rowVector.size() == columns)
				{
					for (Index j = 0; j < columns; j++)
					{
						destArray[i][j] = rowVector[j];
					}
				}
				else
				{
					PyError("List of arrays size mismatch: expected " + EXUstd::ToString(columns) + " columns in row " + EXUstd::ToString(i) + '!', PyErrorType::valueError);
				}
			}
			return true;
		}
		PyError(STDstring("Failed to convert to list of arrays: " + py::cast<std::string>(pyObject)), PyErrorType::typeError);
		return false;
	}


	//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//functions for py::object safe conversion:


	template<class T, Index size>
	inline bool SetSlimArraySafely(const py::object& value, SlimArray<T, size>& destination)
	{
		if (py::isinstance<py::list>(value) || py::isinstance<py::array>(value))
		{
			std::vector<T> stdlist = py::cast<std::vector<T>>(value); //! # read out dictionary and cast to C++ type
			if ((Index)stdlist.size() == size)
			{
				destination = stdlist;
				return true;
			}
			else
			{
				PyError("SlimArray" + EXUstd::ToString(size) + " size mismatch: expected " + EXUstd::ToString(size) + " items in list or numpy array!", PyErrorType::valueError);
			}
		}
		PyError(STDstring("failed to convert to SlimArray" + EXUstd::ToString(size) + ": " + py::cast<std::string>(value)), PyErrorType::typeError);
		return false;
	}


	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//!convert Vector to numpy vector
	template<typename TVector>
	inline py::array_t<Real> VectorRef2NumPy(const TVector& v, bool reference)
	{
		if (reference)
		{
			return py::array_t<Real>(
				{ v.NumberOfItems() },	//shape of the array (1D array with 'len' elements)
				{ sizeof(double) },		//stride (size of one element)
				v.GetDataPointer(),		//pointer to the data
				py::none()				//none(): pybind11 does not own the memory
			);
		} 
		else
		{
			//copy data using this constructor:
			return py::array_t<Real>(v.NumberOfItems(), v.GetDataPointer());
		}
	}


	//!convert ArrayIndex to numpy vector; COPY
	inline py::array_t<Index> ArrayIndex2NumPy(const ArrayIndex& v)
	{
		return py::array_t<Index>(v.NumberOfItems(), v.GetDataPointer()); 
	}

	//!convert SlimVector to numpy vector; COPY
	template<Index dataSize>
	inline py::array_t<Index> SlimArrayIndex2NumPy(const SlimArray<Index, dataSize>& v)
	{
		return py::array_t<Index>(v.NumberOfItems(), v.GetDataPointer());
	}


	//!convert numpy matrix to Matrix
	inline Matrix NumPy2Matrix(const py::array_t<Real>& pyArray)
	{
		Matrix m;
		FromPython(pyArray, m);
		return m;
	}


	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

	//! the override settings, filled once by 'import exudyn' from ~/.exudyn/config.json and exposed
	//! as exudyn.special.overrideSettings, so that Python and C++ read the same dictionary (#2679).
	//! Defined in Pybind_manual_classes.cpp; it is allocated once and never freed on purpose,
	//! because a global that releases a Python reference AFTER the interpreter has finalized
	//! crashes the process - which is why exudyn.sys is a module attribute and not a C++ member.
	py::dict& OverrideSettings();

	//! the DEFAULTS of exudyn.config, snapshotted during module initialization before any user code
	//! or override setting can change one (#2685). They cannot be constructed like the defaults of a
	//! settings structure: ExudynConfig is a facade over global variables, so a second one reports
	//! the CURRENT values - after config.outputPrecision = 12 a fresh Config says 12. What Exudyn
	//! starts with IS the default, so it is taken once rather than written down a second time.
	py::dict& ConfigDefaults();

	//! every setting of exudyn.config, as a dictionary; the three that only report
	//! (printToFile, printFileName, printToFileAppend) are in it but are not written back
	py::dict ConfigDictionary(const ExudynConfig& config);
	void SetConfigFromDictionary(ExudynConfig& config, const py::dict& values);


} //namespace HPyUtils

#endif
