/** ***********************************************************************************************
* @class        SolutionStorage
* @brief        The coordinates of a simulation kept in memory (solution.storeInternal), row by row as in the
*               solution file
* @details      Details: each row is the time and the exported vectors [ODE2, ODE2_t, ODE2_tt, ODE1, ODE1_t, AE, data]
*               of one output time; each row keeps its own sizes, so that a run in which a vector changes its size is
*               stored as it is. Rows are appended until the size limit is reached; then the rows stored are kept and
*               further ones are not stored. Written by the solver in the main thread, read after the run.
*
* @author       Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use       Implemented by Anthropic Claude Code
* @date         2026-11-25
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
*
************************************************************************************************ */
#ifndef SOLUTIONSTORAGE__H
#define SOLUTIONSTORAGE__H

#include "Linalg/BasicLinalg.h"
#include <array>
#include <vector>

class SolutionStorage
{
public:
	static constexpr Index numberOfVectors = 7;                  //!< ODE2, ODE2_t, ODE2_tt, ODE1, ODE1_t, AE, data
	typedef std::array<Index, numberOfVectors> RowSizes;         //!< the sizes of the exported vectors of a row
	typedef std::array<const Vector*, numberOfVectors> RowVectors; //!< the exported vectors of a row; nullptr if not exported

private:
	std::vector<Real> values;        //!< all rows one after the other: t, then the exported vectors
	std::vector<size_t> rowStart;    //!< the start of each row in values
	std::vector<RowSizes> rowSizes;  //!< the exported sizes of each row
	bool sizeLimitReached = false;   //!< a row was not stored because of the size limit

public:
	//! remove all rows and the flag of the size limit, and free the memory
	void Reset()
	{
		std::vector<Real>().swap(values);
		std::vector<size_t>().swap(rowStart);
		std::vector<RowSizes>().swap(rowSizes);
		sizeLimitReached = false;
	}

	//! append a row of the time t and the vectors; sizeLimitMB = 0: no limit; returns false if the row was not stored
	//! because it would exceed the limit, which sets SizeLimitReached()
	bool Append(Real t, const RowVectors& vectors, Real sizeLimitMB)
	{
		if (sizeLimitReached) { return false; }
		RowSizes sizes;
		size_t n = 1;
		for (Index i = 0; i < numberOfVectors; i++)
		{
			sizes[i] = vectors[i] ? vectors[i]->NumberOfItems() : 0;
			n += (size_t)sizes[i];
		}
		if (sizeLimitMB > 0. && SizeMB() + BytesOfRow(n) / megaByte > sizeLimitMB)
		{
			sizeLimitReached = true;
			return false;
		}
		rowStart.push_back(values.size());
		rowSizes.push_back(sizes);
		values.push_back(t);
		for (Index i = 0; i < numberOfVectors; i++)
		{
			if (sizes[i]) { values.insert(values.end(), vectors[i]->begin(), vectors[i]->end()); }
		}
		return true;
	}

	//! remove the rows at times >= t, for a run that continues from a restart at the next output time t
	void RemoveRowsFrom(Real t)
	{
		Index n = NumberOfRows();
		while (n > 0 && values[rowStart[n - 1]] >= t) { n--; }
		if (n == NumberOfRows()) { return; }
		values.resize(n ? rowStart[n] : 0);
		rowStart.resize(n);
		rowSizes.resize(n);
	}

	Index NumberOfRows() const { return (Index)rowStart.size(); }
	const RowSizes& GetRowSizes(Index row) const { return rowSizes[row]; }
	//! the number of values of a row, including the time
	Index RowLength(Index row) const { return (Index)((row + 1 < NumberOfRows() ? rowStart[row + 1] : values.size()) - rowStart[row]); }
	//! the values of a row: t, then the exported vectors
	const Real* RowData(Index row) const { return values.data() + rowStart[row]; }
	//! true if all rows have the same sizes
	bool RowsHaveEqualSizes() const
	{
		for (const RowSizes& sizes : rowSizes) { if (sizes != rowSizes[0]) { return false; } }
		return true;
	}
	//! the memory of the stored rows in MB, values and the row information
	Real SizeMB() const { return ((Real)values.size() * sizeof(Real) + (Real)rowStart.size() * (sizeof(size_t) + sizeof(RowSizes))) / megaByte; }
	bool SizeLimitReached() const { return sizeLimitReached; }

private:
	static constexpr Real megaByte = 1024. * 1024.;
	static Real BytesOfRow(size_t numberOfValues) { return (Real)numberOfValues * sizeof(Real) + sizeof(size_t) + sizeof(RowSizes); }
};

#endif
