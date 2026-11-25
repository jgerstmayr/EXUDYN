# The solution stored in memory

A design note of revision2026c step RG9.18: the coordinates of a simulation kept in memory, as the sensors keep
their values with `storeInternal`, read by `mbs.GetSolutionData()` and shown by `SolutionViewer()` without a file.

## 1. The request (maintainer 2026-11-24)

- Today the coordinates of a simulation go only to the solution file (`simulationSettings.solution.file.write`). This is
  a problem for the tests, for parallel runs and for the creation and deletion of files.
- Wanted: a `storeInternal` as for the sensors, with the same `solution.file.writePeriod`, `append` and `export`
  settings; the documentation says so.
- The storage in a small internal class with the interface to set, get, append, reset and give the current size, with
  `sizeLimitReached` as a stored variable and the sizes of the stored coordinates; each output step appends a vector. The
  number of coordinates is fixed in the solution format today, but the data coordinates could grow during a run; the
  file import would not allow this now, but it would basically work.
- A size limit in MB, 50 MB by default, -1 for no limit; reaching it gives a warning.
- `SolutionViewer()` works with it, so it loads without a file; many test models use it, so that they can be viewed
  without writing their solution to files (except when it is too large).
- A function, possibly of the MainSystem, such as `GetSolutionData()`: the internal data if there are any, else the
  stored file; the file is preferred when the internal data reached the limit.

## 2. What exists

- `CSolverBase::WriteCoordinatesToFile` (CSolverBase.cpp) writes, at the multiples of `writePeriod`, the time, the ODE2
  coordinates and, by `solution.file.export`, velocities, accelerations, ODE1 coordinates and velocities, algebraic and
  data coordinates - text or binary; a time within a step is written from the state interpolated between the start and
  the end of the step.
- `LoadSolutionFile` (basicUtilities.py) returns `{'data': matrix of rows [t, ...], 'columnsExported': [nODE2, nVel2,
  nAcc2, nODE1, nVel1, nAlgebraic, nData], 'nColumns', 'nRows'}`; `SetSolutionState` sets a row into a configuration;
  `SolutionViewer(mbs, solution=None)` loads the file named in `mbs.sys['simulationSettings']` if no solution is given.
- The sensors: `storeInternal` puts the values into `CSensor::internalStorage` (a `ResizableMatrix`, with a lock for the
  renderer thread), `sensors.writePeriod` and `sensors.append` apply to both; `mbs.GetSensorStoredData` reads it.

## 3. Proposal

### 3.1 The settings

In `simulationSettings.solution` (the coordinates are the solution, the file is one way to keep them):

| setting | default | meaning |
|---|---|---|
| `storeInternal` | False | the coordinates of each output time are kept in memory, at the times of `file.writePeriod`, the quantities of `file.export`; `file.append` keeps the rows of the previous run, else they are cleared when a solver starts |
| `internalSizeLimit` | 50. | in MB; 0 for no limit (an unsigned real); at the limit no further rows are stored, `sizeLimitReached` is set and a warning given once |

`storeInternal` and `file.write` are independent: both, either or none. The test models then use `storeInternal =
not testIsActive` or `True` instead of writing files.

### 3.2 The storage class

`SolutionStorage` (src/System/SolutionStorage.h), a member of `CSystemData` - the solution belongs to the system, the
solvers of any kind write into it, and it lives as long as the mbs:

```
class SolutionStorage
{
    std::vector<Real> values;              //all rows one after the other: t, then the exported vectors
    std::vector<Index> rowStart;           //the start of each row in values
    std::vector<ArrayIndex7> rowSizes;     //per row the exported sizes [nODE2, nVel2, nAcc2, nODE1, nVel1, nAE, nData]
    bool sizeLimitReached = false;
public:
    void Reset();
    bool Append(Real t, const ExportedVectors& vectors, Real sizeLimitMB); //false at the limit
    Index NumberOfRows() const;
    const ArrayIndex7& RowSizes(Index row) const;
    void GetRow(Index row, Vector& row) const;
    Real SizeMB() const;
    bool SizeLimitReached() const;
};
```

- **Rows of different length**: each row carries its sizes, so a run in which the data coordinates grow (or any other
  vector) is stored as it is. One `rowSizes` entry per row costs 7 integers against hundreds or thousands of values;
  equal sizes could be stored once with a run-length list, if this matters (not proposed at first).
- **Memory**: `std::vector` grows by doubling; the limit is checked on the values held, not on the capacity. At 50 MB
  about 6.5 million values: a model of 1000 coordinates with velocities and accelerations keeps about 2000 rows.
- **The writing**: `WriteCoordinatesToFile` becomes the output of one row at an output time, which writes the file and/or
  appends to the storage, with the same interpolated state and the same export; the static solver appends its load
  steps as it writes them.
- **Threads**: the solver appends in the main thread; the renderer does not read it during a run (the SolutionViewer
  runs after it), so no lock at first; if a live view of the stored rows is wanted later, the lock of the sensors.

### 3.3 Reading it

`mbs.GetSolutionData(source='auto')` returns the dictionary of `LoadSolutionFile`, `{'data', 'columnsExported',
'nColumns', 'nRows'}`, plus `'source'` ('internal' or the file name):

- `'auto'`: the internal data if there are rows and the limit was not reached; else the file of the last simulation
  settings (`mbs.sys['simulationSettings']`), if it was written; else the internal data up to the limit, with a warning;
  else an error that names both settings.
- `'internal'`, `'file'`: only that source.
- Rows of different sizes do not fit a matrix: `'data'` is then a list of rows and `'columnsExported'` a list per row;
  `SetSolutionState` takes a row of either form. `SolutionViewer` and `LoadSolutionFile` users with fixed sizes are
  unaffected.

`SolutionViewer(mbs, solution=None)` calls `mbs.GetSolutionData()` instead of loading the file, so a model run with
`storeInternal` shows its solution without a file. `mbs.ResetSolutionData()` frees the memory.

### 3.4 The size limit

At the limit the rows stop, the rows already stored are kept (the beginning of the run, which a view usually needs), and
a warning is given once - `exudyn.diagnostics` (`solutionStorageLimit`) and a printed warning - naming the limit and
the setting; `GetSolutionData` prefers the file then (3.3).

## 4. Decisions (maintainer 2026-11-25)

- `internalSizeLimit`: 0 for no limit, so that it is an unsigned real.
- Q1: the settings in `solution` - yes.
- Q2: at the limit, keep the beginning and stop - yes, with a printed warning.
- Q3: `GetSolutionData` as a MainSystem function, C++ for the internal part, the file by `LoadSolutionFile` - yes.
- Q4: the test models that write a solution file only for their SolutionViewer switch to `storeInternal` in one step -
  yes; also the test models since October 2026 with a meaningful visual representation store their solution
  internally. The SolutionViewer can be started after a run as long as the mbs is in the global scope (Spyder), so a
  function that creates an mbs returns it; models whose visualization is to be checked (contact, ...) call the
  SolutionViewer in the script (behind `if not testIsActive`).

The questions as asked:

- Q1: the settings in `solution` (proposed) or in `solution.file` beside `write`?
- Q2: at the limit: keep the beginning and stop (proposed), keep every second row and halve the rate, or keep the
  end?
- Q3: `GetSolutionData` as a MainSystem function (proposed, C++ for the internal part, the file by `LoadSolutionFile`), or
  a Python function in `exudyn.utilities`?
- Q4: the test models: those that write a solution file only for their SolutionViewer switch to `storeInternal` in one
  step (proposed), or each when it is touched?

## 5. Sub-steps (after the decisions)

1. `SolutionStorage`, the settings, the writing in the dynamic and static solvers, the limit and its warning, a test
   model (rows, sizes, append, limit, growing data coordinates).
2. `mbs.GetSolutionData`, `ResetSolutionData`, `SetSolutionState` with rows of any size, `SolutionViewer` without a file.
3. The documentation: the settings, the manual section on the solution file, the sensors' `storeInternal` beside it.
4. The test models moved from solution files to `storeInternal`.
