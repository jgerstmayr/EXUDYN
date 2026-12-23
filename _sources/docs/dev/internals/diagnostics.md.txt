# The diagnostics of a run inside

How `exudyn.diagnostics` counts, stores and prints the events of a run, how every warning of the C++ core and of the
Python library reaches it, and how the test runners report the counts. What a user reads and sets is in the manual,
{ref}`sec-solver-diagnostics`; which helper a C++ site calls is in [CODING_STYLE.md](../CODING_STYLE.md) §10.

## 1. Files

| file | contents |
|---|---|
| `src/Main/Diagnostics.h/.cpp` | `DiagnosticsRecord`, `DiagnosticsCategory` (counts, records, the lines to print), `PyDiagnostics` (the five categories and the context of the events), the global `pyDiagnostics` |
| `src/Main/Stdoutput.cpp` | `PyWarning(event, message[, file])`, `PyDeprecated`, the flag `suppressWarnings` of `exudyn.config.suppressWarnings` |
| `src/Pymodules/Pybind_manual_classes.cpp` | the bindings: `DiagnosticsCategory` (`counts`, `reportLevel`, `maxReportedRecords`, `maxPrintedEvents`, `GetRecords`, `Reset`), `Diagnostics` (the categories, `Warn`, `Summary`, `HasEvents`, `Reset`) |
| `src/Solver/CSolverBase.cpp` | the context (system, time of the step), `FlushMessages` after each step, the summary at the end of a run |
| `python/testing/testRunnerTools.py` | `DiagnosticsCounts`, `DiagnosticsLine`, `DiagnosticsReport`; `python/testing/diagnosticsBaseline.json`; the solver statistics of the suite: `SolverStatistics`, `CompareSolverStatistics`, `python/testing/runTestSuiteRefStatistics.py` |

## 2. Categories, events, records

Each category counts its events by the event name, always; `reportLevel` 1 also stores a record per event, 2 also
prints the first `maxPrintedEvents` of each event name, with a last line saying that further ones are only counted.

| category | event name | defaults: reportLevel, maxPrintedEvents, maxReportedRecords | sources |
|---|---|---|---|
| `localIterations` | e.g. `closestPoint`, `closestPoints`; the records carry the iterations and the residual | 0, 10, 100000 | the iterations inside an item: the closest point on a curve, the contact point of two convex bodies, the roots of a polynomial |
| `itemWarnings` | e.g. `startOfChain`, `endOfChain`; the record names the type and number of the item | 2, 1, 100000 | an item outside its valid range: the sliding joints at the end of their chain, the ALE joint, ObjectContactCurveCircles, ObjectContactConvexRoll |
| `solver` | e.g. `initialConstraintsViolations`, `pardisoFallback` (PARDISO to SparseLU), `newtonRoundOff` | 2, 1, 100000 | the solvers, the linear solvers |
| `deprecation` | `source.name`, e.g. `simulationSettings.parallel.numberOfThreadsMax` | 0, 10, 100000 | `PyDeprecated`, `special.deprecations.Warn` |
| `warnings` | the class of the warning, `<area>.<name>`: `solver.minimumStepSize`, `system.deleteNodeUsed`, `FEM...` | 2, 10, 1000 | `PyWarning` in C++, `exudyn.diagnostics.Warn` in Python |
| `solverStatistics` | `solves`, `steps`, `rejectedSteps`, `newtonIterations`, `jacobians`, `discontinuousIterations` | 0, 0, - (no records) | `CSolverBase::AddSolverStatistics` |

- A record (`DiagnosticsRecord`) holds the event, the item (the type of the item, the source of a deprecated name, or
  `file:line` of a warning), the item number, the system number and the time of the step being solved, two values of
  the category and the message. The system and the time are `pyDiagnostics.contextSystemNumber` and `contextTime`,
  which the solver sets before each step and clears at its end (-1 and NaN outside a solver).
- **Threads**: an event may come from a worker thread of a parallel region. `CountAndStore` and `Event` take the mutex
  of the category; the lines to print wait in the category (`messages`) until the main thread prints them by
  `FlushMessages`, which the solver calls after each step and at its end - `pout` calls Python. The flag
  `messagesWaiting` keeps the usual case, nothing to print, without a lock.
- **The summary of a run**: the solver keeps the number of events at its start (`eventsAtStartOfSolve`); with
  `verboseMode >= 1` and new events it prints the counts since the import or the last `Reset()` at its end.
- The categories are one class each, members of `PyDiagnostics`; `Categories()` gives them in the order of the summary,
  so that a new category is a member, a line in the constructor and one in `Categories()`, and its binding.
- **Statistics** (`solverStatistics`, #4306) are a member of `PyDiagnostics` but not in `Categories()`: they are not
  events, so `Summary()`, `HasEvents()`, `NumberOfEvents()` and the summary at the end of a run leave them out;
  `PyDiagnostics::Reset` clears them with the categories. `DiagnosticsCategory::AddCount(event, n)` adds to a count
  without a record. The solver keeps its counts of the run (`it.newtonStepsCount`, `it.newtonJacobiCount`,
  `it.discontinuousIterationsCount`, and `acceptedStepsCount`, `rejectedStepsCount` of `CSolverBase`) and
  `AddSolverStatistics` adds what is new since its last call, at the end of `SolveSteps` and in `FinalizeSolver`, so
  that a loop of `SolveSteps` is counted once and no step pays for a lock; `InitializeSolver` counts the solve.

## 3. Warnings: one path for C++ and Python

`PyWarning(event, message, file)` is an event of `warnings`, but printed at once and not after the step: the place in
the user's script (`PyGetCurrentFileInformation`, the first frame outside the package) is known only during the call.
It counts and stores by `CountAndStore`, the record's item being `file:line`; with `reportLevel` 2, without
`suppressWarnings` and within the first `maxPrintedEvents` of its event name it prints

    Python WARNING [file '<script>', line <n>]:
    <message>

to `pout` (console and log file) and, by the overload with a file, into the solver file. The once-only behaviour of
a site is `maxPrintedEvents`, not a flag of its own. Every site names its class; there is no overload without an event
name, as the counts are what the class is for.

`exudyn.diagnostics.Warn(event, message)` is the binding of the same `PyWarning`, so a warning of the Python library is
counted, stored, located in the user's script and suppressed as a warning of the core; an empty event name is refused.
The library has no `print('WARNING ...')`, `exudyn.Print('WARNING ...')` or `warnings.warn` of its own for warnings.

Kept apart:

- **Deprecations** go through `PyDeprecated(source, name, message, stackLevel)` (from Python
  `special.deprecations.Warn`): a Python `DeprecationWarning` by `PyErr_WarnEx`, which `-W error::DeprecationWarning`
  turns into an exception and `warnings.filterwarnings` filters; once per session and name with
  `special.deprecations.warnOnce`; every use counted in `deprecation` (#2804, #2806, #3638).
- **An event of another category** - an item out of range, a fallback of the solver - is printed by its category and
  not a second time by a `PyWarning`.
- **Exceptions** stop the run and are not events.

## 4. Suppression

`exudyn.config.suppressWarnings` sets `suppressWarnings` in `Stdoutput.cpp`, which `PyWarning`, `PyDeprecated` and
`DiagnosticsCategory::Event` read: no printing of any category and no `DeprecationWarning`, while counting and storing
go on. The `suppressWarnings=` argument of `mbs.Delete...` guards the one `PyWarning` of that call. The printing of one
category is its `reportLevel`.

## 5. The test runners

- `runTestSuite.py` and `runTestExamples.py` call `exu.diagnostics.Reset()` before each model and log one line per
  model with non-zero counts, the totals per category (`DiagnosticsLine`: `diagnostics: solver 1, warnings 3`); a
  worker process of a parallel run prints its counts behind a marker line (`PrintDiagnosticsCounts`), which the runner
  takes out of the output (`SplitDiagnosticsCounts`).
- At the end, `DiagnosticsReport` writes the totals per category and per event, the ten models with the most events,
  and the events that are new or grew by more than a factor 2 and at least 10 against
  `python/testing/diagnosticsBaseline.json` (a key per runner) - a remark, not a failure.
  `--write-diagnostics-baseline` writes the totals of the run as the baseline.
- `runTestSuite.py` writes the iterations / Jacobians of `solverStatistics` per model into the columns `it / jac` and
  `reference` of its overview tables (`FormatTestOverview`, `StatisticsText`); a worker prints them behind a marker
  line of their own (`PrintSolverStatistics`). The reference counts are `python/testing/runTestSuiteRefStatistics.py`,
  written by `--record-statistics` (`WriteReferenceStatistics`; the models that did not run keep theirs);
  `--statistics-json=FILE` writes all counts per model, and `--compare-statistics A B [--threshold=0.1]` lists the
  models whose iterations or Jacobians differ between two such files or the reference file
  (`CompareSolverStatistics`) and runs no test.

## 6. Decisions

- One mechanism for all warnings, so that suppression, counts and records work alike; a category `warnings` for those
  without a category of their own, named by their class, rather than one name per file (#3711).
- `exudyn.diagnostics.Warn`, not `exudyn.special.Warn`: the function is part of the mechanism it feeds, and `special`
  holds experimental flags.
- `Warn` gives one output per warning and no Python `UserWarning` in addition; deprecations keep their Python warning,
  as a user promotes them to errors.
- The first 10 of each warning class are printed, the first one of the item and solver events; the baseline of the
  test logs is a remark, not a failure.
