# Warnings through exudyn.diagnostics

A design note of revision2026c step RG9.19: every warning of Exudyn - from the C++ core and from the Python library -
goes one way, through `exudyn.diagnostics`, so that it is counted, stored, suppressed and summarized alike; the test
logs show the counts per category. Exceptions are not touched: they stop the run and are seen.

## 1. The request (maintainer 2026-11-25)

- The C++ side prints warnings (`PyWarning`); a warning should also be raisable from Python, e.g. from a utility
  function, by one function such as `exudyn.special.Warn()`.
- One mechanism, so that suppression and the rest work the same for all; unification rather than new functionality.
- Analyze how the Python library warns today and propose the unification.
- Each printed warning is stored, at least counted, with a maximum number of stored records (such as 1000); the counts
  per class of events after a run, and a textual form of the diagnostics; the test model and example logs print the
  counts per class and the totals, which keeps the logs short; counts that grow too much are analyzed.

## 2. What exists

| mechanism | sites | output | counted | suppressed by `config.suppressWarnings` |
|---|---|---|---|---|
| C++ `PyWarning(msg[, solverFile])` (Stdoutput.cpp) | 70 | `Python WARNING [file, line]: msg` through `pout` (console, log file); the solver file at 13 sites | no | yes |
| C++ `PyDeprecated` / `special.deprecations.Warn` / `misc/deprecation.py` | ~557 (mostly generated), 47 in the library | Python `DeprecationWarning` | yes (`deprecation`) | yes |
| C++ `pyDiagnostics.<category>.Event` | 20 | `diagnostics.<category>: ...` with reportLevel 2, after the step | yes | no |
| Python `exudyn.Print('WARNING: ...')` | ~96 | `pout` | no | no |
| Python `print('WARNING: ...')` | 14 | stdout only, not in the log file | no | no |
| Python `warnings.warn` (UserWarning) | 2 (symbolics solvers) | Python warnings | no | no |
| `suppressWarnings=` of `mbs.Delete*` | 10 | guards a `PyWarning` | no | per call |

Inconsistencies: the PARDISO fallback and the initial constraint violations are reported twice (an event and a
`PyWarning`); a deprecation goes through `PyWarning` (contactModel 0 of a contact object); the `Delete*` texts say
`WARNING` twice; the prefixes vary (`WARNING:`, `Warning:`, `LoadSolution: WARNING`); once-only behaviour is done by
local flags, by `warnOnce` and by `maxPrintedEvents`; the test runners read only
`diagnostics.solver.counts['initialConstraintsViolations']`.

## 3. Proposal

### 3.1 One category for the general warnings

A fifth category `exudyn.diagnostics.warnings`, beside `localIterations`, `itemWarnings`, `solver` and `deprecation`:
the warnings that have no category of their own. Its event name is the class of the warning, `<area>.<name>`, e.g.
`solver.minimumStepSize`, `renderer.callbackFailed`, `system.deleteNode`, `FEM.numpy2`, `graphics.normals`.
Defaults: `reportLevel` 2 (count, store, print), `maxPrintedEvents` 10 per event name, `maxReportedRecords` 1000.

The categories keep their meaning: an item out of range stays an `itemWarnings` event, a fallback of the solver a
`solver` event - each of these is printed by its category, not a second time by `PyWarning`.

### 3.2 C++: PyWarning becomes an event

`PyWarning(event, message[, solverFile])`: counts and stores the event in `warnings`, prints it by the rules of the
category (the first `maxPrintedEvents` of each event name; then a single line that further ones are counted only), in
the form `Python WARNING [file, line] (event): message`, and into the solver file when it is given. The 70 sites get
an event name each, in one mechanical step; the hand-made once-only flags (`minStepSizeWarned`, ...) are removed,
`maxPrintedEvents` does it. A warning from a worker thread waits for the main thread as the events do now.

Recommended: no overload without an event name - every warning has a class, which is what the counts are for.

### 3.3 Python: exudyn.diagnostics.Warn

`exudyn.diagnostics.Warn(event, message, stackLevel=1)`: the same path from Python, with the file and line of the
caller (`stackLevel` frames up, for a library function the line of the user's script). It replaces the ~110
`exudyn.Print('WARNING ...')` and `print('WARNING ...')` of the library and the two `warnings.warn` of the symbolic
solvers.

Recommended at `exudyn.diagnostics`, not `exudyn.special`: the function is part of the mechanism it feeds, and
`special` is for experimental flags (CLAUDE.md, *The common way*). Deprecations keep their own path
(`special.deprecations.Warn`, a Python `DeprecationWarning` that `-W error` can promote) and are counted as now.
`Warn` does not also issue a Python `UserWarning`: one output per warning; whoever wants an exception from a warning
sets `exudyn.diagnostics.warnings.raiseOnEvent` (3.5, not proposed now).

### 3.4 Suppression

`exudyn.config.suppressWarnings` stops the printing of all categories - `warnings`, `itemWarnings`, the printed
events of the others and the deprecations - while the counting and storing go on. The `suppressWarnings=` argument
of `mbs.Delete*` stays and means the same for that call. Printing of one category: its `reportLevel`.

### 3.5 The summary and the logs

- `exudyn.diagnostics.Summary(asText=True)` exists; it gains the total per category and the warnings category.
- `runTestSuite.py` and `runTestExamples.py`: `diagnostics.Reset()` before each model, after it one line in the log
  with the non-zero counts per category (`diagnostics: warnings 3, itemWarnings 1, deprecation 0`), at the end the
  totals per category and per event name, and the models with the most events.
- A baseline of the totals per event name (`python/testing/diagnosticsBaseline.json`, as the PDF log baseline): the
  runner reports events that are new or grew by more than a factor 2 (and at least 10 events) against it, as a
  remark, not a failure; `--write-diagnostics-baseline` writes it.
- Not now: `raiseOnEvent` (a warning as an exception, for debugging), a per-system diagnostics object.

## 4. Questions for the maintainer

Decided 2026-11-25: all four as recommended; built in RG9.19.1, where the solver category also prints each event
once (reportLevel 2, maxPrintedEvents 1), so that the PARDISO fallback and the initial constraint violations stay
visible without their second report by PyWarning.


- Q1: `exudyn.diagnostics.Warn` (recommended) or `exudyn.special.Warn`?
- Q2: the event names `<area>.<name>` per site (recommended), or one event name per file?
- Q3: the warnings category prints the first 10 of each event name (recommended), or only the first one, as
  `itemWarnings`?
- Q4: the baseline of the test logs as a remark (recommended) or as a failure of the suite?

## 5. Sub-steps

1. The category `warnings`, `PyWarning(event, ...)` with the 70 sites named, the double reports and the once-only
   flags removed, `config.suppressWarnings` for all printing; the deprecation through `PyWarning` to `PyDeprecated`.
2. `exudyn.diagnostics.Warn` and the library migrated (~110 prints, 2 `warnings.warn`); a test model of a warning from
   Python, its count, record, suppression and line.
3. The runners: the counts per model and the totals in the logs, the baseline and its remark.
4. The documentation: solver.md *Diagnostics*, performanceErrors.md, CODING_STYLE.md (the helper table: `PyWarning`
   with its event, `diagnostics.Warn` for the library; the outdated `PyDeprecated` signature corrected).
