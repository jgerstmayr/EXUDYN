# CLAUDE.md — Exudyn for Claude Code sessions

Exudyn is a flexible multibody dynamics simulation code: a C++ computational core, used from Python through
pybind11. A session here is one of two kinds - decide which, and read that part:

- **A. Using Exudyn** - building, running and evaluating a model in Python. Part B does not apply.
- **B. Developing Exudyn** - the C++, the Python library, the definitions, the tests, the documentation.

Humans: [README.rst](README.rst) for users, [docs/dev/README.md](docs/dev/README.md) for developers.

---

## A. Using Exudyn

| what | where |
|---|---|
| install | `pip install exudyn`; [INSTALL.txt](INSTALL.txt), [gettingStartedInstall.md](docs/manual/gettingStartedInstall.md) |
| first model, the basic ideas | [gettingStartedExample.md](docs/manual/gettingStartedExample.md), [tutorial.md](docs/manual/tutorial.md), [introductionBasics.md](docs/manual/introductionBasics.md), [introductionAdvanced.md](docs/manual/introductionAdvanced.md) |
| how items, solvers and settings work | [docs/manual/](docs/manual/): `theory*.md`, `solver.md`, `symbolic*.md`, `userItems.md`, `userSettings.md`, `performanceErrors.md`, `GUI.md`, `robotics.md` |
| one page per item: parameters, output variables, equations, examples | [docs/generated/items/](docs/generated/items/) - start at `itemsIndex.md` |
| the `mbs.Create...` functions (`CreateRigidBody`, `CreateRevoluteJoint`, ...) | [misc.mainSystemExtensions.md](docs/generated/pythonUtilities/misc.mainSystemExtensions.md) |
| the Python library (graphics, FEM, robotics, beams, plot, ...) | [docs/generated/pythonUtilities/](docs/generated/pythonUtilities/) |
| `MainSystem`, `SystemContainer`, renderer; simulation and visualization settings | [docs/generated/cInterface/](docs/generated/cInterface/), [docs/generated/structures/](docs/generated/structures/) |
| what changed since an earlier version | [docs/manual/revisions.md](docs/manual/revisions.md) |

**Finding an example.** [python/Examples/](python/Examples/) are applications, [python/Notebooks/](python/Notebooks/)
the Jupyter tutorials,
[python/MiniExamples/](python/MiniExamples/) are one short model per item, [python/TestModels/](python/TestModels/) test
every user feature, each with a checked result. Most models build their items with the `mbs.Create...` functions, which
add the nodes, objects and markers inside - so search for the **Create function** (`CreateRevoluteJoint`) as well as for
the **item** (`ObjectJointRevoluteZ`): a search for the item alone misses most of the models that use it. Which markers,
nodes and loads fit an item: `exudyn.types` (`types.MarkersForObject('ObjectRigidBody')`) and its reference page;
what an item computes: `mbs.Inspect`, `mbs.ComputeItem`.

**Working on a model.**
- Write models in the user's own folder, never into `python/exudyn` (the installed package) or the test folders.
- Use the installed package; check `exudyn.__version__` when a documented feature seems to be missing.
- Errors are typed (`exudyn.ModelError`, `exudyn.SolverError`, ..., all `exudyn.ExudynError`) and name the line of the script; read the
  first message, not the last.
- A run started by the session should not open windows the user did not ask for: set
  `EXUDYN_SUPPRESS_UI_WINDOW_OPEN=1` (no renderer, solution viewer, plot or dialog), and
  `EXUDYN_OUTPUTDIRECTORY=<folder>` to keep the output files out of the user's folders.

---

## B. Developing Exudyn

**Personal and machine-specific instructions** - the author name for the tracker, local paths, standing approvals -
go into an untracked **`CLAUDE.local.md`** in the repository root, which Claude Code reads together with this file.
Every developer keeps their own; it is never committed.

### Where things stand, and what to read

| read | when |
|---|---|
| [exudynRevisionPlan1.15.md](docs/revision/exudynRevisionPlan1.15.md) | **at the start**: its rules (*how to*) and *Next steps* - the plan of the open work towards the release 1.15, by groups. Show one step with `python docs/revision/planManager.py show RG17.6`, list them with `... list` |
| [docs/dev/CODING_STYLE.md](docs/dev/CODING_STYLE.md) | **before a change**: the working principles, naming, headers, errors from C++ (§10) |
| [docs/dev/WORKFLOW.md](docs/dev/WORKFLOW.md) | **before a change**: the issue tracker, versions, tests, the four gates, committing |
| [docs/dev/ARCHITECTURE.md](docs/dev/ARCHITECTURE.md), [docs/dev/internals/](docs/dev/internals/) | before working on the C++ or on a mechanism - how it works inside |
| [docs/dev/design/](docs/dev/design/) | the design notes of open steps; read the one of the step at hand |
| [docs/dev/DECISIONS.md](docs/dev/DECISIONS.md) | the decisions D1, D2, ... that set the course; before proposing to change one |
| the logs [1.15](docs/revision/exudynRevisionLog1.15.md), [2026c](docs/revision/exudynRevisionLog2026c.md), [2026b](docs/revision/exudynRevisionLog2026b.md), [2026](docs/revision/exudynRevisionLog2026.md) | **when needed** - what a closed step did and found, before re-deriving it; search, do not read through. The step of 1.15 is written up in the first |
| the closed plans [2026c](docs/revision/exudynRevisionPlan2026c.md), [2026b](docs/revision/exudynRevisionPlan2026b.md), [2026](docs/revision/exudynRevisionPlan2026.md) | **when needed** - a step cited by its number |

Steps are cited as "revision1.15 step RG17.6" (or "revision2026c step RG4.21", "revision2026b step RG12.29", "revision2026 step R4.10.3") in issues
and in the commit that completes the step; a code comment cites the **issue** (`#2884`) where the reason is not evident
from the code, documentation only as rule 7 says.

### What the project is

The C++/Python boundary is hard and deliberate: items are created from validated Python dicts dispatched on a type
string, not from per-class bindings. **VS Code** is where the everyday work happens - Python, the definition files, the
documentation - and **Visual Studio 2022** is the debugger for stepping from a Python script into the C++; the wheel is
built by `setup.py` in about a minute. **Preserve**: the mixed Python/native debugging (the capability, not the IDE),
the fast setuptools build, no heavy C++ dependencies with vendored headers, the dict-based validated interface.

### Orientation

```
setup.py, sources.json                 the build; the compile list, generated from msvc/cppsrc.vcxproj
exudynTemplate.sln, msvc/              Visual Studio: copy the template to exudyn.sln (untracked)
src/                                   hand-written C++
src/Autogenerated/                     GENERATED C++
definitions/                           the item, structure and pybind definitions - input of the generators
tools/generators/                      the generators (driver generate.py; exudynVersion.py)
tools/exudev/                          the dev driver: build, test, docs, generate, issue - "exudev --help"
tools/issueTracker/                    the issue tracker and the source of the version
python/exudyn/                         the Python library (shipped)
python/testing/                        runTestSuite.py and the runners; pytest files of what is NOT a user example
python/TestModels/                     the tests of what a USER does, in folders by feature - users search here (WORKFLOW.md §5)
python/{MiniExamples,Examples,PerformanceModels,Notebooks}/   the models of the other suites
docs/manual/                           the user manual, hand-written
docs/generated/                        GENERATED documentation
docs/dev/, docs/howTo/                 developer documentation, hand-written (published); design/ is not published
docs/revision/                         the revision plans and logs, with planManager.py
index.md, README.rst, CHANGELOG.md     the table of contents and landing page (hand-written); the changelog (GENERATED)
```

### Hard rules

1. **Never edit a generated file**: `src/Autogenerated/`, `docs/generated/`, `CHANGELOG.md`. Every generated file says
   in its first line which tool wrote it. Change what it is generated from - `definitions/`, the docstrings, the issues
   through the tracker - and run `python tools/regenerate.py`.
2. **Never hand-edit version files**: `version.txt`, `tools/issueTracker/releases.json`,
   `tools/issueTracker/versionName.txt`, `src/Autogenerated/versionCpp.cpp`, `docs/generated/trackerlog.md`,
   `tools/issueTracker/trackerlog.html` and the version line of `README.rst` are written by the tracker. The micro
   version is derived from the count of resolved issues.
3. **Go through the tracker, not through the files.** Use `exudev issue <verb>` (`raise`, `extend`, `remark`,
   `resolve`, `close`, `defer`, `propose`, `apply-proposed`, `show`, `list`, `triage`, `serve`; `-n` shows what a verb would do) and pass `--author <name>`
   (from `CLAUDE.local.md`) to both the raising and the closing call. `workingRemarks` are the notes of an open issue
   and are cleared when it closes; `releaseNotes` are published. `CLOSED` is everything except `RESOLVED`, with the kind
   in its reason. Resolve several issues in ascending order.
4. **Never `git push`. Never commit without approval** - prepare the commit, show the overview, wait. **Never touch the
   network without saying so first**: announce the command and the reason before running it.
5. **The environments**: `venvExuP313` for generators, docs and tests, `venvP311`-`venvP315` for the version matrix
   (WORKFLOW.md §1, `docs/howTo/condaEnvironments.md`). The plain `python` is not on the path.
6. **Keep the project small.** numpy is the only mandatory runtime dependency; optional ones (scipy, networkx, Gym,
   stable-baselines, NGsolve) fail clearly at the point of use. Dev-only tools are fine. No heavy C++ dependencies.
7. **Documentation says what IS, not what it was** - every text a reader meets describes the thing, not its history;
   a reason goes last, in one clause. No issue numbers in docstrings and item or function descriptions, never a plan
   step; a manual page cites an issue only for a limitation, an open problem or a special case - the searchable issue
   list and the commits hold the history. What changed between releases is said once, in `docs/manual/revisions.md`
   (CODING_STYLE.md §6).
8. **A description in `definitions/`** follows [definitions/README.md](definitions/README.md) §*Writing a description*
   and nothing else: it goes through one converter, and what is not listed there reaches the page as itself (#2655).
9. **Match the local style of the file you edit.** Doxygen comments and the `#**` doc comments are deprecated; do not
   spread them, and do not migrate them outside a step for it.
10. **One step at a time.** Do the current plan step; what you notice elsewhere becomes an issue, not a side fix.
    Every new issue of plan work becomes a step of the plan (or goes into the step it belongs to). A new group or a
    step at the level RGx.y is proposed and waits for approval; sub-steps may be added. Step numbers are permanent.
    **After every edit of the plan run `python docs/revision/planManager.py update`.**
11. **Human collaboration.** People must be able to read and edit the code and the documentation: one place for each
    thing (link or generate rather than copy), no growth in size without growth in features, regular cleanup
    (CODING_STYLE.md, *Working principles*).
12. **No windows from your runs.** A model or example run directly starts the renderer and plots and waits for a human.
    Set `EXUDYN_SUPPRESS_UI_WINDOW_OPEN=1` and `EXUDYN_OUTPUTDIRECTORY=<scratch folder>/run` for every such run; the
    runners (`runTestSuite.py`, `runTestExamples.py`, `pytest`) set them themselves. `EXUDYN_MODULE=fast` loads
    `exudynCPPfast` (no range checks, AVX2) and is for release testing only (`runTestSuite.py --fast-module`), never
    for chasing a bug: without range checks a wrong index is undefined behaviour.

### The common way - not hard rules

- **Settings**: a new setting goes into `simulationSettings` or `visualizationSettings`; `exudyn.special` only for
  experimental flags and for what acts outside the solver routines (CODING_STYLE.md §1, #3446).
- **AI use**: a C++ or Python file you create or change gets the `AI-use` header line (CODING_STYLE.md §7).

### The loop

Raise or pick an issue → put it into the plan → make the change, with its documentation and test → pass the four gates
(build, regeneration clean, the full `runTestSuite.py`, docs and plan updated) → write the log entry →
`exudev issue resolve` (before it: `git grep` the issue number and update what cites it) → present the commit overview
and wait for approval. **Commit messages are brief**: the consequences, not the low-level changes; the issues carry the
details; a plan step is named only when the commit completes it (WORKFLOW.md §9). Closing a group includes the cleanup review
of CODING_STYLE.md, *Working principles*. Details and the commit tiers: [docs/dev/WORKFLOW.md](docs/dev/WORKFLOW.md).

### Ask before

- a minor or major version bump (`exudev issue bump`); micro bumps come with `resolve`;
- a new parameter of `simulationSettings`, `visualizationSettings`, `exudyn.config`, `exudyn.special` or
  `exudyn.experimental`: evaluate whether it is the right place and the right name, propose both, and add it only
  after approval (CODING_STYLE.md §1);
- deleting or moving tracked files;
- anything under `.github/workflows/`, and anything that would reach the public GitHub remote;
- work outside the current plan step.
