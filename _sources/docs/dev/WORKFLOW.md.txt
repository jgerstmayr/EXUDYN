# Development workflow

How work is done on this repository: issue tracker, versioning, and the gates a commit must pass.
Written for Claude Code sessions, but it describes the human workflow too.

## 1. Environments

Python is **not** on `PATH` under a plain shell. Use the named conda environments:

| purpose | interpreter |
|---|---|
| **default — generators, docs and tests** | `%USERPROFILE%\Anaconda\envs\venvExuP313\python.exe` |
| **per-version test matrix** | `...\envs\venvP31x\python.exe`, x in 0–5 |

`venvExuP313` covers regeneration, the docs build, the docstring check and the test suite. Its
packages are the dependency groups in `pyproject.toml` (`pip install --group dev`, pip >= 25.1) plus
the `[tests]` extra of the locally built wheel; the recipe is in
[`docs/howTo/condaEnvironments.md`](../howTo/condaEnvironments.md). The
driver `exudev` selects the environment itself – `--py P311`…`P315`, `--py all`, or
`--env NAME` – so nothing has to be activated by hand; see
[`tools/exudev/README.md`](../../tools/exudev/README.md).

> **Check before trusting a test run.** `import exudyn; exudyn.__version__` must match
> `version.txt`. The **base** Anaconda environment carries a stale **1.10.0**, so a
> test suite run from it silently tests old binaries.

The generators and the docs build run from any shell: `.gitattributes` stores the text files with LF and checks
them out in the native form of the platform, so the line endings of a generated file make no diff.

Documentation build, from the repository root:

```bash
sphinx-build -b html . _build -E
```

The **printable documentation** is a release artifact: `exudev docs --pdf` needs a LaTeX installation with
`xelatex`, writes `dist/exudynDocumentationV<version>.pdf` (decision D17), and takes about 2.5 minutes.
`exudev docs --check` builds it and checks its LaTeX log against `tools/pdfLogBaseline.json`
(`tools/checkPdfLog.py`): an error, a missing file or character, an undefined reference, a float or a box too large
for its page and a line more than 20pt too wide fail unless the baseline has them, and the report gives the page.
It is part of gate 4 for a change to `docs/`, `definitions/` or `conf.py` (#2856). A finding that is accepted - or
one fixed, which the check reports as gone - goes into the baseline with `python tools/checkPdfLog.py
--write-baseline`, committed with the change.

### Dependencies

**numpy is the only hard requirement**, and that follows from the nature of the C++/Python
coupling — it is not a preference and should not grow.

Advanced functionality legitimately needs more: scipy, networkx, Gym, stable-baselines, NGsolve
and others. Those stay **optional**. Installing exudyn requires the minimum; a function that needs
more raises at the point of use. Today those failures are not consistently `ImportError`, which is
a known rough edge — not something to fix opportunistically.

When adding code: a new *optional* dependency behind a clear failure is acceptable; a new
*mandatory* one is not.

The **one-time setup of a clone** - `git config core.hooksPath tools/hooks` and
`python tools/setupLocalWorkspace.py` - is step 4 of
[GETTING_STARTED.md](GETTING_STARTED.md), where a reader meets it before the rules rather than
after them. Without it there is no mechanical guard against
pushing the working branch to the public repository.

## 2. The issue tracker

`tools/issueTracker/issueTracker.py` is both the issue tracker **and the source of truth for the
version number**; `exudev issue <verb>` is its command line. The issues live in
`tools/issueTracker/issues/` as JSON:

```
issues/open/2567.json        one file per OPEN issue
issues/closed/2473.json      ... per issue closed since 1 January of the previous year
issues/archive/2019.json     ... per YEAR for the older ones, written once
issues/meta.json             the date of the last change and the version it produced
releases.json                the releases, their names, and the closed-issue count each began at
```

**The version a closed issue produced is stored in it** (`resolvedInVersion`): the micro version is a running count, so recomputing every number on every run made a
published version depend on a sort by `dateResolved` — one corrected date renumbered history
and nothing said so. `python tools/checkIssues.py` recomputes and compares, and that is a check
only because the number was written down once.

**Every new issue becomes a step in the revision plan** — a new step, or part of an existing step
where it belongs; small issues may share a step. The tracker describes the issue, the plan says
when and together with what it is done.

**Proposed issues** (#3083): a contributor writes `exudev issue propose "title" "description" --type T --author NAME`,
a file without a number in `tools/issueTracker/issues/proposed/`, named by date, author and title, so that proposals of
two branches never collide and no version changes. `exudev issue add-proposed` raises them in the order of their names,
the proposer as author, and removes the files; every `raise` does this first.

**Proposed resolutions and merging** (#3083): a contribution does not resolve an issue either - two branches would produce
the same version for different code. `exudev issue propose-resolution ISSUE "release notes" --author NAME` writes a file
into `issues/proposed/resolutions/`, for an open issue by its number or for a proposed issue by its file name. After the
merge the maintainer runs `exudev issue apply-proposed`: the proposed issues are raised, then the resolutions applied in
ascending issue number, each with the date of the merge - the version describes what the main branch contains from then
on - and the contributor, who did the work, as author of the raised issue and as resolvedAuthor. It stays a deliberate
command, as it changes the version; while proposals wait, every `resolve` says so and names the command.
`python tools/checkIssues.py --contribution BASE` refuses a branch that changes the numbered issues (`open/`, `closed/`,
`archive/`, `meta.json`), `releases.json`, the version files, `CHANGELOG.md` or `trackerlog.md`; the GitHub workflow
`contribution.yml` runs it against the base branch on every pull request from a fork, not on the maintainer's own
branches, which resolve issues (#3084). A conflict in a generated file is never merged by hand: take the maintainer's
version and run `exudev generate`. A second branch of the maintainer follows the same rule: it proposes, and the main
branch raises and resolves.

The tracker finds its files from its own location, so `exudev issue` runs from any directory.

### API

**From the command line**, which is the way to use it:

```powershell
exudev issue list --open --type FIX --effort LOW    #the list a triage pass works from
exudev issue show 2566
exudev issue raise "title" "description" --type FIX --effort LOW --author Claude-JG
exudev issue extend 2566 "what the analysis turned up"
exudev issue remark 2566 "duplicate of #2134, check before starting"
exudev issue resolve 2566 "what was done" --author Claude-JG     #bumps the micro version
exudev issue defer 3016 2029-01-01 "why it waits" --author Claude-JG   #waits on purpose; list --open and triage leave it out
exudev issue close 2566 "duplicate of #2134" | "superseded by ..." | "won't fix, because ..."
exudev issue triage                                #the open issues by type and effort
exudev issue plot                                  #the issues over time: total, closed, open; bugs and fixes
exudev issue bump --minor | --major | --to 2.0     #start a RELEASE (maintainer decision)
exudev issue html                                  #write tools/issueTracker/trackerlog.html (ignored by git), e.g. after a checkout
exudev issue serve                                 #the same in a browser, read AND write
exudev issue mode --release | --dev                #the build mode, see §3
```

`exudev issue serve` opens a local page (`http://127.0.0.1:8099/`, standard library only) that
lists, searches and filters the issues and writes through the same functions as the verbs above
— which is the tool for a backlog pass, where a command line is not. It answers on the loopback
interface only, and **deleting an issue is not on it**: that stays a file operation with a commit
behind it.

`exudev -n issue resolve ...` prints what it would do and writes nothing — worth using before
anything that touches the version.

**The same through the API**, which the CLI calls and which a script can import:

| call | effect |
|---|---|
| `RaiseIssue(issueName, description, issueType='EXTENSION', fileName='', lineNumber='', deadline='', author='JG', priority='')` | appends a `RAISED` issue; default deadline +180 days |
| `RaiseIssueDict(issueDict)` | same, full control over fields |
| `ResolveIssue(issueNumber, notes='', author='JG')` | marks `RESOLVED`, stamps date, **bumps the micro version**; `notes` becomes `releaseNotes` and the working remarks are cleared |
| `CloseIssue(issueNumber, reason, author='JG')` | closes without resolving; the reason is mandatory and becomes `releaseNotes` |
| `ExtendIssue(issueNumber, text, author='JG')` | appends a dated paragraph to the description of an OPEN issue and changes nothing else (R8.3.3) |
| `RemarkIssue(issueNumber, text, author='JG', replace=False)` | writes `workingRemarks` of an OPEN issue; appends by default (R8.5.3) |
| `ChangeIssue(issueNumber, key, value)` | change one field; the enum fields are checked here too |
| `ModifyDictIssue(issueDict)` | replace a whole issue (needs `number`) |
| `GetIssue(n)` / `GetIssues()` / `NumberOfIssues()` | read-only |
| `VersionString()` / `GetMajorMinorMicroVersion()` | current version |

Fields: `number, issue, author, status, description, type, priority, date raised, deadline,
date resolved, resolved author, file, line, releaseNotes, workingRemarks, effort`.

> **Two kinds of note, two fields**. `releaseNotes` is written when
> the issue **closes** and is **published** — in `docs/generated/trackerlog.md` and, later, in
> `CHANGELOG.md`. `workingRemarks` is what the work knows meanwhile: *duplicate of #2134*,
> *marked for deprecation*, *check whether this still happens*, *part A solved, B open*. It is
> worthless once the issue closes, so `ResolveIssue` and `CloseIssue` **clear** it, and
> `RaiseIssue` refuses a release note: there is nothing to release yet.

> **Issue texts carry the description and the effective decision**, never "maintainer DATE: ..."
> or a quote - the same holds for the release notes and the commit messages. Who decided what and
> when goes into the plan and the log.

> **`effort` sorts the backlog**, in human working hours without AI assistance:
> `LOW` within 2, `MEDIUM` within 16, `HIGH` within 40, `HUGE` above 40. It is a classification
> and not an estimate anyone is held to; empty means not classified. `priority` is a separate
> question and may stay empty, as it does for most issues; when set, it is one of `LOW`, `NORMAL`,
> `HIGH`, enforced wherever an issue is written.

> **Extending an issue instead of rewriting it.** When the first analysis turns up more than the
> issue says, `ExtendIssue` appends it with the date and the author. It refuses a closed issue:
> that text has already been published, so it is reopened or superseded, never rewritten.

> **Author attribution.** When Claude raises or resolves an issue on the maintainer's behalf, pass
> `author='Claude-JG'` to **both** `RaiseIssue` and `ResolveIssue` — the two fields are separate
> (`author` and `resolved author`), so both need it. `JG` alone means Johannes worked it himself.
> This keeps the tracker honest about who did what without needing a separate audit trail.

The value lists live in `issueTracker.py` (`issueStatuses`, `issueTypes`, `issuePriorities`,
`issueEfforts`); the list below is what they hold, and the code decides when the two differ:

- `status`: `RAISED`, `RESOLVED`, `CLOSED` — `CLOSED` means everything except resolved (obsolete, won't fix, duplicate, superseded, not reproducible, abandoned), with the kind in the mandatory reason
- `type`: `BUG, FIX, CHANGE, EXTENSION, IMPROVEMENT, TESTING, DOCU, EXAMPLE, CHECK, IDEA`
- `priority`: `''` (none), `LOW`, `NORMAL`, `HIGH`
- `effort`: `''` (not classified), `LOW`, `MEDIUM`, `HIGH`, `HUGE`

#### `BUG` vs `FIX` — the distinction is user-facing

`BUG` is not "anything broken". It is reserved for defects a *package user* has to know about,
because they explain why something silently did the wrong thing:

- a solver, formulation or model gives **wrong results**;
- something **crashes** during a simulation;
- a documented feature does not work at all, with no clear message.

`FIX` covers everything that is merely annoying to *us*: a build that does not compile, a
packaging or CI defect, documentation drift, a feature unavailable in some mode. These are
visibly failing with the cause in the message, so a user never mistakes one for correct output.

Why it matters mechanically: `ConvertToMarkdown`/`ConvertToHTML` select on `type == 'BUG'` to build
the open-bug list and the "resolved BUG" lines of the release notes. Anything typed `BUG` is
therefore published to users. Mistyping a build defect as `BUG` costs them attention for
something that could never have affected their results; mistyping a wrong-result defect as `FIX`
hides it.

When the cause is not yet known, prefer `BUG` — it is the safe direction.

### What a tracker write touches

Every verb that changes an issue rewrites the pages; only a verb that **closes** an issue moves
the version, because the micro version is the count of closed issues.

| file | written by | in git |
|---|---|---|
| `tools/issueTracker/issues/open\|closed/<n>.json` | the verb itself | yes |
| `tools/issueTracker/issues/meta.json` | every verb (date and version of the last change) | yes |
| `tools/issueTracker/trackerlog.html` | every verb (`ConvertToHTML`) | **no** — a local overview |
| `docs/generated/trackerlog.md` | every verb (`ConvertToMarkdown`) | yes — the published issue list, every release **before** the current one, in full |
| `CHANGELOG.md` (repository root) | every verb (`ConvertToChangelog`) | yes — the **current** release for users, with a table of all of them |
| `version.txt` | `resolve`, `close`, `bump`, `mode` | yes |
| `src/Autogenerated/versionCpp.cpp` | the same | yes |
| `tools/issueTracker/versionName.txt` | the same | yes |
| the version line of `README.rst` | the same | yes |
| `tools/issueTracker/releases.json` | `bump` only | yes |

**Nothing else.** `exudev docs` renders `docs/` to HTML and writes no tracker file; it only
*reads* `docs/generated/trackerlog.md`, which the tracker had already written. So after raising
an issue the working tree carries the new issue file, `meta.json` and `trackerlog.md` — and if
that issue is deleted again by hand, `trackerlog.md` still lists it until the next tracker write
regenerates it (`python tools/checkIssues.py` does not regenerate; any verb does).

**Deleting an issue by hand** is legitimate for the NEWEST open issue, which is why nothing
automates it: its number is simply handed out again. A gap anywhere else is reported by
`tools/checkIssues.py`, and a CLOSED issue must never be deleted — it is one count of the micro
version and its number stands in a released changelog.

> **An issue file can be read and even edited by hand** — that was the point of R8.5 — but go
> through `exudev issue` where a verb exists: it checks the enum fields, moves a closed issue from
> `open/` to `closed/`, and rewrites the version files, which a hand edit does not.
> `python tools/checkIssues.py` says whether the store is consistent; it runs in the commit gate.

### What next?

Answer in this order:

1. The open `BUG`s: `exudev issue list --open --type BUG`.
2. The open issues by priority, `HIGH`, then `NORMAL`, then `LOW`: `exudev issue list --open --priority HIGH`, ...;
   `exudev issue triage` gives the open issues by type and effort.
3. The *Next steps* of the current revision plan, `docs/revision/exudynRevisionPlan1.15.md`.

## 3. Versioning

**The micro version is derived, not written.** `GetMajorMinorMicroVersion()` counts the closed
issues (resolved or closed) and subtracts the baseline for the current minor version, so **resolving an issue *is* the
version bump**. `ResolveIssue()` then rewrites, in one pass, the files of the table in §2 *What a tracker write
touches*; `version.txt` at the repository root is the single version source, `src/Autogenerated/versionCpp.cpp` the
version exudyn reports at runtime, `tools/issueTracker/versionName.txt` the jazz-musician release name. Never edit any
of them by hand.

### How a version is named in prose (maintainer, 2026-09-22)

Two audiences, two forms, and mixing them is what confuses people:

- **for users** — name the **release that ships a feature**: *"since 1.12"*. A micro
  version such as 1.11.238 is a number they cannot install, and telling them one they cannot
  get from `pip` is worse than telling them nothing.
- **for development** — name the **exact version**: *"since 1.11.238"*. That is what the
  colleagues on the internal GitLab run, it is checkable against `version.txt`, and the
  changelog carries it for every issue anyway.

So the manual, the landing page and the {ref}`revisions chapter <sec-revisions>` say *1.12*;
`CHANGELOG.md`, the issue tracker and notes between developers say *1.11.238*. Since the micro
version only ever grows, a reader comparing the two still gets the order right.

**1.12 is not a public release** (decision D16): it marks the completion of the 2026 revision
and stays internal — no PyPI wheels, no GitHub release. **1.13** is the first published release
after 1.11; how a release is made is in [RELEASE.md](RELEASE.md).

### Release mode vs development mode

`versionDev` in `tools/issueTracker/issueTracker.py` selects one of two intended
modes. Both are kept; this is not a leftover switch.

| mode | `versionDev` | version | modules built |
|---|---|---|---|
| **release** | `''` | `1.11.14` | `exudynCPP` **+** `exudynCPPfast` (Windows and Linux x86-64) |
| **development** | `'.dev1'` | `1.11.14.dev1` | one `exudynCPP`; `exudynCPPfast` only on Python 3.13 |

Switch with `exudev issue mode --release` or `exudev issue mode --dev`; it sets `versionDev` and rewrites the
version files.

Two things follow from a switch:

- **The version string changes**, so the version line of `README.rst` picks up (or loses) the
  `.dev1` suffix when the tracker stamps it — see §8 gate 2 on ordering.
- **A `.dev1` version is not installed by a plain `pip install exudyn`** — only with `--pre` or an
  exact version. A development build therefore cannot reach users by accident.

Use development mode for ordinary work: outside Python 3.13 it builds one module instead of two
and is roughly 2× faster. Switch to release only when producing a release ([RELEASE.md](RELEASE.md)).

**Starting a release is the maintainer's decision**, and it is one command:

```powershell
exudev issue bump --minor              #1.11 → 1.12
exudev issue bump --major --name ...   #1.11 → 2.0
```

It appends the release to `tools/issueTracker/releases.json` with the current count of closed
issues as its baseline, and the micro version restarts at 0. Claude asks first, every time.

## 4. Branches and remotes

| branch | purpose |
|---|---|
| `master` | the releases, on GitHub and on the internal GitLab; it only moves at a release, by a fast-forward to the release commit - **never commit here** |
| `v2-dev` | the working branch; the name is historical (the 2026 revision was planned as 1.11 → 2.0) |
| `release/*` | a rehearsal of a release on GitHub, deleted afterwards ([RELEASE.md](RELEASE.md)) |

```
origin  →  git@<internal-gitlab>:<group>/exudyn.git   internal   (v2-dev tracks origin/v2-dev)
github  →  git@github.com:jgerstmayr/EXUDYN.git     public     (master tracks github/master)
```

`origin` is the internal server, so a bare `git push` from `v2-dev` syncs there — the safe default,
and the normal thing to do. The internal repository carries **full history**.

- Work on `v2-dev`; never commit on `master`.
- Push `v2-dev` to `origin` freely. It does not go to GitHub: `tools/hooks/pre-push` refuses any
  push to GitHub but `master`, `release/*` and tags, where `core.hooksPath` is set — see
  [GETTING_STARTED.md](GETTING_STARTED.md), and tell anyone you add to the server.
- `master` and the tags reach GitHub at a release, in the order of [RELEASE.md](RELEASE.md): `master`
  first, the tag and PyPI only after GitHub CI is green.
- Claude never pushes to any remote, under any circumstances, and announces network access first.

## 5. Testing

What the suites are, which of them a change has to run, and what a test model looks like.
The gates that require them are §8.

### Which tests run when

| run | what | how |
|---|---|---|
| commit gate / pull request | test models without the slow ones and without optional packages | `runTestSuite.py --fast` (12 s) or `exudev pytest --gate` |
| full local check | all test models and mini examples, and the tests that are not models - graphics, settings, dialogs, tools | `exudev test` (about 100 s serially) and `exudev pytest` (about 30 s) |
| graphics | what the renderer would draw, every item through its MiniExample, small raytraced images, images of the OpenGL renderer in a hidden window (skipped without an OpenGL context) | `exudev pytest --graphics` (15 s); `--record` after an intended change, then read the diff of `python/testing/graphicsReferences/` |
| performance of the items | every MiniExample, the solver timers | `exudev perf --mini` (regular), `--full` for a comparison, `--compare LOG1 LOG2` |
| performance over versions | the performance tests, before and after a change expected to matter, regular and fast module | `exudev perf` and `exudev perf --fast`, then `exudev perf --history-add LOG ...`: the run goes into `python/logs/performance/performanceHistory.json`, and `performanceHistory.md` shows the tables and plots (#3079); an older version, down to 1.11, installed in an environment of its own: `exudev perf --env ENV -- --tolerant` (#3080) |
| linear algebra | the vector, matrix and transformation operations of the build, in ns per call, over vector sizes across the threading limit, single- and multithreaded; before and after a change of `src/Linalg` | `exudyn.special.RunLinalgBenchmark(minimumTime, numberOfThreads)`, also with `EXUDYN_MODULE=fast` for the fast module (#3410) |
| nightly / release | models, performance tests, all examples and the pytest files | `exudev build --complete`, or `exudev release`, which calls the runners |
| fast module | the test suite and the performance tests with `exudynCPPfast`, and the performance tests with the regular module, when a group or a significant step is completed and before a release (#3296, #3299) | `exudev build --fast`, `exudev test --fast` (also `--parallel`), `runPerformanceTests.py --fast-module`; then `tools/recordAVX2References.py --write`, see §8 |
| examples | all examples, in parallel, as an API check | `exudev examples`, i.e. `runTestExamples.py` (`--serial`, `--parallel=N`, `--timeout=S`, `--exit-code`) |
| C++ unit tests | the `lest` tests in `src/Tests/` | only in a build with the `performUnitTests` switch, or the VS `Debug` configuration; then `runTestSuite.py` runs them |

The two lists behind this live in `runTestSuiteRefSol.py` as data - `SlowTests()` (measured,
above 1.2 s) and `OptionalPackageTests()` (needs ngsolve, stable-baselines3, ...) - and are read
both by `--fast` and by the pytest markers, so the two runners always skip the same models.
`pytest` additionally marks `sensitive` and `unresolvedOnLinux` from the same file. A model that fails because a
package of the `[tests]` extra (`testRunnerTools.testsExtraPackages`: ngsolve, h5py, scipy, ...) is not installed is
skipped by both runners and listed with the package, decided by its error through
`testRunnerTools.MissingTestsExtraPackage()`.

**The models are not the slow part of a nightly run**: the examples and the performance tests take most of its
time.

### Where a test goes: test model or `python/testing/`

**A test of what a user does with Exudyn is a test model** in `python/TestModels/`: an item, an
output variable, a sensor, a solver setting, a utility such as `SystemEnergy` - including what it
refuses and with which message. Users search the test models for examples; a test of the energy
output variables in `python/testing/` is one they never find. The test model shows the use and
reports one number (§*What a test model looks like*); a refused input is shown with `try`/`except`
and counted in the result. (Maintainer, 2026-10-01, #2202.)

**`python/testing/` is for what is not an example**: the tools, the generators and the definitions,
the renderer, dialogs and settings, the runners, and comparisons between two code paths of the core
(such as `test_connectorInterface.py`, the connector interface against its legacy path) - tests that
need pytest's parametrization, fixtures or `pytest.raises` over internals a user does not touch.

### The folder of a test model

The test models are in the 16 subfolders of `python/TestModels/` by the **feature they test**; the folders and what
each holds are listed in `testModelFolders` of `tools/generators/examplesDocsEmitter.py`, which writes the index of
the documentation from them. A new folder is added there, and with the maintainer's approval. A model that tests
several things goes into the folder of the **first** that applies (maintainer, 2026-12-10, #4019):

1. `symbolic`, `userFunctions` - a model whose subject is the symbolic or the user-function interface;
2. `solvers`, `analysis` - a solver, a solver setting, an analysis (eigenvalues, linearization, bifurcation, ...);
3. `contact`;
4. `robotics`;
5. `geometry` - exudyn.geometry, the CAD geometry;
6. the body type: `ancf`, `beams`, `solids`, `fem`, `ffrf`;
7. `connectors` (with the loads);
8. `rigidBodies` (with the joints and constraints);
9. `graphics`, `system`.

The file name is unique over all folders: the reference values in `runTestSuiteRefSol.py`, the logs and the
pytest markers address a model by its bare name, and `testRunnerTools.ModelPaths` refuses a name that is in two
folders. A model finds its data from its own file, `os.path.join(os.path.dirname(os.path.abspath(__file__)), '..',
'testData', ...)`, so that it runs from any working directory; `testData/` and the library `modelLibrary.py` stay
in the root of `python/TestModels/`.

### What a test model looks like

A test model is an ordinary Exudyn script that says **one** thing about itself and reports **one**
number. That is three lines, and nothing is imported from
`python/testing/`:

```python
testIsActive = exu.sys.get('testIsActive', False)   #True only while a runner runs this file
...
simulationSettings.solution.file.write = not testIsActive
...
if not testIsActive:
    SC.renderer.Start()
    SC.renderer.RestoreSavedState()
    SC.renderer.DoIdleTasks()
    ...
    SC.renderer.Stop()
...
exu.Print('solution of myTest=', testResult)
exu.sys['testResult'] = testResult
```

- **`exu.sys` is the channel.** It is a dictionary the C++ side owns and Python can read, it lives
  as long as the interpreter, and it is reserved for the system, so no model can collide with
- **The renderer calls stay behind `if not testIsActive:`.** The runners suppress windows anyway
  (`exu.special.userInterface.SuppressAll(True)`), but a test is worth running **with** graphics
  by hand, and the branch is what makes that possible.
- **A test model of a simulation shows it when run directly** (#3321): with
  `simulationSettings.solution.file.write = not testIsActive` and `if not testIsActive: mbs.SolutionViewer()`
  after the solve, and graphics where the model has none - a body made by `CreateRigidBody` with an inertia is
  drawn already, the contact items draw their shapes with the `contact.show...` settings if their visualization has `show=True`
  (default False, #3326), a sphere with
  `addEdges=True` shows its rotation. A reader sees what the model does and checks the result by eye.
  A contact test model or example shows a `graphics.CheckerBoard` ground, in the graphics of the existing ground
  (never a new item), and shadows (`SC.visualizationSettings.openGL.light0.shadow = 0.2` to `0.3`).
- **An example that computes for more than a few seconds starts the render window before the solver**
  (`SC.renderer.Start()`, `SC.renderer.DoIdleTasks()`, `mbs.SolveDynamic(...)`, `SC.renderer.DoIdleTasks()`,
  `SC.renderer.Stop()`), so that the user sees it run instead of a frozen console.
- **A test model takes less than 0.5 s in the suite** (maintainer, 2026-12-08): with `testIsActive` it runs a
  short version - fewer points, steps or harmonics, a check at a few points instead of along a branch - and the full
  run reproduces the analytic values and the figures (`rotorUnbalanceTest.py`: 10 s in full, 0.5 s in the suite).
- **The result is the model's own number, and the reference lives in
  `python/testing/runTestSuiteRefSol.py`** - not in the model. Print it with a name: that is what
  lets a reference be recomputed without running the suite.
- **Never scale a result to make it fit the tolerance.** If a model needs a wider one, say so:

  ```python
  exu.sys['testTolerance'] = 5e-7   #with the reason, in a comment
  ```

  This is an absolute tolerance and it replaces the default for that model, in the suite, in
  `pytest` and in the parallel path alike. Multiplying the result instead - which one model did
  - hides the tolerance inside the number the test compares,
  and the reference solution then has to be a scaled number nobody recognises.

A **mini example** is generated from `definitions/` and only writes `exu.sys['testResult']`; a
**performance model** additionally calls `testRunnerTools.AddTiming(name, mbs, result)` once per
simulation run and sets `simulationSettings.show.computationTime = True`, so that the regular module records the
solver sub-timers of each run. The log of `runPerformanceTests.py` ends with a section `#JSON`: the version and
module, the machine and its load before and after, each test file and each run with its solver time and sub-timers
(#3078); `python/testing/performanceHistory.py` reads it, and the CPU TIME of each file from older logs without it.
With `--tolerant` the runner measures an older installed Exudyn with the models of today: a model that raises is
skipped and a result that differs is recorded (#3080); the log is named `..._tolerant.txt`. A version before the
renames of 1.12.256 does not run them; its runs of 1.11.0 and 1.12.0.dev1 are in the history.

### pytest

`pytest` (from the repository root, configured in `pyproject.toml`) runs
`python/testing/test_testModels.py`: one test case per test model and per mini example, each in
its own interpreter, judged against the same reference values, tolerance factors and
sensitive/unresolved lists as `runTestSuite.py` - those have one definition in
`runTestSuiteRefSol.py` and `testRunnerTools.BaseTolerance()`. `exudev pytest` leaves this file out, since
`exudev test` runs the same models; `exudev pytest --models` or `-k` includes it.

```
pytest                       all models and mini examples
pytest -k ANCF               a subset by name
pytest -n 8                  with pytest-xdist, in 8 processes
pytest -k plotSensorTest -s  one model with its output
```

`pytest` and `pytest-xdist` are **dev tools**: install them yourself (`pip install pytest
pytest-xdist`); neither the package nor `runTestSuite.py` needs them. **Do not start pytest with
`python/` as working directory** - the untracked scratch file `python/pytest.py` would shadow the
pytest module.

`runTestSuite.py` stays the runner for the commit gate and the release log: it writes the release-
named log, the coverage report and the overview table, and its exit code is what CI checks.

### Running the suite in parallel

`runTestSuite.py --parallel` runs every test model in its own interpreter; `--parallel=N` sets the
number of workers (default: half the cores, at least 2, at most 8); it starts the models of SlowTests() first. It is
possible because every model writes into its own
output directory (`exudyn.config.outputDirectory`).

The log reports the models in the order of the reference list, whatever order they finish in, so
log and exit code do not depend on scheduling. **The gating run stays serial by default**: models
whose linear algebra runs with several threads differ in the last digits with one thread per worker; they are listed
in `SerialTests()` of `runTestSuiteRefSol.py` and run after the others in the interpreter of the suite. Use `--parallel` while developing, and the serial run for a commit gate.

### Reproducible vs sensitive tests

**All three runners take `--exit-code`** and return non-zero when something fails - CI depends on
it, and without it CI cannot fail at all. `runTestExamples.py` and `runPerformanceTests.py` have
it too. The `exudev` driver passes the flag always, with no way to
turn it off, and so do the CI jobs: `.gitlab-ci.yml` through `tools/ci/buildManylinux.sh`, the GitHub
wheels through the `test-command` of `[tool.cibuildwheel]` in `pyproject.toml` (#2907).

Two of the three mean *nothing NEW broke* rather than *everything passed*. For the examples the
exclusions are `testRunnerTools.KnownExampleFailures()` - empty: an example that needs a missing optional package
or a file nothing produces is skipped by `ExampleSkipReason()` instead (#2507) - and an entry that starts passing is
reported as a **dead exclusion** by name, so the list shrinks instead of rotting. For the test suite it is the sets
below. `runPerformanceTests.py` excludes nothing.

**The diagnostics of a run.** `runTestSuite.py` and `runTestExamples.py` write the counts of `exudyn.diagnostics`
(manual, *Diagnostics: what happened in a run*) of each model into their logs and the totals at the end, and report
the events that are new or grew against `python/testing/diagnosticsBaseline.json` - a remark, not a failure.
`--write-diagnostics-baseline` makes the totals of the run the baseline; it is written from a full Windows run in
venvExuP313, renewed when the remarks list events that a change brought on purpose (a test model that provokes a
warning, a new deprecation), because a run without ngsolve or Pardiso, as on Linux, has fewer events and no remarks of
its own.

**The solver statistics of a run.** The overview tables of `runTestSuite.py` show per test model and mini example the
Newton iterations / Jacobians of `exudyn.diagnostics.solverStatistics` (column `it / jac`) and the reference counts of
`python/testing/runTestSuiteRefStatistics.py` (column `reference`), with the totals below each table; a change of a
solver setting or of its default shows there. `--record-statistics` writes the counts of the run as the reference (the
models that did not run keep theirs), `--statistics-json=FILE` writes all counts per model into a file, and
`runTestSuite.py --compare-statistics A B [--threshold=0.1]` lists the models whose iterations or Jacobians differ by
more than the threshold (and at least 5) between two such files, or a file and `runTestSuiteRefStatistics.py`.

Not every test is reproducible across machines:

- **contact and friction models** are chaotic; a different machine gives a materially different
  error, and the size of that error says nothing about correctness

Those are listed in `SensitiveTests()` in `runTestSuiteRefSol.py`. They still run, and their
failures are reported prominently — but they **do not set the exit code**, because a scheduled run
that goes red at random is an alarm nobody reads. Tests needing a looser but still meaningful
tolerance go in `TestExamplesToleranceFactors()` instead.

`SensitiveTests()` is currently **empty and needs populating from evidence**: run the suite on
Windows, Linux and macOS and compare per-test `ERROR` values; anything varying by orders of
magnitude belongs there. Do not populate it by matching file names — contact/friction/eigen matches
about a third of the suite and would gut the gate.

### The third list: known platform differences

`UnresolvedOnLinux()` and `UnresolvedOnMacOS()` hold tests that fail on Linux x86-64, or on macOS and Linux ARM,
against the Windows reference values for a **reproducible** reason that has not been found yet.
`UnresolvedOnLinux()` is empty; `UnresolvedOnMacOS()` contains it and the models whose result on arm64 comes from a
third-party eigenvalue solver. `UnresolvedOnLinuxFastModule()` holds the models whose result under the fast module
on Linux differs from the AVX2 reference values of the Windows fast module, and applies under the fast module only.
An entry is excluded from the exit code **on its platform only**; on Windows they must
still pass, since that is where the reference values come from. Marked `L` in the overview table,
against `*` for sensitive.

The distinction matters: sensitive tests are non-deterministic and can never be pinned down;
these have a cause and are scheduled for investigation. The
list should shrink, and every entry removed is a real fix — treat it as a debt register, not an
exemption.


## 6. Continuous integration

| leg | how it is covered |
|---|---|
| **all four platforms**: Windows, Linux x86_64 and ARM, macOS; cp311–315 | GitHub Actions `wheels.yml`, on a push to `master`, a pull request, weekly on `master`, or *Run workflow* - at a release, and in its rehearsal on a `release/*` branch as a release build ([RELEASE.md](RELEASE.md), #2922) |
| **Linux x86_64, cp311–315** | `.gitlab-ci.yml`, on the internal GitLab's shared Docker runners |
| **Windows x64** | this development machine; `exudev build --complete --fast` weekly - with the fast module, which a development version has for Python 3.13 only - and `exudev release` at a release |
| **macOS** | GitHub CI; a real Mac for the manual check of the dialogs ([GUI_MANUAL_CHECK.md](GUI_MANUAL_CHECK.md)) |
| **docs** | GitLab's `docs` job builds sphinx with `-W` and does not deploy; GitHub Pages and Read the Docs build from `master` |

**Nothing is triggered by an ordinary push to `v2-dev`.** GitLab pipelines start from the weekly
schedule, the *Run pipeline* button, or a tag. The schedule itself lives in the GitLab UI, not in the file:
**Settings → CI/CD → Schedules**, target branch `v2-dev`. If that schedule is deleted, CI silently
stops and the repository looks exactly the same — worth checking if the pipeline list goes quiet.

The Linux job runs `tools/ci/buildManylinux.sh <pyTag>` **inside** the manylinux image, which is
also what the local docker path uses, so a CI failure reproduces locally with one command:

```bash
exudev linux            # all five, via docker + WSL; exudev -n linux prints the docker command
```

Regular CI sets `EXUDYN_NOFAST=1`, which skips the `__FAST_EXUDYN_LINALG` binary and roughly halves
build time. Ordinary test runs do not exercise that binary. **Release builds must not set it.**

### The sanitizer job

`sanitizers_linux` builds Exudyn with **AddressSanitizer and UndefinedBehaviorSanitizer** and runs
the test suite against it. For a library that calls arbitrary user
callbacks from C++ and hands out references into its own storage, this is the job that turns
*"it crashed with no message"* into a file and a line.

```bash
bash tools/ci/buildSanitizers.sh python3          # also runs locally, in WSL
```

Four things about it are worth knowing before reading a red run:

- **No `setup.py` change was needed.** The flags travel in `EXUDYN_EXTRA_COMPILE_ARGS` and
  `EXUDYN_EXTRA_LINK_ARGS`, which `setup.py` already appends to every extension. `CFLAGS` does not
  work there.
- **`-O1`, not `-O3`.** That alone found #2506 on the first build, before a single sanitizer check
  ran: `RaytracingSettings::maxNThreads` had no out-of-class definition, which `-O3` hid by folding
  the constant and `-O1` turned into a module that would not load.
- **`LD_PRELOAD` carries libasan *and* the compiler's libstdc++.** Python is not instrumented, so
  the ASan runtime has to come first; and if the interpreter brings its own C++ runtime - every
  conda python does - ASan intercepts `__cxa_throw` against the wrong libstdc++ and aborts with
  `CHECK failed: ... real___cxa_throw != 0`, which looks like a finding and is only a mismatch.
- **`detect_leaks=0`.** CPython and numpy hold allocations until exit by design; memory *errors*
  are still caught, only the exit-time leak report is off.

The job **is a gate**: it may go red and stop the pipeline, as its runs over the test suite are clean, so a finding
is new and worth stopping for. The run log is kept as an artifact whether the job passes or fails - the log *is* the
result.

## 7. Commit tiers

| tier | when | gates |
|---|---|---|
| **sync** | `v2-dev` only, knowingly non-working, to move work between machines | none — but the message must be prefixed `WIP:` and say what is broken |
| **normal** | the default for every real change | all four gates in §8 |
| **release** | a minor version advance, i.e. an Exudyn *Release* | §8 plus the full `Examples` run, the suite with `--compile-exports` (the C++ export compiled, #3798), the wheel matrix across P311–P315, and maintainer sign-off |

## 8. The four gates for a normal commit

Run in this order; stop at the first failure.

### 1. The build succeeds

Required for any change to C++, `setup.py`, or `msvc/cppsrc.vcxproj`. VS2022
`Debug|x64` or `Release|x64` from `exudyn.sln` (created by `tools/setupLocalWorkspace.py`), or
`exudev build` (add `--fast` for the `exudynCPPfast` module, which is opt-in).

**Stale binaries: nothing to do by hand.** A header change rebuilds because the
`Extension` lists every header in `depends=` (#2427), and a change of compiler OPTIONS is caught by
`build/exudynBuildFlags.txt`, which makes `setup.py` delete the objects and the linked modules
before compiling (#2468). Deleting `build/temp.*` alone is not enough for a flag change: `build/lib.*` keeps the
previously linked `.pyd` and the wheel is assembled from that. If you ever doubt a measurement, delete the whole
`build/` directory; that is always sufficient. Note that `pip wheel` hides the build output which would tell
you what happened, unless you pass `-v` or the build fails.

### 2. Regeneration is clean — and runs *after* `ResolveIssue`

> **Order matters.** `ResolveIssue` bumps the micro version and rewrites `version.txt`, the
> version line of `README.rst` and `docs/generated/trackerlog.md`; the wheel in your environment
> then holds the previous version, which the stub gate refuses to compare against. Resolve, then
> regenerate, then build.
>
> The working order is: **resolve the issue first, then regenerate, then commit.** During
> development, run the generators as often as you like; the run that matters is the last one.

Use the tool:

```bash
python tools/regenerate.py           # regenerate and report
python tools/regenerate.py --check   # the same, and fail on Tier 1 drift (CI)
```

It validates `definitions/`, runs every generator and emitter in the required order from any directory - the order
lives in one place, the stages of `tools/generators/generate.py`; do not run the scripts by hand - and classifies
every difference against HEAD (its lists `tier1Paths`, `tier2Paths`): **Tier 1** (the API surface) fails with exit 1
under `--check`, **Tier 2** (documentation, and the scripts of the notebooks in `python/Examples/notebooks`) warns,
anything outside both tiers is reported as an unexpected gap in the manifest. `--no-run` checks
without regenerating; `--python` selects the interpreter. It ignores modifications outside the two
tiers as unrelated work, and ignores files that differ only in their `@date ... (last modified)`
line — but never excuses a real change inside a tier, however the file got that way.

If your change added an `import` of a third-party package anywhere in `exudyn/`, `TestModels/` or
`Examples/`, also run:

```bash
python tools/checkExtras.py --check
```

It compares the `[project.optional-dependencies]` extras in `pyproject.toml` against the
imports actually present in the code and fails if something is installed by no extra — so
`pip install exudyn[tests]` and `pip install exudyn[all]` cannot quietly stop being sufficient.
A fresh environment is set up with those extras rather than a hand-written package list; see
[../howTo/condaEnvironments.md](../howTo/condaEnvironments.md).

If your change touched any file under `python/exudyn/`, run the linter:

```bash
python tools/checkPython.py --check
```

It runs **ruff** with the rule set fixed in `pyproject.toml` — `F` (pyflakes: undefined names,
names defined twice, unused imports) and `E4`/`E7`/`E9` (import placement, `== None`, bare
`except:`, a file that does not parse), and nothing about formatting — and compares the result
against `tools/ci/ruffBaseline.txt`. The findings that existed when the check was introduced are
tolerated; a **new** one fails. The baseline is meant to shrink: after fixing findings, regenerate
it with `python tools/checkPython.py --write`, and the tool tells you when that is due.
`--all` lists every finding by rule, ignoring the baseline. ruff is in the `lint` dependency group
(`pip install --group lint`); the check fails rather than passes if it is not installed.

If your change touched the **stub files** or anything that generates them (`definitions/`, the
emitters), also run:

```bash
python tools/checkPython.py --stubs --check
```

It runs **mypy's `stubtest`**, which imports the module and compares it name by name and signature
by signature against `__init__.pyi` and `symbolic.pyi`. Two allowlists: `tools/ci/stubtestNoise.txt`
is curated (the dunders pybind11 adds to every class, the typing helpers that exist only in the
stub) and `tools/ci/stubtestBaseline.txt` is the generated backlog, regenerated with
`--stubs --write` and meant to shrink.

> **This check reads the INSTALLED package**, as do `runTestSuite.py`, `pytest` and
> `runTestExamples.py`: they all `import exudyn` from site-packages, never from `python/exudyn/`.
> A change under `python/exudyn/` therefore proves nothing until the package is installed — a
> passing gate on an uninstalled change is a gate that tested the previous version.

If you **added, removed or renamed a `.cpp` file**, do it in `msvc/cppsrc.vcxproj` — the
Visual Studio project is the source of truth for the compile list — and then regenerate the list
`setup.py` actually builds from:

```bash
python tools/gen_sources.py          # rewrites sources.json
python tools/gen_sources.py --check  # CI mode: fails on any disagreement
```

It compares the vcxproj, `sources.json` and the files on disk **case-exactly**, because
`src/tests/X.cpp` and `src/Tests/X.cpp` are the same file on Windows and two different ones on
Linux. Commit `sources.json` with the change; an sdist without it cannot build. The `minimal`
list in that file is *not* derived — `--minimal` also defines `EXUDYN_MINIMAL_COMPILATION`, so it
still has to be kept in sync with the C++ `#ifdef`s by hand. `exudev minimal` builds it in a scratch copy and fails at
the link when a file of the list calls a source missing from it; it takes about 90 s and runs in `exudev release`,
not in the gates of a commit - run it by hand after adding a source that a file of the minimal list calls.

### 3. The full test suite passes

```bash
python tools/exudev --no-conda test --env venvExuP313
```

`exudev test` runs `python/testing/runTestSuite.py`, serially, in about 100 s; it runs **in full, before every commit,
never as a subset**. Record the failed-test count and compare it against the run before the change.

Two things that will otherwise look like breakage:

- **A run that suddenly takes minutes**: check the versions of numpy and scipy and the BLAS threads in the header of
  the log before looking for a regression in Exudyn; scipy 1.18.0 with the numpy of conda once made the suite take
  over 10 minutes, scipy 1.18.1 from pip runs it as fast as 1.15.2 (#3802).
- **The global tolerance is 5e-14 and some models sit close to it.** A failure just above it — for
  example `movingGroundRobotTest.py` at `5.0688e-14`, with result and reference agreeing to ~13
  significant digits — is floating-point noise from a different numpy/BLAS build, not a real
  break. Compare the reported `RESULT` and `refsol` before treating it as one.

**Committed logs are protected — the runner diverts rather than overwriting.** All three runners
(`runTestSuite.py`, `runTestExamples.py`, `runPerformanceTests.py`) write a release-named log into a
tracked directory, truncating it at startup *before any test runs*. They check
first:

- target does not exist → written normally (the release flow: the version was just bumped)
- target exists → the log is **diverted to `python/logs/tmp/`** (gitignored), the tests run
  as usual, and a message names the override
- `--overwrite-log` → the existing log is replaced deliberately

Existence is the test, so this also covers the multi-machine case: the committed log from another
machine with the same platform and Python is present, and is not clobbered.

`python/logs/tmp/` is one shared directory for all three runners, so clearing it is a single
delete. The release-named logs go to `python/logs/{testmodels,examples,performance}/`.

### What is in a log

The header records what results depend on: Exudyn version and build date, CPU and core count, and
the installed versions of the relevant packages (`numpy`, `scipy`, `matplotlib`, `ngsolve`, …,
listed as `not installed` when absent). A scipy version once changed the suite runtime by more than an order of
magnitude, so this is not decoration.

The log ends with a per-test overview — one fixed-width line per test with result, error, effective
tolerance and runtime, for both TestModels and MiniExamples, with sensitive tests marked `*`. That
table is how `SensitiveTests()` gets populated: diff two of them from different machines and the
non-reproducible tests stand out.

**Which compiled module is under test.** A release ships two: `exudynCPP`, built for the baseline
instruction set, and `exudynCPPfast`, without range checks and with AVX2. By default every runner
uses the first. To run against the second:

```bash
python runTestSuite.py --fast-module          # also works with --parallel
python runPerformanceTests.py --fast-module
EXUDYN_MODULE=fast python -m pytest -q -n 8   # pytest has no flag; the variable is the mechanism
```

`--fast-module` sets `EXUDYN_MODULE=fast`, which is read by `exudyn/__init__.py` *before* the C++
module is imported. It is an environment variable rather than a flag precisely because **child
processes inherit it**: `--parallel` and `pytest -n` run each model in its own interpreter. An
explicit `sys.exudynFast` in a script still wins over it. Note `--fast` is a different option
entirely — the pull-request subset.

Two things follow automatically. The suite applies `AVX2ReferenceSolutionUpdate()` (a second set of
reference values for the models whose results move under AVX2) and says so in the log; and the log
file gets a `_fast` suffix, so the two runs do not overwrite each other. If the fast module cannot
be loaded — no AVX2 on this CPU, or it is not in the installed package — the run **stops** rather
than quietly testing the regular module under a fast-module log name.

**The fastmath module** `exudynCPPfastmath` is never shipped: `exudev build --fastmath` adds it to a local build
(`EXUDYN_COMPILE_EXUDYN_FASTMATH=1`, `setup.py --fastmath`), for any Python version. It is the fast module with fast
floating point (`/fp:fast`; a subset of `-ffast-math` without `-ffinite-math-only`, see `setup.py`) and the math
functions of the C++ library (`EXUDYN_LIBRARY_MATH` instead of `EXUDYN_PORTABLE_MATH`), loaded with
`EXUDYN_MODULE=fastmath`. It shows what is ultimately possible: its results differ beyond the tolerances of many test models, and the user
checks them against the regular module, which is the reference (D19). It is not tested by the suite; a single trial
run with `EXUDYN_MODULE=fastmath` set (log suffix `_fastmath`) only shows that nothing crashes or goes entirely wrong.

**The modern renderer** (sokol_gfx, group RG28) is part of the default build (`EXUDYN_MODERN_RENDERER`,
`modernRenderer` in `[tool.exudyn]`; in Visual Studio the define of the configurations);
`exudev build --no-modern-renderer` (`EXUDYN_MODERN_RENDERER=0`) builds the OpenGL renderer alone and
`exudyn.special.renderer.hasModernRenderer` is then False. On Windows it draws with Direct3D 11
(`EXUDYN_MODERN_D3D11`), on macOS with Metal (`EXUDYN_MODERN_METAL`, the Objective-C++ file
`src/Graphics/ModernMetal.mm`, which `setup.py` adds there and which is not in the Visual Studio project), on Linux
with OpenGL; `exudev build --modern-gl` (`EXUDYN_MODERN_GL=1`) takes the OpenGL backend also on Windows and macOS;
`exudyn.special.renderer.modernBackend` says which. Its shaders, `src/Graphics/shaders/modern.glsl`, are
compiled into the generated `src/Autogenerated/modernShaders.h` by the stage `shaderEmitter.py` of `generate.py`
with `sokol-shdc` ([sokol-tools-bin](https://github.com/floooh/sokol-tools-bin), a development tool: its path in the
environment variable `SOKOL_SHDC`, or on the PATH); without the compiler the stage keeps the committed header and
says so, and the build never needs it. The OpenGL 1.x renderer is its
fallback (D21): `exudyn.special.renderer.useModern = False` before `Start()`. Its tests
(`python/testing/test_modernRendererM0.py`, the self-test `exudyn.special.renderer.ModernRendererSelfTest()`;
`test_modernRenderer.py`, the images of both renderers compared, the selection through
`exudyn.special.renderer.SelectAt`; `test_rendererImages.py`, the images of each renderer against its references)
are skipped in a build without it. What is built is `docs/dev/internals/renderer.md` section 12.

**When the fast module is tested** (maintainer, 2026-11-06, #3296): not in every commit, but at least when the
development of a group (RG) or of a significant step - the symbolic solvers, the C++ implicit Runge-Kutta solvers -
is completed, and before a release: `exudev build --fast`, then `exudev test --fast` and `--fast --parallel` (each
model in its own interpreter, so a crash costs one model and not the rest of the suite) and
`runPerformanceTests.py --fast-module`, and the performance tests with the regular module, `exudev perf`, which are
not in the gates (#3299). A failure that is more than rounding is a bug - mostly a user check the
fast module compiles out (CODING_STYLE.md §10.1, #3293, #3295). The rest are the references:
`python tools/recordAVX2References.py --write` records `AVX2ReferenceSolutionUpdate()` from the newest `_fast` log -
an entry for every model whose fast result differs from its regular reference by more than its tolerance - after
the regular references are up to date.

### Release testing matrix

| what | against which Python versions |
|---|---|
| full `runTestSuite.py`, default module | every supported version |
| full `runTestSuite.py --fast-module` | the **oldest** and the **second newest** supported version; in a development version 3.13, the one with the fast module |
| examples | one version, default module |
| `runPerformanceTests.py` | `--fast-module`, plus one default-module run to compare against |

The newest version is deliberately not the fast-mode target: right after a release its packages are
the unstable part, so a failure there would almost never be about the module. **Keep every log** —
the `_fast` suffix is what makes that possible.

**Performance logs are per machine.** Set `EXUDYN_MACHINE_ID` once per machine (e.g. `i7-1370P`)
and `runPerformanceTests.py` files its logs in that subfolder, since timings from a laptop and a
workstation are not comparable. Without it, a legacy fallback still routes any 20-core machine to
`i7-1370P/`; that fallback goes away once the variable is set everywhere.

`Examples` are **not** run here: they take many minutes and only check that scripts do not crash
(they time out after a few seconds each, and are not compared for identical results). Run them
with `exudev examples` for releases and large steps only.

### 4. Docs and plan are updated

- `docs/manual/*.md`, wherever user-visible behaviour changed; the generated pages follow from
  `definitions/` and the docstrings.
- `exudev docs` builds without a warning; for a change to `docs/`, `definitions/` or `conf.py`,
  `exudev docs --check` - the PDF as well, its log against the baseline (§1, #2856).
- The step status in `docs/revision/exudynRevisionPlan1.15.md` (`planManager.py update`), the entry in its log. A
  fact of a document that turned out wrong is corrected in that document rather than worked around.
- **A design note lives while its step is open.** `docs/dev/design/` holds the analyses, options and decisions of the
  steps being planned; it is not published. A note of new functions or items specifies them down to the interface -
  the signature, each argument with its type, default and unit, the results, the method and the tests - so that names
  and parameters can be checked before the implementation. When the step closes, what it built goes where it is read: what a user
  does into the manual, how it works inside into `docs/dev/internals/` - the state as implemented, with the decisions
  and the measurements that support them, no plan, no earlier state, no open option -, the history stays in the log.
  Then the note leaves the repository; git keeps it. Its measurement scripts go to `tools/benchmarks/`.

## 9. Committing

After the gates pass:

1. `ResolveIssue(issueNumber, notes='...')` — this bumps the micro version and rewrites the
   version files listed in §3. **Then re-run the generators and build the wheel**, because the
   documentation and the installed module carry the version string — see gate 2.
2. Present the maintainer with an overview: files changed, gate results (build, drift, test count),
   the issue resolved, and the proposed commit message.
3. **Wait for explicit approval.** Claude commits only on a clear go-ahead.
4. **Claude never pushes, to any remote, ever.** The `pre-push` hook in `tools/hooks/` refuses
   a push to `github` from any ref but `master` / `release/*`.

Commit message convention — reuse the tracker's own vocabulary so commits and issues speak the same
language:

```
<TYPE> #<issue number>: <one-line summary>

<why, and anything the diff does not make obvious>

Co-Authored-By: <the model and its address, as the session gives them>
```

Example: `BUG #2107: fix 32-byte alignment of VectorBase under AVX2`

**Keep the message brief.** Say what changes for a user or a developer - the consequences, if
there are any - not the low-level edits: the issues hold the details, the diff holds the rest. Cross-
reference by the issue; name a plan step only when the commit completes it (or one of its
sub-steps). A summary that grows to a paragraph belongs in the issue or the log entry.

**Before resolving an issue**, search the code and the documentation for its number
(`git grep -n "#2107"`) and check each place: a limitation, a workaround or an open problem that
cites the issue may now be wrong, and the text is updated with the resolution.

## 10. Build and release scripts

One driver, `exudev` (`exudev.bat` in the repository root; `python tools/exudev` elsewhere). Every
command has a `--help`, quiet is the default and `-v/--verbose` turns the tools' output back on;
**`exudev -n <command>` prints the command lines it would run and runs nothing**, which is the
quickest way to see how a step actually works. The commands are listed in
[`tools/exudev/README.md`](../../tools/exudev/README.md) and by `exudev --help`.

Two points that catch people out. **`--fast` is opt-in**: `pyproject.toml` has
`compileExudynFast = true`, so a plain `pip wheel .` builds `exudynCPPfast` while `exudev build`
does not unless asked. And **`exudev env`** is the first thing to run when a test fails in one
environment only - it prints python, exudyn and numpy per environment, which is how the numpy
dependence of issues #2501 and #2502 was found.
