**Exudyn revision plan 2026c** - the open work after the 1.13 release, by group. It continues
[`exudynRevisionPlan2026b.md`](exudynRevisionPlan2026b.md) (closed 2026-10-10, a record now) and
[`exudynRevisionPlan2026.md`](exudynRevisionPlan2026.md) (closed as 1.12). What was done is written up in
[`exudynRevisionLog2026c.md`](exudynRevisionLog2026c.md); the decisions are in
[`docs/dev/DECISIONS.md`](../dev/DECISIONS.md), the working rules in `CLAUDE.md` and `docs/dev/`.

# Revision plan how to

**The file** has four sections, each exactly once and in this order: *how to* (these rules), *next steps*
(hand-written), *open steps* (generated) and *groups* (a generated table, then the groups and their steps).
`python docs/revision/planManager.py` checks the plan, writes the generated parts, lists, shows, adds and changes
steps. **Run `planManager.py update` after every edit**; it must end with `OK`.

**A group or step is a heading** that starts with its marker and its title:

- `## **OPEN_RGx** Title` for a group, `### **OPEN_RGx.y** Title` for a step, `#### **CLOSED_RGx.y.z** Title` for
  a sub-step - the heading level follows from the number of parts;
- the marker is `OPEN_` or `CLOSED_`, and it appears **only** in that heading, so a search for `_RGx.y**` finds
  the step and `OPEN_RG` finds every open one;
- a step reaches from its heading to the next heading;
- **the title says what is done in the step, and how** - not why, not when, not what was there before.

**Status.** A group is open as long as one of its steps is open, and closed otherwise. A closed step has no open
step below it. A closed step keeps its title and one or two lines - date, issues, outcome; the details go to the log.

**Closing a group or a significant step** includes the test suite and the performance tests with the fast module,
the performance tests with the regular module (#3299), and the AVX2 references recorded again if they moved (docs/dev/WORKFLOW.md section 8, #3296).
Closing a group also includes the **cleanup review** of docs/dev/CODING_STYLE.md, *Working principles* (#3604): its code,
texts and tests read once more for dead or duplicated code, stale texts and design notes that have served; what is found
is fixed or raised as an issue.

**Numbers are permanent.** `RGx.y.z`, given when the step is written down and never reused - also not a number that
revision2026b gave, which `planManager.py add` knows. The content of a step may change when the plan changes or a
measurement points elsewhere; its number does not. Groups RG1 to RG11 continue those of revision2026b with their
numbers; the higher groups of revision2026b are closed, and what was left of them is in RG11.

**Referring to a step**: `RG4.21` inside this plan, never with the marker; "revision2026c step RG4.21" outside it, and
"revision2026b step RG12.29" or "revision2026 step R4.3" for the closed plans. **Code, commits and documentation cite
the issue** (`#2884`), not the plan: the plan is internal.

**Issues carry the content.** A step is first written down with what is to be done. Once it has an issue, the issue
holds the description and the step keeps the issue number and a short line - plus what does not belong in an issue:
explanations, decisions of the maintainer, measurements that steer the plan.

**New groups and new steps at the level RGx.y** are proposed to the maintainer before they are written down;
sub-steps may be added directly.

**Next steps** are hand-written: the main open steps and the recommended next ones, usually with some that can be
done now without other people's time or open decisions. `planManager.py` checks that each step named there exists
and is open. **Open steps** and the **groups** table are generated - never edit them by hand.

# Revision plan next steps

The title of each says what it does; the sentence after it, why it comes now.

1. **The release 1.14** (maintainer 2026-11-25): the work of RG22, RG23 and RG24 for 1.14 and the FlexBodyDemo examples
   are done, the cleanup review, the revised revisions.md and the README with the highlights of 1.14 too; now the
   minor version bump with the maintainer's approval, the release, then the closing of this plan into its log together
   with the transition to exudynRevisionPlan1.15.md (RG1.7, RG1.8).
2. **What goes to the plan 1.15**: the open steps of RG22, RG23 and RG24 to groups 15 and 17 (the design notes
   materials.md, FEMredesign.md, curveMarkers.md and surfaceMarkers.md hold their open items), RG23.10.3 (the removal
   of ObjectJointSliding and MarkerBodyBeamShape), RG11.15 (the ROS examples), the issues of the triage in RG1.8.
3. **The removal date of #3361** (2027-01-01) - the release before it.
4. **The larger open work**, after the release: the plugin interface (RG8).
5. **The cleanup review when a group closes** (docs/dev/CODING_STYLE.md, *Working principles*) - with each group that
   closes, its code, texts and tests read once more for dead or duplicated code and stale texts.

# Revision plan open steps

<!-- planManager: begin open steps - generated by docs/revision/planManager.py update, do not edit -->
- **RG1** Release and publication
  - RG1.5 Before the release: the cleanup review of the dev documents, the manual, the design notes, the tests and the tools
  - RG1.7 Closing the plan: the closed steps in the log; revisions.md revised once - the new features in short sections with links and examples, the changes and deprecations as detailed as now, by topic
  - RG1.8 The transition to exudynRevisionPlan1.15.md: the open steps moved by the mapping of the groups (RG20 to group 13; the new groups 15 FEM, 16 FFRFnonlinear, 17 Surfaces and curves, 18 MultiContact), the closed ones in the log
- **RG5** Performance
  - RG5.9 Sparse solvers: MKL PARDISO loaded at run time, the threads of the factorization, the back-substitution (1 open sub-step)
  - RG5.10 Solve the systems of one SystemContainer in parallel, each on its own thread
- **RG8** Compiled C++ user items
  - RG8.1 Move the item registry into one exported translation unit so that plugins share it
  - RG8.2 Check an ABI fingerprint when a plugin registers, and refuse a mismatch with a message
  - RG8.3 Build a reference plugin with every build and test it in a system
  - RG8.4 Ship the plugin headers in the wheel and add exudyn.get_include()
  - RG8.5 Report duplicate item names at registration instead of aborting the import
  - RG8.6 Discover plugins at import from a directory, a variable and entry points, each loaded in isolation
  - RG8.7 Record the loaded plugins and their versions in the solver log and the solution file header
  - RG8.8 Generate a plugin skeleton from a user's definition file
  - RG8.9 Document what a plugin may and must do
  - RG8.10 Let an item take a user function compiled in C++
- **RG9** Structural core improvements
  - RG9.7 Replace the Cable2D markers by general markers for curves, surfaces and volumes
- **RG11** Misc
  - RG11.15 The ROS examples, last tested in 2023: ported to ROS2 or marked as historical
- **RG12** Symbolic
  - RG12.71 Evaluate one source for the C++ items, the symbolic user items and their documentation (3 open sub-steps)
  - RG12.77 User items of GenericJoint, HydraulicActuatorSimple, ReevingSystemSprings and ObjectFFRFreducedOrder
- **RG14** Uniform evaluation of symbolic systems on the CPU and the GPU
  - RG14.2 Evaluate a symbolic system by levels of numpy ufuncs on the CPU, for one state and for ensembles (1 open sub-step)
  - RG14.3 Run the arrays of the uniform evaluation by CuPy on the GPU
  - RG14.4 Evaluate the kinds by one Numba-compiled function per kind, with explicit integration
  - RG14.7 Export a SymbolicSystem in the per-kind form, with the GPU stages
- **RG20** Advanced solvers
  - RG20.3 Adjoint sensitivities on the symbolic system for optimization (1 open sub-step)
- **RG22** Nonlinear finite elements: tetrahedra
  - RG22.1 Geometrically nonlinear 4- and 10-node tetrahedra
  - RG22.3 Materials as items: the sixth item category, with groups by physics (1 open sub-step)
- **RG23** Markers for 3D curves: rigid and flexible curves, sliding joints, curve contact
  - RG23.10 Deprecate ObjectJointSliding and MarkerBodyBeamShape after the 1.14 release, replaced by ObjectJointCurve on MarkerBeamCurve (1 open sub-step)
- **RG24** Markers for 3D surfaces: interfaces of meshes with polynomial deformation, tied surfaces, surface contact
  - RG24.7 Gregory patches over the surface nodes of a mesh; a ball sliding over a curved mesh, smooth against the faces
  - RG24.8 The curve-surface and the surface-surface contact, single items
<!-- planManager: end open steps - generated by docs/revision/planManager.py update, do not edit -->

# Revision plan groups

<!-- planManager: begin groups table - generated by docs/revision/planManager.py update, do not edit -->
| group | status | open steps | title |
|---|---|---|---|
| RG1 | OPEN | 3 | Release and publication |
| RG2 | CLOSED | 0 | Testing and verification |
| RG3 | CLOSED | 0 | Docs |
| RG4 | CLOSED | 0 | Implementation problems and bugs |
| RG5 | OPEN | 3 | Performance |
| RG6 | CLOSED | 0 | Graphics and rendering |
| RG7 | CLOSED | 0 | Python user items |
| RG8 | OPEN | 10 | Compiled C++ user items |
| RG9 | OPEN | 1 | Structural core improvements |
| RG10 | CLOSED | 0 | Tooling and process |
| RG11 | OPEN | 1 | Misc |
| RG12 | OPEN | 5 | Symbolic |
| RG13 | CLOSED | 0 | Total coordinates |
| RG14 | OPEN | 5 | Uniform evaluation of symbolic systems on the CPU and the GPU |
| RG19 | CLOSED | 0 | Revision of the robotics submodule |
| RG20 | OPEN | 2 | Advanced solvers |
| RG21 | CLOSED | 0 | Path planning and navigation of robots |
| RG22 | OPEN | 3 | Nonlinear finite elements: tetrahedra |
| RG23 | OPEN | 2 | Markers for 3D curves: rigid and flexible curves, sliding joints, curve contact |
| RG24 | OPEN | 2 | Markers for 3D surfaces: interfaces of meshes with polynomial deformation, tied surfaces, surface contact |
| RG25 | CLOSED | 0 | The FEM module as the package exudyn.FEM, before 1.14: the structure, the places of the 1.13.x additions, the materials, ObjectSolidFEM in the modes |
<!-- planManager: end groups table - generated by docs/revision/planManager.py update, do not edit -->

## **OPEN_RG1** Release and publication

`master` carries the releases on GitHub and the internal GitLab; a release is made as `docs/dev/RELEASE.md` says.
1.13 "Newborn" was published as 1.13.6 on 2026-10-09.

### **CLOSED_RG1.2** Tag the past releases whose commits can be identified

CLOSED 2026-11-09, not needed (maintainer 2026-11-09): the existing tags are sufficient.

### **CLOSED_RG1.3** Create a second internal repository for development-only Python, once there is material

CLOSED 2026-10-17, not needed (maintainer: the internal GitLab repository with the branch v2-dev is where the internal
development happens).

### **OPEN_RG1.5** Before the release: the cleanup review of the dev documents, the manual, the design notes, the tests and the tools

Maintainer 2026-11-25: a general cleanup as a step of its own, just before the release - after the last feature
commit, before the README (RG1.6) and the closing of the plan. What is found is fixed or raised as an issue; nothing new.

- `docs/dev/`: README, ARCHITECTURE, WORKFLOW, CODING_STYLE, DECISIONS and `internals/` read against the code of the
  release: stale paths, functions, settings and step references; the internals of the steps closed since 1.13.
- `docs/dev/design/`: the notes that have served (their content in the manual or the internals) removed, the others
  marked with the plan and group that carries them on (nonlinearFFRF.md, futureContactModule.md, FEMredesign.md,
  surfaceMarkers.md, curveMarkers.md, materials.md, ...).
- `docs/manual/`: the pages written since 1.13 read once more as a whole (theoryModal, theoryCurves, the materials,
  the solid elements, robotics): duplicated sections, texts that say what was, broken or missing links.
- `docs/howTo/`, `CLAUDE.md`, the `definitions/README.md`: what the work since 1.13 changed.
- The tests: test models without a check of their own, references with stale comments, the slowest test models
  (timing of the suite); `python/testing` files of removed features.
- The tools: dead options of `exudev`, the generators and `planManager.py`; the untracked logs archived.
- The deprecations with a removal date up to the release done (`git grep` the dates).

Reviewed 2026-11-26: what was found is fixed or raised as RG1.5.1 to RG1.5.6 (#3759-#3764); the step stays open with them. [log](exudynRevisionLog2026c.md#rg1-5)

CLOSED 2026-11-27: the review done, what it found fixed in RG1.5.1 to RG1.5.7. [log](exudynRevisionLog2026c.md#rg1-5)

CLOSED 2026-11-27: the review done, what it found fixed in RG1.5.1 to RG1.5.7. [log](exudynRevisionLog2026c.md#rg1-5)

CLOSED 2026-11-27: the review done, what it found fixed in RG1.5.1 to RG1.5.7. [log](exudynRevisionLog2026c.md#rg1-5)

x

CLOSED 2026-11-27: the review done, what it found fixed in RG1.5.1 to RG1.5.7. [log](exudynRevisionLog2026c.md#rg1-5)

#### **CLOSED_RG1.5.1** Issue numbers out of the item and structure descriptions

#3759.

CLOSED 2026-11-26 (#3759). [log](exudynRevisionLog2026c.md#rg1-5-1)

#### **CLOSED_RG1.5.2** Internals pages of the mechanisms added since 1.13

#3760.

CLOSED 2026-11-26 (#3760). [log](exudynRevisionLog2026c.md#rg1-5-1)

#### **CLOSED_RG1.5.3** The design notes and the developer documents: what the review found

#3761; deleting a served design note needs the maintainer's approval.

CLOSED 2026-11-26 (#3761). [log](exudynRevisionLog2026c.md#rg1-5-1)

#### **CLOSED_RG1.5.4** The AVX2 references and the lists of the test suite

#3762.

CLOSED 2026-11-26 (#3762). [log](exudynRevisionLog2026c.md#rg1-5-1)

#### **CLOSED_RG1.5.5** The deprecations warned in C++ declared

#3763.

CLOSED 2026-11-26 (#3763). [log](exudynRevisionLog2026c.md#rg1-5-1)

#### **CLOSED_RG1.5.6** The duplicated sections of the manual

#3764.

CLOSED 2026-11-26 (#3764). [log](exudynRevisionLog2026c.md#rg1-5-1)

#### **CLOSED_RG1.5.7** Found in the review: the two names of the Lobatto IIIC4 method, the two helpers of the elastic parameters, mbs.DeleteMaterial of a used material

#3765, #3766, #3767: found while the design notes moved into the internals.

CLOSED 2026-11-27 (#3765, #3766, #3767). [log](exudynRevisionLog2026c.md#rg1-5-7)

#### **CLOSED_RG1.5.8** The manual GUI check covers the renderer of 1.14, RELEASE.md names it; the developer pages in the sidebar (#3769)

CLOSED 2026-11-27: section 7 of GUI_MANUAL_CHECK.md, step 3 of RELEASE.md, the toctrees before the first section. [log](exudynRevisionLog2026c.md#rg1-5-8)

#### **CLOSED_RG1.5.9** The model of the manual GUI check runs with the default solver; the scope examples without the deprecated simulateInRealtime (#3770)

CLOSED 2026-11-27: the drift check stopped TrapezoidalIndex2 at t = 0.36 s. [log](exudynRevisionLog2026c.md#rg1-5-9)

#### **CLOSED_RG1.5.10** The findings of the first GUI check of 1.14 on Ubuntu and macOS (#3771)

CLOSED 2026-11-27: help hint, Q and DoIdleTasks, the view of the solution viewer, keys of a stopped dialog, the tooltip of an open row, the check list. [log](exudynRevisionLog2026c.md#rg1-5-10)

#### **CLOSED_RG1.5.11** The crash after the really-quit question on macOS and Ubuntu (#3772): the question no longer runs inside the key event; to be confirmed in the next GUI check

2026-11-27: the cause on macOS from its crash report, the change in GlfwClient.cpp and rendererPythonInterface.cpp. [log](exudynRevisionLog2026c.md#rg1-5-10)

2026-11-27: macOS passes; Ubuntu still aborted - the Xlib error handler of Tk reset by GLFW 3.3, kept around the GLFW calls now (KeepXErrorHandler); R1 fixed again (#3773). [log](exudynRevisionLog2026c.md#rg1-5-10)

2026-11-27: R1, K11, I3 pass on Ubuntu (maintainer); Q1 and S5 still aborted with 1.13.975 - the guard is now where it acts; this is the last try before 1.14, otherwise #3772 moves to the plan 1.15 (maintainer: the abort on Linux is old).

CLOSED 2026-11-27: macOS fixed; on Ubuntu Q1 and S5 still abort with c0623c235 - the Linux guard taken back, #3772 goes open to the plan 1.15 with RG1.8 (maintainer). [log](exudynRevisionLog2026c.md#rg1-5-10)

Resolved before the release 1.14 after all: the guard inside the try block of InitCreateWindow, before RunLoop() - the fix of a colleague, tested on Ubuntu (#3772). [log](exudynRevisionLog2026c.md#rg1-5-10)

### **CLOSED_RG1.6** Before the transition: README.rst with the highlights of 1.14 and the GIFs of the FlexBodyDemo examples, the highlights of 1.13 removed

Maintainer 2026-11-25: done before the transition to the plan 1.15. `README.rst` in the repository root (the landing
page on GitHub and PyPI) gets the highlights of 1.14 and loses those of 1.13:

- a short list of what is new to use in 1.14, each with one line and a link to its manual section: the nonlinear solid
  elements (`ObjectSolidFEM`, tetrahedra) with the materials as items and plasticity, the package `exudyn.FEM` with the
  interface elements FlexibleIE and PolynomialIE and the ties of reduced bodies, the curve markers, the tube and curve
  contacts and the 3D beams on curves, the robotics revision with path planning, the renderer, the adaptive and
  multi-stage solvers - the final list from the revised `revisions.md` (RG1.7);
- the images: the animated GIFs of the FlexBodyDemo examples (RG22.5) beside or instead of the older ones,
  with the sizes of the existing images;
- the version line stays the tracker's (CLAUDE.md, rule 2); the links checked in the rendered page (`exudev docs`) and
  on the GitHub preview of the branch.

CLOSED 2026-11-27: "New in Exudyn V1.14" with links, the FlexBodyDemo GIFs as the first row of images. [log](exudynRevisionLog2026c.md#rg1-6)

### **OPEN_RG1.7** Closing the plan: the closed steps in the log; revisions.md revised once - the new features in short sections with links and examples, the changes and deprecations as detailed as now, by topic

Maintainer 2026-11-25: the todos of closing the plan, a step every plan should have from its beginning - the plan 1.15
starts with it (RG1.8).

**The plan into the log.** Every closed step of the groups that close is in `exudynRevisionLog2026c.md`; the plan keeps
its headings and one or two lines per step and becomes a record, as `exudynRevisionPlan2026b.md`. The open steps go to
the plan 1.15 (RG1.8).

**`docs/manual/revisions.md` revised once.** The section *After version 1.13* (about 1500 lines) becomes the section
of 1.14, in the structure of the 1.13 section (*What can break a script*, *What is new to use*, *What is new to read*,
*What changed behind the scenes*), and shorter:

- **New features** (those that came after 1.13) by topic - FEM and solids, materials, curves and surfaces, contact,
  beams, robotics, solvers, renderer and GUI, symbolic, tools: per feature what it is in 2-3 sentences or a few
  bullet points, the links to its item pages, its theory and manual sections, and the examples and test models that
  give a quick impression; plus what is very important to know. The single changes made on the way to a feature
  (each change of ObjectSolidFEM and the tetrahedra) are not listed; the issues hold them.
- **Changes and deprecations** stay as detailed as now - every change of a result, a default, a name, a signature,
  every deprecation with its replacement and removal date - but grouped by topic (FEM, robotics, solvers, contact,
  beams, graphics, ...), not in the order they came.
- Less relevant entries shortened to a line with the issue number.
- The PDF built and the links checked (`exudev docs`, `--pdf`).

2026-11-27: revisions.md revised (the section Version 1.14), the html and PDF documentation built; the plan into the log follows with the transition (RG1.8) at the release. [log](exudynRevisionLog2026c.md#rg1-7)

#### **CLOSED_RG1.7.1** rotationMode = Standard of MarkerSuperElementRigid declared deprecated, removed in 2029 (#3768)

CLOSED 2026-11-27: declared by deprecatedValues, warned before the assembly, in the deprecation table. [log](exudynRevisionLog2026c.md#rg1-7-1)

### **OPEN_RG1.8** The transition to exudynRevisionPlan1.15.md: the open steps moved by the mapping of the groups (RG20 to group 13; the new groups 15 FEM, 16 FFRFnonlinear, 17 Surfaces and curves, 18 MultiContact), the closed ones in the log

Maintainer 2026-11-25: the plans are named from now on after the release they lead to; the plan after the release 1.14
is `docs/revision/exudynRevisionPlan1.15.md` with the log `exudynRevisionLog1.15.md`. Done after RG1.5 (cleanup),
RG1.6 (README) and RG1.7 (closing), when the release is made.

**The groups of the plan 1.15** (its group numbers in the first column, written without the prefix here, as this plan
checks the prefixed numbers against its own steps)

| group in 1.15 | from revision2026c | title |
|---|---|---|
| 1-12, 14 | RG1-RG12, RG14: the same numbers | the same titles |
| 13 | RG20 | Advanced solvers |
| 15 | what remains of RG22, RG25 and the 1.14.x items of FEMredesign.md | FEM: what remains of ObjectSolidFEM, the materials and the general parts of exudyn.FEM |
| 16 | nonlinearFFRF.md | FFRFnonlinear: the reduced FFRF data from the tetrahedra (A), speed-dependent stiffening (B), the geometric nonlinearity of the reduced body (C), as in the design note; its open decisions (section 7) first |
| 17 | curveMarkers.md, surfaceMarkers.md | Surfaces and curves |
| 18 | futureContactModule.md | MultiContact: the future contact module (the name: maintainer 2026-11-25), starting from a clean design, without leftovers of other groups |

- RG13 (Total coordinates) is closed and stays in the log of revision2026c; RG19, RG21 and RG25 are closed and go to
  the log only.
- **RG22, RG23 and RG24 are to be resolved in revision2026c**; what is left of them moves to group 17
  (Surfaces and curves) preferably, otherwise to group 15 (FEM); none to group 18, which starts with a clean design
  (maintainer 2026-11-25).
- **The numbers**: an open step that keeps its group keeps its number. The steps of RG20 get new numbers in group 13
  after the highest one revision2026c gave there (13.11 on), the old number in their text ("revision2026c step
  RG20.3"). `planManager.py` gets the plan 1.15 as its default and knows the numbers of revision2026c and 2026b.
- **The plan 1.15 starts with its RG1 steps**: the cleanup before the release, the README, the closing of the plan
  (the log, revisions.md) and the transition to the next plan - from the beginning, not at the end.
- The closed steps go to the log (RG1.7); revision2026c becomes a record. `CLAUDE.md`, `docs/dev/WORKFLOW.md`,
  `planManager.py` and the citations "revision2026c step" of open steps follow ("revision1.15 step").

**The triage of the open issues without a step** (2026-11-26, for the maintainer's decision): the issues raised before
2026 and kept open as ideas (triage 2026-10-07, revision2026b group RG18), and those of 2026 without a step. *Close*:
done by later work; *abandon*: CLOSED as not to be done, the reason in it (D13); *1.15 group n*: moved into the plan 1.15
as a step (or a remark) of that group; *with RGx*: goes along with the open step that carries it.

| issue | what | suggestion | why |
|---|---|---|---|
| #0194 | unique names of the rotation Jacobians of nodes and bodies | abandon | the Jacobians were revised in RG9.11 (CNodeODE2::GetRotationJacobian, the access functions of the bodies); a renaming alone gains nothing |
| #0608 | recommendedStepSize of ObjectContactCoordinate | close | ObjectContactCoordinate::PostNewtonStep recommends the step to the switch |
| #0737 | ObjectContactCoordinate: a switch close to the start of a step | close | the solver keeps a step at the minimum step size for such a recommendation (#3755); the rest is the switching of the discontinuous iteration as it is |
| #1032 | ObjectConnectorCoordinateVector: cleanup, user function, Jacobian against the theory | 1.15 group 4 | a check of one item, small; its Jacobian against the numerical one as in test_connectorInterface |
| #1087 | ANCFBeam3D: all functions (rigid marker, ...) | close | ObjectANCFBeam has the rigid markers, the curve markers (MarkerBeamCurve) and the mass-proportional loads; what is missing would be a new issue |
| #1139 | C++ user items: which functions are needed | with RG8.9 | |
| #1140 | C++ user items: automatic registration | with RG8.1 | |
| #1751, #1767, #1768, #1769 | C++ user functions: injection, registration, a container, PythonUserFunctionBase | with RG8.10, the three later ones closed as parts of #1751 | four notes of one feature |
| #1415 | CoordinateSpringDamperExt: a flag for the step size recommendation | 1.15 group 4 | small; with the recommendations of the other switching items as in #3755 |
| #1675 | MainSystem* in the item indices | abandon | the indices stay plain typed numbers; the access goes through mbs, the validated dicts are the interface (CLAUDE.md, What the project is) |
| #1676 | __getattr__/__setattr__ on the item indices | abandon | as #1675; mbs.GetObject/ModifyObject and the item dicts do it |
| #1776 | ComputeLinearizedSystem: the paper of Agundez et al. 2024, a bicycle | 1.15 group 13 | an evaluation for the advanced solvers |
| #1821 | a kinematic solver | 1.15 group 13 | an idea; the inverse kinematics of exudyn.robotics covers the robots |
| #1822 | inverse dynamics of constrained systems | 1.15 group 13 | an idea; needs the Lagrange multipliers apart from the AE coordinates |
| #1904 | links to internal data for faster user functions | abandon | the symbolic user functions (exudyn.symbolic) and the C++ user functions (RG8.10) remove the Python calls |
| #1989 | a force sensor of bodies | 1.15 group 9 | an extension of SensorBody, with the loads as GeneralContact collects them |
| #2110 | an implicit solver in the local frame | 1.15 group 13 | the Lie group integrators of the solvers are near it; an evaluation first |
| #2238 | explicit solver: step refinement at divergence | close | with automatic step size a step with infinite coordinates is rejected and repeated with a tenth of the step (#3640, #3641) |
| #2511 | the ROS examples, untested since 2023 | abandon | each file carries the STATUS note; a port to ROS2 only with somebody who has ROS |
| #2746 | objects compute from coordinates passed in | 1.15 group 5 | the measured performance step of RG11.7; also what dv/dq of the superelement markers needs (#3215) |
| #2980 | general markers instead of the Cable2D markers | with RG9.7, to 1.15 group 17 | |
| #3168 | sparse matrices in the symbolic table of operations | 1.15 group 12 | an idea, after #3176 |
| #3180 | a sample-and-hold sensor | 1.15 group 9 | kept as an idea without a step, as decided |

**Decided 2026-11-26 (maintainer) on the triage:** the issues of RG8 (#1139, #1140, #1751, #1767, #1768, #1769) are closed as moved to new issues, which RG8 opens when it starts; #2511 is done in 1.14 under Misc (RG11.15); #3168 and #3180 get no step in the plan 1.15 and stay open as ideas; everything else as proposed - closed 2026-11-26: #0194, #0608, #0737, #1087, #1675, #1676, #1904, #2238; at the transition into the groups of the plan 1.15: #1032, #1415 (group 4), #2746 (group 5), #1989 (group 9), #1776, #1821, #1822, #2110 (group 13), #2980 (with RG9.7, group 17).

2026-11-27: #3774 (the solution viewer keeps the view) goes to the plan 1.15 with the transition.

2026-11-27: #3772 (the abort on Linux when a tkinter dialog of the renderer closes) goes to the plan 1.15 with the transition.

2026-11-27: release mode and the bump to 1.14.0 (Parker); the local release check green except the test suites of the conda environments venvP310-venvP313 (numpy 2.2 with MKL, older ngsolve), which differ from the reference values (venvExuP313, numpy 2.4.6, ngsolve 2607) by about 1e-13 in 7-8 models and by more in 3 models with ngsolve meshes; 3.14 and 3.15 (pip numpy) pass. #3775, #3776 (tools, tests) are resolved after the release.

2026-11-27: before the rehearsal #3772, #3775, #3776, #3777 resolved, the changelog and the tracker page out of the PDF; the release is 1.14.4. [log](exudynRevisionLog2026c.md#rg1-8-release)

2026-11-27: #3778 (the abort on Ubuntu over xrdp, also single-threaded) goes to the plan 1.15 with the transition.

2026-11-27: #3778 resolved after the check on Ubuntu over xrdp, #3779 (the question only while a simulation runs); the release is 1.14.5. [log](exudynRevisionLog2026c.md#rg1-8-release)

2026-11-27: the PDF has the changelog and the tracker page again (maintainer: the same pages as the HTML; #3781, the duplication was removed by #3777); the names of the releases 1.15-1.21 planned (Pastorius, Peterson, Reinhardt, Scofield, Thielemans, Vai, Vaughan); the release is 1.14.6. [log](exudynRevisionLog2026c.md#rg1-8-release)

2026-11-28: 1.14.6 released (GitHub, PyPI); development mode, which records 1.14.6 as published, so the changelog holds 1.14 alone and the tracker page 1.13 (#3782); the release notes link the changelog (#3780), exudev release --tag keeps their heading (#3783). #3784 (the tolerances of the models that depend on numpy, ngsolve or the fused multiply-add; the numpy of the local environments) goes to the plan 1.15 with the transition, group 2. [log](exudynRevisionLog2026c.md#rg1-8-release)

## **CLOSED_RG2** Testing and verification

What the test suite, the examples and pytest do not cover. Open without a step: #2511 (the ROS examples, last run 2023).

### **CLOSED_RG2.8** Choose parameters for a converged cable run in perfAccessFunctionsAD

#2914: the result moves by 20 % with the Newton settings; then a new reference and timing.

CLOSED 2026-11-10 (#2914): the cable is 10 m long (elements of 0.05 m) with a half sine wave as initial velocity; modified, full Newton and a fixed step give the same result to 1e-9 (before 0.004663 / 0.005112), h/2 and h/4 within 0.3 %; 0.11 s instead of 0.6 s; the AVX2 entry is gone. [log](exudynRevisionLog2026c.md#rg2-8)

### **CLOSED_RG2.9** Add three old test models

CLOSED 2026-11-11: its sub-steps are done.

#### **CLOSED_RG2.9.1** Test the Lie group integrator on the flybar governor

#559.

CLOSED 2026-11-10 (#559): flyballGovernorLieGroupTest.py, the compliant flyball governor on rotation vector nodes with the Lie group RK44: within 5e-7 of the Tait-Bryan model at a quarter of the step, order 4, the Python Lie group RK4 the same to 7e-14. [log](exudynRevisionLog2026c.md#rg2-8)

#### **CLOSED_RG2.9.2** Test the force vector and the gravity forces of ObjectFFRF against the paper

#591.

CLOSED 2026-11-10 (#591): objectFFRFforceVectorTest.py against Zwoelfer and Gerstmayr 2019, Eqs. (14.84), (14.88): the mass matrix is L^T M L, gravity by nodal loads is L^T f; forceVector gives L^T f without the rotational part, exact only for the center of mass at the origin of the frame, as its description says. #3404 raised (RG2.9.4). [log](exudynRevisionLog2026c.md#rg2-8)

#### **CLOSED_RG2.9.3** Adapt sliderCrank3Dbenchmark to the revised IFToMM model

CLOSED 2026-11-05 (#2326): the IFToMM model of 2026 (Lie group nodes, joints in the body frames) replaces the test model, cleaned up; 5 s and the benchmark's results file directly, 0.5 s as test; the slider position within 8.9e-7 m of the 1.10 results. [log](exudynRevisionLog2026c.md#rg2-9-3)

#### **CLOSED_RG2.9.4** Apply the argument gravity of ObjectFFRFinterface.AddObjectFFRF, or remove it

#3404: the argument is stored and never applied; gravity on an ObjectFFRF needs the rotational part of Eq. (14.88), which forceVector does not give (RG2.9.2).

CLOSED 2026-11-11 (#3404): AddObjectFFRF applies gravity as a LoadMassProportional on a MarkerBodyMass; for that, the mass-weighted Jacobian of ObjectFFRF is the first three rows of its mass matrix (the flexible coordinates and the deformed positions included), and its centerOfMass is computed after the reference positions (it was always 0). objectFFRFforceVectorTest.py: equal to L^T f to 1e-10. [log](exudynRevisionLog2026c.md#rg2-9-4)

### **CLOSED_RG2.10** Limit the threads of the numerical libraries in the processes of the parallel examples run

CLOSED 2026-10-17 (#3019; maintainer: add a step, the local machine might not be the most critical case): the child
processes get OMP_NUM_THREADS, MKL_NUM_THREADS, OPENBLAS_NUM_THREADS and NGS_NUM_THREADS = cores / processes;
NGsolveOCCboundaries2.py reserves 6.3 GB instead of 17 GB. [log](exudynRevisionLog2026c.md#rg2-10)

### **CLOSED_RG2.11** Find the data of the examples and test models beside their file

CLOSED 2026-11-06 (#3303): 16 test models, 4 examples and a performance model read testData by paths relative to the working directory; now by __file__, which runPerformanceTests.py sets as well. [log](exudynRevisionLog2026c.md#rg2-11)

### **CLOSED_RG2.12** Test models show their simulation when run directly

Maintainer 2026-11-07: the testIsActive flag is there to render a model and open the SolutionViewer when it is run directly, so that a reader understands the model and checks the results by eye.

CLOSED 2026-11-10 (maintainer): its sub-steps are done.

#### **CLOSED_RG2.12.1** The test models of the contact primitives with the SolutionViewer; the rule in WORKFLOW.md

CLOSED 2026-11-07 (#3321): contactDistanceOutputTest.py (the contact shapes by contact.showSpheres, showTriangles, showTori) and sphereCylinderContactTest.py (the ball with edges, contact.showCylinders) write the solution and open the SolutionViewer when not testIsActive; WORKFLOW.md, What a test model looks like.

#### **CLOSED_RG2.12.2** The test models added since September 2026 checked for a visible simulation; a recommendation, then the changes

#3322: about 114 of them simulate without a viewer, 63 simulate nothing (git, added since 2026-09-01). Per group of models: does a picture help, which graphics are missing.

Evaluated 2026-11-07 (maintainer: the models created from 2026-09-20; the point is the animation in the SolutionViewer; a model of several cases names the case shown in renderWindowString, or is left out): 184 models, 14 shown already, 47 without a simulation, 123 simulate. Recommended: show 41 (A: beams, rigid bodies and robots, mass points and contacts) and 7 of several cases with the case named (B); leave 75 whose subject is a number (C: Jacobians, orders, outputs, generic and symbolic coordinates, files). The lists were in docs/revision/testModelViewerReview.md, moved to the untracked tmp/ when the step closed (maintainer 2026-11-07).

CLOSED 2026-11-07 (#3322): the maintainer approved the recommendation; 43 of the 48 models of groups A and B show their simulation when run directly (7 of several cases name the case shown in renderWindowString); results identical to the last digit; skipped: ANCFThinPlateRotationTest, implicitRungeKuttaLieGroupTest, multithreadingUserFunctionTest, symbolicUserFunctionThreadsTest (runs of milliseconds or motions of millimeters on long chains: nothing to see), symbolicUserConnectorsTest (a drawing bug of the UserItemCreator, raised separately). [log](exudynRevisionLog2026c.md#rg2-12-2)

#### **CLOSED_RG2.12.3** The contact items of the contact test models drawn: visualization show=True

CLOSED 2026-11-07 (#3326): the maintainer saw nothing of contactDistanceOutputTest.py and no cylinder in sphereCylinderContactTest.py - the contact items keep the default show=False of their visualization, which the contact.show... settings need. The four contact test models set show=True; the descriptions of the settings and WORKFLOW.md say so. [log](exudynRevisionLog2026c.md#rg2-12-3)

#### **CLOSED_RG2.12.4** Show the planned paths of robotPathPlanningTest.py when run directly

CLOSED 2026-11-11 (#3407; maintainer: like in Spyder, three robots in one scene with their obstacles and paths shifted on the ground): run directly, three UR5 follow the path of RRT-Connect, the shortened path and the path to the pose of the tool, each with its wall and table, the planned tool path on the ground; sections and comments; the result 24 unchanged. [log](exudynRevisionLog2026c.md#rg2-12-4)

## **CLOSED_RG3** Docs

What the documentation still gets wrong or does not say.

### **CLOSED_RG3.45** Correct the user documentation where the 1.13 review found it out of date

Maintainer 2026-10-10. CLOSED 2026-10-10.

#### **CLOSED_RG3.45.1** Write the links of Getting started as Markdown links

CLOSED 2026-10-10 (#2932); `checkMathMacros` refuses \url and \href in text.

#### **CLOSED_RG3.45.2** Describe the goals of Exudyn as they are in 2026

CLOSED 2026-10-10 (#2933): the second development phase 2024-2026, the future goals 2027-2029.

#### **CLOSED_RG3.45.3** Remove the outdated raytracer note on item texts

CLOSED 2026-10-10 (#2934).

#### **CLOSED_RG3.45.4** Draw the tetrahedron of the graphics notebook as one, with shadows

CLOSED 2026-10-10 (#2935).

#### **CLOSED_RG3.45.5** Remove the Twitter link

CLOSED 2026-10-10 (#2936).

#### **CLOSED_RG3.45.6** Place the six images of README.rst in two rows with smaller widths

CLOSED 2026-10-10 (#2937); the maintainer adjusts the widths.

### **CLOSED_RG3.46** Move the settled designs into the manual and the item descriptions, and remove the design files

#3221 (maintainer 2026-11-02: the documentation says what the code is now - not the ways it went, when and by whom it was decided -, with a short note on why where it keeps a decision from going back and forth; genericDAE.md and symbolicHT.md probably leave nothing for the internals; symbolicVariableNames.md and symbolicParameters.md stay until their steps are complete (RG12.67, RG12.73); the uniformEvaluation files are work in progress of a colleague and are not touched).

CLOSED 2026-11-02 (#3221 resolved): the settled designs in the manual and the internals; symbolicVariableNames.md and symbolicParameters.md leave with RG12.73.3 and RG12.67.6, symbolicSystem.md (reduced) and the files of RG14 with their steps.

#### **CLOSED_RG3.46.1** genericDAE.md into the descriptions of ObjectGenericDAE and the solver chapter

#3221.

CLOSED 2026-11-02 (#3221 stays open): the section Solvers of ObjectGenericDAE; the rest was in its description; genericDAE.md removed. [log](exudynRevisionLog2026c.md#rg3-46-1)

#### **CLOSED_RG3.46.2** symbolicHT.md into the section on homogeneous transformations, the connectors and the user connector

#3221.

CLOSED 2026-11-02 (#3221 stays open): already in the HT and Twist pages and symbolicUserFunctions.md; the reason of the mapped symbolic HT added; symbolicHT.md removed. [log](exudynRevisionLog2026c.md#rg3-46-1)

#### **CLOSED_RG3.46.3** symbolicSystem.md and symbolicUserItems.md into the chapter Symbolic system and user functions and into the internals

#3221; with RG3.47. uniformEvaluation.md (not touched, maintainer 2026-11-02) and symbolicParameters.md cite symbolicSystem.md, whose cited sections stay until they are done.

CLOSED 2026-11-02 (#3221): docs/dev/internals/symbolicSystem.md (new), the user items into internals/userItems.md, the chapter Symbolic system; symbolicUserItems.md and itemPrecomputation.md removed, symbolicSystem.md reduced to the cited sections. [log](exudynRevisionLog2026c.md#rg3-46-3)

#### **CLOSED_RG3.46.4** ObjectGenericDAE: the Jacobians of the algebraic equations in the reaction terms and the constant terms f_0, g_0, c_0

#3227 (maintainer 2026-11-02).

CLOSED 2026-11-02 (#3227 resolved): C_q^* and C_y^* in the equations, f_0 and g_0. [log](exudynRevisionLog2026c.md#rg3-46-4)

#### **CLOSED_RG3.46.5** The docstrings and the manual without citations of the design files

#3221 (maintainer 2026-11-02: the design files are temporary and are not cited from the documentation; docs/dev/internals rarely, with a note that it is on GitHub).

CLOSED 2026-11-02 (#3221 stays open): solvers.py and userItems.py; nothing else cites them. [log](exudynRevisionLog2026c.md#rg3-46-4)

### **CLOSED_RG3.47** One chapter "Symbolic system and user functions": symbolic system, symbolic user functions, user items, symbolic solvers

#3222 (maintainer 2026-11-02: at the place of "Symbolic user functions"; the symbolic system section with a notebook demo and a brief statement of what works - a small part of the C++ features, extended continuously, for experimentation, teaching and the export of simpler models, easily patched in Python -, the limitations in the docstrings; no exact comparison with the C++ part; the docstring of exudyn.symbolics.systemModel shortened to the use of the class; symbolicSystem.md and symbolicUserItems.md go into it; the chapter checked for consistency as a whole).

CLOSED 2026-11-02 (#3222 resolved): docs/manual/symbolic.md with four sections, the notebook, UserItemCreator in userItems.md, the header of systemModel.py shortened; the design files remain with RG3.46.3. [log](exudynRevisionLog2026c.md#rg3-47)

#### **CLOSED_RG3.47.1** An example that solves a symbolic replicate of an mbs by the Python solvers and shows the solution in the renderer and the solution viewer

#3225.

CLOSED 2026-11-02 (#3225 resolved): the notebook tutorialSymbolicSystem is the example. [log](exudynRevisionLog2026c.md#rg3-47)

#### **CLOSED_RG3.47.2** runNotebooks.py runs the notebooks without the settings of the user

#3226.

CLOSED 2026-11-02 (#3226 resolved): EXUDYN_NO_USER_SETTINGS in the environment of each notebook. [log](exudynRevisionLog2026c.md#rg3-47)

### **CLOSED_RG3.48** The chapter "Solvers and system equations": a section on the system equations, the solvers and the system Jacobians

#3223 (maintainer 2026-11-02: "System equations of motion" is almost hidden in "Solvers in Exudyn" and the system Jacobians are not there; the section reflects the C++ part, the symbolic system referenced sparsely; systemJacobians.md goes into it).

CLOSED 2026-11-02 (#3223 resolved): solver.md "Solvers and system equations" with the section The system equations; docs/dev/internals/systemJacobians.md; systemJacobians.md removed. [log](exudynRevisionLog2026c.md#rg3-46-1)

### **CLOSED_RG3.49** Leave the functions whose names start with an underscore out of the generated reference pages

#3224 (maintainer 2026-11-02: they are internals without the usual docstrings and may change without notice).

CLOSED 2026-11-02 (#3224 resolved): utilityDocsModel._IsInternal; 1120 lines fewer in 15 pages. [log](exudynRevisionLog2026c.md#rg3-49)

### **CLOSED_RG3.50** The design notes of finished steps into the internals and the manual

#3521 (maintainer 2026-11-15: the design notes related to finished steps converted to internals, by WORKFLOW.md 8.4; parts that fit the user documentation into the manual).

CLOSED 2026-11-15 (#3521): linearAlgebra.md, sparseSolvers.md, parallelRegions.md, superElements.md and raytracer.md in docs/dev/internals from nine design notes (four of the linear algebra, solverBaseline obsolete), the links in the sources updated, two manual paragraphs; the notes of open steps stay; the open items of the removed notes listed in the log, not raised. [log](exudynRevisionLog2026c.md#rg3-50)

### **CLOSED_RG3.51** The design notes of closed steps into the internals: the tetrahedra, the contact friction, the constraint forces

#3601 (maintainer 2026-11-19: check if design files could be closed and migrated into the internals, with the usual procedure; RG22.1.1 close the design note). CLOSED 2026-11-19 (#3601): of the 16 notes, three belong to closed steps - nonlinearTetrahedra.md (RG22.1.1), advancedItemContact.md (RG4.38), constraintForces.md (RG4.40, RG4.41) - now docs/dev/internals/solidTetrahedra.md, contactFriction.md, constraintForces.md, the notes removed; the open parts of nonlinearTetrahedra.md to loadDistributed.md, markerSuperElementRigid.md and materials.md. Kept, their steps open: advancedSolvers (RG20.3), coupledSystems and systemContainerParallel (RG5.10, halted), cudaRoadmap, futureContactModule, materials (RG22.3), robotics (RG19.15.2), symbolicSystem, systemExport, uniformEvaluation, userItems2 (RG14), loadDistributed (RG22.4), markerSuperElementRigid (RG22.2). [log](exudynRevisionLog2026c.md#rg22-1-1)

### **CLOSED_RG3.52** helicalJoint.md: TorqueLocal as computed since #3581

#3602 (maintainer 2026-11-19: add steps and issues for what was found while migrating the design notes, RG3.51, and do it right away). Section 6 of the internals page gives TorqueLocal as the copy of the multipliers from before #3581.

CLOSED 2026-11-19 (#3602): section 6 of helicalJoint.md gives TorqueLocal as the torque on marker 0 from the rows (JointTorqueOnMarker0), its z component the thread torque, with a link to constraintForces.md. [log](exudynRevisionLog2026c.md#rg3-52)

### **CLOSED_RG3.53** CLAUDE.md in a part for users and one for developers, CLAUDE.local.md, the working principles in CODING_STYLE.md, exudynRevisionInfo2026.md dissolved into the dev documents

#3604. Maintainer 2026-11-19: CLAUDE.md separates the sessions of users and developers right away; the logs and closed plans consulted when needed; maintainer-specific instructions in an untracked CLAUDE.local.md; CODING_STYLE.md checked and given the working principles; exudynRevisionInfo2026.md dissolved.

CLOSED 2026-11-19 (#3604): CLAUDE.md part A (using) and B (developing), CLAUDE.local.md ignored by git; CODING_STYLE.md: Working principles, five outdated passages, the abbreviation table linked; docs/dev/DECISIONS.md; the rest of the info document as the appendix of log 2026; the cleanup review in the rules of the plan. [log](exudynRevisionLog2026c.md#rg3-53)

### **CLOSED_RG3.54** CODING_STYLE.md: the mark of a change by another author, the Python names of the errors; the appendix of log 2026 reduced to the facts still cited

#3605. Maintainer 2026-11-19 (second iteration of #3604): the marking of changed code revised; the Python names of the errors; the appendix of log 2026 only with the facts still cited; the cleanup review in the next steps.

CLOSED 2026-11-19 (#3605): CODING_STYLE.md sections 1 and 10.2; log 2026 appendix: facts 18, 19, 19a, 26-29 and the transition table; WORKFLOW.md without the caveats of facts 11 and 13; next step 5. [log](exudynRevisionLog2026c.md#rg3-54)

### **CLOSED_RG3.55** The PDF: the formulas of the contact theory within the text width, a darker green of the marked terms, the log baseline reviewed

#3620. Maintainer 2026-11-21: review the findings of checkPdfLog.py, then rewrite the baseline; the formulas of the sphere-sphere contact (the derivative of f_c by the velocities) leave the page, the green is too light.

CLOSED 2026-11-21 (#3620): the wide formulas of the contact theory and of five item pages on several lines, termC RGB 0 128 0, the baseline rewritten (581 findings, 0 new).

## **CLOSED_RG4** Implementation problems and bugs

Real, reproducible problems that need a plan rather than a fix. Put off by a decision of the maintainer, not planned:
`NodeGenericAE` as the owner of Lagrange multipliers (#2736, a case re-opens it).

### **CLOSED_RG4.1** Remove the platform differences of the contact and friction models by finding their causes

CLOSED 2026-10-16 (#2954, #2990; maintainer: the successful macOS run, tmp/MacOS/testSuiteLog_V1.13.90.dev1_darwin-ARM-64bit-P3.13.txt):
Linux and macOS ARM give the Windows results - all 193 test models and 94 mini examples within their tolerance, the
former macOS-only models with an error of 0 or 1e-16. `UnresolvedOnLinux()` is empty, `UnresolvedOnMacOS()` keeps
objectFFRFreducedOrderTest.py for cp314, whose modes come from numpy. [log](exudynRevisionLog2026c.md#rg4-1)

The known differences are listed in `UnresolvedOnLinux()` and `UnresolvedOnMacOS()` (`python/testing/runTestSuiteRefSol.py`,
the macOS list also for Linux ARM, #2919); every entry removed is a real fix. The measurements and their history are in
the log of revision2026b step RG4.1.

#### **CLOSED_RG4.1.2** Look for one mechanism behind the macOS-only differences

CLOSED 2026-10-16 (#2990): Eigen's fused multiply-add on NEON (`__ARM_FEATURE_FMA`, `EIGEN_HAS_SINGLE_INSTRUCTION_MADD`).

ANCF contact and sliding models and a gravity connector (`ANCFbeltDrive`, `ANCFcontactCircleTest`,
`ANCFgeneralContactCircle`, `ANCFslidingAndALEjointTest`, `connectorGravityTest`), and since 1.13
`geometricallyExactBeamRightAngleFrame` and `objectFFRFreducedOrderTest` (cp314). `-ffp-contract=off` for every unix
build (since #2869) reduced the macOS differences from 8 to 3 models.

2026-10-16 (maintainer: is RG4.1 resolved now?): Linux is - `UnresolvedOnLinux()` is empty. macOS is not yet known:
the suite passes since the Eigen plugin, but the 8 entries of `UnresolvedOnMacOS()` do not count for the exit code,
and the newest Mac log in tmp/MacOS is of 1.13.75. tmp/MacOS/MacAgentRequest6.md asks for the log of a full run;
the entries that match are then removed, and RG4.1 closes when the list is empty or every remaining entry has its
cause.

#### **CLOSED_RG4.1.3** Test the math library and uninitialized values as causes, each with a build switch

CLOSED 2026-10-16 (#2954): the math library was the cause on Linux (RG4.1.3.4); no uninitialized values were needed.

- the transcendental functions (`atan2`, `sin`, `exp`, `pow`, ...) differ in the last bit between glibc, the MSVC
  UCRT and Apple's libm; `sqrt` does not. Test: route them through one header (`EXUmath::Atan2`, ...) with a switch
  to portable implementations, rerun the suite; the entries that vanish were caused by them;
- `SlimVectorBase`, `ConstSizeVectorBase`, `ConstSizeMatrixBase` and members without initializer leave values
  uninitialized. Test: a switch that fills default-constructed linalg objects with NaN; on Linux valgrind or
  `-fsanitize=memory` on the affected models;
- not checked yet: the iteration order of unordered containers and unstable sorts with equal keys.

##### **CLOSED_RG4.1.3.1** Measure the math library of each platform with exudyn.experimental.EvaluateMathFunction

CLOSED 2026-10-10 (#2947): Windows and Linux differ by 1-3 ULP in 0.1-55 % of the arguments of every transcendental function; sqrt and fmod agree.

##### **CLOSED_RG4.1.3.2** Port the math functions of musl libc and compare their results and speed

CLOSED 2026-10-10 (#2948): `EXUmath::Portable`, the same bits on Windows x64 and Linux x86-64, in both modules; 0.4-1.7 times the time of the library.

##### **CLOSED_RG4.1.3.3** Route the math calls of Exudyn through EXUmath with the switch EXUDYN_PORTABLE_MATH and rerun the suites

CLOSED 2026-10-10 (#2949): 173+74 calls through `EXUmath`; switch off bit-identical; switch on removes 6 of the Linux/macOS differences, `generalContactCylinderTest` stays; no time cost measured. [log](exudynRevisionLog2026c.md#rg4-1-3-3)

##### **CLOSED_RG4.1.3.4** Make EXUDYN_PORTABLE_MATH the default and record the references with it

CLOSED 2026-10-10 (#2954, maintainer: good to go): 53 suite values, 16 of the fast module and perfRigidPendulum recorded again; `UnresolvedOnLinux()` from 12 to 3; macOS ARM measured on Monday. [log](exudynRevisionLog2026c.md#rg4-1-3-4)

##### **CLOSED_RG4.1.3.5** Time the library, the portable functions and what Exudyn calls in the experimental function

CLOSED 2026-10-10 (#2952): implementation `exudyn` of `EvaluateMathFunction`; `mathFunctionsPlatform.py --timing`. [log](exudynRevisionLog2026c.md#rg4-1-3-5)

##### **CLOSED_RG4.1.3.6** Call the math functions as EM::Sin, or Sin with using namespace EM, and refuse the library functions in a check

CLOSED 2026-10-10 (#2953): namespace EM with the 14 functions; `tools/checkMathFunctions.py` in the commit gate. [log](exudynRevisionLog2026c.md#rg4-1-3-6)

##### **CLOSED_RG4.1.3.7** Give Python the portable math functions and use them for initial values and test results

CLOSED 2026-10-11 (#2956): math.sin and numpy in the initial values; done in RG11.10, `UnresolvedOnLinux()` empty. [log](exudynRevisionLog2026c.md#rg11-10-4)

##### **CLOSED_RG4.1.3.8** Let Eigen multiply and add on arm64 instead of fusing, and verify it on macOS ARM

CLOSED 2026-10-15 (#2990, maintainer: the Mac reports the whole test suite passing with b8507905): `__ARM_FEATURE_FMA`
undefined around the Eigen includes and the DenseBase plugin `Linalg/EigenPluginNoMadd.h` that undefines
`EIGEN_HAS_SINGLE_INSTRUCTION_MADD`; Eigen unchanged. `UnresolvedOnMacOS()` is unchanged until a Mac log shows which of
its models now match. [log](exudynRevisionLog2026c.md#rg4-1-3-8-closed)

### **CLOSED_RG4.20** Port the revision of ObjectANCFThinPlate and complete the element

The port of a colleague's revision was done in revision2026b (#2857, #2858, #2859, #2864).

CLOSED 2026-11-14 with RG4.20.5.

Reopened by RG4.20.6, CLOSED again 2026-11-26 with it.

#### **CLOSED_RG4.20.5** Resolve the open issues of ObjectANCFThinPlate: rotation, slopes, two test problems

#2218 (the rotation as an access function), #2219 (the averaged rotation symmetric in both slopes, with the basis of
#2228), #2226 (the scaling of the slopes in `ShellMesh`), #2229 and #2230 (a cylindrical and a hemispherical problem
as test models).

CLOSED 2026-11-14: all its issues resolved (#2218, #2219, #2226, #2229, #2230).

##### **CLOSED_RG4.20.5.1** Scale the slopes in ShellMesh so that the cubic edges follow the mapped geometry

CLOSED 2026-10-14 (#2226): per element edge, the length for which the cubic passes through the mapped midpoint of the
edge (on a circle the best cubic, 4 R tan(angle/4)); on straight edges the derivative of the geometry times the
parameter length. Quarter cylinder of 3 elements: radius error 3.5e-7 against 5.8e-4 with the chord lengths; test
model shellMeshSlopesScalingTest.py. [log](exudynRevisionLog2026c.md#rg11-8-19)

##### **CLOSED_RG4.20.5.2** Close the rotation issues of the plate and of NodePointSlope12, done by the symmetric basis

CLOSED 2026-10-14 (#2218, #2219; maintainer: close them if resolved): the rotation, angular velocity and rotation
Jacobian of ObjectANCFThinPlate and the symmetric rotation of NodePointSlope12 with its
GetRotationJacobianTTimesVector_q came with #2228 (RG11.8.8). [log](exudynRevisionLog2026c.md#rg11-8-21)

##### **CLOSED_RG4.20.5.3** The plate rolled into a quarter cylinder and the pinched hemisphere as test model

#2229 (a cylindrical problem against ANCFCable2D), #2230 (the hemispherical problem against the literature). Maintainer 2026-11-14: resolve the open issues of ObjectANCFThinPlate now; #2218 and #2219 were already closed by RG4.20.5.2.

CLOSED 2026-11-14 (#2229, #2230): ANCFThinPlateBenchmarkTest.py - the strip rolled into a quarter cylinder agrees with the analytic radius and ObjectANCFCable2D to 2e-5 (8 elements); the pinched hemisphere 0.0929 (12 x 12 quarter), 0.0935 (24 x 24) against 0.094 and 0.0924. [log](exudynRevisionLog2026c.md#rg4-20-5-3)

#### **CLOSED_RG4.20.6** ObjectANCFThinPlate: the slopes of the reference configuration (#3750), no matrices allocated by the slope rotation Jacobians (#3751)

Found in RG24.6: GetSlopes doubles the slopes in the reference configuration (Director1/Director2 outputs); the element allocates 2 matrices in every residual, so that a plate with a contact triggers the memory allocation warning of the solver.

CLOSED 2026-11-26 (#3750, #3751): the total coordinates of the reference configuration in one helper of the plate; the slope rotation Jacobians of the slope nodes, the ANCF beam and the plate in fixed-size matrices - 1440 matrices in 20 steps of a clamped plate before, none now; ANCFThinPlateRotationTest.py checks both. [log](exudynRevisionLog2026c.md#rg4-20-6)

#### **CLOSED_RG4.20.7** ObjectANCFThinPlate drawn with bodies.deformationScaleFactor

#3756 (maintainer 2026-11-26: the plate ignores deformationScaleFactor; fix it if possible).

CLOSED 2026-11-26 (#3756): the mid surface and the slopes of the scaled displacements, the thickness along their normal; ANCFThinPlateDeformationScaleTest.py. [log](exudynRevisionLog2026c.md#rg4-20-7)

### **CLOSED_RG4.21** Flag the constraints that depend on velocities or time, and add their term to the initial accelerations

CLOSED 2026-11-06 (#303, #574): the initial accelerations with C_q v + C_t of the velocity-level constraints and 2 C_qt v + C_tt of those at position level, from the residuals of the constraints by central differences along the motion and in time; no flag needed, a constraint without time dependence gives zero; initialAccelerationsTest.py with a prescribed motion and a rolling coin; rollingCoinTest moved by 4.7e-3. [log](exudynRevisionLog2026c.md#rg4-21)

### **CLOSED_RG4.22** Add a 3D sliding joint with rotation, tested with the ANCF cable and beam

#2315, #2316, #2317.

Maintainer 2026-11-13: the locked rotations are switchable, one option for the axial rotation and one for the two others; as in the other joints, the switch changes the algebraic equations, not their number.

CLOSED 2026-11-13 (#2315, #2316, #2317): locked rotations on the ANCF cable (y, z) and the ANCF beam (x, y, z).

#### **CLOSED_RG4.22.1** Locked rotations about y and z on the ANCF cable

#2315, #2316. CLOSED 2026-11-13: ObjectJointSliding.constrainRotations[1], [2] implemented: the slope of the cable stays perpendicular to the z- and y-axis of the rigid marker m0; the sliding equation contains lambda_k r'' . n_k of the locked rotations; the analytical Jacobian (marker m0 by its global rotation Jacobian, the cable by SV_x, SV_xx, the sliding coordinate by SV_xxx) agrees with central differences to 2e-10; slidingJointRotationTest.py; the description of the joint. [log](exudynRevisionLog2026c.md#rg4-22-1)

#### **CLOSED_RG4.22.2** The sliding joint on the thick ANCF beam, with the torsion locked

#2317. MarkerBodyBeamShape and the joint work only on ObjectANCFCable; ObjectANCFBeam has other coordinates and a cross-section frame, which also allows constrainRotations[0] (torsion); maintainer 2026-11-13: the locked rotations switchable, the axial one and the other two separately.

CLOSED 2026-11-13 (#2317): ObjectJointSliding and MarkerBodyBeamShape on ObjectANCFBeam; the joint's equations and Jacobian written once by shape-function vectors for cable and beam; constrainRotations[0] locks the torsion on the beam (r_y . n_z = 0); Jacobian equal to central differences to 4e-11 with nonzero multipliers (the check of RG4.22.1 had zero multipliers, fixed); slidingJointRotationTest.py extended; #3502 raised (the type name ObjectANCFBeam). [log](exudynRevisionLog2026c.md#rg4-22-2)

### **CLOSED_RG4.23** Compute the Jacobian of ODE1 loads, with a test model

#1548.

CLOSED 2026-11-02 (#1548 resolved) with RG9.11.7.

### **CLOSED_RG4.24** Extend the viscous rolling friction of ObjectRollingDiscPenalty to any axis

#926: `rollingFrictionViscous` works only for an axis parallel to the plane today.

CLOSED 2026-11-11 (#926): the rolling friction acts against the velocity of the trail (the motion of the contact point, the output Velocity) instead of the velocity of the disc center; the same for an axis parallel to the plane, different for a tilted disc that turns; the moment on a moving ground added; the formula in the description. rollingDiscRollingFrictionTest.py. [log](exudynRevisionLog2026c.md#rg2-9-4)

### **CLOSED_RG4.25** Inspect the drift of the constraints during the time integration

CLOSED 2026-10-16 with RG4.25.3. #565 (maintainer 2026-10-15: monitoring in the solver at FinishStep, off by default;
tolerance 1e-5 and warning at 0.001 of it after the measurement; the SolveDynamic flag for TrapezoidalIndex2 only; a
Python function instead of a systemData function; no projection after the steps, which destabilizes the index 2 solver; a sensor function, and
the output variable for the joints). [log](exudynRevisionLog2026c.md#rg4-25)

#### **CLOSED_RG4.25.1** Check the drift in the solver and stop above a tolerance

CLOSED 2026-10-15 (#565): `generalizedAlpha.checkConstraintDrift`, `constraintDriftTolerance` 1e-5,
`constraintDriftCheckPeriod` 20; warning at 0.001 of the tolerance, exception above it; `solver.output.constraintDrift*`;
`SolveDynamic(index2CheckConstraints=True)` for TrapezoidalIndex2. Suite: index 3 at most 6.6e-9; rotatingTableTest
at half the step size. [log](exudynRevisionLog2026c.md#rg4-25)

#### **CLOSED_RG4.25.2** Give the drift to Python: function, ComputeItem, output variable, sensor function

CLOSED 2026-10-15 (#565): `mbs.ComputeConstraintResiduals`, `ComputeItemType.ConstraintDrift` and
`AlgebraicEquations_t` (also for nodes), `ConstraintEquation` for every constraint, `SensorUFSystemConstraintDrift`;
test model constraintDriftTest.py. [log](exudynRevisionLog2026c.md#rg4-25)

#### **CLOSED_RG4.25.3** Add sensor user functions for the energies of the system

CLOSED 2026-10-16 (#2997, maintainer: SystemQuantity and the derived classes exactly as proposed; all system functions
in one library with a good name, DrawSystemGraph split into ComputeSystemGraph and the drawing; the 1.13 interface of
the new functions may change; ComputeSystemDegreeOfFreedom needs the solver and stays in solver.py):
`exudyn.systemUtilities` with `SystemQuantity`, `SystemEnergy`, `SystemConstraintDrift` (`Compute`, `ComputeItems`,
`AddSensor`), `LoadPotentialEnergy`, `NumericalJacobian`, `ComputeConstraintResiduals`, `ComputeSystemGraph`,
`DrawSystemGraph`; `CreateLoadEnergySensor` and `SensorUFSystemConstraintDrift` removed; in `exudyn.utilities`; the
manual section *Quantities of the whole system*; test model systemUtilitiesTest.py.
[internals/systemUtilities.md](../dev/internals/systemUtilities.md), [log](exudynRevisionLog2026c.md#rg4-25-3)

##### **CLOSED_RG4.25.3.1** Revise NumericalJacobian and remove ItemODE2Coordinates before the move

CLOSED 2026-10-16 (#3004, maintainer: both to be revised; arguments as elsewhere in Exudyn): `ItemODE2Coordinates`
removed (`mbs.systemData.GetObjectLTGODE2`/`GetNodeLTGODE2` exist); `NumericalJacobian(mbs, function,
systemCoordinates, velocityLevel=False, epsilon=1e-8)` with a docstring to the conventions, kept public as the
counterpart of `mbs.ComputeItem`. [log](exudynRevisionLog2026c.md#rg4-25-3-numjac)

### **CLOSED_RG4.26** Decide what the examples do at the drift check of TrapezoidalIndex2

CLOSED 2026-10-16 (#3009, maintainer: the tutorials with the generalized-alpha solver, as the drift is large and users
would be misled; the ALE example with a smaller step size; rendererNOGLFWexample.py fixed): the two tutorials solve with
GeneralizedAlpha, the text explains the drift of index 2; the ALE example keeps the index 2 solver of its article with
constraintDriftTolerance 5e-3 - its drift is proportional to the step size (2e-3 at 4e-4, 9e-4 at 1e-4, 5e-4 at 5e-5),
so a smaller step does not reach 1e-5; rendererNOGLFWexample.py writes its image into the output directory.
[log](exudynRevisionLog2026c.md#rg12-5)

#3009 (found with runTestExamples.py in RG12.3.6): tutorialRigidBody.py and tutorialRigidBodyCreate.py stop with a drift
of 1.005e-5 at t = 1.7, fixedFixedANCFALEdiscreteMasses.py with 2.7e-4 - the check of RG4.25.1 is on for TrapezoidalIndex2;
the tolerance, the step size of the examples, or the check off in them.

### **CLOSED_RG4.27** Decide whether a contact switches off when its force pulls

#904. Maintainer 2026-11-09: a contact should not switch off when its force pulls; keep the behaviour of ObjectContactSphereSphere, with the list of the contacts and how they switch (now in the log) as the basis.

CLOSED 2026-11-10 (#904 closed as won't fix; maintainer 2026-11-10): the contacts keep switching by the gap; the general section of the contacts says that the damping may give a negative contact force at the end of a contact, which keeps the linear spring-damper behaviour, and names the restitution-based impact models as the alternative; every contactDamping refers to it. [log](exudynRevisionLog2026c.md#rg4-27)

### **CLOSED_RG4.28** Fix the gcc build of 1.13.599 and its warnings

#3464 (maintainer 2026-11-12: the Linux build error, built in WSL with the conda environments).

CLOSED 2026-11-12 (#3464): built in WSL; the ambiguous py::str of a dict, the uninitialized Matrix3D, the inline IntersectRayWithItem and the narrowing sin/cos fixed; the backslashes of the pybind descriptions escaped (8 LaTeX docstrings of exudyn.cUtilities were broken on every platform). Linux suite: 341 of 343 test models, all mini examples; the two others are #3465 (RG4.29), the same with Matrix3D as ConstSizeMatrix, so the switch is bitwise on gcc. [log](exudynRevisionLog2026c.md#rg4-28)

### **CLOSED_RG4.29** Find why journalBearingTest and sliderCrank3Dbenchmark differ on Linux

#3465, found in RG4.28 (the first Linux run since 1.13.81).

CLOSED 2026-11-13 (#3465, #3482): Python ** (the C library pow) in the user function of journalBearingTest.py, and np.dot (the platform BLAS) for the initial angular velocity of rotation vector nodes in CreateRigidBody; both written with sums in a fixed order; new references. [log](exudynRevisionLog2026c.md#rg4-29)

### **CLOSED_RG4.30** runPerformanceTests.py skips a model whose package of the tests extra is missing

#3466 (maintainer 2026-11-12: exudev perf --fast on Linux, venvExuP313, failed in perfObjectFFRFreducedOrder.py, which needs scipy).

CLOSED 2026-11-12 (#3466): scipy was missing in WSL's venvExuP313; the performance runner skips such a model like the test suite (not failed, not in the times, listed, skipped in the JSON). [log](exudynRevisionLog2026c.md#rg4-30)

### **CLOSED_RG4.31** Find why contactPrimitivesTableTest differs on macOS ARM

#3496. Found in the release rehearsal (#3495): 10.521949247439636 on macos-15 against 10.5211014088147 on Windows and Linux (x86-64 and aarch64); the first operation that differs, then the model out of UnresolvedOnMacOS. Needs a macOS run (GitHub CI or a Mac).

CLOSED 2026-11-24 (#3496): the maintainer's suite on a Mac (V1.13.876.dev1) gives the Windows value of contactPrimitivesTableTest to the last digit, all 430 test models and 120 mini examples pass; the model is out of UnresolvedOnMacOS. [log](exudynRevisionLog2026c.md#rg4-31)

### **CLOSED_RG4.32** The workers of the TaskManager read a job with acquire ordering

#3499. Found in the release rehearsal of 1.14 (#3495, second run): the tests of the Ubuntu aarch64 wheel for Python 3.13 ended with a segmentation fault (exit code 139) in persistentThreadsTest.py; the first run had passed on aarch64. The start and end flags of a job were loaded with memory_order_relaxed: on ARM a worker could see the start flag before the job pointer and call the destroyed std::function of the previous job.

CLOSED 2026-11-13 (#3499): MEMORY_ORDER_SYNCLOAD in Threading.cpp is std::memory_order_acquire (the stores were already seq_cst); both test suites and pytest pass on Windows; the aarch64 check is the next run of the Wheels workflow. [log](exudynRevisionLog2026c.md#rg4-32)

### **CLOSED_RG4.33** ObjectANCFBeam reports the type name ANCFBeam

#3502. GetTypeName of ObjectANCFBeam returns 'ObjectANCFBeam', every other object omits the prefix and the factory registers 'ANCFBeam'; so the objectType of mbs.GetObject cannot be added again, and messages read 'ObjectObjectANCFBeam'.

CLOSED 2026-11-13 (#3502): five items returned a type name the factory does not know (ObjectANCFBeam, ObjectBeamGeometricallyExact, ObjectConnectorHydraulicActuatorSimple, ObjectContactPrimitiveConvex, MarkerBodiesRelativeRotationCoordinate); all return the class name without the kind; test_itemTypeNames.py checks every definition against the factory. [log](exudynRevisionLog2026c.md#rg4-33)

### **CLOSED_RG4.34** Vector lists raise IndexError for an index out of range and copy a list of their own type

#3512. Found in revision2026c step RG7.19.3: a for loop over a Vector3DList ends with an InternalError (the range check of ResizableArray; undefined behaviour in exudynCPPfast), and Vector3DList(aVector3DList) raises a TypeError. The same in Vector2DList and Vector6DList; the copy also in Matrix3DList and Matrix6DList.

CLOSED 2026-11-14 (#3512): PyVectorList::PyGetItem with the range check raises IndexError as the matrix lists do, so a for loop stops at the end; all five lists copy an instance of their own class; vectorListsTest.py. [log](exudynRevisionLog2026c.md#rg4-34)

### **CLOSED_RG4.35** The velocity of a link point of ObjectKinematicTree on a floating base is its Jacobian times the velocities

#3514. Found in revision2026c step RG7.19.5 (#3513): off the unit norm of the Euler parameters, MarkerKinematicTreeRigid on a floating base gives A A^T p_t + A (omega x r) for the base, not J q_t, which its loads and connectors use.

CLOSED 2026-11-14 (#3514): CObjectKinematicTree::ComputePointVelocityFloatingBase, the Jacobian columns times the velocities, for the markers and the Velocity output on a floating base; RK44 against the user marker 3e-15 (before 1.9e-9); userKinematicTreeMarkerTest.py with a state off the unit norm. [log](exudynRevisionLog2026c.md#rg4-35)

### **CLOSED_RG4.36** SymbolicSystem.SystemJacobian takes the reaction forces of a joint on Euler parameters as the residual does

#3516. Found in revision2026c step RG7.19.6 (#3515): the columns of the multipliers of a joint hold C_q^T, the derivative of the constraint equations, while the residual has J_pos^T and J_rot^T of the markers, G-projected on Euler parameters; 3.3e-3 against central differences for a rigid body on a spherical joint away from its origin.

CLOSED 2026-11-15 (#3516): _JointReactionMatrix, the matrix of the reaction forces of a joint, in ODE2ReactionForcesLHS and as the columns of the multipliers of SystemJacobian; a rigid body on Euler parameters with a joint away from its origin 3.3e-3 -> 1.4e-13 against central differences. [log](exudynRevisionLog2026c.md#rg4-36)

### **CLOSED_RG4.37** The deprecated item parameter names with the prefix physics out of the shipped test models, tests and benchmarks

#3526 (maintainer 2026-11-16: the old nomenclature of these parameters is to go). Seven scripts rewritten by exudev scripts --fix; test_itemParameterDeprecation.py keeps the old names on purpose.

CLOSED 2026-11-16 (#3526 resolved): seven scripts rewritten by exudev scripts --fix, also their deprecated settings (avx2Benchmark.py, solverBaseline.py); results unchanged, the suite passes.

### **CLOSED_RG4.38** Rolling and drilling resistance and the bristle stiffness of the contact objects

#2131, #2097. Design: advancedItemContact.md (evaluated 2026-11-16; now docs/dev/internals/contactFriction.md). Maintainer 2026-11-16: the step approved, the parameter names rollingFriction, rollingViscousFriction, drillingFriction, drillingRadius, drillingViscousFriction, frictionStiffness, frictionDamping and the viscous terms proportional to the normal force agreed; the other open questions of the note (section 7: drilling radius as a parameter, bristle state from the material points, data node size by the options, the force form of the rolling disc) follow its proposals unless the maintainer decides otherwise. All parameters default to 0, existing models unchanged.

Maintainer 2026-11-17: the advanced contact features only for ContactSphereTriangle, ContactCylinderTriangle, later ContactCylinderCylinder and ContactSphereTorus; ContactConvexConvex only the bristle stiffness (rolling would be strange there, the bristle avoids the sliding by the friction regularization); none for the other contacts. The bristle stiffness increases the number of data coordinates, which the documentation states clearly. First ContactSphereTriangle (RG4.38.1, RG4.38.3), checked by the maintainer, then the others.

| object | rolling | drilling | bristle | sub-step |
|---|---|---|---|---|
| ContactSphereTriangle | yes | yes | yes | RG4.38.1, RG4.38.3 |
| ContactCylinderTriangle | about the axis | no | yes | RG4.38.8 |
| ContactSphereTorus | yes | yes | yes | RG4.38.9 |
| ContactCylinderCylinder | about the axes | no | yes | RG4.38.10 |
| ContactConvexConvex | no | no | yes | RG4.38.11 |

Maintainer 2026-11-17: ContactSphereTriangle (RG4.38.1, RG4.38.3) checked, the tests look good; continue with the other contact objects.

CLOSED 2026-11-19: all sub-steps closed; the design note advancedItemContact.md into the internals (#3601).

#### **CLOSED_RG4.38.1** ContactPrimitiveTorque and ContactSphereTriangle with rolling and drilling resistance

#2131. The shared law beside ContactPrimitiveForce, the data node with the regimes; tests 1, 2, 5 of the note (sphere rolling to rest, spinning sphere stopping, sphere on a slope).

CLOSED 2026-11-17 (#3560): ContactPrimitiveTorque, rolling and drilling of ContactSphereTriangle without data coordinates (the active set of the data failed at the start, see the log); tests 1, 2 and the drilling test; test 5 (slope) waits for RG4.38.6. [log](exudynRevisionLog2026c.md#rg4-38-1)

#### **CLOSED_RG4.38.2** Rolling and drilling resistance of ContactSphereSphere, SphereCylinder and SphereTorus

#2131. Test 6 of the note.

CLOSED 2026-11-17 (not planned, maintainer): no rolling or drilling resistance for ContactSphereSphere and ContactSphereCylinder; ContactSphereTorus moved to RG4.38.9.

#### **CLOSED_RG4.38.3** The bristle stiffness of the sliding friction in ContactSphereTriangle, the data coordinates it adds

#2097. Tests 3 and 4 of the note (stick under a small load, slip limit). The table of the data coordinates in the description, with and without the bristle stiffness.

CLOSED 2026-11-17 (#3560): frictionStiffness, frictionDamping of ContactSphereTriangle, the bristle integrated from the velocity with the return mapping, data coordinates 4..7 (8 in all), the table in the description; tests 3, 4. For the check by the maintainer before RG4.38.8. [log](exudynRevisionLog2026c.md#rg4-38-1)

#### **CLOSED_RG4.38.4** Rolling and drilling resistance of the other point contacts and the line contacts

#2131. Cylinder, cone, convex where the contact point and the radius are defined; rolling about the axis of the line contacts.

CLOSED 2026-11-17 (not planned, maintainer): replaced by RG4.38.8 (CylinderTriangle), RG4.38.10 (CylinderCylinder) and RG4.38.11 (ConvexConvex, bristle only); none for the cone and PrimitiveConvex contacts.

#### **CLOSED_RG4.38.5** Dry rolling resistance and drilling of ConnectorRollingDiscPenalty

#2131. Test 7 of the note.

CLOSED 2026-11-17 (not planned, maintainer): no dry rolling resistance or drilling of ConnectorRollingDiscPenalty for now.

#### **CLOSED_RG4.38.6** A stick state of rolling and drilling, if RG4.38.3 shows the need, its stiffness from frictionStiffness and the radius

#2097.

Maintainer 2026-11-16: no rollingStiffness - it would be the bristle stiffness of the contact patch itself; the note gets a comparison with penalty-based rigid body contact and DEM (section 8).

Maintainer 2026-11-18: needs more information, believes not needed.

CLOSED 2026-11-18 (not planned, maintainer): no stick state of drilling (no constant torque about the normal expected) nor of rolling (a wheel need not stop completely by rolling resistance); the effects documented instead (RG4.38.17, #3590).

#### **CLOSED_RG4.38.7** The documentation: one general section on friction, rolling and drilling of the contact objects

#2131, #2097. With the parameter table of the note, instead of the same text per object.

CLOSED 2026-11-18 (#2131, #2097): the section sec-contact-friction of the general section of the contacts, with the table; the descriptions link it. [log](exudynRevisionLog2026c.md#rg4-38-9)

#### **CLOSED_RG4.38.8** ContactCylinderTriangle: rolling resistance about the axis and the bristle stiffness

#3546. After ContactSphereTriangle is checked by the maintainer.

CLOSED 2026-11-18 (#3546): rollingFriction, rollingViscousFriction about the axis (zero on the cap), frictionStiffness, frictionDamping per contact point (4 more data coordinates per point), in the shared ContactPrimitivePoints.h for RG4.38.10/11; CreateCylinderTriangleContact; contactCylinderTriangleRollingTest.py. [log](exudynRevisionLog2026c.md#rg4-38-8)

#### **CLOSED_RG4.38.9** ContactSphereTorus: rolling and drilling resistance and the bristle stiffness

#3547. Later, after RG4.38.8.

CLOSED 2026-11-18 (#3547): the seven parameters, the law of ContactSphereTriangle, the bristle in the data coordinates 4..7; contactSphereTorusRollingTest.py. [log](exudynRevisionLog2026c.md#rg4-38-9)

#### **CLOSED_RG4.38.10** ContactCylinderCylinder: rolling resistance about the axes and the bristle stiffness

#3548. Later, after RG4.38.8.

CLOSED 2026-11-18 (#3548): rolling about the axes with the effective radius, the bristle per point; contactCylinderCylinderRollingTest.py. [log](exudynRevisionLog2026c.md#rg4-38-10)

##### **CLOSED_RG4.38.10.1** ContactCylinderCylinder: nearly parallel sides in line contact, not by their caps

#3571. Found with RG4.38.10: a tilt of 1e-6 to 1e-3 rad, as in every numerical Jacobian, made the closest point of the axis lines go far off and the points fall back to the caps.

CLOSED 2026-11-18 (#3571): below a sine of 1e-3 the sides are parallel. [log](exudynRevisionLog2026c.md#rg4-38-10)

##### **CLOSED_RG4.38.10.2** The limit of the bristle for its force with the damping

#3572. Found with RG4.38.10: the stick regime was decided by k|u| alone while the force in stick is k u + d v; also ObjectContactSphereTriangle.

CLOSED 2026-11-18 (#3572): the limit for k u + d v, also in ObjectContactSphereTriangle. [log](exudynRevisionLog2026c.md#rg4-38-10)

#### **CLOSED_RG4.38.11** ContactConvexConvex: the bristle stiffness of the sliding friction only

#3549. No rolling or drilling: the several contact points resist rolling by their lever arms; the bristle avoids the sliding by the regularization.

CLOSED 2026-11-18 (#3549): the bristle per point, the blocks by the point ids with it; in contactCylinderCylinderRollingTest.py. [log](exudynRevisionLog2026c.md#rg4-38-10)

##### **CLOSED_RG4.38.11.1** ContactConvexConvex: a cube resting on a box without load fails when the data node starts apart

#3573. Found with RG4.38.11 (maintainer 2026-11-18: raise and do): Newton fails within 10 ms with the data node apart at the start, also without the bristle; with a load or the data in contact it runs.

CLOSED 2026-11-18 (#3573): GJK reported the resting box as touching, EPA returned normals off the face: near contact the separation along the best face normal of either shape replaces their result where it is no less; the cube at rest from apart runs with and without the bristle. [log](exudynRevisionLog2026c.md#rg4-38-11-1)

#### **CLOSED_RG4.38.12** PostNewtonFlags::UpdateJacobian, set by the contact objects, read by no solver

#3574 (maintainer 2026-11-18: raise the issue). Found with RG4.38.11.1: the connectors and contact objects set the flag after a switch of their state, no solver reads it; the modified Newton method keeps the old Jacobian. To check with measurements: the solvers update the Jacobian on the flag, or the flag is removed.

Maintainer 2026-11-18: update the Jacobian on the flag (recommended), measured in a sub-step.

CLOSED 2026-11-18 with RG4.38.12.1: the Jacobian update on the flag, the default.

##### **CLOSED_RG4.38.12.1** Measure the Jacobian update on the flag UpdateJacobian on the contact tests and examples

#3574. The modified Newton method updates its Jacobian when an object sets the flag; Newton iterations, Jacobian updates and time of the contact test models and contact examples before and after, both modules; then the decision on the default.

CLOSED 2026-11-18 (#3574): CSystem::PostNewtonStep collects the flag per thread, CSolverBase::PostNewton requests the Jacobian update if discontinuous.updateJacobianAfterSwitch (default True). 55 contact test models: Newton iterations 1164054 -> 1101400 (-5.4 %), Jacobians 326479 -> 326754, time 35.7 -> 31.4 s (contactPrimitivesTableTest 2.55 -> 1.30 s, convexConvexContactTest 2.45 -> 0.72 s); 15 references moved, most within 1e-12 to 1e-5; contactSphereSphereTest 0.4417 -> 0.4114, a bouncing impact model sensitive to the step size (h/2: 0.3436 / 0.3452, h/4: 0.33267 / 0.33265). [log](exudynRevisionLog2026c.md#rg4-38-12)

#### **CLOSED_RG4.38.13** The contact test models show a ground plate and shadows

#3576 (maintainer 2026-11-18: always a ground plate like the checkerboard, and shadows on, to make the contact visible). The graphics of the existing ground, the shadow in the viewer block only; the results unchanged.

CLOSED 2026-11-18 (#3576): 32 contact test models with a CheckerBoard in the graphics of their existing ground (2D models: the x-y plane behind) and light0.shadow 0.3 in the viewer block; createContactSphereSphere.py gets its ground after the result; contactSphereTorusMomentumTest.py and generalContactTriangleMomentumTest.py without (free bodies, no ground); all results unchanged, in test mode and run alone. [log](exudynRevisionLog2026c.md#rg4-38-13)

#### **CLOSED_RG4.38.14** GJK and EPA for two almost parallel touching faces in GeometryConvex.h

#3578 (maintainer 2026-11-18: raise and add a step). Found with RG4.38.11.1: ConvexConvex is corrected by the face separation, exudyn.cUtilities.Distance and the other users of ConvexDistance not.

CLOSED 2026-11-18 (#3578): the face normals of box, triangle and caps as candidates after EPA, by their support value; the resting shapes in convexDistanceTest.py. [log](exudynRevisionLog2026c.md#rg4-38-14)

#### **CLOSED_RG4.38.15** ContactCylinderCylinder: the pushed cylinder with the modified Newton method

#3579 (maintainer 2026-11-18: low priority). The grazing middle point of the line contact suspected; after RG4.38.12.

CLOSED 2026-11-19 (#3579, maintainer: do it): not reproducible after #3574 - the pushed cylinder with the modified Newton method in 24 cases (step sizes 5e-4, 1e-3, 2e-3; forces 0.1 to 2.5 of the limit) in both modules agrees with the full Newton method (one stick position 1.6e-4 apart in the fast module, both converged), also with updateJacobianAfterSwitch = False; the earlier failure was seen during the work on #3573, before its fix of ComputePoints and before #3574; its cause is not known. contactCylinderCylinderRollingTest.py runs with the modified Newton method again, the result unchanged in both modules. [log](exudynRevisionLog2026c.md#rg4-38-15)

#### **CLOSED_RG4.38.16** ANCFbeltDrive.py and generalContactFrictionTests.py run alone with EXUDYN_OUTPUTDIRECTORY

#3580 (maintainer 2026-11-18: issue and step). Found with RG4.38.13: LoadSolutionFile of a relative path while the solver writes into the output directory.

CLOSED 2026-11-18 (#3580): mbs.SolutionViewer() without the loaded solution, which reads the file the solver wrote; both run alone and in test mode with the result unchanged. [log](exudynRevisionLog2026c.md#rg4-41-6)

#### **CLOSED_RG4.38.17** The effects of rolling and drilling resistance without a stick state in the descriptions

#3590 (maintainer 2026-11-18): RG4.38.6 not done; the creep under a torque below the limit, on a slope, and a wheel not stopping completely, said in the descriptions.

CLOSED 2026-11-18 (#3590): a section Rolling and drilling resistance in the general section of the contacts. [log](exudynRevisionLog2026c.md#rg22-1-19)

#### **CLOSED_RG4.38.18** ContactSphereTorus: the arguments of PostNewtonStep, and ProjectInPlane along the normal

#3594 (found in RG4.38.9, fixed there): the friction switch error from the position of the groove circle. #3595: EGeometry::ProjectInPlane subtracts the distance to the plane from every component; the groove circle and the normal are wrong for a sphere outside the plane of the torus; the fix changes the torus tests.

CLOSED 2026-11-18 (#3595): pPlane minus the component along the normal; contactDistanceOutputTest has its torus 0.1 beside the path of the ball, so that the closed form checks a sphere out of the plane (matched to 1e-15; the old projection threw there with the ball on the axis); ballBearingTest -3 percent (the balls leave the plane under the axial load), contactSphereTorusMomentumTest 1.5e-9.

### **CLOSED_RG4.39** numpy-stl in the extra all instead of common

#3536 (maintainer 2026-11-16). numpy-stl is used only by graphics.FromSTLfile(..., useNumpySTL=True) since #3264.

CLOSED 2026-11-16 (#3536): pyproject.toml, the extras table of condaEnvironments.md and the revisions.

### **CLOSED_RG4.40** CoordinateConstraint: the same sign of the output Force after SolveStatic and SolveDynamic

#3552 (maintainer 2026-11-17: approved as a step of its own). Found in RG22.1.8.2: +10 after SolveStatic, -10 after SolveDynamic at the same state; the tests of the plasticity compare the magnitude.

CLOSED 2026-11-17 (#3552): the static residual subtracts C_q^T lambda (and C_y^T lambda), its Jacobian with -C_q^T: the multipliers have the sign of the time integration; the derivative of the reaction forces now consistent in the static Jacobian. [log](exudynRevisionLog2026c.md#rg4-40)

#### **CLOSED_RG4.40.1** The static solver writes its residual with the signs of the dynamic solvers

#3562 (maintainer 2026-11-17: approved). -RHS + C_q^T lambda in the ODE2 rows, the Jacobian [[K, C_q^T],[C_q, 0]] as in the time integration and in exudyn.solver; the reaction forces added in place, one negation instead of a temporary vector.

CLOSED 2026-11-18 (#3562): the ODE2 rows -RHS + C_q^T lambda, the Jacobian [[K, C_q^T],[C_q, 0]]; the multipliers unchanged, two static references within the Newton tolerance. [log](exudynRevisionLog2026c.md#rg4-40-1)

### **CLOSED_RG4.41** Evaluate the reaction forces of the constraints and joints: meaning, sign and frame

Maintainer 2026-11-17: check the constraint forces of the basic constraints and the joints, their interpretation and signs; at least the documentation says which forces and torques an output gives, ideally they are what a user expects (in some GenericJoint cases the torques are possibly mixed in the two body frames). One sub-step per class of joints; the results go into the design file [constraintForces.md](../dev/internals/constraintForces.md) (now in the internals) and, after completion, mostly into the item descriptions (RG4.41.6) rather than into internals. #3552 (RG4.40) is the first finding.

Maintainer 2026-11-17: the evaluation of RG4.41.1 looks good; the Lagrange multipliers should possibly all have the same interpretation, positive on the same marker (m0), although unexpected for a coordinate constraint on the ground, as it is more consistent; errors and strange behavior are reported in the chat; after the check of the whole evaluation by the maintainer, the results go into the descriptions and the implementation issues are fixed.

Maintainer 2026-11-18: positive on marker 0 confirmed for all multipliers.

CLOSED 2026-11-18: RG4.41.1-RG4.41.6.

2026-11-18 (maintainer): constraintForces.md into the documentation (points 1-3) and the numerical comparison with stiff spring-dampers: RG4.41.7, RG4.41.8.

CLOSED again 2026-11-18 with RG4.41.7, RG4.41.8.

#### **CLOSED_RG4.41.1** CoordinateConstraint and CoordinateVectorConstraint

#3553.

CLOSED 2026-11-17 (#3553): Force is lambda, the generalized force on marker 0, -k lambda on marker 1 (CoordinateVectorConstraint: X_m0^T lambda, -X_m1^T lambda); the same in the static and all implicit solvers, 0 in the explicit ones; constraintForces.md sections 3.0, 3.1; coordinateConstraintForceTest.py. Open for the maintainer (RG4.41.6): whether Force should give the force on marker 1. [log](exudynRevisionLog2026c.md#rg4-40)

#### **CLOSED_RG4.41.2** DistanceConstraint, SphericalJoint and RevoluteJoint2D

#3554.

CLOSED 2026-11-18 (#3554): DistanceConstraint Force = lambda, positive in tension, independent of the marker order; SphericalJoint and RevoluteJoint2D the force on marker 0, global; the same in the static and the implicit solvers; constraintForces.md 3.2, jointForceBasicTest.py. [log](exudynRevisionLog2026c.md#rg4-40-1)

#### **CLOSED_RG4.41.3** GenericJoint, RevoluteJointZ, PrismaticJointX, HelicalJointZ and JointUser: the frames of forces and torques

#3555.

CLOSED 2026-11-18 (#3555): ForceLocal the force on marker 0 in J0 for all; TorqueLocal copies the multipliers of the scalar products of the axes: (tau_x, -tau_y, -tau_z) stored for three rotations, (-tau_y, tau_x) for the revolute joints; alternativeConstraints singular at the solution; JointUser -C_mi^T lambda; constraintForces.md 3.3. For the maintainer: TorqueLocal from the rows (RG4.41.6). [log](exudynRevisionLog2026c.md#rg4-41-3)

#### **CLOSED_RG4.41.4** PrismaticJoint2D, JointSliding2D, JointSliding and JointALEMoving2D

#3556.

CLOSED 2026-11-18 (#3556): PrismaticJoint2D ForceLocal and JointSliding2D Force the force on marker 0, checked; JointSliding, JointALEMoving2D the same by the code; constraintForces.md 3.4. [log](exudynRevisionLog2026c.md#rg4-41-3)

#### **CLOSED_RG4.41.5** JointRollingDisc

#3557.

CLOSED 2026-11-18 (#3557): ForceLocal is the force on marker 1, the disc, in (lateral, forward, normal) - the one exception; constraintForces.md 3.5. For the maintainer: marker 0 or a documented exception (RG4.41.6). [log](exudynRevisionLog2026c.md#rg4-41-3)

#### **CLOSED_RG4.41.6** The results in the item descriptions and a general section on the constraints

#3558. After RG4.41.1 to RG4.41.5.

Maintainer 2026-11-18: the way of describing the constraint forces in constraintForces.md is good, most important what users get in the outputs; the document revised to the current state, with the open questions, their options and consequences, at its end (section 5, Q2-Q7; Q1 decided: marker 0).

Maintainer 2026-11-18: Q2-Q7 of constraintForces.md accepted as recommended: TorqueLocal computed (#3581), JointRollingDisc the documented exception, alternativeConstraints refused (#3582), PrismaticJoint2D Torque (#3583), the explicit solvers and the force on marker 1 in the descriptions only.

CLOSED 2026-11-18 (#3558): the convention in the general section of the constraints, the reaction forces of the joints in theirs, the output texts of all constraints and joints with the marker and the frame; jointForce3DTest.py; constraintForces.md with the decisions. [log](exudynRevisionLog2026c.md#rg4-41-6)

##### **CLOSED_RG4.41.6.1** TorqueLocal of the 3D joints: the torque on marker 0 in J0 from the rows

#3581 (Q2).

CLOSED 2026-11-18 (#3581): JointTorqueOnMarker0 (JointRelativeFrame.h), -A_J0^T of the rotational columns of marker 0 of all rows times lambda; GenericJoint, RevoluteJointZ, PrismaticJointX, HelicalJointZ give the applied T in J0 in all cases of RG4.41.3, swapped -T. [log](exudynRevisionLog2026c.md#rg4-41-6)

##### **CLOSED_RG4.41.6.2** GenericJoint refuses alternativeConstraints

#3582 (Q4); removed after the deprecation period.

CLOSED 2026-11-18 (#3582): MainObjectJointGeneric::CheckPreAssembleConsistency; the parameter described as deprecated; the case GenericAlternative of test_connectorInterface.py removed. [log](exudynRevisionLog2026c.md#rg4-41-6)

##### **CLOSED_RG4.41.6.3** PrismaticJoint2D: the output Torque

#3583 (Q5).

CLOSED 2026-11-18 (#3583): Torque = -(t0 x n1) lambda_1, global. [log](exudynRevisionLog2026c.md#rg4-41-6)

#### **CLOSED_RG4.41.7** The reaction forces of the constraints in the documentation

#3587 (maintainer 2026-11-18: yes to the points 1-3): the table of the outputs in the general section of the constraints, the derivation in solver.md, the conversion of the old TorqueLocal in revisions.md; constraintForces.md stays the record of the evaluation.

CLOSED 2026-11-18 (#3587): the table in the general section of the constraints (sec-constraint-reactionforces), the section 'The reaction forces of a constraint' in solver.md, the conversion of the old TorqueLocal in revisions.md. [log](exudynRevisionLog2026c.md#rg22-1-19)

#### **CLOSED_RG4.41.8** The reaction outputs against stiff spring-dampers

#3588 (maintainer 2026-11-18: yes): DistanceConstraint - SpringDamper, SphericalJoint - CartesianSpringDamper, GenericJoint - RigidBodySpringDamper in jointForce3DTest.py.

CLOSED 2026-11-18 (#3588): the same signs; RigidBodySpringDamper with stiffness 1e6 (1e9 with rotated frames: the static solver fails, the Jacobian of so stiff a spring), equal within the deflection 1e-6. [log](exudynRevisionLog2026c.md#rg22-1-19)

### **CLOSED_RG4.42** Integrate the ANCF thin plate benchmark tests

Maintainer 2026-11-17: approved, with the merge of ANCFThinPlateBenchmarkTest.py and the checks that add 1000 on failure. Six test models of a colleague (tmp/ANCFThinPlateTests, proposal PROPOSAL.md there): test mode fast, run directly the mesh of the literature with graphics; the reference values of the colleague are kept.

CLOSED 2026-11-18: RG4.42.1-RG4.42.6.

#### **CLOSED_RG4.42.1** shells.py and beltDriveALE.py without the removed visualization parameters

#3563.

CLOSED 2026-11-18 (#3563). [log](exudynRevisionLog2026c.md#rg4-40-1)

#### **CLOSED_RG4.42.2** The six models in python/TestModels with their reference values; ANCFThinPlateTests.py replaced

#3564.

CLOSED 2026-11-18 (#3564): the six models with the reference values of the colleague, reproduced to the last digit; ANCFThinPlateTests.py deleted. [log](exudynRevisionLog2026c.md#rg4-40-1)

#### **CLOSED_RG4.42.3** ANCFThinPlateBenchmarkTest.py merged into the cantilever and the hemispherical shell test

#3565.

CLOSED 2026-11-18 (#3565): the end moment in the cantilever test, the linear hemisphere in the hemispherical shell test, checks adding 1000; ANCFThinPlateBenchmarkTest.py deleted. [log](exudynRevisionLog2026c.md#rg4-40-1)

#### **CLOSED_RG4.42.4** Convergence studies and graphics in the thin plate tests

#3566.

CLOSED 2026-11-18 (#3566): the three models as functions of the mesh; run directly the tables and plots of the errors, the eigenmodes of the Schwab plate, the SolutionViewer of the static models; in test mode a coarser mesh (Schwab SSSS 2x2, hemisphere 3x3 - 2x2 fails statically -, cantilever 2 elements) with a larger error, the references unchanged. [log](exudynRevisionLog2026c.md#rg4-42-4)

#### **CLOSED_RG4.42.5** The mass-proportional load of ObjectANCFThinPlate from its mass matrix

#3567. The reference of the falling tapered plate changes (variable thickness, about 1e-4).

Maintainer 2026-11-18: the fix with the mass matrix, now; the issues and fixes of RG4.42 attributed to Michael Pieber, the co-development in the description of the item. CLOSED 2026-11-18 (#3567): the mass-weighted position Jacobian is the mass matrix times the rigid translations (the position shape functions sum to 1); the falling tapered plate -0.49291946550832466 -> -0.49296103517556966, the other plate tests unchanged; #3563 to #3568 by M. Pieber; the description says the load and the co-development. [log](exudynRevisionLog2026c.md#rg4-42-5)

#### **CLOSED_RG4.42.6** ObjectANCFThinPlate: no longer under construction, the benchmarks in its description

#3568. After RG4.42.1 to RG4.42.5.

CLOSED 2026-11-18 (#3568): no longer under construction; a section Verification names the benchmarks and their test models. [log](exudynRevisionLog2026c.md#rg4-42-4)

### **CLOSED_RG4.43** JointSliding2D: reaction forces from the multipliers only, the global Force of the new formulation

#3603 (maintainer 2026-11-19: add steps and issues for what was found while migrating the design notes, RG3.51, and do it right away). The algebraic coordinate 2 is the increment of the sliding coordinate, which the system projected as a multiplier: a force proportional to the step size. Force of useClassicalFormulation=False was the multiplier of the normal equation, not a global force.

CLOSED 2026-11-19 (#3603): the row of the equation of s in C_q is zero in both formulations, so that the projection of all algebraic coordinates has no term of s (a free point gained 0.5 percent of its velocity in 1 s at a step of 0.01, and the initial accelerations were wrong); an override of ComputeReactionForcesConnector alone left the transposed block in the Newton matrix and the initial accelerations wrong, and was not needed with the zero row. Force of the new formulation is lambda_1 n, global. slidingJoint2DReactionTest.py; SlidingJoint2DTest and ANCFslidingAndALEjointTest change in the 8th digit. [log](exudynRevisionLog2026c.md#rg4-43)

### **CLOSED_RG4.44** CTRL-C during a simulation: stop and return without an error, also in Python user functions and in Spyder

#3628. Maintainer 2026-11-21: with special.solver.throwErrorWithCtrlC False it still raises, because of Python user functions, and shows STATIC SOLVER FAILED at the end - misleading; if possible it says SOLVER STOPPED BY USER, for all cases, in a terminal and in Spyder; evaluate and propose.

Measured 2026-11-21 (a console break sent to the process in its own process group, mapped to the KeyboardInterrupt handler, as CTRL-C; static and dynamic, with and without a Python user function): False without a user function - the solver stops at the next step but returns with the KeyboardInterrupt still set, so Python raises SystemError (SolveSystem returned a result with an exception set) with the note STATIC/DYNAMIC SOLVER FAILED; True - a ModelError "Error in solver function CSolverBase::SolveSteps originating from Python code", also with the FAILED note; with a user function, for both values, the KeyboardInterrupt is raised inside the user function and arrives as a ModelError of the user function. A threading.Timer with _thread.interrupt_main() is no substitute for the test: the timer thread needs the GIL, which the solver holds, so it fires only in user functions or at the end.

Proposed:
- During a solve (main thread only) Exudyn installs its own SIGINT handler and restores the previous one afterwards. The first CTRL-C only sets a stop request, so a running Python user function completes; the solver checks the request where it checks the signals now (once per step, PyErr_CheckSignals runs the handler), stops, and reports "SIMULATION STOPPED BY USER (CTRL-C) at t = ...". Spyder interrupts its kernel through the same Python handler (interrupt_main on Windows, SIGINT elsewhere), so one mechanism covers both - to be checked by the maintainer in Spyder.
- throwErrorWithCtrlC False (default): the solve returns False, prints the stop line, raises nothing and prints no FAILED block; True: after the solver has finished cleanly (files closed, state consistent) a plain KeyboardInterrupt is raised, without the FAILED note.
- A second CTRL-C in the same solve raises KeyboardInterrupt at once (a user function that hangs, a long factorization); the solver wrappers pass a KeyboardInterrupt on unchanged (not wrapped into ModelError) and _SolverFailed adds no FAILED note to it.
- A test model without a console: a PreStepUserFunction calls _thread.interrupt_main() at a given time (in the main thread, so the handler runs at once); checked: the end time, the return value, no exception for False, KeyboardInterrupt for True, a user function not interrupted.
Waits for the maintainer.

CLOSED 2026-11-21 (#3628; maintainer 2026-11-21: do it, to be tested on Linux/macOS, fallback to the regular exception if needed): Exudyn's SIGINT handler during a solve, the stop after the current step, SIMULATION STOPPED BY USER (CTRL-C), False returns, True raises KeyboardInterrupt, a second press raises at once, KeyboardInterrupt unwrapped everywhere; ctrlCStopTest.py. [log](exudynRevisionLog2026c.md#rg4-44)

### **CLOSED_RG4.45** The explicit integrators and the items with a PostNewton step

Maintainer 2026-11-22: a general revision of the behaviour of the explicit integrators with items that have a PostNewton step. The explicit solvers set `doPostNewtonIteration = false` (`CSolverExplicit.cpp`), so the state of these items is never updated there: the contacts with data coordinates (ObjectContactCurveCircles, ContactCircleCable2D, FrictionCircleCable2D, ContactCoordinate, ...), the friction and the stick-slip states of the connectors and contacts, the sliding joints with their segment index, the plasticity of the solid elements, the markers with HasPostNewton. Which of them then give wrong results, which only stay in their initial state, and which do not need it, is not known; nothing warns.

Proposal (to be refined by RG4.45.1):
- after each accepted explicit step, call the PostNewton step of the items once (no iteration, the error not used for the step size), so that the state follows the motion with a delay of one step; the step size control of the explicit solvers may use the PostNewton error as an additional criterion;
- items for which this is not sufficient or not meaningful are listed and either refused with the explicit solvers in the pre-assemble check or documented;
- the same rule for the static and the implicit solvers with `discontinuous.maxIterations = 0`, if the evaluation shows the same gap there;
- a test model per kind of state (contact regions, friction stick-slip, the sliding joint, plasticity), explicit against implicit.

No issue and no further sub-steps yet.

Correction 2026-11-22 (RG4.45.1): the premise is wrong. The explicit solvers run the PostNewton step after every step through the discontinuous iteration that all solvers share (revision2026b step RG4.16, #2754), with the recommended step size (#2109); only GeneralContact uses doPostNewtonIteration = false and then decides contact from the positions in every stage. What remains are the failures and gaps of RG4.45.2 to RG4.45.7.

2026-11-25 (maintainer): closed, all sub-steps done.

[log](exudynRevisionLog2026c.md#rg4-45-done)

#### **CLOSED_RG4.45.1** Evaluate the items with a PostNewton step under the explicit solvers, and propose

For every item with a PostNewton step (objects, markers, PostNewtonStepBody, GeneralContact): what its state is, what happens with each explicit solver (ExplicitEuler, RK44, DOPRI5, VelocityVerlet, Lie group) today - measured on a small model each, explicit against the implicit solution -, whether a single call per step is enough, and what the step size control should do; then a proposal of the sub-steps, which waits for the maintainer.

CLOSED 2026-11-22: the explicit solvers call CSolverBase::DiscontinuousIteration, so after each explicit step PostNewton updates the states of the connectors, the bodies (plasticity, viscoelasticity), the markers and GeneralContact, repeats the step when the error is above discontinuous.iterationTolerance, and reduces the step to the recommended one with automatic step size; the sliding and ALE joints are constraints and refused (with eliminateConstraints = False ignored with a warning). Measured with test models switched to RK44 and DOPRI5, against the implicit solver with 1 and 10 times the steps: ContactCoordinate, SphereSphere, CurveCircles, ConvexConvex, ContactCircleCable2D, a user connector, GeneralContact with friction and the contact plasticity follow the implicit solution to the accuracy of the step size. Failures: ContactFrictionCircleCable2D (ANCFcontactFrictionTest.py) gives nan with every explicit solver, also with 100 times the steps; RollingDiscPenalty (rollingCoinPenaltyTest.py) nan with RK44 at the step of the model, 'mass matrix singular' with DOPRI5, and the implicit result changes by 6 % with 3 times the steps; contactSphereTorusRollingTest.py fails a check with DOPRI5 and its implicit run with 10 times the steps ends in a failed discontinuous iteration; ConvexRoll recommends the step from the gap divided by a rotational velocity (possibly zero) and prints at each switch. Covered so far by explicitSolversPostNewtonTest.py (ContactCoordinate, SphereSphere, TorsionalSpringDamper, SpringDamperExt stick-slip) and a few others. [log](exudynRevisionLog2026c.md#rg4-45-1)

#### **CLOSED_RG4.45.2** ObjectContactFrictionCircleCable2D gives nan with the explicit solvers

RG4.45.1: ANCFcontactFrictionTest.py with RK44 or DOPRI5 gives nan at any step size, while the implicit solver converges. Find the cause (the stick-slip state, the friction force at the first step, the cable's stiffness), fix it. Test: the model of ANCFcontactFrictionTest.py with RK44 against the implicit solution, in the explicit test model of RG4.45.6.

CLOSED 2026-11-22: the nan is the stability limit of the axial damping of the model; behind it two solver bugs: the explicit solvers did not take the eliminated coordinates out of the mass matrix (#3639, wrong accelerations with consistent mass matrices, 3 to 13 %), and the automatic step size accepted a step of error nan (#3640). Test model explicitEliminatedCoordinatesTest.py, pytest test_stepSizeController.py. [log](exudynRevisionLog2026c.md#rg4-45-2)

#### **CLOSED_RG4.45.3** ObjectConnectorRollingDiscPenalty with the explicit solvers and its step size dependence

RG4.45.1: rollingCoinPenaltyTest.py gives nan with RK44 at the step of the model (correct with 100 times the steps), 'System mass matrix seems to be singular' with DOPRI5, and its implicit result changes from 0.03469 to 0.03256 with 3 times the steps (1 and 10 times agree). Find the causes: the stability limit of the penalty, the mass matrix in DOPRI5 (a node without mass?), the lag of the slip state of one step. Tests: the rolling coin with RK44 and DOPRI5 against the implicit solution at converged step size.

CLOSED 2026-11-22: the item is right (on the ground all solvers agree to 7 digits); the drop of the model gives at the impact a friction far beyond the stability limit; DOPRI5 stopped at the nan of a stage with a singular mass matrix, now the step is rejected (#3641); the implicit result after the impact depends on the resolution of the impact (0.0326 to 0.0379 at 2 to 7 times the steps). Test model explicitRollingDiscTest.py. [log](exudynRevisionLog2026c.md#rg4-45-3)

#### **CLOSED_RG4.45.4** ObjectContactConvexRoll: the recommended step size and the output at each switch

RG4.45.1: the recommended step size is the gap divided by a rotational velocity of the contact point (zero at rest, then infinite or undefined) instead of the gap rate; a line is printed at every switch of the contact; the initialization in a comment writes another data coordinate than the one used. Fix the recommendation (gap over gap rate, as the sphere contacts), remove the output (count it through exu.diagnostics when RG9.17 exists), clean the initialization. Test: ConvexContactTest.py with DOPRI5 and the recommended step against the implicit solution.

CLOSED 2026-11-22 (#3642): the recommended step by the gap rate, no output at a switch (a switch is no diagnostics event), the lower end of a horizontal roll in the pre-check, the commented initialization removed. [log](exudynRevisionLog2026c.md#rg4-45-4)

#### **CLOSED_RG4.45.5** contactSphereTorusRollingTest.py: the discontinuous iteration at small steps, DOPRI5

RG4.45.1: the implicit run with 10 times the steps ends with 'reduction of step size reached minimum step size; discontinuous iteration was not successful', and DOPRI5 fails one of its checks (8.5 instead of 7.5). Find whether the contact state of ObjectContactSphereTorus oscillates between two steps (a missing hysteresis) and fix it; the test model then passes with 1 and 10 times the steps and with DOPRI5.

CLOSED 2026-11-22: no oscillating contact state; the Newton iteration at rest stalls at the round-off floor above absoluteTolerance (#3643, RG4.45.8); DOPRI5 is 1.4 % off by the first-order update of the bristle per step and converges with smaller steps. [log](exudynRevisionLog2026c.md#rg4-45-5)

#### **CLOSED_RG4.45.6** A test model of the PostNewton items under the explicit solvers

Extends the coverage of explicitSolversPostNewtonTest.py (ContactCoordinate, SphereSphere, TorsionalSpringDamper, SpringDamperExt) to the other kinds of state, reusing the models of the implicit test models: the contact regions (ContactCurveCircles, from contactCurveCirclesModelsTest.py), the primitive contacts with bristle friction (ConvexConvex, CylinderCylinder, from convexConvexContactTest.py and contactCylinderCylinderRollingTest.py), the cable contacts (ContactCircleCable2D, ContactFrictionCircleCable2D after RG4.45.2), RollingDiscPenalty (after RG4.45.3), the plasticity and viscoelasticity of the solids (PostNewtonStepBody, from solidFEMPlasticityTest.py and solidViscoelasticMaxwellTest.py, dynamic), the rotation counter of MarkerBodiesRelativeRotationCoordinate with a spring instead of a constraint; each with RK44 and DOPRI5 against the implicit solution with the tolerance of the step size, and the refusal of a sliding joint. A second file, explicitSolversPostNewton2Test.py, if the first gets too long.

2026-11-22, first part: explicitSolversPostNewton2Test.py (ConvexRoll, FrictionCircleCable2D, the refusal of a sliding joint); with explicitEliminatedCoordinatesTest.py and explicitRollingDiscTest.py. Open: the solids with plasticity and viscoelasticity, the rotation counter with a spring; CurveCircles and ConvexConvex measured equal, not yet in the test. [log](exudynRevisionLog2026c.md#rg4-45-6)

CLOSED 2026-11-22, second part: the solids with plasticity and viscoelasticity (which found #3644, #3645, RG4.45.9) and the rotation counter in explicitSolversPostNewton2Test.py. [log](exudynRevisionLog2026c.md#rg4-45-6-2)

#### **CLOSED_RG4.45.7** The manual: the explicit solvers and the items with a state

solver.md: that every solver runs the discontinuous iteration after a step - for the explicit solvers one PostNewton update per step, the step repeated when the error is above discontinuous.iterationTolerance, the recommended step size with automatic step size; GeneralContact deciding from the positions in every stage; the constraints that the explicit solvers refuse or ignore (eliminateConstraints). The item descriptions with a state get one sentence where the explicit behaviour differs.

CLOSED 2026-11-22: solver.md, Items with a state with explicit solvers. [log](exudynRevisionLog2026c.md#rg4-45-7)

#### **CLOSED_RG4.45.8** Newton: the stagnation at the round-off level of the residual

#3643, from RG4.45.5: a stiff model at rest stalls in Newton at the round-off level of its residual, above newton.absoluteTolerance, and its steps are reduced to the minimum. Maintainer 2026-11-22: proposal A accepted (an iteration with its own Jacobian, stagnating in two iterations, with an increment below the resolution of the coordinates), with parameters for both constants; 0 switches it off.

CLOSED 2026-11-22 (#3643): newton.roundOffFactor (10) and newton.stagnationContraction (0.5), the event newtonRoundOff of exu.diagnostics.solver; of the 405 test models two accept steps so: contactSphereTorusRollingTest.py, its result unchanged, and journalBearingTest.py, its results closer to the closed form; test model newtonRoundOffTest.py; solver.md, Convergence of the Newton iteration; the rest of the Newton iteration in the manual: RG4.45.10. [log](exudynRevisionLog2026c.md#rg4-45-8)

#### **CLOSED_RG4.45.9** Explicit solvers: the prescribed acceleration and the reaction force of an eliminated CoordinateConstraint

#3644, from RG4.45.6: the output `Force` of a `CoordinateConstraint` eliminated by the explicit solvers is 0 (the relaxation of solidViscoelasticMaxwellTest.py: 14.30 implicit, 0 with RK44). The multiplier from the row of the eliminated coordinate, $\lambda = (f_j - \sum_k M_{jk} \ddot q_k) / (\partial g / \partial q_j)$, the coupling of the row kept when it is taken out of the mass matrix, in each evaluation of the accelerations (the end of the step with `computeEndOfStepAccelerations`); with `computeMassMatrixInversePerBody` not available (documented). Test: the reaction forces in explicitSolversPostNewton2Test.py (the solids) against the implicit solver; solver.md.

CLOSED 2026-11-22 (#3644, #3645): the prescribed acceleration from a difference of offsetUserFunction_t in the free equations through the coupling of the mass matrix, the reaction force from the row of the eliminated coordinate; the implicit reference needs spectralRadius < 1 for its multipliers. [log](exudynRevisionLog2026c.md#rg4-45-9)

#### **CLOSED_RG4.45.10** The Newton iteration in the manual: modified Newton, restarts, the flow chart

#3648: the steps of the Newton iteration as text in solver.md (section The Newton iteration of a step), the chart solverNewton corrected; see the log.

### **CLOSED_RG4.46** Mass points, rigid bodies and beams on nodes with more coordinates than they use

#3649 (maintainer 2026-11-22): the mass points are correct on every node they accept; ObjectRigidBody2D and the geometrically exact beams now request rigid-body nodes. Test model massPointNodesTest.py; see the log.

### **CLOSED_RG4.47** ObjectJointSliding: the change of the sliding coordinate no multiplier in the reaction forces; the sliding coordinate from the start of the step

#3652 (maintainer 2026-11-23, after RG23.4.1). CLOSED 2026-11-23: ObjectJointSliding takes the reaction forces of its constraints only (as ObjectJointCurve, exact Jacobian kept); both sliding joints take the sliding coordinate as the start-of-step value plus the algebraic coordinate. Test model slidingJointReactionTest.py (angular momentum on a free bent cable). [log](exudynRevisionLog2026c.md#rg4-47)

### **CLOSED_RG4.48** The graphics of a state set into the Visualization configuration: RedrawAndGetImage, GetGraphicsData and the zoom functions draw it, not the current state

#3661. Found in RG23.8 with the raytraced images of curveMarkersDemo.py: the functions that build the graphics without a running renderer copy the current state into the visualization state first (#3584), so SetSolutionState(..., Visualization) had no effect on them. Maintainer 2026-11-23: a step and the fix.

CLOSED 2026-11-23: a flag of the state written from Python, the graphics functions without a renderer keep it; visualizationStateGraphicsTest.py. [log](exudynRevisionLog2026c.md#rg4-48)

### **CLOSED_RG4.49** A symbolic user function shared by two living systems and solved in threads corrupts the heap

Found in RG22.1.7.3 (2026-11-24): one recording assigned to items of a SystemContainer and, while it is alive, of a second one, solved with numberOfThreads = 2, ends with heap corruption (0xc0000374) or an access violation; the same recording solved repeatedly in one system, or a recording per system, is fine. Present at 1.13.875 (#3688) already, reproduced with LoadForceVector (local script tmp/issue/symbolicThreadsTwoSystems.py, mode keep). Suspected: the thread copies of the recording (PrepareThreads, CurrentThreadCopy) and the thread pool of the second system. materialSolidUserTest.py has the pattern (its SolutionViewer system kept, then a run in two threads) and passed by chance. #3705.

CLOSED 2026-11-24 (#3705 resolved): the assignment of a recording to an item took a temporary copy of it, whose destructor deleted the copies of the threads of the original; the function is taken as pointer, SymbolicFunction cannot be copied. symbolicUserFunctionThreadsTest.py: a second system takes the recordings of the first after a threaded solve (crashed before the fix). [log](exudynRevisionLog2026c.md#rg4-49)

### **CLOSED_RG4.50** CoordinateConstraint: no circle at a ground coordinate, a smaller default size

#3707 (maintainer 2026-11-24: draw it in an appropriate way, the default size possibly too large). The circles have a twentieth of connectors.defaultSize as diameter, none at a marker on a ground node; the piezo patch raytraced with the constraints shown. [log](exudynRevisionLog2026c.md#rg4-50)

## **OPEN_RG5** Performance

Measurement first, then the code that is actually hot.

Remark (maintainer 2026-11-09, from RG11.7, #2746): objects that compute from the coordinates passed in instead of reading them from their nodes would simplify automatic differentiation and could speed up the finite elements; done only as a measured performance step of this group, together with the numerical differentiation of the Jacobians (evaluation in the log of revision2026b step RG15.1).

Remark (2026-11-10, #2884): the 3D joints have analytic derivatives since revision2026c step RG11.6.3; what remains of their Jacobian and reaction forces is the kinematics and Jacobians of the markers and their projection.

### **CLOSED_RG5.1** Write a linear algebra micro-benchmark that every build carries

`exudyn.special.RunLinalgBenchmark()`: the real operations - `Vector` add, scale and `MultAdd`, `SlimVector` and
`Matrix3D` products, `ConstSizeMatrix` and matrix-vector products - over a size sweep across
`ResizableVectorParallelThreadingLimit`, single- and multithreaded, compiled into every build (pattern:
`src/Linalg/symbolicCppDemo.h`). `tools/benchmarks/avx2Benchmark.py` stays the solver-level counterpart. From #2397.

The results of the benchmark, and a run before and after each step that changes src/Linalg: docs/dev/design/linalgBenchmark.md.

Every run of the benchmark covers the regular and the fast module (maintainer 2026-11-11: both cases must be known); the linear algebra that matters is that of small systems - the local residuals and Jacobians of objects, markers and connectors, below 500 - and the hand-over of the local Jacobians to Eigen's sparse solvers; Eigen is the reference; local optimizations inside the linalg classes first, global changes second.

CLOSED 2026-11-12 with RG5.1.2 and RG5.1.4: the benchmark stays in every build; the evidence for the fixed-size matrices goes on in RG5.2.

#### **CLOSED_RG5.1.1** Measure the products of HomogeneousTransformation with and without the no-rotation flag

$\Hm\vv$, $\Hm_1\Hm_2$, $\Hm^{-1}$, `HasNoRotation` (since #2810): is skipping the rotation a gain or does the branch cost more.

CLOSED 2026-11-11 (#3405): a standalone benchmark with the options of setup.py, the flag on and off: the flag saves 44 % of H*v and 36 % of H1*H2 for a translation, costs 4 % for H1*H2 with rotation (41 % when the two alternate at random) - kept. Invert read the translation through a reference while writing it; written with locals, GetInverse takes 1.0 ns instead of 2.5 to 7.7 ns, the arithmetic the same. [log](exudynRevisionLog2026c.md#rg2-9-4)

#### **CLOSED_RG5.1.2** Merge ResizableVector into Vector and make LinkedDataVector free of virtual calls, if the benchmark shows a gain

From #707.

CLOSED 2026-11-12, not done: the allocations per step of the ten performance models are 0.00-0.48 vectors per step, all in the initialization of a solve (exudyn.special.InfoStat, linalgBenchmark.md section 3.10); the merge has nothing to save, so no switch back was built. [log](exudynRevisionLog2026c.md#rg5-8-1)

#### **CLOSED_RG5.1.3** Time CollectCurrentNodeMarkerData of NodeRigidBodyRotVecLG and optimize it

From #728.

CLOSED 2026-11-11 (#3409): the rotation matrix computed once (G = A, Glocal = I), the coordinates read by pointer; a chain of 1000 bodies with RK44 and Lie group integration 0.725 s -> 0.571 s (-21 %), the results bitwise the same. [log](exudynRevisionLog2026c.md#rg5-1-3)

#### **CLOSED_RG5.1.4** Inline Vector::operator[] and ConstVector where the benchmark shows a gain

#142, #161, #710.

CLOSED 2026-11-12 (#142), no change: operator[] of VectorBase and ConstSizeVectorBase is defined in the class and inline; its cost is the range check of the regular module, which the pointer loops of L1-L3 keep out of the kernels (linalgBenchmark.md section 3.10). #161 (SlimArray specializations) and #710 (CollectCurrentNodeData of the rigid-body nodes) go to RG5.2. [log](exudynRevisionLog2026c.md#rg5-8-1)

#### **CLOSED_RG5.1.5** Forbid the copy of LinkedDataVector

CLOSED 2026-11-06 (#3302): the implicit copy constructor allocated through VectorBase and leaked, as the destructor never frees; deleted - the regular and the fast module compile without a single copy, so none was left after #3291. [log](exudynRevisionLog2026c.md#rg5-1-5)

#### **CLOSED_RG5.1.6** Write exudyn.special.RunLinalgBenchmark

The benchmark itself, src/Linalg/linalgBenchmark.h, from #3410.

CLOSED 2026-11-11 (#3410): header-only, bound as exudyn.special.RunLinalgBenchmark(minimumTime, numberOfThreads); first results: Vector 1.4 to 2 times slower than ResizableVectorParallel single-threaded from 100 elements on (RG5.1.2, RG5.1.4), 4 threads 2.8 times faster at 10^6, Matrix*Vector 1.4 to 2 ns per multiply-add (RG5.2). [log](exudynRevisionLog2026c.md#rg5-1-6)

#### **CLOSED_RG5.1.7** Repeat the benchmark for small systems in the regular and the fast module, with Eigen as reference, and evaluate it

From #3414.

CLOSED 2026-11-11 (#3414): RunLinalgBenchmark with sizes 3 to 500, Eigen (dynamic and fixed), a prototype of compile-time size, J^T f and J^T K J, AutoDiff<12>, the dense solver and the assembly into triplets against a known pattern; both modules; docs/dev/design/linalgBenchmark.md with the causes in the code and the recommendations L1-L6 (local) and G1-G6 (global). [log](exudynRevisionLog2026c.md#rg5-1-7)

#### **CLOSED_RG5.1.8** Write the loops of MultMatrixVectorTemplate, VectorBase MultAdd and +=, and MultMatrixTransposedMatrixTemplate as local sums over pointers

Recommendations L1-L3 of docs/dev/design/linalgBenchmark.md: matrix times vector 5-20 times from n = 12 (the solve of the dense solver), Vector MultAdd 2-4 times, J^T K J 2.5 times; measured by the benchmark in both modules and by exudev perf; the test suite references kept.

CLOSED 2026-11-11 (#3417): local sums and sizes over data pointers, the order of every sum unchanged (the test suite the same bits); Vector MultAdd 3-7 times, += 2-4 times, matrix times vector and the dense solve 2-7.5 times, J^T K J 1.5-3.5 times. [log](exudynRevisionLog2026c.md#rg5-1-8)

#### **CLOSED_RG5.1.9** Unroll the operators of SlimVector and the products of Matrix3D

Recommendations L4, L5 of docs/dev/design/linalgBenchmark.md: SlimVector<3> + 7 times, cross product 2.4 times, Matrix3D * Matrix3D 2.2 times slower than the reference; the order of the sums checked against the bitwise references of the test suite.

CLOSED 2026-11-11 (#3418): SlimVector operators as index loops, the cross product into the data, Matrix3D * Matrix3D and Matrix3D * Vector3D unrolled; SlimVector + and the cross product 2.3 times, Matrix3D * Matrix3D 2.2-2.8 times (as the prototype); A.GetTransposed()*v in the item code not replaced. [log](exudynRevisionLog2026c.md#rg5-1-9)

#### **CLOSED_RG5.1.10** Append the triplets of AddSubmatrix from the data pointer of the local matrix

Recommendation L6 of docs/dev/design/linalgBenchmark.md: 2.8 times in the regular module.

CLOSED 2026-11-11 (#3419): one template for the four AddSubmatrix variants, sizes checked once, the triplets from the data pointers; 2.5 times in the regular module, now as fast as the fast one; performance tests after RG5.1.8-RG5.1.10: regular -11 %, fast -13 %. [log](exudynRevisionLog2026c.md#rg5-1-10)

#### **CLOSED_RG5.1.11** Measure the share of FinalizeMatrix in the Newton step and decide on keeping the pattern of the sparse Jacobian

Recommendation G1 of docs/dev/design/linalgBenchmark.md: adding into a known pattern is 12 times faster than triplets and setFromTriplets; first the share in the solver timers of a sparse model of many small objects, then the decision on a pattern mode of GeneralMatrix.

CLOSED 2026-11-11 (#3420): the global timers finalize matrix and factorize; FinalizeMatrix is 2-7 % of the solver time of sparse models of many small objects with full Newton, below 2 % with modified Newton - a pattern mode of GeneralMatrix (G1) not now; the factorization (SparseLU, up to 58 %) and the Jacobian of RigidBodySpringDamper (up to 66 % of its chain) are the levers. [log](exudynRevisionLog2026c.md#rg5-1-11)

#### **CLOSED_RG5.1.12** Evaluate Eigen 5.0.1 and MKL PARDISO from Python for the factorization

#3426 (maintainer 2026-11-11: Eigen 5.0.1 tried in place of 3.3.7, its known bugs checked as far as they concern Exudyn; MKL for the factorization directly from Python, not through the C++ - does it work; the evaluation into linalgBenchmark.md before Exudyn is changed).

CLOSED 2026-11-11 (#3426): Eigen 5.0.1 builds unchanged; SparseLU and setFromTriplets the same speed, dense LU faster in the fast module, small fixed-size products slower; 323 of 333 test results the same, 10 by round-off (up to 3e-8 for contact); no open Eigen bug concerns Exudyn - not now. MKL PARDISO 2.5-24 times faster when its analysis is kept, but wrong or failing on index-3 Jacobians, and no way from Python to hand the increment back to the Newton loop - not now; linearSolver.reuseAnalyzedPattern shortens the factorization by 20-31 % where the pattern stays. [log](exudynRevisionLog2026c.md#rg5-1-12)

### **CLOSED_RG5.2** Make the hot linear algebra vectorizable with compile-time sizes

The solver time of long-vector models sits in `ODE2RHS` - per-object 3x3 and short-vector work - and
`ConstSizeMatrix` carries its size at run time, so it cannot be unrolled. Candidates: compile-time sizes, homogeneous
transformations in the rigid-body kinematics, the object loop of `ODE2RHS`; steered by RG5.1.

Maintainer 2026-11-12: an evaluation and a recommendation first; one point is certainly matrices of fixed rows and columns instead of ConstSizeMatrix, which reserves a size but can take any size during the computation (handy, but slow). Evaluation 2026-11-12: docs/dev/design/linalgFixedSize.md - after the local recommendations L1-L6 of RG5.1 the 3x3 products are as fast as a fixed-size prototype; remaining gaps of compile-time sizes: 6x6 products 2.2 times, 6x6 times vector 1.7, J^T K J at 3 x 6 1.7, short ConstSizeVector operations 3-4 times; Eigen fixed sizes rejected (3.3.7/5.0.1 with MSVC slower than the prototype). Recommended: first a profile of ODE2RHS in the rigid-body chains (bodies, markers, connectors), then SlimMatrix<T, rows, columns> with conversions to ConstSizeMatrix, Matrix6D first, Matrix3D behind a compile switch, the rigid body templated on its rotation coordinates only if the profile shows its share; proposed sub-steps in the note, waiting for the maintainer.

#161, #710 from RG5.1.4.

CLOSED 2026-11-13: all sub-steps done (RG5.2.1-RG5.2.9): SlimMatrix with Matrix3D and Matrix6D, the rigid body templated on its rotation coordinates, the transposed view and MultAdd, the linear algebra templates consolidated; fused expressions not done (RG5.2.7.5).

#### **CLOSED_RG5.2.1** Profile ODE2RHS of the rigid-body models: bodies, marker data, connectors, assembly

#3455. Maintainer 2026-11-12: RG5.2 checked, start right away; the sub-steps of docs/dev/design/linalgFixedSize.md section 6.

CLOSED 2026-11-12 (#3455): connector force 41 %, marker kinematics 26 %, bodies 19 %, projection 9 %, assembly 5 % of ODE2RHS in the rigid chain (80-85 % of the solver time); all connectors go through the connector interface, the MarkerData path is not taken; linalgFixedSize.md section 8. [log](exudynRevisionLog2026c.md#rg5-2-1)

#### **CLOSED_RG5.2.2** SlimMatrix: a matrix of fixed rows and columns, with tests and in the benchmark

#3456. linalgFixedSize.md section 5, point 2.

CLOSED 2026-11-12 (#3456): src/Linalg/SlimMatrix.h, unit tests bitwise against ConstSizeMatrix (src/Tests/SlimMatrixUnitTests.h), in RunLinalgBenchmark; 6x6 product 98 -> 48 ns, J^T K J at n = 6 60 -> 25 ns, 3x3 as #3418; linalgFixedSize.md section 9. [log](exudynRevisionLog2026c.md#rg5-2-2)

#### **CLOSED_RG5.2.3** ConstSizeMatrix operator+ and operator-: the shape of a non-square result

#3457, found in #3456 (RG5.2.2): the result is created with rows and columns exchanged.

CLOSED 2026-11-12 (#3457): the result has the shape of m1; a unit test with 3x4 matrices; no test result moved. [log](exudynRevisionLog2026c.md#rg5-2-3)

#### **CLOSED_RG5.2.4** Matrix6D as SlimMatrix<6,6>

linalgFixedSize.md section 5, point 3: the stiffness and damping of RigidBodySpringDamper, the 6x6 products of the joints; the test suite bitwise in the regular module.

#3458. Maintainer 2026-11-12: yes, do that.

CLOSED 2026-11-12 (#3458): typedef SlimMatrix<6,6> Matrix6D; the std::array conversions, ToPython and FromPython for SlimMatrix; the test suite bitwise. [log](exudynRevisionLog2026c.md#rg5-2-3)

#### **CLOSED_RG5.2.5** Matrix3D as SlimMatrix<3,3>, with a compile switch back to ConstSizeMatrix<9>

linalgFixedSize.md section 5, point 3: 652 uses; the default-constructed Matrix3D sized later and the tests of NumberOfRows() == 0 checked; the test suite bitwise in the regular module, the references of the fast module.

#3459. Maintainer 2026-11-12: yes; report whether the switch can be made for good after the evaluation (the decision as a further step).

CLOSED 2026-11-12 (#3459): Matrix3D = SlimMatrix<3,3>, Matrix3DBase<T> for templated code, EXUDYN_MATRIX3D_CONSTSIZE back to ConstSizeMatrix<9>; the test suite bitwise; fast total -3.1 %, regular -1.4 %, rigid models -8 to -17 %, nothing slower beyond the noise (linalgFixedSize.md section 10). Recommended final; the decision is RG5.2.9. [log](exudynRevisionLog2026c.md#rg5-2-5)

#### **CLOSED_RG5.2.6** The rigid body and its marker kinematics templated on the number of rotation coordinates

linalgFixedSize.md section 5, point 4: bodies and marker kinematics are about 45 % of ODE2RHS in the rigid chains (section 8); after RG5.2.5.

#3463. Maintainer 2026-11-12: yes, do that.

CLOSED 2026-11-12 (#3463), not done: the templated G products are bitwise equal but change the rigid models by -6 to +2 % (noise); not kept. [log](exudynRevisionLog2026c.md#rg5-2-5)

#### **CLOSED_RG5.2.7** Expression templates: the transposed view, SlimVector MultAdd, fused elementwise expressions after measurement

#3461. Maintainer 2026-11-12: no expression templates were used in Exudyn so far; where they simplify code at the same performance, the most important ones shall be enabled; a design file. Design: docs/dev/design/expressionTemplates.md - full expression templates not recommended; E1 Transposed(A) * x, E2 SlimVectorBase::MultAdd, E3 after the measurements M1; sub-steps ET.1-ET.5 in its section 7, for the maintainer to choose.

Maintainer 2026-11-12: the recommended expression templates into the plan (RG5.2.7.1-RG5.2.7.5).

CLOSED 2026-11-13 (#3461): E1 (Transposed) and E2 (MultAdd) done; E3 (fused expressions) not done, neither for Real (no gain) nor for AutoDiff (at most about 1 % of a run). [log](exudynRevisionLog2026c.md#rg5-2-7-5)

##### **CLOSED_RG5.2.7.1** Measure the temporaries: the cases M1a-M1e in RunLinalgBenchmark

#3461. expressionTemplates.md ET.1: both modules, the results into linalgBenchmark.md; they decide RG5.2.7.5 and confirm RG5.2.7.3.

CLOSED 2026-11-13 (#3487): the group temporaries in RunLinalgBenchmark, both modules; for Real the operators cost the same as one loop (0.77 ns, fast), for AutoDiff<12> 3.6-4.4 times; Transposed(A) * B -18 %; linalgBenchmark.md section 3.11, expressionTemplates.md section 9. [log](exudynRevisionLog2026c.md#rg5-2-7-1)

##### **CLOSED_RG5.2.7.2** TransposedView: Transposed(A) * x without a copy

#3461. ET.2: Transposed() (a reference for lvalues, owning for rvalues) with operator* for ConstSizeMatrix and SlimMatrix; unit tests bitwise against GetTransposed().

CLOSED 2026-11-12 (#3479): SlimMatrix.h, unit tests bitwise; expressionTemplates.md section 8. [log](exudynRevisionLog2026c.md#rg5-2-8-1)

##### **CLOSED_RG5.2.7.3** Transposed(A) * x in the hot item code

#3461. ET.3: about 30 places in joints, connectors, the loads of CObjectRigidBody and CObjectConnector.cpp; the test suite bitwise; exudev perf.

CLOSED 2026-11-13 (#3483): 63 places, bitwise; exudev perf within noise. [log](exudynRevisionLog2026c.md#rg5-2-7-3)

##### **CLOSED_RG5.2.7.4** SlimVectorBase::MultAdd

#3461. ET.4: v.MultAdd(factor, w) without a temporary; bitwise.

CLOSED 2026-11-13 (#3484): unit test bitwise. [log](exudynRevisionLog2026c.md#rg5-2-7-3)

##### **CLOSED_RG5.2.7.5** AutoDiff expressions of the analytic connector Jacobians: measure their share, then write the costly ones as loops or with MultAdd

#3461. ET.5: SlimVectorBase(T) explicit, then the restricted expressions of expressionTemplates.md 5.3, with a rule on auto in CODING_STYLE.md.

Measured (RG5.2.7.1, expressionTemplates.md section 9): no gain for Real, so E3 as planned (on SlimVectorBase<Real>) does not pay; for AutoDiff<12> the operators take 3.6-4.4 times one loop. Open: whether to close this step, or to narrow it to the AutoDiff expressions of the analytic connector Jacobians (#2884) after measuring their share.

Maintainer 2026-11-13: narrow it. The step is now: measure the share of the AutoDiff<n> vector expressions in the time of the analytic connector Jacobians (#2884, exudev perf models with such connectors, a profile in the fast module); if it is noticeable, rewrite those expressions as one loop or with MultAdd, bitwise or within rounding; no expression templates on SlimVector. If the share is small, close the step with the measurement.

#3489.

CLOSED 2026-11-13 (#3489): the force by AutoDiff is at most 1.4 % of a run (full Newton, 50 rigid bodies with RigidBodySpringDamper), about 0.1 % with modified Newton; a rewrite would save at most about 1 %: not done. expressionTemplates.md section 10. [log](exudynRevisionLog2026c.md#rg5-2-7-5)

#### **CLOSED_RG5.2.8** Consolidate the linear algebra function templates

#3462. Maintainer 2026-11-12: check the many linalg templates (MultAdd..., Transposed...) - which can be combined or removed, possibly also for performance. Inventory: docs/dev/design/linalgTemplatesInventory.md - dead functions, duplicates, slow kernels in hot code; one kernel per product with a result mode; sub-steps LT.1-LT.5 in its section 7, for the maintainer to choose.

Maintainer 2026-11-12: the proposed steps are good to go (RG5.2.8.1-RG5.2.8.5; the benchmark RG5.2.8.3 before the kernels RG5.2.8.4).

CLOSED 2026-11-13 (#3462): LT.1-LT.5 done (RG5.2.8.1-RG5.2.8.5). [log](exudynRevisionLog2026c.md#rg5-2-8-5)

##### **CLOSED_RG5.2.8.1** Remove the dead linear algebra functions

#3462. linalgTemplatesInventory.md LT.1 (section 5.1): MultMatrixMatrixTemplate2, MultMatrixMatrixAddTemplate, the AddSubmatrixTransposedWithFactor chain, ...; build.

CLOSED 2026-11-12 (#3478): the test suite bitwise, unit tests passed; linalgTemplatesInventory.md section 8. [log](exudynRevisionLog2026c.md#rg5-2-8-1)

##### **CLOSED_RG5.2.8.2** The kernels under their plain names, the wrappers and explicit template arguments removed

#3462. LT.2: MultMatrixVector, ... without Template; the 33 wrappers and 75 explicit argument lists gone; MultMatrixVectorSquaredAdd checks instead of resizing; the test suite bitwise.

CLOSED 2026-11-12 (#3478): the test suite bitwise, unit tests passed; linalgTemplatesInventory.md section 8. [log](exudynRevisionLog2026c.md#rg5-2-8-1)

##### **CLOSED_RG5.2.8.3** Benchmark cases for J^T K J as the connectors compute it, and 3x3 times 3 x n

#3462. LT.5, measured before and after RG5.2.8.4: MultMatrixTransposedMatrix + MultMatrixMatrixToSubmatrix for n = 6, 7, 12 (CObjectConnector.cpp), the contact case; both modules.

CLOSED 2026-11-12 (#3480): group 'connector'; the baseline in the log. [log](exudynRevisionLog2026c.md#rg5-2-8-1)

##### **CLOSED_RG5.2.8.4** One kernel per product with a result mode (set, add, subtract)

#3462. LT.3 (section 6.1): generic element type for the transposed kernels, results through pointers, MultMatrixMatrix rows outer, MultMatrixMatrixToSubmatrix with pointers (the slow kernel in hot code); unit tests of every mode bitwise against the kernels of today; RunLinalgBenchmark before and after.

CLOSED 2026-11-12 (#3481): bitwise; the block product 2.3-3.7x faster, exudev perf regular -4.8 %; linalgTemplatesInventory.md section 9. [log](exudynRevisionLog2026c.md#rg5-2-8-4)

##### **CLOSED_RG5.2.8.5** The MatrixBase members AddSubmatrix, AddSubmatrixTransposed and MultAdd with a factor, the duplicates removed

#3462. LT.4; the test suite bitwise.

CLOSED 2026-11-13 (#3485): bitwise; linalgTemplatesInventory.md section 10. [log](exudynRevisionLog2026c.md#rg5-2-8-5)

#### **CLOSED_RG5.2.9** Decide: Matrix3D as SlimMatrix<3,3> for good, and remove EXUDYN_MATRIX3D_CONSTSIZE

Maintainer 2026-11-12: the decision on the switch as a further step, after the evaluation of RG5.2.5. Recommended (linalgFixedSize.md section 10): final; the compile switch and the ConstSizeMatrixBase<T, 9> special cases of ConstSizeMatrix.h removed after the next release has run on Linux and macOS.

Linux (gcc 13.3, WSL, 2026-11-12, RG4.28): Matrix3D as SlimMatrix and as ConstSizeMatrix<9> give the same 448 result lines of the test suite bit for bit; macOS (clang) not yet checked.

CLOSED 2026-11-12 (#3467; maintainer 2026-11-12: switch fully to the new Matrix3D, by the measured gains): the switch removed, Matrix3D = SlimMatrix<3,3>, Matrix3DBase<T> kept; the 3x3 cases of ConstSizeMatrix stay for Matrix3DF. [log](exudynRevisionLog2026c.md#rg4-30)

#### **CLOSED_RG5.2.10** A number does not construct a SlimMatrix or a ConstSizeMatrix

Found in RG23.7.11 (maintainer 2026-11-24: fix it the proposed way): Matrix3D K(0.) compiled through explicit SlimMatrixBase(bool) and left the matrix uninitialized; ConstSizeMatrix(0.) gave the empty matrix. #3702.

CLOSED 2026-11-24: the constructors from a number other than bool deleted in both classes; static_asserts in SlimMatrixUnitTests.h. [log](exudynRevisionLog2026c.md#rg5-2-10)

### **CLOSED_RG5.3** Assemble the analytic Jacobians in parallel with ParallelFor and a cost per item

CLOSED 2026-11-01 (maintainer 2026-11-01: the Jacobians revised as a whole): moved to RG9.11.5.

### **CLOSED_RG5.4** Store the superelement matrices as sparse triplets for larger meshes

#2182 (the mass matrix of `ObjectFFRFreducedOrder`), #2183 (adding dense and transposed submatrices to
`SparseTripletMatrix`), #2184 (`MarkerSuperElementRigid` with precomputed transformations).

Maintainer 2026-11-12: try, with a fallback option; check whether sparse triplets in the interface need a change of the initialization of the Python objects. Analysis: docs/dev/design/superElementSparse.md - no change of the Python side needed (FEM.py transports triplets already); #2182 gains nothing (proposed to close); the cost is in the mass matrix and the numerical Jacobian of ObjectFFRF and in the markers on reduced-order bodies (#2184).

#2182 CLOSED 2026-11-12, won't fix (maintainer 2026-11-12).

CLOSED 2026-11-12: all sub-steps done or moved; #3451 continues in RG22.2.

#### **CLOSED_RG5.4.1** The mass matrix of ObjectFFRF as sparse triplets, with a fallback

#2183. CLOSED 2026-11-12 (#2183): MatrixContainer::AppendSubmatrixAsTriplets and AppendTripletsWithOffset; CObjectFFRF::ComputeMassMatrix appends its blocks and the triplets of massMatrixFF in global indices if exu.special.solver.superElementSparseMassMatrix (default True, experimental); ComputeItem(..., MassMatrix) for sparse mass matrices; mass matrix 8-20 times faster (1525 nodes: 1.571 -> 0.080 s for 20 steps), total 6-13 %; test model objectFFRFsparseMassMatrixTest.py. [log](exudynRevisionLog2026c.md#rg5-8-1)

#### **CLOSED_RG5.4.2** Precompute the interface sums of MarkerSuperElementRigid and MarkerSuperElementPosition on ObjectFFRFreducedOrder

#2184. The sums over the interface nodes are linear in the modal coordinates with constant weights; computed once at Assemble (a new CMarker::InitializeMarker), a marker costs O(nModes) instead of O(nodes x nModes); both rotation variants; a fallback flag; a performance case with interfaces of 500-2000 nodes (docs/dev/design/superElementSparse.md section 5.1).

CLOSED 2026-11-12 (#2184): ObjectFFRFreducedOrder.precomputeMarkerModes (default True): Pm and Rm computed at Assemble, a marker costs O(nModes) per evaluation; 33-171 times faster on interfaces of 135-620 nodes with 10-22 modes (docs/dev/design/superElementSparse.md section 8); test model objectFFRFreducedOrderMarkerModesTest.py (RBE2 and RBE3, 0-11 eigenmodes, both settings and weights changed after Assemble agree to 6e-13); #3451 found on the way, RG5.4.5. [log](exudynRevisionLog2026c.md#rg5-4-2)

##### **CLOSED_RG5.4.2.1** Clean up the interface between the superelement markers and the superelements

#3450. Maintainer 2026-11-12: first clean up the existing code; the interface between marker and superelement is adapted; a test with a varying number of modes (mostly the eigenmodes).

CLOSED 2026-11-12 (#3450): SuperElementMarkerInterface (p_0, the weighting W of the rotation, for ObjectFFRFreducedOrder the weighted modes), computed by CObjectSuperElement::InitializeMarkerInterface in the new CMarker::PostAssemble; CMarker::ParametersHaveChanged, called by the generated SetParameter of every marker; the markers ask the superelement for the weighted local position, velocity, rotation, angular velocity and the Jacobians; CObjectSuperElement::GetReferenceFrame instead of the frame data of the rigid marker; the unused n x 3 weighting gone; the regularity check of W with the same p_0 as the marker; the position of MarkerSuperElementPosition as frame + A*sum (as its Jacobian and the rigid marker). Test results move by round-off (up to 1.3e-12). [log](exudynRevisionLog2026c.md#rg5-4-2)

##### **CLOSED_RG5.4.2.2** MarkerSuperElementRigid: the tangent operator in the rotation Jacobian without useAlternativeApproach

#3451, found in #3450: the Jacobian of the rotation leaves out TexpSO3 with useAlternativeApproach = False, while the angular velocity applies it.

CLOSED 2026-11-12: moved to RG5.4.5, as RG5.4.2 is closed.

#### **CLOSED_RG5.4.3** An analytic Jacobian of ObjectFFRF as sparse triplets

#3447. The numerical Jacobian is the largest cost of ObjectFFRF on larger meshes after #2183 (7.9 of 24 s for 1525 nodes).

CLOSED 2026-11-12 (#3447; maintainer 2026-11-12: yes, if not too complicated): CObjectFFRF::ComputeJacobianODE2_ODE2 as sparse triplets - K, D and the quadratic velocity terms by the mesh coordinates analytic, by the rotation parameters by local differences of the new ComputeFrameTerms (shared with ComputeODE2LHS), as ObjectFFRFreducedOrder (#3212); ObjectFFRF.numericalJacobian (default False) as fallback; Euler parameters and Tait-Bryan angles without forceUserFunction. Jacobian 550 times faster at 1525 nodes (8.19 -> 0.015 s for 20 steps), total 24.1 -> 16.0 s; Newton Jacobians agree to 3e-9, motion to 1e-12; test model objectFFRFanalyticJacobianTest.py. The rest is the reaction forces of the joint on the superelement marker (12.3 of 14.2 s), #3452, RG5.4.6. [log](exudynRevisionLog2026c.md#rg5-4-3)

#### **CLOSED_RG5.4.4** ObjectFFRF.sparseMassMatrix instead of exudyn.special.solver.superElementSparseMassMatrix

#3449. Maintainer 2026-11-12: the switch belongs to ObjectFFRF, with a fitting name.

CLOSED 2026-11-12 (#3449): the parameter sparseMassMatrix of ObjectFFRF (default True) replaces exu.special.solver.superElementSparseMassMatrix, which is removed (introduced after 1.13.0, not released). [log](exudynRevisionLog2026c.md#rg5-9-11)

#### **CLOSED_RG5.4.5** MarkerSuperElementRigid: the tangent operator in the rotation Jacobian without useAlternativeApproach

#3451, found in #3450: the Jacobian of the rotation leaves out TexpSO3 with useAlternativeApproach = False, while the angular velocity applies it.

CLOSED 2026-11-12: moved to RG22.2 (maintainer 2026-11-12: waits on the nonlinear tetrahedra).

#### **CLOSED_RG5.4.6** The reaction forces of a joint on a MarkerSuperElementPosition of ObjectFFRF

#3452, found in #3447: on 1525 nodes the solver timer reactionForces takes 12.3 of 14.2 s (0.14 s per Newton iteration); to be located and removed.

CLOSED 2026-11-12, won't fix (maintainer 2026-11-12): ObjectFFRF is not the primary computational object; it is kept mainly for comparison with ObjectFFRFreducedOrder.

### **CLOSED_RG5.5** Record symbolic user functions of specific objects in Python and evaluate them on a GPU

#3055 closed 2026-11-22 (maintainer): done by a colleague in the CUDA work, not in this plan.

### **CLOSED_RG5.6** Track the performance over the versions: a machine-readable log, a history, a report

Maintainer 2026-10-24: the performance is tracked neither readably for humans nor for machines. A machine-readable
section of each performance log with the machine, its load and every run with its timers; a history over the versions
in the repository, to which a run is added before and after a change that is expected to matter, with a table and a
plot; the fast module for the speed, the regular module with the solver sub-timers for the detail; older versions down
to 1.11 run with the suite of today where their models are compatible, older logs read from their text.

#### **CLOSED_RG5.6.1** A JSON section at the end of the performance log, the sub-timers of every run

CLOSED 2026-10-24 (#3078): `#JSON` as in the MiniExample performance log; every performance model with
show.computationTime, AddTiming records the sub-timers that are not zero. [log](exudynRevisionLog2026c.md#rg5-6)

#### **CLOSED_RG5.6.2** The history file, its report, and the older logs read from their text

CLOSED 2026-10-24 (#3079): python/testing/performanceHistory.py, `exudev perf --history-add LOG ...` and
`--history-report`; seeded with 1.9.0, 1.10.0, 1.11.0, 1.13.6 and 1.13.183 (regular; 1.13.6 and 1.13.183 also fast).
[log](exudynRevisionLog2026c.md#rg5-6)

#### **CLOSED_RG5.6.3** A tolerant mode for older Exudyn versions down to 1.11

CLOSED 2026-10-24 (#3080; maintainer: 1.11.0 by pip, 1.12.0.dev1 from tmp, in venvP313; the other versions from the
text logs): `--tolerant` and performanceCompatibility.py; 8 of 10 models run with 1.11.0 and 1.12.0.dev1, with today's
results; the history holds 24 entries. [log](exudynRevisionLog2026c.md#rg5-6-3)

#### **CLOSED_RG5.6.4** Remove performanceCompatibility.py again

CLOSED 2026-10-24 (#3081; maintainer: the data is recorded now): removed with its use in the runner and its test;
`--tolerant` stays for versions with the names of today. [log](exudynRevisionLog2026c.md#rg5-6-3)

#### **CLOSED_RG5.6.5** Accept wildcards in exudev perf --history-add, and add the logs since 1.13.183

Maintainer 2026-11-12: the performance history could not be updated from the existing logs with exudev. In cmd.exe a wildcard reaches exudev unexpanded, and performanceHistory.py failed on the literal pattern.

CLOSED 2026-11-12 (#3444): exudev expands the wildcards of `--history-add` (as given or relative to python/logs/performance); the 19 logs 1.13.190 - 1.13.548 (Python 3.13; regular, and fast for 408, 427, 515, 548) added, 43 entries in 3 series.

### **CLOSED_RG5.7** Find the slowdown of generalContactSpheresPerf.py between 1.13.190 and 1.13.309 by its timers and a bisection of the builds; a simple fix right away

#3232 (maintainer 2026-11-02: the analysis first, a simple fix right away).

Analysis 2026-11-02 (same machine, builds side by side): the slowdown is smaller than the performance logs of different days suggest - generalContactSpheresPerf with one thread 4.27 s at 1.13.190 against 4.59 s now (+7.5 %), of which the contact +0.1 s (3.17 / 3.27 s, Contact:Overall) and the 50000 loads +0.2 s. A model of 50000 mass points with a LoadForceVector each, 300 steps of explicit Euler: ODE2RHS 2.29 s at 1.13.190, 2.82 s now; without the loads unchanged. The bisection gives d0ef1944 (#2978, the symbolic user functions in the threads): 2.18 s before, 2.88 s after, about 45 ns more per evaluated load (30 % of a load). Its source changes nothing in the serial path of the loads (ComputeODE2LoadsRHS, ComputeODE2SingleLoad, CLoad::GetLoadVector and the marker functions are the same): a virtual GetUserFunctions in CLoad, CMarker, CNode, CObject, UserFunctionBase as base class of the user functions, a bool in CSystemData, the include of PythonUserFunctions.h in CSystem.cpp. So it is the generated code (inlining, layout with whole-program optimization), not an added computation; no simple fix found. Proposed fix: the loop over the loads on data precomputed at Assemble per load (its marker type, the coordinate index or the ltg, the load type, bodyFixed, the user function), so that the common load on a node needs no virtual call of the marker; measured on the model above.

CLOSED 2026-11-03 (#3232 closed, won't fix; maintainer 2026-11-03): not relevant now - the new contact module will treat the rigid bodies (particles), their loads and markers in a completely different and more efficient way, possibly with CUDA. The precomputed load data is not done.

### **CLOSED_RG5.8** Total coordinates, only if they give a performance gain

From group RG13 (closed 2026-11-09; maintainer: total coordinates only if a performance gain is expected). Total coordinates (reference plus current) beside the Current and Reference configurations, in the system data, the solvers, the items and the user functions. Today every item adds the reference to the current coordinates itself; the total coordinates would be formed once per update, at the cost of one vector addition and its memory. Only done if the baseline shows that the repeated additions cost more than that. The decision between total and relative coordinates in the user functions (RG7.3.4 point 13, userFunctionBoundary.md section 10) follows from it.

CLOSED 2026-11-12: the baseline measured (RG5.8.1), total coordinates not done (RG5.8.2).

#### **CLOSED_RG5.8.1** Measure the solvers on more models, solvers and configurations, as the baseline

#3002, moved from RG13.1. Rigid multibody, flexible bodies, contact, large systems; implicit and explicit solvers; dense and sparse, modified Newton, step sizes, multithreading - so that the cost of an additional vector addition per step is visible. python/testing/solverBaseline.py, first run by the timer of 2026-11-10 04:00.

CLOSED 2026-11-12 (#3002): solverBaseline.py repaired (the drift check of TrapezoidalIndex2 off, explicit solvers skipped for models with constraints, the ratios in the summary, the module in the file name) and run on both modules: 420 cases each, none failed; docs/dev/design/solverBaseline.md. Fast module 5-25 % faster; 4 threads slower up to 42 coordinates, faster from about 300; EigenDense 2.6-18 times slower at 400-650 coordinates; full Newton 1.2-8.6 times; a vector addition of all coordinates per evaluation is 0.06 % of a step of the cheapest case. [log](exudynRevisionLog2026c.md#rg5-8-1)

#### **CLOSED_RG5.8.2** Evaluate whether and how total coordinates give a performance gain

#1910, moved from RG13.2. After RG5.8.1: where the items add reference and current coordinates today and what that costs; where total coordinates would be formed (once per step, per Newton iteration, per evaluation), stored or linked (currentState.ODE2CoordsTotal, an option of the solver); a proposal only if the gain exceeds the vector addition and the memory.

CLOSED 2026-11-12 (#1910, won't fix; maintainer 2026-11-12): a vector addition of all coordinates per evaluation is 0.06 % of a step of the cheapest case of the baseline (docs/dev/design/solverBaseline.md).

### **OPEN_RG5.9** Sparse solvers: MKL PARDISO loaded at run time, the threads of the factorization, the back-substitution

Maintainer 2026-11-11: MKL installed by the user (e.g. pip) and used by the C++ through the API, not in the wheel, for the performance gains; the problems of PARDISO determined in an extra study - possibly the format, or other causes; resolvable at least for some classes of problems; the solver checked at least at one of the first steps that it produces a useful factorization. Exudyn's threads cannot be passed to the solvers: for a large system the Exudyn threads idle or stopped, the factorization multithreaded, then back to the Exudyn threads - ideally the solver takes the existing threads. The back-substitution is serial and done much more often than the factorization - whether it can be done by hand at least for Eigen. Design note, now in the internals: [sparseSolvers.md](../dev/internals/sparseSolvers.md).

Maintainer 2026-11-11, later: the sleeping workers cost something for very small thread tasks, and how long they sleep must be decided (as in NGsolve's TaskManager), so at least a setting switches them on and off - exudyn.special for such linear algebra settings during testing; with a constant step size the Jacobian hardly changes in realistic models, so the back-substitutions are many and a parallel one makes sense; RG5.9.5 closed, not done: realistic models (a large ropeway, a complex machine) have no decoupled components, and a user who has them can split them into systems of one SystemContainer - solving those in parallel is a step of its own (RG5.10), critical for the resources shared in the SystemContainer; RG5.9.6 to be measured on the performance tests and the test models with sparse solvers (expected to help little); RG5.9.2-RG5.9.4 now.

Maintainer 2026-11-11, on the next steps: no special tricks for PARDISO (such as factorizing with PARDISO and substituting with SparseLU) - the option is valuable as it is, also where it is slower; PARDISO is expected to pay for very large systems, which come with the planned 4- and 10-node tetrahedra (not a step). RG5.9.7 to be tried; the persistent threads of the TaskManager as RG5.9.8 instead of sleeping workers by default.

#### **CLOSED_RG5.9.1** Design and evaluate MKL PARDISO at run time, the threads of the factorization and a parallel back-substitution

#3427. CLOSED 2026-11-11 (#3427): docs/dev/design/sparseSolvers.md - MKL loaded at run time from the environment (no build dependency), the solver type PardisoMKL with Eigen's matrix passed without a copy, a residual check and the fallback to SparseLU, the settings; the study of the failures (half of the stored entries are numerical noise, condition up to 2e11); the back-substitution has about 3 unknowns per level in chains - not parallelizable by levels; the workers sleeping during a factorization, and independent subsystems on Exudyn's own threads. [log](exudynRevisionLog2026c.md#rg5-9-1)

#### **CLOSED_RG5.9.2** Study the failures of PARDISO on Exudyn's Jacobians: the classes and settings for which it is reliable

#3430. CLOSED 2026-11-11 (#3430): 18 Jacobians, 14 settings - the failures come from the METIS ordering with the parallel or two-level factorization; minimum degree with the one-level factorization solved all on 1-16 threads to SuperLU's residual; format, noise, scaling and the zero diagonal refuted; nested dissection would parallelize the back-substitution (RG5.9.7). [log](exudynRevisionLog2026c.md#rg5-9-2)

#### **CLOSED_RG5.9.3** Let the workers of the TaskManager sleep during a factorization

#3428. CLOSED 2026-11-11 (#3428): SuspendWorkers/ResumeWorkers with a condition variable, switched by exu.special.solver.suspendWorkersDuringFactorization (default False) above suspendWorkersMinimumSize; full Newton on 8 threads 12-14 % faster with a third of the CPU time. [log](exudynRevisionLog2026c.md#rg5-9-2)

#### **CLOSED_RG5.9.4** Add the linear solver type PardisoMKL, loaded at run time, with the residual check and the fallback

#3431. CLOSED 2026-11-11 (#3431): LinearSolverType.PardisoMKL (experimental), mkl_rt loaded at run time, the analysis on the union of the patterns, every MKL call on a thread of its own (PARDISO changed the caller's registers), the residual check and the fallback, settings in exu.special.solver; faster only for full Newton on large systems with threads. [log](exudynRevisionLog2026c.md#rg5-9-2)

#### **CLOSED_RG5.9.5** Factorize and solve independent subsystems in parallel on Exudyn's threads

#3428. CLOSED 2026-11-11, not done (maintainer): realistic models have no decoupled components; a user who has them splits them into systems of one SystemContainer, solved in parallel by RG5.10.

#### **CLOSED_RG5.9.6** Reuse the analyzed pattern of SparseLU by default, with a pattern independent of numerical zeros

#3434. CLOSED 2026-11-11 (#3434), not the default: on the 5 performance models with sparse solvers the total time is the same (23.12 s both), on 53 test models 1.6 % less (20.73 -> 20.40 s), at most 13 % on single constrained or beam models; the results of the performance models are unchanged to 2e-12. [log](exudynRevisionLog2026c.md#rg5-9-2)

#### **CLOSED_RG5.9.7** Substitute forward and backward in parallel on Exudyn's threads with a nested-dissection ordering

#3432. The ordering by nested dissection gives the triangular solves of chains 40-100 levels instead of 1000-4500, and speedup bounds of 18-60 at about twice the fill (sparseSolvers.md section 4); an ordering without METIS, the factors in a plain format after each factorization, the substitution by subtrees of the elimination tree; measured against the serial solve of SparseLU on the chains and on a model with constant Jacobian and modified Newton.

CLOSED 2026-11-11 (#3432), prototype, experimental: exu.special.solver.parallelSubstitution (default False), parallelSubstitutionPivotThreshold (1e-3), parallelSubstitutionSerial; src/Linalg/ParallelSubstitution.h/.cpp - Eigen's SparseLU with a nested-dissection ordering on the Jacobian pattern joined with the cliques of the coordinates of each object (GeneralMatrix::SetStructuralGroups, as exact zeros are dropped), unknowns with a zero diagonal lifted into the highest tree node of their neighbours with a nonzero diagonal, the factors copied into rows, the substitution by the tree depths on the threads, a factor that couples subtrees solved serially. Solves 1.8-4.4 times faster than SparseLU on 8 threads, of which 1.6-2.8 from the rows alone; factorization slower on several threads; modified Newton on chains of 1000-10000 bodies 9-13 % faster in total, small systems and full Newton slower; test model parallelSubstitutionTest.py. [log](exudynRevisionLog2026c.md#rg5-9-7)

#### **CLOSED_RG5.9.8** Keep persistent worker threads in the TaskManager, started by exudyn.special.solver and sleeping between solves

#3437. Maintainer 2026-11-11: sleeping workers by default would change the workflow of the TaskManager; instead a function of exudyn.special.solver starts a number of workers that stay - for many runs of small systems; the solvers still take the number of threads from simulationSettings, and where the two disagree simulationSettings wins and a message is written. Between solves the workers sleep on the condition variable of RG5.9.3; the raytracer takes them like a solver.

CLOSED 2026-11-11 (#3437): exu.special.solver.StartPersistentThreads(n), StopPersistentThreads(), PersistentThreads(); a parked task manager (detached from task_manager, GetNumThreads() 1 outside a computation, workers asleep on the condition variable of RG5.9.3); TaskManager::AcquireWorkers / ReleaseWorkers with a ticket for the solvers, the raytracer and the linear algebra benchmark - persistent workers if the number agrees, otherwise threads of its own with a warning, and the persistent ones again after it; an atexit hook stops them; 0.2-0.8 ms saved per solve (40-70 % of a solve of one step, 4-8 % of 20 steps of 2000 bodies); test model persistentThreadsTest.py. [log](exudynRevisionLog2026c.md#rg5-9-8)

#### **CLOSED_RG5.9.9** Solve with the rows of the factors of SparseLU instead of Eigen's supernodal solve

#3441. Proposed from RG5.9.7: the serial substitution by the rows of the factors was 1.6-2.8 times faster than the supernodal solve of Eigen on chains; for every EigenSparse factorization (COLAMD), for modified Newton with many solves per factorization; the copy of the factors costs about 0.3 ms per factorization of 13000 unknowns; measured on the performance and test models with sparse solvers before it becomes the default.

CLOSED 2026-11-11 (#3441): SparseLURows<Ordering> (Eigen's SparseLU with the factors copied into rows after each factorization, factorize invalidates them) is the solver of EigenSparse and the base of the parallel substitution; exu.special.solver.sparseSolveByRows (default True) switches back to Eigen's solve. Performance models 22.21 -> 21.68 s (perf3DRigidBodies -18 %), 52 test models 21.23 -> 20.64 s (up to -11 %), no model clearly slower. [log](exudynRevisionLog2026c.md#rg5-9-9)

#### **CLOSED_RG5.9.10** Write down where a new setting goes: simulationSettings and visualizationSettings, exudyn.special for experimental flags

#3446. Maintainer 2026-11-12, on the flags of exudyn.special added in RG5.9: these are experimental flags or flags that do not belong to the simulationSettings (operations outside the solver routines); otherwise settings are preferably in simulationSettings or visualizationSettings, which keeps them consistent and reproducible. Not a hard rule, as there are exceptions, but the common way, in CLAUDE.md and CODING_STYLE.md.

CLOSED 2026-11-12 (#3446): CODING_STYLE.md section 1 and CLAUDE.md (a new section 'The common way - not hard rules'): a new setting goes into simulationSettings or visualizationSettings; exudyn.special for experimental flags and for what acts outside the solver routines or across simulations; a setting put into exudyn.special for another reason says why in its description.

#### **CLOSED_RG5.9.11** linearSolver.dropThreshold: leave out the near-zero entries of the sparse Newton Jacobian

#3448. Maintainer 2026-11-12: the near-zero entries of the sparse matrices get a threshold. In the chains of rigid bodies and the contact model of solverBaseline.py, 14-55 % of the nonzeros of the Newton Jacobian are below 1e-12 times the largest entry of their row and their column.

CLOSED 2026-11-12 (#3448): simulationSettings.linearSolver.dropThreshold (default 0: only exact zeros), relative to the smaller of the largest magnitudes of the row and the column, applied by GeneralMatrixEigenSparse::FinalizeMatrix (Eigen prune) to the Newton Jacobian only. Measured with 1e-12 (scratch dropBench.py): rigid body spring-damper chain of 50 bodies with full Newton 13-17 % faster (factorization 0.266 -> 0.150 s), revolute chain of 50 bodies with full Newton 13 % slower (factorization 0.136 -> 0.163 s: the ordering of the pattern without the small entries is worse), modified Newton unchanged; Newton iterations and results equal to 1e-13 everywhere. So the default stays 0. Test model linearSolverDropThresholdTest.py. [log](exudynRevisionLog2026c.md#rg5-9-11)

#### **CLOSED_RG5.9.12** PardisoMKL: perturbed pivots of TET10 Jacobians, refinement and fallbacks per matrix

#3538, found with #3537: the solve of [M C_q^T; C_q 0] at the start of the dynamic run of solidFEMCantilever.py with meshRefinement 3 has one perturbed pivot and the relative residual 7.0e-5; the fallback then switches the whole run to SparseLU, a larger tolerance gives an unstable run. The Newton Jacobians of the same run and the static solve pass. To decide: SparseLU for the initial accelerations only, a fallback limited to that solve, or a scaling of the constraint rows. [log](exudynRevisionLog2026c.md#rg20-11-2)

Correction 2026-11-17: not the initial accelerations but the Newton Jacobians at time steps where mass and stiffness are of similar size (1-2 perturbed pivots). Maintainer 2026-11-17: option (b), iterative refinement on the factorization, with an adjustable number of fallbacks before the whole simulation switches to SparseLU; further tests with thin geometry.

CLOSED 2026-11-17 (#3538): special.solver.pardisoRefinementSteps (3) and pardisoMaximumFallbacks (10); a failing matrix is solved with SparseLU, the next with PARDISO; thin plate and slender beam without perturbed pivots, the thick bar 85 s instead of 190 s of SparseLU. [log](exudynRevisionLog2026c.md#rg5-9-12)

#### **CLOSED_RG5.9.13** The outputs of the sparse solvers as a dictionary of the solver

#3542. Maintainer 2026-11-17: report the responses of PARDISO and Eigen (the special values they report) in a dict-like structure (unordered map?) in CSolverBase, retrievable by an access function; the main outputs of the sparse solvers, for debugging. Proposal, to be decided:

- **Where**: the counters in a struct `LinearSolverStatistics` of the system matrix (`GeneralMatrix`, filled where the work is: `FactorizeNew`, `Solve`, `FactorizePardiso`, `PardisoFallBack`), reset by `CSolverBase::InitializeSolver`; `CSolverBase::GetLinearSolverInfo()` converts it into a dictionary on request - no map lookups in the factorization and solve, which run thousands of times per second for small systems.
- **Access**: `solver.GetLinearSolverInfo()` of the Python solver classes (`MainSolverStatic`, `MainSolverImplicitSecondOrder`, `MainSolverExplicit`), so `mbs.sys['dynamicSolver'].GetLinearSolverInfo()` after `mbs.SolveDynamic`; a dict of numbers, for the whole simulation.
- **Keys, all solvers**: `analyses`, `factorizations`, `solves`, `factorizationFailures`, `size` (rows of the last matrix), `nonzeros` (of the last matrix).
- **PARDISO**: `pardisoChecks`, `pardisoResidualMax` (largest relative residual of a check before refinement), `pardisoRefinementSteps` (sum), `pardisoPerturbedPivotsMax`, `pardisoPerturbedPivotsLast` (iparm[13]), `pardisoMatrixFallbacks`, `pardisoFallenBack` (0/1), `pardisoNonzerosInFactors` (iparm[17]), `pardisoPeakMemoryKB` (max of iparm[14] and iparm[15]+iparm[16]).
- **SparseLU**: `sparseLUNonzerosL`, `sparseLUNonzerosU` (last factorization), `sparseLUReusedAnalyses`.
- **Dense** (`EXUdense`): `redundantEquations` of the last factorization, if the solver ignores them.
- The counter `special.solver.pardisoFallbacks` stays (since the import, across simulations).

Maintainer 2026-11-17: totals are enough if the numbers of PARDISO and Eigen factorizations are there; the counters in the matrix.

CLOSED 2026-11-17 (#3542): LinearSolverStatistics of GeneralMatrix, solver.GetLinearSolverInfo() with the keys of the proposal, massMatrix where factorized; pardisoSolverTest.py. [log](exudynRevisionLog2026c.md#rg5-9-13)

#### **OPEN_RG5.9.14** Switch to the parallel substitution by itself for large systems with many solves per factorization

#3632. Maintainer 2026-11-21: the substitution by rows on the threads above some size, for dynamic solvers that factorize rarely and spend their time in the substitution - kept on the list as a performance step. Found: with COLAMD the factors are chains of 1000-4500 levels (RG5.9.7), so a substitution by levels needs the nested-dissection ordering of special.solver.parallelSubstitution, which is experimental and off by default; to be measured: the thresholds of size and of solves per factorization for an automatic switch after the first steps, and whether levels on the COLAMD factors gain anything.

### **OPEN_RG5.10** Solve the systems of one SystemContainer in parallel, each on its own thread

#3433. Approved by the maintainer 2026-11-11 (in place of RG5.9.5): a model of independent parts is split by the user into systems of one SystemContainer; first a study of what the systems share (renderer and visualization data, Python user functions and the GIL, output files, the TaskManager, pySpecial and other globals), then a design.

Maintainer 2026-11-11: the pre-analysis of what the systems share now.

Maintainer 2026-11-11, on the concept given in the chat: RG5.10 needs a design file and is bigger than thought, still good to continue; more general than a SolveDynamicParallel - the main gain is a parallel solve of loosely coupled systems (several machines or robots in a factory handling common objects); a common mapping of the results for the solution file and the SolutionViewer; two starting points to compare, several systems of one SystemContainer and decoupled parts of one system solved in parallel; for several systems, a super-system that receives the coordinates of the subsystems after each synchronization step and is the one drawn and written; a solver of its own for each subsystem, so that implicit-explicit coupling works at once. The revised concept: docs/dev/design/coupledSystems.md, to be evaluated by the maintainer.

HALTED 2026-11-12 (maintainer): unclear whether it is continued. Python user functions, PreStepUserFunctions and the like are only one problem of the approach; fully decoupled systems can already be solved with Python's multiprocessing library, independent Python processes without any synchronization problem - with only the results to be joined at the end, while a finer synchronization would be comparatively hard. The design note coupledSystems.md stays as the record of the concept.

#### **CLOSED_RG5.10.1** Pre-analysis: what the systems of one SystemContainer and their solvers share

#3440. CLOSED 2026-11-11 (#3440): docs/dev/design/systemContainerParallel.md - the solve never releases the GIL, so solves on Python threads run one after another today; to be made per solver or locked: the one task manager with its global thread count, thread id 0 as the main thread (symbolic recordings), the suspension of workers, the pySpecial counters, the global timers, a static matrix in MatrixBase::Invert, pout and outputBuffer, PyError/PyWarning and the global error flag, the idle operations (renderer queues, PyCheckSignals), colliding default file names, the shared settings object in SolveDynamic; safe: the per-system render lock, per-solver data, thread_local scratch data, PARDISO (serialized). The natural start: numberOfThreads = 1 per system, the systems on threads of a pool, thread-local thread counts and ids. [log](exudynRevisionLog2026c.md#rg5-9-8)

### **CLOSED_RG5.11** Raytracer: threads parallel to the solver, and its scaling with the number of threads

Approved by the maintainer 2026-11-11: the raytracer shall run in parallel to the solver from the renderer thread, and its scaling shall be understood - it needs 64-128 threads on 16 cores for its best speed, although each thread gets small portions of work; what is learned may speed up the parallel loops of Exudyn in general, and a faster raytracer helps every user.

CLOSED 2026-11-12: the raytracer runs on threads of its own (RG5.11.1), its scaling is explained (RG5.11.2), and the default takes the logical processors (RG5.11.3).

#### **CLOSED_RG5.11.1** Run the raytracer with threads of its own while a solver runs, also from the renderer thread

#3438. The raytracer is started from the main thread and from the renderer thread; the TaskManager is one global object, so during a solve the raytracer falls back to one thread, and one started in the renderer thread during a solve crashes at once. A pool of threads for the raytracer next to the solver's.

CLOSED 2026-11-12 (#3438): RaytracerParallelFor - std::threads of the raytracer's own for each image, the calling thread as thread 0, the tiles from an atomic counter, the scratch arrays by a thread_local index; no TaskManager, so the raytracer renders in parallel while a solver runs, from a user function and from the renderer thread; the persistent threads of #3437 are no longer used by it; the same speed (1200 x 1000: 0.356 s on 32 threads against 0.371 s); test model raytracerDuringSolveTest.py. [log](exudynRevisionLog2026c.md#rg5-11-1)

#### **CLOSED_RG5.11.2** Measure and explain the scaling of the raytracer with the number of threads

#3439. Best speed only with 64-128 threads on 16 cores. Candidates: the static split of the tiles when load balancing is off (multiThreadingLoadBalancing is taken from the last solver), the tiles per thread, the workers that spin with yield, the memory traffic of the tiles; the result applies to ParallelFor in general.

CLOSED 2026-11-11 (#3439): measured (raytracerNOGLFWtest.py scene, 1200 x 1000, 16 cores / 32 logical processors): with load balancing 4.66 s on 1 thread, 0.664 s on 8, 0.437 s on 16, 0.372 s on 32, no gain beyond (12.6 times); without load balancing each thread renders a fixed band of tiles - 0.585 s on 16, 0.471 on 32, best 0.421 s on 64 threads, the oversubscription balancing a little: the observed need for 64-128 threads. The raytracer took the flag from exudyn.special.solver.multiThreadingLoadBalancing, which every solver overwrites with its parallel.useLoadBalancing; it now always balances its tiles (AcquireWorkers with a load balancing mode): 0.369 s on 32 threads either way. For Exudyn in general: a ParallelFor without load balancing splits statically and suffers from unequal work. The default raytracer.numberOfThreads = 8 leaves half the speed on a machine like this (0.664 against 0.37 s). [log](exudynRevisionLog2026c.md#rg5-9-9)

#### **CLOSED_RG5.11.3** raytracer.numberOfThreads = 0, the number of logical processors, as the default

#3445. Maintainer 2026-11-12, after RG5.11.2: the default 8 gave 0.664 s against 0.37 s with the 32 logical processors of the measuring machine; 0 shall select the number of logical processors automatically and be the default.

CLOSED 2026-11-12 (#3445): visualizationSettings.raytracer.numberOfThreads: minimum 0, default 0 = std::thread::hardware_concurrency(), clamped to 1-256 as before (Raytracing.cpp); parameterConversionTestReference moved numberOfThreads to the settings with minimum 0; revisions.md.

### **CLOSED_RG5.12** GeneralContact: the arrays allocated in every step

#3454. The allocation count of solverBaseline.py (RG5.8.1) shows about 100 array allocations per step in the GeneralContact model, while the other models allocate only during the initialization. Maintainer 2026-11-12: find the cause; if it is straightforward, solve it at once.

CLOSED 2026-11-12 (#3454), no change: the arrays are the cells of the search tree, each allocated when a sphere first enters it and grown when it first holds more; only in the first solve (100 per step), a second solve from the initial state 0.15-0.7 per step, both in the same time. [log](exudynRevisionLog2026c.md#rg5-12)

### **CLOSED_RG5.13** Show the performance of the releases in the documentation, generated from performanceHistory.json

#3493. Maintainer 2026-11-13: the evolution of the performance in the docs - a table like performanceHistory.md, only for releases and with much less detail (the models, not the single runs); generated from the .json file, for Windows regular and fast where available. The releases in performanceHistory.json: 1.9.0, 1.10.0, 1.11.0 and 1.13.6 regular, 1.13.6 fast (Windows, Python 3.13). Todo: a generated page in docs/generated/, its place in the table of contents, written by tools/regenerate.py.

CLOSED 2026-11-13 (#3493): performanceReleasesEmitter.py, the fragment included in performanceErrors.md, section Performance of the releases. [log](exudynRevisionLog2026c.md#rg5-13)

### **CLOSED_RG5.14** Run the main tasks of a residual and of an explicit stage in fewer parallel regions

#3494. Maintainer 2026-11-13: the ParallelFor loops are called several times in a solver - mass matrix, ODE2, constraints, loads; critical for the medium-small systems that are used most; the single ParallelFor calls done once or in parallel right away (or at least more tasks done in parallel), possibly by an elegant change of the structure of CSystem; the Jacobians and the rare ODE1 cases need not be included. Facts: CSystem.cpp has ParallelFor loops for the mass matrix, the ODE2 right-hand side, the loads, the algebraic equations, ODE1 and the reaction forces, CSolverExplicit.cpp three per stage; in the solver baseline (#3002, 1.13.577 fast) 4 threads are slower than 1 below about 300 coordinates (massOscillator 1.29-1.45, nPendulum 1.14, rigidBodySpringDampers 1.04-1.12) and faster from 400 (0.5-0.9).

Maintainer 2026-11-13 on parallelRegions.md section 6: (1) option A, one region per residual and per explicit stage, GeneralContact left as it is (with many contacts its work outweighs the region starts); (2) option C as its own step (#3500): a method of each body adds M q_tt inside ComputeSystemODE2RHS, directly for the simple bodies, by the local mass matrix for beams and superelements; (3) the solver timers show the main parts (residual, mass matrix, Jacobian, factorization) in parallel mode, the details only serially; low-level trace timers behind a compile switch, well documented (#3501); (4) RG5.14.6 first; (5) measuring code welcome if documented. Goal: tiny models serial, large models scale on many cores, medium models (the most common) benefit from threads within the known limits.

CLOSED 2026-11-13 (#3494, #3500, #3501): all sub-steps; parallelRegions.md.

#### **CLOSED_RG5.14.1** Measure the cost of a parallel region and count the regions per Newton iteration and per stage

#3494. The start and join of one ParallelFor on 1-16 threads (empty and with little work), the number of regions per residual, Jacobian and explicit stage in the small and medium models of the solver baseline; how much of a step they cost.

CLOSED 2026-11-13 (#3494): docs/dev/design/parallelRegions.md sections 1-3: an empty region 0.24/0.44/0.8/3 µs on 2/4/8/16 threads; 5 regions per implicit residual (mass matrix, objects, loads, reaction forces, algebraic equations), 2 per Jacobian, 2 per explicit stage plus 5 of GeneralContact; the small models of the baseline start none (their slowdown is the start of the workers per solve); the starts are 11/24/52 % of a residual of rigidBodySpringDampers50 on 4/8/16 threads; spinning workers slow the serial parts by up to 50 % (RG5.14.6). [log](exudynRevisionLog2026c.md#rg5-14-1)

#### **CLOSED_RG5.14.2** Design: one parallel region for the residual - task lists or a persistent region with barriers

#3494. A design note: which tasks of the residual are independent (objects, loads, constraints, contact), how their outputs are merged without a race (per-thread vectors, as tempArray now), whether the tasks become one list for one ParallelFor or the threads stay in one region and meet at barriers; what changes in CSystem and its callers; for the maintainer to decide.

CLOSED 2026-11-13 (#3494): docs/dev/design/parallelRegions.md sections 4-6: option A (one task list over the five parts, per-thread buffers per output, the existing functions as callers) recommended, B (one region with barriers) for GeneralContact, C (the product M q_tt per body, without the global mass matrix) as an option; five decisions for the maintainer. [log](exudynRevisionLog2026c.md#rg5-14-1)

#### **CLOSED_RG5.14.3** The residual of the implicit solvers in one parallel region

#3494. ODE2 right-hand side, loads and algebraic equations (and the mass matrix where it is computed with them), bitwise or within rounding; the test suite and the solver baseline on 1-16 threads.

CLOSED 2026-11-13 (#3494): CSystem::ComputeResidualPartsParallel - the ODE2 objects, loads, reaction forces and algebraic equations as one interleaved task list in one region, per-thread buffers per part, merged by the existing functions in their order; called by GeneralizedAlpha, TrapezoidalIndex2 and the static solver; not the implicit Runge-Kutta solvers; the mass matrix stays apart (shared mutable scratch members of FFRF, KinematicTree, GenericODE2), RG5.14.7; rigidBodyJoints50 on 4/8/16 threads 66/58/75 -> 58/50/62 ms, rigidBodySpringDampers50 on 16 threads 57 -> 45 ms; without load balancing bitwise the result of one thread; parallelResidualTest.py; parallelRegions.md section 8. [log](exudynRevisionLog2026c.md#rg5-14-3)

#### **CLOSED_RG5.14.4** The explicit stage in one parallel region

#3494. The right-hand side, the loads and the mass matrix of a stage, and the update loops of CSolverExplicit.cpp.

CLOSED 2026-11-13 (#3494): the explicit stage calls ComputeResidualPartsParallel for the objects and loads (contactSpheres RK44 on 4/8 threads 100/80 -> 94/72-75 ms); its mass matrix goes with RG5.14.7, its update loops stay (serial below 100 nodes, dependent on the stage). [log](exudynRevisionLog2026c.md#rg5-14-3)

#### **CLOSED_RG5.14.5** The threshold below which a solver runs serially, measured again

#3494. With fewer regions the system size from which threads pay drops; the cost threshold of ParallelFor (costs < 1000) and the advice for numberOfThreads measured and adjusted.

CLOSED 2026-11-13 (#3494): CSystem::HasParallelWork - no workers for a model in which no parallel loop would run (massOscillator on 4 threads 0.52 -> 0.37 ms, as on one); threads pay from 10 objects with work (5 rigid bodies, 5 connectors: 0.75 on 4 threads), parallel.multithreadedLowerLimitResiduals 20 -> 10; performanceErrors.md: the advice for numberOfThreads; performance tests 46.4 -> 38.2 s regular, in the manual as 1.14*. [log](exudynRevisionLog2026c.md#rg5-14-7)

#### **CLOSED_RG5.14.6** Keep the waiting workers from slowing the main thread

#3494. Found in RG5.14.1: with every lower limit at 1e9 (no region starts) rigidBodySpringDampers50 takes 105 ms on 4 or 8 threads against 69 ms on one (median of 7), 74 ms when the process runs on one logical processor per core: a worker spinning on the second logical processor of the main thread's core slows the factorization, the Newton update, the merges and the user functions by up to 50 %, depending on where Windows puts the threads. To try: a pause instruction instead of std::this_thread::yield in the spin, a bounded spin followed by a wait, the workers placed on other cores than the main thread; measured with the solver timers on 1-16 threads, regions on and off.

CLOSED 2026-11-13 (#3494): exu.special.solver.pinThreadsToCores (default True: the main thread and the workers each on a physical core, those sharing the main thread's L3 cache first; Windows group 0 and Linux; the main thread's affinity restored after the computation) and exu.special.solver.workersIdleSpinTime (default 1 ms, then the worker sleeps until the next task); a pause instruction in the spin did not help; rigidBodyJoints50 on 4/8 threads 89/76-85 -> 66/58 ms, beam3D60 110/76-81 -> 78/56 ms, contactSpheres on 8 threads 93-136 -> 80 ms, all lower limits at 1e9 now as fast as one thread; threadPlacementTest.py; parallelRegions.md section 7; performanceErrors.md. [log](exudynRevisionLog2026c.md#rg5-14-6)

#### **CLOSED_RG5.14.7** The product of mass matrix and accelerations per body, without the global mass matrix in the residual

#3500. Option C of parallelRegions.md: a method of the bodies adds M q_tt to the residual within ComputeSystemODE2RHS (parallel with the objects); the simple bodies compute it directly, the beams, superelements and FFRF bodies multiply their local mass matrix; the global mass matrix only for a Jacobian; within rounding.

CLOSED 2026-11-13 (#3500): the implicit residual adds M q_tt per body in the object's task when the mass matrix is not constant (CSystem::massTimesAccelerationInLHS, AddMassTimesAcceleration), the Jacobian computes the mass matrix itself; CObjectBody::AddMassTimesAcceleration without forming M for ObjectMassPoint and ObjectRigidBody, the local mass matrix for the others; beam3D60 on 1/4/8/16 threads 214/76/54/57 -> 204/71/49/45 ms, rigidBodySpringDampers50 on 1 thread 68.6 -> 64.4 ms; about 30 references moved in the last bits (contacts more). [log](exudynRevisionLog2026c.md#rg5-14-7)

#### **CLOSED_RG5.14.8** Trace timers of the parallel regions behind a compile switch

#3501. Per call site the count and time of the regions, optionally a per-thread trace of the tasks written to a file (Paje-like); off in the released modules; documented in the code and in the design note.

CLOSED 2026-11-13 (#3501): EXUDYN_TRACE_PARALLEL in Threading.cpp (off): per call site the regions and their time to stderr, with EXUDYN_PARALLEL_TRACE every task per thread to a file; parallelRegions.md section 10. [log](exudynRevisionLog2026c.md#rg5-14-8)

### **CLOSED_RG5.15** Re-check the performance comparisons of the Exudyn paper with the current version

#3503 (maintainer 2026-11-14): the spring-damper mesh, the robots, ObjectFFRFreducedOrder, the belt drive and the particles of the Exudyn paper (tmp/finalFilesExudynPaper.zip), re-run with the current version and the revised multithreading on the present processor, in tmp/ExudynPaperRechecked; a markdown file of the observations compared to the paper. Timed after the training run of RG19.14.4, on an idle machine.

CLOSED 2026-11-14 (#3503): ported and run on the idle Ryzen 9 9950X (threads 1-32); serial 2.3-4.9 times faster than the paper, the engine 21 times (6.7 of it precomputeMarkerModes, #3450); about 8 threads best below some 10000 unknowns (two CCDs), 24/32 never; tmp/ExudynPaperRechecked/comparison.md. [log](exudynRevisionLog2026c.md#rg5-15)

### **CLOSED_RG5.16** The re-checked performance of the Exudyn paper in the manual, the scripts as examples

#3505 (maintainer 2026-11-14): the effective results of tmp/ExudynPaperRechecked/comparison.md (RG5.15) into the performance section of the manual, with the changes since the paper and plots of the performance over the threads; the scripts of the study into an examples subfolder.

CLOSED 2026-11-14 (#3505): the scripts as examples in python/Examples/publications/MSD2024Gerstmayr with measuredResults.json and plotPerformance.py; the manual section sec-overview-basics-performancepaper with the table, the changes since the paper and two figures. [log](exudynRevisionLog2026c.md#rg5-16)

### **CLOSED_RG5.17** exudyn.special.solver in substructures: PARDISO, the threads, EigenSparse

Maintainer 2026-11-21: the PARDISO settings definitely need a substructure (introduced recently, no deprecation); the multithreading settings likewise ("multithreading", with the persistent threads and so on) - check and make a proposal in this step.

CLOSED 2026-11-22: RG5.17.1-RG5.17.3.

#### **CLOSED_RG5.17.1** exudyn.special.solver.pardiso

#3626. numberOfThreads, checkPeriod, residualTolerance, refinementSteps, maximumFallbacks, fallback, parameters, numberOfFallbacks (the counter, before pardisoFallbacks, renamed against the bool fallback) and Info() (before PardisoInfo()); a class SpecialSolverPardiso in Experimental.h.

CLOSED 2026-11-21 (#3626): numberOfThreads, checkPeriod, residualTolerance, refinementSteps, maximumFallbacks, fallback, parameters, numberOfFallbacks and Info() in special.solver.pardiso. [log](exudynRevisionLog2026c.md#rg5-17-1)

#### **CLOSED_RG5.17.2** The threads and EigenSparse in substructures of exudyn.special.solver: the proposal

#3627. Found: special.solver has 21 flat members and 3 functions; multiThreadingLoadBalancing (existed in 1.11.0) is overwritten by simulationSettings.parallel.useLoadBalancing at the start of every solve (CSolverBase.cpp), so writing it acts only on a computation before the first solve - an internal transfer, not a setting; the raytracer has threads of its own (RaytracerParallelFor), not the TaskManager.

Proposed:
- special.solver.multithreading (the TaskManager of the solvers): pinThreadsToCores, workersIdleSpinTime, suspendWorkersDuringFactorization, suspendWorkersMinimumSize, and StartPersistentThreads(n), StopPersistentThreads(), PersistentThreads() - the names unchanged, as they read well inside the substructure; no deprecation (all after 1.11.0).
- multiThreadingLoadBalancing: deprecated until 2031 (it existed in 1.11.0), forwarding to an internal flag; the setting is simulationSettings.parallel.useLoadBalancing; its description stops saying "coupled".
- special.solver.eigenSparse: parallelSubstitution, parallelSubstitutionPivotThreshold, solveByRows (before sparseSolveByRows); experimental, no deprecation.
- In special.solver remain timeout and throwErrorWithCtrlC (RG4.44); the counters initialConstraintsViolations, eigenSparse.parallelSubstitutionSerial and pardiso.numberOfFallbacks move to exu.diagnostics if that is decided (curveMarkers.md, the recording of local iterations), otherwise they stay.
Waits for the maintainer.

CLOSED 2026-11-22: maintainer 2026-11-22 - the proposal accepted, with the settings per simulation in simulationSettings (#3633): linearSolver.numberOfThreads, residualCheckPeriod, residualTolerance, refinementSteps (general names, used by PardisoMKL so far), linearSolver.pardiso (fallback, maximumFallbacks, parameters as a dict), parallel.suspendWorkersDuringFactorization and suspendWorkersMinimumSize; timeout stays in special.solver, as the tests set it globally; simulationSettings are read during a simulation, so a change acts at once. Done in RG5.17.3.

#### **CLOSED_RG5.17.3** Move the settings per simulation into simulationSettings and the rest of special.solver into substructures

#3627, #3633. RG5.17.2 as decided; each moved setting checked through an output it changes (the statistics of the linear solver), as the tests cannot see most of them otherwise.

[log](exudynRevisionLog2026c.md#rg5-17-3)

CLOSED 2026-11-22 (#3627, #3633): the settings per simulation in linearSolver, linearSolver.pardiso and parallel, read during the simulation; special.solver.multithreading and .eigenSparse; PardisoInfo(); a settings type IndexMap; each setting of PARDISO checked through the statistics in pardisoSolverTest.py.

## **CLOSED_RG6** Graphics and rendering

The renderer, the settings dialogs, and the rendering revision they are heading for. Not planned, by decision: a
raytracer for curved geometry and curved Hex20 faces (#2709).

### **CLOSED_RG6.8** Fix the remaining graphics problems with a test each

CLOSED 2026-11-10 (maintainer): its sub-steps are done; a graphics problem found later is a step of its own.

#### **CLOSED_RG6.8.8** Set the near and far planes from the scene, with manual offsets in the settings

CLOSED 2026-10-16 (#2204, #2194; maintainer: with the raytracer, fixes that match OpenGL, proposals for the camera
settings, not much investment before OpenGL 3.3/4.1): the near plane of the perspective view is at least 0.001 of the
scene (0.1 at most) instead of a fixed 0.1 - one function for OpenGL and raytracer; the manual offsets existed
(`camera.nearFarPlaneOffset`), their description corrected. pytest `testASmallModelStaysVisibleInPerspective`.
Proposals: RG6.8.10, RG6.8.11. [log](exudynRevisionLog2026c.md#rg6-8-8)

#### **CLOSED_RG6.8.9** Draw the lines of the raytracer in front of the focal plane of a model-centric perspective view

CLOSED 2026-10-10 (#2951): the sensor traces were cut at z = -0.1; pytest `testRaytracerTracesInPerspective`. [log](exudynRevisionLog2026c.md#rg6-8-9)

#### **CLOSED_RG6.8.10** Make the camera-centric view independent of the scale of the model

CLOSED 2026-10-16 (#3000, maintainer: fix it, also for the raytracer): one frustum for OpenGL and raytracer
(`RenderState::ComputePerspectiveFrustum`); camera-centric angle of view tan = perspective zoom / (maxSceneSize/2), the
far plane behind the scene from the eye, ZoomAll sets `cameraPosition`; the raytracer clips its triangles at the near and
far plane as OpenGL. pytest `testTheCameraCentricViewShowsTheScene`. [log](exudynRevisionLog2026c.md#rg6-8-10)

#### **CLOSED_RG6.8.11** Let ZoomAll fit small scenes without changing two settings

CLOSED 2026-10-16 (#3001, maintainer: absolute by intention, a point has no size; the offset 10 times smaller, document
it): `minSceneSize` 0.01, `boundingBoxZoomAllOffset` 0.001; GUI.md section Tiny and huge models.
[log](exudynRevisionLog2026c.md#rg6-8-10)

#### **CLOSED_RG6.8.12** Measure what the cache of the split 6-node triangles saves

CLOSED 2026-10-20 (#3052; maintainer: graphicsCurvedShapes with higher resolution and finer tiling looks equally fast
with and without the cache - remove the cache and the switch): the OpenGL renderer splits the 6-node triangles in
every frame, into buffers of the render thread. [log](exudynRevisionLog2026c.md#rg6-8-12-done)

### **CLOSED_RG6.11** Draw textures from numpy arrays in triangle lists

CLOSED 2026-10-18 (maintainer): sub-steps RG6.11.1 to .10 done.

#2155 (a texture from an RGB/RGBA array with a reference number), #2154 (triangle lists with that number and texture
coordinates); with the rendering revision.

#### **CLOSED_RG6.11.1** Proposal: global textures by name, referenced by the triangle lists

CLOSED 2026-10-18, decided with additions: the interpretation an enumeration type, flags beside it following OpenGL, a
way for 6-node triangles, graphics.Quad and graphics.Cylinder and projections, openGL.showTextures, the example with
graphics.Quad; the sub-steps below. [log](exudynRevisionLog2026c.md#rg6-11-1)

#### **CLOSED_RG6.11.2** The texture store, the Python functions and the enumeration types TextureInterpretation and TextureFlags

CLOSED 2026-10-18 (#2155, #3029): `TextureStore` (src/Graphics/TextureStore.h), one for the module;
`SC.renderer.AddTexture(name, image, interpretation, flags)`, `RemoveTexture`, `GetTextureNames`;
`exu.TextureInterpretation` (Grey, RGB, RGBA, RGBAMask), `exu.TextureFlags` (Nearest, Clamp, Replace) as a list;
textureTest.py. [log](exudynRevisionLog2026c.md#rg6-11-2)

#### **CLOSED_RG6.11.3** The texture and its coordinates in TriangleList, the textured triangles of GraphicsData, 6-node triangles

CLOSED 2026-10-18 (#2154, #3030): `'texture'` and `'textureCoordinates'` in a TriangleList, `GLTexturedTriangle` in an
array of its own in GraphicsData and BodyGraphicsData; textured 6-node triangles become four flat ones when read; moved
with the bodies, contour colors instead of the texture; returned by the graphics data of an object and by
`GetGraphicsData()['texturedTriangles']`; the raytracer draws them with the colors of their points until RG6.11.5.
[log](exudynRevisionLog2026c.md#rg6-11-2)

#### **CLOSED_RG6.11.4** Draw the textured triangles with OpenGL, and switch textures off with openGL.showTextures

CLOSED 2026-10-18 (#3032): uploaded in the render thread when their version changes, bound when the texture changes from
one triangle to the next; modulate or replace, alpha test for RGBAMask; not in highlight, selection or edge mode; shadows;
`openGL.showTextures`. Not seen on a screen by Claude (no window may open). [log](exudynRevisionLog2026c.md#rg6-11-2)

#### **CLOSED_RG6.11.5** Sample the textures in the raytracer

CLOSED 2026-10-18 (#3034): `Texture::Sample` as OpenGL samples (pixel centers, nearest or linear, repeat or clamp); the
raytracer keeps the textured triangles with their coordinates and a copy of their textures, multiplies or replaces the
color at the hit, multiplies the alpha of RGBA and lets the ray pass where the mask of RGBAMask is below 0.5, also for
shadows; `openGL.showTextures` applies. Maintainer 2026-10-18: OpenGL drawing and the ruler checked on the screen.
[log](exudynRevisionLog2026c.md#rg6-11-5)

#### **CLOSED_RG6.11.6** Texture coordinates for graphics.Quad and graphics.Cylinder, and by projection for any TriangleList

CLOSED 2026-10-18 (#3031): `graphics.Quad(..., texture, textureTiles)`, `graphics.Cylinder(..., texture, textureTiles)`,
`graphics.ProjectTexture` (planar, box, cylindrical, spherical); Transform, Move, InvertTriangles and MergeTriangleLists
keep the texture, a list merged with one without has nan coordinates there, drawn without texture.
[log](exudynRevisionLog2026c.md#rg6-11-5)

#### **CLOSED_RG6.11.7** An example: an image on graphics.Quad, a checkerboard by texture

CLOSED 2026-10-18 (#3033; maintainer: a wooden floor and a cylinder with a pattern painted by sin/cos, raytracer
settings to render nicely; an example, not a test): texturesExample.py. [log](exudynRevisionLog2026c.md#rg6-11-7)

#### **CLOSED_RG6.11.8** Load images with graphics.ImageFromFile, and a test with a real texture image

CLOSED 2026-10-18 (#3035): `graphics.ImageFromFile` with Pillow, else matplotlib; `python/Examples/testData/hardwood_small.jpg`
(maintainer: hardwood.jpg of OpenGameArt, of which it is a smaller copy, is CC0), read by textureGraphicsTest.py and
the example. [log](exudynRevisionLog2026c.md#rg6-11-7)

#### **CLOSED_RG6.11.9** graphics.CheckerBoard with a texture generated on the fly, useTexture=True

CLOSED 2026-10-18 (#3036, maintainer 2026-10-18): a 2x2 texture of the two colors, named `exudyn.checkerBoard.` and the
colors, added through the internal `exudyn._compiledModule._AddTexture`, on one quad; colors encoding a material and
`useTexture=False` give the triangles. [log](exudynRevisionLog2026c.md#rg6-11-5)

#### **CLOSED_RG6.11.10** The bit enumeration types combine with | in Python; TextureFlags as one value

CLOSED 2026-10-18 (#3037; maintainer 2026-10-18: TextureFlags like the other enums, | for the enumerations of bits):
`|` and `&` for OutputVariableType, NodeType, MarkerType, CrossSectionType, LinearSolverType and TextureFlags, giving
an int; `SC.renderer.AddTexture(..., flags=exu.TextureFlags.Nearest | exu.TextureFlags.Clamp)`, default 0, unknown bits
refused; no list. [log](exudynRevisionLog2026c.md#rg6-11-10)

### **CLOSED_RG6.12** Add a ruler to the renderer and orient imported triangles consistently

#2244 (a ruler for views parallel to x, y, z), #2281 (the normals of imported geometry all outward).

#### **CLOSED_RG6.12.1** Draw a ruler with the overlay in orthographic views

CLOSED 2026-10-18 (#2244; maintainer: also in rotated views, but only with perspective 0; key F5 instead of F4): scales
at the bottom and the left border, ticks at 1, 2 or 5 times a power of 10 at least 80 pixels apart, labels with the
coordinates of an axis-aligned view or the distance from the end; `window.showRuler`, key F5; the raytracer shows it.
#2281 (outward normals) stays in RG6.12. [log](exudynRevisionLog2026c.md#rg6-12-1)

#### **CLOSED_RG6.12.2** Orient the triangles of imported geometry consistently and outward, on request

CLOSED 2026-10-18 (#2281; maintainer: as described, in particular as an option of the STL import):
`graphics.OrientTriangles`, `graphics.CheckTriangleOrientation`, `orientTriangles=True` in FromSTLfile,
FromSTLfileASCII and FromPointsAndTrigs; orientTrianglesTest.py. [log](exudynRevisionLog2026c.md#rg6-12-2)
### **CLOSED_RG6.18** Show prescribed motions in the SolutionViewer and fix its space key

Maintainer 2026-10-10. CLOSED 2026-10-10.

#### **CLOSED_RG6.18.1** Call the PreStepUserFunction in the SolutionViewer before a step is drawn

CLOSED 2026-10-10 (#2930): `callPreStepUserFunction` (False by default), example `solutionViewerPreStepUserFunction.py`; to be checked on screen by the maintainer.

#### **CLOSED_RG6.18.2** Start and stop the SolutionViewer with the space key on every platform

CLOSED 2026-10-10 (#2931): the space key starts in Continuous run and stops in Static; works on macOS (maintainer, 2026-10-16).

#### **CLOSED_RG6.18.3** Switch a running SolutionViewer from Static to Continuous run with the first space key

CLOSED 2026-10-10 (#2940): running in Static or One cycle, space switches to Continuous run and keeps running; the Run button's own space binding ends with 'break'; to be checked on screen.

#### **CLOSED_RG6.18.4** Read a solution file with the time column only, for a model without coordinates

CLOSED 2026-10-10 (#2950): `LoadSolutionFile` always returns a matrix; test model `solutionFileWithoutCoordinatesTest.py`. [log](exudynRevisionLog2026c.md#rg6-18-4)

#### **CLOSED_RG6.18.5** Open Make mp4 on the folder the frames are written to; refuse missing images

CLOSED 2026-11-10 (#3403): the dialog starts from exportImages.saveImageFileName with exudyn.config.outputDirectory (ExportedImagesLocation), as an absolute path; ConvertImages2Video raises if the first image is missing or ffmpeg fails and returns the path of the video; imagesToVideoTest.py. [log](exudynRevisionLog2026c.md#rg2-8)

### **CLOSED_RG6.19** Add an icon bar to the renderer that folds in from the right border, as alternative to the keys

#3026 (maintainer 2026-10-17).

#### **CLOSED_RG6.19.1** Proposal: compiled icons drawn into textures at startup, and one action per key and icon

CLOSED 2026-10-19 (#3026; maintainer 2026-10-19: as planned, with these icons in this order - quit; zoom all, zoom to
the selection (zoom in and out left away); views XY, YZ, XZ, isometric (CTRL: YX, ZY, ZX; SHIFT: from behind);
ruler; mouse coordinates; lines, edges, faces; global transparency; graphics update speed (cycling through the five
intervals); show/hide nodes, bodies, connectors, markers, loads, sensors and their numbers with SHIFT; a toggle shows
its state; `interactive.iconBar.scaling`): IconBar.h/.cpp - the rasterizer and 20 icons, textures
'exudyn.icon.<name>'; the bar in GlfwClientExtended.cpp; `interactive.iconBar.show`, `scaling`, `foldDistance`;
test_iconBar.py; GUI.md section *Icon bar*. [log](exudynRevisionLog2026c.md#rg6-19-1)

#### **CLOSED_RG6.19.2** Zoom to the selected item

#3027: the item selected with the mouse (`state->mouseSelectionItemID`) is shown filling the window: the bounding box
of its graphics data (items with that item ID), centered and zoomed as ZoomAll does for the scene; a key (Ctrl-A) and
an icon of the bar.

CLOSED 2026-10-18 (#3027): `RenderState::ComputeZoomToItem` (the box of the elements with the item ID, the zoom of
ZoomAll's bounding box, the scene size kept), CTRL+A in the render window, `SC.renderer.ZoomToItem(itemIndex, mbsNumber,
viewID)`; zoomToItemTest.py. The icon comes with the bar (RG6.19.1). [log](exudynRevisionLog2026c.md#rg6-19-2)

#### **CLOSED_RG6.19.3** Check the icon bar on the screen

CLOSED 2026-10-19 (#3026; maintainer: works well; the bar stays longer, zoom to a region of two clicks instead of the
selected item - a misunderstanding -, scaling 0.7 by default): done as asked. [log](exudynRevisionLog2026c.md#rg6-19-3)

#### **CLOSED_RG6.19.4** The second check on the screen: settings, SHIFT+drag, tooltips, three icons

CLOSED 2026-10-19 (#3040; maintainer: SHIFT+drag zooms to a region, CTRL+A stays; the tooltip left of the bar
without overlap, its background higher and up, scaled with the display; `view.window.showIconBar`,
`general.iconBarScaling`, `iconBarFoldDistance`, `iconBarTimeout` in ms, without deprecation; edges a meshed
rectangle, faces a cube, lines its edges; the interval of the model in the update list): done as asked.
[log](exudynRevisionLog2026c.md#rg6-19-4)

#### **CLOSED_RG6.19.5** The tooltips of the icon bar in the size of the version string

CLOSED 2026-10-19 (#3041; maintainer: the tooltips are large): `window.globalFontSize` times the small
font factor 0.75 of the version string, at the display scaling. [log](exudynRevisionLog2026c.md#rg6-19-5)

#### **CLOSED_RG6.19.6** The store windows of the settings dialog say where they store, in shorter lines

CLOSED 2026-10-19 (#3042; maintainer: 'store' becomes 'store in config.json' with a hint, the long
descriptions get line breaks): `ShowCodeLines` wraps the description at 80 characters and takes a list
of buttons with tooltips. [log](exudynRevisionLog2026c.md#rg6-19-6)

#### **CLOSED_RG6.19.7** Stored configurations CFG0 to CFG3 of the visualization settings

CLOSED 2026-10-19 (#3043; maintainer, a user request: four configurations in config.json as
`storedSettings`, the difference to the defaults, four empty ones when created; the icons switch to one,
CTRL stores; buttons → CFG0 ... in store settings; `exudyn.misc.GUI.StoreVisualizationSettings(SC,
CFG=None|0..3)`; switching gives the defaults plus the stored difference): overrideSettings
`ChangedVisualizationSettings`, `StoredSettings`, `StoreStoredSettings`, `ApplyStoredSettings`; GUI
`StoreVisualizationSettings`, `ApplyStoredVisualizationSettings`; icons config0 to config3 through
the Python queue; userSettings.md section. [log](exudynRevisionLog2026c.md#rg6-19-7)

#### **CLOSED_RG6.19.8** A shadow icon, the CFG icons as buttons, shorter hints

CLOSED 2026-10-19 (#3044; maintainer: a shadow switch 0.25 / 0; an underlay rectangle and the text CFG0 ...; the
hints of the CFG buttons about half as long): icon shadow after transparency, config0 to config3 as buttons with
CFG0 ... centered over them. [log](exudynRevisionLog2026c.md#rg6-19-8)

#### **CLOSED_RG6.19.9** The stored configurations with the model view

CLOSED 2026-10-19 (#3045; maintainer: a configuration also stores the model view; flags for settings and model view
in the GUI function; CTRL and the icon store both; store settings stores the settings into CFGx, store model view the
model view; empty parts do not override): `storedSettings` entries with 'visualizationSettings' and 'modelView'.
[log](exudynRevisionLog2026c.md#rg6-19-9)

#### **CLOSED_RG6.19.10** CFG text lower on a larger button; the bar without animation for the raytracer

CLOSED 2026-10-20 (#3050; maintainer, with a screenshot: CFG lower, the rectangle slightly larger and without border;
with the raytracer the bar shows at once): done as asked. [log](exudynRevisionLog2026c.md#rg6-19-10)

#### **CLOSED_RG6.19.11** An icon for the visualization settings

CLOSED 2026-10-20 (#3051): a gear wheel after the sensors, as the key V. [log](exudynRevisionLog2026c.md#rg6-19-11)

### **CLOSED_RG6.20** Add a Scope to the render window: sensors plotted over time in a region of the view, for OpenGL and the raytracer

CLOSED 2026-11-04 (#3237, #3239, #3248, #3249): the scopes of the render window with their static graphics, the locks of the sensor data and of the system, the legend and the settings dialog; sub-steps .1-.11.

#### **CLOSED_RG6.20.1** Decide the open questions of the Scope

CLOSED 2026-11-04 (maintainer): three fixed scopes per view in view.window.scope0..2; the sensors as n x 5 integers [sensorY, componentY, sensorX, componentX, mbsNumber] or n x 2; xRange dropped; 16 colors x solid/dotted/dashed close to PlotLineCode; no key, the icon and the settings, with an automatic mode for the first three sensors of mbs 0; the component names in C++; a lock of the stored sensor data instead of reading it unlocked; Reset while the renderer runs checked (#3239); the extras later on SC.renderer; axesColor [0.1, 0.1, 0.1, 1]; the message once per run, 30 s in the window. Design section 2. [log](exudynRevisionLog2026c.md#rg6-20-1)

#### **CLOSED_RG6.20.2** VSettingsScope and the settings types Float2 and MatrixI in the definitions and the generator

CLOSED 2026-11-04 (#3237): VSettingsScope, window.showScopes and scope0..2; the settings types Float2 and MatrixI in the generator and the conversions. [log](exudynRevisionLog2026c.md#rg6-20-1)

#### **CLOSED_RG6.20.3** ScopePlot: the data up to the visualization time, the decimation, the axes, ticks, grid, legend - one list of 2D primitives

CLOSED 2026-11-04 (#3237): src/Graphics/ScopePlot.h/.cpp - an ordered list of primitives in pixels; decimation by the minimum and maximum per bin; ticks with at least two in the range. [log](exudynRevisionLog2026c.md#rg6-20-1)

#### **CLOSED_RG6.20.4** The Scope in OpenGL, drawn before the image is saved; the icon, showScopes, the automatic mode and the message

CLOSED 2026-11-04 (#3237): GlfwRenderer::RenderScopes before SaveImage; the icon; the automatic mode; the message once per start. The OpenGL drawing is not seen yet (no window opened). [log](exudynRevisionLog2026c.md#rg6-20-1)

#### **CLOSED_RG6.20.5** The Scope in the raytracer: the same primitives drawn into its image

CLOSED 2026-11-04 (#3237): Raytracer::DrawScopes; lines shorter than a pixel drawn one pixel long. [log](exudynRevisionLog2026c.md#rg6-20-1)

#### **CLOSED_RG6.20.6** A test model, an example and the documentation of the Scope

CLOSED 2026-11-04 (#3237): scopeTest.py on the raytracer image; the GUI chapter, section Scopes; revisions.md. [log](exudynRevisionLog2026c.md#rg6-20-1)

#### **CLOSED_RG6.20.7** Later: lines, texts and points in plot coordinates as Python lists on SC.renderer

CLOSED 2026-11-04 (#3237): maintainer's decisions (polylines, outside the automatic range, named lines in the legend, one list with view and scope per item, SC.renderer.scopes); RendererScopes.SetGraphics/AddGraphics/GetGraphics/ClearGraphics with checked dicts of the types Line, Text and Point, stored in C++ under a lock, drawn by ScopePlot behind or in front of the sensor lines and clipped to the plot. scopeTest.py, scopeExample.py, the GUI chapter. [log](exudynRevisionLog2026c.md#rg6-20-7)

#### **CLOSED_RG6.20.8** A lock of the stored sensor data, for the solver, the traces, the Scope and Python

CLOSED 2026-11-04 (#3237): CSensor::LockInternalStorage, taken by the solver, the traces, ScopePlot and MainSensor::GetInternalStorage. [log](exudynRevisionLog2026c.md#rg6-20-1)

#### **CLOSED_RG6.20.9** mbs.Reset() and item changes while the renderer runs

CLOSED 2026-11-04 (#3239): a lock of the items per system (PostProcessData::accessSystem, SystemAccessGuard), taken by the main thread in Reset, the add, delete and modify functions, Assemble and the visualization parameters, and by the render thread in the graphics update, the traces and the scopes; the main thread computes the requested user function drawings while it waits. rendererItemChangesTest.py; with the renderer to be run directly once. [log](exudynRevisionLog2026c.md#rg6-20-9)

#### **CLOSED_RG6.20.10** The legend with the sensor name and the component, a lighter background, the sensors setting with an example

CLOSED 2026-11-04 (#3248): maintainer: the legend writes the sensor name and the component, m0.Pos-X, and m0.Pos-Y over m0.Pos-X; backgroundColor [0.95, 0.95, 1, 0.9]; the description of sensors with an example; scopeExample.py with sensor names as m0.Pos. [log](exudynRevisionLog2026c.md#rg6-20-10)

#### **CLOSED_RG6.20.11** The settings dialog: a list or matrix the setting refuses is refused with a message, not an exception

CLOSED 2026-11-04 (#3249): CheckType checks lists and matrices by their elements and rows; the dialog puts back what the settings refuse and shows the message with the description of the setting. test_guiValues.py. [log](exudynRevisionLog2026c.md#rg6-20-11)

#### **CLOSED_RG6.20.12** The look of all scopes in sensors.scopes with a font size factor; location as [[xmin, ymin], [xmax, ymax]]; minMaxX and minMaxY

CLOSED 2026-11-04 (#3251): VSettingsScopes at sensors.scopes (colors, lineWidth, fontSizeFactor relative to the globalFontSize of the view); per scope location (the settings type StdArray22F), minMaxX, minMaxY. [log](exudynRevisionLog2026c.md#rg6-20-12)

#### **CLOSED_RG6.20.13** xResolution 1, the values of a plot over another sensor, the default scopes a third of the height; the design note as internals page

CLOSED 2026-11-05 (#3252): maintainer's adjustments after testing; docs/dev/internals/scope.md with the current state replaces the design note. [log](exudynRevisionLog2026c.md#rg6-20-13)

### **CLOSED_RG6.21** Show the icon bar for some seconds when the render window opens

CLOSED 2026-11-10 (#3396; maintainer 2026-11-09): visualizationSettings.general.iconBarStartTime, 5000 ms by default; not in saved or raytraced images. [log](exudynRevisionLog2026c.md#rg6-21)

### **CLOSED_RG6.22** Buttons and sliders in the render window, with one Python callback

Maintainer 2026-11-09: buttons and sliders with labels directly in the render window, like the icon bar, instead of a tkinter dialog. This would also simplify the interactive robot model of RG19.16. Each has transparency, a centered text, a font size and a location `[[x0, y0], [x1, y1]]` relative to the window, so that it scales when the window is resized. All of them call one Python callback, like the key press function, with the ID of the element and its state as a Vector3D (`state = data[0]`), so that the interface can grow.

**Recommendation (to be decided before the implementation):**
- **An API of the renderer, not visualization settings.** The settings hold settings, and the elements change at run time. The calls would be `SC.renderer.AddButton(...)` and `AddSlider(...)`, each returning its ID; `SetControlState(id, data)` and `GetControlState(id)`; `DeleteControl(id)` and `ClearControls()`; and `SetControlUserFunction(f)` with `f(id, data)`. Each element is also its dict, with `type`, `location`, `text`, `fontSize`, `color`, `backgroundColor` (alpha = transparency), and for a slider `minMax`, `value` and `format` (the value in the label, e.g. `'q1 = {:.2f}'`); a button is either `push` or `toggle`. The elements go into `SC.renderer.GetDictionary`/`SetDictionary`.
- **Location** as for the scopes: `[[x0, y0], [x1, y1]]` relative to the window from the top left corner (`StdArray22F`); the font size scales with the display scaling.
- **The mouse**: the icon bar first, then the elements, then the scopes and the view, so that a click on an element never rotates the model. A slider is dragged with the left button or changed by the mouse wheel, and a button acts on release.
- **The callback** follows the path of the key press function (the renderer thread queues the event, the main thread calls the function). `data = [state, 0, 0]`: 0/1 for a button (a push button sends 1 on release), the value for a slider; the two other components are reserved.
- **In images:** they are drawn after the frame is saved, as the icon bar, so they are not in saved or raytraced images; `general.iconBarAndControlsInImages` (default False, maintainer 2026-11-10) puts them and the icon bar into the images; the scopes have their own switch.
- **Python helper:** a small class in `exudyn.interactive` that maps IDs to Python functions, so that a model writes `controls.Slider('q1', ..., function=...)`; the robot model of RG19.16 is its first user.

Sub-steps when decided: (1) the element list, drawing and mouse in C++, (2) the Python API, callback and dictionary, with a test of the API without a window, (3) the helper class and RG19.16 on it, (4) the documentation in the GUI chapter.

CLOSED 2026-11-10 (#3400 resolved; maintainer 2026-11-10: decided with the corrections above): RendererControls.h, the drawing and the mouse in GlfwClientExtended.cpp, the queue in rendererPythonInterface.cpp, SC.renderer.AddButton ... SetControlUserFunction, GetDictionary 'controls', general.iconBarAndControlsInImages, exudyn.interactive.WindowControls, rendererControlsTest.py, renderWindowControls.py, GUI.md; RG19.16 stays its own step. [log](exudynRevisionLog2026c.md#rg6-22)

#### **CLOSED_RG6.22.1** WindowControls: the column starts below the texts of the renderer, top= sets it

CLOSED 2026-11-10 (#3402; maintainer 2026-11-10): the column of the elements without location starts at 0.25 of the window height, top= sets it; renderWindowControls.py uses top=0.3. [log](exudynRevisionLog2026c.md#rg19-16)

### **CLOSED_RG6.23** Zoom and drag of the scopes while the simulation is idle

Maintainer 2026-11-09: while the simulation is idle (paused or stopped), the mouse zooms and drags the lines of a scope it is over. A double click, or the simulation continuing, resets the view to the stored one. The switching probably belongs to the render state, like the other mouse interactions.

**Recommendation (to be decided before the implementation):**
- **Idle** means: no solver is running, or the solver is paused (SPACE), or the solution viewer's animation is paused. The renderer reads this from the flags it already has for the pause and the running simulation; there is no new setting.
- **Interaction** while the mouse is over a scope region: the wheel zooms about the cursor, with SHIFT only x and with CTRL only y; dragging with the left button moves the lines; a double click resets. Outside the scopes, or while running, the mouse does what it does now.
- **Where the view is kept**: in the render state of the view, per scope, as an override of the ranges (`[xmin, xmax, ymin, ymax]`, empty = none). It is not in `VSettingsScope.minMaxX/minMaxY`, so that the stored settings stay what the user wrote. `ScopePlot::AddScope` takes the override in place of its ranges (section 2 of docs/dev/internals/scope.md); OpenGL and the raytracer draw the same.
- **Reset**: when the simulation runs again (the next time step), with a double click, and when the settings of the scope change.
- The tick labels follow the zoomed range, as they follow the ranges now.

Sub-steps when decided: (1) the idle flag and the override in the render state, ScopePlot with the override, (2) the mouse handling with its priority after the icon bar and the controls of the step on buttons and sliders, (3) the user documentation (GUI chapter, scopes) and an interactive example.

CLOSED 2026-11-10 (#3401 resolved): idle = paused or no new state for 0.3 s, a new state resets; RenderState::scopeViews with the override and the last drawn ranges and plot areas; wheel, SHIFT, CTRL, drag and double click; GUI.md and the mouse table. [log](exudynRevisionLog2026c.md#rg6-22)

### **CLOSED_RG6.24** Screw threads and hexagon prisms in exudyn.graphics, for the helical joint

#3425 (maintainer 2026-11-11: a visualization of screws for the helical joint, similar to `SolidOfRevolution`: single- and multi-start threads with a profile normalized to the pitch, named profiles, run-outs into a cylinder, shaft contours before and after, internal threads, hexagonal heads; the recommendation and the questions first, the implementation after the maintainer checked them). The recommendation, the questions and the decisions: [log](exudynRevisionLog2026c.md#rg6-24).

CLOSED 2026-11-11 (#3425): ScrewThread, HexagonPrism, Bolt, Nut in exudyn.graphics, MetricThread in exudyn.machines, test model screwGraphicsTest.py. [log](exudynRevisionLog2026c.md#rg6-24)

#### **CLOSED_RG6.24.1** graphics.ScrewThread: external and internal threads, the named profiles, multi-start, run-out and chamfer

#3425.

CLOSED 2026-11-11 (#3425): graphics.ScrewThread - the helical sweep of the profile on a grid of the angle and the helical coordinate, sharp at the corners of the profile, the depth bounded by chamfers, run-outs and cut ends; external and internal (the same surface, the material outside), multi-start, left-handed; contours before and after as solids of revolution. [log](exudynRevisionLog2026c.md#rg6-24)

#### **CLOSED_RG6.24.2** graphics.HexagonPrism, graphics.Bolt and graphics.Nut

#3425.

CLOSED 2026-11-11 (#3425): HexagonPrism with an optional bore; Bolt (head, shank, thread with run-out and chamfer; length 0 only the head) and Nut (hexagon and countersunk internal thread with a clearance). [log](exudynRevisionLog2026c.md#rg6-24)

#### **CLOSED_RG6.24.3** exudyn.machines.MetricThread: ISO metric coarse threads M2 to M60 with the hexagon sizes

#3425.

CLOSED 2026-11-11 (#3425): machines.MetricThread and MetricThreadSizes, M2 to M60 (26 sizes), pitch, depth, minor diameter, width across flats, head and nut height in metres. [log](exudynRevisionLog2026c.md#rg6-24)

#### **CLOSED_RG6.24.4** A test model of the screw graphics and an example of a bolt and a nut on ObjectJointHelicalZ

#3425.

CLOSED 2026-11-11 (#3425): test model screwGraphicsTest.py - the table, 14 graphics cases (radii, bounding boxes, orientation), 7 refusals, and a nut running down an M10 bolt on ObjectJointHelicalZ against the analytic solution (1.2e-5, the integration error of second order); it is the example when run alone. [log](exudynRevisionLog2026c.md#rg6-24)

#### **CLOSED_RG6.24.5** Generate the reference manual page of exudyn.machines

#3429. CLOSED 2026-11-11 (#3429): machines.py parsed by the generator of the utility pages; the docstrings of the involute with \tan in one backslash. [log](exudynRevisionLog2026c.md#rg6-24-5)

### **CLOSED_RG6.25** Hide the graphics of chosen systems in a view: view[0-3].scene.hideMbs

#3442. Requested by the maintainer 2026-11-11: different things in different views; first the evaluation whether this is problematic or inefficient for the renderer.

Evaluation (2026-11-11, from the code): no problem and no cost. Each system has its own GraphicsData (its VisualizationSystem), and the renderer's graphicsDataList holds one pointer per system, appended in the order of SC.AddSystem (VisualizationSystemContainer::Append), so its index is the number of the mbs. Nothing is collected per view: all views draw the same list in GlfwRenderer::RenderGraphicsData(viewID), one loop over the systems. Hiding is a test per system and view in that loop - no filtering when the graphics are collected, no copy, and a hidden system even saves drawing time. Inside the same loop are the faces, edges, lines, points, texts and spheres, the shadow volumes (DrawTrianglesWithShadow per GraphicsData) and the picking with the mouse (selection mode), so they follow at once. Outside it, and to be filtered alike for a consistent view: zoom all and zoom to an item (RenderState::ComputeMaxSceneSize and ComputeZoomToItem over the list), the sensor traces (Raytracer::SensorTraceLines over all systems; a trace belongs to the system of its sensor) and the raytracer of the view (Raytracer::SoftwareRenderer(viewID), which builds its scene from GetGraphicsDataList()). Shared by all systems and not affected: the scopes, the contour color bar, the lights, the world basis.

Recommendation: a member hideMbs of VSettingsScene - so view0.scene.hideMbs ... view3.scene.hideMbs - of type TArrayIndex(size=-1) with the default [] (the type is used in the visualization settings already); a list of system numbers rather than of MainSystems, as the settings are plain data; numbers beyond the systems are ignored. One helper IsHidden(viewID, systemIndex) used in the five places above. A test model with two systems and hideMbs in view 1, checked by the raytracer images of view 0 and view 1 (no window) or by the graphics data the raytracer receives.

CLOSED 2026-11-11 (#3442): view[0-3].scene.hideMbs (TArrayIndex, default []); SystemHiddenInView(viewID, system, settings) in GlfwRenderer::RenderGraphicsData (faces, edges, lines, points, texts, shadows, picking), RenderState::ComputeMaxSceneSize/ComputeZoomToItem (GraphicsData::ComputeMaxScene with the hidden systems), Raytracer::SensorTraceLines (viewID) and Raytracer::SoftwareRenderer (triangles, lines, texts); test model viewHideMbsTest.py with raytracer images against containers holding only the shown systems. [log](exudynRevisionLog2026c.md#rg5-9-9)

### **CLOSED_RG6.26** Raytracer: the cost of shadows and soft shadows, and the options to reduce it

#3460. Maintainer 2026-11-12: the raytracer got faster, but lightRadius variations are handled very inefficiently, possibly other things as well; better options, in particular for shadows - analyze first, the analysis and the suggestions in a design file raytracerImprovements.md. The proposed sub-steps are in its section 5, for the maintainer to choose.

Maintainer 2026-11-12: the proposed speedup is very good, into the plan (RG6.26.2-RG6.26.12); the three correctness points as issues and steps (RG6.26.13-RG6.26.15); blurred reflections if doable during the improvements (RG6.26.16); start with the first steps.

CLOSED 2026-11-13 (#3460, #3468-#3477, #3486): the benchmark scene 0.151 -> 0.091 s at the settings of the test model (N = 13, S = 3), soft shadows without the bands of the fixed spiral and without bleeding across silhouettes, the three correctness points, blurred reflections; raytracerImprovements.md section 6. [log](exudynRevisionLog2026c.md#rg6-26-12)

#### **CLOSED_RG6.26.1** Analysis: how shadows are computed, measurements, inefficiencies, options

#3460. CLOSED 2026-11-12: docs/dev/design/raytracerImprovements.md - per-pixel soft shadow 0.0206 s per sample (1200 x 1000, 32 threads; 13 samples 0.355 s against 0.106 s for a hard shadow), the low-resolution precomputation 1/9 of that but with about 30 ms serial smoothing and upsampling; the precomputation also runs without a light radius (+24 %); proposed order: bitwise improvements (parallel copy-free filtering, separate hit test and shading, mailboxing, ray length), precomputation only with a light radius, adaptive penumbra sampling, stratified samples, occluder cache, flat grid; three correctness points (absolute shadow-ray offset, transparent objects cast full shadows, no soft shadows for directional lights).

[log](exudynRevisionLog2026c.md#rg6-26-1)

#### **CLOSED_RG6.26.2** A benchmark scene for the raytracer: timings and the difference to a reference with 240 samples

#3468. raytracerImprovements.md section 5.1: the scene of raytracerNOGLFWtest.py with the bodies placed and an oblique light, as a script under python/PerformanceModels; the measure for the following steps.

CLOSED 2026-11-12 (#3468): bitwise (MD5 of the benchmark images); see raytracerImprovements.md section 6. [log](exudynRevisionLog2026c.md#rg6-26-2)

#### **CLOSED_RG6.26.3** The smoothing and upsampling of the precomputed shadow in parallel rows, without full copies

#3468. I1: ping-pong buffers instead of copying the image twice per pass, the rows by RaytracerParallelFor, one channel per shadowed light; bitwise.

CLOSED 2026-11-12 (#3468): bitwise (MD5 of the benchmark images); see raytracerImprovements.md section 6. [log](exudynRevisionLog2026c.md#rg6-26-2)

#### **CLOSED_RG6.26.4** Precompute shadows at reduced resolution only if a light casts soft shadows

#3469. I2: today the pass also runs without a light radius (+24 %); changes the images of such configurations (a hard shadow at full resolution instead of a blurred one).

CLOSED 2026-11-12 (#3469): only with a soft-shadow light; lightRadius 0 gives the hard shadow at full resolution (0.115 -> 0.088 s). [log](exudynRevisionLog2026c.md#rg6-26-2)

#### **CLOSED_RG6.26.5** The triangle test split into geometry and the shading of the closest hit; the light terms once per image

#3468. I3, I7: t, u, v for every candidate, normal, colour and material only for the closest hit (and the texture mask); light position and disk offsets once per image and light; bitwise.

CLOSED 2026-11-12 (#3468): bitwise (MD5 of the benchmark images); see raytracerImprovements.md section 6. [log](exudynRevisionLog2026c.md#rg6-26-2)

#### **CLOSED_RG6.26.6** Mailboxing, the traversal limited by the ray length, an exact closest-hit cut-off

#3468. I5, I6: a triangle in several bins tested once per ray; a shadow ray stops at the light; the cut-off by min(tMax) instead of a bin box; bitwise.

CLOSED 2026-11-12 (#3468): bitwise (MD5 of the benchmark images); see raytracerImprovements.md section 6. [log](exudynRevisionLog2026c.md#rg6-26-2)

#### **CLOSED_RG6.26.7** A last-occluder cache per thread and light for shadow rays

O6: the triangle that blocked the previous shadow ray tested first; umbra samples cost one test.

CLOSED 2026-11-12 (#3474): bitwise; 0 to -5 % in the benchmark scene (far less than estimated: its triangles fit the cache, most shadow rays are lit); raytracerImprovements.md section 6.1. [log](exudynRevisionLog2026c.md#rg6-26-7)

#### **CLOSED_RG6.26.8** A flat (CSR) grid and a compact triangle array for the traversal

O2, I4: the bins as one index array with offsets, the triangle points in 36-48 bytes; GLTriangle only for the shading; bitwise if the order of the tests is kept.

CLOSED 2026-11-12 (#3474): bitwise; 0 to -5 % in the benchmark scene (far less than estimated: its triangles fit the cache, most shadow rays are lit); raytracerImprovements.md section 6.1. [log](exudynRevisionLog2026c.md#rg6-26-7)

#### **CLOSED_RG6.26.9** Stratified disk samples with a rotation per pixel

O4: concentric or Fibonacci points on the light disk, rotated per pixel by a hash: uncorrelated noise instead of bands, the same quality with about half the samples; changes the image.

CLOSED 2026-11-12 (#3470-#3472, #3475-#3477, one reference update): raytracerImprovements.md section 6.2. [log](exudynRevisionLog2026c.md#rg6-26-9)

#### **CLOSED_RG6.26.10** Adaptive penumbra sampling

O3: k samples first, the rest only where they disagree; the low-resolution pass refined at full resolution only in the penumbra; the main fix for lightRadiusVariations; changes the image.

CLOSED 2026-11-12 (#3470-#3472, #3475-#3477, one reference update): raytracerImprovements.md section 6.2. [log](exudynRevisionLog2026c.md#rg6-26-9)

#### **CLOSED_RG6.26.11** Depth- and normal-guided filtering and upsampling of the shadow term

O5: no shadow bleeding across silhouettes, smaller sample counts; the reference value of raytracerNOGLFWtest.py updated once for the image-changing steps.

CLOSED 2026-11-12 (#3470-#3472, #3475-#3477, one reference update): raytracerImprovements.md section 6.2. [log](exudynRevisionLog2026c.md#rg6-26-9)

#### **CLOSED_RG6.26.12** Optional: shadow rays of secondary hits by their weight; a BVH evaluated on large user scenes

O10 (a setting keeps today's behaviour), O7 only if a user scene shows the grid as the limit.

CLOSED 2026-11-13 (#3486): raytracer.advanced.minimumShadowWeight (default 0: the images unchanged); blurred reflections -29 % at 0.2, sharp ones -3 %; probe rays for blurred reflections measured and not kept (-10 % at more error than 16 plain rays); O7 not evaluated, no user scene known in which the grid is the limit. raytracerImprovements.md section 6.4. [log](exudynRevisionLog2026c.md#rg6-26-12)

#### **CLOSED_RG6.26.13** The offset of the shadow ray relative to the scene size

#3470: the absolute 0.01 gives light leaks in small and acne in large scenes.

CLOSED 2026-11-12 (#3470-#3472, #3475-#3477, one reference update): raytracerImprovements.md section 6.2. [log](exudynRevisionLog2026c.md#rg6-26-9)

#### **CLOSED_RG6.26.14** Transparent objects cast a partial shadow

#3471: the light reduced by the transparency of the objects up to the light, instead of a full shadow.

CLOSED 2026-11-12 (#3470-#3472, #3475-#3477, one reference update): raytracerImprovements.md section 6.2. [log](exudynRevisionLog2026c.md#rg6-26-9)

#### **CLOSED_RG6.26.15** Soft shadows for directional lights

#3472: an angular radius of the light, sampled as for point lights.

CLOSED 2026-11-12 (#3470-#3472, #3475-#3477, one reference update): raytracerImprovements.md section 6.2. [log](exudynRevisionLog2026c.md#rg6-26-9)

#### **CLOSED_RG6.26.16** Blurred (glossy) reflections: a roughness per material, a number of reflection rays, a switch

#3473. Maintainer 2026-11-12: reflections are sharp; blur them as usual for such surfaces, with a parameter and a flag to turn it off, as it costs; during the improvements, with the samples of the soft shadows.

CLOSED 2026-11-13 (#3473): material.roughness, raytracer.reflectionSamples; test model raytracerGlossyReflectionTest.py; raytracerImprovements.md section 6.3. [log](exudynRevisionLog2026c.md#rg6-26-16)

### **CLOSED_RG6.27** Revise the raytracer documentation: the settings, the manual section and the materials

#3488. Maintainer 2026-11-13: the descriptions of the shadow and reflection settings adjusted; all raytracer settings revised together with the overall raytracer description in the docs; the material properties in the raytracer section, with cross-references to the visualizationSettings. Measured first (benchmark scene, 13 light samples): shadowScalingFactor 3 / shadowSmoothingSteps 3 stay the defaults (2/3: 10 % closer to the reference at +20 % time); at shadowScalingFactor 1 and raytracer.multiSampling 1 there is no shadow map, so smoothing has no effect and the per-pixel samples are noisy at twice the time; reflectionSamples 8 stays (2 rays give the most grain, 2-3 suffice for roughness up to 0.02 or with multiSampling 2).

CLOSED 2026-11-13 (#3488): the defaults measured and kept; the class descriptions and 38 descriptions of the raytracer settings and materials; the Raytracing section of introductionAdvanced.md rewritten with usage, cost and materials, cross-referenced. [log](exudynRevisionLog2026c.md#rg6-27)

### **CLOSED_RG6.28** GraphicsMaterialList reads the predefined materials from the visualization settings

#3490. Found in RG6.27: SC.renderer.materials keeps a copy of raytracer.material0-9, refreshed only when the raytracer draws; Get after a change of the settings returns the old values, and Set writes them back. Get, GetDict, [] and GetDictionary read the first ten from the settings; a test model of both ways.

CLOSED 2026-11-13 (#3490): CopyFromVisSettings before every access and Set; roughness in GetDict, Set with a dict and the renderer's dictionary; rendererMaterialsTest.py. [log](exudynRevisionLog2026c.md#rg6-28)

CLOSED 2026-11-13 (#3490): CopyFromVisSettings before every access and Set; roughness in GetDict, Set with a dict and the renderer's dictionary; rendererMaterialsTest.py. [log](exudynRevisionLog2026c.md#rg6-28)

### **CLOSED_RG6.29** Contour colors interpolated by value: the normalized contour value in the graphics data

#3539. Maintainer 2026-11-16: the renderers interpolate the RGBA contour colors, the values should be interpolated; the contour information carried in the color with a negative A, the transparency kept; the material of a contour item is lost already today, as A is set to -2 during the normalization. Decided: R = s (normalized value, not clamped), A = -3 - alpha; the raytracer interpolates s per hit and per line pixel and looks up the color bar; OpenGL decodes per vertex (an exact OpenGL drawing by a color-bar texture is a possible follow-up); GetGraphicsData returns RGBA. The raytraced and the OpenGL image checked.

CLOSED 2026-11-16 (#3539): EXUvis::EncodeContourColor/DecodeContourColor/ContourColorBarColor; the raytracer interpolates the value of triangles and lines, OpenGL and GetGraphicsData decode per vertex; contourColorInterpolationTest.py; the raytraced image checked, OpenGL only partly (the screen was locked). [log](exudynRevisionLog2026c.md#rg6-29)

### **CLOSED_RG6.30** A minimum tiling of curved triangles with contour colors

#3540. Maintainer 2026-11-17: for contour plots a minimum tiling of the 6-node triangles - a curvedTriangleMinTiling or min(4, curvedTriangleMaxTiling) by default for contour plots - accurate, and a smaller value can still be enforced. Decided: openGL.advanced.curvedTriangleContourMinTiling, default 4, limited by curvedTriangleMaxTiling, for the 6-node triangles and quadratic lines with a contour color (#3539); 1 tiles by curvature only.

CLOSED 2026-11-17 (#3540): openGL.advanced.curvedTriangleContourMinTiling (4) in Tiling, SplitTriangle6, SplitLine3 for encoded contour colors; contourColorInterpolationTest.py with a cube of TET10. [log](exudynRevisionLog2026c.md#rg5-9-12)

### **CLOSED_RG6.31** Contour colors: the round-off at the end of the range gave the color outside the range

#3541, found in RG6.30: a cube of TET10 split 4 times per edge shows 43 white pixels inside a face, along edges of the flat triangles; one flat triangle per 6-node triangle and a CheckerBoard of 512 flat triangles show none. To find out: the intersection test at shared edges or gaps of the split.

CLOSED 2026-11-17 (#3541): not background pixels nor the search tree, but contourColorMax: the value 1 interpolated between vertices of the value 1 is 1 + 1 ulp; ContourColorBarColor takes values within 1e-5 of the ends as the ends; contourColorInterpolationTest.py. [log](exudynRevisionLog2026c.md#rg5-9-13)

### **CLOSED_RG6.32** OpenGL draws the faces without the computation info and the coordinate system

#3543, found in RG6.30 with the image of the contour quad: with showComputationInfo = False and drawCoordinateSystem = 0 the OpenGL window shows the background after the first frame; the text leaves the depth mask off, and glClear then does not clear the depth buffer.

CLOSED 2026-11-17 (#3543): depthMask starts true, and the depth mask is switched on before glClear. [log](exudynRevisionLog2026c.md#rg5-9-13)

### **CLOSED_RG6.33** Contour plot: a minimum relative range of the automatic range

#3591 (maintainer 2026-11-18): with automaticRange, a nearly constant field showed the colors of its round-off, seen in the images of RG22.1.17 and RG22.1.20. A range below minimumRelativeRange (contour.advanced, default 1e-4) times the larger of $|min|$ and $|max|$ is widened symmetrically; not below the magnitude minimumRelativeRange$^2$; 0 switches it off.

CLOSED 2026-11-18 (#3591): contour.advanced.minimumRelativeRange, the reference the larger of |min| and |max|. [log](exudynRevisionLog2026c.md#rg6-33)

### **CLOSED_RG6.34** Icon bar: a second layer of icons, and icons for the contour variable and component

Maintainer 2026-11-18: one View icon instead of the four view icons, one Display icon for lines, face edges, faces, transparency and shadow, each opening a second layer of icons to its left (no animation, as in the images); two new icons, the contour variable and its component, each with a second layer. Open questions in the chat of 2026-11-18: hover or click, the layer as a row or a column, the labels of the components, the list of variables.

Maintainer 2026-11-18, the answers: open on hover with a delay, a click on the icon repeats the last choice; a row to the left, shown only if the window is wide enough; the contour variables only the common ones - none, Position, Displacement, DisplacementLocal, Velocity, Acceleration, CurvatureLocal, ForceLocal, TorqueLocal, StressLocal, StrainLocal - with their symbols; the components by the kind of the variable, x/y/z for a vector, xx ... for a tensor, 0 for coordinates, 0 / x where it is not clear. CLOSED 2026-11-18 (#3592, #3593): 22 icons instead of 27; for the contour icons a click switches the plot off and on again with the last variable, and takes the next component.

#### **CLOSED_RG6.34.1** The second layer of icons; one View and one Display icon

#3592.

CLOSED 2026-11-18 (#3592).

#### **CLOSED_RG6.34.2** Icons for the contour variable and its component

#3593.

CLOSED 2026-11-18 (#3593).

### **CLOSED_RG6.35** Scopes: the name of the output variable drawn vertically on the left of the plot

Maintainer 2026-11-23: the scopes do not show the quantity of the vertical axis; for the known output variable types (Position, Velocity, ...) it should be drawn vertically on the left of the plot. Overlay texts are not rotated with the scene, so this is a rotation in the plane of the screen.

Proposal: (1) ScopePlot.Item of a text gets an angle of 0 or 90 degrees; ScopePlot puts yLabel rotated by 90 degrees (reading upwards) left of the tick labels, centered on the plot height, and widens the left margin by one character height instead of the line above the plot. (2) An empty yLabel is filled from the sensors of the scope: if they share one OutputVariableType, its name (Position, Velocity, Force, ...), with the component if all plot the same one ("Position y"); different types leave it empty; a given yLabel wins. (3) OpenGL draws the characters of a rotated text with their quads rotated about the start point (the glyph textures are the same); the raytracer writes the glyph bitmaps transposed into its image - only multiples of 90 degrees, which is all the scopes need. (4) The scope test checks the position and orientation of the label in the 2D primitives, and an image of the raytracer is looked at.

Decided (maintainer 2026-11-24): (1)-(3) as proposed; no setting - the label is drawn vertically whenever there is one (scope.yLabel was drawn above the plot before); the automatic label only if the quantity is unique and known, never the name of a sensor.

#3682.

CLOSED 2026-11-24: the label upwards left of the tick labels, given or the shared output variable, in OpenGL and the raytracer; scopeTest.py. [log](exudynRevisionLog2026c.md#rg6-35)

## **CLOSED_RG7** Python user items

Items whose behaviour is written in Python, and where the line runs against compiled user items (RG8).

### **CLOSED_RG7.1** Plan the Python user items: what exists, what each kind needs, the cost of a call into Python

CLOSED 2026-10-12 (#2971, maintainer 2026-10-11/12: the decisions are in the design document): [internals/userItems.md](../dev/internals/userItems.md), with the measurement script next to it. [log](exudynRevisionLog2026c.md#rg7-1)

### **CLOSED_RG7.2** Set up the common pattern of the user items and the user types

CLOSED 2026-10-12 (#2972): the pattern as ObjectUserBody built it is design 5.9 (names, arguments, returns, how C++
calls them, threads, conditional output variables); the user types are RG7.2.1. [log](exudynRevisionLog2026c.md#rg7-2)

#### **CLOSED_RG7.2.1** Add the user types and their names

CLOSED 2026-10-12 (#2989, maintainer 2026-10-12: four user types): UserType0-3 of OutputVariableType, NodeType and
MarkerType, exu.special.userTypes, ObjectUserBody.outputVariableUserFunction; test model userTypesTest.py.
[log](exudynRevisionLog2026c.md#rg7-2)

### **CLOSED_RG7.3** Add the user body as a finite element, first the user rigid body

Reopened 2026-10-15 for the review of RG7.3.4. CLOSED 2026-10-12 (#2973): ObjectUserBody (RG7.3.1) and its three examples, the rigid body, the ANCF cable and the linear
tetrahedron, each agreeing with a reference to 1e-13. [log](exudynRevisionLog2026c.md#rg7-3-2)

#### **CLOSED_RG7.3.1** Add ObjectUserBody and the user rigid body

CLOSED 2026-10-12 (#2986, maintainer 2026-10-12: go with the user rigid body): ObjectUserBody with seven user functions,
the renderer thread served by a cache; test model userRigidBodyTest.py agrees with ObjectRigidBody to 5e-14.
[log](exudynRevisionLog2026c.md#rg7-3-1)

#### **CLOSED_RG7.3.2** Write the 2D ANCF cable as a user element

CLOSED 2026-10-12 (#2987, maintainer 2026-10-12: minimal): test model userANCFCable2DTest.py, a cantilever of four
user elements against ObjectANCFCable2D. [log](exudynRevisionLog2026c.md#rg7-3-2)

#### **CLOSED_RG7.3.3** Write the linear tetrahedron as a user element

CLOSED 2026-10-12 (#2988): test model userTetrahedronTest.py, Saint Venant-Kirchhoff material, the nonlinear patch test
against the exact solution. [log](exudynRevisionLog2026c.md#rg7-3-2)

#### **CLOSED_RG7.3.4** Implement ObjectUserBody and ObjectGenericODE2 with the Exudyn conventions and one pattern

CLOSED 2026-10-17 (#2995): the review points done but (13), which waits for RG13 - members instead of static
functions, three named matrix evaluations over one helper, Exudyn vectors (`CObjectBody::GatherCoordinates`) and numpy
views at the call, `CObject::GetObjectNumber` set by Assemble, the step of numericalDifferentiation, one size check with
the user function's name, ObjectGenericODE2 without commented code, one Jacobian assembly, local coordinates for the
outputs, the MainSystem fetched in both. [log](exudynRevisionLog2026c.md#rg7-3-4)

##### **CLOSED_RG7.3.4.1** Make the assignments of the resizable and linked matrices and vectors keep their memory consistent

CLOSED 2026-10-15 (#2999, maintainer: fix first): the move assignment of MatrixBase copies when a ResizableMatrix or
LinkedDataMatrix is on either side; ResizableMatrix and ResizableVector have copy assignments that keep their own
capacity (the generated ones copied it), ResizableMatrix a move assignment with the capacity.
[log](exudynRevisionLog2026c.md#rg12-3-2)

#### **CLOSED_RG7.3.5** Solve the standard, the Python and the symbolic body of userRigidBodyTest.py one after the other

CLOSED 2026-10-17 (#3025): each in its own system with the computation time shown; 500 implicit steps: standard
0.005 s, Python user functions 0.26 s, symbolic 0.11 s. [log](exudynRevisionLog2026c.md#rg7-3-5)

### **CLOSED_RG7.4** Add user nodes with position and orientation interfaces

#2974. Design 5.2; example: a fully parametrized ANCF node and beam.

#### **CLOSED_RG7.4.1** NodeUser: a node whose position and orientation are Python user functions

CLOSED 2026-10-18 (#2974): `NodeUser(numberOfODE2Coordinates, referenceCoordinates, initialCoordinates,
initialVelocities, positionUserFunction, positionJacobianUserFunction, rotationMatrixUserFunction,
rotationJacobianUserFunction)`, the Jacobians by central differences if not given; node markers, SensorNode, loads
and connectors work on it; drawn in the main thread; userNodeTest.py against NodePoint and NodeRigidBodyRxyz.
[log](exudynRevisionLog2026c.md#rg7-4-1)

#### **CLOSED_RG7.4.2** Example: a fully parametrized ANCF beam on NodeUser and ObjectUserBody

#2974, example 3 of the design: nodes with position and three gradients (12 coordinates), the element as
ObjectUserBody, rigid markers from the gradients; compared with the analytic deflection, with convergence.

CLOSED 2026-10-19: userANCFBeam3DTest.py - NodeUser with the frame of the cross section, the element with the forces of
a St.Venant-Kirchhoff continuum by 4 x 2 x 2 Gauss points; tip force: 6.3, 1.7, 0.5 % from Timoshenko with 2, 4, 8
elements; tip torque on MarkerNodeRigid: M L/(E I) to 1e-6. [log](exudynRevisionLog2026c.md#rg7-4-2)

### **CLOSED_RG7.5** Add user markers and a user connector with access to its markers

#2975. Design 5.3, 5.4: the marker functions as Python objects per call; example: a sphere rolling on a flexible cable.

#### **CLOSED_RG7.5.1** Add ObjectConnectorUser, whose user function reads and loads its markers through ConnectorMarker objects

CLOSED 2026-10-23 (#2975; maintainer: do RG7.5): any number of markers, `exudyn.ConnectorMarker` per marker and call,
the forces through the marker Jacobians, numerical Jacobian; userConnectorTest.py with a ball on an ANCF cable.
[log](exudynRevisionLog2026c.md#rg7-5-1)

#### **CLOSED_RG7.5.2** Decide what user markers provide beyond ObjectConnectorUser and ObjectUserBody, then add them

CLOSED 2026-10-24 (#3065; maintainer: do the open RG7 steps): MarkerUser on any number of bodies, position and optional
rotation as user functions of their coordinates, so that the built-in connectors, joints, loads and sensors act at a
point of several bodies; userMarkerTest.py. [log](exudynRevisionLog2026c.md#rg7-5-2)

### **CLOSED_RG7.6** Add a user joint on two position and orientation markers

CLOSED 2026-10-24 (#2976; maintainer: do the open RG7 steps): ObjectJointUser, 1 to 6 equations of the frames of two
rigid markers, the Jacobian given or by central differences, index 3 and 2; userJointTest.py with a screw joint.
[log](exudynRevisionLog2026c.md#rg7-5-2)

### **CLOSED_RG7.7** Give SensorUserFunction itemNumbers beside sensorNumbers

CLOSED 2026-10-13 (#2977, maintainer: do it now): `itemNumbers`, given to the user function instead of sensorNumbers;
both refused at Assemble; test model sensorUserFunctionItemsTest.py. [log](exudynRevisionLog2026c.md#rg7-7)

### **CLOSED_RG7.8** Evaluate symbolic user items in parallel and in the graphics

#2978. Design 5.5. Waits for the revision of the symbolic user functions, group RG12.

#### **CLOSED_RG7.8.1** Draw the symbolic user bodies without Python

CLOSED 2026-10-24 (#2978): done by #3064 - the graphicsData of ObjectUserBody mapped by a symbolic positionUserFunction
in C++. [log](exudynRevisionLog2026c.md#rg7-5-2)

#### **CLOSED_RG7.8.2** Analyse what the parallel evaluation of symbolic user functions needs

CLOSED 2026-10-24 (#2978): the evaluation of a recording is not thread-safe - the arguments are copied into its named
variables, the flat program keeps its values in its slots, and vector and matrix nodes return references to their own
buffers; one recording serves many items. [log](exudynRevisionLog2026c.md#rg7-5-2)

#### **CLOSED_RG7.8.3** Evaluate a recording with the values of one call outside the expression nodes, then in parallel

CLOSED 2026-10-25 (#2978; maintainer: RG7.8.3, parts A and B): A as a copy of the recording per thread - its
operations, which keep their vectors and matrices, its arguments and its flat program, the numbers and variables shared
- instead of a context through about 30 classes; B the lists of CSystem from GetUserFunctions() of every item
(generated): an item whose user functions are all symbolic, and what reads it, in the parallel loops; ObjectUserBody
and NodeUser with buffers per thread; the lists follow a user function set during the simulation. 200 symbolic user
rigid bodies 0.77 -> 0.31 s with 4 threads; the test suite with 4 threads forced passes.
[log](exudynRevisionLog2026c.md#rg7-8-3)

#### **CLOSED_RG7.8.4** The multithreaded ODE2 residual takes the objects without user functions from the right list

CLOSED 2026-10-25 (#3093, found in RG7.8.3): the parallel loop of ComputeSystemODE2RHS counted the objects without user
functions but took them from the list of all; objects with user functions were computed in the threads and again in the
main thread, the last ones without were left out (symbolic: a wrong result, Python: a hang).
multithreadingUserFunctionTest.py. [log](exudynRevisionLog2026c.md#rg7-8-4)

#### **CLOSED_RG7.8.5** The parallel post-Newton step leaves connectors with Python user functions to the main thread

CLOSED 2026-10-25 (#3095, found in RG7.8.3): CSystem::PostNewtonStep ran listDiscontinuousIteration in the threads, also
a Python postNewtonStepUserFunction, which hung; the loop runs in the main thread if one of its connectors is computed
there. symbolicUserFunctionThreadsTest.py. [log](exudynRevisionLog2026c.md#rg7-8-3)

### **CLOSED_RG7.9** Document how items work, and the user items

CLOSED 2026-10-23 (#2979; maintainer: do RG7.9): the manual page docs/manual/userItems.md - the user items, their
arguments, parameters, symbolic functions, what a user body and a user connector provide, an example; how each kind of
item works is on the general pages of the item reference, which it links. [log](exudynRevisionLog2026c.md#rg7-9)

### **CLOSED_RG7.10** Draw the items that depend on Python user functions in the main thread, and detect Python calls from the render thread

CLOSED 2026-10-17 (#3003): the items that depend on user functions - an ObjectUserBody, the markers on it, the
connectors, loads and sensors on them, every load with a user function - are drawn in the main thread; a call from the
render thread is reported; no cache in ObjectUserBody. [log](exudynRevisionLog2026c.md#rg7-10)

#### **CLOSED_RG7.10.1** Delete the unused header VisualizationAccessCache.h

CLOSED 2026-10-17 (#3014): deleted with the maintainer's approval, also from the VS project; pythonUserItems.md 5.2
describes the main-thread drawing.

### **CLOSED_RG7.11** Reuse the results of the position and rotation user functions of ObjectUserBody for the same arguments

CLOSED 2026-10-18 (#3028; maintainer: make the symbolic user body faster): the last two results of each of the four
access-function user functions are kept by time, coordinates and local position; userRigidBodyTest.py, 500 steps:
Python 0.26 to 0.18 s, symbolic 0.106 to 0.068 s, results unchanged. [log](exudynRevisionLog2026c.md#rg7-11)

#### **CLOSED_RG7.11.1** Remove the result caches of ObjectUserBody and NodeUser

CLOSED 2026-10-20 (#3049; maintainer: remove them, decision D18 - values are recomputed): `UserFunctionResultCache`
and its use deleted; the user functions are called for every request again. [log](exudynRevisionLog2026c.md#rg7-11-1)

### **CLOSED_RG7.12** Give the user items parameters

#3056 (maintainer 2026-10-20): ObjectUserBody and NodeUser have no parameters; they are written into the user
functions, so that a symbolic recording holds them as constants - a user beam with different parameters per element
needs a recording per element. Proposed: a parameter vector of any length passed to the user functions, and a Python
mapping between the vector and a dict of interpretable quantities.

CLOSED 2026-10-22 (#3056, #3057, #3058): parameters, the arguments qRef, q, q_t, parameters (and q_tt), every output
variable through the outputVariableUserFunction, a constant mass matrix; the graphics mapping and the other points of
pythonUserItems.md section 5.11 are left for later.

#### **CLOSED_RG7.12.1** Evaluate the parameter vector and its mapping, and recommend

CLOSED 2026-10-21 (#3056): [internals/userItems.md](../dev/internals/userItems.md) section 5.10 - `parameters` as the
last argument of all user functions, one recording for every item of a kind, structural parameters stay Python
constants; the mapping as a Python helper `ParameterLayout` next to the user functions, not in the item. Waiting for
the decision. [log](exudynRevisionLog2026c.md#rg7-12-1)

#### **CLOSED_RG7.12.2** The interfaces that last: configurations, visualization parameters, graphics mapping, what is missing

CLOSED 2026-10-22 (#3056; maintainer's considerations of 2026-10-21): [internals/userItems.md](../dev/internals/userItems.md)
section 5.11 - `qRef` before `q` in every user function, a second vector `visualizationParameters`, graphics data in
local coordinates mapped by the positionUserFunction (later), contour colors by the C++ of the item, the gaps against
the rigid body and the beams, and what to fix before the interfaces are public. Waiting for the decisions.
[log](exudynRevisionLog2026c.md#rg7-12-2)

#### **CLOSED_RG7.12.3** qRef, q, q_t and parameters in every user function, and ParameterLayout

CLOSED 2026-10-22 (#3056; maintainer 2026-10-22: implement RG7.12 with qRef, q, q_t, parameters in every user function,
q_tt in the outputVariableUserFunction; further quantities - data, visualization parameters - through MainSystem
functions, later also for symbolic functions): `parameters` of ObjectUserBody and NodeUser, the new signatures, the
graphicsDataUserFunction with the visualization configuration, `ParameterLayout`; userParametersTest.py.
[log](exudynRevisionLog2026c.md#rg7-12-3)

#### **CLOSED_RG7.12.4** The outputVariableUserFunction for every output variable the body does not compute

CLOSED 2026-10-22 (#3057; maintainer: not only UserType0-3, IfThenElse allows as many as needed - beam outputs and
energy): 22 output variable types routed to the function, an empty result refused; userOutputVariablesTest.py.
[log](exudynRevisionLog2026c.md#rg7-12-4)

#### **CLOSED_RG7.12.5** A constant mass matrix of the user body, computed once and stored

CLOSED 2026-10-22 (#3058; maintainer: a flag and a local matrix storage as in the ANCF elements): `constantMassMatrix`,
the matrix kept in local coordinates, computed again after a change of a parameter or Assemble.
[log](exudynRevisionLog2026c.md#rg7-12-5)

#### **CLOSED_RG7.12.6** Pass the displacement coordinates as q to the user functions of ObjectUserBody and NodeUser

CLOSED 2026-10-22 (#3060; maintainer: q the displacements, as inside the C++ code, so that results compare; a symbolic
expression adds qRef easily): the C++ gathers q without the reference values; test models compute with qRef + q where
they need the total coordinates. [log](exudynRevisionLog2026c.md#rg7-12-6)

#### **CLOSED_RG7.12.7** Record symbolic user functions of items on a node with one coordinate, and measure the arguments

CLOSED 2026-10-22 (#3061): the coordinate size by np.size, as the node output is a float for one coordinate; a Python
force of ObjectUserBody costs 0.33 us per call more than one of ObjectGenericODE2, a symbolic one 0.06 us more than C++;
pythonUserItems.md 5.10/5.11 describe what is. [log](exudynRevisionLog2026c.md#rg7-12-7)

#### **CLOSED_RG7.12.8** Pass the total coordinates again, as qTotal, to the user functions of ObjectUserBody and NodeUser

CLOSED 2026-10-22 (#3062; maintainer, revising RG7.12.6: nearly all user bodies need the total coordinates, and the C++
may move to total coordinates for performance; name them qTotal, a function may write q = qTotal): the C++ of #3060
undone, the argument renamed in the definitions, the symbolic recording and all user functions of the tests.
[log](exudynRevisionLog2026c.md#rg7-12-8)

#### **CLOSED_RG7.12.9** Take the constants of the user rigid body and the user ANCF cable element from their parameters

CLOSED 2026-10-23 (#3068; maintainer: the user objects include the parameters, but do not use them): mass and inertia,
length, mass per length and stiffnesses through a ParameterLayout; results bit-equal. [log](exudynRevisionLog2026c.md#rg7-12-9)

### **CLOSED_RG7.13** Give ObjectUserBody the mass integral access, for MarkerBodyMass and LoadMassProportional

CLOSED 2026-10-23 (#3063; maintainer: do the mass-integral access): `massIntegralUserFunction` returns int(rho J_pos dV),
`centerOfMass` where the marker is drawn; userMassIntegralTest.py: a user ANCF cable and a mass point under gravity.
[log](exudynRevisionLog2026c.md#rg7-13)

### **CLOSED_RG7.14** Draw graphics data of ObjectUserBody in local coordinates, every point mapped by its positionUserFunction

CLOSED 2026-10-23 (#3064; maintainer: the graphics data list drawn using the transformation of the positionUserFunction,
with a show flag): `graphicsData` of VObjectUserBody, every point mapped, normals from the mapped triangles, switched
by `show`; userGraphicsDataTest.py. [log](exudynRevisionLog2026c.md#rg7-14)

#### **CLOSED_RG7.14.1** Draw the bodies of the user body test models with graphicsData, and show them when a model runs alone

CLOSED 2026-10-23 (#3067; maintainer: add useful graphics to the existing user body examples, run with graphics and the
SolutionViewer when not in test mode): seven test models, results unchanged. [log](exudynRevisionLog2026c.md#rg7-14-1)

### **CLOSED_RG7.15** Complete the user items after the maintainer's review: data and post-Newton of the connector, the Jacobian of the joint, the body marker

Maintainer 2026-10-25, the review of ObjectConnectorUser, ObjectJointUser and MarkerUser, and two findings in the test models.

CLOSED 2026-11-13: all points of the review done (RG7.15.1-RG7.15.9).

#### **CLOSED_RG7.15.1** Open the SolutionViewer before the solution file is switched off again in the user item test models

CLOSED 2026-10-25 (#3098): the nine user item test models open the SolutionViewer before they switch the solution file off; symbolicItemOutputTest.py reads mass instead of physicsMass. [log](exudynRevisionLog2026c.md#rg7-15-1)

#### **CLOSED_RG7.15.2** List ObjectJointUser among the joints

CLOSED 2026-10-25 (#3099): objectType Joint; its page is in the index of the joints. [log](exudynRevisionLog2026c.md#rg7-15-1)

#### **CLOSED_RG7.15.3** Make the screw joint of userJointTest.py work beyond 180 degrees

CLOSED 2026-10-25 (#3100): the constraint by atan2 jumps by 2 pi h at half a turn; written periodic, h sin(angle - x/h), with its analytic Jacobian the screw follows the analytic solution through 2.5 turns. [log](exudynRevisionLog2026c.md#rg7-15-3)

#### **CLOSED_RG7.15.4** Require the jacobianUserFunction of ObjectJointUser and check the required user functions of the user items in Assemble

CLOSED 2026-10-25 (#3101): Assemble refuses an active ObjectJointUser without jacobianUserFunction, the central differences removed; the minimum of the other user items listed in the log - the Jacobians of NodeUser, ObjectUserBody and MarkerUser by central differences under a joint are left for the decision. [log](exudynRevisionLog2026c.md#rg7-15-3)

#### **CLOSED_RG7.15.5** Give ObjectConnectorUser the data coordinates of a NodeGenericData and a postNewtonStepUserFunction, checked by a sphere-sphere contact

CLOSED 2026-10-26 (#3102): nodeNumber of a NodeGenericData, its data coordinates in the forceUserFunction, a postNewtonStepUserFunction returning (dataCoordinates, error[, recommendedStepSize]); userConnectorContactTest.py gives the rebounds of ObjectContactSphereSphere to 9e-16. [log](exudynRevisionLog2026c.md#rg7-15-5)

#### **CLOSED_RG7.15.6** Rename MarkerUser to MarkerBodyUser with a parameter markerType

CLOSED 2026-10-26 (#3103; maintainer 2026-10-26: rename, parameter of exu.MarkerType, Coordinates and the Jacobians as new steps RG7.16 and RG7.17): MarkerBodyUser, type name BodyUser, the parameter named providedMarkerType - markerType is the type name in the dictionary of every marker -, Position or Position | Orientation with the rotationMatrixUserFunction, checked at Assemble; the parameter type MarkerType of the generators; the old C++ files removed. [log](exudynRevisionLog2026c.md#rg7-15-6)

#### **CLOSED_RG7.15.7** Let ObjectUserBody go without massMatrixUserFunction for a static problem

CLOSED 2026-10-26 (#3104; maintainer 2026-10-26: a user finite element may be used for the static case only): Assemble no longer requires it; without it the static patch test of userTetrahedronTest.py gives the same solution and a dynamic solver raises. [log](exudynRevisionLog2026c.md#rg7-15-6)

#### **CLOSED_RG7.15.8** Give ObjectConnectorUser and ObjectJointUser a parameter requestedMarkerType for the type their markers must provide

CLOSED 2026-10-26 (#3105): ObjectConnectorUser.requestedMarkerType, default exu.MarkerType._None (any marker), returned by GetRequestedMarkerType and checked at Assemble; ObjectJointUser keeps its fixed Position | Orientation - it computes on the rigid connector interface, so no other value would work. [log](exudynRevisionLog2026c.md#rg7-15-8)

#### **CLOSED_RG7.15.9** The drawing of CreateCartesianSpringDamper of UserItemCreator for a mass point marker

#3333: found in RG2.12.2 - the visualization user function asks a position marker for its RotationMatrix and raises; symbolicUserConnectorsTest.py then gets its SolutionViewer.

CLOSED 2026-11-07 (#3333): the drawing user function of the distance-like user items reads only positions; the exception had stopped the whole user-function drawing of the system, so the user bodies were missing as well; symbolicUserConnectorsTest.py with the SolutionViewer, a pytest of the drawing. [log](exudynRevisionLog2026c.md#rg7-15-9)

#### **CLOSED_RG7.15.10** An enumeration parameter refuses a value outside its enumeration

Found by the sanitizer job of the GitLab runners (log of 2026-11-24, maintainer 2026-11-24): three UndefinedBehaviorSanitizer reports, the loads of -1 from MarkerBodyUser.providedMarkerType and ObjectConnectorUser.requestedMarkerType, which parameterConversionTest.py writes and reads back. #3703.

CLOSED 2026-11-24: EPyUtils::EnumFromPython for the MarkerType and the enum class parameters, the largest value from definitions/enumTypes.py; the reference of parameterConversionTest.py rewritten. [log](exudynRevisionLog2026c.md#rg7-15-10)

#### **CLOSED_RG7.15.11** The sanitizer job uploads its log also when the suite takes long

Maintainer 2026-11-24: the job of GitLab 2 h, and buildSanitizers.sh stops the suite itself before, so that the log is uploaded. #3706.

CLOSED 2026-11-24 (#3706 resolved): timeout 2h of the job, the suite stopped by buildSanitizers.sh at EXUDYN_SANITIZER_TIME_LIMIT with the last model named; the log is uploaded. [log](exudynRevisionLog2026c.md#rg7-15-11)

### **CLOSED_RG7.16** Add the marker type Coordinates to MarkerBodyUser, and user shapes for contact and flexible interfaces

#3106 (maintainer 2026-10-26): a coordinatesUserFunction returning the values and their Jacobian, for CoordinateSpringDamper, CoordinateConstraint and LoadCoordinate; then shapes given by the user, such as a polynomial curve and a polynomial shell surface, for contact and flexible interfaces.

CLOSED 2026-11-04 (#3106 closed; maintainer 2026-11-04): contact and flexible interfaces are revised in C++ first, before they become user items; MarkerBodyUser with coordinates is not planned yet; a MarkerNodeUser comes first, RG7.18.

### **CLOSED_RG7.17** Decide on the position and rotation Jacobians by central differences of NodeUser, ObjectUserBody and MarkerBodyUser

#3107, tbd (maintainer 2026-10-26): kept for now - the central differences keep the items simple. The options: require the Jacobian functions, at least when a joint uses the item; keep central differences behind an exudyn.special flag, with the dangers documented (a partly numerical constraint Jacobian, #3100). For symbolic user functions RG12.54 may give a better way.

CLOSED 2026-11-04 (#3107 resolved; maintainer 2026-11-04: require the Jacobian functions only when a joint or connector uses the item via a marker, no central differences as backup): the check at Assemble, the central differences removed. [log](exudynRevisionLog2026c.md#rg7-17)

### **CLOSED_RG7.18** Add MarkerNodeUser, a marker on the coordinates of nodes by Python user functions, for the coordinate constraint as user item

#3236 (maintainer 2026-11-04): CreateCoordinateConstraint, which is important, uses MarkerNodeCoordinate; a user marker on nodes is to be built first as user item, before MarkerBodyUser with coordinates.

CLOSED 2026-11-14 (#3236): MarkerNodeUser with coordinateUserFunction and coordinateJacobianUserFunction on the ODE2 coordinates of its nodes; node markers have GetNumberOfNodes and a localIndex; CoordinateConstraint, CoordinateSpringDamper and LoadCoordinate on it; userNodeMarkerTest.py (distance of two points against ObjectConnectorDistance). [log](exudynRevisionLog2026c.md#rg7-18)

### **CLOSED_RG7.19** A concept for ObjectKinematicTree as a user item

#3504 (maintainer 2026-11-14): the kinematic tree as user item, recorded symbolically, could make reinforcement learning of legged robots much faster; not straightforward. First a concept and design file in docs/dev/design.

2026-11-14: the concept docs/dev/design/kinematicTreeUserItem.md - the tree recorded once per topology as a flat program (recursive Newton-Euler, composite rigid body mass matrix, PD control, foot contact on a plane), (A) as ObjectUserBody in UserItemCreator.CreateKinematicTree for validation, (B) one compiled program over N environments, where the speed-up is; measured: a SpotEnv step 1.17 ms, 95 % in the C++ solver (100 solver steps of 11 us), the SAC learner limits the present training; proposed sub-steps and open questions Q1-Q9 for the maintainer.

2026-11-14, maintainer: the symbolic tree is not primarily for RL but a kinematic tree as symbolic item; Euler parameters work also with explicit integration, no Lie group needed. Concept revised: the Euler-parameter constraint on the acceleration level as the rank-1 term s theta theta^T in the mass matrix (regular, ODE2, exact), checked in a numpy prototype (free top, RK4 order 4, norm to 1e-12 without correction; first-order methods drift at their own error, Baumgarte optional); measured that the built-in rigid body on NodeRigidBodyEP refuses the explicit solvers; sub-steps reordered (recording, item, floating base, markers, SymbolicSystem; ensembles later), new questions Q1-Q6 in docs/dev/design/kinematicTreeUserItem.md.

2026-11-14, maintainer's answers to Q1-Q6: start without a floating base, Euler parameters in the explicit C++ solvers first (RG7.19.1), only the arguments of mbs.CreateKinematicTree, the six joint types, Euler parameters by projection, the mass matrix solved by the solvers, the item in symbolics like the other user items; programs over many states not part of this development. Concept revised, steps RG7.19.1-RG7.19.6. [log](exudynRevisionLog2026c.md#rg7-19-2)

CLOSED 2026-11-15 (#3504): all sub-steps closed; the design note moved into docs/dev/internals/userItems.md (section 7, the decisions) and left the repository. [log](exudynRevisionLog2026c.md#rg7-19)

#### **CLOSED_RG7.19.1** Integrate NodeRigidBodyEP in the explicit C++ solvers by the constraint on the acceleration level and a projection

#3507 (maintainer 2026-11-14): Euler parameters in explicit integration never went into the C++ code - first, before the user item; the docs on explicit integrators and constraints adapted, a test model comparing explicit and implicit integration of a rigid body, and the kinematic tree with a floating base checked.

CLOSED 2026-11-14 (#3507 resolved): the term s theta theta^T in the mass matrix and the projection after each step in CSolverExplicit, for every object on the node; explicitEulerParametersTest.py (RK44 to 2e-9 against generalized-alpha, the kinematic tree with a floating base on Euler parameters to 1e-8, RK44 equal to SolveExplicit of exudyn.symbolics to 9e-16); solver.md section on Euler parameters with explicit solvers. [log](exudynRevisionLog2026c.md#rg7-19-1)

#### **CLOSED_RG7.19.2** Create the kinematic tree with a fixed base as user body by UserItemCreator.CreateKinematicTree

#3508 (maintainer 2026-11-14): start without a floating base - the built-in and the user tree are separate codes, and most models can be recorded without one (Spot also on 3P3R joints); only the arguments of mbs.CreateKinematicTree (a conversion function in Robot later); the six joint types first; the user item in exudyn.symbolics like the other user items.

CLOSED 2026-11-14 (#3508 resolved): composite rigid bodies and recursive Newton-Euler on lists of scalars, one recording per topology, the link data as parameters; _KinematicTreeData shared with mbs.CreateKinematicTree; userKinematicTreeTest.py (mass matrix and forces to 1e-16 at random states, recorded and not; RK44 to 1e-16, generalized-alpha to 1e-15 after 0.4 s). [log](exudynRevisionLog2026c.md#rg7-19-2)

#### **CLOSED_RG7.19.3** Pass forceUserFunction, linkForces and linkTorques of mbs.CreateKinematicTree to the tree; correct the link forces

#3509: found in RG7.19.2 - MainSystemCreateKinematicTree documents them but does not pass them to ObjectKinematicTree. #3510: found here - ObjectKinematicTree added linkForces and linkTorques to the inertial forces instead of subtracting them and took the moment of the force about the global origin instead of the documented force at the origin of the link.

CLOSED 2026-11-14 (#3509, #3510 resolved): mbs.CreateKinematicTree passes the three arguments (lists converted to Vector3DList); CObjectKinematicTree subtracts the link forces and torques rotated into the link, PotentialEnergy not available with them; the user tree takes them as parameters of a variant of its own, a forceUserFunction refused as not recordable. kinematicTreeLinkForcesTest.py (against LoadForceVector/LoadTorqueVector on MarkerKinematicTreeRigid at the link origins 5e-16, RK44 2e-16); userKinematicTreeTest.py with link forces. [log](exudynRevisionLog2026c.md#rg7-19-3)

#### **CLOSED_RG7.19.4** Add the floating base on NodeRigidBodyEP to the user kinematic tree

#3511: the base rows by the motion subspace of the base node as in CObjectKinematicTree (BaseMotionColumn, BaseForce); the node's Euler-parameter constraint handled by the solvers - the explicit C++ solvers since RG7.19.1, SolveExplicit of exudyn.symbolics by its projection; against the built-in tree with a floating base, explicit and implicit.

CLOSED 2026-11-14 (#3511 resolved): UserItemCreator.CreateKinematicTree(baseNodeNumber=...) on a NodeRigidBodyEP, the user body on both nodes, the base offset a parameter, a variant of its own; userKinematicTreeFloatingBaseTest.py (mass matrix 4e-16, forces 0 at random states, generalized-alpha 1.3e-14, RK44 2e-15 after 0.4 s against ObjectKinematicTree). [log](exudynRevisionLog2026c.md#rg7-19-4)

#### **CLOSED_RG7.19.5** Add markers on the links of the user kinematic tree

A recorded marker on a link (userItems2.md section 4.7, extension E3), for joints, connectors, loads, sensors and contacts on the tree.

CLOSED 2026-11-14 (#3513): UserItemCreator.AddKinematicTreeMarker, a MarkerBodyUser with the frame of the link and its Jacobians, recorded per link and topology; CreateSymbolicUserFunction takes a MarkerIndex; against MarkerKinematicTreeRigid 2e-15 at random states, connectors, loads, sensor, loop joint and GeneralContact 1e-11 (RK44 on a floating base 1.9e-9, the built-in marker velocity off the unit norm). [log](exudynRevisionLog2026c.md#rg7-19-5)

#### **CLOSED_RG7.19.6** Compose the user kinematic tree in SymbolicSystem

The tree with other recorded items in SymbolicSystem, its one-pass Jacobian, export as code; the mass matrix solved by the solvers (maintainer 2026-11-14, Q5: a direct inverse along the tree first in C++ if it pays, as inverses are hard to include in the symbolic system).

Needs SymbolicSystem to take MarkerBodyUser, the markers of AddKinematicTreeMarker (#3513).

#3515.

CLOSED 2026-11-15 (#3515): SymbolicSystem takes MarkerBodyUser with symbolic user functions for connectors, joints and loads; CreateDistanceConstraint takes markers; userKinematicTreeSymbolicSystemTest.py (fixed and floating base): equations equal to Exudyn's, exact Jacobian 4e-13, GetFlatProgram 1e-16, SolveGeneralizedAlpha 1e-13. Found #3516 (RG4.36). [log](exudynRevisionLog2026c.md#rg7-19-6)

#### **CLOSED_RG7.19.7** Set the parameters of the user kinematic tree in the tree and its markers

#3518. Maintainer 2026-11-15, option (b): UserItemCreator.SetKinematicTreeParameter with the names of ObjectKinematicTree, for the control of the joints (and PreStepControl of exudyn.robotics with the user tree).

CLOSED 2026-11-15 (#3518): UserItemCreator.SetKinematicTreeParameter with the names of ObjectKinematicTree, in the tree and its markers; userKinematicTreeParametersTest.py against mbs.SetObjectParameter 6e-15. [log](exudynRevisionLog2026c.md#rg7-19-7)

### **CLOSED_RG7.20** The joints of UserItemCreator on the markers of the user kinematic tree

#3517. Maintainer 2026-11-15, option (a): a localRotation of AddKinematicTreeMarker, and the revolute, prismatic and spherical joints of the creator take such a marker, with a copy turned into the frame of the joint, as mbs.Create...Joint does.

CLOSED 2026-11-15 (#3517): AddKinematicTreeMarker(localRotation=...), the joints of the creator take its markers with a copy turned into the joint frame; userKinematicTreeJointsTest.py against the built-in items 4e-13 (fixed) and 7e-13 (floating base), SymbolicSystem exact Jacobian 4e-13. [log](exudynRevisionLog2026c.md#rg7-20)

## **OPEN_RG8** Compiled C++ user items

Plugins: user items compiled against the shipped headers. A plugin author builds Exudyn from source once and the
plugin with the same toolchain, so compiler, runtime and flags are identical and no C-ABI shim is needed. From
revision2026 phase R9.

### **OPEN_RG8.1** Move the item registry into one exported translation unit so that plugins share it

`MainObjectFactory.h` keeps its singleton in a function-local static of a header-only template, so every binary
has its own copy; the dispatch needs no change. #1140 (#1241, the registration of the items itself, is done by the generated `objectFactoryAutoReg.h`, closed 2026-11-16).

Maintainer 2026-11-26: the old issues of this step are closed as moved to new issues; the step is defined, with new issues, when RG8 starts.

### **OPEN_RG8.2** Check an ABI fingerprint when a plugin registers, and refuse a mismatch with a message

Exudyn version, macro set, compiler and version, `__cplusplus`, on MSVC `_ITERATOR_DEBUG_LEVEL` and the runtime
model; `sizeof` canaries of `Vector`, `CObject`, `std::string`, `std::function`. The Debug/Release runtime case
matters most.

### **OPEN_RG8.3** Build a reference plugin with every build and test it in a system

A trivial registered object, a handshake assertion and a test that solves with it - so interface drift breaks the
build, not a user's plugin.

### **OPEN_RG8.4** Ship the plugin headers in the wheel and add exudyn.get_include()

Headers only: `Linalg/`, `Utilities/`, the item base classes, the plugin interface.

### **OPEN_RG8.5** Report duplicate item names at registration instead of aborting the import

`RegisterClass` throws today, so two plugins with the same name break `import exudyn`.

### **OPEN_RG8.6** Discover plugins at import from a directory, a variable and entry points, each loaded in isolation

`~/.exudyn/plugins/`, `EXUDYN_PLUGIN_PATH`, `importlib.metadata` entry points; a manifest read before loading; a
broken plugin never breaks `import exudyn`.

### **OPEN_RG8.7** Record the loaded plugins and their versions in the solver log and the solution file header

### **OPEN_RG8.8** Generate a plugin skeleton from a user's definition file

C++ skeleton, Python dict-building class and `.pyi` stub, emitted into the user's package.

### **OPEN_RG8.9** Document what a plugin may and must do

Never unloaded or reloaded; built from source; its item class imported explicitly (`from myplugin import ...`); the
member functions a C++ item must provide (#1139, checked when it compiles by RG9.6).

Maintainer 2026-11-26: the old issues of this step are closed as moved to new issues; the step is defined, with new issues, when RG8 starts.

### **OPEN_RG8.10** Let an item take a user function compiled in C++

#1767 (prototypes and registration), #1768 (a pybind object that holds them), #1769 (the capabilities of
`PythonUserFunctionBase`), #1751 (the injection through the item); after RG8.1 to RG8.3.

Maintainer 2026-11-26: the old issues of this step are closed as moved to new issues; the step is defined, with new issues, when RG8 starts.

## **OPEN_RG9** Structural core improvements

The architecture of the core, where one change touches every item; the HUGE issues are its backlog (#354 automatic
differentiation, #1104 the generic object, #1722 `exudyn.Parameter`, #88 data dependencies, #1821 kinematics and #1822
inverse-dynamics solvers). This is where **2.0** comes from (decision D15). Put off: the energy of contact and
special objects (#2202).

### **CLOSED_RG9.6** Check at compile time that an item provides the member functions its declarations require

#2866. Abstract base classes do not fit - what an item must provide depends on what it declares -, so the generated
header of each item gets a `static_assert` per required function with `decltype(&CItem::F)`, which names the class
that declares `F`. The evaluation is in the log of revision2026b step RG9.6.

CLOSED 2026-11-11 (#2866): the item headers check the required member functions when they compile. [log](exudynRevisionLog2026c.md#rg9-6-2)

#### **CLOSED_RG9.6.1** Tabulate which declaration requires which member function

Access function types, node type, output variables, Jacobian flags, from the checks of `CSystem.cpp` and the base
classes.

CLOSED 2026-11-11 (#2866): the table is in the log, with a scan of the generated headers and their hand-written parents: two items declare a capability and inherit the throwing default (#3406). [log](exudynRevisionLog2026c.md#rg2-9-4)

#### **CLOSED_RG9.6.2** Write the static_asserts in itemHeaderEmitter.py and fix what the first build finds

Known before the first build: #3406, ObjectBeamGeometricallyExact2D (GetAngularVelocityLocal) and ObjectANCFBeam (GetLocalCenterOfMass), from the table of RG9.6.1.

CLOSED 2026-11-11 (#2866, #3406): each generated header asserts that the item overrides the default of every member function its declarations require (353 assertions in 96 headers); the first build failed for exactly the two items of #3406, which now have GetLocalCenterOfMass resp. GetAngularVelocityLocal; beamMarkerAccessTest.py. [log](exudynRevisionLog2026c.md#rg9-6-2)

### **OPEN_RG9.7** Replace the Cable2D markers by general markers for curves, surfaces and volumes

#2980. Maintainer 2026-10-11: MarkerBodyCable2DShape and MarkerBodyCable2DCoordinates serve ObjectANCFCable2D only;
contact and sliding on beams, plates, shells and general flexible surfaces need a marker that gives the shape of a
body, positions at varying local coordinates and their Jacobians (docs/dev/internals/userItems.md, section 5).

2026-11-21: continued in RG23 (curves, docs/dev/design/curveMarkers.md) and RG24 (surfaces, surfaceMarkers.md); the evaluation of RG23 decides what remains of it.

2026-11-23 (RG23.8): for curves, MarkerRigidCurve, MarkerBeamCurve and MarkerSuperElementCurve give what was asked - positions at a varying curve parameter with their Jacobians - on rigid bodies, ANCF cables and superelements; what remains: the 2D cable markers (RG23.11), ObjectANCFBeam and the geometrically exact beams (RG23.5.3, RG23.12), surfaces and volumes (RG24).

### **CLOSED_RG9.8** Give every object its number in CSystemData when it is added, and renumber only in DeleteObject

CLOSED 2026-10-17 (#3012): `CSystemData::AddCObject`/`DeleteCObject` are the only changes of the object list and set
the numbers; `SetObjectNumber` is private to CSystemData; DeleteObject renumbers every body of a marker on several
bodies. Maintainer 2026-10-17: the number is needed by many functions, also before Assemble.
[log](exudynRevisionLog2026c.md#rg9-8)

### **CLOSED_RG9.9** Remove the own item number from the arguments of the item functions, which take it from the item

#3013. Maintainer 2026-10-17: many old and new functions have the object number in their arguments and do not need it
any more; evaluate, propose sub-steps, do what needs no decision. [log](exudynRevisionLog2026c.md#rg9-9)

CLOSED 2026-11-09 (maintainer: close, RG9.9.5): no own number left in the computation; the drawing keeps itemNumber (RG9.9.4); the two comments with objectNumber adjusted. #3013 was resolved with RG9.9.2.

#### **CLOSED_RG9.9.1** Evaluate which functions get their own number as argument

CLOSED 2026-10-17: about 140 signatures and 180 calls in the objects, connectors, CSystem, MainObject and the sensors;
the table is in the log.

#### **CLOSED_RG9.9.2** Remove objectNumber from the object functions and their callers

CLOSED 2026-10-17 (#3013): CObject, CObjectBody, CObjectConnector and every object; the L2 chains of the connector
interface; CSystem::ComputeObjectODE2LHS/ODE1RHS; MainObject; the sensors.

#### **CLOSED_RG9.9.3** Remove itemIndex from the connector and constraint functions and their callers

CLOSED 2026-10-17 (#3013): GetOutputVariableConnector, PostNewtonStep, ComputeAlgebraicEquations, ComputeJacobianAE, the
connector forces and constraint equations, the spring-damper and contact helpers, the user function evaluations.

#### **CLOSED_RG9.9.4** Give nodes, markers, loads and sensors their number in CSystemData, and draw without itemNumber

CLOSED 2026-10-17, not done (maintainer: visualization is not critical for speed, and memory is: nodes and markers stay
thin; a show flag would belong to the visualization items, so that the computation does not carry it). The drawing
functions keep their argument itemNumber.

#### **CLOSED_RG9.9.5** Evaluate what is left of the own item number in the arguments

CLOSED 2026-11-09, evaluation: no own number is left in the computation (RG9.9.2/.3). What remains is itemNumber in UpdateGraphics of about 95 visualization items, which do not store their number; RG9.9.4 decided to keep this. The other numbers in arguments select another item. **Recommendation: close RG9.9** after deleting two dead comments; removing the argument from the drawing would take a number in every visualization item, in 5 groups (generator and base classes, bodies, connectors, nodes and markers, loads and sensors) - not recommended. [log](exudynRevisionLog2026c.md#rg9-9-5)

### **CLOSED_RG9.10** ObjectGenericDAE: an object on ODE2, ODE1 and algebraic coordinates, linear by matrices, nonlinear by user functions

CLOSED 2026-11-01 (#3143; all sub-steps closed): the item with its matrices and five user functions, the analytic ODE1
and coupling Jacobians, the recorded user functions with one-pass Jacobians, SymbolicSystem takes it.
[log](exudynRevisionLog2026c.md#rg9-10-6)

#3143 (maintainer 2026-10-28: good as suggested; the user functions get mbs and the parameters as the existing ones). The proposal is docs/dev/design/genericDAE.md.

#### **CLOSED_RG9.10.1** Design note: the equations, the item, what the solvers lack, the decisions

CLOSED 2026-10-29 (#3143 stays open; maintainer 2026-10-29: RG9.10 good to go): docs/dev/design/genericDAE.md. Found: the ODE1 Jacobians and the ODE2-ODE1 coupling of objects are numerical only (the coupling not at all for an object with an analytic ODE2 Jacobian), and C_y^T lambda is missing in the ODE1 residual and the reaction forces - no item gives AE_ODE1 yet. Decisions open: analytic ODE1 Jacobian interfaces (recommended) or numerical blocks as interim; one jacobianUserFunction of all blocks (recommended). [log](exudynRevisionLog2026c.md#rg9-10-1)

#### **CLOSED_RG9.10.2** The solver: C_y^T lambda in the ODE1 residual and the reaction forces, the analytic ODE1 and ODE2-ODE1 Jacobians of objects

CLOSED 2026-10-29 (#3167, #3143 stays open; maintainer 2026-10-29: analytic Jacobians by new C++ functions, only for objects with ODE1 coordinates; one jacobianUserFunction of all blocks): CObject::ComputeJacobianODE1RHS and ComputeJacobianODE2_ODE1 by their flags, else numerical, the coupling also for analytic ODE2 objects; CSystem::JacobianODE1RHS; ObjectGenericODE1 analytic without user function; C_y^T lambda in the ODE1 residual and the AE_ODE1 block at its place; genericODE1JacobianTest.py. [log](exudynRevisionLog2026c.md#rg9-10-2)

#### **CLOSED_RG9.10.3** The item with its linear terms and the Python user functions, checked against ObjectGenericODE2, ObjectGenericODE1 and a CoordinateConstraint

CLOSED 2026-10-30 (#3170, #3143 stays open; maintainer 2026-10-29: do it): ObjectGenericDAE on nodeNumbersODE2, nodeNumbersODE1 and nodeNumbersAE (NodeGenericAE for the multipliers), all matrices of the design, forceUserFunction and rhsUserFunction; genericDAETest.py: equal to ObjectGenericODE2, ObjectGenericODE1 and a CoordinateConstraint to 1e-16, the coupled system to SolveGeneralizedAlpha 2.3e-13. [log](exudynRevisionLog2026c.md#rg9-10-3)

#### **CLOSED_RG9.10.4** The symbolic versions of the user functions, the Jacobian by the one-pass derivative

CLOSED 2026-11-01 (#3189, #3143 stays open): the recorded forceUserFunction and rhsUserFunction give the analytic
Jacobian blocks by EvaluateJacobianAdd, in one pass; genericDAESymbolicTest.py against the numerical Jacobians (3e-6 of
70) and the solution (1e-12). The new user functions moved to RG9.10.6. [log](exudynRevisionLog2026c.md#rg9-10-4)

#### **CLOSED_RG9.10.5** SymbolicSystem takes ObjectGenericDAE: its kind, Equations(), the export

CLOSED 2026-11-01 (#3190, #3143 stays open): daeKinds; the ODE2 forces with y, the ODE1 equations with q and q_t, the
constraints and both reaction terms, the exact coupling blocks of SystemJacobian, Equations() and GetFlatProgram with
y and ODE1ReactionTermsLHS; symbolicSystemGenericDAETest.py against SolveDynamic (4e-14). [log](exudynRevisionLog2026c.md#rg9-10-5)

#### **CLOSED_RG9.10.6** Add the massMatrixUserFunction, constraintUserFunction and jacobianUserFunction of ObjectGenericDAE, recorded with one-pass Jacobians

CLOSED 2026-11-01 (#3191, #3143 stays open): the three user functions in C++, the recorded constraint by the one-pass
derivative, a Python one only with the jacobianUserFunction; SymbolicSystem takes the recorded mass matrix and
constraint with exact reaction terms; genericDAEUserFunctionsTest.py against a MassPoint2D on a DistanceConstraint
(1.4e-13) and SolveDynamic (7e-13). [log](exudynRevisionLog2026c.md#rg9-10-6)

### **CLOSED_RG9.11** Revise the system Jacobians: one local Jacobian per object, assembled in parallel for the ODE2 and constraint blocks, the other couplings complete and serial

#3201 (maintainer 2026-11-01: every object provides its Jacobian, analytic or locally by automatic or numerical differentiation; the assembly distinguishes only the system-wide numerical Jacobian, for comparison, and the local Jacobians, in parallel without Python functions; only ODE2-ODE2, AE-AE and ODE2-AE for speed, the rest rare, serial and readable; in line with the ODE1-ODE2 couplings of #3143; CSystem.cpp split first). Design docs/dev/design/systemJacobians.md.

Decided 2026-11-01 (design section 7): J1 yes - connectors and joints always by the connector interface (automatic or local numerical differentiation of the marker kinematics, parallel), the numerical default of CObject only for the other objects; J2 yes; J3 the system-wide Jacobian, the detection of dependencies an evaluation of low priority; J4 forAE, forODE2, forODE2Connectors deprecated, jacobianConnectorDerivative removed if it costs more code than time; the ODE1 blocks parallel too if that is simpler.

CLOSED 2026-11-02 (#3201 resolved): the local Jacobians of every object, in parallel; the summary measurement in the [log](exudynRevisionLog2026c.md#rg9-11).

#### **CLOSED_RG9.11.1** Design the revision of the Jacobians in its own design file

CLOSED 2026-11-01 (#3201 stays open): docs/dev/design/systemJacobians.md - the blocks and how each is computed now, what is wrong, ComputeLocalJacobian with a numerical default in CObject, the parallel and the serial list, the verification by the system-wide numerical Jacobian; seven sub-steps and four decisions J1-J4 proposed. [log](exudynRevisionLog2026c.md#rg9-11-1)

#### **CLOSED_RG9.11.2** Split CSystem.cpp into CSystemAssemble.cpp, CSystem.cpp and CSystemJacobians.cpp

CLOSED 2026-11-01 (#3202): CSystemAssemble.cpp (1390 lines: Assemble, the checks, the coordinates, the local-to-global and item lists, the Lie group lists), CSystem.cpp (1572: mass matrix, residuals, loads, algebraic equations, post-Newton, reaction forces), CSystemJacobians.cpp (1247: the Jacobians and the constraint Jacobian derivatives); functions moved unchanged, ComputeObjectODE1RHS no longer inline. [log](exudynRevisionLog2026c.md#rg9-11-2)

#### **CLOSED_RG9.11.3** A test model comparing the local Jacobian of every item type with the system-wide numerical one, block by block

CLOSED 2026-11-01 (#3201 stays open; maintainer 2026-11-01: not broad, the test suite is the real test): python/testing/test_systemJacobians.py - five small models (rigid bodies with the spring-dampers, mass points with the contact and coordinate connectors, an ANCF cable, ObjectGenericDAE with its ODE1 couplings, the joints), the ODE2 and ODE1 blocks of the local Jacobians against doSystemWideDifferentiation and the constraint Jacobian against forAE, 19 cases within 1e-4. [log](exudynRevisionLog2026c.md#rg9-11-3)

#### **CLOSED_RG9.11.4** ComputeLocalJacobian with the numerical default in CObject; JacobianODE2RHS and JacobianODE1RHS as one loop over the request

CLOSED 2026-11-01 (#3201 stays open; all sub-steps closed): the local Jacobians of the ODE2 and ODE1 rows by one function each, the object own Jacobian by a virtual of CObject.

##### **CLOSED_RG9.11.4.1** One function for the local Jacobian of the ODE2 rows of an object and one that adds it; JacobianODE2RHS a loop over them

CLOSED 2026-11-01 (#3201 stays open): CSystem::ComputeLocalJacobianODE2 - the object own block by q and q_t or the numerical one, and the block by y analytic or numerical, in one place instead of two - and AddLocalJacobianODE2; LocalJacobianODE2 says which blocks are where; temp.localJacobianODE1 for the ODE1 block; the same results (test suite, pytest, test_systemJacobians.py). The compute and add parts are the units of the parallel assembly of RG9.11.5. [log](exudynRevisionLog2026c.md#rg9-11-4-1)

##### **CLOSED_RG9.11.4.2** The ODE1 rows on the same pattern: ComputeLocalJacobianODE1 and AddLocalJacobianODE1, JacobianODE1RHS a loop over them

CLOSED 2026-11-01 (#3201 stays open): ComputeLocalJacobianODE1 and AddLocalJacobianODE1, JacobianODE1RHS a loop over them; LocalJacobian (was LocalJacobianODE2) describes the blocks of both kinds of rows; temp.localJacobianODE2 for the numerical coupling block; the same results. [log](exudynRevisionLog2026c.md#rg9-11-4-2)

##### **CLOSED_RG9.11.4.3** The virtual ComputeLocalJacobianODE2 of CObject: ComputeJacobianODE2_ODE2 by default, the connector interface or the marker data in CObjectConnector; the numerical differentiation stays in CSystem

CLOSED 2026-11-01 (#3201 stays open): the decision between connectors and the other objects moved from CSystem::ComputeObjectJacobianODE2 into the objects; the numerical default is not in CObject, as it perturbs the system state and needs the Lie group composition of CSystem - it is what an object returning false gets, serially; the same results. [log](exudynRevisionLog2026c.md#rg9-11-4-3)

#### **CLOSED_RG9.11.5** Assemble the analytic and automatic local Jacobians in parallel, with triplets per thread and a cost per item

#1203, #1202, #858 (was RG5.3); measured on the performance models.

##### **CLOSED_RG9.11.5.1** The ODE2 rows in parallel: the analytic and automatic local Jacobians of the objects without Python functions as triplets per thread, the others serially

CLOSED 2026-11-01 (#1203): JacobianODE2RHS with ParallelFor over listComputeObjectODE2LhsNoUF above multithreadedLowerLimitJacobians, ComputeLocalJacobianODE2(analyticOnly) and AppendLocalJacobianODE2 per thread, the deferred objects (a numerical block) and those with Python functions serially; an ANCF cable of 2000 elements with Cartesian spring-dampers 20.9 ms serial, 10.9 / 9.1 / 4.6 ms with 2 / 4 / 8 threads; the serial path unchanged. [log](exudynRevisionLog2026c.md#rg9-11-5-1)

##### **CLOSED_RG9.11.5.2** The AE rows in parallel, and the split of the tasks by a cost per item

#1202, #858; RG9.11.6 (the algebraic blocks on the interface of the local Jacobians) is done.

CLOSED 2026-11-02 (#1202 resolved, #858 stays open): design section 9 - JacobianAE with ParallelFor over the constraints without Python functions and the nodes with algebraic equations, ComputeNodeJacobianAE and AppendLocalJacobianAE (the blocks of AddLocalJacobianAE by LocalJacobianAEBlocks) per thread, the bodies with algebraic equations and the constraints with Python functions serially; 2000 joints 2.44 / 0.34 ms for 1 / 8 threads; the test suite with 4 threads from one item on passes; test_systemJacobians.py parallel against serial for the constraints (dense, sparse); the cost per item evaluated, not implemented (RG9.11.5.3). [log](exudynRevisionLog2026c.md#rg9-11-5-2)

##### **CLOSED_RG9.11.5.3** Decide on #858, the split of the parallel tasks by a cost per item

Design section 9: the tasks are 16 per thread of equal numbers of items, taken as threads become free; 90 % of the ideal at 8 threads for 2000 joints; ParallelFor's cost argument only switches small loops to serial, which the lower limits do. Proposed: close #858 as superseded.

CLOSED 2026-11-02 (#858 closed as superseded, maintainer 2026-11-02).

#### **CLOSED_RG9.11.6** The algebraic blocks on the same interface, the nodes with algebraic equations included, forAE for sparse matrices

Design section 3.3.

CLOSED 2026-11-02 (#3201 stays open): the virtual CObject::ComputeLocalJacobianAE - ComputeJacobianAE of a body with algebraic equations by default, the connector interface or the marker data in CObjectConstraint, moved from CSystem::ComputeObjectJacobianAE, which calls it -, CSystem::AddLocalJacobianAE with the factors in JacobianAEFactors, JacobianAE a loop of compute and add over the objects and the nodes with algebraic equations (the node blocks by local-to-global lists, AE_ODE2_t accepted); the numerical AE Jacobian for sparse matrices came with RG9.11.9 (#3205); the same results; test_systemJacobians.py with the Euler parameter constraint, dense and sparse. [log](exudynRevisionLog2026c.md#rg9-11-6)

#### **CLOSED_RG9.11.7** Complete the remaining couplings serially: the ODE1 loads, the derivative terms as options, the solver chapter of the manual

With RG4.23 (#1548); design section 3.3.

CLOSED 2026-11-02 (#1548 resolved, #3201 stays open): design section 11 - JacobianODE1Loads and the ODE1 columns of JacobianODE2Loads, AddODE1LoadDependencies; ode1LoadsJacobianTest 566 / 387 Newton iterations without / with; the derivative terms to RG9.11.18, the solver chapter to RG3.48 (#3223). [log](exudynRevisionLog2026c.md#rg9-11-7)

#### **CLOSED_RG9.11.8** Put the connectors that are differentiated numerically by CSystem onto the connector interface, automatic or by a local numerical differentiation of the marker kinematics

Design section 7, J1: ObjectConnectorUser, the contacts, ReevingSystemSprings, RollingDiscPenalty, HydraulicActuatorSimple, CoordinateSpringDamperExt, the intrinsic RigidBodySpringDamper and the spring-dampers with Python user functions.

Tried 2026-11-01 (local branch rg9-11-8-kinematicsJacobian, not on v2-dev): the local numerical differentiation of the force by the marker kinematics, chained with the marker Jacobians, for RollingDiscPenalty, ConvexRoll, ContactCoordinate, SphereSphere, SphereTorus and SphereTriangle; rejected - it neglects the derivative of the marker velocities by the coordinates (dv/dq, as the automatic Jacobians do), and the Newton convergence of contacts with friction degrades: rotatingTableTest 1083889 instead of 26785 Newton iterations, ballBearingTest 907 instead of 531 Jacobians; 13 test models change. Waits for a decision: the velocity terms in the marker interface (dv/dq of each marker kinematics), or these connectors stay numerical by CSystem (serial). [log](exudynRevisionLog2026c.md#rg9-11-8)

Decided 2026-11-01 (maintainer): (a) in the long term - the markers provide dv/dq, requested by the connector where it matters (friction, rolling, user functions), not for spring-dampers; an evaluation first; ConvexRoll may stay numerical by CSystem.

CLOSED 2026-11-02 (#3201 stays open; all sub-steps closed, maintainer 2026-11-02): the connectors with Python user functions, ReevingSystemSprings and the cable contacts stay numerical by CSystem, serially.

##### **CLOSED_RG9.11.8.1** Evaluate the derivative of the marker velocities by the coordinates: the markers, the connectors, the effect on the test suite

CLOSED 2026-11-01 (#3201 stays open; #3204 raised): design section 8 - the term J^T df/dv dv/dq, built from the second derivatives the Jacobian derivative already has; all connectors numerical by CSystem (forODE2Connectors) change the Newton counts of 13 of 136 implicit models with connectors, none by dv/dq (the large one, coordinateSpringDamperExt.py 4780 / 1409, is #3204); jacobianConnectorDerivative=False costs the FFRF models up to 28 % more iterations, so it stays; the Jacobian is 16-69 % of the time of the contact models with full Newton; of the 19 markers 9 have dv/dq zero, MarkerBodyPosition, MarkerBodyRigid and MarkerNodeRigid get it by the nested AD of AccessFunctionsAD or in closed form, the others (super elements, kinematic tree, relative coordinates, user body, rotation coordinate) none for now and fall back to CSystem. [log](exudynRevisionLog2026c.md#rg9-11-8-1)

##### **CLOSED_RG9.11.8.2** dv/dq and domega/dq of the markers: one function of AccessFunctionsAD, the closed forms of the rigid nodes, zero where the Jacobian is constant, false elsewhere

Design section 8.4; checked against the numerical derivative of the marker velocity.

CLOSED 2026-11-02 (#3201 stays open): CMarker::GetVelocity_q and CObjectBody::GetVelocity_q - zero for MarkerNodeCoordinate, MarkerNodePosition, ground and mass points, RigidBodyNodeVelocity_q for ObjectRigidBody, ObjectRigidBody2D and MarkerNodeRigid (2D closed form, Euler parameters and Tait-Bryan angles by forward differences of the pure functions of RigidBodyMath, in the forms of the markers), false for the Lie group nodes and the other markers; not by AccessFunctionsAD, whose functors are off by default and normalize the Euler parameters; checked through the connector Jacobians against the system-wide numerical one at velocities (test_systemJacobians.py). [log](exudynRevisionLog2026c.md#rg9-11-8-2)

##### **CLOSED_RG9.11.8.3** The contacts, the rolling disc and ConnectorCoordinateSpringDamperExt on the connector interface, with dv/dq where the connector requests it

#3204; the code of the local branch rg9-11-8-kinematicsJacobian plus the dv/dq term; the Newton counts as with the numerical Jacobian by CSystem (rotatingTableTest the sensitive case).

CLOSED 2026-11-02 (#3204 resolved, #3201 stays open): ItemConnectorInterface(jacobian='numerical', velocityDerivative=True) for RollingDiscPenalty, ConvexRoll, ContactCoordinate, SphereSphere, SphereTorus, SphereTriangle and CoordinateSpringDamperExt (its analytic Jacobian without the factors removed); rotatingTableTest 26740 instead of 26785 Newton iterations (1083889 without dv/dq), the contact models within a few iterations, the two Euler parameter models with contacts 18-19 % more (the direction along e, RG9.11.8.5); 13 test models and one mini example with new references (1e-12 to 1e-7, coordinateSpringDamperExt 2 %, #3204). [log](exudynRevisionLog2026c.md#rg9-11-8-3)

##### **CLOSED_RG9.11.8.4** The other connectors numerical by CSystem: ReevingSystemSprings, HydraulicActuatorSimple, the intrinsic RigidBodySpringDamper, the Python user functions, ConvexRoll and the cable contacts, and markers for dv/dq as they need them

Low priority; ConvexRoll may stay numerical by CSystem. ConvexRoll is on the interface since RG9.11.8.3.

Decided 2026-11-02 (maintainer): HydraulicActuatorSimple and the intrinsic RigidBodySpringDamper get a local Jacobian, the others stay numerical by CSystem, serially.

CLOSED 2026-11-02 (#3201 stays open): design section 8.7 - HydraulicActuatorSimple by automatic differentiation on the position interface, its block by the pressures analytic (CObject::ComputeJacobianODE2_ODE1 with the system and temporary data, for the marker Jacobians), its pressure equations numerical; the intrinsic RigidBodySpringDamper by local numerical differentiation of the force by the marker kinematics; the same Newton iterations, hydraulicActuatorSimpleTest and rigidBodySpringDamperIntrinsic with new references (3e-11); test_systemJacobians.py with a hydraulic actuator on an Euler parameter body. [log](exudynRevisionLog2026c.md#rg9-11-8-4)

##### **CLOSED_RG9.11.8.5** The direction along the Euler parameters in the local Jacobians of the connectors

Design section 8.5: the system differentiates the unnormalized rotation matrix along e, the chain of the rotation Jacobian has no such direction; 0.5-1 % of the rolling disc's Jacobian, 18-19 % more Newton iterations in rollingCoinPenaltyTest and contactSphereTorusMomentumTest; the automatic Jacobians of the spring-dampers likewise. Evaluate a derivative of the marker kinematics along e, or normalized Euler parameters in the markers.

Maintainer 2026-11-02: is the Euler parameter constraint of the nodes considered correctly? The more accurate Jacobian is preferred, even where it needs more iterations.

CLOSED 2026-11-02 (#3206 resolved, #3201 stays open): design section 8.6 - the node constraint is in the blocks of the nodes; the direction matters because the predictor leaves the unit sphere (rollingCoinPenaltyTest at index 3: 12036 / 9654 iterations local / system-wide); CMarker::GetRadialKinematics (MarkerBodyPosition, MarkerBodyRigid, MarkerNodeRigid; RigidBodyNodeRadialKinematics: 2 (A - I) p, 2 (A - I), e^T/(e^T e)), one more force evaluation per Euler parameter marker in the chains of the connector interface, the constraint part into the rows of the equations only (temp.localJacobianAE_ODE2radial), d(A^T f)/dq along e in CObjectRigidBody::GetJacobianTransposedTimesVectorDerivative; the system-wide AE Jacobian with the factors of the solver and the reaction forces by lambda (#3206: restartFileTest and userJointTest did not converge with it); the local Jacobians equal the system-wide one (test_systemJacobians.py on Euler parameters); all test models 1167234 / 1154574 Newton iterations, 25 fewer and 11 more, the latter as with the system-wide Jacobian (sliderCrank3Dtest 2000 / 3172); 38 test models and 3 mini examples with new references (1e-13 to 3e-6, restartFileTest 3e-5). [log](exudynRevisionLog2026c.md#rg9-11-8-5)

#### **CLOSED_RG9.11.9** Deprecate forAE, forODE2 and forODE2Connectors, and measure whether jacobianConnectorDerivative is worth its code

Design section 7, J4; once the revision has replaced their code paths.

CLOSED 2026-11-01 (#3205): forAE, forODE2, forODE2Connectors (and the old forODE2connectors) deprecated without effect, redirected to a dummy as in the visualization settings, their code paths removed; doSystemWideDifferentiation includes the algebraic equations (NumericalJacobianAE, now by triplets, also sparse); the generators, the deprecations page and checkUserScripts say "no effect" for every dummy redirect; jacobianConnectorDerivative stays (RG9.11.8.1: the FFRF models up to 28 % more iterations without it, and the base of dv/dq); scissorPrismaticRevolute2D and SpringDamperMesh with the analytic connector Jacobians (new references). [log](exudynRevisionLog2026c.md#rg9-11-9)

#### **CLOSED_RG9.11.10** Evaluate finding the dependencies outside the local-to-global lists, from the markers, loads and sensors and from the recordings, for the local Jacobians

Design section 7, J3; low priority: it would keep the Newton convergence of models whose user functions read sensors.

CLOSED 2026-11-02 (#3201 stays open; maintainer 2026-11-02: the evaluation only): only Python user functions of objects that read mbs have hidden dependencies, the recordings none; a sensor read costs 2 instead of 1 Newton iteration per step; proposed: dependencies declared per object as for the loads, when needed; doSystemWideDifferentiation the remedy now. [log](exudynRevisionLog2026c.md#rg9-11-10)

#### **CLOSED_RG9.11.11** The ODE2 Jacobian of ObjectRigidBody by automatic differentiation on Euler parameters and Tait-Bryan angles, in parallel

#3209 (maintainer 2026-11-02: next step 4). The rigid bodies were numerical and serial: 1.6 ms for 2000 bodies against 0.34 ms for their joints at 8 threads.

CLOSED 2026-11-02 (#3209 resolved, #3201 stays open): design section 10 - RigidBodyODE2LHSTemplate, ComputeJacobianODE2_ODE2 with 8 automatic directions, GetAvailableJacobians with the function flags on Euler parameters and Tait-Bryan angles, the Lie group nodes numerical by CSystem; 2000 bodies 1.57 / 0.39 / 0.06 ms numerical / 1 / 8 threads; the same Newton iterations; 22 test models with new references (to 7e-9); test_systemJacobians.py with free bodies on both parameters, with and without a center of mass, at velocities, and the parallel ODE2 comparison at velocities. [log](exudynRevisionLog2026c.md#rg9-11-11)

#### **CLOSED_RG9.11.12** The ODE2 Jacobian of ObjectRigidBody2D with a center of mass, analytic, in parallel

#3210 (maintainer 2026-11-02: ObjectFFRFreducedOrder, ObjectKinematicTree and ObjectRigidBody2D should have an efficient Jacobian; ObjectFFRF and ObjectALEANCFCable2D are for research only and need none).

CLOSED 2026-11-02 (#3210 resolved): the left-hand side -m omega^2 A c by phi and omega in closed form; the same results. [log](exudynRevisionLog2026c.md#rg9-11-7)

#### **CLOSED_RG9.11.13** The ODE2 Jacobian of ObjectKinematicTree, analytic or automatic, measured on the kinematic tree performance model first

#3211, #1549 (maintainer 2026-11-02: the floating base first).

CLOSED 2026-11-02 (#1549, #3211, #3229). [log](exudynRevisionLog2026c.md#rg9-11)

##### **CLOSED_RG9.11.13.1** ObjectKinematicTree with a floating base on a rigid body node, a Lie group node by default, none with -1

#1549 (maintainer 2026-11-02: the base a rigid body node - by default a Lie group node, so that the explicit solvers still take the tree -; no floating base with the invalid index -1, as now).

CLOSED 2026-11-02 (#1549 resolved): baseNodeNumber, the base in the kinematics, the forces and the mass matrix, the marker Jacobians; against a redundant model on three kinds of nodes, RK44 on the Lie group node. [log](exudynRevisionLog2026c.md#rg9-11)

##### **CLOSED_RG9.11.13.2** The ODE2 Jacobian of ObjectKinematicTree with the floating base, analytic or automatic, measured on the kinematic tree performance model first

#3211 (maintainer 2026-11-02: the part of the floating base may stay numerical if its analytic Jacobian gets too complicated).

CLOSED 2026-11-02 (#3211 resolved): the tree's own Jacobian by differences of its inverse dynamics, in parallel, with d(M q_tt)/dq (jacobianMassMatrixDerivative); 60 links 317 instead of 1591 Newton iterations; the floating base by the system. [log](exudynRevisionLog2026c.md#rg9-11)

##### **CLOSED_RG9.11.13.3** The marker functions of ObjectKinematicTree without the mutable temporaries of the tree, for the parallel threads

#3229.

2026-11-02: the parallel ODE2 assembly defers connectors on the markers to the serial part (RG9.11.14); the AE rows and the residual remain. [log](exudynRevisionLog2026c.md#rg9-11-14)

Design docs/dev/design/itemPrecomputation.md (maintainer 2026-11-02: a serial precomputation, as the markers always recompute the kinematics; no precomputation step in the solvers yet, a call only in ComputeSystemODE2RHS would be dangerous; an iteration counter, the numerical differentiation, UpdateUserFunctionsForThreads treated alike; thread-local data valuable anyway): the cache of the frames validated by the coordinates it was computed from, a serial PreComputeItems containing UpdateUserFunctionsForThreads, thread buffers as the fallback.

Maintainer 2026-11-02: C and D together, an exception instead of the fallback A, no thread-local cache; the comparison with the velocities; only ObjectKinematicTree (MarkerSuperElementRigid needs a better precomputation, no cache).

CLOSED 2026-11-02 (#3229 resolved): the cache of the frames with CSystem::PreComputeItems; the deferral removed; 20 links with a spring-damper each 0.27 instead of 1.22 s (RK44). [log](exudynRevisionLog2026c.md#rg9-11-13-3)

###### **CLOSED_RG9.11.13.3.1** Thread buffers of ObjectKinematicTree for the marker functions; the deferral of the connectors removed

#3229; design section 5.

CLOSED 2026-11-02, not done (maintainer 2026-11-02: no thread-local cache; a failed comparison inside a parallel loop raises). [log](exudynRevisionLog2026c.md#rg9-11-13-3)

###### **CLOSED_RG9.11.13.3.2** The cache of the frames of ObjectKinematicTree, validated by the coordinates it was computed from, for the markers, sensors and output variables

#3229; design section 5.

CLOSED 2026-11-02 (#3229): CObjectKinematicTree::PreCompute, compared with the coordinates, velocities, accelerations and reference coordinates. [log](exudynRevisionLog2026c.md#rg9-11-13-3)

###### **CLOSED_RG9.11.13.3.3** CSystem::PreComputeItems with CObject::PreCompute and its list, containing UpdateUserFunctionsForThreads

#3229; design section 5.

CLOSED 2026-11-02 (#3229): in the six system functions and before the parallel Jacobians. [log](exudynRevisionLog2026c.md#rg9-11-13-3)

###### **CLOSED_RG9.11.13.3.4** The object's own left-hand side and mass matrix of ObjectKinematicTree on the cache, if the measurements show a gain

#3229; design section 5.

CLOSED 2026-11-02, evaluated: no gain, the own recursion needs the placements in the parents and the bias accelerations. [log](exudynRevisionLog2026c.md#rg9-11-13-3)

#### **CLOSED_RG9.11.14** The ODE2 Jacobian of ObjectFFRFreducedOrder, analytic or automatic, measured on perfObjectFFRFreducedOrder first

#3212.

CLOSED 2026-11-02 (#3212 resolved, #3201 stays open): K, D and the quadratic velocity terms, analytic by the modes, by differences of ComputeQuadraticVelocityVector by the rotation parameters; numericalJacobian the switch back; 24 modes with full Newton 6.85 instead of 13.4 s; the simplification not needed. [log](exudynRevisionLog2026c.md#rg9-11-14)

#### **CLOSED_RG9.11.15** The ODE2 Jacobian of ObjectANCFBeam by automatic differentiation of its elastic forces

#3213 (maintainer 2026-11-02: may be rather involved); low priority.

CLOSED 2026-11-02 as a step, not done: #3213 stays open with low priority, for when the ANCF beam is revised.

#### **CLOSED_RG9.11.16** The Jacobian of the pressure equations of ConnectorHydraulicActuatorSimple, analytic

#3214 (maintainer 2026-11-02: would be nice; the other connectors numerical by CSystem stay so).

CLOSED 2026-11-02 (#3214 resolved, #3201 stays open): ComputeJacobianODE1RHSConnector by the pressures, the stroke and its velocity with the marker Jacobians, the Euler parameter direction and dv/dq; within 4e-7 of the system-wide Jacobian; the same Newton iterations, HydraulicActuator2Arms with full Newton 1.00 instead of 1.23 s. [log](exudynRevisionLog2026c.md#rg9-11-16)

#### **CLOSED_RG9.11.17** dv/dq and the direction along the Euler parameters for the markers and nodes that lack them

Connectors on these markers fall back to CSystem, serially, or miss the direction along the Euler parameters.

CLOSED 2026-11-02: .1 and .2 done, .3 with #3215.

##### **CLOSED_RG9.11.17.1** MarkerKinematicTreeRigid: dv/dq and the Jacobian derivative by the recursion over the links

#3216 (maintainer 2026-11-02: could be done earlier, as it might improve convergence and performance).

CLOSED 2026-11-02 (#3216 resolved, #3201 stays open): JacobianColumnDerivative of the tree, the Jacobian derivative and dv/dq of the marker; within 2e-8 of the system-wide Jacobian; six links with spring-dampers and contacts 0.38 instead of 1.08 s with full Newton; #3229 raised (thread safety, RG9.11.13.3). [log](exudynRevisionLog2026c.md#rg9-11-17-1)

##### **CLOSED_RG9.11.17.2** The Lie group nodes: dv/dq of their markers and the ODE2 Jacobian of ObjectRigidBody on them, in closed form

#3217.

CLOSED 2026-11-02 (#3217 resolved, #3201 stays open): dv/dq of the markers and the ODE2 Jacobian of ObjectRigidBody on NodeRigidBodyRotVecLG in closed form, the loads Jacobian by the composition; 200 bodies with full Newton 1.24 instead of 1.96 s. [log](exudynRevisionLog2026c.md#rg9-11-17-2)

##### **CLOSED_RG9.11.17.3** MarkerSuperElementRigid: dv/dq and the direction along the Euler parameters of the reference node

#3215 (maintainer 2026-11-02: MarkerSuperElementRigid will be revised in future, not touched now).

CLOSED 2026-11-02 as a step, not done: #3215 stays open for the revision of MarkerSuperElementRigid.

Done 2026-11-26 (#3215 resolved): GetRadialKinematics of MarkerSuperElementRigid and MarkerSuperElementPosition through the Euler parameter frame (CObjectSuperElement::GetMarkerRadialKinematics); dv/dq not, it needs the evaluation at other coordinates (#2746), the connectors that request it stay numerical; test_connectorInterface.py case SuperElement. [log](exudynRevisionLog2026c.md#rg9-11-17-3)

#### **CLOSED_RG9.11.18** Evaluate the derivatives of M(q) q_tt and of C_q^T lambda by q as options of the Newton Jacobian

From RG9.11.7: neither is in the Newton Jacobians, also not in the system-wide numerical one, which differentiates the forces. d(M(q) q_tt)/dq is zero for the bodies with a constant mass matrix, e.g. ObjectRigidBody on Lie group nodes, and may matter for ObjectKinematicTree and larger objects (maintainer 2026-11-02); its effect is measured by #3228 (low priority, no step), with the exact Jacobian of SymbolicSystem. d(C_q^T lambda)/dq can matter more; jacobianConnectorDerivative covers d(J^T f)/dq of the connectors, not the constraints. Proposed: an option of newton.numericalDifferentiation, False by default, that adds d(C_q^T lambda)/dq by a local numerical differentiation of the reaction forces of each constraint by its own coordinates, serially; later, for the joints whose reaction forces are the marker Jacobian times a constant direction, by ComputeMarkerDataJacobianDerivative, as for the connectors, in parallel.

CLOSED 2026-11-02 (#3230 resolved, #3201 stays open): constraintReactionDerivative (False), numerical per item, serially; fourBarMechanismIftomm 1058 / 802 iterations with full Newton, the other constrained models unchanged at 1.4 to 2.6 times the time; d(M q_tt)/dq by #3228. [log](exudynRevisionLog2026c.md#rg9-11-18)

### **CLOSED_RG9.12** Contact between primitives: sphere-cylinder, cylinder-cylinder, cylinder-triangle, convex-convex, with a distance output

Maintainer 2026-11-06: further contact primitives built like ObjectContactSphereSphere (without adhesion) and ObjectContactSphereTriangle, prototypes for the revised contact module, with an output of the minimum distance for the path planning of RG21, also when deactivated. Design docs/dev/design/contactPrimitives.md; no issues before it is decided.

Decided (maintainer 2026-11-07, design section 6): GJK and EPA; one contact point first, the data coordinates in blocks per point for the manifold and a later plastic state; the names and parameters of the note; points and triangles as numpy arrays of 3 columns; the Distance output and cUtilities.Distance.

Maintainer 2026-11-07: further primitives - a cylinder inside a cylinder ring (and a journal bearing on it), truncated cones from the outside and inside, cone-triangle, the infinite plane of the triangle contacts, user functions of the contact force; design section 8, its decisions open.

Decided (maintainer 2026-11-07, design section 8.6): infinitePlane as an option; the cone shape and ConeCone, ConeTriangle; the inside contacts as an option of the outside item if possible (recommended: isHollowCylinder1, isHollowCone1 as isHollowSphere1 of SphereSphere; confirmed in RG9.12.12); the journal bearing as a separate item, further models and a user function for others; the user function signature; the order 8.1 and 8.5 with the first items.

CLOSED 2026-11-07: all sub-steps done.

CLOSED again 2026-11-08: the sub-steps RG9.12.18 - RG9.12.30 of the maintainer's review of 2026-11-07 (contact forces drawn, contact.show/contact.color, the revised showcase, the Create functions, the shaken table, the group Contact) and the bugs they found (EPA #3338, #3346, the journal bearing #3345, the polytope blocks #3349) are done.

#### **CLOSED_RG9.12.1** The design of the contact between primitives, decided

CLOSED 2026-11-07 (#3315): docs/dev/design/contactPrimitives.md with the decisions of the maintainer in its section 6 and the data coordinates of section 3.3.

#### **CLOSED_RG9.12.2** The distance kernels: support functions, GJK and EPA, the analytic sphere-cylinder distance, in exudyn.cUtilities

#3317: src/Linalg/GeometryConvex.h with the shapes sphere, capsule, cylinder, box, triangle and convex points; cUtilities.Distance; tests against analytic distances.

CLOSED 2026-11-07 (#3317): src/Linalg/GeometryConvex.h - GJK, EPA with a connected visible set, alternating projections and an outward refinement for cylinders; cUtilities.ConvexShape and Distance; distances to rounding, with a cylinder to about 1e-7 of the size within 1e-6 of contact; convexDistanceTest.py. [log](exudynRevisionLog2026c.md#rg9-12-2)

#### **CLOSED_RG9.12.3** The Distance output of ObjectContactSphereSphere, SphereTriangle and SphereTorus, computed when inactive

CLOSED 2026-11-07 (#3319): Distance, the gap, for the three sphere contacts, computed with activeConnector = False as before; contactDistanceOutputTest.py. [log](exudynRevisionLog2026c.md#rg9-12-3)

#### **CLOSED_RG9.12.4** ObjectContactSphereCylinder, with a test against the analytic case and a drop test

CLOSED 2026-11-07 (#3320): ObjectContactSphereCylinder with the analytic geometry, 3 data coordinates, the contact law shared with SphereTriangle in ContactPrimitiveForce.h, contact.showCylinders; sphereCylinderContactTest.py. [log](exudynRevisionLog2026c.md#rg9-12-4)

#### **CLOSED_RG9.12.5** ObjectContactCylinderCylinder and ObjectContactCylinderTriangle

CLOSED 2026-11-07 (#3329): both items with GJK and EPA, infinitePlane, the output Distance and the contactForceUserFunction; one contact point failed for every line or face contact, so the maintainer decided on the contact points of the cylinders now (up to 4, 12 data coordinates, contactPrimitives.md 3.2); cylinderContactTest.py, two MiniExamples. [log](exudynRevisionLog2026c.md#rg9-12-5)

#### **CLOSED_RG9.12.6** ObjectContactConvexConvex

CLOSED 2026-11-07 (#3331): ObjectContactConvexConvex with points0, triangles0, points1, triangles1 (numpy, checked at Assemble: convex, outward), GJK and EPA on the points without a copy, up to 8 contact points from the faces; convexConvexContactTest.py. [log](exudynRevisionLog2026c.md#rg9-12-6)

#### **CLOSED_RG9.12.7** The contact manifold for flat contacts of ObjectContactConvexConvex

The contact points of the cylinders (caps, sides, a cylinder on a face) came with RG9.12.5; this step keeps the faces of convex shapes.

CLOSED 2026-11-07 (#3331): the face manifold came with RG9.12.6 - the points of one shape over the face of the other whose normal is the contact normal, from both for a face on a face, the 8 deepest, in a stable order. [log](exudynRevisionLog2026c.md#rg9-12-6)

#### **CLOSED_RG9.12.8** Examples of the contact primitives and the theory section of the contact manual

CLOSED 2026-11-07 (#3337): theoryContact.md section 'Contact between primitive shapes' (items, distance, contact points, law, data node, user functions, journal bearing); python/Examples/contactPrimitivesShowcase.py with one body per kind of contact. The Create functions of design section 4 (CreateSphereCylinderContact, ...) are not part of this step. [log](exudynRevisionLog2026c.md#rg9-12-8)

#### **CLOSED_RG9.12.9** The plastic overlap and the adhesion as an option, with a data block of 4 per contact point

CLOSED 2026-11-07 (#3336): contactPlasticityRatio, adhesionCoefficient, adhesionExponent, constantPullOffForce of SphereSphere for CylinderCylinder, CylinderTriangle, ConeCone, ConeTriangle and ConvexConvex; blocks of 4 with the plastic overlap; the law in ContactPrimitiveForce.h (ContactPlasticity); contactPlasticityTest.py. SphereTriangle and SphereCylinder, one point with their own data layout, not yet. [log](exudynRevisionLog2026c.md#rg9-12-9)

#### **CLOSED_RG9.12.10** The option infinitePlane of SphereTriangle, CylinderTriangle and ConeTriangle

CLOSED 2026-11-07 (#3323): infinitePlane of ObjectContactSphereTriangle - the plane of the triangle, one-sided, without edges; for CylinderTriangle and ConeTriangle with these items; sphereTrianglePlaneTest.py. [log](exudynRevisionLog2026c.md#rg9-12-10)

#### **CLOSED_RG9.12.11** Truncated cones: ObjectContactConeCone and ObjectContactConeTriangle

CLOSED 2026-11-07 (#3332): ConvexShapeType::Cone, ObjectContactConeCone and ObjectContactConeTriangle with the contact points of the cylinders; drawn by DrawCylinder(radiusEnd), contact.showCones; coneContactTest.py. [log](exudynRevisionLog2026c.md#rg9-12-11)

#### **CLOSED_RG9.12.12** The contact inside a hollow cylinder and a hollow cone: the flags isHollowCylinder1 of CylinderCylinder and isHollowCone1 of ConeCone

Decided (maintainer 2026-11-07): the flags, as isHollowSphere1 of SphereSphere; the hollow shape keeps its length and the edges at both ends. A check at Assemble that the inner shape fits: cylindersRadii[0] <= cylindersRadii[1]; for the cone, whose radii vary along the axis, the inner cone fits through the seat somewhere - made exact with the geometry (contactPrimitives.md 8.6).

CLOSED 2026-11-07 (#3334): isHollowCylinder1 and isHollowCone1 - on each rim of the inner shape, clipped to the axial range of the hollow one, the point of the eccentricity and the points at +-120 degrees (6 points, 24 data coordinates), the gap normal to the wall; the fit checked at Assemble; the hollow shape drawn as a tube; hollowContactTest.py. [log](exudynRevisionLog2026c.md#rg9-12-12)

#### **CLOSED_RG9.12.13** ObjectJournalBearing on the geometry of the cylinder inside a cylinder: short, long and finite bearing models

CLOSED 2026-11-07 (#3335): ObjectJournalBearing on two rigid markers - the force of the infinitely short (Ocvirk) or long (Sommerfeld) bearing after Flores et al. (2009), selected by exu.JournalBearingModel, the eccentricity ratio limited below 1, a penalty contact beyond the clearance, a forceUserFunction for further models (its example the short bearing); finite bearings as further models; journalBearingTest.py. [log](exudynRevisionLog2026c.md#rg9-12-13)

#### **CLOSED_RG9.12.14** User functions of the contact force for all primitive contacts, also symbolic

CLOSED 2026-11-07 (#3324, #3325): contactForceUserFunction(mbs, t, itemNumber, gap, gap_t, normal, tangentialVelocity, impactVelocity) of SphereTriangle and SphereCylinder, the force on marker 0, also symbolic; the items to come get it; the type names of SphereTriangle and SphereTorus corrected (#3325); contactUserFunctionTest.py. [log](exudynRevisionLog2026c.md#rg9-12-14)

#### **CLOSED_RG9.12.15** The impact model as the enumeration type ContactImpactModel in all contact items

#3327. Maintainer 2026-11-07: impactModel is a number 0, 1, 2 in ObjectContactCoordinate, SphereSphere, SphereTorus, SphereTriangle and SphereCylinder, explained only in its description; an enumeration type as the other types (definitions/enumTypes.py) names the linear, the Hunt-Crossley and the mixed Gonthier/Carvalho-Martins model. Open: whether a number is still accepted (impactModel exists since before 1.11.0, so it is not removed without a deprecation). Before the further items of RG9.12.5 ff. take the parameter, or with them.

CLOSED 2026-11-07 (#3327): exu.ContactImpactModel (Linear, HuntCrossley, GonthierCarvalhoMartins) for impactModel of the 7 contact items and of the Create functions; the integers 0, 1, 2 stay accepted, as the type of MarkerBodyUser.providedMarkerType does, so no deprecation; the value is read back as the enumeration. [log](exudynRevisionLog2026c.md#rg9-12-15)

#### **CLOSED_RG9.12.16** The sign of the output Torque of the sphere contacts

CLOSED 2026-11-07 (#3328): found on the way to RG9.12.5 - Torque of SphereSphere, SphereTriangle, SphereTorus and SphereCylinder was the negative of the friction torque on marker 0, against their Force output and their descriptions; corrected, checked in sphereCylinderContactTest.py (mu m g r about +y while sliding). [log](exudynRevisionLog2026c.md#rg9-12-16)

#### **CLOSED_RG9.12.17** The faces of the cylinders and cones drawn in C++; DrawCylinder draws a truncated cone

CLOSED 2026-11-07 (#3330): the maintainer saw the cylinders of sphereCylinderContactTest.py with flipped faces - EXUvis::DrawCylinder and DrawCone wound every triangle inward against its outward normal (all C++ cylinders, cones, arrows, frame axes); now outward, as exudyn.graphics; radiusEnd draws the truncated cones of RG9.12.11. [log](exudynRevisionLog2026c.md#rg9-12-17)

#### **CLOSED_RG9.12.18** EPA keeps the origin inside its polytope where convex shapes touch on faces

#3338. Found in contactPrimitivesShowcase.py (maintainer 2026-11-07: the cube suddenly penetrates): a cube resting on a box sinks 2 cm at 0.47 s; EPA reaches 128 iterations on the nearly flat side of the Minkowski difference and a thin face turns over.

CLOSED 2026-11-07 (#3338): EPA ran into its 128 iterations on the nearly flat side of the Minkowski difference until a thin face turned over; AddPoint now refuses a vertex already there and a face with the origin outside, EPA starts from the tetrahedron of GJK; 0 of 20000 resting poses fail, the showcase solves 3.6 times faster; resting poses in convexConvexContactTest.py. [log](exudynRevisionLog2026c.md#rg9-12-18)

#### **CLOSED_RG9.12.19** The contact forces drawn as two arrows meeting at the contact point

#3339. Maintainer 2026-11-07: for the new and the existing contact connectors a red arrow on marker 0 and a green one on marker 1, opposite, the heads meeting at the contact point, 3D arrows only; contact.showContactForces and contactForcesFactor used, a missing setting proposed.

CLOSED 2026-11-07 (#3339): with contact.showContactForces the ten primitive contact items (and the journal bearing) draw the force on marker 0 red and on marker 1 green, the heads at each contact point, from the state shown; contact.contactForcesRadius new; not with a user function of the force (render thread); test in test_graphicsData.py. [log](exudynRevisionLog2026c.md#rg9-12-19)

#### **CLOSED_RG9.12.20** contact.show and contact.color as substructures

#3340. Maintainer 2026-11-07: the show and color settings per contact primitive fill up the contact settings; contact.color.cones etc., the same for contact.show; deprecation only for the settings of 1.13.6; the model scripts adjusted.

CLOSED 2026-11-07 (#3340): visualizationSettings.contact.show and contact.color with triangles, spheres, tori, cylinders, cones; the six members of 1.13.6 forward as deprecated, the four added after 1.13 are removed; the models of the repository renamed. [log](exudynRevisionLog2026c.md#rg9-12-20)

#### **CLOSED_RG9.12.21** contactPrimitivesShowcase.py revised for a raytraced picture

#3341. Maintainer 2026-11-07: the ground is not visible, the cube penetrates suddenly (RG9.12.18), the ring on the shaft hardly moves, a tiny disc does not move, the convex example could be more complex, the model loads slowly; shadows and settings for a raytraced screenshot.

CLOSED 2026-11-07 (#3341): floor, ramp, wedge, shaft and bearing drawn; the icosahedron tumbles into a cube, the ring swings on a thin shaft, the rotor floats at the closed-form equilibrium of the short bearing; contact forces drawn, shadows, a switch for the raytracer; frictionProportionalZone 0.01 against stick-slip switching; 3.9 s. Found on the way: #3338, #3345, #3346. [log](exudynRevisionLog2026c.md#rg9-12-21)

#### **CLOSED_RG9.12.22** Create functions for the primitive contacts

#3342. Maintainer 2026-11-07: the Create functions as proposed in the design (docs/dev/design/contactPrimitives.md).

CLOSED 2026-11-07 (#3342): mbs.CreateSphereCylinderContact, CreateCylinderCylinderContact, CreateCylinderTriangleContact, CreateConeConeContact, CreateConeTriangleContact, CreateConvexConvexContact - markers, data node of the right size, item; cylinders and cones by localPosition and localAxis; createPrimitiveContactsTest.py with six bodies at their closed-form heights. [log](exudynRevisionLog2026c.md#rg9-12-22)

#### **CLOSED_RG9.12.23** A test model with all primitive contacts on a shaken table

#3343. Maintainer 2026-11-07: a rectangular table with borders (triangle or convex contacts), shaken by a short translation and rotation so that the objects jump, then at rest; 2 spheres, 2 cylinders, 2 cones, 2 polytopes with all couplings; checks that no object is lost and the solver does not fail; a short time when the test is active.

CLOSED 2026-11-07 (#3343): contactPrimitivesTableTest.py - 8 bodies, 52 contact items by the Create functions, a table shaken by a pulse of 0.2 s; the bodies jump 0.17 m, none is lost, the solver finishes; found #3347 and #3349. [log](exudynRevisionLog2026c.md#rg9-12-23)

#### **CLOSED_RG9.12.24** The contact items as a group Contact in the reference manual

#3344. Maintainer 2026-11-07: the objects are grouped into Body, SuperElement, ...; an additional group for Contact, as there are now more elements.

CLOSED 2026-11-07 (#3344): objectType Contact for the 16 contact items, the rolling disc penalty and the journal bearing; the page Object (Contact) with its general section (principle, data node and active set, Create functions), taken from the Connector page. [log](exudynRevisionLog2026c.md#rg9-12-24)

#### **CLOSED_RG9.12.25** ObjectJournalBearing for both directions of rotation

#3345. Found while revising contactPrimitivesShowcase.py (RG9.12.21): with the bearing axis along -y the rotor turns at -50 rad/s about it and drifts to the clearance; the forces of Flores et al. (2009) hold for a positive w = omega - 2 gammaDot.

CLOSED 2026-11-07 (#3345): the wedge term of the radial film force takes |omega - 2 gammaDot|, the tangential force changes its sign with it; a journal turning either way floats at the mirrored equilibrium (the exact mirror of the squeeze term jumps where w changes sign and fails the Newton iteration); test in journalBearingTest.py. [log](exudynRevisionLog2026c.md#rg9-12-25)

#### **CLOSED_RG9.12.26** EPA refined where it stops before it converges

#3346. Found while revising contactPrimitivesShowcase.py (RG9.12.21): an icosahedron resting on a box fails the discontinuous iteration; EPA, stopped by the guard of RG9.12.18, returns a normal 0.01 rad off a face.

CLOSED 2026-11-07 (#3346): EPA says whether it converged; if not, its result is refined by moving shape 1 out along the normal, as for the cylinders; the resting icosahedron of the showcase keeps the normal of its face; test in convexConvexContactTest.py. [log](exudynRevisionLog2026c.md#rg9-12-26)

#### **CLOSED_RG9.12.27** CreateSphereTriangleContact with trianglePoints as a list and infinitePlane

#3347. Found with the test of the shaken table (RG9.12.23): the list of triangle points is refused by the item, and infinitePlane of #3323 is not an argument.

CLOSED 2026-11-07 (#3347): trianglePoints converted (a list or numpy array, as the docstring said) and the argument infinitePlane; a ball on an infinite plane given as a list in createPrimitiveContactsTest.py. [log](exudynRevisionLog2026c.md#rg9-12-27)

#### **CLOSED_RG9.12.28** The Create functions of the primitive contacts in __all__

#3348. Left from RG9.12.22: tools/checkAll.py reports the six Create functions missing in __all__ of mainSystemExtensions; the gates had stopped at it unnoticed.

CLOSED 2026-11-07 (#3348): __all__ written by tools/checkAll.py --write. [log](exudynRevisionLog2026c.md#rg9-12-28)

#### **CLOSED_RG9.12.29** ObjectContactConvexConvex: the points in contact in the first data blocks

#3349. Found with the test of the shaken table (RG9.12.23): an icosahedron landing flat fails the discontinuous iteration; with 12 candidates for 8 blocks, points of equal height take turns and the order by id moves the points in contact to other blocks.

CLOSED 2026-11-07 (#3349): the kept points take the data blocks deepest first, equal gaps by id, so that the points in contact keep the first blocks; an icosahedron dropped flat in convexConvexContactTest.py. [log](exudynRevisionLog2026c.md#rg9-12-29)

#### **CLOSED_RG9.12.30** The showcase and the table test draw their contact forces

#3350. Found with the group Contact (RG9.12.24): both scripts set connectors.show = False, which hides every contact and so the arrows they switch on.

CLOSED 2026-11-07 (#3350): connectors.show left on in both scripts, the joint of the table not drawn; the arrows inside opaque bodies stay hidden by their layout (heads at the contact point), left to the maintainer. [log](exudynRevisionLog2026c.md#rg9-12-30)

### **CLOSED_RG9.13** Contacts of polytopes with primitives, capsules

CLOSED 2026-11-09 (#3364, #3365, #3366, #3374, #3376): all sub-steps done; the convex hull at the URDF import with #3374. Design docs/dev/design/contactPrimitives.md section 9.

#### **CLOSED_RG9.13.1** A contact between a polytope and a sphere, capsule, cylinder or cone; the check of the convex hull at the URDF import

CLOSED 2026-11-08 (#3364; maintainer 2026-11-08): one item with primitiveType, CreatePrimitiveConvexContact; the hull check at the import moved to #3374. [log](exudynRevisionLog2026c.md#rg9-13-1)

#### **CLOSED_RG9.13.2** The options isCapsule0 and isCapsule1 of ObjectContactCylinderCylinder

CLOSED 2026-11-08 (#3365; maintainer 2026-11-08): capsule on capsule in closed form, on a cylinder by GJK/EPA and the side or cap points; not with a hollow shape. [log](exudynRevisionLog2026c.md#rg9-13-2)

#### **CLOSED_RG9.13.3** graphics.Capsule

CLOSED 2026-11-08 (#3366; maintainer 2026-11-08): one SolidOfRevolution. [log](exudynRevisionLog2026c.md#rg9-13-3)

#### **CLOSED_RG9.13.4** Contact shapes transparent by default

#3376.

### **CLOSED_RG9.14** Add helical joints: a screw joint and a point on a helix

#3415 (maintainer 2026-11-11: a regular C++ joint like GenericJoint for a screw, which also works for a motion on a screw curve with a radial offset to the axis, and so on a circle; the parts of the joint lockable separately; the constraint formulation, the options, one or two joints and their names to be analysed first, in a design file).

CLOSED 2026-11-11: ObjectJointHelicalZ with its test and create function; the point on a helix and the further proposals of the analysis not further considered - a general curve joint later, with the curve markers on deformable bodies (maintainer 2026-11-11).

#### **CLOSED_RG9.14.1** Analyse the formulation, the options and the names of the helical joints

CLOSED 2026-11-11 (#3415): docs/dev/design/helicalJoint.md - two joints, ObjectJointHelicalZ (the rigid screw about z, the coupling d_z - h phi with the angle on the branch nearest d_z/h: no state, one root, h = 0 the revolute joint; 5 lockable equations) and ObjectJointPointOnHelixZ (the point of marker 1 on a helix of radius r, orientation free; h = 0 the circle); the sub-steps proposed there wait for the maintainer's decision. [log](exudynRevisionLog2026c.md#rg9-14-1)

#### **CLOSED_RG9.14.2** ObjectJointHelicalZ: the definition, the equations with analytic rows and the velocity level, the outputs, the drawing, the MiniExample

#3421 (maintainer 2026-11-11: RG9.14.2-RG9.14.4 to be done; the point on a helix and the further proposals of the analysis are not further considered - a general curve joint, along a curve of 3rd or 5th order in space with a screw motion as option, is to come later, together with the curve markers on deformable bodies).

CLOSED 2026-11-11 (#3421): ObjectJointHelicalZ - 5 equations, the coupling d_z - h phiTilde on the branch nearest d_z/h, analytic rows, the velocity level, lambda_i on a free equation, the outputs with the continuous angle, the thread drawn; the design note to docs/dev/internals/helicalJoint.md with the point on a helix as not built. [log](exudynRevisionLog2026c.md#rg9-14-2)

#### **CLOSED_RG9.14.3** helicalJointTest.py: ObjectJointHelicalZ against the analytic screw, ObjectJointUser and the reduced joints

#3422.

CLOSED 2026-11-11 (#3422): the analytic screw through 2.5 turns at index 3 and 2 for h = +-0.05 (1.2e-3, the integration error), ObjectJointUser 1.3e-14, ObjectJointRevoluteZ and the cylindrical ObjectJointGeneric the same bits, a static solve 1e-16, the refusals. [log](exudynRevisionLog2026c.md#rg9-14-3)

#### **CLOSED_RG9.14.4** mbs.CreateHelicalJoint

#3423.

CLOSED 2026-11-11 (#3423): as CreateRevoluteJoint with pitch and constrainedAxes; the design notes of closed steps (contactPrimitives.md, flatArray.md, robotPlanning.md) moved to internals. [log](exudynRevisionLog2026c.md#rg9-14-4)

### **CLOSED_RG9.15** ObjectContactCurveCircles finalized: the polynomial segments, the fixes, representative tests

Maintainer 2026-11-21: finalize ObjectContactCurveCircles before 1.14, in particular the polynomial enhancements of the linear segments; an evaluation first, then representative tests and the analysis whether it does what is expected. Design: docs/dev/design/contactCurveCircles.md.

CLOSED 2026-11-22: all sub-steps done (#3624, #3625, #3634, #3635); the item has polynomial segments, the integral and the point model, the contact regions in the data node, the friction torque, outputs per circle and on the curve body, an analytic Jacobian; the explicit solvers are RG4.45.

#### **CLOSED_RG9.15.1** Evaluate the item, the polynomial segments and the tests

CLOSED 2026-11-21 (#3624): docs/dev/design/contactCurveCircles.md sections 2, 3, 5 - polynomialData refused by the pre-assemble check and only drawn; the polynomial segments as a normal deflection of the chord (cubic: end slopes, quintic: end curvatures), the closest point by the roots of a polynomial of degree 5 or 9, one contact point per circle; found: the circle forces with the Jacobian of marker 1 (#3625), the contact side described twice differently, no friction torque on the circle body, the numerical Jacobian over all circle bodies inside the double loop; the questions of section 6 wait for the maintainer.

[log](exudynRevisionLog2026c.md#rg9-15-1)

Revised 2026-11-21 (maintainer: a point contact is too rough, e.g. a roller in a seat of a slightly larger radius; one clear concept for all segments, with multiple contacts): contactCurveCircles.md section 3 - the force from the potential of a Winkler bedding along the curve, the penetration radial to the circle, integrated over the intervals inside the circle (ends by polynomial roots, Gauss points), for straight, cubic and quintic segments; no data node; outputs per circle; questions 1-2 of section 6 wait for the maintainer.

Revised again 2026-11-21 (maintainer: the integral and the point model and contactModel 0 as integral decided; the data node stays, as Newton alternates between a soft state without contact and a stiff one with it): contactCurveCircles.md section 3.4 - the active set frozen during Newton as in the other contact items, the state up to maximumContactRegions intervals of the curve parameter per circle, the forces on the frozen regions with their sign (pulling within an iteration), the error of the discontinuous iteration from the gained or lost regions; questions 1-2 of section 6 wait for the maintainer.

#### **CLOSED_RG9.15.2** The fixes: the Jacobian of the circle markers, the contact side; tests of offset circle markers

#3625. contactCurveCircles.md section 2.1.

[log](exudynRevisionLog2026c.md#rg9-15-2)

CLOSED 2026-11-22 (#3625): the force of circle i through the Jacobian of marker 1+i at its own columns, circles on bodies of different kinds; the contact side said alike; contactCurveCirclesMarkersTest.py.

#### **CLOSED_RG9.15.3** One contact model for all segments: the penetration integral of a bedding along the curve, with polynomial segments

contactCurveCircles.md section 3; the pre-assemble check accepts polynomialData; the tests of section 5 (polynomial bowl, cubic bump, cam follower).

The friction torque on the circle body moved here from RG9.15.2 (2026-11-22), as it belongs to the friction of the new model (section 3.3). Found in RG9.15.2: a circle at rest on the curve with the numerical Jacobian stalls Newton at a residual near 1e-9, above the default newton.absoluteTolerance 1e-10, so that the discontinuous iteration fails (also contactCurveCirclesFrictionTest.py with v0 = 0); to be checked again with the new model and the analytic Jacobian (RG9.15.4).

#3634. [log](exudynRevisionLog2026c.md#rg9-15-3)

CLOSED 2026-11-22 (#3634): the segments, the two models, the regions in the data node with the discontinuous iteration, friction with its torque, the outputs per circle and on the curve body; contactCurveCirclesModelsTest.py against analytic results.

#### **CLOSED_RG9.15.4** The analytic Jacobian and a box filter, measured on the chain

contactCurveCircles.md section 2.1, point 4; the remark that the item requires further testing removed when the tests pass.

CLOSED 2026-11-22 (#3635): the Jacobian by automatic differentiation of the forces of each circle by its 8 local inputs and the chain rule through the markers, the closest point of the point model finished by Newton steps, the regions of all circles with a bounding circle of the curve; the Jacobian of the chain 70 times faster, full Newton 16 times; test_systemJacobians.py; the tests at the default Newton tolerance; [REQUIRES FURTHER TESTING] removed. [log](exudynRevisionLog2026c.md#rg9-15-4)

#### **CLOSED_RG9.15.5** ObjectContactCurveCircles: the texts of its visualization tiling and of its switching corrected

#3714, found when the design note contactCurveCircles.md moved into internals/contactCurveCircles.md.

CLOSED 2026-11-25 (#3714). [log](exudynRevisionLog2026c.md#rg3-design-notes-2026-11-25)

### **CLOSED_RG9.16** Roller chain drives: the sprocket profile, its drawing, the initialization of a chain

#3631 (#2106 closed as superseded). Maintainer 2026-11-21: as the test case of ObjectContactCurveCircles, a machines function or class for the geometry of a roller chain sprocket (the circular seating and the outer profile) with a graphics function, as for the involute gears; the chain example adapted; a function or class to initialize chain drives, like the reeving system but with a slack section, as a chain cannot be pretensioned to its length; a recommendation first. Design: docs/dev/design/contactCurveCircles.md section 4.

CLOSED 2026-11-22: all sub-steps closed; the axial chamfer of graphics.RollerChainSprocket is not done (the drawing is a plain extrusion).

#### **CLOSED_RG9.16.1** Recommend the sprocket, the chain links and the initialization of chain drives

CLOSED 2026-11-21 (#3624): contactCurveCircles.md section 4 - the ISO 606 tooth form (from secondary sources), machines.RollerChainSprocket with the segments for the contact, graphics.RollerChainSprocket and RollerChainLink, machines.RollerChainDrive (tight spans by the phases of the sprockets, the slack span on an arc of equal chords, or the centre distance or a tensioner), a test of the polygon effect; the questions of section 6 wait for the maintainer.

[log](exudynRevisionLog2026c.md#rg9-16-1)

Revised 2026-11-21 (maintainer: the class, a sprocket on its own, the arc; #2106 closed): RollerChain, RollerChainSprocket and RollerChainDrive; the tooth form after DIN 8196 from Schlecht, Maschinenelemente 2, chapter 22, checked against the first version; the chain dimensions of the ISO 606 preview; questions 2-4 of section 6 wait for the maintainer.

#### **CLOSED_RG9.16.2** machines.RollerChain, machines.RollerChainSprocket, graphics.RollerChainSprocket and graphics.RollerChainLink

#3631. contactCurveCircles.md section 4.1; the tooth form checked against ISO 606.

CLOSED 2026-11-22 (#3631): rollerChainDimensions (05B to 32B), RollerChain with FromStandard, RollerChainSprocket with the limits of DIN 8196 and the profiles mean/minimumGap/maximumGap, its outline and polynomial contact segments; graphics.RollerChainSprocket and RollerChainLink; the 08B z = 17 values of the design note reproduced. [log](exudynRevisionLog2026c.md#rg9-16-2)

#### **CLOSED_RG9.16.3** machines.RollerChainDrive: the poses of the links, the phases of the sprockets, the slack span; the items created

#3631. contactCurveCircles.md section 4.2.

CLOSED 2026-11-22 (#3631): RollerChainDrive - the tight spans of whole links ending in a seat (the phases), the slack span on an arc of equal chords, slackSpan, slackSide, nLinks; CenterDistance for two sprockets; CreateItems with the links, joints and one ObjectContactCurveCircles per sprocket; a tensioner is a sprocket of the path on its own body. [log](exudynRevisionLog2026c.md#rg9-16-2)

#### **CLOSED_RG9.16.4** The chain example rebuilt, and a test model of the polygon effect

#3631. contactCurveCircles.md section 4.3.

CLOSED 2026-11-22 (#3631): chainDriveExample.py rebuilt (17/25 teeth and a tensioner of 12 on a spring-loaded arm); rollerChainDriveTest.py: the sprocket values, the drive geometry, the transmission ratio of a simulated 12/18 drive. The polygon effect was not reached and is RG9.16.5. [log](exudynRevisionLog2026c.md#rg9-16-2)

#### **CLOSED_RG9.16.5** A test model of the polygon effect of a roller chain drive

#3636. Not reached in RG9.16.4: the speed of a link in the tight span scatters by about 10 %, more than the 3.4 % of the polygon effect of z = 12 (contactCurveCircles.md section 4.4, the log of RG9.16.2).

CLOSED 2026-11-22 (#3636): rollerChainPolygonEffectTest.py - a winch (sprocket z = 12 at constant speed, the chain end pinned on it, the strand to a slider pulled by a force), the speed of the slider against the exact kinematics: ratio min/max 0.96425 against 0.96349, RMS error 0.29 % of omega r. The closed drive of RG9.16.4 rattles because both sprockets fix the tight span. [log](exudynRevisionLog2026c.md#rg9-16-5)

#### **CLOSED_RG9.16.6** rollerChainPolygonEffectTest.py: the scopes of the polygon effect

#3637, maintainer 2026-11-22: the test shows the effect when run alone - 10 links on the sprocket, 0.8 s outside the test suite, the scopes of the speed and the acceleration of the slider against the exact ones (with the bounds $\omega r$ and $\omega r \cos(\pi/z)$) and of the vertical speed of the strand, below the model; the checks on the window 0.15 s to 0.4 s in both runs.

CLOSED 2026-11-22. [log](exudynRevisionLog2026c.md#rg9-16-6)

### **CLOSED_RG9.17** exu.diagnostics: the counts and records of what happened in a run

`exu.diagnostics`: counts and records of what happened in a run, in the categories `localIterations`, `itemWarnings`, `solver`, `deprecation`, with `reportLevel`, `GetRecords()`, `Summary()`; the one-time item warnings, the counters of `exu.special.solver` and `exu.sys['deprecationUse']` moved onto it. Requested by the maintainer 2026-11-22 (curveMarkers.md section 5); the curve and surface items of RG23 and RG24 report their local iterations through it.

#3638, approved 2026-11-22 as proposed. CLOSED 2026-11-22: a mutex on the path of an event, the lines printed by the main thread after a step; test model diagnosticsTest.py, solver.md. [log](exudynRevisionLog2026c.md#rg9-17)

### **CLOSED_RG9.18** The solution stored in memory: storeInternal, a size limit, GetSolutionData, SolutionViewer without a file

#3710. Maintainer 2026-11-24: the coordinates kept in memory as the sensors with storeInternal, with the writePeriod, append and export of the solution file; a storage class with rows of their own sizes; a size limit in MB (50, -1 unlimited) with a warning; mbs.GetSolutionData from the memory or the file; SolutionViewer without a file, used by the test models. Design docs/dev/design/solutionStorage.md, with the open questions Q1-Q4 and the proposed sub-steps.

Decided 2026-11-25 (design note section 4): internalSizeLimit 0 for no limit; the settings in solution; keep the beginning and stop at the limit, with a printed warning; mbs.GetSolutionData; the test models that write a file only for their SolutionViewer switch in one step, and the test models since October 2026 with a meaningful visual representation store their solution internally.

#### **CLOSED_RG9.18.1** SolutionStorage, solution.storeInternal and internalSizeLimit, the writing of the solvers, the limit and its warning

#3710; with #3712, the column count of the ODE1 velocities in the header of the solution file.

CLOSED 2026-11-25 (#3712): SolutionStorage, the settings, the solvers write the rows to the file and/or the memory, the limit with its warning; solutionStorageTest.py. [log](exudynRevisionLog2026c.md#rg9-18-1)

#### **CLOSED_RG9.18.2** mbs.GetSolutionData, mbs.ResetSolutionData, SolutionViewer without a file; the documentation

CLOSED 2026-11-25: mbs.GetSolutionData, ResetSolutionData, SetSolutionState with rows of any size, SolutionViewer from GetSolutionData; solver.md, The solution in memory. [log](exudynRevisionLog2026c.md#rg9-18-1)

#### **CLOSED_RG9.18.3** The test models from solution files to storeInternal; the SolutionViewer in the test models since October 2026

CLOSED 2026-11-25 (#3710): about 200 test models keep their solution in memory for the SolutionViewer, none of them writes a file in the suite; six viewers that showed the wrong run or nothing fixed; new viewers in nine models. [log](exudynRevisionLog2026c.md#rg9-18-3)

#### **CLOSED_RG9.18.4** The test models without a viewer that still write a solution file in the suite

#3715, found in RG9.18.3: about 45 older models never set solution.file.write; three set it True without reading the file.

2026-11-25: 44 models changed, 26 of them with a SolutionViewer on the solution in memory; the models that test or read the file keep writing it. [log](exudynRevisionLog2026c.md#rg9-18-4)

### **CLOSED_RG9.19** Warnings of the C++ core and of the Python library through exudyn.diagnostics: counted, stored, suppressed alike, summarized in the test logs

#3711. Maintainer 2026-11-25: a warning raisable from Python as from C++, one mechanism with one suppression, unification rather than new functionality; each printed warning counted and stored (at most about 1000 records), the counts per class after a run and as text; the test logs print the counts per category and the totals, growing counts are analyzed. Exceptions are not touched. Design docs/dev/design/warnings.md: the inventory (70 PyWarning, about 110 printed warnings of the library, 2 warnings.warn), the category warnings of exudyn.diagnostics, PyWarning(event, message), exudyn.diagnostics.Warn, config.suppressWarnings for all printing, the logs with a baseline; questions Q1-Q4, sub-steps 1-4.

2026-11-25: done in RG9.19.1; open: RG9.19.2. [log](exudynRevisionLog2026c.md#rg9-19-done)

#### **CLOSED_RG9.19.1** The category warnings, PyWarning with its event, diagnostics.Warn, the library migrated, the counts in the test logs, the documentation

#3711, 2026-11-25 (maintainer: Q1-Q4 as recommended): the design note sub-steps 1-4 in one step; the solver category prints each event once, so that the PARDISO fallback and the initial constraint violations stay visible without a second PyWarning. [log](exudynRevisionLog2026c.md#rg9-19-done)

#### **CLOSED_RG9.19.2** The Python library: wrong or doubled warnings, ERROR prints that do not raise

#3716, found in RG9.19.1: the triangle inequality checked twice in RigidBodyInertia, SolidOfRevolution nTiles, the convexity check of Generatrix2Polynomial, ERROR prints that continue (basicUtilities, FEM, GUI, resultsMonitor), a few warnings without Warn.

Done 2026-11-25 by the maintainer's answers: checked once, nTiles at least 2, the convexity check inverted, the ERROR prints that matter raise, the others warn; FEMinterface.CheckConsistency left open (a return value or an exception). [log](exudynRevisionLog2026c.md#rg9-19-2)

## **CLOSED_RG10** Tooling and process

exudev, the issue tracker, the generators, the checks of the commit gate, CI. Open without a step: #2541 (`exudyn.config`
and `exudyn.special` are in no stub file).

### **CLOSED_RG10.29** Fix what the 1.13 release left to do in the release tooling

CLOSED 2026-10-10: all sub-steps done (#2915, #2916, #2922-#2928).

#### **CLOSED_RG10.29.1** Keep the stub files unchanged in the release build, so that it tags

CLOSED 2026-10-10 (#2915): `createStubFiles.py` writes a stub only when its text changes.

#### **CLOSED_RG10.29.2** Ignore *.synctex and refuse new tracked files above a few MB at commit

CLOSED 2026-10-10 (#2916): `*.synctex` ignored; the pre-commit hook refuses a new file above 6 MB.

#### **CLOSED_RG10.29.3** Rehearse a release on GitHub as a release build, by hand and weekly

CLOSED 2026-10-10 (#2922): `EXUDYN_RELEASE_BUILD=1` builds as a release; *Run workflow* input *build as a release*; weekly run on `master`.

#### **CLOSED_RG10.29.4** Write the home directory as %USERPROFILE% or ~ in the test logs

CLOSED 2026-10-10 (#2923): the runners write the home directory as %USERPROFILE% or ~ into their logs.

#### **CLOSED_RG10.29.5** Decide what the release notes of a minor release contain

CLOSED 2026-10-10 (#2924): three lines to the revisions chapter and the issues, no details, no summary (maintainer). [log](exudynRevisionLog2026c.md#rg10-29-5)

#### **CLOSED_RG10.29.6** Check the links of README.rst and of the PyPI description in the commit gate

CLOSED 2026-10-10 (#2925): `tools/checkLandingPages.py` in `exudev generate --all-checks`.

#### **CLOSED_RG10.29.7** Run the fast-module suite weekly and renew its reference set with the regular one

CLOSED 2026-10-10 (#2926): weekly `exudev build --complete --fast` (3.13 in a dev version); WORKFLOW.md: a moving reference moves in both sets.

#### **CLOSED_RG10.29.8** Add a dependency group release with twine 6.1 or newer

CLOSED 2026-10-10 (#2927): dependency group `release` (twine>=6.1, pkginfo>=1.12).

#### **CLOSED_RG10.29.9** Add Python 3.15 to GitHub CI, the version matrix and the documentation

CLOSED 2026-10-10 (#2928): cp315 in GitHub CI (cibuildwheel 4.3.0), GitLab, the exudev matrix and the documentation.

#### **CLOSED_RG10.29.10** Repair and test the manylinux wheel of this version, not the first one in dist/manylinux

CLOSED 2026-10-10 (#2955): `buildManylinux.sh` selects the wheels by version.txt. [log](exudynRevisionLog2026c.md#rg4-1-3-4)

### **CLOSED_RG10.30** Manage the revision plan with planManager.py

CLOSED 2026-10-10 (#2929): `docs/revision/planManager.py` checks the plan, writes the open steps and the groups table, lists, shows, adds and changes steps; revision2026b closed, its open steps carried over.

### **CLOSED_RG10.31** Let exudev scripts --fix rewrite what the checker can decide, and ask for the rest

CLOSED 2026-10-10 (#2938, #2939).

#### **CLOSED_RG10.31.1** Add the imports a star import no longer provides, of the moved names and of the submodules

CLOSED 2026-10-10 (#2938).

#### **CLOSED_RG10.31.2** Replace the removed vector helpers, GraphicsData aliases and colors, rewriting the call where its form changes

CLOSED 2026-10-10 (#2938).

#### **CLOSED_RG10.31.3** Rewrite the deprecated module functions, the SystemContainer methods and the old default solution file

CLOSED 2026-10-10 (#2938): `exu.SolveDynamic(mbs, s)` -> `mbs.SolveDynamic(s)`, `SC.GetRenderState()` -> `SC.renderer.GetState()`, the renderer functions with the one SystemContainer of a script.

#### **CLOSED_RG10.31.4** Convert the value of a deprecated argument whose replacement takes another value

CLOSED 2026-10-10 (#2938): `eulerParametersRef=ep` -> `rotationMatrixRef=EulerParameters2RotationMatrix(ep)`; before, `--fix` renamed only the argument.

#### **CLOSED_RG10.31.5** Move the files a script writes without a directory into solution/

CLOSED 2026-10-10, decided by the maintainer: reported only - a script often reads its own file back.

#### **CLOSED_RG10.31.6** Remove the statements and arguments that have no effect any more

CLOSED 2026-10-10 (#2939): deleted - dummy and removed settings, removed arguments, visualization parameters of items that draw nothing; `AttachToRenderEngine`/`DetachFromRenderEngine` kept (maintainer).

#### **CLOSED_RG10.31.7** Rewrite the deprecated library functions whose arguments change, such as BrickXYZ to Brick

CLOSED 2026-10-10 (#2939): `BrickXYZ` -> `Brick(centerPoint, size)`, computed where the corners are numbers; `MecanumXYphi2WheelVelocities` and `rotationMarker0` stay reported.

#### **CLOSED_RG10.31.8** Decide how --fix writes: in place, with a backup, or into a copy

CLOSED 2026-10-10 (#2939): in place, the original kept once as `<script>.py.bak` (maintainer).

#### **CLOSED_RG10.31.9** Rewrite GraphicsDataRectangle and GraphicsDataOrthoCubeLines as graphics.Brick drawing edges only

CLOSED 2026-10-10 (#2941): the rectangle with size 0 in z, `addFaces=False, addEdges=True`, its color as `edgeColor`.

#### **CLOSED_RG10.31.10** Say that --check failed because the scripts need changes, not because of an error

CLOSED 2026-10-10 (#2942): a closing line of the checker, the verdict 'FAILED: scripts need changes', and a note for conda's ERROR line in every exudev step.

#### **CLOSED_RG10.31.11** Drop conda's ERROR line from the scripts check and keep its exit code

CLOSED 2026-10-10 (#2943): the step reads its output through a filter without that line; every verdict starting with FAILED sets the exit code of exudev.

#### **CLOSED_RG10.31.12** Replace AddRigidBody by mbs.CreateRigidBody and read the node from the body

CLOSED 2026-10-10 (#2944): arguments renamed, rotationParameters as the rotation matrix of the node type; `[n, b] =` and `rb[0]`/`rb[1]` read the node with `mbs.GetObject(b)['nodeNumber']`.

#### **CLOSED_RG10.31.13** Replace AddRevoluteJoint and AddPrismaticJoint by the Create functions, and drop CSRtoScipySparseCSR around the FEM matrices

CLOSED 2026-10-10 (#2945): the markers read with `mbs.GetObject(joint)['markerNumbers']`; a function of the script with a library name is not the library's.

#### **CLOSED_RG10.31.14** Move rotationMarker0/1 into the localHT of the marker, give CreateRigidBody the NodeType itself, and rename the removed HT

CLOSED 2026-10-10 (#2946): where the marker is created in the script and used by this item only; the lecture files that are left fixed by hand.

### **CLOSED_RG10.32** Mark open issues as deferred until a date in the issue tracker

CLOSED 2026-10-17 (#3024; maintainer: a delayed issue, the plan step closes): `deferredUntil`, `exudev issue defer`,
list --open and triage leave a deferred issue out, CheckStore checks the field, planManager names the deferred
issues and their steps. [log](exudynRevisionLog2026c.md#rg10-32)

### **CLOSED_RG10.33** Let exudev clean remove the tool caches and the other output in the root

CLOSED 2026-10-27 (#3122; maintainer: the temporary directories in the root, removed by exudev clean): the caches of
pytest, ruff and mypy, `_buildpdf` and `solution/` by default, `bin/` and `msvc/x64/` with `--vs`.
[log](exudynRevisionLog2026c.md#rg10-33)

#### **CLOSED_RG10.33.1** Write the pytest cache into build/

CLOSED 2026-10-27 (#3123; maintainer: yes, the pytest cache under build/): `cache_dir = 'build/.pytest_cache'` in
pyproject.toml, removed by exudev clean. [log](exudynRevisionLog2026c.md#rg10-33-1)

#### **CLOSED_RG10.33.2** Write the ruff cache into build/

CLOSED 2026-10-27 (#3124; maintainer: move the ruff cache into build; the solution directory of the root: watch whether it
comes back): `cache-dir = "build/.ruff_cache"` in pyproject.toml, removed by exudev clean.
[log](exudynRevisionLog2026c.md#rg10-33-2)

#### **CLOSED_RG10.33.3** Keep the output of the models pytest runs out of the root

CLOSED 2026-10-28 (#3127; maintainer: solution/: raise an issue and fix now): python/testing/conftest.py sets
EXUDYN_OUTPUTDIRECTORY to `build/pytestOutput/<worker>` unless it is set; a fixture `noOutputDirectory` for the tests
of absolute file names and of the defaults; removed by exudev clean. [log](exudynRevisionLog2026c.md#rg10-33-3)

### **CLOSED_RG10.34** Order issues resolved in the same minute by their resolution in the check of the stored versions

#3491. Found in RG6.27: the pytest gate reported #3411 as a moved version; #3487 and #3411 were resolved in the same minute (07:45), in this order, and CheckStoredVersions ordered the tie by the numbers.

CLOSED 2026-11-13 (#3491): ties of dateResolved ordered by the stored version, the order the tracker wrote; test_issueTracker.py passes. [log](exudynRevisionLog2026c.md#rg6-27)

### **CLOSED_RG10.35** The pre-push hook judges a push to GitHub by the ref it creates there

#3492. Found by the maintainer at the release rehearsal (2026-11-13): git push github v2-dev:release/1.14 was refused, because the hook checked the local ref v2-dev.

CLOSED 2026-11-13 (#3492): the remote ref is checked; simulated pushes: v2-dev:release/1.14, master, a tag and deleting release/1.14 pass; v2-dev, deleting v2-dev and release/1.14:v2-dev are refused; pushes to origin unchecked. [log](exudynRevisionLog2026c.md#rg10-35)

### **CLOSED_RG10.36** The test suite of the Windows wheels on GitHub with the tolerance of another compiler

#3495. Release rehearsal of 1.14 (2026-11-13, 1.13.629): Ubuntu x86-64 and ARM passed; Windows cp310, cp311, cp313 failed by modelLibraryTest (3.6e-13) or userTetrahedronTest (5.7e-14, 1 ulp) against the absolute Windows tolerance 5e-14 - windows-2025 builds with MSVC 14.51 (Visual Studio 2026), the references come from MSVC 14.44; macOS cp312 and cp313 by contactPrimitivesTableTest (8.5e-4).

CLOSED 2026-11-13 (#3495): runTestSuite.py --other-compiler (testRunnerTools.BaseTolerance(otherCompiler): 3e-11 on Windows, as Linux and macOS), passed by the Windows test-command of pyproject.toml; the local suite with the flag passes (344 + 108); contactPrimitivesTableTest in UnresolvedOnMacOS until #3496. [log](exudynRevisionLog2026c.md#rg10-36)

### **CLOSED_RG10.37** The parallel test suite: the long models first, one BLAS thread per model, cheaper slow models

#3497. Maintainer 2026-11-13: exudev test --parallel 32 takes 70-90 s, a few models take 20-30 s; check them, run the long ones first, reduce their integration time or complexity (the values may move).

CLOSED 2026-11-13 (#3497): parameterConversionTest 30 -> 1.7 s (the probes on the structure that owns the leaf, 6326 outcomes unchanged), symbolicImplicitRungeKuttaTest 28 -> 17.5 s (references with fewer steps, Radau5 for the ODE1 reference, a solve not repeated; result unchanged), energiesFlexibleBodiesTest 12 -> 2.3 s (0.25 s simulated, reference moved); RunModelsInParallel starts SlowTests() first, longest first, and gives each model one BLAS thread (abaqusImportTest 1 s alone, 21 s in parallel before); SlowTests() updated (also --fast); --parallel 32: 29.5 s here. The remaining symbolic models are slow by #3498. [log](exudynRevisionLog2026c.md#rg10-37)

## **OPEN_RG11** Misc

What belongs to no group, including what was left of revision2026b groups 12 to 18. Put off, by decision of
the maintainer: MiniExamples of the FFRF objects (#2732, with tetrahedral elements), the $\partial(\Cm_\qv\tp\lambdav)/
\partial\qv$ term of the joints and `GeneralContact` on the marker interface (#2745), a translation in the `localHT`
of `MarkerNodeRigid`, and `GetPosition2D` of a planar frame (#2809).

### **CLOSED_RG11.4** Extend the Python interface: dictionaries, URDF import, MatrixContainer

From revision2026b group RG12.

CLOSED 2026-11-10: RG11.4.1 to RG11.4.7 done.

#### **CLOSED_RG11.4.1** Add GetDictionary and SetDictionary to the renderer and exudyn.config

CLOSED 2026-11-05 (#2075): SC.renderer.GetDictionary/SetDictionary with the materials, the static graphics of the scopes and the render states of the enabled views; exudyn.config had them (#2685); GraphicsMaterialList.GetDict fixed. rendererDictionaryTest.py. [log](exudynRevisionLog2026c.md#rg11-4-1)

#### **CLOSED_RG11.4.2** Accept the visualization of an item as its VItem class or as a dict

#2342 (replaces `CopyDictLevel1`).

CLOSED 2026-11-09 (#2342): None, the V class or a dict of the non-default parameters; an unknown parameter is a ValueError; CopyDictLevel1 removed; itemVisualizationArgumentTest.py. [log](exudynRevisionLog2026c.md#rg11-4-2)

#### **CLOSED_RG11.4.3** Read scene and collision information, tool transformations and parent indices in the URDF import

CLOSED 2026-11-09: collision #3382, tool frame #3356, parent names and numbers stored (#1931, #1932, #1941 closed); what is left in RG11.4.5.

#### **CLOSED_RG11.4.4** Link MatrixContainer to scipy, numpy and NGsolve matrices, and store the lists in HDF5

#782 (NGsolve, with its coordinate order), #1892 (`Vector3DList` and the others in the HDF5 load and save); the scipy CSR matrices are there (#1863 closed).

CLOSED 2026-11-09 (maintainer 2026-11-09): numpy and scipy were there, HDF5 done (RG11.4.4.2), NGsolve not wanted (#782 closed).

##### **CLOSED_RG11.4.4.1** Evaluate numpy, scipy and HDF5 for MatrixContainer and the lists

CLOSED 2026-11-09, evaluation: numpy and scipy CSR are accepted by MatrixContainer already (#1863), nothing to do; NGsolve not wanted, close #782; SaveDictToHDF5 refuses Vector2D/3D/6DList, Matrix3D/6DList and MatrixContainer (#1892), about 30 lines and a test model. **Recommendation: do #1892 as a sub-step, close #782, then close RG11.4.4.** [log](exudynRevisionLog2026c.md#rg11-4-4-1)

##### **CLOSED_RG11.4.4.2** Store the exudyn lists and MatrixContainer in HDF5

CLOSED 2026-11-09 (#1892): SaveDictToHDF5/LoadDictFromHDF5 with Vector2D/3D/6DList, Matrix3D/6DList and MatrixContainer, dense and sparse, also in lists; hdf5ExudynTypesTest.py. [log](exudynRevisionLog2026c.md#rg11-4-4-2)

#### **CLOSED_RG11.4.5** Images in dicts: the textures of graphics data and of the renderer to and from a dict

CLOSED 2026-11-05 (#3268): SC.renderer.GetTexture(name) as a dict of name, image, interpretation and flags; 'textures' in the dicts of the renderer, the SystemContainer and Robot, added again by their SetDictionary; rendererDictionaryTest.py and robotDictionaryTest.py extended. [log](exudynRevisionLog2026c.md#rg11-4-5)

#### **CLOSED_RG11.4.6** SC.GetDictionary without the deprecation warning of SC.GetRenderState

CLOSED 2026-11-06 (#3271): SC.GetDictionary/SetDictionary call renderer.GetState/SetState; rendererDictionaryTest.py checks for no warning. [log](exudynRevisionLog2026c.md#rg11-4-6)

#### **CLOSED_RG11.4.7** Read visual primitives and the base link names in the URDF import, check the order of the links

CLOSED 2026-11-10 (#3393): the visual boxes, cylinders and spheres drawn, baseLinkNames, the links with each parent before its children. [log](exudynRevisionLog2026c.md#rg19-16)

### **CLOSED_RG11.5** Document single items that the general pages did not reach

CLOSED 2026-11-09 (#625, #626, #627, #987, #2325; maintainer 2026-11-09: the contact of circle and cable and the ALE cable stay short): the figure of the rigid body, the axes of the rotation constraints of ObjectJointGeneric, the terms and output of the ALE cable; ObjectContactFrictionCircleCable2D already had its description, equations and figure.

#### **CLOSED_RG11.5.1** The impact models of the penalty contacts by the names of ContactImpactModel in their descriptions

CLOSED 2026-11-10 (#3395; maintainer 2026-11-09): ObjectContactSphereSphere names the three cases by ContactImpactModel.Linear, HuntCrossley and GonthierCarvalhoMartins, SphereTorus, SphereTriangle and SphereCylinder name them and link the type. [log](exudynRevisionLog2026c.md#rg6-21)

### **CLOSED_RG11.6** Write the joints and their Jacobians on homogeneous transformations

#2884, with the documentation of the Jacobians (#845): the constraints as functions of $\Hm_0^{-1}\Hm_1$, one
implementation for the joints instead of one each. From revision2026b group RG14.

CLOSED 2026-11-10: RG11.6.3 and RG11.6.4 done; the 2D, sliding and rolling joints keep their own equations (RG11.6.2).

#### **CLOSED_RG11.6.1** Document localPosition of the rigid body markers and rotationMarker0/1 of the joints and connectors as deprecated

#3179 (maintainer 2026-10-31: localHT of the rigid body markers is there to remove rotationMarker0/1 from the joints
and connectors; as rotationMarker0/1 are used frequently, no warning yet, but the documentation says that they and
localPosition of the rigid body markers are deprecated and will be removed).

CLOSED 2026-11-02 (#3179 resolved): the descriptions of rotationMarker0/1 of the five joints and connectors and of localPosition of MarkerBodyRigid and MarkerKinematicTreeRigid; no warning; revisions.md. [log](exudynRevisionLog2026c.md#rg11-6-1)

#### **CLOSED_RG11.6.2** Evaluate the joints on homogeneous transformations and the documentation of their Jacobians

CLOSED 2026-11-09, evaluation: the 3D joints already compute on the marker frames with Jacobians by automatic differentiation, their rotation equations are entries of A0^T A1 - #2884 is mostly there. Left: (1) one shared function of the relative frame for ObjectJointGeneric, JointRevoluteZ and JointPrismaticX (small to medium); (2) analytic Jacobians by the relative twist, a performance question for RG5; (3) the 2D, sliding and rolling joints stay; (4) #845, one section on how the joint Jacobians are obtained. **Recommendation: do (1) and (4) as two sub-steps, (2) as a remark in RG5, then close RG11.6 and #2884.** [log](exudynRevisionLog2026c.md#rg11-6-2)

#### **CLOSED_RG11.6.3** Write the 3D joints on their relative frame with analytic derivatives

#2884 (maintainer 2026-11-10: as recommended in RG11.6.2, with the analytic Jacobians of the RG5 remark).

CLOSED 2026-11-10 (#2884 resolved): JointRelativeFrame.h - the equations of ObjectJointGeneric, JointRevoluteZ and JointPrismaticX once, with analytic rows by the variations of the marker frames and the velocity level as rows times twists; CObjectConstraint::ComputeConstraintEquationsRigidDerivatives, automatic differentiation as fallback; reaction forces half the time, a RevoluteZ chain with modified Newton 1.06 -> 0.85 s. [log](exudynRevisionLog2026c.md#rg11-6-3)

#### **CLOSED_RG11.6.4** Document how the Jacobians of the constraints are obtained

#845.

CLOSED 2026-11-10 (#845 resolved): solver.md, section The Jacobian of a constraint; the velocity level on the pages of the three joints; systemJacobians.md. [log](exudynRevisionLog2026c.md#rg11-6-3)

### **CLOSED_RG11.7** Let objects compute from the coordinates passed in instead of reading their nodes

#2746: for automatic differentiation; a performance question for the finite elements. The evaluation is in the log of
revision2026b step RG15.1. From revision2026b group RG15.

CLOSED 2026-11-09, not done (maintainer: a performance question): a remark in RG5; #2746 stays open as its issue.

### **CLOSED_RG11.8** Resolve the quick old issues

CLOSED 2026-11-09: all 27 sub-steps done. The issues left from revision2026b group RG18 are ideas kept open by the triage or belong to other steps, none is both small and free of a decision (checked 2026-11-09).

#### **CLOSED_RG11.8.1** Mark the virtual functions of src/Linalg with override

CLOSED 2026-10-12: all sub-steps done (#123, #2967); gcc -Wsuggest-override reports nothing in src.

##### **CLOSED_RG11.8.1.1** Identify the classes of src/Linalg that override virtual functions

CLOSED 2026-10-11 (#123): vectors (VectorBase, ResizableVectorBase, ResizableConstVectorBase, LinkedDataVectorBase), matrices (MatrixBase, ResizableMatrixBase, LinkedDataMatrixBase), the linear solvers (GeneralMatrix and its two derived classes) and the symbolic expressions; SlimVector, ConstSizeVector/Matrix and HomogeneousTransformation have none. Found by gcc -Wsuggest-override on every source. [log](exudynRevisionLog2026c.md#rg11-8-1)

##### **CLOSED_RG11.8.1.2** Add override where gcc reports it in src/Linalg

CLOSED 2026-10-11 (#123): 120 declarations in LinearSolver.h (53), Symbolic.h (41), SymbolicVector.h (22), ResizableVector.h (2), LinkedDataVector.h and SymbolicMatrix.h (1 each); the scan finds none left in src/Linalg. [log](exudynRevisionLog2026c.md#rg11-8-1)

##### **CLOSED_RG11.8.1.3** Mark the rest of src, the generated item headers in the generator

CLOSED 2026-10-12 (#2967, maintainer: itemHeaderEmitter writes override): the item and structure generators, 45 hand-written declarations in 10 files, `-Wsuggest-override` in the unix build. [log](exudynRevisionLog2026c.md#rg11-9)

#### **CLOSED_RG11.8.2** Add a flag to MarkerNodeCoordinate that includes the reference value

CLOSED 2026-10-11: all sub-steps done (#990).

##### **CLOSED_RG11.8.2.1** Evaluate: the name of the flag, what it changes, which items depend on it

CLOSED 2026-10-11 (#990, maintainer: as suggested; CreateCoordinateConstraint with includeReferenceCoordinates=[bool, bool]): `includeReferenceCoordinate`, default False; MarkerNodeCoordinates always includes the reference values and needs no flag. [log](exudynRevisionLog2026c.md#rg11-8-2)

##### **CLOSED_RG11.8.2.2** Add includeReferenceCoordinate to MarkerNodeCoordinate and MarkerNodeODE1Coordinate

CLOSED 2026-10-11 (#990): both code paths of the marker, the ground node gives its reference coordinate; `CreateCoordinateConstraint(includeReferenceCoordinates=[False, False])`; test model `markerNodeCoordinateReferenceTest.py`. [log](exudynRevisionLog2026c.md#rg11-8-2)

##### **CLOSED_RG11.8.2.3** Add includeReferenceCoordinates to MarkerNodeCoordinates, default True

CLOSED 2026-10-11 (#2969, maintainer: the plural marker the same way, default True): False gives the coordinates alone; markerNodeCoordinateReferenceTest.py ties two displacements with it. [log](exudynRevisionLog2026c.md#rg11-8-6)

#### **CLOSED_RG11.8.3** Say in the manual what is a copy and what a reference

CLOSED 2026-10-11: all sub-steps done (#1061).

##### **CLOSED_RG11.8.3.1** Evaluate: what is a copy and what a reference, and where it is said

CLOSED 2026-10-11 (#1061, maintainer: one short table; `returns a reference` in typewriter font): measured in Python, the table and the tag decided. [log](exudynRevisionLog2026c.md#rg11-8-2)

##### **CLOSED_RG11.8.3.2** The table in General information, and the tag from the bindings

CLOSED 2026-10-11 (#1061): eight rows in "Copying and referencing C++ objects"; pybindEmitter tags 19 functions and members bound with `return_value_policy::reference` (not the scalar members). [log](exudynRevisionLog2026c.md#rg11-8-2)

#### **CLOSED_RG11.8.4** Refuse Lie group nodes in the static solver with a message, where they cannot work

CLOSED 2026-10-11 (#1493): `CSolverBase::SolveSteps` of the static solver raises NotImplementedFeatureError for a node of type LieGroupWithDirectUpdate; ComputeLinearizedSystem is not refused; exceptionTypesTest.py case 9. [log](exudynRevisionLog2026c.md#rg11-8-1)

#### **CLOSED_RG11.8.5** Return sparse triplets from GetSystemJacobian and GetSystemMassMatrix for large systems

CLOSED 2026-10-10 (#1529): `GetSystemJacobian(sparse=True)`, `GetSystemMassMatrix(sparse=True)` give a scipy.sparse.csr_matrix; used by `ComputeODE2Eigenvalues(useSparseSolver=True)` and `ComputeLinearizedSystem(useSparseMatrices=True)`. [log](exudynRevisionLog2026c.md#rg11-8-5)

#### **CLOSED_RG11.8.6** Keep the temporaries of the dense factorization as members, freed after the solve

CLOSED 2026-10-11: all sub-steps done (#1614).

##### **CLOSED_RG11.8.6.1** Evaluate whether the static temporaries still matter

CLOSED 2026-10-11 (#1614, maintainer: members of GeneralMatrixEXUdense, with the option for clean-up): the evaluation is in the log. [log](exudynRevisionLog2026c.md#rg11-8-6)

##### **CLOSED_RG11.8.6.2** Keep the temporaries of InvertSpecial as members of GeneralMatrixEXUdense

CLOSED 2026-10-11 (#1614): `inverseTemporary`, `rowSwapsTemporary`; freed with the matrix, by `cleanUpMemory` or when the solver goes. [log](exudynRevisionLog2026c.md#rg11-8-6)

#### **CLOSED_RG11.8.7** Write an example of two coupled systems, one implicit and one explicit

CLOSED 2026-10-11: all sub-steps done (#1912).

##### **CLOSED_RG11.8.7.1** Evaluate the existing coupling model and plan coSimulationTest.py

CLOSED 2026-10-11 (#1912, maintainer: as proposed): simulatorCouplingTwoMbs.py is not simple; plan of about 80 lines. [log](exudynRevisionLog2026c.md#rg11-8-6)

##### **CLOSED_RG11.8.7.2** Write coSimulationTest.py

CLOSED 2026-10-11 (#1912): m0 implicit, m1 explicit (RK44), coupled in the PreStepUserFunction; against one system, the coupling error halves with the step size (ratio 1.996). [log](exudynRevisionLog2026c.md#rg11-8-6)

#### **CLOSED_RG11.8.8** Compute the symmetric frame of two slope vectors and its derivative, for NodePointSlope12 and the other nodes with two slopes

CLOSED 2026-10-13 (#2228, maintainer: the symmetric basis, combined; templated for AutoDiff; in the ANCF plate and
its node, and in the ANCF beam and NodePointSlope23 instead of Gram-Schmidt): RigidBodyMath::SymmetricBasis and its
closed-form rotation Jacobian, exudyn.cUtilities; test models ANCFBeamGeometricallyExactComparisonTest.py,
ANCFThinPlateRotationTest.py. Concept: [internals/symmetricBasis.md](../dev/internals/symmetricBasis.md).
[log](exudynRevisionLog2026c.md#rg11-8-8)

#### **CLOSED_RG11.8.9** Warn when the initial velocities do not fulfill the constraints

CLOSED 2026-10-14 (#2234; maintainer: the warning in a try block, naming the flag to switch it off and the projection;
the projection; the position level; how often it occurs in the tests, automatically): the implicit solver checks
positions and velocities, `generalizedAlpha.checkInitialConstraints`, `initialConstraintsTolerance`,
`projectInitialVelocities`; residuals in `solver.output`, counted in `exu.special.solver.initialConstraintsViolations`
and listed per model by runTestSuite.py: 15 of 192 test models and 1 mini example, plus 4 mini examples whose sliding
joints have no velocity level. Test model initialConstraintsCheckTest.py. The drift during the run, #565, can reuse
the evaluation. [log](exudynRevisionLog2026c.md#rg11-8-9)

#### **CLOSED_RG11.8.10** Explain model-centric and camera-centric views in the manual

CLOSED 2026-10-31 (#2247; maintainer 2026-10-31: complete it): docs/manual/GUI.md section "Model-centric and camera-centric view" - what moves, what is visible, perspective, ZoomAll and trackMarker in both, from the C++ (VisualizationSystemContainerBase.h), an example; modelCentricView links it. [log](exudynRevisionLog2026c.md#rg11-8-10)

#### **CLOSED_RG11.8.11** Describe the dict of GetURDFrobotData key by key

#2267.

CLOSED 2026-11-04 (#2267 closed; maintainer 2026-11-04): the URDF import and the connection to the robotics toolbox are revised as a whole in RG19.

#### **CLOSED_RG11.8.12** Name the item and the data in errors of PyWriteBodyGraphicsDataList and check every point is finite

CLOSED 2026-10-13 (#2304, #2305; maintainer: yes): `AddObject (object 3, RigidBody), graphicsData[1]: ...`, also for
ModifyObject, SetObjectParameter, a graphicsDataUserFunction and the links of KinematicTree; not-a-number refused in
every type; test model graphicsDataErrorsTest.py. [log](exudynRevisionLog2026c.md#rg11-8-16)

#### **CLOSED_RG11.8.13** Write the comments of exudyn.shells in the format of the other modules

CLOSED 2026-10-12 (#2349, maintainer: probably done, check): partly done; the header said how the file came about, 12 docstrings had no Args or Returns. [log](exudynRevisionLog2026c.md#rg11-9)

#### **CLOSED_RG11.8.14** Rewrite mecanumWheelRollingDiscTest with Trajectory and the torsional spring-damper, same result

CLOSED 2026-10-14 (#948): a Trajectory of [x, y, phi], its velocities as the velocityOffset of TorsionalSpringDamper
motors between car and wheels, set in a PreStepUserFunction. Not the same number: the motor torque now reacts on the
car and the trajectory accelerates instead of a velocity step; the car follows 20 s of trajectory to 1 cm, the test
runs its first 4 s. [log](exudynRevisionLog2026c.md#rg11-8-19)

#### **CLOSED_RG11.8.15** Create a SystemContainer without the renderer for a container used only to compute

CLOSED 2026-10-14 (#2259): `SystemContainer(attachToRenderer=False)`; InverseKinematicsNumerical attaches its container
only with useRenderer, so it no longer takes the render window of the model; test model
systemContainerComputeOnlyTest.py. [log](exudynRevisionLog2026c.md#rg11-8-19)

#### **CLOSED_RG11.8.16** Pass the full message of a solver failure into the exception of SolveStatic and SolveDynamic

CLOSED 2026-10-13 (#1977; maintainer: yes): SolverError with the solver's report and the block of SolverErrorMessage;
an exception from inside the solve gets the block as a note; nothing printed; test model solverFailureMessageTest.py.
[log](exudynRevisionLog2026c.md#rg11-8-16)

#### **CLOSED_RG11.8.17** Time the Python user functions among the solver timers

CLOSED 2026-10-13 (#2007, maintainer: yes, in an appropriate way): `timer.userFunctions`, summed in
`UserFunctionExceptionHandling` for the outermost call, listed as `(userFunctions)`; test model
userFunctionTimerTest.py. [log](exudynRevisionLog2026c.md#rg7-7)

#### **CLOSED_RG11.8.18** Let SystemEnergy and CreateDistanceSensor ask mbs.Inspect instead of trying the output functions

CLOSED 2026-10-13 (#2991, maintainer 2026-10-13: Inspect is faster and nicer than try/except): the only two such
constructs in the library. [log](exudynRevisionLog2026c.md#rg11-8-16)

#### **CLOSED_RG11.8.19** Measure the strains of ObjectANCFBeam in the symmetric basis of the slopes

CLOSED 2026-10-14 (#2992, follow-up of #2228): the twist, curvatures and shear strains used the z-slope-leading frame
of 2013 while the rotation is the symmetric basis; a torque at a node sheared its cross section in proportion to
1/element length. Curvature A^T G [slopeY'; slopeZ']; the shear at the loaded node falls from 0.0018 degrees (32
elements) to 1e-10. [log](exudynRevisionLog2026c.md#rg11-8-19)

#### **CLOSED_RG11.8.20** Let InverseKinematicsNumerical accept links without PDcontrol and leave the robot unchanged

CLOSED 2026-11-06 (#2993 superseded by #3269): the deprecated InverseKinematicsNumerical calls the Levenberg-Marquardt IK of KinematicChain, which needs no PDcontrol and leaves the robot unchanged; checked with a Puma560 without PDcontrol.

[log](exudynRevisionLog2026c.md#rg20-9)

#### **CLOSED_RG11.8.21** Keep a line copied in the sim or vis dialog in the clipboard after the dialog closes

CLOSED 2026-10-14 (#2994, reported for Windows and macOS): the text goes to the system clipboard (Win32, pbcopy,
wl-copy/xclip/xsel), tkinter's only as fallback; GUI.CopyToClipboard. [log](exudynRevisionLog2026c.md#rg11-8-21)

#### **CLOSED_RG11.8.22** Let the fixtures of test_issueTracker.py copy a small issue store instead of the whole one

CLOSED 2026-10-17 (#3023; maintainer: it should not create thousands of files): a store of about 190 files built once
per pytest process, the older closed issues in the archives; test_exudev reads the real store.
[log](exudynRevisionLog2026c.md#rg11-8-22)

#### **CLOSED_RG11.8.23** Build with the newest complete Windows SDK when the newest one lacks an import library

CLOSED 2026-10-22 (#3059; maintainer: exudev build fails after a Windows update, please fix): `exudev build` runs in the
environment of vcvarsall.bat for the newest SDK that has every library setup.py links. [log](exudynRevisionLog2026c.md#rg11-8-23)

#### **CLOSED_RG11.8.24** Keep PrintToLog of the quiet test runs from recursing when a model switches printToConsole on

CLOSED 2026-11-05 (#3066): PrintToLog writes what arrives while it writes to the stream it replaced; test_runnerLogs.py. [log](exudynRevisionLog2026c.md#rg11-8-24)

#### **CLOSED_RG11.8.25** List the TestModels of the documentation in alphabetical order

CLOSED 2026-10-24 (#3077; maintainer: the TestModels are not sorted as the Examples): examplesDocsEmitter.py sorts them. [log](exudynRevisionLog2026c.md#rg12-48)

#### **CLOSED_RG11.8.26** Keep the design notes of docs/dev/design out of the published documentation

CLOSED 2026-10-24 (#3082; maintainer: they contain planning, not the state of the implementation): excluded in conf.py,
one row in docs/dev/README.md like the revision plans. [log](exudynRevisionLog2026c.md#rg11-11)

#### **CLOSED_RG11.8.27** The test of store positions presses the store button of the list of confirm entries

CLOSED 2026-10-28 (#3133): test_guiValues.py calls confirm[0][1](), the function of the first entry.
[log](exudynRevisionLog2026c.md#rg11-8-27)

### **CLOSED_RG11.9** Add the velocity offset to all spring-dampers and replace the user functions that move a damper

CLOSED 2026-10-12 (#829, #1631; #1189 closed, maintainer: not for ObjectContactFrictionCircleCable2D): `velocityOffset` of the coordinate, Cartesian and rigid-body spring-dampers; test model springDamperVelocityOffsetTest.py. [log](exudynRevisionLog2026c.md#rg11-9)

### **CLOSED_RG11.10** Provide the math and kinematics functions of the C++ code to Python as exudyn.cMath and exudyn.cUtilities

What Python computes with `math.sin` or numpy differs per platform and reaches the simulation through initial values
and geometry (#2956). The same functions in C++, through the portable math functions (#2954), give the same bits
everywhere. Proposed and approved 2026-10-10; the homogeneous transformations, T66 and `RigidBodyInertia` stay in
Python.

#### **CLOSED_RG11.10.1** Compare the interfaces of the kinematics functions of rigidBodyUtilities with the C++ functions

CLOSED 2026-10-10 (#2957): 29 functions and nine decisions in `tmp/compareRBU.md`; the decisions are taken in RG11.10.4. [log](exudynRevisionLog2026c.md#rg11-10-1)

#### **CLOSED_RG11.10.2** Declare the submodules cMath and cUtilities in definitions/, each with a Python module

CLOSED 2026-10-10 (#2958): `definitions/pybindCMath.py`, the compiled submodule `exudyn._cMath`, `python/exudyn/cMath.py`, page and stub generated; `cUtilities` follows the pattern in RG11.10.4. [log](exudynRevisionLog2026c.md#rg11-10-2)

#### **CLOSED_RG11.10.3** exudyn.cMath: the portable math functions for floats and numpy arrays

CLOSED 2026-10-10 (#2959): 15 functions, the bits of `EM`; on arrays as fast as numpy, 200 ns per call for one float. [log](exudynRevisionLog2026c.md#rg11-10-2)

#### **CLOSED_RG11.10.4** exudyn.cUtilities: the kinematics functions in C++

CLOSED 2026-10-11 (#2960): 28 functions in `src/Pymodules/PyCUtilities.h`, declared in `definitions/pybindCUtilities.py`, decisions D1-D9 of 2026-10-11; test model `cUtilitiesTest.py`. [log](exudynRevisionLog2026c.md#rg11-10-4)

#### **CLOSED_RG11.10.5** rigidBodyUtilities calls cUtilities and cMath

CLOSED 2026-10-11 (#2961): the kinematics functions call `cUtilities`, HT, T66 and inertia take `cMath`; the suite passed without a new reference. [log](exudynRevisionLog2026c.md#rg11-10-4)

#### **CLOSED_RG11.10.6** The Python library takes its math functions from cMath

CLOSED 2026-10-11 (#2962): 19 modules; `lieGroupBasics.ExpSO3`/`LogSO3` call `cUtilities`; `cMath.norm` for `np.linalg.norm(x)`. [log](exudynRevisionLog2026c.md#rg11-10-4)

#### **CLOSED_RG11.10.7** Test models and examples take their math functions from cMath

CLOSED 2026-10-11 (#2963): 88 test models; 24 references and 7 of the fast module recorded again; `UnresolvedOnLinux()` empty (WSL). Examples stay as they are. [log](exudynRevisionLog2026c.md#rg11-10-4)

#### **CLOSED_RG11.10.8** Refuse math functions of math and numpy in a check

CLOSED 2026-10-11 (#2964): `tools/checkPythonMath.py` in `--all-checks`, also single-argument `np.linalg.norm`; 310 whole exponents reported. [log](exudynRevisionLog2026c.md#rg11-10-4)

#### **CLOSED_RG11.10.9** Add the time derivatives of the Euler parameter functions to cUtilities, when wanted

CLOSED 2026-10-31 (#2965 closed, not needed; maintainer 2026-10-31: EP2RotationMatrix_t is not used, remove it; EP_t2G_t and EP_t2Glocal_t are the maps EP2G and EP2Glocal of ep_t, not needed in cUtilities): EP2RotationMatrix_t removed from RigidBodyMath.h; EP_t2G_t and EP_t2Glocal_t stay in C++ for CNodeRigidBodyEP. [log](exudynRevisionLog2026c.md#rg11-10-9)

#### **CLOSED_RG11.10.10** Say in the revisions chapter and on the landing page why Exudyn has its own math functions

CLOSED 2026-10-11 (#2966, maintainer: cMath is for tests and for reproducible results; the examples stay as they are): a section 'Why own math in Exudyn?' on the cMath page, a remark in the revisions chapter, one line in README.rst.

#### **CLOSED_RG11.10.11** Put cMath and cUtilities into the page Module functions, the sections by importance

CLOSED 2026-10-11 (#2968): the page is "Module functions", at the level of SystemContainer; its sections exudyn.config, exudyn.variables and exudyn.sys, exudyn.special, exudyn.cMath, exudyn.cUtilities, exudyn.experimental (pybindModule.py, `CSubmodulesHere`).
#### **CLOSED_RG11.10.12** Title Exudyn module functions, chapter Python-C++ interface, short examples on the page

CLOSED 2026-10-11 (#2970): the titles in pybindEmitter and autoGenerateHelper; the notebook part `module` shows config, two settings of special, cMath and cUtilities in a few lines. [log](exudynRevisionLog2026c.md#rg11-8-6)

#### **CLOSED_RG11.10.13** Replace Transformation66 by HomogeneousTransformation and HomogeneousTransformationList, KinematicsBasics.h removed

CLOSED 2026-10-31 (#3172; maintainer 2026-10-31: the typedef out, the file removed, the definitions clean): HomogeneousTransformationList in HomogeneousTransformation.h; ObjectKinematicTree, its definition and definitionTypes.py on the new names; PyTransformation66List (unused) removed; KinematicsBasics.h out of src/ and the Visual Studio project. [log](exudynRevisionLog2026c.md#rg11-10-9)

### **CLOSED_RG11.11** Let contributors propose issues and resolutions without a conflict in the version

#3083 (maintainer 2026-10-24): contributors cannot raise issues, as the numbers and the version are the maintainer's;
proposals that the maintainer's next raise raises first, and a mechanism for merging. [WORKFLOW.md](../dev/WORKFLOW.md)

#### **CLOSED_RG11.11.1** Proposed issues: exudev issue propose and add-proposed, raised before every raise

CLOSED 2026-10-24 (#3083): issues/proposed/ with files named by date, author and title. [log](exudynRevisionLog2026c.md#rg11-11)

#### **CLOSED_RG11.11.2** Proposed resolutions, apply-proposed after a merge, and the check of a contribution

CLOSED 2026-10-25 (#3083; maintainer: the proposer is the author of the raised and the resolved issue, the date of the
merge, apply-proposed deliberate with a note at every resolve): propose-resolution, apply-proposed, checkIssues.py
--contribution. [log](exudynRevisionLog2026c.md#rg11-11-2)

#### **CLOSED_RG11.11.3** Run the check of a contribution on the pull requests from forks

CLOSED 2026-10-25 (#3084, maintainer 2026-10-25): `.github/workflows/contribution.yml` runs `checkIssues.py
--contribution` against the base branch. [log](exudynRevisionLog2026c.md#rg11-11-3)

#### **CLOSED_RG11.11.4** The tests of the tracker start without the proposals of the real store

CLOSED 2026-10-31 (#3177): the template of test_issueTracker.py copies the directories of proposed/ without their files; a proposal waiting for apply-proposed (the one of #3164) no longer reaches testProposedResolutionsAreAppliedAfterTheMerge.

### **CLOSED_RG11.12** Distribute the design notes of the closed steps into the documentation

CLOSED 2026-10-25 (#3097; maintainer 2026-10-25: what is implemented goes into the docs, a merged note keeps the
implemented state and the decisions only, docs/dev/internals/, closed notes to tmp/delete/, symbolic a place of its own
in the manual): docs/dev/internals/ symbolic, userFunctions, userItems, systemUtilities, symmetricBasis;
docs/manual/symbolicUserFunctions.md; the scripts in tools/benchmarks; WORKFLOW.md §8.4 the rule for design notes.
[log](exudynRevisionLog2026c.md#rg11-12)

### **CLOSED_RG11.13** Restructure the developer documentation into groups, and publish the how-to notes under Misc

CLOSED 2026-11-05 (#3278): DEVELOPMENT.md and internals/README.md as group pages, GIT under GETTING_STARTED, building and running in BUILD.md; docs/howTo/misc.md with the five notes, published, without duplicates and history. [log](exudynRevisionLog2026c.md#rg11-13)

### **CLOSED_RG11.14** FlatArray: markers, forces and torques of the connector interface passed with their size

Maintainer 2026-11-08: the raw pointers of ComputeConnectorForceRigid and its relatives replaced by a transporting class without resize or math. Design docs/dev/design/flatArray.md.

#### **CLOSED_RG11.14.1** Analysis of the raw pointers of the connector interface and recommendation

CLOSED 2026-11-08 (#3367): the analysis and the recommendation of a class FlatArray in docs/dev/design/flatArray.md. [log](exudynRevisionLog2026c.md#rg11-14-1)

#### **CLOSED_RG11.14.2** The class FlatArray and the connector interface on it

#3368.

#### **CLOSED_RG11.14.3** The C++ unit-test build repaired

#3378.

### **OPEN_RG11.15** The ROS examples, last tested in 2023: ported to ROS2 or marked as historical

#2511. Maintainer 2026-11-26: done under Misc in 1.14.

Maintainer 2026-11-27: checked and possibly ported after 1.14; goes to group 11 of the plan 1.15 with RG1.8.

## **OPEN_RG12** Symbolic

`exudyn.symbolic` and its user functions (maintainer 2026-10-12): the interface of the symbolic user functions was the
first design, before some symbolic methods existed; it is revised, with the dense linear algebra fully in symbolic and
access to the MainSystem, before symbolic user items (RG7.8) are built on it.

### **CLOSED_RG12.1** Describe the status of exudyn.symbolic and its user functions

CLOSED 2026-10-16 (#2981): [internals/symbolic.md](../dev/internals/symbolic.md) - recording, the expression
types, the 30 signatures, what is missing (matrix results, MainSystem access, matrix functions, parallel evaluation),
the tests. [log](exudynRevisionLog2026c.md#rg12-5)

### **CLOSED_RG12.2** Measure the user function interfaces as they are

#2982. Per signature: arguments, return types, the transfer to C++, against the Python user functions.

Measured 2026-10-18 (closed with RG12.2.2, 2026-10-25): 45 user functions in 24 signatures, 39 with a symbolic version (tools/benchmarks/userFunctionInterfaces.py);
one representative per class measured against 1.13.6 (perfUserFunctions.py with rigid6, ode1x6, mass6, preStep): no
Exudyn allocation per call, symbolic 5 to 44 times faster than Python; userFunctionBoundary.md section 13.
[log](exudynRevisionLog2026c.md#rg12-2)

#### **CLOSED_RG12.2.1** A symbolic user function that returns a constant

CLOSED 2026-10-18 (#3038): `return True` of a preStepUserFunction failed with a cast error when recorded; a constant
result is a symbolic constant. [log](exudynRevisionLog2026c.md#rg12-2)

#### **CLOSED_RG12.2.2** Copy the fixed-size vector and matrix arguments of symbolic user functions in one pass

CLOSED 2026-10-25 (#3039; maintainer 2026-10-25: measure; worth it if the code does not grow much and the speedup is
about 10 %): measured first - skipping the copy of the 90 matrix values gives 0.58 -> 0.455 us per call; copying them
in one pass instead of by components gives 0.43 with the vectors, without new state; copying only on change or
reading in place would gain about 6 % more, not done. [log](exudynRevisionLog2026c.md#rg12-2-2)

#### **CLOSED_RG12.2.3** Find the memory allocations in every step of a symbolic ObjectUserBody

CLOSED 2026-10-19 (#3046; maintainer: userRigidBodyTest.py with 10000 steps reports 613350 allocations): three
causes, all removed - `MatrixBase::CopyFrom` reallocated also at the same size, the result cache of ObjectUserBody
stored a Matrix through a temporary ResizableMatrix, and ObjectUserBody had local matrices and vectors; 0 allocations
per step now, for Python and symbolic user functions. Not the cause of the time: 1.86 s against 0.12 s of
ObjectRigidBody, see RG12.2.4. [log](exudynRevisionLog2026c.md#rg12-2-3)

#### **CLOSED_RG12.2.4** Evaluate a shared node of a symbolic expression once per evaluation

#3047: a recorded expression is a graph, and its shared nodes - the sin and cos of the angles, the components of
omegaLocal - are evaluated again at every use; the force of userRigidBodyTest.py is a text of 9456 characters and
takes about 5 microseconds. Proposal: a node used more than once keeps its value with the number of the evaluation,
a counter raised when the arguments are set; then measure userRigidBodyTest.py with 10000 steps again.

CLOSED 2026-10-19 (#3047, won't fix; maintainer: against the proposal and against any hashing of values - a design
decision D18): values are recomputed; the symbolic rigid body is a demo and test case and stays as it is.
[log](exudynRevisionLog2026c.md#rg12-2-4)

#### **CLOSED_RG12.2.5** Evaluate the options for intermediate values in symbolic expressions

#3048 (maintainer 2026-10-20): an automatic value per tree node, statements and loops, variables by hand, others; the
scope of variables; whether the C++ items can be recorded. CLOSED 2026-10-20:
[internals/symbolic.md](../dev/internals/symbolic.md) recommends a flat evaluation of the
recorded graph (the force of userRigidBodyTest.py: 122 nodes, 1171 operations as a tree), and finds the connectors,
joints and ANCF elements recordable through their AD templates; waiting for the decision.
[log](exudynRevisionLog2026c.md#rg12-2-5)

#### **CLOSED_RG12.2.6** Flat evaluation of the scalar expressions, with the list as text

CLOSED 2026-10-20 (#3053; maintainer: implement the flat evaluation for scalar expressions, then vectors and matrices,
with the tests; allow export of the compiled lists as text; no C++ recording now): `FlatProgram`, the operand
interface of the 39 scalar expression classes, `flatEvaluation` and `GetFlatProgram()`; test_symbolicFlatEvaluation.py.
[log](exudynRevisionLog2026c.md#rg12-2-6)

#### **CLOSED_RG12.2.7** Flat evaluation of the vector and matrix operations

CLOSED 2026-10-20 (#3054): the vector and matrix nodes are operations of the list (`FlatNode`, `FlatValue`), the
interface generated for 21 vector and matrix classes; components of arguments written inline in the text;
userRigidBodyTest.py with 10000 steps, symbolic body alone: 2.72 s (tree) -> 0.75 s (flat).
[log](exudynRevisionLog2026c.md#rg12-2-7)

### **CLOSED_RG12.3** Design improved user function interfaces, with the dense linear algebra in symbolic

CLOSED 2026-10-17 (#2983, #2996): vectors and matrices are numpy views for Python user functions and named vectors
and matrices of symbolic ones, results of any size without allocation, matrix results dense or sparse; the steps of
userFunctionBoundary.md section 11 are done.

#### **CLOSED_RG12.3.1** Pre-analyze the allocations of vectors at the C++/Python boundary of the user functions

CLOSED 2026-10-15 (#2996 stays open for the options; maintainer: Python user functions run serially, no GIL
question): [internals/userFunctions.md](../dev/internals/userFunctions.md). 14 of 26 user function signatures
take `StdVector`; about a dozen heap allocations per call, most of them copies by value; a symbolic call with vectors
0.31 microseconds against 0.04 with scalars, Python lists (not numpy) 0.25 plus 25 ns per value. Options A to E,
proposal: #2998, then A, then C with RG7.8, D as a decision of its own. [log](exudynRevisionLog2026c.md#rg12-3-1)

#### **CLOSED_RG12.3.2** Keep the heap memory of a ResizableConstVector above 7 items when its size is set again

CLOSED 2026-10-15 (#2998): the data stays in its memory while it fits, every allocation records the heap size; unit
tests under AddressSanitizer, test model symbolicVectorUserFunctionTest.py (10 coordinates, symbolic = Python).
[log](exudynRevisionLog2026c.md#rg12-3-2)

#### **CLOSED_RG12.3.3** Propose the vector and matrix classes and the call of the user functions for Python and symbolic

CLOSED 2026-10-16 (#2996 stays open for the steps; maintainer: no allocation on the Exudyn side in both, the symbolic
path first): [internals/userFunctions.md](../dev/internals/userFunctions.md) sections 5 to 11 - read-only
views (`LinkedDataVector`/`LinkedDataMatrix`) as arguments, `ResizableVector`/`ResizableMatrix` as results, a
generated `Evaluate` per signature that dispatches on the kind, symbolic named variables that link and nodes that
evaluate into their own buffers, numpy views for Python, the user items on top. Steps 1-5 in section 11, for decision.
[log](exudynRevisionLog2026c.md#rg6-8-8)

#### **CLOSED_RG12.3.4** Pass the vectors of the user functions by const reference and copy them once

CLOSED 2026-10-16 (#3005; maintainer: every step measured against 1.13.6, Python and symbolic, the performance shall
not drop): const StdVector& arguments, const Args& in the symbolic Evaluate, CopyFrom of the result, the move assignment
of Vector; perfUserFunctions.py in the performance suite, userFunctionPerformance.py for the comparison; symbolic vector
functions 35-45 % faster, the rest unchanged. [log](exudynRevisionLog2026c.md#rg12-3-4-done)

#2996 (userFunctionBoundary.md step 1): const references in the signatures and constructors, `CopyFrom(std::vector)`,
the move assignment of `Vector`; no change for users; measured again.

#### **CLOSED_RG12.3.5** Generate an Evaluate per signature and evaluate symbolic functions into node buffers

CLOSED 2026-10-16 (#3006): every vector node evaluates into its own memory (EvaluateRef), the arguments are copied
into the named vectors, EvaluateUserFunctionIntoVector (one template instead of a generated Evaluate per signature)
evaluates a symbolic vector function into the item's vector; the five items with a vector force keep it as a member.
Symbolic vector user functions 6.7 times faster than 1.13.6 (6 coordinates), no allocation per call; Python unchanged.
[log](exudynRevisionLog2026c.md#rg12-3-5)

#2996 (step 2): `Evaluate(Vector& result, ..., const Vector& q, ...)` dispatching on the kind, symbolic named variables
that link, nodes that evaluate into their own buffers.

#### **CLOSED_RG12.3.6** Give the Python user functions numpy arrays instead of lists

CLOSED 2026-10-16 (#3008): read-only numpy views as vector arguments of every Python user function, the result from
numpy in one pass, `exudyn.special.deprecations.userFunctionListArguments` for the old lists (removed 2031); manual
section User functions; test model pythonUserFunctionArgumentsTest.py; the symbolic force and position of
userRigidBodyTest.py (maintainer). Python vector functions 0.22 to 0.75 of 1.13.6. [log](exudynRevisionLog2026c.md#rg12-3-6)

#2996 (step 3; maintainer 2026-10-16: numpy now, lists were a flaw): read-only views; a switch
`exudyn.special.deprecations.userFunctionListArguments` for the old behaviour only if it costs nothing measurable.

#### **CLOSED_RG12.3.7** Pass matrices to and from the user functions the same way

CLOSED 2026-10-17 (#3020, #3021, #3022, #1864): the nine user functions with matrix results can be symbolic, dense or
sparse, without allocation; a numpy result is copied once. The evaluation table is in the log.
[log](exudynRevisionLog2026c.md#rg12-3-7-3)

##### **CLOSED_RG12.3.7.2** Record matrix results and evaluate them into the item's MatrixContainer or Matrix, dense

CLOSED 2026-10-17 (#3020): the nine user functions of the table return an `esym.Matrix`, evaluated without Python into
the MatrixContainer (as `CopyOrAddTriplets` adds the result of a Python function) or the Matrix of the item; the user
rigid body is symbolic in all its functions; ObjectGenericODE2 with a 6 x 6 mass matrix 0.051 s against 0.468 s
with Python. [log](exudynRevisionLog2026c.md#rg12-3-7-2)

##### **CLOSED_RG12.3.7.3** Evaluate the matrix nodes into their own buffers, as the vector nodes

CLOSED 2026-10-17 (#3021): `MatrixExpressionBase::EvaluateRef` into a buffer per node; no allocation per call
(pytest test_symbolicAllocations.py). [log](exudynRevisionLog2026c.md#rg12-3-7-3)

##### **CLOSED_RG12.3.7.4** Sparse matrix results with the pattern fixed when the function is recorded

CLOSED 2026-10-17 (#3022): a matrix result built from components leaves out its constant zeros and evaluates the
others into triplets; no extra `esym.SparseMatrix` type was needed. symbolicSparseMatrixTest.py.
[log](exudynRevisionLog2026c.md#rg12-3-7-3)

##### **CLOSED_RG12.3.7.5** Pass a Python matrix result into the MatrixContainer without the extra copy

CLOSED 2026-10-17 (#1864): a numpy result is copied once into the item's dense matrix, which keeps its memory; 0.88
of 1.13.6. Linking the numpy memory, the original idea of #1864, is not needed for that.
[log](exudynRevisionLog2026c.md#rg12-3-7-3)

#### **CLOSED_RG12.3.8** Record a component of a vector argument in a symbolic user function

CLOSED 2026-10-16 (#3007): the component of a vector argument evaluates to 0 while it is recorded, when the argument
has no size yet; symbolicVectorUserFunctionTest.py and userRigidBodyTest.py use components.
[log](exudynRevisionLog2026c.md#rg12-3-6)

#### **CLOSED_RG12.3.9** Give the Python user functions their fixed-size vectors and matrices as numpy arrays too

CLOSED 2026-10-16 (#3010; maintainer: numpy for the 3D and 6D vectors too, if there are no major boundaries): there is
one - built and measured, a CartesianSpringDamper user function costs twice as much with numpy arrays (1.40 against
0.66 us written with components, 1.72 written with numpy operations), as Python computes slowly with numpy scalars and
tiny arrays; so the fixed sizes stay lists, for decision. Kept: the numpy views made with the numpy C interface
(0.58 instead of 1.0 us for five views; the run-time sized vectors gain 10 %), a fixed-size result from numpy in one
pass, two examples that wrote into their argument return a new vector. [log](exudynRevisionLog2026c.md#rg12-5)

#### **CLOSED_RG12.3.10** Fixed-size vectors and matrices as numpy arrays, and the products of numpy for symbolic

CLOSED 2026-10-17 (#3011; maintainer: the slower access to single items is no problem, with numpy most problems are
solved in vectorized form; symbolic with dot or @): the 3D/6D vectors and 3x3/6x6 matrices of Python user functions
are read-only numpy views; the scripts that take the vector form use it; `esym.Vector`/`Matrix` have `dot()` and `@`
with numpy's meaning, and numpy defers to them. The same vectorized Cartesian spring-damper function is 0.78 and the
load 0.88 of 1.13.6. [log](exudynRevisionLog2026c.md#rg12-3-10)

#3007 (found with the test of RG12.3.5): `q[0]` in a symbolic forceUserFunction raises while CreateSymbolicUserFunction
records it, as the vector arguments are recorded with size 0 - also in 1.13.6.

#2996 (step 6, after RG7.10 and RG7.3.4): `const Matrix&` arguments, `Matrix&` / `MatrixContainer&` results; #1864.

#### **CLOSED_RG12.3.11** Make the operators of exudyn.symbolic those of numpy, refuse what numpy defines differently, and compare both

CLOSED 2026-10-17 (#3015; maintainer: no discrepancies between numpy and symbolic, a smaller set of features is fine;
`*` of symbolic vectors raises, with a deprecation flag for the old meaning; `.multiply`): `*` of two vectors or with
a matrix and `==` of vectors raise a TypeError, `special.deprecations.symbolicStarProduct` restores `*`; `multiply`,
numpy's ufuncs, `a / s`, `2**x`, `abs`, `v[-1]`, sequences; the run-time size of `q`, `q_t` of the bodies while
recording; symbolicNumpyCompatibilityTest.py. [log](exudynRevisionLog2026c.md#rg12-3-11)

### **CLOSED_RG12.4** Give symbolic user functions access to the MainSystem and the item functions

#2984. E.g. the current position of a node or a sensor value as a symbolic expression, evaluated in C++.

#### **CLOSED_RG12.4.1** Item outputs as symbolic expressions, read from the MainSystem at evaluation

CLOSED 2026-10-25 (#2984; maintainer 2026-10-25: do it, as proposed): `_SymbolicMainSystem` as the mbs of the recording,
GetNodeOutput, GetObjectOutput, GetObjectOutputBody, GetMarkerOutput, GetSensorValues as `VectorExpressionItemOutput`
read in C++ at every call, the other attributes refused; the same results as Python, about 9 times faster;
symbolicItemOutputTest.py. Writing to the MainSystem and parameters read at evaluation stay out.
[log](exudynRevisionLog2026c.md#rg12-4-1)
### **CLOSED_RG12.5** Complete the tests of the symbolic user functions

CLOSED 2026-10-16 (#2985): symbolicUserFunctionSignaturesTest.py evaluates all 30 signatures against Python and solves
seven items with both; it found four gaps, fixed: a StdVector2D result, bool and OutputVariableType arguments,
matrix arguments of UserFunction.Evaluate. [log](exudynRevisionLog2026c.md#rg12-5)

### **CLOSED_RG12.6** Make * of symbolic vectors and matrices the product of the components, as numpy, in 2029

CLOSED 2026-10-17 as a step (maintainer: a delayed issue, the plan does not wait three years): #3016 stays open with the
deadline 2029-01-01 - then `*` becomes numpy's product of the components and `special.deprecations.symbolicStarProduct`
is removed.

### **CLOSED_RG12.7** Refuse float() of a symbolic expression while recording

CLOSED 2026-10-17 (#3017; maintainer: yes, raise an error): `__float__` of an expression or a named variable raises a
TypeError while recording; shells.py, which evaluated its mappings with float(), and symbolicModuleTest.py use
`Evaluate()`. [log](exudynRevisionLog2026c.md#rg12-7)

### **CLOSED_RG12.8** Add the transposed matrix, rows, slices and the component-wise functions of symbolic vectors

CLOSED 2026-10-17 (#3018): `A.T`, `transpose()`, `A[i]`, `v[a:b]`, a vector plus or minus a scalar or a list,
numpy's functions of each component of a vector; left out as not needed: `npMatrix * v`, functions of matrices,
slices of matrices. [log](exudynRevisionLog2026c.md#rg12-8)

### **CLOSED_RG12.47** Provide the rotation functions of cUtilities for symbolic user items, with an argument functions

#3069 (maintainer 2026-10-23): a selected list of exudyn.cUtilities / rigidBodyUtilities with the same names and arguments plus a last argument functions (exudyn.symbolic, or exudyn.cMath, numpy, math); first the analysis of what fails or is missing, then the module, its test, and the test scripts that use it.

#### **CLOSED_RG12.47.1** Analyse which functions are useful and what fails, and recommend the module

CLOSED 2026-10-23 (#3069): [internals/symbolic.md](../dev/internals/symbolic.md) - 21 functions, the shared math names, what fails (cMath and math on symbolic values, IfThenElse with a number, no cross product), numpy records too; recommended exudyn.symbolicUtilities with functions=exudyn.symbolic and three helpers. Waiting for the decisions. [log](exudynRevisionLog2026c.md#rg12-47-1)

#### **CLOSED_RG12.47.2** Write the module and its test model against cUtilities

CLOSED 2026-10-23 (#3069; maintainer: python/exudyn/symbolicUtilities.py, the list as proposed, a symbolic result for exudyn.symbolic and a numpy array for numpy, math and cMath): the 21 functions, symbolicUtilitiesTest.py against cUtilities. [log](exudynRevisionLog2026c.md#rg12-47-2)

#### **CLOSED_RG12.47.3** Use the module in the test scripts of the symbolic user items

CLOSED 2026-10-23 (#3069): userRigidBodyTest.py writes its symbolic user functions with it, 45 lines less, result unchanged; the other user item scripts have no rotation functions of their own. [log](exudynRevisionLog2026c.md#rg12-47-2)

#### **CLOSED_RG12.47.4** A cross product of symbolic vectors

CLOSED 2026-10-24 (#3070; maintainer 2026-10-23: the gaps of exudyn.symbolic get issues of their own): `esym.cross(a, b)`, as np.cross, of symbolic vectors or one a list. [log](exudynRevisionLog2026c.md#rg12-47-4)

#### **CLOSED_RG12.47.5** The constant pi in exudyn.symbolic

CLOSED 2026-10-24 (#3071): `esym.pi`, the float of math.pi. [log](exudynRevisionLog2026c.md#rg12-47-4)

#### **CLOSED_RG12.47.6** IfThenElse accepting a number as branch

CLOSED 2026-10-24 (#3072): the condition and both branches may be numbers, eight overloads of the template. [log](exudynRevisionLog2026c.md#rg12-47-4)

#### **CLOSED_RG12.47.7** cUtilities.RotationVector2RotationMatrix for rotation vectors longer than 2 pi

CLOSED 2026-10-24 (#3073): the reduction of the angle by 2 pi removed; checked against RotationMatrixX and ExpSO3 at 7 and 13 in cUtilitiesTest.py. [log](exudynRevisionLog2026c.md#rg12-47-4)

### **CLOSED_RG12.48** Document the mathematical functions of exudyn.symbolic and test Diff

Maintainer 2026-10-24: the function list of the symbolic documentation is copy-paste text and says std:: where the
musl implementation computes; Diff is marked UNTESTED.

#### **CLOSED_RG12.48.1** The mathematical functions in one paragraph, with what computes them

CLOSED 2026-10-24 (#3074): one paragraph instead of 20 entries, the three ways they are computed; atan2 documented. [log](exudynRevisionLog2026c.md#rg12-48)

#### **CLOSED_RG12.48.2** Test the derivative of every operation and function

CLOSED 2026-10-24 (#3075): symbolicModuleTest.py, 32 expressions against a central difference, 14 refusals; UNTESTED removed. [log](exudynRevisionLog2026c.md#rg12-48)

#### **CLOSED_RG12.48.3** The sign of the derivative of atan2

CLOSED 2026-10-24 (#3076): found by RG12.48.2. [log](exudynRevisionLog2026c.md#rg12-48)

### **CLOSED_RG12.49** Optimize symbolic expressions: simplification and merging of duplicates

Maintainer 2026-10-25: `x*0`, `x+0` and numbers; `cos(q[2])` written twice is two nodes of the recording, computed twice;
the optimization belongs to the expressions, as a function with levels and merging of duplicates, leaves included.

#### **CLOSED_RG12.49.1** Evaluate the simplification and the merging, and propose

CLOSED 2026-10-25 (#3085): [internals/symbolic.md](../dev/internals/symbolic.md) -
numbers are folded when recording already; 20 % of the operations of userRigidBodyTest.py are duplicates, 7 of the 16
operations of a numpy object product trivial; proposed: merging by class and operand slots (any depth, the same bits)
and the rules, in FlatProgram::Build with a switch; waiting for the decision. [log](exudynRevisionLog2026c.md#rg12-49)

#### **CLOSED_RG12.49.2** esym.Optimize and the optimize argument of CreateSymbolicUserFunction

CLOSED 2026-10-25 (#3091; maintainer: as recommended in the design file): esym.Optimize(expressions, level=1,
mergeDuplicates=True), CreateSymbolicUserFunction(optimize=True); userRigidBodyTest.py 314 -> 227 operations, a rigid-body
force written for clarity 0.31 -> 0.15 s; symbolicOptimizeTest.py. [log](exudynRevisionLog2026c.md#rg12-49-2)

#### **CLOSED_RG12.49.3** IfThenElse in the flat program

CLOSED 2026-10-25 (#3089): IfThenElse has its three operands; the flat program computes both branches, the condition
selects. [log](exudynRevisionLog2026c.md#rg12-49-2)

#### **CLOSED_RG12.49.4** Deep recordings without a stack overflow

CLOSED 2026-10-25 (#3090; maintainer 2026-10-25: all five proposals, and SetValue raises while a function is recorded):
a new expression from the recorded values of its operands, deletion, str() without recursion; Evaluate and Diff of the
tree above 10000 operations raise; esym.GetDepth; a chain of 4000 steps 1.0 -> 0.013 s. [log](exudynRevisionLog2026c.md#rg12-49-4-2)
#### **CLOSED_RG12.49.5** Free a named symbolic matrix

CLOSED 2026-10-25 (#3092): the node was freed; the constructor of a named matrix from an array counted it twice in
Matrix.__newCount. symbolicOptimizeTest.py counts the named matrix. [log](exudynRevisionLog2026c.md#rg12-49-5)

#### **CLOSED_RG12.49.6** bool() of a symbolic value refuses while recording

CLOSED 2026-10-25 (#3096; maintainer 2026-10-25: an if on a symbolic value is meaningless while recording, an if on a
Python value stays): `__bool__` of esym.Real raises a TypeError naming IfThenElse and Evaluate(); before, every symbolic
value was true. [log](exudynRevisionLog2026c.md#rg12-49-6)

### **CLOSED_RG12.50** The flat program of expressions, the export of recordings and the symbolic model of a system

Maintainer 2026-10-25: GetFlatProgram for expressions; the evaluation graph exported as text or another format, to
sympy; a symbolic assembly of a model of symbolic user items, for control. Decided 2026-10-25: the formats 'Python',
'symbolic', 'numpy', 'sympy', flatten, exudyn/misc/symbolicExport.py, the speed measured; the system model later, in
its own design file. [internals/symbolic.md](../dev/internals/symbolic.md)

#### **CLOSED_RG12.50.1** Evaluate the flat program of expressions, the export formats and the assembly, and propose

CLOSED 2026-10-25 (#3086): [internals/symbolic.md](../dev/internals/symbolic.md) - esym.GetFlatProgram for expressions
needs no function concept; a Python structure of the operations as the export, writers to Python source and sympy;
SymbolicSystem(mbs) by the local-to-global maps, the connectors through sympy, which differentiates the marker
functions; waiting for the decision. [log](exudynRevisionLog2026c.md#rg12-50)

#### **CLOSED_RG12.50.2** The flat program as a Python structure, for user functions and expressions, and its plain writer

CLOSED 2026-10-25 (#3087): GetFlatProgramData() of UserFunction and esym, esym.GetFlatProgram(expressions, arguments,
resultNames, format, flatten, name), flatten, FlatName() per expression class; the format 'Python' of
exudyn/misc/symbolicExport.py equals the C++ text. [log](exudynRevisionLog2026c.md#rg12-50-2)

#### **CLOSED_RG12.50.3** The executable formats exudyn.symbolic, numpy and sympy, and ToString(format=...)

CLOSED 2026-10-25 (#3088): 'symbolic', 'numpy', 'sympy' computing what Exudyn computes, ToFunction, ToSympy,
ToString(format=...); symbolicExportTest.py; 0.7 M entries per second against 4 M of the C++ text.
[log](exudynRevisionLog2026c.md#rg12-50-2)

#### **CLOSED_RG12.50.4** Design the symbolic model of a system of user items

CLOSED 2026-10-25: moved to RG12.51 (maintainer 2026-10-25: symbolic system models become a new step).

#### **CLOSED_RG12.50.5** Implement the symbolic model of a system of user items

CLOSED 2026-10-25: moved to RG12.51.

### **CLOSED_RG12.51** Symbolic system models

CLOSED 2026-11-01 (all sub-steps closed; the export of RG12.51.5 moved to RG14.5).

Maintainer 2026-10-25: from a model built of user items with symbolic user functions, the equations of motion as one
symbolic program - mass matrix, forces, constraints - for control, linearization and code generation; first ideas in
the first version of docs/dev/design/symbolicExport.md, section 7, in git at commit 9790d8c5. After the symbolic steps of RG12
are completed.

#### **CLOSED_RG12.51.1** Design the symbolic system model, in its own design file

CLOSED 2026-10-26 (#3109; maintainer 2026-10-26: a design file; the assembly by the LTG maps, sparse matrices, export
and GPU evaluation with Numba first, explicit integration by residuals per object, a generalized-alpha solver in Python
with the settings of SimulationSettings checked against the internal solvers, the Jacobians by esym.Diff):
docs/dev/design/symbolicSystem.md - per object a flat program, kinds of objects
sharing one recording, the global matrices as triplets; explicit integration with a constant mass matrix or a
matrix-free product from the residuals; the Jacobians as programs by symbolic differentiation (RG12.54); five
sub-steps and four decisions proposed. [log](exudynRevisionLog2026c.md#rg12-51-1)

Decisions (maintainer 2026-10-26, design §8): residual and (sparse) mass matrix both available, the implicit
integrators need only the residual; exudyn.symbolic and numpy first, Numba for the GPU; exudyn/misc/symbolicSystem.py
for model and solver, special, not for the broad use; symbolic differentiation into a new program as the target of
RG12.54, a Jacobian column by column by esym.Diff before it. RG12.55, the user items with the interfaces of the
built-in items, comes before the system model goes deeper (RG12.51.4).

#### **CLOSED_RG12.51.2** Implement the symbolic system model of user bodies and generic ODE2 objects

CLOSED 2026-10-26 (#3110): exudyn/misc/symbolicSystem.py, SymbolicSystem(mbs, evaluator): kinds of objects with the
same recordings, the LTG tables, MassMatrixTriplets, MassMatrix (dense or scipy sparse), Forces, Residual;
symbolicSystemTest.py equals MainSolverImplicitSecondOrder to 4.4e-16. [log](exudynRevisionLog2026c.md#rg12-51-2)

#### **CLOSED_RG12.51.3** Write the generalized-alpha solver in Python on the symbolic system

CLOSED 2026-10-27 (#3126; maintainer 2026-10-27: three of the next RG12 steps): SolveGeneralizedAlpha, the algorithm
of CSolverImplicitSecondOrder with the exact Jacobian of the residual, the settings of timeIntegration;
symbolicGeneralizedAlphaTest.py 1e-10 to SolveDynamic. Constraints with RG12.51.4. [log](exudynRevisionLog2026c.md#rg12-51-3)

#### **CLOSED_RG12.51.4** Take the user items of RG12.55 into the symbolic system: rigid bodies, joints, connectors

CLOSED 2026-10-31 (no issue of its own): rigid bodies, connectors (RG12.51.4.1, #3129), joints (RG12.51.4.2, #3141), their Jacobians in one pass (RG12.51.4.3, RG12.51.4.4; #3166, #3169); the sphere-sphere contact is RG12.55.5, the loads RG12.51.8.

##### **CLOSED_RG12.51.4.1** Take ObjectConnectorUser on markers of user bodies and of the ground, with the rotations

CLOSED 2026-10-28 (#3129; maintainer 2026-10-28: do the suggested RG12 steps, measure the CPU times): MarkerBodyPosition
and MarkerBodyRigid on ObjectUserBody and the ground, the rotations when the connector requests Orientation, the exact
Jacobian composed of the marker derivatives; symbolicUserRigidBodiesTest.py: SolveExplicit 1.0e-15 and
SolveGeneralizedAlpha 3.2e-11 to SolveDynamic, the Jacobian 9.3e-11, and the times. [log](exudynRevisionLog2026c.md#rg12-51-4-1)

##### **CLOSED_RG12.51.4.2** Take ObjectJointUser into the symbolic system: constraint equations and reaction forces

CLOSED 2026-10-28 (#3141; maintainer 2026-10-28: make SymbolicSystem take ODE1 items and joints): AlgebraicEquations and
ReactionForces from the recorded joint functions and the marker Jacobians; SolveGeneralizedAlpha equal to SolveDynamic
to 1.1e-11 at Newton tolerance 1e-13, 90 times slower (constraint blocks by central differences).
[log](exudynRevisionLog2026c.md#rg12-51-4-2)

##### **CLOSED_RG12.51.4.3** Connector and joint Jacobians by the one-pass derivative of one expression per item in the variables of its nodes

CLOSED 2026-10-29 (#3166; maintainer 2026-10-29: per body for body markers, per node for node markers, ltg maps for both; small differences to the C++ items accepted): SymbolicSystem(mbs, itemJacobians='onePass'), one esym.Function per connector or joint in the variables of its bodies and nodes, z and t; equal to the chain rule to 1.2e-19, the system Jacobian 5.7 times faster, SolveGeneralizedAlpha 1.6 times; the default stays chainRule until decided. [log](exudynRevisionLog2026c.md#rg12-51-4-3)

##### **CLOSED_RG12.51.4.4** The one-pass Jacobians of connectors and joints the only method; the chain rule removed

CLOSED 2026-10-29 (#3169; maintainer 2026-10-29: yes, onePass, remove the chain-rule code): the argument itemJacobians removed (not released), _ConnectorJacobian and _JointJacobian by _ItemFunction, about 120 lines less; symbolicSystemItemJacobiansTest.py against central differences 1.0e-13 and SolveDynamic 5.1e-12. [log](exudynRevisionLog2026c.md#rg12-51-4-4)

#### **CLOSED_RG12.51.5** Export the equations of motion: the programs, the sparsity pattern and the scatter as C++ and Python

CLOSED 2026-11-01 (maintainer 2026-11-01: done together with the GPU tests, as their CPU reference): moved to RG14.5.

#### **CLOSED_RG12.51.6** Evaluate the kinds by Numba for the GPU, with explicit integration

CLOSED 2026-10-28 (maintainer 2026-10-28: the GPU work in a group of its own): moved to RG14.4 (#3139).

#### **CLOSED_RG12.51.7** Put SymbolicSystem on a base class SymbolicSystemBase, evaluate by exudyn.symbolic only, write the state back to mbs

CLOSED 2026-10-26 (#3113; maintainer 2026-10-26: extracted from mbs, its data reused, the state written back for visualization and sensors, only the solve new; exudyn.symbolic only, numpy by a later export; what exudyn.symbolic lacks is added there, not worked around; a base class for the solvers): SymbolicSystemBase with the interface of the solvers and central differences as its Jacobian; SetSystemState, InitialState, IsMassMatrixConstant; the evaluator argument and the wrapper of #3108 removed; recordings that read mbs refused; scipy imported at the start. [log](exudynRevisionLog2026c.md#rg12-51-7)

#### **CLOSED_RG12.51.8** Take the built-in loads into the symbolic system, constant or with a symbolic user function

CLOSED 2026-10-27 (#3118; maintainer 2026-10-27: three of the next RG12 steps): SymbolicLoad; the four loads on
MarkerNodePosition of point nodes, MarkerNodeCoordinate and the body markers of ObjectUserBody by its symbolic
Jacobian and mass integral functions, bodyFixed by its rotation matrix, the Jacobian by EvaluateJacobian;
symbolicSystemLoadsTest.py 1.5e-15 to SolveDynamic. [log](exudynRevisionLog2026c.md#rg12-51-8)

#### **CLOSED_RG12.51.9** Take ObjectConnectorUser with a symbolic forceUserFunction on markers of point nodes and the ground into the symbolic system

CLOSED 2026-10-26 (#3121; maintainer 2026-10-26: the explicit solver with a relevant system): the marker states from the node coordinates or the fixed positions, the forces scattered, the Jacobian by EvaluateJacobian; symbolicExplicitSolverTest.py on a net of 4 x 4 mass points with spring-dampers, 2.6e-14 to SolveDynamic. [log](exudynRevisionLog2026c.md#rg12-55-6)

#### **CLOSED_RG12.51.10** The equations of motion of the system as symbolic expressions and flat program

CLOSED 2026-10-28 (#3130; maintainer 2026-10-28: retrieve the symbolic equations and the flat program of a system, two
examples): SymbolicSystem.Equations(format='symbolic'|'sympy') - mass matrix, forces, residual in q, q_t, q_tt, t, each
recording called with symbolic arguments through its symbolicExport code - and GetFlatProgram(format); examples
symbolicSystemSpringDamper.py (2 coordinates) and symbolicSystemRigidBodyPendulum.py (9); symbolicSystemEquationsTest.py
equal to the system to 7.5e-15. [log](exudynRevisionLog2026c.md#rg12-51-10)

#### **CLOSED_RG12.51.11** Evaluate the forces and the mass matrix by one recording of the composed system

CLOSED 2026-10-28 (#3131; maintainer 2026-10-28: why is the symbolic system slow with the explicit solver - improve it):
the forces and the mass matrix entries of Equations recorded once, Forces, MassMatrix and Residual one call each
(composeSystem=True); a dense LU up to 200 coordinates. SolveExplicit RK44 of the chain of symbolicUserRigidBodiesTest.py
0.96 s -> 0.049 s, explicit Euler 0.020 s; SolveDynamic 0.11 s with the same recordings, 0.014 s with the built-in items.
[log](exudynRevisionLog2026c.md#rg12-51-11)

#### **CLOSED_RG12.51.12** Equations: flags for the results, the mass matrices of the bodies, no residual

CLOSED 2026-10-28 (#3132; maintainer 2026-10-28: flags for the terms of Equations, what forces means with and without the
inverse per body, which matters most for the next tests; remove the residual): Equations(massMatrix, forces,
massMatrixBlocks), the blocks also recorded for the composed system (RK44 with the inverse per body 0.054 -> 0.043 s);
GetFlatProgram(results) a function Equations(q, q_t, t). [log](exudynRevisionLog2026c.md#rg12-51-12)

#### **CLOSED_RG12.51.13** ODE1 and algebraic coordinates in the interface and the solvers of the symbolic system

CLOSED 2026-10-28 (#3134; maintainer 2026-10-28: include ODE1 and AE so that there is no gap; a final object may couple all
kinds of coordinates): SymbolicSystemBase with nODE1, nAE, ODE1RightHandSide, AlgebraicEquations, ReactionForces,
SystemResidual, SystemJacobian; SolveExplicit with ODE1; SolveGeneralizedAlpha with ODE1 (trapezoidal rule) and index-3
constraints as Exudyn; NumpySystem with both; symbolicSystemODE1AETest.py equal to SolveDynamic to 1.9e-10 (Newton
tolerance), explicit 6.5e-15. [log](exudynRevisionLog2026c.md#rg12-51-13)

#### **CLOSED_RG12.51.14** Take ObjectGenericODE1 with a symbolic rhsUserFunction into the symbolic system

CLOSED 2026-10-28 (#3144; maintainer 2026-10-28: make SymbolicSystem take ODE1 items and joints; do RG12.51.14 now):
ODE1RightHandSide, ODE1Jacobian, InitialStateODE1, LoadCoordinate on ODE1 coordinates; symbolicSystemODE1Test.py:
SolveGeneralizedAlpha 8.3e-14, RK44 6.5e-15 to SolveDynamic. [log](exudynRevisionLog2026c.md#rg12-51-14)

#### **CLOSED_RG12.51.15** Exact constraint blocks of ObjectJointUser in SystemJacobian, from the recordings and the marker Jacobians

CLOSED 2026-10-28 (#3145; maintainer 2026-10-28: do RG12.51.15 now): SymbolicSystem.SystemJacobian exact - C_q, C_q^T,
the derivative of the reaction forces, the ODE1 block -, equal to the central differences to 1.2e-13;
SolveGeneralizedAlpha with joints 4.2 s -> 0.44 s (SolveDynamic 0.059 s). [log](exudynRevisionLog2026c.md#rg12-51-15)

#3145. With the central differences of #3141 SolveGeneralizedAlpha is 90 times slower than SolveDynamic.

#### **CLOSED_RG12.51.16** The constraint equations and reaction forces of the joints in Equations and GetFlatProgram

CLOSED 2026-10-28 (#3146; maintainer 2026-10-28: do RG12.51.16 now): Equations(algebraicEquations, reactionForces), the
variable lambda_, GetFlatProgram(results); equal to AlgebraicEquations and ReactionForces to 4e-15 as numpy code and as
sympy. [log](exudynRevisionLog2026c.md#rg12-51-16)

#3146. Needed by the export, RG12.51.5.

#### **CLOSED_RG12.51.17** Name the algebraic coordinates lambda_ and the sizes without abbreviations in symbolicSystem.py and its test models

CLOSED 2026-10-28 (#3148; maintainer 2026-10-28: use lambda, not lam, and no abbreviations): lambda_ in the arguments and variables, as lambda is a keyword of Python; nODE1, nODE2, nSystem for n1, n2, nSys. [log](exudynRevisionLog2026c.md#rg12-51-17)

#### **CLOSED_RG12.51.18** Name the algebraic coordinates z in symbolicSystem.py, its test models and design note, and in the nomenclature

CLOSED 2026-10-28 (#3150; maintainer 2026-10-28: lambda_ is not readable, z is the quantity of the nomenclature; the formulas of the documentation keep lambda): z for lambda_ in the arguments, variables, the variable of Equations() and the result of the solvers; the docstrings say "the Lagrange multipliers lambda of the documentation"; notation.md. [log](exudynRevisionLog2026c.md#rg12-51-18)

#### **CLOSED_RG12.51.19** Name the equations of symbolicSystem.py as Exudyn: ODE2RHS, ODE1RHS, ODE2ReactionForcesLHS, ODE1ReactionTermsLHS, ODE2Residual

CLOSED 2026-10-29 (#3155; maintainer 2026-10-28: RHS and LHS forces kept apart as in Exudyn, ODE2 in the name of what is only for ODE2; do the renames of design section 12.5): the methods, the results and arguments of Equations and GetFlatProgram, NumpySystem(massMatrix, ode2RHS, ..., ode1RHS); ODE1ReactionTermsLHS new, zero in the base class. [log](exudynRevisionLog2026c.md#rg12-51-19)

#### **CLOSED_RG12.51.20** The side of the residual in its name: ODE2ResidualLHS, ODE2ResidualLHSJacobian

CLOSED 2026-10-29 (#3156; maintainer 2026-10-29: ODE2Residual and ODE2ResidualJacobian shall say RHS or LHS, otherwise the sign is unclear): the residual M q_tt - f has all terms on the LHS. [log](exudynRevisionLog2026c.md#rg12-51-20)

#### **CLOSED_RG12.51.21** The ODE1 equations in Equations() and GetFlatProgram()

CLOSED 2026-10-29 (#3162; maintainer 2026-10-29: add the ODE1 equations in Equations()): Equations(ODE1RHS=True), the result 'ODE1RHS' of the variable y, GetFlatProgram with y, SystemVariables.Equations with y; checked in symbolicSystemODE1Test.py. [log](exudynRevisionLog2026c.md#rg12-51-21)

#### **CLOSED_RG12.51.22** Write the state of each step into mbs by the references of GetSystemStateDict in the Python solvers

CLOSED 2026-10-31 (#3173; maintainer 2026-10-31: can the copying in Step() be avoided, or the state written by the write period only; the reference of GetSystemStateDict is missing in the docs): _Output of exudyn.symbolics.solvers writes into the vectors of GetSystemStateDict(reference=True), 0.8 us per step for 300 ODE2 coordinates instead of 18 us; writing only when due not needed then; the section Copying and referencing C++ objects names the references. [log](exudynRevisionLog2026c.md#rg12-51-22)

### **CLOSED_RG12.52** Introduce exudyn.symbolic in its reference page

CLOSED 2026-10-25 (#3094; maintainer 2026-10-25: the introduction section to Python-C++ interface/Symbolic has to be
improved significantly, giving an overview and the background of the capabilities): six paragraphs in
definitions/pybindSymbolic.py instead of one sentence. [log](exudynRevisionLog2026c.md#rg12-52)

### **CLOSED_RG12.53** Algorithmic symbolic functions: assignments by Assign, loops recorded as loops

Optional, no issue (maintainer 2026-10-25): a recorded function as an algorithm instead of one expression - a
variable assigned during the recording, `a.Assign(a + 1)`, as an operation of the flat program, and with it loops whose
count is a symbolic value. SetValue during the recording raises (RG12.49.4), as a changed value is not recorded.

CLOSED 2026-11-02, not done (maintainer 2026-11-02: not for now; no issue exists).

### **CLOSED_RG12.54** Derive the Jacobians of symbolic user functions by esym.Diff

#3108 (maintainer 2026-10-26), an analysis first: the Jacobians of position, rotation, constraint and residual
functions by forward differentiation - per coordinate q[i] and q_t[i] it works now, but slowly; whether a derivative
can be one more flat program, and whether n derivatives of a function of n arguments need a local stack of their own.
Maintainer 2026-10-26: symbolic differentiation into a new program is the target; a Jacobian without a new program
stays as an option and as the comparison.

2026-10-26: the Jacobian of RG12.54.1 through a wrapper of esym.Real was removed again with #3113 (maintainer: what exudyn.symbolic lacks is added there, not worked around); Diff of vectors and matrices is RG12.58, the forward derivative of a flat program RG12.59.

CLOSED 2026-10-29: the numbers of the Jacobians by the one-pass derivative (RG12.59) and the table (RG12.65.2); the derivative as new nodes moved to RG12.65.6 (#3163), #3108 closed as superseded.

#### **CLOSED_RG12.54.1** A Jacobian matrix column by column by esym.Diff

CLOSED 2026-10-26 (#3108 stays open for RG12.54.2): SymbolicSystem.ResidualJacobian(q, q_t, q_tt, t, factor_q,
factor_q_t, factor_q_tt, sparse), the residual of each kind once as scalar esym.Real expressions of named variables,
one Diff per entry; against central differences 6e-9, against the solver 1.2e-8 relative.
[log](exudynRevisionLog2026c.md#rg12-54-1)

#### **CLOSED_RG12.54.2** Analyse the derivative as a new flat program

CLOSED 2026-10-29 (#3108 closed, superseded by #3163; maintainer 2026-10-29: check whether it is still needed with the table): the numbers of a Jacobian come from the one-pass derivative (RG12.59, #3116) and SymbolicProgram (RG12.65.2, #3157); the derivative as a new program is still needed for the export of Jacobians, the GPU and second derivatives, but as a column of the table instead of a function per node class: RG12.65.6.

#### **CLOSED_RG12.54.3** Give Diff of pow the derivative of a constant exponent for a base <= 0

CLOSED 2026-10-28 (#3135): ExpressionPower::Diff and the one pass without the log term where the exponent does not depend
on the variable; symbolicOnePassJacobianTest.py compares the tree also there. [log](exudynRevisionLog2026c.md#rg12-54-3)

### **CLOSED_RG12.55** Collect user items with the interfaces of the built-in items in exudyn/misc/symbolicUserItems.py

#3111 (maintainer 2026-10-26): user items with symbolic user functions, created with the same interface as the built-in
items of itemInterface - a user rigid body as ObjectRigidBody, a parameter the user item lacks refused or noted - so
that the same systems are built with the same calls. First the list of what a good representation of multibody systems
needs; at least mass point 3D, rigid body 3D, revolute, prismatic, spherical and distance joint, spring-damper,
torsional spring-damper, sphere-sphere contact. Before RG12.51.4.

Maintainer 2026-10-26 on the design: the Create signatures on UserItemCreator(mbs), sufficient for now; a small set of items first; connectors by an extension of ObjectConnectorUser (RG12.55.6), not as user bodies without mass; a connector drawn by a Python graphicsDataUserFunction.

CLOSED 2026-11-03 (#3111): the user items with the interfaces of the built-in items, all sub-steps closed. [log](exudynRevisionLog2026c.md#rg12-55-13)

#### **CLOSED_RG12.55.1** List what the user items need, and propose their interface

CLOSED 2026-10-26: docs/dev/design/symbolicUserItems.md - the Create functions of mbs with the same signatures on a
creator object, connectors and contacts as user bodies without mass on the nodes of both bodies (a symbolic
ObjectConnectorUser is not possible), joints as ObjectJointUser; the table of the items with their supported and refused
arguments, the order, five decisions. [log](exudynRevisionLog2026c.md#rg12-55-1)

#### **CLOSED_RG12.55.2** The creator and the first items: ground, mass point, spring-damper, force

CLOSED 2026-10-27 (#3125; maintainer 2026-10-27: three of the next RG12 steps): exudyn/misc/symbolicUserItems.py,
UserItemCreator with CreateGround, CreateMassPoint, CreateSpringDamper, CreateForce of the arguments of mbs, Record;
symbolicUserItemsTest.py equal to the built-in items to 7e-16. [log](exudynRevisionLog2026c.md#rg12-55-2)

#### **CLOSED_RG12.55.3** Rigid body and torsional spring-damper

CLOSED 2026-10-28 (#3128; maintainer 2026-10-28: do the suggested RG12 steps, measure the CPU times of the symbolic and
the internal integration): CreateRigidBody (ObjectUserBody on NodeRigidBodyRxyz, the equations of ObjectRigidBody with
the center of mass) and CreateTorsionalSpringDamper (ObjectConnectorUser on rigid markers); symbolicUserRigidBodiesTest.py
equal to the built-in items to 1.9e-14, the times printed. [log](exudynRevisionLog2026c.md#rg12-55-3)

#### **CLOSED_RG12.55.4** The joints: revolute, prismatic, spherical, distance

CLOSED 2026-10-28 (#3140; maintainer 2026-10-28: make SymbolicSystem take the joints, which needs them): ObjectJointUser
with the equations of the built-in joints and their derivative; symbolicUserJointsTest.py equal to the built-in joints to
2.1e-12 (Newton tolerance). [log](exudynRevisionLog2026c.md#rg12-55-4)

#### **CLOSED_RG12.55.5** The sphere-sphere contact

CLOSED 2026-11-01 (#3187): CreateSphereSphereContact, the linear contact of impactModel 0 on the frames and twists,
switched by the gap; symbolicUserContactTest.py equal to the built-in contact to 4e-6 without damping (RK44); with damping
and with the implicit solver the open questions of RG12.55.8. [log](exudynRevisionLog2026c.md#rg12-55-5)

#### **CLOSED_RG12.55.6** Give ObjectConnectorUser a recordable force function of the marker states and a graphicsDataUserFunction

CLOSED 2026-10-26 (#3119; maintainer 2026-10-26: extend ObjectConnectorUser; two markers with named arguments as ObjectJointUser; the returning function becomes the forceUserFunction, the ConnectorMarker form kept under another name for forces at computed points of flexible bodies; drawn by a Python graphicsDataUserFunction): forceUserFunction of the marker states returning the forces (and torques), markerAccessUserFunction, graphicsDataUserFunction; userConnectorTest.py and userConnectorContactTest.py with both, results unchanged. [log](exudynRevisionLog2026c.md#rg12-55-6)

#### **CLOSED_RG12.55.7** Draw ObjectJointUser by a graphicsDataUserFunction, and the joints of UserItemCreator as the built-in ones

CLOSED 2026-10-29 (#3147, #3161; maintainer 2026-10-29: a simplified drawing of joints and connectors is sufficient,
the drawing of the native C++ items can come in postprocessing): the graphicsDataUserFunction of ObjectJointUser, the
joints of UserItemCreator drawn as cylinder, sphere and line; the redraw calls the user functions of connectors, so
ObjectConnectorUser draws too (it never did); symbolicUserItemsDrawingTest.py. [log](exudynRevisionLog2026c.md#rg12-55-7)

#3147. The joints of #3140 are not drawn.

#### **CLOSED_RG12.55.8** Clarify the user contact switched within a step: the implicit solver and the damping

CLOSED 2026-11-01 (#3188, #3197): the user contact switched by a data node in its recorded post-Newton step, as the
built-in one, with the impact models 1 and 2: equal to it to 2e-14 by generalized-alpha and RK44, with damping and
restitution; the implicit solution converges with the step size. [log](exudynRevisionLog2026c.md#rg12-55-8)

#3188: the implicit solver does not converge with the step size for the user contact, and with damping the user
contact and the built-in one, switched at the end of a step by its data node, have different solutions; the switch by
data coordinates of RG12.66 as the remedy is to be checked. #3197 (maintainer 2026-11-01: no switching instant within
the step; the restitution model recommended in the examples, not the default).

#### **CLOSED_RG12.55.9** The Cartesian and the rigid-body spring-damper, the coordinate constraint and the torque

CLOSED 2026-11-01 (#3193): CreateCartesianSpringDamper, CreateRigidBodySpringDamper (both formulations),
CreateCoordinateConstraint as ObjectGenericDAE - whose massMatrix may now be empty -, CreateTorque;
symbolicUserConnectorsTest.py against the built-in items (2.4e-12) and SymbolicSystem (5.7e-12). Left: the planar
items, the generic joint, the Lie group rigid body. [log](exudynRevisionLog2026c.md#rg12-55-9)

#### **CLOSED_RG12.55.10** Count which functions of HT and twist the user items use, and decide which stay, become methods of the HT or are missing

#3178; once more user items are written on HT0, twist0, HT1 and twist1.

CLOSED 2026-11-03 (#3178 resolved; maintainer 2026-11-03: do the remaining RG12.55 sub-steps): the parts of HT and twist used directly, Relative, the composition, GetRxyz, LogSE3 and SetExpSE3 by the rigid-body spring-damper, RelativeTwist by the torsional spring-damper, PointVelocity and LocalTwist never; the joints write their Jacobians by hand; proposals in RG12.55.13. [log](exudynRevisionLog2026c.md#rg12-55-10)

#### **CLOSED_RG12.55.11** One kind per Create function of UserItemCreator, the variants fixed at recording; IfThenElse of the utilities by the type of the condition

CLOSED 2026-11-01 (#3203; maintainer 2026-11-01: why separate paths for the two contact models and the two formulations - one user function, the switch by the fixed settings at recording; and an IfThenElse that records only the active branch of a number, checked first): the kinds sphereSphereContact and rigidBodySpringDamper, one force function each with the impact model or the formulation as a Python constant, Record once per kind and variant; exudyn.symbolics.utilities.IfThenElse; the same results to the bit. [log](exudynRevisionLog2026c.md#rg12-55-11)

#### **CLOSED_RG12.55.12** List which HT and twist functions the C++ items use or could use: the Jacobians of the rigid-body coordinates and of compositions of HT

#3178 (maintainer 2026-11-01: a second sub-step, though not directly symbolic; it shows which kinds of functions are needed - common HT Jacobians of the rigid-body coordinates and the Jacobians of HT compositions are expected to show up several times). The connectors, joints, markers and rigid nodes of src/, by the operations they compute on frames and velocities.

CLOSED 2026-11-03 (#3178 resolved): the C++ connectors and joints on the frames of the connector interface - the joint frame, the relative position, rotation, velocity and angular velocity in frame 0, the Tait-Bryan angles -, their Jacobians by AutoDiff of the marker variations chained with the marker Jacobians; the rigid nodes with the position and rotation Jacobians and the derivative of J_rot^T v; 14 marker Jacobian derivatives each by itself. [log](exudynRevisionLog2026c.md#rg12-55-10)

#### **CLOSED_RG12.55.13** Decide the proposals of the HT analysis: the difference of twists, the Jacobian of a user joint from its constraints by esym.Jacobian

After the analysis of RG12.55.10 and RG12.55.12, proposed: HT and Twist stay as they are, with RelativeTwist and PointVelocity; new: twist1 - twist0, so that A0^T (v1 - v0) is LocalTwist(HT0, twist1 - twist0), as the C++ connectors compute it; the Jacobian of an ObjectJointUser by the variations [dp0, theta0, dp1, theta1] of its marker frames from its constraint function by esym.Jacobian, the symbolic counterpart of the connector interface of the C++ joints, so that the four hand-written jacobianUserFunction of UserItemCreator go. Not proposed now: one C++ function of the point Jacobian of a frame composition and its derivative for the 14 marker Jacobian derivatives. Its issue is raised after exudev issue apply-proposed. [log](exudynRevisionLog2026c.md#rg12-55-10)

CLOSED 2026-11-03 (#3235 resolved; maintainer 2026-11-03: good to go): twist1 - twist0 for exudyn.Twist and kinematics.Twist; JointJacobianUserFunction, the four hand-written Jacobians replaced; symbolicJointJacobianTest.py. [log](exudynRevisionLog2026c.md#rg12-55-13)

### **CLOSED_RG12.56** Explicit solvers in Python on the system equations: explicit Euler, velocity Verlet, RK44

CLOSED 2026-10-26 (#3112, #3120; maintainer 2026-10-26: before generalized-alpha, constant step size, compatible with SimulationSettings, the inverse of the mass matrix per body; every solver also for a system written with numpy): SolveExplicit and NumpySystem in exudyn/misc/symbolicSystem.py, checked on a net of mass points against SolveDynamic. [log](exudynRevisionLog2026c.md#rg12-56-2)

#### **CLOSED_RG12.56.1** Write the concept into docs/dev/design/symbolicSystem.md

CLOSED 2026-10-26: §9 the interface SystemEquations (nODE2, InitialState, Forces, MassMatrix, IsMassMatrixConstant,
Residual and ResidualJacobian with defaults), SymbolicSystem and a NumpySystem on it, one result format; §10 the three
methods as CSolverExplicit computes them, the settings used and refused, the check against SolveDynamic.
[log](exudynRevisionLog2026c.md#rg12-55-1)

#### **CLOSED_RG12.56.2** NumpySystem, a system written by hand with numpy, on SymbolicSystemBase

CLOSED 2026-10-26 (#3112): NumpySystem(massMatrix, forces, initialState, massMatrixBlocks) on SymbolicSystemBase, a constant matrix or a function; MassMatrixBlocks in the base class, per object in SymbolicSystem. [log](exudynRevisionLog2026c.md#rg12-56-2)

#### **CLOSED_RG12.56.3** The three explicit solvers and their test model against SolveDynamic

CLOSED 2026-10-26 (#3112; maintainer 2026-10-26: the inverse of the mass matrix per body, as Exudyn's explicit solvers, else the speedup is gone and the GPU hard): SolveExplicit, explicit Euler, RK44, velocity Verlet as CSolverExplicit, the inverse per body by computeMassMatrixInversePerBody as batched inverses per kind, the output through mbs; symbolicExplicitSolverTest.py 4e-15 to SolveDynamic. [log](exudynRevisionLog2026c.md#rg12-56-2)

#### **CLOSED_RG12.56.4** Let ObjectUserBody invert its mass matrix per body in Exudyn's explicit solvers

CLOSED 2026-10-26 (#3120): ObjectUserBody inverts its local mass matrix for computeMassMatrixInversePerBody; compared in symbolicExplicitSolverTest.py. [log](exudynRevisionLog2026c.md#rg12-55-6)

### **CLOSED_RG12.57** Let the functions of exudyn.cMath call exudyn.symbolic for a symbolic argument

CLOSED 2026-10-26 (#3114): an overload per function of exudyn.cMath with exudyn.symbolic.Real, all but cbrt, atan2 and pow also mixed with a float; tested in symbolicVectorDiffTest.py. [log](exudynRevisionLog2026c.md#rg12-58)

### **CLOSED_RG12.58** Differentiate vector and matrix expressions by a seed of a variable and component, with a derivative buffer per node

CLOSED 2026-10-26 (#3115; maintainer 2026-10-26: Diff of esym.Vector and esym.Matrix first, the way proposed): DiffSeed (variable, component), DiffRef into a derivative buffer of each vector and matrix node, the rule of every operation, Vector.Diff, Matrix.Diff, Real.Diff(vector, component), UserFunction.EvaluateJacobian; SymbolicSystem.ResidualJacobian by it; symbolicVectorDiffTest.py 1.9e-10 to central differences. [log](exudynRevisionLog2026c.md#rg12-58)

### **CLOSED_RG12.59** Differentiate a flat program by all its variables in one pass, in a memory block of the program

CLOSED 2026-10-28 (#3116; maintainer 2026-10-28: do RG12.59, the one-pass derivative in C++): FlatProgram::Differentiate,
a rule per operation, the block of the program kept; UserFunction.EvaluateJacobian by it (6 us instead of 454 us for a
rigid body force); SymbolicSystem.ResidualJacobian on the composed system, SolveGeneralizedAlpha 0.96 s -> 0.027 s;
symbolicOnePassJacobianTest.py. [log](exudynRevisionLog2026c.md#rg12-59)

### **CLOSED_RG12.60** Call a recording with symbolic arguments, returning its expressions with the arguments substituted

CLOSED 2026-11-01 (#3117 closed, maintainer 2026-11-01: ok): the composition in Python is fast enough (RG12.60.1); the C++ copy is not needed.

#3117: for one program per kind of the symbolic system, connector forces composed with the marker kinematics, and the export. Done in Python for the system by RG12.51.10 (#3130), through the code of exudyn.symbolics.codeExport. Maintainer 2026-10-28: keep it open - first check whether the Python code performs well enough for real-life problems, and whether other cases need the C++.

#### **CLOSED_RG12.60.1** Measure the composition in Python on chains of 10 to 200 rigid bodies: the substitution against the build and the simulation

CLOSED 2026-11-01 (#3117 stays open for the decision): at 200 rigid bodies (1200 coordinates) the calls of the recordings with symbolic arguments take 0.02 s of 0.26 s (revolute joints) and 0.05 s of 0.86 s (spring-dampers) of SymbolicSystem, Optimize the most; the build is below 2 percent of 100 steps of SolveGeneralizedAlpha. Proposed: close #3117, the C++ copy not needed. [log](exudynRevisionLog2026c.md#rg12-60-1)

### **CLOSED_RG12.61** Count the nodes of expressions and flat programs, in total and per kind of operation, by one traversal in C++

CLOSED 2026-10-28 (#3142; maintainer 2026-10-28: a method that counts the nodes, in detail per kind, for the expressions
and the flat program; do it as recommended): esym.GetStatistics(expressions, detailed) and GetStatistics() of Real,
Vector, Matrix and UserFunction, from the flat program of the roots; symbolicStatisticsTest.py.
[log](exudynRevisionLog2026c.md#rg12-61)

### **CLOSED_RG12.62** Recordings with declared inputs: a VariableSet as scope of named variables, esym.Function of expressions and inputs

CLOSED 2026-10-29 (#3149; maintainer 2026-10-28: R2 accepted, shall be done): VariableSet with named Reals, Vectors and
Matrices in their order; esym.Function(result, inputs, name), a UserFunction without item and mbs; the composed system
of SymbolicSystem by it; symbolicFunctionTest.py. [log](exudynRevisionLog2026c.md#rg12-62)

#3149 (maintainer 2026-10-28: R2 accepted, shall be done). Design docs/dev/design/symbolicSystem.md sections 12.6 (R2) and 12.7 (the scopes); first for the composed system (inputs q, q_t, y, lambda_, t), then the parameters as variables and the system variables of option C build on it.

### **CLOSED_RG12.63** System variables in exudyn.symbolic: a VariableSet of the system coordinates, the marker states as their expressions

CLOSED 2026-10-29 (#3151; maintainer 2026-10-28: option C good to go; 2026-10-29: do it): SystemVariables(system) of symbolicSystem.py, the VariableSet of q, q_t, y, y_t, z, t and the marker states as expressions of them, one composition of a marker shared with the connectors and joints; symbolicSystemVariablesTest.py. [log](exudynRevisionLog2026c.md#rg12-63)

#3151 (maintainer 2026-10-28: option C as written in docs/dev/design/symbolicSystem.md section 12.7 is good to go). After RG12.62 (#3149).

### **CLOSED_RG12.64** Named esym.Real in the parameters of the user items, kept beside the numbers of the items, used by Equations and the derivatives

CLOSED 2026-10-29 (#3152; maintainer 2026-10-28: parameters as named esym.Real; 2026-10-29: do it): UserItemCreator parameterVariables, SymbolicSystem(mbs, parameters=...), Equations() with the variables, SetParameterValues; symbolicSystemParametersTest.py. [log](exudynRevisionLog2026c.md#rg12-64)

#3152 (maintainer 2026-10-28: parameters as a vector of named esym.Real, recorded as defined by the user, shared names fine, differentiation by them; check whether it works). Checked: it works with the variables kept in Python beside the numbers of the C++ items, see the issue and docs/dev/design/symbolicSystem.md section 12.7. After RG12.62.

### **CLOSED_RG12.65** One table of the symbolic operations: SymbolicProgram and the operation table beside the expression classes, in four stages

#3153 (maintainer 2026-10-28: important to go that way; the tree stays for the recording; the old code stays during the transition as fallback, in new files such as SymbolicTable.cpp; item outputs by a link to the MainSystem, the mbs of the recording mapping to symbolic states; go with the first transition step). Design docs/dev/design/symbolicSystem.md section 12.7.

CLOSED 2026-11-04 (#3153 resolved; maintainer 2026-11-04): the table of operations in all four stages; sparse matrices as a slot kind stay open with #3168.

#### **CLOSED_RG12.65.1** Remove the old planning comments of Symbolic.cpp

CLOSED 2026-10-28 (#3154; maintainer 2026-10-28: strange old planning comments in Symbolic.cpp): 113 lines of DONE and open plans removed; what is open of them has steps. [log](exudynRevisionLog2026c.md#rg12-65-1)

#### **CLOSED_RG12.65.2** Stage 1: the table and SymbolicProgram for the flat evaluation and the one-pass derivative of a UserFunction, by a switch

CLOSED 2026-10-29 (#3157, #3153 stays open; maintainer 2026-10-29: do it with the new source files; results not
necessarily identical, but check the full equivalence for now): src/Linalg/SymbolicTable.h/.cpp, SymbolicProgram,
esym.SetTableEvaluation (default True, FlatProgram the fallback); all 35 symbolic test models equal to the bit on both
paths; 2.4 times faster on a force of many scalar operations. [log](exudynRevisionLog2026c.md#rg12-65-2)

#3153. Scalar operations by the table, vector and matrix operations through their present implementation; every symbolic test model equal bit for bit on both paths.

#### **CLOSED_RG12.65.3** Stage 2: Optimize, the export and the count on the table

CLOSED 2026-10-29 (#3160, #3153 stays open; maintainer 2026-10-29: do RG12.65.3 now): ScalarOperation, the one
evaluation of the table, for SymbolicProgram and the constant folding of Optimize; the scalar rules of Optimize and the
keys of merged operations by the codes, the column commutative; the names of the export and of GetStatistics from the
table, tableOperations counted; results unchanged. [log](exudynRevisionLog2026c.md#rg12-65-3)

#3153.

#### **CLOSED_RG12.65.4** Stage 3: the recording builds the program directly

CLOSED 2026-11-01 (#3198, #3153 stays open for RG12.65.7): measured instead of the code in the node - a recording of
150000 operations takes 157 ms, its program about 60 ms once; esym.Function spent 287 of its 351 ms on the entries of
GetFlatProgramData for its check of the variables, now a traversal: 128 ms, 5.6 times faster for 3000 operations.
[log](exudynRevisionLog2026c.md#rg12-65-4)

#3153. Decided 2026-10-29 (maintainer): option A - the expression classes stay, the program is built from the graph after the recording, as now; no handles, no tape. No merging of equal nodes while recording (no hash tables: the systems stay moderate, FFRF reduced order and shells the largest objects; many copies of a mechanism go to a vectorized representation later); merging stays in Optimize. What remains of the stage is at most the code stored in the node at its construction instead of the lookup by name when the program is built.

#### **CLOSED_RG12.65.5** Stage 4: the old flat evaluation, its derivative rules and the tree derivative removed

CLOSED 2026-10-30 (#3171, #3153 stays open; maintainer 2026-10-29: do it): FlatProgram the order only; SymbolicProgram evaluates and differentiates every recording, esym.SetTableEvaluation removed; FlatProgram::Evaluate and Differentiate removed; the tree derivative of 71 node classes removed, Diff by the one-pass derivative; rules for every operation (leaves, abs; mod, min, max raise only where needed). [log](exudynRevisionLog2026c.md#rg12-65-5)

#### **CLOSED_RG12.65.6** The derivative as new nodes: a column of the table, the Jacobian as a program of its own

CLOSED 2026-10-29 (#3163; maintainer 2026-10-29: do it): esym.Jacobian(expression, variable), the derivative as new expressions, each operation by the rule of the table, vector and matrix operations kept, then Optimize; equal to the one-pass derivative to 1.5e-16, the Hessian as the Jacobian of a gradient; 280 operations for a function of 69, 2.7 us against 4.4 us of EvaluateJacobian. [log](exudynRevisionLog2026c.md#rg12-65-6)

#### **CLOSED_RG12.65.7** Sparse matrices in the table of operations: a kind of slot with a fixed pattern

#3168 (maintainer 2026-10-29: needed for objects working with sparse matrices; not for now). A matrix of mostly zeros recorded densely, the zeros removed by Optimize; in the table a sparse kind of slot with its pattern fixed at recording, the products and their derivative rules on the pattern, the export as triplets.

Proposal (2026-10-31; maintainer 2026-10-31: make a proposal first) in docs/dev/design/symbolicSystem.md section 12.7: declared by esym.SparseMatrix(rows, columns, triplets) or Matrix.Sparse(), not detected; a slot kind with compressed rows, codes for A v, A^T v, s A, A + B, A[i,j], to dense; the derivative nnz x n on the pattern; equal to the dense product to the bit; triplets in the export; after RG12.65.8. Waits for the decision.

Maintainer 2026-11-01 on #3199: agreed, first in Python (RG12.65.7.1); the slot kind is RG12.65.7.2.

CLOSED 2026-11-04 as a step: .1 done, .2 with #3168, which stays open.

##### **CLOSED_RG12.65.7.1** SparseMatrix in Python on the scalar operations of the entries, measured against the dense product

CLOSED 2026-11-01 (#3199): exudyn.symbolics.utilities.SparseMatrix, declared by triplets or FromMatrix; A v, A^T v,
s A, A + B, A[i, j], ToDense, Triplets; the values and one-pass derivatives of the dense product to the bit, 3 times
faster to evaluate and 5 times for the Jacobian at 100 rows, without a change of C++. The slot kind of the table of the
proposal stays open for a model that needs more. [log](exudynRevisionLog2026c.md#rg12-65-7-1)

##### **CLOSED_RG12.65.7.2** The slot kind of sparse matrices in the table of operations, in C++, when a model needs more than SparseMatrix in Python

#3168. The proposal of docs/dev/design/symbolicSystem.md section 12.7: compressed rows in the memory of the program, one code per product, the derivative on the pattern, triplets in the export. Low priority: only when a model - FFRF reduced order, shells - needs more than the scalar operations of SparseMatrix give.

CLOSED 2026-11-04 as a step, not done (maintainer 2026-11-04: RG12.65 closed as proposed): #3168 stays open, low priority, until a model needs it.

#### **CLOSED_RG12.65.8** The vector and matrix operations as codes of the table, evaluated in one array of the program instead of by the nodes

CLOSED 2026-10-31 (#3176): the 23 classes of vector and matrix operations are rows of the table (kind of the result, name, kinds of the operands), computed by ArrayOperation with the arithmetic of their nodes, for SymbolicProgram and for the constants of Optimize; the slots are SlotValue (number, or pointer, rows, columns), the vectors and matrices in one array of the program, laid out at the first evaluation and when a leaf changes its size; FindDerivativeRule gone, the rules are the column of the table; RecordNode the only caller of EvaluateFromOperands. The same bits as the tree; 2.40 instead of 2.61 us for a recorded 5x5 mass matrix. Design docs/dev/design/symbolicSystem.md section 12.7. [log](exudynRevisionLog2026c.md#rg12-65-8)

### **CLOSED_RG12.66** Data coordinates in the symbolic system: recordings, postNewton steps, solvers

CLOSED 2026-11-01 (#3158; all sub-steps closed): the recordable post-Newton functions of ObjectConnectorUser and
ObjectGenericDAE, SymbolicSystem with data coordinates and the discontinuous iteration of the Python solvers; the user
contact on it (RG12.55.8). The first users of the data still to come: the turns of the torsional
spring-damper, friction. [log](exudynRevisionLog2026c.md#rg12-66-3)

#3158 (maintainer 2026-10-29: data coordinates are needed in the future; SymbolicSystem refuses them and SystemVariables of #3151 leaves them out until then).

Decided 2026-11-01 (maintainer: the PostNewton step is needed; the post-Newton function of ObjectConnectorUser replaced
without deprecation; ObjectGenericDAE gets data nodes; no switching instant within the step; the restitution model
recommended in the examples, not the default). The semantics of CSolverBase::DiscontinuousIteration, kept.

#### **CLOSED_RG12.66.1** The post-Newton function of ObjectConnectorUser on the frames and twists, recordable

CLOSED 2026-11-01 (#3194): postNewtonStepUserFunction(mbs, t, itemNumber, HT0, twist0, HT1, twist1, dataCoordinates,
dataCoordinatesStartOfStep, parameters) -> [error, recommendedStepSize, data], recordable; userConnectorContactTest.py
on it, the same result. [log](exudynRevisionLog2026c.md#rg12-66-1)

#### **CLOSED_RG12.66.2** Data nodes and a post-Newton function of ObjectGenericDAE

CLOSED 2026-11-01 (#3195): nodeNumbersData, x in every user function, postNewtonStepUserFunction; the system calls the
post-Newton step of bodies (listPostNewtonBodies); genericDAEDataTest.py, a held PD controller, against a
PreStepUserFunction (1.3e-14). [log](exudynRevisionLog2026c.md#rg12-66-2)

#### **CLOSED_RG12.66.3** SymbolicSystem with data coordinates and the post-Newton step; the discontinuous iteration of the Python solvers

CLOSED 2026-11-01 (#3196): system.data, PostNewton, the data in every equation and in the composed system,
Equations(postNewton=True); SolveGeneralizedAlpha and SolveExplicit with the discontinuous iteration;
symbolicSystemDataTest.py against SolveDynamic (8e-14), the same 1004 iterations. [log](exudynRevisionLog2026c.md#rg12-66-3)

### **CLOSED_RG12.67** Symbolic parameters for every item: a general solution beyond the scalar parameters of the user items

#3159 (maintainer 2026-10-29: symbolic parameters are required in the long term; the inertia of a rigid body and the joints need a general solution). Design first: parameters of any structure as named esym.Real or expressions of them, a parameter set per system, the sensitivities; after RG12.64 (#3152).

CLOSED 2026-11-03 (#3159 resolved): ParameterBindings of the parameters of the user items, expressions of mbs.symbolicVariables, the symbolic inertia, the parameters as an input of the composed system; the symbolic frames (user markers) and the forward sensitivities not done. [log](exudynRevisionLog2026c.md#rg12-67-6)

#### **CLOSED_RG12.67.1** Design the symbolic parameters of every item in their own design file

CLOSED 2026-11-01 (#3159 stays open): docs/dev/design/symbolicParameters.md - a parameter set of named esym.Real per system, bindings of the slots of objects, markers and loads to expressions of them, the parameters as an input of the composed system, the sensitivities of the equations and of the solution; four sub-steps and five decisions P1-P5 proposed. [log](exudynRevisionLog2026c.md#rg12-67-1)

#### **CLOSED_RG12.67.2** ParameterBindings of the slots of objects, markers and loads, the parameterVariables of the user items converted; SymbolicSystem with them in Equations

Design sections 2.2 and 2.4; after the decisions P1 and P2. Revised 2026-11-01 (design 2.3, 2.7): the bindings are made by writing an esym.Real into an item at Add/Modify/Set and live in mbs.parameterBindings, readable by symbolic=True (P6); parameterVariables removed.

Maintainer 2026-11-02, not decided yet ("I really like to find the ideal way"): the user items already take symbolic parameters; items to be symbolic become user items (user loads, Python objects for markers and the generic objects, when needed); parameters are named variables, expressions possible; the bookkeeping belongs to the symbolic layer, as MainSystem and the C++ do not know SymbolicSystem - mbs.parameterBindings is the wrong place, the slot binding is kept there; one function of UserItemCreator that adds a user item, its kind and its parameters systematically; _massPointNodes not needed; no workaround for the loads now.

Revised 2026-11-02 (design 2.2, 2.3, 2.7 option D): the slots are the parameters of the user items, kept in ParameterBindings of UserItemCreator (creator.parameterBindings instead of parameterVariables) by UserItemCreator._AddUserItem; the connectors on user mass points through body markers, _massPointNodes removed (#3207); expressions as parameters.

CLOSED 2026-11-02 (#3207 resolved, #3159 stays open): ParameterBindings, UserItemCreator._AddUserItem, expressions as parameters, SymbolicSystem with them; _massPointNodes removed. [log](exudynRevisionLog2026c.md#rg12-73-2)

#### **CLOSED_RG12.67.3** UserItemCreator with symbolic arguments in all Create functions: the inertia of the rigid body, the frames of joints and connectors, the matrices, the loads

Design section 2.3; decision P3. Revised 2026-11-01: RigidBodyInertia and its shapes for numbers and symbolic values (maintainer 2026-11-01), instead of symbolic counterparts. Revised 2026-11-02: the frames of the joints among the parameters of the user joints where they are to be symbolic; the loads, the markers and the matrices of the generic objects later, with user items for them (P7).

CLOSED 2026-11-03: .1 done, .2 not done (user markers).

##### **CLOSED_RG12.67.3.1** RigidBodyInertia and its shapes for numbers and symbolic values, CreateRigidBody with the symbolic inertia; the parameters of every Create function as expressions

#3159; design 2.3, decision P3.

CLOSED 2026-11-02: the inertia as arrays of esym.Real components; the Create functions take expressions for the parameters of their user items; symbolicRigidBodyInertiaTest.py. [log](exudynRevisionLog2026c.md#rg12-67-3-1)

##### **CLOSED_RG12.67.3.2** The frames of the joints and connectors of UserItemCreator in the parameters of their user items, where they are to be symbolic

#3159; design 2.3. Proposed: the markers at the reference frames of the bodies and the local frames of the joint or connector, (r, R) per marker, among its parameters, a variant of the kind when a position or an axis is symbolic; the constraint and force functions on the frames HT_m (r, R); the Jacobians by the marker translations and rotation increments chained: the rotation block plus the translation block times -(A r)~.

CLOSED 2026-11-03, not done (maintainer 2026-11-03): no more workarounds for symbolic parameters; user markers should resolve the symbolic frames of joints and connectors.

#### **CLOSED_RG12.67.4** The parameters as an input of the composed system: new values without a rebuild, the derivatives of the equations by the parameters in one pass

Design section 2.4; decision P4.

CLOSED 2026-11-03 (maintainer 2026-11-03: resolve it now): the parameters as the input p of the composed system and of the item functions; SetParameterValues without a rebuild (0.04 instead of 6.1 ms); ODE2RHSParameterJacobian and MassMatrixParameterJacobian by one EvaluateJacobian each; symbolicParameterJacobianTest.py. [log](exudynRevisionLog2026c.md#rg12-67-4)

#### **CLOSED_RG12.67.5** Forward sensitivities of the solution in SolveGeneralizedAlpha and SolveExplicit

Design section 2.5; decision P5.

CLOSED 2026-11-03, abandoned in this form (maintainer 2026-11-03): forward sensitivities of the Python solvers are no real option beside adjoint methods, and numerical sensitivities are simpler and not much slower; sensitivities may come with advanced solvers, to be proposed by the maintainer.

#### **CLOSED_RG12.67.6** Move what is implemented of symbolicParameters.md into the chapter Symbolic system and user functions, and remove the design file

Maintainer 2026-11-02: when the steps of RG12.67 are complete.

CLOSED 2026-11-03 (maintainer 2026-11-03: move them once the steps are done): the implemented parts in the manual and the internals, the design file removed. [log](exudynRevisionLog2026c.md#rg12-67-6)

### **CLOSED_RG12.68** exudyn.symbolics: a package for the Python parts of the symbolic system and the symbolic utilities

CLOSED 2026-10-29 (#3165; maintainer 2026-10-29: the symbolic Python parts get more space, a directory exudyn.symbolics;
the names approved; no deprecation, none of the modules was released): kinematics (was symbolicUtilities.py),
codeExport, userItems, systemModel and solvers (both from misc/symbolicSystem.py); every reference, setup.py, the
utility documentation. [log](exudynRevisionLog2026c.md#rg12-68)

#3165 (maintainer 2026-10-29: the symbolic Python parts get more space, a directory exudyn.symbolics; the names approved; no deprecation, none of the modules was released).

### **CLOSED_RG12.69** Homogeneous transformations for symbolic arguments, and the user connectors and joints on HT0, HT1 and twists

CLOSED 2026-11-01 (#3174; all sub-steps closed): mapped at once to matrix and vector expressions (docs/dev/design/symbolicHT.md),
kinematics.HT and Twist, exudyn.Twist, the user connectors and joints on frames and twists. [log](exudynRevisionLog2026c.md#rg12-69-6)

#### **CLOSED_RG12.69.1** Analyse the functions of exudyn.HT for symbolic arguments, mapped or native, the interfaces and the 6D velocities

CLOSED 2026-10-31 (#3174 stays open): docs/dev/design/symbolicHT.md - recommended: mapped at once to the matrix and vector operations (A), as a class with the method names of exudyn.HT, first in Python (symbolics.kinematics.HT), then exudyn.HT dispatching on symbolic arguments as cMath; native HT codes only if measured worthwhile after RG12.65.8; the twist [v, omega] global at the marker origin; the functions in three groups; forceUserFunction(mbs, t, itemNumber, HT0, twist0, HT1, twist1, parameters) and constraintUserFunction(..., HT0, HT1, parameters), without deprecation. Five decisions open (note section 7). [log](exudynRevisionLog2026c.md#rg12-69-1)

#### **CLOSED_RG12.69.2** Remove from exudyn.HT what the properties and the constructor write as well

CLOSED 2026-10-31 (#3181; maintainer: all six, without deprecation): SetTranslation, RotateVector,
RotateVectorTransposed, SetIdentity, Get, Invert. [log](exudynRevisionLog2026c.md#rg12-69-2)

#### **CLOSED_RG12.69.3** The class symbolics.kinematics.HT, minimal group, and the twist functions

CLOSED 2026-11-01 (#3182): kinematics.HT and Twist, exudyn.Twist (C++), PointVelocity, LocalTwist, RelativeTwist in
exudyn.cUtilities and kinematics; exudyn.HT returns NotImplemented for other operands; symbolicHTTest.py.
[log](exudynRevisionLog2026c.md#rg12-69-3)

#### **CLOSED_RG12.69.4** ObjectConnectorUser and ObjectJointUser on HT0, twist0, HT1, twist1; the recording and symbolics.userItems on them

CLOSED 2026-11-01 (#3183): forceUserFunction(mbs, t, itemNumber, HT0, twist0, HT1, twist1, dataCoordinates,
parameters), constraintUserFunction and jacobianUserFunction(mbs, t, itemNumber, HT0, HT1, parameters); two leaves per
HT and Twist in the recording; userItems, SymbolicSystem, the test models; the numeric path 13.4 instead of 8.7 us per
call. [log](exudynRevisionLog2026c.md#rg12-69-4)

#### **CLOSED_RG12.69.5** The rotation and Lie group functions of the symbolic HT

CLOSED 2026-11-01 (#3185): GetRotationVector, GetRxyz, LogSE3, SetExpSE3, LogR3xSO3, SetExpR3xSO3 of kinematics.HT,
the small-angle limits by IfThenElse; against exudyn.HT to 1.1e-14 for angles 3 to 0 (symbolicHTTest.py).
[log](exudynRevisionLog2026c.md#rg12-69-5)

#### **CLOSED_RG12.69.6** exudyn.HT returns the symbolic HT for symbolic arguments

CLOSED 2026-11-01 (#3186): exudyn.HT and exudyn.Twist by a __new__ of the package that gives kinematics.HT and Twist for
a symbolic part, exu.HT * a symbolic point in C++; 0.7 us more per exu.HT(...) created in Python.
[log](exudynRevisionLog2026c.md#rg12-69-6)

#### **CLOSED_RG12.69.7** The parts of exudyn.HT and exudyn.Twist as read-only numpy views

CLOSED 2026-11-01 (#3184; maintainer 2026-11-01: add views): rotation, translation, velocity, angularVelocity view the
memory of the object and keep it alive; the Python connector of RG12.69.4 11.7 instead of 13.4 us per call (8.7 with
the former arguments). [log](exudynRevisionLog2026c.md#rg12-69-7)

### **CLOSED_RG12.70** A lookup table in exudyn.symbolic over time, a coordinate or a parameter; the discrete time and a noise in Python on it

CLOSED 2026-11-01 (#3175 closed: its required part is #3192, RG12.70.2; the held sensor is the idea #3180, RG12.70.1); the decisions of the step are in the [log](exudynRevisionLog2026c.md#rg12-70).

#### **CLOSED_RG12.70.1** A sensor that samples another sensor at a period and holds its value in a data node

CLOSED 2026-11-01 (maintainer 2026-11-01: the sampled and held sensor is not symbolic; it is how a hold function enters Exudyn in general, mainly on the C++ side, and is done only when needed or when the continuous and discrete control of Exudyn is improved): #3180 kept open as an idea of low priority without a plan step.

#### **CLOSED_RG12.70.2** esym.LookupTable and exudyn.symbolics.utilities with SampleTime and Noise

CLOSED 2026-11-01 (#3192, #3175 stays open for RG12.70.1): the required part of the decision - one channel, equal
steps, linear, outside zero, hold or periodic -, the codes LookupTable and LookupTableDerivative of the table of
operations from the data of their node, the export; SampleTime, Noise, NoiseTable; symbolicLookupTableTest.py.
[log](exudynRevisionLog2026c.md#rg12-70-2)

### **OPEN_RG12.71** Evaluate one source for the C++ items, the symbolic user items and their documentation

Maintainer 2026-11-01: the equations of an item are written up to three times - the C++ item, the user item of exudyn.symbolics.userItems and the description of the reference manual. Three evaluations, without an issue until one of them is decided; the C++ and the symbolic versions, where both stay, are checked against each other numerically.

#### **OPEN_RG12.71.1** Evaluate recording the functions of some C++ items into exudyn.symbolic, by templates on the scalar type

Whether some C++ item functions - the force of a connector, the constraint of a joint - can be recorded from the C++ code, with adaptations and templates on the scalar type as the automatic differentiation of the connector interface has them, so that the user item is not written again in Python.

#### **OPEN_RG12.71.2** Evaluate deriving C++ item implementations from the symbolic user items, readable and in sync

The other way round: C++ generated from the recordings of the user items, with the vectors and matrices kept at the C++ level so that the code stays readable, and decorators in the Python code that mark the equations to be recorded.

#### **OPEN_RG12.71.3** Evaluate exporting the equations of the reference manual from the implementation of the user items

Some user items contain exactly the equations of their documentation: whether the description of an item can be exported from its user item, so that documentation and implementation stay in sync; the C++ and symbolic duplicates remain and are checked numerically.

### **CLOSED_RG12.72** Test the user items by the mini examples built with the Create functions, recorded, against the built-in items: results and CPU times

Maintainer 2026-11-01, a note for later: mini examples built by the Create functions can be run once with mbs and once with UserItemCreator and recorded, so that results and performance of the user items are checked automatically, at least at that level; if possible.

CLOSED 2026-11-03 (maintainer 2026-11-03: do it): symbolicUserItemsCreateExamplesTest.py runs the docstring Example of each Create function with mbs and with UserItemCreator, recorded: the states agree to 4e-10, the user items take 1 to 6 times as long, the joints the most; the examples of three Create functions written. [log](exudynRevisionLog2026c.md#rg12-72)

### **CLOSED_RG12.73** Names of symbolic variables: two variables of one name, where names identify them, and a scope of names

#3208 (maintainer 2026-11-02: esym.Real('a', 12.) and esym.Real('a', 13.) are two variables of one name, which reads as one quantity in an equation and may cause trouble; a global scope of names - symbolic.globals, each name once, Real(..., addToScope=False), a reset and a switch to the old behaviour - to be evaluated in a new step, with options and recommendations). Design docs/dev/design/symbolicVariableNames.md.

CLOSED 2026-11-03 (#3208 resolved): mbs.symbolicVariables, the scope of the model. [log](exudynRevisionLog2026c.md#rg12-67-6)

#### **CLOSED_RG12.73.1** Evaluate the names of symbolic variables: what is refused now, the options of a scope of names

CLOSED 2026-11-02 (#3208 stays open): design sections 1-4 - esym.Function, VariableSet and SymbolicSystem refuse two variables of one name already, esym.Function not an input named as a variable of esym.variables it reads; esym.variables is the module-wide set of global inputs, not a register of names; options A (checks where names identify), B (the global scope of names), B' (interning), C (scopes as objects); proposed A with the missing check and C for the parameters of a system, B not as the default (a second run of a script, tests in one process and the library's own variables would need resets or exemptions), as a switch off by default if wanted; decisions N1-N3. [log](exudynRevisionLog2026c.md#rg12-73-1)

#### **CLOSED_RG12.73.2** Names of symbolic variables as decided: the missing check of esym.Function, the parameters of a system as a scope of names

After the decisions N1-N3 of symbolicVariableNames.md; N2 with RG12.67.2.

2026-11-02: symbolicVariableNames.md revised with the maintainer's second input (a scope of the model, a scope for each named esym.Real, a flag for the old behaviour, interning; a complete change rather than compromises): three packages instead of N1-N3, package 1 proposed - a scope per model, mbs.symbolicVariables, the only named variables of the symbolic user functions and the symbolic parameters, interning in each scope, the old behaviour by a deprecated flag; decision N4. symbolicParameters.md follows it in 2.1, 2.2 and P1.

Maintainer 2026-11-02: N4 - package 1 with mbs.symbolicVariables.

CLOSED 2026-11-02 (#3208 resolved): mbs.symbolicVariables, esym.Real/Vector/Matrix(name, value, scope), the check of the recordings, the flag symbolicVariablesWithoutScope (#3231 removes it later). [log](exudynRevisionLog2026c.md#rg12-73-2)

#### **CLOSED_RG12.73.3** Move what is implemented of symbolicVariableNames.md into the chapter Symbolic system and user functions, and remove the design file

Maintainer 2026-11-02: when the steps of RG12.73 are complete.

CLOSED 2026-11-03: the implemented parts in the manual and the internals, the design file removed. [log](exudynRevisionLog2026c.md#rg12-67-6)

### **CLOSED_RG12.74** The users of the data coordinates: the turns of the user torsional spring-damper, the friction of the user sphere contact, the adaptive step size of the Python solvers

Maintainer 2026-11-02: add as a step and resolve it now; the first users of the data coordinates of RG12.66.

CLOSED 2026-11-02 (#3218, #3219, #3220 resolved; all sub-steps closed).

#### **CLOSED_RG12.74.1** The turns of CreateTorsionalSpringDamper with unlimitedRotations in a data node, updated by the post-Newton function

#3218.

CLOSED 2026-11-02 (#3218 resolved): symbolicUserTorsionalTurnsTest against the built-in item and SymbolicSystem. [log](exudynRevisionLog2026c.md#rg12-74)

#### **CLOSED_RG12.74.2** Stick and slip of CreateSphereSphereContact with friction in the data node, updated by the post-Newton function

#3219.

CLOSED 2026-11-02 (#3219 resolved): rigid markers, the friction of the built-in contact; symbolicUserContactFrictionTest against the built-in contact and SymbolicSystem. [log](exudynRevisionLog2026c.md#rg12-74)

#### **CLOSED_RG12.74.3** SolveGeneralizedAlpha and SolveExplicit reduce the step to the recommended step size and grow it again

#3220.

CLOSED 2026-11-02 (#3220 resolved): _StepSize as the step size functions of the C++ solvers; symbolicSolversAdaptiveStepTest equal to SolveDynamic; a Newton failure still raises. [log](exudynRevisionLog2026c.md#rg12-74)

### **CLOSED_RG12.75** Speed up the Python solvers of exudyn.symbolics for small systems: no sparse matrix per residual

#3498. Found in RG10.37: 60 % of SolveImplicitRungeKutta on a 2-coordinate pendulum is the creation of scipy.sparse matrices in the residuals; a dense path below a size, or a constant mass matrix kept; measured on symbolicImplicitRungeKuttaTest, symbolicTrapezoidalGGLStepSizeTest and the symbolic user item tests, results unchanged.

CLOSED 2026-11-13 (#3498): the dense mass matrix up to 100 ODE2 coordinates, a constant sparse one converted once; symbolicImplicitRungeKuttaTest 17.5 -> 9.9 s, symbolicTrapezoidalGGLStepSizeTest 10.9 -> 6.1 s, symbolicTrapezoidalGGLTest 7.3 -> 3.5 s, results unchanged. [log](exudynRevisionLog2026c.md#rg12-75)

### **CLOSED_RG12.76** Remove special.deprecations.symbolicVariablesWithoutScope

#3231. Maintainer 2026-11-15: removed now, before the release (the flag of #3208 was never in a release). The flag, its branches in NamedRealInScope, NamedArrayInScope and CheckVariablesOfRecording, its part of symbolicVariableScopeTest.py and its sentences in the manual.

CLOSED 2026-11-15 (#3231 resolved): the flag, its branches, its test part and its sentences removed. [log](exudynRevisionLog2026c.md#rg12-76)

### **OPEN_RG12.77** User items of GenericJoint, HydraulicActuatorSimple, ReevingSystemSprings and ObjectFFRFreducedOrder

#3200, moved from RG14.6 (maintainer 2026-11-15: the additional user items belong to the symbolic group). Low priority (maintainer 2026-11-01): more user items are not needed before the symbolic core features are finished, the planar items not at all for now. The evaluation is done (revision2026c step RG14.6.1, docs/dev/design/userItems2.md: per item the user item kind, approach, limits and effort, the interface extensions E1-E5, the proposed sub-steps waiting for the maintainer's decision); RG14.6.2 and RG14.6.3 fixed what it found.

## **CLOSED_RG13** Total coordinates

Total coordinates - reference plus current - beside the Current and Reference configurations, in the system data, the
solvers, the computation functions of the items and the user functions (maintainer 2026-10-16). The solvers keep
working on the coordinates relative to the reference; the total coordinates are an additional result, at the cost of
one vector addition per update and their memory in the cache - mostly visible in the explicit solvers. The decision
between total and relative coordinates in the user functions (RG7.3.4 point 13, userFunctionBoundary.md section 10)
waits for this group.

CLOSED 2026-11-09 (maintainer: total coordinates only if they give a performance gain): moved to RG5.8.

### **CLOSED_RG13.1** Measure the solvers on more models, solvers and configurations, as the baseline

#3002. Rigid multibody, flexible bodies, contact, large systems; implicit and explicit solvers; dense and sparse,
modified Newton, step sizes, multithreading - so that the cost of an additional vector addition per step is visible.

CLOSED 2026-11-09: moved to RG5.8.1 (#3002).

### **CLOSED_RG13.2** Evaluate how the total coordinates are provided efficiently

#1910. After RG13.1: where they are formed (once per step, per Newton iteration, per evaluation of the right-hand
side), stored or linked (`currentState.ODE2CoordsTotal`, an option of the solver), how items and user functions get
them, what it costs in each solver; a proposal for decision.

CLOSED 2026-11-09: moved to RG5.8.2 (#1910).

### **CLOSED_RG13.10** Cleanup review of the group

#3607. Cleanup review (maintainer 2026-11-20, CODING_STYLE.md, Working principles): the group built nothing - its two steps moved to RG5.8.1 and RG5.8.2 -, so there is no code, test or text of it to clean; no design note of it remains.

CLOSED 2026-11-20 (#3607): nothing to clean. [log](exudynRevisionLog2026c.md#rg21-7)

## **OPEN_RG14** Uniform evaluation of symbolic systems on the CPU and the GPU

The composed recordings of a symbolic system evaluated as a fixed sequence of uniform array operations - numpy on the
CPU, CuPy or kernels on the GPU -, for one state and for ensembles of states (maintainer 2026-10-28). Design
docs/dev/design/uniformEvaluation.md. On the GPU the results are not those of Exudyn to the bit: sin, cos, sqrt of
CUDA are not the C library's, fused multiply-adds round once, sums by atomic adds differ between runs; the comparison
is by a tolerance.

### **CLOSED_RG14.1** Plan the uniform evaluation in a design note: levels, schedules, ensembles, limits

CLOSED 2026-10-28 (#3136; maintainer 2026-10-28: a separate design file, the GPU part of symbolicSystem.md moved there):
docs/dev/design/uniformEvaluation.md. [log](exudynRevisionLog2026c.md#rg14-1)

### **OPEN_RG14.2** Evaluate a symbolic system by levels of numpy ufuncs on the CPU, for one state and for ensembles

#3137. First an experiment in docs/dev/design on an example system, then in exudyn.misc once the form is chosen.

#### **CLOSED_RG14.2.1** Try the levels on the rigid-body example by a Python experiment in docs/dev/design

CLOSED 2026-10-28 (#3137 stays open; maintainer 2026-10-28: a Python version that builds the vector operations and applies
them to an example system, transparent, not general, in dev/design before the library): uniformEvaluationExperiment.py,
five schedules, equal to SymbolicSystem, an ensemble by RK44; one array of all values 1.1 us per state at 1000 states
against 11 us of SymbolicSystem. [log](exudynRevisionLog2026c.md#rg14-2-1)

#### **OPEN_RG14.2.2** Put the uniform evaluation into exudyn.misc, with ensembles in SolveExplicit

#3137. After the maintainer has chosen the form (design section 5): the scalar graph from any recording, the schedule,
the evaluation; ensembles of states in the explicit solver.

### **OPEN_RG14.3** Run the arrays of the uniform evaluation by CuPy on the GPU

#3138. Optional at the point of use; checked against numpy by a tolerance; double and single precision measured. After
RG14.2.

### **OPEN_RG14.4** Evaluate the kinds by one Numba-compiled function per kind, with explicit integration

#3139 (was RG12.51.6). Design section 1: a constant mass matrix factored once or the matrix-free product from the
residuals.

### **CLOSED_RG14.5** Export the equations of motion as C++ and Python - the programs, the sparsity pattern and the scatter -, the CPU reference of the GPU tests

Was RG12.51.5: design docs/dev/design/symbolicSystem.md section 1 G1, with a small driver that evaluates them outside Exudyn; done together with the GPU tests, whose CPU reference it is (maintainer 2026-11-01).

#3520. 2026-11-15 (maintainer: first the design): docs/dev/design/systemExport.md - what exists (the numpy export of GetFlatProgram), a prototype measured (the user trees of #3519 as scalar C++: f and M 0.11 us for the TX2-90L and 0.71 us for ANYmal, against 15 and 40 us of SymbolicSystem, equal to it; the symbolic Jacobian of ANYmal 8 times larger), the composed and the per-kind form, the interface, decisions D1-D9 and the proposed sub-steps (design section 6), added after the maintainer's decisions. [log](exudynRevisionLog2026c.md#rg14-5-design)

2026-11-15 (maintainer's decisions D1-D9; D7: the projection after a step and the step exported): the comparison with the native ObjectKinematicTree in systemExport.md section 2.1 - the compiled f and M 5 to 11 times faster than the native item, the solver per step as costly as the item. Sub-steps RG14.5.1-RG14.5.7. [log](exudynRevisionLog2026c.md#rg14-5-decisions)

2026-11-15 (maintainer): the GPU-related part, the per-kind form (RG14.5.6), moved to RG14.7 (#3524).

CLOSED 2026-11-16 (#3520 resolved): RG14.5.1-RG14.5.5 and RG14.5.7; the per-kind form with the GPU stages is RG14.7 (#3524), the conversion of SensorNode left for later (systemExport.md).

#### **CLOSED_RG14.5.1** Scalarize into codeExport; the C++ format of codeExport.Write and the scalar Python form

#3523. systemExport.md section 6 (D2, D8, D9): one program as a templated function plus a double wrapper; a test model compares the scalar Python with GetFlatProgram, a pytest compiles the C++ where a compiler exists.

CLOSED 2026-11-15 (#3523 resolved): Scalarize, ScalarGraph and WriteScalarProgram in codeExport, Write(format='C++'), the scalar Python; symbolicScalarExportTest.py, test_symbolicScalarExportCpp.py (compiled by setuptools' compiler). [log](exudynRevisionLog2026c.md#rg14-5-1)

##### **CLOSED_RG14.5.1.1** Numba compiles the scalar Python form with its helper functions

#3525, found when numba was installed in venvExuP313 (maintainer 2026-11-15): numba.njit of the scalar function refused _Sign, _Round and _LookupTable as untyped globals.

CLOSED 2026-11-15 (#3525 resolved): ToFunction(..., scalar=True, jit=numba.njit) compiles the helpers first; symbolicScalarExportTest.py checks the compiled function at 20 arguments, difference 0.0.

#### **CLOSED_RG14.5.2** SymbolicSystem.Export in the composed form, CompiledSystem by ctypes, CompileExport on the compiler of setuptools

The files Model.h/.cpp/Driver.cpp/.json, the patterns, the parameters as inputs (D1, D3, D6); the TX2-90L and ANYmal against SolveExplicit and SolveDynamic.

CLOSED 2026-11-15 (#3520, a sub-step): exudyn.symbolics.systemExport with ExportSystem (SymbolicSystem.Export), CompileExport, CompiledSystem; C++ and numpy, the RK4 driver; symbolicSystemExportTest.py, test_symbolicSystemExportRobots.py (TX2-90L and ANYmal against SolveExplicit and SolveDynamic). [log](exudynRevisionLog2026c.md#rg14-5-2)

#### **CLOSED_RG14.5.3** The projection of the Euler parameters and the explicit step exported

D7: Model_Project, Model_StepRK4, Model_Simulate - whole steps in the compiled code.

CLOSED 2026-11-16 (#3520, a sub-step): name_Accelerations, name_Project, name_StepExplicitEuler, name_StepRK4, name_Simulate in the C++ export, CompiledSystem.Simulate, the driver on name_StepRK4; 1000 RK44 steps of ANYmal in 12.8 ms against 393 ms of SolveExplicit, 2 to 3 times faster than the native item. [log](exudynRevisionLog2026c.md#rg14-5-3)

#### **CLOSED_RG14.5.4** The Jacobians of the export and the implicit step

D4: jacobians=, the templated code for AD types, CompiledSystem.SystemJacobian for SolveGeneralizedAlpha.

CLOSED 2026-11-16 (#3520, a sub-step): jacobians=[('ODE2RHS', 'q'), ('ODE2RHS', 'q_t')] by esym.Jacobian as a second exported function (C++ and numpy); CompiledSystem.ODE2ResidualLHSJacobian takes them; name_StepGeneralizedAlpha and name_SimulateGeneralizedAlpha in C++, the Euler parameters by their constraint, CompiledSystem.Simulate(settings, GeneralizedAlpha); 1000 steps of ANYmal in 32.7 ms against 556 ms of SolveGeneralizedAlpha, TX2-90L 2.4 ms against 265 ms. [log](exudynRevisionLog2026c.md#rg14-5-4)

#### **CLOSED_RG14.5.5** The outputs and the sensors of the export

D5: explicit outputs first, SensorMarker and SensorNode converted later.

CLOSED 2026-11-16 (#3520, a sub-step): outputs= of ExportSystem and SymbolicSystem.Export, expressions of SystemVariables (variables=) or SensorMarker numbers converted (Position, Velocity, RotationMatrix, AngularVelocity), a third exported function name_outputs (C++ and numpy), CompiledSystem.Outputs and OutputsOfSolution; equal to the sensors of mbs to 3e-15; SensorNode and other sensors refused, for later. [log](exudynRevisionLog2026c.md#rg14-5-5)

#### **CLOSED_RG14.5.6** The per-kind form of the export, with the GPU stages

form=kinds (form B), together with RG14.3.

CLOSED 2026-11-15 (maintainer 2026-11-15): moved to RG14.7 (#3524) - the GPU-related parts are not done within RG14.5.

#### **CLOSED_RG14.5.7** The user documentation of the export: the manual section and an example

A section in the manual page of the symbolic system; python/Examples/symbolicSystemExportRobot.py.

CLOSED 2026-11-16 (#3520 resolved): the section 'Export of the equations' of symbolicSystem.md - the files, compiling and loading, whole simulations, Jacobians and the implicit step, outputs, the measured gain -, and python/Examples/symbolicSystemExportRobot.py: the TX2-90L exported with its tool point, compiled, SolveExplicit against Simulate RK44 (1.5 ms against 140 ms) and generalized-alpha. [log](exudynRevisionLog2026c.md#rg14-5-7)

#### **CLOSED_RG14.5.8** CompileExport on Linux and macOS links the C++ runtime

#3701. Found by the GitLab runners (maintainer 2026-11-25): symbolicSystemExportTest.py failed on Linux; reproduced in WSL (Ubuntu 24.04, gcc): setuptools links the C++ export as a C library, the .so misses __gxx_personality_v0 and the driver does not link. libstdc++ (libc++ on macOS) named in both links; the test passes in WSL.

CLOSED 2026-11-25: the C++ runtime in the links; the test passes in WSL. [log](exudynRevisionLog2026c.md#rg14-5-8)

### **CLOSED_RG14.6** User items of GenericJoint, HydraulicActuatorSimple, ReevingSystemSprings and ObjectFFRFreducedOrder for the advanced GPU tests

#3200 (maintainer 2026-11-01: low priority, not for now and not among the next steps; more user items are not needed before the symbolic core features are finished, the planar items not at all for now).

CLOSED 2026-11-15 (maintainer 2026-11-15): moved to RG12.77 (#3200) - the additional user items belong to the symbolic group, not to the GPU evaluation.

#### **CLOSED_RG14.6.1** Evaluate the user items of #3200, the contact primitives, the 3D geometrically exact beam, the kinematic tree and the rolling disc with penalty

Maintainer 2026-11-11: evaluate first, in a design file userItems2.md that is merged into internals/userItems.md when finished; beyond #3200 the contact primitives sphere-triangle, cylinder-triangle, cylinder-cylinder and cylinder-sphere, the 3D geometrically exact beam, the kinematic tree (challenging, but very valuable) and ObjectConnectorRollingDiscPenalty; per item limitations, approaches and simplifications.

CLOSED 2026-11-11 (#3200): docs/dev/design/userItems2.md - the rules of a recording, the interfaces at hand, per item the user item kind, approach, limits and effort; five interface extensions E1-E5 (E3, MarkerBodyUser recorded, serves the kinematic tree and the FFRF body); order: the rolling disc, the generic joint, the recordable contact pairs and the beam without extension first; finite cylinder contacts by GJK not recordable; the 17 proposed sub-steps wait for the maintainer's decision. [log](exudynRevisionLog2026c.md#rg14-6-1)

#### **CLOSED_RG14.6.2** Fix CommonTangentOf2Circles: the length of nB and the count of the Newton iterations

#3412, found in RG14.6.1 (the reeving system as user item compares with the built-in item, which uses it).

CLOSED 2026-11-11 (#3412): nB normalized by its own length, converged = the last residual below the tolerance; reevingSystemTangentTest.py against an independent construction; reevingSystemSpringsTest.py moves by 1.1e-4. [log](exudynRevisionLog2026c.md#rg14-6-2)

#### **CLOSED_RG14.6.3** Correct three text errors of the joint descriptions and of userItems.md

#3413, found in RG14.6.1 and RG9.14.1.

CLOSED 2026-11-11 (#3413): ObjectJointSpherical constrainedAxes and markerNumbers, the stray v in ObjectJointGeneric and ObjectJointPrismaticX, the CreateRigidBody row of userItems.md. [log](exudynRevisionLog2026c.md#rg14-6-3)

### **OPEN_RG14.7** Export a SymbolicSystem in the per-kind form, with the GPU stages

#3524, moved from RG14.5.6 (maintainer 2026-11-15: the GPU-related parts are not done within RG14.5; done by another agent). docs/dev/design/systemExport.md section 3, form B: one program per kind and a parameter table per item, form='kinds' of SymbolicSystem.Export, the same scalar writer as RG14.5.1; together with RG14.3 (CuPy) and RG14.4 (Numba).

## **CLOSED_RG19** Revision of the robotics submodule

Maintainer 2026-11-04: the URDF import and the connection to the Robotics Toolbox for Python revised as a whole (RG11.8.11 closed), the class Robot built on the kinematic tree for both models, a unified control and sensors, trajectories with polynomial and Cartesian paths, analytic and numerical inverse kinematics, models.py and the scripts cleaned up. Design docs/dev/design/robotics.md; no issues before the evaluation is decided. Requested as group 15, a number that revision2026b has taken, as 16 to 18 (step numbers are permanent).

Maintainer 2026-11-06: paused; the open tasks are listed in section 1 of the design note, first the storage of the URDF files and of the models saved as HDF5, for which the maintainer brings a solution.

Closed 2026-11-24 (maintainer): the design note docs/dev/design/robotics.md is integrated into docs/dev/internals/robotics.md; the removal of the deprecated joint torque loads is the deferred issue #3361. [log](exudynRevisionLog2026c.md#rg19-close)

### **CLOSED_RG19.1** Analyze the robotics submodule and propose the revision

Design docs/dev/design/robotics.md.

#### **CLOSED_RG19.1.1** Analyze the code of exudyn.robotics, its users in the examples and test models, and propose the revision

CLOSED 2026-11-04: design sections 2-5 - the files and what is used from outside, Robot and its two models, the kinematics in Python, the scripts with their own control and file sensors, the trajectories on joint level, the URDF import, the numerical IK; recommendations and eight open questions. [log](exudynRevisionLog2026c.md#rg6-20-rg19-rg20)

#### **CLOSED_RG19.1.2** Check the URDF import against the Robotics Toolbox 1.5 and the local URDF data set

CLOSED 2026-11-05 (#3280): urdfImport ported to the RTB 1.5, fixed links composed; equal to the RTB except flipped joints; inertias missing in many URDFs. [log](exudynRevisionLog2026c.md#rg19-1-2)

#### **CLOSED_RG19.1.3** Measure the Python kinematics and the IK, and evaluate C++ functions in exudyn.cUtilities

CLOSED 2026-11-05: design section 2.1 - the times of the kinematics, StaticTorques in the control loop 15 times the step of a kinematic tree, the IK's rate; found: the tool frame of the IK, InterpolateHTs, future.py, the Panda of models.py, the Puma560 inertias, RTB 1.1.1; recommended a C++ kinematic chain in cUtilities with the analytic and the numerical IK, questions 9 and 10. [log](exudynRevisionLog2026c.md#rg19-1-3)

### **CLOSED_RG19.2** Clean up the robotics files: the URDF import into its own module, the commented code, future.py, exudyn.HT in the kinematics; the scripts a first time

Design docs/dev/design/robotics.md (decisions section 3); after the decisions of section 4.

#### **CLOSED_RG19.2.1** Remove the commented-out code and the dead branches of exudyn.robotics

CLOSED 2026-11-05 (#3254): 220 lines in all files except future.py, which is dissolved. [log](exudynRevisionLog2026c.md#rg19-1-3)

#### **CLOSED_RG19.2.2** Fix the problems found: the tool frame of the IK and the kinematic tree, InterpolateHTs, the Franka Emika Panda of models.py, the Puma560 inertias

CLOSED 2026-11-05 (#3255): the tool on the last link frame also in InverseKinematicsNumerical and the graphics of CreateKinematicTree; InterpolateHTs with max; LinkDict2Robot for modDHKK, ManipulatorFrankaEmikaPanda checked against the RTB 1.5 Panda (its standard DH parameters corrected), ManipulatorPANDA deprecated; the Puma560 inertias physical. [log](exudynRevisionLog2026c.md#rg19-2-2)

#### **CLOSED_RG19.2.3** Move the URDF import into exudyn.robotics.urdfImport

CLOSED 2026-11-05 (#3256): the three functions moved unchanged, deprecated wrappers in utilities.py. [log](exudynRevisionLog2026c.md#rg19-2-3)

#### **CLOSED_RG19.2.4** Remove Robot.BuildFromDictionary

CLOSED 2026-11-05 (#3266): with buildFromDictionaryWarned and the commented calls of two test models. [log](exudynRevisionLog2026c.md#rg19-3-2)

### **CLOSED_RG19.3** Revise the URDF import: the check and correction of the inertia, textures, flipped joints, the offsets, storing and loading robot models; tested with the common robots and the local data set

Design docs/dev/design/robotics.md (decisions section 3).

#### **CLOSED_RG19.3.1** The meshes of a URDF as the graphics of a Robot, without the RTB: LoadURDFgraphics, AddURDFgraphics; the TX2-90L with its meshes

CLOSED 2026-11-05 (#3263): STL read with numpy, the orientation and smoothing as options; the model names its URDF. [log](exudynRevisionLog2026c.md#rg19-3-1)

#### **CLOSED_RG19.3.2** One STL reader: graphics.FromSTLfile with numpy, without numpy-stl, the mass properties from the mesh

CLOSED 2026-11-05 (#3264): _ReadSTL and the mass properties in graphics, useNumpySTL for the old path; LoadURDFgraphics calls FromSTLfile; stlFileImportTest.py. [log](exudynRevisionLog2026c.md#rg19-3-2)

#### **CLOSED_RG19.3.3** Save and load a Robot as a dict and HDF5 file, with its graphics

CLOSED 2026-11-05 (#3267): Robot.GetDictionary and SetDictionary; SaveDictToHDF5 stores a list of numbers as one dataset (the TX2-90L with its URDF meshes: 7 MB, 0.2 s); robotDictionaryTest.py; the textures with RG11.4.5 (#3268). [log](exudynRevisionLog2026c.md#rg19-3-3)

#### **CLOSED_RG19.3.4** The format version of the Robot dict, Robot.GetGlobalToolHT, the TX2-90L saved in its example

CLOSED 2026-11-05 (#3273): dictionaryVersion 1, raised by 1 per release with a changed format; GetGlobalToolHT(q) in Python, the chain for many q; staubliTX2trajectories.py saves and loads solution/staubliTX2_90L.h5. [log](exudynRevisionLog2026c.md#rg19-3-4)

#### **CLOSED_RG19.3.5** STL files keep their orientation, open meshes oriented by their volume, the check of the orientation, back faces in the raytracer

CLOSED 2026-11-05 (#3275): no inversion by default in FromSTLfile, FromSTLfileASCII, ExportSTL, LoadURDFgraphics; OrientTriangles for open parts enclosing a volume; checkOrientation; raytracer.advanced.backFaceColor; design question 11 answered. [log](exudynRevisionLog2026c.md#rg19-3-5)

#### **CLOSED_RG19.3.6** Flipped joints, the check and correction of the inertia, the mass from the meshes and the textures in GetURDFrobotData

CLOSED 2026-11-06 (#3282; maintainer 2026-11-05): flipHT, inertiaProblems, correctInertia, meshDensity, textures; LBR, KUKA and the Mars rover equal to the RTB; test_urdfRobotData.py. [log](exudynRevisionLog2026c.md#rg19-3-6)

#3282. Maintainer 2026-11-05: RG19.3 - the inertia check of imported links, textures from .dae/.obj, flipped joints.

#### **CLOSED_RG19.3.7** A small URDF robot in the repository, its import stored as HDF5 with the masses of its meshes, the corrected inertia, a flipped joint and a texture; UR, Panda, Kinova checked

CLOSED 2026-11-06 (#3285; maintainer 2026-11-06): python/TestModels/testData/urdf/testRobot with testRobot.h5, urdfRobotHDF5Test.py without the toolbox, test_urdfRobotData.py with it; UR3/5/10, KinovaGen3, Jaco, Panda equal to the RTB; ET.kind for the deprecated ET.axis. [log](exudynRevisionLog2026c.md#rg19-3-7)

### **CLOSED_RG19.4** Revise Robot: q0, one control description with friction and end stops for both models, the control as PreStepUserFunction, AddSensors, the static and dynamic compensation from the kinematic tree

Design docs/dev/design/robotics.md (decisions section 3).

#### **CLOSED_RG19.4.1** Robot: q0, friction and end stops in both models, PreStepControl and AddSensors for the redundant model

CLOSED 2026-11-05 (#3270): per RobotLink jointLimits, friction and end stop parameters, by CoordinateSpringDamperExt on the joint coordinate; MarkerBodiesRelativeRotationCoordinate with localRotation0/1; both models agree to 1e-6; robotFrictionEndStopsTest.py. [log](exudynRevisionLog2026c.md#rg19-4-1)

#### **CLOSED_RG19.4.2** The dynamic compensation of the joint control

CLOSED 2026-11-05 (#3276): KinematicChain.InverseDynamics (recursive Newton-Euler, C++, about 2 us) with the inertias, Robot.InverseDynamics; SetControl(compensation='dynamic') for both models; robotInverseDynamicsTest.py. [log](exudynRevisionLog2026c.md#rg19-4-2)

### **CLOSED_RG19.5** Extend the trajectories: polynomial profiles, linear profiles completed, Cartesian linear, circular, screw and spline paths, mixed in Trajectory with the check of jumps

Design docs/dev/design/robotics.md (decisions section 3).

#### **CLOSED_RG19.5.1** Staubli TX2-90L model, ProfilePolynomial5 and ProfileCartesianLinear, Robot.SetControl and PreStepControl, the TX2-90L example

CLOSED 2026-11-05 (#3262): the joint-space and Cartesian trajectories of a demo; the tool on the line to 5e-16 in the kinematics, 5.8 mm in the simulation without compensation, 0.55 mm with the static compensation. [log](exudynRevisionLog2026c.md#rg19-5-1)

#### **CLOSED_RG19.5.2** Blending of PTP motions

CLOSED 2026-11-05 (#3274): the superposition of design section 6.1, Trajectory.Add(profile, blendTimeWithNext), Evaluate/EvaluateCoordinate/GetTimes(enableBlending), GetBlendings; trajectoryBlendingTest.py, the example staubliTX2blending.py. [log](exudynRevisionLog2026c.md#rg19-5-2)

#### **CLOSED_RG19.5.3** Circular, screw and spline paths of the tool, the arm configuration kept, the check of jumps in Trajectory

CLOSED 2026-11-05 (#3272): ProfileCartesianCircular, ProfileCartesianScrew, ProfileCartesianSpline (positions and rotation vectors by natural cubic splines) on the code of ProfileCartesianLinear; keepConfiguration; Trajectory(jumpTolerance); robotCartesianPathsTest.py. [log](exudynRevisionLog2026c.md#rg19-5-3)

#### **CLOSED_RG19.5.4** Blending: automatic blend times, the velocity check and the blending in Cartesian space

CLOSED 2026-11-06 (#3283; maintainer 2026-11-05): blendTimeWithNext='auto', the check against the profiles' peak velocities or maxVelocities, blendSpace='cartesian'; trajectoryBlendingCartesianTest.py. [log](exudynRevisionLog2026c.md#rg19-5-4)

#3283. Maintainer 2026-11-05: the blending extras 'auto', the velocity-limit check and a blend in Cartesian space so that the tool stays on the path.

### **CLOSED_RG19.6** Inverse kinematics: analytic for 6R robots with a spherical wrist, numerical by Levenberg-Marquardt; tests with a 6R robot and the Panda

Design docs/dev/design/robotics.md (decisions section 3); the test suite runs < 0.25 s of positions.

#### **CLOSED_RG19.6.1** exudyn.cUtilities.KinematicChain: forward kinematics, Jacobian and static torques in C++, with their Python versions in Robot

CLOSED 2026-11-05 (#3259): KinematicChain created by Robot.GetKinematicChain(); Jacobian and StaticTorques 1.0 us against 23 and 130 us in Python; Robot.StaticTorques the same O(n) pass. [log](exudynRevisionLog2026c.md#rg19-6-1)

#### **CLOSED_RG19.6.2** The analytic inverse kinematics in KinematicChain (3R, 6R with a spherical wrist, UR) with Python versions; future.py removed

CLOSED 2026-11-05 (#3260): KinematicChain.InverseKinematicsAnalytic and Robot.InverseKinematicsAnalytic, the subproblems of Paden and Kahan on the product of exponentials for 3R, 6R with a spherical wrist and the UR geometry; all solutions, checked, the nearest to qReference first; 8 us in C++; future.py removed, MakeCorkeRobot in urdfImport.py. [log](exudynRevisionLog2026c.md#rg19-6-2)

#### **CLOSED_RG19.6.3** The arm configuration (shoulder, elbow, wrist) in the analytic IK of KinematicChain and Robot

CLOSED 2026-11-05 (#3265): ArmConfiguration(q) from the joint axes, InverseKinematicsAnalytic(HT, qReference, configuration). [log](exudynRevisionLog2026c.md#rg19-3-2)

#### **CLOSED_RG19.6.4** The numerical inverse kinematics by Levenberg-Marquardt in KinematicChain and Robot; InverseKinematicsNumerical deprecated

CLOSED 2026-11-05 (#3269): the same iteration in C++ and Python, restarts by a fixed sequence, (q, success, iterations); numericalInverseKinematicsTest.py. [log](exudynRevisionLog2026c.md#rg19-6-4)

### **CLOSED_RG19.7** Revise models.py: PUMA560, UR5, Franka Emika Panda, Staeubli TX2-90L and their initial configurations

Design docs/dev/design/robotics.md (decisions section 3).

#### **CLOSED_RG19.7.1** Named configurations, the initial configuration and the friction of the models, checked against the RTB

CLOSED 2026-11-05 (#3277): configurations and initialConfiguration per model, LinkDict2Robot(initialConfiguration, friction), the Puma560 friction from the RTB motor data; Puma560, UR5, Panda equal to the RTB 1.5; robotModelsTest.py. [log](exudynRevisionLog2026c.md#rg19-7-1)

### **CLOSED_RG19.8** Clean up the robotics examples and test models on the revised interfaces

Design docs/dev/design/robotics.md (decisions section 3); P/D values adjusted slightly in favour of simple scripts.

#### **CLOSED_RG19.8.1** The serial robot examples on models.py, SetControl, AddSensors and PlotSensor; the Puma560 joint limits of the RTB, Manipulator4Rsimple removed

CLOSED 2026-11-05 (#3279; maintainer 2026-11-05: the RTB limits, Manipulator4Rsimple removed): seven examples rewritten, the joint torque load tests kept. [log](exudynRevisionLog2026c.md#rg19-8-1)

#### **CLOSED_RG19.8.2** The examples runner gives each example its __file__; the TX2 examples find their data in the examples run

CLOSED 2026-11-06 (#3284; maintainer 2026-11-06: a full examples run): the worker of the parallel run and the serial run set __file__; all 196 examples pass. [log](exudynRevisionLog2026c.md#rg19-8-2)

### **CLOSED_RG19.9** A chapter Robotics in the user manual with an image and a notebook, ROS moved there

CLOSED 2026-11-06 (#3281; maintainer 2026-11-05): docs/manual/robotics.md, the TX2-90L raytraced, tutorialRobotics.ipynb, ROS with its features said untested. [log](exudynRevisionLog2026c.md#rg19-9)

### **CLOSED_RG19.10** The robot data in CommonData_git

Maintainer 2026-11-08: the URDF folders of the examples and the robots stored as HDF5 go to CommonData_git beside the repository; design section 3.3, decision 11.

#### **CLOSED_RG19.10.1** The URDF of the Staubli TX2-90, UR5 and Franka Emika Panda in CommonData_git, found by the examples

CLOSED 2026-11-08 (#3352; maintainer 2026-11-08): URDF/staubli (TX2-90), ur_description (UR5) and panda_description in CommonData_git/data/Exudyn/robotics, 67 files, 22 MB; the Staubli examples and serialRobotURDF.py find them by a relative path. [log](exudynRevisionLog2026c.md#rg19-10-1)

#### **CLOSED_RG19.10.2** The articulated dummy of humanRobotInteraction.py as a Robot in HDF5 in CommonData_git

#3353.

#### **CLOSED_RG19.10.3** SaveDictToHDF5 and Robot.SaveToHDF5 with compression, the articulated dummy compressed

(#3387)

### **CLOSED_RG19.11** All robot examples in Examples/robotics

Maintainer 2026-11-08: design section 3.3, decision 12.

#### **CLOSED_RG19.11.1** The Spot examples moved to Examples/robotics, spotData.h5 to robotics/data, read relative to the file

CLOSED 2026-11-08 (#3354; maintainer 2026-11-08): spotModel.py and spotReinforcementLearning.py in python/Examples/robotics, spotData.h5 in robotics/data, read relative to the file. [log](exudynRevisionLog2026c.md#rg19-11-1)

#### **CLOSED_RG19.11.2** The other robot examples moved to Examples/robotics

#3355.

### **CLOSED_RG19.12** A Robot from the data of the URDF import, saved and loaded by the class Robot

Maintainer 2026-11-08: design section 3.3, decision 13.

#### **CLOSED_RG19.12.1** urdfImport.RobotFromURDFdata, Robot.SaveToHDF5 and LoadFromHDF5

CLOSED 2026-11-08 (#3356; maintainer 2026-11-08): urdfImport.RobotFromURDFdata with joint limits, tool frame (toolLinkName of GetURDFrobotData) and friction read from the URDF; Robot.SaveToHDF5, LoadFromHDF5; robotFromURDFdataTest.py. [log](exudynRevisionLog2026c.md#rg19-12-1)

### **CLOSED_RG19.13** The inertias of imported robots

Maintainer 2026-11-08: design section 3.3, decision 15, the workflow.

#### **CLOSED_RG19.13.1** densityForInertiaEstimation, and a documented function that completes partly given inertias

#3357.

#### **CLOSED_RG19.13.2** The inertias of ManipulatorStaubliTX2_90L, all models checked

CLOSED 2026-11-08 (#3358; maintainer 2026-11-08): the masses, centers of mass and inertias of the solids of the visual meshes with one density, 2032 kg/m^3, so that all links and the base have the 117 kg of the manufacturer. [log](exudynRevisionLog2026c.md#rg19-13-2)

#### **CLOSED_RG19.13.3** ManipulatorStaubliTX2_90L: 0.4 kg of link 5 moved to link 6

CLOSED 2026-11-08 (#3371; maintainer 2026-11-08): link 5 0.849 kg, link 6 0.456 kg, centers of mass unchanged, inertias scaled with the masses. [log](exudynRevisionLog2026c.md#rg19-13-3)

### **CLOSED_RG19.14** A floating base for legged robots; wheeled robots keep their joints x, y and the rotation

Maintainer 2026-11-08: design section 3.3, decision 14. Maintainer 2026-11-09: legged robots use a floating base; wheeled robots which are not intended to tilt keep the successive translations and the rotation, as mobileRobotsNavigation.py. Spot is adapted (RG19.14.3).

CLOSED 2026-11-15 (maintainer 2026-11-15; all sub-steps closed): legged robots on the floating base of Robot.CreateKinematicTree, also as user kinematic tree (#3519); wheeled robots keep their joints.

#### **CLOSED_RG19.14.1** A floating base for Robot by the one of ObjectKinematicTree

#3359.

#### **CLOSED_RG19.14.2** The floating base with ANYmal and Spot in one model

#3360.

#### **CLOSED_RG19.14.3** spotReinforcementLearning.py on the floating base, spotModel.py removed

(#3381)

#### **CLOSED_RG19.14.4** A real training run of spotReinforcementLearning.py

#3388. Maintainer 2026-11-09: to be done later, needs gym and stable_baselines3.

2026-11-13: current Exudyn installed into venvP313; a quick try with SAC, 8 environments, 4000 steps: 841 steps/s, model saved and evaluated without renderer (scratch driver, no windows). Maintainer: the real run gets 5 hours this evening, started on his signal.

2026-11-13, three trials of 40 minutes (SAC, 20 environments, scratch driver without windows; the environment's timeout and a reward for staying upright made attributes of SpotEnv): (1) the example as it was: learns after about 20 min, mean episode reward 76 at 40 min, 1 of 5 final evaluations walks the 300 steps; (2) aliveReward=0.05: mean 90, 3 of 5 walk the 300 steps (5.3-6.1 m towards the target); (3) also gradient_steps=4: mean 90 with 1.7 instead of 4.6 million samples, 4 of 5 walk 3-5.7 m (slowed by builds running alongside). The example now uses aliveReward=0.05 and gradient_steps=4. For the 5-hour run: this setup, the machine otherwise idle. [log](exudynRevisionLog2026c.md#rg19-14-4-trials)

CLOSED 2026-11-14 (#3388): 330 min, 20 environments, 14.8 million steps at 747 steps/s; the final model walks the full 300 steps in 24 of 30 unseen seeds (mean reward 151), the checkpoints scatter strongly; the example keeps its settings, the rate and result in the comment of total_timesteps. [log](exudynRevisionLog2026c.md#rg19-14-4)

#### **CLOSED_RG19.14.5** quadrupedsFloatingBase.py: all links and the body of ANYmal drawn

CLOSED 2026-11-09 (#3392): the default graphics of a link ends at the joint of its child, so the shanks were missing, and the base had no graphics. [log](exudynRevisionLog2026c.md#rg21-6-1)

#### **CLOSED_RG19.14.6** The trained SAC policy of Spot in the repository, loaded optionally

#3506 (maintainer 2026-11-14): store the trained SAC policy of RG19.14.4 in the repository and let the example load it optionally. spotData.h5 stays in CommonData_git (no license of the Spot URDF; maintainer's choice 2026-11-14).

CLOSED 2026-11-14 (#3506): spotReinforcementLearningSAC.zip beside the example, useStoredPolicy = True shows it without training. [log](exudynRevisionLog2026c.md#rg5-16)

#### **CLOSED_RG19.14.7** Robot.CreateKinematicTree with the user kinematic tree of a UserItemCreator

#3519. Maintainer 2026-11-15: a userItemCreator argument of Robot.CreateKinematicTree; PreStepControl and AddSensors for the user tree.

CLOSED 2026-11-15 (#3519): Robot.CreateKinematicTree(userItemCreator=...), PreStepControl and AddSensors for the user tree, GetKinematicTreeParameter; robotUserKinematicTreeTest.py against ObjectKinematicTree to 1e-13 (TX2-90L with control and sensors, ANYmal on a floating base), SymbolicSystem. [log](exudynRevisionLog2026c.md#rg19-14-7)

### **CLOSED_RG19.15** The joint torque loads: the test models on SetControl now, the deprecated parameters removed at the end of the deprecation period

#3361. Maintainer 2026-11-08: as suggested, when the deprecation period ends.

Closed 2026-11-24 with RG19.15.2; the removal is the deferred issue #3361.

#### **CLOSED_RG19.15.1** serialRobotTest.py and movingGroundRobotTest.py on Robot.SetControl

CLOSED 2026-11-08 (#3363; maintainer 2026-11-08): serialRobotTest.py and movingGroundRobotTest.py on PDcontrol of the links, SetControl with the static compensation, PreStepControl and AddSensors. [log](exudynRevisionLog2026c.md#rg19-15-1)

#### **CLOSED_RG19.15.2** jointLoadUserFunctionList and createJointTorqueLoads removed at the end of the deprecation period

#3361.

Closed 2026-11-24 (maintainer): the deferred issue #3361 (2027-01-01) carries the removal; no step needed.

#### **CLOSED_RG19.15.3** createJointTorqueLoads and jointLoadUserFunctionList deprecated with a warning, removal 2027-01-01

(#3386) Maintainer 2026-11-09: rarely used; one release before 2027 contains both, then RG19.15.2.

### **CLOSED_RG19.16** serialRobotInteractiveLimits.py with new renderer features, checked by hand

CLOSED 2026-11-10 (#3362; maintainer 2026-11-10: a URDF visualization of a nicer robot): the TX2-90L with its URDF meshes, a slider per joint, mouse drag by the analytic inverse kinematics, reset, by WindowControls; checked without a window, the view and the drag by hand. [log](exudynRevisionLog2026c.md#rg19-16)

### **CLOSED_RG19.17** The models of robotics.models and the URDF files as one definition, more robots

Maintainer 2026-11-08: the proposals of docs/dev/design/robotics.md section 3.5 decided; Spot, UR5, Panda and TX2-90L get collision shapes for the trajectory planner of RG21.

#### **CLOSED_RG19.17.1** urdfImport.ReduceURDFrobotData

#3372.

#### **CLOSED_RG19.17.2** robotics.models on the values and frames of the URDF, RobotModelDictFromData, the test against the URDF

#3373.

#### **CLOSED_RG19.17.3** Simple collision shapes for Spot, UR5, Panda and TX2-90L, the check of the convex hull at the URDF import

#3374; the hull check comes from RG9.13.1.

#### **CLOSED_RG19.17.4** Spot, ANYmal, Mars rover, LBR iiwa and UR10 in robotics.models

#3375.

### **CLOSED_RG19.18** ProfileJointPath: no line of length zero between two blends

#3411 (maintainer 2026-11-11: an issue and a step; the warning of robotPathPlanningTest.py comes from the planning part, which the visualization did not change). The cause is in _Segments: the exact comparison np.any(end != start) keeps a line of length about 1e-17 where two blends meet at the middle of a segment, as on the paths of RRT-Connect with equally spaced waypoints; then h = 0 in Largest and np.diff(p) = 0 in pDDot. Fix by a tolerance relative to the path length; a test that no interval of p has length zero.

CLOSED 2026-11-13 (#3411): a line is kept only if longer than 1e-12 times the length of the path; robotPathPlanningTest.py with a zigzag of equally spaced waypoints, without warnings (reference 25). [log](exudynRevisionLog2026c.md#rg19-18)

## **OPEN_RG20** Advanced solvers

Maintainer 2026-11-04: an index-3 trapezoidal solver with GGL stabilization and an adaptive step, a 4th-order Lobatto solver, adjoint sensitivities, output interpolated within the step, explicit solvers with constraints - first on the symbolic system as test and evaluation, then a cleanup of the C++ solvers and the adaptive solvers in C++. Design docs/dev/design/advancedSolvers.md; no issues before the evaluation is decided, except RG20.5. Requested as group 16, a number that revision2026b has taken, as 15, 17 and 18 (step numbers are permanent).

Decided (maintainer 2026-11-04, design section 4): the error estimate of TrapezoidalGGL by the acceleration difference; the 3-stage Lobatto solver named Lobatto4, the variant (IIIC with the constraints at all stages, or IIIA with GGL) chosen in RG20.2.2, the error estimate by the embedded trapezoidal solution and the classical IIIA/IIIC estimate, Radau3 kept in mind as another tableau (no step); the tolerances timeIntegration.absoluteTolerance and relativeTolerance for the explicit and the implicit adaptive solvers; Python first everywhere - the new solvers in a module of their own -, C++ when settled; the explicit elimination as in C++; a common step size controller as step RG20.8.

### **CLOSED_RG20.1** TrapezoidalGGL with an adaptive step size in the symbolic solvers

Design section 3.1. #3242, #3243. CLOSED 2026-11-04: SolveTrapezoidalGGL with constant and controlled steps in exudyn.symbolics.advancedSolvers.

#### **CLOSED_RG20.1.1** Analyze the trapezoidal rule with GGL stabilization, its error estimate and step control

CLOSED 2026-11-04: design section 3.1 - GGL with the second multiplier, the error estimate from the accelerations of the two ends, the name. [log](exudynRevisionLog2026c.md#rg6-20-rg19-rg20)

#### **CLOSED_RG20.1.2** TrapezoidalGGL with constant steps in the symbolic solvers, against generalized-alpha

CLOSED 2026-11-04 (#3242): SolveTrapezoidalGGL in the new module exudyn.symbolics.advancedSolvers - v1 = v0 + h/2 (a0 + a1), q1 = q0 + h/2 (v0 + v1) - C_q^T mu, the equations of motion, c = 0 and C_q v + c_t = 0, Newton for a1, y1, z1, mu with the exact Jacobian of the system and (C_q v)_q, C_q from the reaction forces; order 2 in q, v, a and z on a pendulum and a slider crank (against mbs.SolveDynamic), converging to SolveGeneralizedAlpha; the constraints to 1e-12 on both levels. symbolicTrapezoidalGGLTest.py. [log](exudynRevisionLog2026c.md#rg20-1-2)

#### **CLOSED_RG20.1.3** The error estimate and the adaptive step of TrapezoidalGGL, measured against a fine reference

CLOSED 2026-11-04 (#3242): with automaticStepSize the local error h^2/12 (a1 - a0) of the positions, in the norm and the rule of the explicit solvers (absoluteTolerance, relativeTolerance, stepSizeSafety, stepSizeMaxIncrease, order 3); 100 times smaller tolerances give 4.6 times the steps and a 24 times smaller error. Measured: at an equal number of steps the global error is 1 to 10 times that of constant steps, as the estimate does not see the velocity error, and the second difference of the accelerations, which would, is spoiled by their undamped odd-even oscillation; 5-20 % rejected steps of the I controller (RG20.8). [log](exudynRevisionLog2026c.md#rg20-1-2)

#### **CLOSED_RG20.1.4** The velocity error in the estimate of TrapezoidalGGL, and a model of changing time scales on which the controlled step pays off

CLOSED 2026-11-04 (#3243): a bouncing ball (Hertz contact with Hunt-Crossley damping): the controlled step needs 419 steps for the error 9e-5, 4000 constant steps give 1e-3; a chain of 10 mass points falling from 80 degrees, which whips (tip 7.9 m/s): the controlled step is worse than a constant step (393 steps 0.17 against 200 constant steps 9e-3 at 0.7 s), as the errors of the unstable start grow and a local estimate does not see the sensitivity. The velocity error by the second difference of the mean accelerations (v1 - v0)/h of three steps, which do not alternate as the end accelerations do. symbolicTrapezoidalGGLStepSizeTest.py. [log](exudynRevisionLog2026c.md#rg20-1-4)

### **CLOSED_RG20.2** Lobatto4: the 3-stage Lobatto solver of order 4 in the symbolic solvers

Design section 3.2. #3244, #3246.

#### **CLOSED_RG20.2.1** Analyze the Lobatto methods for constrained systems, the error estimate and the name

CLOSED 2026-11-04: design section 3.2 - Lobatto IIIA with 3 stages, the IIIA-IIIB pair for index 3, the error estimate, the name. [log](exudynRevisionLog2026c.md#rg6-20-rg19-rg20)

#### **CLOSED_RG20.2.2** Lobatto4 with constant steps: Lobatto IIIC with the constraints at all stages against IIIA with GGL, the variant chosen by order and stability on a pendulum and a slider crank

CLOSED 2026-11-04 (#3244): SolveLobatto4 of exudyn.symbolics.advancedSolvers with constant steps, one stage solver for stiffly accurate tableaus with or without GGL at the implicit stages (its 2-stage IIIA-GGL is SolveTrapezoidalGGL to 5e-16). Pendulum: IIIA-GGL and IIIC-GGL of order 4 in q and v, 2 in a and z (IIIA-GGL with 25 times smaller errors of a); IIIC with the constraints at all stages of order 4 in q, 2 in v, 1 in a, and the velocity constraint drifts (2e-3); IIIA without GGL does not converge in a and z. Slider crank: IIIC-GGL of order 4.2. A fast mode of h omega = 70: IIIC-GGL damps it, IIIA-GGL does not converge (at h omega = 14 it keeps the energy to 1e-3). Chosen: IIIC-GGL as the default, IIIA-GGL and IIIC as variants. symbolicLobatto4Test.py. [log](exudynRevisionLog2026c.md#rg20-2-2)

#### **CLOSED_RG20.2.3** The error estimate of Lobatto4 (the embedded trapezoidal solution, the classical IIIA/IIIC estimate) and its adaptive step

CLOSED 2026-11-04 (#3246): the automatic step size of SolveLobatto4 by the embedded trapezoidal solution of the first and the last stage (maintainer: first), with the PI controller of RG20.8.1, order 3 of the local error. It works and rejects little, but it estimates the order-2 error: Lobatto4 takes about the steps of the trapezoidal rule with errors far below the tolerance (slider crank, 1e-6: 68 steps, 4e-10; ball, 1e-6: 433 steps, 3e-8, TrapezoidalGGL 419 steps, 9e-5). RG20.2.5 for an estimate of order 4. [log](exudynRevisionLog2026c.md#rg20-2-3)

#### **CLOSED_RG20.2.4** Lobatto4 with the constraints at the end of the step, without GGL

CLOSED 2026-11-04 (#3246): maintainer: one of the 3-stage Lobatto methods worked in HOTINT with index-3 constraints without GGL, possibly with the constraints at the end of the step only. With one multiplier constant over the step and c = 0 at the end: IIIA, IIIB, IIIC and the pair IIIA-IIIB of order 4 in q, 2 in v, the velocity constraint drifting. With a multiplier per stage after the start (the start that of the previous end) and c = 0 and C_q v + c_t = 0 at the end: IIIA, IIIC and IIIA-IIIB of order 4 in q and v and 2 in a and z. In SolveLobatto4 as 'IIIA-end' (the default) and 'IIIC-end'; half the time of the GGL variants on the slider crank; plain IIIC with the constraints at all stages dropped. [log](exudynRevisionLog2026c.md#rg20-2-3)

#### **CLOSED_RG20.2.5** An error estimate of the order of the method for the Runge-Kutta methods, from the stages of two steps

CLOSED 2026-11-04 (#3250): maintainer: step doubling only as the reference, the formulas evaluated without a solve. The trapezoidal evaluations of one step and two substeps extrapolate to Simpson, i.e. q1 itself - no estimate of order 4 from one step. The quadrature of the method against the polynomial through the stage velocities of the previous and this step (Lobatto: the fourth difference, Simpson's error): 0.3-0.9 times the true local error at all step sizes; the accelerations only without constraints; 4 to 23 times fewer steps. [log](exudynRevisionLog2026c.md#rg20-2-5)

#### **CLOSED_RG20.2.6** The three methods LobattoIIIA4, LobattoIIIC4-GGL and Radau3 of SolveImplicitRungeKutta; the formulas of the error estimates

CLOSED 2026-11-04 (#3247): maintainer: keep IIIA-end as LobattoIIIA4 - the simplest form that solves index 3 without tricks -, IIIC-GGL as LobattoIIIC4-GGL, and Radau3, three methods of two implicit stages; IIIC-end and IIIA-GGL dropped. SolveImplicitRungeKutta(system, settings, method) replaces SolveLobatto4. Radau IIA (c = 1/3, 1) with the constraints at the end: order 3 in q and v, 2 in a and z (with GGL the same); it damps a fast mode of h omega = 70 and the slow motion slightly. The design file with the formulas of the error estimates: the trapezoidal solutions of one step and of two substeps from the stages are the same second difference (Simpson = (4 T2 - T1)/3), no order-4 estimate from the three stages of a step; the candidates for RG20.2.5. [log](exudynRevisionLog2026c.md#rg20-2-6)

#### **CLOSED_RG20.2.7** ODE1 and data coordinates in SolveImplicitRungeKutta; the error estimates of one and of two steps selectable in both solvers

CLOSED 2026-11-05 (#3253): errorEstimate='twoSteps'/'oneStep' in SolveImplicitRungeKutta and SolveTrapezoidalGGL (for the trapezoidal rule both give the same steps); the ODE1 coordinates by the Runge-Kutta method, the data coordinates by the post-Newton step; symbolicLobatto4Test.py renamed to symbolicImplicitRungeKuttaTest.py. [log](exudynRevisionLog2026c.md#rg20-2-7)

#### **CLOSED_RG20.2.8** Index 3 at the implicit stages alone, without velocity constraints: measured against the constraints at the end

CLOSED 2026-11-05: Radau IIA and Lobatto IIIC converge with the positions of the full order, the velocities and multipliers lose orders (Radau 3/2/1), the velocity constraint drifts; Lobatto IIIA does not converge; the end constraints kept, they need only c, C_q and c_t (the term (C_q v)_q of the Jacobian can be left out). Design advancedSolvers.md section 3.2. [log](exudynRevisionLog2026c.md#rg20-2-8)

### **OPEN_RG20.3** Adjoint sensitivities on the symbolic system for optimization

Design section 3.3 (maintainer 2026-11-04: lowest priority; the step exists, but is not proposed to be done; no issue).

#### **CLOSED_RG20.3.1** Analyze the adjoint method: the basic solver, what it needs, examples of optimizations

CLOSED 2026-11-04: design section 3.3 - TrapezoidalGGL with constant steps as basic solver, the derivatives by the parameters (of the constraints still missing), examples. [log](exudynRevisionLog2026c.md#rg6-20-rg19-rg20)

#### **OPEN_RG20.3.2** The discrete adjoint of TrapezoidalGGL and an optimizer on top - not proposed now

Design section 3.3.

### **CLOSED_RG20.4** Output interpolated within the step for all solvers, at the exact write periods

Design section 3.4; shifts results of the test suite. #3241 for the Python solvers (RG20.4.3).

#### **CLOSED_RG20.4.1** Analyze the interpolation within the step and the writers

CLOSED 2026-11-04: design section 3.4 - cubic Hermite interpolation of q and v, the state set for the writers and restored. [log](exudynRevisionLog2026c.md#rg6-20-rg19-rg20)

#### **CLOSED_RG20.4.2** The interpolated output in the C++ solvers

CLOSED 2026-11-06 (#3286; maintainer 2026-11-06): CSolverBase writes the solution file and the sensors at the multiples of the write periods, the state within the step by cubic Hermite interpolation, Lie group nodes linear; 4 of 291 test models changed; solverOutputWithinStepTest.py. [log](exudynRevisionLog2026c.md#rg20-4-2)

#### **CLOSED_RG20.4.3** The interpolated output in the Python solvers

CLOSED 2026-11-04 (#3241): the result, the solution file and the sensors of SolveExplicit and SolveGeneralizedAlpha at the multiples of their write periods and the end; within a step q by the cubic Hermite polynomial of q and q_t, q_t its derivative, the rest linear, the data of the end of the step; through mbs by WriteCoordinatesToFile and the new binding WriteSensorsToFile at the write times within the step, FinishStep at its end. No result of the test suite changed. symbolicSolverOutputTest.py. [log](exudynRevisionLog2026c.md#rg20-4-3)

#### **CLOSED_RG20.4.4** The solver page: the output interpolated within the step

CLOSED 2026-11-06 (#3310; maintainer 2026-11-06): a section Output of the solution and the sensors in solver.md - the write times, the Hermite interpolation of the ODE2 coordinates, the linear one of the others and of Lie group nodes, the data coordinates, automatic steps, the static solver. [log](exudynRevisionLog2026c.md#rg20-4-4)

#### **CLOSED_RG20.4.5** The output within the step by the interpolation of the solver

#3379.

#### **CLOSED_RG20.4.6** The rotations of Lie group nodes in the output within the step by a cubic Hermite polynomial in the Lie algebra

CLOSED 2026-11-09 (#3389; maintainer 2026-11-09): relative rotation Log(R0^T R1) and the angular velocities at both ends, displacements cubic; order 4 in the rotation, 3 in the angular velocity. [log](exudynRevisionLog2026c.md#rg20-4-6)

### **CLOSED_RG20.5** Explicit solvers with constraints: coordinate constraints in the symbolic SolveExplicit, Euler parameters by projection

#3238. Design section 3.5.

#### **CLOSED_RG20.5.1** Analyze the constraints in the explicit solvers

CLOSED 2026-11-04 (#3238 stays open): design section 3.5 - the elimination of the C++ solver (CoordinateConstraint to the ground only), its absence in SolveExplicit, the projection of Euler parameters. [log](exudynRevisionLog2026c.md#rg6-20-rg19-rg20)

#### **CLOSED_RG20.5.2** The elimination of coordinate constraints in the symbolic SolveExplicit

CLOSED 2026-11-04 (#3238): SolveExplicit eliminates algebraic equations that fix one ODE2 coordinate each (linear in it and in nothing else), found numerically for any SymbolicSystemBase; the coordinate keeps the value of its equation, also in the stages; a mass matrix that couples it is solved without its rows and columns; other equations refused, all ignored with a warning for eliminateConstraints=False, as Exudyn. symbolicExplicitConstraintTest.py. Exudyn's RK44 does not fix them in the stages and is of order 1 then: #3240. [log](exudynRevisionLog2026c.md#rg20-5-2)

#### **CLOSED_RG20.5.3** Euler parameters in the explicit solvers by projection after each step

CLOSED 2026-11-04 (#3238): UserItemCreator.CreateRigidBody on NodeRigidBodyEP (the default), the algebraic equation of the node in SymbolicSystem (equations, reactions, exact Jacobian), SolveExplicit with the constraint on acceleration level and the projection after each step; RK44 of order 4, the norm to rounding; Equations() refuses the node equations for now. symbolicEulerParametersTest.py. [log](exudynRevisionLog2026c.md#rg20-5-3)

#### **CLOSED_RG20.5.4** Exudyn's explicit solver: the eliminated coordinates fixed in the RK stages, with the value of their equation

CLOSED 2026-11-04 (#3240): the eliminated coordinates of CSolverExplicitTimeInt fixed in every stage, at the end of the step and in the second approximation to the value of their equation (offset, factor1, user functions, reference values), the stage accelerations 0; velocityLevel refused. Exudyn's RK44 equals SolveExplicit to rounding (was of order 1), DOPRI5 3e-14. [log](exudynRevisionLog2026c.md#rg20-5-4)

### **CLOSED_RG20.6** Evaluate the structure of the C++ solvers - files, classes, Python bindings - and prepare it for adaptive implicit solvers

CLOSED 2026-11-05: analyzed (RG20.6.1) and the structure recommended (RG20.6.2), design cppSolverStructure.md; the implementation is RG20.7.

#### **CLOSED_RG20.6.1** Analyze the present structure of the C++ solvers

CLOSED 2026-11-05: docs/dev/design/cppSolverStructure.md - files, classes, step loop, Newton, step size control, output, the Python layer, the facts for RG20.7. [log](exudynRevisionLog2026c.md#rg20-6-1)

#### **CLOSED_RG20.6.2** Recommendations for the structure of the C++ solvers, for adaptive implicit solvers

CLOSED 2026-11-05: cppSolverStructure.md section 8 - one class CSolverImplicitRungeKutta for TrapezoidalGGL, LobattoIIIA4, LobattoIIIC4-GGL, Radau3 (the method as data), overriding Newton(); a stage Newton, the error estimates and a StepSizeController shared with the explicit solver; no Python interface of the phases; velocity-level constraints and Lie group nodes named as cases to decide. [log](exudynRevisionLog2026c.md#rg20-6-2)

### **CLOSED_RG20.7** TrapezoidalGGL and the Lobatto solver in the C++ core

After RG20.6 and the evaluation of RG20.1 and RG20.2.

CLOSED 2026-11-06: the four methods in C++ (RG20.7.1), with Lie group nodes (RG20.7.2), without allocations per step (RG20.7.3), with their orders on the spatial slider crank (RG20.7.4).

#### **CLOSED_RG20.7.1** CSolverImplicitRungeKutta: the four methods in the C++ core, run by SolveDynamic, with the automatic step size and velocity-level constraints

CLOSED 2026-11-05 (#3261): a component of the implicit solver; orders 2, 4, 4, 3 measured on four models of modelLibrary.py; automatic step size by StepSizeController. [log](exudynRevisionLog2026c.md#rg20-7-1)

#### **CLOSED_RG20.7.2** Lie group nodes in the implicit Runge-Kutta solvers: the tangent operator in the stage Jacobian

CLOSED 2026-11-06 (#3288; maintainer 2026-11-06): the floor was the composition of rotation vectors, which rounded increments below 1e-8 rad to zero (fixed in C++ and Python); the tangent operator in the stage Jacobian; the Jacobian check at verbose 4; the orders with Lie group nodes equal those with Euler parameters; implicitRungeKuttaLieGroupTest.py. [log](exudynRevisionLog2026c.md#rg20-7-2)

#### **CLOSED_RG20.7.3** The implicit Runge-Kutta solvers: no allocations per step, the setting timeIntegration.errorEstimate

CLOSED 2026-11-06 (#3287; maintainer 2026-11-06): the work arrays kept, no array or matrix per step; errorEstimate 'default' | 'oneStep' | 'twoSteps'; the oneStep estimate of TrapezoidalGGL as in Python (it was zero); test_implicitRungeKuttaAllocations.py, implicitRungeKuttaErrorEstimateTest.py. [log](exudynRevisionLog2026c.md#rg20-7-3)

#### **CLOSED_RG20.7.4** The order of the implicit Runge-Kutta solvers on the spatial slider crank: the initial accelerations, the stages of Lie group nodes

Found with RG20.7.2 (#3288): on sliderCrank3D of modelLibrary.py all methods converged with order 2, with Lie group nodes and with Euler parameters.

CLOSED 2026-11-06 (#3289, #3290; maintainer 2026-11-06: the open steps): two causes. The initial accelerations were wrong with Euler parameters (C_q v without its part along the parameters) and Lie group nodes ((C_q v)_q by adding to the rotation vector) - (C_q v)_q v is now a central difference of fourth order along the motion; LobattoIIIA4 uses them in its first stage. The stages of Lie group nodes took the increment of the other coordinates - now Runge-Kutta-Munthe-Kaas, Delta_i = h sum_j A_ij TExpSO3Inv(Delta_j) omega_j by a fixed-point iteration. Orders now 4, 4, 3, 2 with both node types; initialAccelerationsTest.py with a rigid body. [log](exudynRevisionLog2026c.md#rg20-7-4)

#### **CLOSED_RG20.7.5** ObjectKinematicTree without allocations per evaluation

Found with RG20.7.3 (#3287): the kinematic tree of modelLibrary.py allocated 4 to 29 vectors per step in every solver.

CLOSED 2026-11-06 (#3291; maintainer 2026-11-06: the related problems): the LinkedDataVector of the joint velocities was initialized by a conditional expression, which copied it; linked by LinkDataTo, no allocation per step; test_kinematicTreeAllocations.py. [log](exudynRevisionLog2026c.md#rg20-7-5)

#### **CLOSED_RG20.7.6** The fast module: the user checks that it compiled out, its AVX2 references

The AVX2 references were to be recorded again after RG20.7.2 (#3288).

CLOSED 2026-11-06 (#3293, #3294; maintainer 2026-11-06: the related problems): the fast-module suite crashed in symbolicFunctionTest; user checks of the symbolic module and of MainSystemData were CHECKandTHROW, compiled out in exudynCPPfast - now PyError or ThrowPyErrorType; a pickled exudyn.exudynCPP enum (the FEM test mesh) resolves to the fast module. The AVX2 references recorded again: 46 entries. Both suites pass, the fast one serial and in parallel. [log](exudynRevisionLog2026c.md#rg20-7-6)

#### **CLOSED_RG20.7.7** The user checks of C++ in every module: a CHECKandTHROW with a class and CHECKandTHROWstring kept in the fast module, the user checks given a class

CLOSED 2026-11-06 (#3295; maintainer 2026-11-06): ReleaseAssert.h keeps a CHECKandTHROW with a class and every CHECKandTHROWstring in exudynCPPfast; 59 user checks outside the symbolic module and 75 in it given a class; CODING_STYLE.md section 10.1. [log](exudynRevisionLog2026c.md#rg20-7-7)

#### **CLOSED_RG20.7.8** The fast module tested when a group or a significant step is completed, the AVX2 references by tools/recordAVX2References.py

CLOSED 2026-11-06 (#3296; maintainer 2026-11-06: regularly, but not in every commit - at least when the development of an RG or a significant step such as the symbolic solvers is completed): the rule in WORKFLOW.md section 8 and in the how-to of this plan; tools/recordAVX2References.py. [log](exudynRevisionLog2026c.md#rg20-7-7)

#### **CLOSED_RG20.7.9** The performance tests with the fast module, their references

CLOSED 2026-11-06 (#3297): the AVX2 entry of perfAccessFunctionsAD confirmed; perfRigidPendulum failed in both modules since #3289 (5.3e-6), recorded again. [log](exudynRevisionLog2026c.md#rg20-7-7)

#### **CLOSED_RG20.7.10** testTheBrowserOpensOneIssue: retries of the headless browser, a skip if it never finishes

CLOSED 2026-11-06 (#3298): three attempts of 60 s, each with its own profile, then a skip with the reason. [log](exudynRevisionLog2026c.md#rg20-7-7)

#### **CLOSED_RG20.7.11** The performance tests with the regular module at the checkpoint of a completed group

CLOSED 2026-11-06 (#3299): WORKFLOW.md section 8 and the table of section 5, the how-to of the plan: the checkpoint of #3296 runs the performance tests with the regular module as well; they are not in the gates. [log](exudynRevisionLog2026c.md#rg20-7-11)

#### **CLOSED_RG20.7.12** Memory allocations per step of the implicit Runge-Kutta solvers on rigid body spring-dampers

#3312: rigidBodySpringDampers with 16000 steps, about 10 allocations per step in TrapezoidalGGL, LobattoIIIA4 and LobattoIIIC4GGL, none in generalized-alpha. To be located.

CLOSED 2026-11-08 (#3312): a local ResizableVector in the Jacobian derivative of ObjectRigidBody, one allocation per body marker per Jacobian; now a ResizableConstVector; no allocation per step; the allocation test counts vectors and includes rigidBodySpringDampers. [log](exudynRevisionLog2026c.md#rg20-7-12)

#### **CLOSED_RG20.7.13** Memory allocations per Jacobian evaluation of ObjectFFRFreducedOrder

#3351. Found with RG20.7.12: 2 vector allocations per evaluation of the system Jacobian on the model FFRFreducedOrder.

CLOSED 2026-11-09 (#3351): the two local vectors are members; FFRFreducedOrder in test_implicitRungeKuttaAllocations.py. [log](exudynRevisionLog2026c.md#rg20-7-13)

### **CLOSED_RG20.8** A common step size controller for the adaptive solvers, Python first, then C++

Maintainer 2026-11-04 (design section 3.6): one controller (PI, with safety factor, limits and rejection) for TrapezoidalGGL, Lobatto4, ODE23, DOPRI5 and the reduction by the post-Newton step, with timeIntegration.absoluteTolerance and relativeTolerance.

CLOSED 2026-11-09: one controller for all adaptive solvers and the reduction by the post-Newton step (RG20.8.1, RG20.8.2, RG20.8.4).

#### **CLOSED_RG20.8.1** The PI controller in the Python solvers: the step size controller of exudyn.symbolics.advancedSolvers

CLOSED 2026-11-04 (#3243): _ErrorStepSize of exudyn.symbolics.advancedSolvers, the PI controller of Gustafsson (h safety (1/e)^(0.7/k) e_p^(0.4/k), no growth after a rejection, a warning at the minimum step) in the error norm of CSolverExplicit with absolute values; used by SolveTrapezoidalGGL, to be used by Lobatto4 (RG20.2.3). Rejections on a whipping chain 2-5 instead of 18-65, on a bouncing ball 4-12 instead of 8-27, on the slider crank 1-2 instead of 3-20. [log](exudynRevisionLog2026c.md#rg20-1-4)

#### **CLOSED_RG20.8.2** The common step size controller in C++: ODE23, DOPRI5 and the implicit adaptive solvers, with the absolute values in the error norm

CLOSED 2026-11-06 (#3245; maintainer 2026-11-06): StepSizeController in CSolverExplicit as in CSolverImplicitRungeKutta, the error scale by absolute values; 3 test models changed, smaller errors; explicitStepSizeControlTest.py. [log](exudynRevisionLog2026c.md#rg20-8-2)

#### **CLOSED_RG20.8.3** The automatic step size of LobattoIIIA4 on the spatial slider crank

#3313: the error stays at 1e-6 to 1e-7 for the tolerances 1e-5 to 1e-10, while constant steps and Radau3 reach 1e-10. To be analyzed.

Analyzed 2026-11-08: only LobattoIIIA4 with Lie group nodes and changing steps (Euler parameters converge, Radau3 converges, constant steps order 4); the cause in the Lie group stages across a change of h is still to be found; details in the remark of #3313.

#### **CLOSED_RG20.8.4** The reduction after a failed post-Newton step in the common controller

CLOSED 2026-11-09 (#3394): StepSizeController::ReducedStepSize for all solvers. [log](exudynRevisionLog2026c.md#rg20-8-4)

### **CLOSED_RG20.9** A library of small test models for the solvers and other tests, a solver study on it, the test models unified on it

Maintainer 2026-11-05: a set of fast models in one file of TestModels (names, GetModel(i) returning the mbs), for the solver tests and other things; the solver tests with a reference, varied steps and time limits; test models re-using the library where this simplifies them.

CLOSED 2026-11-06: modelLibrary.py with nine models, the test models on it, the solver study and its figures in solver.md (RG20.9.1 to RG20.9.11); the fast-module checkpoint of #3296 run at its completion.

[log](exudynRevisionLog2026c.md#rg20-9)

#### **CLOSED_RG20.9.1** modelLibrary.py with nine models, modelLibraryTest.py, python/testing/solverStudy.py

CLOSED 2026-11-05 (#3257): the nine models, each 1 to 31 ms; the study with a Richardson reference, steps, orders, times, time limits; found #3258. [log](exudynRevisionLog2026c.md#rg20-9-1)

#### **CLOSED_RG20.9.2** The test models that repeat a model of the library use it

CLOSED 2026-11-06 (#3301): no test model repeats a model of the library - each closest one varies it in what it tests (the slider cranks, genericDAEUserFunctionsTest, createFFRFReducedOrderObjectTest, the kinematic tree tests, the pendulums); none changed. The library's users are the solver tests (implicitRungeKutta*, generalizedAlphaODE1OrderTest, solverStudy.py, the allocation tests). [log](exudynRevisionLog2026c.md#rg20-9-2)

#### **CLOSED_RG20.9.3** The order of an ODE1 coordinate coupled to ODE2 coordinates in generalized-alpha

CLOSED 2026-11-06 (#3258): the trapezoidal rule of the ODE1 coordinates started from zero derivatives, the first step lost h/2 g(y0); the derivatives at the initial state now, in the C++ solver and in SolveGeneralizedAlpha; order 2 (ratios 4.00), generalizedAlphaODE1OrderTest.py; found #3300. [log](exudynRevisionLog2026c.md#rg20-9-3)

#### **CLOSED_RG20.9.4** modelLibrary.py without deprecated arguments

CLOSED 2026-11-06 (#3292; maintainer 2026-11-06: the related problems): itemNumbers instead of bodyNumbers, mass instead of physicsMass; the results unchanged. [log](exudynRevisionLog2026c.md#rg20-7-5)

#### **CLOSED_RG20.9.5** Modified Newton of generalized-alpha and the convergence of the ODE1 coordinates

CLOSED 2026-11-06 (#3300; maintainer 2026-11-06): a restart of the modified Newton method set the coordinates back to the start of the step, not the ODE1 derivatives, which the predictor adds h/2 times - those of the rejected iteration; restored now; modified against full Newton 5e-15 (was 3.6e-6), generalizedAlphaODE1OrderTest.py. [log](exudynRevisionLog2026c.md#rg20-9-5)

#### **CLOSED_RG20.9.6** The velocity constraint of the genericDAE model

CLOSED 2026-11-06 (#3304): its constraintUserFunction ignored velocityLevel; LobattoIIIA4 and Radau3 diverged on it, TrapezoidalIndex2 failed at h0; the time derivative now, all implicit solvers run. [log](exudynRevisionLog2026c.md#rg20-9-5)

#### **CLOSED_RG20.9.7** Convergence and efficiency figures of the dynamic solvers on the model library

CLOSED 2026-11-06 (#3305; maintainer 2026-11-06): python/testing/solverConvergenceFigures.py, 11 figures in docs/figures/solverStudy/ - 7 models with the ODE2, ODE1 and algebraic coordinates in subplots, the explicit solvers, the geometric mean over the models per group, error against CPU time on 4 models with automatic step size, and the mean efficiency; the reference by LobattoIIIC4GGL, as LobattoIIIA4 does not damp the multipliers. [log](exudynRevisionLog2026c.md#rg20-9-7)

#### **CLOSED_RG20.9.8** The solver page: an overview of the dynamic solvers, the implicit Runge-Kutta solvers, their error estimates, the convergence figures

CLOSED 2026-11-06 (#3306; maintainer 2026-11-06): docs/manual/solver.md - a table of all dynamic solvers, the section on the implicit Runge-Kutta solvers (stages, constraints, oneStep and twoSteps), the section on convergence and efficiency with the figures of #3305. [log](exudynRevisionLog2026c.md#rg20-9-7)

#### **CLOSED_RG20.9.9** The Newton floor of LobattoIIIA4 and Radau3 at small steps

CLOSED 2026-11-06 (#3307; maintainer 2026-11-06): the Newton iteration followed the rounding of the position constraints at the end of the step, which the rows of 1/h^2 turn into increments of the accelerations of eps |q| / h^2; with the Jacobian of the end of the step at all stages they left a residual of the stage equations growing as 1/h. A position constraint residual below 16 eps max|q_ref + q| counts as zero; LobattoIIIA4 and Radau3 run on nPendulum and rigidBodyJoints with the step 1e-5 and the Newton tolerance 1e-12 (implicitRungeKuttaSmallStepTest.py), on sliderCrank3D with 1.6e-5 and on FFRFreducedOrder with 7.8e-6. [log](exudynRevisionLog2026c.md#rg20-9-9)

#### **CLOSED_RG20.9.10** Stage Jacobian entries by the first Euler parameter with the opposite sign

CLOSED 2026-11-06 (#3308; maintainer 2026-11-06): no defect. The Jacobian of an item by Euler parameters is the derivative along the rotations, -A p~ G; its component along the parameters themselves is zero (G theta = 0), while the rotation matrix, quadratic in the parameters, changes along them. The finite differences of the check contain that component, which at small angles makes the entries of the first parameter the negatives of the Jacobian; the tangential parts agree to rounding. The constraint of the Euler parameters fixes that direction, and the reaction forces use the same G. A comment in CheckJacobian says so. [log](exudynRevisionLog2026c.md#rg20-9-10)

#### **CLOSED_RG20.9.11** The ODE2 velocities in the convergence figures

CLOSED 2026-11-06 (#3309; maintainer 2026-11-06): the ODE2 velocities a fourth group of solverConvergenceFigures.py; the figure of a model in one row, 2x2 for genericDAE with all four groups, the mean figure 2x2; the study computed again. The velocities converge with the orders of the coordinates (2, 3, 4). solver.md with the new numbers. [log](exudynRevisionLog2026c.md#rg20-9-11)

#### **CLOSED_RG20.9.12** The solver study: vanishing multipliers left out, the efficiency figure split into constant and automatic steps

CLOSED 2026-11-06 (#3311; maintainer 2026-11-06): the multipliers of the Euler parameters of rigidBodySpringDampers are zero in the exact solution, a group whose reference vanishes is left out; efficiency_models.png with constant steps, efficiency_adaptive.png with the tolerances 1e-2 ... 1e-10, 2x2 each. [log](exudynRevisionLog2026c.md#rg20-4-4)

### **CLOSED_RG20.10** The reference method of the solver study: LobattoIIIC4GGL kept, Radau5 added

CLOSED 2026-11-09 (#3314, #3318, #3369, #3370, #3377; maintainer 2026-11-08, confirmed 2026-11-09): LobattoIIIC4GGL stays the reference because of the convergence of the algebraic variables; Radau5 beside it.

#### **CLOSED_RG20.10.1** Radau5: Radau IIA with 3 stages, order 5, in the C++ and the Python solvers; its convergence on the model library

#3318: the tableau (3 implicit stages, the last at the end of the step), its error estimate, DynamicSolverType.Radau5; the orders measured in the solver study.

CLOSED 2026-11-08 (#3318): Radau5 in C++ and Python; the third block of constraint equations the velocity constraints at the middle stage (of three variants the one of order 5 in q and v); orders 5 / 3, automatic steps the most accurate with the fewest steps, a step half the cost of LobattoIIIC4GGL. [log](exudynRevisionLog2026c.md#rg20-10-1)

#### **CLOSED_RG20.10.2** LobattoIIIC4GGL stays, Radau5 beside it

CLOSED 2026-11-08 (#3314; maintainer 2026-11-08): both are kept. LobattoIIIC4GGL has no floor in the multipliers and is the reference of the study, its multipliers from the acceleration level (#3369); Radau5 is the most accurate method for smooth problems.

#### **CLOSED_RG20.10.3** The multipliers of the reference at acceleration level, Radau5 and the low-order explicit solvers in the study, the figures as vector graphics

CLOSED 2026-11-08 (#3369; maintainer 2026-11-08): the reference multipliers from the end state by the solve of the initial accelerations with the numerical (C_q v)_q; Radau5, ExplicitEuler, ExplicitMidpoint, VelocityVerlet; convergence_algebraic with the steps down to h0/128; SVG and PDF. [log](exudynRevisionLog2026c.md#rg20-10-3)

#### **CLOSED_RG20.10.4** Recommendations for the dynamic solvers in the manual

CLOSED 2026-11-08 (#3370; maintainer 2026-11-08): section after convergence and efficiency, the warning on the algebraic coordinates, how to repeat the study. [log](exudynRevisionLog2026c.md#rg20-10-4)

#### **CLOSED_RG20.10.5** VelocityVerlet checked, the recommendations extended

#3377.

### **CLOSED_RG20.11** Prescribed values at the stage times of the multi-stage solvers

#3535 (maintainer 2026-11-16: with higher-order integrators of more than one unknown stage and with multi-stage explicit Runge-Kutta methods, values prescribed only in PreStepUserFunction, such as the control targets of a serial robot, give inaccurate solutions; prescribed constraints may not converge with Radau5 or LobattoIIIC4; generalized-alpha and the trapezoidal methods work; evaluate first, a step and an issue, a short section for the implicit Runge-Kutta solvers in the docs, referenced from PreStepUserFunction). Evaluated 2026-11-16 on a two-mass model, every dynamic solver: [log](exudynRevisionLog2026c.md#rg20-11).

#### **CLOSED_RG20.11.1** The solver chapter: prescribed values and the stage times, referenced from SetPreStepUserFunction

#3535.

CLOSED 2026-11-16 (#3535 stays open for RG20.11.2 and RG20.11.3): the section *Prescribed values and the stage times* of the solver chapter, referenced from SetPreStepUserFunction. [log](exudynRevisionLog2026c.md#rg20-11)

#### **CLOSED_RG20.11.2** PreNewtonResidualUserFunction in the Newton loop of the implicit Runge-Kutta solvers

#3535. `CSolverImplicitRungeKutta::Step` replaces `CSolverBase::Newton` and never calls it; at the end of the step, as for the other implicit solvers.

CLOSED 2026-11-16 (#3535): called before each residual of CSolverImplicitRungeKutta::Step with the time of the end of the step; Radau5 gives the result of PreStepUserFunction (preStageUserFunctionTest.py). [log](exudynRevisionLog2026c.md#rg20-11-2)

#### **CLOSED_RG20.11.3** A user function called before each evaluation of the system at a stage time

#3535. SetPreStageUserFunction(function), function(mbs, t) (maintainer 2026-11-16: name and signature agreed), called after SetStageState of the implicit Runge-Kutta solvers, at the start of each explicit stage and before each residual of CSolverBase::Newton; one check per stage when unused. A constraint set there still sees a zero velocity of its offset, so the docs keep offsetUserFunction with offsetUserFunction_t for prescribed constraints. A test model of the orders on the two-mass model; a serial robot with its targets set in the new function.

CLOSED 2026-11-16 (#3535): mbs.SetPreStageUserFunction / GetPreStageUserFunction, stored with the system dictionary; on the two-mass model all solvers keep their order with a load set there (Radau5 5.0, RK44 4.1, DOPRI5 4.8), constraint offsets do not (no time derivative); the serial robot of preStageUserFunctionTest.py with its targets set there: Radau5 order 5, RK44 4.4, with PreStepUserFunction 1.0. [log](exudynRevisionLog2026c.md#rg20-11-2)

## **CLOSED_RG21** Path planning and navigation of robots

Maintainer 2026-11-06: path and trajectory planning and navigation for mobile and serial robots in Python, on the C++ kinematics, in a new file of exudyn/robotics that can hold SLAM later; no MoveIt; collision shapes from the contact primitives of RG9.10 (sphere, cylinder, triangle, convex) with a distance output, optionally from the URDF; joint limits respected; 1 to 3 robust algorithms per kind of robot (a grid-based one, an RRT variant); the result as a Trajectory. Design docs/dev/design/robotPlanning.md; no issues before the evaluation is decided.

### **CLOSED_RG21.1** Evaluate path planning and navigation, propose the design

Maintainer 2026-11-06: start with the design file and the evaluation. docs/dev/design/robotPlanning.md: the name navigation.py proposed (collision.py for the shapes), grid A* for mobile robots, RRT-Connect with shortcut smoothing for serial robots and in SE(2), the collision check in C++ as cUtilities.CollisionModel on the distance kernels of RG9.12, collision shapes from the URDF, Trajectory.FromWaypoints with blending, pure pursuit for differential drives; seven decisions for the maintainer and five further steps proposed in its section 6.

CLOSED 2026-11-07 (#3316): decided by the maintainer, design section 5 - navigation.py, the collision shapes next to RobotLink and Robot, the check in C++ only, the common URDF collision geometries, examples with the UR5, a mecanum-wheeled and a differential-drive robot.

### **CLOSED_RG21.2** The collision shapes of RobotLink and Robot, cUtilities.CollisionModel on the distance kernels of RG9.12

### **CLOSED_RG21.3** The collision geometries of the URDF under the key collision of GetURDFrobotData

### **CLOSED_RG21.4** RRT-Connect and shortcut smoothing for serial robots, PlanToPose, Trajectory.FromWaypoints

### **CLOSED_RG21.5** Occupancy grid, A*, RRT in SE(2); mecanum and differential-drive execution with pure pursuit

### **CLOSED_RG21.6** Examples: the UR5 among obstacles, a mecanum-wheeled and a differential-drive robot; the robotics chapter, a notebook

#### **CLOSED_RG21.6.1** pathPlanningUR5.py: planned path, sensor trace, three scenes, the meshes of the URDF; ShortcutPath between points anywhere on the path

CLOSED 2026-11-09 (#3390): checked the motion; the detour was that of the random search. [log](exudynRevisionLog2026c.md#rg21-6-1)

#### **CLOSED_RG21.6.2** mobileRobotsNavigation.py: the distance map as texture, the planned paths, a matplotlib figure

CLOSED 2026-11-09 (#3391). [log](exudynRevisionLog2026c.md#rg21-6-1)

#### **CLOSED_RG21.6.3** ProfileJointPath: the trajectory along a planned path with rounded corners, as fast as the joint limits allow

CLOSED 2026-11-10 (#3397; maintainer 2026-11-09): straight edges with Bezier corners of size blendRadius, a time-optimal velocity along the path; TrajectoryFromPath uses it; the UR5 scenes 18 to 41 % faster and without stops on the way. [log](exudynRevisionLog2026c.md#rg21-6-3)

#### **CLOSED_RG21.6.4** The colors of the materials of Collada meshes in the URDF import

CLOSED 2026-11-10 (#3398): ReadColladaMesh; the UR5 with its colors. [log](exudynRevisionLog2026c.md#rg21-6-3)

#### **CLOSED_RG21.6.5** Raytraced figures of the navigation and the UR5, more detail on planning in the robotics chapter and the notebooks

CLOSED 2026-11-10 (maintainer 2026-11-09): docs/figures/robotNavigation.png and robotPathPlanningUR5.png; robotics.md, tutorialRobotics.ipynb. [log](exudynRevisionLog2026c.md#rg21-6-3)

#### **CLOSED_RG21.6.6** The scripts generated from the notebooks in the manifest of the regeneration

#3399. Found with RG21.6.5: regenerate.py reports python/Examples/notebooks/*.py as drift outside both tiers when a notebook changes.

CLOSED 2026-11-10 (#3399 resolved): python/Examples/notebooks in Tier 2 of regenerate.py, as their pages; WORKFLOW.md. [log](exudynRevisionLog2026c.md#rg6-22)

#### **CLOSED_RG21.6.7** pathPlanningUR5.py: a second robot picks in a pocket and places on a column beneath a plate, among obstacles of all convex shapes

CLOSED 2026-11-11 (#3408; maintainer: a much more complicated task with more obstacles - pick in a hole between two boxes in front, place on a high column behind, a high obstacle to pass beneath; other shapes than boxes if possible): the pocket of four boxes, the column a cylinder, the plate on one side and a wall on the other, a lamp (capsule, sphere), a cone and a pyramid (convex hull of points); pick and place from the analytic inverse kinematics; the part drawn below the tool. [log](exudynRevisionLog2026c.md#rg21-6-7)

#### **CLOSED_RG21.6.8** pathPlanningUR5.py: a closed pocket, a narrower plate over the turn, the part as a sphere in the collision model

#3416 (maintainer 2026-11-11: the top plate hides the scene too much - a quarter as wide in y and shorter in x; the pocket of the red blocks closed, the blocks at the sides shorter in y; the part on the tool looked strange and touched the obstacles - a sphere, smaller or with twice the distance to the obstacles, in particular at the pocket and at the target).

CLOSED 2026-11-11 (#3416): the plate 1.3 x 0.2 m over the path of the turn, the arm beneath it; the pocket closed, 0.40 m wide; the part a sphere of radius 0.02 m and a collision shape of the last link, the second robot with twice the margin; smallest distance 0.0216 m. [log](exudynRevisionLog2026c.md#rg21-6-8)

#### **CLOSED_RG21.6.9** pathPlanningUR5.py: the floors at the height of the bases, the wall of the first robot lower and transparent

#3424 (maintainer 2026-11-11: the robot with the many obstacles and the objects seem to fly, the ground possibly too low; the wall of the first robot lower and transparent, so that both robots and their trajectories are seen from one side).

CLOSED 2026-11-11 (#3424): the floors drawn with their top at z = 0, the floor of the collision check 0.03 m lower (the capsule of the shoulder reaches 4 mm below the base); the wall 0.8 m high, half transparent; the window scene with seed 6. [log](exudynRevisionLog2026c.md#rg21-6-9)

### **CLOSED_RG21.7** Cleanup review of the group: dead and duplicated code, stale texts, the design note, the tests

#3607. Maintainer 2026-11-20: do the suggested cleanup reviews (CODING_STYLE.md, Working principles, #3604) - the first, on RG21 and RG13. Done for RG21: an unused import, the duplicated waypoint filter of motion.py as one helper, robotics.md on the collision capsules, the header of pathPlanningUR5.py, the alternatives not taken from the removed design note into internals/robotPlanning.md. Checked and fine: the C++ of the collision model, no dead code, no commented code, the four test models distinct. The follow-ups are the sub-steps. [log](exudynRevisionLog2026c.md#rg21-7)

CLOSED 2026-11-20: the follow-ups done (#3608-#3610); the design note loadDistributed.md of the closed RG22.4 removed (maintainer 2026-11-20), its list of what is not built into internals/solidTetrahedra.md section 7. [log](exudynRevisionLog2026c.md#rg21-7-1)

#### **CLOSED_RG21.7.1** Settle whether a planned path is the same on every platform, and correct robotPathPlanningTest.py or internals/robotPlanning.md

#3608, found in the cleanup review (RG21.7).

CLOSED 2026-11-20 (#3608): settled by the code, without the CI logs - the Python arithmetic of the planner (cMath, numpy element by element, default_rng) is the same on every platform, the collision check is C++ compiled per platform and with AVX2 in the fast module, so a configuration at the margin of a check may be judged differently; internals/robotPlanning.md corrected, the header of robotPathPlanningTest.py made precise. [log](exudynRevisionLog2026c.md#rg21-7-1)

#### **CLOSED_RG21.7.2** notebookEmitter.py: the date of a generated notebook script from the notebook, not fixed

#3609, found in the cleanup review (RG21.7).

CLOSED 2026-11-20 (#3609): the date in the metadata of each notebook ("exudyn": {"date": ...}, the date the notebook was added), notebookEmitter.py writes it and refuses a notebook without it; three scripts with their own date now. [log](exudynRevisionLog2026c.md#rg21-7-1)

#### **CLOSED_RG21.7.3** Move the tests of FitCapsule and ConvexHullOfMesh from pytest into robotCollisionShapesTest.py

#3610, found in the cleanup review (RG21.7).

CLOSED 2026-11-20 (#3610): the checks of FitCapsuleToPoints and ConvexHullOfMesh in robotCollisionShapesTest.py (29.9), removed from test_robotModelsAgainstURDF.py, where they were skipped without CommonData_git. [log](exudynRevisionLog2026c.md#rg21-7-1)

## **OPEN_RG22** Nonlinear finite elements: tetrahedra

Maintainer 2026-11-12: nonlinear tetrahedra in Exudyn, so that the reduced-order and FFRF bodies can be compared with fully nonlinear solutions; #3451 waits on them. Also the very large sparse systems for which PARDISO is expected to pay (RG5.9).

### **OPEN_RG22.1** Geometrically nonlinear 4- and 10-node tetrahedra

#3453. Linear and quadratic tetrahedra on NodePoint coordinates, total Lagrangian, with the mass matrix, the internal forces and an analytic Jacobian, for meshes imported through FEMinterface (NGsolve, Abaqus).

2026-11-14 (maintainer: start with the design, with material laws and extensions such as thermo-mechanics): docs/dev/design/nonlinearTetrahedra.md - one mesh object on NodePoint nodes (TET4/TET10), total Lagrangian, analytic Jacobian, a C++ material interface (St. Venant-Kirchhoff, Neo-Hooke, Mooney-Rivlin), symbolic user materials, history variables as data coordinates, damping, temperature, prestress, incompressibility, what RG22.2 needs; proposed sub-steps and open questions Q1-Q10 for the maintainer.

2026-11-15 (maintainer's decisions on Q1-Q10): the note rewritten with the decisions and open points O1-O6 with recommendations - a mesh object and a single element that can be a view, one element code, ObjectSolidFEM and ObjectSolidTetrahedron proposed, surface pressure as a load item; materials as the sixth item category in docs/dev/design/materials.md, decisions M1-M7 for the maintainer. [log](exudynRevisionLog2026c.md#rg22-1-decisions)

2026-11-15 (maintainer: P1 option C, P4 as recommended, P3 changed - loads not affected by activeElement): D15-D17 in nonlinearTetrahedra.md; P2 measured, one data node per element recommended. [log](exudynRevisionLog2026c.md#rg22-1-p1-p4)

2026-11-15 (maintainer: P2): D18 one data node per element, its size from the material, consecutive numbers only in the efficient mode; open P5. [log](exudynRevisionLog2026c.md#rg22-3-m12)

2026-11-15 (maintainer: P5): D19 the efficient mode detected at Assemble, requireContiguous; no open point. [log](exudynRevisionLog2026c.md#rg22-final)

CLOSED 2026-11-24 with the cleanup review: the issue numbers taken out of the descriptions of the solid objects, the materials and the docstrings of FEM.py, the stale descriptions of PostNewtonStepBody and of the material comments fixed, the internals page with the user law and its tests; the duplicated code and the history sizes go to RG22.3.9 (#3709); materials.md is still the design note of the open RG22.3. [log](exudynRevisionLog2026c.md#rg22-1-close)

#### **CLOSED_RG22.1.1** The design note

docs/dev/design/nonlinearTetrahedra.md, decisions D1-D14 (maintainer 2026-11-15), open points P1-P4.

CLOSED 2026-11-19 (#3601, maintainer: close the design note): the state as built in docs/dev/internals/solidTetrahedra.md; the open parts to the notes of their steps - the distributed loads (6.7) to loadDistributed.md (RG22.4), what RG22.2 needs (9.1) to markerSuperElementRigid.md, the heat equation (6.2) to materials.md (RG22.3.8); the note removed. [log](exudynRevisionLog2026c.md#rg22-1-1)

#### **CLOSED_RG22.1.2** Skip inactive bodies everywhere they contribute, the mass matrix included

D11: mass matrix, M q_tt per body, the mass inverse per body of the explicit solvers, energy sums (D16); loads unchanged (D17).

#3527.

CLOSED 2026-11-16 (#3527 resolved): activeBody for ObjectMassPoint and ObjectRigidBody; ComputeMassMatrix (dense, sparse, parallel) and the explicit solver's Euler parameter scaling skip an inactive body, SystemEnergy skips inactive objects; inactiveBodiesTest.py equal to the system without the bodies (0.0). [log](exudynRevisionLog2026c.md#rg22-1-2)

#### **CLOSED_RG22.1.3** NGsolve import with meshOrder=2 stores Tet10 in the C3D10 order; element sets per NGsolve material

nonlinearTetrahedra.md section 1.

#3528.

CLOSED 2026-11-16 (#3528 resolved): ImportMeshFromNGsolve stores Tet4 (meshOrder=1) or Tet10 (meshOrder=2) in the C3D4/C3D10 order - NETGEN's negative orientation (corners 1 and 2 swapped) and its mid-node order (0-1, 0-2, 0-3, 1-2, 1-3, 2-3) converted - and one element set per material; ComputePostProcessingModes takes the corners of a Tet10; NGsolveTetrahedraImportTest.py. [log](exudynRevisionLog2026c.md#rg22-1-3)

VolumeToSurfaceElements outward for tetrahedra of either orientation (Abaqus meshes had inward faces).

#### **CLOSED_RG22.1.4** The element kernel and ObjectSolidTetrahedron with activeElement

TET4/TET10 in one object; after RG22.3.1.

#3529.

CLOSED 2026-11-16 (#3529 resolved): ObjectSolidTetrahedron, TET4/TET10 on NodePoint in the C3D4/C3D10 order, total Lagrangian, the solid law of the material item (CMaterialSolid.h: St. Venant-Kirchhoff, Neo-Hooke, Mooney-Rivlin), 1/4/5 integration points, consistent or lumped mass, Rayleigh damping, analytic Jacobian (against numericalJacobian 1e-10), linearKinematics, activeElement; outputs StrainLocal/StressLocal and Strain/Stress (no longer reserved); MaterialIndex as an item parameter type; solidTetrahedronTest.py (tests 1, 4, 5 of the note). [log](exudynRevisionLog2026c.md#rg22-1-4)

#### **CLOSED_RG22.1.5** Objects with several tasks in the parallel loops

P1, option C of nonlinearTetrahedra.md section 7.2: CObject::NumberOfTasks and functions with a task index, so that one large mesh runs in parallel inside the common residual region (docs/dev/internals/parallelRegions.md section 4).

#3530.

CLOSED 2026-11-16 (#3530 resolved): CObject::NumberOfTasks (default 1), ComputeODE2LHSTask, ComputeJacobianODE2Task, CObjectBody::ComputeMassMatrixTask; the task lists tasksComputeObjectODE2LhsNoUF and tasksBodyWithODE2CoordsNoUF built at Assemble and run in the residual region, the ODE2 Jacobian and the mass matrix, the lower limits counting tasks; serially the functions of the whole object. The path of several tasks is tested with ObjectSolidFEM (RG22.1.6). [log](exudynRevisionLog2026c.md#rg22-1-5)

#### **CLOSED_RG22.1.6** ObjectSolidFEM: the mesh object, FEMinterface.CreateSolidFEM and CreateSolidTetrahedraFromFEM

Mass and Jacobian into a fixed pattern, superelement interface, nodal outputs, its tasks; performance model.

#3531.

CLOSED 2026-11-16 (#3531 resolved): ObjectSolidFEM, a mesh of TET4/TET10 on NodePoint nodes with the element formulas of ObjectSolidTetrahedron in SolidTetrahedronKernel.h: forces, analytic Jacobian and mass as element triplets, M q_tt without forming M, one task per elementsPerTask elements, the superelement interface, strains and stresses averaged at the mesh nodes, MarkerBodyMass and LoadMassProportional; FEMinterface.CreateSolidFEM, GetSolidElements, CreateTetrahedralBlockMesh, exudyn.FEM.CreateSolidTetrahedraFromFEM; the elements compute with the nodal displacements. solidFEMTest.py (tests 2, 3, 7: equal to the single elements, Abaqus matrices to 1e-15, eigenfrequencies 1e-12, threads), solidFEMCantilever.py (test 6: 0.55 % against ObjectBeamGeometricallyExact), perfSolidFEM.py (residuals 5.8 times faster on 8 threads). The fixed pattern of the Jacobian left until a measurement needs it. [log](exudynRevisionLog2026c.md#rg22-1-6)

#### **CLOSED_RG22.1.7** The symbolic user law in the elements

#3522. The user law of the solid elements as material MaterialSolidUser (materials.md M14), the former RG22.3.3. Three proposals and the maintainer's decisions (2026-11-22 to 2026-11-24): the stress function only, stressUserFunction(mbs, t, itemNumber, X, E, E_t, h0, h, parameters) returning [S, h1], no user data per element (named variables instead), the step size by the recordable mbs.systemData.GetTime, the temperature by the point context of GetObjectOutputBody, a postNewtonUserFunction for switches. [design and decisions](exudynRevisionLog2026c.md#rg22-1-7-design)

CLOSED 2026-11-24: sub-steps .1-.5 (#3688-#3692): MaterialSolidUser with the stress function, symbolic and Python, the two tangents, the time and the integration point in the recording, the history and HistoryLocal, the postNewtonUserFunction, the piezo test model and the manual section Material laws.

##### **CLOSED_RG22.1.7.1** MaterialSolidUser: the stress function, symbolic and Python, the two tangents, no history

#3688. stressUserFunction(mbs, t, itemNumber, X, E, E_t, h0, h, parameters) -> S; dS/dE and dS/dE_t by esym.Jacobian, central differences for a Python law; against Neo-Hooke and MooneyRivlin to round-off, Kelvin-Voigt against the damping of the material.

CLOSED 2026-11-24 (#3688 resolved): MaterialSolidUser with stressUserFunction and userParameters, the user function of a material type through the generators (symbolic set, userFunctionArgsDict, Protocol, page); C++ CMaterial with a shared MaterialUserLaw, MaterialSolid::UserStress with the tangents of the recording (EvaluateJacobianAdd) or by central differences; in the kernel the strain rate B q_t, B^T D_t B by the velocities and B^T D_t B(F_t) by the positions, thermal expansion as for the built-in laws; damping.beta, viscoelasticity, plasticity and meanDilatation refused, StressLocal at E_t = 0, no PotentialEnergy; a Python law in the main thread. materialSolidUserTest.py: Neo-Hooke, Mooney-Rivlin, Hooke and Kelvin-Voigt as user laws against the built-in materials to round-off (1e-15), symbolic, in two threads and Python; the Jacobian against the numerical one. [log](exudynRevisionLog2026c.md#rg22-1-7-1)

##### **CLOSED_RG22.1.7.2** The recordable mbs.systemData.GetTime and the point context of GetObjectOutputBody

#3689. dt = t - mbs.systemData.GetTime(StartOfStep) in a recording; GetObjectOutputBody(itemNumber, Temperature|Position|Displacement|Velocity, X) of the current point, answered by the element; a thermal user law against the built-in thermal expansion.

CLOSED 2026-11-24 (#3689 resolved): ExpressionContextReal, a leaf reading the thread_local context of the evaluation - the MainSystem for mbs.systemData.GetTime(configurationType), the 10 values of the integration point for mbs.GetObjectOutputBody(itemNumber, Temperature|Position|Displacement|Velocity, X) in a MaterialSolidUser recording; the recordings stay in the threads. Tests: the step size by a load in symbolicItemOutputTest.py, the thermal Neo-Hooke of the point temperature against the built-in thermal expansion in materialSolidUserTest.py (2.7e-15, 1 and 2 threads). [log](exudynRevisionLog2026c.md#rg22-1-7-2)

##### **CLOSED_RG22.1.7.3** MaterialSolidUser: the history h0, h, the output HistoryLocal

#3690. numberOfHistoryVariables, the data node per element; J2 with linear hardening against LawPlasticityJ2, Maxwell against LawViscoelasticMaxwell.

CLOSED 2026-11-24 (#3690 resolved): numberOfHistoryVariables, h0 of the start of the step and h as stored now, [S, h1] returned, the data nodes as for J2; the stresses as fields of the points; OutputVariableType.HistoryLocal at local positions and mesh nodes. materialSolidUserHistoryTest.py: J2 against LawPlasticityJ2 6e-16, its history against StrainPlasticLocal 9e-14, a Maxwell branch with the step from GetTime against LawViscoelasticMaxwell exactly. Fixed: GetTime in the derivative of a recording. Found: #3705 (RG4.49). [log](exudynRevisionLog2026c.md#rg22-1-7-3)

##### **CLOSED_RG22.1.7.4** MaterialSolidUser: the postNewtonUserFunction

#3691. per integration point, as ObjectGenericDAE; a stick/slip (Prandtl element) hysteresis.

CLOSED 2026-11-24 (#3691 resolved): postNewtonUserFunction of MaterialSolidUser per integration point after a converged Newton solve, [error, step size, new history], the discontinuous iteration; materialSolidUserPostNewtonTest.py: a 3D Prandtl element switched between stick and slip against LawPlasticityJ2 under a cyclic load, 2e-14, symbolic and Python, 2 threads. [log](exudynRevisionLog2026c.md#rg22-1-7-4)

##### **CLOSED_RG22.1.7.5** The piezo test model and the documentation of the user laws

#3692. solidPiezoPatchTest.py against the patch-actuator formula; a manual section with law examples.

CLOSED 2026-11-24 (#3692 resolved): solidPiezoPatchTest.py, a PZT patch with electrodes near the clamping of a steel strip, the voltage as eigenstress, the charge density as history: against initialStress 3e-14, against the bimetal beam theory 3.7%; the manual section Material laws of symbolicUserFunctions.md. [log](exudynRevisionLog2026c.md#rg22-1-7-5)

#### **CLOSED_RG22.1.8** History data: J2 plasticity, generalized Maxwell

With RG22.3.4; data coordinates read at the start of the step, written in PostNewtonStepBody.

CLOSED 2026-11-17: RG22.1.8.1-RG22.1.8.3; the batched path of D19 waits for a batched element evaluation.

##### **CLOSED_RG22.1.8.1** J2 plasticity of ObjectSolidTetrahedron, the history in a data node

#3545. LawPlasticityJ2 (yieldStress, hardeningModulus) in the group plasticity, MaterialSolidBasic only (D17 of materials.md: the object refuses other combinations); 7 values per integration point, Ep in Voigt form with engineering shear and the equivalent plastic strain; dataNodeNumber of the element, a NodeGenericData of nPoints x 7; radial return with the consistent tangent in the residual from the start-of-step history, PostNewtonStepBody writes it. Test: uniaxial loading and unloading against the analytic curve; a step reduction gives the same history.

CLOSED 2026-11-17 (#3545): LawPlasticityJ2, ReturnMappingJ2 with the consistent tangent, dataNodeNumber and PostNewtonStepBody of ObjectSolidTetrahedron; solidPlasticityJ2Test.py exact in uniaxial stress. [log](exudynRevisionLog2026c.md#rg22-1-8-1)

##### **CLOSED_RG22.1.8.2** J2 plasticity of ObjectSolidFEM: dataNodeNumbers, CreateSolidFEM creates the data nodes

#3550. After RG22.1.8.1; the batched path for consecutive data nodes (D19).

CLOSED 2026-11-17 (#3550): dataNodeNumbers of ObjectSolidFEM, one NodeGenericData per element after the mesh nodes, PostNewtonStepBody of all elements; CreateSolidFEM adds the data nodes; the stress outputs of both objects with the plastic strain; a rejected step leaves no history (solidFEMPlasticityTest.py). Not done: the batched path and requireContiguous (D19) - no batched element evaluation exists yet. [log](exudynRevisionLog2026c.md#rg22-1-8-2)

##### **CLOSED_RG22.1.8.3** Generalized Maxwell viscoelasticity (LawViscoelasticMaxwell)

#3551. 6 values per branch and point, the recursive update of the internal stresses.

CLOSED 2026-11-17 (#3551): LawViscoelasticMaxwell (shearModuli, relaxationTimes) in the group viscoelasticity, branches on the deviator of the strain parallel to any solid law, backward Euler over the step with the consistent tangent, 6 history values per branch and point in the data nodes of both objects; solidViscoelasticMaxwellTest.py: relaxation exact to the backward Euler solution, energy, Jacobian. [log](exudynRevisionLog2026c.md#rg22-1-8-3)

#### **CLOSED_RG22.1.9** Prescribed temperature, initial stress

With RG22.3.2.

CLOSED 2026-11-18 with RG22.1.9.2.

##### **CLOSED_RG22.1.9.1** Prescribed nodal temperatures with the thermal expansion of the material

#3533.

CLOSED 2026-11-16 (#3533 resolved): the parameter temperature of ObjectSolidTetrahedron and ObjectSolidFEM, interpolated at the integration points; F = theta Fe with theta = 1 + alpha_T (T - T0) of LawThermalExpansion, S = theta S(Fe), D = D(Fe)/theta, energy theta^3 psi(Fe); linearKinematics subtracts the thermal strain; solidThermalExpansionTest.py (test 9 of the note): free expansion 3e-16, clamped stress in closed form 1e-15, a bar bent without stress, Jacobians 1e-10. [log](exudynRevisionLog2026c.md#rg22-3-2)

##### **CLOSED_RG22.1.9.2** Initial stress and a stress-free configuration different from the mesh

nonlinearTetrahedra.md section 6.3: an initial stress S0 or a deformation F0 per integration point.

Evaluation 2026-11-18 in nonlinearTetrahedra.md section 6.3 (S0 rather than F0, one stored form per integration point, Python helpers instead of user functions during the simulation, not through markers, the centrifugal field as an issue of its own); waits for the maintainer's decision.

CLOSED 2026-11-18 (#3597): initialStress of ObjectSolidFEM (rows of 6 per integration point) and ObjectSolidTetrahedron (6 per point), added after the law and in the trial stress of J2, in the energy and the outputs; mbs.GetObjectOutputIntegrationPoints (CObjectBody::GetOutputVariableIntegrationPoints); exudyn.FEM.InitialStressFromFunction; CreateSolidTetrahedraFromFEM passes the rows of its element. solidInitialStressTest.py: free cube relaxes to -D0^-1 S0 (1e-16), energy -1/2 S0 D0^-1 S0; clamped bar sigma = 2: omega^2 rises by 0.24627 against 0.24605 of the Rayleigh quotient, numerical Jacobian the same to 7e-6; open ring: hoop strain -sigma/E, radius +nu sigma/E (0.5 percent); J2 yields at (yieldStress - S0)/E.

#### **CLOSED_RG22.1.10** Mean dilatation for TET10 (near-incompressible)

nonlinearTetrahedra.md section 6.4.

CLOSED 2026-11-17 (#3544): meanDilatation of ObjectSolidTetrahedron and ObjectSolidFEM, Mooney-Rivlin, analytic Jacobian; a coarse TET10 mesh too soft, converging from above; solidMeanDilatationTest.py. [log](exudynRevisionLog2026c.md#rg5-9-13)

#### **CLOSED_RG22.1.11** Surface pressure on ObjectSolidTetrahedron: pressureFaces, pressures, followerPressure, an analytic load stiffness

D8: one marker for both reserved surface types, one face integration for mesh, element and plate.

Maintainer 2026-11-17: a good concept first; it could also be done with the tetrahedral objects directly (a surface load of ObjectSolidFEM and ObjectSolidTetrahedron instead of a marker and a load item).

Concept 2026-11-17 in nonlinearTetrahedra.md section 6.6 (now docs/dev/internals/solidTetrahedra.md section 5): (A) marker and load items need a new interface for an analytic load Jacobian and run serially; (B) the faces and pressures as parameters of ObjectSolidFEM and ObjectSolidTetrahedron (pressureFaces, pressures, followerPressure), computed in the element tasks with the analytic follower stiffness - recommended; open for the maintainer: the names, the static load factor.

Maintainer 2026-11-17: (B), first for ObjectSolidTetrahedron, with the parameters pressureFaces, pressures, followerPressure, scaled by the load factor of the static solver; a single tetrahedron with a pressure may be inactive as an element (no stiffness or mass of its own) while ObjectSolidFEM computes the mesh, the tetrahedra giving the access to the coordinates. Not MarkerBodySurface: the name does not fit the mesh objects and the superelements (a MarkerSuperElementSurface would mean something else). Surface loads of plates and beams not now: follower forces at integration points on the surface may already do it (checked in this step).

CLOSED 2026-11-17 (#3559): pressureFaces, pressures, followerPressure of ObjectSolidTetrahedron with the analytic follower stiffness, the load factor through CSystemData::GetLoadFactor, inactive elements carrying only the pressure on an ObjectSolidFEM; solidPressureTest.py. Plates and beams: follower forces at the integration points already work (checked, no step). [log](exudynRevisionLog2026c.md#rg22-1-11)

#### **CLOSED_RG22.1.12** The Jacobian of a load on a superelement marker by the coordinates of its mesh nodes only

#3532, found in RG22.1.6: JacobianODE2Loads differentiates a load on MarkerSuperElementPosition/Rigid by all coordinates of the object, a dense block of n x n with n load evaluations; 0.29 s instead of 6 ms per Jacobian of a mesh of 3075 coordinates. Also ObjectGenericODE2 and the FFRF objects.

CLOSED 2026-11-17 (#3532): CObjectSuperElement::GetMeshNodesLocalODE2Coordinates; JacobianODE2Loads by the mesh node and frame coordinates; 573 s to 15 s for 19683 coordinates. [log](exudynRevisionLog2026c.md#rg22-1-12)

#### **CLOSED_RG22.1.13** solidFEMCantilever.py: mesh refinement, PARDISO for the static solve of fine meshes, two periods of the swing

#3534 (maintainer 2026-11-16: the static solver does not use more threads, even for more elements; a factor to refine the mesh; nothing swings in the SolutionViewer).

CLOSED 2026-11-16 (#3534): meshRefinement, PardisoMKL for the static solve from meshRefinement 2 where MKL is found (12960 TET10: 40.6 s instead of 137.8 s), EigenSparse for the dynamic run; 2 s of the swing in 2 ms steps. The static solver did use the threads; the factorization of EigenSparse is serial and takes 85-92 %. [log](exudynRevisionLog2026c.md#rg22-1-13)

#### **CLOSED_RG22.1.14** solidFEMCantilever.py: the beam in the same container, the renderer from the first solve

#3537 (maintainer 2026-11-16: the second SystemContainer of the beam cannot be shown by the renderer, a second system of the same container can; the contour settings and SC.renderer.Start() before the first static solve, so a long solve shows where the solver is; PARDISO fails in the dynamic run from meshRefinement 3 on - checked in #3538).

CLOSED 2026-11-16 (#3537): the beam is system 1 of SC, hidden by view0.scene.hideMbs during the dynamic run; renderer and contour before the static solve. [log](exudynRevisionLog2026c.md#rg20-11-2)

#### **CLOSED_RG22.1.15** An example of ObjectSolidFEM with plasticity; the solid test models show what they compute

#3569 (maintainer 2026-11-17: demos besides the tests, test models with the visualization of what they compute).

CLOSED 2026-11-18 (#3569): Examples/solidFEMPlasticClip.py, a steel clip opened by a force rising and falling in static load steps, permanently opened after the release; solidPlasticityJ2Test, solidMeanDilatationTest, coordinateConstraintForceTest show their solution when run directly. [log](exudynRevisionLog2026c.md#rg22-1-15)

#### **CLOSED_RG22.1.16** Newton with LawPlasticityJ2 at unloading and reversed yielding

#3570. Found with the clip of #3569: stagnation near 1e-6 in plastic load steps, oscillation at a release in one step, failed steps at reversed yielding in the dynamic release; force-controlled loading and unloading converges.

CLOSED 2026-11-18 (#3570): a point on the yield surface within 1e-10 counts as elastic, every step starts with the elastic tangent - the release in one static step converges (before: Newton cycling between the elastic and the elastoplastic tangent); the failing dynamic release is the initial acceleration of the released nodes, also elastic, a hint in the description; solidPlasticityJ2Test.py case (6), the clip example with the default tolerance. [log](exudynRevisionLog2026c.md#rg22-1-16)

#### **CLOSED_RG22.1.17** The equivalent strain as contour and the output StrainPlasticLocal

#3575 (maintainer 2026-11-18: a strain contour and the plastic part of the Green-Lagrange strain as output, a name such as strainPlasticLocal). Found: the contour with component -1 excludes StrainLocal and Strain (VisualizationPrimitives.h), so the mesh shows no strain contour by the norm; for 6 components the equivalent (von Mises) strain. ObjectSolidTetrahedron draws no contour colors. StrainPlasticLocal: the plastic Green-Lagrange strain in the representation of StrainLocal, at the local position of ObjectSolidTetrahedron and averaged at the mesh nodes of ObjectSolidFEM.

CLOSED 2026-11-18 (#3575): OutputVariableType StrainPlasticLocal (bit 40) of ObjectSolidTetrahedron and, averaged at the mesh nodes, ObjectSolidFEM - whose output types were summed in 32 bits, which dropped bit 40, now 64; the contour with component -1 gives sqrt(2/3 e':e') for strains of 6 components; solidPlasticityJ2Test.py case 7; solidFEMPlasticClip.py shows the equivalent plastic strain. ObjectSolidTetrahedron alone still draws no contour colors (for meshes ObjectSolidFEM). [log](exudynRevisionLog2026c.md#rg22-1-17)

#### **CLOSED_RG22.1.18** solidFEMPlasticClip.py: the plastic and the elastic clip in one system

#3577 (maintainer 2026-11-18: no second SystemContainer, which takes the renderer from the first; both clips in one system, side by side). CLOSED 2026-11-18 (#3577): AddClip(plastic, offset), one static solve; the gaps unchanged (45.79/41.56 mm plastic, 24.45/20.00 mm elastic). [log](exudynRevisionLog2026c.md#rg4-42-5)

#### **CLOSED_RG22.1.19** SC.renderer.Start() after a solve shows the current state

#3584 (maintainer 2026-11-18): solidThermalExpansionTest.py run alone showed the bar at t = 0 when the renderer started after SolveStatic; started before the solve it worked.

CLOSED 2026-11-18 (#3584): MainRenderer::Start copies the current state of the assembled systems (UpdatePostProcessData), before the window opens and also when it is suppressed; the image of the bent bar of solidThermalExpansionTest.py checked by RedrawAndGetImage; its viewer looks at the x-z plane of the bending. The window itself not checked here (no window from these runs). [log](exudynRevisionLog2026c.md#rg22-1-19)

Maintainer 2026-11-18: also the SolutionViewer of solidFEMPlasticityTest.py and others: Start attaches its container again if the renderer is not running.

#### **CLOSED_RG22.1.20** Contour colors of ObjectSolidTetrahedron

#3585 (maintainer 2026-11-18): solidPlasticityJ2Test.py shows no contour (everything 0); the single element draws its faces in one color. Checked with the image of the renderer.

CLOSED 2026-11-18 (#3585): the contour colors at the corners, the output of the element at their natural coordinates (energies excluded); the image of the cube of solidPlasticityJ2Test.py: StrainPlasticLocal 0.01818 uniform after the release. [log](exudynRevisionLog2026c.md#rg22-1-19)

#### **CLOSED_RG22.1.21** The temperature as output variable of the solid elements

#3586 (maintainer 2026-11-18: add a step and an issue). The prescribed temperature field for sensors and contour colors; whether a temperature relative to the reference temperature is needed besides the absolute one.

CLOSED 2026-11-18 (#3586, maintainer: the absolute temperature): output Temperature, without temperature the reference temperature of the material. [log](exudynRevisionLog2026c.md#rg6-33)

#### **CLOSED_RG22.1.22** The plastic strain at the nodes from the integration points

#3596 (maintainer 2026-11-18, the spots of solidFEMPlasticClip refined). Measured on 108 x 3 x 6 cells at t = 0.25: the equivalent plastic strain at the integration points is smooth - the same position in the cells varies along the arc by second differences below 3 percent of the maximum, the scatter about a fit in the radius below 3 percent - so the method is not the cause. The nodal output takes the mean of the 4 points of each element and averages the means over the elements of the node: at the inner surface 4.5e-4 to 6.9e-4 against 8.3e-4 to 1.0e-3 of the field of the points, varying with the elements around each node of the block mesh. The stresses at the nodes use the same mean of the plastic strain.

CLOSED 2026-11-18 (#3596): SolidTetrahedron::PlasticStrainAt, the linear field of the points by least squares (through the 4 points of TET10, the one value of TET4), used by the nodal outputs of ObjectSolidFEM and at the local position of ObjectSolidTetrahedron; the inner surface of the refined clip now 7.7e-4 to 8.9e-4 (before 4.5e-4 to 6.9e-4). CreateSolidTetrahedraFromFEM passes the data node, the temperatures and meanDilatation, without which a view of a plastic mesh was refused. solidPlasticStrainNodesTest.py.

#### **CLOSED_RG22.1.23** Concept: a distributed load of the reference or current position, evaluated by the bodies at their points

Maintainer 2026-11-18: a LoadDistributed whose field depends on the reference or the current position and on the density, a symbolic user function, the bodies (tetrahedra, beams, ...) choosing the points; centrifugal fields and magnetic effects as cases. The design proposal with questions and recommendations is in nonlinearTetrahedra.md section 6.7; waits for the maintainer's decision.

CLOSED 2026-11-19 (maintainer's decisions): the concept became RG22.4 (#3600) with docs/dev/design/loadDistributed.md. [log](exudynRevisionLog2026c.md#rg22-4-design)

#### **CLOSED_RG22.1.24** The stresses of plastic elements at the nodes from the stresses of the integration points

#3598 (maintainer 2026-11-19: solidFEMPlasticClip with a 2x finer mesh and 1.5x the force shows artifacts in StressLocal at higher loads, the strains and plastic strains are fine). Measured on 72 x 2 x 4 cells at the maximum force: Mises 399 MPa at nodes against 343 MPa at the integration points (yield 300 MPa), 73 nodes above 1.1 times the largest value of the points. The nodal stress is that of the strain at the node minus the fitted plastic strain (#3596): two large values whose difference is not the elastic strain of the material.

CLOSED 2026-11-19 (#3598): SolidTetrahedron::StrainOrStressAt - with plastic history the stresses at a node or local position are the linear field of the stresses of the points; the refined clip 363 MPa at nodes against 343 MPa at the points, no node above 1.1 times the points (before 399 MPa, 73 nodes). solidPlasticStrainNodesTest.py (4), (5). [log](exudynRevisionLog2026c.md#rg22-1-24)

#### **CLOSED_RG22.1.25** ObjectSolidFEM: surface pressure on faces of its elements

#3599 (maintainer 2026-11-18: do the ObjectSolidFEM surface pressure). pressureFaces as rows [element, face] - the faces of ObjectSolidTetrahedron and of the surfaces of an Abaqus input file -, pressures, followerPressure; computed with the element in its task, the face kernel of #3559 shared; FEMinterface.GetSolidElementFaces.

CLOSED 2026-11-19 (#3599): pressureFaces, pressures, followerPressure of ObjectSolidFEM in the tasks of the elements, the face kernel AddFacePressure shared with ObjectSolidTetrahedron; FEMinterface.GetSolidElementFaces; solidFEMPressureTest.py, the thick-walled cylinder 0.2 percent from Lame. [log](exudynRevisionLog2026c.md#rg22-1-25)

#### **CLOSED_RG22.1.26** perfSolidFEM.py: smaller meshes, one system per mesh on 1 and 8 threads

#3752 (maintainer 2026-11-26: the model took half of the performance run, reduce it by a factor of 6).

CLOSED 2026-11-26 (#3752): meshes of 3087 coordinates (TET4 4320, TET10 540 elements), each solved on 1 and 8 threads, 40 steps; 36 s -> 3.9 s of wall time; the mesh build of the large TET4 meshes was most of it (#3753). [log](exudynRevisionLog2026c.md#rg22-1-26)

#### **CLOSED_RG22.1.27** FEMinterface.VolumeToSurfaceElements linear in the number of elements

#3753: the surface of 24 000 TET4 takes 14 s (CreateTetrahedralBlockMesh, the mesh imports); the faces in a dictionary of their sorted nodes, the order and orientation of the triangles kept.

CLOSED 2026-11-26 (#3753): the faces counted in a dictionary by their sorted nodes, the orientation of the tetrahedra vectorized; 24000 Tet4 in 0.054 s instead of 21.4 s, the triangles equal to those before; several element lists allowed; femVolumeToSurfaceTest.py; the inward Hex8 triangles raised as #3758 (RG22.1.29). [log](exudynRevisionLog2026c.md#rg22-1-27)

#### **CLOSED_RG22.1.28** A contact switching closer to the start of a step than the minimum step size stopped the implicit solver

#3755: found in RG22.5 (flexBodyDemoPlasticCantilever.py with contactStiffness 2e7); the two spheres alone converge.

CLOSED 2026-11-26 (#3755): a step of minimumStepSize is not rejected for a recommendation below it, the post-Newton iterations switch the state there; contactSphereSphereSwitchAtStepStartTest.py; flexBodyDemoPlasticCantilever.py with contactStiffness 2e7. [log](exudynRevisionLog2026c.md#rg22-1-28)

#### **CLOSED_RG22.1.29** The surface triangles of Hex8 and Hex20 elements point outward

#3758: found in RG22.1.27; the orientation per element by the sign of its volume, as for the tetrahedra (#3528).

CLOSED 2026-11-26 (#3758): the quads of a hexahedron reversed for a positive volume, as the triangles of the tetrahedra; femVolumeToSurfaceTest.py with both orientations. [log](exudynRevisionLog2026c.md#rg22-1-29)

### **CLOSED_RG22.2** MarkerSuperElementRigid: the tangent operator in the rotation Jacobian without useAlternativeApproach

#3451, found in #3450 (RG5.4.2.1): the Jacobian of the rotation leaves out TexpSO3 with useAlternativeApproach = False, while the angular velocity applies it. Maintainer 2026-11-12: analyzed when the nonlinear tetrahedra exist (RG22.1), by comparing the fully nonlinear model with the reduced-order one; moved from RG5.4.5.

The rotation Jacobian of the marker (#3451): GetAccessFunctionSuperElement applies rotTangentCorrection (TexpSO3 of the weighted rotation) only with useAlternativeApproach (CObjectBody.cpp, CObjectFFRFreducedOrder.cpp), GetWeightedAngularVelocity whenever rotationsExponentialMap >= 2; the fix A T Rm also for the scalar weighting, in both paths of precomputeMarkerModes and in the sum over the mesh nodes of the base class together (from the removed design note superElementSparse.md, RG3.50).

2026-11-19 (maintainer: do the study, check the approach of ABAQUS): the cantilever of TET10 with an end moment on the marker reaches 0.92, 0.76, 0.61 of the elastica at 0.5, 1, pi/2 rad with the alternative approach, half of it with the standard approach at any rotation; the cause is the reference geometry, not the tangent operator. ABAQUS rotates incrementally with the current geometry; proposed: the best-fit (polar) rotation with its exact rate, of which the alternative approach is the small-rotation limit. docs/dev/design/markerSuperElementRigid.md, questions in Section 6; waits for the maintainer. [log](exudynRevisionLog2026c.md#rg22-2-study)

2026-11-20 (RG22.2.2, RG22.2.3): the tangent operator of #3451 is wrong in a different way than assumed - with the default rotationsExponentialMap = 2 the alternative approach applies TexpSO3 where the rate of exp(theta) in the frame needs its transpose, which makes the reaction moments do work and the alternative approach unstable at moderate deformation; with the transpose it is the most accurate and stable in all 40 cases of the study. The decisions of design note Section 9.4 wait for the maintainer.

CLOSED 2026-11-21: all 9 sub-steps done - rotationMode (Alternative the default with the consistent tangent operator, BestFit for superelements without a frame), the markers on the coordinates of their mesh nodes, localHT turning with the interface, the study against tetrahedra (docs/dev/design/markerSuperElementRigid.md).

#### **CLOSED_RG22.2.1** The best-fit rotation as an experimental mode useAlternativeApproach = 2, tested on beams of ObjectFFRFreducedOrder bodies against tetrahedra

#3606. Maintainer 2026-11-19 on Section 6 of markerSuperElementRigid.md: the recommendations basically accepted; first the best-fit rotation as an additional mode by a workaround (useAlternativeApproach = 2); at least two tests of its suitability - MarkerSuperElementRigid is designed for ObjectFFRFreducedOrder, large rigid body motion with small deformations, and an inappropriate formulation is unstable at moderately large deformations: two or more beam-like ObjectFFRFreducedOrder bodies connected axially (RBE3-like interfaces, HCB modes), larger bending and torsional tip loads, compared with the tetrahedra as reference, the differences and the long-term stability (100 oscillations), closed cross sections (the joints do not consider warping); a second setup, e.g. an L shape. The test becomes a test model; the maintainer runs it for the plots; then the decision.

CLOSED 2026-11-20 (#3606): useAlternativeApproach = 2, the best fit in CObjectSuperElement and ObjectFFRFreducedOrder; markerSuperElementRigidBeamTest.py (straight beam and L shape against tetrahedra); the alternative approach closer with 2 boxes, the best fit with 4, the best fit stable over 100 periods in all setups, the alternative approach fails in the L shape (design note Section 8). The decision waits for the maintainer (RG22.2). [log](exudynRevisionLog2026c.md#rg22-2-1)

#### **CLOSED_RG22.2.2** The study of the marker modes at eight levels of deformation on six setups, against tetrahedra

#3611. Maintainer 2026-11-20, after running markerSuperElementRigidBeamTest.py: a deeper evaluation - eight levels of deformation; performance, formulations and accuracy against the tetrahedra; at least five tests: a cylindrical and a flat surface, a non-rectangular flat surface, GenericJoint and a revolute joint with a torque through the interface, RBE2 and RBE3; written into markerSuperElementRigid.md with a conclusion if there is one; a fast and stable default, or a fast default switched to the stable one for large deformation.

Maintainer 2026-11-20, later: the reference of an RBE2 interface by spherical joints of its nodes to a light rigid body; investigate further, check the sensors and rotations.

CLOSED 2026-11-20 (#3611): tools/benchmarks/markerSuperElementRigidInterfaceStudy.py, design note Section 9. The reference cut like the reduced model (an uncut one measured the cut: 13 against 0.3 percent at level 0.01), the tip torque as a couple of forces (a LoadTorqueVector of constant direction pumped energy). The default tangent operator (rotationsExponentialMap = 2) makes the angular velocity of the alternative approach 2 to 74 percent off the rate of its rotation; the transposed one (3, its Jacobian now matching) is exact and runs all 40 cases, as the best fit does, while the default fails in 13; the alternative approach is the most accurate from 0.1 rad on, the best fit 2 to 4 times its error. Proposed in Section 9.4: the transposed operator as the default, the best fit for superelements without a frame; the decision waits for the maintainer. [log](exudynRevisionLog2026c.md#rg22-2-2)

#### **CLOSED_RG22.2.3** The best fit on ObjectFFRFreducedOrder from precomputed modal 3 x 3 matrices

#3612. Maintainer 2026-11-20: the best fit is much slower - is there a way to work at the reduced interface? H is linear in the modal coordinates; H_m and the Jacobian from R H_m^T at the cost of the alternative approach.

CLOSED 2026-11-20 (#3612): H_0 and H_m in SuperElementMarkerInterface, the rotation, angular velocity and Jacobian of ObjectFFRFreducedOrder from them; equal to the node sums to 1e-14, 8 to 60 times faster than them (25 to 300 nodes); markerSuperElementRigidBeamTest.py compares both. [log](exudynRevisionLog2026c.md#rg22-2-3)

#### **CLOSED_RG22.2.4** rotationMode of MarkerSuperElementRigid, the consistent tangent operator, the old parameters deprecated, the test models revised

#3613, #3451. Maintainer 2026-11-20 on design note Section 9.4: option B - Alternative the default for all bodies, BestFit recommended for the tetrahedra and superelements without a frame; the transposed tangent operator as the default (the fix of #3451); useAlternativeApproach and rotationsExponentialMap deprecated with a period, not removed; the standard approach deprecated. The test models revised to the new parameter: they show which mode is ideal for which case and what does not work; run directly with the renderer and the full setups, in the suite only simple, coarse setups without NGsolve, fast. The changed reference values are shown to the maintainer before the commit.

CLOSED 2026-11-20 (#3451, #3613): MarkerRotationMode and rotationMode (default Alternative), useAlternativeApproach forwarding and rotationsExponentialMap deprecated; the angular velocity and the Jacobian of all modes the rate of the rotation (1e-11); of the suite only the marker tests changed; markerSuperElementRigidBeamTest.py rewritten (references cut like the reduced model, RBE2 by spherical joints, a verdict per setup), markerSuperElementRigidSolidTest.py new; theoryModal.md, the item description and revisions.md; #3614, #3615 raised (RG22.2.5, RG22.2.6). [log](exudynRevisionLog2026c.md#rg22-2-4)

#### **CLOSED_RG22.2.5** MarkerSuperElementRigid/Position depend on the coordinates of their mesh nodes only

#3614. The cost is not the joint (0.05 s) but the numerical differentiation of connectors over all coordinates of the superelement (torsional spring 88 s, constraintReactionDerivative 111 s at 19074 coordinates; 1.1 s and 2.3 s with markers on the face nodes only). Decided 2026-11-21: on superelements whose mesh nodes are nodes (ObjectSolidFEM, ObjectGenericODE2, ObjectFFRF) the markers depend on the coordinates of their mesh nodes and of the reference frame; their Jacobians have these columns; the load path of #3532 becomes the general one; ObjectFFRFreducedOrder unchanged.

CLOSED 2026-11-21 (#3614): the markers take the coordinates of the frame and their mesh nodes; torsional spring 88 s -> 1.2 s, constraintReactionDerivative 111 s -> 2.0 s per Jacobian; markerSuperElementCoordinatesTest.py.

#### **CLOSED_RG22.2.6** The TET10 reference fails at large rotations: the compressive limit of Saint Venant-Kirchhoff

#3615. MaterialSolidBasic loses stability below a principal stretch of 1/sqrt(3), reached at the corner of the free clamp face (0.55 at static level 1.5); Neo-Hooke passes all cases. Decided 2026-11-21: Neo-Hooke for the references where Saint Venant-Kirchhoff fails, said in the study, or such cases skipped; the limit documented with MaterialSolidBasic. The rerun goes with RG22.2.8.

CLOSED 2026-11-21 (#3615): the study reruns a failing Saint Venant-Kirchhoff reference with Neo-Hooke, marked (NH) - the beam at levels 0.7 and 1 then runs, the tube at level 1 fails at 0.83 periods also with Neo-Hooke (buckling wall); the limit in the description of MaterialSolidBasic and in theoryModal.md. [log](exudynRevisionLog2026c.md#rg22-2-6)

#### **CLOSED_RG22.2.7** The Jacobian of constant loads on MarkerBodyMass in the static solver

#3618. A constant LoadMassProportional on ObjectSolidFEM is differentiated over all coordinates (2.0 s of 2.05 s for 6069 nodes); skipped if it does not depend on the coordinates, without much code.

CLOSED 2026-11-21 (#3618): skipped for bodies whose positions are linear in their coordinates; 6069 nodes 0.05 s instead of 2 s.

#### **CLOSED_RG22.2.8** The tip couple of the interface study and of markerSuperElementRigidBeamTest.py

#3619. The couple through the offset of MarkerSuperElementRigid does not turn with the interface (no torque on ObjectSolidFEM, a torque on the frame of ObjectFFRFreducedOrder): applied at nodes of the tip face in all models, the RBE3 cases rerun (with RG22.2.6), the design note Section 9, theoryModal.md and the test corrected, the decision of RG22.2.4 checked.

CLOSED 2026-11-21 (#3619): the couple through the translations of localHT, turning with the interface (RG22.2.9); 40 cases rerun - Alternative the closest from level 0.1, BestFit 2-4 times its error, all variants stable over 100 periods, the hinge with RBE3 at level 0.01 within 0.2 percent (2.9 before); the decision of RG22.2.4 holds; design note Section 9, theoryModal.md. [log](exudynRevisionLog2026c.md#rg22-2-8)

#### **CLOSED_RG22.2.9** MarkerSuperElementRigid: the translation of localHT turns with the interface, offset deprecated

#3621. Decided 2026-11-21: localHT the frame of the marker against the interface frame, its translation turning with the interface; offset deprecated until 2031, forwarding with this meaning; before RG22.2.8, which applies the couple through localHT.

CLOSED 2026-11-21 (#3621): position + R_I t, velocity and Jacobian with it; offset deprecated until 2031; the models on localHT.

#### **CLOSED_RG22.2.10** theoryModal.md: the results of the study of the interface rotation in detail

#3630 (maintainer 2026-11-21: the added parts are short; the detailed results, mostly on the recommended ways, with numbers on what was wrong and what would not work, short descriptions of the models and joints, referring to the test models and the study; 2-4 pages, showing how larger deformations influence results with RBE2/RBE3).

CLOSED 2026-11-21 (#3630): the section with the models, the error table of the three modes for the six setups, stability, cost and what does not work, about 3 pages. [log](exudynRevisionLog2026c.md#rg22-2-10)

#### **CLOSED_RG22.2.11** theoryModal.md: Alternative recommended for ObjectFFRFreducedOrder only, as ObjectFFRF gives the marker no rotation Jacobian

#3713, found when the design note markerSuperElementRigid.md moved into internals/superElements.md.

CLOSED 2026-11-25 (#3713). [log](exudynRevisionLog2026c.md#rg3-design-notes-2026-11-25)

### **OPEN_RG22.3** Materials as items: the sixth item category, with groups by physics

#3522. Maintainer 2026-11-15 (decisions M1-M7 of docs/dev/design/materials.md): one item Material with groups by physics (mechanical.solid, .plasticity, .viscoelasticity, .damping, .beam, .plate; thermal.expansion, .conduction, .capacity; electrical, magnetic, fluid later), a group considered only if active, looked up by index with a change counter; beams and plates on BeamSection/PlateSection, FEMinterface taking a material; the hydraulic actuator not considered. First user: the solid elements of RG22.1.

[log](exudynRevisionLog2026c.md#rg22-3-plan)

2026-11-15 (maintainer: Q1-Q4): M8-M11 in materials.md - IsActive() per group by a declared rule, the dict as interface and GetMaterial(reference=True) for the C++ structure, KirchhoffMaterial as a material dict, a material index only where the mbs is known; open Q5-Q7. [log](exudynRevisionLog2026c.md#rg22-3-q1-q4)

2026-11-15 (maintainer: Q3, M9, Q7, the database): M12 the itemInterface classes as interface, one C++ class inside, not bound; M13 standard materials (RG22.3.7); open Q6, Q8. [log](exudynRevisionLog2026c.md#rg22-3-m12)

2026-11-15 (maintainer: P5, Q6, Q8): M14 material types named by their solid law (MaterialSolidBasic, ...), the other groups as their parameters (LawDampingRayleigh, ...), no general class Material; M15 KirchhoffMaterial renamed NGSolveKirchhoffMaterial, the old name kept. No open point. [log](exudynRevisionLog2026c.md#rg22-final)

#### **CLOSED_RG22.3.1** The category: MaterialIndex, the MainSystem functions, the material types MaterialSolidBasic, NeoHooke, MooneyRivlin, one C++ class CMaterial, the change counter, the generator; the group damping

materials.md section 8. Replaces the empty CMaterial/MainMaterial of 2018. Before RG22.1.4 (the element needs a material).

CLOSED 2026-11-16 (#3522 stays open for RG22.3.2-RG22.3.7): RG22.3.1.1 and RG22.3.1.2; the conversion in MainMaterial stays written by hand, the test model compares it with the generated classes.

##### **CLOSED_RG22.3.1.1** The category in C++ with the dictionary interface: CMaterial, MainMaterial, MaterialIndex, the MainSystem functions, pickling

#3522. materials.md section 8.

CLOSED 2026-11-16 (#3522, a sub-step): CMaterial and MainMaterial by hand for SolidBasic, SolidNeoHooke, SolidMooneyRivlin with the density and the Rayleigh damping, MaterialIndex, AddMaterial, GetMaterial, ModifyMaterial, Get/SetMaterialParameter by a path, GetMaterialDefaults, GetMaterialNumber, DeleteMaterial, NumberOfMaterials, pickling; materialItemsTest.py. [log](exudynRevisionLog2026c.md#rg22-3-1-1)

##### **CLOSED_RG22.3.1.2** The generated Python classes of the material types and laws, the reference pages; the generator for a category without generated C++

#3522. definitions/itemDefsMaterials.py (MaterialSolidBasic, MaterialSolidNeoHooke, MaterialSolidMooneyRivlin, LawDampingRayleigh), the category in the generator lists, itemHeaderEmitter skipping the C++ of materials, the kind page in itemKindDefinitions.py.

CLOSED 2026-11-16 (#3522, a sub-step): definitions/itemDefsMaterials.py with MaterialDefinition and MaterialParameter, tools/generators/materialEmitter.py - the classes MaterialSolidBasic, MaterialSolidNeoHooke, MaterialSolidMooneyRivlin, LawDampingRayleigh in exudyn.itemInterface and a page each, the kind Materials in itemKindDefinitions.py; the C++ emitters do not read the file; materialItemsTest.py compares the classes with the C++ defaults. [log](exudynRevisionLog2026c.md#rg22-3-1-2)

#### **CLOSED_RG22.3.2** thermalExpansion, later thermalConduction and thermalCapacity

With RG22.1.9 (prescribed temperature).

CLOSED 2026-11-16 (#3522 stays open for RG22.3.3-RG22.3.8): the group thermalExpansion, LawThermalExpansion (coefficient, referenceTemperature), active if the coefficient is not zero, in CMaterial and MainMaterial; used by the solid elements through their nodal temperatures (RG22.1.9.1, #3533). thermalConduction and thermalCapacity moved to RG22.3.8 with the heat equation. [log](exudynRevisionLog2026c.md#rg22-3-2)

#### **CLOSED_RG22.3.3** The symbolic user law SolidUser and the Python law for experiments

Merged into RG22.1.7 (maintainer 2026-11-22): MaterialSolidUser is the user law of the elements, one step for both.

#### **CLOSED_RG22.3.4** plasticity (J2) and viscoelasticity (Maxwell)

With RG22.1.8 (history variables).

CLOSED 2026-11-17 with RG22.1.8: LawPlasticityJ2 (#3545, #3550), LawViscoelasticMaxwell (#3551).

#### **CLOSED_RG22.3.5** The sections: BeamSection, BeamSectionGeometry and PlateSection as bound classes, sectionData in the item classes of the cables, 2D beams and the plate, the beam generators; exudyn.materials with the section helpers

materials.md section 5, revised 2026-11-25 by the maintainer's points (the classes bound like pybindDataStructures.py, the scalars of the 2D beams kept and filled from a section in the item classes, the generators taking a section, the plate the same); open questions R1-R5 in materials.md section 10. Independent of the tetrahedra.

[log](exudynRevisionLog2026c.md#rg22-3-sections)

Maintainer 2026-11-25: R1 the section groups of the material dropped, R2 a section and a scalar parameter together refused, R3 a tube geometry, R4 no damping factor (the damping matrix), R5 = D5 (materials.md section 10). Sub-steps .1-.4.

##### **CLOSED_RG22.3.5.1** BeamSection, BeamSectionGeometry and PlateSection as bound C++ classes with a page of the Python-C++ interface; the tube geometry

materials.md section 5 (R3). 2026-11-25: the tube (#3735, [log](exudynRevisionLog2026c.md#rg22-3-5-1-tube)); the classes hand-written and bound through pybindStructuralElements.py with keyword constructors, dict, pickle and repr, PlateSection new, on the page Structural element data; the generated structures removed (#3736, [log](exudynRevisionLog2026c.md#rg22-3-5-1-classes)).

##### **CLOSED_RG22.3.5.2** sectionData in the item classes of the cables, the 2D beams and the plate: either the section or the scalar parameters

materials.md section 5 (R2). 2026-11-25 (#3737): fromSection per parameter in the definitions, sectionData in the item classes of ObjectANCFCable, ObjectANCFCable2D, ObjectALEANCFCable2D, ObjectBeamGeometricallyExact2D and ObjectANCFThinPlate; a section with a parameter, unequal entries and couplings raise. [log](exudynRevisionLog2026c.md#rg22-3-5-2)

##### **CLOSED_RG22.3.5.3** The beam generators with beamSection=, ShellMesh with a PlateSection

materials.md section 5. 2026-11-25 (#3739): beamSection and beamType in GenerateBeamElementsAlongLine and GenerateBeamElementsAlongCurve, plateSection in ShellMesh. [log](exudynRevisionLog2026c.md#rg22-3-5-3)

##### **CLOSED_RG22.3.5.4** exudyn.materials: BeamSectionFromMaterial and PlateSectionFromMaterial

materials.md section 5. 2026-11-26 (#3740): BeamSectionFromMaterial, PlateSectionFromMaterial, PlaneStressMatrix, RectangularSection, CircularSection, TubeSection. [log](exudynRevisionLog2026c.md#rg22-3-5-4)

##### **CLOSED_RG22.3.5.5** The Linux build: BeamSectionGeometry declared for the beam drawing of VisualizationItemHelpers.h (#3747)

g++ needs the declaration of a non-dependent name where the template is defined (the Linux wheels and the GitLab sanitizer job of 2026-11-26 failed, a WSL build too); all sources checked with g++ -fsyntax-only.

#### **CLOSED_RG22.3.6** FEMinterface taking a material, the old arguments defaulting to None; KirchhoffMaterial under its name in ngsolveInterface.py (D5)

materials.md section 5; independent of the tetrahedra.

2026-11-25: done with RG25.6 (FEMredesign.md section 9).

Done 2026-11-25 with RG25.6 (#3731). [log](exudynRevisionLog2026c.md#rg25-6)

#### **CLOSED_RG22.3.7** Standard materials: MaterialName, StandardMaterial with a selection of groups

materials.md section 5 (M13): density, Young's modulus and Poisson's ratio of 8 common materials; after RG22.3.1.

Maintainer 2026-11-25: also the plastics ABS, PLA, PMMA and a soft rubber, nominal values at room temperature (materials.md section 5).

#3720.

CLOSED 2026-11-25: exudyn.materials with MaterialName, standardMaterialData, StandardMaterial; test model standardMaterialsTest.py. [log](exudynRevisionLog2026c.md#rg22-3-7)

#### **OPEN_RG22.3.8** thermalConduction and thermalCapacity with the heat equation of the solid

Moved from RG22.3.2: the laws of the groups when the temperature becomes an unknown of the solid (temperature as ODE1 coordinates, materials.md section 8, from nonlinearTetrahedra.md section 6.2.2).

#### **CLOSED_RG22.3.9** The code shared by the two solid objects and the history sizes in one place

#3709, from the cleanup review when RG22.1 closed (2026-11-24): the identical functions of CObjectSolidFEM and CObjectSolidTetrahedron and their material checks into the kernel; one constant per history size, the size given to Python for CreateSolidFEM; the point count of the checks from NumberOfPoints; one face routine for SolidElementsSurface and VolumeToSurfaceElements.

Done 2026-11-24 with the theory section of the solids (maintainer: the theory in the manual, the item pages element-specific and referring to it). [log](exudynRevisionLog2026c.md#rg22-3-9)

#### **CLOSED_RG22.3.10** materialSolidUserTest fails intermittently: a reduced step restarted from the state of the rejected one

#3717, found in the suite run of RG9.19.2.

CLOSED 2026-11-25: not in the symbolic law - the built-in thermal law fails the same way; the step reduction of the implicit solver kept the algorithmic accelerations changed by the rejected step and, with modified Newton, its last Jacobian, which depends on the round-off of the threads; both reset now, 0 of 3000 threaded runs differ. [log](exudynRevisionLog2026c.md#rg22-3-10)

### **CLOSED_RG22.4** LoadDistributed: a load of a field of the position, evaluated by the body at its points

#3600. Maintainer 2026-11-19: everything as recommended in the concept of RG22.1.23, as an RG22 step with a DistributedLoadType; the rigid body with points given by the user; the Euler and Coriolis forces of a rotating frame decided later, not in the plan; the solids first; MarkerNodePosition as well, the field acting at the node only. Design: docs/dev/design/loadDistributed.md, its sub-steps in Section 8.

CLOSED 2026-11-19 (#3600): LoadDistributed with DistributedLoadType Acceleration, Centrifugal ([xA, omega]) and UserFunction (Python or symbolic, densityWeighted); on MarkerBodyMass integrated by ObjectSolidTetrahedron and ObjectSolidFEM at the points of the mass rule with the analytic Jacobian (central differences per point for a user function), on any marker with a position at the point with pointWeight (maintainer 2026-11-19: pointWeight, also MarkerBodyPosition); loadDistributedTest.py, the rotating disc 0.1 percent from the analytic solution. The parts not built are listed in loadDistributed.md section 9, since 2026-11-20 in internals/solidTetrahedra.md section 7 (the note removed, #3607). [log](exudynRevisionLog2026c.md#rg22-4)

### **CLOSED_RG22.5** FlexBodyDemo: examples of the new flexible-body features - an elasto-plastic ObjectSolidFEM cantilever with an RBE3 tip sphere hit by a sphere, a body sliding on U-shaped reduced rails, tied reduced bodies with FlexibleIE - raytraced, GIFs for the README

Maintainer 2026-11-25: the last step of RG22, examples in `python/Examples/` that show the new features of the release,
raytraced, and as animated GIFs for the root README (RG1.6):

- **Elasto-plastic cantilever**: an `ObjectSolidFEM` cantilever with J2 plasticity, a rigid sphere attached at its tip
  by `MarkerSuperElementRigid` (RBE3), hit by another sphere (`ObjectContactSphereSphere`) - the cantilever stays bent;
  the plastic strain as contour.
- **Sliding on flexible rails**: an eccentric rigid body sliding along two U-shaped `ObjectFFRFreducedOrder` rails
  (`MarkerSuperElementCurve` with `ObjectJointCurve`, or the surface contact if RG24 provides it in time).
- **Tied reduced bodies**: a body of two or more `ObjectFFRFreducedOrder` parts with the interface modes FlexibleIE,
  joined by `ObjectConnectorInterfaceSpringDamper` or `ObjectJointInterface`, a part as `ObjectSolidFEM` where it deforms nonlinearly; the Tet10 meshes
  with their quadratic surfaces.
- Each example short, runnable in a few seconds to a minute, with `SolutionViewer`; the GIFs made from the images of
  the renderer (`SaveImage` frames, joined with Pillow, which the dev environment has) at the size of the README images.

CLOSED 2026-11-26 (#3754): flexBodyDemoPlasticCantilever.py, flexBodyDemoSlidingRails.py (ObjectJointCurve on MarkerSuperElementCurve), flexBodyDemoTiedBodies.py (ObjectJointInterface, FlexibleIE, a rubber ObjectSolidFEM end), each 2-40 s with SolutionViewer; raytraced GIFs in docs/demo/screenshots for RG1.6; the stiff sphere contact on the solid raised as #3755 (RG22.1.28). [log](exudynRevisionLog2026c.md#rg22-5)

## **OPEN_RG23** Markers for 3D curves: rigid and flexible curves, sliding joints, curve contact

Maintainer 2026-11-21: markers for 3D curves on rigid bodies, beams, ObjectFFRFreducedOrder and tetrahedra, like MarkerBodyBeamShape, with one concept for all; cubic or quintic geometry with position and rotation fields and the continuity of tangents and rotations (a roller coaster); exact circles and helices by screw motions as an option; used for sliding joints, rigid curves, contact and curve-curve contact (at least with cylinders); a debug recording of the failures of local Newton iterations. The single contact items are the simple versions of what goes into the future contact module: efficient in their basic computation, without search trees or tuned parallelism. Continues RG9.7 (#2980) for curves. Design: docs/dev/design/curveMarkers.md; for 1.14.

Maintainer 2026-11-22: one marker over the chain of elements accepted; the segment never switches inside the Newton iterations. The beam and mesh markers (RG23.5, RG23.6) must also fit the future contact module (futureContactModule.md): the same curve and coordinate-subset interface, so that the module can take the curves of the markers without a second representation. MarkerBodyBeamShape and the 2D cable markers are evaluated once the new markers work (RG23.10, RG23.11).

2026-11-26 (RG1.5.3): what is built is in docs/dev/internals/curves.md; docs/dev/design/curveMarkers.md keeps only the open items for group 17 of the plan 1.15.

### **CLOSED_RG23.1** Evaluate the curve markers: the concept, the geometry and continuity, the users, the literature

CLOSED 2026-11-21 (#3622): docs/dev/design/curveMarkers.md - a curve as reference geometry plus a field linear in the body coordinates (rigid, ANCF cable, FFRF modes, embedded points of meshes), polynomial segments in Bernstein form and screw segments, a director frame (C1 for a point on the curve, C2 for a continuous angular velocity of a frame on it, C3 for its acceleration; the Frenet frame one order more and undefined at inflections), boxes from the control points for any degree, the closest point by roots or a guarded local Newton, the coordinate subset of the active segment; the recording of local iterations in exu.special.diagnostics; questions in section 6 wait for the maintainer.

[log](exudynRevisionLog2026c.md#rg23-1)

Reopened 2026-11-21 (maintainer): the concept and the bounding boxes agreed; the sub-steps removed - the design note converges first, the steps are added when it is known that they will be made, and the proposals stay in the note. Open in the evaluation: the continuity on ANCF elements and meshes (which may stiffen the curve; independent higher-order terms?), the marker kinds (rigid bodies, superelements and meshes, beams and plates), exu.diagnostics instead of exu.special.diagnostics, also for other counters, the higher-order screw splines as a later addition without a restart (possibly rigid bodies only, separate markers), the literature to build on. Decided: the frame of the tangent and a director (no Frenet frame); the screw splines later.

#3629: the note revised 2026-11-21 - sections 3.1 (what to build on), 4.5 (three marker kinds), 4.6 (continuity on flexible carriers: quintic corrections on beams, displacement B-splines on meshes, no stiffening), 5 (exu.diagnostics with the counters), 6 (proposed steps); open questions in section 6.

Maintainer 2026-11-22: the three marker kinds with their names; the displacement B-spline on flexible carriers, its cost against the quintic correction explained in section 4.6 (a quasi-interpolant for O(h^4), 5 elements per segment for C2); ObjectANCFBeam later, after a cubic extension of the element; the diagnostics moved to RG9.17. Open: a beam marker per element or one over the chain with the coordinate subset of the segment (section 4.5).

CLOSED 2026-11-22: the note has converged - one beam curve marker over the chain of elements with the coordinate subset of the active segment; the segment never switches during the Newton iterations: the marker is stateless, the user keeps the segment in its data node and switches it in PostNewtonStep with UpdateLTGLists (section 4.5). The proposals are RG23.2 to RG23.9.

### **CLOSED_RG23.2** The curve class: polynomial and screw segments, the director frame, boxes, the closest point

curveMarkers.md sections 4.1 to 4.3. In C++: polynomial segments in Bernstein form (cubic and quintic) and screw segments, evaluated by segment index and parameter, also beyond the segment ends; position, director frame and their derivatives by s up to the third; the boxes from the control points (and the cylinder of a screw); the closest point of a point by polynomial roots (planar) and by a guarded local Newton (step limit, clamping, the Hessian checked, the sampling fallback); the switching helper of the active segment with hysteresis (section 4.5). In Python: the constructors - C2 cubic and quintic splines through points, Hermite data, screws (lines, arcs, helices), quintic transitions, the rotation-minimizing director by double reflection with an end twist. Tests: cUtilities (derivatives against differences, continuity at the joints of segments, the box contains the segment, the closest point against sampling) and a pytest of the constructors (a circle and a helix against the exact curve, the C2 of a spline).

#3646. CLOSED 2026-11-22: EGeometry::Curve (GeometryCurve.h) bound as exudyn.cUtilities.Curve, the constructors in exudyn.curves; the closest point by the guarded Newton with the fallback by sampling for all segments (no polynomial roots); test model curvesTest.py. [log](exudynRevisionLog2026c.md#rg23-2)

### **CLOSED_RG23.3** MarkerRigidCurve: a rigid curve on any rigid marker

curveMarkers.md section 4.5; maintainer 2026-11-22: the rigid curve sits on any rigid marker (markerNumber) instead of switches for bodies, nodes and kinematic trees. The marker interface for a varying s, the segment given by the user: position, frame and their derivatives by s, the velocities, the Jacobians and the derivative of the Jacobian, all from the underlying marker; its objects and coordinate subset; the check at assembly (only rigid marker types underneath, no curve marker); the drawing of the curve. Test models: a rigid curve on a rotating rigid body, on a node (NodeRigidBodyEP with a mass) and on a link of ObjectKinematicTree, the marker outputs against the curve transformed by hand.

Design (2026-11-22, proposal for the maintainer, on the curve class of RG23.2):
- **Item**: `MarkerRigidCurve(markerNumber, segments)`; `segments` a matrix (NumpyMatrix), the format of `exudyn.cUtilities.Curve` written by `exudyn.curves`, in the frame of the marker `markerNumber`; visualization: `show`, `pointsPerSegment` (16), `color`. The C++ marker holds one `EGeometry::Curve`, built in `ParametersHaveChanged`; data that the curve refuses raises at the creation.
- **Type**: a new bit `Marker::Curve` (bit 22 is free) and no `Position`/`Orientation`, so that the connectors and loads of a point refuse it with their usual message; the users of curves (RG23.4, RG23.7) request `Curve`. The objects, nodes and coordinates (`GetObjectNumber`, `GetNumberOfObjects`, `GetNodeNumber`, `GetODE2CoordinateSubset`, `GetDimension`) are those of the marker underneath.
- **The interface for a varying s** - a new virtual function of `CMarker`, implemented by the curve markers only: `ComputeCurveData(cSystemData, segment, s, computeJacobian, CurveMarkerData& data)` with, all global: the position $\mathbf{r} = \mathbf{p} + \mathbf{A} \mathbf{r}_{loc}(s)$ and $\mathbf{r}', \mathbf{r}'', \mathbf{r}'''$ ($\mathbf{A}$ times the local ones), the frame $\mathbf{A} \mathbf{R}(s)$, the curvature vector and its derivative, the velocity of the curve point at fixed $s$, $\mathbf{v} + \boldsymbol{\omega} \times \mathbf{A} \mathbf{r}_{loc}$, and the angular velocity; with `computeJacobian` the position Jacobian at fixed $s$, $\mathbf{J}_p - \widetilde{\mathbf{A} \mathbf{r}_{loc}}\, \mathbf{J}_\omega$, the rotation Jacobian $\mathbf{J}_\omega$, and their derivatives by $s$ ($-\widetilde{\mathbf{r}'}\, \mathbf{J}_\omega$ and 0). The user adds $\mathbf{r}' \dot s$ to the velocity of its point. All from `ComputeMarkerData` of the marker underneath, so bodies, nodes, kinematic-tree links and superelement frames need nothing of their own. The derivative of the Jacobian ($\partial (\mathbf{J}^T \mathbf{f}) / \partial \mathbf{q}$, for the Newton Jacobian of a joint) from `ComputeMarkerDataJacobianDerivative` of the marker underneath plus the term of the offset, as `MarkerBodyRigid` with a local position - where the marker underneath has it (`JacobianDerivativeAvailable`), else the user takes the numerical Jacobian.
- **Assembly check**: the marker underneath exists, provides `Position` and `Orientation`, and is no curve marker.
- **From Python** (decision needed): a function of MainSystem, `mbs.GetMarkerCurveOutput(markerNumber, s, segment=-1, configuration=Current)`, returns the dict of `CurveMarkerData` (segment -1: the segment that contains s); for the tests (the marker against the curve transformed by hand) and for users who evaluate a curve on a moving body. Alternative: only through the users of RG23.4.
- **Drawing**: `pointsPerSegment` points per segment as a polyline in the frame of the marker underneath (configuration Visualization), with the frames at the ends of the segments when `markers.showNumbers` is set.
- **Tests**: as above; plus the Jacobians against numerical differences of the position and of the rotation, and the derivatives by s against differences.

Maintainer 2026-11-22: mbs.GetMarkerCurveOutput accepted as proposed. CLOSED 2026-11-22 (#3647): MarkerRigidCurve, Marker::Curve, ComputeCurveData and CurveMarkerData, mbs.GetMarkerCurveOutput; the objects and coordinates taken by the users through markerNumber, not forwarded; the derivative of the Jacobian left to RG23.4; test model markerRigidCurveTest.py. [log](exudynRevisionLog2026c.md#rg23-3)

### **CLOSED_RG23.4** ObjectJointCurve: a point or a frame of a body on a curve marker

curveMarkers.md section 4.4. CLOSED 2026-11-23: ObjectJointCurve with the formulation of ObjectJointSliding (s an algebraic coordinate, the active segment switched in PostNewtonStep), the reaction forces of the constraints only, lockable rotations, axial force, twist and a prescribed s (RG23.4.1, RG23.4.2; #3650, #3653); maintainer 2026-11-23: the variant with s as ODE2 coordinate not yet.

#### **CLOSED_RG23.4.1** ObjectJointCurve: the joint on the curve marker, the formulation of ObjectJointSliding with the reaction forces of the constraints only

#3650: the curve parameter as change in the step (algebraic) plus the start-of-step value of the data node, the segment switched in PostNewtonStep, locked rotations about the curve frame, analytic Jacobians; the curve marker gives its carrier's coordinates to the connector. Test model jointCurveTest.py, also against ObjectJointSliding on fixed ANCF cables (equal to 9e-12). For the maintainer's decision: the formulation, and whether ObjectJointSliding gets the same correction of its reaction forces. [log](exudynRevisionLog2026c.md#rg23-4)

#### **CLOSED_RG23.4.2** ObjectJointCurve: closed tracks of C1, C2 and C3 with the jumps measured, a prescribed curve parameter, the screw option, the roller-coaster example

#3653. CLOSED 2026-11-23: the twist, curveCoordinateUserFunction; the equation of s is no constraint for the solver (initial accelerations, checks; also the sliding joints); jointCurveTracksTest.py (C1, C2, C4), jointCurveTest.py (f), (g); example rollerCoaster.py. [log](exudynRevisionLog2026c.md#rg23-4-2)

### **CLOSED_RG23.5** MarkerBeamCurve on ObjectANCFCable: the displacement B-spline over the chain of elements

curveMarkers.md sections 4.5 and 4.6. One marker over the chain of elements, the coordinate subset of the active segment (the nodes of its B-spline), the quasi-interpolant, clamped and periodic knots, an offset in the cross-section; ObjectJointCurve on it. Test models: against ObjectJointSliding on a cable, the C2 measured at the element boundaries, a closed cable (a belt). ObjectANCFBeam after a cubic extension of the element; plates later.

The interface fits the future contact module (maintainer 2026-11-22): the curve, the segment subsets and the boxes are readable from the marker, so that a contact search can take them over.

CLOSED 2026-11-24: MarkerBeamCurve on the cables, ObjectANCFBeam with 2 and 3 nodes and the geometrically exact beam (RG23.12).

#### **CLOSED_RG23.5.1** MarkerBeamCurve on ObjectANCFCable and ObjectANCFCable2D: the quasi-interpolating cubic B-spline of the nodes, open and closed, the coordinates by segment

#3651: equal element lengths, the ends extrapolated linearly, the frame from a global director; the coordinates of a user change with the segment (GetCurveODE2Coordinates, GetCurveSegment, UpdateLTGLists). Test model markerBeamCurveTest.py: C2 to 6e-14, the Jacobians, against ObjectJointSliding on a flexible cantilever, a closed ring. [log](exudynRevisionLog2026c.md#rg23-5)

#### **CLOSED_RG23.5.2** MarkerBeamCurve: unequal elements, the end elements continued with their slopes, an exact reference curve, locked rotations on it (the curvature Jacobian)

#3654. CLOSED 2026-11-23: knots at the nodes with the quasi-interpolant for unequal spacing (EGeometry::Curve::BSplineSegmentWeights), the end elements continued by their Hermite polynomials, referenceSegments, CurveMarkerData::curvatureJacobian; markerBeamCurveTest.py (d), (e), (f). [log](exudynRevisionLog2026c.md#rg23-5-2)

#### **CLOSED_RG23.5.3** ObjectANCFBeam with 2 or 3 nodes, a quadratic axis; MarkerBeamCurve on it; plates later

From RG23.5.2: the axis of ObjectANCFBeam is linear in the element, so a curve over its nodes lies off the axis by the sagitta of each element ($h^2/(8R)$). Maintainer 2026-11-23: a third node, as ObjectBeamGeometricallyExact2D has 2 or 3 nodes; the evaluation and the decisions before the work.

**Evaluation (2026-11-23).**

- *What the third node gives.* Position and cross-section vectors quadratic (Lagrange) in the element, so the curvature, from $\mathbf{r}_y'$ and $\mathbf{r}_z'$, is linear in the element instead of constant; the tangent is continuous only inside the element (C0 across elements, as TET10). A cubic B-spline over all nodes, the middle nodes included, then lies off the element axis by $O(h^3)$ instead of $O(h^2)$ - what remains is the kink at the element ends. A cubic axis that is C1 across elements needs the axial slope $\mathbf{r}_x$ per node (NodePointSlope123, the fully parametrized ANCF beam) - another element, with known locking problems; not proposed.
- *What the marker needs.* MarkerBeamCurve builds its C2 curve from the nodal positions on any carrier (curveMarkers.md section 4.6); the element does not have to be C1. The third node makes the beam axis lie closer to that curve, and it makes the beam better by itself: bending without shear locking on coarse meshes, fewer elements for the same accuracy.
- *Effort.* CObjectANCFBeam.cpp (1240 lines) has the two nodes built in: nNodes = 2 as a constant in the definition, the coordinates as the pair q0, q1 (MapCoordinates2Nodes), the AutoDiff of the elastic forces on 18 coordinates (RG9.11.15), the precomputed mass matrix, the Jacobians, the output variables, the drawing. Further users: MarkerBodyBeamShape and ObjectJointSliding (18 coordinates, #2317), GenerateStraightBeam and the Create functions, AccessFunctionsAD.h. About two to three days with the tests; the results of the 2-node element must stay bit-identical.
- *Literature* [k]: Nachbagauer, Gruber, Gerstmayr, J. Comput. Nonlinear Dyn. 8 (2013) (the shear deformable ANCF beam of Exudyn, linear); Ebel, Matikainen, Hurskainen, Mikkola, Nonlinear Dyn. 88 (2017) (higher-order ANCF beams with a quadratic axis and cross-section deformation; their locking and integration).

**Decisions before the work** (proposals marked):

- D1: one class with 2 or 3 nodeNumbers, as ObjectBeamGeometricallyExact2D (proposed); or a class of its own.
- D2: the node order [left, middle, right] with the middle node at $x = 0$, as ObjectBeamGeometricallyExact2D (proposed).
- D3: inside, the number of nodes as a template parameter of the kernel - 18 or 27 coordinates in fixed-size vectors and in the AutoDiff, so the 2-node element keeps its speed (proposed); or a runtime size with maxima (simpler, the 2-node element slower by an AutoDiff of 27).
- D4: the integration of the 3-node element: Gauss with 2 points for the axial, shear and curvature terms (reduced, against shear and membrane locking), 3 Lobatto points for the cross-section penalty (proposed), confirmed by a locking test (thin straight and curved cantilevers); or full integration.
- D5: the reference stays straight and unstrained, as now; a curved stress-free reference (the reference curvature from the reference nodes) is a step of its own (proposed); or in this step.
- D6: MarkerBodyBeamShape and ObjectJointSliding refuse the 3-node element with a message (proposed; RG23.10 moves the 3D sliding joints to the curve markers); or they support it.
- D7: MarkerBeamCurve on ObjectANCFBeam: the curve parameters of the nodes from the reference lengths, the middle node at the half; the B-spline over all nodes; the frame from the cross-section vectors, interpolated by the same B-spline, so that the curve follows the torsion and a rail on the beam surface is an offset in the cross section (proposed); or, as on the cable, the tangent and a global director.

The plates (ObjectANCFThinPlate) later.

Decided (maintainer 2026-11-23): D1, D2, D3, D4, D6, D7 as proposed. D5: as in ObjectANCFCable2D - the reference configuration is what the reference positions of the nodes give, plus reference strains and curvatures, for simple precurved beams and simplified piezo or thermal (bi-material) effects; for the 2- and the 3-node element, later (RG23.5.3.3).

CLOSED 2026-11-24: the 3-node element, MarkerBeamCurve on it, the stress-free reference, the inertia, the drawing and the section quantities (RG23.5.3.1-RG23.5.3.6). The plates (ObjectANCFThinPlate) are not done (maintainer 2026-11-24): they were named to be considered in the design of the curve and surface markers (RG24).

##### **CLOSED_RG23.5.3.1** The 3-node ObjectANCFBeam, after D1 to D6

Shape functions, mass matrix, elastic forces with their AutoDiff Jacobian, the marker Jacobians, the output variables, the drawing; GenerateStraightBeam and the Create functions with 3 nodes; MarkerBodyBeamShape and ObjectJointSliding as D6 decides. Tests: the convergence against the 2-node element and the analytic cantilever (bending, torsion), the locking test of D4, eigenfrequencies (as ANCFBeamEigTest.py), the Jacobian against finite differences; the 2-node results unchanged.

#3663, #3664 (found with it: the mass-weighted position Jacobian integrated over [0, L], all weight on node 1).

CLOSED 2026-11-23: the kernel templated on the number of nodes; 2 nodes unchanged; ANCFBeam3NodeTest.py. [log](exudynRevisionLog2026c.md#rg23-5-3-1)

##### **CLOSED_RG23.5.3.2** MarkerBeamCurve on ObjectANCFBeam with 2 and 3 nodes, after D7

The B-spline over all nodes of the chain, the frame from the cross-section vectors, an offset in the cross section. Tests: the distance of the curve from the element axis against h (O(h^2) for 2 nodes, O(h^3) for 3), a sleeve (ObjectJointCurve with locked rotations) on a bending and twisting beam; the curve markers demo extended by it.

#3666. CLOSED 2026-11-23: with RG23.12.1, one implementation; sectionOffset; markerBeamCurveBeamsTest.py, curveMarkersDemo.py (d). [log](exudynRevisionLog2026c.md#rg23-5-3-2)

##### **CLOSED_RG23.5.3.3** ObjectANCFBeam: the stress-free reference of the reference nodes, reference strains and curvatures, for 2 and 3 nodes (D5)

As ObjectANCFCable2D: the strains measured against the reference configuration of the nodes, so that a curved reference is stress-free, and reference axial, shear, twist and curvature strains as parameters (precurved beams, simplified piezo or thermal bi-material effects). Tests: a precurved ring stress-free, a bimetal strip against the analytic curvature.

#3668. CLOSED 2026-11-23: strainIsRelativeToReference, referenceAxialShearStrain, referenceTwistCurvature; ANCFBeamReferenceStrainsTest.py. [log](exudynRevisionLog2026c.md#rg23-5-3-3)

##### **CLOSED_RG23.5.3.4** ObjectANCFBeam: the inertia of the cross section vectors from the second moments of the section

Maintainer 2026-11-23: the mass of the slopes should come from the integrals over the cross section, perhaps approximated from a rectangular or circular section by $I$ and $A$; a proposal that works in general.

Evaluation: the field $\mathbf{r} = \sum_i S_i(x)(\mathbf{r}_i + y\,\mathbf{r}_{y,i} + z\,\mathbf{r}_{z,i})$ is linear in $y$, $z$, so its kinetic energy over the section (centroid at $y = z = 0$) needs exactly $\rho A$, $\int\rho y^2 dA = J_{zz}$, $\int\rho z^2 dA = J_{yy}$ and $\int\rho y z\, dA = -J_{yz}$ - the entries of the inertia tensor BeamSection already has; the stretch of the slopes and the distortion of the section need nothing more (only a field of higher order in $y$, $z$ would). No approximation by a rectangle or circle is needed; the manual gives their values ($\rho A b^2/12$, $\rho A R^2/4$). The element computed instead $(\mathbf{S}_y + \mathbf{S}_z)^T \mathbf{W} \mathbf{J} \mathbf{W} (\mathbf{S}_y + \mathbf{S}_z)$, $\mathbf{W} = \mathrm{diag}(1/2, 1, 1)$: only $\mathbf{r}_y + \mathbf{r}_z$ had mass (rank 12 of 18), weighted by $\mathbf{J}$ in global directions - the singular mass matrix of RG23.5.3.1 was this bug.

#3665.

CLOSED 2026-11-23: the exact slope mass; the kinetic energy of rigid rotations about the three axes exact for 2 and 3 nodes in a general orientation, the free fall exact from the start. [log](exudynRevisionLog2026c.md#rg23-5-3-4)

##### **CLOSED_RG23.5.3.5** The slope vectors of the nodes drawn as a basis; showBasis for the nodes with slopes

Maintainer 2026-11-23: nodes.showNodalSlopes scales the slopes with the node size; the nodes with slopes should draw them with nodes.basisSize and the scheme of showBasis: the RGB colors of the axes, arrows or, with drawNodesAsPoint, lines. The nodes with slopes that span a frame show it with showBasis (the frame of GetRotationMatrix: the symmetric basis of the cross section slopes, the third vector normal to them). A change of the drawing, without deprecation. Applies to NodePointSlope23 (ObjectANCFBeam) and the other ANCF nodes.

#3678.

CLOSED 2026-11-24: DrawNodalSlopes, showBasis for the slope nodes with a frame; the cast of NodePointSlope12 fixed; beamSectionOutputDrawingTest.py (c). [log](exudynRevisionLog2026c.md#rg23-5-3-5)

##### **CLOSED_RG23.5.3.6** ObjectANCFBeam: the output variables StrainLocal, CurvatureLocal, ForceLocal, TorqueLocal

Maintainer 2026-11-23: ObjectANCFBeam has no local strain, curvature, force and torque outputs, as the other 3D beams have. They come from the strain measures of the element kernel, relative to the stress-free state, at the integration points of the reduced integration: constant in the 2-node element, linear through the two points of the 3-node element - the values the elastic forces use, not those of the shear-locking field at other points.

#3679.

CLOSED 2026-11-24: the section quantities at the integration points of the reduced integration; beamSectionOutputDrawingTest.py (a). [log](exudynRevisionLog2026c.md#rg23-5-3-6)

##### **CLOSED_RG23.5.3.7** ObjectANCFBeam: its own ODE2 Jacobian, exact, by nested automatic differentiation by the slopes

#3213 (deferred in RG9.11.15 until the beam was revised). CLOSED 2026-11-25: the second derivatives of each deformation by the slopes of its integration point, mapped to the coordinates; against central differences to 1e-10 for 2 and 3 nodes, damping, reference strains; flexibleBeamsFalling.py 0.5 s in 14 s instead of 23 s. [log](exudynRevisionLog2026c.md#rg23-5-3-7)

### **CLOSED_RG23.6** MarkerSuperElementCurve on FFRF bodies and meshes

curveMarkers.md sections 4.5 and 4.6. A reference curve with sample points embedded in ObjectFFRFreducedOrder, ObjectFFRF, ObjectSolidFEM and ObjectGenericODE2; the B-spline of the sample displacements; the constructors in FEMinterface (the embedding and the modes at the samples). Test model: a curve on a bending solid against the analytic deflection, the same on its reduced-order model.

As RG23.5: the interface fits the future contact module.

CLOSED 2026-11-23 with RG23.6.1-RG23.6.3.

#### **CLOSED_RG23.6.1** MarkerSuperElementCurve: samples of weighted mesh nodes, the B-spline with an optional reference curve in the body frame, FEMinterface.CurveSamples

#3655. CLOSED 2026-11-23: the samples as MarkerSuperElementPosition, the B-spline of EGeometry::Curve::BSplineSegmentWeights, the correction of the reference curve turning with the frame, the director in the body frame, the curvature Jacobian; Jacobians on all coordinates. markerSuperElementCurveTest.py (solid against the beam, reduced order, a joint on it, the Jacobians on a free body). [log](exudynRevisionLog2026c.md#rg23-6)

#### **CLOSED_RG23.6.2** MarkerSuperElementCurve: the coordinates of a segment only on meshes; tests on ObjectFFRF and ObjectGenericODE2

From RG23.6.1: the Jacobians are on all coordinates of the superelement, dense on a large mesh; the mesh nodes of the samples of a segment and the frame (curveMarkers.md section 4.5), with CurveCoordinatesDependOnSegment. ObjectFFRF and ObjectGenericODE2 are not tested yet.

#3657. CLOSED 2026-11-23: on ObjectFFRF, ObjectSolidFEM and ObjectGenericODE2 a segment has the coordinates of the frame and of the mesh nodes of its samples (InitializeMarkerCoordinates per segment), ObjectJointCurve takes them after a switch; ObjectFFRFreducedOrder keeps all. markerSuperElementCurveTest.py (e)-(g): ObjectGenericODE2 against the solid, the Jacobians on ObjectGenericODE2 and ObjectFFRF, a mass point through the segments. [log](exudynRevisionLog2026c.md#rg23-6-2)

#### **CLOSED_RG23.6.3** The solution files of the curve test models: each simulation its own, for the SolutionViewer

#3656 (maintainer 2026-11-23). CLOSED 2026-11-23: jointCurveTest, jointCurveTracksTest, markerBeamCurveTest and markerSuperElementCurveTest wrote all their systems into the default solution file, so the SolutionViewer of an earlier system loaded a later one (invalid segment, inconsistent columns, file.write switched off); each simulation writes its own file. [log](exudynRevisionLog2026c.md#rg23-6-3)

### **CLOSED_RG23.7** Tube contact: a curve with a radius against spheres and circles, and two tubes

curveMarkers.md sections 4.3 and 4.4. The contact primitives of RG9.12 (force law, impact model, user functions, drawing), a fixed number of contact points, the brute force over segment pairs filtered by the boxes, the closest point of each point by the local Newton, its failures reported through exu.diagnostics (RG9.17); two tubes with point contact at large crossing angles and line contact near parallel, blended. Test models: crossing cylinders (analytic), parallel cylinders, a wire wound on a cylinder (the non-unique case).

CLOSED 2026-11-24: the tube contacts against spheres, circles and tubes, friction, impacts, the roller coaster on wheels.

Reopened 2026-11-24 (maintainer): the analytic Jacobian of ObjectContactCircleCurve (#3698) and a floor for the falling beams (#3699).

CLOSED again 2026-11-26: the analytic Jacobian of ObjectContactCircleCurve (RG23.7.10, #3698) and the floor (RG23.7.11, #3699) done.

#### **CLOSED_RG23.7.1** ObjectContactSphereCurve: a sphere against a tube, the closest point by a local Newton iteration on the active segment

#3658. CLOSED 2026-11-23: a penalty contact of a sphere marker with a curve marker of a radius, rigid or deformable; the closest point in s by a local Newton iteration (step limited to the distance, downhill where not convex, within an open curve), on the active segment in the Newton iteration of a step and across the segments after it, switched with a hysteresis as ObjectJointCurve, failures in exudyn.diagnostics; the contact law of ContactPrimitiveForce; the curve markers get GetCurveRange. contactSphereCurveTest.py: a ball at rest on an arc, sliding and rolling on two inclined rails through the segments, resting on a clamped ANCF cable. [log](exudynRevisionLog2026c.md#rg23-7-1)

#### **CLOSED_RG23.7.2** Two tubes: point contact at large crossing angles, line contact near parallel, blended

curveMarkers.md sections 4.3 and 4.4: the closest points of two curves by a local Newton iteration in two parameters, the Hessian checked (non-unique near parallel), line contact by integration points along one curve projected on the other (Meier et al.), the switch by the angle with a blend; tests: crossing cylinders (analytic), parallel cylinders, a wire wound on a cylinder (the non-unique case).

CLOSED 2026-11-23 (#3662): ObjectContactCurveCurve, point and line contact blended by the angle, the closest points by Newton in both parameters; contactCurveCurveTest.py. Friction and a contact force user function are open. [log](exudynRevisionLog2026c.md#rg23-7-2)

#### **CLOSED_RG23.7.3** A tube against circles: wheels and rollers on a tube

The circle of a rigid marker (a wheel rim, a roller) against a tube: the closest points of a circle and a curve, two parameters, as the two tubes; with ObjectContactSphereCurve the basis of rollers on a roller-coaster track.

#3674. CLOSED 2026-11-24: ObjectContactCircleCurve, the closest points by one Newton iteration in s with the closest circle point in closed form; contactCircleCurveTest.py. [log](exudynRevisionLog2026c.md#rg23-7-3)

#### **CLOSED_RG23.7.4** Friction in ObjectContactCurveCurve; a contact force user function for both tube contacts

Maintainer 2026-11-23, after RG23.7.2. Friction in ObjectContactCurveCurve with the model of ObjectContactSphereCurve (regularized Coulomb on the relative sliding velocity of the two contact points, for the point contact and for each point of the line contact), and a contact force user function for both tube contacts, with the arguments of the force laws of the contact primitives (RG9.12). Tests: a rod sliding with friction through crossing rods against $\mu$, a rod rolling-free on parallel rods with friction stopping it, the user function reproducing the built-in law.

#3669. CLOSED 2026-11-23: the law of the primitive contacts at the point and the line contact, the data node of 7 coordinates; contactCurveCurveFrictionTest.py. [log](exudynRevisionLog2026c.md#rg23-7-4)

#### **CLOSED_RG23.7.5** Impacting beams: flexible beams hitting beams and rods through the tube contacts

Maintainer 2026-11-23. Flexible beams hitting each other and rigid tubes with ObjectContactCurveCurve on MarkerBeamCurve: a beam falling across a beam, two crossing swinging beams, a beam hitting a rod; checks of the momentum and of the energy with the restitution of the contact, the switching of the segments during the impact, the step size needed. Test models and an example.

#3671, #3670 (found with it: allocations, and the curves evaluated with Jacobians without contact). CLOSED 2026-11-23: contactBeamImpactTest.py; the example of several falling beams moved to RG23.7.7 (#3672). [log](exudynRevisionLog2026c.md#rg23-7-5)

#### **CLOSED_RG23.7.6** The roller coaster on flexible rails, their deformation visible

Maintainer 2026-11-23. The roller coaster of RG23.4.2 on flexible rails: the track as beams (ObjectANCFBeam or ObjectBeamGeometricallyExact) on supports, MarkerBeamCurve on them, the cars on ObjectJointCurve, the deformation of the rails under the cars visible (scaled if needed); as an example with the raytraced images, last of RG23.

#3673. CLOSED 2026-11-23: rollerCoasterFlexible.py. [log](exudynRevisionLog2026c.md#rg23-7-6)

#### **CLOSED_RG23.7.7** The tube contacts at impacts of flexible beams: Newton at the start of a contact, the step reductions

From RG23.7.5: impacts of flexible beams through ObjectContactCurveCurve need the adaptive step, and several contacts make it slow (log of RG23.7.5). To be analysed: the start of a contact in the Newton iteration of a beam (the active set from the data node, the penetration within the first step), the recommended step size with several contacts, a contact law with a smooth start; then the example of several falling beams.

CLOSED 2026-11-24: the stops were the recommended step size at the impacts, not Newton; useRecommendedStepSize = False documented; flexibleBeamsFalling.py. [log](exudynRevisionLog2026c.md#rg23-7-7)

#### **CLOSED_RG23.7.8** The closest points of two tubes when beams lie on each other; flexibleBeamsFalling.py until the beams rest

Maintainer 2026-11-24 (suggested after RG23.7.7): analyse the closest-point iterations of ObjectContactCurveCurve that did not converge when the beams lay on each other, then let the falling-beams example run longer.

#3683.

CLOSED 2026-11-24: all 16938 failures were the closest point at the end of a beam; the parameter at the end of its curve fixed there - no failure in the same run; flexibleBeamsFalling.py to 1.6 s with newton.relativeTolerance 1e-6 (later the beams slide off the rods, there is no floor). [log](exudynRevisionLog2026c.md#rg23-7-8)

#### **CLOSED_RG23.7.9** A car on wheels rolling on the flexible roller coaster track, with ObjectContactCircleCurve

Maintainer 2026-11-24 (suggested after RG23.7.3): a wheeled car or rollers on the flexible track of rollerCoasterFlexible.py through ObjectContactCircleCurve, instead of the joint with locked rotations.

#3684.

CLOSED 2026-11-24: the car on two bogies with running wheels and guide rollers on two rails of the flexible track, 8 s through the drop and the loop; slow (about 40 min), as the 12 contacts have numerical Jacobians. [log](exudynRevisionLog2026c.md#rg23-7-9)

2026-11-25 (maintainer: the car looked wrong): both bogies turned about the same axis, so the car could roll about it; the rear bogie fixed to the car. [log](exudynRevisionLog2026c.md#rg23-7-9-bogie)

#### **CLOSED_RG23.7.10** ObjectContactCircleCurve: an analytic Jacobian

#3698. from the closest point and its derivatives, checked against the numerical one; the time of rollerCoasterFlexible.py on wheels (about 40 min for 8 s) measured before and after.

2026-11-25: a first analytic Jacobian with the normal fixed (1.3e-3 against the numerical one at rest) let Newton stall in rollerCoasterFlexible.py on wheels at 2.6 s - not taken; the full derivative (ds/dq, the velocity derivatives of the markers) is next. [log](exudynRevisionLog2026c.md#rg23-7-10-trial)

2026-11-25 (maintainer: go ahead with the full Jacobian): the full derivative agrees to 2.7e-5 in contactCircleCurveTest.py, but in the coaster on wheels it differs by 30-80 % (rails with section offset on geometrically exact beams, the circle at an offset on an Euler-parameter body) and Newton stalls - not yet taken; next the curve terms at fixed s. [log](exudynRevisionLog2026c.md#rg23-7-10-full)

2026-11-24 (third trial): the change of the curve at fixed s added (a curve-marker function ComputeCurveJacobianDerivative); the remaining difference to the numerical Jacobian lies in the radial direction of the Euler parameters, 0^{-4}$ in their tangent space; the first second of the coaster 19 times faster, but the run still stalls at 5.36 s - not taken; next a restart file before the stall to examine the step in its own state. [log](exudynRevisionLog2026c.md#rg23-7-10-third)

2026-11-25 (maintainer: take the analytic Jacobian, the rear bogie turning with a soft roll spring): taken; in the coaster it agrees with the numerical one to 2e-6 with the Euler parameters in their tangent space. The stall at the banked turn remained with the turning bogie - the wheels and rollers of both bogies rattle in their clearance; the spectral radius 0.7 instead of 0.9 damps it: 8 s in 52 s CPU instead of 40 min. [log](exudynRevisionLog2026c.md#rg23-7-10-done)

#### **CLOSED_RG23.7.11** A floor for the tube contacts: flexible beams coming to rest on a plane

#3699. no item has a tube against a plane; a lying beam touches a plane along its length, so the closest point is not unique - the contact is a line load, integrated along the segments (penalty at Gauss points). Proposal and question before the implementation.

Maintainer 2026-11-25: the floor as a triangle or a quad, as in ObjectContactSphereTriangle - a step towards the contact module. Proposal: ObjectContactCurveTriangle, a tube (curve marker with a radius) against a triangle given by 3 points in the frame of a rigid marker (a quad as two triangles), the contact as a line load: the curve sampled at Gauss points of each segment (or of the active segments), each point with its closest point in the triangle as in ObjectContactSphereTriangle, the penalty and friction of the primitive contacts per point weighted by its length; the same geometric kernel (point-triangle) the contact module takes. Open: Gauss points per segment (proposed 4), a box of the triangle against the boxes of the segments to skip segments far away.

CLOSED 2026-11-24 (#3699 resolved): ObjectContactCurveTriangle, a tube against a triangle or a planar quad of a rigid marker, one-sided, without edges; 4 Gauss points per segment of the curve at fixed curve parameters, the law of the primitive contacts per length, the data node 3 values per point (active set), no recommended step size; the Jacobian per point (finite differences of the point force by its position and velocity, M = J - [c]x Jr), numerical on a moving face; CMarker::GetCurveSegmentRange. contactCurveTriangleTest.py: a rigid rod at rest and sliding with friction to 1e-9 and 5e-13, a geometrically exact beam at rest on the floor; flexibleBeamsFalling.py with the floor, two beams slipping off a rod onto it. No bounding boxes: points out of contact are skipped through the active set. [log](exudynRevisionLog2026c.md#rg23-7-11)

### **CLOSED_RG23.8** The documentation of the curve markers

The theory section of the manual (curves, frames, continuity, the switching of segments), the item descriptions, examples (a roller coaster, a sleeve on a beam); what remains of RG9.7 (#2980) for curves.

CLOSED 2026-11-23 (#3659, #3660). [log](exudynRevisionLog2026c.md#rg23-8)

#### **CLOSED_RG23.8.1** The manual page of the curves (theoryCurves.md), the item descriptions linked to it

#3659. Segments, frames, continuity, the three markers, the segment as a state of the user and its switching, the closest point of the contact, exudyn.diagnostics, the limits; what remains of RG9.7 (#2980) for curves.

CLOSED 2026-11-23: docs/manual/theoryCurves.md, linked from the five item pages; the diagnostics table of solver.md; RG9.7 noted. [log](exudynRevisionLog2026c.md#rg23-8)

#### **CLOSED_RG23.8.2** curveMarkersDemo.py: the curve markers in one model, with the problems they can show

#3660. A bead on a rigid wire, a sleeve on a flexible cable, a ball on a tube; the force at a jump of the curvature (C1 against C2), the error of a switching step, the diagnostics; extended by the beams of RG23.5.3 later.

CLOSED 2026-11-23: python/Examples/curveMarkersDemo.py; the C1 force rings, the switching error 7e-7 (C1) and 1.6e-9 (C2), removed by a small discontinuous tolerance. [log](exudynRevisionLog2026c.md#rg23-8)

### **CLOSED_RG23.9** Screw splines: exact screws with continuous curvature, for rigid curves (later)

curveMarkers.md section 4.2: a further segment type (De Casteljau on SE(3) with exp and log), after the polynomial and screw segments are measured; no change of the markers and joints.

Measured (2026-11-24, for the maintainer's question whether circles are approximated well enough): a closed SplineCurve through n points of a circle, the geometric curvature $|r' \times r''|/|r'|^3$ against $1/R$: quintic 7e-4 (8 points), 3.6e-5 (16), 2.1e-6 (32), 1.3e-7 (64); cubic 5.7e-2, 1.3e-2, 3.2e-3, 8.0e-4; the radius quintic 2.6e-7 at 16 points. Exact circles and helices are screw segments already, and quintic transitions make a joint of a line and an arc C2. What remains is the parameter: s of a spline is the chord length, so $|r'|$ differs from 1 by up to 6.4e-3 at 16 points (1.6e-3 at 32) - it matters only where s is read as arc length (a prescribed s, a speed along the track).

CLOSED 2026-11-24: not done - the circles are approximated well enough (maintainer 2026-11-24: omitted if so).

### **OPEN_RG23.10** Deprecate ObjectJointSliding and MarkerBodyBeamShape after the 1.14 release, replaced by ObjectJointCurve on MarkerBeamCurve

Maintainer 2026-11-22: MarkerBodyBeamShape (one element of ObjectANCFCable or ObjectANCFBeam, used by the 3D sliding joints) may stay for now, but the 3D beams shall move to the new mode. Starts with an evaluation once RG23.4 and RG23.5 work: what ObjectJointCurve on MarkerBeamCurve covers of the sliding joints (the list of markers, the ALE option, the ends of the chain), the results and the cost against the existing test models of the sliding joints, the models and examples that use MarkerBodyBeamShape; then the decision (deprecate after 1.13, keep as a thin layer, or keep) and its sub-steps.

Maintainer 2026-11-24: ObjectJointSliding (3D) came in March 2026, released with 1.11.0 (2026-08-05); the 3D beams switch to the curve markers with a short deprecation period after the 1.14 release, ObjectJointSliding and MarkerBodyBeamShape if possible a thin layer during it; the example and test scripts adapted, their results move slightly.

**Evaluation (2026-11-24).**

- *Users.* Examples ANCFslidingJoint.py and NGsolveFFRFSlidingJoint.py (cables, no locked rotations); the shared mini example of both items; test models slidingJointReactionTest.py, slidingJointRotationTest.py (cable and 2-node ObjectANCFBeam), and as reference of the new items markerBeamCurveTest.py (b), jointCurveTest.py (b); the test data (runTestSuiteRefSol, test_itemCompatibility, parameterConversionTestReference); about 600 lines of C++. `beams.GenerateSlidingJoint` and `GenerateAleSlidingJoint` build the 2D joints, not this one; there is no Create function and no 3D ALE joint.
- *What ObjectJointCurve on MarkerBeamCurve covers.* One marker for the chain instead of one per element and the offsets; cables, ObjectANCFBeam with 2 and 3 nodes, the geometrically exact beam; a C2 curve (B-spline over the nodes, optional exact reference) instead of the element shape (C1 on the cable, the linear axis with slope jumps on ObjectANCFBeam); the data node [segment, s] with the same scale of s; segment switching with hysteresis; locks about tangent, normal, binormal (default none; ObjectJointSliding: x, y, z, default all locked), the twist, a prescribed s; axialForce, activeConnector; the reaction forces of the constraints only; Torque as output in addition. Missing: `constrainTranslations` (no model uses it), and the warnings at the ends of an open chain (the curve is continued beyond the end).
- *Measured* (a cable cantilever with a sliding mass point): the joints differ by $6.7\cdot10^{-4}$, $4.4\cdot10^{-5}$, $7.5\cdot10^{-7}$ with 4, 10, 40 elements - $O(h^4)$, the cost equal. On the 2-node ObjectANCFBeam the shift is larger (a C2 curve replaces the linear axis); not measured.
- *A thin layer* (first evaluation). A translator when ObjectJointSliding is added: it warns, collects the bodies of the markers, adds one MarkerBeamCurve and an ObjectJointCurve with the mapped parameters (data node, constrainRotations explicitly, axialForce, activeConnector, visualization). Limits: the offsets must be the cumulated element lengths, constrainTranslations all locked, the returned item is an ObjectJointCurve (its parameters read under the new names), one marker more, results move.
- *The translator in Python* (maintainer 2026-11-24: why not in Python, at the creation through the item interface? - it may change behaviour, constrainTranslations, the end-of-chain warnings; further simplifications?). The first evaluation was too narrow: the constructor of the item interface class has no mbs, but `mbs.AddObject` has it. `MainSystem::AddMainObjectPyClass` converts every item (class or dict) to a dict and dispatches on `objectType`; two lines there call `exudyn.deprecatedItems.AddObjectJointSliding(mbs, d)` for the type `JointSliding` and return its index - no cost for the other items, dicts and classes both caught, the whole mapping in Python (about 60 lines). The same for `mbs.AddMarker` with `BodyBeamShape`: the marker becomes a MarkerBodyPosition at the start of its element (the body is all the translator needs; a sensor on such a marker is the only user that sees a change). What it changes: constrainTranslations other than [1,1,1] raises with the advice (no model uses it); the end-of-chain warning goes (ObjectJointCurve continues the curve beyond the end, F4 gives it a warning of its own); `mbs.GetObject(joint)` shows an ObjectJointCurve and `GetObjectParameter(joint, 'slidingMarkerNumbers')` raises - the output variables Position, Velocity, SlidingCoordinate, Force, ConstraintEquation have the same names and meaning (ObjectJointCurve adds Torque; the size of ConstraintEquation follows the locked rotations); the data node [index, s] is taken as it is. The simplifications it brings: the C++ of CObjectJointSliding and CMarkerBodyBeamShape (about 600 lines, their consistency checks, the factory entries) goes at once, not after 1.14; the definitions keep the two items only as interface classes and a page saying what they become - a generator option `translatedTo` for an item without C++ (Python class, page, no C++ class, no factory entry), usable again for RG23.11 G1 (ObjectContactCircleCable2D onto the friction contact); after 1.14 the Python file, the option entries and the two lines go.

**Decisions** (proposals marked):

- F1: the layer: (A2) the translator in Python, called from AddObject/AddMarker, the C++ of both items removed now (proposed, 2026-11-24); (A) the translator in C++, the old C++ kept until the removal; (B) both items frozen, a deprecation warning only; (C) no layer, removed after 1.14.
- F1b (with A2): MarkerBodyBeamShape translated into a MarkerBodyPosition at the start of its element (proposed), or kept in C++ until the removal.
- F2: offsets that are not the cumulated element lengths: an error with the advice (proposed); or the parameters of MarkerBeamCurve silently.
- F3: constrainRotations: the translator keeps the old default all locked (proposed); or the new default, which changes results silently.
- F4: an `endOfChain` item warning of ObjectJointCurve on open chains, as ObjectJointSliding has (proposed); or only documented.
- F5: removal in the first release after 1.14 (proposed); or after 1.15.
- F6: the result shift on ObjectANCFBeam accepted and said in revisions.md (proposed); or measured first.

**Sub-steps** (after the decisions; with A2): .1 the generator option `translatedTo` for items without C++ (interface class, page, a deprecation warning at creation, checkDeprecations); .2 `exudyn.deprecatedItems` with the translators of ObjectJointSliding and MarkerBodyBeamShape, the hook in AddObject/AddMarker, the C++ of both removed; .3 the examples on ObjectJointCurve, with images; .4 the test models on ObjectJointCurve, one small test of the translator until the removal, the test data (runTestSuiteRefSol, test_itemCompatibility, parameterConversionTestReference); .5 the mini examples and the documentation; .6 the end-of-chain warning (F4); .7 the removal of the translator after 1.14.

Maintainer 2026-11-24 (decision, instead of F1-F6): the translator is too complicated; ObjectJointSliding and MarkerBodyBeamShape are marked deprecated, with a warning when used, removed in 1.15 (right after the 1.14 release). Sub-steps .1 the deprecation (#3693), .2 the examples on ObjectJointCurve (#3694), .3 the removal in 1.15 (an issue then).

#### **CLOSED_RG23.10.1** ObjectJointSliding and MarkerBodyBeamShape deprecated, removed in 1.15

#3693. a DeprecationWarning when one is added, with the advice ObjectJointCurve on MarkerBeamCurve; the pages and revisions.md say so.

CLOSED 2026-11-25: deprecated=Deprecated(since, expires, advice) for whole items: the warning when added, the description, the list of deprecations. [log](exudynRevisionLog2026c.md#rg23-10-1)

#### **CLOSED_RG23.10.2** The examples of the 3D sliding joint on ObjectJointCurve

#3694. ANCFslidingJoint.py, NGsolveFFRFSlidingJoint.py, the mini example; the test models of ObjectJointSliding stay until the removal.

CLOSED 2026-11-25: ANCFslidingJoint.py and NGsolveFFRFSlidingJoint.py on ObjectJointCurve; found: under a point load on a very flexible cable the B-spline converges at first order (0.7 % with 48 elements). [log](exudynRevisionLog2026c.md#rg23-10-2)

#### **OPEN_RG23.10.3** The removal of ObjectJointSliding and MarkerBodyBeamShape in 1.15

After the 1.14 release: the items, their C++, test models and test data removed; an issue then.

#### **CLOSED_RG23.10.4** MarkerBeamCurve: the curve of the element shapes as an option

#3700. Maintainer 2026-11-25: valuable as a transparent method, not only to match ObjectJointSliding. On ANCF cables the Hermite shape of the elements (C1 at the nodes, through the nodes), on the other beams the interpolation of their nodes; a point load acts on the nodes of its element only. Test against ObjectJointSliding in the model of ANCFslidingJoint.py (RG23.10.2).

CLOSED 2026-11-24 (#3700 resolved): MarkerBeamCurve.elementShape - the Hermite polynomial of a cable element, the Lagrange polynomial through the nodes of the beams, in the Bernstein form of the segment map; markerBeamCurveElementShapeTest.py: the curve equals the cable, the ANCFBeam axis and the chord of the geometrically exact beam to 4e-16; in the model of ANCFslidingJoint.py ObjectJointCurve on it equals ObjectJointSliding to 1e-15. [log](exudynRevisionLog2026c.md#rg23-10-4)

#### **CLOSED_RG23.10.5** The examples of the former ObjectJointSliding on the curve of the cable elements

#3708 (maintainer 2026-11-24). ANCFslidingJoint.py and NGsolveFFRFSlidingJoint.py with elementShape=True; the roller coasters keep the B-spline with the exact reference curve. [log](exudynRevisionLog2026c.md#rg23-10-5)

### **CLOSED_RG23.11** The 2D cable markers (MarkerBodyCable2DShape, MarkerBodyCable2DCoordinates): whether and how far to adapt them

Maintainer 2026-11-22: for the 2D beams it is open whether and how much the current markers are adapted. Starts with an evaluation once the curve markers work: the users (ObjectJointSliding2D, ObjectJointALEMoving2D, the cable contacts ContactCircleCable2D and ContactFrictionCircleCable2D, ObjectContactCurveCircles on cables), whether a planar case of MarkerBeamCurve on ObjectANCFCable2D gives them a C2 curve and the segment switching of the curve class, and what changes for the existing models; then the decision and its sub-steps.

Maintainer 2026-11-24: a cleanup would be good anyway; the 2D markers are rather kept, for their historical functions and ALE; ObjectContactCircleCable2D could map to its friction version and remove the duplication; MarkerBeamCurve on both 2D beams (the cable and the 2D geometrically exact beam, z = 0, rotations about z only) would solve everything. An evaluation first.

**Evaluation (2026-11-24).**

- *Users.* MarkerBodyCable2DShape: ObjectContactCircleCable2D and ObjectContactFrictionCircleCable2D, 20 models (10 examples, 3 mini examples, 7 test models). MarkerBodyCable2DCoordinates: ObjectJointSliding2D and ObjectJointALEMoving2D, 15 models; in the library only beams.GenerateSlidingJoint and GenerateAleSlidingJoint; no Create function. ObjectContactCurveCircles does not use them (its curve is on a rigid marker) - the step text was wrong there. ObjectALEANCFCable2D is used by 13 files; MarkerBeamCurve has no ALE velocity, so the ALE items stay on the old markers in any case.
- *The two cable contacts.* Same geometry (ComputeGap) and the same distribution of the forces to the cable. The frictionless one has `offset`, takes any position marker for the circle, a data node of n values and no outputs; the friction one needs a rigid marker (orientation, angular velocity), 3n data values, outputs, and `contactDamping`, the friction parameters, `useSegmentNormals`. With zero friction the results agree to round-off (another order of the products, $10^{-18}$ at first, grown by contact switching to $2\cdot10^{-4}$ after 0.2 s), except for **a bug of the frictionless item**: the force on the circle is summed from the accumulated nodal forces (CObjectContactCircleCable2D.cpp:125-128), so with two neighbouring segments in contact the share of the earlier one counts twice - the residual of a circle on a free body (-91.2, -403.2) against the correct, symmetric (0, -268.8) of the friction item; the forces on the cable are right. It matters only for a circle on a moving body (ANCFmovingRigidBodyTest.py with useFriction=False).
- *MarkerBeamCurve in the plane.* ObjectANCFCable2D is a carrier already (the constant director $e_z$, the binormal in the plane). ObjectBeamGeometricallyExact2D is refused: it needs the check, its length, a carrier type for NodeRigidBody2D (not derived from the 3D rigid nodes; its position and rotation Jacobians fit the rigid-node branch), the frame by the constant director (the node rotation is not the section angle without includeReferenceRotations), sectionOffset zero at first - about 40-80 lines and a test. But no user of the curve works in the plane yet: ObjectJointCurve has 3 position equations (singular with a 2D point), ObjectContactCircleCurve models a rim against a tube, not a disc in the plane (one trial).
- *What the users need in the plane.* A planar mode of ObjectJointCurve (2 position equations and the rotation about z) would replace ObjectJointSliding2D with a C2 curve and the segment switching of the curve class (1-2 days); a disc-curve contact in the plane with the friction bookkeeping would replace the cable contacts (2-4 days, uncertain). ObjectJointALEMoving2D and the contacts on ALE cables cannot move. Replacing items changes the reference values of all 35 models; keeping them changes nothing.

**Decisions** (proposals marked):

- G1: the frictionless contact: fix the bug, then one implementation for both, both interfaces kept (proposed); or the fix only; or the item removed (needs deprecation, it is older than 1.11).
- G2: `offset` added to the friction item (proposed, needed by G1); or folded into the radius.
- G3: ObjectBeamGeometricallyExact2D as carrier with the constant director and zero sectionOffset first (proposed); or the section point with the reference rotation.
- G4: a planar mode of ObjectJointCurve as a flag (proposed); or an item of its own.
- G5: the 2D markers and items kept with ALE on them, no deprecation; new 2D models pointed to MarkerBeamCurve once G4 works (proposed).
- G6: a planar disc-curve contact deferred until G4 works (proposed).

**Sub-steps** (after the decisions): .1 the double-counted circle force fixed (a bug, done now); .2 one implementation of the two cable contacts (G1, G2); .3 ObjectBeamGeometricallyExact2D as carrier of MarkerBeamCurve (G3); .4 the planar ObjectJointCurve, against ObjectJointSliding2D (G4); .5 later, the planar disc-curve contact (G6).

Maintainer 2026-11-24: G1-G6 accepted, except G4: a separate ObjectJointCurve2D instead of a planar mode of ObjectJointCurve - it shares functions with ObjectJointCurve, but is an object of its own, which keeps both simpler (agreed). Sub-steps .2 (#3695), .3 (#3696), .4 (#3697); the planar disc-curve contact (G6) stays deferred, without a step.

2026-11-24: closed with .3 and .4; the planar disc-curve contact (G6) stays deferred.

#### **CLOSED_RG23.11.1** ObjectContactCircleCable2D: the force on the circle counted the share of a neighbouring segment twice

Found in the evaluation of RG23.11: the force on the circle is summed from the accumulated nodal forces of the cable (CObjectContactCircleCable2D.cpp), so with two neighbouring segments in contact the earlier share counts twice; the force on the cable is right. The circle gets the sum of the contact forces, as in the friction item.

#3685.

CLOSED 2026-11-24: the force of each segment summed; ANCFmovingRigidBodyTest.py moves by 1e-13. [log](exudynRevisionLog2026c.md#rg23-11-1)

#### **CLOSED_RG23.11.2** One implementation of the two circle-cable contacts; offset for the friction item (G1, G2)

#3695. ObjectContactCircleCable2D and ObjectContactFrictionCircleCable2D share the gap, the forces and the Jacobian; both interfaces stay.

CLOSED 2026-11-25: ContactCircleCable2D.h with the gap and the forces on the markers, results unchanged; offset of the friction item; contactCircleCable2DTest.py. [log](exudynRevisionLog2026c.md#rg23-11-2)

#### **CLOSED_RG23.11.3** MarkerBeamCurve on ObjectBeamGeometricallyExact2D (G3)

#3696. the constant director, sectionOffset zero; against the same curve on ObjectANCFCable2D.

2026-11-24: done - a fourth carrier type, the node positions with the constant director as on ObjectANCFCable2D; markerBeamCurveBeam2DTest.py: O(h^4) on a half circle, the interior segments equal to those of the cable to round-off. [log](exudynRevisionLog2026c.md#rg23-11-3)

#### **CLOSED_RG23.11.4** ObjectJointCurve2D (G4)

#3697. two position equations and optionally the rotation about z, the data node [segment, s], segment switching, prescribed s, axialForce; against ObjectJointSliding2D.

2026-11-24: done - an object of its own, the curve parameter, active segment and switching shared with ObjectJointCurve (JointCurve.h); jointCurve2DTest.py: against ObjectJointSliding2D 1.2e-9 in s, a 2D rigid body locked to the tangent in a valley of 2D geometrically exact beams. [log](exudynRevisionLog2026c.md#rg23-11-4)

### **CLOSED_RG23.12** ObjectBeamGeometricallyExact: MarkerBeamCurve on it; a 3-node element evaluated

Maintainer 2026-11-23: a third node for ObjectBeamGeometricallyExact, as for ObjectANCFBeam (RG23.5.3), if feasible; the evaluation and the decisions before the work.

**Evaluation (2026-11-23).**

- *The element now.* Two rigid-body nodes; the relative motion $\mathbf{h}$ of node 1 to node 0 on SE(3) and a strain $(\mathbf{h} - \mathbf{h}_0)/L$ that is constant in the element (Sonneville, Cardona, Bruels, CMAME 268, 2014); the frame inside is $\mathbf{H}_0 \exp(\xi \mathbf{h})$, so the axis of each element is a screw - a helix, exact for constant curvature and twist. The ODE2 Jacobian is analytic on this form (ComputeJacobianODE2_ODE2).
- *A third node.* ObjectBeamGeometricallyExact2D got its third node by Lagrange shape functions because planar rotations add. In 3D the rotations do not: an element of order 2 needs an interpolation on SE(3) relative to a reference node or to the mid node (objective, as Crisfield and Jelenic, Proc. R. Soc. A 455 (1999) [k]; higher-order SE(3) elements of Sonneville and Bruels [k]), strains linear in the element, a new inertia and a new analytic Jacobian. That is a new element of the size of the present one (940 lines), not a change of its shape functions. Its gain is smaller than for ObjectANCFBeam: the 2-node element is already exact for helices and free of shear locking.
- *What the curve marker needs.* Not the third node: the element axis is already a screw with constant curvature; at a node the frame is continuous and the tangent jumps only by the difference of the shear strains of the two elements. MarkerBeamCurve can take the B-spline over the nodal positions, as on the cable, with the frame from the nodal rotations. Different from the cable: the frame is not linear in the coordinates, so its Jacobian goes through the G matrices of the nodes.

**Decisions before the work** (proposals marked):

- E1: the 3-node element not now; reconsidered once MarkerBeamCurve works on the 2-node element and a model needs it (proposed); or now, as a sub-step with its own evaluation of the SE(3) interpolation.
- E2: MarkerBeamCurve on ObjectBeamGeometricallyExact: the B-spline over the nodal positions, the frame from the nodal rotations interpolated along the curve (proposed); or the screws of the elements (C1 up to the shear jumps, exact for helices), smoothed later by the screw splines of RG23.9.
- E3: the rotation Jacobian of the curve frame through the G matrices of the nodes, from the existing node functions (proposed); the curvature Jacobian (locked rotations of ObjectJointCurve) numerically at first.

Decided (maintainer 2026-11-23): E1, E2, E3 as proposed.

CLOSED 2026-11-24: MarkerBeamCurve, damping, the deformation scale and the contour on the section; the 3-node element not done (RG23.12.2).

#### **CLOSED_RG23.12.1** MarkerBeamCurve on ObjectBeamGeometricallyExact, after E2 and E3

The B-spline over the nodal positions with the frame from the nodal rotations; the Jacobians through the G matrices of the nodes. Tests: a curve on a helix of beam elements against the exact helix, a sleeve on a bending beam, the Jacobians against finite differences.

#3667. CLOSED 2026-11-23: with RG23.5.3.2, the frame from the B-spline of the y-axes of the nodal rotations, its Jacobian through G. [log](exudynRevisionLog2026c.md#rg23-5-3-2)

#### **CLOSED_RG23.12.2** The 3-node element, only if E1 decides so: its evaluation of the SE(3) interpolation first

The interpolation relative to the mid node or a reference node, the strains linear in the element, the inertia, the analytic Jacobian; tests against the 2-node element and an analytic helix.

CLOSED 2026-11-24: not done (E1, maintainer 2026-11-23); a new step if a model needs a 3-node element.

#### **CLOSED_RG23.12.3** ObjectBeamGeometricallyExact: viscous damping of the strain rates

Maintainer 2026-11-24 (suggested after RG23.7.6): ObjectBeamGeometricallyExact has no damping - its dampingMatrix is not used. Viscous damping of the rates of the strains of the element, constant in it, with the damping matrix of the section; the Jacobian by the velocities. Tests: the decay of a free vibration against the damping ratio, energy dissipation; rollerCoasterFlexible.py with damping.

#3675.

CLOSED 2026-11-24: the damping of the strain rates from the diagonal of the section damping matrix; geometricallyExactBeamDampingTest.py. [log](exudynRevisionLog2026c.md#rg23-12-3)

#### **CLOSED_RG23.12.4** A deformation scale for the drawing of beams

Maintainer 2026-11-24 (suggested after RG23.7.6): bodies.deformationScaleFactor for the drawing of the beams (ANCF cables 2D and 3D, ObjectANCFBeam, the geometrically exact beams 2D and 3D): the axis drawn at the reference position plus the scaled displacement, the cross sections with their current frames; the markers on beams drawn at their scaled positions where they are drawn from the beam. Tests: graphics references with the scale; rollerCoasterFlexible.py with a scaled deflection.

#3676.

CLOSED 2026-11-24: BeamDrawingPosition for all beam drawings; beamDeformationScaleTest.py; rollerCoasterFlexible.py damped, with the scale. [log](exudynRevisionLog2026c.md#rg23-12-4)

##### **CLOSED_RG23.12.4.1** The rotations of the cross sections scaled with the deformation scale

Maintainer 2026-11-24 (the open question of RG23.12.4): scaling should always scale everything, if possible; linear scaling is sufficient, better by the rotation vector or the matrix log/exp - few nodes, so quality before performance. The 3D sections R0 exp(s log(R0^T R)); the points off the axis of the 2D beams turned by the scaled angle of their offset, its length scaled. #3704.

CLOSED 2026-11-24 (#3704 resolved): BeamDrawingRotation R0 exp(s log(R0^T R)) for the 3D sections, set together with the translation - HT.SetTranslation had reset the rotation, so the sections were drawn unrotated with a scale; the off-axis points of the 2D beams turned by the scaled angle. beamDeformationScaleTest.py: the tip section of a twisted beam with the scale 3 turned by 3 times the twist to 1e-9. [log](exudynRevisionLog2026c.md#rg23-12-4-1)

#### **CLOSED_RG23.12.5** The 3D beams drawn with a cross section geometry: the contour colors on the section

Maintainer 2026-11-23: in rollerCoasterFlexible.py the contour plot of strain, curvature or section forces of the track showed nothing, although ObjectBeamGeometricallyExact has these output variables. Cause: the 3D beams with a sectionGeometry are drawn as quads of the section polygon in the color of the body; only the line drawing (without geometry) had the contour colors. The quads get the contour values of their two cross sections, interpolated along the axis as for the line. Also ObjectANCFBeam.

#3677.

CLOSED 2026-11-24: the contour values on the section quads, interpolated along the axis; beamSectionOutputDrawingTest.py (b); the coaster track measured flat and wide as defined. [log](exudynRevisionLog2026c.md#rg23-12-5)

### **CLOSED_RG23.13** Beams along curves: GenerateBeamElementsAlongLine for all beams, a curve builder

Maintainer 2026-11-23: GenerateBeamElementsAlongLine does not include all beams, in particular ObjectANCFBeam. A creator of curves as exudyn.shells has for plates and shells: space curves with the orientation of the cross section, standard cases (straight, circular, helix), curves through points and frames with a selectable continuity, symbolic curves, concatenation; convertible into beam elements with a discretization and an element template; possibly the same curves for the rigid curve markers and a 3D reeving system later. First a design note: what works and what does not, how FEM codes do it, what is missing.

CLOSED 2026-11-24: GenerateBeamElementsAlongLine for all beams, the design (beamCurves.md), CurveBuilder and GenerateBeamElementsAlongCurve; 3D reeving later (B6), without a step.

#### **CLOSED_RG23.13.1** GenerateBeamElementsAlongLine for all beam elements: ObjectANCFBeam with 2 and 3 nodes, ObjectBeamGeometricallyExact

The function gets the 3D beams with a cross section orientation: axisY (the local y-axis of the cross section, projected normal to the line) and nodeType (the rigid body nodes of ObjectBeamGeometricallyExact); 3-node templates get a middle node per element. The deprecated GenerateStraightBeam calls it, with the same items in the same order.

#3680.

CLOSED 2026-11-24: ANCFBeam (2, 3 nodes) and ObjectBeamGeometricallyExact with axisY and nodeType; generateBeamElementsAlongLineTest.py. [log](exudynRevisionLog2026c.md#rg23-13-1)

#### **CLOSED_RG23.13.2** Design: a curve builder in exudyn.curves and beam elements along a curve

docs/dev/design/beamCurves.md: what exists (exudyn.curves, the curve markers, exudyn.beams, exudyn.shells), how FEM and multibody codes do it, what works and what does not, the proposal of CurveBuilder and GenerateBeamElementsAlongCurve with the decisions B1-B6.

#3681.

CLOSED 2026-11-24: docs/dev/design/beamCurves.md with CurveBuilder, GenerateBeamElementsAlongCurve and the decisions B1-B6. [log](exudynRevisionLog2026c.md#rg23-13-2)

#### **CLOSED_RG23.13.3** curves.CurveBuilder: lines, arcs, helices, twist, points and frames, transitions, closed curves

After B1-B3 (beamCurves.md): the builder in exudyn.curves, independent of items; each piece starts with the end state of the previous one; the orientation by the rotation-minimizing director (no twist: the default, so that curves without twist are simple), an up-vector or given frames, plus a twist function; continuity 2 inserts quintic transitions where the curvature jumps; symbolic curves r(t) as quintic splines with a reported tolerance (B2).

#3686.

CLOSED 2026-11-24: curves.CurveBuilder with Line, Twist, Arc, Helix, Transition, Points, Function and Close; curveBuilderBeamsTest.py (a), (b). [log](exudynRevisionLog2026c.md#rg23-13-3)

#### **CLOSED_RG23.13.4** beams.GenerateBeamElementsAlongCurve: beam elements of any type along a curve

After B4: a number of elements or globalElementMaxLength (None by default, so that a length per piece can follow), nodes at the joints of the pieces by default, closed curves as closed chains; the nodes from the position and frame of the curve; the dict of GenerateBeamElementsAlongLine plus the curve parameters of the nodes; the curve marker on request.

#3687.

CLOSED 2026-11-24: beams.GenerateBeamElementsAlongCurve for 5 beam types, stress-free on curves; curveBuilderBeamsTest.py (c), (d). [log](exudynRevisionLog2026c.md#rg23-13-4)

## **OPEN_RG24** Markers for 3D surfaces: interfaces of meshes with polynomial deformation, tied surfaces, surface contact

Maintainer 2026-11-21: extend the RBE2/RBE3 interfaces of meshes to surfaces of higher-order interpolation of the geometry and the deformation, also on a cylindric or ellipsoidal reference surface with a polynomial deformation; more accurate than RBE3 for connecting beam-like structures; the tied connection of two such surfaces, and contact (also of ObjectFFRFreducedOrder surfaces and between meshes), with patches of continuous tangents, ideally curvatures. In 1.14 at least the RBE2/RBE3 extension, and a good starting point for contact. Continues RG9.7 (#2980) for surfaces. Design: docs/dev/design/surfaceMarkers.md.

2026-11-26 (RG1.5.3): what is built is in docs/dev/internals/surfaces.md and interfaceElements.md; docs/dev/design/surfaceMarkers.md keeps only the open items (RG24.7, RG24.8 and the further ones) for group 17 of the plan 1.15.

### **CLOSED_RG24.1** Evaluate the surface markers: the polynomial interface, the ties, the contact surface, the literature

CLOSED 2026-11-21 (#3623): docs/dev/design/surfaceMarkers.md - the interface nodes on a reference surface, the rigid motion of MarkerSuperElementRigid plus Legendre deformation coordinates in the co-rotated frame by a constant least-squares projector; RBE3 with free, RBE2 with fixed, the extended RBE3 with tied coordinates; the smooth surface for a sphere contact, boxes from the Bernstein coefficients; free-form patches of meshes compared (Gregory patches the candidate, with the contact module); questions in section 5 wait for the maintainer.

[log](exudynRevisionLog2026c.md#rg24-1)

Reopened 2026-11-21 (maintainer): the sub-steps removed, as they are not what is wanted; the evaluation is revised with the maintainer's description of the surfaces.

Revised 2026-11-24 with the maintainer's use cases (interfaces of FFRF bodies between RBE2 and RBE3, contact of FFRF, plate, solid and rigid surfaces, sphere/cylinder/curve contact, the contact module later): docs/dev/design/surfaceMarkers.md - the marker provides the surface (Marker::Surface, ComputeSurfaceData(patch, u, v)), interface and surface as two capabilities; polynomial interface modes in FEMinterface (RBEpoly proposed) with an interface marker and a tie; patches as reference geometry (analytic or Bezier) plus a deformation linear in the coordinates, element shapes and Gregory patches; single contact items first. The proposed steps (section 5 there) and questions 1-5 wait for the maintainer.

Decided by the maintainer 2026-11-25 (surfaceMarkers.md section 6): FlexibleIE (RBE3-like, first, less locking) and PolynomialIE (RBE2-like) as the names of the interface elements; interface and surface as two markers; rectangular patches first, triangles later for the contacts that need them; the interface steps (A) before 1.14, the surface steps after them in the order that fits. The steps RG24.2-RG24.8 of section 5. [log](exudynRevisionLog2026c.md#rg24-decisions)

### **CLOSED_RG24.2** The interface modes in FEMinterface: FlexibleIE with the polynomial fields, then PolynomialIE; tested on two beam-like FFRF bodies with open cross-sections against the one-body solution

docs/dev/design/surfaceMarkers.md sections 4.1, 5; FEMredesign.md section 7. Before 1.14; builds on RG25.7 and RG25.8.

Done 2026-11-25 (#3732): FEMinterface.GetInterface and HCBstaticModeSelection.FlexibleIE, PolynomialIE with interfaceFields; on a C profile cut in two reduced bodies under torsion the twist over the one body: RBE2 0.58, RBE3 1.045, FlexibleIE degree 3 1.004, PolynomialIE degree 2 0.73; the dynamic tie of FFRF bodies with RG24.3. [log](exudynRevisionLog2026c.md#rg24-2)

### **CLOSED_RG24.3** The interface marker with the field amplitudes and the tie connector; the manual section on the interfaces (RBE2, RBE3, FlexibleIE, PolynomialIE)

docs/dev/design/surfaceMarkers.md section 4.2. Before 1.14.

Done 2026-11-25 (#3733): MarkerSuperElementInterface (on ObjectFFRFreducedOrder) and ObjectConnectorInterfaceTie (penalty), the names decided by the maintainer; the manual sections on the interface elements and the tie; the C profile as two tied FFRF bodies against the one reduced body and the nonlinear ObjectSolidFEM, static and dynamic. [log](exudynRevisionLog2026c.md#rg24-3)

Reopened 2026-11-26 (maintainer, surfaceMarkers.md section 7.7): the tie becomes the spring-damper ObjectConnectorInterfaceSpringDamper, a distributed layer over the interface, and the joint ObjectJointInterface is added, both before 1.14; the sub-steps below. Friction and the gap state per point not before 1.14 (to group 17 of the plan 1.15).

Done again 2026-11-26 (#3741-#3744): ObjectConnectorInterfaceSpringDamper as a layer over the interface, ObjectJointInterface, InterfaceQuadrature.

#### **CLOSED_RG24.3.1** MarkerSuperElementInterface on ObjectSolidFEM: a reduced body tied to a geometrically nonlinear solid

Done 2026-11-25 (#3734): the amplitudes relative to the best-fit rigid motion of the interface; the C profile with the reduced half tied to the solid half against the one-body solid, 1.0045 (linear) and 1.0049 (0.31 rad). [log](exudynRevisionLog2026c.md#rg24-3-1)

#### **CLOSED_RG24.3.2** The tie renamed ObjectConnectorInterfaceSpringDamper, without deprecation (unreleased)

docs/dev/design/surfaceMarkers.md sections 7.2, 7.7.

CLOSED 2026-11-26 (#3741): the item, its implementation file, the mini example and the test model renamed, the references unchanged; the manual section with its anchor. [log](exudynRevisionLog2026c.md#rg24-3-2)

#### **CLOSED_RG24.3.3** ObjectJointInterface: the poses and the field amplitudes of two interfaces equal by Lagrange multipliers

docs/dev/design/surfaceMarkers.md section 7.4; tested on the C profile against the spring-damper with a large stiffness and the one body.

CLOSED 2026-11-26 (#3742): CObjectJointInterface.cpp, 6 + k equations with the rows from the marker Jacobians; NumberOfInterfaceFields for the joint and the spring-damper, whose rigid side could read the amplitudes of another marker; interfaceJointFFRFTest.py: the joined C profile as the stiff spring-damper to 1e-4, the multipliers the moment, a rigid end holds the fields at zero. [log](exudynRevisionLog2026c.md#rg24-3-3)

#### **CLOSED_RG24.3.4** The spring-damper as a layer integrated over the interface: the field coefficients in the marker, the interface nodes and weights or given points, the linear normal and tangential law, the traction user function per point

docs/dev/design/surfaceMarkers.md sections 7.1, 7.3 (B1, B2); tested on the C profile against the resultant formulas and with a gap that opens in a user function.

CLOSED 2026-11-26 (#3743): the coefficients, axes and length of the fields in MarkerSuperElementInterface (GetInterface 'coefficients'); the layer with normal and tangential stiffness and damping at the nodes or given points, the traction user function; interfaceLayerTest.py against the resultant formulas and a bilinear law; the C profile as before to 3e-5. [log](exudynRevisionLog2026c.md#rg24-3-4)

#### **CLOSED_RG24.3.5** exudyn.FEM.InterfaceQuadrature: the points and weights of a simplified section for the layer

docs/dev/design/surfaceMarkers.md section 7.3 (B3).

CLOSED 2026-11-26 (#3744): InterfaceQuadrature in FEM/CMS.py - polygons by ear clipping with a one- or three-point rule, circles, ellipses and tubes in polar Gauss points; in interfaceLayerTest.py the moments of a rectangle exact. [log](exudynRevisionLog2026c.md#rg24-3-5)

#### **CLOSED_RG24.3.6** The stresses of the joined C profile: ComputePostProcessingModes for Tet10 from the quadratic shape functions; the viewer of interfaceJointFFRFTest at scale 1 (#3748)

CLOSED 2026-11-26 (#3748): the Tet10 stress modes before used the corner tetrahedra (zero at the midside nodes, about half the stress in a one-element wall); now exact for quadratic fields, a reduced half against ObjectSolidFEM to 4-5 digits; the test checks the von Mises stresses at L/4 and 3L/4 against the one body (0.25 %). deformationScaleFactor scales the deformation of a reduced body relative to its frame, so the scaled viewer showed a shift at the cut. [log](exudynRevisionLog2026c.md#rg24-3-6)

### **CLOSED_RG24.4** The surface geometry in C++ (EGeometry::Surface): rectangular patches of the analytic types and Bezier, derivatives to the second order, normals, boxes, the closest point; in cUtilities, tested

docs/dev/design/surfaceMarkers.md sections 4.3, 5.

CLOSED 2026-11-26 (#3745): src/Linalg/GeometrySurface.h - planes, parts of cylinders and ellipsoids (exact, an orientation of the normal, the normal defined at the poles), Bezier patches of degree 1 to 5; the derivatives to the second order, the normal and its derivatives, boxes, the closest point bounded to a patch and over the patches in reach; exudyn.cUtilities.Surface and exudyn.surfaces; surfacesTest.py. [log](exudynRevisionLog2026c.md#rg24-4)

### **CLOSED_RG24.5** Marker::Surface with ComputeSurfaceData; MarkerRigidSurface and ObjectContactSphereSurface; a ball on a plane, in a cylinder, on a sphere

docs/dev/design/surfaceMarkers.md sections 2, 4.4.

CLOSED 2026-11-26 (#3746): Marker::Surface, ComputeSurfaceData, the closest point and the coordinates of a surface marker; MarkerRigidSurface (drawn as surfaces), mbs.GetMarkerSurfaceOutput; ObjectContactSphereSurface on the side of the normal, the active patch in the data node, switched after a step; the manual page theorySurfaces.md; contactSphereSurfaceTest.py: a plane, an incline of three patches with and without friction, a bore, off a sphere, a free plate. [log](exudynRevisionLog2026c.md#rg24-5)

### **CLOSED_RG24.6** The element shape as surface: ObjectANCFThinPlate and the faces of ObjectSolidFEM; a ball on a plate against the plate as rigid

docs/dev/design/surfaceMarkers.md section 4.3; the triangles of the tetrahedral faces.

CLOSED 2026-11-26 (#3749): MarkerPlateSurface (elements of ObjectANCFThinPlate, an offset for the faces) and MarkerSuperElementSurface (triangles of 3 or 6 mesh nodes of a superelement: ObjectSolidFEM, ObjectFFRFreducedOrder); the contact takes the coordinates of its patch (GetSurfacePatch); contactSphereDeformableSurfaceTest.py against the same bodies under a point load, sliding across elements and triangles, an impact on a free reduced body. [log](exudynRevisionLog2026c.md#rg24-6)

#### **CLOSED_RG24.6.1** The numerical Jacobian of a connector after a switch of its patch or segment

#3757 (maintainer 2026-11-26: contactSphereDeformableSurfaceTest (b) fails with a softer plate and a heavier ball after the first patch).

CLOSED 2026-11-26 (#3757): the lists of the numerical differentiation rebuilt with the other lists after UpdateLTGLists; contactSphereDeformableSurfaceTest.py (f). [log](exudynRevisionLog2026c.md#rg24-6-1)

### **OPEN_RG24.7** Gregory patches over the surface nodes of a mesh; a ball sliding over a curved mesh, smooth against the faces

docs/dev/design/surfaceMarkers.md section 4.3.

Maintainer 2026-11-26: not before 1.14; moved to group 17 (Surfaces and curves) of the plan 1.15 with RG1.8.

### **OPEN_RG24.8** The curve-surface and the surface-surface contact, single items

docs/dev/design/surfaceMarkers.md section 4.4.

Maintainer 2026-11-26: not before 1.14; moved to group 17 (Surfaces and curves) of the plan 1.15 with RG1.8.

## **CLOSED_RG25** The FEM module as the package exudyn.FEM, before 1.14: the structure, the places of the 1.13.x additions, the materials, ObjectSolidFEM in the modes

Maintainer 2026-11-25: the external drafts of the FEM and FFRF revision (tmp/FEM-FFRF-revision) checked and taken into docs/dev/design/FEMredesign.md and nonlinearFFRF.md, with the decisions D1-D4, D7-D10. Only the steps needed before 1.14 are here - the package and the places of what was added in 1.13.x, so that the 1.14 release does not show functions in FEM.py that move right after; the rest, and the nonlinear reduced FFRF of nonlinearFFRF.md, go to a later revision plan in 1.14.x (FEMredesign.md sections 15, 16).

Maintainer 2026-11-25: D5 (KirchhoffMaterial kept, deprecated in 1.14.x), D6 (no deprecation: the user-function path decoupled into FFRF.py, CreateNonlinearFEMObjectGenericODE2NGsolve kept), Q1 (the old CSR format dropped), D3 (nonlinear.CreateSolidFEM) decided; further NumPy 2 as the standard (WarnNumpy2 and the NPY mode removed, D11) and SciPy relied upon in the module (D12); steps RG25.9 and RG25.10 added (FEMredesign.md sections 4.4, 4.7, 17).

### **CLOSED_RG25.1** The evaluation and the proposal: the external drafts checked and revised into FEMredesign.md and nonlinearFFRF.md

Done 2026-11-25: D1-D4, D7-D10 applied; added: ObjectSolidFEM in the computation of modes (docs/dev/design/FEMredesign.md section 6) and the interfaces with RBE3, the polynomial interface and the surface markers on reduced and full bodies (section 7); the claims of the drafts corrected (nonlinearFFRF.md section 0.1). [log](exudynRevisionLog2026c.md#rg25-1)

### **CLOSED_RG25.2** A test of the public interface of exudyn.FEM: the names and signatures of 1.13.6 against today; the run list of the FEM test models and examples

docs/dev/design/FEMredesign.md section 15.

Done 2026-11-25 (#3724): python/testing/test_femPublicInterface.py against femInterface1136.json (the interface of FEM.py at v1.13.6); the run list of 46 test models and 26 examples for the bitwise comparison of the restructuring. [log](exudynRevisionLog2026c.md#rg25-2)

### **CLOSED_RG25.3** The pure move into the package exudyn.FEM, without functional change: the files and mixins, __init__.py, setup.py, the documentation generator with the anchors kept, checkAll, checkDeprecations

docs/dev/design/FEMredesign.md sections 2, 3, 15; D1, D2.

Done 2026-11-25 (#3725): FEM.py split into FEMcore, mesh, misc, importers, ngsolveInterface, CMS, FFRF, nonlinear with the mixins of FEMinterface; one documentation page with the same anchors; 70 of 72 runs of the run list identical bit for bit, the 2 others threaded and differing from run to run. [log](exudynRevisionLog2026c.md#rg25-3)

### **CLOSED_RG25.4** The places of the 1.13.x additions: nonlinear.CreateSolidFEM and the solid helpers, the block mesh and the solid faces in mesh.py, CurveSamples in CMS.py; the D4 removals with their revisions.md entry; the mutable defaults

docs/dev/design/FEMredesign.md sections 3, 10, 15; D3, D4.

Done 2026-11-25 (#3727): exudyn.FEM.nonlinear.CreateSolidFEM(mbs, fem, material) with its call sites; the internal names of 1.13.6 private, FEMinterface.CheckConsistency removed, revisions.md names the replacements; list defaults as tuples; the run list unchanged. [log](exudynRevisionLog2026c.md#rg25-4)

### **CLOSED_RG25.5** ComputeHurtyCraigBamptonModes: the check of the weights against the node lists never runs

docs/dev/design/FEMredesign.md section 4; with a test.

#3722.

CLOSED 2026-11-25: both checks run, tested in libraryErrorsTest. [log](exudynRevisionLog2026c.md#rg25-5)

### **CLOSED_RG25.6** The material arguments in every FEM function; KirchhoffMaterial in ngsolveInterface.py under its name (D5), with RG22.3.6

docs/dev/design/FEMredesign.md section 9; D5 decided 2026-11-25: no rename, deprecated in 1.14.x with expiry 2031 once the material items cover the regions of the NGsolve import.

Done 2026-11-25 (#3731): material items, their dicts and {region: material} in ImportMeshFromNGsolve, the postprocessing modes and CreateNonlinearFEMObjectGenericODE2NGsolve, as new last parameters; the deprecation of KirchhoffMaterial (D5) in 1.14.x. [log](exudynRevisionLog2026c.md#rg25-6)

### **CLOSED_RG25.7** FEMinterface.ComputeMassAndStiffnessMatrices(material) from ObjectSolidFEM, checked against NGsolve

docs/dev/design/FEMredesign.md section 6.

Done 2026-11-25 (#3729): FEMinterface.ComputeMassAndStiffnessMatrices(material) from ObjectSolidFEM, one material per element set; against NGsolve on Tet4 and Tet10 (matrices, eigenfrequencies, HCB modes) in solidFEMMassStiffnessTest.py; the two marker test models use it. [log](exudynRevisionLog2026c.md#rg25-7)

### **CLOSED_RG25.8** Consistent TET10 interface weights for every mesh source

docs/dev/design/FEMredesign.md sections 4, 7: the NGsolve import and the block mesh/Abaqus import give different weights today.

Done 2026-11-25 (#3730): the weights from the 6-node triangles (HRZ), the same for every source; a Tet10 cantilever under an RBE3 moment rotates as the beam to 0.2 percent (corner triangles alone: 5 percent). [log](exudynRevisionLog2026c.md#rg25-8)

### **CLOSED_RG25.9** The old formats out of exudyn.FEM before the move: useOldCSRformat and its helpers, WarnNumpy2 and the NPY file mode, the SciPy checks; SciPy imported at the top with a clear ImportError

Maintainer 2026-11-25 (Q1, D11, D12): NumPy 2 is the standard; rely on SciPy in the module. docs/dev/design/FEMredesign.md sections 3.3, 3.8, 4.4, 8.

#3721.

CLOSED 2026-11-25: removed, SciPy imported at the top; the suite and the NGsolve examples unchanged. [log](exudynRevisionLog2026c.md#rg25-9)

#### **CLOSED_RG25.9.1** checkUserScripts: the removed sparse helpers reported, CSRtoScipySparseCSR fixed again

#3738: the fixer of CSRtoScipySparseCSR ran only for deprecated library functions, which the removal of RG25.9 took the function out of.

CLOSED 2026-11-26 (#3738): the removed sparse helpers in removedNames of the checker, --fix of CSRtoScipySparseCSR from there; test_checkUserScripts.py passes. [log](exudynRevisionLog2026c.md#rg25-9-1)

### **CLOSED_RG25.10** The user-function path of the reduced-order FFRF decoupled: AddObjectFFRFreducedOrder on its own, the user functions as functions of FFRF.py, the method kept as a call

Maintainer 2026-11-25 (D6): the path is kept - the community uses it, it extends the reduced body simply - but the main C++ path stays clean. docs/dev/design/FEMredesign.md section 4.7.

Done 2026-11-25 (#3726): AddObjectFFRFreducedOrder adds the C++ object itself; the user-function path is code of exudyn/FEM/FFRF.py, the methods call it; the run list unchanged. [log](exudynRevisionLog2026c.md#rg25-10)
