**Exudyn revision plan 1.15** - the open work after the 1.14 release, by group; the plans are named after the
release they lead to. It continues [`exudynRevisionPlan2026c.md`](exudynRevisionPlan2026c.md) (closed 2026-11-28, a record
now), [`exudynRevisionPlan2026b.md`](exudynRevisionPlan2026b.md) and [`exudynRevisionPlan2026.md`](exudynRevisionPlan2026.md).
What was done is written up in [`exudynRevisionLog1.15.md`](exudynRevisionLog1.15.md); the decisions are in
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
a closed plan (revision2026c, revision2026b) gave, which `planManager.py add` knows. The content of a step may change
when the plan changes or a measurement points elsewhere; its number does not. A step carried over from revision2026c in
its group kept its number; a step that changed its group got a new number and names the old one ("formerly
revision2026c step RG24.7").

**Referring to a step**: `RG8.3` inside this plan, never with the marker; "revision1.15 step RG8.3" outside it, and
"revision2026c step RG4.21", "revision2026b step RG12.29" or "revision2026 step R4.3" for the closed plans. **Code, commits and documentation cite
the issue** (`#2884`), not the plan: the plan is internal.

**Issues carry the content.** A step is first written down with what is to be done. Once it has an issue, the issue
holds the description and the step keeps the issue number and a short line - plus what does not belong in an issue:
explanations, decisions of the maintainer, measurements that steer the plan.

**New groups and new steps at the level RGx.y** are proposed to the maintainer before they are written down;
sub-steps may be added directly.

**Next steps** are hand-written: the main open steps and the recommended next ones, usually with some that can be
done now without other people's time or open decisions. `planManager.py` checks that each step named there exists
and is open. **Open steps** and the **groups** table are generated - never edit them by hand.

**The groups** keep the numbers and titles of revision2026c, except group 13 (revision2026c group RG20) and the new groups 15 to 18; a group is written below when it has a step:

| group | title |
|---|---|
| 1 | Release and publication |
| 2 | Testing and verification |
| 3 | Docs |
| 4 | Implementation problems and bugs |
| 5 | Performance |
| 6 | Graphics and rendering |
| 7 | Python user items |
| 8 | Compiled C++ user items |
| 9 | Structural core improvements |
| 10 | Tooling and process |
| 11 | Misc |
| 12 | Symbolic |
| 13 | Advanced solvers |
| 14 | Uniform evaluation of symbolic systems on the CPU and the GPU |
| 15 | FEM: what remains of ObjectSolidFEM, the materials and the general parts of exudyn.FEM |
| 16 | FFRFnonlinear: the reduced FFRF data from the tetrahedra, speed-dependent stiffening, the geometric nonlinearity of the reduced body |
| 17 | Surfaces and curves: the markers and contacts of 3D curves and surfaces |
| 18 | MultiContact: the future contact module |

# Revision plan next steps

The title of each says what it does; the sentence after it, why it comes now. The small single steps come first, so
that they are cleaned up.

1. **The release 1.15** (RG1.12): the rehearsal on GitHub passed and the GUI check by the team is done (macOS: two
   minor findings, #4357, for the plan 1.16); next the minor version bump (asked first), the release run of
   docs/dev/RELEASE.md with the logs of every platform, the wheels on GitHub and PyPI (maintainer, 2026-12-23).
2. **The transition to the plan 1.16** (RG1.13): after the release, as last time; it takes RG1.11, RG1.12.6,
   RG1.12.11 and RG1.17.1 along.

Not suggested as next steps until the maintainer starts them: RG8 and RG18, with their decisions - large, for
when there is more time; RG14 is done by someone else.

# Revision plan open steps

<!-- planManager: begin open steps - generated by docs/revision/planManager.py update, do not edit -->
- **RG1** Release and publication
  - RG1.11 Closing the plan: the closed steps in the log; revisions.md revised once - the new features in short sections with links and examples, the changes and deprecations as detailed as now, by topic
  - RG1.12 The release 1.15: the minor version bump, the manual GUI check, the rehearsal on GitHub, the wheels on GitHub and PyPI (2 open sub-steps)
  - RG1.13 The transition to the plan of the next release: the open steps moved, the plan a record with its texts in the log, planManager.py on the new plan
  - RG1.17 The performance tests of the Exudyn paper on Windows for the release 1.15 (1 open sub-step)
- **RG5** Performance
  - RG5.30 The parallel substitution of EigenSparse evaluated again, with the fewer Jacobian updates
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
- **RG12** Symbolic
  - RG12.77 User items of GenericJoint, HydraulicActuatorSimple, ReevingSystemSprings and ObjectFFRFreducedOrder
  - RG12.78 SymbolicSystem composed (composeSystem=True) for user functions that read mbs.symbolicVariables
- **RG13** Advanced solvers
  - RG13.11 Adjoint sensitivities on the symbolic system for optimization (1 open sub-step)
- **RG14** Uniform evaluation of symbolic systems on the CPU and the GPU
  - RG14.2 Evaluate a symbolic system by levels of numpy ufuncs on the CPU, for one state and for ensembles (1 open sub-step)
  - RG14.3 Run the arrays of the uniform evaluation by CuPy on the GPU
  - RG14.4 Evaluate the kinds by one Numba-compiled function per kind, with explicit integration
  - RG14.7 Export a SymbolicSystem in the per-kind form, with the GPU stages
- **RG18** MultiContact: the future contact module
  - RG18.3 The design of the contact module decided: the open questions of docs/dev/design/multiContact.md
- **RG30** exudyn.geometry: CAD geometry, imported and generated
  - RG30.17 Improvements of the GeometryViewer and of the CAD demo from the maintainer and colleagues (1 open sub-step)
- **RG31** Machines: gear meshes, rolling bearings, drivetrain components, joints and bolted joints
  - RG31.1 Differential and planetary gear set as functions of exudyn.machines, rigid, on ObjectConnectorCoordinateVector
- **RG33** Vehicles: tire, road and wheel-rail contact
  - RG33.1 The design of the vehicle items decided: the decisions V1-V4 and R1-R4, then the steps
- **RG34** Biomechanics: muscles, ligaments, anatomical joints, human models, OpenSim import
  - RG34.1 exudyn.biomechanics started: a straight ligament with the Blankevoort law on ObjectConnectorSpringDamper
<!-- planManager: end open steps - generated by docs/revision/planManager.py update, do not edit -->


# Revision plan groups

<!-- planManager: begin groups table - generated by docs/revision/planManager.py update, do not edit -->
| group | status | open steps | title |
|---|---|---|---|
| RG1 | OPEN | 7 | Release and publication |
| RG2 | CLOSED | 0 | Testing and verification |
| RG4 | CLOSED | 0 | Implementation problems and bugs |
| RG5 | OPEN | 1 | Performance |
| RG6 | CLOSED | 0 | Graphics and rendering |
| RG8 | OPEN | 10 | Compiled C++ user items |
| RG9 | CLOSED | 0 | Structural core improvements |
| RG10 | CLOSED | 0 | Tooling and process |
| RG11 | CLOSED | 0 | Misc |
| RG12 | OPEN | 2 | Symbolic |
| RG13 | OPEN | 2 | Advanced solvers |
| RG14 | OPEN | 5 | Uniform evaluation of symbolic systems on the CPU and the GPU |
| RG15 | CLOSED | 0 | FEM: what remains of ObjectSolidFEM, the materials and the general parts of exudyn.FEM |
| RG16 | CLOSED | 0 | FFRFnonlinear: the reduced FFRF data from the tetrahedra, speed-dependent stiffening, the geometric nonlinearity of the reduced body |
| RG17 | CLOSED | 0 | Surfaces and curves: the markers and contacts of 3D curves and surfaces |
| RG18 | OPEN | 1 | MultiContact: the future contact module |
| RG26 | CLOSED | 0 | The journal bearing: the simple bearing of journalBearing.md sections 3 to 8 |
| RG27 | CLOSED | 0 | The renderer refactoring: graphics data, GLFW client and a renderer interface |
| RG28 | CLOSED | 0 | The modern renderer: sokol_gfx on OpenGL first, then Direct3D 11 and Metal |
| RG29 | CLOSED | 0 | Modified Newton in the local frame |
| RG30 | OPEN | 2 | exudyn.geometry: CAD geometry, imported and generated |
| RG31 | OPEN | 1 | Machines: gear meshes, rolling bearings, drivetrain components, joints and bolted joints |
| RG32 | CLOSED | 0 | Hydraulics and ropes: actuators, hydraulic networks, reeving |
| RG33 | OPEN | 1 | Vehicles: tire, road and wheel-rail contact |
| RG34 | OPEN | 1 | Biomechanics: muscles, ligaments, anatomical joints, human models, OpenSim import |
<!-- planManager: end groups table - generated by docs/revision/planManager.py update, do not edit -->


## **OPEN_RG1** Release and publication

`master` carries the releases on GitHub and the internal GitLab; a release is made as `docs/dev/RELEASE.md` says.
1.14 "Parker" was published as 1.14.6 on 2026-11-28.

### **CLOSED_RG1.9** Before the release: the cleanup review of the dev documents, the manual, the design notes, the tests and the tools

As revision2026c step RG1.5: after the last feature commit, before the README (RG1.10) and the closing of the plan; what is found is fixed or raised as an issue, nothing new. The deprecations with a removal date up to the release done (`git grep` the dates); #3361 is done (RG1.9.1). CLAUDE.md and the maintainer's untracked CLAUDE.local.md read once more: what is outdated or wrong goes, what a session learned and kept elsewhere is moved there (maintainer 2026-12-04: the automatic memory of Claude Code was moved into them and is not used any more). From the cleanup review of RG2: #3927 (one helper for the thread limits of the parallel child processes of the test runners).

Done 2026-12-14: one helper for the thread limits of the parallel child processes (#3927); no deprecation is due by the release (earliest 2027); CLAUDE.md names python/Notebooks, the outdated lines of CLAUDE.local.md reported to the maintainer. [log](exudynRevisionLog1.15.md#rg1-9)

#### **CLOSED_RG1.9.1** The deprecated joint torque loads of CreateRedundantCoordinateMBS removed, Robot.SetControl replaces them

#3361. 2026-11-28: createJointTorqueLoads and jointLoadUserFunctionList removed with jointTorque0List/1List; robotDeprecatedJointLoadsTest checks the removal. [log](exudynRevisionLog1.15.md#rg1-9-1)

#3801: resolving it kept its deferral, which the store refuses; resolve and close end a deferral now.

#### **CLOSED_RG1.9.2** The remarks under construction and under development: removed where the feature is complete and tested, replaced by its limitation, or a test added first

#3805. Evaluated 2026-11-29 (the remarks in definitions/, python/exudyn, docs/manual and the examples; the number of test models using the feature in brackets); proposed to the maintainer:

- **Out of date, the remark goes** (complete and tested): ObjectANCFThinPlate "under construction" in the table of the finite elements (itemKindDefinitions.py; revisions.md says it is done) [12]; ObjectBeamGeometricallyExact "under development" in the same table [39]; the comment "VelocityVerlet: still under development" in particlesSilo.py (done with #3377) [6]; CreateSymbolicUserFunction [43] - ConvertFunctionToSymbolic is called "internal" instead; "ObjectKinematicTree is still under development" in Robot.CreateKinematicTree [20]; addEdges of graphics.Sphere [30]; the module notes of signalProcessing.py (four filter, FFT and interpolation functions) [2]; symbolicUserFunctionMasses.py, if symbolicUserRigidBodiesTest covers its formulation.
- **Says what it is instead**: MainSystem and SystemContainer GetDictionary/SetDictionary ("[UNDER DEVELOPMENT] ... todo: and state"): they copy the system data and the user functions, not the state, and refuse GeneralContact and Python user functions (pickleCopyMbs and 7 more test it); Robot.InterpolateHTs: the interpolation it does, without "may be changed to logSE3"; the headers of artificialIntelligence.py and rosInterface.py ("under construction (2022-05)"): what they support; rosInterface with RG11.15.
- **Needs a test first, then the remark goes or names the limitation**: ObjectConnectorRollingDiscPenalty with an inclined disc axis and ObjectContactConvexRoll, against ObjectJointRollingDisc at a high contact stiffness [11, 2]; ObjectANCFBeam in shear and torsion against the Timoshenko beam and ObjectBeamGeometricallyExact, its limitations (the tangent jumps at the nodes) kept [21]; processing.Minimize, no test model [0]; processing.GeneticOptimization [2], the unused arguments named; robotics.mobile.MobileKinematics, forward against inverse kinematics [0]; robotics.special StiffnessManipulability, DynamicManipulability, CalculateAllMeasures (author M. Sereinig) against a planar two-link robot [0] - or kept with the author's status.
- Not part of it: "experimental" settings and exu.experimental, which are experimental by intent.

2026-11-29 (maintainer: the lists accepted, with robotics.special tested against expected values, ObjectConnectorRollingDiscPenalty compared with the disc joint, ObjectContactConvexRoll with another convex contact of the same shape): done in part - the out-of-date remarks removed, GetDictionary/SetDictionary, InterpolateHTs and the header of artificialIntelligence.py say what they do; roboticsManipulabilityTest (the four measures against the closed form and central differences; StiffnessManipulability with a singular joint stiffness failed with a NameError, fixed) and rollingContactComparisonTest (the penalty disc against the joint to 1e-5; the convex roll of spherical profile against ObjectContactSphereTriangle, as a fine polytope with ObjectContactConvexConvex loses energy at every facet and takes minutes; the roll needs 1e-4 s steps when it sticks, now in its description), see [log](exudynRevisionLog1.15.md#rg1-9-2-a). Open: ObjectANCFBeam in shear and torsion, processing.Minimize and GeneticOptimization, robotics.mobile.MobileKinematics; rosInterface.py with RG11.15.

2026-11-30: the remaining tests - ANCFBeamShearTorsionTest (shear against Timoshenko and ObjectBeamGeometricallyExact, torsion against T L/GJ; no shear locking, the linear element too stiff in bending by the factor 1-1/(4n^2), both too stiff in torsion by the shortened slopes; the limitation is now in its description), processingOptimizationTest (Minimize: the bounds of enforceBounds clamped also in the returned optimum, the progress without stored values; GeneticOptimization: numberOfGenerations < 1 refused, useDispyWebMonitor=False honoured; the unused arguments named in the docstrings), roboticsMobileKinematicsTest (against the closed form of the rollers and a simulated platform; lx and ly are half the track and the base, ROSMobileManipulator.py passed the full ones, an invalid wheeltype raises a ValueError); see [log](exudynRevisionLog1.15.md#rg1-9-2-b). rosInterface.py stays with RG11.15. Not in the lists: the GeneralContact remarks "under development" in introductionAdvanced.md and theoryContact.md.

#### **CLOSED_RG1.9.3** Inspect and ComputeItem in the general part of the MainSystem reference

#3859. Maintainer 2026-12-03: Inspect is listed under the objects, but belongs to the general MainSystem functions, around Assemble.

Done 2026-12-03: both after Reset in the general functions. [log](exudynRevisionLog1.15.md#rg1-9-3)

#### **CLOSED_RG1.9.4** Deprecations clearly marked where the reader meets them: item and settings tables, docstrings, function references

#3860. Maintainer 2026-12-03: the deprecation of rotationMarker0/1 and alternativeConstraints of ObjectJointGeneric must be much clearer (boldface or capitals); check the other deprecations, in the documentation and in the code.

Done 2026-12-03: one note **DEPRECATED** (since, removed in): advice, from Deprecated.Note(), at the start of every row, list entry, reference entry and docstring of a deprecated name; alternativeConstraints declared deprecated; the gaps of the warnings in RG1.9.5. [log](exudynRevisionLog1.15.md#rg1-9-4)

#### **CLOSED_RG1.9.5** Every declared deprecation warns; the deprecations stated only in text declared

#3862. Found by RG1.9.4: seven declared deprecations do not warn at use, three are deprecated only in their text; checkDeprecations.py checks one direction only.

Done 2026-12-03: the seven warn; localPosition of MarkerBodyRigid and MarkerKinematicTreeRigid declared (warns; about 520 uses migrated to localHT - against the decision of 2026-10-31 of no warning yet, asked), MarkerRotationMode.Standard as a deprecated enum value; checkDeprecations checks both directions. [log](exudynRevisionLog1.15.md#rg1-9-5)

Maintainer 2026-12-03: the deprecation warning of localPosition accepted for this version (the warning can be switched off).

#### **CLOSED_RG1.9.6** The Create functions use localHT for their rigid body markers

#3866. Found by RG11.18: the rigid body markers of ItemMarker still with the deprecated localPosition. Done 2026-12-03. [log](exudynRevisionLog1.15.md#rg1-9-6)

#### **CLOSED_RG1.9.7** definitions/README.md: how a description writes a list

#3969. Done 2026-12-09: a description writes a list as a flat Markdown list, as the converter makes it; the LaTeX lists are rejected by checkDefinitions. [log](exudynRevisionLog1.15.md#rg1-9-7)

#3969, found by RG15.8.4: checkDefinitions refuses the LaTeX lists and the descriptions use Markdown lists; the section Writing a description says nothing on lists. S.

#### **CLOSED_RG1.9.8** test_extensionAnnotations on Python 3.14 and later: the union annotations in both forms

#3968. Done 2026-12-09: the union annotations compared in the form Union[...], into which A | B is turned; checked in Python 3.12, 3.14 and 3.15. [log](exudynRevisionLog1.15.md#rg1-9-8)

#3968, found by the sub-agents of RG15.7.17 and RG15.8 in venvP314 and venvP315: the cases CreateMassPoint and CreateRigidBody compare with Union[...], newer Pythons print dict | ObjectIndex; the comparison normalized, so that the version matrix of RG1.12 passes. S.

#### **CLOSED_RG1.9.9** Two pytests on Python 3.11: eval in a comprehension, the traceback of a cause

#4038. Found in RG16.16.9 (venvP311): test_graphicsRegression.testTheMostUsedSettings and test_exceptions.test_theCauseKeepsTheTracebackIntoTheUserFunction. S. Done 2026-12-11 (agent): the graphics test reads the default settings by getattr instead of eval in a comprehension; the exception of a failing user function keeps its traceback as the cause also on Python 3.11 (pybind11 keeps it apart from the value there). [log](exudynRevisionLog1.15.md#rg1-9-9)

#### **CLOSED_RG1.9.10** test_testModels.py skips the models whose optional package is missing, as runTestSuite.py does

#4046. Found in RG16.16.8: without ngsolve or h5py five models fail in pytest. S. Done 2026-12-11: test_testModels.py skips a model that fails for a missing package of the [tests] extra through testRunnerTools.MissingTestsExtraPackage(), as runTestSuite.py does; test_urdfRobotData.py skips with a roboticstoolbox older than 1.5. [log](exudynRevisionLog1.15.md#rg1-9-10)

#### **CLOSED_RG1.9.11** pyproject.toml: roboticstoolbox-python with the lower bound 1.5 that LoadURDFrobot needs

#4050. Found in RG1.9.10 (venvP313 has 1.1.1). S. Done 2026-12-11: roboticstoolbox-python>=1.5 in the [all] extra. [log](exudynRevisionLog1.15.md#rg1-9-11)

#### **CLOSED_RG1.9.12** The reference of exudyn.cUtilities: the free functions after the class Surface under its heading

#4057. Found in RG16.15.3. S. Done 2026-12-11: a heading "Functions of shapes and meshes" before the free functions. [log](exudynRevisionLog1.15.md#rg1-9-12)

#### **CLOSED_RG1.9.13** constraintScalingStiffTest.py failed once in pytest with -n 16

#4058. Found in RG16.16.10 (venvP312); passes alone. S. Closed 2026-12-11, not reproducible: 152 concurrent runs bit-identical, pytest -n 16 passed. [log](exudynRevisionLog1.15.md#rg1-9-13)

#### **CLOSED_RG1.9.14** Commented-out code of the renderer: GlfwClient.cpp, GlfwClientExtended.cpp, rendererPythonInterface.cpp

#4064. Found in the cleanup review of RG6. S. Done 2026-12-11: about 320 lines of commented-out code removed from GlfwClient.cpp, GlfwClientExtended.cpp and rendererPythonInterface.cpp; six reasons kept as one sentence each; no change of behaviour (#4064). [log](exudynRevisionLog1.15.md#rg1-9-14)

#### **CLOSED_RG1.9.15** GlfwRenderer::MouseSelect ignores its arguments mouseX and mouseY

#4065. Found in the cleanup review of RG6. S. Done 2026-12-11: MouseSelect selects at its arguments mouseX, mouseY; the callers pass the mouse coordinates, the copy RenderStateMachine::selectionMouseCoordinates is gone; no change of behaviour (#4065). [log](exudynRevisionLog1.15.md#rg1-9-15)

#### **CLOSED_RG1.9.16** Issue numbers in the docstrings of the Python library, and a check in checkAll.py

#4066. Found in the cleanup review of RG6: about 450 against CLAUDE.md rule 7. M. Done 2026-12-11: about 480 issue numbers removed from the docstrings of python/exudyn and the published descriptions of definitions/; checkAll.py fails on new ones. [log](exudynRevisionLog1.15.md#rg1-9-16)

#### **CLOSED_RG1.9.17** Python warnings: the event key out of the header, short messages, keys that name the condition

#4067. Proposed in the session of RG16.16.19 and agreed by the maintainer 2026-12-11: 'Python WARNING [file, line]: message', the key only in the note of further counted warnings and in exudyn.diagnostics.warnings (PyWarning, Stdoutput.cpp); the messages of the library one or two lines, the explanation in the docstrings; keys naming the condition (FEM.interfacesDefaultRBE2, FEM.basisLacksCentrifugalStretch). No test result changes. S. Done 2026-12-11: the key out of the header of a Python warning, 13 long messages of the library shortened to one or two lines, 41 keys renamed and 4 split so that each names its condition; no result changed. [log](exudynRevisionLog1.15.md#rg1-9-17)

#### **CLOSED_RG1.9.18** The stubs cMath.pyi, cUtilities.pyi and cFEM.pyi in the wheel

#4069. Found in RG15.7.29. S. Done 2026-12-11: the package data of setup.py is `*.pyi` and `py.typed`; the wheel has the stubs of cMath, cUtilities and cFEM. [log](exudynRevisionLog1.15.md#rg1-9-18)

#### **CLOSED_RG1.9.19** The release notes of closed 1.15 issues name exudyn.cFEM

#4074. Found in RG15.7.29: the releaseNotes of the closed issues corrected through the tracker. S. Done 2026-12-11: six releaseNotes and one title corrected by `issue modify --force`, CHANGELOG regenerated. [log](exudynRevisionLog1.15.md#rg1-9-19)

#### **CLOSED_RG1.9.20** The TOC of the type definitions and of the items reference manual sorted alphabetically

#4121. Maintainer 2026-12-12. S. Done 2026-12-12: the 22 enums of the type definitions (pybindEnums.py) and the items of each kind of the reference manual (itemDocsEmitter, materialEmitter: materials before laws) in alphabetical order; general pages stay first. [log](exudynRevisionLog1.15.md#rg1-9-20)

#### **CLOSED_RG1.9.21** The text of buttons, sliders and labels sits above the middle of the element

#4123. Moved to RG4.94 (maintainer 2026-12-12: a graphics or bug step, not of the release cleanup).

#### **CLOSED_RG1.9.22** Long text of an element is not clipped

#4124. Moved to RG4.95 (maintainer 2026-12-12: a graphics or bug step, not of the release cleanup).

#### **CLOSED_RG1.9.23** A label function that raises warns after every frame

#4125. Moved to RG4.96 (maintainer 2026-12-12: a graphics or bug step, not of the release cleanup).

#### **CLOSED_RG1.9.24** The common parameters of the sensors in one place

#4126. Moved to RG4.97 (maintainer 2026-12-12: a graphics or bug step, not of the release cleanup).

#### **CLOSED_RG1.9.25** CMS.py: the duplicated helpers merged (#4156)

#4156. Found in the cleanup review of RG15.7. M.

Done 2026-12-14: the duplicated helpers of CMS.py merged (negative shift, second moment, set-or-append, _RowsDependent, fieldsGiven, load columns, tie rows, dense of modal.py, eigenmodes with/without ties); two GetInterface models move by round-off (6e-16), no reference changed. [log](exudynRevisionLog1.15.md#rg1-9-25)

#### **CLOSED_RG1.9.26** CMS.py scales modes by the signed maximum (#4157)

#4157. Found in the cleanup review of RG15.7. S. Done 2026-12-13: the static modes of RBE3 and FlexibleIE scaled by their largest displacement magnitude; no reference moved, a case in mm with a negative largest displacement checked in hurtyCraigBamptonModesTest. [log](exudynRevisionLog1.15.md#rg1-9-26)

#### **CLOSED_RG1.9.27** ngsolveInterface.py: duplicated material code, swallowed kwargs, GetNodesOfNGsolveBoundary, SecondOrder twice (#4158)

#4158. Found in the cleanup review of RG15.7; testable in venvP314. M.

Done 2026-12-14: one implementation of the Lame parameters, Strain2Stress, the material coefficient functions and the boundary loop; unknown kwargs of ImportMeshFromNGsolve and GetNodesOfNGsolveBoundary deprecated; SecondOrder twice broke CreateNonlinearFEMObjectGenericODE2NGsolve(meshOrder=2), now called once; FEMmaterialArgumentsTest extended. [log](exudynRevisionLog1.15.md#rg1-9-27)

#### **CLOSED_RG1.9.28** FEM: the missing and malformed Args of the older readers and node functions (#4159)

#4159. Found in the cleanup review of RG15.7. S. Done 2026-12-13: the Args of the Ansys text readers, the node search functions and of color, warnNodeSets, tolerance and rigidBodyNodeType. [log](exudynRevisionLog1.15.md#rg1-9-28)

#### **CLOSED_RG1.9.29** ReadMatrixFromAnsysMMF ignores the Matrix Market header (#4160)

#4160. Found in the cleanup review of RG15.7. S. Done 2026-12-13: ReadMatrixFromAnsysMMF reads the header: general files unmirrored, symmetric and skew-symmetric ones mirrored, the array format refused; ansysMatrixMarketTest.py against scipy.io.mmread. [log](exudynRevisionLog1.15.md#rg1-9-29)

#### **CLOSED_RG1.9.30** One check of the parametric stiffening data for the Campbell diagram and AddObjectFFRFreducedOrder (#4162)

#4162. Found in the cleanup review of RG16.16. S.

Done 2026-12-14: one helper `_CheckParametricStiffening` with an optional axis for the Campbell diagram and AddObjectFFRFreducedOrder, which now refuses a stored rotationAxis other than 0, 1 or 2 (taken as z for -1 before); femParametricStiffeningTest.py (6) checks the messages.

[log](exudynRevisionLog1.15.md#rg1-9-30)

#### **CLOSED_RG1.9.31** ComputeMassAndStiffnessMatrices(prestressState) without the linear stiffness it discards (#4163)

#4163. Found in the cleanup review of RG16.16. S.

Done 2026-12-14: with prestressState only the mass matrix of the system is computed (MainSolverStatic), M and K bitwise as before; 139587 coordinates of Tet10 in 1.21 s instead of 3.12 s.

[log](exudynRevisionLog1.15.md#rg1-9-31)

#### **CLOSED_RG1.9.32** Leftovers of the FFRF texts: commented-out code of CObjectFFRFreducedOrder.cpp, solver.md, the year of Holzinger et al. (#4164)

#4164. Found in the cleanup review of RG16.16. S. Done 2026-12-13: the commented-out code of the access-function Jacobians of CObjectFFRFreducedOrder.cpp removed; solver.md says that ObjectFFRFreducedOrder runs with the explicit Lie group integration on NodeRigidBodyRotVecLG, tested in ffrfGeometricStiffeningTest.py (7); Holzinger et al. cited as Multibody System Dynamics 68 (2026) everywhere; the header line of FEMredesign.md was already gone. [log](exudynRevisionLog1.15.md#rg1-9-32)

#### **CLOSED_RG1.9.33** An internals page for the stiffening of reduced bodies, FEMredesign.md section 5 reduced to what is open (#4165)

#4165. Found in the cleanup review of RG16.16. M.

Done 2026-12-14: internals/reducedStiffening.md (the files, the geometric and the parametric stiffening, the force and Jacobian of ObjectFFRFreducedOrder, the reduced Campbell diagram, decisions, tests); FEMredesign.md section 5 reduced to the open points (P9 accelerations, the R4 test variants, a new stiffness matrix not clearing the stiffening, P17), R0-R6 kept as names. [log](exudynRevisionLog1.15.md#rg1-9-33)

#### **CLOSED_RG1.9.34** The ROS 2 design notes into the internals: internals/ros2.md (#4166)

#4166. Maintainer 2026-12-13: the ROS 2 examples tested by hand in several terminals work as expected; the design notes have served. S. Done 2026-12-13: docs/dev/internals/ros2.md from ROS2transition.md and ROS2tests.md, which are removed; the references updated (#4166). [log](exudynRevisionLog1.15.md#rg1-9-34)

#### **CLOSED_RG1.9.35** ReadElementsFromAnsysTxt maps node numbers as number-1 (#4172)

#4172. Found in RG1.9.28. S.

Done 2026-12-14: ReadElementsFromAnsysTxt maps the element nodes through nodeNumbers, FEMmodel.ReadNodalCoordinatesFromAnsys stores the node numbers in metaData['nodeLabels'] and ReadElementsFromAnsys passes them; ansysTextMeshRotorTest.py with an export with gaps. [log](exudynRevisionLog1.15.md#rg1-9-35)

##### **CLOSED_RG1.9.35.1** ReadMatrixDOFmappingVectorFromAnsysTxt maps the node numbers through the numbers read with the nodes (#4205)

#4205. Found in RG1.9.35. S.

Done 2026-12-14: ReadMatrixDOFmappingVectorFromAnsysTxt takes nodeNumbers, the matrix readers of FEMmodel pass metaData['nodeLabels']; checked in ansysTextMeshRotorTest.py. [log](exudynRevisionLog1.15.md#rg1-9-35-1)

#### **CLOSED_RG1.9.36** FEM texts: unused verbose, Args of GetNodesOnCylinder/Circle, the APDL note, the count of spurious Hex20 modes (#4173)

#4173. Found in RG1.9.28 and the cleanup review of RG15. S.

Done 2026-12-14: verbose of the Ansys node readers deprecated (removed in 2031); Args of GetNodesOnCylinder and GetNodesOnCircle; the APDL note of ReadMatrixFromAnsysMMF as prose; the spurious Hex20 modes measured (n + 1 in a straight row of n elements, one in a curved row) and said so on the item page and in internals/solidElements.md. [log](exudynRevisionLog1.15.md#rg1-9-36)

#### **CLOSED_RG1.9.37** The design notes solidElements.md and surfacePressure.md into the internals (#4174)

#4174. Proposed by the cleanup review of RG15; moves and deletes tracked files: waits for the maintainer. S.

Done 2026-12-14: the two design notes deleted; their facts in internals/solidElements.md (renamed from solidTetrahedra.md; sections 1, 5, 10) and internals/surfaces.md (new section 7, the pressure on a surface); the links in 15 files follow the new name. [log](exudynRevisionLog1.15.md#rg1-9-37)

#### **CLOSED_RG1.9.38** Overlapping solid tests merged and renamed (#4175)

#4175. Proposed by the cleanup review of RG15. S-M.

Done 2026-12-14: loadSurfacePressureTest.py merged into solidFEMPressureTest.py (result unchanged); femSolidElementTypesTest.py renamed femModelElementTypesTest.py; the four solidFEMMixedMesh*Test.py kept separate (no sibling helpers in the test folders; the builders differ), a shared builder in modelLibrary.py or FEMmodel left as an option. [log](exudynRevisionLog1.15.md#rg1-9-38)

#### **CLOSED_RG1.9.39** _solidElementPoints from exudyn.cFEM, builtTypes renamed (#4176)

#4176. Proposed by the cleanup review of RG15. S.

Done 2026-12-14: exudyn.cFEM.ElementTypeInfo(numberOfNodes) gives the table of SolidElementInfo; nonlinear.py reads the integration points from it instead of its own copy; builtTypes / numberOfBuiltTypes renamed solidElementTypes / numberOfSolidElementTypes. [log](exudynRevisionLog1.15.md#rg1-9-39)

#### **CLOSED_RG1.9.40** A new stiffness matrix of a FEMmodel clears the mode basis and the stiffening data of the old one (#4198)

#4198. Found in RG1.9.33. S.

Done 2026-12-14: massMatrix and stiffnessMatrix of FEMmodel are properties whose setters clear modeBasis (with the stiffening and the hyper-reduction), eigenValues and postProcessingModes; tested in femParametricStiffeningTest.py. [log](exudynRevisionLog1.15.md#rg1-9-40)

##### **CLOSED_RG1.9.40.1** ComputeParametricStiffeningMatrices with basisFunction keeps the eigenvalues of the reference stiffness (#4203)

#4203. Found in RG1.9.40. S.

Done 2026-12-14: ComputeParametricStiffeningMatrices restores eigenValues with the stiffness after the tangents of basisFunction; checked in femParametricStiffeningTest.py. [log](exudynRevisionLog1.15.md#rg1-9-40-1)

#### **CLOSED_RG1.9.41** The free vibration of femHyperReducedForceTest removed: femReducedSolidForcesTest runs the same with the item (#4199)

#4199. Found in the cleanup review of RG16. S.

Done 2026-12-14: the free vibration of the prototype removed from femHyperReducedForceTest.py (femReducedSolidForcesTest.py runs it with the item); its result 0.0776 -> 0.0524; FEMmodes.md, revisions.md and internals/reducedNonlinear.md name the free vibration at femReducedSolidForcesTest.py. [log](exudynRevisionLog1.15.md#rg1-9-41)

#### **CLOSED_RG1.9.42** ObjectFFRFreducedOrderInterface saves the hyper-reduction with the stiffening, so that a loaded interface allows hyperReduction=True (#4200)

#4200. Found in the cleanup review of RG16. S.

Done 2026-12-14: the interface file has 'hyperReduction', the parameters of ObjectReducedSolidForces; a loaded interface adds the body with hyperReduction=True, identical to the original (femReducedSolidForcesTest.py, NPZ/PKL/HDF5). [log](exudynRevisionLog1.15.md#rg1-9-42)

#### **CLOSED_RG1.9.43** _SolidMaterialOf out of CMS.py, so that nonlinear.py does not import CMS.py (#4201)

#4201. Found in the cleanup review of RG16. S.

Done 2026-12-14: `_SolidMaterialOf` moved to nonlinear.py (not misc.py, as it tests `_KirchhoffMaterial`), nonlinear.py imports nothing of CMS.py; no behaviour change. [log](exudynRevisionLog1.15.md#rg1-9-43)

#### **CLOSED_RG1.9.44** A cheaper tangent of ObjectReducedSolidForces: the sampled elements in parallel, or the projection without the dense element tangent (#4202)

#4202. Found in the cleanup review of RG16. M.

Done 2026-12-14: measured - the projection, not K_e, is the cost, mostly the range checks of the matrix access; raw pointers in the inner loops and no damping work without Rayleigh damping: the Jacobian 2.2 to 3 times, the force 1.4 times faster, results identical; the projection from the integration points and a parallel loop do not pay. [log](exudynRevisionLog1.15.md#rg1-9-44)

#### **CLOSED_RG1.9.45** The GeneralContact remarks under development: removed where tested, replaced by the limitation, a test of implicit integration with friction added first (#4206)

#4206. The three remarks of introductionAdvanced.md and theoryContact.md and the bracketed notes of the contact list, evaluated as RG1.9.2 did for the other remarks.

Done 2026-12-14: implicit with friction works and is tested against RK44 for sphere-sphere, sphere-triangle, ANCFCable2D-circle and spheres on a cable (generalContactImplicitFrictionTest); the remarks removed, the limitations stated (ANCFCable2D friction needs a large frictionProportionalZone implicitly; the end of a contact in the implicit solvers); the ANCF friction Newton failure is RG1.9.46.

#### **CLOSED_RG1.9.46** ANCFCable2D-circle contact with friction: the implicit solvers do not converge with a small frictionProportionalZone when the circle starts to roll

#4207. Found by RG1.9.45; the presumed cause is the sliding decision per segment by its largest relative velocity (CContactHelpers.h); model (C) of generalContactImplicitFrictionTest with frictionProportionalZone 0.01 reproduces it. Also: keepContactWhilePenetrating does not act on ANCFCable2D.

Done 2026-12-14: the friction mode of the ANCFCable2D-circle contact decided per integration point instead of per segment (a rolling contact passes zero relative velocity inside a segment); the implicit solvers converge down to frictionProportionalZone 0.001 m/s; keepContactWhilePenetrating acts on the ANCFCable2D contact; model (C') in generalContactImplicitFrictionTest. [log](exudynRevisionLog1.15.md#rg1-9-46)

#### **CLOSED_RG1.9.47** A hidden render window gets the size asked for at a high display scaling: the image tests pass with the laptop screen alone (#4286)

#4286. Found 2026-12-19 (maintainer: fix the pytest failures when the screen is off): test_rendererImages and test_rendererScenes got images 348 instead of 320 pixels wide at 300 % scaling, the title bar of a decorated window setting its minimum width.

Done 2026-12-19: hidden render windows are created undecorated (GlfwClient.cpp); both tests pass at 300 % scaling. [log](exudynRevisionLog1.15.md#rg1-9-47)

### **CLOSED_RG1.10** Before the transition: README.rst with the highlights of 1.15, those of 1.14 removed

As revision2026c step RG1.6: a short list of what is new to use in 1.15, each with one line and a link to its manual section, and the GIFs of new examples.

Done 2026-12-14: README.rst with eleven highlights of 1.15 linked to the manual, those of 1.14 removed; no new GIFs exist, the FlexBodyDemo row stays.

### **OPEN_RG1.11** Closing the plan: the closed steps in the log; revisions.md revised once - the new features in short sections with links and examples, the changes and deprecations as detailed as now, by topic

As revision2026c step RG1.7.

2026-12-23: revisions.md revised - the section Version 1.15 by topic, the new features short with their links, a table of the deprecations; maintainer: looks good. Open: the plan into the log, with the transition (RG1.13) after the release. [log](exudynRevisionLog1.15.md#rg1-11)

### **OPEN_RG1.12** The release 1.15: the minor version bump, the manual GUI check, the rehearsal on GitHub, the wheels on GitHub and PyPI

docs/dev/RELEASE.md and docs/dev/GUI_MANUAL_CHECK.md; the name of 1.15 is planned in releases.json (Pastorius). The logs of the release (test suites of every platform, both modules, the performance tests, the examples) as for 1.14.6. From the cleanup review of RG2: #3925 (the release run compiles the C++ export of symbolicSystemExportTest) and #3926 (UnresolvedOnLinuxFastModule and the macOS entry of objectFFRFreducedOrderTest re-measured by the runs of the release).

2026-12-23 (maintainer): the tracker in release mode and the minor bump to 1.15.0 (Pastorius); exudev minimal and the gates pass. Next the release run of RELEASE.md, the tag, the wheels.

#### **CLOSED_RG1.12.1** The release run compiles the C++ export of symbolicSystemExportTest

#3925, from the cleanup review of RG2.

Done 2026-12-07: exudev release (build --complete with the release checks) passes --compile-exports to the suites of the default module; RELEASE.md says so. [log](exudynRevisionLog1.15.md#rg1-12-1)

#### **CLOSED_RG1.12.2** The representations of the settings and of exudyn.special; special.beams into the beam

#4244, #4245, #4246. Maintainer 2026-12-17: print(simulationSettings.solution) and the other settings structures show the members of a substructure without indentation and the class name twice; special.renderer misses its read-only values, special.solver does not indent its groups; special.beams.geometricallyExactLumpedMass becomes a parameter of ObjectBeamGeometricallyExact, without deprecation. S.

Done 2026-12-17 (#4244, #4245, #4246 resolved): the generated Print of a structure writes its members, then each substructure indented below its name (PrintMembers), the representation without the class name twice; special.solver indents multithreading and eigenSparse, special.renderer adds its read-only values, special composes the representations of its groups; ObjectBeamGeometricallyExact.lumpedMass, special.beams removed. [log](exudynRevisionLog1.15.md#rg1-12-2)

#### **CLOSED_RG1.12.3** The manual on the renderer; the warnings of the documentation build

#4247, #4248. Maintainer 2026-12-17: the renderer is not minimalistic any more and draws more than 10 million triangles; ros2.md in no toctree, two links of the internals to the unpublished FEMredesign.md. S.

Done 2026-12-17 (#4247, #4248 resolved): GUI.md says what the renderer is for and that fewer triangles still draw faster; ros2.md in the toctree of the internals, FEMredesign.md cited as a path. [log](exudynRevisionLog1.15.md#rg1-12-2)

#### **CLOSED_RG1.12.4** The settings of EigenSparse into simulationSettings; exudyn.special as a dictionary; new parameters proposed first

#4253, #4254, #4255, #4256. Maintainer 2026-12-17: special.solver.eigenSparse moves into simulationSettings.linearSolver, without deprecation and with a note in revisions.md; GetDictionary/SetDictionary for exudyn.special as for exudyn.config; test_specialBeams.py renamed; a new parameter of the settings, exudyn.config, exudyn.special or exudyn.experimental needs an evaluation of place and name, a proposal and approval (CLAUDE.md). S.

Done 2026-12-17 (#4253-#4256 resolved): simulationSettings.linearSolver.eigenSparse (EigenSparseSettings) with the six settings, read by the sparse matrix through the settings of the solve; exudyn.special.solver.eigenSparse removed; exu.special.GetDictionary/SetDictionary with the 19 settable flags by group, test_specialDictionary.py checks that every settable attribute is in it; test_geometricallyExactBeamLumpedMass.py; CLAUDE.md (Ask before) and CODING_STYLE.md section 1. [log](exudynRevisionLog1.15.md#rg1-12-4)

#### **CLOSED_RG1.12.5** The GitLab pipeline of d5a1f1dd: wheels_linux and sanitizers_linux

#4338, #4339. Maintainer 2026-12-21: the failed jobs fixed (logs in tmp/gitlabRunsFailed). S.

#4338 resolved 2026-12-21: roboticsMobileKinematicsTest and convexEdgeContactTest differed by 6e-4 and 9e-4 on the runner (QEMU CPU without FMA: the Sandybridge kernel of OpenBLAS); reproduced on Windows with OPENBLAS_CORETYPE=Sandybridge to the last bit; MobileKinematics and the test compute without @, the same bits with every kernel, references re-recorded. #4339: Pybind_manual_classes.cpp failed without a message (6.6 GB and a 200 MB object with -g, measured in WSL); the sanitizer flags -g1 (4.5 GB, 110 MB, the line tables the reports need), disk and memory printed when the build fails; #4339 resolved: the WSL run with -g1 625 test models and 134 mini examples, no findings, an ASan report of a test program still with file and line; the next GitLab pipeline confirms both. [log](exudynRevisionLog1.15.md#rg1-12-5)

#### **OPEN_RG1.12.6** test_modernRenderer: the image of exportImages.imageSize sometimes at the window size, watched in the release runs (#4275)

#4275, formerly RG28.11.1 (moved when RG28.11 was closed, maintainer 2026-12-22). Seen once in three runs in the gates of RG1.16.5, not since (about ten gate runs on 2026-12-22). S.

#### **CLOSED_RG1.12.7** The item descriptions checked again against the changes of their code (72 items) (#4351)

checkDescriptions.py of build --complete found 72 items with a changed implementation since their last check. The diffs of their code since the check date reviewed item by item; the descriptions corrected where they no longer match; the items marked.

#### **CLOSED_RG1.12.8** The renderer test of the long scene on the software rasterizers of the GitHub rehearsal: no faces in one plane (#4353)

Rehearsal run 51030780452: testRendererLongScenes[modern] zEnd failed on Linux (Mesa) and Windows (WARP), the rail lying in the plane of the strip. Reproduced locally with WARP (1.73 %); the rail and the boxes lifted; references recorded on Direct3D 11; WARP agrees to 0.02 %.

#### **CLOSED_RG1.12.9** contactPrimitivesTableTest a known difference on macOS arm64 with the local-frame modified Newton (#4355)

Found by the GitHub rehearsal of 1.14.584 (run 51052896059): the only failure of the macOS wheel, 2.4e-5 against the tolerance 1e-7; into UnresolvedOnMacOS() as convexEdgeContactTest.

#### **CLOSED_RG1.12.10** test_modernRenderer: the selection waits for the render thread on the software rasterizer of the GitHub rehearsal (#4356)

Found by the second GitHub rehearsal of 1.15 (run 51101509273): the selection of the modern renderer empty on Mesa llvmpipe after a fixed wait of 0.3 s; the test waits for the expected state, at most 5 s.

#### **OPEN_RG1.12.11** The two minor findings of the macOS GUI check of 1.15: the Record frames button, Shift + wheel in the scope (#4357)

#4357, from the manual GUI check on macOS (S1, C2); maintainer 2026-12-23: one issue, not fixed for the release 1.15 - goes into the plan 1.16.

#### **CLOSED_RG1.12.12** The test artifacts of the GitHub wheels without the tracked logs of earlier releases (#4358)

#4358, from the rehearsal of 1.14.587.dev1 (maintainer 2026-12-23): the merged artifacts held the 88 tracked logs of 1.9.0 to 1.14.6 besides the logs of the run. Changes .github/workflows/wheels.yml - asked first.

Done 2026-12-23 (#4358 resolved): the Windows and macOS jobs remove the tracked logs before the build. [log](exudynRevisionLog1.15.md#rg1-12-12)

#### **CLOSED_RG1.12.13** The performance tests of build --complete: two references after the connector Jacobians, the near-plane benchmark on the list of models run by hand (#4359)

#4359, from build --complete of 1.14.587.dev1 (2026-12-23).

Done 2026-12-23 (#4359 resolved): two references re-recorded after #4319, the near-plane benchmark on the list of models run by hand. [log](exudynRevisionLog1.15.md#rg1-12-13)

#### **CLOSED_RG1.12.14** The release run of 1.15.0: the AVX2 references renewed, the recorder reads names cut in the log table (#4360)

#4360, from exudev release --tag of 1.15.0 (2026-12-23).

Done 2026-12-23 (#4360 resolved): the AVX2 references recorded again, the recorder reads cut names. [log](exudynRevisionLog1.15.md#rg1-12-14)

(The release stays 1.15.0: the first resolution after the bump carries micro 0.)

#### **CLOSED_RG1.12.15** Thin vertical lines in the texts of the modern renderer, before the release on GitHub (#4361)

#4361, found by the maintainer 2026-12-23 (screenshot; not in 1.14.218, visible in 1.14.492); likely the font atlas of e80e500cd: cells without a gap and a linear sampler. Fixed before the release on GitHub; the release run then again.

Done 2026-12-23 (#4361 resolved): the marker of the background cell tested as u < -0.5, a gap between the cells of the font atlas, a test with multisampling; checked by the maintainer. [log](exudynRevisionLog1.15.md#rg1-12-15)

#### **CLOSED_RG1.12.16** The icon bar of the modern renderer without icons at a start with the raytracer (#4362)

#4362, from the GUI check of 1.15 on Windows by the maintainer (texturesExample.py), 2026-12-23.

Done 2026-12-23 (#4362 resolved): PresentImage uploads the textures; a test of a start with the raytracer. [log](exudynRevisionLog1.15.md#rg1-12-16)

### **OPEN_RG1.13** The transition to the plan of the next release: the open steps moved, the plan a record with its texts in the log, planManager.py on the new plan

As revision2026c step RG1.8: docs/revision/exudynRevisionPlan1.16.md and its log; the record of this plan and the texts of its steps in its log; planManager.py, CLAUDE.md, docs/dev/WORKFLOW.md and the citations of the open steps.

Maintainer 2026-12-22: after the release, as revision2026c step RG1.8; the groups RG1-RG15, RG18 and RG30-RG34 go into the plan 1.16 (RG32 with the open points of hydraulicsAndRopes.md, as a hydraulics group); the design notes stay.

### **CLOSED_RG1.14** Python 3.10 dropped from 1.14.7 on: wheels, CI, release runs and requires-python from 3.11

#3799. 2026-11-28: requires-python >=3.11, no cp310 in the workflows, GitLab, manylinuxBuild.sh and exudev --py all; the tomli fallback gone. [log](exudynRevisionLog1.15.md#rg1-14)

### **CLOSED_RG1.15** The macOS wheels on GitHub on one runner

#4257. Maintainer 2026-12-17: macOS runners on GitHub get rare, and a macOS build with setup.py takes 10 minutes on one; the jobs of all Python versions, their tests and the renderer images on macOS go to a single runner, one after the other. The fast module stays out of the macOS wheels (D22, #3813). Changes under .github/workflows/, approved by the maintainer before they are made. S-M.

Done 2026-12-17 (#4257 resolved): wheels.yml builds macOS in the job build_wheels_macos on one macos-15 runner, cp311-cp315 in one cibuildwheel call, with the test logs and the renderer tests (Metal and OpenGL) on the cp313 wheel, the images uploaded if one fails; mergeArtifacts waits for both build jobs; RELEASE.md says 16 build jobs. Not yet run on GitHub. [log](exudynRevisionLog1.15.md#rg1-15)

### **CLOSED_RG1.16** Reduced-FEM demos: a wind turbine with rotor stiffening and a robot arm with flexible flange interfaces

#4263. Maintainer 2026-12-17, for the release and the publication: two demos in python/Examples/demos with near real-life geometry from netgen.occ. (1) A small wind turbine: three twisted blades with hub and spinner cap as one ObjectFFRFreducedOrder with geometric stiffening, a nacelle (a box with an opening for the rotor, hollow bearing plates inside) and a steel tower of hexahedra (the internal mesh function, or conical), two or three reduced bodies; a sinusoidal wind load as an additional gravity load deforms the tower; ground and support with textures; the Campbell diagram optional. (2) A lightweight robot arm on a ground mount: hollow cast links with fillets and chamfers, FlexibleIE interface modes and ObjectJointInterface at the flange faces, compared with a rigid interface; maintainer 2026-12-18: plastic links that deform visibly, with the stress contour; six axes (a wrist as the UR robots), a pick-and-place trajectory of exudyn.robotics with the analytic inverse kinematics and the forearm about horizontal, the static sag compensated by the inverse kinematics so that the payload sits on the stands. A realistic look; the images checked, then the maintainer records the animations. The leaf spring of the design is not made (a better model for the geometric nonlinearity is found later). M-L.

Closed 2026-12-21: the wind turbine, the robot arm, the drive train, the flexible gearbox and the excavator demos and their findings RG1.16.1-RG1.16.16 done (maintainer 2026-12-21: with the gearbox and the excavator demo RG1.16 is complete).

#### **CLOSED_RG1.16.1** ImportMeshFromNGsolve twice on the same NGsolve mesh

#4267. Found by the robot arm demo: the second import raises the order of the mesh again, unused nodes make the HCB modes singular. S.

#### **CLOSED_RG1.16.2** initialCenterPoint in the rotated frame

#4268. Found by the robot arm demo: with initialModelRotation not the identity, openGL.advanced.initialCenterPoint acts in the rotated frame, the description says the scene. S.

#### **CLOSED_RG1.16.3** Zero stresses of ComputePostProcessingModes with a material per element set

#4269. Found by the wind turbine demo: the native backend took {elementSet: material} for a dict of material parameters, a material of zero stiffness. S.

#### **CLOSED_RG1.16.4** shadowMapResolution rounded to a multiple of 256

#4270. Found by the wind turbine demo (maintainer 2026-12-18): a size such as 4000 loses the soft shadows; the size is rounded to the nearest multiple of 256. S.

#### **CLOSED_RG1.16.5** Raytracer: the legend boxes vanish in front of a body

#4272. Found by the wind turbine demo: in a raytraced image the color boxes of the contour legend are empty where a blade lies behind them, the text is drawn. S.

#### **CLOSED_RG1.16.6** Raytraced image without a started renderer clips near objects

#4273. Found with #4268: without renderer.Start() and without SetModelView no scene size is computed, and the objects near the camera are clipped. S.

#### **CLOSED_RG1.16.7** Wind turbine demo: stress peaks at the blade trailing edges

#### **CLOSED_RG1.16.8** A demo from a CAD assembly: the multibody model of a STEP assembly by exudyn.geometry

#4293. Maintainer 2026-12-19: a further demo that results from the features of RG30 - a STEP assembly imported, its contact pairs with the switches of the couplings (RG30.10.1), the multibody model by CreateMultibodyModel, driven and shown with a realistic look. M.

Maintainer 2026-12-20, after trying the viewer: the demo runs so that the user selects the interfaces and the body types in the viewer, and then simulates the selected model; the loads are defined in the script in the usual way. After RG30.16.

Done 2026-12-21 (#4293 resolved, sub-agent): python/Examples/demos/driveTrainFromCAD.py with driveTrainFromCAD.json - a motor, an elastomer coupling ('fem'), a two-stage gearbox of ratio 9 and an output shaft ('ffrf') with a brake, built in the script, written as STEP and read back; the user sets the body types and face roles in the GeometryViewer, closes it, and the model is simulated; the drive, gear meshes and brake are attached by face names, valid for every body type (markers of faces with a role now also on rigid bodies and the ground); ratio 9.0013, run 45-54 s. [log](exudynRevisionLog1.15.md#rg1-16-8)

#4274. Spurious peaks of the Mises stress at the trailing edges, from elements 1 mm wide and 110 mm long there; the blades should show their bending stresses, the tower lower ones (maintainer 2026-12-18). S.


#### **CLOSED_RG1.16.9** flexibleRobotArmFlanges.py in runTestExamples: no rest after the motion when the run stops early

#4314. Found in the gates of RG1.16.8 (2026-12-21): the examples test stops the solver after a short time, before the pick-and-place motion ends; the rest phase was empty and np.max of the vibration raised. S.

Done 2026-12-21 (#4314 resolved): the vibration after the motion is evaluated only when the run reaches the rest; the demo itself unchanged. [log](exudynRevisionLog1.15.md#rg1-16-9)

#### **CLOSED_RG1.16.10** A flexible gearbox demo from the GeometryViewer with torque and velocity profiles

#4321. Maintainer 2026-12-21: the gearbox of driveTrainFromCAD.py, possibly refined, becomes a flexible demo - shafts and gears as ffrf bodies chosen in the GeometryViewer, the drive by a velocity profile, the load by a torque profile, the deformation visible. With RG1.16.11, RG1.16 is complete. After RG30.17.2 (materials). M-L.

Done 2026-12-21 (#4321 resolved, sub-agent): python/Examples/demos/gearboxFlexibleFromCAD.py with its JSON description, beside driveTrainFromCAD.py: a two-stage gearbox of ratio 9 with stepped shafts, wheels with hub, web and rim, an aluminium housing; the shafts and the wheels 'ffrf' from the description; the motor by a PD speed control on a profile (run-up to 1500 rpm, run-down), the load a torque profile with a ripple; the displacement contour; ratio 9.0012, motor torque 5.556 Nm = 50 Nm / 9, twist 2.125 mrad against 2.23 mrad of a stepped bar; 25 s. The gear meshes are couplings of the rotations, so the shafts twist but do not bend. [log](exudynRevisionLog1.15.md#rg1-16-10)

#### **CLOSED_RG1.16.11** An excavator demo from a CAD assembly with the bucket linkage and hydraulic actuators

#4322. Maintainer 2026-12-21: an excavator built like the assembly of driveTrainFromCAD.py - a mount, the first arm (boom), the second arm (stick), the bucket with the typical linkage mechanism, and hydraulic actuators; the body types and interfaces chosen in the GeometryViewer, the actuators and loads in the script. M-L.

Done 2026-12-21 (#4322 resolved, sub-agent): python/Examples/demos/excavatorFromCAD.py with its JSON description: 16 solids generated, written as STEP and read back; the pins revolute joints by the description, the four planar loops closed by ObjectJointGeneric without redundant constraints (4 DOF); three ObjectConnectorHydraulicActuatorSimple with proportional valves, initial pressures from a static solve, an 11 s digging cycle with a soil force on the cutting edge; rigid, the boom optionally ffrf; the arms and the upper carriage as steel materials of their effective densities; 8 s run. [log](exudynRevisionLog1.15.md#rg1-16-11)

#### **CLOSED_RG1.16.12** ObjectConnectorHydraulicActuatorSimple: Newton at a stall with the valve open

#4325. Found by RG1.16.11: the flow term with the square root of the pressure difference is singular when a chamber reaches the system or tank pressure while the valve is open; with a stiffer soil the cylinder stalls and Newton fails. A regularized flow law near zero pressure difference, with a test. S-M.

Done 2026-12-21 (#4325 resolved, sub-agent; the parameter approved by the maintainer): new parameter transitionPressureDifference of ObjectConnectorHydraulicActuatorSimple (default 1e4 Pa = 0.1 bar, 0 the old law): below it the valve flow follows a cubic with the value and slope of the square root at the transition; hydraulicActuatorStallTest.py stalls a cylinder at a stop with the valves open (fails with 0); no test model moves; excavatorFromCAD.py with the soil 3 and 10 times as stiff runs through (deepest cut 0.087 and 0.027 m), the default results unchanged. [log](exudynRevisionLog1.15.md#rg1-16-12)

#### **CLOSED_RG1.16.13** machines.InvoluteGear with maxSteps below 8: a clear message

#4329. Found by RG1.16.10: maxSteps < 8 fails inside GenerateTooth with a matmul error of numpy. S.

Done 2026-12-21 (#4329 resolved, sub-agent): the constructor of InvoluteGear refuses a maxSteps that leaves the involute flank without a point, with a ValueError naming the smallest larger value that works (7 for 42 teeth); before, a numpy error or, for many teeth, a silent polygon on the root circle; the sampling unchanged, so all outlines stay; involuteGearMeshTest.py. [log](exudynRevisionLog1.15.md#rg1-16-13)

#### **CLOSED_RG1.16.14** The time label after SetSolutionState

#4330. Found by RG1.16.10: after setting a stored state, the label time = ... of the render window and of a raytraced image gives the last time solved. S.

Done 2026-12-21 (#4330 resolved, sub-agent): the label was right, SetSolutionState into the current state did not set the time; it sets the time of the row in every configuration; visualizationStateGraphicsTest.py compares the raytraced image with that of the Visualization configuration (result 6 -> 8). [log](exudynRevisionLog1.15.md#rg1-16-14)

#### **CLOSED_RG1.16.15** gearboxFlexibleFromCAD.py: the tooth forces bend the shafts

#4334. Maintainer 2026-12-21: the gear meshes couple only the rotations, so the shafts twist but do not bend; if straightforward, the tooth force at the pitch point (tangential and radial by the pressure angle) acts on both gears and bends the shafts, at least for rigid gears; a specific rigid and flexible gear contact item comes later. M.

Done 2026-12-21 (#4334 resolved, sub-agent): the rotation couplings stay (mesh stiffness 14 N/(mm um) per face width, ISO 6336), the tooth force on the axes of both gears (tangential plus radial by 20 deg, a LoadForceVector and a LoadTorqueVector per gear, set per step in the PreStepUserFunction); tooth force 595 N tangential, bearing forces 234 and 399 N as the statics, bending under the wheel 8.6 um against 9.15 um of a stepped beam; solver 6 s as before; with rigid parts the same forces. Finding: an inverted Tet10 of netgen (#4335, RG30.17.9). [log](exudynRevisionLog1.15.md#rg1-16-15)

#### **CLOSED_RG1.16.16** machines.InvoluteGear: the involute sampled over the flank only

#4336. Found by RG1.16.13: the involute is sampled from 0 to pi and only the points before the middle of the tooth are kept, so few maxSteps or many teeth leave the flank without points (now refused); sampling over the flank gives a profile for any number of teeth, but changes every gear outline and the meshes of the CAD demos. S.

Done 2026-12-21 (#4336 resolved, sub-agent): the involute sampled from the start of the flank to the tip circle or the middle of the tooth, maxSteps the points of one flank (at least 2), from 3 on with the pitch point so that the tooth thickness on the pitch circle is exact; the root joins where the flank leaves the root circle (the 24 um segment that made netgen refine the wheels is gone); flank error at the same number of points 4-30 times smaller (42 teeth 4.8e-2 -> 1.2e-3 module); involuteGearMeshTest.py 5.7799 -> 5.9862 (new checks), the InvoluteGear case of test_graphicsRegression re-recorded; gearboxFlexibleFromCAD.py maxSteps 3 (wheels about 14000 nodes, results unchanged to the printed digits), driveTrainFromCAD.py maxSteps 5; the default maxSteps=100 kept (3-5 times the points of before); maintainer 2026-12-21: the default 25 (about the points of before, flank within 5e-4 module), the InvoluteGear case of test_graphicsRegression 7992 -> 2072 triangles. [log](exudynRevisionLog1.15.md#rg1-16-16)

### **OPEN_RG1.17** The performance tests of the Exudyn paper on Windows for the release 1.15

#4313. Maintainer 2026-12-21: the run of python/Examples/publications/MSD2024Gerstmayr/runAll.py on Windows with the fast module of 1.15 (about an hour, the machine otherwise idle) and its report by paperReport.py in docs/manual/performanceReports, beside the WSL report of RG5.29; before the release. S.

Done 2026-12-22: the runs on Windows and in WSL with the fast module of 1.15, their reports replace those of 1.13, the manual and the figures from them; open is RG1.17.1, which goes into the plan 1.16.

#### **OPEN_RG1.17.1** The local-frame modified Newton cheap where it changes nothing (#4354)

Found by the runs of RG1.17: since modifiedNewtonInLocalFrame is True by default (#4305, 1.14.541), the 2000 mass-spring-dampers take 9.4 s on 8 threads against 6.8 s with 1.13, PARTS large 0.95 against 0.73 s (bisected on Windows). Skip the frames where no block has a rotation, or set them up in parallel; then the performance runs again. Maintainer 2026-12-22: the default stays True for the release 1.15; after the release, with the plan 1.16. M.

### **CLOSED_RG1.18** The design notes of the closed groups: rendererRefactoring.md and localFrameNewton.md deleted, netgenOCC.md into the internals

#4323. Maintainer 2026-12-21: rendererRefactoring.md (RG27 closed; what is built is docs/dev/internals/renderer.md) and localFrameNewton.md (RG29 closed) deleted, their open points kept where they belong; netgenOCC.md moves to docs/dev/internals as the reference of netgen.occ. S.

Done 2026-12-21 (#4323 resolved): rendererRefactoring.md and localFrameNewton.md deleted, the open points of the latter in internals/solvers.md section 10 (Not covered); netgenOCC.md in docs/dev/internals with a row of the index. [log](exudynRevisionLog1.15.md#rg1-18)

## **CLOSED_RG2** Testing and verification

What the test suite, the examples and pytest do not cover.

2026-12-10: open again for RG2.16, closed again with its cleanup review, see [log](exudynRevisionLog1.15.md#rg2-closed-2).

### **CLOSED_RG2.13** Tolerances of the test models that depend on numpy, ngsolve or the fused multiply-add of the fast module; numpy of the CI in the local environments

#3784, from the release logs of 1.14.6 (maintainer 2026-11-28: the small differences accepted for the release, both done after it). Done 2026-11-29 to 2026-12-05: tolerance factors for the numpy-dependent models, numpy and scipy from pip in the local environments, the NGsolve models with values from block meshes, the AVX2 references recorded again, the Linux matrix cp311-cp315 passing, #3784 resolved; the parts in the logs [a](exudynRevisionLog1.15.md#rg2-13-a) to [f](exudynRevisionLog1.15.md#rg2-13-f). Closed 2026-12-07 with group RG2 and its cleanup review; #3925, #3926 (into RG1.12) and #3927 (into RG1.9) raised. [log](exudynRevisionLog1.15.md#rg2-closed)

#### **CLOSED_RG2.13.1** A newer scipy for the tests: the eigensolver with scipy 1.18 and later, so that the pins of scipy and numpy can go

#3802, maintainer 2026-11-29 (from the numpy of pip in the local environments).

2026-11-29: no slowdown with scipy 1.18.1 from pip; the pins removed, see [log](exudynRevisionLog1.15.md#rg2-13-1).

#### **CLOSED_RG2.13.2** Installation: the working versions of numpy, scipy and NGsolve

#3806, from the scipy and numpy of RG2.13.1 (maintainer 2026-11-29): the getting started pages recommend numpy 2.5.5 with scipy 1.18.1 and the older numpy 2.4 with scipy 1.15.2, from pip, and name NGsolve 6.2.2608.

2026-11-29: done - gettingStartedInstall.md names the combinations of the local environments and the Linux matrix (scipy 1.17.1 on Python 3.11, the newest there) and NGsolve 6.2.2608, see [log](exudynRevisionLog1.15.md#rg2-13-2).

#### **CLOSED_RG2.13.3** objectFFRFreducedOrderTest failed once under the fast module on Windows in a parallel run

#3808: not reproduced in 20 runs alone (values within 2.3e-16, the random start of the sparse eigensolver).

Done 2026-12-05: the random start vector of ARPACK gave modes up to 1e-10 apart, once another basis of a nearly double eigenvalue (104.38/104.62 Hz), and errors up to 3.7e-15 in the logs; the sparse eigensolvers of exudyn.FEM and ComputeODE2Eigenvalues start from a fixed vector, the modes are the same bits in every run. [log](exudynRevisionLog1.15.md#rg2-13-3)

#### **CLOSED_RG2.13.4** exudev linux builds only the Python versions of --py

#3809, found in the cp315 run of RG2.13 (2026-11-29): the manylinux path passed no tags to manylinuxBuild.sh, so every run built and tested cp311 to cp315.

2026-11-29: done - exudev linux passes the tags of --py to manylinuxBuild.sh; generate, docs, scripts, notebooks and figures take --env only, a --py there is an error instead of being ignored; test_exudev.py checks that every command that declares --py reads it, see [log](exudynRevisionLog1.15.md#rg2-13-4).

#### **CLOSED_RG2.13.5** interfaceGenericODE2Test differs by 4e-13 in venvP314

#3912, found by the agent of RG9.43; Maintainer 2026-12-05: do it. Done 2026-12-05: numpy 2.3.4 of venvP314 gives interface coefficients 1.4e-14 apart, the result 4e-13; tolerance factor 100. [log](exudynRevisionLog1.15.md#rg2-13-5)

### **CLOSED_RG2.14** The test suite below a minute serially: the models above 0.5 s reduced in steps, bodies or cases, with the same coverage

#3798. 2026-11-29: 287 s -> 97 s serially, 43 s in parallel (SerialTests), exudev pytest 69 s -> 30 s without test_testModels.py. [log](exudynRevisionLog1.15.md#rg2-14)

### **CLOSED_RG2.15** The test models with the current parameter names; the test gate fails on deprecated names in the models

#3795. 2026-11-29: the models fixed by exudev scripts --fix, test_modelsUseCurrentNames.py, two false findings of the checker fixed. [log](exudynRevisionLog1.15.md#rg2-15)

### **CLOSED_RG2.16** TestModels in 10-15 subfolders by the feature under test, with the rules for new models

#4019. First the folders and the rules (decided by the maintainer), then the move with the runners, the reference solutions, the examples lists and the documentation.

Done 2026-12-10: 15 folders, the runners by testRunnerTools.ModelPaths with the bare names as keys, the index of the documentation by folder, the rules in WORKFLOW.md §5. [log](exudynRevisionLog1.15.md#rg2-16)

#### **CLOSED_RG2.16.1** The six test models with the Details of another model

#4023, found in the survey of RG2.16; done with the move. [log](exudynRevisionLog1.15.md#rg2-16)

#### **CLOSED_RG2.16.2** The three scripts in TestModels that are no test models moved to Examples and PerformanceModels

#4024, found in the survey of RG2.16; done with the move: the two demos in Examples, interfaceTest.py in PerformanceModels. [log](exudynRevisionLog1.15.md#rg2-16)

#### **CLOSED_RG2.16.3** wheels.yml uploads the test suite log from python/logs

#4025, found in the survey of RG2.16. Done 2026-12-10: the path of the test suite logs in python/logs. [log](exudynRevisionLog1.15.md#rg2-16-3)

## **CLOSED_RG4** Implementation problems and bugs

Real, reproducible problems that need a plan rather than a fix. Put off by a decision of the maintainer, not planned:
`NodeGenericAE` as the owner of Lagrange multipliers (#2736, a case re-opens it).

2026-11-29: all steps closed; the cleanup review of the group, see [log](exudynRevisionLog1.15.md#rg4-cleanup).

2026-12-01: open again for the user reports on 1.14 (tmp/userReportsEvaluation.md), RG4.60 to RG4.69.

### **CLOSED_RG4.51** ObjectConnectorCoordinateVector: cleanup, user function, its Jacobian against the numerical one

#1032 (triage 2026-11-26): a check of one item, small; the Jacobian against the numerical one as in test_connectorInterface.

2026-11-29, the state checked (maintainer: a proposal first). The item is used by the FFRF objects (the rigid-body constraint of ObjectFFRF, linear) and by the multi-point constraints of exudyn.shells; the quadratic terms only by rigidBodyAsUserFunctionTest. Found: (a) on velocity level the quadratic terms are not the time derivative of the position equation - the index 2 equation has $\mathbf{Y} \dot{\mathbf{q}}^2$ instead of $2 \mathbf{Y} \mathrm{diag}(\mathbf{q}) \dot{\mathbf{q}}$, and with `velocityLevel=True` the Jacobian by the velocities is $2 \mathbf{Y} \mathrm{diag}(\mathbf{q})$ instead of $2 \mathbf{Y} \mathrm{diag}(\dot{\mathbf{q}})$; (b) the description names an offsetUserFunction\_t that does not exist, and gives the Jacobian of the user function as $(n_{q_{m0}}+n_{q_{m1}}) \times n_{ae}$ where the code expects $n_{ae}$ rows; (c) no test checks the Jacobian against the numerical one. Proposal: (1) the two velocity-level terms corrected, with the index 2 solver and with `velocityLevel=True`; (2) the description corrected; (3) a test in test_connectorInterface: the Jacobian of the linear and the quadratic terms and of a user function against the numerical one, on position and on velocity level; (4) the user function interface unchanged. To decide by the maintainer.

2026-11-29: maintainer: the proposal accepted; done, see [log](exudynRevisionLog1.15.md#rg4-51).

#### **CLOSED_RG4.51.1** The jacobianUserFunction of ObjectConnectorCoordinateVector optional, sparse triplets accepted

#3803, proposed with RG4.51, accepted by the maintainer 2026-11-29; done, see [log](exudynRevisionLog1.15.md#rg4-51-1).

### **CLOSED_RG4.52** CoordinateSpringDamperExt: a flag for the recommended step size

#1415 (triage 2026-11-26): small; with the recommendations of the other switching items as in #3755.

2026-11-29: maintainer: as the other items with a recommended step size, no flag; the limit stops recommend the step to the switch, see [log](exudynRevisionLog1.15.md#rg4-52).

### **CLOSED_RG4.53** Settings: an attribute that a settings structure does not have raises an exudyn error naming the current name of a former setting or the closest names

#3787. 2026-11-28: exudyn.misc.settingsNames and the generated types/settings.py; the reported names were former names under their new group. settingsNameErrorTest. [log](exudynRevisionLog1.15.md#rg4-53)

### **CLOSED_RG4.54** ComputeODE2Eigenvalues with a stiffness matrix that is not symmetric: scipy eig instead of eigh, with a warning

#3788. 2026-11-28: eig/eigs with a warning for a non-symmetric K, dense, sparse and projected. linearizedSystemLoadsTest (b). [log](exudynRevisionLog1.15.md#rg4-54)

### **CLOSED_RG4.55** ComputeLinearizedSystem and ComputeODE2Eigenvalues with the Jacobian of the loads, by staticSolver.computeLoadsJacobian

#3789. 2026-11-28: computeLoadsJacobian from staticSolver; bricardMechanism now with the stiffness of gravity. linearizedSystemLoadsTest (a). [log](exudynRevisionLog1.15.md#rg4-55)

### **CLOSED_RG4.56** A singular mass matrix in ComputeODE2Eigenvalues and the explicit solvers named by its coordinates, nodes and objects

#3790. 2026-11-28: ModelError of ComputeODE2Eigenvalues and the explicit solver message name the coordinates and nodes. linearizedSystemLoadsTest (c). [log](exudynRevisionLog1.15.md#rg4-56)

### **CLOSED_RG4.57** The constraint drift messages of TrapezoidalIndex2: GeneralizedAlpha with Newmark and index 2, switched off by SolveDynamic(index2CheckConstraints=False)

#3791. 2026-11-28: the messages and solver.md for TrapezoidalIndex2. [log](exudynRevisionLog1.15.md#rg4-57)

### **CLOSED_RG4.58** Newton at the round-off floor of the residual: a robust acceptance with a force-scaled level in every Newton, no step reduction at a round-off stall

#3792. 2026-11-29: roundOffFactor 100, the stagnation against the smallest residual before, the round-off acceptance in the implicit Runge-Kutta Newton; the reported robot runs at the default tolerances. newtonRoundOffFloorTest. [log](exudynRevisionLog1.15.md#rg4-58)

### **CLOSED_RG4.59** The linearization at the initial state with the loads that couple coordinates only; all loads and the reaction forces at a static equilibrium computed first by an option

#3800. 2026-11-29: computeLoadsJacobian 3 and 4 for the loads with a user function at the initial state; computeAtStaticEquilibrium with all loads and the reaction forces. linearizedSystemLoadsTest (d). [log](exudynRevisionLog1.15.md#rg4-59)

### **CLOSED_RG4.60** The check of the initial velocities with a time-dependent offset without its derivative

#3814, user report U5 of 2026-11-30 (tmp/userReportsEvaluation.md), accepted 2026-12-01. 2026-12-01: done, the velocity residual of a position-level constraint from its velocity level and g_t by differences in time. initialConstraintsCheckTest (6). [log](exudynRevisionLog1.15.md#rg4-60)

### **CLOSED_RG4.61** ObjectConnectorCoordinateVector: the user Jacobians times the Jacobians of the markers, the shapes documented once

#3815, user report U4, accepted 2026-12-01. 2026-12-01: done; coordinateVectorInterfaceMarkerTest. [log](exudynRevisionLog1.15.md#rg4-61)

### **CLOSED_RG4.62** CreateRigidBody(create2D=True) with a center of mass in the plane

#3816, user report U10, accepted 2026-12-01. 2026-12-01: done; rigidBody2DcenterOfMassTest. [log](exudynRevisionLog1.15.md#rg4-62)

### **CLOSED_RG4.63** The joints of 3D bodies refused between planar items by their Create functions

#3817, user report U9, maintainer 2026-11-30: a message that names the 2D joints and the generic joint. 2026-12-01: done, a ValueError of CreateRevoluteJoint, CreatePrismaticJoint, CreateSphericalJoint (constrained z); rigidBody2DcenterOfMassTest. [log](exudynRevisionLog1.15.md#rg4-63)

### **CLOSED_RG4.64** The outputs of the spring-dampers with a user function, the force at coincident points, the available outputs in the sensor messages

#3818, user report U7; maintainer 2026-12-01: check whether Force and ForceLocal are mixed up with user functions. 2026-12-01: no fault in the outputs; the page of ObjectConnectorSpringDamper at L=0 corrected; springDamperUserForceOutputTest. [log](exudynRevisionLog1.15.md#rg4-64)

### **CLOSED_RG4.65** The messages of SensorSuperElement and of SensorObject on a superelement

#3819, user report U11, accepted 2026-12-01. 2026-12-01: done; springDamperUserForceOutputTest (c). [log](exudynRevisionLog1.15.md#rg4-65)

### **CLOSED_RG4.66** Bodies without mass: documented for the implicit and explicit solvers, the coordinates named

#3820, user reports U1 and U3; maintainer 2026-12-01: test the explicit solvers with the inverse per body, and document. 2026-12-01: done; masslessBodiesTest, linearizedSystemLoadsTest (c). [log](exudynRevisionLog1.15.md#rg4-66)

### **CLOSED_RG4.67** ComputeLinearizedSystem: the constraints described, a warning when they are left out

#3821, user report U2, accepted 2026-12-01. 2026-12-01: done; linearizedSystemLoadsTest (d). [log](exudynRevisionLog1.15.md#rg4-67)

### **CLOSED_RG4.68** The static equilibrium of a mechanism: a hanging pendulum without lateral stiffness

#3822, found with user report U2 (2026-12-01): SolveStatic fails at the equilibrium of a pendulum, so computeAtStaticEquilibrium fails for it; the least-squares multipliers as start values do not help. To find before a fix.

2026-12-01: done - the Newton iteration set the Lagrange multipliers to 0 at every step; the static solver with constraintReactionDerivative now starts with those of the start of the step, and computeAtStaticEquilibrium with the least-squares multipliers of the initial state, see [log](exudynRevisionLog1.15.md#rg4-68).

### **CLOSED_RG4.69** The error of a load that jumps, and the state seen by PreStepUserFunction, documented

#3823, user reports U6 and U12, accepted 2026-12-01. 2026-12-01: done, solver.md (Prescribed values and the stage times) and SetPreStepUserFunction. [log](exudynRevisionLog1.15.md#rg4-69)

### **CLOSED_RG4.70** ObjectContactConvexConvex: a box sliding over the edge of a polytope, with a continuous force and without the step reduction

#3839. 2026-12-02: the crossings of the edges of the other shape near a face with the boundary of the face as contact points, for a face on a face and an edge on a face; the reproducer 2357 steps and 0.14 s instead of 134000 steps and 85 s; convexEdgeContactTest. [log](exudynRevisionLog1.15.md#rg4-70)

### **CLOSED_RG4.71** Robot.SetControl: the control starts at the trajectory, also when the initial coordinates are set only at the node

#3842. 2026-12-02: SetControl and the Create functions set the control at time 0 in the model, whichever comes last, so the initial accelerations see it; the UR5 of the reproducer 0.00 mm instead of 41.9 mm; robotInverseDynamicsTest holds a start set at the node; seven robot tests changed slightly. [log](exudynRevisionLog1.15.md#rg4-71)

### **CLOSED_RG4.72** No friction of a pulling contact force in the contacts of primitives

#3847. 2026-12-02: the friction of the pressing normal force only; found with the cylinder foot of leggedRobot.py; nine test models changed slightly. [log](exudynRevisionLog1.15.md#rg4-72)

### **CLOSED_RG4.73** The cylinder foot of leggedRobot.py: the robot falls over in the hopping phase - cause found, the friction of the pulling damping force

#3846. 2026-12-02: after #3847 the foot is no longer thrown up, but at the take-off it slides back twice as far as the rolling disc and the robot falls; Hunt-Crossley, the bristle friction and a third of the stiffness do not change it. leggedRobot.py has both, footContact, the disc the default until resolved; then the cylinder recommended for contact and impact.

2026-12-02, cause found: the disc takes the friction of the pulling damping force at the take-off (|f_n|), the cylinder of the pressing force only; both robots side by side in leggedRobot.py, the differences of the two laws in theoryContact.md (sec-contact-cylinder-disc). To decide: align ObjectConnectorRollingDiscPenalty and ObjectContactConvexRoll to the pressing force, and a hop motion of the example without a sticky ground.

[log](exudynRevisionLog1.15.md#rg4-73)

Done 2026-12-02 (#3850, maintainer: yes): the disc and the convex roll take the friction of the pressing force; leggedRobot.py moves forward without a hop and is upright at its end; parameter study: no hop and no tuned feedback keeps a robot on a round foot upright. [log](exudynRevisionLog1.15.md#rg4-73-done)

Done 2026-12-03: leggedRobot.py hops forward five times, about 5 cm per hop on both feet, by an LQR scheduled along the postures of equilibrium with the body pitch weighted, a lean before the push and a landing with angular momentum; the cylinder recommended (the same gait for h up to 1e-3). [log](exudynRevisionLog1.15.md#rg4-73-2)

#### **CLOSED_RG4.73.1** A balance control of leggedRobot.py: LQR of the linearized robot on its round foot, then a hop forward

From RG4.73: a robot on a round foot without an ankle is an inverted pendulum; the PD control of the desired angles and a tuned feedback of the pitch angles do not keep it upright (about 1000 runs). Proposed: the linearized system of one robot (mbs.ComputeLinearizedSystem or finite differences), an LQR of the knee and hip offsets, then the hop. For the maintainer to decide.

Maintainer 2026-12-03: do it - the LQR balance control, and the robots really jump.

Done 2026-12-03 (#3853): the LQR of the planar model with the angular momentum about the contact point as state balances both robots, they hop three times in place; a forward hop not reached. [log](exudynRevisionLog1.15.md#rg4-73-1)

### **CLOSED_RG4.74** Constraints report whether they work at position and at velocity level; the solvers check it at initialization

#3861. Maintainer 2026-12-03: at velocity level ObjectJointGeneric ignores offsetUserFunction, so with useIndex2Constraints a time-dependent offset is silently not followed; a check at the initialization of the integrator, by a new member function of the constraints saying whether the item is compatible with velocity- or position-level integration, requiring offsetUserFunction_t for velocity level and vice versa. Found: no such function exists (UsesVelocityLevel tells only whether a constraint is formulated at velocity level); checkConstraintDrift (off by default, on for TrapezoidalIndex2) detects the drift afterwards. Also: offsetUserFunction_t of ObjectJointGeneric evaluated at velocity level (now NotImplementedError).

Done 2026-12-03: ConstraintLevelError of the constraints, checked for every active constraint at the start of the solvers by their levels (static and generalized-alpha position, index 2 velocity, implicit Runge-Kutta and explicit elimination both); ModelError for an offset user function the level does not evaluate, JointCurve(2D) refused at index 2; GenericJoint evaluates offsetUserFunction_t at velocity level; beltDrivesComparison.py gave its drive to the ignored function; new genericJointOffsetIndex2Test. [log](exudynRevisionLog1.15.md#rg4-74)

### **CLOSED_RG4.75** mbs.GetMarker works for every marker type

#3979. Done 2026-12-09: GetTypeName in the six definitions; a pytest reads the dictionary of every item of the mini examples. [log](exudynRevisionLog1.15.md#rg4-75)

#3979. Six surface and curve markers have no GetTypeName; found in RG15.10.2.

### **CLOSED_RG4.76** ObjectMass1D draws its graphicsData with its referenceRotation

#3980. Done 2026-12-09: the graphicsData of ObjectMass1D turned by its referenceRotation; new mass1DDrawingTest. [log](exudynRevisionLog1.15.md#rg4-76)

#3980. Found in the work on exudyn.analysis.

### **CLOSED_RG4.77** ROS2MobileManipulator.py: the crash of the glfw window

#4015. Done 2026-12-12: two causes - the camera of AddCameraPublisher caught the error of GetState for its view, and every Exudyn error stops the render window, also a caught one (#4082 raised, a step to be approved); GlfwRenderer::ZoomAll asked for the window of a view enabled without one; the example runs with the render window in venvROS2. [log](exudynRevisionLog1.15.md#rg4-77)

### **CLOSED_RG4.78** interactive.AnimateModes scales the modes of systemEigenVectors by scaleAmplitude

#4016. Done 2026-12-10: _SetModeShapeCoordinates for both cases, test_animateModes.py. [log](exudynRevisionLog1.15.md#rg4-78)

### **CLOSED_RG4.79** Views 1-3 take the scene size of view 0 at initialization, no clipping of large scenes before ZoomAll

#4017. Done 2026-12-10 (agent): EnableView gives the view the scene size of view 0 and requests the scene of the enabled views from the active renderer; testAnEnabledViewTakesTheSceneSizeOfView0 in test_rendererState.py; the OpenGL window to be checked by hand at the release (a 20 m scene, autoFitScene=False, Start(), EnableView(1): the whole scene without ZoomAll). [log](exudynRevisionLog1.15.md#rg4-79)

### **CLOSED_RG4.80** The Add functions refuse a dict with a key the item does not have

#4077. Found in RG15.11.8: mbs.AddObject({'objectType':'MassPoint', ..., 'fooBar':3}) is accepted silently, a misspelled parameter given as a dict is lost; the item classes of itemInterface refuse unknown keywords. Approved by the maintainer 2026-12-12. Check the models of the suites for keys they pass in vain. S-M. Done 2026-12-12: a key of an item dict that the item type does not have raises an ExudynValueError with the closest names, in the Add and the Modify functions; 5 models with stale keys fixed, no result changed. [log](exudynRevisionLog1.15.md#rg4-80)

### **CLOSED_RG4.81** mbs.ModifyObject(n, mbs.GetObject(n)) fails on the placeholder of the graphics data

#4081. Found in RG4.80. Maintainer 2026-12-12 (approved as a step): ideally fixed (the round trip works), at least refused with a clear message. Also: the internal entries of the parameter tables (the temp* values), which a dict can set and which are then ignored, stay as they are. S. Done 2026-12-12: the placeholder of the graphics data of GetObject is taken by ModifyObject/SetObjectParameter as 'keep the graphics data'; VgraphicsDataList of ObjectKinematicTree returned by GetObject (was empty); a scan of all test models and mini examples writes every item back unchanged; test itemDictionaryRoundTripTest.py. [log](exudynRevisionLog1.15.md#rg4-81)

### **CLOSED_RG4.82** An Exudyn error that Python catches stops the open render window

#4082. Found in RG4.77 (#4015, worked around in ROSInterface.AddCameraPublisher): every PyError sets the flag that stops the render loop, also when the script catches the exception. The flag set where an error ends the run (the solver boundary), not where it is raised. Approved by the maintainer 2026-12-12. M. Done 2026-12-12: the flag that stops the render window is set where an error ends a run - the solver boundary (SolverExceptionHandling, all catches) and an error in a user function (UserFunctionExceptionHandling) - not by PyError and SysError, so an error the script catches leaves the window and the simulation running; exu.special.exceptions.stopRendererFlag shows it; test model caughtErrorRendererTest.py; checked with the window open. [log](exudynRevisionLog1.15.md#rg4-82)

#### **CLOSED_RG4.82.1** An uncaught Exudyn error closes the render window again, a caught one does not

#4096. Maintainer 2026-12-12: a window left open after an error is annoying; as suggested, an error of PyError or SysError that reaches the top level closes the window (sys.excepthook, IPython custom exception handler). S. Done 2026-12-12: `import exudyn` chains a hook into sys.excepthook and into the showtraceback of an IPython shell (Spyder's runfile does not reach set_custom_exc); an uncaught Exudyn error stops the renderer and sets stopRendererFlag, then the traceback is shown as before; checked with real windows in python.exe, a Jupyter and a Spyder kernel; caughtErrorRendererTest.py extended, result unchanged. [log](exudynRevisionLog1.15.md#rg4-82-1)

### **CLOSED_RG4.83** ObjectContactCylinderCylinder with a hollow cylinder: the contact direction is wrong at a small clearance

#4090. Found with the journal bearing examples of the maintainer (tmp/journalBearing/exudynSuggestions.md A1; docs/dev/design/journalBearing.md section 2): the eccentricity of the rim measured relative to the radius, blended with the x axis of marker 0 - at a relative clearance of 1e-3 the deepest point is up to 35 degrees off and turns with the journal. Maintainer 2026-12-12: the bugs of the examples into the steps of RG4. S. Done 2026-12-12: the direction of the contact points on a rim inside a hollow cylinder or cone relative to the clearance of the rim (with a floor of 1e-9 of the radius), not the radius; the smallest gap at a clearance of 1e-3 of the radius is now within 1.4e-4 of the clearance (was 0.25); hollowContactTest.py extended, createPrimitiveContactsTest moves by 7.8e-12. [log](exudynRevisionLog1.15.md#rg4-83)

### **CLOSED_RG4.84** Raytracer: a line segment shorter than one pixel is not drawn

#4091. Found with the journal bearing examples (A2): RasterizeLine with 0 steps divides 0 by 0. Maintainer 2026-12-12: into RG4. S. Done 2026-12-12: RasterizeLine in steps of at most one pixel, at least one step - sub-pixel lines and polylines drawn without gaps, the scopes' workaround removed; raytracerShortLinesTest.py; raytracerNOGLFWtest.py checksum -1.8e-5. [log](exudynRevisionLog1.15.md#rg4-84)

### **CLOSED_RG4.85** RedrawAndGetImage with the raytracer hangs on an exception of a graphicsDataUserFunction

#4092. Found with the journal bearing examples (A3), to be reproduced first. Maintainer 2026-12-12: into RG4. S. Done 2026-12-12: reproduced (second call hangs, first swallows the error); the semaphore of ProcessUserFunctionDrawing released on an error, UpdateGraphicsData rethrows in the thread that builds the graphics without a window - exudyn.ModelError at every call; raytracerUserFunctionErrorTest.py. [log](exudynRevisionLog1.15.md#rg4-85)

Closed 2026-12-14: checked by hand by the maintainer in Spyder - the watchdog of raytracerUserFunctionErrorTest.py and drawingErrorMainThreadTest.py (faulthandler) is skipped where stderr has no file descriptor (Spyder, Jupyter); run alone with the render window: errors caught 6, brick drawn, the image with the window in 0.002 s (RG4.92). [log](exudynRevisionLog1.15.md#rg4-85-closed)

#### **CLOSED_RG4.85.1** raytracerUserFunctionErrorTest and caughtErrorRendererTest not judged under the fast module (#4167)

#4167. Found in the fast-module run for closing RG16.16 (2026-12-13). S. Done 2026-12-13: both models in NotJudgedOutsideRegularModule (exudynCPPfast does not wrap the errors of user functions); the AVX2 references of eight models recorded again; the fast-module suite and the performance tests of both modules run for closing the groups (#4167). [log](exudynRevisionLog1.15.md#rg4-85-1)

### **CLOSED_RG4.86** The doc generator ends the summary of a module at the end of its first sentence, not at an abbreviation

#4093. Found in RG16.17.3; maintainer 2026-12-12: raise. S. Done 2026-12-12: FirstSentenceEnd in docstringText.py, used by the module summaries and the docstring summaries of the stubs, skips abbreviations, initials, ellipses, dot products and a digit after the period; 16 stub docstrings no longer cut, test_firstSentence.py. [log](exudynRevisionLog1.15.md#rg4-86)

### **CLOSED_RG4.87** A script that ends with the render window open exits with the exit code of Python, not 127

#4094. Found in RG4.82; maintainer 2026-12-12: raise. S. Done 2026-12-12: the joinable static render thread aborted the process at exit (0xC0000409, 127 in bash); it is detached by its destructor now; test_rendererExitCode.py (exit codes 0/1/3; with a window only when run directly - to be run once by hand). [log](exudynRevisionLog1.15.md#rg4-87)

### **CLOSED_RG4.88** GetObjectParameter and SetObjectParameter: the note that graphics data cannot be got or set removed

#4095. Found 2026-12-12 (checked: VgraphicsData is got and set); maintainer 2026-12-12: raise. S. Done 2026-12-12: the note removed from both descriptions, 'VgraphicsData' named instead; itemDictionaryRoundTripTest gets, sets and gets back the graphics data by Get/SetObjectParameter. [log](exudynRevisionLog1.15.md#rg4-88)

### **CLOSED_RG4.89** realtime.factor changed during a simulation: the paced time accumulated step by step

#4097. Suggestion C5 of the journal bearing examples; maintainer 2026-12-12: yes, fix as suggested. S. Done 2026-12-12: the real-time pacing sums factor times the wall time piece by piece, so a factor changed during the run (slider, user function) acts from then on instead of rescaling the whole elapsed time; realtimeFactorChangeTest.py. [log](exudynRevisionLog1.15.md#rg4-89)

### **CLOSED_RG4.90** gearBacklash.py: the play of the teeth seen in the motion and in the drawing, the tooth geometry checked

#4098. Maintainer 2026-12-12: center distance and tooth geometry for the real play, an oscillation about the bottom that differs between the two stages, a wider pinion. M. Done 2026-12-12: InvoluteGear teeth had the thickness from the sampled profile (0.002*z*m too thick), internal gears pointed gaps and an open ring drawing, many teeth an error - fixed; new machines.InvoluteGearMesh (play and contact ratio at a center distance); gearBacklash.py with 14/42 teeth, play 2.75 degrees from center distance +4 mm and thinned teeth, the arm swinging inside the play at the bottom while the stage without play stops; involuteGearMeshTest.py. [log](exudynRevisionLog1.15.md#rg4-90)

Closed 2026-12-14: gearBacklash.py checked by the maintainer.

#### **CLOSED_RG4.90.1** gearBacklash.py with damped limits of the play

#4122. Maintainer 2026-12-12; the values adjusted by the maintainer. S. Done 2026-12-12: gearBacklash.py with dPlay = 1 Nms/rad, a damping inside the play (the flank damping dMesh cannot stop the free swing between the flanks); the swing at the bottom settles from 2.76 to 0.47 deg in the last 1.5 s, the crossings of the play at the start unchanged. [log](exudynRevisionLog1.15.md#rg4-90-1)

### **CLOSED_RG4.91** Errors in the drawing of user items in the main thread shown, not dropped

#4108. Found in RG4.85. S. Done 2026-12-12: errors in the drawing of main-thread items raised without a window (model errors) or shown once as warning renderer.drawingError; internal drawing errors only shown; drawingErrorMainThreadTest.py; finding: CoordinateConstraint on MarkerNodeUser cannot be drawn (GetPosition). [log](exudynRevisionLog1.15.md#rg4-91)

### **CLOSED_RG4.92** RedrawAndGetImage with the raytracer while a multi-threaded render window runs: no wait for itself

#4109. Found in RG4.85, to be reproduced with a window. S. Done 2026-12-12 (from the code, the window check open): the main thread waited for itself in UpdateGraphicsData; it now draws the user functions directly and serves the render thread while waiting for the system lock; by hand: run raytracerUserFunctionErrorTest.py alone (image time < 0.2 s, brick visible, no timeout warning). [log](exudynRevisionLog1.15.md#rg4-92)

### **CLOSED_RG4.93** solidElementHex20Test.py differs by 4e-12 from its reference under parallel load

#4112. Found in RG6.47 (venvP312), before in venvP311 with the wedge and reduced-integration tests; approved by the maintainer 2026-12-12. SerialTests() or a tolerance fitting the conditioning. S. Done 2026-12-12: the bending eigenfrequency of the HEX20, WEDGE and reduced-integration tests is ill-conditioned (lambda_max/lambda_min = 2.6e5, round-off moves it by up to 1.5e-11): tolerance factor 2000 (1e-10) for the three, out of SerialTests(). [log](exudynRevisionLog1.15.md#rg4-93)

### **CLOSED_RG4.94** The text of buttons and labels centered vertically in the element

#4123. From the cleanup review of RG6 after RG6.47 to RG6.51. Maintainer 2026-12-12: centered vertically, except the text of a slider (above its track). The glyph box of the bitmap font measured, checked with screenshots at two window sizes. S. Done 2026-12-12: the capitals of the text of buttons and labels centered in the element (measured on 'H' of the bitmap font; was 12.5 px above the middle), the slider text between its upper edge and its knob; checked in OpenGL images at 1024x768 and 1600x1000. [log](exudynRevisionLog1.15.md#rg4-94)

### **CLOSED_RG4.95** Long text of an element drawn in full, not cut off

#4124. From the cleanup review of RG6 after RG6.47 to RG6.51. Maintainer 2026-12-12: long text is not cut off; what happens with a text wider than its element (the frame or background grown to the text) said in GUI.md. S. Done 2026-12-12: a text wider than its element is drawn in full on a background and frame grown to it, centered on the element and kept inside the window; the track of a slider and the mouse area stay the location; GUI.md says so. [log](exudynRevisionLog1.15.md#rg4-95)

### **CLOSED_RG4.96** A label function that raises warns once

#4125. From the cleanup review of RG6 after RG6.47 to RG6.51. Maintainer 2026-12-12: once per label, not a big issue. S. Done 2026-12-12: an error of a label function after a frame is one `renderer.callbackFailed` warning with the ID and text of the label, which keeps its text, again only after a success; `UpdateLabels()` raises; tested in rendererControlsTest.py. [log](exudynRevisionLog1.15.md#rg4-96)

### **CLOSED_RG4.97** The common parameters of the sensors defined once in itemDefsSensors.py

#4126. From the cleanup review of RG6 after RG6.47 to RG6.51. componentNames, writeToFile, fileName, storeInternal and their access functions written out in each of the 8 sensor definitions with the same text; one shared definition, the generated files byte-identical. Maintainer 2026-12-12: to be fixed. S. Done 2026-12-12: writeToFile, fileName, storeInternal, componentNames and their four access functions defined once (SensorFileParameters, SensorStorageParameters, SensorAccessFunctions in itemDefsSensors.py), unpacked at their place in the 8 sensors; the generated files byte-identical. [log](exudynRevisionLog1.15.md#rg4-97)

### **CLOSED_RG4.98** The raytracer draws the buttons, sliders and labels, so that they are in every recorded frame

#4127. Maintainer 2026-12-12: the controls and the scopes stay in the recorded frames of an animation; today only OpenGL draws the elements (over the frame, into saved frames with general.iconBarAndControlsInImages), the offline raytracer and RedrawAndGetImage(useRaytracer=True) without a window do not, contrary to the description of the flag. One builder of the primitives for both renderers, as for the scopes; the tests of the elements on raytraced images. M. Done 2026-12-12: RendererControls::BuildControls builds the buttons, sliders and labels as one list of primitives, which OpenGL draws in the window and the raytracer into RedrawAndGetImage(useRaytracer=True) with iconBarAndControlsInImages; the icon bar stays OpenGL only; rendererControlsTest.py measures frame, text and knob on the raytraced image (#4127). [log](exudynRevisionLog1.15.md#rg4-98)

### **CLOSED_RG4.99** The raytraced renderer message ends in a wrong character

#4129. Found in RG4.98 (2026-12-13). S. Done 2026-12-13: the smiley of glyph 190 was correct but sampled with one font pixel per image pixel; the raytracer now takes the mean of the covered font pixels (box filter), the smiley is readable, text anti-aliased; ink test in rendererControlsTest.py, raytracerNOGLFWtest.py reference updated. [log](exudynRevisionLog1.15.md#rg4-99)

### **CLOSED_RG4.100** The default format of WindowControls.Slider: a space between the text and the value

#4130. Found in RG4.98 (2026-12-13). S. Done 2026-12-13: the default format of SC.renderer.AddSlider is '= {:.3g}' as in WindowControls, and DisplayedText puts a space between the text and a value that starts without one; checks in rendererControlsTest.py. [log](exudynRevisionLog1.15.md#rg4-100)

### **CLOSED_RG4.101** The minimal build: ScopePlot.cpp and RendererControls.cpp in the minimal source list

#4131. Found in RG4.98 (2026-12-13). S. Done 2026-12-13: setup.py --minimal failed with 23 unresolved symbols; 13 files added to the minimal list of sources.json (64 -> 77), the minimal wheel links, imports, solves and raytraces (built in a scratch copy). [log](exudynRevisionLog1.15.md#rg4-101)

### **CLOSED_RG4.102** SetModelView(zoom): the visible height or its half, code and description agreed

#4132. Found in RG26.5 and RG26.8 (2026-12-13). S. Done 2026-12-13: zoom is half the visible height in OpenGL, the raytracer, ZoomAll and ZoomToItem; the descriptions of SetModelView and initialZoom and GUI.md corrected, checked on raytraced images (commit 498ca5cb9). [log](exudynRevisionLog1.15.md#rg4-102)

### **CLOSED_RG4.103** GetObjectOutput in Visualization after a solve without a window: the end state

#4133. Found in RG26.5 and RG26.8 (2026-12-13). S. Done 2026-12-13: FinalizeSolver copies the end state into the visualization state when no renderer runs; descriptions of GetObjectOutput and ConfigurationType.Visualization; connectorOutputsVisualizationTest compares Visualization with Current after the solve, 128 -> 244 (commit 75dd71bc9). [log](exudynRevisionLog1.15.md#rg4-103)

### **CLOSED_RG4.104** ffrfRotorWithDisks.py in runTestExamples.py: the steady window before the last stored time (#4134)

#4134. The 1 s solver timeout of the runner cuts the steady run short; the window before steadyTime is then empty. The same evaluation in ffrfBladedRotor.py. Done 2026-12-13: the steady window before the last stored time in ffrfRotorWithDisks.py and ffrfBladedRotor.py; the same tables for a complete run, no failure in runTestExamples.py. [log](exudynRevisionLog1.15.md#rg4-104)

### **CLOSED_RG4.105** Sensor traces of user sensors and other sensors of three values (#4135)

#4135. Found in the cleanup review of RG26 (2026-12-13): decision C6 assumed a user sensor could magnify the trace; traces draw Position sensors only. M. Done 2026-12-13: a listed sensor of any type with 3 values is drawn as a trace (the empty list keeps the Position sensors); journalBearingDemo.py draws the journal path as the trace of a user sensor, the same picture; sensorTraceUserFunctionTest.py. [log](exudynRevisionLog1.15.md#rg4-105)

### **CLOSED_RG4.106** The planar journal bearing as the mini example of ObjectJournalBearing (#4136)

#4136. Found in the cleanup review of RG26 (2026-12-13): suggestion D1 of journalBearing.md section 11, not decided. S. Done 2026-12-13: the mini example as the planar journal (ObjectRigidBody2D with MarkerBodyRigid), a sentence in the overall description, D1 decided in the design note; reference -8.02141824739392e-05 -> -8.021494411272222e-05. [log](exudynRevisionLog1.15.md#rg4-106)

### **CLOSED_RG4.107** The size of OutputVariableType.Info checked against its component names (#4137)

#4137. Found in the cleanup review of RG26 (2026-12-13). S. Done 2026-12-13: the generated constant numberOfComponentsInfo, against which the journal bearing static_asserts its Info values; test_inspectOutputVariables.py compares the length of every output with component names to the names. [log](exudynRevisionLog1.15.md#rg4-107)

### **CLOSED_RG4.108** The force arrows of ObjectJournalBearing on the line through the journal axis (#4138)

#4138. Maintainer 2026-12-13: the forces seem at the wrong place, too much off the axis. Follows RG26.5. S. Done 2026-12-13: the force arrows on the line of the force through the drawn journal axis, meeting at the journal surface on the side of the pressure; checked on raytraced images, journalBearingDrawingTest 27.2682 -> 29.2682. [log](exudynRevisionLog1.15.md#rg4-108)

### **CLOSED_RG4.109** A text wider than its control drawn beyond the frame, the frame keeping its size (#4139)

#4139. Maintainer 2026-12-13, against the frame grown to the text of RG4.95: keep the frame size, the text written beyond its border. S. Done 2026-12-13: the frame and background of an element keep its location; a wider text is drawn in full beyond the frame, centered on the element and kept in the window, with a halo in the background color for readability on the scene; rendererControlsTest.py checks the frame and the text extent on a raytraced image. [log](exudynRevisionLog1.15.md#rg4-109) [log](exudynRevisionLog1.15.md#rg4-109)

### **CLOSED_RG4.110** A link check of the minimal build (#4140)

#4140. Found in RG4.101: the minimal build failed unnoticed. Maintainer 2026-12-13: raise it. S. Done 2026-12-13: `exudev minimal` builds the minimal source list in a scratch copy (tmp/minimalBuild, 93 s, nothing installed) and fails at the link on a missing file (checked with IconBar.cpp removed); run by `exudev release`, not in the commit gates. [log](exudynRevisionLog1.15.md#rg4-110)

### **CLOSED_RG4.111** RedrawAndGetImage without a window after journalBearingDemo.py: the items and labels of the start (#4141)

#4141. Found in RG4.105 (2026-12-13); reproduction in tmp/staleImage. M. Done 2026-12-13: the journal, film, arrows and path trace were the end state already; the labels were stale, as only a window frame called the label functions - RedrawAndGetImage(useRaytracer=True) without a window now calls them for the labels of the view before drawing (with controls.showInImages); test in rendererControlsTest.py (#4141). [log](exudynRevisionLog1.15.md#rg4-111)

### **CLOSED_RG4.112** GetGraphicsData leaves out the sensor traces (#4142)

#4142. Found in RG4.105 (2026-12-13). S. Done 2026-12-13: GetGraphicsData appends the sensor trace lines of the main view (the one builder SensorTraceLines, shared with OpenGL and the raytracer), each line with the item of its sensor; sensorTraceUserFunctionTest.py counts them. [log](exudynRevisionLog1.15.md#rg4-112)

### **CLOSED_RG4.113** exudev crashes printing a linker message that the console code page cannot encode (#4149)

#4149. Found in RG4.110 (2026-12-13); maintainer 2026-12-13: raise it. S. Done 2026-12-13: the driver's stdout and stderr replace what their code page cannot encode; tested in test_exudev.py (#4149). [log](exudynRevisionLog1.15.md#rg4-113)

### **CLOSED_RG4.114** exudev generate with --no-conda names the generator environment (#4150)

#4150. Found in RG4.110 (2026-12-13); maintainer 2026-12-13: raise it. S. Done 2026-12-13: with --no-conda the step of generate names the environment of the running interpreter; tested in test_exudev.py (#4150). [log](exudynRevisionLog1.15.md#rg4-114)

## **OPEN_RG5** Performance

Measurement first, then the code that is actually hot.

Remark (maintainer 2026-11-09, from revision2026c step RG11.7, #2746): objects that compute from the coordinates passed in instead of reading them from their nodes would simplify automatic differentiation and could speed up the finite elements; done only as a measured performance step of this group, together with the numerical differentiation of the Jacobians (evaluation in the log of revision2026b step RG15.1).

Remark (2026-11-10, #2884): the 3D joints have analytic derivatives since revision2026c step RG11.6.3; what remains of their Jacobian and reaction forces is the kinematics and Jacobians of the markers and their projection.

### **CLOSED_RG5.9** Sparse solvers: MKL PARDISO loaded at run time, the threads of the factorization, the back-substitution

Maintainer 2026-11-11: MKL installed by the user (e.g. pip) and used by the C++ through the API, not in the wheel, for the performance gains; the problems of PARDISO determined in an extra study - possibly the format, or other causes; resolvable at least for some classes of problems; the solver checked at least at one of the first steps that it produces a useful factorization. Exudyn's threads cannot be passed to the solvers: for a large system the Exudyn threads idle or stopped, the factorization multithreaded, then back to the Exudyn threads - ideally the solver takes the existing threads. The back-substitution is serial and done much more often than the factorization - whether it can be done by hand at least for Eigen. Design note, now in the internals: [sparseSolvers.md](../dev/internals/sparseSolvers.md).

Maintainer 2026-11-11, later: the sleeping workers cost something for very small thread tasks, and how long they sleep must be decided (as in NGsolve's TaskManager), so at least a setting switches them on and off - exudyn.special for such linear algebra settings during testing; with a constant step size the Jacobian hardly changes in realistic models, so the back-substitutions are many and a parallel one makes sense; revision2026c step RG5.9.5 closed, not done: realistic models (a large ropeway, a complex machine) have no decoupled components, and a user who has them can split them into systems of one SystemContainer - solving those in parallel is a step of its own (RG5.10), critical for the resources shared in the SystemContainer; revision2026c step RG5.9.6 to be measured on the performance tests and the test models with sparse solvers (expected to help little); revision2026c step RG5.9.2-RG5.9.4 now.

Maintainer 2026-11-11, on the next steps: no special tricks for PARDISO (such as factorizing with PARDISO and substituting with SparseLU) - the option is valuable as it is, also where it is slower; PARDISO is expected to pay for very large systems, which come with the planned 4- and 10-node tetrahedra (not a step). revision2026c step RG5.9.7 to be tried; the persistent threads of the TaskManager as revision2026c step RG5.9.8 instead of sleeping workers by default.

Its closed sub-steps are in revision2026c step RG5.9.

Closed 2026-12-17 (maintainer): no open sub-steps; the sparse solvers of revision2026c step RG5.9 and RG5.9.14-RG5.9.18 done.

#### **CLOSED_RG5.9.14** Switch to the parallel substitution by itself for large systems with many solves per factorization

#3632. Maintainer 2026-11-21: the substitution by rows on the threads above some size, for dynamic solvers that factorize rarely and spend their time in the substitution - kept on the list as a performance step. Found: with COLAMD the factors are chains of 1000-4500 levels (revision2026c step RG5.9.7), so a substitution by levels needs the nested-dissection ordering of special.solver.parallelSubstitution, which is experimental and off by default; to be measured: the thresholds of size and of solves per factorization for an automatic switch after the first steps, and whether levels on the COLAMD factors gain anything.

Maintainer 2026-12-02: start with the evaluation; the parallel substitution behind a further experimental flag; a different order of the substitution (and results different in the last digits) is acceptable, as with MKL PARDISO; to be checked also: whether PARDISO gives access to its factors (or a phase that only substitutes) so that the substitution could be done by Exudyn itself.

Evaluated 2026-12-02 by a sub-agent (branch rg5-9-14-eval, Ryzen 9 9950X, 16 cores): levels on the COLAMD factors gain nothing (FEM factors have 1.15-3 rows per level, as the chains), experimental special.solver.eigenSparse.levelSubstitution, to be removed; nested dissection to the leaves (special.solver.eigenSparse.parallelSubstitutionTreeDepth about 12) is the candidate: a Tet4 block of 15246 unknowns 2.3-2.5 times faster per solve on 8 threads (9.3-11.9 to 4.0-4.4 ms) and even serially a better ordering than COLAMD (8.8 against 11.1 ms, factorization 0.67 against 0.95 s); chains: the solve halved on 4-8 threads, but the slower factorization pays only with several hundred solves per factorization. Fixed in the existing parallelSubstitution: a mesh object was one clique of all its coordinates in the ordering (10M triplets, 1.3 s) - groups above 256 coordinates give none. PARDISO: no access to its factors (pardiso_export is the Schur complement), its phase 33 is already the substitution, iparm[24] gained nothing (with METIS and the two-level factorization 1.8 times slower again). Thresholds of a future switch: above 5000 unknowns, 30 solves per factorization, 4 threads, judged after the first factorization. Next: the deep ND as candidate on the performance models, the time outside the timers for chains of 30k unknowns, ANCF and beam models.

Measured 2026-12-02 by a sub-agent (branch rg5-9-14-nd, venvP312, 8 threads, default COLAMD against ND depth 12; fact / solve in s): Tet4 15246 unknowns 0.97/0.82 -> 0.53/0.27 (total 2.17 -> 1.12), Tet4 47616 8.07/1.94 -> 3.87/0.73 (total 10.7 -> 5.3), Tet4 3234-3822 even; Tet10 15246 1.03/0.89 -> 2.13/0.66 (total 2.21 -> 3.07, three times the fill); perf3DRigidBodies 5200 (52 factorizations, 4364 solves) 1.01 -> 0.80 total; chains of 30000 the solve halved, the ND ordering 0.04-0.1 s, paying after about 200-500 solves per ordering; ObjectBeamGeometricallyExact 8014 (a Jacobian every 2.5 solves) 1.85 -> 2.31; ANCF cable 9009 4.2 -> 11.3, as with the pivot threshold 1e-3 nearly every ND factorization falls back to the serial solve (1e-6: as fast as COLAMD, the solve negligible). Depths 8-14 alike. Results agree to 1e-10 (FEM, beam, chains); perf3DRigidBodies and ANCF 1e-7 to 3e-5, the same spread as the default between 1 and 8 threads. Recommendation: no switch by size; if at all, a trial ND factorization above 5000-10000 unknowns, 4 threads and about 30 solves per factorization, kept when the saved substitution outweighs the factorization and ordering, and dropped when parallelSubstitutionSerial grows. Found: the factorization of computeInitialAccelerations is outside all solver timers, also timer.total (with ND it holds the ordering); the sub-timers of models with a mass matrix add up to more than timer.total (massMatrix counted twice?); the pivot threshold of the ND path to be looked at. The log has the tables.

Done 2026-12-03 (#3854): no automatic switch - the nested-dissection parallel substitution pays only for Tet4 meshes above about 8000 unknowns on 4 or more threads and stays experimental and off; its pivot threshold 1e-6; the initialization counted in the timers, massMatrix and python not twice; a structured block factorization from the mbs graph measured and not pursued; the repeated analysis became RG5.9.15. [log](exudynRevisionLog1.15.md#rg5-9-14-2)

#### **CLOSED_RG5.9.15** Reuse the analyzed pattern of EigenSparse by default where the pattern is constant

#3855. The 1.15 measurements of RG5.9.14 showed the COLAMD analysis repeated at every factorization (sparseLUAnalyses equals factorizations), 25-30 % of the factorization timer on chains, beams and ANCF cables. linearSolver.reuseAnalyzedPattern exists, default False. To measure on the performance models (and with contact, where the pattern changes); then the default, or a switch by the solver when the number of nonzeros stays.

Done 2026-12-03: the analysis is kept while the index arrays equal the analyzed ones (bit-identical factors), the retry after a failed factorization removed, default True; factorization -16 % on the sparse test models, -24 % on contact, up to -33 % on chains. [log](exudynRevisionLog1.15.md#rg5-9-15)

#### **CLOSED_RG5.9.16** EigenSparse: static solutions of a stiff clamped solid differ between equal systems

#3863. Found by RG15.6: 2e-6 to 3e-5 relative with EigenSparse, 1e-13 with EXUdense; Newton converged in one step.

Done 2026-12-03: not Eigen - the saddle point matrix of the static solver mixes a stiffness of 1e10 with constraint rows of 1, and the column ordering of the sparse LU fulfils the constraints only to 1e-8; the static solver now scales the algebraic rows and the multipliers by a power of 2 (exact), 1e-14 between the systems; four references moved towards PARDISO and EXUdense. [log](exudynRevisionLog1.15.md#rg5-9-16)

#### **CLOSED_RG5.9.17** PardisoMKL of the solvers without the two refinement steps of every solve

#4003. Done 2026-12-10: iparm[7] = 0 by default, 2 after a factorization with perturbed pivots (MKL 2025.1 does not refine with 0 at all); a PARDISO solve 2-4 times faster, results to round-off; SparseFactorization takes the same rule. [log](exudynRevisionLog1.15.md#rg5-9-17)

#4003. Found in RG15.7.22: iparm[7]=2 of pardisoinit refines every solve twice; measured first. S.

#### **CLOSED_RG5.9.18** solidFEMCantilever.py: the comment on PardisoMKL in the dynamic part

#4012. Found in RG5.9.17. S. Done 2026-12-10: the comment says PardisoMKL is faster from meshRefinement = 2 on for both solves, and the dynamic part keeps the solver of the static one instead of switching to EigenSparse. [log](exudynRevisionLog1.15.md#rg5-9-18)

### **CLOSED_RG5.10** Solve the systems of one SystemContainer in parallel, each on its own thread

#3433. Approved by the maintainer 2026-11-11 (in place of revision2026c step RG5.9.5): a model of independent parts is split by the user into systems of one SystemContainer; first a study of what the systems share (renderer and visualization data, Python user functions and the GIL, output files, the TaskManager, pySpecial and other globals), then a design.

Maintainer 2026-11-11: the pre-analysis of what the systems share now.

Maintainer 2026-11-11, on the concept given in the chat: RG5.10 needs a design file and is bigger than thought, still good to continue; more general than a SolveDynamicParallel - the main gain is a parallel solve of loosely coupled systems (several machines or robots in a factory handling common objects); a common mapping of the results for the solution file and the SolutionViewer; two starting points to compare, several systems of one SystemContainer and decoupled parts of one system solved in parallel; for several systems, a super-system that receives the coordinates of the subsystems after each synchronization step and is the one drawn and written; a solver of its own for each subsystem, so that implicit-explicit coupling works at once. The revised concept: docs/dev/design/coupledSystems.md (removed 2026-12-05 with RG9.31, not to be done), to be evaluated by the maintainer.

HALTED 2026-11-12 (maintainer): unclear whether it is continued. Python user functions, PreStepUserFunctions and the like are only one problem of the approach; fully decoupled systems can already be solved with Python's multiprocessing library, independent Python processes without any synchronization problem - with only the results to be joined at the end, while a finer synchronization would be comparatively hard. The design note coupledSystems.md stays as the record of the concept.

Its closed sub-steps are in revision2026c step RG5.10.

Maintainer 2026-12-06: paused, probably not before the release 1.15; #3433 deferred until 2027-06-01.

Closed 2026-12-21, not done (maintainer; #3433 closed): kept as an idea, but it opens too many problems; independent systems are solved more easily with multiprocessing in separate Python processes.

### **CLOSED_RG5.18** Objects compute from the coordinates passed in, measured as a performance step

#2746 (triage 2026-11-26): the measured performance step of revision2026c step RG11.7, with the numerical differentiation of the Jacobians; also what dv/dq of the superelement markers needs (#3215).

Closed 2026-12-21, not done (maintainer; #2746 closed): it mattered for the connectors; the objects of the revised framework do not need it.

### **CLOSED_RG5.19** ObjectANCFThinPlate: a faster Jacobian than automatic differentiation

#3836. Found 2026-12-02 with the example contactFlexiblePlate.py: about 3 ms per element and update, twice with damping, most of the 50 s of the example.

Done 2026-12-03: the analytic Jacobian (membrane, bending, Kelvin-Voigt damping), the AD path removed; 13 to 35 times faster, contactFlexiblePlate.py 15 s instead of 35 s; new ANCFThinPlateJacobianTest. [log](exudynRevisionLog1.15.md#rg5-19)

### **CLOSED_RG5.20** A fastmath build: all AVX instructions, the native math functions and fast floating point, results not reproducible

#3845. Maintainer 2026-12-02, after measurements of the fast module on the Mac: one option of the build (exudev build --fastmath, a variable of setup.py) switches the flags and macros together; its own module name as the fast module; users check the results themselves; compared once with the regular and the fast module on a rigid body on a curve with contact, an ObjectSolidFEM model and one more contact model.

Done 2026-12-02: exudynCPPfastmath, /fp:fast and the std math functions; GeneralContact 2x, ObjectSolidFEM 1.38x the regular module. Maintainer 2026-12-07 (D19, #3928): /fp:fast stays - the module shows what is ultimately possible, built by the user only, checked by the user against the regular module; not in the test suite (--fastmath-module removed), one trial run: no crash, no NaN. [log](exudynRevisionLog1.15.md#rg5-20)

#### **CLOSED_RG5.20.1** The nan checks of the solvers by the bits of the exponent, for the fastmath module

#3848. Under MSVC /fp:fast the comparisons with nan and std::isnan are not kept, == ignores nan. EXUstd::IsFinite tests the exponent bits; the Newton convergence and divergence, the step size controller, the implicit Runge-Kutta residual, the explicit stages and the zero error of the explicit estimate use it. Large finite numbers are caught by newton.maximumSolutionNorm already.

[log](exudynRevisionLog1.15.md#rg5-20-1)

#### **CLOSED_RG5.20.2** The explicit solvers stop at nan coordinates

#3849. In every module the fixed step explicit solvers return success with nan coordinates, and DOPRI5 accepts nan steps at minStepSize; a SolverError at the first step that is not finite, an O(n) test per step.

Done 2026-12-02. [log](exudynRevisionLog1.15.md#rg5-20-2)

### **CLOSED_RG5.21** The performance history shows a comparable mean of the test files of the newest version over all versions

#3865. Maintainer 2026-12-03: a line of all tests of the last run, earlier versions with the first time of a test that did not exist yet, averaged, slightly thicker. Done 2026-12-03: a row of the tables and a thick black line in the plots (red is taken by a test file). [log](exudynRevisionLog1.15.md#rg5-21)

### **CLOSED_RG5.22** The implicit solvers scale the constraint equations by the stiffness of the coordinates

#3867. Maintainer 2026-12-04: option B of the evaluation of 2026-12-03 - the power-of-2 scaling of the constraint rows that the static solver has for the sparse LU (RG5.9.16), taken from the diagonal of the ODE2 Jacobian, in one place of the solver base for the static and the implicit dynamic solvers and every linear solver, on top of the step-size scaling; a setting of linearSolver switches it off. Not chosen: a full row and column equilibration of the system matrix (option C), only if a model with badly scaled ODE coordinates comes up. Done 2026-12-04: `linearSolver.scaleConstraints`, default True; a Jacobian singular with the scaling (redundant constraints) is factorized again without it. [log](exudynRevisionLog1.15.md#rg5-22)

### **CLOSED_RG5.23** ObjectContactSphereSurface: an analytic Jacobian

#3868. From the cleanup review of group 17 ([log](exudynRevisionLog1.15.md#rg17-cleanup)); maintainer 2026-12-04: if straightforward, by the shared contact-point Jacobian of the curve and surface contacts. Done 2026-12-04: by the shared contact-point Jacobian; results to round-off, 10 to 20 percent faster on the surface contacts. [log](exudynRevisionLog1.15.md#rg5-23)

### **CLOSED_RG5.24** The implicit solver warns of memory allocations in every step in ballOnRubberMat.py

#3871. Maintainer 2026-12-04: the warning of 108443 allocations, ObjectContactSurfaceSurface against a SpherePatch. Done 2026-12-04: not reproduced without the renderer; the allocation counters were global and counted the graphics data of the render thread - per thread now; the allocations per patch of the superelement surface markers removed. With the renderer to be confirmed by the maintainer. [log](exudynRevisionLog1.15.md#rg5-24)

### **CLOSED_RG5.25** ObjectContactCurveSurface and ObjectContactSurfaceSurface: one loop over the contact points

#3881. From the cleanup review of group 17; maintainer 2026-12-04: yes, one shared function for the loop over the contact points, the source of the points the only difference. Done 2026-12-04: SurfacePointsContact.h; the SurfaceSurface models move at round-off (one order of a sum), references unchanged. [log](exudynRevisionLog1.15.md#rg5-25)

### **CLOSED_RG5.26** Memory allocations of the explicit solver with ObjectContactConvexConvex

#3890. Found by the demos (RG11.18, hydraulicTipper.py); maintainer 2026-12-04: a step. From about 4.5 s the explicit solver warns of memory allocations in every step, from the convex contacts. Done 2026-12-04: not the contacts - the Euler-parameter term of the explicit solvers allocated in every evaluation; members of the solver now. [log](exudynRevisionLog1.15.md#rg5-26)


### **CLOSED_RG5.27** Raytracer: the grid traversal of a camera ray starts at the near plane

#4225. A user request (maintainer 2026-12-16): a camera on a robot hand sits right next to the dense STL meshes of the hand and gripper; with the near plane at 5 cm (camera.nearFarPlaneOffset = [0.05, 30, 1]) these meshes are not in the image, but each camera ray starts TraverseGrid at the camera and rejects the hits before the near plane only after the triangle test (IntersectRayWithItem, minDistanceZ). Start the traversal at the near plane and skip the cells before it; the image unchanged (a test comparing the images), a performance model of a camera close to a dense mesh. S-M.

Done 2026-12-16 (#4225 resolved): TraverseGrid starts at tStart, the parameter of the near plane of a camera ray (from minDistanceZ), a little before it for the round-off; PerformanceModels/raytracerNearPlaneBenchmark.py (four tori of 256 x 64 tiles between the eye and the near plane): 3.0 s before, 0.053 s after, without the tori 0.009 s, the images the same MD5 in both builds; test_raytracerNearPlane.py: the image with the meshes before the near plane is the image without them, and they are in the image with a near plane in front of them. [log](exudynRevisionLog1.15.md#rg5-27)

### **CLOSED_RG5.28** The time of the gates: where pytest spends it, the image tests only where the rendering changed

#4239. Maintainer 2026-12-16: every commit waits for the gates, about 6 min (build 1.5, regeneration 0.7, the suite in parallel 1, pytest with 8 workers 3); the renderer image tests, each starting a renderer in a process of its own, dominate pytest. First an overview of the durations by file and test, shown to the maintainer; then measures - fewer renderer starts, several images per process, and the image tests skipped in the gates when a commit touches none of the files of the rendering (a list of paths; the full set before a release and on CI). M.

Done 2026-12-16 (#4239 resolved): the overview (pytest -n 8 --durations): 733 s of test time, of it 541 s test_testModels.py, which runs the 431 test models and mini examples of runTestSuite.py once more; the renderer image tests 46 s, about 6 s of the wall time. The measure: the pytest of the gates is `exudev pytest`, which leaves test_testModels.py out (as WORKFLOW.md says): 47 s instead of 165 s; the image tests stay in the gates, skipping them would save about 6 s. [log](exudynRevisionLog1.15.md#rg5-28)
### **CLOSED_RG5.29** The performance tests of the Exudyn paper in PerformanceModels, evaluated by one command into a report per processor and platform

WSL 2026-12-20 (sub-agent, [log](exudynRevisionLog1.15.md#rg5-29-wsl)): the report AMD-Ryzen-9-9950X_WSL_fast.md of the primary series with the Linux fast module, without the engine (no ngsolve in WSL); 1 thread 4-38 % faster than on Windows, the best times about equal, the optimum at 8 threads. The engine added after ngsolve was installed in WSL (best 1.27 s on 4 threads, [log](exudynRevisionLog1.15.md#rg5-29-wsl-engine)); performanceErrors.md states the WSL thread scaling. Open: the Windows run of 1.15, macOS and the i9 by others.

#### **CLOSED_RG5.29.1** The paper scripts one per model, the relics removed, the models in the report

#4307. Maintainer 2026-12-20: the robot tests are not visible in the folder (paperParameterVariation.py ran the mass-spring-dampers and both robot cases); relics such as the fixed factor ff removed; the report names per model the steps, the end time, the bodies, the ODE2 and AE coordinates and the solver in a few lines. S.

Done 2026-12-20 (#4307 resolved): paperParameterVariation.py split into paperMassSpringDampers.py and paperRobots.py (--kinematicTree); ff, the zero offsets of the robots and the constant switches of paperBeltDrive.py removed, its parameters those of the improved belt; the quick runs of all models give the same results, iterations and Jacobians as before; TimedSolve records the steps, the end time, the solver and the bodies; the report has a table "The models"; performanceErrors.md names the scripts. The current WSL run uses the scripts before the change. [log](exudynRevisionLog1.15.md#rg5-29-1)

#4292. Maintainer 2026-12-19: the performance tests of the paper in tmp/ExudynPaperRechecked, simplified and cleaned, in a subfolder of python/PerformanceModels; started by hand, evaluated by one command line call that writes a brief Markdown report for a processor and platform (the multithreaded performance on that processor), which is added to the documentation; the performance section of the manual refers to the reports for the results. Run on Windows and in WSL (fast module); others run them on macOS and on the i9 of the paper. Reopens the topic of the paper's tests if needed. M.

Implemented 2026-12-19 ([log](exudynRevisionLog1.15.md#rg5-29)): paperReport.py writes the report of a run to docs/manual/performanceReports/<processor>_<platform>.md, included by the manual; the first report is the 1.13 run on the Ryzen 9 9950X; runAll.py --module fast for WSL. Open: the runs on Windows (1.15) and in WSL by the maintainer, macOS and the i9 by others. Maintainer 2026-12-20: the scripts stay in python/Examples/publications/MSD2024Gerstmayr, where performanceErrors.md names them.

Closed 2026-12-21 (#4292 resolved): the scripts, the report and the WSL report with the engine are done; the Windows run of 1.15 is a task before the release, RG1.17 (maintainer). [log](exudynRevisionLog1.15.md#rg5-29-closed)

#### **CLOSED_RG5.29.2** The suite in the Linux container: 2 warnings renderer.callbackFailed

#4324. Found in the WSL run of RG5.29: runTestSuite in the Linux container counts warnings.renderer.callbackFailed 0 -> 2 against the baseline; the models and the cause found, then the callback or the baseline fixed. S.

Done 2026-12-21 (#4324 resolved, sub-agent): the warnings come from rendererControlsTest.py on purpose and appear on Windows as well; the baseline of runTestSuite (diagnosticsBaseline.json) was older than that test and is renewed from the Windows run of 1.14.540; WORKFLOW.md says which run writes it. [log](exudynRevisionLog1.15.md#rg5-29-2)

### **OPEN_RG5.30** The parallel substitution of EigenSparse evaluated again, with the fewer Jacobian updates

#3632. Maintainer 2026-12-21: with the recent drop of the Jacobian updates (the modified Newton in the local frames, #4305, and the connector Jacobians, #4319) a factorization serves many more solves, so the parallel substitution should cut the solver time of larger systems. What exists: `simulationSettings.linearSolver.eigenSparse.parallelSubstitution` (experimental, off), only for `EigenSparse` with non-symmetric matrices (SparseLUParallel: a nested-dissection ordering, the forward and backward substitution by its subtrees on the threads of `parallel.numberOfThreads`), with `parallelSubstitutionPivotThreshold` (1e-6) and `parallelSubstitutionTreeDepth` (0: about two subtrees per thread; about 12 for meshes); `levelSubstitution` (levels of the COLAMD factors) gained nothing and is to be removed. Measured before (2026-12-02/03, docs/dev/internals/sparseSolvers.md section 4.2, the log of RG5.9.14): the solve 2-4 times faster on 8 threads, the factorization 7-70 % slower on 8 threads; whole runs: chains of 1000 and more bodies with modified Newton 9-13 % faster, Tet4 meshes of 15000-48000 unknowns 2 times faster, Tet10 and full Newton slower. To do: the ratio of solves to factorizations and the share of the substitution in the solver time on the performance models and the larger test models with the present solver, then the parallel substitution against the default on those with many solves per factorization; the result decides an automatic switch (size, solves per factorization, after the first steps), the default, or leaving it experimental. M.

## **CLOSED_RG6** Graphics and rendering

The renderer, the settings dialogs, and the rendering revision they are heading for. Not planned, by decision: a
raytracer for curved geometry and curved Hex20 faces (#2709).

Closed 2026-12-11 with its cleanup review: one helper for the graphics data without a window and one for the double click, leftovers and stale texts of the steps removed, no result changed. [log](exudynRevisionLog1.15.md#rg6-cleanup) Raised: #4064, #4065, #4066 (RG1.9.14-16). Reopened 2026-12-13 for the settings groups iconBar and controls (RG6.52, RG6.53) and closed again with them; their review: the uses of the former names replaced except in the released 1.14 entries of revisions.md and the deprecation table, the #4127 entry of revisions.md on controls.showInImages. Reopened 2026-12-13 for RG6.53.1 and closed again with it; its review: no use of the top-level iconBar or controls left outside the released 1.14 entries; the live position of the controls proposed to the maintainer.

2026-12-12: open again for the scopes and the window controls of the journal bearing examples (decided in the chat, recorded in journalBearing.md (the design note, removed 2026-12-16) section 11), RG6.47 to RG6.51.

Closed again 2026-12-12 with its cleanup review: two helpers of the logarithmic ticks and one of the logarithmic slider, the text function of the elements named DisplayedText and "label" kept for the label element, one shared description of the controls, texts re-wrapped and completed, no result changed. [log](exudynRevisionLog1.15.md#rg6-cleanup2) Raised: #4123, #4124, #4125, #4126 (RG1.9).

Closed again 2026-12-13 after RG6.54, see [log](exudynRevisionLog1.15.md#rg6-closed-3).

### **CLOSED_RG6.36** The solution viewer reopens with the view of the renderer before

#3774 (2026-11-27): to the plan 1.15 with the transition; cancelling zoomAll in SetState was tried before the release and reverted.

2026-11-29, in part: the cause found and fixed in the code (Stop stored no view); to be confirmed by GUI check S1, see [log](exudynRevisionLog1.15.md#rg6-36-a).

2026-11-29: GUI check S1 (maintainer): the view is restored; the size and the position of a resized or moved window are not - the window is created before the stored state is applied. Proposed on #3774: the stored geometry applied when the next window of the session is created.

2026-11-29 (maintainer: the revised proposal accepted): SetState, and with it RestoreSavedState, writes the size and position into the settings of the view as before and requests the open window to take them; the render loop resizes and moves it. Start stays independent of exu.sys. To be confirmed by GUI check S1, see [log](exudynRevisionLog1.15.md#rg6-36-c).

2026-11-29: GUI check S1 (maintainer): the size and position are restored - done; #3774 resolved.

### **CLOSED_RG6.37** nodes.drawNodesAsPoint renamed nodes.drawSimplified, the former name deprecated

#3796. 2026-11-29: renamed everywhere, the former name deprecated. [log](exudynRevisionLog1.15.md#rg6-37)

### **CLOSED_RG6.38** The icon bar: a click on Contour or Display opens visualizationSettings with only its groups expanded, a click on View does nothing

#3797. Maintainer 2026-11-28: the repetition of the last choice (lastView, lastDisplay, lastContour of IconBarState, per view, not saved) is not intuitive and goes; Contour opens the dialog with the contour group expanded, Display with view0 camera, scene and window expanded; GUI.md and docs/dev/GUI_MANUAL_CHECK.md follow.

2026-11-29: done as decided; the dialog of the visualization settings takes the groups to open, see [log](exudynRevisionLog1.15.md#rg6-38).

2026-11-29: the manual GUI check of I3, I5, I6 done by the maintainer: they work.

### **CLOSED_RG6.39** A double click with the left mouse button selects an item in the render window, a single click only activates it

#3804, maintainer 2026-11-29: the click that activates the window, e.g. coming back from the solution viewer, selected an item.

2026-11-29: GUI check R5 (maintainer): works, but after a double click a second item can be selected only after the highlight period (2 s) has ended; it should be accepted at once. Not found by reading the code - neither the double-click detection (reset after a selection) nor the selection rendering depends on the highlight; the maintainer is asked what the second double click shows.

2026-11-30 (maintainer: the second double click during the highlight shows nothing): the reading of the code finds no dependence of the double click or of the picking on the highlight; MouseSelect now ends the highlight of the earlier selection before it picks, so that it picks in the state after the highlight period, where it worked. The cause itself is not identified; GUI check R5 by the maintainer again, see [log](exudynRevisionLog1.15.md#rg6-39-b).

2026-11-30, GUI check R5 by the maintainer: it works - the selection depends on the speed of the graphics update and needs the mouse at rest between the two clicks, which is fine; done. [log](exudynRevisionLog1.15.md#rg6-39-c)

### **CLOSED_RG6.40** interactive.advanced.selectionDoubleClick switches the selection with the left mouse button between a double and a single click

#3812, maintainer 2026-11-30: the double click may be annoying for users who check many items; a flag in interactive.advanced lets them select with a single click. 2026-11-30: done, default True (double click); GUI check R5b. [log](exudynRevisionLog1.15.md#rg6-40)

### **CLOSED_RG6.41** visualizationSettings.contact.color.curves for the curves of the contact items

#3869. From the cleanup review of group 17; maintainer 2026-12-04: yes, it is missing. Done 2026-12-04: default the color of the connectors, the look unchanged. [log](exudynRevisionLog1.15.md#rg6-41)

### **CLOSED_RG6.42** ObjectContactFrictionCircleCable2D draws its segments without contact regardless of contact.show.curves

#3880. Found by RG6.41; maintainer 2026-12-04: yes, raise and resolve. Done 2026-12-04: both cable contacts draw their segments only with show.curves. [log](exudynRevisionLog1.15.md#rg6-42)

### **CLOSED_RG6.43** EnableView and DisableView of a renderer without a window

#3908, found by the ROS 2 interface (RG11.15); Maintainer 2026-12-05: do it. EnableView before the first use of an inactive renderer is lost, DisableView enables the view. Done 2026-12-05: both fixed, tested in test_rendererState.py. [log](exudynRevisionLog1.15.md#rg6-43)

### **CLOSED_RG6.44** The camera of a raytraced view inside the graphics of its own body

#3909, found by the ROS 2 interface (RG11.15); Maintainer 2026-12-05: add a step. Cause, found 2026-12-05: the body is not without graphics - mbs.CreateRigidBody with an empty graphicsDataList draws the box of its inertia, and the camera at the marker sits inside it; the raytracer hits the inside of the box from every pixel, a single colour (the OpenGL view looks out through the back faces). Proposed: a near distance of the raytraced camera, as the near plane of OpenGL - the rays start at a small distance from the eye (a setting in raytracing, with a default from the scene size); AddCameraPublisher and the docstring of camera.trackMarker say that the graphics of the body around the camera hide the view; a test with the camera in the inertia box of its body. [log](exudynRevisionLog1.15.md#rg6-44-cause)

Done 2026-12-05, otherwise than proposed: the near distance exists - camera.nearFarPlaneOffset with flag 1 sets the near plane of the raytracer too, and with it the image shows the scene. No new setting; AddCameraPublisher takes nearDistance and sets it, its docstring and the description of camera.trackMarker say that the graphics around the camera hide the view; testCameraInsideItsBody in test_rosInterface.py. Closed 2026-12-11 (maintainer: close it); the cleanup review stays with the closing of group RG6. [log](exudynRevisionLog1.15.md#rg6-44)

### **CLOSED_RG6.45** SetModelView before the first image without a window is kept

#4022, found in RG15.7.25. #4022 done 2026-12-10 (agent): SetModelView without a renderer initializes the render state before it sets the view and computes the scene of its view after it, no ZoomAll (which moved the camera of camera-centric views); testTheModelViewBeforeTheFirstImageIsKept in test_rendererState.py, raytracerBackFaceTest.py sets the zoom it was calibrated with, rendererNOGLFWexample.py without the ZoomAll of the workaround (the same image). [log](exudynRevisionLog1.15.md#rg6-45)

#### **CLOSED_RG6.45.1** SetModelView with zoom=0: an empty image, the description says 0 computes the zoom

#4042. Found in RG6.45. S. Done 2026-12-11 (agent): SetModelView with zoom=0 fits the scene as ZoomAll in the rotation given (zoom and center, the centerPoint given is not used); testSetModelViewWithZoom0FitsTheScene in test_rendererState.py. [log](exudynRevisionLog1.15.md#rg6-45-1)

#### **CLOSED_RG6.45.2** ShowImage with modelRotation on an initialized container

#4043. Found in RG6.45, to be verified first. S. Done 2026-12-11 (agent): real - only the first image of a container took the rotation; ShowImage puts modelRotation into the render state (SetState) instead of initialModelRotation; testShowImageTakesTheModelRotationOfEachCall in test_rendererState.py. [log](exudynRevisionLog1.15.md#rg6-45-2)

### **CLOSED_RG6.46** Raytracer: no dark pixels on a large plane seen at a skew angle

#4026, found by the maintainer. Not reproduced 2026-12-11 (agent, no change): 0 dark pixels in the view of the issue over planes, zooms, image sizes, lights, shadows and materials; needs the script or the settings of the case from the maintainer. Maintainer 2026-12-11: the case is tmp/testPlaneRaytracer.py with a screenshot of the dark pixels; a larger imageSizeFactor shows more of them. Done 2026-12-11: reproduced - the plane transparent; the refracted ray hit the plane again within the round-off at the skew angle; secondary rays start off the surface, raytracerTransparentPlaneTest.py. [log](exudynRevisionLog1.15.md#rg6-46)

### **CLOSED_RG6.47** Logarithmic axes of the scopes (logX, logY) in OpenGL and the raytracer

#4099. Suggestion C1 of the journal bearing examples; maintainer 2026-12-12: add. M. Done 2026-12-12: `logX`, `logY` per scope (VSettingsScope); decade ticks with sub-ticks 2..9, labels as the linear axis, ranges/zoom/drag in log10 coordinates, values <= 0 break the lines; static graphics in values; scopeLogAxesTest.py; GUI.md, internals/scope.md, revisions.md. [log](exudynRevisionLog1.15.md#rg6-47)

### **CLOSED_RG6.48** componentNames of sensors in the legends of the scopes and of PlotSensor

#4100. Suggestion C2; maintainer 2026-12-12: yes, the default keeps working without names. S. Done 2026-12-12: `componentNames` (list of str, default []) for all sensor types, shown as `name-component` in the scope legends and `name, component` in PlotSensor; a wrong number of names is a ModelError at the start of the simulation; new type StringList in the generator; sensorComponentNamesTest.py. [log](exudynRevisionLog1.15.md#rg6-48)

### **CLOSED_RG6.49** WindowControls.Label: a text updated by a function

#4101. Suggestion C3; maintainer 2026-12-12: add. S. Done 2026-12-12: WindowControls.Label(function, period) and SC.renderer.AddLabel/SetControlText; the main thread asks the label functions after each frame that shows a label (#4101). [log](exudynRevisionLog1.15.md#rg6-49)

### **CLOSED_RG6.50** WindowControls: larger default height of the buttons, sliders and labels

#4102. Maintainer 2026-12-12: the elements are usually too small. S. Done 2026-12-12: WindowControls defaults columnWidth 0.3, rowHeight 0.07 and the new fontSize 14 (was 0.22, 0.055, 12); screenshots before/after at 1024x768 and 1600x1000 (#4102). [log](exudynRevisionLog1.15.md#rg6-50)

### **CLOSED_RG6.51** WindowControls.Slider with a logarithmic scale (log=True)

#4103. Suggestion C4; maintainer 2026-12-12: yes. S. Done 2026-12-12: AddSlider/WindowControls.Slider(log=True), the track logarithmic in C++, the value itself in the label and the user function; minMax positive or ValueError (#4103). [log](exudynRevisionLog1.15.md#rg6-51)

### **CLOSED_RG6.52** visualizationSettings.iconBar: the icon bar settings in their own group, not in images by default (#4143)

#4143. Requested by the maintainer 2026-12-13. The general.iconBar* settings of 1.14.6 deprecated for one year. Together with RG6.53. Done 2026-12-13: visualizationSettings.iconBar (scaling, foldDistance, timeout, startTime, showInImages=False) and controls.showInImages (True); general.iconBar* and iconBarAndControlsInImages deprecated until 2028 (the latter forwards to iconBar.showInImages); tests in rendererControlsTest.py and test_iconBar.py. [log](exudynRevisionLog1.15.md#rg6-52)

### **CLOSED_RG6.53** visualizationSettings.controls: the look of WindowControls and the controls and scopes in images (#4144)

#4144. Requested by the maintainer 2026-12-13: font size, element height, position offset, vertical gap; the controls and scopes in images by default. Done 2026-12-13: visualizationSettings.controls fontSize, textColor, backgroundColor (AddButton/AddSlider/AddLabel without them), left, top, columnWidth, rowHeight, rowGap (WindowControls arguments default None = the settings); controls.showInImages also for the scopes; test in rendererControlsTest.py. [log](exudynRevisionLog1.15.md#rg6-53)

#### **CLOSED_RG6.53.1** The icon bar settings in general.iconBar, the controls settings in interactive.controls (#4147)

#4147. Requested by the maintainer 2026-12-13: fewer top-level groups; the unreleased top-level iconBar and controls move without deprecation, the general.iconBar* names of 1.14.6 removed in 2027; the note on top with the contour bar; with it a proposal to move the column of controls live. Maintainer's defaults: controls.fontSize 12, rowGap 0.005. M. Done 2026-12-13: visualizationSettings.general.iconBar and interactive.controls (sub-structures, the top-level groups removed without deprecation); general.iconBar* of 1.14.6 forward to general.iconBar.* until 2027; note on controls.top with the color bar; tests in rendererControlsTest.py and test_iconBar.py; the settings act only when an element is added - a live offset and dragging with the right mouse button proposed to the maintainer. [log](exudynRevisionLog1.15.md#rg6-53-1)

### **CLOSED_RG6.54** interactive.controls.offset moves the controls live, CTRL+left drag moves them (#4154)

#4154. Proposed in RG6.53.1; maintainer 2026-12-13: the offset yes, the drag with CTRL + left mouse button, the column laid out by the C++ not; the settings that act only when WindowControls adds an element get a short NOTE. M. Done 2026-12-13: `interactive.controls.offset` [dx, dy] is added by `ControlRectangle` to every element at every frame (OpenGL, raytracer, mouse hit-test and slider), so that a script or the settings dialog moves the controls live while `GetControls()` keeps the locations; CTRL + left drag over any button, slider or label writes the offset (clamped so that a part stays in the window) without the element acting; the eight add-time settings carry a short NOTE; mouse table, GUI.md, revisions.md; rendererControlsTest checks the shifted raytraced image to the bit; the drag itself is checked by hand only. [log](exudynRevisionLog1.15.md#rg6-54)

### **CLOSED_RG6.55** SolutionViewer as its own dialog: play bar, logarithmic period and increment, play range, go to a time, delete images (#4345)

#4345. Maintainer 2026-12-22: the viewer independent of InteractiveDialog (the help button was on a row of its own); play bar with one step forward and back (also LEFT/RIGHT), the time shown and typed to jump; increment logarithmic 1..1000 and update period logarithmic 0.005..60 s on rounded values; Loop, Once, Back and forth; a play range; Record frames, Make mp4, Delete images (offered after Make mp4); not added: real-time factor, record-one-cycle button, keys in the render window, time marker in PlotSensor. M.

Done 2026-12-22: interactive.SolutionViewer as a tkinter dialog of its own, the stepping in _SolutionPlayer (tested without a window in test_solutionViewer.py); play bar, time entry, increment 1..1000 and period 0.005..60 s on rounded logarithmic values, play range, Loop/Once/Back and forth, Record frames, Make mp4 (offers to delete), Delete images (counter back to 0); keys bound ahead of the widget bindings; driven in a script with a pendulum. [log](exudynRevisionLog1.15.md#rg6-55)

#### **CLOSED_RG6.55.1** SolutionViewer: fine tuning after the maintainer's test (#4347)

#4347. Maintainer 2026-12-22: larger play button without the word Play, Pause as a word; time field 30% shorter; i / n in a sunken field; a gap above the step slider; sliders twice as high, a click beside them moves by one step or value; range, modes and images in folders, wider mode buttons (layout asked). S.

Done 2026-12-22: large triangle in a play button of unchanged size, Pause as a word; shorter fields; i / n sunken with fixed width; '?' in the play bar; gap above the step slider; sliders about twice as high, a click beside the knob moves one step or value; modes always visible as three wide buttons; folders Range and Create animations. [log](exudynRevisionLog1.15.md#rg6-55-1)

#### **CLOSED_RG6.55.2** The GUI manual check for the release: the new SolutionViewer and diff & store (#4348)

#4348. Maintainer 2026-12-22: docs/dev/GUI_MANUAL_CHECK.md updated for the new SolutionViewer and the settings dialog rows (V12-V17, S1-S7). S.

Done 2026-12-22: GUI_MANUAL_CHECK.md R14, V12-V17, S1-S6 for the new dialogs. [log](exudynRevisionLog1.15.md#rg6-55-1)

#### **CLOSED_RG6.55.3** SolutionViewer: editable fields, finer slider values, smaller sliders and labels (#4349)

#4349. Maintainer 2026-12-22 after testing RG6.55.1: the time and range fields take no text; sliders at 75% height; step field and folder names at 80% of the font, folders set apart; finer values of period and increment. S.

Done 2026-12-22: the window's bindings leave the edit fields alone (they took the focus back, q closed the dialog); sliders at 75%, step field and folder names at 80% of the font, tinted folders; finer period and increment values. [log](exudynRevisionLog1.15.md#rg6-55-3)

#### **CLOSED_RG6.55.4** SolutionViewer: the fields applied when they lose the focus; the animation buttons of one height (#4350)

#4350. Maintainer 2026-12-22 after testing RG6.55.3. S.

Done 2026-12-22: the fields apply on FocusOut, ESCAPE gives the value back first; the three animation buttons of one height. [log](exudynRevisionLog1.15.md#rg6-55-4)

### **CLOSED_RG6.56** Settings dialog: diff & store in one window, store view, no close button (#4346)

#4346. Maintainer 2026-12-22: the bottom row overloaded; diff to default, changes since start, store settings and store positions become one button 'diff & store...' that opens the code window with the choice and the store buttons; store model view becomes store view; close removed. S.

Done 2026-12-22: the row is diff & store..., store view, reset, revert, undo, '?'; one window with the views differences to the defaults (store in config.json, -> CFG0..3), changes since opened and window positions (store in config.json); tested in test_guiValues and driven in a script. [log](exudynRevisionLog1.15.md#rg6-55)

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
member functions a C++ item must provide (#1139, checked when it compiles by revision2026c step RG9.6).

Maintainer 2026-11-26: the old issues of this step are closed as moved to new issues; the step is defined, with new issues, when RG8 starts.

### **OPEN_RG8.10** Let an item take a user function compiled in C++

#1767 (prototypes and registration), #1768 (a pybind object that holds them), #1769 (the capabilities of
`PythonUserFunctionBase`), #1751 (the injection through the item); after RG8.1 to RG8.3.

Maintainer 2026-11-26: the old issues of this step are closed as moved to new issues; the step is defined, with new issues, when RG8 starts.

## **CLOSED_RG9** Structural core improvements

The architecture of the core, where one change touches every item; the HUGE issues are its backlog (#354 automatic
differentiation, #1104 the generic object, #1722 `exudyn.Parameter`, #88 data dependencies, #1821 kinematics and #1822
inverse-dynamics solvers). This is where **2.0** comes from (decision D15). Put off: the energy of contact and
special objects (#2202).

2026-12-04: all steps closed with RG9.29.3. 2026-12-05: the cleanup review of the group done; eight findings proposed as issues. [log](exudynRevisionLog1.15.md#rg9-cleanup)

### **CLOSED_RG9.20** A force sensor of bodies, with the loads as GeneralContact collects them

#1989 (triage 2026-11-26): an extension of SensorBody. The proposal accepted by the maintainer on 2026-12-02, with the kinematic tree added where possible; the sub-steps are the body types.

The idea: the force on a body is computed when the sensor is evaluated, not during the solve, so that it costs nothing in the Newton iteration and is exact at the output state.

- **At Assemble**, for each `SensorBody` measuring `Force` or `Torque` (and `SensorKinematicTree` for a link, RG9.20.4): the list of the items acting on the coordinates of the body - the connectors and constraints whose markers include the node(s) of the body, the loads on markers of the body or its nodes, and the GeneralContact if it contains the body (its flag `computeContactForces` switched on automatically, as the issue suggests).
- **At the evaluation**: only those items are evaluated, their contributions to the generalized forces of the body's coordinates added: connectors by their ODE2 LHS, constraints by $\mathbf{C}_{\mathbf{q}}^{\mathrm{T}} \boldsymbol{\lambda}$ with the current algebraic coordinates, loads with the load factor of the static solver, the contact from the system vector of GeneralContact through the LTG list of the body.
- **The sources**: a sensor parameter selects them (connectors, constraints, loads, contact; default all), so that, for example, gravity can be left out.
- **Sign**: the force acting on the body (the negative of the LHS contributions), in global coordinates; a local variant (`ForceLocal`, `TorqueLocal`) in the body frame where the output variable exists.
- **Not chosen**: the total force from the body's equation of motion (mass times acceleration plus its own terms) is cheaper, but cannot separate the sources.

**Refused in CheckPreAssembleConsistency** (a clear message naming the body, the sensor and the reason), for every case that would give a wrong force:

- a body whose nodes are shared with another body or object with mass (beam chains, ANCF cables, FE elements, two bodies on one node, an `ObjectGenericODE2` over the nodes): the force between the shared parts cannot be separated;
- an item on the body's coordinates whose force is not computed by an evaluation the sensor can repeat (an object acting through its own coordinates without a connector interface, `ObjectGenericODE2` / `ObjectGenericODE1` adding to the body's coordinates);
- the output variable not available for the body type (see the sub-steps).

The sub-steps:

Maintainer 2026-12-02, decided: the output variables Force and Torque (also for the mass point), ForceLocal and TorqueLocal for the bodies with a local frame; the generalized force of RG9.20.3 as the new output variable ForceCoordinates (more intuitive than ForceGeneralized, usable at other places); the other proposals accepted - RG9.20 is ready to start.

Done 2026-12-03 with RG9.20.1 to RG9.20.5: SensorBody (mass points, rigid bodies, FFRF bodies, ForceCoordinates) and SensorKinematicTree (external force and joint reaction), documented in the introduction, *The forces on a body*. [log](exudynRevisionLog1.15.md#rg9-20-5)

#### **CLOSED_RG9.20.1** The force sensor framework and the mass point

The framework and the mass point (`ObjectMassPoint`, `ObjectMassPoint2D`, `ObjectMass1D`). The list of the acting items at Assemble, the evaluation of their contributions on the body's coordinates, the parameter of the sources, the refusals of RG9.20 in CheckPreAssembleConsistency, the automatic `computeContactForces` of GeneralContact. Output: `Force` = the sum of the generalized forces on the translational coordinates (in 2D with a zero third component, as the other 2D outputs).

Test model: a mass point on a spring under gravity at rest (force = $-mg$ from the spring, $+mg$ from the load, selected by the sources), and a mass point held by a `SphericalJoint` (the constraint force against the joint's own `Force` output). Refused: a mass point whose node is shared with a second mass point.

Done 2026-12-02: CSystem::ComputeBodyGeneralizedForce, SensorBody Force of the three mass bodies with forceSources (1 connectors, 2 constraints, 4 loads); the GeneralContact as a source moved to RG9.20.2. [log](exudynRevisionLog1.15.md#rg9-20-1)

#### **CLOSED_RG9.20.2** Force and torque of a rigid body

Rigid bodies (`ObjectRigidBody`, `ObjectRigidBody2D`), for all rotation parametrizations of the node. `Force`: the generalized forces on the translational coordinates (the position of the reference point). `Torque`: from the generalized forces $\mathbf{Q}_\theta$ on the rotation parameters, $\boldsymbol{\tau} = \mathbf{G}^{-\mathrm{T}} \mathbf{Q}_\theta$ with the $\mathbf{G}$ of the node (global, or local with $\mathbf{G}_{\mathrm{local}}$), about the reference point of the body; the Euler-parameter constraint is internal to the node and not part of the torque (its multiplier removes the component along the parameters, so the projection uses the pseudo-inverse for EP). `ForceLocal`, `TorqueLocal` in the body frame.

Refused: a rigid body whose node carries a second body; a singular $\mathbf{G}$ of Tait-Bryan or Euler angles at the evaluation is an evaluation error, not a refusal.

Test model: a pendulum on a revolute joint, force and torque against the joint's `Force` and `Torque` outputs over a swing, for Euler parameters, rotation vector and Tait-Bryan; a body resting on a GeneralContact ground (force = weight).

From RG9.20.1: the GeneralContact as a source of the force (bit 8 of forceSources, its computeContactForces switched on automatically).

Done 2026-12-02: Force, Torque, ForceLocal, TorqueLocal of ObjectRigidBody and ObjectRigidBody2D, the GeneralContact as source (bit 8, evaluated once more for the sensor), forceSources default 15. [log](exudynRevisionLog1.15.md#rg9-20-2)

#### **CLOSED_RG9.20.3** The generalized force of FFRF bodies and superelements

The FFRF bodies (`ObjectFFRF`, `ObjectFFRFreducedOrder`) and the superelements that own their nodes. Output: the generalized force vector on all coordinates of the body (a new output variable `ForceGeneralized`, or `Coordinates`-sized `Force` - decided in the step), and for the reference frame node `Force` and `Torque` as for a rigid body (RG9.20.2), the resultant of the forces on the body about the reference point. The internal forces of the body (stiffness, damping, the quadratic velocity vector) are not part of it.

Refused: a superelement whose mesh nodes are shared with another object (`ObjectGenericODE2` over the same nodes, a second superelement), and markers whose contributions cannot be assigned (none expected: all `MarkerSuperElement*` give Jacobians on the body's coordinates).

Test model: a reduced flexible pendulum (from the CMS examples) hanging at rest - the reference-frame force equal to the weight and the generalized force equal to the joint's contribution; a body with a load on one mesh node, the generalized force the load times the node's shape vectors.

Decided 2026-12-02: the output variable ForceCoordinates.

Done 2026-12-02: ForceCoordinates (bit 37), Force/Torque of the FFRF reference frame. [log](exudynRevisionLog1.15.md#rg9-20-3)

#### **CLOSED_RG9.20.4** Force and torque of a link of a kinematic tree, external and joint reaction

The links of `ObjectKinematicTree`, through `SensorKinematicTree` with `Force` / `Torque` (and the local variants): the external force on a link and the joint reaction, chosen by a parameter (default: the joint reaction); the planned quantities, refusals and test in the [log](exudynRevisionLog1.15.md#rg9-20-4).

Done 2026-12-03: SensorKinematicTree Force, Torque, ForceLocal, TorqueLocal with jointReaction (default True), the items on the markers by rigid-motion Jacobians of the links, the joint reaction by the Newton-Euler pass; test against Newton-Euler instead of rigid bodies. [log](exudynRevisionLog1.15.md#rg9-20-4)

#### **CLOSED_RG9.20.5** Documentation and examples of the body force sensors

The documentation and the example: the `detailedDescription` of `SensorBody`, `SensorSuperElement` and `SensorKinematicTree` (what is measured, the sources, the reference point, the refused cases), a section in the manual page of the sensors, `revisions.md`; a mini example per output; an example of a robot with joint force sensors. #1989 resolved with this sub-step.

Done 2026-12-03: the section *The forces on a body* in the introduction, SensorSuperElement points to SensorBody, the example robotics/serialRobotJointForces.py; no mini example per output (one per item; the four force test models show the outputs). [log](exudynRevisionLog1.15.md#rg9-20-5)

### **CLOSED_RG9.21** Outputs with one component as float, with more as numpy array: the rule written once, GetMarkerOutput of the coordinate markers following it

#3794. 2026-11-29: the rule in the docstrings, GetMarkerOutput of the coordinate markers a float. [log](exudynRevisionLog1.15.md#rg9-21)

### **CLOSED_RG9.22** Sensors of the output Rotation continued beyond plus-minus pi: a joint or a body measured over several turns

#3810, maintainer 2026-11-30 (option B of the continuous joint angle, tmp/ObjectJointGenericExt.md): the sensors of the output Rotation with continuousRotation=True continue each component from the value of their last write; mbs.SetSensorContinuousReference sets the value to continue from; the reference is reset at the start of a simulation unless solution.sensors.append is set; a change of more than 0.9 pi between two writes gives the warning sensor.continuousRotation.

2026-11-30: done - SensorNode, SensorObject, SensorBody, SensorKinematicTree and SensorMarker; the memory is a member of CSensor (storeInternal not required), MainSystem.GetSensorValues continues from the last write without changing it; sensorContinuousRotationTest also shows the existing way for one axis: MarkerBodiesRelativeRotationCoordinate with a data node continues the angle at every step, and an ObjectConnectorCoordinate on it is a servo-constraint over several turns, see [log](exudynRevisionLog1.15.md#rg9-22).

Maintainer 2026-11-30: not in the desired form - no new parameter of the sensors, but a new output variable RotationVector that the sensors continue, and a set function of the stored sensor data; replaced by RG9.23, which removes continuousRotation and SetSensorContinuousReference (never released).

### **CLOSED_RG9.23** The output variable RotationVector, only in sensors with storeInternal, continued beyond pi from the last stored row, and mbs.SetSensorStoredData, replacing continuousRotation of the sensors

Maintainer 2026-11-30: RotationVector in the enum right after HomogeneousTransformationLocal; no new sensor parameter; the set function of the stored data appends for an index out of range, -1 is the last row as for lists; RotationVector or RotationVectorLocal to be decided; the theory of the Tait-Bryan angles and the output variable types state the range of Rotation (Rxyz) and that RotationVector gives rotations of any size, with its limitations. The specification of the interfaces and the open decisions: continuousRotation.md (removed; [jointAxisFeatures.md](../dev/internals/jointAxisFeatures.md) section 8), sections 2 and 5. The issue is raised with the decision.

Maintainer 2026-11-30 (second): the name RotationVector; storeInternal required, the continuation from the last stored row; SetSensorStoredData with the time in the row and only with storeInternal; no warning of Rotation near 90 degrees; UserType0 to UserType3 stay the last bits of the enum. The start waits: the maintainer weighs a more general solution, for example RotationVector only in sensors with storeInternal, not in mbs.GetObjectOutput; the dependencies and the alternatives A1 to A3 are in section 6.

Maintainer 2026-12-01: option A1 (RotationVector only in sensors), the others abandoned if A1 works; the general joint page explains how to measure joint rotations, with links from the joints: MarkerBodiesRelativeRotationCoordinate and TorsionalSpringDamper for the control, the sensor for the rest.

2026-12-01: done (#3824) - A1 works; the user types are at the bits 43 to 46, the warning catches only rotations of about pi per write, see [log](exudynRevisionLog1.15.md#rg9-23).

### **CLOSED_RG9.24** An example of a serial robot as rigid bodies whose first and last axes turn more than 720 degrees: the RotationVector sensors, the relative rotation marker and the torsional spring-damper for the control

Maintainer 2026-11-30, after RG9.23: a redundant-coordinate serial robot with two axes (as the first and the last) doing more than 720 degrees; the trajectories by user functions; the control by coordinate spring-dampers on MarkerBodiesRelativeRotationCoordinate or, as alternative, by ObjectConnectorTorsionalSpringDamper; the joint angles measured by RotationVector sensors - so that a user sees how the approaches combine. Specification: continuousRotation.md (removed; [jointAxisFeatures.md](../dev/internals/jointAxisFeatures.md) section 8), section 3.

Maintainer 2026-11-30 (second): with the UR5 as the other UR5 examples, built like serialRobotTSD.

2026-12-01: done (#3825) - serialRobotUR5MultiTurn.py with two robots, one per control route, and serialRobotMultiTurnTest, see [log](exudynRevisionLog1.15.md#rg9-24).

### **CLOSED_RG9.25** The empty PostDiscontinuousIterationStep overrides of the items removed

#3870. From the cleanup review of group 17; maintainer 2026-12-04: yes, it seems unused. Done 2026-12-04: 26 overrides removed; no solver calls the mechanism. [log](exudynRevisionLog1.15.md#rg9-25)

### **CLOSED_RG9.26** Item handles with parameter IDs

#3878. The concept: [itemHandles.md](../dev/internals/itemHandles.md). Maintainer 2026-12-04: its decisions 1 to 6 taken (IDs per item type, accepted as int and str; the index classes extended with the token; attributes without a namespace, `.visualization` for the visualization; a name other than `.create` for what the Create functions made; the joint axes a step of their own, RG9.29), the note revised to carry the decisions; MaterialIndex to fit in. 2026-12-04: the note revised with the decisions; four questions in its section 6 (handles after a deletion, the return of a Create function with several main items, returnDict in the long run, material groups as attribute objects), then the implementation steps. Maintainer 2026-12-04: the proposals of section 6 taken; a Create function returns the index of its main item, the table of all Create functions first (RG9.26.2); the materials with a hierarchical dict interface like the items, their groups reached by path (RG9.26.3); the parameter IDs and the handles of the items in this step, the Create functions and the materials in the sub-steps. Done 2026-12-04: the parameter IDs and the handles of nodes, objects, markers, loads and sensors; the table of the Create functions in Appendix A and the material proposal in section 3.4 of the note; open: .2, .3. [log](exudynRevisionLog1.15.md#rg9-26) Done with .2, .3 and .4 2026-12-04.

#### **CLOSED_RG9.26.1** CreateRigidBody: the docstring names the key objectNumber of returnDict, which is bodyNumber

#3879. Found by the revision of itemHandles.md. Done 2026-12-04.

#### **CLOSED_RG9.26.2** createInfo: what a Create function added, and the Create functions returning their main item

#3882. Section 4 of itemHandles.md; first the table of all Create functions with their main item and the items they add, for the decision of the maintainer. Maintainer 2026-12-04: the dicts and lists stay; `createInfo` every added item, not the main item; none with `returnDict`; `dict(handle)` instead of `GetDict()`, `GetItemDict()`; the contacts named like the joints; a reference section of its own for the item indices. Done 2026-12-04: 22 Create functions; the page *Item indices and handles*. [log](exudynRevisionLog1.15.md#rg9-26-2)

#### **CLOSED_RG9.26.3** Material handles with a hierarchical dict interface

#3883. Section 3.2 of itemHandles.md: the material handle like the item handles, its groups as attribute objects by path, GetDict() hierarchical. Maintainer 2026-12-04: groups as attribute objects, not assigned as a whole; `dict()` instead of `GetDict()`; the switch by hand, the table generated. Done 2026-12-04. [log](exudynRevisionLog1.15.md#rg9-26-3)

#### **CLOSED_RG9.26.4** createInfo as attributes, == of the indices by number and system

#3885. Maintainer 2026-12-04: `oBody.createInfo.loadNumber` besides the dict access; `==` of two indices only for the same type, number and system, of an index and an int by the number, `oBody == None` False, everything else refused; the docs: a handle is not added again (a don't in the example), a group object of a material kept over `mbs.Reset()` is not checked (not needed, `GetItemDict()`). Done 2026-12-04. [log](exudynRevisionLog1.15.md#rg9-26-4)

### **CLOSED_RG9.27** ObjectConnectorCoordinateSpringDamperExt: backlash

#3872. The concept: [connectorBacklash.md, now internals/jointAxisFeatures.md](../dev/internals/jointAxisFeatures.md). Maintainer 2026-12-04: variant V2 - `backlash`, `backlashStiffness`, `backlashDamping`, added at the contact of the flanks as the limit stops, `stiffness` and `damping` the remaining stiffness and damping inside the play (many applications have a softening rather than free play); a 4th data coordinate only with backlash, checked first against the symbolic user functions (decisive); a step of its own, as item handles (RG9.26) and the joint axes (RG9.29). Done 2026-12-04: the check found no dependency on the count of the data coordinates; gearBacklash.py. [log](exudynRevisionLog1.15.md#rg9-27)

#### **CLOSED_RG9.27.1** The limit stops do not pull

#3873. Maintainer 2026-12-04: the stop that does not pull, without a parameter or a deprecation; also the flanks of the backlash. Done 2026-12-04. [log](exudynRevisionLog1.15.md#rg9-27-1)

#### **CLOSED_RG9.27.2** A PostNewtonStep user function of the item

#3874. Maintainer 2026-12-04: beside the force user function, for custom limit stops. Done 2026-12-04: Python and symbolic. [log](exudynRevisionLog1.15.md#rg9-27-2)

#### **CLOSED_RG9.27.3** The description of friction CASE 2 and the check messages

#3875. Found by the backlash evaluation (connectorBacklash.md, section 3); maintainer 2026-12-04: fix all issues found on the way. Done 2026-12-04. [log](exudynRevisionLog1.15.md#rg9-27-3)

### **CLOSED_RG9.28** ObjectConnectorCoordinateSpringDamperExt: a contact law of the limit stops and the backlash

#3876. Maintainer 2026-12-04, optional: the same contact laws for both, by `contactModel` as in the other contacts, and a restitution coefficient. After RG9.27. Maintainer 2026-12-04: to be done now. Done 2026-12-04: `impactModel`, `restitutionCoefficient`, `minimumImpactVelocity` as in the contact items (`contactModel` has another meaning there); the damping factor of the impact laws in one function. [log](exudynRevisionLog1.15.md#rg9-28)

### **CLOSED_RG9.29** JointAxisFeatures: drives, limits, friction and backlash of a joint axis in the Create functions

#3877. The concept: [connectorBacklash.md, now internals/jointAxisFeatures.md](../dev/internals/jointAxisFeatures.md), moved there from itemHandles.md. Maintainer 2026-12-04: a structure of exudyn.utilities (no module exudyn.joints), named like `JointAxisFeatures`; stiffness and damping as two parameters as in most items; limits, friction and servo with unique names or as arguments without sub-structures, as ObjectConnectorCoordinateSpringDamperExt. After RG9.27. Maintainer 2026-12-04: to be done now, by the proposals of section 8.4: the shorter names of the fields; the Create function returns the joint, the added items named after it until createInfo (RG9.26.2); one ground coordinate marker per system; the PD servo set by the user; the robots after it (RG9.29.1). Done 2026-12-04: `axisFeatures` of CreateRevoluteJoint, CreatePrismaticJoint and CreateGenericJoint; .1, .2 and .3 done. [log](exudynRevisionLog1.15.md#rg9-29)

#### **CLOSED_RG9.29.1** The joints of the robots built by the function of JointAxisFeatures

#3884. Section 8.4 of connectorBacklash.md: one connector per joint for spring, stops and friction instead of a second one for the stops. Done 2026-12-04: the parameters by JointAxisFeatures. [log](exudynRevisionLog1.15.md#rg9-29-1)

#### **CLOSED_RG9.29.2** JointAxisFeatures: a limit on one side, the universal joint, the function in exudyn.misc, an example

#3886. Maintainer 2026-12-04: `limitsLower` or `limitsUpper` None for a limit on one side, by `exudyn.cMath.maxFloat` (with `epsFloat`), in sync with Exudyn's Real (which may be 32 bit); rotation features on a generic joint with two free rotations (the universal joint: the first free angle about an axis of marker 0, the last about one of marker 1), refused with three; translation features with free rotations; the function adding the axis items available in exudyn.misc, not as a Create function, the dict of `axisFeatures` the way of the joints; an example; the markers refused (RG9.29.3). Done 2026-12-04: `AddJointAxisFeatures`, Examples/jointAxisFeatures.py. [log](exudynRevisionLog1.15.md#rg9-29-2)

#### **CLOSED_RG9.29.3** JointAxisFeatures with markers in itemNumbers - low priority

#3887. Maintainer 2026-12-04: the joint coordinate by a relative coordinate marker of two markers (translation and rotation) instead of MarkerBodiesRelativeTranslationCoordinate and MarkerBodiesRelativeRotationCoordinate of two bodies, so that a rigid marker, also of a superelement, carries the axis features; the way proposed in the step first. Proposed 2026-12-04: [connectorBacklash.md, now internals/jointAxisFeatures.md](../dev/internals/jointAxisFeatures.md) section 8.5 - MarkerRelativeRotationCoordinate and MarkerRelativeTranslationCoordinate of two rigid markers, their coordinates the subset of the two markers (no change of the system). Maintainer 2026-12-04: the names as proposed, the pair of two bodies kept on the markers of bodies, MarkerNodeRigid included. Done 2026-12-04. [log](exudynRevisionLog1.15.md#rg9-29-3)

### **CLOSED_RG9.30** Marbles fall through the bowl at its vertical pole

#3889. Found by the demos (RG11.18, marbleSpiral.py); maintainer 2026-12-04: a step. Two colliding marbles cross the bottom pole of the bowl 1.4 mm beside it at 2.1 m/s and fall through the surface, Newton fails at 7.65 s; a single ball stays. The demo keeps the poles horizontal. Done 2026-12-04: the seam of the patch, not the pole; the walk to the neighbour starts at the point of its edge; the demo with vertical poles. [log](exudynRevisionLog1.15.md#rg9-30)

### **CLOSED_RG9.31** Served design notes: itemHandles.md and connectorBacklash.md into internals, continuousRotation.md, systemContainerParallel.md and coupledSystems.md removed, surfaceMarkers.md into internals/surfaces.md

#3892. Maintainer 2026-12-05, from the cleanup review of RG9 ([log](exudynRevisionLog1.15.md#rg9-cleanup)): move and correct the two notes, remove continuousRotation.md (its ObjectJointGenericExt not needed now); systemContainerParallel.md and coupledSystems.md will not be done, kept by the maintainer outside the repository; the RG steps of connectorBacklash.md, itemHandles.md and surfaceMarkers.md checked as done first.

Done 2026-12-05 (agent): docs/dev/internals/itemHandles.md and jointAxisFeatures.md, corrected against the code; continuousRotation.md, surfaceMarkers.md (its options in internals/surfaces.md section 9), systemContainerParallel.md and coupledSystems.md removed; found: the visualization of a handle kept over Reset (done in RG9.32). [log](exudynRevisionLog1.15.md#rg9-31)

### **CLOSED_RG9.32** Item indices and material groups refuse access after mbs.Reset or the deletion of the system

#3893. Maintainer 2026-12-05, from the cleanup review of RG9 ([log](exudynRevisionLog1.15.md#rg9-cleanup)): safety first; decouple the handles from a system that was reset (reverses decision 8 of itemHandles.md); the dicts of mbs.GetObject stay copies.

Done 2026-12-05: MaterialGroup and ItemVisualization reach the system through the handle at every access and raise after a reset; materialHandlesTest and itemHandlesTest check it. [log](exudynRevisionLog1.15.md#rg9-32)

### **CLOSED_RG9.33** The unused remainder of PostDiscontinuousIterationStep removed

#3894. Maintainer 2026-12-05, from the cleanup review of RG9 ([log](exudynRevisionLog1.15.md#rg9-cleanup)): remove.

Done 2026-12-05: removed from CSystem, CObjectConnector and itemFunctions.py. [log](exudynRevisionLog1.15.md#rg9-33)

### **CLOSED_RG9.34** The release notes of #3810 no longer announce continuousRotation, replaced by #3824 before the release

Maintainer 2026-12-05, from the cleanup review of RG9 ([log](exudynRevisionLog1.15.md#rg9-cleanup)): the generated CHANGELOG.md publishes the releaseNotes of #3810 (continuousRotation=True, SetSensorContinuousReference), which #3824 replaced before any release; the release notes of #3810 corrected through the tracker.

Done 2026-12-05: the releaseNotes of #3810 (replaced by #3824 before a release) and of #3884 (jointConnectorList) corrected by exudev issue modify --force. [log](exudynRevisionLog1.15.md#rg9-34)

### **CLOSED_RG9.35** sensorContinuousRotationTest.py renamed to sensorRotationVectorTest.py

#3895. Maintainer 2026-12-05, from the cleanup review of RG9 ([log](exudynRevisionLog1.15.md#rg9-cleanup)): ok.

Done 2026-12-05. [log](exudynRevisionLog1.15.md#rg9-35)

### **CLOSED_RG9.36** One shared implementation of the four relative coordinate markers

#3896. Maintainer 2026-12-05, from the cleanup review of RG9 ([log](exudynRevisionLog1.15.md#rg9-cleanup)): ok.

Done 2026-12-05: src/ImplMarkers/RelativeCoordinateMarkers.h - the projected Jacobian, the angle and its continuation, the drawing. [log](exudynRevisionLog1.15.md#rg9-36)

### **CLOSED_RG9.37** ObjectConnectorCoordinateSpringDamperExt: viscousFrictionFactor acts also without dry friction

#3897. Maintainer 2026-12-05, from the cleanup review of RG9 ([log](exudynRevisionLog1.15.md#rg9-cleanup)): proposed: the viscous friction always acts as a force proportional to the velocity, JointAxisFeatures no longer refuses it alone; implement.

Done 2026-12-05: the viscous term without dry friction in ComputeSpringForceRelative; JointAxisFeatures takes viscousFriction alone. [log](exudynRevisionLog1.15.md#rg9-37)

### **CLOSED_RG9.38** Contact items refuse restitutionCoefficient=0 with the GonthierCarvalhoMartins model

#3898. Maintainer 2026-12-05, from the cleanup review of RG9 ([log](exudynRevisionLog1.15.md#rg9-cleanup)): proposed: refused at Assemble by every contact item with this model, as the connector; implement.

Done 2026-12-05: CheckRestitutionOfImpactModel at Assemble for the connector and the 18 contact items (a backstop: their parameters refuse e=0 already). [log](exudynRevisionLog1.15.md#rg9-38)

### **CLOSED_RG9.39** Robot: jointConnectorList replaces jointFrictionList and jointEndStopList

#3899. Maintainer 2026-12-05, from the cleanup review of RG9 ([log](exudynRevisionLog1.15.md#rg9-cleanup)): the robots returned the one connector of a joint under two keys; one key jointConnectorList, the old keys removed, not aliased (they would mislead), a note in revisions.md.

Done 2026-12-05: jointConnectorList; the old keys removed, noted in revisions.md. [log](exudynRevisionLog1.15.md#rg9-39)

### **CLOSED_RG9.40** SensorBody evaluates only the items acting on its body

#3900. Maintainer 2026-12-05, from the cleanup review of RG9 ([log](exudynRevisionLog1.15.md#rg9-cleanup)): proposed: the acting items collected at Assemble, no allocations per evaluation; implement.

Done 2026-12-05: the acting items collected once per body, the work data members of CSystem. [log](exudynRevisionLog1.15.md#rg9-40)

### **CLOSED_RG9.41** Tests: MarkerKinematicTreeRigid in the relative coordinate markers, createInfo after a deletion

#3901. Maintainer 2026-12-05, from the cleanup review of RG9 ([log](exudynRevisionLog1.15.md#rg9-cleanup)): ok.

Done 2026-12-05: jointAxisFeaturesMarkersTest part 3 (a kinematic tree), itemHandlesTest (createInfo after each delete function). [log](exudynRevisionLog1.15.md#rg9-41)

### **CLOSED_RG9.42** SensorIndex.SetStoredData

#3902. Maintainer 2026-12-05: mbs.Set/GetSensorStoredData through the sensor index.

Done 2026-12-05: sensor.SetStoredData(index, row). [log](exudynRevisionLog1.15.md#rg9-42)

### **CLOSED_RG9.43** A robot with backlash and friction on a blended trajectory, desired and real motion in scopes; RotationVector sensors with JointAxisFeatures

#3903. Maintainer 2026-12-05, on connectorBacklash.md: a robot demo with a trajectory with blending, backlash and friction, the desired and real trajectory on position and velocity level in scopes; one test and one example show how the continued rotation sensors are added with JointAxisFeatures (on the relative rotation marker).

Done 2026-12-05 (agent): Examples/robotics/serialRobotBacklashFriction.py; jointAxisFeaturesMarkersTest part 5, a disc over two turns measured by Coordinates of the axis marker and RotationVector of the joint. [log](exudynRevisionLog1.15.md#rg9-43)

### **CLOSED_RG9.44** The memory allocation warning and a PreStepUserFunction that writes the offsets of connectors

#3910, found by the ROS 2 interface (RG11.15). Maintainer 2026-12-05: evaluate first; a general way to stop counting the allocations of a PreStepUserFunction by a flag of exudyn.special may be considered; for the specific cases such as the offsets of connectors, possibly a way without allocation, e.g. the vectors with a limited local memory, which would be more efficient anyway. Done 2026-12-05: the vector parameters are copied in place, KinematicChain keeps the work memory of StaticTorques and InverseDynamics, the existing exudyn.solver.solverCheckMemoryAllocations is read and switches the check off. [log](exudynRevisionLog1.15.md#rg9-44)

## **CLOSED_RG10** Tooling and process

Closed 2026-12-13 with its cleanup review: tools/aiUseHeaders.py stays as the writer of the header lines that the check of checkAll.py asks for, its exceptions in one table; nothing left over.

### **CLOSED_RG10.30** exudev build --no-conda labels, tests and installs for the running interpreter

#3911, found by three agents of 2026-12-05; Maintainer 2026-12-05: do it. Done 2026-12-05. [log](exudynRevisionLog1.15.md#rg10-30)

### **CLOSED_RG10.38** Authorship and AI use in the file headers: the files created or modified by Claude Code since 2026-09-09 say so

#4018. First the wording and the criteria (decided by the maintainer), then the list of files and one scripted change, the rule in CODING_STYLE.md and a check. Done 2026-12-13: author roles and AI-use lines in 1505 headers (879 Implemented by, 625 Modified by, 1 Assisted by) from the git trailer, with the maintainer's special cases in a table of tools/aiUseHeaders.py; the rule in CODING_STYLE.md section 7 and the check in tools/checkAll.py. [log](exudynRevisionLog1.15.md#rg10-38)

## **CLOSED_RG11** Misc

What belongs to no group, including what was left of revision2026b groups 12 to 18. Put off, by decision of
the maintainer: MiniExamples of the FFRF objects (#2732, with tetrahedral elements), the $\partial(\Cm_\qv\tp\lambdav)/
\partial\qv$ term of the joints and `GeneralContact` on the marker interface (#2745), a translation in the `localHT`
of `MarkerNodeRigid`, and `GetPosition2D` of a planar frame (#2809). Not done: ROS 2 in a container of the CI - ROS 2 is
checked by hand (maintainer 2026-12-05).

### **CLOSED_RG11.15** The ROS examples, last tested in 2023: ported to ROS2 or marked as historical

#2511. Maintainer 2026-11-26: done under Misc in 1.14.

Maintainer 2026-11-27: checked and possibly ported after 1.14; goes to group 11 of the plan 1.15 with revision2026c step RG1.8.

Maintainer 2026-12-03: propose the transition to ROS 2 in a design file, and which Python package lets us emulate ROS 2 for tests without a full installation. Proposal 2026-12-03: docs/dev/design/ROS2transition.md (rosInterface on rclpy, ROS 1 dropped, the three examples ported, decisions in its section 5) and ROS2tests.md (an emulation of rclpy in python/testing, rosbags for the message definitions, RoboStack for a real ROS 2 in a conda environment).

Maintainer 2026-12-05, decisions of ROS2transition.md section 5: (1) ROS 1 dropped, rosInterface becomes ROS 2, completely rewritten, with a short note on the earlier ROS 1 version by Martin Sereinig; (2) the interface completely revised, a first step towards combining ROS 2 with Exudyn; (3) tested mainly by level A, manually by level C with the newest ROS 2 that RoboStack offers in a conda environment; three cases: A) a robot in Exudyn (joint values, TCP pose, gripper read and prescribed; a camera by the raytracer; a laser scanner) published by ROS 2, B) a planner or digital twin in Exudyn commanding a robot reached by ROS 2, C) a real robot replacing the simulated one by the same interface (considered, not tested), each for a simple (turtle-like) and an advanced (mobile manipulator) case; ROS 2 standard topic names. Sub-steps .1 to .4.

Done 2026-12-05: the interface for ROS 2 and three examples, sub-steps .1 to .4; findings #3908-#3911. [log](exudynRevisionLog1.15.md#rg11-15)

#### **CLOSED_RG11.15.1** Level A: an emulation of rclpy and the pytest of the interface; level B by rosbags if installed

#3904. Maintainer 2026-12-05: mainly level A; installation instructions in ROS2tests.md; RoboStack and rosbags installed and tried if possible.

Done 2026-12-05 (agent): python/testing/rclpyEmulation.py and test_rosInterface.py (12 tests, the messages against the rosbags typestores Lyrical and Jazzy). [log](exudynRevisionLog1.15.md#rg11-15)

#### **CLOSED_RG11.15.2** exudyn.robotics.rosInterface rewritten for ROS 2: robots, camera and laser scanner in Exudyn (A), Exudyn commanding a ROS 2 robot (B), real robots by the same topics (C)

#3905. Maintainer 2026-12-05: completely revised, a first step towards combining ROS 2 with Exudyn; ROS 2 standard topic names; a short note on the earlier ROS 1 version by Martin Sereinig.

Done 2026-12-05 (agent): ROSInterface on rclpy with the cases A and B, generic publishers and subscriptions; run against RoboStack Lyrical in two processes. [log](exudynRevisionLog1.15.md#rg11-15)

#### **CLOSED_RG11.15.3** ROS 2 examples: a differential drive robot and the rebuilt mobile manipulator

#3906. Maintainer 2026-12-05: a turtle-like differential drive robot in Exudyn as the simple case; the mobile manipulator rebuilt fully (the ROS models are outdated) as the advanced case.

Done 2026-12-05 (agent): ROS2DifferentialDrive.py, ROS2MobileManipulator.py (rebuilt), ROS2CommandRobot.py with the nodes in testData/ROS2; the ROS 1 examples removed. [log](exudynRevisionLog1.15.md#rg11-15)

#### **CLOSED_RG11.15.4** ROS 2 in robotics.md, ROS2tests.md with the RoboStack installation, revisions.md

#3907. Maintainer 2026-12-05: level C once per release by hand on this machine (RoboStack).

Done 2026-12-05 (agent): robotics.md section ROS, ROS2tests.md with the RoboStack installation (venvROS2), revisions.md. [log](exudynRevisionLog1.15.md#rg11-15)

### **CLOSED_RG11.16** graphics.Brick with roundness: edges as quarter cylinders, corners as sphere octants

#3830. Maintainer 2026-12-01: the old roundness blended the box with an ellipsoid, without a smooth transition from the brick. roundness 0..1, clamped with a warning; the rounding radius r = 0.5*roundness*(shortest edge length) on all edges, the edges cylinders of radius r, the corners spheres; 6-node curved triangles with the normals outwards, checked with the raytracer; nTiles (default 3, minimum 1) the tiles per edge. It changes the drawing only and was rarely used: no deprecation.

2026-12-01: done; the rounded brick of flat faces, quarter cylinders and sphere octants with shared nodes, checked closed and outward, raytraced.

### **CLOSED_RG11.17** The examples in the documentation: a sub-page for each subfolder of python/Examples

#3838. 2026-12-02: exampleSubfolders of examplesDocsEmitter.py: robotics (21) and FurtherExamples (6, before not documented) as sub-pages of the Examples, their pages in folders of their own, the labels unchanged; the emitter removes its stale pages. [log](exudynRevisionLog1.15.md#rg11-17)

Done 2026-12-03 with RG11.17.1. [log](exudynRevisionLog1.15.md#rg11-17-1)

#### **CLOSED_RG11.17.1** The html navigation shows the folders of the examples and test models, not their files

#3856. Maintainer 2026-12-03: the examples and test models are too many for the navigation bar of the html documentation, where the new subfolders of the examples (robotics, demos, ...) look the same as the files; the reader goes to the index page of the folder and selects a file there.

Done 2026-12-03: the index pages have the toctree of their subfolders and a table of their files with the first sentence of each header; the source pages are orphans. [log](exudynRevisionLog1.15.md#rg11-17-1)

### **CLOSED_RG11.18** Demos: python/Examples/demos with showcase models, checked and brought to the standards of the examples

#3843. Five demos built with 1.14 outside the repository (hydraulic tipper with crates, marble on a spiral track, robot drawing, ball on a rubber mat, flexible boom with NGsolve), with their reproducers of #3839-#3842; after the check and the fixes they go into python/Examples/demos, with suitable existing examples moved there (asked before moving), in the example test run and the documentation.

Maintainer 2026-12-02: the move approved. Proposed to move (git mv, the references updated - 0 to 9 each, docs/manual, tests, item descriptions): contactPrimitivesShowcase, contactFlexiblePlate, contactFlexibleHalfPipe, curveMarkersDemo, flexBodyDemoPlasticCantilever, flexBodyDemoSlidingRails, flexBodyDemoTiedBodies, newtonsCradle, rollerCoaster, rollerCoasterFlexible, particlesSilo, tippeTop, chainDriveExample, craneReevingSystem, bungeeJump, involuteGearGraphics, ballBearningModel, rollerBearningModel, pistonEngine; the demos subfolder one line of exampleSubfolders (RG11.17). The five new demos after RG17.12 and RG17.14.

Done 2026-12-03: hydraulicTipper.py, marbleSpiral.py, robotsDrawing.py, ballOnRubberMat.py (ObjectContactSurfaceSurface against a SpherePatch) and flexibleBoomNGsolve.py in python/Examples/demos; the workarounds no longer needed removed, two kept (the explicit solver of the tipper, the horizontal poles of the bowl). [log](exudynRevisionLog1.15.md#rg11-18)

#### **CLOSED_RG11.18.1** Eleven examples moved to python/Examples/demos, leggedRobot.py to robotics with its control as spring-dampers

#3843. 2026-12-02, the list of the maintainer: contactPrimitivesShowcase, curveMarkersDemo, flexBodyDemoPlasticCantilever, flexBodyDemoSlidingRails, flexBodyDemoTiedBodies, rollerCoaster, rollerCoasterFlexible, craneReevingSystem, involuteGearGraphics, ballBearningModel, pistonEngine; the documentation page Demos (exampleSubfolders) and the item pages' examples from demos/ as well; leggedRobot.py to robotics/. [log](exudynRevisionLog1.15.md#rg11-18-1)

### **CLOSED_RG11.19** LoadURDFgraphics reads Collada (.dae) meshes

#3891. Found by the demos (RG11.18, robotsDrawing.py, which carries a URDF copy with STL meshes); maintainer 2026-12-04: a step. The triangles of a Collada file read with the standard library and numpy. Done 2026-12-04: by ReadColladaMesh, with the colors of the materials; robotsDrawing.py without the workaround. [log](exudynRevisionLog1.15.md#rg11-19)

### **CLOSED_RG11.20** The ROS 2 interface compensates gravity for a robot controlled through it

#3915. Maintainer 2026-12-05, from ROS2CommandRobot.py (RG11.15): yes, the interface compensates gravity.

Done 2026-12-05 (agent): `gravityCompensation=True` of the functions of rosInterface that command a robot, -StaticTorques at the commanded coordinates added to the joint forces of the model in jointForceVector; ROS2CommandRobot.py without its own compensation (results identical), ROS2MobileManipulator.py now at its commanded arm pose; test_rosInterface.py +2; run with real ROS 2 (venvROS2). [log](exudynRevisionLog1.15.md#rg11-20)

## **OPEN_RG12** Symbolic

`exudyn.symbolic` and its user functions (maintainer 2026-10-12): the interface of the symbolic user functions was the
first design, before some symbolic methods existed; it is revised, with the dense linear algebra fully in symbolic and
access to the MainSystem, before symbolic user items (revision2026c step RG7.8) are built on it.

### **CLOSED_RG12.71** Evaluate one source for the C++ items, the symbolic user items and their documentation

Maintainer 2026-11-01: the equations of an item are written up to three times - the C++ item, the user item of exudyn.symbolics.userItems and the description of the reference manual. Three evaluations, without an issue until one of them is decided; the C++ and the symbolic versions, where both stay, are checked against each other numerically.

Closed 2026-12-17 without being done (maintainer): kept as the idea #4252, with the three evaluations.

#### **CLOSED_RG12.71.1** Evaluate recording the functions of some C++ items into exudyn.symbolic, by templates on the scalar type

Whether some C++ item functions - the force of a connector, the constraint of a joint - can be recorded from the C++ code, with adaptations and templates on the scalar type as the automatic differentiation of the connector interface has them, so that the user item is not written again in Python.

#### **CLOSED_RG12.71.2** Evaluate deriving C++ item implementations from the symbolic user items, readable and in sync

The other way round: C++ generated from the recordings of the user items, with the vectors and matrices kept at the C++ level so that the code stays readable, and decorators in the Python code that mark the equations to be recorded.

#### **CLOSED_RG12.71.3** Evaluate exporting the equations of the reference manual from the implementation of the user items

Some user items contain exactly the equations of their documentation: whether the description of an item can be exported from its user item, so that documentation and implementation stay in sync; the C++ and symbolic duplicates remain and are checked numerically.

### **OPEN_RG12.77** User items of GenericJoint, HydraulicActuatorSimple, ReevingSystemSprings and ObjectFFRFreducedOrder

#3200, moved from revision2026c step RG14.6 (maintainer 2026-11-15: the additional user items belong to the symbolic group). Low priority (maintainer 2026-11-01): more user items are not needed before the symbolic core features are finished, the planar items not at all for now. The evaluation is done (revision2026c step RG14.6.1, docs/dev/design/userItems2.md: per item the user item kind, approach, limits and effort, the interface extensions E1-E5, the proposed sub-steps waiting for the maintainer's decision); revision2026c step RG14.6.2 and revision2026c step RG14.6.3 fixed what it found.

### **OPEN_RG12.78** SymbolicSystem composed (composeSystem=True) for user functions that read mbs.symbolicVariables

#3919. Maintainer 2026-12-21: a plan step with the case explained and a test. The case: a model whose symbolic user function reads a named variable, `esym.Real('mu', -0.3, scope=mbs)` and `mbs.symbolicVariables.Get('mu')` inside the force - a parameter changed between runs without recording the user function again: a damping or a gain of a controller swept by a parameter variation or an optimization, the bifurcation parameter of `ContinuationOfEquilibria` (hopfBifurcationTest.py, frictionBeltChaosTest.py). `SymbolicSystem(mbs, composeSystem=False)` and `Equations()` contain `mu` (checked 2026-12-21: ODE2RHS `(mu + q0^2) q_t0 - q0`); `SymbolicSystem(mbs)` with the default composeSystem=True raises 'esym.Function ODE2RHS: the result depends on the variable 'mu', which is no input' - so such a model has no composed recording: the fast evaluation of the right-hand side and the mass matrix as one flat program, which the export and the evaluation of RG14 start from. To do: the named variables read by the recordings become inputs of the composed functions after q, q_t, t - as the parameters p of the parameter bindings, or as those - with their current values at each call, so that Set changes the result without recording again; a test model: the oscillator of hopfBifurcationTest.py with the composed system against composeSystem=False and against the numerical right-hand side for two values of mu, and the refusal gone. S-M.

## **OPEN_RG13** Advanced solvers

Formerly revision2026c group RG20. Maintainer 2026-11-04: an index-3 trapezoidal solver with GGL stabilization and an adaptive step, a 4th-order Lobatto solver, adjoint sensitivities, output interpolated within the step, explicit solvers with constraints - first on the symbolic system as test and evaluation, then a cleanup of the C++ solvers and the adaptive solvers in C++. Design docs/dev/design/advancedSolvers.md; no issues before the evaluation is decided, except revision2026c step RG20.5.

Decided (maintainer 2026-11-04, design section 4): the error estimate of TrapezoidalGGL by the acceleration difference; the 3-stage Lobatto solver named Lobatto4, the variant (IIIC with the constraints at all stages, or IIIA with GGL) chosen in revision2026c step RG20.2.2, the error estimate by the embedded trapezoidal solution and the classical IIIA/IIIC estimate, Radau3 kept in mind as another tableau (no step); the tolerances timeIntegration.absoluteTolerance and relativeTolerance for the explicit and the implicit adaptive solvers; Python first everywhere - the new solvers in a module of their own -, C++ when settled; the explicit elimination as in C++; a common step size controller as step revision2026c step RG20.8.

### **OPEN_RG13.11** Adjoint sensitivities on the symbolic system for optimization

Formerly revision2026c step RG20.3.

Design: docs/dev/design/advancedSolvers.md section 1 (maintainer 2026-11-04: lowest priority; the step exists, but is not proposed to be done; no issue).

Its closed sub-steps are in revision2026c step RG20.3.

#### **OPEN_RG13.11.1** The discrete adjoint of TrapezoidalGGL and an optimizer on top - not proposed now

Formerly revision2026c step RG20.3.2.

Design section 1 of advancedSolvers.md. Prototyped 2026-12-17 in scripts, asked for by the maintainer: the discrete adjoint of the constant-step TrapezoidalGGL equals the forward sensitivities to 1e-13, L-BFGS-B on top identifies four parameters in 41 runs (230 with differences) and solves two control problems; the findings, an API proposal (exudyn.symbolics.adjoint) and six test cases in sections 1.1-1.3; what the symbolic system lacks: the derivatives of the constraints by the parameters, an exact (C_q v)_q, inputs as parameters. [log](exudynRevisionLog1.15.md#rg13-11-1)

### **CLOSED_RG13.12** ComputeLinearizedSystem evaluated with the bicycle of Agundez et al. 2024

#1776 (triage 2026-11-26): an evaluation for the advanced solvers.

2026-11-30: done with RG13.12.1 and RG13.12.2 - the bicycle of the paper as the test case; ComputeLinearizedSystem keeps its projection for holonomic systems at rest, ComputeLinearizedMotion linearizes about a steady motion with nonholonomic constraints.

#### **CLOSED_RG13.12.1** Linearization about a steady motion with nonholonomic constraints: the eigenvalues of the benchmark bicycle over its speed

#3807, maintainer 2026-11-29: the bicycle set to a speed by its initial values and linearized about that motion, the cyclic coordinates left out; checked against the weave and capsize eigenvalues of Meijaard et al. 2007.

2026-11-30: done in a test model - bicycleLinearizationTest linearizes the benchmark bicycle (RotationRxyz nodes, so that the steady motion has constant coordinate velocities) about its upright straight run, with the reaction-force stiffness, both derivatives of the velocity-level constraints, the cyclic coordinates and the neighbouring steady motions left out; the four eigenvalues agree with Meijaard et al. 2007 to 1e-10 relative from 0 to 7 m/s, the weave speed 4.2924 and the capsize speed 6.0243 m/s to 1e-10, and two simulations show the weave unstable at 3 m/s and stable at 5 m/s. ComputeLinearizedSystem and ComputeODE2Eigenvalues cannot do it: they eliminate the constraints with the null space of the Jacobian by the velocities also for the positions and have no reaction-force stiffness without the static equilibrium; see [log](exudynRevisionLog1.15.md#rg13-12-1).

#### **CLOSED_RG13.12.2** mbs.ComputeLinearizedMotion: the eigenvalues of a steady motion with nonholonomic constraints as a library function

#3811. Proposed 2026-11-30, waits for the maintainer: a library function mbs.ComputeLinearizedMotion(simulationSettings, leaveOutCyclicCoordinates=True, leaveOutSteadyMotions=True, tolerance, returnMatrices) in solver.py, the algorithm of bicycleLinearizationTest: the accelerations and reaction forces of the initial state from the index 1 system, with the residual of the steady motion reported; the stiffness with the reaction forces and the inertia forces; both derivatives of every constraint row; the descriptor pencil reduced by the cyclic coordinates and the neighbouring steady motions; about 150 lines of Python and a section in the manual.

Maintainer 2026-11-30: accepted. 2026-11-30: done in solver.py, with a section in solver.md; bicycleLinearizationTest uses it, with a mass on a spring for the options. [log](exudynRevisionLog1.15.md#rg13-12-2)

### **CLOSED_RG13.13** A kinematic solver for constrained systems, evaluated

#1821 (triage 2026-11-26): an idea; the inverse kinematics of exudyn.robotics covers the robots.

2026-12-06: evaluated in the design note kinematicsInverseDynamics.md (the design note, removed 2026-12-16), with a probe: for degree of freedom 0 the static solver and the initial-acceleration solve of the implicit solver give positions, velocities, accelerations and the multipliers to 1e-10. Revised after the first review: options with their C++ changes and recommendations; recommended the kinematic option of the static solver (residualMode 1, the velocity projection and the acceleration solve moved to CSolverBase and called per step, so that solution file and sensors see the full kinematics) with mbs.SolveKinematic on top and markers as outputs; three sub-steps once decided; decisions 1 to 8 of its section 8 wait for the maintainer. Maintainer 2026-12-06 (section 8.1): L3 with switchable accelerations, P1, V3 (a solver class with its own settings), flexible components allowed (quasi-static, rigid-body degrees of freedom refused), I1, O1-O5 with O4 a sub-step and O5 low priority; open: decision 4 with V3 (mbs.SolveKinematic on the new solver) to be confirmed, decision 6 after the explanation of section 8.2; then the interface section and the sub-steps. Maintainer 2026-12-06: decision 4 A2 on A3 (mbs.SolveKinematic on MainSolverKinematic), decision 6 D1. The interface is section 9 of the design note: settings simulationSettings.kinematicSolver, CSolverKinematic derived from CSolverStatic, velocities, accelerations and multipliers by back-substitutions with the factorized static Jacobian (one method for degree of freedom 0 and flexible components); the sub-steps of its section 10. Order: 1, 2, RG13.14.1, 5, 3, RG13.14.2, 4. Maintainer 2026-12-06: two representative examples (sub-step 5), and the test models with graphics where possible, so that the maintainer can validate them visually.

Done 2026-12-07: all sub-steps closed - MainSolverKinematic and mbs.SolveKinematic with outputs, marker accelerations, transmission ratios and two examples (#1821, #3921, #3922, #3924).

#### **CLOSED_RG13.13.1** The kinematic solver: KinematicSolverSettings, CSolverKinematic, MainSolverKinematic

#1821. Design note section 9.1, 9.2. The settings structure simulationSettings.kinematicSolver (newton, discontinuous, startTime, endTime, numberOfSteps, computeAccelerations, differenceTimeStep, verboseMode, verboseModeFile, stepInformation); CSolverKinematic derived from CSolverStatic: per time point the Newton of the static solver at rest, the Jacobian factorized at the converged state, the velocities by the tangent of the equilibrium, the accelerations by the second difference of the residual along the path, the multipliers by one Newton correction with the inertia loads; the state written before the PostStepUserFunction, solution file and sensors; the position-level declaration. The convergence check measured (decision 2: residualMode 1 as the candidate). A probe against probe 1 of the design note. C++, about 300 lines.

Done 2026-12-06: simulationSettings.kinematicSolver (KinematicSolverSettings; newton with residualMode 1 and adaptInitialResidual False by default - decision 2 measured: mode 0 leaves 6e-11 in the positions), CSolverKinematic derived from CSolverStatic and exudyn.MainSolverKinematic: per time point the static Newton at rest, the Jacobian at the converged state, the velocities and accelerations by differences of fourth order along the path with one refinement, the multipliers by one Newton correction with the inertia loads; CSolverBase::StoresStateDerivatives exports velocities and accelerations of the kinematic solver. Probes: positions 1e-16, velocities 1e-13, accelerations 5e-10 against the analytic solution; the kineto-static drive force of a flexible probe to 1.4e-7. [log](exudynRevisionLog1.15.md#rg13-13-1)

#### **CLOSED_RG13.13.2** mbs.SolveKinematic with marker and sensor outputs; tests and the section in solver.md

#1821. After sub-step 1. Design note section 9.3: arguments outputs, checkDegreeOfFreedom, updateInitialValues, storeSolver, showHints, showCausingItems, autoAssemble (drives, actuators and servoConstraints come with sub-step 4 and RG13.14.2); the result dict with time, outputs, outputNames. Tests kinematicSolverMassPointTest, kinematicSolverSliderCrankTest (kinematics), kinematicSolverCompliantTest, kinematicSolverRefusalsTest; the section Kinematic solver in docs/manual/solver.md.

Done 2026-12-06: mbs.SolveKinematic with outputs (sensors, markers with variableType, components, names) and the degree-of-freedom check, the user's post-step function kept; velocity-level constraints refused by the solver; the four test models with graphics (failed checks 0); the section Kinematic solver of solver.md and the entry in revisions.md; #1821 resolved. [log](exudynRevisionLog1.15.md#rg13-13-2)

#### **CLOSED_RG13.13.3** Marker accelerations: Acceleration and AngularAcceleration in GetMarkerOutput and SensorMarker

Design note section 9.6 (O4): in CMarker::GetOutputVariable from GetVelocity_q, for the markers that implement it; the other markers raise the error of an output variable type they do not provide. Test markerAccelerationTest. #3922. C++, about 60 lines.

Done 2026-12-07: Acceleration and AngularAcceleration of markers from the output of the body at the local position or of the node where they give it (exact), else from the Jacobian and GetVelocity_q (kinematic tree, ground, rotation-vector nodes); the types by CMarker::GetOutputVariableTypes(cSystemData) for Inspect and SensorMarker; markerAccelerationTest.py. [log](exudynRevisionLog1.15.md#rg13-13-3)

#### **CLOSED_RG13.13.4** Transmission ratios of SolveKinematic (low priority)

Design note section 9.4 (O5): the argument drives of SolveKinematic, the ratios from the static Jacobian and the velocity outputs at unit drive rates; result transmissionRatios, driveNames. Test kinematicSolverTransmissionTest. Low priority (maintainer 2026-12-06). Needs an issue when it starts.

Done 2026-12-07 (#3924): SolveKinematic(drives=[...]) returns transmissionRatios and driveNames, from the static Jacobian (its constraint scaling taken into account) and the derivative of each drive equation by its offset (the constraints write the offset with either sign); kinematicSolverTransmissionTest.py (slider-crank, two-link arm, GenericJoint) to 6e-11. [log](exudynRevisionLog1.15.md#rg13-13-4)

#### **CLOSED_RG13.13.5** Two examples of the kinematic solver with scopes and sliders

#3921 (follow-up of #1821). After sub-step 2 and RG13.14.1. Maintainer 2026-12-06: python/Examples/kinematicSolverRigidMechanism.py, a simple rigid-body mechanism (a four-bar or slider-crank driven at the crank), and python/Examples/kinematicSolverFlexibleMechanism.py, a more complicated mechanism with flexible components (a compliant link or a spring-held member, quasi-static), both with renderer scopes (positions, velocities, accelerations, drive forces over time) and WindowControls sliders (drive speed, a geometric or stiffness parameter), so that a user can try the solver; graphics also in the test models of sub-steps 2 and RG13.14.1/2 where possible, so that they can be validated in the renderer. Raytraced images checked at the start and the end.

Done 2026-12-07: python/Examples/kinematicSolverRigidMechanism.py, a four-bar crank-rocker of rigid bodies (sliders crank speed, coupler mass, rocker spring; scopes rocker velocity and acceleration, drive torque, coupler curve), and kinematicSolverFlexibleMechanism.py, a slider-crank with a rod of ANCF cable elements compressed by a spring (sliders crank speed, EI, spring; scopes slider against a rigid rod, drive torque, rod deflection), both in real time with the window; graphics in the five test models; raytraced images checked. [log](exudynRevisionLog1.15.md#rg13-13-5)

### **CLOSED_RG13.14** Inverse dynamics of constrained systems, evaluated

#1822 (triage 2026-11-26): an idea; it needs the Lagrange multipliers apart from the AE coordinates.

2026-12-06: evaluated in the same design note: the multipliers of the drive constraints are the actuator forces (collocated); non-collocated actuator loads from one linear solve with the structural constraints; the separation of multipliers and AE coordinates of #1822 is needed only for the forward simulation of servo constraints, not proposed; two sub-steps once decided (collocated drives, actuator loads); decisions 9 and 10 wait for the maintainer. Maintainer 2026-12-06: N1; #1822 is closed when this step is done, no new idea issue. The interface is section 9.5 of the design note; the sub-steps follow RG13.13.2.

Done 2026-12-07: both sub-steps closed - the drive forces from the kinematic solver, and mbs.ComputeActuatorLoads for actuators away from the prescribed motion (#1822).

#### **CLOSED_RG13.14.1** Inverse dynamics of collocated drives: the drive forces from the kinematic solver, documented and tested

#1822. After RG13.13.2. The drive force is -lambda of the drive constraint, measured by its sensor Force (design note 5.1, 9.2 step 4); documented in the section Kinematic solver of solver.md. Tests: the crank torque of kinematicSolverSliderCrankTest with a forward SolveDynamic that reproduces the crank angle; kinematicSolverRobotTest, a three-link robot by CreateRedundantCoordinateMBS against robotics InverseDynamics.

Done 2026-12-06: the drive force is minus the sensor of the drive (the force on its first marker), documented in the section Kinematic solver of solver.md; kinematicSolverRobotTest.py, the Puma 560 in redundant coordinates driven on its joint coordinate markers, against Robot.InverseDynamics to 2.9e-9 of 40 Nm; the crank torque of kinematicSolverSliderCrankTest.py moves the free crank in a forward simulation along the closed form to 2.4e-6. #1822 stays open for RG13.14.2. [log](exudynRevisionLog1.15.md#rg13-14-1)

#### **CLOSED_RG13.14.2** Actuator loads of non-collocated actuators: mbs.ComputeActuatorLoads and SolveKinematic(actuators, servoConstraints)

#1822. After sub-step 1. Design note section 9.5 (N1): the actuator magnitudes and the structural multipliers by a least-squares solve with the columns of the actuator loads from ComputeODE2RHS; per time point in SolveKinematic (result actuatorLoads, actuatorResidual). Test actuatorLoadsCraneTest (overhead crane, forward check); an example of a parallel mechanism. #1822 closed when done (maintainer 2026-12-06: no new idea issue).

Done 2026-12-07: mbs.ComputeActuatorLoads and SolveKinematic(actuators, servoConstraints) with the results actuatorLoads and actuatorResidual, and mbs.sys['actuatorLoads'] during the run; the test is a luffing crane (actuatorLoadsCraneTest.py: the cylinder force against the moment balance, a forward simulation), as the overhead crane with a prescribed load position is not determined by its kinematics; python/Examples/parallelMechanismActuatorLoads.py, a planar 3-RPR platform with sliders and scopes; raytraced images checked. Found #3923 (the message of an evaluation solver in the render window). [log](exudynRevisionLog1.15.md#rg13-14-2)

### **CLOSED_RG13.15** An implicit solver in the local frame, evaluated beside the Lie group integrators

#2110 (triage 2026-11-26): an evaluation first. Maintainer 2026-12-12: a good test beside a rotating 3D beam is a rotating full FE mesh (ObjectSolidFEM, e.g. the rotors of RG16.16.22): with a frame per node the Jacobian is co-rotated and nearly constant, instead of the many Jacobian updates of the rotating mesh in the fixed frame.

Evaluated 2026-12-17 in scripts (tmp/RG13.15, a sub-agent; maintainer: robot, hinged L-beam, coarse Hex rotor, modified Newton): with dq = T dx the kept matrix J0 stays factorized, only the residual is rotated by dR^T and the increment by dR per node block (dR the rotation since the last Jacobian update), and the constraint equations that are global vectors with their multipliers. Jacobian updates per step: Hex8 rotor 0.50 -> 0.002, ANCF pendulum 0.67 -> 0.005, redundant robot 0.125 -> 0.023, L-beam 0.58 -> 0.14-0.22 (mass dominated); the solution within the Newton tolerance; projected C++ time 10-80 percent less. Recommended: a setting of the modified Newton in CSolverBase::Newton, the rotation from a node function, the global constraint equations marked by the connectors. Second round 2026-12-17 after the maintainer's review: the local Jacobian A0 = T0^T J0 T0 factorized itself gives the same iterations and Jacobian updates in all eight cases as the factorized J0 with the relative rotation (the cheaper one); the frame of the joint equations from the markers: the average of the frames of the markers on moving bodies, a ground marker gives none (the ground averaged in as the identity loses most of the gain: robot 0.064, ANCF 0.055 Jacobians per step); the interface only the node's transformation and the marker's frame. Maintainer 2026-12-17: followed; first a design note with questions and recommendations, then a new group of the plan. Third round: chains of rigid bodies with SpringDamper and RigidBodySpringDamper need nothing beyond the node transformation (0.051 -> 0.003, spinning 0.058 -> 0.001 Jacobians per step), Tait-Bryan nodes gain with the non-orthogonal GLocal^-1 (0.341 -> 0.017). Design note docs/dev/design/localFrameNewton.md (deleted 2026-12-21), its questions Q1-Q12 wait for the maintainer. [log](exudynRevisionLog1.15.md#rg13-15)

Done 2026-12-17: the maintainer decided the questions (Q4: CNode::GetLocalNewtonFrame; Q9: newton.modifiedNewtonLocalFrame switches to modified Newton by itself; the others as recommended); the implementation is group RG29, #2110 is resolved with RG29.1.

### **CLOSED_RG13.16** The implicit solver fails at a polytope edge with friction

#3888. Found by the demos (RG11.18, hydraulicTipper.py); maintainer 2026-12-04: a step. CreateConvexConvexContact with friction: the implicit solver fails at t = 5.61 s, where the crates tip over the rear edge of the bed, also without the crate-crate contacts; the demo uses RK44. 2026-12-04, analysis: not the contact (smooth there) - a switching contact point drives the step to `minimumStepSize` (1e-8), where Newton stalls on the round-off of the hydraulic pressure equations; passes with `minimumStepSize = 1e-6` (16 to 21 s against 23 to 29 s of RK44). Maintainer 2026-12-04: the demo implicit with that setting and the revolute joint, the explicit solver as an option. Done 2026-12-04: `useExplicitSolver` in hydraulicTipper.py. [log](exudynRevisionLog1.15.md#rg13-16)

### **CLOSED_RG13.17** Nonlinear dynamics: bifurcation diagrams, the largest Lyapunov exponent, continuation, periodic solutions

#3918. Design docs/dev/design/nonlinearDynamicsTools.md. Maintainer 2026-12-05: do it, all of A to E; the module `exudyn.nonlinearDynamics` (optional, numpy, scipy where there); the neighbour of the Lyapunov exponent a second mbs in the same SystemContainer; shooting (D) before harmonic balance (E), the simpler method first; the AFT evaluation of E in Python for now; a realistic example beside the Duffing oscillator, and the use of the symbolic system, each in a sub-step of its own. Each sub-step with its test model.

2026-12-06: done with RG13.17.1 to RG13.17.7 - exudyn.nonlinearDynamics with bifurcation diagrams, the largest Lyapunov exponent, the continuation of equilibria with limit, branch and Hopf points and the first Lyapunov coefficient, periodic solutions by shooting and by harmonic balance with their continuation and Floquet multipliers; the friction belt example.

#### **CLOSED_RG13.17.1** Bifurcation diagrams by simulation

Design section 3 A: `BifurcationDiagram`, on ParameterVariation and sensors, the Poincare section or the maxima, optionally carrying the state from one parameter value to the next; the Duffing oscillator.

Done 2026-12-05: exudyn.nonlinearDynamics.BifurcationDiagram - stroboscopic, crossing or maxima section, carryState; parallel by ParameterVariation with one value per call (docstring). bifurcationDiagramTest.py: the Duffing oscillator of Guckenheimer and Holmes, periods 1, 2, 4, 5 and chaos. [log](exudynRevisionLog1.15.md#rg13-17-1)

#### **CLOSED_RG13.17.2** The largest Lyapunov exponent and the 0-1 test for chaos

Design section 3 B: Benettin with the neighbour as a second mbs in the same SystemContainer; the 0-1 test in exudyn.signalProcessing; the Lorenz system, the double pendulum.

Done 2026-12-05: exudyn.nonlinearDynamics.LargestLyapunovExponent (the model built twice by CreateModel, weights per state coordinate), exudyn.signalProcessing.ZeroOneTestForChaos. lyapunovExponentTest.py: Lorenz 0.89 (0.906), a damped oscillator -d/(2m) to 1e-3, a double pendulum on distance constraints, 0-1 test K 0.997 and 0.013. [log](exudynRevisionLog1.15.md#rg13-17-2)

#### **CLOSED_RG13.17.3** Continuation of equilibria by pseudo arc length

Design section 3 C: on the static solver, the stability and the limit and branch points along the branch; the shallow arch, the Euler buckling load.

Done 2026-12-05: exudyn.nonlinearDynamics.ContinuationOfEquilibria - residual and Jacobian of MainSolverStatic, the derivative by the parameter by a central difference, step size by the Newton iterations, stability in the null space of the constraints, limit and branch points refined on the branch by the regula falsi. continuationEquilibriaTest.py: the shallow two-bar truss (von Mises truss, the discrete shallow arch) analytic to 1e-12 through both limit points, the Euler load of an ANCF column as branch point (2.5e-4 with 8 elements), the imperfect column against the elastica. [log](exudynRevisionLog1.15.md#rg13-17-3)

#### **CLOSED_RG13.17.4** Periodic solutions by shooting, Floquet multipliers, their continuation

Design section 3 D: the monodromy matrix by finite differences, the multipliers and the bifurcations they show, continuation with the predictor of RG13.17.3; van der Pol, the forced Duffing oscillator.

Done 2026-12-06: exudyn.nonlinearDynamics.PeriodicSolution and ContinuationOfPeriodicSolutions - Newton on Phi_T(x0) - x0 with constant steps, the monodromy matrix by central differences, the period an unknown with a phase condition for autonomous systems; the arc length of RG13.17.3 shared (one _ArcLength for both systems); special points limit, branch, periodDoubling, NeimarkSacker. Models without constraints. periodicSolutionsTest.py: van der Pol period to 2e-9 and its multiplier against the divergence integral to 1e-9, the Duffing frequency response through two folds (multiplier 1 to 1e-9, Liouville), the linear oscillator to 2e-7, the Mathieu period doubling at 0.2001 (4 zeta = 0.2). [log](exudynRevisionLog1.15.md#rg13-17-4)

#### **CLOSED_RG13.17.5** Periodic solutions and frequency responses by harmonic balance

Design section 3 E: AFT in Python on the solver functions, the Jacobian from the time-domain tangents, continuation through the folds, the backbone curve, stability by the Floquet multipliers of RG13.17.4; the Duffing oscillator against shooting, a constrained model.

Done 2026-12-06: exudyn.nonlinearDynamics.HarmonicBalance and ContinuationOfHarmonicBalance - the ODE2 coordinates and the Lagrange multipliers as Fourier series, the residual of the static solver plus M q_tt at 4H+1 samples, the Jacobian from the sample Jacobians (K, D, M) by einsum, autonomous with omega unknown and b1 = 0; stability by shooting from the state of the series (not with constraints: the folds then by the turn of the parameter); the initial a0 from the static equilibrium. harmonicBalanceTest.py: the linear oscillator exact to 1e-15, the Duffing folds against shooting to 5e-10, the constrained pendulum against shooting in its angle to 3e-8 at its folds, the van der Pol period to 1e-14 with 20 harmonics. Not done: the backbone curve (a conservative family needs another parametrization), rotating coordinates, the solution file. [log](exudynRevisionLog1.15.md#rg13-17-5)

#### **CLOSED_RG13.17.6** A realistic example of the nonlinear analysis

Design section 5: a model of engineering size beside the Duffing oscillator - proposed a rotor in bearings with clearance (frequency response with jumps, by harmonic balance and shooting) or a friction oscillator on a belt (bifurcation diagram, Lyapunov exponent) - as an example in python/Examples with a test model.

Done 2026-12-05: the friction oscillator on a belt, LuGre friction with a Stribeck curve, harmonically excited; ObjectGenericODE1 with a symbolic right-hand side (0.3 s per 150 periods). Examples/frictionBeltChaos.py: the bifurcation diagram over the excitation frequency and the Lyapunov exponents, chaos at Omega 0.9 to 1.3; frictionBeltChaosTest.py: period 1, period 2 and chaos by the three tools. The rotor with clearance waits for shooting and harmonic balance (RG13.17.4, RG13.17.5). [log](exudynRevisionLog1.15.md#rg13-17-6)

#### **CLOSED_RG13.17.7** Hopf points and the first Lyapunov coefficient from the symbolic system

Design section 3 F, redefined by the maintainer 2026-12-06: the symbolic system only where it goes beyond finite differences - ContinuationOfEquilibria with the eigenvalues of the linearized motion finds Hopf points, and there the first Lyapunov coefficient from the exact third derivatives of a symbolic system tells super- from subcritical, with the amplitude of the cycle; a function if general enough, at least an example. Branch switching, two-parameter continuation and the Lyapunov spectrum later, not planned.

Done 2026-12-06: ContinuationOfEquilibria(dynamicStability=True) - the eigenvalues of [0 I; -M^-1 K, -M^-1 D] in the null space of the constraints, special points 'hopf' with frequency, eigenvalue slope, firstLyapunovCoefficient, cycleAmplitude and cycleSide; exudyn.nonlinearDynamics.FirstLyapunovCoefficient by Kuznetsov's formula on SymbolicSystem(mbs, composeSystem=False) with f(q0 + s0 U0 + s1 U1 + s2 U2) and three esym.Jacobian by s. SymbolicSystem calls the recordings with mbs, so that user functions that read mbs.symbolicVariables work (#3919 for the composed system). hopfBifurcationTest.py: Rayleigh-van der Pol l1 = beta/4 to 1e-15, super- and subcritical, the cycle amplitude against shooting to 1%; a block on a belt with Stribeck friction, two Hopf points over the belt speed, l1 = -F'''/8 to 1e-15 at the analytic points, the cycles against shooting to 1.3%. [log](exudynRevisionLog1.15.md#rg13-17-7)

### **CLOSED_RG13.18** exudyn.analysis: one package for the analysis methods, nonlinear dynamics first

#3920. Proposed 2026-12-06 by the maintainer: one package for the methods that analyse what a model does in general, rather than compute one motion - `exudyn.analysis`, beside `solver` (the motion), `processing` (repeated runs: ParameterVariation, GeneticOptimization, Minimize, ComputeSensitivities) and `signalProcessing` (a measured signal). A subpackage like `robotics/`, one module per kind of analysis, the public functions re-exported by `analysis/__init__.py` (`from exudyn.analysis import HarmonicBalance`). Functions that return the matrices of one system stay `mbs.Compute...` in solver.py (ComputeLinearizedSystem, ComputeODE2Eigenvalues, ComputeLinearizedMotion, later ComputeLinearStateSpace); the package holds the procedures on top of them (sweeps over a frequency or a parameter, continuation, comfort measures). Optional dependencies (scipy) stay imported at the point of use. Sub-step 1 before the release 1.15 (no deprecated alias while nonlinearDynamics is unreleased); the further modules after the design note of sub-step 2 is decided. 2026-12-06: #3920 resolved with sub-step 1 (1.14.150); the further modules get issues of their own when they start.

Done 2026-12-09: the modules nonlinear, modal, linear, comfort and rotordynamics; the cleanup review with RG13.18.8 - the design note reduced to what is open, the package described in docs/dev/internals/analysisPackage.md. Open in analysisMethods.md: the second version of the state space (ODE1, base excitation, steady motion and with it the linear unbalance response), the check of the ISO 2631 tables. Closed 2026-12-16 (maintainer: no open sub-steps): what is open, and the design of analysis.nonlinear not evident from the docstrings, in docs/dev/internals/analysisPackage.md (sections 5 to 7); the design notes analysisMethods.md and nonlinearDynamicsTools.md removed. [log](exudynRevisionLog1.15.md#rg13-18-8)

#### **CLOSED_RG13.18.1** exudyn.nonlinearDynamics renamed to exudyn.analysis.nonlinear before the release

#3920. Before the release 1.15. `git mv python/exudyn/nonlinearDynamics.py python/exudyn/analysis/nonlinear.py` (asked before the move), `analysis/__init__.py` re-exporting `__all__` of nonlinear.py; the imports and the module docstring in nonlinear.py; the imports of the seven test models (bifurcationDiagramTest, continuationEquilibriaTest, frictionBeltChaosTest, harmonicBalanceTest, hopfBifurcationTest, lyapunovExponentTest, periodicSolutionsTest) and of python/Examples/frictionBeltChaos.py, the test results unchanged; the file list of tools/generators/utilityDocsModel.py (analysis/__init__.py and analysis/nonlinear.py, as robotics/); tools/checkAll.py passes (public API lists, checkPythonMath); docs/manual/introduction.md and revisions.md name exudyn.analysis; the release notes of #3918 by `exudev issue modify --force` (as RG9.34), CHANGELOG.md regenerated; docs regenerated (the page pythonUtilities/nonlinearDynamics.md replaced by the pages of the package, utilitiesIndex.md, the pages of the test models and the example); the design notes: nonlinearDynamicsTools.md names the module exudyn.analysis.nonlinear, FEMredesign.md keeps its link. The revision logs and the closed plan steps stay as written (history). Four gates.

Done 2026-12-06: exudyn.analysis with the module nonlinear and the re-exports in __init__.py, setup.py lists the package; the test models, the example, the generated pages, the manual and #3918 name exudyn.analysis; log [RG13.18.1](exudynRevisionLog1.15.md#rg13-18-1).

#### **CLOSED_RG13.18.2** Design note of the package: scope, modules, inputs and outputs, decisions

docs/dev/design/analysisMethods.md: scope and line to solver.py, processing and signalProcessing; the modules with every function down to its arguments, results and tests. Decided by the maintainer 2026-12-07: Compute... names, dicts with fixed keys, Hz with the unit in the name (frequenciesHz), inputs and outputs as dicts, ComputeLinearStateSpace in analysis.linear, the modal tools in analysis.modal (numpy and scipy), analysis.rotordynamics (where the Campbell diagram of a FEMmodel lives decided later), analysis.comfort, RoadPSD_ISO8608 not planned, the order of RG13.18.5; mbs.Compute... kept, new mbs functions discussed first; scipy required for larger systems, the dense path for the tests. [log](exudynRevisionLog1.15.md#rg13-18-2)

#### **CLOSED_RG13.18.3** Linear analysis: ComputeLinearStateSpace, frequency response and Bode plot, PSD response

`exudyn.analysis.linear`: ComputeLinearStateSpace (A, B, C, D from ComputeLinearizedSystem, constraints eliminated by the null space, inputs as loads, outputs as markers or sensors; decision 5), ComputeFrequencyResponse (transfer functions over the frequency, with a Bode plot in exudyn.plot), ComputePSDResponse (the response PSD to an input PSD, the RMS values). Tests against an analytic oscillator and a constrained model. Maintainer 2026-12-06: not planned yet - stays in the plan, designed in analysisMethods.md section 5, started only when the maintainer decides. Maintainer 2026-12-08: started, by a sub-agent beside RG15.8.

#3959. Done 2026-12-08: analysis.linear with ComputeLinearStateSpace, ComputeFrequencyResponse, ComputePSDResponse and PlotFrequencyResponse, first version of analysisMethods 5.1 (ODE2, position-level constraints, dense); test model linearStateSpaceTest.py. The linear unbalance response needs the second version (steady motion), not built. [log](exudynRevisionLog1.15.md#rg13-18-3)

#### **CLOSED_RG13.18.4** Ride comfort by ISO 2631

`exudyn.analysis.comfort` (decision 9): ComputeISO2631Comfort - the frequency weightings of ISO 2631-1 (Wk, Wd, Wf, ...) and the weighted RMS values, from a time signal (sensor) and from a PSD of sub-step 3. Test against the tabulated weightings. Maintainer 2026-12-06: not planned yet - stays in the plan, designed in analysisMethods.md section 6, started only when the maintainer decides. Maintainer 2026-12-08: started, by a sub-agent beside RG15.8.

#3960. Done 2026-12-08: analysis.comfort with ISO2631Weighting and ComputeISO2631Comfort; test model iso2631ComfortTest.py; the constants of Table A.1 are still to be checked against the standard. [log](exudynRevisionLog1.15.md#rg13-18-4)

#### **CLOSED_RG13.18.5** Rotordynamics: Campbell diagram, critical speeds, stability threshold, unbalance response

`exudyn.analysis.rotordynamics` for any rotor modelled in an mbs (rigid bodies, beams, reduced FEM bodies): the Campbell diagram from ComputeLinearizedMotion over the speed, critical speeds as crossings with the order lines, the stability threshold as a Hopf point of the steady rotation (analysis.nonlinear), the unbalance response by the frequency response or by harmonic balance for nonlinear bearings. Rotor models (shafts, disks, bearings) are no analysis and stay outside. The Campbell diagram of a FEMmodel lives in analysis.rotordynamics too, called by FEMmodel.ComputeCampbellDiagram (decision 8, maintainer 2026-12-07). Tests: a Laval rotor against its analytic critical speed and threshold of internal damping. 2026-12-06: designed in analysisMethods.md section 7; the order of its decision 11 needs sub-step 3 only for the linear unbalance response. Done 2026-12-08 with its four sub-steps; the linear unbalance response needs the state space about a steady motion (analysisMethods.md 5.1, second version), not built.

##### **CLOSED_RG13.18.5.1** analysis.modal: ComputeMAC, ComputeModalMasses, CheckMassOrthogonality, ComputeModalDampingMatrix, TrackModes

analysisMethods.md section 4 (decision 7: with RG13.18.5, which came first). #3936. Done 2026-12-07: the five functions on dense or sparse matrices, pytest test_analysisModal.py. [log](exudynRevisionLog1.15.md#rg13-18-5-1)

##### **CLOSED_RG13.18.5.2** Campbell diagram with mode tracking and whirl, critical speeds, stability threshold, PlotCampbellDiagram

analysisMethods.md 7.1-7.3. #3936. Done 2026-12-07: analysis.rotordynamics on ComputeLinearizedMotion (computeEigenvectors added), test model rotordynamicsTest.py (Jeffcott rotor against analytic eigenvalues, critical speed and threshold). [log](exudynRevisionLog1.15.md#rg13-18-5-2)

##### **CLOSED_RG13.18.5.3** ComputeUnbalanceResponse by harmonic balance, a nonlinear bearing

analysisMethods.md 7.4 and decision 11: the unbalance as a body-fixed load over the speed by ContinuationOfHarmonicBalance; test: a cubic bearing spring against HarmonicBalance at single speeds. The linear unbalance response needs the state space of RG13.18.3 (not planned). S-M.

#3940. Done 2026-12-07: the unbalance a force turning with the speed (the rotor without its angle, as harmonic balance needs periodic coordinates), the branch through the folds with amplitudes, peaks and stability, the loads removed afterwards; test model rotorUnbalanceTest.py (Jeffcott rotor, linear against the analytic amplitude, a cubic bearing against the analytic whirl, its folds and HarmonicBalance). [log](exudynRevisionLog1.15.md#rg13-18-5-3)

##### **CLOSED_RG13.18.5.4** Reduced flexible rotors in the Campbell diagram: the steady deformed state, #3937

A spinning reduced FFRF body is no steady motion in its undeformed state (centrifugal loads): the steady state first (a static solve in the co-rotating frame, or the stiffening of FEMredesign.md R3/R4); #3937 fixed 2026-12-07: ComputeLinearizedMotion decides its ranks on the matrices scaled by blocks and leaves out the multipliers of free joint axes (the stiff body had lost its constraints). Then FEMmodel.ComputeCampbellDiagram calls ComputeCampbellDiagram (decision 8). M.

#3942. Done 2026-12-08: ComputeSteadyMotion (Newton on the matrices of ComputeLinearizedMotion, the cyclic coordinates kept), ComputeCampbellDiagram(steadyMotion=True); decision 8 as ComputeCampbellDiagramFromMatrices, called by FEMmodel.ComputeCampbellDiagram (trackModes, rigid body zeros left out). The geometric stiffening stays with R3/R4 (RG16). Test model flexibleRotorSteadyMotionTest.py (a spinning radial bar against the analytic stretch to 0.23 percent). [log](exudynRevisionLog1.15.md#rg13-18-5-4)

#### **CLOSED_RG13.18.6** The chapter System, Solvers and Analysis of the manual: exudyn.analysis in solver.md

Maintainer 2026-12-08: the final docs step of RG13.18: the chapter "Solvers and system equations" (solver.md) becomes "System, Solvers and Analysis" and takes the methods of exudyn.analysis as sections (nonlinear dynamics, modal tools, rotordynamics, later the linear analysis and the comfort), regrouped with the analysis methods already there (the degrees of freedom of a system, the linearized system and its eigenvalues, the linearized motion). General descriptions with links to the functions, the test models and the examples. The final sub-step, after the open ones (3, 4, 7); S-M.

#3961. Done 2026-12-08: the chapter System, Solvers and Analysis with the section Analysis of a system and its subsections, linked to the generated pages, test models and examples. [log](exudynRevisionLog1.15.md#rg13-18-6)

#### **CLOSED_RG13.18.7** Rayleigh damping with a modal correction in ComputeModalDampingMatrix

Maintainer 2026-12-08: ComputeModalDampingMatrix adds mass- and stiffness-proportional (Rayleigh) damping, so that every mode is damped, and the given dampingRatios correct it in their modes as in the textbooks of modal analysis: D = alpha M + beta K + sum_i 2 (zeta_i - zeta_R,i) (omega_i / mu_i) M phi_i phi_i^T M, zeta_R,i = alpha/(2 omega_i) + beta omega_i/2, so that a given mode gets its ratio exactly and the others keep the Rayleigh value. The dampingRatios of AddObjectFFRFreducedOrder (today added on top of the Rayleigh damping) become the same correction, listed under what can break in revisions.md. Test: the decay per mode of a free and a supported body against zeta_i and zeta_R,i. S.

#3958. Done 2026-12-08: Rayleigh damping with the modal correction in ComputeModalDampingMatrix, rigid-body modes keep alpha M, None per mode keeps Rayleigh; the reduced bodies use it; test model modalDampingTest.py (free and clamped reduced beam, free chain). [log](exudynRevisionLog1.15.md#rg13-18-7)

#### **CLOSED_RG13.18.8** The cleanup review of the package: one parser of the input loads, the design note to internals

#3974. Done 2026-12-09: one _LoadChannels for analysis.linear and the kinematic solver; analysisMethods.md reduced to what is open, docs/dev/internals/analysisPackage.md for the rest. [log](exudynRevisionLog1.15.md#rg13-18-8)

#3974, found in the cleanup review of RG13.18: analysis.linear and the kinematic solver parse the input loads with the same code. S.

#### **CLOSED_RG13.18.9** The ISO 2631 weighting parameters checked; linearizationCoordinates of ComputeLinearStateSpace

#3978. Done 2026-12-09: the weighting parameters agree with the table of the standard, the tabulated factors checked in iso2631ComfortTest; the key linearizationCoordinates. [log](exudynRevisionLog1.15.md#rg13-18-9)

#3978. Maintainer 2026-12-09: the parameters checked against the table of the standard from the literature; the result key renamed, saying relative to what.

### **CLOSED_RG13.19** The solvers warn at the start about combinations that run but likely converge badly; a setting to switch the warnings off

#3981. Done 2026-12-09: simulationSettings.convergenceWarnings; the solvers warn at the start about a Follower or BodyFixed LoadSurfacePressure that they do not differentiate; the other cases listed as proposals. [log](exudynRevisionLog1.15.md#rg13-19)

#3981. Maintainer 2026-12-09: e.g. a dynamic Follower LoadSurfacePressure without computeLoadsJacobian; the warning says what is wrong, how to fix it and how to switch it off; the other cases of this kind found and listed first.

#### **CLOSED_RG13.19.1** The convergence warnings also for LoadDistributed with a centrifugal field and LoadMassProportional on floating-frame bodies

#3991. Done 2026-12-09: the solvers warn also about a LoadDistributed with the Centrifugal field without computeLoadsJacobian (a mass point needs 3 to 100 times the Newton iterations); LoadMassProportional on floating-frame bodies measured without harm and not warned about. [log](exudynRevisionLog1.15.md#rg13-19-1)

#3991. Maintainer 2026-12-09: the two cases recommended by RG13.19, the same mechanism; config.suppressWarnings already silences every warning, convergenceWarnings these checks alone. S.

## **OPEN_RG14** Uniform evaluation of symbolic systems on the CPU and the GPU

The composed recordings of a symbolic system evaluated as a fixed sequence of uniform array operations - numpy on the
CPU, CuPy or kernels on the GPU -, for one state and for ensembles of states (maintainer 2026-10-28). Design
docs/dev/design/uniformEvaluation.md. On the GPU the results are not those of Exudyn to the bit: sin, cos, sqrt of
CUDA are not the C library's, fused multiply-adds round once, sums by atomic adds differ between runs; the comparison
is by a tolerance.

### **OPEN_RG14.2** Evaluate a symbolic system by levels of numpy ufuncs on the CPU, for one state and for ensembles

#3137. First an experiment in docs/dev/design on an example system, then in exudyn.misc once the form is chosen.

Its closed sub-steps are in revision2026c step RG14.2.

#### **OPEN_RG14.2.2** Put the uniform evaluation into exudyn.misc, with ensembles in SolveExplicit

#3137. After the maintainer has chosen the form (design section 5): the scalar graph from any recording, the schedule,
the evaluation; ensembles of states in the explicit solver.

### **OPEN_RG14.3** Run the arrays of the uniform evaluation by CuPy on the GPU

#3138. Optional at the point of use; checked against numpy by a tolerance; double and single precision measured. After
RG14.2.

### **OPEN_RG14.4** Evaluate the kinds by one Numba-compiled function per kind, with explicit integration

#3139 (was revision2026c step RG12.51.6). Design section 1: a constant mass matrix factored once or the matrix-free product from the
residuals.

### **OPEN_RG14.7** Export a SymbolicSystem in the per-kind form, with the GPU stages

#3524, moved from revision2026c step RG14.5.6 (maintainer 2026-11-15: the GPU-related parts are not done within revision2026c step RG14.5; done by another agent). docs/dev/design/systemExport.md section 3 (since 2026-12-16 in docs/dev/internals/symbolicSystem.md section 7), form B: one program per kind and a parameter table per item, form='kinds' of SymbolicSystem.Export, the same scalar writer as revision2026c step RG14.5.1; together with RG14.3 (CuPy) and RG14.4 (Numba).

## **CLOSED_RG15** FEM: what remains of ObjectSolidFEM, the materials and the general parts of exudyn.FEM

From revision2026c group RG22 and revision2026c group RG25: what remains of the solid elements, the materials and the general parts of exudyn.FEM (docs/dev/design/FEMredesign.md, materials.md).

Closed 2026-12-13 with the cleanup review of the group: [log](exudynRevisionLog1.15.md#rg15-closed).

### **CLOSED_RG15.2** thermalConduction and thermalCapacity with the heat equation of the solid

#3916. Formerly revision2026c step RG22.3.8. The materials of revision2026c step RG22.3 are built; this is what is open of them (docs/dev/design/materials.md).

Moved from revision2026c step RG22.3.2: the laws of the groups when the temperature becomes an unknown of the solid (temperature as ODE1 coordinates, from nonlinearTetrahedra.md section 6.2.2).

Maintainer 2026-12-05: do it.

Done 2026-12-05 (agent): the temperatures of ObjectSolidFEM as a NodeGenericODE1 (temperatureNodeNumber), conduction, heat source, convection faces, lumped capacity, the coupling by thermalExpansion, analytic sparse Jacobians, one monolithic system; the groups thermalConduction and thermalCapacity with the standard materials; solidHeatEquationTest.py. Open: thermoelastic heating and plastic dissipation, ObjectSolidTetrahedron, radiation (docs/dev/design/materials.md section 1). [log](exudynRevisionLog1.15.md#rg15-2)

#### **CLOSED_RG15.2.1** SolveStatic with ODE1 coordinates: the warning of untested ODE1 equations revised

#3917, found by RG15.2: the steady state of the heat equation is exact, the warning solver.staticSolverODE1 says it is untested.

Done 2026-12-05: the default, constrainODE1Coordinates=True, failed on ODE1 equations with a right-hand side (its residual y - y0 was overwritten by the ODE1 RHS) and now holds the coordinates; False solves the steady state; the warning removed, the setting describes both; staticSolverODE1Test.py. [log](exudynRevisionLog1.15.md#rg15-2-1)

### **CLOSED_RG15.3** The open items of exudyn.FEM in docs/dev/design/FEMredesign.md, proposed to the maintainer in an order

FEMredesign.md, tiers 1 and 2: checked against the code, nonlinearFFRF.md merged into it, triaged (2026-12-05); the order of the sub-steps proposed (section 7) and decided by the maintainer 2026-12-07 with P1-P4 (section 8), FEMinterface deprecated as a whole (L0, D20); RG15.3.1-RG15.3.3 done, FEMmodel built.

Closed 2026-12-07 (maintainer): the sub-steps of the redesign continue as RG15.7.1-RG15.7.14.

#### **CLOSED_RG15.3.1** ComputeHurtyCraigBamptonModes with noStaticModes

#3913, found while checking FEMredesign.md (section 0); Maintainer 2026-12-05: raise it.

Done 2026-12-05: noStaticModes gives the eigen modes of the inner nodes with the boundary fixed, nEigenModes > 0 required; hurtyCraigBamptonModesTest.py. [log](exudynRevisionLog1.15.md#rg15-3-1)

#### **CLOSED_RG15.3.2** fem.interfaces saved and loaded with the FEMinterface

#3914, found while checking FEMredesign.md (section 0); Maintainer 2026-12-05: raise it.

Done 2026-12-05: fem.interfaces in GetDictionary, SaveToFile and LoadFromFile (NPZ, PKL, HDF5), optional for the files of older versions; hurtyCraigBamptonModesTest.py. [log](exudynRevisionLog1.15.md#rg15-3-1)

#### **CLOSED_RG15.3.3** The class FEMmodel; FEMinterface its deprecated subclass with the earlier signatures

#3929, FEMredesign.md L0 (maintainer 2026-12-07: B2, the name FEMmodel, four years; a deprecation is tested in a test model until it is removed).

Done 2026-12-07: FEMmodel with interfaces, nEigenModes and verbose, GetNodesInBox, ComputeEigenmodesWithBoundaryNodes; FEM/legacy.py with FEMinterface, removed in 2031; @Deprecated for classes; the models, examples, notebooks, item descriptions and manual on FEMmodel; femInterfaceLegacyTest.py. [log](exudynRevisionLog1.15.md#rg15-3-3)

### **CLOSED_RG15.4** Craig-Bampton modes and MarkerSuperElementRigid: interface nodes on a line, one node, or in two interfaces raise errors naming the interface

#3793; reported from tests of users with 1.14, checked 2026-11-28: from the code of RBE2 (the rotation about the line has a zero column) and of RBE3 (a warning about small singular values only); the overlap of interfaces overconstrains RBE2, possibly not RBE3 (maintainer 2026-11-28) - to be confirmed by the test models of the step.

2026-11-29, in part (maintainer: first the overlapping interfaces, a solution where it is technically possible): RBE3 and FlexibleIE take interfaces that share nodes, the rigid interfaces refuse them; open: the checks of nodes on a line or of one node, see [log](exudynRevisionLog1.15.md#rg15-4-a).

2026-11-29: the nodes on a line or at one point refused by the Craig-Bampton modes and MarkerSuperElementRigid, see [log](exudynRevisionLog1.15.md#rg15-4-b).

### **CLOSED_RG15.5** The stresses of a linear FE mesh computed as ObjectGenericODE2, drawn by inactive solid elements

#3844. Maintainer 2026-12-02, from contactFlexibleHalfPipe.py: ObjectGenericODE2 has no elements and no material, so the contour shows no stresses; inactive tetrahedra over the same nodes (no part in the system) could evaluate and draw them while the computation runs through ObjectGenericODE2. The form to be proposed: inactive ObjectSolidFEM elements, a visualization-only mode, or a postprocessing of the FEMinterface.

Maintainer 2026-12-03: closed, not done - contactFlexibleHalfPipe.py is an ObjectSolidFEM with linearKinematics now (RG15.6.1), which draws its stresses; #3844 closed.

### **CLOSED_RG15.6** ObjectSolidFEM with linearKinematics: a constant stiffness matrix computed once

#3857. Maintainer 2026-12-03, from the question why contactSurfaceSurfaceTest used a linear ObjectGenericODE2 instead of ObjectSolidFEM: linearKinematics evaluates the linearized strain and the material at every Gauss point at every Newton step; for a linear elastic material without temperature and history the stiffness matrix can be assembled once. Possibly a nonlinear or plastic material with linearKinematics keeps the element-wise evaluation.

Done 2026-12-03: no flag - a material without history and user law takes the constant path (MaterialIsLinearForLinearStrain); K, D and f0 per element in PreCompute, recomputed after parameter or material changes; the residual 1.3 to 1.6 times faster on one thread, the totals of large meshes unchanged (factorization); new solidFEMLinearStiffnessTest. [log](exudynRevisionLog1.15.md#rg15-6)

#### **CLOSED_RG15.6.1** contactFlexibleHalfPipe.py computes its half-pipe as ObjectSolidFEM with linearKinematics and shows its stresses

#3864. Maintainer 2026-12-03: yes, use ObjectSolidFEM. Done 2026-12-03: the same results to 1e-13, 2.6 times faster, the von Mises stress as contour. [log](exudynRevisionLog1.15.md#rg15-6-1)

### **CLOSED_RG15.7** The FEM redesign of tiers 1 and 2: the linear CMS chain on FEMmodel, the mesh sources, ties and free-interface bases

docs/dev/design/FEMredesign.md, sections 2, 3 and 7; continues RG15.3, which checked the note, took the decisions P1-P4 (section 8) and built FEMmodel (RG15.3.3). The sub-steps in the order decided by the maintainer 2026-12-07, small foundations first; each one commit with its test model and documentation, written for FEMmodel only. P5-P11 decided in RG16.14.

Closed 2026-12-13 with its cleanup review (sub-agent): dead and commented-out code of exudyn.FEM removed, two reader pairs merged, stale texts and FEMredesign.md sections 0-3 brought to what is built; raised #4156-#4161 (RG1.9.25-29, RG16.17.6). [log](exudynRevisionLog1.15.md#rg15-7-closed)

#### **CLOSED_RG15.7.1** The data of the FEMmodel: surfaceSets, GetNodeSet and GetElementSet with set operations, the material per element set in metaData, the Position check

#3930, FEMredesign.md L5.

Done 2026-12-07: AddNodeSet/AddElementSet/AddSurfaceSet, Get...Set, CombineSets; SetMaterial/GetMaterial in metaData, used by ComputeMassAndStiffnessMatrices and CreateSolidFEM; the Position check at loading; CMSObjectComputeNorm for ObjectSolidFEM; the markers of CreateFFRFReducedOrderObject from the boundary node sets; femModelSetsTest.py. [log](exudynRevisionLog1.15.md#rg15-7-1)

#### **CLOSED_RG15.7.2** Node selection and surface weights vectorized with numpy, GetNodesInBox included

#3932, FEMredesign.md L2. Done 2026-12-07: one numpy expression per function, the candidates checked by the test of one node, the same nodes and weights to the bit; GetNodesOnLine takes its tolerance. [log](exudynRevisionLog1.15.md#rg15-7-2)

#### **CLOSED_RG15.7.3** AddObjectFFRFreducedOrder through the code of CreateFFRFReducedOrderObject, its signature kept

FEMredesign.md L6. Needs nothing; S.

#3933. Done 2026-12-07: found one code already (CreateFFRFReducedOrderObject builds the body with AddObjectFFRFreducedOrder); tested in femModelSetsTest.py. [log](exudynRevisionLog1.15.md#rg15-7-3)

#### **CLOSED_RG15.7.4** Hurty-Craig-Bampton modes on interface dicts: sparse constraint rows, one factorization in FEM/linearAlgebra.py, a fixed start vector, the function split

FEMredesign.md L1, with P2 (the interface type per interface) and P4 (FEM/linearAlgebra.py). M.

#3931 (found by RG15.7.1): ComputeEigenmodesWithBoundaryNodes prints always, keeps all eigenvalues and refuses its default sparse mode - done with the sparse path of FEM/linearAlgebra.py.

#3934. Built 2026-12-07, P2 in RG15.7.4.1: FEM/linearAlgebra.py; RBE3/FlexibleIE on sparse constraint rows with one saddle-point solve (Schur complement of the few rows) for static modes and eigenmodes, no dense null space; 441 interface nodes 6.7 s/1 GB -> 0.3 s, 5041 nodes 9.4 s; RBE2 eigenmodes unchanged to the bit; #3931 done. [log](exudynRevisionLog1.15.md#rg15-7-4)

##### **CLOSED_RG15.7.4.1** The interface type per interface dict (P2): RBE2, RBE3, FlexibleIE and PolynomialIE mixed in one basis

FEMredesign.md L1, decision P2 (yes, after L1; computationMode stays the default). The rigid interfaces as constraints in the saddle-point solve of RG15.7.4, or the RBE2 elimination per interface; the results of the unmixed modes unchanged. S-M.

#3938. Done 2026-12-07: the nodes of the rigid interfaces prescribed (eliminated), the averaging ones constraint rows on the other coordinates, one saddle-point solve; one type for all takes its own code unchanged, and the mixed code reproduces each of the four to 1e-14; tested in hurtyCraigBamptonModesTest.py (5) and pytest test_femMixedInterfaces.py. [log](exudynRevisionLog1.15.md#rg15-7-4-1)

#### **CLOSED_RG15.7.5** Stress modes from the element kernel in C++: ComputePostProcessingModes(backend=...)

FEMredesign.md L3. Needs RG15.7.1 (material per element set); S-M.

#3939. Done 2026-12-07: exudyn.cUtilities.SolidMeshNodalOutputs (PySolidMeshOutputs.h) on StrainOrStressAt, threads over the fields, materials per element; ComputePostProcessingModes on it (material=None the stored materials per set); the Python Tet4 loop, its pool and the numpy Tet10 code removed; negatively oriented elements (meshes stored from NETGEN) reordered; agrees with them to 1e-15 and with ObjectSolidFEM to 1e-13; backend with RG15.7.7. Test postProcessingModesTest.py. [log](exudynRevisionLog1.15.md#rg15-7-5)

#### **CLOSED_RG15.7.6** The modal tools of exudyn.analysis.modal with their FEMmodel methods, the static check, a tested Campbell diagram, the sparse GetGyroscopicMatrix

FEMredesign.md L9; the modal tools of analysisMethods.md section 4 came with RG13.18.5.1 (decision 7), this step adds the FEMmodel methods that call them. Uses FEM/linearAlgebra.py of RG15.7.4; S-M.

#3941. Done 2026-12-08: ComputeModalMasses, CheckMassOrthogonality, ComputeMAC, GetRigidBodyDirections, CheckStaticResponse; modal damping by dampingRatios of AddObjectFFRFreducedOrder and CreateFFRFReducedOrderObject; ComputeCampbellDiagram tested (dense and sparse, the whirl of the free translations), its sparse branch converging for free meshes, one frequency per eigenvalue pair; GetGyroscopicMatrix by @. Test model femModalToolsTest.py. #3935 in RG15.7.15. [log](exudynRevisionLog1.15.md#rg15-7-6)

#### **CLOSED_RG15.7.7** NGsolve as a backend of the FEMmodel functions (backend='ngsolve'), the ...NGsolve functions as wrappers

#3988. Done 2026-12-09: backend='native'/'ngsolve' on ComputeEigenmodes, ComputeHurtyCraigBamptonModes (all interface types, NGsolve's sparse Cholesky in the L1 code, 4-5x faster on 70000 coordinates) and ComputePostProcessingModes; the ...NGsolve functions as wrappers in FEMmodel; NGsolveBackendTest.py. [log](exudynRevisionLog1.15.md#rg15-7-7)

#3988. FEMredesign.md L7 (P1). Needs RG15.7.4 and RG15.7.5; M.

#### **CLOSED_RG15.7.8** The surface extraction and the sparse factorization timed; a common SparseFactorization with RG5.9 if the timing asks

#3994. Done 2026-12-09: the timing of L4 and L8 (tools/benchmarks/femFactorizationTiming.py). The surface extraction takes under 5 % of the matrices, so L4 needs no C++. The factorization dominates and SuperLU ends between 50k and 200k coordinates, so L8 is needed, through PARDISO with METIS and the symmetric types. [log](exudynRevisionLog1.15.md#rg15-7-8)

#3994. FEMredesign.md L4 and L8. Needs RG15.7.4; S, M.

#### **CLOSED_RG15.7.9** KirchhoffMaterial deprecated once the material items cover the regions of the NGsolve import

#3995. Done 2026-12-09: KirchhoffMaterial warns (removed 2031); every use was the material of the stress modes, now MaterialSolidBasic, {name: material} or the materials stored by ImportMeshFromNGsolve. [log](exudynRevisionLog1.15.md#rg15-7-9)

#3995. FEMredesign.md L11. S.

#### **CLOSED_RG15.7.10** Mesh import: the Abaqus parser completed, gmsh, Ansys .cdb and Matrix Market

FEMredesign.md S1 and S2. Needs RG15.7.1; M. Maintainer 2026-12-07: one sub-step per format, each with its test model. Test files: small files of the repository, written for the test or exported by the maintainer; public sample files (e.g. Ansys or gmsh examples) only with a license that allows them in the repository, fetched after announcing it. Each import is checked against the same mesh from CreateTetrahedralBlockMesh (nodes, elements, sets, eigenfrequencies). Maintainer 2026-12-08: importers.py is split by format where a part grows too large (e.g. the Abaqus reader into FEM/importAbaqus.py).

Done 2026-12-10: all seven sub-steps closed (Abaqus completed with export, gmsh, Ansys .cdb, Matrix Market); further formats as issues of their own.

##### **CLOSED_RG15.7.10.1** Abaqus: several element blocks and types, *Nset, *Elset (generate) and *Surface into the sets of the FEMmodel

FEMredesign.md S1.

#3943. Done 2026-12-08: a keyword parser, all element blocks of a part or instance (one entry of elements each), labels in any order, *Nset/*Elset (generate, set names) and *Surface of type ELEMENT of the part and of the assembly into the sets. Test model abaqusSetsImportTest.py with the file testData/abaqus/blockSetsC3D4.inp, written for it, against CreateTetrahedralBlockMesh (nodes, elements, sets, eigenfrequencies). [log](exudynRevisionLog1.15.md#rg15-7-10-1)

##### **CLOSED_RG15.7.10.2** Abaqus: assemblies with the transformations of their instances, *Include, the wedges C3D6 and C3D15

FEMredesign.md S1. #3946. Done 2026-12-08: typeName='Assembly' (all instances placed, sets instance.set and of the assembly), the placement of typeName='Instance', *Include, Wedge6 and Wedge15 with their surface. Test model abaqusAssemblyImportTest.py with testData/abaqus/blockAssembly.inp (and blockAssemblyNodes.inp by *Include): three placed cubes, one rotated onto itself, merged against the block meshed at once. Public sample files searched 2026-12-08: the Abaqus files of meshio (MIT) are 2D, shell and beam meshes; CalculiX-Examples (MIT) holds solve files that include meshes generated at run time - none of solid meshes fit; downloads in tmp/abaqusSamples for the maintainer. [log](exudynRevisionLog1.15.md#rg15-7-10-2)

##### **CLOSED_RG15.7.10.3** Abaqus: *Material, *Elastic and *Density as material items per element set in metaData; *MATRIX OUTPUT with constrained nodes mapped to the coordinates

FEMredesign.md S1.

#3951. Done 2026-12-08: the reader in FEM/importAbaqus.py; the materials of the sections as MaterialSolidBasic (one for the mesh, or per element set); *MATRIX OUTPUT as MATRIX INPUT mapped by metaData['nodeLabels'] or as COORDINATE with a dofMapping, one triangle completed. Test model abaqusMaterialsMatrixTest.py. [log](exudynRevisionLog1.15.md#rg15-7-10-3)

##### **CLOSED_RG15.7.10.4** gmsh: ImportFromGmsh reads .msh version 4 ASCII - nodes, tetrahedra, the physical groups as sets

FEMredesign.md S2; a parser of the package (D7).

#3953. Done 2026-12-08: ImportFromGmsh in FEM/importGmsh.py (all seven solid types, the mid nodes permuted to Abaqus, physical groups as element, surface and node sets). Test model gmshImportTest.py with two files written by gmsh 4.15.2 (testData/gmsh, with the script that wrote them); raytraced. [log](exudynRevisionLog1.15.md#rg15-7-10-4)

##### **CLOSED_RG15.7.10.5** Ansys: ImportFromAnsysArchive reads .cdb - NBLOCK, EBLOCK, the components as sets

FEMredesign.md S2; a parser of the package (D7).

#3957. Done 2026-12-08: FEM/importAnsys.py with ImportFromAnsysArchive (the fixed-width blocks by their format lines, SOLID185/186/187/285 and 45/92/95 with the degenerate bricks as Wedge6, Pyramid5, Tet4, Wedge15, Tet10, CMBLOCK as sets, MP/MPDATA materials) and the Ansys readers moved from importers.py; test model ansysArchiveImportTest.py with files in the layout of CDWRITE, not yet one written by Ansys. [log](exudynRevisionLog1.15.md#rg15-7-10-5)

##### **CLOSED_RG15.7.10.6** Matrix Market: mass and stiffness matrices read by scipy.io.mmread

FEMredesign.md S2.

#3954. Done 2026-12-08: ReadMassMatrixFromMatrixMarket and ReadStiffnessMatrixFromMatrixMarket in importers.py, with a dofMapping. Test model matrixMarketImportTest.py. [log](exudynRevisionLog1.15.md#rg15-7-10-6)

##### **CLOSED_RG15.7.10.7** Abaqus export: FEMmodel.ExportToAbaqusInputFile in FEM/meshExport.py, for tests by others in Abaqus

Maintainer 2026-12-08: a FEMmodel written as an Abaqus input file, so that meshes of the tests can be checked in Abaqus by colleagues; the function in a file of its own (FEM/meshExport.py, a mixin of FEMmodel), as the importers are. *Node, *Element per block and type (C3D4, C3D10, C3D8, C3D20, C3D6, C3D15), the sets as *Nset, *Elset and *Surface, the material per element set as *Material, *Elastic, *Density with a *Solid Section; optionally a *FREQUENCY step and *MATRIX GENERATE, whose results are compared with those of Exudyn. Test: export and import give the same mesh, sets and material. With RG15.7.10.3 (the same keywords read); S-M.

#3952. Done 2026-12-08: ExportToAbaqusInputFile in FEM/meshExport.py (all seven element types, the sets, the materials, the steps *Frequency and *Matrix Generate with format=MATRIX INPUT); the import reads C3D5. Test model abaqusExportTest.py; sample files for a check in Abaqus in tmp/abaqusExport with a README (the Exudyn eigenfrequencies of the tetrahedral meshes). [log](exudynRevisionLog1.15.md#rg15-7-10-7)

#### **CLOSED_RG15.7.11** NGsolve-free sister examples of the CMS tutorials, from imported meshes

#4001. Done 2026-12-09: CMStutorial.py and CMSexampleCourseNative.py, the CMS tutorials meshed by QuadMeshBetweenLines and CreateExtrudedMesh (Tet10) and Merge, with ComputeMassAndStiffnessMatrices; eigenfrequencies within 0.1-2.3 % (hinge) and 0.3-0.9 % (link, HCB) of the NGsolve meshes of second order. [log](exudynRevisionLog1.15.md#rg15-7-11)

#4001. FEMredesign.md S3. Needs RG15.7.10; S.

#### **CLOSED_RG15.7.12** Merged meshes and surface ties: MergeCoincidentNodes, Merge, TieSurfaces

FEMredesign.md S4. Needs RG15.7.1; M.

##### **CLOSED_RG15.7.12.1** Merge and MergeCoincidentNodes: parts meshed separately become one mesh

#3944. Done 2026-12-08: Merge (nodes, elements, sets shifted, matrices block-diagonal) and MergeCoincidentNodes (the matrices summed by T^T M T, the weights of node sets added). Test model femMergeMeshesTest.py: two blocks merged against the block meshed at once (matrices, eigenfrequencies, surface, sets). [log](exudynRevisionLog1.15.md#rg15-7-12-1)

##### **CLOSED_RG15.7.12.2** TieSurfaces: a surface tie of non-matching meshes

#3945. Maintainer 2026-12-08: the tie as constraint rows in the solves (FEMredesign.md S4, option a). Done 2026-12-08: TieSurfaces stores the ties (Tet4 and Tet10 master faces); ComputeEigenmodes, ComputeEigenmodesWithBoundaryNodes, ComputeHurtyCraigBamptonModes (through the saddle-point solve of mixed interfaces) and CheckStaticResponse add them, sparse only. Test model tieSurfacesTest.py: matching faces against the block meshed at once, non-matching faces between the coarse and the fine block. [log](exudynRevisionLog1.15.md#rg15-7-12-2)

#### **CLOSED_RG15.7.13** Mesh tools, one at a time

FEMredesign.md S6. Needs RG15.7.1; S each. Closed 2026-12-11 (maintainer: close it) with its six sub-steps; the tools of S6 not built (the revolution of a triangulation, refinement, modal loads, fixed-base reduced bodies, thermal load cases) stay in FEMredesign.md S6 for the next plan.

##### **CLOSED_RG15.7.13.1** FEMmodel.CheckMesh: inverted and degenerate elements, unused and duplicate nodes, connected components

#3996. Done 2026-12-09: FEMmodel.CheckMesh - inverted and degenerate elements of all seven types by the scaled Jacobian at corners and centroid (exudyn.cUtilities.SolidMeshJacobians, the C++ shape functions), unused and duplicate nodes, connected components with ties; femCheckMeshTest.py. [log](exudynRevisionLog1.15.md#rg15-7-13-1)

#3996. S6 mesh checks. S.

##### **CLOSED_RG15.7.13.2** FEMmodel.ScaleGeometry for meshes in other units

#3997. Done 2026-12-09: FEMmodel.ScaleGeometry(factor, keepMatrices=False) for meshes in mm - the positions scaled, the modes deleted, materials not changed, a mesh with matrices refused unless keepMatrices; femScaleGeometryTest.py. [log](exudynRevisionLog1.15.md#rg15-7-13-2)

#3997. S6 units. S.

##### **CLOSED_RG15.7.13.3** Structured meshes of cylinders, tubes and axisymmetric rotors of shafts and disks from an axis-parallel contour

#4000. Done 2026-12-09: FEMmodel.CreateCylinderMesh and CreateRotorMesh (contour of shafts, disks, hollow shafts; O-grid core; Hex8/Hex20/Tet4/Tet10; element set per segment, node and surface sets of the end faces and of the cylindrical faces of each segment for bearing interfaces); test femRotorMeshTest.py against a Timoshenko beam. [log](exudynRevisionLog1.15.md#rg15-7-13-3)

#4000. Maintainer 2026-12-09: structured cylinders, and symmetric rotors made of shafts and disks, e.g. from an axis-parallel contour; for the rotordynamics tests and the enhancements of the FFRF rotors. S-M.

##### **CLOSED_RG15.7.13.4** Nodal loads from a pressure or a traction on a surface set

#4006. Done 2026-12-10: FEMmodel.GetSurfaceLoadVector(surfaceSet, pressure, traction), consistent nodal loads on all face types with the points of LoadSurfacePressure; femSurfaceLoadTest.py. [log](exudynRevisionLog1.15.md#rg15-7-13-4)

#4006. FEMredesign.md S6, load distribution. S.

##### **CLOSED_RG15.7.13.5** Linear meshes converted to quadratic ones: Tet4 to Tet10, Hex8 to Hex20, wedges and pyramids

#4007. Done 2026-12-10: FEMmodel.ConvertToQuadraticElements(): Tet4/Hex8/Wedge6 to Tet10/Hex20/Wedge15, shared mid nodes, sets kept, Pyramid5 refused (no quadratic pyramid); femQuadraticElementsTest.py. [log](exudynRevisionLog1.15.md#rg15-7-13-5)

#4007. FEMredesign.md S6, structured meshes. S.

##### **CLOSED_RG15.7.13.6** GetSolidElementFaceNodes vectorized by _FaceNodesBySize

#4013. Found in RG15.7.13.4. S. Done 2026-12-10: GetSolidElementFaceNodes by _FaceNodesBySize (with elementSet and the rows in the order of faces), the same rows as the loop for all seven types, 0.006 s against 0.17 s for 9600 faces. [log](exudynRevisionLog1.15.md#rg15-7-13-6)

#### **CLOSED_RG15.7.14** Inertia relief and free-interface modes with the mean-axis frame: ComputeInertiaReliefModes first, ComputeFreeInterfaceModes, CheckMeanAxisConditions

#3987. Done 2026-12-09: ComputeInertiaReliefModes, ComputeFreeInterfaceModes, CheckMeanAxisConditions; test freeInterfaceModesTest.py. [log](exudynRevisionLog1.15.md#rg15-7-14)

#3987. FEMredesign.md S5; P5 decided 2026-12-07: ComputeFreeInterfaceModes a function of its own beside the HCB function, ComputeInertiaReliefModes first. Needs RG15.7.4; M.

#### **CLOSED_RG15.7.15** The eigenvalues of ComputeEigenmodes alike for the dense and the sparse solver, #3935

#3935 (found by RG15.7.4): the dense solver stores all eigenvalues, the sparse one those of the modes - a transition, as test models index into the dense list. S. Done 2026-12-08: eigenValues holds the eigenvalues of the modes of modeBasis for both solvers (as the sparse solver and the NGsolve functions did), also for the free modes of ComputeHurtyCraigBamptonModes; the change is listed under what can break a script in revisions.md; five test models take the values of the modes. [log](exudynRevisionLog1.15.md#rg15-7-15)

#### **CLOSED_RG15.7.16** Hexahedral and extruded meshes for tests: quad meshes of profiles extruded straight or along a screw, split into tetrahedra, placed by an HT

Maintainer 2026-12-08: generators of simple meshes for the tests of the imports and the mesh functions: a block of Hex8 (and Hex20) elements, and a body extruded from a 2D profile (e.g. an L or a ring section). Maintainer 2026-12-08, the sub-steps: the generators in a new file FEM/meshGenerators.py (a mixin of FEMmodel and the functions of the 2D quad meshes); every transformation of a mesh is an HT (exudyn.rigidBodyUtilities); CreateTetrahedralBlockMesh (new in V1.14.6) is replaced and removed, noted in revisions.md. The matrices of hexahedra, wedges and pyramids need their elements in C++ (RG15.8); until then the meshes of the tests are split into tetrahedra. S-M each.

##### **CLOSED_RG15.7.16.1** Meshes placed by an HT: CreateBlockMesh with transformation in FEM/meshGenerators.py replaces CreateTetrahedralBlockMesh; FEMmodel.Transform

CreateBlockMesh(size, divisions, elementType='Tet4', transformation=None) gives the meshes of CreateTetrahedralBlockMesh with the same numbers of nodes and elements, its position an HT; FEMmodel.Transform(HT) moves and rotates the nodes of a mesh (with the stored matrices rotated). The callers (test models, examples, mini examples) move to it; revisions.md lists the removal.

#3947. Done 2026-12-08: CreateBlockMesh in meshGenerators.py (Tet4, Tet10, transformation), CreateTetrahedralBlockMesh removed and its callers moved without a change of results; Transform in mesh.py. Test model femMeshGeneratorsTest.py. [log](exudynRevisionLog1.15.md#rg15-7-16-1)

##### **CLOSED_RG15.7.16.2** 2D quad meshes: a strip along a polyline, between two polylines, an axis-aligned polygon

Functions of FEM/meshGenerators.py that return the points, the quads and the named boundary edges of a 2D mesh: (a) a strip of constant thickness about a polyline, the normal at a point perpendicular to the line through its two neighbours (at the first and the last point to the first and the last segment), divisions across; (b) the quads between two polylines with the same number of points; (c) an axis-aligned polygon on the grid of its corner coordinates, with an element size. With quadratic=True three adjacent points of a line make the edge of a 9-node quad (raises for an even number of points).

#3948. Done 2026-12-08: QuadMeshStrip, QuadMeshBetweenLines, QuadMeshAxisAlignedPolygon (dicts of points, quads, edges). Test: femMeshGeneratorsTest.py, section (2). [log](exudynRevisionLog1.15.md#rg15-7-16-2)

##### **CLOSED_RG15.7.16.3** Extrusion: CreateExtrudedMesh of a quad mesh along the plane normal or along a screw, Hex8 and Hex20

The layers of a quad mesh extruded by a height along its normal, or along the screw between two frames H0 and H1, the frames H(s) = H0 ExpSE3(s LogSE3(H0^-1 H1)) (a curved C-profile, a helix); Hex8 and Hex20 in the node order of Abaqus C3D8 and C3D20, the node sets bottom, top and one per boundary edge of the profile. CreateBlockMesh of hexahedra is a rectangle extruded straight.

#3949. Done 2026-12-08: CreateExtrudedMesh (straight or screw, Hex8, Hex20, node sets with setPrefix), CreateBlockMesh of Hex8 and Hex20. Test: femMeshGeneratorsTest.py, section (3); raytraced. [log](exudynRevisionLog1.15.md#rg15-7-16-3)

##### **CLOSED_RG15.7.16.4** Hexahedra split into tetrahedra, wedges and pyramids for the tests

Each quad split into two triangles from its lowest node, each prism between two layers into three tetrahedra from its lowest node: conforming for any quad mesh, Tet4 and Tet10 (Hex8 and Hex20 meshes get their matrices by the tetrahedra); Wedge6 and Wedge15 from the triangles; Pyramid5, six per hexahedron about a node at its centre, mostly for the tests of the imports and of RG15.8. CreateBlockMesh of tetrahedra then comes from the extrusion, with the numbering of 15.7.16.1.

#3950. Done 2026-12-08: Tet4, Tet10, Wedge6, Wedge15, Pyramid5 of CreateExtrudedMesh and CreateBlockMesh by the rule of the lowest node, the tetrahedral blocks unchanged to the bit; surface sets for tetrahedra; Pyramid5 in VolumeToSurfaceElements. Test: femMeshGeneratorsTest.py, section (4); raytraced. [log](exudynRevisionLog1.15.md#rg15-7-16-4)

#### **CLOSED_RG15.7.17** Measured free-free damping for reduced bodies

Maintainer 2026-12-08: the damping ratios are measured for the free body (hung on strings), while the Hurty-Craig-Bampton modes of a reduced body have interfaces: the measured ratios are applied to the free-free modes of the reduced matrices (the interfaces free), accurate up to about the highest fixed-interface mode kept. The six rigid-body modes skipped, ratios for the first k flexible modes and Rayleigh for the rest (RG13.18.7), measured and computed modes paired by frequency or MAC, a table of computed against measured frequencies with a warning beyond the accurate range of the basis. Test: the decay per mode of a full ObjectSolidFEM against the reduced body. After RG13.18.7; M.

#3964. Done 2026-12-09: FEMmodel.ComputeFreeFreeDampingRatios (pairing by frequency or MAC through exudyn.analysis.PairModes, table, warning beyond the highest eigenmode of the basis) and dampingModes='freeFree' of AddObjectFFRFreducedOrder and CreateFFRFReducedOrderObject (modal damping in the free-free modes of frame plus modes, Rayleigh ratio for the rest, uncoupled); the 'reduced' modes of HCB are those of the body held at interface 0; test freeFreeDampingTest.py. [log](exudynRevisionLog1.15.md#rg15-7-17)

#### **CLOSED_RG15.7.18** The frame of the Hurty-Craig-Bampton modes as an enum: the first interface fixed, the mean axis frame

#3971. Done 2026-12-09: HCBframe (firstInterface, meanAxis, none) as frame of ComputeHurtyCraigBamptonModes, excludeRigidBodyMotion its alias. [log](exudynRevisionLog1.15.md#rg15-7-18)

#3971. Maintainer 2026-12-09: excludeRigidBodyMotion=True leaves out the static modes of the first interface, so the frame is attached to it (found in RG15.7.17); an enum, as for the RBE2/RBE3 interfaces, chooses the frame - the first interface fixed, the mean axis frame with RG15.7.14, others if needed; the boolean an alias of the first. Needs RG15.7.14 for the mean axis; M.

#### **CLOSED_RG15.7.19** dampingModes='freeFree' as the default; the accurate range of a basis without eigenmodes

#3972. Done 2026-12-09: 'freeFree' the default of dampingModes; ComputeFreeFreeDampingRatios estimates the accurate range of a basis without eigenmodes from the energy-norm residuals of the free-free modes in the full matrices (r^2/2 about the relative frequency error, limit 5 %). [log](exudynRevisionLog1.15.md#rg15-7-19)

#3972. Maintainer 2026-12-09: 'freeFree' the default of AddObjectFFRFreducedOrder and CreateFFRFReducedOrderObject (no result of 1.14.6 changes: dampingRatios came after it, and without them both modes give the Rayleigh damping; modalDampingTest passes 'reduced'). ComputeFreeFreeDampingRatios: for a basis without eigenmodes an estimate of the accurate range from the static modes, said as such in the table and the warning - proposed: the residual of each reduced free-free mode in the full matrices. S-M.

#### **CLOSED_RG15.7.20** accuracyTolerance of ComputeFreeFreeDampingRatios instead of the fixed 5 percent

#3983. Done 2026-12-09: accuracyTolerance=0.05 of ComputeFreeFreeDampingRatios, checked with 0.27 in freeFreeDampingTest. [log](exudynRevisionLog1.15.md#rg15-7-20)

#3983. Maintainer 2026-12-09.

#### **CLOSED_RG15.7.21** The ...NGsolve functions of FEMmodel and excludeRigidBodyMotion deprecated

#3993. Done 2026-12-09: the three ...NGsolve functions and excludeRigidBodyMotion warn (removed 2031); the examples call backend='ngsolve' and frame, NGsolveBackendTest and femInterfaceLegacyTest keep the old calls and count them. [log](exudynRevisionLog1.15.md#rg15-7-21)

#3993. Maintainer 2026-12-09: the three ...NGsolve functions deprecated, wrappers of backend='ngsolve' kept with FEMinterface as P1 decided; the examples use the backend, at least one test keeps the old calls so that they are seen to run; excludeRigidBodyMotion deprecated in favour of frame; RBE2 interfaces in ComputeFreeInterfaceModes not needed. S.

#### **CLOSED_RG15.7.22** A sparse factorization of Exudyn for exudyn.FEM: PARDISO with METIS and the symmetric types

#3998. Done 2026-12-09: exudyn.solver.SparseFactorization (PARDISO, METIS, types 2/-2/11, many right-hand sides) and linearSolver='pardiso' of ComputeEigenmodes and ComputeHurtyCraigBamptonModes; 53k coordinates 0.67 s factorization (SuperLU 22 s), 466k in 28 s and 11 GB; SuperLU of exudyn.FEM ordered by MMD_AT_PLUS_A (32 -> 22 s, 209k reached). [log](exudynRevisionLog1.15.md#rg15-7-22)

#3998. Maintainer 2026-12-09: PARDISO as an option next to scipy, the native backend keeps scipy as its default.

#3998. Left over from RG15.7.8 (FEMredesign.md L8, with RG5.9): SuperLU ends between 50k and 200k coordinates. M.

#### **CLOSED_RG15.7.23** One surface extraction of solid meshes, on VolumeToSurfaceElements, with the connected patches

#3999. Done 2026-12-09: one surface extraction (`_SolidMeshSurface`, numpy) for VolumeToSurfaceElements, CreateSolidFEM and the Hex20 warning, results bitwise unchanged, 10-20 times faster (0.023 s at 212k coordinates); new `GetSolidSurfaceFaces` and `GetSolidSurfacePatches(featureAngle)`; test model femSurfacePatchesTest.py. [log](exudynRevisionLog1.15.md#rg15-7-23)

#3999. Left over from RG15.7.8 (FEMredesign.md L4): no C++ needed. S.

#### **CLOSED_RG15.7.24** backend='pardiso' instead of the argument linearSolver; GetSolidSurfacePatches with featureAngle pi/5

#4004. Done 2026-12-10: backend='pardiso' of ComputeEigenmodes and ComputeHurtyCraigBamptonModes, linearSolver removed; featureAngle default 36 degrees, checked on tubes of 12 and 8 facets in femSurfacePatchesTest. [log](exudynRevisionLog1.15.md#rg15-7-24)

#4004, #4005. Maintainer 2026-12-10, on the questions of RG15.7.22 and RG15.7.23: PARDISO the third backend of ComputeEigenmodes and ComputeHurtyCraigBamptonModes; featureAngle pi/5, so that 45-degree chamfers stay separate and a rotor of 12 facets is round. S.

#### **CLOSED_RG15.7.25** Hex8 and Hex20 meshes drawn with the edges of the mesh only, Hex20 faces curved through their mid nodes (reduced and solid bodies)

#4014. Done 2026-12-10: triangleMesh takes faces of 3, 4, 6 and 8 nodes (rows padded with -1), FEMmodel.GetSurfaceFaceNodes gives them, a quadrilateral is drawn as two triangles with the diagonal hidden (GLTriangle/GLTriangle6.hiddenEdges), an 8-node face as two 6-node triangles through the serendipity centre; reduced, full and solid-element bodies; femMeshDrawingTest.py. [log](exudynRevisionLog1.15.md#rg15-7-25)

#4014. Found on the rotor of RG16.16.1: the quadrilateral faces drawn as two flat triangles with their diagonal.

#### **CLOSED_RG15.7.26** Contour plots on Hex20 faces without the spot of the lowest color at the face centre

#4021, leftover of #4014, found by the maintainer in ffrfRotorCampbellTest.py. Done 2026-12-10: the raw contour value at the centre of an 8-node face no longer clamped to [0,1]; the stresses of Hex20 checked by an imposed bending field; the reduced rotor lacks the centrifugal static shape (R3). [log](exudynRevisionLog1.15.md#rg15-7-26)

#### **CLOSED_RG15.7.27** A color per material of a mesh, from SetMaterial, in CreateSolidFEM and the reduced bodies

#4027. Done 2026-12-10: SetMaterial(color=...), FEMmodel.GetSurfaceFaceColors, the visualization parameter faceColors of ObjectGenericODE2, ObjectFFRF, ObjectFFRFreducedOrder and ObjectSolidFEM, passed by the reduced, FFRF and linear bodies; CreateSolidFEM the color of the material of its element set. [log](exudynRevisionLog1.15.md#rg15-7-27)

##### **CLOSED_RG15.7.27.1** GetSurfaceFaceColors for a surface with faces between the domains of an NGsolve mesh

#4030, found by the examples set with RG2.16 (NGsolveFFRF.py). Done 2026-12-10: such a face takes the color of an element with all its corners; checked in femMeshDrawingTest.py. [log](exudynRevisionLog1.15.md#rg15-7-27-1)

#### **CLOSED_RG15.7.28** ComputeHurtyCraigBamptonModes: computationMode None by default, RBE2 with a warning

#4059. Maintainer 2026-12-11: RBE2 is stiff for free bodies (RG16.16.8, RG16.16.15); None computes as RBE2 and warns with the explanation of the choices and how to keep the previous results; the models relying on the default pass the mode. S. Done 2026-12-11: None computes RBE2 and warns (FEM.defaultComputationMode) where an interface has no type of its own; FEMinterface and the NGsolve wrappers stay RBE2; 28 calls of tests, examples and docs pass RBE2, no result changed. [log](exudynRevisionLog1.15.md#rg15-7-28)

#### **CLOSED_RG15.7.29** The solid mesh functions of exudyn.cUtilities in a module exudyn.cFEM

#4060. Maintainer 2026-12-11: SolidMeshNodalOutputs, SolidMeshJacobians, SolidMeshEvaluator, SolidShapeFunctions, SolidFaceShapeFunctions, SolidLocalPosition, SolidFaceClosestPoint; the names in cUtilities kept small; new in 1.15, so moved without deprecation. S-M. Done 2026-12-11: `exudyn.cFEM` with `MeshNodalOutputs`, `MeshJacobians`, `ShapeFunctions`, `FaceShapeFunctions`, `LocalPosition`, `FaceClosestPoint` and `MeshEvaluator`, moved from cUtilities without aliases, a page of its own in the Python-C++ interface; the C++ unchanged but for the names in messages. [log](exudynRevisionLog1.15.md#rg15-7-29)

#4027. Maintainer 2026-12-10: the colors per material, not a contour of the material index.

### **CLOSED_RG15.8** Solid elements beyond the tetrahedra in C++: Hex8, Hex20, Wedge6, Wedge15, Pyramid5 as ObjectSolidElement, in a folder of the solid elements

Maintainer 2026-12-08: the meshes imported from Abaqus, Ansys, gmsh and other meshers have hexahedra, wedges and pyramids, and need them in ObjectSolidFEM and in the FEMmodel functions (GetSolidElements, the faces of the sets, ComputeMassAndStiffnessMatrices, ties, the surfaces). The solid elements and their helpers (shape functions, integration rules, faces) go into a folder of their own under src/, reusing the kernel of the tetrahedra; features as the plasticity and the history at the integration points may stay restricted to the tetrahedra (raising for the others), so that the other elements stay simple. Tests per element type: patch test, eigenfrequencies against the tetrahedral meshes of RG15.7.16.4, a mesh imported with mixed types. After RG15.7.16, whose meshes make the tests easy; L.

Design note docs/dev/design/solidElements.md (2026-12-08): the folder src/Solids/, the table of the element types keyed by the number of nodes, the elements, the restrictions, the FEMmodel functions; its decision 1 (a mesh of several element types: one object per type, or one object with blocks) is open and needed only from sub-step 8.

Maintainer 2026-12-08, decision 1: the new elements are built first as a single element, as ObjectSolidTetrahedron - one new item ObjectSolidElement for Hex8, Hex20, Wedge6, Wedge15 and Pyramid5, the type from the number of its nodes; slower than a mesh object, but needed anyway. ObjectSolidFEM stays with Tet4 and Tet10; a mesh of the other types is a set of ObjectSolidElement on the nodes of the mesh. An ObjectSolidFEM of several element types (the types per element in elementNodes, an array elementTypes, the integration points and the other fields per element; the interface and the C++ data) is sketched in FEMredesign.md (sub-step 10) and built later.

Closed 2026-12-11 (maintainer: close it) with its 17 sub-steps; the build of FEMredesign.md S7 (one ObjectSolidFEM of all seven types) is proposed as a step of its own.

#### **CLOSED_RG15.8.1** The folder src/Solids/ and the table of the element types: the kernel of the tetrahedra moved, its rules and tables keyed by the type, the results unchanged to the bit

solidElements.md section 2. SolidTetrahedronKernel.h and SolidObjects.h into src/Solids/ (SolidKernel.h, SolidElementTypes.h, SolidShapeFunctions.h, SolidIntegrationRules.h, SolidFaces.h), the includes and the definitions updated, the vcxproj entries; the tetrahedral test models and mini examples unchanged to the bit. M.

#3955. Done 2026-12-08: src/Solids/ with SolidKernel.h (namespace Solids, alias SolidTetrahedron), SolidElementTypes.h (Tet4, Tet10 filled), SolidShapeFunctions.h, SolidIntegrationRules.h (keyed by the number of nodes), SolidFaces.h, SolidObjects.h; all 538 test models and 130 mini examples unchanged to the bit. [log](exudynRevisionLog1.15.md#rg15-8-1)

#### **CLOSED_RG15.8.2** The sizes of 20 nodes and 27 points, the checks per type

solidElements.md section 2: maxNodes 20, maxCoordinates 60, maxPoints 27, maxFaceNodes 8, the local arrays from these constants; the consistency checks per type (columns, point counts, faces, orientation by the corners of the table). The tetrahedra unchanged to the bit, a Tet10 mesh timed before and after. S-M.

#3962. Done 2026-12-08: maxNodes 20, maxCoordinates 60, maxPoints 27, maxFaceNodes 8 from the table, the rules, shape functions and checks keyed by the type (a clear error for a type not built); the suite unchanged to the bit, a Tet10 mesh timed equal before and after. [log](exudynRevisionLog1.15.md#rg15-8-2)

#### **CLOSED_RG15.8.3** Hex8 as ObjectSolidElement: trilinear, 2x2x2 or 3x3x3 points, the quad faces in the table

The item ObjectSolidElement with Hex8 as its first type (decision 1). solidElements.md section 3; tests of section 6 (patch test, rigid rotation, Jacobians, pressure resultant, eigenfrequencies against the split of CreateExtrudedMesh and a fine reference). M.

#3963. Done 2026-12-08: ObjectSolidElement with Hex8 (C3D8 order, the faces S1..S6, 8 or 27 points, mass with 27), the single element shared with ObjectSolidTetrahedron in src/Solids/SolidSingleElement.h; solidElementHex8Test.py (patch test on distorted elements, rigid rotation, Jacobians, mass, the history refused, the bending eigenfrequency against Tet4 and Tet10); the tetrahedra unchanged to the bit. Pressure and convection on the quad faces go with RG15.10 and later. [log](exudynRevisionLog1.15.md#rg15-8-3)

#### **CLOSED_RG15.8.4** Hex20: serendipity, 27 or 8 points, the 8-node quad faces

solidElements.md section 3; tests as RG15.8.3. M.

#3965. Done 2026-12-09: Hex20 with 27 and 8 points; the patch test, the Jacobians and the mass exact to 1e-11, the cantilever frequency 0.014 % below TET10; solidElementHex20Test.py. [log](exudynRevisionLog1.15.md#rg15-8-4)

#### **CLOSED_RG15.8.5** Wedge6 and Wedge15: triangle times line, the triangle and quad faces

solidElements.md section 3; tests as RG15.8.3, against the Tet4 and Tet10 splits. M.

#3966. Done 2026-12-09: Wedge6 (2 or 6 points) and Wedge15 (9 or 18 points); the patch test and the mass exact to 1e-11; Wedge6 with 2 points has one spurious mode as a single element, none in a mesh; solidElementWedgeTest.py. [log](exudynRevisionLog1.15.md#rg15-8-5)

#### **CLOSED_RG15.8.6** Pyramid5: the collapsed hexahedron, the face numbering of C3D5 checked

solidElements.md section 3; tests as RG15.8.3, against the Tet4 split and Hex8. M.

#3967. Done 2026-12-09: Pyramid5 with 8 or 27 points; the patch test, also mixed with Hex8, and the mass exact to 1e-11; the outputs at the apex from the field of the points; solidElementPyramidTest.py. [log](exudynRevisionLog1.15.md#rg15-8-6)

#3970. Done 2026-12-09: the face numbering of C3D5 agrees with the Abaqus documentation, orientation included; the limitation of the description removed.

#### **CLOSED_RG15.8.7** What stays with the tetrahedra, and the outputs per type

solidElements.md section 4: plasticity, Maxwell history and the history output raise for the other types; PointFieldAt, the nodal strains and stresses and SolidMeshNodalOutputs per type. S.

#3975. Done 2026-12-09: the history materials and StrainPlasticLocal refused for every type, also at the integration points, with the type named; all outputs tested per type and rule; SolidMeshNodalOutputs for the seven types. [log](exudynRevisionLog1.15.md#rg15-8-7)

#### **CLOSED_RG15.8.8** The FEMmodel functions per type and the meshes of several types (decision 1)

#3984. Done 2026-12-09: element numbers of the mesh over all blocks and types, GetSolidElementsByType, GetSolidElements and GetSolidElementFaces per type, CreateSolidFEM with an ObjectSolidElement per element of the other types, ComputeMassAndStiffnessMatrices (enforceFullIntegration) and ComputePostProcessingModes for meshes of several types, the surface sets of the generators for every type; GetEmbeddedPoint and TieSurfaces left as RG15.8.13, RG15.8.14. [log](exudynRevisionLog1.15.md#rg15-8-8)

#3984. solidElements.md section 5: GetSolidElements, GetSolidElementFaces, TieSurfaces with quad faces, GetEmbeddedPoint, CreateSolidFEM, ComputeMassAndStiffnessMatrices, ComputePostProcessingModes, the surface sets of the generators. By decision 1, CreateSolidFEM adds an ObjectSolidElement per element of the other types (and an ObjectSolidFEM for the tetrahedra), so that the matrices and the modes come from ComputeLinearizedSystem as today. L.

#### **CLOSED_RG15.8.9** A mesh of mixed types from Abaqus or gmsh, and the documentation

#4035. solidElements.md section 6: a mesh of hexahedra, wedges and pyramids imported and computed against its all-Hex8 counterpart; the item descriptions, solidTetrahedra.md as solidElements of the internals, the theory section, revisions.md. M. Done 2026-12-10 (agent): a block of hexahedra with a slice of wedges and one of pyramids, written as Abaqus and gmsh files by testData/abaqus/makeMixedMeshes.py and imported, passes the patch test across the types and converges with h^2 as its all-Hex8 counterpart, with up to twice its error where the wedges' triangles are strained in plane (femMixedMeshImportTest.py); solidTetrahedra.md is the internals page of all solid elements (section 10; the rename to solidElements.md left to the maintainer), the item pages, FEM.md, FEMsolids.md and revisions.md. [log](exudynRevisionLog1.15.md#rg15-8-9)

#### **CLOSED_RG15.8.10** Sketch of an ObjectSolidFEM of several element types in FEMredesign.md

Maintainer 2026-12-08 (decision 1): the interface (the types per element: elementNodes of rows of different lengths or padded, an array elementTypes, the integration points per type, the initial stress, the pressure and convection faces and the data nodes per element) and the C++ data (offsets per element into the gradients and weights, the element loops on the type) of an ObjectSolidFEM with all seven types, so that markers and outputs span one imported mesh; written now, built later. S.

Done 2026-12-08: FEMredesign.md S7 (elementNodes padded with -1 and elementTypes, the integration points per type, the per-element offsets of the C++ data, the strides of today for a mesh of one type, the FEMmodel functions, the open points); work package S7 in section 7.

#### **CLOSED_RG15.8.11** reducedIntegration of the single solid elements

#3973. Done 2026-12-09: reducedIntegration of ObjectSolidElement (Hex20 2x2x2, Wedge6 1x2, Wedge15 3x2; refused for Hex8 and Pyramid5 and with numberOfIntegrationPoints); the full rule the default of every type, Wedge6 3x2. [log](exudynRevisionLog1.15.md#rg15-8-11)

#3973. Maintainer 2026-12-09: a flag reducedIntegration of ObjectSolidElement (and ObjectSolidTetrahedron where a reduced rule exists) chooses the reduced rule of the type (Hex20 2x2x2 as C3D20R, Wedge6 1x2, Hex8 with an hourglass control or not - decided in the step); the full rule the default for every type, as for Hex8 (maintainer 2026-12-09: Wedge6 with 3x2 points by default, no spurious mode; the tetrahedra are other objects and stay as they are); numberOfIntegrationPoints stays for the explicit choice. For ObjectSolidFEM the flag comes per element type with the meshes of several types (FEMredesign.md S7). M.

#### **CLOSED_RG15.8.12** enforceFullIntegration=False instead of reducedIntegration: the reduced rule by default where it is possible and useful

#3982. Done 2026-12-09: `enforceFullIntegration` of ObjectSolidElement replaces `reducedIntegration` (removed, never released); the default rule of Hex20 is 2x2x2 (C3D20R), of the others the full rule (Wedge6 and Wedge15 keep spurious modes of their reduced rules as single elements); the zero-energy modes counted per type and mesh in solidElements.md section 3. [log](exudynRevisionLog1.15.md#rg15-8-12)

#3982. Maintainer 2026-12-09: no common rule fits all types; enforceFullIntegration=True switches every type to its full rule.

#### **CLOSED_RG15.8.13** GetEmbeddedPoint for the hexahedra, wedges and pyramids

#3989. Done 2026-12-09: GetEmbeddedPoint for every type and mixed meshes, cUtilities.SolidShapeFunctions and SolidLocalPosition (Newton inverse map), femEmbeddedPointTypesTest.py. [log](exudynRevisionLog1.15.md#rg15-8-13)

#3989. Left over from RG15.8.8: the shape functions of SolidShapeFunctions.h in cUtilities, a Newton inverse map.

#### **CLOSED_RG15.8.14** TieSurfaces with quadrilateral master faces

#3990. Done 2026-12-09: TieSurfaces with the triangles and quadrilaterals of every type (cUtilities.SolidFaceShapeFunctions, SolidFaceClosestPoint), one tie per face size, tieSurfacesQuadTest.py; the node tie passes the patch test only for subdivided faces. [log](exudynRevisionLog1.15.md#rg15-8-14)

#3990. Left over from RG15.8.8.

#### **CLOSED_RG15.8.15** A warning for Hex20 elements with the reduced rule in a row one element thick in two directions

#3992. Done 2026-12-09: CreateSolidFEM and ComputeMassAndStiffnessMatrices warn (FEM.hex20SpuriousModes) about Hex20 elements with the reduced rule that have a face neighbour in fewer than two directions; criterion checked against the zero-energy modes of single elements, straight, distorted and L-shaped rows, a row on a block, blocks and plates. [log](exudynRevisionLog1.15.md#rg15-8-15)

#3992. Maintainer 2026-12-09: the default stays the reduced rule of Hex20, as Abaqus recommends C3D20R; where its spurious modes appear - a single element, a beam modelled by one row of elements - the user is told to set enforceFullIntegration=True. S.

#### **CLOSED_RG15.8.16** ObjectSolidFEM of several materials: materialNumbers, a material index per element, the nodal outputs per material domain

#4028. Done 2026-12-10: materialNumbers and elementMaterials, the material per element in all loops of ObjectSolidFEM, the nodal outputs averaged per material (also SolidMeshNodalOutputs, ComputePostProcessingModes); CreateSolidFEM one object for the materials per element set with their face colors; solidFEMMaterialsTest.py. [log](exudynRevisionLog1.15.md#rg15-8-16)

#4028. Maintainer 2026-12-10: while ObjectSolidFEM is new, materialNumber replaced without deprecation, so that one object, marker, load and output spans a body of several materials; the nodal stresses averaged per material domain; CreateSolidFEM one object per mesh. With RG15.7.27 (the color per material) and FEMredesign.md S7. M.

#### **CLOSED_RG15.8.17** bodies.deformationScaleFactor for ObjectSolidElement and ObjectSolidFEM

#4037. Found in RG15.8.9: the solid elements are drawn with the displacements at scale 1 whatever the factor. S. Done 2026-12-11 (agent): ObjectSolidElement and ObjectSolidTetrahedron draw their nodes at reference + deformationScaleFactor * displacement, the contour colors unscaled; ObjectSolidFEM already did as a superelement; solidDeformationScaleTest.py. [log](exudynRevisionLog1.15.md#rg15-8-17)

### **CLOSED_RG15.9** The chapter FEM of the manual: exudyn.FEM, its FEMmodel and the solid finite elements

#4002. Done 2026-12-09: the chapter Finite elements (FEM.md) with the pages FEMmodes.md and FEMsolids.md, moved from the theory chapter (theoryModal, theorySolids, theoryFEM), labels kept. [log](exudynRevisionLog1.15.md#rg15-9)

#4002. Maintainer 2026-12-08: exudyn.FEM gets a top-level chapter of the user manual, as Robotics has: the FEMmodel (meshes from the generators and the imports, the sets, merged meshes and ties, the exports), the matrices, the modes and the model order reduction (Hurty-Craig-Bampton, the reduced and the nonlinear bodies), and the finite elements of ObjectSolidTetrahedron and ObjectSolidFEM. The parts of the chapter Theory and formulations on these topics (theoryFEM.md, theorySolids.md, theoryModal.md) move into it, adapted and revised. The description stays general - an entry point for the user - and links to the items, the Python functions and the tutorials for the details. After RG15.7 and RG15.8, whose features it describes; M.

#### **CLOSED_RG15.9.1** The generated pages of exudyn.FEM per module, as robotics and analysis have

Maintainer 2026-12-08: the modules of exudyn.FEM are not visible in the generated documentation as those of exudyn.robotics and exudyn.analysis - one page FEM.md holds all of them. A page per module (FEM.mesh, FEM.importAbaqus, ...), the methods of the mixins as the methods of FEMmodel on the page of their module, FEM.md the package with FEMmodel and its own methods; the deprecated legacy module stays on a page of its own or out; the labels unchanged; the source links of the mixin methods with their file. S.

#3956. Done 2026-12-08: FEM.md with the package header, the list of the module pages and FEMmodel with the methods of FEMcore; a page per module with its functions, classes and the FEMmodel methods of its mixin; labels unchanged, source links with the file. [log](exudynRevisionLog1.15.md#rg15-9-1)

### **CLOSED_RG15.10** Surface pressure as a load: LoadSurfacePressure on surface markers instead of the pressure faces of the solid objects

Maintainer 2026-12-08: the pressure faces of ObjectSolidTetrahedron and ObjectSolidFEM (pressureFaces, pressures, followerPressure) become a load, so that pressure is an entity of its own, applied through markers to different objects as the other loads: a LoadSurfacePressure on a MarkerSuperElementSurface (ObjectSolidFEM, ObjectFFRF, ObjectFFRFreducedOrder, ObjectGenericODE2), with the pressure, a user function and the mode decided in the load: on the reference faces, on the faces turning with the floating frame, or follower (the deformed faces, with the follower stiffness). Single elements (ObjectSolidTetrahedron, ObjectSolidElement) get it through MarkerNodesSurface on their nodes. Tets and their pressure are new and rarely used: the parameters are removed without deprecation, noted in revisions.md. The convection faces stay in the objects for now. Approved 2026-12-08; M-L. Closed 2026-12-11 (maintainer: close it) with its five sub-steps; the later options of surfacePressure.md (the pressure as a function of the position, patches) are built when asked.

#### **CLOSED_RG15.10.1** Design note: the load, the markers, the three modes, the Jacobians

S.

Done 2026-12-09: docs/dev/design/surfacePressure.md. Decided by the maintainer 2026-12-09: pressureMode as the enum exu.PressureMode; no parameter patches for now - one marker per loaded region; the name MarkerNodesSurface; each object allows only its intended modes (BodyFixed refused without a floating frame).

#### **CLOSED_RG15.10.2** LoadSurfacePressure on ObjectSolidFEM, the three pressure tests moved to the load with results equal to round-off

M.

#3976. Done 2026-12-09: LoadSurfacePressure with PressureMode Reference/Follower on MarkerSuperElementSurface, the analytic follower stiffness, the FEM pressure tests on the load. [log](exudynRevisionLog1.15.md#rg15-10-2)

#### **CLOSED_RG15.10.3** ObjectFFRF and ObjectFFRFreducedOrder: the faces turning with the frame

#3986. Done 2026-12-09: BodyFixed on ObjectFFRF and ObjectFFRFreducedOrder, the frame part of the Jacobian by the numerical path of the loads; Reference and Follower refused there; loadSurfacePressureFFRFTest.py. [log](exudynRevisionLog1.15.md#rg15-10-3)

#3986. Maintainer 2026-12-09: the floating frame bodies take BodyFixed only - small deformation, no follower pressure, no Reference. M.

The description of LoadSurfacePressure says that a dynamic Follower pressure needs timeIntegration.computeLoadsJacobian (the warning is RG13.19).

#### **CLOSED_RG15.10.4** MarkerNodesSurface for single elements; the pressure parameters removed from the objects

S-M.

#3977. Done 2026-12-09: MarkerNodesSurface for LoadSurfacePressure on point nodes; the pressure parameters of ObjectSolidTetrahedron and ObjectSolidFEM removed, solidPressureTest on the marker. [log](exudynRevisionLog1.15.md#rg15-10-4)

#### **CLOSED_RG15.10.5** The quad faces of the elements of RG15.8

#3985. Done 2026-12-09: LoadSurfacePressure on the quadrilaterals of 4 and 8 nodes through MarkerNodesSurface and MarkerSuperElementSurface (2x2 and 3x3 Gauss points, the analytic follower stiffness), one face size per marker; FEMmodel.GetSolidElementFaceNodes for every type with nodesPerFace; the quads of MarkerSuperElementSurface are refused for the contacts. [log](exudynRevisionLog1.15.md#rg15-10-5)

#3985. S.

### **CLOSED_RG15.11** ObjectSolidFEM of several element types (FEMredesign.md S7)

#4061. Approved by the maintainer 2026-12-11: an evaluation first - the design S7 against the code of today (C++ data, FEMmodel functions, markers, loads, outputs, cost) - then the sub-steps. M-L. Evaluation done 2026-12-11: S7 as one object stays; nine decisions and six sub-steps proposed; #4062 and #4063 found. [log](exudynRevisionLog1.15.md#rg15-11) Maintainer 2026-12-11: the recommendations approved - (1) one object, in stages; (2) no elementTypes parameter, the type from the number of entries before the -1 padding; (3) the element order as given; (4) parallel tasks by cost (points x nodes^2), a single-type mesh keeps its tasks; (5) per-element offsets always, tetrahedral meshes bit-identical, at most 1 percent slower for Tet4/Tet10; (6) enforceFullIntegration for ObjectSolidFEM, a nonzero numberOfIntegrationPoints valid for every type or an error; (7) history materials for the tetrahedra only for now; (8) the heat equation for all types; (9) CreateSolidFEM adds no ObjectSolidElement, CreateSolidTetrahedraFromFEM renamed CreateSolidElementsFromFEM (unreleased, no alias). Each sub-step gets its issue when it starts.

All sub-steps closed 2026-12-13.

#### **CLOSED_RG15.11.1** ObjectSolidFEM of any one element type

#4068. enforceFullIntegration, the checks per type, CreateSolidFEM one ObjectSolidFEM for a mesh of one type. Approved 2026-12-11. S. Done 2026-12-11: ObjectSolidFEM takes any one of the seven element types (the type from the columns of elementNodes), enforceFullIntegration, the checks per type, history and heat refused for the non-tetrahedral types; CreateSolidFEM creates one ObjectSolidFEM for a mesh of one type; solidFEMElementTypesTest.py. [log](exudynRevisionLog1.15.md#rg15-11-1)

#### **CLOSED_RG15.11.2** Per-element node counts and offsets in ObjectSolidFEM

#4075. Tasks by cost, the timing gate of decision 5. M. Done 2026-12-12: ObjectSolidFEM takes a mesh of several types (rows of elementNodes padded with -1, the type from the node count), per-element offsets into the data of the points and elements, a single-type mesh by the strides of before (bit-identical), the parallel tasks by cost; the checks per element; solidFEMMixedMeshTest.py. Timing: the Jacobians within 1 percent, the residual of the linear Tet4/Tet10 meshes 3 percent slower, accepted by the maintainer 2026-12-12. [log](exudynRevisionLog1.15.md#rg15-11-2)

#### **CLOSED_RG15.11.3** The per-type data of ObjectSolidFEM

#4080. Initial stress and point outputs by the offsets, data nodes, convection faces per type, the heat equation for all types. S. Done 2026-12-12: the heat equation of ObjectSolidFEM for every element type and across the types (only the refusal removed; the loops were written per node count), CreateSolidFEM with initialTemperature for a mesh of any one type; the initial stress, the outputs, the data nodes and the convection faces per type confirmed on the layout of RG15.11.2; solidFEMMixedMeshDataTest.py (one object of seven types against one per type: identical; the conduction through bars of several types against the linear profile 4e-12). Single-type meshes bit-identical. Findings (not yet issues): the nodal history output of more than 6 components reads uninitialized memory (PointFieldAt); the reference-configuration point outputs throw with data nodes; SVK blocks diverge in implicit dynamics at large steps. [log](exudynRevisionLog1.15.md#rg15-11-3)

#### **CLOSED_RG15.11.4** One ObjectSolidFEM for a mixed mesh

#4086. CreateSolidFEM one object for the whole mesh, GetSolidElements(padded=True), CreateSolidElementsFromFEM; #4063 (the node numbers of the tetrahedral object of a mixed mesh) belongs here. M. From RG15.11.2: _SolidPointsPerElement in FEM/nonlinear.py takes the column count of elementNodes as the node count (history data and points of padded rows). Done 2026-12-12: CreateSolidFEM one ObjectSolidFEM for every mix (elementNodes of the new GetSolidElements(padded=True), the node numbers of the FEMmodel, #4063), CreateSolidElementsFromFEM (renamed, ObjectSolidElement for the other types), _SolidPointsPerElement from the count before the padding; new solidFEMMixedMeshCreateTest.py, no reference value changed. [log](exudynRevisionLog1.15.md#rg15-11-4)

#### **CLOSED_RG15.11.5** Tests and documentation of mixed meshes

With #4062 (the explicit solvers and the lumped-mass inverse per body with shared nodes). M. Done 2026-12-12: the explicit solvers refuse computeMassMatrixInversePerBody for bodies sharing a node (#4062, 63 percent wrong before); solidFEMMixedMeshSolversTest.py - mixed meshes as one ObjectSolidFEM against one per type with the static, implicit and explicit solvers; FEMsolids.md section on meshes of several types, S7 marked built. [log](exudynRevisionLog1.15.md#rg15-11-5)

##### **CLOSED_RG15.11.5.1** Shared coordinates fixed to the ground allowed with computeMassMatrixInversePerBody

#4111. Decided by the maintainer 2026-12-12: the check of #4062 skips the shared coordinates that are fixed to the ground. S. Done 2026-12-12: `computeMassMatrixInversePerBody` allows bodies that share coordinates eliminated by an active CoordinateConstraint to the ground (fixed or prescribed), as the solver sets these itself; a shared free coordinate is still refused; solidFEMMixedMeshSolversTest.py with two clamped blocks (#4111). [log](exudynRevisionLog1.15.md#rg15-11-5-1) [log](exudynRevisionLog1.15.md#rg15-11-5-1)

#### **CLOSED_RG15.11.6** History materials for the other element types (optional)

S-M.

Not done; closed 2026-12-13 by the maintainer as a known gap: a mesh of other element types for a history material is converted into tetrahedra (RG15.11.13).

#### **CLOSED_RG15.11.7** ObjectSolidFEM checks its triangle mesh also without a temperature node

#4070. Found in RG15.11.1. S. Done 2026-12-11: the triangle mesh and the face colors of ObjectSolidFEM are checked with and without the heat equation; femMeshDrawingTest.py refuses both. [log](exudynRevisionLog1.15.md#rg15-11-7)

#### **CLOSED_RG15.11.8** ObjectSolidFEM refuses activeElement

#4072. Found in RG15.11.1: ignored silently so far; refused until the per-element data of RG15.11.2 allow it. S. Done 2026-12-11: CreateSolidFEM refuses activeElement=False for an ObjectSolidFEM, which has no such parameter; docstring and item description say so; the refusals in femSolidElementTypesTest.py. [log](exudynRevisionLog1.15.md#rg15-11-8)

#### **CLOSED_RG15.11.9** The element storage of a mixed mesh: the -1 padding against blocks per type or a flat list with offsets

Maintainer 2026-12-12 at the merge of RG15.11.2: check the alternatives to the -1 padding and its memory before RG15.11.3 continues. First numbers (main session): the padding costs (columns - nodes) x 4 bytes per element (Tet10 in a Hex20 mesh 40 B, Tet4 in a Hex8 mesh 16 B; the largest, Tet4 in a Hex20 mesh, 64 B - not a conforming mesh, but possible for separate parts in one object; in the numpy matrix of the dict 8 B per entry if int64), against the data of the element 1 to 2 kB (gradients, weights, nodal mass; Tet10 1.8 kB, Tet4 0.2 kB) and with constantStiffness 7 kB (Tet10); the per-element ElementLayout of a mixed mesh costs 48 B per element, more than the padding. Options: (a) the padding (one numpy matrix, as now); (b) one block per type (elementNodes a list of matrices or one parameter per type): no padding, no per-element layout, the stride path per block - the 3 percent of RG15.11.2 likely back - but a new parameter form of the dict interface; (c) one flat list and the starts of the elements. To decide with the maintainer, with a measurement of (b) against (a). S. Decided 2026-12-12 by the maintainer: (a), the padding stays - the overhead and the speed are acceptable and the data structure stays simpler; a mix of many types is unlikely, Hex8 with Tet4 differs little, and the data of a Tet10 are large anyway. No further investigation.

#### **CLOSED_RG15.11.10** The HistoryLocal output of solids fits only 6 history variables

#4084. Found in RG15.11.3: PointFieldAt fits 6 components (the Voigt stress), the HistoryLocal output passes the history with its stride (7 for J2, more for Maxwell), the further components are not initialized. Approved by the maintainer 2026-12-12. S. Done 2026-12-12: PointFieldAt takes the number of components (template on the bound of the buffers, the Voigt calls bit-identical); HistoryLocal of ObjectSolidFEM and ObjectSolidTetrahedron gives all history variables; checked in materialSolidUserHistoryTest.py (TET4) and solidPlasticStrainNodesTest.py (TET10 and the view). [log](exudynRevisionLog1.15.md#rg15-11-10)

#### **CLOSED_RG15.11.11** The point outputs of ObjectSolidFEM in the reference configuration with data nodes

#4085. Found in RG15.11.3: the outputs at the integration points in ConfigurationType.Reference throw with data nodes, so InitialStressFromFunction fails on a mesh of a history material. Approved by the maintainer 2026-12-12; the divergence of SVK blocks in implicit dynamics at steps of 5 ms and more, also found there, is expected. S-M. Done 2026-12-12: the history of the data nodes in the reference configuration is that of the initial configuration, so the points of ObjectSolidFEM and ObjectSolidTetrahedron and InitialStressFromFunction work on a mesh of a history material; solidInitialStressTest.py (#4085). [log](exudynRevisionLog1.15.md#rg15-11-11)

##### **CLOSED_RG15.11.11.1** Zero history in the reference configuration

#4110. Decided by the maintainer 2026-12-12: the reference configuration is the undeformed state with zero history of the data nodes, not that of the initial configuration; no flag, the initial coordinates unchanged; contacts and connectors not affected. S. Done 2026-12-12: the reference configuration of ObjectSolidFEM and ObjectSolidTetrahedron with data nodes is the undeformed state with zero history, the initial history only in the initial configuration, also for InitialStressFromFunction; solidInitialStressTest.py with a nonzero initial history (#4110). [log](exudynRevisionLog1.15.md#rg15-11-11-1) [log](exudynRevisionLog1.15.md#rg15-11-11-1)

#### **CLOSED_RG15.11.12** LoadSurfacePressure on an ObjectSolidFEM with data nodes

#4088. Found in RG15.11.4: CMarkerSuperElementSurface::GetSurfaceODE2Coordinates loops over all nodes of the object, the data nodes included, so a LoadSurfacePressure on a MarkerSuperElementSurface of an ObjectSolidFEM of a history material fails at the first solve with an internal error. S. Done 2026-12-12: the surface and curve markers of superelements take only the nodes with ODE2 coordinates; the pressure on a mesh of J2 plasticity and of the heat equation in solidFEMPressureTest.py (#4088). [log](exudynRevisionLog1.15.md#rg15-11-12)

#### **CLOSED_RG15.11.13** A mesh of hexahedra, wedges and pyramids converted into tetrahedra (#4168)

#4168. Maintainer 2026-12-13: the recommended way to use a history material with a mesh of other element types; gmsh and netgen re-mesh a geometry but do not split an existing mesh. S-M. Done 2026-12-13: `FEMmodel.ConvertToTetrahedra()`, the cones from the corner of the smallest node number with the quadrilaterals split by the same rule (conforming), the centroid for strongly distorted elements, Tet10 mid nodes by the shape functions, sets and materials kept; femConvertToTetrahedraTest.py. [log](exudynRevisionLog1.15.md#rg15-11-13)

## **CLOSED_RG16** FFRFnonlinear: the reduced FFRF data from the tetrahedra, speed-dependent stiffening, the geometric nonlinearity of the reduced body

Nonlinear reduced FFRF bodies and rotors (docs/dev/design/FEMredesign.md, tiers 3 and 4): the reduced FFRF data from Exudyn's own tetrahedra (now in tier 1 and R0/R1), speed-dependent stiffening (R), the geometric nonlinearity of the reduced body (N); its open decisions (section 8, P5-P11) first.

Closed 2026-12-14: the reduced FFRF data from Exudyn's own elements by the C++ MeshEvaluator (RG16.15, the tangent at a prestressed state, the projected element forces); the stiffening of rotating reduced bodies by geometric stiffening matrices or the parametric stiffening fitted over the speed, with the reduced Campbell diagram and the rotors of Holzinger et al. against the full mesh (RG16.16, internals/reducedStiffening.md); the geometric nonlinearity of reduced bodies by a basis enriched with modal derivatives and nonlinear snapshots and the whole elastic force hyper-reduced by ECSW in ObjectReducedSolidForces, BestFit interfaces to 3.5 rad (RG16.17, internals/reducedNonlinear.md); what is open stays in FEMredesign.md sections 5 and 6. [log](exudynRevisionLog1.15.md#rg16-closed)

### **CLOSED_RG16.14** The open decisions of docs/dev/design/FEMredesign.md (section 8, P5-P11) taken by the maintainer

The item of the nonlinear reduced force, the frame, the linear part, the accelerations in the geometric stiffening, the materials, the names; the work packages of section 6 follow from them. Maintainer 2026-12-07: P6, P7, P8, P9 and P11 as recommended (the item of the force a separate object, ObjectReducedSolidForces), P10 with SVK and the hyperelastic laws, no history materials planned now; P5 as recommended (a function of its own for the free-interface modes, inertia relief first). All decisions taken.

### **CLOSED_RG16.15** Part A: the reduced FFRF data from Exudyn's own tetrahedra

FEMredesign.md: A1 is R1, A2 is L8, A3 is L3, A4 is S2, A5 is R0 (the former work packages A1-A5). Done elsewhere: L8 by RG15.7.8 and RG15.7.22 (PARDISO in FEM/linearAlgebra.py), L3 by RG15.7.5, S2 by RG15.7.10. Open: R0 and R1, as the sub-steps below; by P16 the tangent comes from the temporary system of ComputeMassAndStiffnessMatrices for tier 3, the C++ evaluator with tier 4. Sub-steps added 2026-12-10 from FEMredesign.md sections 5 and 7; each gets its issue when it starts.

Closed 2026-12-13 with the cleanup review of RG16.16. [log](exudynRevisionLog1.15.md#rg16-16-closed)

#### **CLOSED_RG16.15.1** The tangent and the geometric stiffness of a mesh from the temporary system of ComputeMassAndStiffnessMatrices, all element types

R0 prototype (FEMredesign.md 5.2, P16): the tangent at a displacement with linearKinematics=False and K_G of the stress of a displacement by the central difference of the tangent, as private functions of FEMmodel for R1 and R3; test against finite differences and the system Jacobian. Built with RG16.16.5 where R3 needs it. S-M. 2026-12-10: the private functions built with RG16.16.5 (_TemporarySolidSystem, _TangentStiffness, _GeometricStiffness), checked through R3 only; #4031. Done 2026-12-10: test_femTangentStiffness.py, all seven element types against finite differences, the numerical system Jacobian and the closed forms of linear fields. [log](exudynRevisionLog1.15.md#rg16-15-1)

#### **CLOSED_RG16.15.2** ComputeMassAndStiffnessMatrices(prestressState=...): the tangent at a prestressed state

#4036. R1, on RG16.15.1; tests: the tangent at a static state against the system Jacobian, the frequencies of a prestressed plate. S. Done 2026-12-10 (agent): prestressState, the displacements of the mesh nodes (n x 3 or 3n), gives the tangent of the nonlinear temporary system at that state, stored as stiffnessMatrix (no load case solved inside: the static solve is the user's model); femPrestressedStiffnessTest.py: the tangent of TET10 and HEX20 cantilevers at a static state equal to the system Jacobian (1e-15), the plate frequency raised by membrane tension within 0.4 percent of N k^2/(rho h). [log](exudynRevisionLog1.15.md#rg16-15-2)

#### **CLOSED_RG16.15.3** MeshEvaluator in C++: internal forces, tangent, its directional derivative, the geometric stiffness of a given stress, the projected element forces, the strain energy

#4052. R0 in C++ (FEMredesign.md R0, P16) for the types of ObjectSolidFEM and ObjectSolidElement; the enabler of tier 4 (RG16.17: modal derivatives, ECSW training, SVK tensors), after RG16.17.1. M. Done 2026-12-11 (agent, before RG16.17.1 as the maintainer asked): exudyn.FEM.nonlinear.MeshEvaluator on exudyn.cUtilities.SolidMeshEvaluator (C++, colored parallel assembly), all seven types: forces, tangent, its directional derivative, K_G of given point stresses, projected element forces, strain energy; femMeshEvaluatorTest.py; the tangent 15-20 times faster than the temporary system. [log](exudynRevisionLog1.15.md#rg16-15-3)

#### **CLOSED_RG16.15.4** The tangent and the geometric stiffness of tier 3 by the MeshEvaluator

#4055. Found in RG16.15.3: equal to round-off and about 15 times faster; the geometric stiffness of a given stress as a helper of SolidKernel.h shared with ElementForces. S. Done 2026-12-11: ComputeMassAndStiffnessMatrices(prestressState), ComputeGeometricStiffeningMatrices and ComputeParametricStiffeningMatrices take their tangents, derivatives and Newton forces from MeshEvaluator (same results to round-off, geometric stiffening 6 to 10 times faster); AddGeometricStiffness shared in SolidKernel.h; the temporary system only for the mass matrix. [log](exudynRevisionLog1.15.md#rg16-15-4)

#### **CLOSED_RG16.15.5** _TemporarySolidSystem: meanDilatation, and an element in several element sets

#4056. Found in RG16.15.3. S. Done 2026-12-11: ComputeMassAndStiffnessMatrices computes the matrices of one CreateSolidFEM of the stored materials (an element in several sets has the material of the last and is counted once, as in MeshEvaluator; an element of no set refused), meanDilatation for the tangent of prestressState; _TemporarySolidSystem removed. [log](exudynRevisionLog1.15.md#rg16-15-5)

### **CLOSED_RG16.16** Part B: speed-dependent stiffening of rotors by geometric stiffening matrices

FEMredesign.md section 5, work packages R0-R6.

Found 2026-12-10 (#4021): the reduced rotor of RG16.16.1 in steady motion has 1/50 of the centrifugal stress of the disk of the full mesh; R3 needed for the stresses as well.

Closed 2026-12-13 with its cleanup review (sub-agent, with RG16.15): FEMredesign.md sections 5 and 7 say what is built, dead and commented-out code of ObjectFFRFreducedOrder and its interface removed, no result moved; raised #4162-#4165 (RG1.9.30-33). [log](exudynRevisionLog1.15.md#rg16-16-closed)

#### **CLOSED_RG16.16.1** The linear reduced rotor of CreateRotorMesh on bearings: Campbell diagram and critical speeds against the full mesh

#4008. Done 2026-12-10: ffrfRotorCampbellTest.py - the reduced rotor (frame turning, held otherwise; RBE3 seats, frame none) on spring bearings against the full mesh in the rotating frame to 1.1e-3 and the critical speed to 2e-5; the frequencies are those of the rotating frame, mapped by the circumferential harmonic; against a Timoshenko beam the whirl falls with the speed (backward conical -26% at 1500 rad/s), as the linear kinematics lack the centrifugal moment on a tilted section (the stress stiffening); the umbrella mode of the thin disk stays constant (Southwell S = 1.0 expected); the baseline of R4 tests 3 and 4. [log](exudynRevisionLog1.15.md#rg16-16-1)

#4008. Maintainer 2026-12-10: the FFRF rotor test on CreateRotorMesh; the rotor features for FFRF (R0-R4) may follow. The baseline of R4 (tests 3 and 4): the reduced FFRF rotor without geometric stiffening. S-M.

#### **CLOSED_RG16.16.2** The Campbell diagram of a reduced rotor spinning with its frame, mapped to the fixed frame by the circumferential harmonic Maintainer 2026-12-11: the names rotatingFrameBody and 'harmonics' kept.

#4009. Found in RG16.16.1; the basis of R5 and of an example of the reduced rotor. S-M. Done 2026-12-11: `ComputeCampbellDiagram(rotatingFrameBody=...)` maps the modes of a reduced body turning with its frame to the fixed frame by the circumferential harmonics of its mesh, through the classification and mapping shared with `FEMmodel.ComputeCampbellDiagram`; ffrfRotorCampbellTest.py uses it, result unchanged. [log](exudynRevisionLog1.15.md#rg16-16-2)

#### **CLOSED_RG16.16.3** ComputeCampbellDiagramFromMatrices: the sparse path by the n x n factorization of the quadratic pencil

#4010. Found in RG16.16.1. S. Done 2026-12-11: the sparse path of `ComputeCampbellDiagramFromMatrices` by shift-invert with one n x n sparse LU of the quadratic pencil per speed and ncv = 2k + 20: 0.1 s per speed for 2535 coordinates (1.8 s before, dense 23 s), the eigenvalues equal to the dense ones to 1e-11. [log](exudynRevisionLog1.15.md#rg16-16-3)

#### **CLOSED_RG16.16.4** FEMmodel.ComputeCampbellDiagram: the fixed-frame and the corotational options made consistent for 3D solids

#4011. Done 2026-12-10: both options solve the turning frame with the spin softening; the default maps each mode to the fixed frame by its circumferential harmonic (GetCircumferentialHarmonics, from ffrfRotorCampbellTest), useCorotationalFrame=True the turning frame; ComputeCampbellDiagramFromMatrices(speedSquaredStiffnessMatrix). [log](exudynRevisionLog1.15.md#rg16-16-4)

#4011. Found in RG16.16.1: the free translation whirls with the speed, the spin softening is missing. S.

#### **CLOSED_RG16.16.5** Geometric stiffening matrices: GetInertiaLoadVectors and ComputeGeometricStiffeningMatrices

#4029. Done 2026-12-10: exudyn.FEM.stiffening; the HCB basis keeps its frame and interface nodes; modeBasis a property that clears geometricStiffening; femGeometricStiffeningTest.py (blade Southwell against Euler-Bernoulli and the full mesh, rotor umbrella mode +3.1 percent at 1500 rad/s). [log](exudynRevisionLog1.15.md#rg16-16-5)

#4029. R3 (FEMredesign.md R3, P12-P14, P16): the unit loads of the omega_i omega_j, the static responses with the support of P14, K_G by the temporary system (RG16.15.1), projected and stored in fem.geometricStiffening, the part outside the basis reported; the centrifugal shapes in the basis by ComputeInertiaReliefModes. Tests: against the prestressed full mesh; the disk stress of the reduced rotor of RG16.16.1 with the centrifugal shapes (#4021). M.

#### **CLOSED_RG16.16.6** The stiffening in the reduced body as a prototype through forceUserFunction, in the tests

R4 prototype (with a function for the static load responses of a clamped support, found in RG16.16.5): the spin-up beam of Kane, Ryan and Banerjee against ObjectBeamGeometricallyExact and the full mesh, the rotating blade (Southwell), the rotor of RG16.16.1 with stiffening (the backward conical whirl towards the beam, the umbrella mode rising) - R4 tests 1-3 before the C++. M. #4032. Done 2026-12-10: FEMmodel.ComputeStaticResponseModes (shared with ComputeGeometricStiffeningMatrices and CheckStaticResponse); ffrfGeometricStiffeningTest.py: the spin-up beam within 1.3 percent of ObjectBeamGeometricallyExact2D (linear diverges), the rotating beam within 0.3 percent of Hodges and Rutkowski, the rotor umbrella +2.8 and backward conical whirl +16 percent at 1500 rad/s. The full mesh of the spin-up beam needs the frame loads of RG16.16.9 and moves to RG16.16.7. [log](exudynRevisionLog1.15.md#rg16-16-6)

#### **CLOSED_RG16.16.7** geometricStiffnessMatrices of ObjectFFRFreducedOrder: the 6m x m blocks of the omega_i omega_j, the analytic Jacobian, CreateFFRFReducedOrderObject(geometricStiffening=True)

#4034. R4 in C++ (P6, P9, P15, P18): empty reproduces the present object exactly (test 4); the basis independence of test 5 (frame none against the mean-axis frame); the three examples of Holzinger et al.; the spin-up beam of ffrfGeometricStiffeningTest.py against the full ObjectSolidFEM once RG16.16.9 gives it the frame loads. M-L. Done 2026-12-10 (agent): geometricStiffnessMatrices (6m x m) of ObjectFFRFreducedOrder with its analytic Jacobian, geometricStiffening=True of CreateFFRFReducedOrderObject and AddObjectFFRFreducedOrder; the prototype reproduced to 1e-12, zero matrices bit by bit, the basis independence 2.6 percent (15 percent without stiffening). The examples of Holzinger et al. and the spin-up against the full mesh moved to RG16.16.13. [log](exudynRevisionLog1.15.md#rg16-16-7)

#### **CLOSED_RG16.16.8** The reduced Campbell diagram with stiffening: ComputeCampbellDiagram(reduced=True, geometricStiffening=True)

#4044. R5, after RG16.16.2 and RG16.16.5: the dense 2m eigenproblem per speed, TrackModes; against the full-mesh diagram and the prestressed full mesh. S. Done 2026-12-11 (agent): the dense 2m problem on modeBasis with the omega_axis^2 block of the stiffening; against the full mesh 2e-4, against the prestressed full mesh 1e-4 in the bending modes and 2.6e-3 in the nutation at 1500 rad/s, against the linearized object 4e-10 (femReducedCampbellTest.py). [log](exudynRevisionLog1.15.md#rg16-16-8)

#### **CLOSED_RG16.16.9** Euler and Coriolis loads of a moving frame in ObjectSolidFEM

#4033. R2: the body forces of the frame acceleration, angular acceleration and angular velocity with Coriolis, with their Jacobians; test a rotating thin disk against the analytic stress, the Southwell relation; the full-order rotating reference of R5 and R6. S-M. Done 2026-12-10 (agent): DistributedLoadType.FrameMotion of LoadDistributed - acceleration of a frame point, Euler, centrifugal and Coriolis force with analytic position and velocity Jacobians, for every body that integrates a field; thin disk against the plane-stress solution (0.4 percent hoop), Southwell coefficient against Hodges and Rutkowski (0.9 percent), gyroscopic eigenvalues, spin-up of the full mesh against the geometrically exact beam (3.9 percent, 1.8 percent refined); solidFEMFrameMotionTest.py. [log](exudynRevisionLog1.15.md#rg16-16-9)

#### **CLOSED_RG16.16.10** Prestressed and parametric reduced models of large prestress

#4053. R6, after RG16.15.2, RG16.16.5 and RG16.16.9: the nonlinear centrifugal solutions per speed, the tangents without spin softening, a global basis by SVD, the fit K(Omega) = K0 + Omega^2 K1 + Omega^4 K2; the secant of Holzinger et al. as one speed. M. Done 2026-12-11 (agent): FEMmodel.ComputeParametricStiffeningMatrices (static states, tangents, global basis of the speeds, the fit, the secant for one speed) and ComputeCampbellDiagram(parametricStiffening=True), femParametricStiffeningTest.py (soft blade: 2e-4 to 6e-4 against the full mesh where R3 is up to 17.6 percent off); the object part is RG16.16.19. [log](exudynRevisionLog1.15.md#rg16-16-10)

#### **CLOSED_RG16.16.11** ObjectFFRFreducedOrder: the dG/dt theta_t terms of Tait-Bryan angles in the quadratic velocity vector and its Jacobian

#4039. Found in RG16.16.7: a frame of Tait-Bryan angles that tilts while it spins moves wrongly (0.25 m after 0.02 s in a stiff free rotor). S-M. Done 2026-12-11 (agent): the terms in the vector and the analytic Jacobian; the tilting rotor on Tait-Bryan angles 4e-5 m from the rigid body (before 0.25 m), as Euler parameters and the user functions. [log](exudynRevisionLog1.15.md#rg16-16-11)

#### **CLOSED_RG16.16.12** A free reduced rotor with Euler parameters and spectralRadius 1

#4040. Found in RG16.16.7. S. Closed 2026-12-11 as expected (the maintainer): the constraint of Euler parameters is an index 3 constraint, generalized-alpha needs spectralRadius < 1, TrapezoidalGGL integrates it undamped (checked on a free spinning body); said in solver.md, #4040 closed.

#### **CLOSED_RG16.16.13** The examples of Holzinger et al. and the spin-up of the reduced body against the full mesh

#4041. From RG16.16.7: the examples need the data of the paper from the maintainer; the spin-up with geometricStiffnessMatrices against ObjectSolidFEM with LoadDistributed FrameMotion on the same mesh. M. Spin-up part done 2026-12-11 (agent): ffrfSpinUpSolidTest.py, the reduced body against the full mesh 0.48 percent, against ObjectBeamGeometricallyExact2D 3.5 percent; open for the examples of Holzinger et al. (the maintainer looks for the data). [log](exudynRevisionLog1.15.md#rg16-16-13) Maintainer 2026-12-11: the paper is in tmp/FEM-FFRF-revision (2025 Holzinger, Zwoelfer, Trainotti); replicate its examples and curves without the data (the meshes may differ slightly) - what matters is the agreement of the full FE and the reduced FFRF models; the three models become examples, the simpler rotor also a test model. Done 2026-12-11: the two-disk, thick-disk and bladed rotors of the paper as examples with meshes of Exudyn (ffrfRotorWithDisks.py, ffrfBladedRotor.py) and the test ffrfRotorTwoDisksTest.py; the stiffened reduced bodies follow the full mesh (critical speed 930 Hz against the paper's 937 Hz, conventional 900 Hz against 901 Hz); the full mesh of the disk rotors does not converge in time integration in the turning frame (finding). [log](exudynRevisionLog1.15.md#rg16-16-13b)

#### **CLOSED_RG16.16.14** ObjectFFRF: the dG/dt theta_t terms of Tait-Bryan angles, or such a frame node refused

#4045. Found in RG16.16.11: the full-mesh object has the gap fixed in ObjectFFRFreducedOrder; its interface supports Euler parameters only, so it concerns a frame node added by hand. S. Done 2026-12-11: ObjectFFRF on Tait-Bryan angles has the dG/dt theta_t terms in its quadratic velocity vector and analytic Jacobian; the tilting free rotor (115 nodes) 1.5e-5 m from the rigid body (before 0.18 m), as Euler parameters; new objectFFRFtaitBryanTest.py. [log](exudynRevisionLog1.15.md#rg16-16-14)

#### **CLOSED_RG16.16.15** The Hurty-Craig-Bampton basis of a coarse free rotor: no convergence with the number of modes

#4047. Found in RG16.16.8: 3 percent stiff in the free conical mode at standstill with 8, 12 and 16 modes on the coarse rotor, 2.5e-3 on the finer mesh. S-M. Done 2026-12-11: no defect of the basis - the probe of RG16.16.8 used the default RBE2, whose rigid seats the basis converges to (666.63 Hz of the mesh with rigid seats, 2.8 percent; RBE3 converges to the free mesh, 3e-6 with 64 modes); documented in ComputeHurtyCraigBamptonModes and FEMmodes.md, checked in femReducedCampbellTest.py (5). [log](exudynRevisionLog1.15.md#rg16-16-15)

#### **CLOSED_RG16.16.16** ffrfGeometricStiffeningTest.py (5): the Jacobian compared after the steps, not at the initial state

#4048. Found in RG16.16.14: InitializeSolver starts from the initial state. S. Done 2026-12-11: the state after the steps as initial state; the blocks that were 0 at the initial state are compared now (up to 3.5e-6). [log](exudynRevisionLog1.15.md#rg16-16-16)

#### **CLOSED_RG16.16.17** The reduced Campbell diagram without the rigid motions of round-off at standstill

#4049. Found in RG16.16.15: about 0.002 Hz, depending on the round-off of the basis. S. Done 2026-12-11: the zeros of the rigid motions left out at the nodal frequency of the mesh, whose round-off the reduced matrices carry; checked in femReducedCampbellTest.py (5). [log](exudynRevisionLog1.15.md#rg16-16-17)

#### **CLOSED_RG16.16.18** The ObjectFFRF description for Tait-Bryan angles; the copied docstring in ngsolveInterface.py

#4051. Found in RG16.16.14. S. Done 2026-12-11: the coordinates of Tait-Bryan angles in the description, the docstring of the material class. [log](exudynRevisionLog1.15.md#rg16-16-18)

#### **CLOSED_RG16.16.19** ObjectFFRFreducedOrder with the speed polynomial of ComputeParametricStiffeningMatrices

#4054. Found in RG16.16.10, prototyped by a forceUserFunction there. Decision of the maintainer: the storage (a new parameter of K1, K2 and the body axis, more rows of geometricStiffnessMatrices, or a user function), the speed of a general angular velocity (omega_axis^2, or the R3 blocks for the tilt rates plus the axis part), the static offset (an affine force f0 + K(Omega)(q - q0(Omega)); K(Omega) q gives the steady stretch 4.4 percent low). Recommended by the agent: the parameter or the rows with omega_axis^2, and the affine offset. S-M. Maintainer 2026-12-11: new parameters - a list of n reduced matrices K_k of p = (omega_axis/Omega_ref)^2 (any degree, default 2), the offset vectors f_k, Omega_ref and the body axis; ComputeParametricStiffeningMatrices with a degree argument; first the experiment of degree 3 against degree 2 on the soft blade. The speed is the spin about the body axis; tested with unbalanced rotors (a disk rotor and a bladed rotor, axis z) tilted by alpha (e.g. 30 degrees) about x and beta about y, rotating about the tilted axis, against the same rotor along z. The static offset added. The names ComputeParametricStiffeningMatrices, fem.parametricStiffening and parametricStiffening=True kept; the manual describes the effects of geometric and parametric stiffening in detail, cross-referenced with the Python functions. Part 1 done 2026-12-11: ComputeParametricStiffeningMatrices(degree=2) with p = (Omega/Omega_ref)^2, Omega_ref the largest speed, 'matrices' (d+1) x m x m, the static offset 'offsets' f_k (Kbar(p) q - f(p) the elastic force at the static state), 'referenceSpeed', 'degree', 'reducedStaticStates', 'offsetFitError'; the experiment on the blade (alpha 0.02, 0.2, 0.45, degrees 1-4): no over-fitting, degree 3 through three speeds 4-10 times closer than degree 2 at and between the speeds and beyond, condition 33; the default degree 3, decided by the maintainer and set 2026-12-11 (femParametricStiffeningTest passes degree=2 where it compares, its result unchanged). [log](exudynRevisionLog1.15.md#rg16-16-19) Done 2026-12-11: part 2, the parameters parametricStiffnessMatrices, parametricStiffnessOffsets, parametricStiffnessReferenceSpeed and parametricStiffnessAxis of ObjectFFRFreducedOrder (the spin about the body axis, the static offset, the analytic Jacobian), parametricStiffening=True of CreateFFRFReducedOrderObject and AddObjectFFRFreducedOrder, femParametricStiffeningTest (5) on the parameters (result unchanged), ffrfParametricStiffeningRotorTest.py (unbalanced disk and bladed rotors tilted against the rotors along z to 3e-12), the manual section *The stiffening of rotating bodies*. [log](exudynRevisionLog1.15.md#rg16-16-19b)

#### **CLOSED_RG16.16.20** ObjectFFRFreducedOrder refuses geometric and parametric stiffening together

#4071. Found in RG16.16.19. S. Done 2026-12-11: Assemble refuses geometricStiffnessMatrices with parametricStiffnessMatrices; the refusal in ffrfParametricStiffeningRotorTest.py. [log](exudynRevisionLog1.15.md#rg16-16-20)

#### **CLOSED_RG16.16.21** ObjectFFRFreducedOrderInterface saves and loads the stiffening

#4073. Found in RG16.16.19. S. Done 2026-12-11: SaveToFile and LoadFromFile of ObjectFFRFreducedOrderInterface keep the geometric and the parametric stiffening; old files load without; tested in femParametricStiffeningTest.py for NPZ, PKL and HDF5. [log](exudynRevisionLog1.15.md#rg16-16-21)

#### **CLOSED_RG16.16.22** The full mesh with LoadDistributed FrameMotion diverges in time integration in the turning frame

#4076. Found in RG16.16.13: the disk rotors of ffrfRotorWithDisks.py; the static solution is right. M. Maintainer 2026-12-12: the Eulerian-like approach of FrameMotion is useful for the linearized solutions, the steady state and the stress stiffening, but likely fails in transient simulation (the nonlinear rotations, small errors accumulating); the maintainer checks FrameMotion first, a second try is fine. The transient reference of the full mesh is the direct simulation of the rotating ObjectSolidFEM in the fixed frame - stable, but slow (hence Holzinger's coarse mesh); the co-rotated Jacobian of RG13.15 may speed it up later. The bladed rotor of ffrfBladedRotor.py (now an ObjectGenericODE2 of the inertia forces in the turning frame) goes the same way. Done 2026-12-13: not FrameMotion but the model - the angle held by a single node fixed in the turning frame makes the rotor anisotropic and unstable above the rigid-body criticals (Re +40/s at the static equilibrium); held by two opposite nodes the full mesh in the turning frame follows the fixed-frame mesh in time (O(h^2), 0.44 percent at h = 5e-5); solidFEMRotorTurningFrameTest.py, both rotor examples fixed, ffrfRotorWithDisks.py shows the full mesh in the time histories. [log](exudynRevisionLog1.15.md#rg16-16-22)

#### **CLOSED_RG16.16.23** The rotor examples with the original data of Holzinger et al.: meshes, parameters and the Ansys references

Maintainer 2026-12-12: the scripts and data of the paper are in tmp/HolzingerRotorPaper (rotorDynamicAnalysis_V1.py; Exudyn 1.14.6, rerun with a newer version; the maintainer keeps the original zip). Check the parameters of ffrfRotorWithDisks.py and ffrfBladedRotor.py against them and the results against the Ansys references; the small mesh of the ASME two-disk rotor (Ansys text export) as test data in TestModels/testData, also a test of the Ansys import; larger meshes below 10 MB (the bladed rotor) in CommonData_git/data/Exudyn/FEM. #4078. Test models below 0.5 s; an example that takes long starts the renderer right away and runs with verboseMode=1, so that one sees its progress. M. Maintainer 2026-12-12 on the questions of the analysis (ClaudeTemp_nosync/holzingerAnalysis.md): the data and values of tmp/HolzingerRotorPaper are the reference (results newer than the paper, but consistent with it; examples, tests and docs say that the comparison is computed with a newer Exudyn on the original files); (1) the bladed shaft length 0.0935 m of the mesh (the paper's 0.935 m a typo); (2) the mass of the given mesh (the paper's 0.788 kg likely a typo); (3) the bladed rotor with 20 modes in total (6 static + 14 eigen) and with nEigenModes = 20 both compared; (4) the modes of the thick-disk rotor as in the file; (5) the Ansys material of the two-disk rotor: a scaling of E as recommended, to match the main modes; (6) the 4 points of the Ansys magnification of Fig. 9 are what there is; (7) ansysDIYCampbellCSV.csv not needed; (8) the mode-sign dependence: a deterministic sign in ComputeEigenmodes (RG16.16.23.1), the comparison is worth doing anyway; (9) the examples aligned with the scripts (bearings, unbalance at +x, the fixed/floating bearings of the thick-disk rotor, its omega_0 166.7 Hz); (10) the paper's own results are not available and not needed; (11) the ASME mesh into TestModels/testData, the other models one mesh each in CommonData_git/data/Exudyn/FEM/rotors, read by the examples. Done 2026-12-12: the rotor examples on the paper's Ansys meshes with the scripts' setup, Hex20 where Exudyn's Hex8 lock in bending, E scaled to the main modes, the ASME mesh in testData with ansysTextMeshRotorTest.py, the other meshes in CommonData (fallback to the built mesh without it); results within a few percent of Ansys and of the scripts; bladed with 20 and 26 modes within 0.1 percent. Open: the E factors (two disks 1.0007 to bending instead of 1.038 to torsion; blades 1.1213); random mode signs moved the scripts' results by up to 5.7 percent - #4083. [log](exudynRevisionLog1.15.md#rg16-16-23)

##### **CLOSED_RG16.16.23.1** ComputeEigenmodes returns the modes with a deterministic sign

#4079. Maintainer 2026-12-12 (question 8 of RG16.16.23): important - the sign of each mode is arbitrary in the eigensolvers, and the reduced data computed in another basis than the body (K_omega of the rotor paper) change by 1-2 percent at random. A fixed convention (e.g. the entry of largest magnitude positive) in ComputeEigenmodes and its siblings; reference values of the test models that depend on the sign change once. S. Done 2026-12-12: _SmallestEigenvalues of exudyn.FEM, through which all eigenmodes of FEMmodel go, turns each mode so that its first entry of at least half the largest magnitude is positive; the modes of a repeated eigenvalue can still turn within their space; femModalToolsTest checks dense = sparse with the sign; two reference values moved (1.2e-13, 7.8e-10). [log](exudynRevisionLog1.15.md#rg16-16-23-1)

#### **CLOSED_RG16.16.24** The stiffened reduced rotor independent of the signs of its modes; the rotor examples rerun with fixed signs

#4083. Found in RG16.16.23: random mode signs moved the results of the paper's scripts by up to 5.7 percent, which a consistent reduced body must not do; the fixed signs of RG16.16.23.1 make the runs repeatable but hide it. Find where the sign enters (a stiffening matrix computed in another basis than the body), fix it, and test that flipping the sign of a mode leaves the results unchanged. Maintainer 2026-12-12: approved; Young's modulus of the two-disk rotor not scaled (the factor 1.0007 is below 1e-3); the numbers of ffrfRotorWithDisks.py and ffrfBladedRotor.py rerun with the fixed signs. M. Done 2026-12-12: the sign enters only in the paper's scripts (K_omega from a second eigensolution, helper.ComputeSTSOMatrix); Exudyn's stiffened reduced body is invariant to the signs of its modes to 1e-13, tested in ffrfParametricStiffeningRotorTest.py; the two-disk rotor with the paper's Young's modulus, the examples rerun (only the two-disk numbers changed, by the modulus) (#4083). [log](exudynRevisionLog1.15.md#rg16-16-24)

#### **CLOSED_RG16.16.25** ffrfRotorWithDisks.py: the time histories of the full mesh only with 'full'; ffrfRotorTwoDisksTest.py holds the angle by a pair of rim nodes (#4155)

#4155. Maintainer 2026-12-13 after RG16.16.22: the full-mesh transients doubled the run time of the short version; the single rim node of the test is the unstable pattern, not to be copied. S. Done 2026-12-13: the full-mesh time histories of ffrfRotorWithDisks.py only with 'full', the short version back to 2 and 6 minutes; ffrfRotorTwoDisksTest.py holds the angle by the pair of rim nodes, its result unchanged (#4155). [log](exudynRevisionLog1.15.md#rg16-16-25)

### **CLOSED_RG16.17** Part C: the geometric nonlinearity of the reduced body by an enriched basis and a hyper-reduced force

FEMredesign.md section 6, work packages N1-N6. Sub-steps added 2026-12-10 as section 6 stands; RG16.17.1 revised them; N6 (the quadratic manifold) is not planned (P23). Maintainer 2026-12-12: P19-P23 of FEMredesign.md section 8 decided as recommended - P19 the whole force by ECSW with the linear stiffness rows in the training (replaces P8), P20 the training streamed in blocks of elements, P21 the SVK tensors in the item decided on the timings of RG16.17.4, P22 BestFit the default interface marker of nonlinear reduced bodies, P23 no quadratic manifold. Each gets its issue when it starts. P21 decided by the maintainer 2026-12-13 after RG16.17.5: the SVK tensors stay a Python function (ComputeReducedSVKTensors), the reference and a second way for comparisons, not an evaluation of the item.

Closed 2026-12-14: #4087, #4089, #4104, #4105, #4106/#4151, #4107, #4148, #4161 resolved; the cleanup review of part C moved what is built into docs/dev/internals/reducedNonlinear.md, FEMredesign.md section 6 keeps what is open (a cheaper tangent of the item, snapshots of averaging interfaces, dynamic snapshots, the file of ObjectFFRFreducedOrderInterface, fixed base, nonlinear stresses, damping). [log](exudynRevisionLog1.15.md#rg16-closed)

#### **CLOSED_RG16.17.1** Tier 4 of FEMredesign.md revised: ECSW or DEIM with the SVK tensors, modal derivatives instead of the quadratic manifold, the interface markers of nonlinear reduced bodies

#4020. Maintainer 2026-12-11 on the changes of MeshEvaluator.ProjectedElementForces (a subset of elements, about 2.4 GB at 1e5 elements otherwise): start with a feasible recommended way; tests show what is suitable in the end. Done 2026-12-12: section 6 rewritten on measurements (TET10 cantilever): modal derivatives take the static error from 83 % to 0.5 %, with snapshots 3e-4; ECSW of the whole force (P8's remainder fails on validation, P19), the linear stiffness rows in the training, streamed NNLS under a memory limit (P20, `ProjectedElementForces(elementNumbers)`); DEIM measured and dropped; SVK tensors from m(m+3)/2 directional derivatives (minutes at 1e5 elements, P21); BestFit for the interfaces of nonlinear bodies (P22); N6 not planned (P23). Open for the maintainer: P19-P23 of FEMredesign.md section 8; the proposed texts of RG16.17.2-5 follow them (C:/DATA/cpp/ClaudeTemp_nosync/logAdd_RG16.17.1.md). [log](exudynRevisionLog1.15.md#rg16-17-1)

#### **CLOSED_RG16.17.2** The enriched basis: modal derivatives, nonlinear snapshots and EnrichBasis

#4087. N1, on RG16.15.3 and the factorization of RG15.7.22: ComputeModalDerivatives (the dominant pairs, the supports of the basis), ComputeNonlinearSnapshots (the interface turned by the second-order rigid motion, linear part removed, both signs, the pairs), EnrichBasis (mass-weighted SVD, appended, the existing columns unchanged); test: the cantilever of FEMredesign.md 6.2 with the full projected force. M. Done 2026-12-12: exudyn.FEM.reducedNonlinear with ComputeModalDerivatives (pairs weighted by equal-energy amplitudes, the interfaces of the basis clamped or inertia relief, one factorization), ComputeNonlinearSnapshots (interfaces turned with the second-order rigid motion, 12 or 72 paths per interface, load vectors, Newton with the linearized predictor) and EnrichBasis (mass-weighted SVD, appended mass-orthonormal, mean-axis kept); femEnrichedBasisTest: the cantilever of 6.2, tip error 0.84 / 5.5e-3 / 5.4e-4 (linear / + modal derivatives / + snapshots). [log](exudynRevisionLog1.15.md#rg16-17-2)

#### **CLOSED_RG16.17.3** ECSW training and a Python prototype of the hyper-reduced force

#4089. N2 and N5: ProjectedElementForces of a subset of elements; TrainECSW of the whole force (the linear stiffness rows, P19), streamed in blocks under a memory limit (P20), stored in fem.hyperReduction; ComputeReducedSVKTensors as the reference; the prototype through forceUserFunction; training and validation load paths apart, a free vibration against ObjectSolidFEM. M. Done 2026-12-12: TrainECSW (whole force with the linear rows scaled by the diagonal, streamed in blocks with re-sweeps, own NNLS), ProjectedElementForces(elementNumbers) in C++, ComputeReducedSVKTensors, fem.hyperReduction saved and cleared; test femHyperReducedForceTest.py with the prototype through forceUserFunction against ObjectSolidFEM; timings for P21 in the log. [log](exudynRevisionLog1.15.md#rg16-17-3)

#### **CLOSED_RG16.17.4** ObjectReducedSolidForces: the hyper-reduced force in C++

#4104. N3 (P10, P11, P18, P19, P22): ObjectReducedSolidForces, the sampled elements with weights, the whole elastic force, the analytic Jacobian; CreateFFRFReducedOrderObject(hyperReduction=True) with stiffnessMatrixReduced zero and BestFit interfaces; tests: the cantilever against the prototype, the energy drift, the spin-up beam against ObjectSolidFEM and R4, the two-interface link, Neo-Hooke, the CPU time. L.

Done in part 2026-12-12: `ObjectReducedSolidForces` (C++, the sampled elements of mixed types with weights, the whole elastic force, the analytic Jacobian, the strain energy) and `CreateFFRFReducedOrderObject(hyperReduction=True)` (stiffness zero, BestFit interfaces); femReducedSolidForcesTest.py (prototype to round-off, Jacobian, vibration against ObjectSolidFEM 2.5 %, energy 4.8e-4, Neo-Hooke 2 %), the hyper-reduced spin-up beam in ffrfSpinUpSolidTest.py (0.48 % against the full mesh); the two-interface link remains (RG16.17.4.1). [log](exudynRevisionLog1.15.md#rg16-17-4)

Closed 2026-12-14: #4104 resolved, the two-interface link done in RG16.17.4.1, the findings in RG16.17.4.2 and RG16.17.4.3.

##### **CLOSED_RG16.17.4.1** A reduced link between two interfaces in a joint chain at large deflection against ObjectSolidFEM

#4105. The remaining part of RG16.17.4, needed by RG16.17.5. M. Done 2026-12-13: ffrfHyperReducedLinkTest.py, a hyper-reduced link (m = 67, 53 of 60 elements, BestFit) between a driven hub and a guide, bent by 1 rad and twisted by 0.5 rad, against ObjectSolidFEM with the same joints: 0.66 % of the length, 6 % of the joint torque, the error of the basis (all elements alike); Alternative markers 14 %. [log](exudynRevisionLog1.15.md#rg16-17-4-1)

##### **CLOSED_RG16.17.4.2** Newton's absolute tolerance scaled to the stiff coordinates of an enriched reduced basis

#4106. Found in RG16.17.4: 27 s against 0.73 s with 1e-6 in the spin-up, the same result. M. Analysis 2026-12-13: the floor of the residual (1e-8 in the stiff rows of the steel spin-up, at any deformation) is the round-off of the Green-Lagrange strain 1/2 (F^T F - I) of the solid kernel, not the scale of the coordinates; the round-off acceptance of Newton misses it as the modal coordinates have no reference. Proposed: the strain from the displacement gradient in the kernel (option A, new issue); the tests keep their tolerance. [log](exudynRevisionLog1.15.md#rg16-17-4-2) Maintainer 2026-12-13: option A raised as #4151 (the strain from the displacement gradient in the kernel of the solids). Done 2026-12-13: the strain of the solids from the displacement gradient (#4151), E = (H + H^T + H^T H)/2 in one helper for all solids, Neo-Hooke and Mooney-Rivlin without the cancellation of I - C^-1; the residual floor of the stiff modal rows gone (1.4e-9 -> 1.9e-11), the steel spin-up with the default tolerance 0.87 s and 37 Jacobians instead of 28 s and 13832; femReducedSolidForcesTest and ffrfHyperReducedLinkTest back to the default tolerance, ffrfSpinUpSolidTest keeps 1e-6 (3.6e-10 relative). [log](exudynRevisionLog1.15.md#rg16-17-4-2-done) [log](exudynRevisionLog1.15.md#rg16-17-4-2-done)

##### **CLOSED_RG16.17.4.3** ComputeNonlinearSnapshots without interfaces: a warning for the rigid motion in the snapshots of a clamped body

#4107. Found in RG16.17.4. S. Done 2026-12-13: `ComputeNonlinearSnapshots` warns (`FEM.snapshotsMoveClampedInterface`) when its snapshots move the interface at which a basis of `frame='firstInterface'` is clamped (inertia relief with `interfaces=[]`, or another interface clamped); femEnrichedBasisTest.py, result unchanged. [log](exudynRevisionLog1.15.md#rg16-17-4-3)

#### **CLOSED_RG16.17.5** The SVK tensors as a reference, and the range of BestFit at large interface rotations (#4148)

#4148. N4, and N5 against ECSW: the range of BestFit measured on the link tests of RG16.17.4; the tensor force of RG16.17.3 against ECSW on the same tests, deciding P21 (the tensors as an evaluation of the item for SVK). S. Done 2026-12-13: BestFit on the hyper-reduced link holds to 3.5 rad (end 0.5-2.2 % of L up to 3 rad, 4.7 % at 3.5 rad, the error of the basis), Alternative only to 0.25 rad; the SVK tensors are faster than the item only to m of about 20 and twenty times slower (154 MB) at m = 67: recommended for P21: the tensors stay the Python reference, not an evaluation of the item (decision with the maintainer); the item's Jacobian is its online cost. [log](exudynRevisionLog1.15.md#rg16-17-5)

#### **CLOSED_RG16.17.6** ffrfHyperReducedLinkTest.py differs by 4 percent between venvP315 and venvExuP313 (#4161)

#4161. Found in the cleanup review of RG15.7 (2026-12-13): 0.0647331 in venvP315 against 0.0672166 in venvExuP313, the same source. M. Done 2026-12-13: the NNLS of TrainECSW took one of two mirror elements of a symmetric mesh by round-off (ties of 1e-11, real gaps 1e-2); it now takes the first within 1e-6 of the best; venvP315 and venvExuP313 agree to 3e-13, the reference 0.0672166 -> 0.0647331. [log](exudynRevisionLog1.15.md#rg16-17-6-done)

## **CLOSED_RG17** Surfaces and curves: the markers and contacts of 3D curves and surfaces

From revision2026c group RG23, revision2026c group RG24 and revision2026c step RG9.7: the markers and contacts of 3D curves and surfaces (docs/dev/design/curveMarkers.md, surfaceMarkers.md).

2026-12-03: the cleanup review of the group done; four findings proposed as issues. [log](exudynRevisionLog1.15.md#rg17-cleanup)

Closed 2026-12-16 with RG17.16, which came after the cleanup review and added a check at Assemble, a test model and texts of the item pages; the suite and the performance tests with the fast module and the performance tests with the regular module: [log](exudynRevisionLog1.15.md#rg17-closed).

### **CLOSED_RG17.6** The removal of ObjectJointSliding and MarkerBodyBeamShape in 1.15

#3786. 2026-11-28: the items, their C++, mini examples and test data removed; the test models compare with ObjectJointCurve on the curve of the elements or with the stored values of ObjectJointSliding; slidingJointRotationTest removed. [log](exudynRevisionLog1.15.md#rg17-6)

### **CLOSED_RG17.7** Gregory patches over the surface nodes of a mesh; a ball sliding over a curved mesh, smooth against the faces

Formerly revision2026c step RG24.7.

docs/dev/design/surfaceMarkers.md section 3.

Maintainer 2026-11-26: not before 1.14; moved to group 17 (Surfaces and curves) of the plan 1.15 with revision2026c step RG1.8.

2026-12-01: the options (Nagata, PN, Gregory, Loop; the vertex normals) and the steps in surfaceMarkers.md section 3; recommended: Gregory triangles, first on rigid surfaces, then on meshes.

2026-12-01: maintainer: Gregory, as recommended. Done in two sub-steps.

#### **CLOSED_RG17.7.1** The Gregory triangle on rigid surfaces: patch type 5, surfaces.SmoothTriangleMesh

#3831. surfaceMarkers.md section 3.2 steps 1, 2 and 4: the patch of three corners and their normals, G1 across the edges by construction, on MarkerRigidSurface; smoothTriangleMeshTest.

#### **CLOSED_RG17.7.2** The Gregory triangles on MarkerSuperElementSurface: patchType, the vertex normals N1 of the 1-ring

surfaceMarkers.md section 3.2 steps 3 and 5: the normals from the current mesh node positions, the control points and their Jacobians in the columns of the 1-ring nodes; a ball sliding over a curved mesh, smooth against the faces.

#3832. 2026-12-01: done; the normals at the nodes angle-weighted, as area weights tilt them on unevenly split grids; smoothMeshSurfaceTest.

### **CLOSED_RG17.8** The curve-surface and the surface-surface contact, single items

Formerly revision2026c step RG24.8.

docs/dev/design/surfaceMarkers.md section 4.

Maintainer 2026-11-26: not before 1.14; moved to group 17 (Surfaces and curves) of the plan 1.15 with revision2026c step RG1.8.

2026-12-01: the options and the steps in surfaceMarkers.md section 4; recommended: ObjectContactCurveSurface with points along the curve, then ObjectContactSurfaceSurface node to surface.

#### **CLOSED_RG17.8.1** ObjectContactCurveSurface: the Gauss points along the curve against a surface marker

#3833. surfaceMarkers.md section 4.1 B: 4 Gauss points per segment, each with its active patch; the coordinates of a deformable surface are the union of the active patches (CObjectConnector::GetMarkerODE2Coordinates); the closest point and the switch shared with ObjectContactSphereSurface (SurfaceContact.h).

#### **CLOSED_RG17.8.2** ObjectContactSurfaceSurface: the Gauss points of the patches of surface 0 against surface 1

#3834. surfaceMarkers.md section 4.2 A, node to surface in one direction, the same per-point code as RG17.8.1; a symmetric contact is a second item with the markers swapped.

### **CLOSED_RG17.9** What remains of the general shape markers: volume markers, or #2980 closed with the curves and surfaces

Formerly revision2026c step RG9.7. docs/dev/design/curveMarkers.md section 5.

#2980. Maintainer 2026-10-11: MarkerBodyCable2DShape and MarkerBodyCable2DCoordinates serve ObjectANCFCable2D only;
contact and sliding on beams, plates, shells and general flexible surfaces need a marker that gives the shape of a
body, positions at varying local coordinates and their Jacobians (docs/dev/internals/userItems.md, section 5).

2026-11-21: continued in revision2026c group RG23 (curves, docs/dev/design/curveMarkers.md) and revision2026c group RG24 (surfaces, surfaceMarkers.md); the evaluation of revision2026c group RG23 decides what remains of it.

2026-11-23 (revision2026c step RG23.8): for curves, MarkerRigidCurve, MarkerBeamCurve and MarkerSuperElementCurve give what was asked - positions at a varying curve parameter with their Jacobians - on rigid bodies, ANCF cables and superelements; what remains: the 2D cable markers (revision2026c step RG23.11), ObjectANCFBeam and the geometrically exact beams (revision2026c step RG23.5.3, revision2026c step RG23.12), surfaces and volumes (revision2026c group RG24).

2026-12-01: surfaceMarkers.md section 6 recommends no volume marker: a point inside a mesh is MarkerSuperElementPosition with the shape function values as weights, given by a helper FEMinterface.GetEmbeddedPoint; #2980 closed with it.

2026-12-01: maintainer: as recommended. FEMinterface.GetEmbeddedPoint gives the nodes and weights of MarkerSuperElementPosition for a point inside a mesh (femEmbeddedPointTest); #2980 closed.

### **CLOSED_RG17.10** MarkerSuperElementInterface on ObjectGenericODE2, and the evaluation of the open surface steps

#3827, maintainer 2026-12-01: start RG17 with the evaluation; surfaceMarkers.md revised to show how each open step is done (the interfaces of the geometry, the markers and the users), with options and recommendations; MarkerSuperElementInterface made to work at least on ObjectGenericODE2.

2026-12-01: done - the evaluation and the proposed order in surfaceMarkers.md ([its open options in surfaces.md](../dev/internals/surfaces.md), section 9), sections 1 and 7; ObjectGenericODE2 accepted with rotationMode BestFit (interfaceGenericODE2Test), ObjectFFRF stays refused (section 5.2), see [log](exudynRevisionLog1.15.md#rg17-10).

### **CLOSED_RG17.11** The closest point of the surface contacts continues across an edge during the Newton iteration

#3835. 2026-12-02: the neighbours of the patches per surface marker (`SurfacePatchNeighbours`), the closest point continues across the edges during the Newton iteration (at most three steps, on deformable surfaces into the neighbours of the active patches, whose coordinates the items have); the search after the step reaches twice the contact radius, the closest point takes the Gauss-Newton matrix far from the point. The ball of smoothMeshSurfaceTest with 500 steps at 0.0025 m g from the exact bore (before 0.08); the rope over the meshed drum 0.65 s (before 2.05 s, exact drum 0.19 s); surfaceNeighboursTest. [log](exudynRevisionLog1.15.md#rg17-11)

### **CLOSED_RG17.12** Two-sided surfaces of a thickness for thin bodies, the normals of the surfaces drawn

#3837. Found 2026-12-02 with the example contactFlexiblePlate.py: the ends of a rope swinging under a plate are pushed back up through it and the solver fails; the same on a rigid plane patch; also the ball beside the bowl of RG17.13 (repro2 case c), behind its inward surface. Maintainer 2026-12-02: a flag twoSided and a thickness; the normal of the surface decides the side of a one-sided surface, unique under moderately large deformations; the normals drawn by a new visualization setting; no depth limit (not physical, and it needs the normal as well). The proposal, for the decision:

- **Where**: on the surface markers (`MarkerRigidSurface`, `MarkerPlateSurface`, `MarkerSuperElementSurface`), not on the contacts: the side is a property of the surface, and the sphere, curve and surface-surface contacts read it from the surface data in one place (`SurfaceGap`).
- **twoSided = False** (as now): the surface is the boundary of a body on the side against its normal; a point at the signed distance $d$ along the normal has the gap $d - r$, a point behind ($d < 0$) penetrates and is pushed to the side of the normal. Right for closed surfaces and solids: the faces of a FE mesh (outward by the mesh), a rigid body of patches, a bore with `inward=True`.
- **twoSided = True, thickness $t$**: the surface is the mid-surface of a layer of thickness $t$; the gap is $|d| - t/2 - r$, the force pushes to the side the point is on, sign($d$). For thin bodies: a plate, a shell, a bowl, a sheet. A point crosses the mid-surface only if it penetrates by more than $t/2 + r$ within a step - the user's limit, documented; with $t = 0$ a point of the surface-surface contact (radius 0) would see no penetration at all, so $t > 0$ is required for twoSided, and the check refuses $t \le 0$ with a contact of radius 0.
- **Defaults**: False for `MarkerRigidSurface` and `MarkerSuperElementSurface` - a default True would release every point of a body that penetrates a solid, a silent change of every existing model. For `MarkerPlateSurface` the plate has its thickness: with twoSided = True the thickness is that of the elements and the offset 0 (the mid-surface), so both faces act; whether this is its default (the plate is always thin, but its offset h/2 of today's models becomes wrong) is the decision.
- **Visualization**: `visualizationSettings.contact.showSurfaceNormals` (and a length) draws the normal at the middle of each patch of the surface markers in a contact, and of the triangles of the triangle contacts (sphere, cylinder, cone on a triangle), where a wrong order of points is the same mistake; two-sided surfaces drawn with normals on both sides.
- **Test**: a rope swinging under the free edge of a two-sided plate (no force from below until it touches the lower face), a ball beside a two-sided bowl, a one-sided box of patches unchanged.

Done 2026-12-02 as proposed, with MarkerPlateSurface renamed MarkerShellSurface (two-sided by default) - see the log. [log](exudynRevisionLog1.15.md#rg17-12)

### **CLOSED_RG17.13** SpherePatch as a bowl: the closest point at the pole

#3840. 2026-12-02: at a pole the closest point takes u from the closest of 17 points next to it, so that it leaves the pole towards the ball; the ball beside the pole stays in the bowl; the ball beside the rim is the one-sided contact of RG17.12. contactSphereSurfaceTest (g). [log](exudynRevisionLog1.15.md#rg17-13)

### **CLOSED_RG17.14** The sphere contact on the surface of a soft ObjectSolidFEM: Newton converging on a finer mesh

#3841. Found 2026-12-02 by the demos of 1.14 (ball on a rubber mat); checked with 1.14.64, after RG17.11: still steps of 1.6e-5 s and Newton failing from t = 0.025 s.

2026-12-02, checked: at rest (v0 = 0, frictionless) the discontinuous iterations alternate between two patches (errors 5.34 and 3.52 in turn, 5 iterations, no convergence) - the patch switch after Newton toggles; with patchType = 1 (smooth triangles over the corners) Newton still fails (18 times in 0.054 s with friction); the Jacobian is numerical over the coordinates of the patch and its neighbours. Not a quick fix.

Done 2026-12-03: one closest point cannot carry the contact where the dent is sharper than the sphere (face nodes closer than about (f_N r_S/E)^(1/3), 2.1 cm for the demo) - documented in ObjectContactSphereSurface, with ObjectContactSurfaceSurface against a SpherePatch for soft fine surfaces, which runs the demo through 0.3 s; fixed: the gap of a point inside a patch by (u, v), and the slip friction below frictionProportionalZone proportional (12 primitive-contact references moved); new contactSoftSolidSphereTest. [log](exudynRevisionLog1.15.md#rg17-14)

### **CLOSED_RG17.15** The contact drawing settings in visualizationSettings.contact.show, the surfaces and curves drawn by the contact items; names to decide

Maintainer 2026-12-02: the contact drawing settings belong to visualizationSettings.contact, the switches to contact.show; the surfaces and curves of the contact items are drawn by the contact items, the markers draw what they are based on. Maintainer 2026-12-03: the table of names as proposed (in the [log](exudynRevisionLog1.15.md#rg17-15)), the deprecated names until 2029; the drawn patches tiled by their curvature, at least contact.surfaceMinTiling.

Issue #3852.

Done 2026-12-03: contact.show, contact.color, the renamed settings deprecated until 2029 (connectors.showContact forwards to contact.show.curves only), the surfaces drawn by the contact items with curvature tiling and contact.surfaceMinTiling, the markers draw their base. [log](exudynRevisionLog1.15.md#rg17-15)

#### **CLOSED_RG17.15.1** The surface markers have no pointsPerPatch in their visualization

#3858. Maintainer 2026-12-03: remove pointsPerPatch rather than deprecate it, it was public for one week only.

Done 2026-12-03: removed from MarkerRigidSurface, MarkerShellSurface and MarkerSuperElementSurface. [log](exudynRevisionLog1.15.md#rg17-15-1)

### **CLOSED_RG17.16** The 3D curve contacts with 2D bodies: a test of a disc on planar beams, the item pages, a planarity check

#4231. Maintainer 2026-12-16, from the evaluation in docs/dev/design/curveMarkers.md section 3: the curve contacts work with the markers of ANCFCable2D, the geometrically exact 2D beam and RigidBody2D; a test model, the item pages, a check of the planar geometry. After the main work of the renderer (RG28). S.

Done 2026-12-16 (#4231 resolved): contactCurvePlanarBodiesTest.py - a disc (ObjectRigidBody2D) at rest on beams clamped at both ends of 8 ObjectANCFCable2D and 32 ObjectBeamGeometricallyExact2D (ObjectContactCircleCurve; the force m g along y, zero along z, the deflection to 0.7 % and 0.4 %, the analytic Jacobian to 1e-10 and 1e-8), the disc thrown along a track of ObjectANCFCable2D rolling at 2/3 v0 (ObjectContactSphereCurve), the geometry out of the plane refused; the check at Assemble (MarkerIsPlanar: circleAxis along z when both markers are planar, the director of MarkerBeamCurve along z on the planar beams, the curve of MarkerRigidCurve on a planar body in z = 0); the item pages of the two contacts and the two markers. [log](exudynRevisionLog1.15.md#rg17-16)

## **OPEN_RG18** MultiContact: the future contact module

The future contact module (docs/dev/design/multiContact.md, the name: maintainer 2026-11-25; extended 2026-12-21 by the accelerator scope and the terrain), from a clean design, without leftovers of other groups.

### **OPEN_RG18.3** The design of the contact module decided: the open questions of docs/dev/design/multiContact.md

multiContact.md section 17 (a module per system or contact items, the broad phase, mesh-mesh contact, the GPU path, determinism, how long GeneralContact stays, particle pools, the GPU backend and its packaging, the terrain grid, the Python modules); then the roadmap of its section 16 as steps.

## **CLOSED_RG26** The journal bearing: the simple bearing of journalBearing.md sections 3 to 8

Decided by the maintainer 2026-12-12 (J1-J10 in journalBearing.md (the design note, removed 2026-12-16) section 10): a group with steps by section; the advanced bearing (section 9) is not planned now (J6, J7); since 2026-12-16 it is kept in docs/dev/internals/contactPrimitives.md section 6, *Possible, not planned*.

Closed 2026-12-13 with its cleanup review: the drawing at the viscosity of the visualization state, `HasFilmModel()` for the three places that asked whether there is a pressure, `JournalBearingState` with the order of Info from the definition and no pressure for an inactive bearing; revisions.md with one entry each under *What can break* and *What is new*, the design note as the description of the built bearing and the not-planned advanced bearing; raised: #4135, #4136, #4137 (RG4.105-107). [log](exudynRevisionLog1.15.md#rg26-cleanup) Reopened 2026-12-13 for the drawing (RG26.10, RG26.11) and closed again with them; their review: pressureRange gone from the code and the manual, the demo and the German teaching examples on the new settings.

Closed again 2026-12-13 after RG26.12 and RG26.13, see [log](exudynRevisionLog1.15.md#rg26-closed-2).

### **CLOSED_RG26.1** The wedge velocity of a turning bearing, and the description of ObjectJournalBearing

#4113. Found by the maintainer 2026-12-12 from the description: the eccentricity rate is relative to the bearing, the wedge velocity the global sum, off by 2 omega_B for a turning bearing. The description: a connector without constraints, not a revolute joint (the axial motion and the tilting free); the angular velocity of the user function said as what it is. S. Done 2026-12-12: the angular velocity of ObjectJournalBearing is that of the journal relative to the bearing (wedge velocity omega_J + omega_B - 2 gamma_t of a fixed frame), also for the forceUserFunction; the description says it is a connector without constraints; journalBearingTest.py extended. [log](exudynRevisionLog1.15.md#rg26-1)

### **CLOSED_RG26.2** The film boundary: the exact moving boundary of the positive pressure, ZeroPressure as default (section 3)

#4114. J1: ZeroPressure the default, FixedPiFilm selectable. M. Done 2026-12-13: filmBoundary (exu.JournalBearingFilm: ZeroPressure default, FixedPiFilm the former formulas) for both models; closed forms by Sommerfeld's substitution (long bearing below eps 0.15 a 16-point Gauss rule), checked against the quadrature of the positive pressure to 1.6e-12; journalBearingFilmTest.py. [log](exudynRevisionLog1.15.md#rg26-2)

### **CLOSED_RG26.3** The friction torque of the film and the outputs (sections 4 and 6)

#4115. J2: full Couette shear. J4: the teaching quantities in a Python function of exudyn.machines, the pressure through one C++ function; an output type for special values (Special or Info) proposed to the maintainer first. M. Done 2026-12-13: the friction torque (Couette shear over the film, `cavitatedShear` for the cavitated rest, the moment of the film force) on both markers; outputs DisplacementLocal, ForceLocal, Torque and the new OutputVariableType.Info with default component names (first user of componentNames); MidplanePressure as cUtilities.JournalBearingPressure; exudyn.machines SommerfeldNumber, EccentricityFromSommerfeld, AttitudeAngle, JournalBearingState; journalBearingTorqueTest.py (Petroff 6e-15, quadrature 6e-14, angular momentum). [log](exudynRevisionLog1.15.md#rg26-3)

 Maintainer 2026-12-12 (J4): a new OutputVariableType.Info, a vector of the values special to an item, documented on the item page with default component names for the legends.

### **CLOSED_RG26.4** Mixed friction: the asperity contact from a transition gap, with friction (section 5)

#4116. J3: the contact law of the contact primitives, exponent default 1; no static friction coefficient. M. Done 2026-12-13: transitionGap, contactStiffnessExponent, dynamicFriction, frictionProportionalZone (the names of the contact primitives); the asperity contact by ContactPrimitiveForce with friction at the sliding velocity seen from the bearing, its moment on both markers; Info contactForce, contactPowerLoss; journalBearingMixedFrictionTest.py (the law to 7e-13, the momenta, the Stribeck run-up against example 3). [log](exudynRevisionLog1.15.md#rg26-4)

### **CLOSED_RG26.5** The drawing: the magnified gap, the film and the pressure in 3D (section 8)

#4117. J5: no automatic hiding of the journal; the place of the settings (the item, contact.show, or connectors.journalBearings) proposed to the maintainer first. M. Done 2026-12-13: visualizationSettings.connectors.journalBearings (gapMagnification, showFilm, showPressure, pressureScale, pressureTiling, pressureRange); the journal drawn at k e with R_B - k c, the film ring and the pressure hill (at 1.2 R_B, outside the drawn tube) in the contour colors with the color bar of the pressure; the defaults draw as before; journalBearingDrawingTest.py (counts, the journal and the hill measured on raytraced images). [log](exudynRevisionLog1.15.md#rg26-5)

 Maintainer 2026-12-12 (J5): the 6 settings gapMagnification, showFilm, showPressure, pressureScale, pressureTiling, pressureRange in visualizationSettings.connectors.journalBearings; the item keeps show and color.

### **CLOSED_RG26.6** The temperature: the viscosity of a temperature and a lumped thermal model (section 7)

#4118. M. Done 2026-12-13: viscosityTemperature (Vogel, T in K) with temperature; exudyn.machines VogelParameters from ν40, ν100, density (Walther, ASTM D341), WaltherViscosity, VogelViscosity; temperatureNode (NodeGenericODE1) with heatCapacity, heatTransfer, ambientTemperature, oilInletTemperature, oilDensity, oilHeatCapacity, the side flow of the short bearing verified; output Temperature, Info viscosity and sideFlow; journalBearingTemperatureTest.py. ISO VG + VI not done (needs ASTM D2270 tables). [log](exudynRevisionLog1.15.md#rg26-6)

### **CLOSED_RG26.7** The forceUserFunction returns the force and the torque (6 values)

#4119. J8; the arguments checked for a finite-length or misaligned model, as the signature changes anyway. S. Done 2026-12-12: forceUserFunction(mbs, t, itemNumber, relativePosition, relativeVelocity, angularVelocityJournal, angularVelocityBearing, axisBearing, axisJournal) returns force and torque on the journal; the bearing gets the negative and the moment of the offset; journalBearingTest.py +3 checks (arguments, torque, momentum). [log](exudynRevisionLog1.15.md#rg26-7)

 Maintainer 2026-12-12 (J8): the arguments the relative position and velocity (not only normal to the axis), the angular velocities of journal and bearing, the axes of bearing and journal; returns 6 values. No deprecation: the user function came with the last version.

### **CLOSED_RG26.8** GetObjectOutput of connectors in ConfigurationType.Visualization

#4120. J9 (B5 of section 2): a small general step; connectors where it is a problem raise. S. Done 2026-12-12: connectors opt in by OutputVariablesInVisualization (20 items: spring-dampers, gravity, distance, the rigid joints, the journal bearing, the convex primitive contacts), their outputs from VisualizationMarkerData and the multipliers of the visualization state; the others and ConstraintEquation raise NotImplementedFeatureError; connectorOutputsVisualizationTest.py. [log](exudynRevisionLog1.15.md#rg26-8)

### **CLOSED_RG26.9** One demo of the journal bearing from the three teaching examples

#4128. Maintainer 2026-12-12: the three examples of tmp/journalBearing joined into one demo with the features mixed, at least Guembel's half circle with similar options and switches; after the steps of RG26 that it uses. M. Done 2026-12-13: python/Examples/demos/journalBearingDemo.py joins the three teaching examples - Guembel's half circle with sliders (speed, load), run-up, extra damping, pressure, clear path, the scopes of the locus, eps(So), beta(eps) from Info and the Stribeck scopes; the speed follows the slider 8 times faster (40000 1/min/s at 0.2); contactPrimitivesShowcase.py drives its rotor by the friction torque. [log](exudynRevisionLog1.15.md#rg26-9)

### **CLOSED_RG26.10** The drawing: the film transparent like the pressure by one setting, a gap against depth fighting (#4145)

#4145. Requested by the maintainer 2026-12-13, with the demo (the basis of the journal drawn, from 10 rpm) and the German teaching examples in tmp/journalBearing. Done 2026-12-13: `connectors.journalBearings.alphaTransparency` (default 1) for the film, its white part included, and the hill; `surfaceGap` (default 0.01 R_B) separates them from the tube (#4145). [log](exudynRevisionLog1.15.md#rg26-10)

### **CLOSED_RG26.11** The pressure colors from the range of contour, pressureRange removed (#4146)

#4146. Requested by the maintainer 2026-12-13. Done 2026-12-13: the pressure colors in the range of contour (automaticRange, else minValue..maxValue; reduceRange not used), pressureRange removed (#4146). [log](exudynRevisionLog1.15.md#rg26-11)

### **CLOSED_RG26.12** The friction below the transition gap: the journal moves less to the side than expected (#4152)

#4152. Maintainer 2026-12-13 from journalBearingDemo.py: at eps 0.98, 5 rpm and mu 0.08 the friction does not dominate; frictionProportionalZone does not change it. Expected, or the friction terms wrong? M. Done 2026-12-13: expected, the friction terms are right - a journal sliding on the asperities climbs the bore against the rotation exactly to -arctan(mu_d), 4.6° for 0.08 (a lateral offset of 0.07 c); the film pushes it the other way and near eps 0.98 carries 82 % of the load even at 5 1/min, so that the journal sits on the side of the rotation; frictionProportionalZone acts only below v_s = 2e-4 m/s, while v_s = 0.013 m/s at 5 1/min. The item page says what to expect, journalBearingMixedFrictionTest.py checks the climb angle. [log](exudynRevisionLog1.15.md#rg26-12)

### **CLOSED_RG26.13** The bases of the journal and of the bearing at their drawn positions: showBasisJournal, showBasisBearing, basisSize (#4153)

#4153. Maintainer 2026-12-13: by default off, basisSize as nodes.basisSize. S. Done 2026-12-13: connectors.journalBearings.showBasisJournal and showBasisBearing (default False) and basisSize (0.2, as nodes.basisSize) draw the basis of marker 0 at the center of the drawn journal (the magnified eccentricity) and that of marker 1 at the bearing center, as the nodes draw their bases (lines with nodes.drawSimplified, else arrows); four checks in journalBearingDrawingTest.py; journalBearingDemo.py shows the turning basis on the drawn journal instead of the node basis at the real position. [log](exudynRevisionLog1.15.md#rg26-13)

## **CLOSED_RG27** The renderer refactoring: graphics data, GLFW client and a renderer interface

Maintainer 2026-12-14: the group as designed in docs/dev/design/rendererRefactoring.md (its decisions in section 8). Every step without visible change: the same images, Python API, GetGraphicsData output and settings; the legacy image test of RG27.1 and the graphics fingerprints unchanged. RG27.1-RG27.3 are the data change named first by the maintainer (2026-12-13) and do not depend on the modern renderer (RG28).

### **CLOSED_RG27.1** Safety net of the renderer refactoring: a legacy OpenGL image test in a hidden window, dead code removed

#4177. With the bugs found by the inventory: CloseViewWindow stops the whole renderer (#4169); the always-true multisampling condition and glEnable(GL_MULTISAMPLE) before the context is current (#4170); DeleteFonts after glfwTerminate, sphere lists never deleted (#4171). M.

Done 2026-12-14: the OpenGL image test in a hidden window (`special.userInterface.hiddenRenderWindow`, test_rendererImages.py, 5 reference PNGs), #4169-#4171 fixed, the dead code of the inventory removed. [log](exudynRevisionLog1.15.md#rg27-1)

#### **CLOSED_RG27.1.1** The windows of views 1-3 no longer inherit always-on-top from view 0 (#4204)

#4204. Found in RG27.1. S.

Done 2026-12-14: GLFW_FLOATING set for every window from its own window.alwaysOnTop. [log](exudynRevisionLog1.15.md#rg27-1-1)

### **CLOSED_RG27.2** Graphics data: a character arena for texts, the split of triangles6 and lines3 once per build, a double buffer with a read guard

#4178. M.

Done 2026-12-14 (main session): GLTextArena, the split cache made by the first renderer that draws a build, graphicsData and graphicsDataShown of VisualizationSystem exchanged by GraphicsData::Swap behind a lock-free read guard; build times unchanged within noise (the gain is per view and frame); see the log.

### **CLOSED_RG27.3** Meshes and instances: rigid bodies drawn as instances of immutable meshes, display lists per mesh in the legacy renderer

#4179. L.

Done 2026-12-14 (#4179): GraphicsMesh and BodyGraphicsData as its handle, GLInstance, lazy flattening, the ordered visitor of GetGraphicsData, display lists per mesh, special.renderer.useMeshInstances and the counts, the image test extended, perfGraphicsRigidBodies.py; a frame of 1000 bodies 94 -> 32 ms.

### **CLOSED_RG27.4** RendererService and ViewWindow: the static GlfwRenderer becomes objects

#4180. L.

Done 2026-12-14: RendererService (one object), GlfwPlatform, ViewWindow per view with the window user pointer for the callbacks, ViewWindowList; the per-frame scratch arrays and the window geometry helpers as members; no visible change, the images and fingerprints unchanged. Found #4208 (RG27.8.1).

### **CLOSED_RG27.5** Input per view: an InputController with a key table, ViewInput per view, SelectionState

#4181. M.

Done 2026-12-14: the key table (InputController, one row per binding, in the new GlfwClientInput.cpp with the key, mouse and joystick code), ViewInput per ViewWindow, SelectionState in the service; keyBindingsEmitter.py compares the rows with the documented bindings; no visible change but CTRL+N showing the nodes with their numbers. [log](exudynRevisionLog1.15.md#rg27-5)

### **CLOSED_RG27.6** Overlays: OverlayBuilder and OverlayGraphics for the static overlay, scopes, controls and the icon bar

#4182. M.

Done 2026-12-14: OverlayGraphics (rectangles, lines, texts, images in pixels) for the scopes, the controls and the icon bar, drawn by one DrawOverlay of the renderer; the namespace OverlayBuilder holds the static overlay and the sensor traces, moved out of Raytracing.cpp; no visible change. [log](exudynRevisionLog1.15.md#rg27-6)

### **CLOSED_RG27.7** RenderBackend: the legacy OpenGL renderer and the raytracer behind one interface

#4183. M.

Done 2026-12-14: RenderBackend (Initialize, RenderView, Shutdown); LegacyGLBackend with the OpenGL drawing code and its members moved out of RendererService, not rewritten; RaytraceBackend with ViewWindow::PresentImage, a texture per view; the raytracer without GL and GLFW calls; no visible change. [log](exudynRevisionLog1.15.md#rg27-7)

### **CLOSED_RG27.8** Renderer threads: a settings snapshot per frame, change requests, a lock per RenderState, atomics, a raytracer per backend, no exit()

#4184. M.

Done 2026-12-14: the settings snapshot of the service with ChangeSettings for the writes of the renderer, the builds and the raytracer given the settings they read; a recursive mutex per view held for a frame, a zoom, an input action and by the Python state functions; the flags of PostProcessData atomic; a raytracer per backend; no exit(); the user-function handshake by a condition variable (one build per frame); no visible change. [log](exudynRevisionLog1.15.md#rg27-8)

#### **CLOSED_RG27.8.1** The graphics user-function handshake costs one Windows timer tick per build

#4208. Measured by RG27.4 with the Franka benchmark of the maintainer: 3 builds per second with the user function, 760 frames per second without; the render thread waits for the main thread to evaluate the function, which the solver serves rarely. Part of the thread handshakes of RG27.8.

Verified 2026-12-14: the render thread waits with sleep_for(2 ms) for the main thread, which rounds to the 15.6 ms timer tick (59 builds per second at most with a user function; the 3 per second of the benchmark are its shadows, which flatten the instances); done in RG27.8 with a wait that ends when the main thread has served.

Done 2026-12-14: a condition variable of PostProcessData, notified by the main thread when it has served; one build per frame (60 per second at the vertical sync, 32 before); test_rendererUserFunctionHandshake.py. [log](exudynRevisionLog1.15.md#rg27-8)

### **CLOSED_RG27.9** Unit meshes for the small shapes of nodes, markers, joints and loads, by measurement

#4185. M.

Done 2026-12-14: measured first (2000 bodies with nodes, markers, joints and loads as solids: a frame 117 ms, the build cheap); the plain cylinders, smooth cones and cubes of the primitives as instances of unit meshes built once by the tessellation, GLInstance with a scale and a color, uniformColor meshes; a frame 117 → 66 ms, the shapes the same to round-off, the images identical. [log](exudynRevisionLog1.15.md#rg27-9)

### **CLOSED_RG27.10** Cleanup review of the renderer refactoring, useMeshInstances removed, an internals page of the renderer

#4186. S.

Done 2026-12-14: useMeshInstances removed (the counts stay), the debug comments and stale notes of the files of the group removed, docs/dev/internals/renderer.md from the design note, whose sections 2-5 and 7 it replaces; the group closed. [log](exudynRevisionLog1.15.md#rg27-10)

## **CLOSED_RG28** The modern renderer: sokol_gfx on OpenGL first, then Direct3D 11 and Metal

Maintainer 2026-12-14: the group as designed in docs/dev/design/modernRenderer.md (decisions in section 1, the safeguards of the transition in section 9); after RG27.1-RG27.3 and the interface of RG27.7. M0-M10 of the design note are RG28.1-RG28.11. When the legacy renderer is removed is decided in RG28.8 (M7). Maintainer 2026-12-15 (RG28.8, D21): the legacy renderer stays as the fallback; RG28.11 waits for the maintainer's decision and is not suggested. Maintainer 2026-12-15 (after M8): M11-M14 of the design note section 11 are RG28.12-RG28.15, done before M9 (Metal); the raytracer on the GPU (M15 of the design note) is noted there, not planned.

### **CLOSED_RG28.1** Modern renderer M0: sokol_gfx vendored and pinned, the switch EXUDYN_MODERN_RENDERER, a GL loader, one GL context for all views

#4187. M.

Done 2026-12-14: include/sokol at the pinned commit, the switch and exudev build --modern-renderer, ModernGL (the entry points through glfwGetProcAddress instead of the GL 3.2 glad, the hand-over sequence, the one-context glue for Windows and X11), the self-test and its pytest; the X11 glue is compiled, not run, Wayland untested. [log](exudynRevisionLog1.15.md#rg28-1)

### **CLOSED_RG28.2** Modern renderer M1: ModernBackend with meshes, instances, lights, camera and views; useModern with an automatic fallback below GL 4.1

#4188. M.

Done 2026-12-14: ModernBackend behind RenderBackend (one sokol pass per view, a GPU buffer per mesh, instanced draws, the four lights per pixel, the gradient background, the camera of RenderState), exudyn.special.renderer.useModern read at Start() with the fallback to the legacy renderer below GL 4.1 or in a core profile, the views 1-3 as windows without a context drawn with the main context; the static overlay and the pixel overlays stay legacy until M3. [log](exudynRevisionLog1.15.md#rg28-2)

### **CLOSED_RG28.3** Modern renderer M2: the primitive arrays - triangles, split triangles6, textured triangles, lines, spheres, circles, contour colors, edges

#4189. M.

Done 2026-12-14: the triangles, split 6-node triangles and textured triangles of the frame through stream buffers, the spheres as instances of a sphere mesh per resolution, the circles, lines and split quadratic lines, the contour colors decoded in the shader, the edges from the mesh buffers and the frame triangles, facesTransparent as the alpha cap, the texture modes modulate, replace and mask; test_modernRenderer.py compares the images of both renderers. [log](exudynRevisionLog1.15.md#rg28-3)

### **CLOSED_RG28.4** Modern renderer M3: texts, overlays and sensor traces

#4190. M.

Done 2026-12-14: the texts from an atlas of the bitmap font (a quad per character at the anchor, moved in eye coordinates as the legacy renderer places them, with or without background), the static overlay in the pass of the frame (texts, lines, the shaded arrows with the light of the legacy overlay), the pixel overlays of scopes, controls and icon bar through RenderBackend::DrawOverlay in a second pass over the frame, the sensor traces as before; the line text (general.useBitmapText=False) is not drawn by the modern renderer. [log](exudynRevisionLog1.15.md#rg28-4)

### **CLOSED_RG28.5** Modern renderer M4: picking by an ID target, the highlight, the clipping plane cut exactly in the shaders

#4191. S-M.

Done 2026-12-14: RenderBackend::SelectItem draws the scene into an RGBA32UI target with the itemID and the depth per pixel and reads the 5x5 pixels around the mouse back, the nearest of the selectable types wins as in the legacy GL_SELECT; the highlight of interactive.highlightItem* and of the selection applied to the colors as the legacy renderer; the clipping plane of the view discards the fragments beyond it; exudyn.special.renderer.SelectAt(x, y) selects at a pixel for tests, and test_modernRenderer.py finds the same item at the same depth with both renderers. [log](exudynRevisionLog1.15.md#rg28-5)

### **CLOSED_RG28.6** Modern renderer M5: shadow maps and transparency

#4192. M.

Done 2026-12-15: a shadow map per light with light*.shadow > 0 (a depth-only pass of the faces from the light, openGL.advanced.shadowMapResolution, sampled 3x3 with a comparison sampler in the face shaders, the strength of the shadow kept, the lights accumulating); the depth sorting of openGL.advanced.depthSorting over all triangles of a system with the instances flattened, the texts before the transparent faces as the OpenGL renderer; test_modernRenderer.py compares the shadow and the sorted transparent scene with the OpenGL renderer. [log](exudynRevisionLog1.15.md#rg28-6)

### **CLOSED_RG28.7** Modern renderer M6: image export offscreen at any size, PNG written in a worker thread

#4193. S-M.

Done 2026-12-15: RenderBackend::BeginImage/EndImage draw the frame with its overlays into an offscreen target of exportImages.imageSize (new; 0: the window) and read it back, SaveSceneToFile takes it for RedrawAndGetImage and the image files with the modern renderer; the PNG is encoded in a worker thread for both renderers, joined before the next frame's file and when the renderer stops. [log](exudynRevisionLog1.15.md#rg28-7)

#### **CLOSED_RG28.7.1** RedrawAndGetImage of a started renderer in a frame or two, not in 250 ms

#4227. Maintainer 2026-12-16, asked whether the image of the modern renderer could serve instead of the raytracer: with a hidden render window an image of a small scene takes 257 ms (modern), 110 ms (legacy), 35 ms (raytracer). Measured: 97 ms until the render loop, waiting for graphicsUpdateInterval, takes the request; 145 ms in drawing the offscreen frame and reading it back (to find: the Map waiting for the presents of the hidden window, or resources made per image). Wake the render thread on the request; the readback without the wait. S-M.

Done 2026-12-16 (#4227 resolved): the request of an image wakes the render thread (glfwPostEmptyEvent) instead of waiting for graphicsUpdateInterval, and RedrawAndSaveImage asks every millisecond until the deadline of saveImageTimeOut instead of in steps of saveImageTimeOut/500 (60 ms): 16 ms per image with the modern and the legacy renderer (before 257 and 110 ms); the renderer image tests twice as fast. [log](exudynRevisionLog1.15.md#rg28-7-1)

#### **CLOSED_RG28.7.2** RedrawAndGetImage of a view without a window with the modern renderer, a test model of two robot cameras

#4234. Maintainer 2026-12-16: the images of views 1-3 whether they have a window or not, e.g. view 0 on the screen and view 3 without a window for the cameras of a robot, set before each image; a test model of two cameras, small images in the test, larger ones run alone. S-M.

Done 2026-12-16 (#4234 resolved): the render loop draws the requested image of an enabled view without a window offscreen with the context of the main window, at view*.window.renderWindowSize, 17 ms for 1024x768 (before: a timeout of 30 s and an empty image); the legacy renderer and a view with camera.useRaytracer raise a clear error; robotCamerasTest.py: two cameras as markers followed by view 3 (trackMarker, camera-centric), by the raytracer in the suite and by the modern renderer in test_rendererScenes.py, on the GPU and on WARP. [log](exudynRevisionLog1.15.md#rg28-7-2)

### **CLOSED_RG28.8** Modern renderer M7: parity with the legacy renderer on Windows, Linux and macOS, the default switched, the decision on the legacy renderer

#4194. M.

Done 2026-12-15: the normals, the line text, the flat shading and the trace width drawn by the modern renderer, which the default build has on Windows and Linux (useModern defaults to True there; exudev build --no-modern-renderer without it; macOS keeps the OpenGL renderer until Metal); test_rendererImages.py tests each renderer against its own references, test_modernRenderer.py the new variants, perfGraphicsRigidBodies.py measures both; Linux tested in WSLg. Decision D21: the OpenGL 1.x renderer stays as the fallback (maintainer 2026-12-15), so M8 and M9 keep the GL window path and RG28.11 is not scheduled. [log](exudynRevisionLog1.15.md#rg28-8)

### **CLOSED_RG28.9** Modern renderer M8: the Direct3D 11 backend on Windows

#4195. M-L.

Done 2026-12-15 (#4195 resolved): the platform layer ModernPlatform (Direct3D 11 in ModernD3D11.cpp: the device, WARP where asked for by useSoftwareDevice or without a GPU, a swapchain per window, the read-backs; OpenGL at the end of ModernGL.cpp), the shaders in src/Graphics/shaders/modern.glsl compiled by the stage shaderEmitter.py (sokol-shdc, a development tool found through SOKOL_SHDC) into the generated modernShaders.h; Direct3D 11 the default on Windows (exudev build --modern-gl for the OpenGL backend), the OpenGL renderer draws in GL windows as the fallback; the image of a raytraced view through RenderBackend::PresentImage; tested on the GPU, on WARP and on Linux (WSLg). [log](exudynRevisionLog1.15.md#rg28-9)

#### **CLOSED_RG28.9.1** The lines of the scene as quads of their width on Direct3D 11

#4210. Found in RG28.9: Direct3D 11 has no line width, the lines of openGL.lineWidth, sensors.traces.lineWidth and textLineWidth are 1 pixel wide there. S-M.

Done 2026-12-15 (#4210 resolved): every line of the scene is a quad of its width on every backend (four corners per segment with both ends, one shared index buffer, the edges of a mesh as quads in its buffer), moved on the screen in the vertex shader, half the width beyond each end, smoothed by one faded pixel with openGL.advanced.lineSmooth; ModernPlatform::SetLineWidth and SetLineSmooth removed. [log](exudynRevisionLog1.15.md#rg28-9-1)

#### **CLOSED_RG28.9.2** The image tests on CI with WARP

#4211. Found in RG28.9: the workflow has no renderer tests; WARP draws on a runner without a GPU. By the maintainer (.github/workflows). S.

#4220. Found in the first run on release/renderer-ci (2026-12-15): the Linux wheels miss the Xrandr headers of glfw3native.h; nine test models fail on the windows-2025 runners with AMD processors, where OpenBLAS takes other kernels than on Intel - one of them (ffrfParametricStiffeningRotorTest) cut through a pair of equal eigenfrequencies, the others have tolerances below the round-off of the eigensolvers.

#4221. Found in the second run (2026-12-15): all wheels build; six test models fail on arm64 (macOS, Linux ARM) - eigensolver results beyond their tolerances, an exact comparison with a stiffness matrix that is symmetric only up to round-off, a contact model that amplifies round-off - and the quiet Linux runs name the failed models without their output.

#4229. Found in the third run (2026-12-16): femEnrichedBasisTest fails on Linux ARM - the columns appended by EnrichBasis mass-orthogonal only to about 1e-12, normalized in one pass. The scene tests (test_rendererScenes.py) added to the renderer job (maintainer 2026-12-16).

#4236. Found in the fourth run (2026-12-16), the first that reached the Linux renderer job (all wheels and the Windows renderer job pass): Xvfb gives the windows no multisampling; the scene images of the OpenGL backend on llvmpipe differ from the Direct3D 11 references in up to 2.4% of the pixels (edges, fine details); the failure step wrote into a missing folder. Then exudyn.special.renderer.numberOfSamples, the multisampling check only where the window has it, 3% for the references of the modern renderer on other backends than Direct3D 11, the test files written through CreateDirectoryForFile, the images of the scene and transparency tests in the failure step, test_rendererTransparency.py in the renderer job (maintainer 2026-12-16).

#4238. Proposed by SW (2026-12-16): the Linux build from source - local, the source distribution, the GitLab sanitizer job - still needs the Xrandr headers that #4220 installs for the GitHub wheels only; ModernGL.cpp declares the three GLFW functions of X11 and GLX it uses instead of including glfw3native.h, no new build dependency (maintainer 2026-12-16).

Done 2026-12-16 (#4211 resolved): the job renderer_images of wheels.yml runs the renderer tests on the wheel built before it - Windows the modern renderer on WARP (the runner has only the OpenGL 1.1 of GDI), Linux both renderers on Mesa llvmpipe under Xvfb; the fifth run (release/renderer-ci at 064b021b6) passes in all 20 wheels and both renderer jobs. [log](exudynRevisionLog1.15.md#rg28-9-2-run5)

#### **CLOSED_RG28.9.3** general.useBitmapText deprecated, the line text removed

#4212. Maintainer 2026-12-15: the texts are always drawn from the bitmap font; the line text (OpenGLText) goes from both renderers, general.useBitmapText, openGL.advanced.textLineWidth and textLineSmooth are deprecated and ignored. Together with RG28.9.1, whose quads then need no line text. S.

Done 2026-12-15 (#4212 resolved): GlfwClientText.h and the branches of the line text removed from both renderers; general.useBitmapText, openGL.advanced.textLineWidth and textLineSmooth deprecated without effect (removed in 2028). [log](exudynRevisionLog1.15.md#rg28-9-1)

### **CLOSED_RG28.10** Modern renderer M9: the Metal backend on macOS

#4196. M-L.

Built 2026-12-15, the test on a Mac open: `src/Graphics/ModernMetal.mm` (the sokol implementation, a CAMetalLayer per window, the frame drawn into images of the window and copied into the layer at the presentation, the read-backs, the self-test), the shaders also in MSL, `setup.py` adds the file and `EXUDYN_MODERN_METAL` on macOS; compiled on Windows and Linux only. The maintainer builds it on a Mac and runs test_modernRendererM0.py, test_modernRenderer.py and test_rendererImages.py, then a visible window: resizing, two views, a Retina display, moving between displays.

Tested 2026-12-17 on a Mac by SW (macOS 27.2, M5 Ultra, two displays without Retina): modernBackend metal, the modern renderer draws, the self-test passes, the windows work by hand; everything with shadows fails (RG28.10.1), Retina not checked.

Done 2026-12-17 (#4196 resolved): the Metal backend draws on macOS, with shadows (RG28.10.1), and the renderer tests pass there (RG28.10.2); the check on a Retina display is cancelled, as no Retina display is at hand (maintainer 2026-12-17). [log](exudynRevisionLog1.15.md#rg28-10-4)

#### **CLOSED_RG28.10.1** The shadows of the modern renderer on Metal

#4249. Found in the test on a Mac (2026-12-17): every face is darkened by the full strength of the shadow and no shadow is cast, hard and soft alike. M.

Done 2026-12-17 (#4249 resolved, found and fixed by SW on the Mac): the shadow pass stores its depths (store action STORE); sokol's default DONTCARE left them in the tile memory of Apple silicon, so the atlas held none. All renderer tests pass on Metal. [log](exudynRevisionLog1.15.md#rg28-10-3)

#### **CLOSED_RG28.10.2** The image tests on macOS: the tolerance of the OpenGL 1.x references, current settings names

#4250, #4251. Found in the test on a Mac (2026-12-17): the long scenes of the OpenGL 1.x renderer differ from the references of Windows in 1.0-1.4 percent of the pixels; test_rendererTransparency.py uses deprecated settings names. S.

Done 2026-12-17 (#4250, #4251 resolved): graphicsRegression.ReferenceTolerance(renderer) gives 3 percent where the references were not drawn - the modern renderer on another backend than Direct3D 11, the OpenGL 1.x renderer outside Windows; the renderer tests use the current names. [log](exudynRevisionLog1.15.md#rg28-10-2)

### **CLOSED_RG28.11** Modern renderer M10: the legacy renderer removed, cleanup review

#4197. M.

Maintainer 2026-12-19: the legacy renderer stays (D21), for the Raspberry Pi and other small computers without OpenGL 4.1 and for its shadow volumes; a build with the legacy renderer alone exists (`exudev build --no-modern-renderer`, `EXUDYN_MODERN_RENDERER=0`, `[tool.exudyn] modernRenderer = false`; WORKFLOW.md), and the modern build draws with it below OpenGL 4.1. #4197 closed as decided; the step stays open for RG28.11.1.

Closed 2026-12-22 (maintainer): the legacy renderer stays for now; RG28.11.1 moved to RG1.12.6.

#### **CLOSED_RG28.11.1** test_modernRenderer: the image of exportImages.imageSize sometimes at the window size

#4275. Found in the gates of RG1.16.5: once in three runs the image was 320 x 240 instead of 400 x 300. S.

Moved 2026-12-22 to RG1.12.6, when RG28.11 was closed.

### **CLOSED_RG28.12** Modern renderer M11: the transparent faces always sorted, the back-face color and the fog of the raytracer

#4213. Maintainer 2026-12-15: M11-M14 of the design note (section 11) approved as RG28.12-RG28.15, before M9 (Metal), since none needs a Mac. openGL.advanced.depthSorting only for the OpenGL renderer. S.

Done 2026-12-15 (#4213 resolved): the transparent faces, spheres and instances collected apart and sorted in every frame with transparency; raytracer.advanced.backFaceColor and the fog of the raytracer in the fragment shaders, the fog within the tolerance of the raytracer's image. [log](exudynRevisionLog1.15.md#rg28-12)

#### **CLOSED_RG28.12.1** A transparent scene of large meshes: the depth sorting by a radix sort

#4226. Maintainer 2026-12-16: the Panda performance test gets extremely slow with transparency. 4 robots, 506k triangles: 60 frames/s opaque, 13 transparent; 24 ms of a frame in std::sort and a new vector of the sorted vertices. A stable radix sort of the bits of the depths, the sorted vertices in a buffer kept between frames. Further options, not planned: an index buffer sorted instead of the vertices; order-independent transparency (no sorting, the image slightly different). S.

Done 2026-12-16 (#4226 resolved): the radix sort and the buffer kept between frames; the frame 31 ms instead of 74 ms, 29 frames/s; the images unchanged. [log](exudynRevisionLog1.15.md#rg28-12-1)

#### **CLOSED_RG28.12.2** The transparent triangles sorted on the graphics card with Direct3D 11 and Metal, a test of transparency

#4233. Maintainer 2026-12-16: the renderer sorts by itself where the API has compute shaders; OpenGL (4.1) keeps the CPU sort. The transparent triangles in a GPU buffer uploaded with the graphics data, a stable radix sort in a compute pass, the draw by vertex pulling of the sorted indices; a switch forces the CPU sort. A test of transparency on both paths: overlapping quads in two orders against the blending computed in the test, a transparent instance and sphere, GPU against CPU. Design: docs/dev/design/modernRenderer.md section 13. M.

Done 2026-12-16 (#4233 resolved): the compute shaders in modernCompute.glsl (HLSL 5 and Metal), the transparent triangles of all systems collected before the pass of the frame, uploaded and sorted per system (histograms of blocks of 4096, a scan, a stable scatter ranked by masks per digit), an index buffer drawn with the mesh pipeline; special.renderer.sortOnGpu and numberOfGpuSortedTriangles; the same images as the CPU sort, 500k transparent triangles at 50 instead of 32 frames/s; test_rendererTransparency.py on the GPU and on WARP. Left: the triangles kept on the GPU while the data do not change. [log](exudynRevisionLog1.15.md#rg28-12-2)

### **CLOSED_RG28.13** Modern renderer M12: the materials of the raytracer, physically based shading

#4214. The full list of SC.renderer.materials, not only raytracer.material0-9; the material index in the alpha as the raytracer reads it. M.

Done 2026-12-15 (#4214 resolved): the full list of materials as rows of a float texture, shaded with the model of the raytracer (Phong highlights, not a physically based model: the images then match the raytracer's); reflectivity towards backgroundColorReflections, no mirror image, roughness or refraction. [log](exudynRevisionLog1.15.md#rg28-13)

### **CLOSED_RG28.14** Modern renderer M13: soft shadows from the light radius (PCSS)

#4215. M.

Done 2026-12-15 (#4215 resolved): percentage-closer soft shadows with the penumbra of the raytracer's light disk, active with lightRadius > 0 and raytracer.lightRadiusVariations > 1 (the defaults); compared with the raytracer without its smoothing. [log](exudynRevisionLog1.15.md#rg28-14)

### **CLOSED_RG28.15** Modern renderer M14: the shadow maps fitted to the visible part of the scene and snapped to their texels

#4216. S-M.

Done 2026-12-15 (#4216 resolved): the box of a directional light fitted to the visible part of the scene, its size quantized, its center snapped to the texels; the frustum of a positional light fitted unless the light lies in the visible part; the soft shadows averaged over a regular disk (no grain). Cascades for the depth of the visible part are not planned. [log](exudynRevisionLog1.15.md#rg28-15)

### **CLOSED_RG28.16** Modern renderer: the textures filtered, the shadows of positional lights

#4218, #4219. Maintainer 2026-12-15: found with the Franka scene (tmp/graphicsPerformance/frankaGraphicsPerformance.py, light0.position = [1,1,8,1]). The textures get mipmaps and anisotropic filtering, the edges of sharp texels (the checkerboard) smoothed over a pixel (#4218, built). The shadows (#4219): the depth bias in units of length at the receiver instead of the nonlinear depth of the map, with an offset along the normal; the near plane of a positional light from the bounding box of the scene; the visible part limited to that box; then cascades along the depth of the view for the close-ups. M.

Done 2026-12-15 (#4218, #4219 resolved): mipmaps and anisotropic filtering, the edges of sharp texels smoothed; the bias of the shadow map a length at the surface with an offset along the normal, the visible part the intersection of the view frustum with the box of the scene, split into up to 3 cascades in tiles of one map, the near plane of a positional light at the box; the penumbra from the harmonic mean of the blocker gaps, a golden-angle spiral. [log](exudynRevisionLog1.15.md#rg28-16)

#### **CLOSED_RG28.16.1** A renderer test of three scenes at three scales

#4217. Maintainer 2026-12-15: tmp/rendererTest/rendererScenes.py as python/testing/test_rendererScenes.py - a simple, a medium and a complex scene, scaled by 1e-3, 1 and 1e3, in views, zooms and settings that show the artefacts of the renderer (shadows, textures, depth, transparency), compared with references. graphics.Transform scales Text, Line and Circle (#4217), which the scaled scenes need. S-M.

Done 2026-12-15 (#4217 resolved): test_rendererScenes.py, the medium scene in 4 variants at scale 1 against references and at 1e-3 and 1e3 against scale 1, on the GPU, WARP and llvmpipe; the three scenes of tmp/rendererTest stay as the proposal to look at. [log](exudynRevisionLog1.15.md#rg28-16-1)

#### **CLOSED_RG28.16.2** The soft shadows under low lights and of thin distant blockers

#4222. Maintainer 2026-12-16, found with a spiral above the floor (tmp/rendererTest/lightScenes.py): with a light radius, a low light at the side casts no shadow, a large radius or a thin blocker high above the floor give holes and grain, the penumbra of a large light is capped too sharp. The depth of the receiver's plane at each sample instead of a bias growing with the slope; the blocker search on a chain of maps of the minimum depth, so that no blocker in the region is missed; the hard filter where none is found; the cap of the penumbra set against the raytracer. M.

Done 2026-12-16 (#4222 resolved): the plane of the face in the depth of the map at each sample; the minimum depths of 2^l texels (shadow_min, two R32F images) and 16 depths at geometric distances find the blockers, each counted within the region the light disk sees through it; the hard shadow without a blocker; caps 0.15, 64 points turned per pixel for a wide penumbra; the maps of all lights in one atlas, sampled by one function in a loop, so that the shader compiles in 0.26 s and the renderer starts in 1 s. [log](exudynRevisionLog1.15.md#rg28-16-2)

#### **CLOSED_RG28.16.3** The renderer test with soft shadows of thin distant blockers

#4223. Maintainer 2026-12-16: test_rendererScenes.py gets the scene of the spiral above the floor with a directional light (hard and with an angle), a high positional light with a large radius, a low light at the side and a light just above the spiral, at three scales. S.

Done 2026-12-16 (#4223 resolved): testRendererLightScenes, five lights at three scales, references from the GPU, passes on WARP. [log](exudynRevisionLog1.15.md#rg28-16-3)

#### **CLOSED_RG28.16.4** The raytracer: the shadows of a directional light cut off

#4224. Found with RG28.16.3: in the spiral scene the raytracer draws only an arc of the ring the spiral casts under the directional light, the modern renderer the full ring. The shadow ray of a directional light is limited to the distance between the hit point and the unit direction vector taken as a point; no limit (or the size of the scene) for it. S.

Done 2026-12-16 (#4224 resolved): the shadow ray of a directional light without a limit of its length (the attenuation distance unchanged); the ring of the spiral complete in the raytracer; a test of a sphere 20 above the floor in test_graphicsRegression.py. [log](exudynRevisionLog1.15.md#rg28-16-4)

#### **CLOSED_RG28.16.5** The renderer image tests: large aspect ratios, a longer spiral

#4228. Maintainer 2026-12-16: images of 1:20 and 20:1 in the scene tests; the spiral of testRendererLightScenes with more windings and a larger pitch, to show the shadows from close to far; the references re-recorded and looked at. S.

Done 2026-12-16 (#4228 resolved): the variants wide (800x40, zoomed in 4 times: a strip through the scene) and tall (40x800) of the medium scene with exportImages.imageSize, at three scales; the spiral of 5 turns from z = 1 to 4, the light above it at 4.6; the references looked at, pass on the GPU and on WARP; the scale comparison of lowSideSoft allows 2% (#4232, RG28.16.6). [log](exudynRevisionLog1.15.md#rg28-16-5)

#### **CLOSED_RG28.16.6** The soft shadow of a low side light on thin tubes differs with the scale

#4232. Found with RG28.16.5: lowSideSoft at scale 1e3 differs from scale 1 in 1.31% of the pixels (1e-3: 0.45%), single pixels on the tubes of the spiral in the penumbra of the turns above and along the edge of the shadow of the box; the comparisons near the threshold flip with the round-off. The cause found and a fix proposed to the maintainer, then the 2% of the test back to 1%. S.

Done 2026-12-16 (#4232 resolved): the cause the absolute 0.1 of the minimal near plane, which held above a scene size of 100; in the model-centric view the minimum is now 1e-3 of the scene, at most half the distance of the eye (approved by the maintainer 2026-12-16), so a scaled scene gives the same frustum - scales 1e-3 and 1e3 differ from scale 1 in at most 0.45% of the pixels, alike; the scale comparison of lowSideSoft back to 1%; the references unchanged. [log](exudynRevisionLog1.15.md#rg28-16-6)

#### **CLOSED_RG28.16.7** The renderer image test of scenes with a large aspect ratio

#4235. Maintainer 2026-12-16: a scene much longer in one direction than in the others (a rail or beam with small objects, 100:1 and more) gave problems in the old renderer depending on its size - the near and far planes, the depth resolution, the shadow map, the zoom to the box of the scene. test_rendererScenes.py gets such scenes, long along x and along z, at three scales, the whole scene and a close-up of one end, in the modern renderer with shadows and in the legacy renderer; the references looked at. S.

Done 2026-12-16 (#4240, #4241 resolved): the test in test_rendererScenes.py (testRendererLongScenes, modern and OpenGL 1.x): the rail of 20 x 0.1 x 0.1 on a strip with small boxes and spheres and a post at its end, along x and along z, the whole as ZoomAll fits it and a close-up of the end, three scales, the references looked at. ZoomAll in a model-centric perspective view fits the points with their depth (#4240), the references of the perspective scenes recorded again; the stripes of self-shadow: the slope cap of the bias 20 instead of 5 and the box of a directional light in steps relative to the scene (#4241); the legacy self-shadow at 1e3 within 3% at first, then #4242 resolved: the shadow offset of the OpenGL 1.x renderer in units of the depth resolution, the scales agree to the pixel and the test compares them at 1%. [log](exudynRevisionLog1.15.md#rg28-16-7)

### **CLOSED_RG28.17** RedrawAndGetImage without Start(): the modern renderer draws offscreen without a window

#4230. Maintainer 2026-12-16: an image of the scene in the calling thread, without a window and without the render thread - Direct3D 11 needs no window, OpenGL a hidden context (EGL on Linux without a display); for images of a simulation in scripts and on servers, and as the alternative to the raytracer for users who need fast images. After RG28.7.1, which makes the started renderer fast. M.

Done 2026-12-16 (#4230 resolved): RendererService::DrawImageWithoutWindow sets up the device and the modern backend in the calling thread on Direct3D 11 and Metal, the settings snapshot and the graphics data as for the raytracer, the scene fitted at the first image as by Start(); the device kept until Start() or a change of the software device or the samples; the same image as a started hidden window, about 1 ms per image after the first (0.8 s); OpenGL raises an error naming Start() with hiddenRenderWindow (EGL not done). Metal untested (RG28.10). [log](exudynRevisionLog1.15.md#rg28-17)

### **CLOSED_RG28.18** Renderer diagnosis in the status bar by CTRL+F2; the function keys macOS reserves

#4295, #4296. Maintainer 2026-12-20: a diagnosis of the renderer in the multi-line status bar, switched by CTRL+F2: at least the frames per second of the render window (lower than the rate of the graphics data updates when drawing takes longer), the total number of triangles and lines of the scene, the drawing mode (OpenGL 1.x, or the modern renderer on Direct3D 11, Metal or OpenGL); further quantities proposed. On macOS F3 and other function keys of the renderer are taken by the system: GUI.md says which, and that their functions are reached by the icon bar or the settings dialog. S-M.

Done 2026-12-20 (#4295, #4296 resolved): CTRL+F2 shows three lines in the status line of every view, in both renderers - the renderer and its device, window size and scaling; frames and graphics updates per second with their times; the triangles, lines, texts and instances drawn; the icon of the mouse coordinates reaches CTRL+F2 (CTRL) and CTRL+F3 (SHIFT), which macOS takes; SC.renderer.GetDiagnosis gives the dict, the counts also without a window; GUI.md lists the keys macOS takes. Proposed, not made: a setting view0.window.showRendererDiagnosis, further quantities (GPU time, memory, texture and mesh counts). [log](exudynRevisionLog1.15.md#rg28-18)

#### **CLOSED_RG28.18.1** The setting view0.window.showRendererDiagnosis

#4304. Maintainer 2026-12-20 (approved): the renderer diagnosis switched on from a script or the settings dialog, also on macOS, where CTRL+F2 may be taken; CTRL+F2 toggles the setting. S.

Done 2026-12-20 (#4304 resolved, sub-agent): `window.showRendererDiagnosis` of each view (default False) replaces the flag of the renderer; the render thread reads it from the settings snapshot, both renderers; CTRL+F2 and the icon bar switch it for the view of the key, so the diagnosis is per view; `GetDiagnosis()['shown']` is the setting, also without a window; GUI.md and rendererDiagnosisTest.py extended. [log](exudynRevisionLog1.15.md#rg28-18-1)

## **CLOSED_RG29** Modified Newton in the local frame

Maintainer 2026-12-17, after the evaluation of revision1.15 step RG13.15 (#2110): the group as designed in docs/dev/design/localFrameNewton.md, its questions decided there (section 4). The modified Newton keeps the Jacobian in a local frame given per node (CNode::GetLocalNewtonFrame) and per connector for its vector equations; the setting newton.modifiedNewtonLocalFrame switches to it, independently of useModifiedNewton. Stages 1-3 of the design note are RG29.1-RG29.3 and will be made; the stages 4-6 (frames assigned by objects, the open cases, the documentation) are decided after RG29.3.

Closed 2026-12-21 with RG29.11, the local frame the default: what is built is in docs/dev/internals/solvers.md section 10 and solver.md; docs/dev/design/localFrameNewton.md kept only the joints that turn by large angles (not seen to cost Jacobians) and is deleted (maintainer 2026-12-21, RG1.18). Open again 2026-12-21 for two findings of RG29.11: RG29.11.2 and RG29.11.3. Closed again 2026-12-21 with RG29.11.2-RG29.11.4.

Cleanup review 2026-12-19 ([log](exudynRevisionLog1.15.md#rg29-cleanup)): small fixes done (one block transformation for both solvers, the coordinates without a frame once per run, the IRK test 0.67 s in the suite); open for the maintainer before the group closes: the stages 4 and 5 of the design note (new steps or dropped) and the design note moved into docs/dev/internals/solvers.md.

Maintainer 2026-12-20: stage 4 (the point nodes of ObjectSolidFEM) is RG29.8, tried as suggested; stage 5 is RG29.9, reduced to special spring-dampers and the beams and plates - contact is difficult for the Newton iteration and stays out; the user documentation with a table of the items it acts on, and the design note into docs/dev/internals/solvers.md, are RG29.10. No estimate of the error between the steps in the step size control of the implicit Runge-Kutta solvers (RG29.7.6): it would hardly work in general and is needed only where sensors are evaluated between the steps.

Closed 2026-12-20 with RG29.8-RG29.10: the gates on the merged v2-dev (suite 622 and 134, pytest, checkAll); the fast module: suite 617 of 618 and 134, geometryTest.py differs by 6.3e-14 and got its AVX2 reference; performance tests 37.8 s fast, 44.8 s regular (reference 39.5 s and 48-51 s). Open, in docs/dev/design/localFrameNewton.md: the default of modifiedNewtonLocalFrame (the rule of the switch first; recommended after the release), single-element solids, Radau5 with joints on ObjectSolidFEM. [log](exudynRevisionLog1.15.md#rg29-closing)

### **CLOSED_RG29.1** Modified Newton in the local frame: the solver, the setting and the rigid body nodes

#4258. The setting (design note Q9), the relative transformation of residual and increment around the solve in CSolverBase::Newton, GetLocalNewtonFrame of NodeRigidBodyEP, NodeRigidBody2D and the positions of the Lie group nodes; the test model: the falling and the spinning chain of rigid bodies with springs, the counts of the evaluation reproduced. M.

Done 2026-12-17 (#2110, #4258 resolved): simulationSettings...newton.modifiedNewtonLocalFrame (switches to modified Newton by itself); CSolverBase::Newton applies dq = dR J0^-1 dR^T r with dR = T T0^-1 per block, T at the start of the step, T0 at the Jacobian update, a change of the blocks requests a Jacobian; CNode::GetLocalNewtonFrame with LocalNewtonFrame (up to three blocks, orthogonal or not) for NodeRigidBodyEP (R, L(p)), NodeRigidBody2D and the positions of NodeRigidBodyRotVecLG. The chains of chainTest.py reproduce the counts of the evaluation exactly (spinning chain 25 -> 1 Jacobians); the implicit Runge-Kutta solvers do not use it. The pytest test_localFrameNewton.py stands for the test models until RG29.4. [log](exudynRevisionLog1.15.md#rg29-1)

### **CLOSED_RG29.2** Modified Newton in the local frame: the joints

#4259. The rotation of a marker's body (none on the ground) and the transformation of a connector's 3-row vector blocks with the average frame of its moving markers (design note 3.3, Q5): ObjectJointRevoluteZ, PrismaticX, Spherical, Generic, Revolute2D; the test model: the redundant robot. M.

Done 2026-12-17 (#4259 resolved): CObjectConnector::GetLocalNewtonFrameEquations gives the rows of the equations that form a vector in the global frame - ObjectJointRevoluteZ, ObjectJointSpherical and ObjectJointGeneric (all translations constrained) rows 0-2, ObjectJointRevolute2D rows 0-1; ObjectJointPrismaticX needs none (its translations are in the frame of marker 0); the solver takes the marker rotation from the marker's node or the single node of its body, the average of the two moving markers. The robot reproduces the counts of the evaluation exactly (5 rev/s: 125 -> 3 Jacobians), with Lie group nodes 494 -> 1. [log](exudynRevisionLog1.15.md#rg29-1)

### **CLOSED_RG29.3** Modified Newton in the local frame: ANCF slope nodes and Tait-Bryan nodes

#4260. GetLocalNewtonFrame of NodePoint2DSlope1, NodePointSlope1, NodePointSlope12, NodePointSlope23 and NodeRigidBodyRxyz (the non-orthogonal GLocal^-1, none near the singularity); the test models: the ANCF pendulum, the Tait-Bryan robot. M.

Done 2026-12-17 (#4260 resolved): the slope nodes take the rotation of their slope (2D), the smallest rotation of the reference slope (NodePointSlope1) or their frame of the two slopes (NodePointSlope12/23) for the position and the slopes; NodeRigidBodyRxyz Glocal^-1 for the angles, none for abs(cos theta_1) < 0.05. The ANCF pendulum with an ObjectJointRevolute2D hinge reproduces the evaluation (675 -> 5 Jacobians), the Tait-Bryan robot 341 -> 19; ANCF cable and beam 3D 181 -> 1 and 254 -> 1. [log](exudynRevisionLog1.15.md#rg29-1)

### **CLOSED_RG29.4** The test models of the local-frame modified Newton into the regular tests

#4261. After the evaluation of RG29.3: the test models of RG29.1-RG29.3 into python/TestModels, the count of Jacobians in the checked result. S.

Done 2026-12-17 (#4261 resolved): the maintainer's preselection of four 3D models in python/TestModels/solvers/modifiedNewtonLocalFrameTest.py - a spinning chain of rigid bodies with springs, a robot with revolute joints, a hinged spinning ANCF cable and a clamped ANCF cable with large deformation; maxModifiedNewtonIterations = 6 (maintainer); the suite runs short versions with the local frame and counts a run above its bound of Jacobians as an error; run directly, the full models print full Newton, modified Newton and the local frame with the times and show the SolutionViewer; the table of the full runs in solver.md, the hint on maxModifiedNewtonIterations in the description of modifiedNewtonLocalFrame; test_localFrameNewton.py shortened (0.3 s). [log](exudynRevisionLog1.15.md#rg29-4)

### **CLOSED_RG29.5** The performance models with the local-frame modified Newton

#4262. After RG29.3: which performance models gain from newton.modifiedNewtonLocalFrame; the flag switched on in those. S.

Done 2026-12-17 (#4262 resolved): the implicit performance models and the FFRF test models run with the flag forced on and off; perfObjectFFRFreducedOrder.py gains most (5526 -> 1 Jacobians, 162936 -> 79790 iterations, 0.90 -> 0.38 s) and has the flag switched on (guarded for older versions); perfRigidPendulum.py gains as well (4.8 -> 3.2 s) but measures the overhead of a step and stays as it is; perf3DRigidBodies.py (a falling chain of 400 joints) and perfLargeMassSpringChain.py (one Jacobian anyway, 20 percent overhead) do not gain. ffrfRotorTwoDisksTest.py 7458 -> 1 Jacobians, 2.5-3.3 times faster. Found: CoordinateConstraint on the coordinates of a node with a frame makes it worse (#4265, RG29.6). solver.md says where it helps and where not. [log](exudynRevisionLog1.15.md#rg29-5)

### **CLOSED_RG29.6** The local-frame modified Newton: no frame for a node with a coordinate constrained by CoordinateConstraint

#4265. Found in RG29.5: a CoordinateConstraint on a coordinate of a node with a frame does not turn with the node, and the run needs more Jacobians than plain modified Newton (ffrfSpinUpSolidTest.py 1 -> 356 and 37 -> 365). Maintainer 2026-12-17: such a node gets no frame - rather not change the behaviour than move it into the wrong direction. S.

Done 2026-12-17 (#4265 resolved): CSolverBase::LocalFrameStartOfStep marks the ODE2 coordinates on which a constraint acts by a coordinate marker of a node - MarkerNodeCoordinate its coordinate, the other coordinate markers the whole node - and a block with a marked coordinate gets no frame; the other blocks keep theirs. ffrfSpinUpSolidTest.py: the reduced body (frame held by six CoordinateConstraints) 356 -> 1 Jacobians as with modified Newton, the hyper-reduced body 365 -> 37 (modified 37), the beam with the hub driven by CoordinateConstraint 470 -> 164 (modified 2476); the ANCF pendulum hinged by two CoordinateConstraints 105 -> 8 (modified 675), as its slope keeps the frame. Two pytest cases. [log](exudynRevisionLog1.15.md#rg29-6)

### **CLOSED_RG29.7** The local-frame modified Newton for the implicit Runge-Kutta solvers: a pre-evaluation

#4266. Maintainer 2026-12-17: the implicit Runge-Kutta solvers compute and factorize the stage Jacobian, s times larger than that of generalized-alpha, in every step, while they are accurate enough for larger steps; near their largest stable step size a rotating model needs many Jacobians. The options for the rotations suggested and tried on the existing test models, extended for this case; LobattoIIIA4 and RadauIIA3/5 in particular, all implicit Runge-Kutta methods measured. M-L.

Done 2026-12-19 (#4266 resolved; the step is closed with the group RG29: its cleanup review and the performance tests of both modules): the pre-evaluation by its five sub-steps - the stage Jacobian kept over the steps of the same size and turned with the node frames (1.5-3 times faster on the rotating models), with the variable step size, a new Jacobian within a step when the iteration does not contract, the example of the interpolated sensor output in solver.md, and RadauIIA3 and LobattoIIIC4GGL with automatic step size; the results in the logs of RG29.7.1-RG29.7.5. [log](exudynRevisionLog1.15.md#rg29-7)

#### **CLOSED_RG29.7.1** Constant step size: the stage Jacobian kept over the steps, turned with the nodes

The stage Jacobian kept over the steps with a contraction check, then turned: one rotation per node for all stages (at the start of the step), a rotation per stage (at the stage configurations), the Lie group nodes with their tangent operator; Jacobians, iterations and times at the largest stable step size.

#### **CLOSED_RG29.7.2** Variable step size

After RG29.7.1: the kept stage Jacobian with the step size control of the implicit Runge-Kutta solvers.

#### **CLOSED_RG29.7.3** A new Jacobian within a step when the Newton iteration does not contract

#4271. Found by RG29.7.1 (maintainer 2026-12-18): the stage Jacobian of a step is computed again when the contraction exceeds modifiedNewtonContractivity or after maxModifiedNewtonIterations, for all implicit Runge-Kutta methods; the largest step size at which the iteration converges, and the automatic step size of the cable with TrapezoidalGGL, measured. S-M.

#### **CLOSED_RG29.7.4** An example of the interpolated sensor output: LobattoIIIA4 at large steps against GeneralizedAlpha

#4276. Maintainer 2026-12-18: the section on the output of the solution and the sensors in solver.md with an example - a double pendulum, not chaotic, of different frequencies and visibly nonlinear; two sensors with LobattoIIIA4 at a large step (the interpolated line, markers at the steps), a fine reference, and GeneralizedAlpha at a coarse and a finer step; an example model for the user, cited from the section. S.

#### **CLOSED_RG29.7.5** RadauIIA3 and LobattoIIIC4GGL with automatic step size: 4 to 5 Jacobians and 14 iterations per step on an ANCF cable of 32 elements

#4277. Found by RG29.7.2: the damped cable of 32 elements, 1 s with automaticStepSize, takes 36 s with RadauIIA3 and 99 s with LobattoIIIC4GGL (5045 and 8938 steps, 4 to 5 Jacobians per step), with and without the local frame, against about 1 s with Radau5 and LobattoIIIA4; why the Newton iteration does not converge there and the steps are so small. S-M.

#### **CLOSED_RG29.7.6** The output of the implicit Runge-Kutta solvers between the steps: errors 2-3 times those at the steps for LobattoIIIA4 with joints

#4294. Maintainer 2026-12-19 on the figure of solverOutputInterpolation.py: the interpolated angular velocity of LobattoIIIA4 at h=0.08 wiggles between the steps; investigated against refined solutions on more test cases, the cause and a solution proposed. S-M.

Done 2026-12-19 (#4294 resolved): the interpolation is right; the solution of LobattoIIIA4 between its steps has 2-3 times the error at the steps where joints constrain the bodies (its inner stages), Radau5 1.0-1.2, without constraints 1.0; nothing better found than a smaller step or Radau5. solver.md and solverOutputInterpolation.py say it and show the check with half the step size (0.019 instead of 0.2 rad/s) and Radau5 at 0.04 s (0.015 rad/s). An estimate of the error between the steps in the step size control is left to the maintainer; the maintainer decided on 2026-12-20 not to make it. [log](exudynRevisionLog1.15.md#rg29-7-6)

### **CLOSED_RG29.8** Modified Newton in the local frame: the frames of the point nodes of ObjectSolidFEM

#4297. Stage 4 of docs/dev/design/localFrameNewton.md (section 3.5, Q8), maintainer 2026-12-20: tried as suggested - one best-fit (Kabsch) rotation per body first, measured on the Hex8 rotor of the evaluation against the counts there; then per node the polar factor of the summed deformation gradients of the elements at the node, kept only if it gains over the body rotation; a node of several objects takes the frame of the first. The test model with the count of Jacobians. M.

Done 2026-12-20 (#4297 resolved): CObject::GetLocalNewtonFrameNodes, called once per step; ObjectSolidFEM gives each point node the polar factor of the deformation gradients of its elements (the mass-weighted best-fit rotation of the mesh where it fails), none with linearKinematics; per node gains over the body rotation (200 rad/s, 816 unknowns: 0.33 against 0.60 Jacobians per step); a marker on mesh nodes takes the mean of their rotations, so a rotor held by a joint needs 1 Jacobian instead of 0.3 per step. Free Hex8 bar, 50 rad/s: 816 -> 1 Jacobians, 1.31 -> 0.40 s; Radau5 and LobattoIIIA4 500 -> 1. [log](exudynRevisionLog1.15.md#rg29-8)

### **CLOSED_RG29.9** Modified Newton in the local frame: special spring-dampers, beams and plates

#4298. Stage 5 of docs/dev/design/localFrameNewton.md, reduced by the maintainer 2026-12-20: contact stays out. The spring-dampers whose Jacobian is fixed in space or rotates differently from the nodes (CartesianSpringDamper with stiffness per axis, RigidBodySpringDamper with a rotational stiffness to the ground, CoordinateSpringDamper, a global anisotropic damper; Q6, Q7) and the beams and plates (ObjectBeamGeometricallyExact, ANCF 3D cables and beams, the ANCF plates) measured with and without the local frame; where they lose the gain, the item gets what it needs, else the result is documented. M.

Done 2026-12-20 (#4298 resolved): no C++ change needed - every node of the beams and plates gives a frame; rotating beams and plates 1-4 Jacobians instead of 150-500 (30-50 percent less time); spring-dampers with a part fixed in space keep the gain while it is small against m/h^2, about even where comparable (stiff anisotropic bearings at large steps), documented in solver.md with a table; the static solver gains only where the structure turns more than it deforms; the update rules left at their defaults. modifiedNewtonLocalFrameTest.py with a rotor blade of geometrically exact beams, a rotor on anisotropic bearings and the static solver. On the default: the numbers support True for time integration, but True switches modified Newton on by itself (Q9) - the maintainer decides. [log](exudynRevisionLog1.15.md#rg29-9)

### **CLOSED_RG29.10** Modified Newton in the local frame: the items it acts on in solver.md, the design note into the internals

#4299. Maintainer 2026-12-20, after RG29.8 and RG29.9: solver.md gets a table of the nodes, objects and connectors with what the local-frame modified Newton does for each (a frame, rows of the equations, nothing, or no frame by rule); what is built moves from docs/dev/design/localFrameNewton.md into docs/dev/internals/solvers.md, and the design note keeps only what remains open (or is deleted, with the maintainer's approval). S.

Done 2026-12-20 (#4299 resolved): solver.md, item 6 of the Newton iteration, with the table of the items; docs/dev/internals/solvers.md section 10 (the method, the solver functions, nodes, connectors and markers, the implicit Runge-Kutta solvers, the decisions); localFrameNewton.md reduced to what is open (the default, what is not covered), its measurements moved into the log. [log](exudynRevisionLog1.15.md#rg29-10)

### **CLOSED_RG29.11** modifiedNewtonInLocalFrame acts only where modified Newton is used, measured as the default

#4305. Maintainer 2026-12-20: the rule changed first - the setting acts only where the solver uses modified Newton and no longer switches it on - and the setting renamed modifiedNewtonInLocalFrame (not released yet, no deprecation); then the default True measured on the test suites with the iterations and Jacobians per test model (RG29.11.1); the maintainer decides on the default after the measurement, in favor of switching completely. M.

Implemented 2026-12-20 (sub-agent), the default open for the maintainer: renamed newton.modifiedNewtonInLocalFrame; it acts only with useModifiedNewton (also in the implicit Runge-Kutta solvers); the committed default stays False. Measured with True: the Jacobians of the test models 1169275 -> 883493, the iterations 9573192 -> 10190851; 115 test models and 13 mini examples move beyond their tolerances (45 below 1e-10, 13 above 1e-4, several by counts or internal checks); fewer Jacobians e.g. ffrfRotorTwoDisksTest 14969 -> 13, lyapunovExponentTest 292922 -> 21242 (iterations x2.6); more in the journal bearing models (journalBearingTemperatureTest 5 -> 40001, 2 times slower), bicycleLinearizationTest 7 -> 422, bricardMechanism 6 -> 151. [log](exudynRevisionLog1.15.md#rg29-11)

Maintainer 2026-12-20, after the measurement: the default becomes True; first the journal bearing and rolling disc models, which need many more Jacobians with it, are checked and improved; then the references are re-recorded. The measurement files are kept in tmp/RG29.11_measurement.

Done 2026-12-21 (#4305 resolved, sub-agent): modifiedNewtonInLocalFrame True by default; the nodes of rolling discs, ObjectConnectorRollingDiscPenalty, ObjectContactConvexRoll and journal bearings keep the fixed frame (their law is fixed in a frame the body spins against), so these models need as few Jacobians as with False; a joint takes the average of its marker rotations nearer to the kept Jacobian (no jump at half a turn: serialRobotTSD.py diverged, bricardMechanism 151 -> 6 Jacobians); Jacobians of the test models 1169275 -> 839103; 98 test models and 11 mini examples re-recorded within the Newton tolerance or with contact; six FEM and user item tests compare with False. [log](exudynRevisionLog1.15.md#rg29-11b)

Closed again 2026-12-21 with RG29.11.4.

#### **CLOSED_RG29.11.1** Solver statistics in exudyn.diagnostics, per test model in the overview of the suite logs

Done 2026-12-20 (#4306 resolved, sub-agent): exu.diagnostics.solverStatistics counts solves, steps, rejected steps, Newton iterations, Jacobians and discontinuous iterations of every solve (no records, not in Summary; Reset clears); runTestSuite.py writes "it / jac" and the reference counts in both overview tables, with totals, also in parallel; --record-statistics writes runTestSuiteRefStatistics.py (recorded with modifiedNewtonInLocalFrame False), --statistics-json and --compare-statistics on request; solverStatisticsTest.py. [log](exudynRevisionLog1.15.md#rg29-11-1)

#4306. Maintainer 2026-12-20: a diagnostics category solverStatistics with the counts of every solve (solves, steps, Newton iterations, Jacobians, discontinuous iterations, rejected steps), Reset as the other categories; runTestSuite resets it per test model and mini example and writes iterations / Jacobians (as "2100 / 54") into the overview of the logs, with a column of reference counts recorded first with modifiedNewtonInLocalFrame=False; a JSON of the counts only on request, for comparisons. M.

#### **CLOSED_RG29.11.2** The Jacobian of connectors on rigid-body markers with the derivative of the angular velocity

#4319. Found by RG29.11: full Newton fails on python/Examples/serialRobotTSD.py from t=0.048, also without the local frame; ConnectorJacobianODE2RigidMarkers leaves out d(omega)/dq, which matters for stiff torsional spring-dampers (a finite-difference check off by 58000 against entries of 170000). Maintainer 2026-12-21: raise and fix. M.

Done 2026-12-21 (#4319 resolved, sub-agent): the connector Jacobians of rigid and position markers add J^T df/dv dv/dq (the marker velocities by the coordinates at fixed velocities) in the AD and the numerical chains, and the AD chain keeps the marker's omega_local off the unit sphere of the Euler parameters (this broke serialRobotTSD.py); full Newton on serialRobotTSD.py converges (1828 iterations); a connector Jacobian 1.3-1.6 times as long; test_systemJacobians at velocities and off the unit sphere, serialRobotFullNewtonTest.py; 16 references within the Newton tolerance, roboticsMobileKinematicsTest (friction iteration at its maximum) and scissorPrismaticRevolute2D (its result counts the iterations; now equal to the numerical Jacobian value) beyond. [log](exudynRevisionLog1.15.md#rg29-11-2)

#### **CLOSED_RG29.11.3** The local frame of ObjectJointCurve and ObjectJointCurve2D from the frame of their equations

#4320. Found by RG29.11: jointCurve2DTest needs 76 more Jacobians with the local frame. Maintainer 2026-12-21: the joints take the frame in which their equations and forces are written; possibly the equations can be written in another frame that fits the local frame better; checked and measured, changed where it gains. M.

Done 2026-12-21 (#4320 resolved, sub-agent): a connector may give a frame of its own (GetLocalNewtonFrameRotation): ObjectJointCurve the curve frame at s, ObjectJointCurve2D the rotation of the tangent; their position rows turn with it and a mass point of marker 0 without a frame of its own turns with it as well; the curve joint models 4433 -> 1678 Jacobians (a helix 1723 -> 7); rewriting the equations in the curve frame not done (the multipliers would change meaning); a hanging ANCF cable with a sliding mass needs about 30 % more Jacobians with the local frame (its slopes turn by deformation). [log](exudynRevisionLog1.15.md#rg29-11-3)

#### **CLOSED_RG29.11.4** The rotation rows of rigid connector Jacobians on NodeRigidBodyRotVecLG

#4332. Found by RG29.11.2: on NodeRigidBodyRotVecLG the rotation rows of TorsionalSpringDamper and RigidBodySpringDamper differ from the system-wide Jacobian by 3.5-6 %, also without damping; translational connectors agree. Probably the derivative of the rotation Jacobian of the Lie group marker against the local composition. M.

Done 2026-12-21 (#4332 resolved, sub-agent): the cause was the node: CNodeRigidBodyRotVecLG::RotationVectorGTv_q differentiated A^T v by an additive change of the rotation vector instead of the local composition the solver uses; it returns skew(A^T v); the rotation rows agree to 3e-7 (were 4.5-8.8e-2); test_systemJacobians.py with two Lie group models; no test model moves; full Newton on stiff rotational springs 2001 -> 1476 iterations. [log](exudynRevisionLog1.15.md#rg29-11-4)

## **OPEN_RG30** exudyn.geometry: CAD geometry, imported and generated

Maintainer 2026-12-18: the module of docs/dev/design/CADgeometry.md (its decisions G1-G11), with two features - the import of geometry, mainly from STEP files, and the generation of geometry in a script - on netgen.occ as the first backend. It starts with an evaluation of the netgen.occ API, whose documentation is sparse.

Maintainer 2026-12-21: the group stays open for the improvements of the viewer and of the CAD demo by the maintainer and colleagues (RG30.17); at its closing the cleanup review (CODING_STYLE.md, Working principles; what is built moves from CADgeometry.md into docs/dev/internals).

### **CLOSED_RG30.1** The netgen.occ API evaluated by systematic models from simple to complex, documented feature by feature

#4278. Maintainer 2026-12-18: in tmp/netgenOCC, models from simple to complex geometries with many OCC features (primitives, 2D sketches and wires, extrusion, revolution, sweep, loft, booleans, fillets and chamfers, transformations, selections and names, STEP and BREP, mass properties, meshing); every geometry exported at least as STL and shown in one Exudyn scene with a text per geometry, for the maintainer to check; a documentation of the single features, more complete than the netgen.occ documentation; the structure of the module (one file or a package for import and generation) proposed. M-L.

Done 2026-12-19 (#4278 resolved): 14 scripts in tmp/netgenOCC with 226 checks and 85 geometries in one scene; docs/dev/design/netgenOCC.md, the reference by feature with checked code blocks; CADgeometry.md: the package (G12), optional dependencies (G13), backends and the switch to OCP, showing a geometry without a mesh and the viewer, saving (STEP, ToDict), file formats, the test set (NIST, OCCT, GrabCAD in tmp), the steps RG30.2-RG30.6. [log](exudynRevisionLog1.15.md#rg30-1)

### **CLOSED_RG30.2** The core of exudyn.geometry with the netgen.occ backend: Geometry, entity table, selections, STEP import and export

#4279. CADgeometry.md sections 5 and 12.2. Maintainer 2026-12-19: the package exudyn.geometry with geometryCore.py (the backend contract, numpy only) and netgenBackend.py (G12): `Geometry` with the entity table (surface types from `DumpJson`), `Selection` with the queries and `Expect`, `Describe`/`Summary`; `ImportSTEP`, `ImportBREP`, IGES, `SaveSTEP` with units, `ToDict`/`FromDict`; `MassProperties`; test models with generated parts, skipped without netgen. L.

Done 2026-12-19 (#4279 resolved): the package exudyn.geometry with geometryCore.py (the backend contract `GeometryBackend`, `Geometry` with the entity table, ids ordered by position, `Selection` with the queries, `Expect`, `Sorted`, names, colors and mesh sizes; `Describe`, `Summary`), netgenBackend.py (surface and curve types from the DumpJson text, the parameters by evaluation of the located surface), `ImportSTEP`/`ImportIGES`/`ImportBREP` with units and upper-case extensions, `SaveSTEP`, `ToDict`/`FromDict`, `MassProperties`; the test model TestModels/geometry/geometryTest.py, skipped without netgen; the manual chapter geometry.md. [log](exudynRevisionLog1.15.md#rg30-2)

### **CLOSED_RG30.3** The graphics of a geometry: tessellation with normals, feature edges and colors by name

#4280. CADgeometry.md G10 and section 5.6. Maintainer 2026-12-19: `geo.GraphicsData()` from the OCC tessellation with the normals of the exact surface and the face of each triangle, the feature edges as lines, colors by name; `RenderImage` without a window. M.

Done 2026-12-19 (#4280 resolved): `Geometry.Tessellate` (points, normals of the exact surface, triangles oriented by the normals, the face of each triangle, the edges as segments) and `Geometry.GraphicsData` (colors by name or per face, feature edges); `RenderImage` without a window. [log](exudynRevisionLog1.15.md#rg30-3)

### **CLOSED_RG30.4** GeometryViewer: checking a geometry in a temporary MainSystem

#4281. CADgeometry.md section 5.6. Maintainer 2026-12-19: `exudyn.geometry.GeometryViewer` in geometryViewer.py, in the style of `AnimateModes`: parts (or faces) as ground objects of a temporary `MainSystem`, selectable; a list of the parts with show, hide, transparent, color and names as labels; an explosion view; tmp/netgenOCC/showAll.py becomes its example. M-L.

Done 2026-12-19 (#4281 resolved): geometryViewer.py with `GeometryScene` (parts, faces or geometries as ground objects of their own SystemContainer, explosion, names as labels) and `GeometryViewer` (renderer and a tkinter dialog: show, hide, transparent, color, names, explosion); the example geometryViewerDemo.py instead of tmp/netgenOCC/showAll.py. The dialog is not tested by the suite (no windows). [log](exudynRevisionLog1.15.md#rg30-4)

### **CLOSED_RG30.5** The checked generation functions and the rigid body from a geometry

#4282. CADgeometry.md sections 5.4 and 12.1. Maintainer 2026-12-19: generation through the module (`eg.Box`, ..., booleans on `Geometry`, the WorkPlane wrapped) with one angle unit and the crash cases of netgenOCC.md section 19 caught; `MassProperties` and `GraphicsData` into `CreateRigidBody`, joint axes and positions from named cylinders and planes. M-L.

Done 2026-12-19 (#4282 resolved): `Box`, `Cylinder`, `Sphere`, `Cone`, `Torus`, `ExtrudePolygon`, `RevolvePolygon` (named edges, holes, angles in radians), the operators `+ - *`, `Move`, `Rotate`, `Fillet`, `Chamfer` with the guards against the crash cases; `RigidBodyParameters` for `CreateRigidBody`, `Selection.Axis` for the joints; checked by a pendulum on a named bore. [log](exudynRevisionLog1.15.md#rg30-5)

### **CLOSED_RG30.6** The import of the STEP test set: names, units and assemblies per CAD system

#4283. CADgeometry.md section 5.9. Maintainer 2026-12-19: the NIST and OCCT files of tmp/stepTestSet and the assemblies of tmp/stepSamples (GrabCAD) read, shown in the viewer, the times measured; the product structure of assemblies (`OCCGeometry.GetAssemblyTree`) to parts with names and placements. M.

Done 2026-12-19 (#4283 resolved): `Geometry.Parts()` with product names (from the STEP text), instances, assembly paths, solids and placements, the solids named by their part, the CAD system in `Describe`; `parts='parts'` in the viewer; the 40 files of the test set and the 6 assemblies read (two NIST files refused with a clear error instead of a crash), raytraced images of three assemblies checked; the table about 1.5 times faster (`Properties`), the tessellation on a copy in millimeters (BRepMesh crashed in meters), a coarser angle for large assemblies; the evaluation of FEM interfaces chosen on the geometry (CADgeometry.md 5.10). [log](exudynRevisionLog1.15.md#rg30-6)

### **CLOSED_RG30.7** The contact pairs of an assembly: touching faces of different solids with kind, gap and a suggested coupling

#4284. CADgeometry.md section 5.10. Maintainer 2026-12-19: `Geometry.ContactPairs(tolerance)` from the entity table - planes with opposite normals in one plane, coaxial cylinders, cones and spheres with equal radii or a clearance, other types by the distance of the backend; per pair the kind, the gap and a suggested coupling (tie, joint, interface pair); tested on generated assemblies. S-M.

Done 2026-12-19: `Geometry.ContactPairs(tolerance, clearance)` (planar, cylindrical, spherical, conical, other surfaces, shared faces of Glue) with gap, common area, point, axis and the suggested coupling, faces meeting along an edge excluded by the common face of the backend; `DescribePairs`; `Assembly(geometries, glue)` for assemblies built in a script; the test model geometryContactPairsTest; CAT excavator 0.1 s, OneStrokeEngine 1.4 s, Jez_gearbox 44 s (553 pairs of 9720 faces), ACE Excavator 23 s. [log](exudynRevisionLog1.15.md#rg30-7)

### **CLOSED_RG30.8** Picking faces in the GeometryViewer: names and FEM roles printed as script lines

#4285. CADgeometry.md section 5.10. Maintainer 2026-12-19: a click selects a face (`mouseSelectionItemID` of the renderer state), the dialog names it and assigns a role (RBE2, RBE3, FlexibleIE, fixed, load, tie partner), shows the pairs of `ContactPairs` with their suggested coupling, and prints the query, the name and the dict of the roles for the script. M.

Done 2026-12-19: `FaceRoles` (SetFace, SetPair, Script: a query with `.Name` per face and the dict `femRoles`, joints with point and axis), `Selection.Query` (the expression that selects an entity again, checked by running it); `GeometryViewer(geo, parts='faces', pairs=pairs)` with the picked face (double click: name, role), the pairs (use, coupling, show) and 'print script'; the script run on a copy in the test model; the dialog itself not tested by the suite. [log](exudynRevisionLog1.15.md#rg30-8)

### **CLOSED_RG30.9** The documentation of exudyn.geometry for people and for AI tools: the workflows by task, short examples and complete ones

#4287. Maintainer 2026-12-19: a documentation part of its own that explains what people do with the module - importing and checking a STEP file, naming faces and choosing interfaces, assemblies and contact pairs, rigid bodies and joints, the way to FEM - with short examples per task, and complete examples that AI tools take as templates, for the exudyn.geometry interface. M.

Done 2026-12-19: geometry.md by task (units, import and check, building, naming faces, assemblies and pairs, interfaces and FEM roles, rigid bodies and joints, meshing, formats), the table of complete examples and the rules for scripts for people and AI tools; the new example geometryAssemblyPendulum.py. [log](exudynRevisionLog1.15.md#rg30-9)

### **CLOSED_RG30.10** The multibody model of an assembly: rigid bodies of the tied parts, the fixed parts as ground, joints from the contact pairs

#4288. CADgeometry.md section 5.10. Maintainer 2026-12-19 (approved): `CreateMultibodyModel(mbs, geometry, density, pairs, ground)` - the solids tied to each other and the solids of a part form one rigid body with exact mass, inertia and graphics, the solids named as ground are fixed, the pairs with the coupling 'revolute' or 'spherical' become joints, one per two bodies (a shaft in two bearings: one revolute joint), the other pairs are listed as skipped; the mass properties and the graphics of a subset of the solids. M.

Done 2026-12-19 (#4288 resolved, the switches of the couplings in RG30.10.1): multibodyModel.py with `CreateMultibodyModel` (bodies by union-find over tie pairs, parts and ground; one joint per two bodies; densities by name; skipped pairs with reasons), `MassProperties` and `RigidBodyParameters` with `solids=`; the test model geometryMultibodyTest (a double pendulum of seven parts); on Jez_gearbox the default couplings tie all parts to the housing - RG30.10.1. [log](exudynRevisionLog1.15.md#rg30-10)

#### **CLOSED_RG30.10.1** Switches for the suggested couplings of ContactPairs, refined on test assemblies

#4290. Maintainer 2026-12-19: the default stays (touching coaxial cylinders 'tie', with a clearance 'revolute'), refined in tests on real assemblies later; switches for certain cases (a shaft longer than its bore, equal radii of a CAD bearing, planes with a gap), so that the preselection resolves most cases right away. M.

Done 2026-12-19 (#4290 resolved; maintainer: the three proposed switches): `ContactPairs(couplings=...)` with the switches 'looseFit' (a cylinder pair with a gap of at least looseFit times the radius is 'tie': screws in clearance holes), 'shaft' (touching cylinders where the solid inside reaches beyond the outer face on both sides, or on one side by more than two diameters), 'cylinder' (all touching cylinders) and 'thrust' (touching planes normal to a revolute axis that would tie its two sides into one body); couplings='machine' = looseFit 0.01, shaft 'revolute', thrust 'contact'; `CreateMultibodyModel` draws coarser above 2000 faces (angle 0.5, as the viewer) and lists the bodies without a joint. Jez_gearbox: 4 rotating shafts with their gears, keys, nuts and washers, 248 solids fixed, the model in 26 s instead of 115 s; OneStrokeEngine: the crankshaft rotates (its big end has a gap of 5 mm, no bearing shell drawn); the machine of geometryMultibodyTest checks the switches. [log](exudynRevisionLog1.15.md#rg30-10-1)

### **CLOSED_RG30.11** The shapes of netgen.occ kept in millimeters, every function in meters

#4289. Maintainer 2026-12-19 (approved): OCC and netgen are tuned for millimeters (the absolute tolerances of booleans, fillets and BRepMesh; the tessellation crashed in meters); the netgen backend keeps imported and generated shapes in mm and converts at its functions; `Geometry(shape, unit=...)` for shapes built in a script, `ToDict` with the unit of the BREP text. S-M.

Done 2026-12-19: the netgen backend in millimeters with `lengthUnit`, the tessellation on the shape itself (ACE Excavator tessellated, it crashed before), `Distance` on copies in meters (8 times faster for B-splines), `Geometry(shape, unit)`, `ToDict`/`FromDict` with `lengthUnit`; the test models change by 1e-13. [log](exudynRevisionLog1.15.md#rg30-11)

### **CLOSED_RG30.12** GeometryViewer dialog: a table of the faces and pairs with scaled fonts, responsive, a pick in the render window selects the row

#4291. Maintainer 2026-12-19, after trying GeometryViewerDemo.py: the fonts of the dialog are tiny on a laptop (the display scaling of the visualizationSettings dialog missing); the dialog seems not responsive (its event loop compared with the solution viewer and the settings dialog); a table as in the visualizationSettings dialog with a vertical scroll bar, the choices in columns (more choices later), and a face clicked in the render window jumps to its row (a callback of the renderer for the mouse selection). The geometry test models open the viewer or the renderer when run as a script, and an example lets the maintainer try the face picking by hand. M.

Implemented 2026-12-19, open for the maintainer's check by hand ([log](exudynRevisionLog1.15.md#rg30-12)): the dialog in the display scaling and font of the Exudyn dialogs, a table of the parts (show, transparent, color, name, role; a click on a cell changes it) and of the pairs (use, coupling), the render window served by DoIdleTasks in the loop of the dialog, a face double-clicked in the render window selects its row; checked off screen only. The example geometryFacePicking.py; the geometry test models open the viewer as a script, and the recent test models of graphics, robotics, fem and ffrf show their model where it makes sense.

Maintainer's check 2026-12-20 with geometryFacePicking.py: the double click works; the changes in the dialog reached the render window only at the next zoom (fixed: GeometryScene.Update sends the redraw signal), 26 named colors instead of 9; the interface is not self-explanatory. The revised concept - parts with their faces as a tree, per-part settings and body types, several rows assigned at once, couplings by part pair, a help button in four dialogs, a model description saved as JSON - is CADgeometry.md section 5.11, with four steps proposed and the questions G14, G15; a prototype of the workflow on five assemblies in tmp/geometryModels. [log](exudynRevisionLog1.15.md#rg30-12-check)

Closed 2026-12-20: the maintainer checked the redraw by hand; the revised concept continues in RG30.13-RG30.16, decided by the maintainer: the dialog on Qt through a compatibility module for PySide6, PyQt6 and PyQt5 (the binding already imported first); G14 yes (a JSON file beside the script, with queries), G15 yes (ffrf and fem refused until RG30.16 builds them); the more transparent faces and further view options (edges, tessellation) in a panel of the dialog; the renderer may get what the interaction needs, and the access to the parts and faces may be revised where a better way shows. The demo of RG1.16.8 is decided after the new viewer is tried.

### **CLOSED_RG30.13** GeometryViewer on Qt: a compatibility module for PySide6, PyQt6 and PyQt5, and a help button

#4300. Maintainer 2026-12-20, CADgeometry.md section 5.11: a small module that takes the Qt binding already imported, else the one named by QT_API, else PySide6, PyQt6, PyQt5, and smooths their differences for the classes used; the GeometryViewer dialog on it, the tkinter dialog not developed further; a help button with a Markdown help, the helper usable by the other dialogs (SolutionViewer, visualizationSettings, AnimateModes); an offscreen test of the dialog with each installed binding. M.

Done 2026-12-20 (#4300 resolved): exudyn.misc.qtCompat (the binding already imported, else QT_API, else PySide6, PyQt6, PyQt5; the scoped enums in all three; ShowHelp as Markdown); the GeometryViewer dialog on it in geometry/geometryDialog.py, the tkinter dialog removed; '?' buttons with help texts in the settings dialog, AnimateModes and SolutionViewer (tkinter, GUI.HelpButton); test_geometryDialog.py offscreen per binding. In venvExuP313 the Qt6 DLLs of conda break pip's PySide6 and PyQt6, and the module takes PyQt5 there. [log](exudynRevisionLog1.15.md#rg30-13)

#### **CLOSED_RG30.13.1** allExudynModulesTest.py without Qt or netgen

#4308. Found in the WSL run of RG5.29 (2026-12-20): without a Qt binding or netgen, as in the manylinux container, the import of qtCompat, geometryDialog and netgenBackend fails the test, and exudev linux returns 1. S.

Done 2026-12-20 (#4308 resolved): the test skips the modules of a missing Qt binding or netgen, as it does for tkinter. [log](exudynRevisionLog1.15.md#rg30-13-1)

#### **CLOSED_RG30.13.2** Settings dialog: the help window in front of the dialog, which stays on top

#4309. Maintainer 2026-12-20: the '?' button of the settings dialog opens its help behind the dialog, which is always on top, so the button seems to do nothing. S.

Done 2026-12-20 (#4309 resolved): GUI.ShowTextHelp makes the help window topmost when its dialog is, and focuses it. [log](exudynRevisionLog1.15.md#rg30-13-2)

### **CLOSED_RG30.14** GeometryViewer: the parts as a tree with their faces, several parts assigned at once, couplings by part pair, view options

#4301. Maintainer 2026-12-20, CADgeometry.md section 5.11: the parts as a tree with their faces (show, transparency, color, body type per part and per face group), several selected parts assigned in one panel, explosion by part or by face, the couplings per part pair, a panel of view options (the transparency, edges, the tessellation, the explosion); a pick in the render window selects in the tree. M-L.

Done 2026-12-20 (#4301 resolved): GeometryScene with settings per part and per face, the tessellation cached and sorted by face, FaceAt and Highlight; the dialog with a tree of parts and faces, multiple selection with an apply panel, the pairs by part pair, explosion by part or face, a transparency slider and a window of view options, the isometric start view; the face of a double click from SC.renderer.GetSelectionPosition (new, both renderers, exact in the modern one). Jez_gearbox (257 parts): an update of one part 5 ms, of all 0.36 s. [log](exudynRevisionLog1.15.md#rg30-14)

#### **CLOSED_RG30.14.1** GeometryViewer dialog: fonts by the display scaling, the show of a part passed to its faces, transparency on by default

#4310. Maintainer 2026-12-20, trying the viewer: parts of the text much smaller than in the settings dialogs, which follow the display scaling; show of a part does not switch its faces, while transparency does; transparency on for all parts by default. S.

Done 2026-12-20 (#4310 resolved): PyQt5 on Windows divided the system font by the display scaling (4.7 points); qtCompat.Application sets Segoe UI 9 points as Qt6, ScaleFont applies dialogs.fontScaling; show and transparent of a part drop the faces' own values; parts start transparent, with the opacity 0.3 (maintainer 2026-12-21). [log](exudynRevisionLog1.15.md#rg30-14-1)

#### **CLOSED_RG30.14.2** GeometryViewer dialog in a QApplication made by a console (Spyder): one font, sliders by the font

#4311. Maintainer 2026-12-21, after RG30.14.1: started from Spyder, the dialog with PyQt5 still shows tiny texts on buttons, labels and fields, while from a console it is right. S.

Done 2026-12-21 (#4311 resolved): the QApplication of the Spyder kernel is made without the display scaling of Qt5, its font the system font divided by the scaling (2.75 points at 300 %); the dialog sets its own font (qtCompat.DialogFont, Segoe UI 9 points with PyQt5 on Windows, times dialogs.fontScaling) before its widgets, the menus and the view window take it, the sliders are sized by the font. Grabbed with an application made like Spyder's and with the display scaling: the same layout. [log](exudynRevisionLog1.15.md#rg30-14-2)

### **CLOSED_RG30.15** GeometryViewer: the model description as a dict, printed and saved as JSON beside the script

#4302. Maintainer 2026-12-20, G14: the parts, faces and pairs with their settings in a model description with queries instead of ids, printed and saved as JSON beside the script, read again by the viewer and by CreateMultibodyModel(description=...); ffrf and fem parts refused until RG30.16 (G15); the workflow of tmp/geometryModels on five assemblies as the test. M.

Done 2026-12-20 (#4302 resolved): exudyn.geometry.ModelDescription - parts, faces and couplings by queries (Selection.QueryArgs, Geometry.Select), a coupling only where it differs from the suggestion, by part pair; JSON (Save/Load), Script, BodiesText; CreateMultibodyModel(description=...) refuses ffrf and fem (G15); GeometryViewer(fileName=...); geometryModelDescriptionTest.py in the suite; the five assemblies of tmp/geometryModels on the API. [log](exudynRevisionLog1.15.md#rg30-15)

### **CLOSED_RG30.16** CreateMultibodyModel: FFRF reduced and nonlinear FEM bodies from the model description

#4303. Maintainer 2026-12-20, CADgeometry.md section 5.11: parts with the body type ffrf or fem become reduced FFRF bodies or nonlinear ObjectSolidFEM bodies, meshed by netgen, with their interfaces from the faces with roles. L.

Maintainer 2026-12-20: L5 of FEMredesign.md (the named sets of the FEMmodel) is built, so nothing blocks MeshFromGeometry (G8): it is built first, then the two body types.

Done 2026-12-21 (#4303 resolved, sub-agent): FEMmodel.MeshFromGeometry (netgen Tet4/Tet10 in meters, an element set per solid, surface and node sets per face name, metaData['geometry']); CreateMultibodyModel builds 'ffrf' parts as ObjectFFRFreducedOrder with HCB modes and 'fem' parts as ObjectSolidFEM, the interfaces from the joint faces and the faces with roles, a MarkerSuperElementRigid per interface; part options nModes, maxh, order, youngsModulus, poissonsRatio; geometryFlexibleBodiesTest.py (cantilevers 0.5 % from Euler-Bernoulli, a flexible pendulum as its rigid model). [log](exudynRevisionLog1.15.md#rg30-16)

#### **CLOSED_RG30.16.1** Contact pairs: the coupling 'none'; the mesh size of flexible parts named maxMeshSize

#4312. Maintainer 2026-12-21, after RG30.16: the couplings of a pair offer no way to leave the parts unconnected; maxh reads maxMeshSize, as the names of Exudyn; the other choices of RG30.16 (the option keys, RBE3 as the default interface, a tie of a flexible part as a fixed joint, one solid per flexible part) confirmed. S.

Done 2026-12-21 (#4312 resolved): the coupling 'none' (ContactPairs switches, SetCoupling, the menu of the dialog) connects nothing and is not listed as skipped; MeshFromGeometry(maxMeshSize=...) and the option maxMeshSize of the flexible parts. [log](exudynRevisionLog1.15.md#rg30-16-1)

### **OPEN_RG30.17** Improvements of the GeometryViewer and of the CAD demo from the maintainer and colleagues

Maintainer 2026-12-21, after checking driveTrainFromCAD.py: improvements of the viewer, the model description and the demo by the maintainer and colleagues, collected here as issues; open points known: the options of a flexible part (maxMeshSize, nModes, material) not editable in the dialog; the role 'fixed' on a rigid part not fixed to the ground; the two bearings of a flexible shaft one RBE3 interface; the absolute path of the STEP file in the description; SaveSTEP of an Assembly one product (G1). Ideas from the excavator demo (RG1.16.11): a planar coupling of CreateMultibodyModel for the planar loops of a mechanism; joint frames for the markers of faces with a role. From the gearbox demo (RG1.16.10): gear meshes that bend the flexible shafts (forces at the tooth contact instead of the coupling of rotations). M.

Maintainer 2026-12-22: done continuously - the geometry, the STEP import and the GeometryViewer are experimental and get updates; the step moves to the plan 1.16.

#### **CLOSED_RG30.17.1** Selection.MeshSize(maxMeshSize) and localMaxMeshSize of MeshFromGeometry

#4315. Maintainer 2026-12-21: the argument maxh of Selection.MeshSize and localSize of FEMmodel.MeshFromGeometry named after maxMeshSize; not released, no deprecation. S.

Done 2026-12-21 (#4315 resolved): Selection.MeshSize(maxMeshSize), MeshFromGeometry(localMaxMeshSize=...), the argument of the backend contract MeshSolids; reference unchanged. [log](exudynRevisionLog1.15.md#rg30-17-1)

#### **CLOSED_RG30.17.2** Materials in the model description and a subdialog for the options of a flexible part

#4316. Maintainer 2026-12-21: each part gets a material instead of a density - the standard materials of exudyn.materials by name, further materials in the call or added in a subdialog; the material replaces the density column of the dialog and the options youngsModulus and poissonsRatio of flexible parts; the options of a flexible part (nModes, maxMeshSize, order) edited in a subdialog of the part. M.

Done 2026-12-21 (#4316 resolved, sub-agent): ModelDescription(material='Steel', materials=None), AddMaterial, Materials, a material per part instead of the density, Young's modulus and Poisson's ratio of flexible parts from it; the dialog column material, the subdialogs materials... and options... (modes, mesh size, order); JSON and Script carry the materials; driveTrainFromCAD.py with an elastomer material for the coupling; references unchanged. [log](exudynRevisionLog1.15.md#rg30-17-2)

#### **CLOSED_RG30.17.3** The elements of a netgen mesh read by one function for ImportMeshFromNGsolve and MeshSolids

#4317. Found by RG30.16: ImportMeshFromNGsolve and NetgenBackend.MeshSolids convert the netgen tetrahedra and surface elements with the same code; one helper of exudyn.FEM for both. S.

Done 2026-12-21 (#4317 resolved): _NetgenElements and _SplitTriangles6 of FEM/mesh.py, used by ImportMeshFromNGsolve, NetgenBackend.MeshSolids and MeshFromGeometry; no result moves. [log](exudynRevisionLog1.15.md#rg30-17-3)

#### **CLOSED_RG30.17.4** GeometryViewer without the deprecated general.drawWorldBasis

#4318. runTestExamples counts 3 deprecation events of visualizationSettings.general.drawWorldBasis from the examples with the GeometryViewer; view0.scene.drawWorldBasis instead. S.

Done 2026-12-21 (#4318 resolved, with RG30.17.2): view0.scene.drawWorldBasis; the deprecation events of the examples 3 -> 0. [log](exudynRevisionLog1.15.md#rg30-17-2)
#### **CLOSED_RG30.17.5** The source path of a saved model description

#4326. Found by RG1.16.11: ModelDescription.Save stores the source path of the geometry as given - an absolute path of the writing machine with EXUDYN_OUTPUTDIRECTORY, solution/solution in driveTrainFromCAD.json; the source relative to the JSON file, resolved beside it when loading. S.

Done 2026-12-21 (#4326 resolved, sub-agent): Save stores the source relative to the JSON file, ModelDescription.Load(fileName) without a geometry reads it from there; driveTrainFromCAD.json corrected; geometryModelDescriptionTest.py saves beside and below the STEP and loads both. [log](exudynRevisionLog1.15.md#rg30-17-5)

#### **CLOSED_RG30.17.6** CreateMultibodyModel with the face colors of the description

#4327. Found by RG1.16.11: the colors of faces set by SetFace are shown in the viewer but not used for the graphics of the bodies. S.

Done 2026-12-21 (#4327 resolved, sub-agent): the face colors of the description on the rigid bodies, the ground and the meshes of flexible bodies (VfaceColors by the corner nodes of the face); Geometry.GraphicsData(faceColors) also by face id; tests in geometryModelDescriptionTest.py and geometryFlexibleBodiesTest.py, a raytraced image looked at. [log](exudynRevisionLog1.15.md#rg30-17-6)

#### **CLOSED_RG30.17.7** The Fillet check only for the cases that crash OCC

#4328. Found by RG1.16.11: the check before a fillet refused one next to an 8.6 mm facet edge that OCC can make; narrowed, with a test. S.

Done 2026-12-21 (#4328 resolved, sub-agent): 60 cases in separate processes: OCC crashes only where the roundings of two selected, not touching edges of one face meet (size >= half their distance); _CheckRounding refuses only that, StdFail_NotDone of OCC becomes a ValueError; the fillet next to the 8.6 mm facet is made; geometryTest.py, netgenOCC.md. [log](exudynRevisionLog1.15.md#rg30-17-7)

#### **CLOSED_RG30.17.8** Stress contours of 'ffrf' parts in CreateMultibodyModel

#4331. Found by RG1.16.10: an option of the flexible parts that computes the post-processing modes of the reduced bodies, so that stresses can be shown. M.

Maintainer 2026-12-21 (#4333, closed as a duplicate of #4331): in gearboxFlexibleFromCAD.py with the shafts ffrf the contour of the displacements works, the stresses cannot be shown. Done 2026-12-21 (#4331 resolved): CreateMultibodyModel computes the stress modes of every ffrf body (FEMmodel.ComputePostProcessingModes with the material of the part), without an option, as they cost little; the contour StressLocal shows the stresses; in the gearbox the output shaft has 18.6 MPa against 18.4 MPa of the torsion of a round bar of 12 mm under 50 Nm; geometryFlexibleBodiesTest.py checks the bending stress of the ffrf cantilever (0.7 % from the beam theory). [log](exudynRevisionLog1.15.md#rg30-17-8)

#### **CLOSED_RG30.17.9** MeshFromGeometry: the Tet10 elements checked after the second order

#4335. Found by RG1.16.15: netgen made an inverted Tet10 after SecondOrder() in a shaft of fused cylinders; CreateMultibodyModel stopped only at the stress modes, without the name of the part, after the matrices and modes were computed from that mesh; straight mid nodes for inverted elements or an error naming the part. S.

Done 2026-12-21 (#4335 resolved, sub-agent): reproduced deterministically (three fused cylinders, 1 mm shoulders: 4-12 inverted Tet10 per shaft; 13 of 30 random stepped shafts with shoulders up to 1 mm); MeshFromGeometry checks each Tet10 at the corners and the centroid (cFEM.MeshJacobians, 1.4 ms for 6228 elements), straightens the mid nodes of inverted ones with the warning FEM.meshElementsStraightened naming the solids, and raises a ValueError naming them if an element stays invalid; geometryFlexibleBodiesTest.py meshes a stepped shaft (12 of 365 straightened, mass -0.26 %), test_femTet10Straightening.py. Finding: ImportMeshFromNGsolve has no such check (#4337, RG30.17.10). [log](exudynRevisionLog1.15.md#rg30-17-9)

#### **CLOSED_RG30.17.10** ImportMeshFromNGsolve: the Tet10 check after the second order

#4337. Found by RG30.17.9: ImportMeshFromNGsolve converts a netgen mesh after SecondOrder() as MeshFromGeometry does and can get the same inverted Tet10, unchecked; _StraightenedTet10 reused. S.

Done 2026-12-21 (#4337 resolved): ImportMeshFromNGsolve with meshOrder=2 checks the Tet10 after SecondOrder() with _StraightenedTet10 and moves the straightened mid nodes in the netgen mesh itself, before NGsolve assembles M and K on it (NGsolve takes its geometry from the mid nodes: the volume follows the moved points); the warning FEM.meshElementsStraightened names the materials, an element still invalid raises a ValueError; NGsolveTetrahedraImportTest.py imports the stepped shaft of RG30.17.9 (12 of 365 straightened, one warning, CheckMesh passes, mass -0.26 %, NGsolve volume equal to the mass matrix). [log](exudynRevisionLog1.15.md#rg30-17-10)

#### **OPEN_RG30.17.11** exudyn.geometry with an old netgen: a clear error, the test models skipped or venvP311 updated (#4352)

Found by build --complete: venvP311 has netgen-mesher 6.2.2501, whose OCCGeometry has no faces; four geometry test models fail. The minimum netgen version named and checked at the point of use; the maintainer decides between skipping the models and updating venvP311.

## **OPEN_RG31** Machines: gear meshes, rolling bearings, drivetrain components, joints and bolted joints

Maintainer 2026-12-21: one of the four groups of the feature plan 1.16 (docs/dev/design/featurePlan1.16.md). Design note docs/dev/design/machines.md; its decisions M1-M7 are taken when the group is started.

### **OPEN_RG31.1** Differential and planetary gear set as functions of exudyn.machines, rigid, on ObjectConnectorCoordinateVector

#4343. machines.md section 4 (B4e). Maintainer 2026-12-21: for 1.15, not as mbs.Create functions. S.

Maintainer 2026-12-22: moves to the plan 1.16, not in the release 1.15.

## **CLOSED_RG32** Hydraulics and ropes: actuators, hydraulic networks, reeving

Maintainer 2026-12-21: one of the four groups of the feature plan 1.16 (docs/dev/design/featurePlan1.16.md). Design note docs/dev/design/hydraulicsAndRopes.md; its decisions H-a to H-f are taken when the group is started (H-g decided: end stops and single acting in the simple actuator).

### **CLOSED_RG32.1** OutputVariableType Pressure and Flow, given by ObjectConnectorHydraulicActuatorSimple and ObjectJournalBearing

#4340. Maintainer 2026-12-21 (00_overview.md D4): Pressure and Flow are the only new types; the journal bearing gives its largest film pressure as Pressure and its side flow as Flow, both out of Info; slip of new items as VelocityLocal, every other special quantity a named component of Info. M.

Done 2026-12-21 (#4340 resolved): Pressure bit 39, Flow bit 43 (40-42 taken; UserType0-3 moved to 44-47); hydraulic actuator [p0, p1], [Q0, Q1]; journal bearing pMax and sideFlow out of Info (12 components); JournalBearingState and the tests updated. [log](exudynRevisionLog1.15.md#rg32-1)

### **CLOSED_RG32.2** ObjectConnectorHydraulicActuatorSimple: single-acting cylinder with chamberCrossSection1 = 0

#4341. hydraulicsAndRopes.md H1. Maintainer 2026-12-21: for 1.15. S.

Done 2026-12-21 (#4341 resolved): chamberCrossSection1 >= 0, default 0; no C++ change needed. [log](exudynRevisionLog1.15.md#rg32-1)

### **CLOSED_RG32.3** ObjectConnectorHydraulicActuatorSimple: end stops of the stroke, penalty with the impact model

#4342. hydraulicsAndRopes.md H2; removes the negative chamber volume. Maintainer 2026-12-21: for 1.15. M.

Done 2026-12-21 (#4342 resolved): end stops with the impact models, state in a data node (second node), PostNewtonStep with step recommendation, force in the AD Jacobian; stop code shared with CoordinateSpringDamperExt in ContactStops.h; volume <= 0 raises; hydraulicActuatorEndStopsTest.py. [log](exudynRevisionLog1.15.md#rg32-1)

### **CLOSED_RG32.4** The group evaluated: its next steps from hydraulicsAndRopes.md, or closing it

Proposed 2026-12-21 (Claude-JG), waits for the maintainer's approval: RG32.1-RG32.3 closed the 1.15 part of the group; the rest of the design note (the decisions H-a to H-f, the full actuator, the hydraulic networks, the reeving) is for 1.16, when the group is started - its steps are added then, or the group is closed with the cleanup review. S.

Closed 2026-12-22 (maintainer): the group RG32 is closed for now; its open points (hydraulicsAndRopes.md) go to a hydraulics group of the plan 1.16.

## **OPEN_RG33** Vehicles: tire, road and wheel-rail contact

Maintainer 2026-12-21: one of the four groups of the feature plan 1.16 (docs/dev/design/featurePlan1.16.md). Design notes docs/dev/design/tireRoad.md and wheelRail.md, the module exudyn.vehicle with vehicle.rail; the decisions V1-V4, R1-R4 are taken when the group is started.

### **OPEN_RG33.1** The design of the vehicle items decided: the decisions V1-V4 and R1-R4, then the steps

tireRoad.md and wheelRail.md: tire level, road as tire parameters or MarkerRigidSurface, module names, Magic Formula version; rail search online or by tables, profile data, priority after the tire. Taken when the group is started.

## **OPEN_RG34** Biomechanics: muscles, ligaments, anatomical joints, human models, OpenSim import

Maintainer 2026-12-21: one of the four groups of the feature plan 1.16 (docs/dev/design/featurePlan1.16.md). Design note docs/dev/design/biomechanics.md, the module exudyn.biomechanics; the decisions B1-B5 are taken when the group is started.

### **OPEN_RG34.1** exudyn.biomechanics started: a straight ligament with the Blankevoort law on ObjectConnectorSpringDamper

#4344. biomechanics.md section 4 (C2). Maintainer 2026-12-21: for 1.15. S.

Maintainer 2026-12-22: moves to the plan 1.16, not in the release 1.15.
