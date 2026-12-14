# Exudyn Revision Log 1.15

What was done and found in the steps of [`exudynRevisionPlan1.15.md`](exudynRevisionPlan1.15.md): one entry per
closed step, with the anchor of its number (`<a id="rg17-3"></a>`), a heading `### RG17.3 — title (date, #issue)`, and
what the work turned out to be - the measurements, the surprises, what was decided against. Details that the issue
already holds are not repeated.

The logs of the closed plans, [`exudynRevisionLog2026c.md`](exudynRevisionLog2026c.md),
[`exudynRevisionLog2026b.md`](exudynRevisionLog2026b.md) and [`exudynRevisionLog2026.md`](exudynRevisionLog2026.md), are
not appended to any more. **A closed entry is never edited**; a fact that turns out wrong is corrected in the document
that states it now (`docs/dev/`, the manual), with a dated note here.

<a id="rg17-6"></a>
### RG17.6 — ObjectJointSliding and MarkerBodyBeamShape removed (2026-11-28, #3786)

- Removed: the two item definitions, their C++ (CObjectJointSliding.cpp, CMarkerBodyBeamShape.cpp, the generated
  headers, the pre-assemble checks, the factory includes, the Visual Studio project and sources.json), the two mini
  examples, their generated pages, the entries of the test data (runTestSuiteRefSol, test_itemCompatibility,
  parameterConversionTestReference, descriptionChecks.json, the diagnostics baseline). ObjectJointSliding2D stays.
- The test models: jointCurveTest (b) and markerBeamCurveTest (b) compare with ObjectJointCurve on the curve of the
  elements (elementShape=True) instead of ObjectJointSliding, their results unchanged; markerBeamCurveElementShapeTest
  (c) compares with the values ObjectJointSliding gave on the same model in 1.14.10.dev1 (s = 0.4777184391840922, the
  curve of the elements gives 0.477718439184091, the body positions differ by 1e-15); slidingJointReactionTest runs on
  ObjectJointCurve with elementShape, the result moves by 7e-15; slidingJointRotationTest is removed - the locked
  rotations on the beam curve and their analytic Jacobian are tested by markerBeamCurveTest (f).
- exudev scripts (tools/checkUserScripts.py) reports ObjectJointSliding, SlidingJoint and MarkerBodyBeamShape as removed,
  with the replacement; revisions.md has the section After version 1.14 with the removal.

<a id="rg1-9-1"></a>
### RG1.9.1 — The joint loads of CreateRedundantCoordinateMBS removed (2026-11-28, #3361)

- Done before the removal date 2027-01-01, at the maintainer's request: `createJointTorqueLoads` and
  `jointLoadUserFunctionList` are gone from `Robot.CreateRedundantCoordinateMBS`, and with them `jointTorque0List` and
  `jointTorque1List` of its result; `unitTorque0List` and `unitTorque1List` stay. A script that passes them gets the
  TypeError of Python; `exudev scripts` names `Robot.SetControl`.
- serialRobotTest and movingGroundRobotTest, named in the issue, used neither argument any more;
  robotDeprecatedJointLoadsTest checks the removal (no joint loads, the TypeError of both arguments), result 10.

<a id="rg1-14"></a>
### RG1.14 — Python 3.10 dropped (2026-11-28, #3799)

- `requires-python = ">=3.11"`, the classifiers 3.11-3.15, ruff `py311`; the cp310 entries left `wheels.yml`,
  `.gitlab-ci.yml` and `tools/ci/manylinuxBuild.sh` (whose default list was cp310-cp314, now cp311-cp315); `exudev`
  `--py all` is P311-P315; the documents name 3.11-3.15.
- The `tomli` fallback of `setup.py` and its build requirement are gone, so `exudev build` no longer builds for
  `venvP310`; the environment may stay, as the maintainer said, but nothing uses it.

<a id="rg4-53"></a>
### RG4.53 — The error of a setting name that a structure does not have (2026-11-28, #3787)

- The report (an AttributeError for `solution.writeSolutionToFile`, `linearSolverType`) was not about the former names:
  `solutionSettings.writeSolutionToFile` and `linearSolverType` work in 1.14.6 with their DeprecationWarning. It was a
  former name under its new group, which never existed, and pybind11 says "object has no attribute ... and no __dict__".
- `exudyn.misc.settingsNames` gives the 51 classes of the settings structures a `__getattr__` and a `__setattr__` that
  raise `SettingsAttributeError`, a subclass of AttributeError - so `hasattr` and `getattr` with a default work - whose
  text is built when it is read. The former names come from `python/exudyn/types/settings.py`, which `typesEmitter.py`
  writes from the deprecated members of the structure definitions (also those whose period has ended, so that their
  error still names the successor); the paths of the structures come from walking a new structure of each root at the
  import (2 ms), skipping the former members, which would warn.
- A wrapped `__setattr__` made the DeprecationWarning of a former name point to the wrapper instead of the script: for
  the former names of the class the warning is caught and issued again for the caller.
- The error is an AttributeError, not an exudyn error type as the issue said: a different type would break `hasattr`.

<a id="rg4-54"></a>
### RG4.54 — ComputeODE2Eigenvalues with a stiffness matrix that is not symmetric (2026-11-28, #3788)

- `_GeneralizedEigenvalues` of solver.py: `eigh` for a symmetric K (asymmetry up to 1e-10 of its norm), otherwise
  `scipy.linalg.eig` with the warning `solver.nonsymmetricStiffness`; real eigenvalues are returned as real. The sparse
  path uses `scipy.sparse.linalg.eigs`, the nullspace projection the same helper. With `useAbsoluteValues` (the default)
  complex eigenvalues become their moduli; `convert2Frequencies` with complex values raises an error.
- linearizedSystemLoadsTest (b): a controller coupling y to x, K = [[k, 0], [c, k]]: the dense and the sparse
  eigenvalues are those of `scipy.linalg.eig`.

<a id="rg4-55"></a>
### RG4.55 — The loads in ComputeLinearizedSystem and ComputeODE2Eigenvalues (2026-11-28, #3789)

- Both pass `computeLoadsJacobian` from `staticSolver.computeLoadsJacobian` (default True): 1 for K, 2 for D. The load
  is differentiated by the coordinates of its marker, so a controller on its own node needs no
  `AddODE2LoadDependencies`; other coordinates do, as in the implicit solvers.
- linearizedSystemLoadsTest (a): the controller F = -k x - d v gives K and D of the CartesianSpringDamper to 2e-16.
- The one test model that changed: bricardMechanism, whose eigenvalue of the mechanism under gravity is 0.979 instead
  of 0 - the stiffness of gravity on the bodies, whose centers of mass are off their nodes, was missing before; the
  linearization of every model with such loads changes in the same way.

<a id="rg4-56"></a>
### RG4.56 — The singular mass matrix named by its coordinates (2026-11-28, #3790)

- ComputeODE2Eigenvalues catches the LinAlgError of `eigh`/`eig` and raises a ModelError with the ODE2 coordinates whose
  diagonal of M is not positive and their nodes; the explicit solvers name the coordinate and the node of the singular
  row (the row was tested against the size of the system Jacobian, which the explicit solver does not set up, so the
  number was never printed). The descriptions of `crossSectionInertia` of ObjectBeamGeometricallyExact2D and
  ObjectBeamGeometricallyExact say what 0 means; ObjectANCFBeam is left out, its cross section vectors were not checked.
- linearizedSystemLoadsTest (c).

<a id="rg4-57"></a>
### RG4.57 — The drift messages of TrapezoidalIndex2 (2026-11-28, #3791)

- With `solverType` TrapezoidalIndex2 the error and the first warning say that it is GeneralizedAlpha with useNewmark
  and useIndex2Constraints, whose settings are in timeIntegration.generalizedAlpha, and name
  `SolveDynamic(..., index2CheckConstraints=False)`; solver.md says the same. Not tested by a model: the message text.

<a id="rg4-58"></a>
### RG4.58 — Newton at the round-off floor of its residual (2026-11-29, #3792)

- The case of the maintainer (tmp/newtonStall: 2 x 18 ANCF cables, generalized-alpha, default tolerances) measured with
  the Newton history: the residual stays between 2e-7 and 5e-7 after the first iteration, the Jacobian is updated in
  every iteration, and the increments are 2e-15 to 6e-15 at coordinates of about 1 - 10 to 30 times epsilon, just
  above the limit 10 eps |q| of `roundOffFactor`. The criterion itself was right; its factor was too tight for the
  round-off of a fine stiff mesh mapped through the inverse of the Jacobian, which is larger in the soft directions.
- `newton.roundOffFactor` 10 -> 100: the case runs to 0.3 s in 0.3 s CPU (before: 170 s at t = 0.057, the steps
  reduced to 1e-6 s), the tip agrees with the run at absoluteTolerance = 1e-6.
- The stagnation is measured against the smallest residual of the iterations before, not the previous one, so a
  residual that fluctuates around its floor stagnates as well (the contraction of the reported case went 0.68, 1.65,
  0.90, ...).
- The implicit Runge-Kutta Newton had no round-off acceptance: it gets the same criterion on the changes of its stage
  coordinates, h^2 times the increments of the stage accelerations, without the condition of a Jacobian of this
  iteration, as its modified Newton keeps the factorization over the step. LobattoIIIA4 on a double pendulum at
  tolerances of 1e-16 runs its 100 steps (before: the minimum step size).
- Not done, as not needed for the cases: a round-off level scaled by the forces instead of the coordinates; a Newton
  stalled at the floor never reaches the step reduction now.
- Three test models moved by the earlier acceptance: interfaceSpringDamperFFRFTest (2.6e-8), contactBeamImpactTest
  (its rounded result by 1e-6) and generalContactTriangleMomentumTest (3.9e-10). newtonRoundOffFloorTest: the robot
  to 0.05 s and the double pendulum.

<a id="rg2-14-a"></a>
### RG2.14 (in part) — The slow test models shortened (2026-11-29, #3798)

- The maintainer's decisions of the table carried out: the symbolic solver tests run two step sizes at a shorter end
  time as a test and the full study when run directly; symbolicTrapezoidalGGLStepSizeTest stores the errors of the
  constant steps; symbolicSystemExportTest compiles the C++ export only with `runTestSuite.py --compile-exports`
  (EXUDYN_TEST_COMPILE_EXPORTS, WORKFLOW.md release tier); symbolicSparseMatrixProductTest has 20 rows, the times are
  the new performance model perfSymbolicSparseMatrix (about 3 s); parameterConversionTest is
  python/testing/test_parameterConversion.py with parameterConversionRecord.py and parameterConversionReference.txt;
  the Python user item tests run shorter with one case per kind.
- Shortened by end time, steps or mesh, each model twice with the same result: 42 models. The suite
  serially from 287 s to 96 s (Windows, Python 3.13), 47 models still above 0.5 s; the longest now 3.5 s
  (interfaceSpringDamperFFRFTest). SlowTests() holds the new times; the AVX2 references of contactBeamImpactTest,
  userJointTest and journalBearingTest are removed, to be recorded again with the next fast-module run.
- Checks that changed: the LobattoIIIA4 energy of symbolicImplicitRungeKuttaTest is the largest deviation over the run
  below 1e-2 (the former end value below 1e-3 held by chance, the energy oscillates by 5.5e-3); userJointTest 1.5e-2
  instead of 3e-3 for the screw at 200 steps; markerBeamCurveBeamsTest s > 0.5; the friction zone of
  symbolicUserContactFrictionTest 1e-2 instead of 1e-3; symbolicUserConnectorsTest one case instead of three;
  symbolicUserContactTest without the second sphere; contactBeamImpactTest reads its contact force at a sensor period
  of 0.3 ms (it read the default 0.01 s, so the check passed by chance). interfaceSpringDamperFFRFTest has a tolerance
  of 1e-6: its result moves by up to 2e-7 with the models run before it in the same process.
- Open in the step: below 60 s; contactPrimitivesTableTest, symbolicScalarExportTest and resultsMonitorTest kept (the
  impacts they test, the Numba compile, matplotlib); symbolicSystemJointsTest, symbolicEulerParametersTest,
  robotNavigationTest, contactComparisonTest and the models between 0.5 and 0.9 s not yet looked at.
- pytest: `exudev pytest` takes 69 s, of which test_testModels.py, all test models and mini examples once more in 8
  processes, about 40 s; without it 29 s.

<a id="rg4-59"></a>
### RG4.59 — The linearization at the initial state and at the static equilibrium (2026-11-29, #3800)

- As proposed, the argument named `computeAtStaticEquilibrium` by the maintainer. `computeLoadsJacobian` of
  ComputeJacobianODE2RHS has the values 3 and 4: as 1 and 2 for the loads with a user function only
  (JacobianODE2Loads and JacobianODE1Loads skip the others). ComputeLinearizedSystem and ComputeODE2Eigenvalues use them
  at the initial state; bricardMechanism has its eigenvalue 0 again (4.172189592784478, as before #3789).
- With `computeAtStaticEquilibrium=True` both run SolveStatic with the given settings, its solution as the initial
  state, then the linearization with all loads and with `constraintReactionDerivative` (the derivative of the reaction
  forces, which the system Jacobian already had as an option, #3201) - also during the static solve, where a mechanism
  gets its lateral stiffness from the reaction forces; the initial state is restored afterwards.
- A pendulum without any stiffness across its rod has a singular static problem at lambda = 0 even with
  stabilizerODE2term (it acts with (1 - loadFactor^2), zero in the last step); the test model holds the mass point
  laterally by a weak spring: omega^2 = k_s/m at the initial state, k_s/m + g/L at the equilibrium
  (linearizedSystemLoadsTest (d)).

<a id="rg2-14"></a>
### RG2.14 — The test suite below 100 s serially, reliable in parallel (2026-11-29, #3798)

- Maintainer 2026-11-29: below 100 s is good. The serial suite 97 s, the parallel one 43 s, three runs each without
  failure; `exudev pytest` 30 s (was 69 s).
- `--parallel` failed in solidFEMMassStiffnessTest (1.2e-12) and ANCFThinPlateSchwabPlateTest (1e-13): the parallel
  interpreters run numpy with one thread (OMP/OPENBLAS/MKL_NUM_THREADS=1), which sums in another order than the
  threads of the serial run. SerialTests() of runTestSuiteRefSol.py lists them, and --parallel runs them in the
  interpreter of the suite after the others, as a serial run does.
- `exudev pytest` leaves out test_testModels.py, which ran all test models and mini examples a second time
  (`--models` or `-k` includes it); WORKFLOW.md and the exudev README say so.

<a id="rg2-13-a"></a>
### RG2.13 (in part) — Tolerances for the linear algebra of numpy (2026-11-29, #3784)

- The seven models of the release logs that differ by 1e-13 to 1e-12 with the numpy of conda get the tolerance factor
  100 (5e-12). Open in the step: the ngsolve meshes (FEMmaterialArgumentsTest, solidFEMMassStiffnessTest) independent
  of the ngsolve version, standardMaterialsTest under the fast module on Linux, and numpy from pip in the local
  environments (network, changes the version matrix: with the maintainer).

<a id="rg6-37"></a>
### RG6.37 — nodes.drawSimplified (2026-11-29, #3796)

- `nodes.drawNodesAsPoint` renamed in the definitions, the C++ of the nodes, 50 examples, the test models, notebooks,
  the graphics references and the GUI check model; the former name is a deprecated member of the same structure
  (forwarding, DeprecationWarning, expiry 2031); parameterConversionReference.txt recorded again (the new member);
  tutorialFlexibleBeams.ipynb run again.

<a id="rg2-15"></a>
### RG2.15 — The models with the current names, and the check (2026-11-29, #3795)

- `exudev scripts --fix` on the test models and examples that used deprecated names; sliderCrank3Dbenchmark by hand
  (the rotations of its torsional spring-damper in the localHT of two markers of its own); results unchanged.
- Seven test models test deprecated names on purpose and say so in a line "uses deprecated names on purpose";
  test_modelsUseCurrentNames.py runs checkUserScripts.py over TestModels, Examples, MiniExamples and
  PerformanceModels and fails on any other deprecated or removed name.
- Two false findings of checkUserScripts.py fixed: the deprecated constructor of InverseKinematicsNumerical was
  matched as `__init__` in every `super().__init__`, and a name imported from its new module
  (robotics.urdfImport.LoadURDFrobot) as the deprecated one of robotics.utilities.
- The former class names (MassPoint, PointGround, Force, CoordinateConstraint) are aliases, not deprecated, and stay.

<a id="rg9-21"></a>
### RG9.21 — The outputs of size one (2026-11-29, #3794)

- The rule - one component a float, more a numpy array - in the docstrings of GetNodeOutput, GetObjectOutput,
  GetObjectOutputBody, GetObjectOutputSuperElement, GetMarkerOutput, GetSensorValues; GetLoadValues by the kind of the
  load. MainMarker::GetOutputVariable goes through OutputVariableToPython as nodes and objects; the two users of
  `GetMarkerOutput(...)[0]` (the joint sensors of Robot.AddSensors for the redundant model, and
  relativeRotationTranslationMechanism) take the float.

<a id="rg6-38"></a>
### RG6.38 — The icon bar: Contour and Display open the settings of their groups (2026-11-29, #3797)

- As decided: lastView, lastDisplay and lastContour of IconBarState are gone; a click on View does nothing, on Display
  it opens the dialog of the visualization settings with camera, scene and window of the view of the window
  expanded, on Contour with the group contour expanded and scrolled into view.
- GlfwRenderer::OpenVisualizationSettingsDialog(window, groups) is the key V and the two icons; the groups go as the
  info of the queued process (ProcessID::ShowVisualizationSettingsDialog) to
  `GUI.ShowVisualizationSettingsDialog(openGroups=...)`, and `EditDictionaryWithTypeInfo` and the tree take
  `openGroups` as dotted paths (the key names alone are ambiguous: camera, scene and window are in view0 to view3).
- test_settingsDialogGroups.py builds the tree in a withdrawn tkinter window (skipped without a display); GUI.md, the
  tooltips and I3, I5, I6 of GUI_MANUAL_CHECK.md describe it.
- The manual GUI check of I3, I5 and I6: done by the maintainer, 2026-11-29, they work.

<a id="rg15-4-a"></a>
### RG15.4 (in part) — Interfaces that share nodes (2026-11-29, #3793)

- Maintainer 2026-11-29: first the overlapping interfaces, with a solution where it is technically possible. RBE3 and
  FlexibleIE: the constraints are weighted means and moments, a shared node simply enters both; the boundary
  coordinates are now the union of the interfaces (each node once), the constraint matrix places each interface at its
  nodes, and the eigenmodes take the null space of the constraints of all interfaces together (the null space per
  interface is kept when no node is shared, so that the results of the existing models stay to the bit). Before, a
  shared node was a boundary coordinate twice, which doubled its stiffness in Kbb and made the static modes wrong.
  Dependent constraints (interfaces with nearly the same nodes) raise a ValueError.
- RBE2, PolynomialIE, allBoundaryNodes and ComputeHurtyCraigBamptonModesNGsolve: a shared node would follow two rigid
  motions - impossible; a ValueError names the interfaces and the first ten nodes. A node twice in one interface is an
  error in every mode.
- interfaceSharedNodesTest: a cantilever with the end face and a strip of the top face as two interfaces that share
  their edge; the static modes fulfil the constraints of all interfaces (2e-12), the reduced body under a force on each
  interface agrees with the full mesh of ObjectSolidFEM with BestFit markers within 0.3 percent; RBE2 refuses.
- Open in the step: the nodes on a line or one node (the rotation of the interface undetermined).

<a id="rg2-13-b"></a>
### RG2.13 (continued) — numpy from pip, NGsolve once in the matrix (2026-11-29, #3784)

- Maintainer 2026-11-29: numpy from pip in the local environments; NGsolve in one environment of the matrix, Python
  3.14, as a check that the interface works, with a large tolerance; the values of the models from the internal
  meshes.
- venvP311-venvP313: the conda numpy 2.2.4 (MKL) and scipy 1.15.2 removed (`conda remove --force --offline`), numpy
  2.4.6 and scipy 1.15.2 from pip (OpenBLAS), as venvExuP313; numpy 2.5 does not go with scipy 1.15.2, and scipy 1.18
  slows the suite (#2886). venvP314: ngsolve 6.2.2608 from pip. condaEnvironments.md says so.
- FEMmaterialArgumentsTest takes its result from a block mesh of the same box and checks the eigenfrequencies of the
  NGsolve mesh against it within 20 percent (Tet4, coarse: 3 and 11 percent); solidFEMMassStiffnessTest and
  solidFEMInterfaceWeightsTest compare with NGsolve only where it is installed (the comparisons on the same mesh stay
  tight) and take their results from block meshes - both run without NGsolve now and are no longer in
  OptionalPackageTests. NGsolveCMStest reads a stored mesh already.
- Open in the step: standardMaterialsTest under the fast module on Linux.

<a id="rg4-52"></a>
### RG4.52 — The limit stops of CoordinateSpringDamperExt recommend a step size (2026-11-29, #1415)

- Maintainer 2026-11-29: as the other items with a recommended step size; the flag of the issue (0, -1, a value) is
  not needed - `timeIntegration.discontinuous.useRecommendedStepSize` switches all of them.
- PostNewtonStep: when the stop is reached or left in the step (its state at the start of the step against the new
  one), the step to the switch - leaving: the penetration at the start of the step over the velocity; reaching: the
  step size less the penetration over the velocity - if it is smaller than the step.
- An elastic impact against a stop of 1e6 N/m, contact 3.1 ms, steps of 10 ms (coordinateSpringDamperExtLimitStopStepTest):
  with the recommendation the penetration is the exact one to 1e-7 and the rebound -1 m/s to 1e-6; without it the
  penetration is 0.54 of it and the rebound -1.54 m/s. A soft stop (1e4 N/m, steps of 2 ms): the error of the position
  after the impact 7e-4 instead of 2e-2, against steps of 1e-6.
- coordinateSpringDamperExt.py and robotUserKinematicTreeTest have new references; robotFrictionEndStopsTest compares
  the tree and the redundant model row by row at the same steps and switches the recommendation off (the steps to the
  switch differ slightly between the two). The AVX2 reference of coordinateSpringDamperExt.py is to be recorded again
  with the next run of the fast module.

<a id="rg15-4-b"></a>
### RG15.4 (completed) — Interface nodes on a line or at one point (2026-11-29, #3793)

- Probed first: RBE2 on the nodes of an edge gave a zero static mode, on the diagonal of a face a dependent one,
  both without a message; RBE3 stopped in the factorization ("Factor is exactly singular"); MarkerSuperElementRigid
  refused all three at Assemble already (an exception of the inverse of W), with a message about [0,0,0].
- ComputeHurtyCraigBamptonModes (RBE2, RBE3, FlexibleIE, PolynomialIE): per interface the second moment of its nodes
  about the weighted mid point, $\sum_i w_i (|\mathbf{p}_i|^2 \mathbf{I} - \mathbf{p}_i \mathbf{p}_i^T)$; its smallest
  eigenvalue below $10^{-10}$ of the largest (a line) or a largest one of zero (one point) raises a ValueError with
  the interface, its number of nodes and the remedy. The first interface of RBE2 and PolynomialIE without its rigid
  motion (excludeRigidBodyMotion) only holds its nodes and may lie on a line: a block hinged on an edge works.
- MarkerSuperElementRigid: the check relative to the trace of W, $\det \mathbf{W} \le 10^{-12} (\mathrm{tr}\,
  \mathbf{W})^3$, so that a line that is not along an axis is found despite the round-off, with a message that says
  line or point.
- interfaceNodesOnLineTest: an edge, the diagonal and one node refused by RBE2, RBE3 and the marker, the hinged
  block; the existing models are unchanged.

<a id="rg4-51"></a>
### RG4.51 — ObjectConnectorCoordinateVector: the quadratic terms on velocity level, the description, the test (2026-11-29, #1032)

- As proposed and accepted. The equations of the index 2 solvers are the time derivative of the position equations,
  the quadratic terms $2 \mathbf{Y} (\mathbf{q} \circ \dot{\mathbf{q}})$ instead of $\mathbf{Y} \dot{\mathbf{q}}^2$; a
  velocity constraint (velocityLevel=True) keeps $\mathbf{Y} \dot{\mathbf{q}}^2$, and its Jacobian by the velocities
  has $2 \mathbf{Y} \mathrm{diag}(\dot{\mathbf{q}})$ instead of the coordinates. No test model used the quadratic
  terms with an index 2 solver or on velocity level; the FFRF objects and the shell constraints are linear.
- The description: the index 2 and the velocity level equations, the size $n_{ae} \times (n_{q_{m0}}+n_{q_{m1}})$ of the
  Jacobian of the user function (it said the transposed one) and that it is dense (a sparse MatrixContainer is
  refused), the symbol of quadraticTermMarker1, no offsetUserFunction\_t.
- test_coordinateVectorConstraint.py: the Jacobian of the linear and quadratic terms and of the user functions against
  finite differences, on position level and by the velocities; the index 2 equations against the time derivative.

<a id="rg2-13-c"></a>
### RG2.13 (continued) — standardMaterialsTest, a newer scipy (2026-11-29, #3784, #3802)

- standardMaterialsTest: the cantilever of ObjectSolidFEM has a numerical Jacobian, and one static Newton step met the
  tolerances with a relative error of the deflection of about $10^{-6}$ - the difference the fast module of Linux
  showed, made visible by the rounding of the deflection to six digits. Two steps (relativeTolerance $10^{-14}$,
  absoluteTolerance $10^{-11}$) reach the round-off level: the ratio of the deflections is the ratio of Young's moduli
  to $4 \cdot 10^{-11}$ (was $10^{-6}$); the deflection is not rounded, and its AVX2 reference is not needed any more.
  To be confirmed by the next run of the Linux matrix.
- #3802 (maintainer 2026-11-29), RG2.13.1: whether a newer scipy runs the eigensolver of the test suite as fast as
  1.15.2, so that the pins of scipy and numpy can go.

<a id="rg4-cleanup"></a>
### RG4 closed — the cleanup review of the group (2026-11-29)

- The changes of RG4.51 to RG4.59 read once more (a review by an agent, the findings checked here). Changed:
  - ComputeODE2Eigenvalues: the symmetry test, the warning of a non-symmetric stiffness, the real parts of real
    eigenvalues and the error of a mass matrix without mass are one helper each (they were in the dense and the sparse
    path twice, with two texts of the warning); the sparse path names the coordinates without mass too (it raised the
    ARPACK error), and in the projection into the nullspace of the constraints the error no longer reads the rows of
    the projected mass matrix as coordinates; linearizedSystemLoadsTest (c) has the sparse case.
  - settingsNames.Message and SettingsAttributeError without the unused argument module.
  - Comments: the equations of ObjectConnectorCoordinateVector in its C++, the message of the columns of the Jacobian
    of its user function, the comment of PreInitializeSolverSpecific of the explicit solvers back above it, a
    commented-out line of CoordinateSpringDamperExt removed, smallestResidual in the implicit Runge-Kutta Newton as in
    CSolverBase; the issue numbers of the docstrings of private helpers of solver.py as comments.
- Kept: the round-off acceptance of the Newton of CSolverBase and of the implicit Runge-Kutta solvers stays in both:
  they measure different increments (coordinates against the h^2-scaled stage accelerations), the common part is the
  two comparisons with stagnationContraction and roundOffFactor.

<a id="rg2-13-1"></a>
### RG2.13.1 — The current scipy for the tests, the pins removed (2026-11-29, #3802)

- Measured: the dense generalized eigenvalue problems of abaqusImportTest (the model of the slowdown on the GitLab
  runner in 2026-09) dumped and timed with scipy 1.15.2, 1.16.2 and 1.18.1 (pip, OpenBLAS): 0.25 s each on Windows,
  0.13 / 0.11 / 0.17 s on Linux (WSL, MKL); no slowdown. The whole suite in venvP315 (numpy 2.5.3, scipy 1.18.1)
  101.6 s, in venvExuP313 after the upgrade to numpy 2.5.5 and scipy 1.18.1 116.7 s and 103.7 s in two runs, against
  103 s with 1.15.2. The slowdown of 2026-09 was scipy 1.18.0 with the numpy of conda; with the scipy of pip it is
  gone.
- The pins removed: the dev group of pyproject.toml, tools/ci/buildManylinux.sh, .gitlab-ci.yml, the notes of
  condaEnvironments.md and WORKFLOW.md; venvExuP313, venvP312 and venvP313 have numpy 2.5.5 and scipy 1.18.1,
  venvP311 numpy 2.4.6 and scipy 1.17.1 (the newest for Python 3.11).
- One model differs: interfaceElementsTorsionTest by 3e-9 (its own tolerance was 1e-9; the clamp by stiff springs
  conditions the solves): tolerance 1e-8, the reference of the new reference environment. All other models agree
  with their references.
- To watch: the GitLab runner and the Linux matrix, which take the current scipy now.

<a id="rg4-51-1"></a>
### RG4.51.1 — The jacobianUserFunction of ObjectConnectorCoordinateVector optional, sparse triplets (2026-11-29, #3803)

- Proposed with RG4.51, accepted by the maintainer 2026-11-29. Without a jacobianUserFunction, ComputeJacobianAE
  takes central differences of the constraintUserFunction (step $10^{-7} \max(1, |q_j|)$), by the coordinates or, with
  velocityLevel = True, by the velocities: two calls per coordinate. A jacobianUserFunction without a
  constraintUserFunction stays an error.
- A MatrixContainer with sparse triplets from the jacobianUserFunction is added into the dense Jacobian of the
  connector (it was refused; the triplets are mapped by the identity).
- test_coordinateVectorConstraint.py: dense, sparse and numerical against finite differences and the analytic
  Jacobian; coordinateVectorNumericalJacobianTest: a double pendulum with the three, which agree to 2e-11.

<a id="rg6-36-a"></a>
### RG6.36 (in part) — The solution viewer and the view of the renderer before (2026-11-29, #3774)

- Found in the code: `SC.renderer.Stop()` (PyStopOpenGLRenderer) stores the view of each open window in
  `exudyn.sys['renderState']` - but it asked whether the window is open after StopRenderer, which has closed it; so no
  view was ever stored, and RestoreSavedState of the solution viewer had nothing to restore. This is why cancelling
  the zoom all in SetState did not help in the check of 1.13.974.
- Now the views to store are taken before the stop - also the view of a window the user closed already, whose state
  stays valid - and RestoreSavedState cancels the zoom all of Start() after restoring.
- Not checked here (no windows from the session's runs): GUI check S1 by the maintainer; #3774 stays open until then.

<a id="rg6-36-b"></a>
### RG6.36 (in part) — GUI check S1, and the size and position of the window (2026-11-29, #3774)

- GUI check S1 (maintainer): the solution viewer reopens with the view of the renderer before. The size and the
  position of a window that was resized or moved are not restored.
- Why: the solution viewer calls Start() and then RestoreSavedState(). Start() creates the window with
  renderWindowSize and renderWindowPosition of the settings; RestoreSavedState() writes the size and the position of
  the stored state into these settings only after that, so they would reach a third window, not the second.
- Proposed on #3774: the stored geometry of exudyn.sys['renderState'] is applied when the next window of the same
  session is created. A size or position given by the script or by ~/.exudyn/config.json still applies to the first
  window; storeRenderWindowGeometry keeps its meaning (the geometry into the settings at the close, for storing it);
  the config file and diff to default see no change, so it can be tried in practice during 1.14.x. A stored position
  lies on a screen of this session, so the risk of a window off the screens, which the persistent position has,
  does not arise.

<a id="rg6-36-c"></a>
### RG6.36 (in part) — The open window takes the stored size and position (2026-11-29, #3774)

- The maintainer accepted the revised proposal: not at the creation of the next window, but in SetState. SetState -
  and so RestoreSavedState - wrote currentWindowSize and currentWindowPosition into renderWindowSize and
  renderWindowPosition of the view already; now, with the renderer active, it also sets windowGeometryRequest of the
  view, and the render loop resizes and moves the open window to these settings (GLFW changes a window only on its
  own thread). The sentinels are those of CreateViewWindow: a negative position leaves the window where it is.
- Start() stays independent of exudyn.sys, so a script that restores nothing is unaffected; the config file,
  diff to default and storeRenderWindowGeometry are unchanged. The window opens at its place first and then moves.
- Changed with it: the descriptions of SetState and RestoreSavedState, revisions.md, GUI check S1.
- Not checked here (no windows): GUI check S1 by the maintainer.

<a id="rg6-39"></a>
### RG6.39 — A double click selects in the render window (2026-11-29, #3804)

- A left click without a move selected the item under the mouse, also the click that only activates the window
  after the solution viewer or another window. Now a double click selects - two clicks within 0.4 s and 5 pixels, as
  for the scopes - and a single click only activates the window; selectionLeftMouse enables the double click, the
  right click is unchanged.
- Changed with it: the descriptions of selectionHighlights, selectionLeftMouse and selectionLeftMouseItemTypes, of
  GetItemSelection and ZoomToItem, the mouse bindings (help H, mouseBindings.md), GUI.md, the message of CTRL+A, and
  GUI check R5.
- Not checked here (no windows): GUI check R5 by the maintainer.

<a id="rg2-13-d"></a>
### RG2.13 (in part) — The Linux matrix with the current scipy and the fast module (2026-11-29, #3784)

- manylinux_2_28 in docker, the wheels of 1.14.31.dev1: cp311 (numpy 2.4.6, scipy 1.17.1) 86.6 s, cp312 84.2 s,
  cp313 83.0 s, cp314 83.4 s (numpy 2.5.5, scipy 1.18.1), all passing; the current scipy does not slow the suite on
  Linux either. cp315 is not built: the local manylinux image has no Python 3.15, a newer image needs a docker pull.
- A Windows build during the Linux build removed the Python files of the cp312 wheel (both use build/), so its suite
  imported the source tree; built again alone, it passes.
- The fast module, cp313: on Windows and Linux coordinateSpringDamperExt, contactBeamImpactTest and
  generalContactTriangleMomentumTest have the same value on both platforms, recorded as AVX2 references (the first and
  the last were stale after #1415 and #3792); userJointTest, coordinateVectorNumericalJacobianTest and
  standardMaterialsTest recorded on Windows, where they missed the tolerance of 5e-14 by up to 1.3e-10.
  journalBearingTest agrees without its own AVX2 value.
- On Linux four models differ from the AVX2 values of Windows by more than 3e-11: createSphereQuadContact 6.0e-9,
  createSphereTriangleContact 1.0e-10 (contact switching), geometricallyExactBeamRightAngleFrame 4.1e-10 (one Newton
  failure at step 218, then a smaller step), standardMaterialsTest 4.7e-11 (relative 2e-12). They are in
  UnresolvedOnLinuxFastModule(), which runTestSuite.py excludes from the exit code on Linux under the fast module only,
  as UnresolvedOnLinux() does for the regular module; the regular module agrees on both platforms.
- objectFFRFreducedOrderTest failed once in three Windows fast runs in parallel; not reproduced in 20 runs alone (the
  values vary by 2.3e-16, the random start of the sparse eigensolver): #3808, RG2.13.3.

<a id="rg2-13-2"></a>
### RG2.13.2 — The versions of numpy, scipy and NGsolve in the installation page (2026-11-29, #3806)

- gettingStartedInstall.md, in the notes of the pip installation: numpy 2.5.5 with scipy 1.18.1 (Python 3.12 and
  later), numpy 2.4.6 with scipy 1.17.1 or 1.15.2 (Python 3.11), all from pip; numpy 2.5 not with scipy 1.15; not the
  numpy of conda with a scipy of pip (the slow dense eigenvalue solvers with scipy 1.18.0, the different sums); NGsolve
  with pip, the tests with 6.2.2608.
- The combinations are those of the local environments and the Linux matrix of RG2.13: scipy 1.17.1 on Python 3.11
  instead of 1.15.2 of the issue text, which is the newest scipy there; 1.15.2 passed the suite before RG2.13.1.

<a id="rg2-13-e"></a>
### RG2.13 (in part) — Python 3.15 on Linux (2026-11-29, #3784)

- The manylinux image updated (docker pull, now with cp315). exudev linux built all five versions instead of cp315
  alone - it passes no tags to manylinuxBuild.sh, #3809, RG2.13.4 - so the whole matrix ran again with the code of
  #3774: cp311 (numpy 2.4.6, scipy 1.17.1) and cp312 to cp315 (numpy 2.5.5, scipy 1.18.1) all pass, test models and
  mini examples; h5py is not installed in the container, so robotFromURDFdataTest skips its HDF5 part, as before.
- With this, #3784 is resolved; RG2.13 stays open for .3 (#3808) and .4 (#3809).

<a id="rg6-36-d"></a>
### RG6.36 — closed (2026-11-29, #3774)

- GUI check S1 (maintainer): the solution viewer reopens the window with the view, the size and the position the
  simulation left.

<a id="rg2-13-4"></a>
### RG2.13.4 — exudev and --py (2026-11-29, #3809)

- exudev linux built and tested cp311 to cp315 whatever --py said: the manylinux path called manylinuxBuild.sh
  without tags. The tags of --py are passed now (cp315 for --py 315); without --py the script builds all, as before.
- The other commands checked: build, test, examples, perf, env and release read --py; generate, docs, scripts,
  notebooks and figures accepted it and ignored it - they run one tool in venvExuP313 or --env. They now take --env
  only, so that a --py there is an error of the parser.
- test_exudev.py: every command that declares --py reads it (its function uses options.py, SelectedVersions,
  TargetEnvironments or Complete), docs --py is refused, and linux --py 315,3.13 gives the tags cp315 cp313.

<a id="rg1-9-2-a"></a>
### RG1.9.2 (in part) — The remarks under development: removed, rewritten, tested (2026-11-29, #3805)

- The maintainer accepted the three lists, with: robotics.special tested against expected values; RollingDiscPenalty
  compared with the disc joint; ConvexRoll compared with another convex contact of the same shape.
- Removed (out of date): the notes of ObjectBeamGeometricallyExact and ObjectANCFThinPlate in the table of the finite
  elements, the VelocityVerlet warning in the output listed in particlesSilo.py, the notes of
  ConvertFunctionToSymbolic and CreateSymbolicUserFunction, of ObjectKinematicTree in Robot.CreateKinematicTree, of
  addEdges of graphics.Sphere, the module note of signalProcessing.py, the header note of
  symbolicUserFunctionMasses.py, and the status of StiffnessManipulability, DynamicManipulability and
  CalculateAllMeasures.
- Rewritten: GetDictionary and SetDictionary of MainSystem and SystemContainer say what is copied (the items, the
  materials, the system user functions, the variables, the symbolic variables; not the state of a simulation;
  GeneralContact not, with a warning; an object with a user function refused unless
  special.exceptions.dictionaryNonCopyable is False); Robot.InterpolateHTs says how it interpolates; the header of
  artificialIntelligence.py says what it has.
- roboticsManipulabilityTest.py: an anthropomorphic arm with point masses and the inertia of one link. The velocity
  and the force manipulability agree with the closed form of the determinant to 1e-12; the Cartesian stiffness, the
  mass matrix and the dynamic manipulability matrix with those from the Jacobians by central differences to 1e-8
  (relative 1e-4 for the stiffness, from the differences). A singular joint stiffness matrix ended in a NameError
  (the except branch used CartesianStiffness before it existed): fixed, it gives the matrix of singularWeight.
- rollingContactComparisonTest.py, two systems each solved on its own:
  - a disc inclined by 20 degrees, spinning and rolling on a curve for 0.5 s: ObjectConnectorRollingDiscPenalty
    ($k = 10^6$, dry friction 1, proportional zone $10^{-4}$) against ObjectJointRollingDisc: $3\cdot10^{-6}$ m,
    $1.5\cdot10^{-5}$ m/s, $10^{-4}$ rad/s with $h = 10^{-4}$ s; with $2\cdot10^{-4}$ s they are 40 to 200 times
    larger;
  - ObjectContactConvexRoll: a fine polytope of the same roll with ObjectContactConvexConvex is no reference - 32
    facets lose 20 percent of the speed in 0.2 s at the facets, 64 facets take 330 s. A roll of spherical profile is
    one: for a sphere the inclination of the axis does not change the contact, so ObjectContactSphereTriangle on an
    infinite plane gives the same motion. Inclined by 22.5 degrees and rolling with a spin about the vertical:
    $4\cdot10^{-5}$ m, $1.5\cdot10^{-4}$ m/s; sliding until it rolls: $3\cdot10^{-5}$ m/s while it slides,
    $9\cdot10^{-4}$ m/s over 0.5 s - with $k = 10^7$; with $10^5$ the penetration of the sphere changes its rolling
    radius by 0.7 percent, while the convex roll rolls on its nominal radius.
  - Found: with $h = 2\cdot10^{-4}$ s the convex roll keeps a slip of $5\cdot10^{-4}$ m/s after it starts to roll
    (the sphere $10^{-5}$ m/s), and the paths depart by 10 percent in 0.5 s; with $10^{-4}$ s it rolls as the sphere.
    This replaces "still under development" in its description; the description of RollingDiscPenalty says that an
    inclined disc rolls as with the joint.
- Raytraced at the start and at the end: the pairs move together.
- Open: ObjectANCFBeam in shear and torsion, processing.Minimize and GeneticOptimization,
  robotics.mobile.MobileKinematics; rosInterface.py with RG11.15. Not part of the step: the notes on GeneralContact in
  introductionAdvanced.md and theoryContact.md, which are not in its lists.

<a id="rg6-39-b"></a>
### RG6.39 (in part) — The highlight ended before a double click picks (2026-11-30, #3804)

- GUI check R5 of the maintainer: a double click on a second item during the 2 s highlight of the first shows nothing,
  no new message and no new highlight; after the highlight it works.
- Read again: the detection of the double click (reset after a selection), MouseSelectOpenGL, the drawing in GL_SELECT
  mode (the names of triangles, edges, spheres, lines and texts are loaded alike with and without the highlight), the
  icon bar, the controls and the scopes - none depends on the highlight; the status message is drawn every frame.
- MouseSelect now ends the highlight of the earlier selection before it picks, so that it picks in the state after the
  highlight period. A redraw before the picking was left out: the raytracer polls the events within Render, and a
  double click there would wait for the lock of Render.
- Not checked here (no windows): GUI check R5 by the maintainer.

<a id="rg1-9-2-b"></a>
### RG1.9.2 — The remaining tests of the remarks under development (2026-11-30, #3805)

- ANCFBeamShearTorsionTest (52 checks, 0.3 s): the linear element is too stiff in bending by the factor
  $1-1/(4n^2)$ of the bending part, its shear part is exact and there is no shear locking down to
  $EI/(GA L^2) = 10^{-6}$; the quadratic element is exact for a tip force with one element. At a shear deflection of
  half the length both agree with ObjectBeamGeometricallyExact (Richardson-extrapolated) to $2\cdot 10^{-4}$ (16 linear)
  and $7\cdot 10^{-6}$ (4 quadratic). In torsion the axis stays straight and the slopes rotate rigidly, but the element
  is too stiff, as the interpolated slopes shorten inside the element: about $\varphi_e^2/3$ for the linear element
  ($\varphi_e$ the twist per element), converging with $h^2$ and $h^4$. The description says this instead of "under
  development"; "no reference strains" was out of date (ANCFBeamReferenceStrainsTest), the table of the finite elements
  names 2 or 3 nodes.
- processingOptimizationTest (28 checks, 0.4 s): Minimize with Nelder-Mead and L-BFGS-B, GeneticOptimization seeded,
  and both identifying stiffness and damping of a mass-spring-damper. Found and fixed: Minimize with enforceBounds
  clamped only the parameters of the objective, in place in the array of scipy, and returned an optimum outside the
  bounds (a = 1.311 for the range (0, 1)), whose value disagreed with the last stored one; storeFunctionValues=False with
  showProgress failed with an UnboundLocalError; GeneticOptimization with numberOfGenerations=0 failed, and opened the
  web monitor of dispy also for useDispyWebMonitor=False. The docstrings name the arguments of scipy that are not passed
  (jac, hess, constraints, args; verbose had no effect) and that the objective of Minimize returns a scalar. The default
  distanceFactor=0.1 keeps the survivors apart in all generations, which limits the accuracy for a single minimum to
  1e-2 with 20 individuals and 10 generations.
- roboticsMobileKinematicsTest (21 checks, 0.5 s): the Jacobian against the closed form of the rollers for the o- and
  the x-configuration to 1e-15, the pseudo inverse, the sign of the rotation, and a platform of MobileRobot2MBS driven
  with the wheel speeds, which follows forward, lateral and rotational commands to 2e-8 (a circle to 9e-3, the slip of
  the regularized friction). lx and ly are half the track and the base; the docstring said the full distances, and
  ROSMobileManipulator.py passed them, so it turned twice as fast as commanded (corrected). An invalid wheeltype raises
  a ValueError. Not changed: the layout of arrays of several velocities is ambiguous for 3 rows; flagAdjusted is
  documented as experimental.
- The three tests were written by subagents with the instructions of the step and checked here (runs, the suite).

<a id="rg13-12-1"></a>
### RG13.12.1 — The benchmark bicycle linearized about its steady motion (2026-11-30, #3807)

- bicycleLinearizationTest (25 checks, 0.8 s): 4 rigid bodies with RotationRxyz nodes (the wheel spin the last
  angle, so that the coordinate velocities of the steady motion are constant and the accelerations zero; Euler
  parameters would give accelerations and a further constraint), 3 revolute joints and 2 ObjectJointRollingDisc.
- The linearization at the initial state by central differences of ComputeODE2RHS and ComputeAlgebraicEquations, with
  the reaction forces $\boldsymbol{\lambda}_0$ by least squares (residual $10^{-12}$: the motion is steady), the stiffness
  including $\partial(\mathbf{C}^T\boldsymbol{\lambda}_0)/\partial\mathbf{q}$ - for the bicycle all of the gravity stiffness - and
  both derivatives of the velocity-level rolling constraints. The descriptor pencil is reduced first by the cyclic
  coordinates (6: the three translations, the two wheel spins and the pitch, free because the normal contact of the
  rolling disc is on velocity level; 7 at $v=0$, the heading), then by the neighbouring steady motions (speed and
  heading), which leaves exactly 4 finite eigenvalues.
- The eigenvalues agree with those of the matrices of Meijaard et al. 2007 to $7\cdot 10^{-11}$ relative from 0 to
  7 m/s; weave speed 4.292382536 and capsize speed 6.024262015 m/s, both to $10^{-10}$. Two simulations of 2 and 3 s:
  the weave grows at 3 m/s and decays at 5 m/s. TrapezoidalIndex2 stops at 3 m/s with a constraint drift.
- ComputeLinearizedSystem and ComputeODE2Eigenvalues give zeros and $\pm 0.98i$ at 5 m/s: they take the constraint
  Jacobian by the velocities of the rolling disc as the Jacobian for the positions and project the positions into its
  null space, and have no reaction-force stiffness except at a static equilibrium, which the bicycle has not. A library
  function is proposed as RG13.12.2 (#3811).
- The test model was written by a subagent with the instructions of the step and checked here.

<a id="rg9-22"></a>
### RG9.22 — Sensors of the output Rotation continued beyond plus-minus pi (2026-11-30, #3810)

- The options of tmp/ObjectJointGenericExt.md: the maintainer chose B, the sensor that continues; A
  (ObjectJointGenericExt with modes per axis) is left for a model that needs it.
- CSensor holds the reference (the values of the last write); WriteSensorsToFile computes the values once, continues
  each component by the multiple of $2\pi$ closest to the reference and stores it; GetSensorValues continues without
  storing. The reference is reset at the start of a simulation as the stored rows, unless solution.sensors.append is
  set or SetSensorContinuousReference set it. Assemble refuses the flag with another output than Rotation.
- The memory is a member, not the last stored row, so that a sensor that writes only to a file continues as well; the
  function sets the reference and not a row, as there is no row before the first simulation.
- Checked on the way: MarkerBodiesRelativeRotationCoordinate with a data node already continues the angle of one axis
  in its post-Newton step, at every step; an ObjectConnectorCoordinate on it with an offset user function drives a
  joint over several turns (a servo-constraint), its force the torque $J a$ to $10^{-4}$. sensorContinuousRotationTest
  (13 checks, 0.4 s) shows both, a second simulation with and without the reference, and the refused output.

<a id="rg6-39-c"></a>
### RG6.39 — closed (2026-11-30, #3804)

- GUI check R5 by the maintainer: a second item is selected at once; the selection depends on the speed of the
  graphics update and needs the mouse at rest between the two clicks (5 pixels), which is accepted.

<a id="rg6-40"></a>
### RG6.40 — A single click selects on request (2026-11-30, #3812)

- `interactive.advanced.selectionDoubleClick` (default True); False selects with every single click without moving the
  mouse, as before #3804. The descriptions that said "double click" name the left mouse button and the flag; GUI.md,
  GUI check R5b.

<a id="rg13-12-2"></a>
### RG13.12.2 — mbs.ComputeLinearizedMotion (2026-11-30, #3811, #1776)

- The algorithm of bicycleLinearizationTest moved into solver.py as a MainSystem extension, with the options
  leaveOutCyclicCoordinates, leaveOutSteadyMotions, tolerance and differentiationStep, returning the eigenvalues and a
  dictionary of the matrices and residuals, as ComputeODE2Eigenvalues returns values and vectors; warnings
  `solver.notSteadyMotion` for a state with accelerations or violated constraints; a ValueError for ODE1
  coordinates; systems without constraints work (a mass on a spring and damper moving along its free direction:
  $\pm 2i$, $-0.1 \pm 1.9975i$, and two zeros without leaving out).
- The infinite eigenvalues of the constraints: from the homogeneous eigenvalues $(\alpha, \beta)$; the central
  differences leave three of them at $|\lambda| \approx 7.7\cdot 10^5$ for the bicycle at 5 m/s instead of infinity,
  so an eigenvalue above $\|A\|/(\sqrt{tol}\,\|E\|)$ ($4.6\cdot 10^4$ there) counts as infinite, in place of the fixed
  $10^4$ of the test model.
- The sort by real part, then imaginary part, rounds the real parts to $10^{-8}$ of the largest eigenvalue: the two
  of a complex pair differ in the last digits, which swapped a pair against the reference at 7 m/s.
- #1776 (the linearization with the bicycle of Agundez et al. 2024) resolved with it; RG13.12 closed.

<a id="rg4-60"></a>
### RG4.60 — The initial velocity check of a time-dependent offset (2026-12-01, #3814)

The user reports U1 to U12 on 1.14 were evaluated in tmp/userReportsEvaluation.md (untracked); the accepted fixes are
RG4.60 to RG4.69.

- `CheckInitialConstraints` evaluated the velocity level of every constraint; for `ObjectConnectorCoordinate` and
  `ObjectJointGeneric` without `offsetUserFunction_t` it has no time term. A consistent initial velocity gave the
  warning with the residual $v$, an inconsistent one none, and `projectInitialVelocities` set a consistent velocity to
  zero (a model with the offset $v t$).
- `ConstraintVelocityResidual`: for a position-level constraint $C_q v$ is its velocity level minus the same at zero
  velocities (the time term of the object, $\dot u_{off}$ or nothing), and $g_t$ is the central difference of fourth
  order of its residual in time, with the step of the initial accelerations (`InitialDifferenceTimeStep`, shared).
  A constraint that does not depend on the time gives the same residual at every time, so $g_t = 0$ exactly and the
  residuals of the existing tests stay at round-off. Velocity-level constraints and the equations that are no
  constraints keep their velocity level. A first version differenced along the motion as well; its round-off of
  $10^{-12}$ was above the exact zero of the distance constraint of the test, and was dropped.
- The offset user functions and the solver page say that `offsetUserFunction_t` is needed for `velocityLevel=True`
  and the index 2 solvers only. initialConstraintsCheckTest (6): consistent, with the derivative, at rest, projected.

<a id="rg4-61"></a>
### RG4.61 — The user Jacobians of ObjectConnectorCoordinateVector (2026-12-01, #3815)

- Both user paths (the `jacobianUserFunction` and the central differences of the `constraintUserFunction`) give the
  derivative by the marker values, which `JacobianFromMarkerValues` multiplies by the Jacobians of the markers, as the
  scaling-matrix path does. The `jacobianUserFunction` must return $n_{ae} \times$ `len(q)`; before, it had to have
  the columns of the system coordinates, and the differences filled only `len(q)` of them.
- The page: one rule for $n_{ae}$; the columns of the scaling matrices unused with a `constraintUserFunction`; the
  velocity-level Jacobian of marker m0.
- coordinateVectorInterfaceMarkerTest: the amplitudes of a MarkerSuperElementInterface held at zero by the scaling
  matrix, with the Jacobian, by differences: the same tip position.

<a id="rg4-62"></a>
### RG4.62 — CreateRigidBody(create2D=True) with a center of mass (2026-12-01, #3816)

- `centerOfMass=[com[0], com[1]]` and the inertia about the reference point to ObjectRigidBody2D; a z-component is
  refused. rigidBody2DcenterOfMassTest: the pendulum against the 3D body to $10^{-5}$.

<a id="rg4-63"></a>
### RG4.63 — The joints of 3D bodies between planar items (2026-12-01, #3817)

- `CheckJointNotPlanar` after `JointPreCheckCalcBodyMarkers` in CreateRevoluteJoint, CreatePrismaticJoint and
  CreateSphericalJoint (with `constrainedAxes[2] = 1`): an item is planar if its object type ends with 2D or all its
  nodes are 2D nodes, a marker by its body or node; both planar, or planar and ground, raise the ValueError. The
  helical joint is left out (its own `constrainedAxes`), the generic joint is the alternative. The descriptions of
  ObjectJointRevoluteZ and ObjectJointPrismaticX say that they are for 3D bodies.

<a id="rg4-64"></a>
### RG4.64 — The outputs of the spring-dampers with a user function (2026-12-01, #3818)

- Checked as asked, whether Force and ForceLocal are mixed up with a user function: in all spring-dampers the output
  is computed by the same function as the force law. ObjectConnectorSpringDamper has Force $= f_{SD}\,\vv_f$ (vector)
  and ForceLocal $= f_{SD}$ (scalar); CoordinateSpringDamper calls its scalar Force, RigidBodySpringDamper and
  TorsionalSpringDamper have only the local outputs. The report is explained by coincident points at rest, where
  $\vv_f = \Null$: Force is zero and no force acts, ForceLocal is the user value. The page said that $L = 0$ raises an
  error; corrected.
- springDamperUserForceOutputTest (a): four spring-dampers with a nonlinear user law of displacement and velocity: the
  output equals the law of the state to $10^{-10}$ and minus mass times acceleration to $10^{-6}$; (b) coincident
  points.
- `AvailableOutputVariables`: the five "is not available" messages of the sensors list the output variables of the
  item.

<a id="rg4-65"></a>
### RG4.65 — The messages of SensorSuperElement and SensorObject (2026-12-01, #3819)

- SensorSuperElement: mesh node and object were swapped in the message. SensorObject on a body names the object and
  its type, SensorBody, and for a superelement SensorSuperElement. springDamperUserForceOutputTest (c).

<a id="rg4-66"></a>
### RG4.66 — Bodies without mass (2026-12-01, #3820)

- Tested as asked: a massless point between two springs runs with generalized-alpha (the point stays halfway; the
  initial accelerations are singular and set to zero); a massless link between two revolute joints is the pendulum of
  a mass point on a distance constraint to $10^{-10}$; RK44 stops with the coordinate and its node, with
  `computeMassMatrixInversePerBody` with "mass may not be 0" of the body; constraints stop the explicit solvers
  anyway. masslessBodiesTest.
- `ODE2CoordinateOfNode` (CSolverBase), shared by the explicit error and the warning `solver.singularInitialJacobian`,
  which names the coordinate when the singular equation is an ODE2 one. ComputeODE2Eigenvalues with the nullspace
  projection names the coordinates without mass that the nullspace moves (linearizedSystemLoadsTest (c)).
- performanceErrors.md, section *Bodies without mass*.

<a id="rg4-67"></a>
### RG4.67 — ComputeLinearizedSystem and the constraints (2026-12-01, #3821)

- The docstring: the three flags with the shapes of $\mathbf{C}_q^T$ and $\mathbf{N}$, the reduced coordinates only
  with $\mathbf{N}$, the missing stiffness of the reaction forces at the initial state. The warning
  `solver.constraintsIgnored` without the flags. A dictionary return, as ComputeLinearizedMotion, was left out: the
  annotation check needs one return type, and the list of three or five stays for the existing scripts.
- The side finding, the static equilibrium of a hanging pendulum, is RG4.68 (#3822), open: the least-squares
  multipliers as start values of SolveStatic did not remove the singular first Jacobian.

<a id="rg4-68"></a>
### RG4.68 — The static equilibrium of a mechanism (2026-12-01, #3822)

- The cause: `CSolverBase::Newton` set the Lagrange multipliers to 0 at the start of every step and at a restart, for
  every solver. A mechanism (a mass point on a distance constraint, no other stiffness across it) has its lateral
  stiffness $\lambda/L$ only from the derivative of the reaction forces, so the static Jacobian was singular in every
  load step: with `stabilizerODE2term` and 10 load steps, steps 1 to 9 converged and the last, where the stabilizer
  is 0, failed although $\lambda$ was 17.7 at the end of step 9. The least-squares start of the multipliers of RG4.67
  was overwritten by the same reset.
- `StartLagrangeMultipliers`: the static solver with `constraintReactionDerivative` starts with the multipliers of the
  start of the step; otherwise 0, as before. Kept for all static solves, it changed 8 test models at $10^{-14}$ to
  $10^{-7}$ and made generateBeamElementsAlongLineTest fail (a static solve of beams with constraints); without the
  derivative the Jacobian does not depend on the multipliers, so the reset stays there.
- `_AtStaticEquilibrium` (ComputeLinearizedSystem, ComputeODE2Eigenvalues) starts with the multipliers that balance the
  forces of the initial state by least squares (`_InitialReactionForces`; a column of $\mathbf{C}_q^T$ that is zero
  keeps its value). The pendulum without a spring: $\omega^2 = g/L$, linearizedSystemLoadsTest (e), also SolveStatic
  with 4 load steps and the stabilizer. The example is tmp/hangingPendulumStatic.py (untracked).
- solver.md (the Newton start and restart, a paragraph on mechanisms), the description of
  `constraintReactionDerivative`, revisions.md.

<a id="rg4-69"></a>
### RG4.69 — A load that jumps, and the state in PreStepUserFunction (2026-12-01, #3823)

- U6 measured (a mass, a load that switches on a step time): generalized-alpha ($\rho_\infty$ 0.8 and 1) and
  TrapezoidalIndex2 have the velocity error $\frac h 2 \Delta f/m$, order 1, RK44 $\frac h 6 \Delta f/m$; a smooth load
  keeps the orders 2 and 4. The residual is evaluated only at $t_{n+1}$; the error comes from the acceleration of the
  previous step in the update. A recomputation of the accelerations after a jump would make it exact; not proposed.
- U12: the time of PreStepUserFunction is the end of the step, the state that of its start, for every solver (as
  intended). solver.md and the description of SetPreStepUserFunction.

<a id="rg9-23"></a>
### RG9.23 — The output RotationVector, only in sensors (2026-12-01, #3824)

- The maintainer chose A1 of continuousRotation.md (removed; [jointAxisFeatures.md](../dev/internals/jointAxisFeatures.md) section 8), section 6: `RotationVector`
  only in sensors with `storeInternal`, continued at the writes from the last stored row; A2 and A3 abandoned. The
  sensor parameter `continuousRotation`, `GetContinuousRotationFlag`, `SetSensorContinuousReference` and their checks
  of RG9.22 are removed (never released).
- `RotationVector` at bit 36. `UserType0` to `UserType3` moved to the bits 43 to 46: the bits 40 to 42 were already
  taken (`StrainPlasticLocal`, `Temperature`, `HistoryLocal`), so the user types were not the last bits as the note
  assumed; 37 to 39 are free. `AvailableOutputVariables` looped up to `UserType3` and missed the bits 40 to 42; with
  the user types last it lists them.
- `SensorRotationVector` (CSensor.cpp) gives the principal value from `RotationMatrix` (SensorNode, SensorObject of a
  non-body object, SensorBody, SensorMarker, SensorKinematicTree) or from `HomogeneousTransformationLocal` (SensorObject
  of a connector); `CSensor::ContinueRotationVector` takes the candidate $(|\theta| + 2\pi k)\mathbf{n}$ closest to the
  last stored row, or to the row set by `SetSensorStoredData` before the start (`StartContinuation`, called where the
  solver clears the rows). Assemble: `RotationVector` without `storeInternal` is an error; the availability checks ask
  for the source; the Get...Output errors say that only sensors give it.
- `mbs.SetSensorStoredData(sensor, index, row)`: list semantics, append at or beyond the end, an IndexError below
  $-r$, a ValueError for the length or without `storeInternal`.
- The warning fires only for a change between about $0.9\pi$ and $1.1\pi$ per write; a larger rotation is aliased
  unnoticed - documented, and the test uses about 3 rad per write.
- Documentation: the description of `RotationVector` and the ranges of `Rotation`; theoryRotations.md (rotation vector,
  Tait-Bryan angles); the general sensor page (*Rotations over several turns*, `SetSensorStoredData`); the general
  joint page, new section `sec-joint-rotations` with the three routes (marker, torsional spring-damper, sensor),
  linked from ObjectJointRevoluteZ, ObjectJointGeneric, ObjectJointHelicalZ, ObjectConnectorTorsionalSpringDamper and
  MarkerBodiesRelativeRotationCoordinate; revisions.md.
- sensorContinuousRotationTest rewritten (36 checks): the disc by SensorBody, SensorObject on the joint, SensorMarker,
  SensorNode and the marker with its data node; free bodies spinning about x, y and z against `Rotation`, which wraps
  about y at 90 degrees; the servo-driven disc; a second simulation from the principal value, from
  `SetSensorStoredData` and with `append`; the warning; the index; the refusals.

<a id="rg9-24"></a>
### RG9.24 — Two UR5 robots whose axes turn several times (2026-12-01, #3825)

- `serialRobotUR5MultiTurn.py`: axis 1 three turns, axis 6 five turns, and back; robot A controlled by the torsional
  spring-dampers of `CreateRedundantCoordinateMBS` (`Robot.SetControl`), robot B by `ObjectConnectorCoordinateSpringDamper`
  on `jointCoordinateMarkerList` with a `LoadCoordinate` for the feed-forward; both with the inverse dynamics as
  feed-forward follow the trajectory alike to $5 \cdot 10^{-4}$ rad; `RotationVector` of the joints equals the joint
  coordinates of the markers; the plots against the trajectory and `Rotation`.
- Found: the UR5 model has `Pcontrol`/`Dcontrol`, so `CreateRedundantCoordinateMBS` adds torsional spring-dampers to
  robot B as well (it followed with 1/11 of the angle of axis 1 until they were removed); a base marker at the origin
  for a robot with a base offset gives a violated first joint, so each robot gets a marker at its base frame. With
  the static compensation only, the tracking error was 0.2 to 0.5 rad at these accelerations.
- serialRobotMultiTurnTest: the same in 1.2 s, the sensor equals the joint coordinate, tracking below 0.02 rad, A
  equals B, Rotation wraps. Raytraced images at the start and the end looked at.
- Maintainer 2026-12-01, small adjustments: the other axes move by up to 25 degrees; markers in the figures, with
  labels that name the sensor and the item each value comes from; the joint coordinate markers of robot B are named
  in the script (jointCoordinateMarkerList) and measured by SensorMarker, which was missing; the meshes of the URDF
  (CommonData_git ur5Data.h5) if found, as in pathPlanningUR5.py. The warning of RotationVector fires for a change of
  more than $\pi/2$ per write instead of $0.9\pi$, so for rotations of $\pi/2$ to $3\pi/2$ per write, often enough
  that a too long write period is seen.

<a id="rg17-10"></a>
### RG17.10 — The evaluation of the open surface steps, and MarkerSuperElementInterface on ObjectGenericODE2 (2026-12-01, #3827)

- surfaceMarkers.md rewritten as the evaluation of RG17: what is built and missing (section 1), the four layers a new
  piece plugs into - the patch evaluation and `ClosestPointOnPatch`, the five surface functions of a marker and
  `DeformableSurface::NaturalPoint`, the user with its data node, `activePatch`, `GetSurfacePatch` and
  `PostNewtonStep`, Python and documentation (section 2) -, then per open step the options, how it is done and a
  recommendation: the smooth mesh surfaces (Nagata, PN, Gregory, Loop; the vertex normals; recommended Gregory, rigid
  first), the curve-surface and surface-surface contacts (recommended points along the curve, node to surface), the
  open points of the built items, the volume markers (recommended none, a helper for embedded points, #2980 closed),
  and the proposed order.
- `MarkerSuperElementInterface` accepts `ObjectGenericODE2` with `rotationMode` BestFit: the code for bodies whose mesh
  nodes are nodes worked already, only Assemble refused it. interfaceGenericODE2Test: a Tet10 block, clamped, end loads,
  as one linear `ObjectGenericODE2` and as two joined at the cut by `ObjectJointInterface` and by a stiff layer: the
  deflection and the elongation within 0.4 percent; the amplitudes equal the projection of the nodal displacements
  relative to the best-fit motion to $10^{-18}$ - a projection of the displacements alone differs by the second-order
  part of the rotation of the cut, of the size of the amplitudes. `ObjectFFRF` stays refused: its Jacobian would need
  the frame rotation (section 5.2).

<a id="rg11-16"></a>
### RG11.16 — graphics.Brick with roundness: edges as quarter cylinders, corners as sphere octants (2026-12-01, #3830)

- `graphics.Brick(roundness>0)` is the inner box of the half sizes $\mathbf{b} = \frac{1}{2}\mathbf{s} - r$, offset by
  $r = \frac{1}{2}\,\mathrm{roundness}\,\min(\mathbf{s})$: 6 flat faces (one quadratic element each), 12 quarter
  cylinders (nTiles elements around, one along) and 8 sphere octants (the triangular grid of nTiles subdivisions). Every
  node is $\mathbf{c} + \mathbf{f}\circ\mathbf{b} + r\,\mathbf{d}/|\mathbf{d}|$ with $f_i \in \{-1, 0, 1\}$ and an integer
  direction $\mathbf{d}$ of the grid of 2 nTiles subdivisions per quarter circle; the key $(\mathbf{f}, \mathbf{d})$ merges the
  nodes of the three parts exactly, so the surface is closed. The angles of the cylinder nodes are those of the
  octant boundary ($\arctan(m/(N-m))$), not uniform, so the nodes fit without cracks also for an odd nTiles. A side
  of length 0 of the inner box (roundness 1 on the shortest side) has $f = 0$ and drops the patches that would be
  flat there: a cube becomes a sphere, a flat brick a disc with a round rim.
- Checked: the points lie at $r$ from the inner box to $10^{-15}$, the normals are the outward directions, the
  triangles consistent and one closed component for nTiles 1 to 8 and roundness $10^{-4}$ to 1
  (orientTrianglesTest); the raytraced row roundness 0, 0.1, 0.3, 0.6, 1 looked at: smooth, no dark faces. The
  graphics reference of BrickRound re-recorded (48 flat triangles to 6-node triangles).

<a id="rg17-9"></a>
### RG17.9 — What remains of the general shape markers: #2980 closed with FEMinterface.GetEmbeddedPoint (2026-12-01, #2980)

- The curves (rigid, beams, superelements) and the surfaces (rigid, plates, mesh faces) give the positions at varying
  local coordinates with their Jacobians that #2980 asked for; a volume marker (a point moving through a volume) is
  asked by no model (surfaceMarkers.md, section 6, maintainer 2026-12-01: as recommended).
- `FEMinterface.GetEmbeddedPoint(point, elementSet=None, tolerance=1e-8)` in FEM/mesh.py: the candidates by the boxes
  of the corner nodes, the natural coordinates of the straight element by one linear solve, for Tet10 Newton on the
  quadratic map (`_Tet10ShapeDerivatives` of CMS.py, the shape functions `_Tet10Shape` in the C3D10 order); of several
  elements (a point on a face) the one with the largest smallest volume coordinate; a point outside raises
  ValueError. It returns nodes, weights, element and natural coordinates.
- femEmbeddedPointTest: 20 random points in a Tet4 and in a Tet10 block, the weighted nodes equal the point to
  $10^{-12}$ and the weights sum to 1; a point at a node has the weight 1 there; a clamped linear
  `ObjectGenericODE2` block (10 x 2 x 2 Tet10) under an end load: the deflection of four points between the nodes over
  the end deflection is the cantilever bending line $x^2(3L - x)/(2L^3)$ to 1.5 percent (shear and the coarse mesh).
- The curve-curve contact asked for by the maintainer is `ObjectContactCurveCurve`, built in revision2026c group RG23;
  surfaceMarkers.md says now in section 1 and 4.1 that it is the model of the options A, B and C of the curve-surface
  contact, and why B alone suffices against a surface.

<a id="rg17-7-1"></a>
### RG17.7.1 — The Gregory triangle on rigid surfaces: patch type 5, surfaces.SmoothTriangleMesh (2026-12-01, #3831)

- Maintainer 2026-12-01: Gregory triangles, as recommended (surfaceMarkers.md section 3.3).
- Patch type 5 of `EGeometry::Surface`, `[5, p0, p1, p2, n0, n1, n2]`: `GregoryTriangle::ControlPoints` builds the 18
  control points at Initialize (3 corners, 3 x 3 inner points of the quartic edges, 3 x 2 candidates of the interior
  points), `GregoryTriangle::Weights` gives the Bernstein weights of degree 4 and the rational blends with their
  first and second derivatives by `Jet2`; the evaluation maps the natural derivatives by $\xi = u(1 - v)$, $\eta = v$
  and takes the normal of $\mathbf{r}_{,\xi} \times \mathbf{r}_{,\eta}$, defined at the collapsed corner. Initialize refuses
  corners on a line, zero normals, a normal on the other side of the face and a normal along an edge.
- The construction (internals/surfaces.md section 2): the cubic edge in the tangent planes of its ends, the
  cross-boundary derivative $k\,\mathbf{b} + h\,\mathbf{c}'$ with $\mathbf{b}$ from the normals of the edge, $k$ and $h$ from the
  ends; it needs no data of the neighbouring triangles - each triangle from its own corners and normals - and is G1
  for any sign of $\mathbf{b}$, so no orientation of the edges is needed. The face normal at all corners gives the flat
  triangle, which the test uses as the faceted comparison.
- `surfaces.GregoryTrianglePatch`, `TriangleMeshNormals` (area-weighted), `SmoothTriangleMesh`.
- smoothTriangleMeshTest: an icosahedron subdivided once (points of 5 and 6 triangles): at 7 points of each of the
  120 edges the two triangles agree to $3 \cdot 10^{-16}$ in position and $3 \cdot 10^{-15}$ in the normal, the normals
  at the points are the given ones, the derivatives to the second order and those of the normal agree with central
  differences to $2 \cdot 10^{-10}$, the largest distance to the sphere is $4.3 \cdot 10^{-3}$ against $6.2 \cdot
  10^{-2}$ of the flat triangles. A ball in a bore of 24 x 2 triangles against the exact `CylinderPatch` (stiffness
  $10^4$, so that the geometric error of $5 \cdot 10^{-5}$ m of the smooth triangles is small against the penetration):
  the contact force differs by 0.057 m g on the smooth triangles and by 4.3 m g on the flat ones, which jump at every
  edge (a plot looked at: the flat force has a spike at each of the three edges crossed). Raytraced images at the
  start and the end of the smooth and the flat bore looked at.

<a id="rg17-7-2"></a>
### RG17.7.2 — The Gregory triangles on MarkerSuperElementSurface: patchType, the vertex normals N1 of the 1-ring (2026-12-01, #3832)

- `MarkerSuperElementSurface.patchType` (0 the faces, 1 smooth): at AssembleCoordinates per face its 1-ring
  `faceRing` (corners first, then the other mesh nodes of the faces at the corners) and `faceRingTriangles`, the
  coordinates of a face from its 1-ring (`InitializeMarkerCoordinates`). `SmoothControlPoints` from the current
  positions of the 1-ring: the normals at the corners, then `GregoryTriangle::ControlPoints`. The natural point from
  the weights of the patch; the velocity as the change of the control points along the velocities of the 1-ring,
  the Jacobians per node and direction, both by central differences with the step $10^{-6}$ of the face size; the
  Jacobian of a mesh node (`MeshNodeJacobian`, shared with the faces now) as before. Boxes from the control points.
  The mid nodes of 6-node faces are not used.
- The normals at a node: area-weighted first. On the block mesh bent to a bore (12 x 2 cells, each quad split into
  two triangles by a diagonal), the quads are planar, but a node touches both triangles of some quads and one of the
  others, so the area weights tilt its normal by up to 0.058 rad from the radius; the force on a ball in the bore was
  1.3 m g off the exact one, with bumps at every edge (looked at in a plot). Angle weights (Thuermer, Wuethrich 1998)
  sum to the angle of each planar quad, whatever its split: the normals are radial and the force is 0.006 m g off,
  against 1.7 m g on the faces. `surfaces.TriangleMeshNormals` takes the angle weights as well; on the icosphere and
  the regular bore of smoothTriangleMeshTest nothing changes (symmetric).
- smoothMeshSurfaceTest: a half ring of Tet4 (R 0.5, 0.7 rad to each side), a linear `ObjectGenericODE2` held at its
  outer face by springs; G1 at the edges to $10^{-14}$ also after a random deformation of 1 mm per coordinate; the
  position and the rotation Jacobian against central differences in the 30 coordinates of a patch to $2 \cdot
  10^{-10}$ and $10^{-8}$, the velocity equals $\mathbf{J}\dot{\mathbf{q}}$ to $10^{-8}$; the ball in the bore against the exact
  `CylinderPatch` and the faces. With $E = 2 \cdot 10^{11}$ and springs of $10^9$ N/m the solver took 20 s (Newton at
  the round-off of the residual); $E = 2 \cdot 10^{10}$ and $10^7$ N/m, still rigid against the contact, 2 s. With
  fewer steps (500) the smooth force has spikes of up to 0.8 N at the edges: the ball crosses an edge within a step,
  the closest point stays on the edge of the active patch until the switch after the step - the error of the switch
  after the step, quadratic in the overshoot, not of the surface. Raytraced images at the start and the end looked
  at.

<a id="rg17-8-1"></a>
### RG17.8.1 — ObjectContactCurveSurface: the Gauss points along the curve against a surface marker (2026-12-01, #3833)

- Design note surfaceMarkers.md section 4.1 B, as recommended: 4 Gauss points per segment of the curve, each a sphere
  of the tube radius against the surface with its own active patch, 6 data values per point (patch, $u$, $v$, gap,
  $v_t$, $v_{imp}$); the law of the primitive contacts per length. A data node of the wrong size is refused when the
  lists of the coordinates are built (the curve markers build their curves after `CheckPreAssembleConsistency`).
- The coordinates of a deformable surface: the union of the active patches of all points. The patch of one point
  (`GetSurfacePatch`) cannot express it, so `CObjectConnector::GetMarkerODE2Coordinates(localMarker, ltg)` lets a
  connector give the coordinates of a marker itself, taken before those of the segment and the patch in
  `AssembleLTGLists`; `BuildSurfaceColumns` makes the union and the columns per patch, again after a switch
  (`UpdateLTGLists`).
- `src/ImplObjects/SurfaceContact.h`: the closest point and its gap, the switch of the patch after a step, the columns
  of curves and surfaces, the state of a point after a step, the Jacobian of a point - moved out of
  `ObjectContactSphereSurface` and `ObjectContactCurveTriangle`, which use them now with the same results (their
  tests unchanged to the digits of the references).
- The Jacobian: first numerical, but over the coordinates of a beam of many elements each column evaluates all points;
  then the derivatives $\mathbf{K}_x$, $\mathbf{K}_v$ of the force of each point by its position and velocity by central
  differences with the closest point found again, through the Jacobians of both markers, `AddContactPointJacobian`
  with two sides (one for `ObjectContactCurveTriangle`, which had this for its fixed face). On the rope over the
  exact drum (a rigid body on a revolute joint) Newton takes the same 4.85 iterations per step as with the numerical
  Jacobian, in half the time.
- `MarkerRigidSurface.ComputeSurfaceData` in the reference configuration no longer asks for velocities, which a rigid
  body has not there (the active patches -1 are found with the reference configuration).
- `FindClosestPoint` of the rigid surfaces and the search of the deformable ones take the patches by their box
  distance and stop at the first box beyond the best point found: the same point (a box contains its patch), fewer
  iterations. Measured on the rope over the drum of 96 Gregory triangles: no gain - the time is in the search after
  every step for every point, each a Newton iteration on a few rational patches (90 percent of 6 s, against 0.4 s on
  the exact drum); that goes into RG17.11 (surfaceMarkers.md section 4.5).
- contactCurveSurfaceTest: (1) a beam of 8 elements on a plane patch rests at exactly the heights of the same beam
  on the quad of `ObjectContactCurveTriangle` (difference 0.0); (2) a rope of 16 elements (EI 0.05) draped over a drum
  of radius 0.1 on a revolute joint, friction 0.2, the middle node held in $y$, dampers at the nodes: the force
  carries the weight to 0.35 percent after 1 s (the ends still swing a little), the drum does not turn; (3) the same
  rope over the drum as `SmoothTriangleMesh` of 24 x 2 quads lies as over the exact one to $1.0 \cdot 10^{-5}$ m and
  with the same force to $10^{-6}$; (4) the data node of the wrong size refused at Assemble. 2.7 s. Raytraced images
  at the start and the end looked at: the rope drapes over the top of the drum and its ends bend down as cantilevers.

<a id="rg17-8-2"></a>
### RG17.8.2 — ObjectContactSurfaceSurface: the Gauss points of the patches of surface 0 against surface 1 (2026-12-01, #3834)

- surfaceMarkers.md section 4.2 A: `pointsPerPatch` (1 to 5, default 3) Gauss points along $u$ and $v$ on each patch
  of `patches0` (empty: all), each a point against surface 1 with the code of RG17.8.1, the force per area by $w_a w_b
  |\mathbf{r}_{0,u} \times \mathbf{r}_{0,v}|$. A point takes part only where it faces surface 1, $\mathbf{n}_0 \cdot
  \mathbf{n}_1 < 0$, so a closed body can give all its faces: of the cube of six patches only the 9 points of the bottom
  touch the plane. Option B (two passes) is a second item with the markers swapped, so no flag. The coordinates: those
  of the patches with points of surface 0 and the union of the active patches of surface 1, both through
  `GetMarkerODE2Coordinates`.
- contactSurfaceSurfaceTest: (1) the cube on a plane at rest at the penetration $m g/(k a^2)$ to $10^{-9}$, the force
  $m g$; (2) sliding with $\mu = 0.3$ from 1 m/s, it stops after $v_0^2/(2 \mu g)$ to $2.5 \cdot 10^{-5}$ relative;
  (3) the same slide over the top faces of a linear Tet4 block (`ObjectGenericODE2`, bottom on springs), the points
  pass through 12 patches with their coordinates, the slide 1.6 percent longer by the compliance and the vibration of
  the block (E $10^9$); with 10 x 4 cells it took 5 s, almost all in the 461 Jacobians of the system of the block, so 6 x
  2 cells; (4) `patches0` out of range refused. 1.5 s. Raytraced images at the start and the end looked at.

<a id="rg17-11"></a>
### RG17.11 — The closest point of the surface contacts continues across an edge during the Newton iteration (2026-12-02, #3835)

- surfaceMarkers.md section 4.5 A. `CMarker::SurfacePatchNeighbours(patch, neighbours[4])`: `EGeometry::Surface`
  pairs the edges at `Initialize` by their end and middle points (tolerance $10^{-8}$ of the size, sorted by the middle
  point; a seam may pair two edges of one patch), so `SmoothTriangleMesh` needs nothing of its own; the plate and the
  mesh markers by the two nodes of an edge (`DeformableSurface::NeighboursOfSharedEdges`). `mbs.GetMarkerSurfaceOutput`
  returns them as `neighbours`.
- `SurfaceClosestPoint` walks: where the point stops at an edge with the tangential component of the distance vector
  above $10^{-10}$ of the distance - else a point exactly over an edge, the rope over the vertex ring of the meshed drum,
  would try the neighbours at every evaluation -, it continues on the neighbour from its point closest to the edge
  point, if that gives a closer point; at most three steps (a vertex of six triangles). On a deformable surface only
  into the patches the item has: `BuildSurfaceColumns` adds the neighbours of the active patches.
  `ObjectContactSphereSurface` gets its coordinates by `GetMarkerODE2Coordinates` as the line contacts (its
  `GetSurfacePatch` and `PatchOfCoordinates` removed) and maps the force on the surface into the columns of the patch.
- The search after the step: the plan proposed to skip it for points in contact; a ball in contact with the floor of a
  box of plane patches would then never see the wall (its closest point stays inside the floor). Instead it reaches
  only $\min(d, 2 r)$, $r$ the contact radius (the tube radius, at least the length weight; the root of the area
  weight). Most of the rest was the start in the middle of a Gregory triangle: for a far point the Hessian of the
  squared distance is not positive there, and the restart on 81 samples followed; `ClosestPointOnPatch` takes the
  Gauss-Newton matrix of the tangents there instead (from the middle 7 iterations instead of 25).
- smoothMeshSurfaceTest with 500 steps (before 1000): the smooth bore $2.5 \cdot 10^{-3}\,m g$ from the exact one
  (before $0.083\,m g$ at 500 and $5.6 \cdot 10^{-3}\,m g$ at 1000 steps), checked below $0.01\,m g$; the faces
  unchanged. contactCurveSurfaceTest unchanged (0.10902867); the rope over the meshed drum 0.65 s, before 2.05 s,
  against 0.19 s of the exact drum - the remaining time is the evaluation of the Gregory triangles (the post Newton
  step 70 percent, without the search 0.62 s), not the search; the plan's "at the time of the exact drum" is not
  reached. All other test models unchanged.
- surfaceNeighboursTest: the neighbours of a cube of six planes (24 edges), of the drum mesh (240 of 384, the ends and
  the collapsed edges free), of the faces of a Tet4 block (all three edges) and of a plate of 2 x 2 elements (8), each
  mutual across an edge with the same middle point. No simulation, so no images.

<a id="rg11-17"></a>
### RG11.17 — The examples in the documentation: a sub-page for each subfolder of python/Examples (2026-12-02, #3838)

- `examplesDocsEmitter.py`: `exampleSubfolders` lists the subfolders of python/Examples with a page of their own,
  robotics (21 examples, before in the flat list of the Examples) and FurtherExamples (6, before not in the
  documentation); their pages go to docs/generated/examples/robotics/ and .../FurtherExamples/, their index pages
  `roboticsIndex` and `FurtherExamplesIndex` come first in the toctree of the Examples. The labels stay
  `examples-name`, so nothing that cites a page changes; the GitHub links are the same. A demos folder (RG11.18) is one
  line of `exampleSubfolders`.
- The emitter removes the generated pages of its folders that it did not write (first line its banner), so a moved or
  deleted example leaves no page behind; this removed the 21 robotics pages of the flat folder.
- The strict html build passes.

<a id="rg4-71"></a>
### RG4.71 — Robot.SetControl: the control starts at the trajectory (2026-12-02, #3842)

- Found by the demos of 1.14 (repro4 of tmp/ExudynDemos): a UR5 whose start is set only by `SetNodeParameter(nodeGeneric,
  'initialCoordinates', q0)` moved its tool by 41.9 mm in 0.02 s. Cause: the PD control of the model aims at `robot.q0`
  until the first `PreStepControl`, and the solver computes the initial accelerations before it; calling
  `PreStepControl(mbs, 0)` before the solve removes the jump completely.
- `Robot._StartControl`: `SetControl` and both `Create...` functions call `PreStepControl(mbs, 0)` when both a model
  and a control exist, whichever comes last; `modelData` keeps the `mbs`. The reproducer: 0.00 mm in both variants.
  staubliTX2trajectories.py set its start the same way and is covered.
- robotInverseDynamicsTest: the TX2-90L with its start only at the node holds it ($3 \cdot 10^{-19}$), a check more.
  The results of the controlled robots change slightly in the first steps, now with the compensation at $t = 0$:
  robotInverseDynamicsTest, robotModelsTest, robotFrictionEndStopsTest, serialRobotMultiTurnTest (robot B of its own
  control starts with it as well), movingGroundRobotTest, robotUserKinematicTreeTest, serialRobotTest, relative changes
  of $10^{-11}$ to $3 \cdot 10^{-5}$ (the static tracking error of robotInverseDynamicsTest 0.00353 instead of 0.00366).

<a id="rg4-70"></a>
### RG4.70 — ObjectContactConvexConvex: a box sliding over the edge of a polytope (2026-12-02, #3839)

- Reproducer of the demos of 1.14 (repro1 of tmp/ExudynDemos): a box of 0.8 x 0.75 x 0.7 m on a plate of 4 x 2 x
  0.1 m tilted by 0.6 rad. With 1.14.64 it finished (the round-off acceptance of RG4.58), but from the edge on with
  steps down to $6 \cdot 10^{-8}$ s: 134000 steps, 85 s for 2 s without friction, 32000 with friction 0.35.
- Cause: the points of a face on a face were the corners of each shape over the face of the other. A box overhanging
  the edge of a plate rests on its two back corners only (the corners of the plate are far beside the box), and tipping
  about the edge it has no face of the plate along the normal: no corner over a face, the single closest point of GJK
  on the edge of the plate, which jumps along the edge between the evaluations.
- `AddEdgeCrossings`: where a face of one shape is found, also the points where the edges of the other shape near the
  face (both ends within $10^{-2}$ of the size above its lowest point along the normal: the boundary and the diagonal
  of a face, or the edge it touches with) cross the boundary edges of the face (`FaceBoundary`: the edges of its
  triangles that no other has), in the plane of the face; ids after those of the corners, from both ends of the edge
  and the start of the face edge. For a face on a face from the face of shape 1 only, as the corners of both are
  already there.
- The reproducer: 2357 steps and 0.14 s without friction, 2241 steps and 0.13 s with friction; a few step reductions
  remain at the contact switches (10 failed Newton iterations at the tipping). All test models unchanged - a box
  resting fully on a face has no crossings. convexEdgeContactTest (new): both cases, the box off the plate and fewer
  than 20000 Newton iterations (9481 and 11255; before about 780000); raytraced images at the start, at 1.15 s (the box
  tipping over the edge) and at the end looked at.

<a id="rg17-13"></a>
### RG17.13 — SpherePatch as a bowl: the closest point at the pole (2026-12-02, #3840)

- Reproducer of the demos of 1.14 (repro2): (a) a ball released 0.05 m beside the bottom pole of a bowl with vertical
  poles fell through it (13.8 m); (b) with horizontal poles fine; (c) a ball beside the rim shot away (107 m).
- (a): from the start u = v = 0.5 on the far side the Newton iteration of `ClosestPointOnPatch` reaches the pole,
  where $\mathbf{r}_{,u}$ vanishes and u is kept, and v cannot leave it towards the ball: the closest point stayed at
  the pole, the gap was that of the rounded edge, the ball fell past. Now at the first point where $\mathbf{r}_{,u}$
  vanishes and $\mathbf{r}_{,v}$ does not, u is taken from the closest of 17 points at 0.05 in v from it, once per
  iteration. The ball stays in the bowl (0.365, the impact 1.1 mm deep). The theory page no longer advises to keep
  contacts away from the poles.
- (c) is not the continuation across edges, as the reproducer suspected: the closest point is bounded to the patch.
  The ball falls beside the bowl, at a latitude of the patch outside the sphere, behind the inward surface: the
  one-sided contact of RG17.12 (#3837), which takes it over.
- contactSphereSurfaceTest (g): the ball released beside the pole stays on the bowl, at the end 0.365 from the center,
  at most 0.3661; raytraced images at the start and the end looked at. All other test models unchanged.

<a id="rg11-18-1"></a>
### RG11.18.1 — Eleven examples moved to demos, leggedRobot.py to robotics (2026-12-02, #3843)

- `git mv` of the maintainer's list to python/Examples/demos; none reads a file by a relative path, the references in
  the manual and the internals name them without a folder and stay. `examplesDocsEmitter.exampleSubfolders` has the
  line of demos, and `ExtractExamplesWithKeyword` (the examples of the item and function pages) searches demos/ as
  well as robotics/.
- leggedRobot.py (the graphics adjusted by the maintainer): 11.4 Newton iterations per step, 128000 for 14088 steps,
  3.3 s. Its PD control were torque loads computed from sensors in load user functions, outside the Jacobian: Newton
  contracted by a constant 0.13 per iteration. With the loads Jacobian (`AddODE2LoadDependencies`,
  `computeLoadsJacobian = 2`) 7.9 per step and 4.2 s; as two `ObjectConnectorTorsionalSpringDamper` about the joint
  axes, whose offsets and velocity offsets the PreStepUserFunction sets, the same motion (the body at the end within
  $10^{-15}$ of the loads Jacobian), 8.4 per step and 0.70 s; the rest of the iterations likely from the rolling disc
  contact. Tried: `ObjectContactCylinderTriangle` on the infinite plane instead of `ObjectConnectorRollingDiscPenalty`
  (7.3 per step), the same until 2.0 s, then in the hopping the foot is thrown up 1.3 m and the robot falls over, for
  stiffnesses 5e4 and 2e5 and friction zones 1e-2 and 1e-3 - not taken, the difference not understood. A side view;
  raytraced images at 2.3 s (hopping) and at the end looked at.
- contactFlexibleHalfPipe.py: the ball a rigid body with friction 0.5, rolling (a bar through it shows the rotation);
  both flexible-surface examples start the render window before the solve (57 s and 50 s).

<a id="rg17-12"></a>
### RG17.12 — Two-sided surfaces of a thickness, MarkerShellSurface, the normals drawn (2026-12-02, #3837)

- Maintainer 2026-12-02: `MarkerPlateSurface` renamed `MarkerShellSurface` (more general, no deprecation, the marker is
  from 1.15); two-sided by default for the shell, one-sided for the rigid and the FEM surfaces. `git mv` of
  CMarkerPlateSurface.cpp and the mini example; vcxproj, sources.json, the stale generated headers and the item page
  removed; the revision logs and plans keep the old name.
- The markers have `twoSided` and `thickness`; `ComputeSurfaceData` writes `SurfaceMarkerData::twoSided` and
  `halfThickness` (the shell: of its own thickness, or 0: `ComputeThicknessAtPoint` of the element at the point).
  `SurfaceGap` takes the side of the point and subtracts half the thickness, also at the edges, so all three contacts
  follow without a change of their own. In the surface-surface contact a point of a two-sided surface 0 is a sphere of
  half its thickness and always faces surface 1; the facing check takes the normal of surface 1 on the side of the
  point. The check refuses twoSided with thickness 0 on the rigid and FEM surfaces: a point of the surface-surface
  contact (radius 0) would never penetrate.
- `visualizationSettings.contact.showSurfaceNormals`, `surfaceNormalsLength` (0: a quarter of the patch):
  `DrawSurfaceNormal` in VisualizationItemHelpers.h, a blue arrow at (0.5, 0.5) of each patch, from both faces of a
  two-sided layer. Image of a two-sided shell, a two-sided bowl and a one-sided plane looked at.
- Models: contactFlexiblePlate.py and contactSphereDeformableSurfaceTest without `offset=h/2` - (a), (b), (f)
  unchanged to all digits; (g) new: a ball thrown up against the lower face bounces off (before it was pushed up through
  the plate). contactSphereSurfaceTest (h): a ball beside a two-sided bowl falls freely (before 107 m away). The mini
  example on the midsurface (1.25, before 1.26).

<a id="rg4-72"></a>
### RG4.72 — No friction of a pulling contact force (2026-12-02, #3847)

- Found with the cylinder foot of leggedRobot.py (#3846): at the take-off of a hop the linear contact damping pulled
  with up to 300 N, and `ContactPrimitiveForce` multiplied the friction coefficient with the signed normal force, so
  the friction turned along the sliding and accelerated it - the foot spun at 47 rad/s and was thrown 1.3 m up. The
  comment there already warned of it for adhesion; the bristle friction took `Maximum(0, ...)` already.
- The friction of the pressing part only, for the regularized and the sliding friction; the documentation of the
  damping at the end of a contact says so. Nine test models changed, by $10^{-11}$ (cylinderContactTest) to
  $7 \cdot 10^{-4}$ relative, sphereTriangleTest2 (several balls in a bowl of triangles, chaotic) by 0.18 of 4.36. The
  references of the fast module are recorded again at the release (RG1.12).
- The cylinder foot is no longer thrown up, but the robot still falls over in the hopping phase: its foot slides back
  twice as far at the take-off as the rolling disc; neither the Hunt-Crossley model, the bristle friction nor a third
  of the stiffness changed it. #3846 stays open (RG4.73); leggedRobot.py has both foot contacts, `footContact`, the
  rolling disc the default.

<a id="rg5-20"></a>
### RG5.20 — The fastmath build (2026-12-02, #3845)

- Done by a sub-agent in a worktree (branch rg5-20-fastmath, venvP312), integrated. `setup.py --fastmath`,
  `EXUDYN_COMPILE_EXUDYN_FASTMATH`, `[tool.exudyn]`, `exudev build --fastmath` build `exudynCPPfastmath`, loaded with
  `EXUDYN_MODULE=fastmath`; `runTestSuite.py --fastmath-module`. It is the fast module (`__FAST_EXUDYN_LINALG`, AVX2)
  plus `EXUDYN_LIBRARY_MATH` - `EM::Sin` etc. call the std functions instead of the musl port of PortableMath.cpp,
  the "native math functions" - and fast floating point: MSVC `/fp:fast` (`/fp:precise` and `-ffp-contract=off` of the
  common options removed for this module); gcc/clang `-fno-math-errno -fno-trapping-math -fno-signed-zeros
  -fassociative-math -freciprocal-math -ffp-contract=fast`, not `-ffinite-math-only` (the solvers test isnan and
  isfinite) nor `-ffast-math` (flush-to-zero for the whole process), no `-march=native`. The gcc/clang path is not
  compiled yet.
- Measured on Windows, one thread, median of three: curve contact (contactCurveWithLongCurve, chaotic) 1.29 s regular,
  1.09 fast, 1.04 fastmath; ObjectSolidFEM (solidFEMCantilever, 480 Tet10) 10.6 / 7.87 / 7.68 s, results within
  $10^{-15}$; GeneralContact (1000 spheres, explicit) 41.6 / 43.3 / 20.5 s - the factor 2 only by `/fp:fast`: with
  `/fp:precise /fp:contract` 42.0 s, the solid 8.71 s.
- The suite with fastmath: 83 of 482 test models and 5 of 128 mini examples beyond their tolerance (the fast module
  7), 73 of them below $10^{-10}$ relative, the largest real ones 7.8e-5 (explicitSolversPostNewtonTest) and 4.7e-5
  (contactPrimitivesTableTest). **Risk**: under MSVC `/fp:fast` the comparisons with NaN are not kept - generalized-
  alpha with a NaN load returned success with NaN coordinates, the adaptive DOPRI5 accepted a NaN step
  (explicitRollingDiscTest). The manual and setup.py say so; the safe variant `/fp:precise /fp:contract` would keep the
  NaN checks but lose most of the gain - for the maintainer's decision.
- Found on the way: rigidBodyCenterOfMass2DTest counts rejected inputs, which the fast modules compile out, and is
  not in NotJudgedOutsideRegularModule; the docstring of exudynCPPfast says /fp:fast, it is built with /fp:precise.

<a id="rg9-20-1"></a>
### RG9.20.1 — The force sensor framework and the mass point (2026-12-02, #1989)

- `CSystem::ComputeBodyGeneralizedForce(body, sources, force)`: on the ODE2 coordinates of the body, the connectors
  whose LTG list meets them by minus their ODE2 left-hand side (`ComputeObjectODE2LHS`, the path of `ComputeItem`),
  the constraints by minus their reaction forces (`ComputeObjectReactionForces` with the current multipliers), the
  loads whose LTG meets them (`ComputeODE2SingleLoadLTG`) by `ComputeODE2SingleLoad` into a system vector, with the
  load factor. The lists are found at each evaluation, by the LTG lists - no list at Assemble yet; a cache is for the
  sub-steps with larger bodies if the cost shows.
- `SensorBody` with `Force` on `MassPoint`, `MassPoint2D`, `Mass1D` (by the type name): the global force, 2D with a
  zero third component, 1D along the first column of its rotation; `forceSources` 1 connectors, 2 constraints,
  4 loads, default 7. The check refuses a node shared with another object that is no connector (two mass points on
  one node, an ObjectGenericODE2 over it); the availability check of the output variable is skipped for these bodies.
- Not done in this sub-step, against the design: the GeneralContact as a source (the automatic
  `computeContactForces`) - moved to RG9.20.2, whose test has a body on a GeneralContact ground.
- sensorBodyForceMassPointTest: (a) a mass on a spring under gravity at rest, the spring $+m g$, the gravity $-m g$,
  together $3 \cdot 10^{-14}$; (b) a pendulum on a distance constraint: the constraint force against its tension
  times the direction to $10^{-14}$, all forces against $m \ddot{\mathbf{x}}$ to $2 \cdot 10^{-7}$, at most $3 m g$ at
  the bottom; (c) a 2D mass point and a 1D mass along y on springs; (d) two mass points on one node refused. Images
  of the pendulum looked at.

<a id="rg4-73"></a>
### RG4.73 (open) — The cylinder foot of leggedRobot.py: the cause (2026-12-02, #3846)

- leggedRobot.py builds both robots side by side (x = -0.4 the rolling disc, x = 0.4 the cylinder), with the sensors of
  the feet (position, velocity, contact force) and of the bodies. At the take-off of the hop (t = 2.0-2.15 s) the
  damping pulls the foot to the ground with up to 150 N (disc) and 180 N (cylinder, two points with $k_c$ and $d_c$
  each), the weight being 48 N. ObjectConnectorRollingDiscPenalty takes the friction of $|f_n|$ (`fabs(contactForce)`),
  116 N at t = 2.10 s, and holds the foot; the cylinder takes the pressing force only (#3847), its foot swings back
  in the air (-4 m/s) and the robot falls.
- Experiments: with a tenth of the damping both fall (no pulling force); the cylinder with a user function of the
  same law (k/2, d/2 per point) and the friction of $|f_n|$ hops as the disc, with $\max(f_n, 0)$ it falls; friction
  0.8, 1.2 and 2, the rolling resistance of either and half the stiffness per point do not change it; Hunt-Crossley on
  the cylinder falls too.
- The other differences, in theoryContact.md (sec-contact-cylinder-disc): one point against two with $k_c$, $d_c$ each;
  the quadratic regularization and the data direction of the disc; anisotropic friction of the disc;
  `rollingViscousFriction` a force against the trail velocity at the disc (also in sliding), a torque against the
  rolling at the cylinder. ObjectContactConvexRoll takes $|f_n|$ as the disc. The item description of the disc showed
  $f_n$ where the code takes $|f_n|$; corrected, and the section on contact damping names the two exceptions.
- Open for the maintainer: align the disc and the convex roll to the pressing force; a hop motion that does not rely
  on a sticky ground.

### RG17.12 — addendum: the two-sided surface 0 of ObjectContactSurfaceSurface (2026-12-02)

- contactSurfaceSurfaceTest (5): a plate of thickness 0.02 as MarkerRigidSurface with its mid-surface patch, the
  normal upwards, away from the plane: two-sided it rests on its lower face, its middle at $h/2 - m g/(k a^2)$ to
  $10^{-14}$, the force the weight; one-sided its points do not face the plane and it falls through. Images looked at.

<a id="rg5-20-1"></a>
### RG5.20.1 — The nan checks of the solvers by the bits of the exponent (2026-12-02, #3848)

- `EXUstd::IsFinite(x)`: the exponent bits by `std::memcpy` to an integer, for double and float; an integer test that
  `/fp:fast` cannot remove. It replaces `std::isnan`/`std::isfinite` in the divergence check of the Newton method
  (CSolverBase), the residual of the implicit Runge-Kutta solvers, the finite check of the explicit stages, and
  `!(error <= 1e300)` of the step size controller; the convergence tests `residual <= tolerance` require a finite
  residual. The cause of the nan of explicitRollingDiscTest in the fastmath module was `if (err == 0.)` of the explicit
  error estimate: under `/fp:fast` MSVC compiles `==` without the parity test of unordered operands, a nan error was
  taken as 0, set to $10^{-12}$ and the step accepted with the largest increase.
- With a nan load from t = 0.05: generalized-alpha and the trapezoidal rule stop with a SolverError in the fastmath
  module as in the regular one (before: success with nan coordinates); explicitRollingDiscTest passes in the fastmath
  module. Large finite numbers, the idea of a bound like $10^{20}$, are caught by `newton.maximumSolutionNorm` (default
  $10^{38}$ for the squared norm) already; nan arises without them - a user function, 0/0, the normalization of a
  zero vector, `acos` beyond 1 -, so the bit test is needed.
- In every module, not only fastmath: ExplicitEuler and the other fixed step solvers continue with nan coordinates and
  return success, DOPRI5 accepts nan steps at minStepSize - #3849, RG5.20.2.

<a id="rg9-20-2"></a>
### RG9.20.2 — Force and torque of a rigid body (2026-12-02, #1989)

- SensorBody on `ObjectRigidBody` and `ObjectRigidBody2D`: `Force`, `Torque`, `ForceLocal`, `TorqueLocal` from the
  generalized forces of `CSystem::ComputeBodyGeneralizedForce`: the force from the translational coordinates, the
  torque about the reference point $\boldsymbol{\tau} = (\mathbf{G}\mathbf{G}^{\mathrm{T}})^{-1}\mathbf{G}\mathbf{Q}_\theta$
  with the global $\mathbf{G}$ of the node (`CNodeRigidBody::GetG`), for all parametrizations - for three parameters
  $\mathbf{G}^{-\mathrm{T}}\mathbf{Q}_\theta$, for Euler parameters without the part along them; an evaluation error
  where $\det(\mathbf{G}\mathbf{G}^{\mathrm{T}})$ vanishes (Tait-Bryan, Euler angles). 2D: $[Q_x, Q_y, 0]$ and
  $[0, 0, Q_\varphi]$. The local values with the rotation of the body. `BodyForceKind` by the type name replaces the
  number of translational coordinates of RG9.20.1.
- The GeneralContact as source, bit 8 of `forceSources`, default now 15: each active and finalized GeneralContact is
  evaluated once more by `ComputeODE2RHS` into a vector of the system size, with its own temporary array of the number
  of threads, the active sets of its last post Newton step as in the solver - not the stored `systemODE2RhsContactForces`
  of the design, which is that of the last evaluation of the solver (for RK44 a stage, not the output state);
  `computeContactForces` is not switched on.
- sensorBodyForceRigidBodyTest: (a) a bar on a spherical joint, tumbling for 1 s with an initial angular velocity, for
  Euler parameters, the rotation vector and Rxyz: all forces against $m \mathbf{a}$ to $10^{-14}$, TorqueLocal against
  $\mathbf{J}\boldsymbol{\alpha} + \boldsymbol{\omega} \times \mathbf{J}\boldsymbol{\omega}$ to $2 \cdot 10^{-9}$, the
  torque of the joint against the moment of its force about the reference point to $10^{-14}$, the local against the
  global values, the torque of gravity 0; (b) a 2D bar on a revolute joint: $m \mathbf{a}$ and $J \alpha$; (c) a cube on
  four spheres of a GeneralContact at rest: the contact force the weight to $10^{-8}$, its torque 0, all forces
  $2 \cdot 10^{-7}$; (d) two rigid bodies on one node refused. Images of the tumbling bar looked at.

<a id="rg4-73-done"></a>
### RG4.73 — The friction of the pressing force in the disc and the convex roll; leggedRobot.py (2026-12-02, #3846, #3850)

- Maintainer 2026-12-02: the disc and the convex roll take the friction of the pressing force only, as all contacts.
  ObjectConnectorRollingDiscPenalty: `ComputeSlipForce` with $\max(f_n, 0)$ instead of $|f_n|$, also the rolling
  viscous force; ObjectContactConvexRoll: $\max(-F_N, 0)$ (its $F_N$ is negative when pressing). The reason in
  revisions.md, the item texts and theoryContact.md: the friction of the pulling damping force held a body leaving the
  ground as if the ground were sticky. Test references: ConvexContactTest $1.8 \cdot 10^{-6}$ relative,
  roboticsMobileKinematicsTest $-3.9 \cdot 10^{-3}$ relative; the other rolling disc tests unchanged (no pulling force).
  The 11 user-function examples of the primitive contacts took the friction of the signed $f_N$; now of
  $\max(f_N, 0)$, as the built-in law.
- With the change both robots of leggedRobot.py move alike (the slide at the take-off 0.82 m for both) and fall.
  Parameter study (scripts legStudy*.py, about 1500 runs, 2-3 s each, 14 processes): (1) the motion - knee angle 20-40
  degrees, the stretch 0.1-0.3 s, the lean of the body -10 to 15 degrees, the hip following 0.3-0.7 of the knee, the
  steps in the air, the PD stiffness 100-300: every variant whose foot leaves the ground falls after it; with a knee
  angle of 20 degrees (no lift-off) and the body leaning back 5 degrees both robots move forward and stay upright to
  about 3.6 s (rolling on the foot), and all variants fall between 3.3 and 5.4 s; (2) a balance feedback of the pitch
  angles and rates of leg and body on the desired knee and hip angles, a grid and two random searches (1000 runs, PD
  stiffness up to 3000): none keeps a robot upright for 5 s. A robot on a round foot without an ankle is an inverted
  pendulum; the internal torques cannot change its angular momentum about the contact point, only shift the center of
  mass, which needs a model-based controller (LQR of the linearized robot), not a tuned feedback.
- leggedRobot.py: knee 20 degrees, lean -5 degrees, PD stiffness 300, end 3 s: both robots move forward on their foot
  and are upright at the end (body at 0.99 m); the header says that they topple about 0.6 s later and that the cylinder
  is the recommended contact. Images at 0, 2.2 and 3 s looked at.
- Open as RG4.73.1: a balance control by LQR, then a hop.

<a id="rg5-20-2"></a>
### RG5.20.2 — The explicit solvers stop at coordinates that are not finite (2026-12-02, #3849)

- CSolverExplicitTimeInt::Newton (the step): after an accepted step, the ODE2 coordinates and velocities and the ODE1
  coordinates are tested with `EXUstd::IsFinite`; not finite: `conv.newtonSolutionDiverged`, the step fails, and
  `ReduceStepSize` returns false for it, so that the solver stops with a SolverError instead of reducing forever. Cost:
  one pass over the coordinates per step. DOPRI5 at minStepSize with a nan error: the accepted nan step is caught the
  same way.
- With a nan load from t = 0.05 (nanCheck): GeneralizedAlpha, TrapezoidalIndex2, DOPRI5 and ExplicitEuler stop with a
  SolverError (before: DOPRI5 and ExplicitEuler returned success). The message is that of the step reduction ("solution
  diverged").

<a id="rg5-20-closed"></a>
### RG5.20 closed — the fastmath module stays outside the test suite (2026-12-07, #3928)

- Maintainer: the fastmath module shows what is ultimately possible; the user checks its results against the regular
  module, which is checked and is the reference; it is built by the user only, as the fast module on macOS; the
  releases carry the fast module (AVX2, no range checks). `/fp:fast` stays. Recorded as D19 in DECISIONS.md.
- `runTestSuite.py --fastmath-module` removed; WORKFLOW.md says that a single trial run with `EXUDYN_MODULE=fastmath`
  only shows that nothing crashes or goes entirely wrong. The docstring of `exudynCPPfast` said `/fp:fast`; it is built
  with `/fp:precise` and now names the vector extensions.
- The trial run (1.14.156, parallel, 69 s): no crash, no exception, no NaN; 87 of 520 test models and 4 of 130 mini
  examples beyond their tolerance (2026-12-02: 83 of 482 and 5 of 128). 61 of the 91 below $10^{-10}$ relative; above
  $10^{-5}$ only contact with friction (generalContactFrictionTests $10^{-3}$, roboticsMobileKinematicsTest,
  contactPrimitivesTableTest, explicitSolversPostNewtonTest $10^{-4}$). Five models fail an inner check with a tight
  tolerance; in contactSphereSurfaceTest (e) the gap at t = 0 is $+7 \cdot 10^{-17}$ instead of
  $-3 \cdot 10^{-17}$, counted as the ball leaving the sphere - the motion agrees with the regular module to
  $10^{-12}$.

<a id="rg9-20-3"></a>
### RG9.20.3 — The generalized force of FFRF bodies and superelements (2026-12-02, #1989)

- The output variable `ForceCoordinates` (bit 37): the generalized force vector of `ComputeBodyGeneralizedForce`, for
  all body kinds of the force sensor and every superelement (CObjectType::SuperElement: ObjectGenericODE2, ...).
  ObjectFFRF and ObjectFFRFreducedOrder: Force, Torque, ForceLocal, TorqueLocal of the reference frame (node 0) as for a
  rigid body - the moment about the reference point follows from the generalized forces on the rotation parameters
  with $\mathbf{G}$, as $\mathbf{Q}_\theta = \mathbf{G}_{local}^{\mathrm{T}} ((\bar{\mathbf{x}} + \bar{\mathbf{u}})
  \times \mathbf{A}^{\mathrm{T}}\mathbf{f})$; the local values in the frame of the node.
- sensorBodyForceFFRFTest: (a) a CMS beam (netgenTestMesh, 4 modes) clamped under gravity, static: the clamp the weight
  392.4 N exactly, all forces and torques 0, the torque of gravity that of the weight at the center of mass to 1e-2
  (deformation); (b) the free beam with a force on its tip node: Force the load, Torque its moment, the modal part of
  ForceCoordinates the mode shapes of the node times the load, to round-off; (c) ObjectGenericODE2 block, a force on a
  node: ForceCoordinates the load on its three coordinates, 0 elsewhere; (d) a mass point on a node of the block
  refused. Image of the bent beam looked at.

<a id="rg9-20-4"></a>
### RG9.20.4 — Force and torque of a link of a kinematic tree (2026-12-03, #1989)

- SensorKinematicTree with `Force`, `Torque`, `ForceLocal`, `TorqueLocal`, a new parameter `jointReaction` (default
  True). The forces of the items on `MarkerKinematicTreeRigid` as point forces: all of them reach the tree through
  `ComputeMarkerData`, so the sensor sets a mode of the tree (`virtualJacobianLinks`, `virtualJacobianPoint`) in which
  the Jacobians of the markers of the selected links are those of one rigid motion of these links about a point,
  $[\mathbf{I} \,|\, -\tilde{\mathbf{r}}]$ and $[\mathbf{0} \,|\, \mathbf{I}]$; the generalized force of each item is
  then its force and its torque about the point. Connectors by `ComputeObjectODE2LHS`, constraints by
  `ComputeReactionForcesConnector` or $\mathbf{C}_q^{\mathrm{T}}\boldsymbol{\lambda}$, loads by `ComputeODE2SingleLoad`.
  An item with a marker of the tree between its first and its last marker is refused at evaluation (its part of the
  local vector is not known); the GeneralContact is not included.
- Joint reaction: the recursive Newton-Euler pass with the current `Coordinates_tt` gives the forces of the subtree at
  the origin of the link in its frame (gravity as an acceleration of the base, `linkForces`/`linkTorques` already
  subtracted); less the items on the markers of the link and its descendants. The component along the joint axis is
  the joint force: `jointForceVector`, the control and the `forceUserFunction` - so the function is not refused, as
  the plan had considered. External force: the items on the markers of the link, its `linkForces`, `linkTorques` and
  weight. The torque about `localPosition`. A floating base is refused for the joint reaction in the check.
- kinematicTreeJointForceTest, instead of the comparison with rigid bodies and joints of the plan: (a) the tree of five
  links of kinematicTreeLinkForcesTest with gravity, joint forces, link forces, a force and a torque load and a
  CartesianSpringDamper, after 0.2 s of RK44, with $\ddot{\mathbf{q}} = \mathbf{M}^{-1}\mathbf{f}$: the joint reaction
  of every link against Newton-Euler of its subtree from the sensor kinematics, $10^{-15}$ relative; the axial
  component against the joint forces, the external force, the local values and the torque about a point, $10^{-14}$;
  (b) a link held at its end by an ObjectJointGeneric, static: the joint carries $mg/2$, no torque. Images looked at.

- The step as planned (the plan text):

  The links of `ObjectKinematicTree`, through `SensorKinematicTree` with `Force` / `Torque` (and the local variants). If possible - the feasibility is the first part of the step, and if it fails the step records why and the tree is refused in the check.

  Two quantities of a link $i$, both at the current state:

  - **The external force on the link**: the loads and connectors on `MarkerKinematicTreeRigid` of link $i$, as the point forces and torques they apply before the projection into the joint coordinates, plus the link's own `linkForces` / `linkTorques` and gravity (selected by the sources as in RG9.20.1);
  - **The joint reaction**: the force and torque the parent transmits to link $i$ through its joint, by the recursive Newton-Euler pass the tree already uses for its ODE2 LHS - for each link $\mathbf{f}_i = \mathbf{M}_i \mathbf{a}_i + \mathbf{v}_i \times^* \mathbf{M}_i \mathbf{v}_i - \mathbf{f}^{\mathrm{ext}}_i$, accumulated from the tips to the root, with the accelerations from the current `Coordinates_tt`. Its component along the joint axis is the joint force (driving plus `jointForceVector` plus control), the others the constraint reaction.

  The sensor chooses between them by a parameter (default: the joint reaction, which is what a force sensor in a robot joint measures); the reference point is the joint frame of the link, the force in global or in the link frame.

  Refused: a tree whose link markers carry items whose point force cannot be recovered (a user connector that gives only generalized forces), a `forceUserFunction` of the tree acting on the joint coordinates (counted only in the joint component, the check warns rather than refuses if that is the agreed meaning).

  Test model: a two-link planar arm at rest under gravity (the base joint reaction equal to the weight of both links and its moment), and in motion against the same arm built of rigid bodies and revolute joints with the joint `Force` / `Torque` outputs.

### RG5.9.14 — the deep nested dissection on the performance models (2026-12-02, #3632)

- Measured by a sub-agent (venvP312, 8 threads, default COLAMD against ND depth 12, fact / solve / total in s):

| model | n | fact. / solves | total | fact | solve |
|---|---|---|---|---|---|
| perfSolidFEM Tet4 | 3234 | 2 / 80 | 0.198 -> 0.195 | 0.066 -> 0.073 | 0.029 -> 0.020 |
| perfSolidFEM Tet10 | 3234 | 2 / 81 | 0.343 -> 0.463 | 0.044 -> 0.146 | 0.038 -> 0.102 |
| Tet4 | 15246 | 2 / 81 | 2.17 -> 1.12 | 0.97 -> 0.53 | 0.82 -> 0.27 |
| Tet4 | 47616 | 2 / 41 | 10.7 -> 5.3 | 8.07 -> 3.87 | 1.94 -> 0.73 |
| Tet10 | 15246 | 2 / 81 | 2.21 -> 3.07 | 1.03 -> 2.13 | 0.89 -> 0.66 |
| perf3DRigidBodies | 5200 | 52 / 4364 | 1.01 -> 0.80 | 0.31 -> 0.23 | 0.296 -> 0.168 |
| mass-spring chain, rigid | 30000 | 2 / 66 | 0.088 -> 0.079 | 0.011 -> 0.012 | 0.018 -> 0.007 |
| beam, 1000 elements | 8014 | 198 / 495 | 1.85 -> 2.31 | 1.33 -> 1.82 | 0.050 -> 0.035 |
| ANCF cable, 1500 elements | 9009 | 430 / 1150 | 4.17 -> 11.3 | 2.21 -> 9.35 | 0.114 -> 0.120 |

- 1 thread: ND better only for Tet4 (15246: fact 1.05 -> 0.50, solve 0.87 -> 0.61). Depths 8-14 alike. Results agree to
  $10^{-10}$ (FEM, beam, chains); perf3DRigidBodies and ANCF $10^{-7}$ to $3 \cdot 10^{-5}$, the spread of the default
  between 1 and 8 threads.
- Chains of 30000: the ND ordering 0.04-0.1 s in the factorization of computeInitialAccelerations, which is outside
  every solver timer, also timer.total; ND pays after 200-500 solves per ordering. ANCF: with the pivot threshold 1e-3
  nearly every ND factorization falls back to the serial solve (4.4 times slower), with 1e-6 as fast as COLAMD.
- Recommendation: no automatic switch by size; at most a trial ND factorization above 5000-10000 unknowns, 4 threads
  and about 30 solves per factorization, kept when the saved substitution outweighs it. Found: the untimed initial
  factorization; the sub-timers of models with a mass matrix exceed timer.total (massMatrix counted twice?).

<a id="rg17-15"></a>
### RG17.15 — The contact drawing settings in contact.show; surfaces and curves drawn by the contact items (2026-12-03, #3852)

- `VSettingsContactShow` gains `curves`, `circles`, `points`, `surfaces`, `surfaceNormals`, `forces`, `forceValues`,
  `searchTree`, `searchTreeCells`, `boundingBoxes`; `VSettingsContactColor` gains `surfaces`, `searchTree`,
  `boundingBoxes`; `contact` gains `pointsSize`, `forcesFactor`, `forcesRadius` and `surfaceMinTiling` (2). The old
  names of the table are deprecated until 2029 and forward to the new ones. Deviation from the table:
  `connectors.showContact` forwards to `contact.show.curves` only - the generated forward is one-to-one; the old
  models that set it are changed to set the three flags. `connectors.contactPointsDefaultSize` forwards to
  `contact.pointsSize`.
- The contact items draw the surfaces of their surface markers (`DrawContactSurface`): each patch subdivided in both
  directions by the angle of its normals on a $3 \times 3$ grid, $\lceil \varphi / \varphi_{\mathrm{tiling}} \rceil$
  with `openGL.advanced.curvedTriangleTilingAngle`, at least `contact.surfaceMinTiling`, at most
  `curvedTriangleMaxTiling`; collapsed triangles at a pole left out; the normals with them. `DrawContactCurve` draws the
  curve markers of CircleCurve, SphereCurve, CurveTriangle, CurveCurve, CurveSurface by `contact.tilingCurves` lines
  per segment. The surface markers draw their base: the point of the underlying marker, the plate nodes, the mesh
  nodes of the faces; `pointsPerPatch` deprecated with advice (no effect).
- The cable contacts, CurveCircles and ContactCoordinate split their drawing into curves, circles and points. Local
  aliases of `contact.show` replaced by the full name, as tools/itemDrawingReport.py reads the settings by name.
- About 50 examples, test models and pages changed to the new names by a script (the tracker files it touched
  restored). contactDrawingSettingsTest: the triangles of a plane and a spherical patch by the tiling angle and the
  minimum, the normals, a curve by tilingCurves, the points of ContactCoordinate, the forwards.
  contactSurfaceSurfaceTest shows the surfaces by `contact.show.surfaces`; its case (3) with ObjectSolidFEM instead of
  the linear ObjectGenericODE2 (same result, 0.60 s instead of 0.75 s). Graphics references of the six surface
  mini examples, the parameter conversion record and the drawing settings of seven items updated. Images of the
  surface-surface block, the deformable surfaces, the cable contact and the surface neighbours looked at.

- The step as planned, with the table of names the maintainer decided (the plan text):

  Maintainer 2026-12-02: the contact drawing settings belong to visualizationSettings.contact, the switches to contact.show; the surfaces and curves of the contact items are drawn by the contact items under contact.show (default off, switchable in the renderer), the markers draw what they are based on (as MarkerSuperElement* draws its nodes); connectors.showContact is historic (the 2D cable contacts). Proposal for decision - the old names deprecated (Deprecated(version, 2031)), redirected to the new ones:

  | now | proposed | what it switches / note |
  |---|---|---|
  | `connectors.showContact` | `contact.show.curves`, `contact.show.circles`, `contact.show.points` | the curve segments of ObjectContactCurveCircles and the cable segments of ObjectContactCircleCable2D / FrictionCircleCable2D; their circles; the two points of ObjectContactCoordinate and the contact points of the cable contacts. The deprecated flag sets all three |
  | - (new) | `contact.show.curves` | also the curves of ObjectContactSphereCurve, CurveCurve, CurveSurface (the curve markers) |
  | - (new) | `contact.show.surfaces` | the patches of the surface markers of ObjectContactSphereSurface, CurveSurface, SurfaceSurface, drawn by the contact item |
  | `contact.showSurfaceNormals` | `contact.show.surfaceNormals` | the normals of those patches, drawn with them by the contact item |
  | `contact.surfaceNormalsLength` | stays | default 0.1 m (done 2026-12-02); 0: a quarter of the patch |
  | `contact.showContactForces` | `contact.show.forces` | the prefix contact is redundant inside contact |
  | `contact.showContactForcesValues` | `contact.show.forceValues` | |
  | `contact.contactForcesFactor` | `contact.forcesFactor` | length per force |
  | `contact.contactForcesRadius` | `contact.forcesRadius` | |
  | `contact.showSearchTree` | `contact.show.searchTree` | GeneralContact |
  | `contact.showSearchTreeCells` | `contact.show.searchTreeCells` | |
  | `contact.showBoundingBoxes` | `contact.show.boundingBoxes` | |
  | `contact.colorSearchTree` | `contact.color.searchTree` | as the colors of the shapes |
  | `contact.colorBoundingBoxes` | `contact.color.boundingBoxes` | |
  | `contact.contactPointsDefaultSize` | `contact.pointsSize` | the radius of the points of show.points |
  | `connectors.contactPointsDefaultSize` | removed (deprecated) | marked 'do not use' already |
  | `contact.tilingSpheres`, `contact.tilingCurves` | stay | |

  The surface markers (MarkerRigidSurface, MarkerShellSurface, MarkerSuperElementSurface) then draw with `show=True` their base - the body point, the shell, the mesh nodes of the faces (markers.showMarkerNodes as MarkerSuperElement*) - and no longer their patches; to be decided with the table. Test: a model drawing every switch, images; the renderer dialog lists contact.show.

  Maintainer 2026-12-03: as proposed; the deprecated names until 2029 (Deprecated(version, 2029)). The tiling of the drawn patches: until now pointsPerPatch of the visualization of each surface marker; the contact items draw them subdivided by their curvature (openGL.advanced.curvedTriangleTilingAngle, at most curvedTriangleMaxTiling), at least contact.surfaceMinTiling - as the contour of the curved triangles.

  Issue #3852.

<a id="rg4-73-1"></a>
### RG4.73.1 — leggedRobot.py balances by an LQR and hops (2026-12-03, #3853, sub-agent)

- The robot (foot, leg, femoral and a long body, a bar $0.2\times0.8\times0.1$ m of 4 kg, kept in its plane by an
  ObjectJointGeneric with `constrainedAxes=[1,0,0,0,1,1]`; without it the thin disc topples sideways) balances with an
  LQR of the planar model, linearized in the crouch ($q_k=1.4$), state $z=[\varphi_1,q_k,q_h,p]$ with $p$ the angular
  momentum about the contact point, the joint rates $v$ as inputs: $\dot\varphi_1=(p-M_{01}v_k-M_{02}v_h)/M_{00}$,
  $\dot q=v$, $\dot p=-\partial^2V/\partial\varphi_1\partial q\,\delta q$. $Q=\mathrm{diag}(100,10,10,10)$, $R=I$;
  closed loop $-2.18$, $-3.74\pm1.04i$, $-5.99$ against the open loop $\pm3.24$; the Riccati equation by the stable
  eigenvectors of the Hamiltonian (numpy only). A full-state LQR on angles and rates diverged: its rate gains cancel
  fast modes the compliant contact does not reproduce. The pitch inertia of the long body is essential (a cube fails).
- Hop: the knee stretches from 1.4 to 0.2 in 0.15 s along $s^2$ (a smooth step ends with zero rate and does not lift
  off) while the hip holds the body angle. Flight: knee and hip by Gauss--Newton such that $p=0$ after the touchdown,
  $y_c=(-L_c+m h_c v_y)/(m v_{z,\mathrm{td}})$ with $L_c$ conserved about the center of mass. Lift-off detected by the
  foot height, as the linear contact damping pulls just before (-7.6 N disc, -11.9 N cylinder).
- Both robots: three flights of 0.2 s, 6.5--6.9 cm clearance, normal force zero in the air, upright at the end (pitch
  $<0.03$ at 6 s, $10^{-3}$ at 7.5 s); robust to $\pm10\,\%$ foot radius, $\pm12\,\%$ body mass, $\pm25\,\%$ bar
  length, servo stiffness 800--1500; fails at $\pm20\,\%$ foot radius. The hops are in place (about $-1$ cm per hop):
  a knee push gives $L_c\approx-0.4$, $v_y\approx-0.1$ m/s; lean phases, a shifted reference and body-angle profiles in
  the push made the robot fall. A forward hop needs a landing with nonzero $p$ or a planned push. Images at 0, 0.75 and
  6 s looked at.

<a id="rg5-9-14-2"></a>
### RG5.9.14 (continued) — the timers of the initialization, the pivot threshold, the structured factorization (2026-12-03, #3854, #3632, sub-agent)

- Venv P311, 8 threads. The initial-accelerations factorization was outside every timer because `timer.Reset` came
  after `InitializeSolver`; the computations of the initialization (`PostInitializeSolverSpecific`, the initial
  accelerations with their factorization and solves) are now in the sub-timers and in `timer.total`. Wall time minus
  `timer.total` of the FEM blocks 0.18 $\to$ 0.002 s; perfSolidFEM tet4 0.115 $\to$ 0.135 s (the performance history
  rises for models with constraints). `massMatrix` and `python` ran inside `totalJacobian` and were added again in
  `Sum()`, the PostNewton user function inside `postNewton`; they now pause the enclosing timer.
- Pivot threshold $\tau$: the diagonal is taken if $|a_{jj}| \ge \tau \max_i |a_{ij}|$ on the unscaled column; ANCF
  slopes have the ratio $\approx h$ ($8.9\cdot10^{-4}$ for 1500 elements), so with $\tau=10^{-3}$ 455 of 464
  factorizations fell back to the serial solve (4.95 s against 2.09 s COLAMD); $\tau=10^{-6}$, now the default: 3 of
  449, 1.88 s. A scaling $SAS$, $S=\mathrm{diag}(1/\sqrt{|a_{ii}|})$, made $\tau$ unit-independent but
  perf3DRigidBodies 20 % slower; dropped.
- ND on the performance models (total, COLAMD $\to$ ND): Tet4 15609 unknowns 2.27 $\to$ 1.38 s (8 threads), 3.54
  $\to$ 3.21 s (1 thread); perf3DRigidBodies 0.97 $\to$ 0.86 s; Tet10 1.83 $\to$ 2.62 s, revolute chains 0.88 $\to$
  1.09 s, spring chains and models below 2000 unknowns even or slower. It stays experimental and off.
- A prototype block LU on the mbs graph (dense blocks per node with its own AE and per constraint, ND of the block
  graph, partial pivoting only inside blocks, the elimination tree on OpenMP threads; scratchpad, not in the
  repository): per Jacobian against COLAMD analysis plus factorization, ANCF 6006: 2.2 $\to$ 0.43 ms, beam 6012: 1.9
  $\to$ 0.51 ms, spring chain 15000: 3.5 $\to$ 1.05 ms on 8 threads; rigid chains with joints lose 4--6 digits
  (relative residual $10^{-4}$ for 1000, $5\cdot10^{-2}$ for 5000 bodies; the Schur complement of the constraints
  needs pivoting between blocks); FEM meshes 481 ms against 23 ms. The solve is not faster than the row substitution.
  Much of the gain is the COLAMD analysis repeated at every factorization (25--30 % of the factorization timer on
  chains, beams and cables): keeping the analysis while the pattern holds is the cheaper target. A real block solver
  (about 1000 lines) not pursued.

<a id="rg11-17-1"></a>
### RG11.17.1 — The html navigation shows the folders of the examples and test models (2026-12-03, #3856)

- Maintainer 2026-12-03: the examples and test models are too many for the navigation bar, where the new subfolders
  of the examples look like the files next to them; navigate by the page of the folder instead.
- tools/generators/examplesDocsEmitter.py: an index page has the toctree of its subfolders only (maxdepth 1) and a
  table of its files, each a `{doc}` link with the first sentence of the `# Details:` block of its header (at most 120
  characters, the Markdown characters escaped). conf.py marks the source pages orphan in `doctree-read`
  (`MarkSourcePagesOrphan`) rather than by front matter, which would move the generated banner off the first line.
- The navigation of the built pages: Examples with demos, robotics and FurtherExamples, TestModels without children;
  the source pages keep their labels and are reached from the tables, the item pages and the search. The strict
  build has no warning; the PDF had the listings excluded already.

<a id="rg9-20-5"></a>
### RG9.20.5 — Documentation and examples of the body force sensors (2026-12-03, #1989)

- The detailed descriptions of SensorBody and SensorKinematicTree were written with RG9.20.1--RG9.20.4; added: the
  force test models to the examples of SensorBody, SensorSuperElement points to SensorBody for the forces of a
  superelement, and the symbol of the joint force of SensorKinematicTree, `$\fv$`, which a heredoc of RG9.20.4 had
  turned into a form feed (the only control character in the tracked text files).
- docs/manual/introduction.md, section *The forces on a body* (`sec-overview-sensors-forces`): a table of the sensors,
  bodies and outputs, the sources, what is not included; robotics.md points to it for the joint forces of a robot;
  revisions.md links both.
- New example python/Examples/robotics/serialRobotJointForces.py: the Puma560 as ObjectKinematicTree with a payload of
  5 kg as a load at the tool, the dynamic compensation, a SensorKinematicTree with `jointReaction=True`, `ForceLocal`
  and `TorqueLocal` on every link; the component about the joint axis equals the drive torque of Robot.AddSensors to
  $8\cdot10^{-9}$ relative (the Newton tolerance of the accelerations); drive torques up to 142 Nm, radial bearing forces
  up to 722 N, bending torques up to 141 Nm in the first joint; 0.05 s of solver time. Images at 0, 1 and 1.75 s looked
  at.
- Not done as planned: a mini example per output - an item has one mini example, and the force outputs are shown by
  the four test models (sensorBodyForceMassPointTest, sensorBodyForceRigidBodyTest, sensorBodyForceFFRFTest,
  kinematicTreeJointForceTest) and the example.

<a id="rg5-19"></a>
### RG5.19 — ObjectANCFThinPlate: the analytic Jacobian (2026-12-03, #3836, sub-agent)

- Before: automatic differentiation with 36 directions (DReal36) of the whole routine of the internal forces, twice
  with Kelvin-Voigt damping (seeded in $\mathbf{q}$ and in $\dot{\mathbf{q}}$): 1.27 ms per element and call with the
  full integration ($5\times5$ points), 2.9 to 3.1 ms with damping, 65 times the evaluation of the forces; 62 % of the
  34.6 s of contactFlexiblePlate.py.
- Now analytic. At a point of weight $w$: $\mathbf{f} = w\,\mathbf{B}^T\boldsymbol{\sigma}$, with the strains or
  curvatures $\mathbf{e}(\mathbf{p})$ of the local vectors $\mathbf{p} = \mathbf{S}\mathbf{q}$
  ($\mathbf{r}_{,x}, \mathbf{r}_{,y}$; for the bending also $\mathbf{r}_{,xx}, \mathbf{r}_{,yy}, \mathbf{r}_{,xy}$),
  $\mathbf{B} = \partial\mathbf{e}/\partial\mathbf{q}$, $\boldsymbol{\sigma} = \mathbf{D}(\mathbf{e}-\mathbf{e}_{ref}) +
  \beta\,\mathbf{D}\mathbf{B}\dot{\mathbf{q}}$. As $\mathbf{B}\dot{\mathbf{q}}$ is the exact rate of $\mathbf{e}$:
  $\partial\mathbf{f}/\partial\mathbf{q} = w[\mathbf{B}^T\mathbf{D}\mathbf{B} + \sum_k \sigma_k \mathbf{H}_k +
  \beta\,\mathbf{B}^T\mathbf{D}\mathbf{G}]$, $\mathbf{G}_k = (\mathbf{H}_k\dot{\mathbf{q}})^T$,
  $\partial\mathbf{f}/\partial\dot{\mathbf{q}} = w\beta\,\mathbf{B}^T\mathbf{D}\mathbf{B}$; both factors of the solver
  go into one local tangent, expanded once as $\mathbf{S}^T\mathbf{K}_{loc}\mathbf{S}$. The Hessians of the membrane
  strains are multiples of the unit matrix; for $\kappa = c\,(\mathbf{n}\cdot\mathbf{a})/(|\mathbf{n}|\rho)$,
  $\mathbf{n} = \mathbf{r}_{,x}\times\mathbf{r}_{,y}$, with $f = \mathbf{n}\cdot\mathbf{a}$, $u = 1/(|\mathbf{n}|\rho)$,
  $L = \ln|\mathbf{n}| + \ln\rho$: $\nabla\kappa = c\,u(\nabla f - f\nabla L)$, $\mathbf{H}_\kappa = c\,u(\mathbf{H}_f -
  \nabla f\,\nabla L^T - \nabla L\,\nabla f^T + f(\nabla L\,\nabla L^T - \mathbf{H}_L))$. The AD path is removed.
- Verification: against the automatic differentiation on 891 Jacobians (flat, skewed, warped; the three integration
  modes; 1, 4, 12 thickness values; all damping options; deformed and moving states) within $7.5\cdot10^{-16}$
  relative. New test model ANCFThinPlateJacobianTest.py: against the numerical Jacobian, 14 cases, below
  $2\cdot10^{-7}$.
- Time per element and call: 0.085 ms (full integration) and 0.022 ms (reduced), with or without damping - 13 to 35
  times faster. contactFlexiblePlate.py 14 to 16 s instead of 34.6 s, the same 6636 Newton iterations and 377
  Jacobians; the plate test models 3 to 7 times faster, the same Newton iterations, results within $1.9\cdot10^{-13}$
  (contactSphereDeformableSurfaceTest 5363 instead of 5361 iterations, same result). ANCFThinPlateSlitAnnularPlateTest
  is $3.7\cdot10^{-14}$ from its reference, the tolerance $5\cdot10^{-14}$.

<a id="rg5-9-15"></a>
### RG5.9.15 — EigenSparse keeps the analysis of the pattern by default (2026-12-03, #3855, sub-agent)

- Earlier (#3434, revision2026c): the flag worked and gave the same results, but only 1.6 % on the sparse test
  models and nothing on the performance models, so it stayed False; it re-analyzed when the number of nonzeros changed.
- The analysis of SparseLU (the column permutation, COLAMD and the postorder of the elimination tree; the elimination
  tree) is a function of the index arrays only; `factorize` repeats the symbolic factorization with partial pivoting
  and uses the tree only to limit the panel width. A stale analysis of a different pattern with the same $n$ is
  therefore correct, only with more fill: 2000 random pairs, equal $n$ and nnz, a third with a weak diagonal, no
  failure, backward error $9.1\cdot10^{-16}$ (fresh $9.5\cdot10^{-16}$), $1.56\times$ the fill. The hazard of the old check
  was a different $n$ with the same nnz.
- Now: the analysis is kept while the index arrays equal those analyzed (`PatternIsAnalyzed`, a compare of 0.012 ms
  against 8 ms of analysis at nnz $2\cdot10^5$), so the factors are the same to the bit; the repetition after a failed
  factorization is removed (the same pattern gives the same analysis); the analysis is forgotten at a reset, a PARDISO
  fallback, the parallel substitution and a failure. Default True.
- Measured (venv P311, each model in its own process): 81 sparse test models, factorization timer $4.62\to3.89$ s
  ($-16$ %), total $45.3\to44.3$ s; 9 contact examples $40.3\to30.5$ s ($-24$ %), total $466\to453$ s; chains up to
  $-33$ % (rollerChainDriveTest total $-13$ %, chainDriveExample $83.2\to73.4$ s). The performance models factorize
  only 4 to 52 times (modified Newton), and the spring chain, the solid FEM and the AD model change their pattern at
  every factorization, hence the small gain there (perf3DRigidBodies $0.77\to0.73$ s). Contact switching and dropped
  entries re-analyze at no extra cost (createSphereQuadContact 416 analyses for 928 factorizations).

<a id="rg17-15-1"></a>
### RG17.15.1 — The surface markers have no pointsPerPatch in their visualization (2026-12-03, #3858)

- Maintainer 2026-12-03: remove it rather than deprecate it, it was public for one week (1.14.6 to 1.14.76) only.
- `pointsPerPatch` removed from the visualization of MarkerRigidSurface, MarkerShellSurface and
  MarkerSuperElementSurface, with its entries in the deprecations list; no model used it. The parameter of the same name
  of ObjectContactSurfaceSurface, the Gauss points per patch, stays.

<a id="rg15-6"></a>
### RG15.6 — ObjectSolidFEM with linearKinematics: the element matrices computed once (2026-12-03, #3857, sub-agent)

- Maintainer 2026-12-03: linearKinematics should already give a constant stiffness matrix, possibly with a flag for a
  nonlinear or plastic material. Found: it evaluated the linearized strain and the material at every point in every
  iteration. No flag is needed: the material decides, `MaterialIsLinearForLinearStrain` (src/System/CMaterial.h) - no
  user law, no history variables (J2 plasticity, Maxwell branches); MaterialSolidBasic, NeoHooke and MooneyRivlin in
  their small-strain limit $\mathbb{D}_0$ take the constant path.
- `PreComputeConstantStiffness` at the end of `PreCompute` (serial, before the parallel loops): $\mathbf{K}_e$,
  $\mathbf{D}_e$ and $\mathbf{f}_{0,e}$ from the analytic tangent at $\mathbf{u}_e = \dot{\mathbf{u}}_e = \mathbf{0}$;
  then $\mathbf{f}_e = \mathbf{f}_{0,e} + \mathbf{K}_e\mathbf{u}_e + \mathbf{D}_e\dot{\mathbf{u}}_e$, the Jacobian
  $\mathbf{K}_e$ and $\mathbf{D}_e$. Exact with the linearized strain: the stress is
  $\mathbb{D}_0(\boldsymbol{\varepsilon} - (\vartheta-1)\mathbf{I}) + \mathbf{S}_0$ plus the Rayleigh terms
  $\alpha\mathbf{M}_e\dot{\mathbf{u}}_e$ and $\beta\mathbf{B}^T\mathbb{D}_0\mathbf{B}\dot{\mathbf{u}}_e$, so thermal strain
  and initial stress enter $\mathbf{f}_{0,e}$ only. $(3n)^2$ values per element (about 7 kB for TET10), recomputed
  after Assemble, a parameter change or a change of the material counter; pressures added on top as before (with their
  follower stiffness); `numericalJacobian`, plasticity, Maxwell viscoelasticity and MaterialSolidUser evaluate the
  points. meanDilatation is ignored with linearKinematics already.
- New test model solidFEMLinearStiffnessTest.py: against single ObjectSolidTetrahedron the residual $10^{-15}$, the
  Jacobians and the mass matrix exactly; against numericalJacobian with a follower pressure $10^{-10}$; static and
  dynamic solutions $10^{-13}$ and $4\cdot10^{-11}$; temperature and Young's modulus changed by Set...Parameter act on
  the matrices. standardMaterialsTest $3.5\cdot10^{-12}$ off its reference (round-off of $\mathbf{K}\mathbf{u}$
  against the integration of the stress), reference updated; its AVX2 reference not yet measured.
- Time, one thread: the ODE2 residual 1.3 to 1.6 times faster ($3.6\to2.2$ ms per Newton step at 3087 unknowns, $75\to60$
  ms at 46848 of TET4); on 8 threads and in the totals of large meshes no change, as gathering, $\mathbf{M}\ddot{\mathbf{q}}$
  and the factorization dominate. The half-pipe of contactFlexibleHalfPipe.py as ObjectSolidFEM(linearKinematics) is
  2.4 times faster than as linear ObjectGenericODE2 (8 s against 20 s), equal to $10^{-13}$ - before and after this
  step; the example is not changed.
- Found: in the static case of the test, EigenSparse gave solutions of equal systems differing by $2\cdot10^{-6}$ to
  $3\cdot10^{-5}$ relative (EXUdense $10^{-13}$), Newton converged in one step: #3863, RG5.9.16; the test uses EXUdense.

<a id="rg1-9-3"></a>
### RG1.9.3 — Inspect and ComputeItem with the general functions of MainSystem (2026-12-03, #3859)

- Maintainer 2026-12-03: Inspect was listed under the objects; it belongs to the general functions, around Assemble.
  Both definitions moved in definitions/pybindMainSystem.py after Reset; the binding is unchanged.

<a id="rg1-9-4"></a>
### RG1.9.4 — Deprecations marked where the reader meets them (2026-12-03, #3860, sub-agent)

- Maintainer 2026-12-03: the deprecation of rotationMarker0/1 and alternativeConstraints of ObjectJointGeneric much
  clearer, boldface or capitals; the other deprecations checked, in the documentation and in the code. Before: a
  deprecated parameter had its plain description in the table and a run-on paragraph below it; settings only in a list
  at the end of the page ("changed in version ..., expires ..."); library functions "DEPRECATED: ..." without version or
  year; Create arguments "deprecated name of itemNumbers".
- One note from one place, `DeprecationNote` / `Deprecated.Note()` (definitions/definitionTypes.py):
  `**DEPRECATED** (since <version>, removed in <year>): <advice>`, without bold in docstrings and stubs. It opens the
  table row of a deprecated item parameter, each entry of the list under the table and of the itemsIndex, the list of
  deprecated settings, the reference and docstrings of deprecated C++ functions and exudyn.special settings, the
  itemInterface and exudyn.types descriptions, a deprecated value of a parameter, and, from the declarations
  (deprecationModel.LibraryNotes), the deprecated functions and arguments of the Python library. The hand-written
  "DEPRECATED;" prefixes and "deprecated and to be removed" tails removed; tools/checkUserScripts.py reads `deprecated=`.
  alternativeConstraints declared Deprecated('1.13.755', 2031); True is still refused, after the warning.
- Gaps found (#3862, RG1.9.5): AttachToRenderEngine, DetachFromRenderEngine, renderer.Detach, SetWithSparseMatrixCSR and
  exudyn.SolveStatic/SolveDynamic/ComputeODE2Eigenvalues are declared but do not warn; localPosition of MarkerBodyRigid
  and MarkerKinematicTreeRigid and MarkerRotationMode.Standard are deprecated only in text; checkDeprecations.py checks
  that every warning is declared, not that every declaration warns.

<a id="rg11-15-proposal"></a>
### RG11.15 — ROS 2: the proposal (2026-12-03, #2511)

- Maintainer 2026-12-03: propose the transition to ROS 2 in a design file, and which Python package emulates ROS 2 for
  tests without a full installation. docs/dev/design/ROS2transition.md: rosInterface on rclpy (the API table rospy to
  rclpy), ROS 1 dropped (noetic end of life 2025), `AddToSystem` and `/clock`, the three examples ported, the defects
  found (topics `SimiulationTime`, `Wrensh`, intervals in seconds, wall-time stamps). docs/dev/design/ROS2tests.md: no
  pip package emulates rclpy; an emulation of our own in python/testing (about 150 lines, an in-process bus), rosbags for
  the message definitions of ROS 2 without ROS, RoboStack for a real ROS 2 in a conda environment (by hand before a
  release), Docker in CI only if wanted. The decisions are in section 5 of the first.

<a id="item-handles-concept"></a>
### Item handles and parameter IDs: a concept (2026-12-03)

- Maintainer 2026-12-03: parameter IDs per item (ObjectMassPoint.parameterIDs.mass) for a switch in Get/SetParameter
  and the symbolic access, as #1722 but differently; ItemIndex carrying its MainSystem and annotations (the items a
  Create function added), with parameter access, Compute and Inspect; Create functions of joints adding servo, limits
  and friction through MarkerBodiesRelative...Coordinate and CoordinateSpringDamperExt, with a general Python data
  structure; a concept, not yet steps or issues: docs/dev/design/itemHandles.md.
- Measured: `GetObjectParameter` 630 ns, of which the string compares about 5 ns each - the pybind call dominates
  (a trivial call 626 ns); so the IDs gain from Python at most 10-20 %, their gain is for C++ callers and the handles.
  The index classes are boundary types only (the items store Index), so a handle can grow to about 32 bytes without
  touching the solver. ObjectJointGeneric: offsetUserFunction_t raises NotImplementedError at velocity level and
  offsetUserFunction is ignored there: #3861, RG4.74.

<a id="rg4-73-2"></a>
### RG4.73 (closed) — leggedRobot.py hops forward; the cylinder the recommended foot (2026-12-03, sub-agent)

- Maintainer 2026-12-03: do RG4.73 - what remained: a forward hop and the cylinder as the recommended contact.
- Five hops, the disc robot $25.8$ cm and the cylinder robot $27.9$ cm forward ($5.0$--$5.7$ cm per cycle), clearance
  $7.1$--$7.5$ cm, body pitch $0.019$ at $2$ s after the last hop, at most $0.42$ during the gait. Kinematics: with
  rolling and no slip, $y_f + r\varphi_1$ is constant on the ground, so between two crouches with the same $\varphi_1$
  the progress is the change of $y_f + r\varphi_1$ in the flight; the rolling of the push and of the recovery cancels.
  At lift-off $v_y = (L_c - p + m d v_z)/(m h)$: the knee push gives $L_c \approx -0.4$ and drifts backward; a forward
  flight needs $p<0$, $d>0$ or $L_c>0$, and each leaves a body pitch error of $0.3$--$0.6$ and $p \neq 0$ at the
  touchdown, which the LQR linearized in the crouch, tracking a line from the touchdown posture (not an equilibrium),
  let drift to $0.8$: the cause of the earlier falls.
- Now the stance reference moves along the postures of equilibrium $q_{eq}(q_k)$ from the landing knee angle to the
  crouch, with the LQR gains scheduled by $q_k$ (15 knee angles from $0.3$ to $1.7$) and the feed-forward
  $\partial q_{eq}/\partial q_k\,\dot q_k$; $Q = \mathrm{diag}(120,10,10,4) + 20\,s s^{\mathrm{T}}$, $s=[1,1,1,0]$, weights
  the body pitch. A hop: $p_{ref}$ ramps to $-0.2$ in $0.25$ s, the knee pushes while the hip turns the body by $0.12$,
  the flight places knee and hip for $p=-0.27$ at the touchdown. About 2400 runs (scans, random searches, rankings).
- Robust with the controller at the nominal parameters: $h = 10^{-4}$ and $4\cdot10^{-4}$, foot radius and body mass
  $\pm10\,\%$, bar length $+10\,\%$, servo stiffness $800$ and $1500$, friction $0.3$ and $0.5$, contact stiffness
  $2\cdot10^4$ to $10^6$; fails at bar length $-10\,\%$. With the controller computed from the changed parameters (as
  the example does): bar length $-20\,\%$ to $+25\,\%$, radius and mass $\pm10\,\%$, all upright.
- The cylinder (ObjectContactCylinderTriangle) gives the same gait for $h$ up to $10^{-3}$ and contact stiffnesses
  $2\cdot10^4$ to $10^6$ ($27.3$--$28.6$ cm); the disc robot falls standing for $h \ge 8\cdot10^{-4}$ and varies more with
  the stiffness ($22.2$--$25.3$ cm): the header recommends the cylinder. Images at 0, 3.75 and 8.5 s looked at; the
  example runs in 10 s.

<a id="rg17-14"></a>
### RG17.14 — The sphere on a soft solid: the limit of one closest point; the gap inside a patch and the slip friction (2026-12-03, #3841, sub-agent)

- Maintainer 2026-12-03: do RG17.14.
- A ball of $m = 4.1$ kg and $r_S = 0.05$ m on a Neo-Hooke mat with $E = 0.2$ MPa of $20\times 6\times 2$ blocks of
  Tet10, as ObjectContactSphereSurface, fails because one closest point cannot carry the contact: the force of the point
  makes a dent sharper than the sphere, the other triangle of the valley under the ball comes closer by
  $2\cdot10^{-6}$ to $3\cdot10^{-5}$ m, as much as the penetration $m g/k_c = 2\cdot10^{-5}$ m, and the patch switches
  back and forth (522 Newton and 113 discontinuous iterations for 0.05 s at rest). Inside a patch the closest point
  depends on the coordinates by $1/(1-\kappa r_S)$; one iteration moved it by 0.17 of the patch and Newton diverged.
  A surface point fixed during the iteration (681 iterations) and no return to the start-of-step patch (537) do not
  help; patchType 1 fails later. The rule: face nodes at least $(f_N r_S/E)^{1/3} \approx 2.1$ cm apart ($10\times3\times2$:
  2 Newton iterations per step; $E = 1$ MPa on $20\times6\times2$: 7); finer or softer surfaces take
  ObjectContactSurfaceSurface with the Gauss points on the soft surface against a SpherePatch of the ball - in the
  description of ObjectContactSphereSurface and in docs/dev/internals/surfaces.md.
- Fixed: SurfaceGap classed a point with $(u,v)\in(0,1)^2$ as at an edge when the round-off of the closest point
  ($1.5\cdot10^{-10}$ m) exceeded $10^{-8}$ times the distance $3.7\cdot10^{-6}$ m - for the points of radius 0 of
  ObjectContactSurfaceSurface; the gap became $+|d|$ and the force pulled. Now inside by $(u,v)$ as well. In the slip
  regime of the data node a Newton iterate with $|v_t| < v_{reg}$ got the full force $\mu f_N v_t/|v_t|$; now
  $\mu f_N v_t/\max(|v_t|, v_{reg})$, continuous with the proportional zone (ContactPrimitiveForce.h, all contact items).
- With both, the distributed contact of the demo rolls through 0.3 s at $h = 10^{-3}$ (422 steps, 2069 Newton
  iterations, 17 failures; before: 15 failures by 0.1 s). Left: with $\mu = 0.6$ and $v_{reg} = 0.02$ Newton runs in
  2-cycles (clean with $v_{reg} = 0.2$ or $\mu = 0$), likely the stiff stick per point with the approximate Jacobian of
  ObjectContactSurfaceSurface; not proven.
- Twelve primitive-contact references changed by $10^{-14}$ to $7\cdot10^{-4}$ (contactPrimitivesTableTest; a step
  accepted inside the zone while the data node says slip carries the proportional force), the surface-contact tests
  unchanged. New test contactSoftSolidSphereTest.py, 0.159923.

<a id="rg4-74"></a>
### RG4.74 — Constraints report the levels at which they are evaluated; the solvers check them (2026-12-03, #3861, sub-agent)

- Maintainer 2026-12-03: a check at the initialization of the integrator, by a member function of the constraints;
  offsetUserFunction_t for the velocity level, and vice versa.
- `CObjectConstraint::ConstraintLevelError(levels, errorType)` returns the reason why the constraint, with its
  parameters and user functions, is not evaluated completely at the given levels; `CSolverBase::CheckConstraintLevels`
  asks every active constraint in `InitializeSolverPreChecks`, the levels of the solver by `EvaluatedConstraintLevels`:
  static solver and generalized-alpha position; `useIndex2Constraints` (and TrapezoidalIndex2) velocity; the implicit
  Runge-Kutta methods and the explicit solvers with `eliminateConstraints` both; the explicit solvers otherwise none.
- ModelError for offsetUserFunction without offsetUserFunction_t at velocity level and offsetUserFunction_t alone at
  position level, for ObjectJointGeneric and ObjectConnectorCoordinate (with `velocityLevel=True` always velocity level);
  NotImplementedFeatureError for ObjectJointCurve(2D) at index 2, whose equation of $s$ there is $\dot g_s = 0$ (drift
  0.013 at $t = 0.01$). Survey: JointUser, ConnectorCoordinateVector, RollingDisc, RevoluteZ, PrismaticX and the other
  joints need no check; JointSliding2D classical raises at run time at index 2 (unchanged).
- ObjectJointGeneric evaluates offsetUserFunction_t at velocity level: $J_0$ rotated by $R(\theta)$ with
  $\theta = UF_{3,4,5}$ of offsetUserFunction, its angular velocity $\omega_0 + A_0 G(\theta)\dot\theta$ with
  $\dot\theta$ of offsetUserFunction_t, the translational equations minus $\dot{UF}_{0,1,2}$; the velocity residual on an
  index 3 solution vanishes, index 2 follows index 3 to $5\cdot10^{-6}$ at $h = 10^{-3}$. `EvaluateUserFunctionOffset_t`
  of the joint called offsetUserFunction (never reached before).
- beltDrivesComparison.py gave its velocity drive as offsetUserFunction of a velocity-level coordinate constraint,
  ignored; now offsetUserFunction_t, the drive follows its ramp. New test genericJointOffsetIndex2Test.py, 3.85125801.

<a id="rg5-9-16"></a>
### RG5.9.16 — The static solver scales the constraints for the sparse LU (2026-12-03, #3863, sub-agent)

- Cause: the saddle point matrix $[\mathbf{K}, \mathbf{C}_q^T; \mathbf{C}_q, \mathbf{0}]$ of the static solver mixes
  $K_{ii}$ up to $5.5\cdot10^{10}$ with constraint rows of entries 1, $\mathrm{cond} = 4.7\cdot10^{21}$ (the reduced
  stiffness $2.4\cdot10^4$). SparseLU with COLAMD is backward stable in the norm ($\|\mathbf{r}_{ODE2}\| = 2.7\cdot10^{-8}$,
  smaller than EXUdense), but meets the constraints only to $1.8\cdot10^{-8}$: the clamped coordinates move by
  $10^{-8}$ m against $\max|q| = 1.4\cdot10^{-3}$ m, $1.1\cdot10^{-5}$ (TET4) and $2.5\cdot10^{-5}$ (TET10) relative;
  Newton stops at a relative residual of $2\cdot10^{-15}$. Not the kept analysis of RG5.9.15 (the same without it);
  scipy's SuperLU with COLAMD the same; natural ordering $3\cdot10^{-13}$; PardisoMKL fine; the dynamic solvers, which
  scale their algebraic rows, fine.
- Now, with a sparse Jacobian, the static solver factorizes $\mathbf{D}\mathbf{J}\mathbf{D}$, $\mathbf{D} =
  \mathrm{diag}(\mathbf{I}, s\mathbf{I})$, $s = 2^{\lfloor\log_2\max_i|K_{ii}|\rfloor}$, and scales the algebraic residual
  and the multiplier increment by $s$ in the solve - exact. $4.6\cdot10^{-14}$ and $1.3\cdot10^{-14}$ between the equal
  systems, $2\cdot10^{-13}$ against elimination. 2.5 to 6 ms per Jacobian at $n = 30927$ against 5.4 to 10 s of
  factorization. solidFEMLinearStiffnessTest uses EigenSparse again; four static sparse references moved by
  $3.8\cdot10^{-13}$ to $1.9\cdot10^{-10}$, towards PardisoMKL and EXUdense.

<a id="rg1-9-5"></a>
### RG1.9.5 — Every declared deprecation warns (2026-12-03, #3862, sub-agent)

- SC.AttachToRenderEngine, SC.DetachFromRenderEngine, SC.renderer.Detach and MatrixContainer.SetWithSparseMatrixCSR
  call PyDeprecated; exudyn.SolveStatic, SolveDynamic and ComputeODE2Eigenvalues are wrapped in exudyn/__init__.py; the
  library callers use mbs.SolveDynamic and SetWithSparseMatrix.
- localPosition of MarkerBodyRigid and MarkerKinematicTreeRigid declared Deprecated('1.13.326', 2031), warns when given
  without localHT; about 520 uses in the library, the item examples, Examples, TestModels, tests, notebooks and tools
  became `localHT=exu.HT(translation=p)` or were dropped for $p = 0$. Against the decision of 2026-10-31 (RG11.6.1, no
  warning yet) - asked.
- A value of an enumeration is declared by `EnumValue(..., deprecated=Deprecated(...))`, the note first in its
  description; it warns as a deprecated value of every item parameter of its type, which checkDeprecations requires -
  it found MarkerSuperElementInterface.rotationMode = 0 undeclared (now warns). MarkerRotationMode.Standard
  Deprecated('1.13.796', 2029).
- checkDeprecations.py checks both directions: a warning without declaration and a declaration without warning
  (PyDeprecated in src/, Warn in python/exudyn); 332 deprecations, 0 inconsistent. checkUserScripts --fix renames a
  parameter only when its advice names a plain identifier.

<a id="rg15-6-1"></a>
### RG15.6.1 — contactFlexibleHalfPipe.py as ObjectSolidFEM (2026-12-03, #3864)

- Maintainer 2026-12-03: yes, use ObjectSolidFEM. CreateSolidFEM with linearKinematics instead of the linear
  ObjectGenericODE2: the same results to $10^{-13}$, 24.5 s instead of 64 s (machine shared); the von Mises stress as
  contour, 0 to 1500 Pa. Raytraced images at 0, 0.3 and 2 s looked at. For this example RG15.5 is no longer needed.

<a id="rg5-21"></a>
### RG5.21 — The performance history shows a comparable mean of the test files (2026-12-03, #3865)

- Maintainer 2026-12-03: as the performance tests grow, a line of all tests of the last run; for earlier measurements a
  test that did not exist yet with its first time, averaged so that it lies in the range of the other tests, slightly
  thicker, possibly red.
- `performanceHistory.ComparableMean`: the mean over the test files of the newest entry of a series, a file missing in an
  entry counted with its nearest earlier time, before its first appearance with its first time; a row *comparable
  mean* of each table and a thick black line on top of the plots (red is a color of the 20 test files). Regular module,
  Windows P3.13: 4.53 s at 1.9.0, 3.70 s at 1.14.83.dev1. test_performanceHistory.py checks both fills.

<a id="rg15-5"></a>
### RG15.5 — Closed: the stresses of a mesh as ObjectGenericODE2 (2026-12-03, #3844)

- Maintainer 2026-12-03: close it - contactFlexibleHalfPipe.py, for which it was raised, is an ObjectSolidFEM with
  linearKinematics now (RG15.6.1) and draws its stresses.

<a id="rg2-13-f"></a>
### RG2.13 — The AVX2 references after RG17.14, RG5.9.16 and RG4.74 (2026-12-03)

- `exudev build --fast`, `exudev test --fast`: 19 of 491 test models failed. 18 were the moved references (the slip
  friction of #3841 up to $4.8\cdot10^{-3}$ in generalContactFrictionTests, the others $10^{-13}$ to $10^{-3}$), recorded by
  recordAVX2References.py: 8 added, 2 removed (createSphereQuadContact2 and generalContactTriangleMomentumTest agree with
  their regular references again). rigidBody2DcenterOfMassTest counted its refusals, which the fast module does not
  check (`exudyn.__useExudynFast`, as in the other tests of refusals); now only without it. The second run: all 491
  and the 128 mini examples pass.

<a id="rg11-18"></a>
### RG11.18 — Five demos in python/Examples/demos (2026-12-03, #3843, sub-agent)

- The five demos of 1.14 (tmp/ExudynDemos) as examples with the standard header, self-contained (no demoTools), the
  current API (MarkerBodyRigid with localHT, `itemNumbers`, SolutionViewer), CheckerBoard and shadows 0.3:
  hydraulicTipper.py, marbleSpiral.py, robotsDrawing.py, ballOnRubberMat.py, flexibleBoomNGsolve.py. Each prints the
  quantity of its check. The examples that compute longer than a few seconds start the render window before the solve.
- hydraulicTipper.py: the corner spheres replaced by the crates as polytopes (`CreateConvexConvexContact` with
  friction) against the bed, the quay and the pit floor (RG4.70). The implicit solver with a revolute joint still fails
  at $t = 5.61$ s, where crates 2 and 3 tip over the rear edge of the bed, also without the crate-crate contacts: the
  explicit RK44 stays, the hinge a rigid-body spring-damper, $h = 5\cdot10^{-4}$ (was $2\cdot10^{-4}$). Crates slide at
  18.3 and 18.5 deg (friction angle 19.3), all four in the pit, head pressure 119 bar; 20 s. From about 4.5 s the
  explicit solver warns of memory allocations in every step, from the convex contacts (also in repro1 with RK44).
- marbleSpiral.py: the contact of the bowl active from the start - the one-sided surface of RG17.12 leaves the marbles
  on the track alone. With the poles vertical (RG17.13) marbles 0 and 2 cross the bottom pole 1.4 mm beside it at 2.1
  m/s while colliding and fall through the bowl, Newton fails at 7.65 s; a single ball crossing the pole 0.5 to 3 mm
  beside it, or dropped onto it, stays. The poles stay horizontal, on the rim. Distance center-rail 0.0408 to 0.0427
  ($r_S + r_T = 0.041$), all five at 0.3650 from the center of the bowl ($R_b - r_S = 0.365$); 9 s.
- robotsDrawing.py: `SetNodeParameter(..., 'initialCoordinates', q0)` removed, `robot.q0` before `CreateKinematicTree`
  sets the start (with RG4.71 either alone is enough); no jump at the start. The URDF copy with the collision STL
  meshes stays, as `LoadURDFgraphics` reads no Collada; scipy's cKDTree replaced by numpy. Tracking error static 5.39
  mm (rms 0.73), dynamic 0.04 mm (rms 0.00; before 0.08 and 0.01, now with the compensation at $t = 0$); 2 s.
- ballOnRubberMat.py: as RG17.14 recommends, `ObjectContactSurfaceSurface` with $3\times3$ Gauss points on each top
  face of the mat against a SpherePatch of the ball, poles on the axis of rolling. $E = 1$ MPa, $16\times4\times2$
  blocks of Tet10, $h = 2\cdot10^{-3}$, modified Newton, `frictionProportionalZone` 0.2: 47 s. With 0.02 the same
  motion in 113 s (step reductions); full Newton 3 times slower; $E = 0.2$ MPa 92 s; a finer mesh not tried, as the
  FE solid alone costs 77 ms per Newton iteration (1485 nodes; Jacobian and factorization half each). The ball rolls
  without slip, $v = 0.232$, $\omega r = 0.229$ m/s at 1.2 s, slowed from 0.5 m/s - more than with one closest point
  (0.458), the mat now dents over the contact area; dent 1.14 mm against the Hertz estimate 2.27 mm (before 0.65 mm).
- flexibleBoomNGsolve.py: the payload 300 kg (the source had 1500), maxh 0.04 (6201 nodes, 24 modes, first
  fixed-interface frequency 70.8 Hz), sigma_xx, deformation 30 times. The joints at the weighted centers of the bores
  (the initial constraint error of 1.3e-5 m gone). Boom from -8.6 to 31.4 deg, static tip deflection 1.60 mm against
  1.68 mm of a cantilever of the mean height; 2.6 s.
- All five pass the parallel runner of runTestExamples.py (60 s, solver timeout 1 s). Raytraced images at the start,
  the middle and the end of each looked at.
- Found: `ItemMarker` of mainSystemExtensions created `MarkerBodyRigid(localPosition=...)`, deprecated - every
  `CreateSphereSphereContact` with friction and `CreateRigidBodySpringDamper` warned; fixed by #3866 (RG1.9.6).

<a id="rg1-9-6"></a>
### RG1.9.6 — The Create functions use localHT for their rigid body markers (2026-12-03, #3866)

- Maintainer 2026-12-03: the deprecation of localPosition (RG1.9.5) is accepted for this version; the warning can be
  switched off.
- Found by RG11.18: `ItemMarker` of mainSystemExtensions created `MarkerBodyRigid(localPosition=...)`, so
  `CreateSphereSphereContact` with friction, `CreateRigidBodySpringDamper` and the joints on a body warned
  (marbleSpiral.py 20 times). Now `localHT=exu.HT(translation=...)`; the results unchanged.

<a id="rg17-cleanup"></a>
### RG17 closed — the cleanup review of the group (2026-12-03, sub-agents)

- The surfaces, the surface markers and the contacts on them read once more (a review by an agent, each finding checked
  in the code, the fixes by a second agent, built and tested here). Changed:
  - ObjectContactSurfaceSurface: the Jacobian of a point of a two-sided surface 0 takes its layer (`twoSided`, $h_0$);
    it was zero where the mid-surface faces away from surface 1, so the two-sided plate of contactSurfaceSurfaceTest
    had no contact Jacobian. The test checks its Newton iterations now (301 for 300 steps), its sections renumbered in
    the order of the header.
  - ObjectContactSphereSurface updates its contact state by `UpdateContactPointState`, as the line and area contacts
    (it repeated the body; the step size to the switch stays).
  - Shared in SurfaceContact.h: the generalized force of a point (`AddPointForce`, `AddSurfaceForce`, three copies
    before), the segment count and the Gauss point of a curve (`CurveSegmentCount`, `CurveGaussPoint`, two copies in
    CurveSurface and CurveTriangle); `EGeometry::ClosestPointOverPatches`, the search over the patches of the rigid
    and the deformable surfaces in one template - `MarkerRigidSurface` with `allPatches` now reports a closest point
    that did not converge, as the deformable markers do. All references unchanged, regular and fast module.
  - Texts: who draws the surfaces (the contact items, not the markers) in a comment and in the `color` of the three
    surface markers; theorySurfaces.md the limit of the mesh normal with `patchType=0` and the Gregory triangle among
    the boxes; internals/surfaces.md the reasons of #3840 and #3841 instead of their history, its tests and examples
    completed; internals/curves.md the demos with their folder; theoryContact.md typos, and the deformable meshes
    pointing to the curve and surface contacts.
  - design/surfaceMarkers.md reduced from 321 to 49 lines, to what is open: the analytic Jacobian of the sphere contact
    by the shared contact-point Jacobian (`ContactForceDerivatives`, `AddContactPointJacobian`), the point-on-surface
    joint, friction and opening of the interface layer, `ObjectFFRF` interfaces, many pairs; the choice of the Gregory
    triangles a row of the decisions of internals/surfaces.md. design/curveMarkers.md without its served section on
    #2980.
- Proposed as issues, not raised yet: the analytic Jacobian of ObjectContactSphereSurface; one per-point skeleton of
  CurveSurface and SurfaceSurface (with their different recording of failed closest points); `contact.color.curves`;
  the empty `PostDiscontinuousIterationStep` overrides of all items.

<a id="rg9-27"></a>
### RG9.27 — Backlash in ObjectConnectorCoordinateSpringDamperExt (2026-12-04, #3872)

- Maintainer 2026-12-04: variant V2 of connectorBacklash.md - three parameters, `stiffness` and `damping` the remaining
  stiffness and damping inside the play; the count of the data coordinates depending on the backlash checked first
  against the symbolic user functions; a step of its own.
- `backlash`, `backlashStiffness`, `backlashDamping`: a play of width $b$ about the offset (flanks at
  $x_{off} \pm b/2$); `stiffness` and `damping` act everywhere, the backlash stiffness and damping are added at the
  flanks, as at the limit stops; limits and play in one item.
- The check first: nothing depends on the count of the data coordinates - `GetDataVariablesSize` only in messages, the
  spring force user function gets scalars, the symbolic functions take vectors of run-time size, the end stops of the
  robots build 3 coordinates, outputs and solvers are generic. So: 3 data coordinates, 4 with backlash (the flank
  state), checked before Assemble (more only with a postNewtonStepUserFunction); a backlash switched on later on a node
  with 3 is refused.
- The flanks switch in PostNewtonStep with a frozen state as the limit stops, with the recommended step to the
  closing; the numerical Jacobian as before.
- Tests: coordinateSpringDamperExtBacklashTest (the force law exact over the play, the play moving with the offset,
  limits with play), ...BacklashOscillationTest (the period $2b/v_0 + 2\pi\sqrt{m/k}$ to 0.99982), ...BacklashGearTest
  (ratio 4, stick-slip of the load: the width of the hysteresis 1.0000004, the lost motion 1.006, within a step).
  Example gearBacklash.py: two gear stages with and without play, a PD servo swings an arm from -60 to 60 degrees; the
  stage with play stops short by about $b/2$; raytraced at the start and the end.
- connectorBacklash.md rewritten with the decisions and the check; JointAxisFeatures in it as a later step (RG9.29).

<a id="rg9-27-1"></a>
### RG9.27.1 — The limit stops and the flanks do not pull (2026-12-04, #3873)

- The force of a stop, stiffness and damping, clamped to $\max(0,\cdot)$ at the upper and $\min(0,\cdot)$ at the
  lower stop, without a parameter; a damped stop releases where its force vanishes.
- References changed: coordinateSpringDamperExt 16.84514113668389 to 17.498302805512257 (damping 10 at 10 m/s, and the
  step sequence), coordinateSpringDamperExtLimitStopStepTest 2.5393927868327086 to 2.5393952763347305,
  robotFrictionEndStopsTest 11.671115042375213 to 11.67096506298602. coordinateSpringDamperExtStopsNoPullTest: the
  rebound velocity against the Kelvin-Voigt release 1.0025 at a stop and at a flank, the force never below 0.

<a id="rg9-27-2"></a>
### RG9.27.2 — A postNewtonStepUserFunction of ObjectConnectorCoordinateSpringDamperExt (2026-12-04, #3874)

- `postNewtonStepUserFunction(mbs, t, itemNumber, displacement, velocity, offset, velocityOffset, dataCoordinates,
  dataCoordinatesStartOfStep)` returns the discontinuous error, the recommended step size and the new data
  coordinates; it replaces the built-in switching; Python and symbolic; the size of the return checked.
- coordinateSpringDamperExtPostNewtonUserFunctionTest: stops written as user function, Python and symbolic, equal the
  built-in ones (difference 0, three impacts); symbolicUserFunctionSignaturesTest with one more signature.

<a id="rg9-27-3"></a>
### RG9.27.3 — The descriptions and checks of ObjectConnectorCoordinateSpringDamperExt (2026-12-04, #3875)

- Friction CASE 2 reads `frictionProportionalZone == 0`; the messages of the force computation and of the consistency
  check name the right friction force; the descriptions of nodeNumber, dynamicFrictionForce, the stiffness and damping
  of the stops, useLimitStops and the 14 arguments of springForceUserFunction corrected. Checks added: limitStopsLower
  not above limitStopsUpper, backlash not negative; stickingStiffness needed only by the bristle friction.

<a id="rg9-25"></a>
### RG9.25 — The empty PostDiscontinuousIterationStep overrides removed (2026-12-04, #3870)

- 26 empty overrides in 22 objects and their 29 ItemFunctionDef entries removed; the override of
  ObjectContactFrictionCircleCable2D, which threw "called without intention", was never reached either.
- Found: no solver calls `CSystem::PostDiscontinuousIterationStep` - the mechanism is unused; its base functions in
  CObjectConnector and CSystem and its ItemFunctionLib entry are kept.

<a id="rg6-41"></a>
### RG6.41 — visualizationSettings.contact.color.curves (2026-12-04, #3869)

- Default [0.2,0.2,1,1], the default color of the connectors, so the look stays; the curves of CurveCircles,
  CircleCurve, CurveCurve, CurveSurface, CurveTriangle and SphereCurve in it unless the item has a color. The red
  segments in contact and the stick and slip colors of the cable contacts stay: they show the contact state.
- Found: ObjectContactFrictionCircleCable2D draws its segments without contact regardless of `contact.show.curves`.

<a id="rg5-23"></a>
### RG5.23 — An analytic Jacobian of ObjectContactSphereSurface (2026-12-04, #3868)

- By ContactForceDerivatives (the force by the centre and the velocity of the sphere, the closest point found again
  from the current patch) and AddContactPointJacobian, without the change of the marker Jacobians, as the line and area
  contacts; numerical with a contactForceUserFunction.
- contactSphereDeformableSurfaceTest compares it with NumericalJacobian: $4.8\cdot10^{-6}$, $4.5\cdot10^{-5}$,
  $1.1\cdot10^{-5}$ (coordinates), $3.4\cdot10^{-11}$ (velocities); the results to Newton round-off, references
  unchanged except the 4 new checks. marbleSpiral 11.35 to 9.20 s, contactFlexiblePlate 20.3 to 17.1 s,
  contactFlexibleHalfPipe 37.4 to 32.6 s; a few more Newton steps on deformable surfaces.

<a id="rg5-24"></a>
### RG5.24 — The allocation warning of ballOnRubberMat.py: the render thread counted (2026-12-04, #3871)

- The warning of 108443 allocations was not reproduced without the renderer (no window in the runs of Claude):
  allocations [68 58 35 20 31 5] in 1.2 s and no warning. The counters of the allocations were global, and the render
  thread builds the graphics data of the items (`UpdateGraphicsData` in the render loop) with the same arrays - with
  the renderer open, its allocations were taken for those of the solver. The counters are thread_local now (also no
  race any more); `exu.special.InfoStat` counts the calling thread. Checked: a solve in a Python thread leaves the
  counters of the main thread unchanged. The warning with the renderer open: to be confirmed by the maintainer.
- Found on the way: MarkerSuperElementSurface and MarkerSuperElementCurve reallocated their node Jacobians at every
  switch to a patch of another size (Matrix to ResizableMatrix), BuildSurfaceColumns its patch list (thread_local):
  contactFlexibleHalfPipe 42397 to 49 matrix allocations, 37.4 to 24.9 s with RG5.23; SphereSurface and CurveSurface
  have no allocations per step.

<a id="rg5-22"></a>
### RG5.22 — The implicit solvers scale the constraint equations by the stiffness of the coordinates (2026-12-04, #3867)

- Maintainer 2026-12-04: option B, with a setting to switch it off.
- One place in CSolverBase (ScalesConstraints, ScalingAEofDiagonal, ComputeScalingAE): $s = 2^{\lfloor\log_2\max_i|J_{ii}|\rfloor}$
  of the ODE2 rows of the Jacobian as assembled (static: $\mathbf{K}$; generalized-alpha: about
  $\mathbf{M}+\beta h^2\mathbf{K}$; implicit Runge-Kutta: the acceleration rows of the stage matrix), on top of the
  step-size scaling, for the static solver, generalized-alpha, Newmark, trapezoidal and the implicit Runge-Kutta
  solvers, with every linear solver; the sparse-only static code of RG5.9.16 folded in.
  `linearSolver.scaleConstraints` (default True) switches it off; not with a system Jacobian user function.
- constraintScalingStiffTest, a clamped TET10 steel block: the constraint error relative to max|q| static EigenSparse
  $10^{-4}$ to 0, generalized-alpha ($h=0.01$) EigenSparse $5.6\cdot10^{-7}$ to 0, EXUdense $6.2\cdot10^{-8}$ to 0,
  Radau5 $3\cdot10^{-9}$ to $3\cdot10^{-13}$; scaled EigenSparse and EXUdense agree to $4.5\cdot10^{-12}$ (static) and
  $9\cdot10^{-10}$ (generalized-alpha).
- Redundant constraints (generateBeamElementsAlongLineTest GE-EP, ANCFslidingAndALEjointTest,
  beamSectionGeneratorsTest; static EXUdense, rank 78 of 79) passed the unscaled partial pivoting on round-off and gave
  an exactly zero pivot when scaled: a Jacobian singular with the scaling is factorized again without it, and the run
  continues unscaled (SuspendScalingAE).
- 22 test references and perfRigidPendulum moved: below $10^{-10}$ in 14, the others at the Newton tolerance
  (ObjectJointSpherical $4.8\cdot10^{-9}$, $3.6\cdot10^{-12}$ at tolerance $10^{-12}$; userANCFBeam3DTest) or in
  contact models (contactPrimitivesTableTest $6.9\cdot10^{-5}$, convexEdgeContactTest, rollingDiscTangentialForces);
  the performance models with and without within the noise. Not scaled: the initial accelerations and the velocity
  projection. The AVX2 references not re-recorded.

<a id="rg6-42"></a>
### RG6.42 — The cable contacts draw their segments only with contact.show.curves (2026-12-04, #3880)

- ObjectContactFrictionCircleCable2D drew its segments without contact with any of contact.show.curves, circles,
  points or forces; now only with show.curves, in contact.color.curves unless the item has a color. Stick red, slip
  orange and yellow, undefined cyan stay. ObjectContactCircleCable2D drew only the segments in contact; it now draws
  all of them with show.curves, as ObjectContactCurveCircles: red in contact, otherwise the curve color.
- Checked with SC.renderer.GetGraphicsData on a cable over a circle: 16 segment lines with show.curves, none with
  points, circles or forces alone, only the force line with forces.
- Found: without contact the friction state of a segment is undefined (-2) after the first step, so the friction
  contact draws all segments out of contact cyan, and contact.color.curves shows only before the first step.

<a id="rg5-25"></a>
### RG5.25 — ObjectContactCurveSurface and ObjectContactSurfaceSurface: one loop over the contact points (2026-12-04, #3881)

- SurfacePointsContact.h holds the forces, the Jacobian, PostNewtonStep, the output, the drawing of the forces, the
  start-up search for active patches and the data layout once; the items give only their points (Point0: position,
  motion, weight, radius of the sphere, face normal of a one-sided surface 0, size of the contact, Jacobians and
  columns). 716 to 654 lines in the two items and the new header, and 18 fewer in the definitions.
- A closest point that does not converge is recorded when the forces are computed, as CurveSurface did; SurfaceSurface
  recorded it also in the Jacobian (with its perturbed evaluations), the output and PostNewtonStep.
- The relative velocity is $\mathbf{v}_{S1} - (\mathbf{v}_0 + \boldsymbol{\omega}_0\times\mathbf{r})$ for both items,
  as in SphereSurface; SurfaceSurface summed it in another order. CurveSurface models and contactFlexiblePlate are
  bitwise identical; the SurfaceSurface models differ at round-off (contactSurfaceSurfaceTest $3\cdot10^{-15}$,
  contactSoftSolidSphereTest $10^{-17}$, contactFlexibleHalfPipe $6.6\cdot10^{-13}$, ballOnRubberMat $10^{-14}$
  relative). References unchanged. No allocations per step (InfoStat).

<a id="rg9-28"></a>
### RG9.28 — ObjectConnectorCoordinateSpringDamperExt: a contact law of the limit stops and the backlash (2026-12-04, #3876)

- `impactModel`, `restitutionCoefficient`, `minimumImpactVelocity` for the limit stops and the flanks, with the names,
  numbering and formulas of the contact items (`ContactImpactModel` Linear, HuntCrossley, GonthierCarvalhoMartins);
  `contactModel` is taken by ObjectContactCurveCircles for another meaning. Default Linear: no result changes.
- One law for stops and flanks: $f = \max(0, k_s\delta + d_s\dot\delta - \lambda\delta\dot\delta)$,
  $\lambda = k_s/v_- \cdot c(e)$ with the stiffness of the stop; stops still never pull.
- $\lambda$ in one place, `ContactImpactDampingFactor` (ContactPrimitiveForce.h); the four copies (ContactPrimitiveForce,
  ContactCoordinate, SphereSphere, SphereTorus) call it, bit for bit.
- The impact velocity is a data coordinate per stop set (4 the limit stops, 5 the flanks; a node of 6 with an impact
  model); written in the PostNewton iteration whose frozen state was free and whose new state is contact, $|v|$ or
  $|v - v_{off}|$; the start-of-step state cannot hold it over a contact of many steps.
- coordinateSpringDamperExtImpactModelTest: 1 kg at 1 m/s on $10^5$ N/m, the rebound ratio against $e$:
  GonthierCarvalhoMartins 0.8 to $8\cdot10^{-5}$, 0.5 to $5\cdot10^{-4}$ (stop, flank, moving flank), 0.2 to 2.3 %
  (the Gonthier branch); HuntCrossley 0.95 to 0.25 %.

<a id="rg9-29"></a>
### RG9.29 — JointAxisFeatures: drives, limits, friction and backlash of a joint axis in the Create functions (2026-12-04, #3877)

- Maintainer 2026-12-04: to be done by the proposals of connectorBacklash.md, section 8.4.
- `JointAxisFeatures` in exudyn.utilities (rigidBodyUtilities.py), a plain class with a validating constructor (the
  utility docs come from `__init__`); the short field names, each documented with the item parameter it sets;
  `ConnectorParameters()` the one mapping; limits on both sides or none.
- `axisFeatures` of CreateRevoluteJoint, CreatePrismaticJoint, CreateGenericJoint (a dict per free axis); one
  `_AddJointAxisItems`; the joint index returned as before; the items named `AxisCoordinate:`, `AxisConnector:`,
  `AxisServo:` and the name of the joint (the generic joint with the axis index), one ground coordinate per system
  `JointAxisGroundCoordinate`.
- The PD servo is stiffness and damping with the set value in `offset` (docstring example with a PreStepUserFunction);
  `servoOffsetUserFunction`(`_t`) selects the constraint.
- Refused before any item is added: a servo constraint with limits or backlash, a constrained or not unique rotation
  axis of the generic joint, items that are not rigid bodies or ground (also markers), invalid fields.
- createJointAxisFeaturesTest: six models (revolute three times, prismatic, generic rotation and translation) equal bit
  for bit to the hand-built items; 14 refusals; nothing added without axisFeatures.

<a id="rg9-26"></a>
### RG9.26 — Item handles with parameter IDs (2026-12-04, #3878)

- Maintainer 2026-12-04: the proposals of section 6 taken; a Create function returns the index of its main item, the
  table of the Create functions first; the materials with a hierarchical dict interface; the Create functions and the
  materials in sub-steps (RG9.26.2, RG9.26.3). The table and seven anomalies in Appendix A of itemHandles.md, the
  material proposal with four questions in its section 3.4.
- Parameter IDs: $\mathrm{id} = 1024\,t + i$; per type a sorted name table and a switch on the number, generated; the
  string compare chains are gone. Get/Set{Kind}Parameter take a name or an ID, an ID of another type is refused.
  Generated code about 2700 lines more. Name and ID cost about the same (650 to 700 ns): the pybind call dominates,
  not the search of the name.
- Handles: the five index classes carry the system pointer and a weak_ptr to a token of the MainSystem, renewed at
  Reset; AddX, Get...Number and the parameter getters return handles. Parameters as attributes in C++ (`o.mass`
  349 ns against 717 ns of GetObjectParameter); `.visualization`, GetDict, GetOutput(Body), GetValues, GetStoredData,
  Inspect, ComputeItem in itemHandles.py; `createInfo` None until RG9.26.2. An index made by the user stays a number,
  a stale handle raises ExudynValueError. The index object grows from 4 to 32 bytes in C++.
- Found: two indices of the same number are not equal by `==` (identity), as before; documented.
- itemHandlesTest.py; test_itemParameterIDs.py (1532 parameters of 132 types by name and by ID).

<a id="rg9-26-2"></a>
### RG9.26.2 — createInfo, dict(handle) and the page of the item indices (2026-12-04, #3882)

- Maintainer 2026-12-04: the dicts and lists of the Create functions stay (SphereQuad, FFRF, the library functions);
  both forms stay with `returnDict`, whose indices get no `createInfo`; `createInfo` holds every item the function
  added, the main item not, a key only for what was added; *less is better*; `dict(handle)` instead of `GetDict()`,
  `GetItemDict()` the dict of the item; the contacts named like the joints.
- `createInfo` is a plain dict of handles, stored in `mbs.sys['createInfo']` as plain indices keyed by (index class,
  number) and made into handles of the system when read (`_WithSystem`), so that a copy by `GetDictionary` has its
  own; `mbs.Reset()` and every deletion of an item clear it (C++, `MainSystem::ClearCreateInfo`), as the numbers move.
- Keys: `nodeNumber`, `markerBodyMass`, `loadNumber` of the bodies; `markerNumber0`, `markerNumber1` per side (a
  marker given in `itemNumbers` is left out); `nodeNumber` of the data nodes; `groundNodeNumber0/1` of
  CreateCoordinateConstraint; `groundNumber` of CreateKinematicTree and CreateDistanceSensor; `markerNumber` of
  CreateForce, CreateTorque; the `axis...Number` items of JointAxisFeatures. 22 Create functions.
- The contact Create functions (SphereSphere, SphereTriangle, the seven primitive contacts) give `name` to the contact.
- `dict(o)` iterates the handle: `typeName`, the parameters, `visualization` as a dict without `V`, `createInfo`;
  `dict(o.visualization)`; `GetDict()` of RG9.26 renamed `GetItemDict()`, unreleased.
- A page of its own in the Python-C++ interface, *Item indices and handles* (definitions/pybindItemIndices.py): the
  index as a number, the handles with a table of their attributes, the parameter IDs, `createInfo` with the table of
  the keys; the item index section of the general information and the introduction point to it, and so do the
  MainSystem and its Create extensions.
- itemHandlesTest.py: createInfo of a body, a connector, a given marker, `returnDict`, `dict(o)`, `GetItemDict()`;
  its result unchanged.

<a id="rg9-26-3"></a>
### RG9.26.3 — Material handles with a hierarchical dict interface (2026-12-04, #3883)

- Maintainer 2026-12-04: the group an attribute object; no assignment of a whole group (kept simple); no `GetDict()`
  on the substructures, `dict()` instead; the table of the paths generated, the switch in MainMaterial by hand.
- `MaterialIndex` derives from ItemHandleBase; AddMaterial, GetMaterialNumber and `materialNumber` of a solid return
  handles. Parameters are attributes, a group (`damping`, `thermalExpansion`, `plasticity`, `viscoelasticity`) a
  `MaterialGroup` (materialHandles.py) with the parameters of its law; `mSteel.damping = ...` raises AttributeError
  naming the ways that work. `dict(mSteel)`, `dict(mSteel.damping)` with `typeName` (the law class for a group);
  `GetItemDict()` the dict of GetMaterial.
- IDs: generated MaterialParameterIDs.h and `parameterIDs` with a nested class per group, `group` the ID of the whole
  group; the hand-written switch in MainMaterial (`SolidParameter`, `GroupParameter`) is now the one place that
  names the members of CMaterial: GetDictionary, SetWithDictionary and the paths go through it; the string-path
  functions are gone. `'materialType'` and `'damping.lawType'` are no paths any more.
- Timing (venvP314): `mSteel.youngsModulus` 0.35 us against 0.69 us of GetMaterialParameter (0.66 us by ID);
  `mSteel.damping.beta` 2.45 us, as it makes the group object.
- materialHandlesTest.py; test_materialParameterIDs.py: every path of every material type by name and by ID against
  GetMaterial with a distinct value per parameter, the paths against the C++ table, the IDs unique over items and
  materials, the wrong IDs refused.
- Found: a group object kept over mbs.Reset() has no token check of its own (the handle has).

<a id="rg9-26-4"></a>
### RG9.26.4 — createInfo as attributes, == of the indices by number and system (2026-12-04, #3885)

- Maintainer 2026-12-04: `oBody.createInfo.loadNumber` besides the dict access; `==` of two indices only for the same
  kind, number and system, of an index and an int by the number, `oBody == None` false, everything else refused; a
  handle is not added again (a don't of the reference); a group object of a material kept over `mbs.Reset()` stays
  unchecked (not needed, `GetItemDict()` gives the groups).
- `createInfo` is a `CreateInfo` (itemHandles.py), a dict whose keys are also attributes; an attribute that is not
  there raises an AttributeError with the keys that are; empty instead of None for an item that no Create function
  made, after a reset or a deletion.
- `__eq__`, `__ne__`, `__hash__` of the index classes in C++ (ItemHandles.cpp, DefineComparison): an index of the same
  kind is equal if the number, the MainSystem and its token agree (two indices made by the user by the number); a
  handle against an index made by the user, another kind, a float, a string, a bool raise a TypeError; an int (or a
  numpy integer) compares by the number; None is unequal; the hash is that of the number. The whole suite passed
  with it at once: no model or library function compared an index with something else.
- itemHandlesTest.py: `==` with handles, ints, None, plain indices, an index of another system, hash and `in`, the
  refusals; createInfo as attributes, empty. The reference unchanged. The page *Item indices and handles*, the design
  note (section 3.2, decision 8) and revisions.md.

<a id="rg9-29-2"></a>
### RG9.29.2 — JointAxisFeatures: a limit on one side, the universal joint, AddJointAxisFeatures, an example (2026-12-04, #3886)

- Maintainer 2026-12-04: None on one side of the limits; `exudyn.cMath.maxFloat` (and `epsFloat`) in sync with Real;
  the universal joint; the function in exudyn.misc, the dict of `axisFeatures` the way of the joints; markers refused
  (RG9.29.3).
- `cMath.maxFloat`, `cMath.epsFloat` from `std::numeric_limits<Real>` in the compiled `_cMath` (pybindCMath.py), so
  they follow Real if it is switched to float; documented with `pi`.
- `JointAxisFeatures(limitsUpper=0.1)`: the missing side is `-maxFloat` or `maxFloat` for the connector; ComputeStops
  only compares with the limits, so no overflow.
- The universal joint: ObjectJointGeneric with one constrained rotation keeps the first free axis of J0 perpendicular
  to the second free axis of J1 (JointRelativeFrame.h), so its Tait-Bryan angles are a rotation about an axis of J0
  and one about an axis of J1. The second is measured as body 0 relative to body 1 about the negative axis of J1:
  MarkerBodiesRelativeRotationCoordinate takes its basis from a coordinate axis (ComputeOrthogonalBasisVectors), and
  for a coordinate axis both angles are exact - against the Rotation of the joint 2.6e-14 without the limit, 4e-10
  with the limit acting (the error of the constraints of the joint). Three free rotations are refused.
- `AddJointAxisFeatures(mbs, jointName, bodyNumbers, localPosition0/1, localRotation0/1, axisIndex, features, suffix,
  rotationInFrame1)` in exudyn.misc.mainSystemExtensions (was `_AddJointAxisItems`), checks its arguments, returns the
  added items; the Create functions call it.
- createJointAxisFeaturesTest.py: a revolute joint with a limit on one side against the hand-built connector with
  `maxFloat`; the universal joint, its two angles against the Rotation of the joint, and the same items added by
  `AddJointAxisFeatures` bit for bit; the refusals of a limit as a string and of three free rotations. Reference
  15.18172909141921 to 14.718413210981803; the AVX2 entry is stale until the fast-module suite records it again.
- Examples/jointAxisFeatures.py: a door against a stop on one side (Hunt-Crossley, restitution 0.5), an arm on a PD
  servo with backlash and bristle friction, its set value written into `createInfo.axisConnectorNumber`, a pendulum on
  a universal joint with a limit on one side; 0.12 s; raytraced images at the start, at 0.25 s and at the end looked
  at. connectorBacklash.md sections 8.2 to 8.4.

<a id="rg9-29-1"></a>
### RG9.29.1 — The joints of the robots: one connector by JointAxisFeatures (2026-12-04, #3884)

- `Robot._AddJointConnectors` adds one ObjectConnectorCoordinateSpringDamperExt per joint with its friction and end
  stops, its parameters from `JointAxisFeatures.ConnectorParameters()` as in the Create functions, instead of one for
  the friction and one for the stops. Not `AddJointAxisFeatures`: the coordinate of the kinematic tree is a node
  coordinate, and the redundant model has its coordinate markers already. The friction stays regularized
  (`frictionRegularization`). `jointFrictionList` and `jointEndStopList` hold the connector where the link has friction
  or end stops.
- robotFrictionEndStopsTest.py moves by 7e-14 (11.67096506298602 to 11.670965062986092, the order of the forces), all
  other robot models unchanged. robotics.md, connectorBacklash.md section 8.4.

<a id="rg5-26"></a>
### RG5.26 — The allocation warning of the explicit solvers: the Euler-parameter term, not the convex contacts (2026-12-04, #3890)

- Not the convex contacts: the explicit solvers allocated one `Matrix` (4 x 4) and one `ArrayIndex` in every evaluation
  of the accelerations for the Euler-parameter term of NodeRigidBodyEP (revision2026c step RG7.19.1, #3507) - RK44 5
  arrays and 5 matrices per step, explicit Euler 2, from $t = 0$ and with or without the contact (the reproducer with the
  contact removed: 5.0 per step as well), none with RotationRxyz or the rotation vector, none with generalized-alpha.
  The warning comes once the count of the whole run exceeds `solverCheckMemoryAllocationsThreshold` (100000); hence
  "from about 4.5 s" in the demo, and none in the reproducer up to 0.8 s.
- The term and its indices are members of the solver now, sized once in PrecomputeEulerParameterNodes.
  reproConvexAllocations.py (RK44, 2 s): allocations [arrays, vectors, matrices] [101868 22 101868] to [9 22 9],
  hydraulicTipper.py (RK44, 14 s): [215470 43045 215478] to [16 43045 24] (the vectors are the Python PreStep function:
  `GetObjectOutputBody` returns a new vector, below the threshold); the warning gone in both; the final states
  bit-identical (sum of |q| and of the data coordinates to all 16 digits).
- explicitEulerParametersTest.py checks it: 400 steps of RK44 after a first run allocate 9 arrays and 8 matrices (were
  about 2000 each); the result unchanged (2.3286083).
- Gates (venvP312): build; runTestSuite.py serial: all 503 test models and 128 mini examples pass.

<a id="rg9-30"></a>
### RG9.30 — The closest point across the seam of a sphere beside its pole (2026-12-04, #3889)

- Cause: not the pole itself, but the seam of the patch, the meridian u = 0 = u = 1 of a full longitude range. In
  marbleSpiral.py with vertical poles marble 0 crossed the bottom pole 1.4 mm beside it 10 mm above the bowl, on the
  side of the seam: the closest point followed u from 0.25 to 0 and stopped at the edge u = 0. The walk across the edge
  (`SurfaceClosestPoint`) went to the neighbour across the seam - the patch itself, edge u = 1 - and started there in
  the middle of the edge (v = 0.5); the projection of the edge point (v = 0.0025) from there passed the pole, whose u
  search took u = 0, the first of the tied samples on the seam, so it ended on the copy of the seam it came from, no
  closer point, no walk. The closest point stayed on the seam while the marble moved away (the gap 8.6e-3 against
  7.1e-3, growing), the marble fell through the bowl. The single-ball reproducers crossed the pole on the side away from
  the seam and stayed; the collision of marbles 0 and 2 only put marble 0 onto that path.
- Now the walk starts on the neighbour's edge at the parameter of the edge point along the edge, or at its reverse,
  whichever is closer (the edges are paired in either direction) - for every neighbour, not only at a seam. Two
  evaluations of the surface more per walk.
- contactSphereSurfaceTest (i): a ball falling onto the bowl of (g) at 2.1 m/s across the seam, 1.4 mm beside the pole:
  before shot away to 98 m, now on the bowl, at most 0.3655 from the center (Rb - r = 0.365), at the end 0.36502;
  raytraced images at the start and the end looked at. All other test models unchanged (venvP314, parallel; only
  interfaceGenericODE2Test differs, by 4e-13, also alone, a FEM model without contacts: the numpy of venvP314).
- marbleSpiral.py with the poles vertical, `latitudeRange=[-pi/2, 0]` without rotation: all five marbles in the bowl,
  0.3650 from its center at the end, 30680 steps, 5.7 s (with horizontal poles 30356 steps, 10.7 s); raytraced images
  at the start and the end looked at.

<a id="rg11-19"></a>
### RG11.19 — AddURDFgraphics reads Collada (.dae) meshes (2026-12-04, #3891)

- `urdfImport.LoadURDFgraphics` (and through it `AddURDFgraphics`) read only STL visual meshes and skipped the rest
  with a warning; the UR5 of ur_description has its visual meshes as Collada files, so robotsDrawing.py wrote a copy
  of the URDF to the temp folder that took the collision STL meshes as visual meshes. Now a `.dae` mesh goes through
  `ReadColladaMesh` (standard library and numpy; units, up axis, node matrices, material colors), and gets the
  `<origin>` and scale of the visual; a mirroring scale (negative product) turns the triangles, the normals are
  transformed with the inverse scale. Colors: the diffuse colors of the Collada materials, the URDF material color for
  triangles whose Collada material has none (new argument `ReadColladaMesh(..., defaultColor)`, default as before),
  the `color` argument for all. The options invertTriangles, orientTriangles, smoothNormals, addEdges stay for the STL
  meshes; a Collada mesh keeps its orientation and normals. A Collada file with textures (`ReadColladaMesh` gives
  None) is skipped with a warning.
- robotsDrawing.py: the workaround removed, `AddURDFgraphics` on ur5_robot.urdf directly; the results printed are the
  same (tracking errors 5.39 / 0.04 mm). The UR5 visual meshes: 31896 triangles in 0.25 s against 1774 in 0.30 s of
  the collision STL meshes. Raytraced images of the UR5 at zero and at the start pose of the demo, side by side: the
  Collada meshes with their material colors (dark grey, grey, blue-grey caps, as the diffuse colors of the files), with
  the color of the demo, and the collision STL meshes: same pose and scale, the Collada meshes finer (cable at the
  base).
- Test: test_urdfGraphics.py writes a hand-written Collada file (centimeters, a node matrix, a red material and one
  without a color, a `<triangles>` and a `<polylist>`) and a URDF with it scaled and moved, and mirrored: the
  positions, the normals, the colors (file material, else URDF material, else grey; the `color` argument), the
  orientation of the mirrored triangles. Manual robotics.md: the formats named.

<a id="rg13-16"></a>
### RG13.16 — The implicit solver in hydraulicTipper.py: the minimum step size, not the convex contact (2026-12-04, #3888)

- Maintainer 2026-12-04: the demo implicit, with the revolute joint and `minimumStepSize = 1e-6`, and an option to
  run it explicitly; the solver unchanged.
- reproTipperImplicit.py (generalized-alpha, revolute joint, no crate-crate contacts, $h = 10^{-3}$, 1.14.112): the
  step at 5.6107 s now passes by the round-off acceptance of Newton (#3643, 22 `newtonRoundOff` events), and the run
  fails at 5.96997 s, where crates 0 and 1 land on an edge on the pit floor (two corners 1.8e-5 and 9.6e-5 m above it,
  1.15 m/s sliding). The demo with the crate-crate contacts and the revolute joint fails at 5.6107 s as found.
- The mechanism, in both places: a contact point switches, the discontinuous error $k|g|$ is above
  `discontinuous.iterationTolerance` (1 N; with $k = 10^7$ a gap of $10^{-7}$ m), and the recommended step size
  $|g_0/v_n|$ of a point that touched at the end of the previous step is about 0: the step goes down to
  `minimumStepSize` ($10^{-8}$), where the states are iterated (#3755). At $h = 10^{-8}$ Newton of this model stalls at
  a residual of 1 to 30 N against an initial one of $1.8\cdot10^6$ (relTol $10^{-8}$ asks for 0.018 N), contraction
  about 1, oscillating - also at a fixed step of $10^{-8}$ away from any switch, and with `scaleConstraints=False`;
  the run from 5.969 s fails the same way with relTol $10^{-6}$, spectral radius 0.6, without contact damping, without
  friction or with frictionProportionalZone 0.1. With the
  hydraulic actuator inactive Newton converges in one iteration at $h = 10^{-8}$ (initial residual $1.6\cdot10^4$), and
  at $h = 10^{-7}$ it converges with the actuator: the round-off of the coupled ODE1 pressure equations
  ($K/V = 7.5\cdot10^{11}$ Pa/m$^3$) at $h = 10^{-8}$.
- The convex contact is smooth there: the force and torque of the item along random directions of the coordinates of
  the crate, at the state of the failure, steps $10^{-10}$ to $10^{-4}$, have second differences of $10^{-8}$ N (no
  jump, no switch of the points or the normal).
- Options, the demo with the crate-crate contacts, revolute joint, $h = 10^{-3}$, 14 s (venvP312, serial):

  | settings | result | CPU | step reductions |
  |---|---|---|---|
  | RK44, rigid-body spring-damper, $h = 5\cdot10^{-4}$ (as committed) | passes | 22.7 to 29 s | - |
  | generalized-alpha, defaults | fails at 5.6107 s | - | 22 |
  | `discontinuous.iterationTolerance = 1e3` | fails at 5.9416 s | - | 39 |
  | `minimumStepSize = 1e-6` | passes | 18.7 to 21.3 s | 336 (60 at $10^{-6}$) |
  | `minimumStepSize = 1e-6`, `iterationTolerance = 1e3` | passes | 16.2 s | 72 |

  All passing runs: slides at 18.3 and 18.5 deg, head pressure 119 bar, all four crates flat on the pit floor
  ($z = -1.6$). The implicit solver is not clearly faster; the demo stays explicit unless the exact hinge is wanted.
- Possible solver work (an issue, not done here): at the minimum step size accept Newton at the round-off level of a
  step-size-scaled residual, or a minimum step size relative to the step size; the round-off acceptance compares the
  increments with $100\,\varepsilon$ times the largest coordinate (here the pressure, $1.2\cdot10^7$ Pa) and does not
  trigger for these oscillations.
- hydraulicTipper.py: `useExplicitSolver = False` at the top; implicit: generalized-alpha, `CreateRevoluteJoint` as the
  hinge, $h = 10^{-3}$, `minimumStepSize = 1e-6`, 16.2 s, the slides at 18.3 and 18.5 deg, head pressure 119 bar, all
  four crates flat in the pit ($z = -1.6$); raytraced images at 0, 3.5, 5, 6 and 14 s looked at. Explicit: RK44 with
  the rigid-body spring-damper as before, $h = 5\cdot10^{-4}$; `minimumStepSize` set for the implicit solver only, as
  the explicit solvers also reduce the step to the recommended step size of the contacts, and with $10^{-6}$ one crate
  fell through the pit floor (with the default it rests in the pit, as committed).

<a id="rg9-29-3"></a>
### RG9.29.3 — JointAxisFeatures of joints given by markers: the joint coordinate of two rigid markers (2026-12-04, #3887)

- Maintainer 2026-12-04: the proposal of connectorBacklash.md section 8.5; the names as proposed, a pair of two bodies
  kept on the markers of bodies (no result moves), MarkerNodeRigid included.
- MarkerRelativeRotationCoordinate (markerNumbers, nodeNumber, axis0, localRotation0/1, offset) and
  MarkerRelativeTranslationCoordinate (markerNumbers, axis0, offset): the formulas of the markers of bodies with the
  data of the two markers (ComputeMarkerData of each, the second into a thread_local MarkerData). Their coordinates
  are those of the two markers, composed in AssembleCoordinates by ComputeMarkerODE2LTGarray (markers in their order,
  so a superelement marker has its subset already) and given as GetODE2CoordinateSubset, which the lists of the
  connectors and loads take first: no change of CSystem. ComputeMarkerODE2LTGarray and ComputeMarkerODE1DataLTGarray
  no longer print their error for such a marker (neither Node nor Object). CheckPreAssembleConsistency: two markers
  with position and orientation, no curve or surface, added before; the Jacobian columns checked against the
  coordinates in ComputeMarkerData.
- CMarker::GetNumberOfMarkers, GetMarkerNumber (library functions of the definitions): a marker of markers runs in the
  main thread where one of its markers does (CSystemAssemble, as the carrier of a curve marker).
- AddJointAxisFeatures takes `itemNumbers` (was `bodyNumbers`, unreleased): with a marker in it the new markers between
  the two markers, a body beside it getting a MarkerBodyRigid at its joint position (`AxisBodyMarker<i>:<joint>`,
  `axisBodyMarkerNumber<i>` in the returned dict and createInfo); `_CheckJointAxisFeatures` allows MarkerBodyRigid,
  MarkerNodeRigid, MarkerSuperElementRigid, MarkerKinematicTreeRigid.
- jointAxisFeaturesMarkersTest.py: a pendulum (revolute joint, the marker turned by 0.7 rad about x against the joint
  frame) and a slider (prismatic joint on a MarkerNodeRigid), with bodies and with markers: smooth features differ by
  1.7e-13 and 0; with friction and limits by 2e-9 and 1.4e-7, the switches amplifying the round-off (the two joints
  share one solver); a reduced rotor (ObjectFFRFreducedOrder, static modes only, deterministic) on a revolute joint
  at its MarkerSuperElementRigid with a spring, a limit at 0.5 and a torque: the joint coordinate equals the rotation
  of the marker; the refusals of a position marker and of a marker added after. Result 1.5484633572393685. Mini
  examples of the two markers (0.3, 2.0). createJointAxisFeaturesTest.py: the refusal of a marker in itemNumbers
  replaced by that of a position marker, its result unchanged.
- The type numbers of the items after the new markers moved by 2 (the parameter IDs are generated with them).

<a id="rg9-cleanup"></a>
### RG9 closed — the cleanup review of the group (2026-12-05, sub-agents)

- The sensors (RG9.20 to RG9.24), the item and material handles (RG9.25, RG9.26) and the connector and joint axis
  (RG9.27 to RG9.30) read once more by three agents; each finding checked in the code, the fixes made, built and
  tested here. Changed:
  - SetSensorStoredData with -1 on a sensor without rows appends, as documented (it raised an IndexError); a row set
    before a simulation with `solution.sensors.append` no longer makes the next simulation without append continue
    from the last row of the appending one (`CSensor::StartContinuation(append)` at every start but a restart). The
    warning of a RotationVector sensor written too seldom is `sensor.rotationVectorWritePeriod` (it carried the name of
    the removed parameter continuousRotation; not released). sensorContinuousRotationTest checks both, 104.4985786922055
    to 106.49857869220553.
  - SensorBody: the loads are selected by the coordinates they act on, not by those they depend on (the same result,
    fewer loads evaluated); the reaction forces of the constraints on a kinematic tree by `CSystem::
    ComputeObjectReactionForces`, which sizes the result by the columns of the Jacobian (a copy in CObjectKinematicTree
    before); `forceSources` names ForceLocal and TorqueLocal.
  - A material change is all or nothing: ModifyMaterial, SetMaterialParameter and the handles that raise leave the
    material unchanged (they had set the keys before the refused one, without the change counter, so the solids kept
    their data); materialHandlesTest checks it and == and hash of the material handles, the result unchanged.
  - Handles: `ParameterNames(table, endNumber, topLevelOnly)` the one list of names for the messages (three loops
    before); `HasValidSystem` removed (unused); the generator reserves `GetItemDict` (it reserved the old `GetDict`);
    the error of == names the type without its module; `_StoreCreateInfo` below the matrix helpers, which have their
    note and decorator back.
  - JointAxisFeatures refuses limits without `limitsStiffness`, a backlash without `backlashStiffness`, dry friction of
    the bristle model without `stickingStiffness` (Assemble refused it with the names of the connector) and a
    `viscousFriction` alone, which the connector ignores without dry friction or `frictionProportionalZone` (it is the
    damping); the class docstring names the markers between rigid markers. createJointAxisFeaturesTest 14.718413210981803
    to 18.718413210981804 (four refusals). The connector refuses `restitutionCoefficient=0` with
    GonthierCarvalhoMartins (it threw at the first contact); its limit-stop state is written only with limit stops;
    dead comments removed; its examples name jointAxisFeatures.py.
  - Texts: the joint rotations of the joint pages name MarkerRelativeRotationCoordinate and `axisFeatures` as the
    shortest route; internals/robotics.md one connector per joint by JointAxisFeatures; comments of the data
    coordinates and the marker message.
- Gates: build, regeneration, the serial suite, pytest, docs; the fast module: suite and performance tests, the AVX2
  references recorded again (createJointAxisFeaturesTest, stale since #3886, jointAxisFeaturesMarkersTest new,
  sensorContinuousRotationTest, robotFrictionEndStopsTest at 1e-13); the performance tests with the regular module.
- Proposed as issues, not raised yet:
  1. The design notes that have served: itemHandles.md (decided and built; two open points, the symbolic
     ItemParameter and the deprecation of returnDict; it states an attribute cache and `mbs.objects[i]` that do not
     exist) into docs/dev/internals/itemHandles.md with the 17 code references; connectorBacklash.md (all done, 8.1
     and 8.3 contradict 8.5) into docs/dev/internals/jointAxisFeatures.md; continuousRotation.md removed, its section 4
     (ObjectJointGenericExt) an issue of its own.
  2. A material group kept over mbs.Reset() writes into the material that has its number now (MaterialGroup binds
     the functions of mbs, the token is not checked; decision 8 of itemHandles.md says "not checked").
  3. The rest of PostDiscontinuousIterationStep: CSystem::PostDiscontinuousIterationStep, the virtual of
     CObjectConnector and its entry of itemFunctions.py, which nothing calls (RG9.25 kept them).
  4. #3810 publishes in CHANGELOG.md `continuousRotation=True` and SetSensorContinuousReference, which #3824 replaced
     before the release: its releaseNotes emptied or the issue closed as superseded, through the tracker.
  5. sensorContinuousRotationTest.py renamed to sensorRotationVectorTest.py, after the output it tests.
  6. One header of the four relative coordinate markers: the angle with its continuation and PostNewtonStep, the
     Jacobian projected on the axis, the drawing of the two points (about 60 lines twice).
  7. ObjectConnectorCoordinateSpringDamperExt ignores viscousFrictionFactor without dry friction and
     frictionProportionalZone=0; the contact items accept restitutionCoefficient=0, which GonthierCarvalhoMartins
     refuses at the first contact; the robots return the one connector of a joint as jointFrictionList and
     jointEndStopList (a jointConnectorList).
  8. SensorBody evaluates all objects, loads and GeneralContacts with two vectors of the system size per sensor and
     evaluation (the list of the acting items at Assemble, as RG9.20 planned); tests of MarkerKinematicTreeRigid in
     the relative coordinate markers and of createInfo after a deletion.

<a id="rg9-31"></a>
### RG9.31 — The served design notes of RG9 into the internals, the abandoned ones removed (2026-12-05, #3892)

- Maintainer 2026-12-05: move and correct itemHandles.md and connectorBacklash.md, remove continuousRotation.md (its
  ObjectJointGenericExt not pursued), the open options of surfaceMarkers.md into internals/surfaces.md,
  systemContainerParallel.md and coupledSystems.md removed (copies in ExudynInternals/Store/abandoned, checked equal up
  to the line endings).
- `docs/dev/internals/itemHandles.md` (419 to 194 lines, by `git mv`): the files, the parameter IDs, the layout of the
  handles and the token, the attributes, the material handles, `createInfo`, the decisions, an open section of what is decided
  and not built (`symbolic.ItemParameter`, the deprecation of `returnDict`); the material group as built by RG9.32 (it
  reaches the system through its handle at every access, so one kept over `mbs.Reset()` raises). Checked against the code and corrected:
  the note claimed a cache of the attribute names per (type, name) - `HandleGetAttribute` searches the sorted table at
  every access; it named `mbs.ObjectIndex(i)` / `mbs.objects[i]` for a handle of a loop index - no such function, a
  handle comes from Add or Get...Number, `_WithSystem` is internal; the string compare chains and the measurement
  before the IDs (IDs "10-20 % faster") replaced by a measurement of the build 1.14.120 in venvP311 (name and ID alike, about
  0.65 us; the attribute at most as costly as `Get...Parameter`; `mSteel.damping.beta` about 3.6 us, as it makes the
  group object - the figures of RG9.26, 349 against 717 ns and 2.45 us, were not reproduced on the loaded machine and
  are no longer given as numbers); the steps, the survey of the Create functions (Appendix A, with proposals not built such as
  `createInfo` of the robots) and decision 8 (a material group over Reset unchecked, reversed by RG9.32) out.
- `docs/dev/internals/jointAxisFeatures.md` (from connectorBacklash.md, 279 to 260 lines, with the continuation of
  RotationVector): the connector (force, the table of the data coordinates, the check), stops and flanks with the
  impact models, the relative coordinate markers, `JointAxisFeatures` and `AddJointAxisFeatures`, the robots, the
  decisions, the tests. Corrected: 8.1 and 8.3 said the joint coordinate is always a marker of two bodies and given
  markers are refused - since RG9.29.3 rigid markers are taken (`_JointAxisItemIsRigid`, `AxisBodyMarker<i>`); the
  Create functions "will carry" the items as createInfo - built; the end-stop connector of `Robot._AddJointConnectors` "with a node
  of 3, no backlash" (section 2) - one connector per joint; the refusals of the RG9 cleanup added; `ObjectJointGenericExt`
  dropped. Described as built after RG9.37 and RG9.39 (rebased onto 6f15c1482): `viscousFrictionFactor` is part of the
  regularized and the bristle law and acts alone as a damping without dry friction, so `JointAxisFeatures` takes
  `viscousFriction` alone; the robots return `jointConnectorList`.
- continuousRotation.md removed; its specification is in the general sensor and joint pages
  (itemKindDefinitions.py); what was only there - `SensorRotationVector`, `ContinueRotationVector` with the warning
  at $\pi/2$ (the note's 2.2 still said $0.9\pi$), `StartContinuation`, the options A2/A3 not taken - is section 8 of
  jointAxisFeatures.md.
- surfaceMarkers.md removed, its four options (ObjectJointSurface, friction and gap of the interface spring-damper,
  MarkerSuperElementInterface on ObjectFFRF, many pairs) as section 9 of internals/surfaces.md, "options, not planned".
- References: 14 source comments (src/, tools/generators, python/testing) point to internals/itemHandles.md with the
  new section numbers, MaterialParameterIDs.h regenerated; design/curveMarkers.md points to surfaces.md section 9;
  internals/README.md lists the two pages. The plan and the logs keep their references (fixed by the main session).
- Gates: `regenerate.py` clean for this step (its only output of the step, MaterialParameterIDs.h, committed; the
  docs/generated changes it wrote come from the uncommitted regeneration of 6f15c1482 and were reverted); `exudev docs`
  strict (-W) ok in 90 s; build 1.14.120 into venvP311 for the measurements (C++ changes: comments only).
- Found: `ItemVisualization` (`o.visualization`) keeps the bound `Get/Set...Parameter` of its system, so one kept over
  `mbs.Reset()` reads the item with its number in the new model instead of raising - as `MaterialGroup` did before
  RG9.32; described in internals/itemHandles.md 3.2, fixed in RG9.32.

<a id="rg9-32"></a>
### RG9.32 — A material group and the visualization of a handle kept over mbs.Reset() raise (2026-12-05, #3893)

- Maintainer 2026-12-05: safety first, the groups lose their access as soon as the system is reset.
- The item handles raised already (their token); `MaterialGroup` (`mSteel.damping`) bound `Get/SetMaterialParameter`
  of the system when it was made and wrote into the material with its number after a reset. It reaches the system
  through its material handle at every access now (`handle.mainSystem`, which raises after a reset).
- Found by RG9.31 and done here, the same defect: `ItemVisualization` (`oMass.visualization`) bound the functions of
  its system as well; it goes through the handle too.
- materialHandlesTest: a group kept over Reset refused for read and write, the new material with the same number
  unchanged (result unchanged); itemHandlesTest: the visualization of a reset system refused for read and write.
  The page of the indices (pybindItemIndices.py) says so.

<a id="rg9-33"></a>
### RG9.33 — The rest of PostDiscontinuousIterationStep removed (2026-12-05, #3894)

- CSystem::PostDiscontinuousIterationStep, the virtual of CObjectConnector and its entry of itemFunctions.py, which
  nothing called since RG9.25.

<a id="rg9-34"></a>
### RG9.34 — The release notes of #3810 and #3884 corrected (2026-12-05)

- `exudev issue modify --force`: #3810 says it was replaced before a release by RotationVector (#3824) and that
  continuousRotation and SetSensorContinuousReference do not exist; #3884 names `jointConnectorList` (#3899) instead
  of the removed keys. CHANGELOG.md regenerated.

<a id="rg9-35"></a>
### RG9.35 — sensorContinuousRotationTest.py renamed to sensorRotationVectorTest.py (2026-12-05, #3895)

- `git mv`, the references of runTestSuiteRefSol.py and revisions.md; the generated page regenerated. The test sets a
  row through the sensor index as well (RG9.42).

<a id="rg9-36"></a>
### RG9.36 — One header of the four relative coordinate markers (2026-12-05, #3896)

- src/ImplMarkers/RelativeCoordinateMarkers.h: `SetProjectedJacobian` (a Jacobian of a side projected on the axis,
  with its sign and column offset), `RelativeAngle`, `ContinuedAngle` and `PostNewtonStepAngle` (the continuation in
  the data node), `DrawMarker` (the two points and the axis). The four markers use it: 193 lines out, 111 in with the
  header. The markers of bodies keep the number of columns of the body (a ground has none). The include goes
  before the Visu header, which needs VisualizationItemHelpers.h.
- jointAxisFeaturesMarkersTest, createJointAxisFeaturesTest, sensorRotationVectorTest, robotModelsTest unchanged.

<a id="rg9-37"></a>
### RG9.37 — viscousFrictionFactor acts alone as a damping (2026-12-05, #3897)

- Maintainer 2026-12-05: propose a fix - the connector term, not a refusal.
- `ComputeSpringForceRelative` of ObjectConnectorCoordinateSpringDamperExt: without dry friction (and
  frictionProportionalZone=0) `viscousFrictionFactor * relVel`; CASE 3 in the item text. JointAxisFeatures no longer
  refuses `viscousFriction` alone; createJointAxisFeaturesTest checks that viscousFriction=2 alone equals damping=2,
  18.718413210981804 to 16.7814048638858 (one refusal less, the axis velocity added). revisions.md: what can break.

<a id="rg9-38"></a>
### RG9.38 — restitutionCoefficient=0 with GonthierCarvalhoMartins refused at Assemble (2026-12-05, #3898)

- `CheckRestitutionOfImpactModel` in checkPreAssembleConsistenciesObjects.cpp, for the connector and the 18 contact
  items. Found: all of them refuse e <= 0 at creation already (TReal greaterThan=0); the Assemble check is the
  backstop with `parameterRangeChecks=False`. contactPrimitivesTableTest checks it (+1 to its result).

<a id="rg9-39"></a>
### RG9.39 — Robot: jointConnectorList (2026-12-05, #3899)

- Maintainer 2026-12-05: implement, the two old keys removed (aliases would mislead), a note in revisions.md.
- `Robot.CreateKinematicTree` and `CreateRedundantCoordinateMBS` return `jointConnectorList`, per link the connector
  or None; `_AddJointConnectors` returns the connector. robotModelsTest uses it (result unchanged). revisions.md: what
  can break; the release notes of #3884 corrected (RG9.34).

<a id="rg9-40"></a>
### RG9.40 — SensorBody collects the acting items once (2026-12-05, #3900)

- `CSystem::ComputeBodyGeneralizedForce`: the connectors and loads acting on the body collected at the first
  evaluation after the LTG lists were built (`bodyForceItems`, cleared in AssembleLTGLists); the loads evaluated on
  their own coordinates (`ComputeODE2SingleLoad` with the local vector); the work data members of CSystem, so that
  only a GeneralContact still takes a vector of the system size. The three sensorBodyForce tests identical.

<a id="rg9-41"></a>
### RG9.41 — Tests: the relative coordinate markers of a kinematic tree, createInfo after a deletion (2026-12-05, #3901)

- jointAxisFeaturesMarkersTest part 3: a tree of a revolute and a prismatic link on the ground; the
  MarkerRelativeRotationCoordinate between a ground marker and link 0 and the MarkerRelativeTranslationCoordinate
  between the end of link 0 and link 1 are the joint coordinates (1.7e-16); springs on them move the tree as springs
  on its coordinates (8.9e-16), so the Jacobians through MarkerKinematicTreeRigid hold.
- itemHandlesTest: each of DeleteNode, DeleteObject, DeleteMarker, DeleteLoad, DeleteSensor empties createInfo
  (result unchanged).

<a id="rg9-42"></a>
### RG9.42 — sensor.SetStoredData(index, row) (2026-12-05, #3902)

- `HandleSetStoredData` of exu.SensorIndex beside GetStoredData (python/exudyn/misc/itemHandles.py), calling
  `mbs.SetSensorStoredData`; the table of pybindItemIndices.py; sensorRotationVectorTest uses it.

<a id="rg9-43"></a>
### RG9.43 — A robot with backlash and friction on a blended trajectory, the desired and real motion in scopes; RotationVector sensors with JointAxisFeatures (2026-12-05, #3903)

- Maintainer 2026-12-05: a robot demo with a blended trajectory, backlash and friction, the desired and the real
  trajectory on position and velocity level in scopes; one test and one example show how the continued rotation
  sensors are added with JointAxisFeatures.
- Examples/robotics/serialRobotBacklashFriction.py: a four-axis arm (turret about z, shoulder, elbow, wrist about y) of
  rigid bodies and CreateRevoluteJoint with `axisFeatures`; each axis a PD servo through a gear with a play of
  0.01 rad (stiffness 0, P = backlashStiffness 2e3-4e4 Nm/rad, D = damping against the desired velocity), dry friction
  1-10 Nm with the bristle model (stickingStiffness 50 P); the set values written into
  `createInfo.axisConnectorNumber` in a PreStepUserFunction. The trajectory is `Trajectory.FromWaypoints` through five
  waypoints with `blend='auto'` - the library has the blending, nothing added; the turret turns 1.25 times (7.854
  rad). Scopes: desired and real angle and velocity of turret and shoulder (SensorUserFunction of the trajectory,
  SensorMarker Coordinates / Coordinates_t on `createInfo.axisMarkerNumber`), and the tracking errors of all four
  joints with the half play as lines of `SC.renderer.scopes.SetGraphics`. The errors sit at about half the play plus
  the deflection under gravity and friction (largest 6.0, 7.6, 6.7, 6.6 mrad); the wrist crosses its play where the
  gravity torque changes sign. A SensorObject with RotationVector on the turret joint: 7.85355 at the end, the same as
  the joint coordinate (desired 7.85398). 4478 steps, 0.3-0.6 s without a window; realtime with a window.
  Raytraced images at the start, the middle and the end, the scopes drawn.
- The relative rotation coordinate marker gives Coordinates and Coordinates_t only; a SensorMarker with RotationVector
  on it is refused at Assemble with the list of its outputs - the continued angle of a JointAxisFeatures joint is the
  Coordinates of `axisMarkerNumber` (continued by its data node at every step), or RotationVector of the joint
  object. Said in the section *The rotation of a joint over several turns* (itemKindDefinitions.py), with the example.
- jointAxisFeaturesMarkersTest.py, part 5 (part 4 before the merge with RG9.41): a disc on a revolute joint with `axisFeatures` (only the joint coordinate),
  built with the bodies and with a MarkerNodeRigid, accelerated by a torque through 2.03 turns: SensorMarker
  Coordinates on `axisMarkerNumber` and SensorObject RotationVector on the joint agree to 2.4e-12 and follow
  phi = omega0 t + alpha t^2/2 to 4.2e-5 (the integrator, h = 1e-3); the refusal of RotationVector on the marker.
  Result 1.5995617822174464, before 1.5484633572393685 (with RG9.41 1.797523939641772).
- Rebased onto v2-dev 6f15c1482 (viscousFriction alone a damping, RG9.37; jointConnectorList, RG9.39): the example and
  the test give the same numbers. Gates in venvP314: build ok; runTestSuite.py --parallel 501 of 504, the failures
  createJointAxisFeaturesTest and contactPrimitivesTableTest (references under update in the main session) and
  interfaceGenericODE2Test (3.98e-13 against 5e-14, also before the rebase and standalone - venvP314 only); 130 mini
  examples ok; runTestExamples.py --parallel: the new example ok, testHDF5loadSave fails (no h5py in venvP314);
  regenerate.py clean for the files of the step.

<a id="rg9-gates-2026-12-05"></a>
### RG9.31 to RG9.43 — the gates (2026-12-05)

- Build; regeneration; the full serial suite: 504 models and 130 mini examples, the three expected new results
  recorded (createJointAxisFeaturesTest 16.7814048638858, jointAxisFeaturesMarkersTest 1.797523939641772,
  contactPrimitivesTableTest 11.52235739134898); pytest (the return annotation of SensorIndex.SetStoredData and a
  deprecated `physicsMass` of the new test fixed); docs; the fast module: suite with the AVX2 references recorded
  again (the three, and the renamed sensorRotationVectorTest); the performance tests with both modules.

<a id="rg11-15"></a>
### RG11.15 — ROS 2: rosInterface by rclpy, its emulation and tests, three examples (2026-12-05, sub-agent, #3904-#3907)

- Maintainer 2026-12-05: ROS 1 dropped, the interface written anew for rclpy and not bound to the old names; cases A (a
  robot in Exudyn, with camera and laser scanner), B (Exudyn as planner or digital twin of a robot reached by ROS 2) and
  C (a real robot with the same interface, designed, not tested); standard topics with an optional namespace;
  `AddToSystem` and `SpinOnce`, stamps by the simulation time, optional `/clock`, rclpy imported lazily; tests by an
  emulation of rclpy and rosbags; the ROS 1 examples replaced; network allowed for rosbags and RoboStack.
- `python/exudyn/robotics/rosInterface.py` (about 950 lines; the ROS 1 version of M. Sereinig and P. Manzl named in the
  header): one node per `ROSInterface` with a `SingleThreadedExecutor`, `spin_once(timeout_sec=0)` until no callback
  is left; case A `AddJointStatePublisher`, `AddPosePublisher` (+ `/tf`), `AddJointTrajectorySubscriber` (from the
  stamp of the header, linear or cubic Hermite with velocities, as joint_trajectory_controller),
  `AddJointCommandSubscriber`, `AddToolPoseSubscriber` (`InverseKinematicsNumerical`, 5 restarts),
  `AddMobileBase` (cmd_vel in, odom and `/tf` out, differential or holonomic, wheels turning, stop after a timeout),
  `AddLaserScanPublisher` (`ShortestDistanceAlongLine`, no return as inf), `AddCameraPublisher` (view 1 of the
  renderer without a window, camera-centric at a marker, raytraced, rgb8); case B `AddJointTrajectoryPublisher`
  (`Send`, `SendTrajectory` of a `motion.Trajectory`), `AddJointStateSubscriber` (with `robot` a digital twin),
  `AddVelocityPublisher`, `AddOdometrySubscriber`; generic `AddPublisher`, `AddSubscriber`, `PublishTransforms`. The
  commands of all subscriptions of a robot are collected in one model of it and written as the offsets of its PD
  control.
- Tests: `python/testing/rclpyEmulation.py` (in-process bus, the ROS 2 field types checked as rclpy does: float fields
  only float, sequences list or array.array) and `test_rosInterface.py`, 12 tests - joint states and trajectory, joint
  commands and tool pose, mobile base with namespace and timeout, laser scan (2, 2√2, inf), camera image (a red box in
  the center), commanding a robot and a digital twin, velocity and odometry, clock and stamps, errors, the ImportError
  without rclpy, and the emulated messages against the typestores Lyrical and Jazzy of rosbags.
  `allExudynModulesTest.py` imports rosInterface.py now (it imports without rclpy).
- Examples, replacing ROSMassPoint.py, robotics/ROSTurtle.py, robotics/ROSMobileManipulator.py and testData/ROS/
  (ROSBringupTurtle.launch, ROSControlMobileManipulator.py, ROSControlTurtleVelocity.py, ROSTurtle.stl,
  ROSbodykairos.stl): robotics/ROS2DifferentialDrive.py (room with obstacles, scan 180 rays, odometry, clock; node
  testData/ROS2/ROS2ControlDifferentialDrive.py steering by the scan), robotics/ROS2MobileManipulator.py (platform with
  UR5 and two fingers, scan, camera, tool pose; node testData/ROS2/ROS2ControlMobileManipulator.py with a mission on
  `use_sim_time`: drive, trajectory, gripper, target pose, lift), robotics/ROS2CommandRobot.py (planner and twin, the
  robot a second Exudyn process with `-robot`; static gravity compensation on both). Without windows each runs alone,
  a second node in the same process; runTestExamples skips them without rclpy (`indirectPackageNeeds`) and the nodes of
  testData/ROS2 always; checkExtras exempts rclpy and the message packages. Raytraced at start, middle and end, the
  camera images looked at.
- Real ROS 2: RoboStack Lyrical Luth (Python 3.14) in venvROS2, exudyn built by exudev into it. The three examples
  unattended with rclpy give the results of the emulation to the printed digits; in two processes
  (`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`): the differential drive driven by its node to (4.74, 1.09), `/scan` 10 Hz,
  `ros2 topic list` and `echo /odom` as expected; the mobile manipulator with its mission node on `/clock`, tool at
  the end (2.247, 1.209, 0.605), all four received topics logged; ROS2CommandRobot -robot / -planner, deviation from
  the plan 0.03 rad (the processes start at different times; 0.0035 rad in one process).
- Found, not fixed: EnableView before the first use of an inactive renderer is lost (the first `SetState`/redraw
  initializes all views and disables them), and DisableView sets `viewEnabled=true` when the renderer is inactive
  (MainSystemContainer.cpp:1002); a trackMarker camera on a body without graphics draws a blank image; the
  solver.memoryAllocations warning fires for a PreStepUserFunction that writes the offset vectors; `exudev build` from
  venvP312 labels the step venvP313 and does not install the wheel; a plain `pip wheel` in the RoboStack environment
  fails at linking (LNK1181 gdi32.lib) without the compiler setup of exudev.
- Gates: build (venvP312, cp312 wheel installed by hand; venvROS2 cp314), regeneration a no-op, `runTestSuite.py
  --parallel` 504 test models and 130 mini examples successful (P3.12), pytest test_rosInterface.py 12 passed,
  `exudev docs` ok; runTestExamples not run in full (the new examples are skipped without rclpy; run directly with
  rclpy instead).
- Merged into v2-dev (the generated pages regenerated after the merge); the main session replaced math.sin, cos, tan and
  atan2 of rosInterface.py by exudyn.cMath (test_checkPythonMath); pytest, the parallel suite (504, 130) and docs in
  venvExuP313. The findings raised as #3908 (EnableView/DisableView of an inactive renderer), #3909 (trackMarker on a
  body without graphics), #3910 (allocation warning for a PreStepUserFunction writing offsets), #3911 (exudev build
  from another environment). Open for the maintainer: gravity compensation in the interface (ROS2CommandRobot.py does
  it in the script); ROS 2 in a container for CI (would touch .github/workflows); turtlesim not tried.

<a id="rg11-20"></a>
### RG11.20 — The ROS 2 interface compensates gravity for a robot controlled through it (2026-12-05, sub-agent, #3915)

- Maintainer 2026-12-05: "gravity compensation in ROS2 interface: yes".
- `python/exudyn/robotics/rosInterface.py`: the functions that command a robot - `AddJointTrajectorySubscriber`,
  `AddJointCommandSubscriber`, `AddToolPoseSubscriber`, `AddMobileBase` and `AddJointStateSubscriber(robot=...)` - take
  `gravityCompensation=True`: the robot model of the interface adds `-KinematicChain.StaticTorques(q)` at the commanded
  coordinates (Robot.gravity, the chain of `robot.GetKinematicChain()`, created once) to `jointForceVector`. Default
  True, as the controller of a real robot (UR, KUKA, ros2_control hardware with a position interface) holds the
  commanded pose; without it the robot sags by the static torque over the P gain. One value per robot: a different
  value for a second function of the same robot is a ValueError, as is the compensation of a robot on a floating base
  (the chain assumes the base at base.HT). Written from `StartCommands` on, so that the initial accelerations of the
  solver see it (as `Robot._StartControl`, #3842). The name follows the ROS usage; `Robot.SetControl` has
  `compensation=None/'static'/'dynamic'` - a dynamic feed-forward from the trajectory segments was not added.
- Ownership of `jointForceVector`: the interface keeps what it wrote; a value found there that differs (written by the
  model before the simulation, or in its PreStepUserFunction before `SpinOnce`) becomes the joint forces of the model,
  and the compensation is added to them; a model writing after `SpinOnce` overwrites it (documented). Per step: one Get
  of `jointForceVector`, `StaticTorques` only when the commanded q changed, the Set only when the sum changed.
- Allocation warning (#3910): not caused by the compensation, but it adds about two allocations per step while the
  commanded q moves (ROS2DifferentialDrive 214950 against 184953 allocations counted, the torques there all zero, so
  nothing is written); the warning fired before in ROS2DifferentialDrive and ROS2MobileManipulator and still does,
  ROS2CommandRobot shows it in neither version.
- Examples: ROS2CommandRobot.py without its own `CompensateGravity`; ROS2MobileManipulator.py and
  ROS2DifferentialDrive.py unchanged. With the emulation, old against new interface (final ODE2 coordinates):
  ROS2CommandRobot identical (max difference 7e-41, the printed deviation 0.0035 rad), ROS2DifferentialDrive identical
  (0.0), ROS2MobileManipulator now compensated - the UR5 at its commanded coordinates (joint 4 at -1.87 instead of
  -1.856, tool z 0.607 instead of 0.605; the 0.61 of ROS2tests.md holds).
- Tests: test_rosInterface.py +2 (14 and one skipped without rosbags): a two-link arm in the vertical plane held by a
  joint trajectory at (0.3, -0.5) under gravity - with compensation 8e-11 rad from the command and `jointForceVector`
  equal to `-StaticTorques` to 1e-12, without it a sag of 0.019 rad, with a joint force of the model (2, -1) kept and
  added; the same value for all functions of a robot and the floating base refused.
- Level C, real ROS 2 (venvROS2, RoboStack Lyrical, rclpy, exudyn 1.14.120 installed there, the worktree's
  rosInterface.py loaded from the file - no install, no network): the three examples unattended. ROS2CommandRobot and
  ROS2MobileManipulator give the results of the emulation exactly; ROS2DifferentialDrive differs from the emulation in
  venvP311 by 0.015 m, with the old interface as well (old and new bitwise the same under rclpy) - the other exudyn
  binary, not the interface.
- Gates (venvP311, cp311 wheel installed by hand, #3911): build ok; `pytest python/testing` all but three passed, the three unrelated to
  the interface and of the environment (Python 3.11): test_exceptions (the traceback of the chained cause),
  test_graphicsRegression.testTheMostUsedSettings (NameError SC in the test), interfaceGenericODE2Test.py 4e-13 above
  its tolerance 5e-14; `runTestSuite.py --parallel` 503 of 504 test models (the same interfaceGenericODE2Test.py) and
  130 mini examples successful; regeneration: only robotics.rosInterface.md and examples/robotics/ROS2CommandRobot.md
  changed. To check by the main session in venvExuP313.

<a id="rg10-30"></a>
### RG10.30 — exudev build --no-conda for the running interpreter (2026-12-05, #3911)

- `commands.RunningTarget`: with `--no-conda` the commands work on the version and the environment of the interpreter
  running the driver (`TargetEnvironments`, `Build`); a `--py` of another version is refused, `env` no longer adds
  venvExuP313 then. Checked: `venvP314/python.exe tools/exudev --no-conda build` labels, builds and installs the cp314
  wheel into venvP314. test_exudev.py: testNoCondaBuildsAndInstallsForTheRunningInterpreter; README of exudev corrected
  (`build` takes `--env` since #2518).

<a id="rg6-43"></a>
### RG6.43 — EnableView and DisableView without a window (2026-12-05, #3908)

- `MainRenderer::EnableView` initializes the render states of an inactive renderer before it enables the view (the
  first use initializes all views and disables them); `DisableView` without a renderer sets `viewEnabled=false` (it
  set true). test_rendererState.py: testEnableAndDisableViewWithoutAWindow. The workaround in rosInterface.py
  (`SetState({}, viewID=0)` first) is no longer needed.

<a id="rg9-44"></a>
### RG9.44 — No allocation per step for a control in a PreStepUserFunction (2026-12-05, #3910)

- Evaluated with InfoStat per call: `SetObjectParameter` of a vector parameter allocated one Vector (`FromPython` of
  `VectorBase` converted through a temporary `VectorBase(std::vector)`), `KinematicChain.StaticTorques` 3 arrays and 3
  vectors (coordinates, frames, sums), `GetNodeOutput` one vector (the returned value); scalar parameters and
  `GetObjectParameter` none. The warning needs more than 100000 allocations and at least one per Newton step, so a
  robot control over 10000 steps triggers it.
- Done: `FromPython` copies into the existing vector (no allocation while the size stays); KinematicChain keeps the
  work memory of StaticTorques and InverseDynamics as mutable members; `exudyn.solver.solverCheckMemoryAllocations`,
  which existed but was not read, switches the check off, and the warning says so. No flag in exudyn.special: the
  solver module has the switch. Not changed: the outputs returned to Python (`GetNodeOutput`, sensors) allocate their
  value. test_kinematicTreeAllocations.py: testAControlInThePreStepUserFunctionDoesNotAllocatePerStep (UR5, offsets and
  StaticTorques per step, the counts equal for 100 and 400 steps).

<a id="rg2-13-5"></a>
### RG2.13.5 — interfaceGenericODE2Test in venvP314 (2026-12-05, #3912)

- venvP314 has numpy 2.3.4 and scipy 1.16.2 (the others numpy 2.5.5, scipy 1.18.1). Mesh, stiffness matrices, weights,
  fields and axes are identical; the coefficients of the interface fields (`np.linalg.lstsq` in CMS.py) differ by
  1.4e-14, the result by 4e-13 through the stiff clamping springs (1e4 E h). A round-off of numpy's linear algebra: the
  tolerance factor 100 of TestExamplesToleranceFactors, as for the other models of this kind.

<a id="rg15-2"></a>
### RG15.2 — The heat equation of ObjectSolidFEM, the groups thermalConduction and thermalCapacity (2026-12-05, sub-agent, #3916)

- Materials: `LawThermalConduction` (`conductivity`) and `LawThermalCapacity` (`specificHeat`), groups 5 and 6 of
  `MaterialGroup`, active if non-zero; `MainMaterial.IsGroup` asks `LawTypeName` instead of a list. The standard
  materials carry the expansion coefficient (reference 293.15 K), the conductivity and the specific heat of their
  database rows; `'thermal'` selects the three groups. So `StandardMaterial(...)` has an active thermal expansion by
  default - without temperatures on the object it does nothing; standardMaterialsTest checks the thermal values
  instead of the refusal, materialItemsTest, materialHandlesTest and test_materialParameterIDs know the new groups
  (their results unchanged).
- ObjectSolidFEM: `temperatureNodeNumber` (a `NodeGenericODE1` with one coordinate per mesh node, the node after the
  data nodes, ODE1 size = mesh nodes), `heatSource`, `convectionFaces`, `convectionCoefficients`,
  `ambientTemperatures`; `ComputeODE1RHS` gives $C^{-1}(Q - K_T T - H(T - T_a))$. Decided: the capacity lumped (HRZ,
  the lumped volumes of the mass) - the system has no ODE1 mass matrix; all mesh nodes carry temperatures (TET10 also
  its midside nodes), so that the temperatures interpolate as the displacements; conduction in the reference
  configuration; the convection matrix on the reference faces; `temperature` must be empty with the node.
  `CreateSolidFEM(initialTemperature=...)` adds the node (a scalar or one value per FEM node);
  `CreateSolidTetrahedraFromFEM` refuses such a mesh (a single element takes no temperature node).
- Jacobians, analytic and sparse: `CObject::AppendJacobianODE1RHS` (heat equation by the temperatures, triplets in
  the system indices, used by `CSystem::JacobianODE1RHS`) and `AppendJacobianODE2_ODE1` (forces by the temperatures,
  serial and per task, from `ElementForces(..., jacobianT)` with $\partial\Sm/\partial\vartheta$ of each law); the
  dense per-object path would have formed blocks of mesh size. `PreComputeItemLists` refused objects with tasks and
  ODE1 dependencies; it accepts them now if they give `ODE2_ODE1_function`. Constant stiffness (#3857) is off with
  a temperature node and thermal expansion.
- Measured (solidHeatEquationTest.py, 0.3-0.5 s): a cosine mode of an insulated bar (k = 100, rho c = 1e4, 5 s)
  amplitude error 1.5e-3 TET4 (16 elements along) and 2.5e-3 TET10 (8), max nodal error 0.9 and 2 percent - the
  lumped capacity lets a field vary across the one-element cross-section; the amplitude converges with h^2 for TET4,
  the nodal error only with the cross-section mesh. Uniform heat source 6e-13; steady state with convection at both
  ends (SolveStatic, `constrainODE1Coordinates=False`) 3e-12 against the linear profile, the expansion of the bar by
  it to 6e-16; the Jacobians ODE2-ODE1 and ODE1-ODE1 against system-wide numerical differentiation 4e-8 to 6e-8
  (TET4, TET10 nonlinear and linear, deformed, with convection and source); 4 threads against 1 thread 2e-16.
- Not done (design/materials.md section 1): thermoelastic heating and plastic dissipation, ObjectSolidTetrahedron
  with a temperature node, a temperature node shared by several meshes, radiation, prescribed surface temperature,
  heat flux loads, the consistent capacity, the cost of `AppendJacobianODE2_ODE1` (element forces evaluated again)
  and the serial ODE1 right-hand side; the coupled subsystems of RG5.10.
- Found, not fixed: the static solver warns "system contains ODE1 equations, which is untested" for the steady state;
  `exudev build` from venvP312 still labels the step venvP313 and does not install (#3911).
- Gates: build clean (venvP312, wheel installed by hand); regenerate.py twice, the second a no-op; `runTestSuite.py
  --parallel` 505 test models and 130 mini examples successful, no existing result changed (P3.12); pytest
  python/testing passed (parameterConversionReference.txt recorded for the five new parameters).

<a id="rg15-2-1"></a>
### RG15.2.1 — SolveStatic with ODE1 coordinates (2026-12-05, #3917)

- Found: with `constrainODE1Coordinates=True`, the default, `CSolverStatic::ComputeNewtonResidual` set the residual of
  the ODE1 rows to y - y0 and then called `ComputeSystemODE1RHS`, which zeroes its vector and writes the right-hand
  side; with the unit Jacobian of these rows the Newton iteration failed for ODE1 equations with a right-hand side
  (a probe with ObjectGenericODE1: "reduction of step size reached minimum step size"). Only models whose ODE1
  right-hand side vanishes at the start passed.
- Done: the constrained rows are y - y0; `False` solves the steady state, as for the heat equation of RG15.2. The
  warning `solver.staticSolverODE1` removed (CSolverBase), the description of the setting says both modes and that
  the steady state needs ODE1 equations that depend on their coordinates; diagnosticsBaseline.json without the event.
  staticSolverODE1Test.py: ObjectGenericODE1 ydot = A y + f next to a spring with a load, both modes exact.

<a id="rg15-3-1"></a>
### RG15.3.1, RG15.3.2 — noStaticModes; fem.interfaces saved and loaded (2026-12-05, #3913, #3914)

- `ComputeHurtyCraigBamptonModes(computationMode=noStaticModes)` compared with the non-existent `onlyEigenModes`; it
  now uses the eigen modes of Kii, Mii that the function computes anyway (the boundary fixed) and refuses
  nEigenModes <= 0 (the old check refused nEigenModes != 0).
- `FEMinterface` has `interfaces` from its constructor, in `GetDictionary`, `SetWithDictionary` (a list, optional as
  `metaData`, so the files of older versions load without a warning) and therefore in SaveToFile/LoadFromFile.
- hurtyCraigBamptonModesTest.py: noStaticModes against `scipy.linalg.eigh` of Kii, Mii (rtol 1e-10), the boundary rows
  zero, nEigenModes=0 refused; FlexibleIE with 'stretch' saved and loaded in NPZ, PKL and HDF5, the interfaces and
  modes the same bits; a dictionary without interfaces.

<a id="rg2-13-3"></a>
### RG2.13.3 — objectFFRFreducedOrderTest under the fast module (2026-12-05, #3808)

- The rotor of the test has nearly double eigenvalues (104.38/104.62 Hz, 284.03/284.17 Hz). `eigsh` (ARPACK, shift
  and invert) starts from a random vector: six runs gave modes up to 1e-10 apart, once 0.57 (another basis of a pair),
  the projector on the span within 2.5e-13. The logs of the fast module show errors of the test from 3.8e-16 to
  3.7e-15 against the tolerance 5e-14; the one failure was most likely such a draw.
- Done: `advancedUtilities._ArpackStartVector(n)`, a fixed uniform vector (numpy default_rng(0)), as `v0` of every
  `eigsh`/`eigs` of exudyn.FEM (ComputeEigenmodes, ComputeHurtyCraigBamptonModes, the Campbell diagram) and of
  `ComputeODE2Eigenvalues`; with it the modes are the same bits in every run, objectFFRFreducedOrderTest gives
  0.005355233268059161 each time (error 3.9e-16).
- Also: venvP314 upgraded to numpy 2.5.5 and scipy 1.18.1 from pip (`pip check` clean, ngsolve 6.2.2608 imports);
  interfaceGenericODE2Test there gives the reference exactly; its tolerance factor stays for other numpy versions.

<a id="rg6-44-cause"></a>
### RG6.44 — the cause of #3909 (2026-12-05)

- Reproduced with the camera test of test_rosInterface: without graphics on the camera body the image is one colour
  (the body colour or black, not the background); switching off `bodies.show` gives the background. The body is not
  without graphics: `mbs.CreateRigidBody` with an empty `graphicsDataList` draws the box of its inertia
  (`inertia.GetGraphics`), and the camera at the marker is inside it. Ruled out: the scene size and the tracking -
  extra geometry around the camera, the render state and the tracked position are the same in both cases. Proposed in
  the plan step.

<a id="rg6-44"></a>
### RG6.44 — the camera inside the graphics of its own body (2026-12-05, #3909)

- The near plane the step proposed exists: `camera.nearFarPlaneOffset = [near, far, 1]` sets zNear and zFar of
  `ComputePerspectiveFrustum`, which the raytracer uses for the rays from the eye (`ComputePixelColor`, minDistanceZ)
  as OpenGL does. The probe of #3909 with the camera in the box of 0.2 of its inertia: the automatic near plane
  (0.004 for a scene of 4.4) gives one colour, [0.15, 100, 1] the red wall in front and the background. No new setting.
- Done: `ROSInterface.AddCameraPublisher(..., nearDistance=None)` sets `nearFarPlaneOffset` to [nearDistance,
  10 maxSceneSize, 1]; its docstring and the description of `camera.trackMarker` say that the graphics around a
  camera-centric view at the marker hide it, also the inertia box of `CreateRigidBody` without graphicsDataList.
  testCameraInsideItsBody (test_rosInterface.py): one colour without, the red box in the middle with nearDistance=0.15.
- RG6.44 stays OPEN: it is the only open step of group RG6, which closes with its cleanup review.

<a id="rg13-17-1"></a>
### RG13.17.1 — bifurcation diagrams by simulation (2026-12-05, #3918)

- `exudyn.nonlinearDynamics.BifurcationDiagram(mbs, SetParameter, values, sensorNumber, tTransient, tRecord,
  stepSize, ...)`: per value SetParameter, a simulation over transient and record (SolveDynamic with
  updateInitialValues, the time settings set back), the section from the stored sensor data - stroboscopic at the
  multiples of sectionPeriod in absolute time (the step made a divisor of the period, np.interp on the steps), the
  upward crossings of crossingComponent (linear interpolation), or the local maxima (refined by a parabola).
  carryState continues from the end state and time; otherwise each value from the initial values at t=0, which are
  set back at the end. Parallel: ParameterVariation with a function that builds the model and calls it with one value
  (docstring), as the decision for the module in Python left it.
- bifurcationDiagramTest.py: the Duffing oscillator in the double well (delta 0.3, omega 1.2), RK44 with T/60:
  1, 2, 4, 5 distinct points at F = 0.2, 0.28, 0.29, 0.37 and 31 of 32 at 0.5, as Guckenheimer and Holmes; maxima and
  the zero crossings of the velocity of the period-2 motion; carryState over 0.2, 0.28, 0.29. Result: failed checks,
  as the chaotic points are not the same bits on every platform. 0.25 s per five values.

<a id="rg13-17-2"></a>
### RG13.17.2 — the largest Lyapunov exponent and the 0-1 test for chaos (2026-12-05, #3918)

- `exudyn.nonlinearDynamics.LargestLyapunovExponent(CreateModel, tEnd, interval, stepSize, ...)`: Benettin with the
  model built twice by CreateModel, two MainSystems of one SystemContainer (maintainer's decision); the state
  [ODE2, ODE2_t, ODE1], a fixed random start direction (default_rng(0)), weights per coordinate; returns the exponent
  and the running estimates. The neighbour of a constrained model violates the constraints by the order of delta0:
  `generalizedAlpha.checkInitialConstraints` is switched off during the run and set back (otherwise a warning in every
  interval). Default solver RK44 (no numerical damping); the constrained double pendulum needs GeneralizedAlpha with a
  spectral radius below 1 - with 1 it failed from phi0 = 2.5 (minimum step size).
- `exudyn.signalProcessing.ZeroOneTestForChaos(signal, numberOfC=100, seed=0)`: Gottwald and Melbourne 2009, the
  modified mean square displacement and the correlation method; oversampling makes a chaotic signal look regular
  (Lorenz sampled every 0.05 s: K 0.81, every 0.1 s and more: 0.997), said in the docstring.
- lyapunovExponentTest.py: Lorenz to t=210, 0.8947 (0.8978 to t=510, 0.913 with half the step; literature 0.906);
  a damped oscillator -0.9989 against -d/(2m) = -1 with the positions weighted by the natural frequency (-0.92
  without, the norm oscillating within a period); the double pendulum of two mass points on distance constraints
  -0.0008 at phi0 = 0.1 and 1.31 at 2.5; K 0.997 for Lorenz, 0.013 for the pendulum at small swings. Failed checks as
  the result. 1.9 s.
- Follow-up (maintainer: why not LobattoIIIA or GGL?): the neighbour of a constrained model now starts on the
  constraints - the position direction projected into the null space of the constraint Jacobian, the velocities
  corrected at the new positions so that the velocity-level constraints have the values of the reference (Jacobians
  from MainSolverStatic.ComputeJacobianAE); `checkInitialConstraints` is no longer touched. The run switches
  `automaticStepSize` off: with the automatic step size of LobattoIIIA4 and Radau5 the two trajectories took different
  steps, and the difference of their errors (about the tolerance) swamped delta0 - 0.12 instead of 0 at small swings.
  Now the double pendulum at phi0 = 0.1 gives 0.0029 with GeneralizedAlpha 0.9, TrapezoidalIndex2, TrapezoidalGGL,
  LobattoIIIA4, LobattoIIIC4GGL and Radau5 alike (t = 100, the 1/t decay of a regular motion); from phi0 = 2.5 1.25 to
  1.52 (chaotic, finite time). GeneralizedAlpha with spectral radius 1 and TrapezoidalIndex2 still fail from 2.5
  (minimum step size, constraint drift). The test takes TrapezoidalGGL: 0.0029 and 1.52.

<a id="rg13-17-3"></a>
### RG13.17.3 — continuation of equilibria by pseudo arc length (2026-12-05, #3918)

- `exudyn.nonlinearDynamics.ContinuationOfEquilibria(mbs, SetParameter, parameterStart, parameterEnd, stepSize, ...)`:
  the unknowns [ODE2, ODE1, AE] and the parameter; residual and Jacobian from `MainSolverStatic.ComputeNewtonResidual`
  and `ComputeNewtonJacobian` with `useLoadFactor=False` (the parameter is the load), `stabilizerODE2term=0` and
  `linearSolver.scaleConstraints=False` - with the scaling the AE rows of the Jacobian are scaled and the residual is
  not, which the bordered system cannot take; all set back. dR/dp by a central difference. Arc length in units of the
  parameter, ds^2 = dp^2 + |dq|^2/coordinateScale^2 (the multipliers not in it); default coordinateScale |dq/dp| at
  the start. Step size by the Newton iterations (4 as the aim), halved on failure.
- Stability: the negative eigenvalues of the ODE2 block of the Jacobian in the null space of C_q (SVD), dense. A
  change of the count is a limit point if dp/ds changes sign, else a branch point; both refined on the branch by the
  Illinois regula falsi on the arc length from the point before (the corrector of a step), on dp/ds or on the
  eigenvalue that passes zero. The first version interpolated with cubic Hermite polynomials between the points: 2e-4
  off at the truss with the default steps; refined: 1e-14.
- continuationEquilibriaTest.py: the von Mises truss (a = 1, h = 0.2, k = 1e4) - F(w) against 2k(L0/L - 1)u to 1e-12
  over 30 points through both limit points, +-30.1914740 at L^3 = L0 a^2 to 1e-13, one unstable direction between
  them; the clamped ANCF column (8 elements, three coordinate constraints, so the AE path is used): one branch point
  at 2.46802 against the Euler load 2.46740; with a transverse load 1e-3 P no special point, all stable, the end
  rotated by 2.17 rad at 2 Pcr, against the elastica (P/Pcr = (2K(k)/pi)^2, K by the AGM) to 9e-4 where the rotation
  exceeds 1 rad. 0.45 s.
- Found: with the imperfection 1e-4 and the automatic coordinateScale (|dq/dp| at the start is the small axial
  compression), the first steps jump from the stable path near Pcr to the unstable trivial branch; the special point
  then falls back to the linear interpolation. The test gives coordinateScale = 0.1; the docstring says what it means.
  The branch from a branch point is not followed (an imperfection is the way).

<a id="rg13-17-6"></a>
### RG13.17.6 — a realistic example of the nonlinear analysis (2026-12-05, #3918)

- The friction oscillator on a belt (the second proposal of the design; the rotor with clearance needs shooting and
  harmonic balance): m = k = 1, the force 0.5 cos(Omega t), the belt at 0.2; LuGre (sigma0 = 100, sigma1 = 5,
  Fc = 0.5, Fs = 1, vs = 0.1) - the bristle state makes the model an ObjectGenericODE1 [x, v, z]; the right-hand side
  a symbolic user function with Omega a named variable (`esym.Real('Omega', ..., scope=mbs)`,
  `mbs.symbolicVariables.Set`): 150 periods with 1300 steps in 0.3 s.
- The parameters were searched with the tools: F0 = 1 gave exponents of +2 that changed with the step size (the block
  in resonance drifting, x to -25), not chaos; F0 = 0.5, vb = 0.2 gives chaos at Omega 0.9 to 1.3 with exponents 0.03
  to 0.07 for T/1000, T/2000, T/4000 alike and K 0.99; period 2 at 1.4 (-0.19), small-amplitude regular motion at
  1.5 to 2.1 (exponents about 0), period 1 above 2.2. sigma0 = 1000 needs steps below 1e-3 for RK44.
- Examples/frictionBeltChaos.py: the stroboscopic section at 81 frequencies, the exponents at 17, the 0-1 test at 1.1
  (0.996) and 1.4 (-0.045), one figure with both (looked at); 28 s. frictionBeltChaosTest.py: Omega 2.3, 1.4, 1.1 -
  1 and 2 distinct points and 273 of 300, K -0.04, -0.05, 0.996, exponents -0.10, -0.19, 0.068; failed checks as the
  result; 3.6 s.

<a id="rg13-17-4"></a>
### RG13.17.4 — periodic solutions by shooting, Floquet multipliers, their continuation (2026-12-06, #3918)

- `exudyn.nonlinearDynamics.PeriodicSolution(mbs, period, numberOfSteps=200, autonomous=False, phaseComponent=None,
  ...)`: the unknowns x0 = [ODE2, ODE2_t, ODE1] at t = 0, Newton on Phi_T(x0) - x0 with Phi_T the simulation of
  numberOfSteps constant steps (automaticStepSize off, so that Phi_T is a smooth map and the multipliers belong to the
  discrete map); autonomous: T an unknown, the component phaseComponent held at its initial value (default the first
  velocity). Monodromy matrix by central differences (h = 1e-6 max(1, |x_i|)): forward differences gave the small
  multiplier of van der Pol (8.6e-4) 4e-4 off, central 1e-9. The sensors are recorded at every step during the runs
  (`solution.sensors.writePeriod` = 0, set back), the data over the period is returned.
- `ContinuationOfPeriodicSolutions(mbs, SetParameter, parameterStart, parameterEnd, stepSize, period, ...)`: period a
  number, a function of the parameter (the excitation frequency) or the initial guess. The arc length of RG13.17.3 is
  now one `_ArcLength` for a `_StaticSystem` and a `_ShootingSystem` (InitialGuess, metric, Residual, Jacobian,
  Stability, SpecialType, PointAccepted); stability: the count of the multipliers outside the unit circle (the one at
  1 of an autonomous system removed), indicator 1 - |mu|; a change is 'limit' where dp/ds turns, otherwise classified
  by the angle of the multiplier on the circle: 'branch' (+1), 'periodDoubling' (-1), 'NeimarkSacker'.
- Models with algebraic equations are refused with a message: the perturbed states of the finite differences leave
  the constraints; shooting with constraints would perturb in the null space as the Lyapunov neighbour does, and
  needs a consistent correction of x0 in Newton.
- periodicSolutionsTest.py (all as ObjectGenericODE1 with a symbolic right-hand side): van der Pol mu = 1, 1000 steps -
  T = 6.66328686106 against 6.66328685932, x max 2.0086198608, the second multiplier 8.59696e-4 against the exp of the
  periodic trapezoidal integral of mu (1 - x^2), 5 iterations; over mu 1 to 2 the period rises, all stable. Duffing
  (zeta = 0.05, F = 0.1, beta = 1) over Omega 0.5 to 2: 53 points, folds at 1.2287 and 1.1580 with |mu - 1| < 1e-9,
  one unstable direction between them, the product of the multipliers against exp(-2 zeta T) to 2e-7 (RK44 with 200
  steps); beta = 0 against the analytic x0 to 2e-7. Mathieu (zeta = 0.05, Omega = 2): x = 0 gets unstable by period
  doubling at epsilon = 0.2001 (first order 4 zeta), |mu + 1| 5e-14. 1.5 s.

<a id="rg13-17-7"></a>
### RG13.17.7 — Hopf points and the first Lyapunov coefficient from the symbolic system (2026-12-06, #3918)

- Redefined with the maintainer: the first derivatives of the symbolic system are no gain here (the static Jacobian is
  exact, the monodromy matrix by central differences 1e-9); used where finite differences fail, the third
  derivatives. Branch switching, two-parameter continuation of folds and Hopf points, the Lyapunov spectrum: later,
  in the design note.
- `ContinuationOfEquilibria(..., dynamicStability=False, lyapunovCoefficient=True)`: with dynamicStability the
  eigenvalues of [0 I; -M^-1 K, -M^-1 D] (M by ComputeMassMatrix, D by ComputeJacobianODE2RHS(0, -1, 0), K the static
  Jacobian; projected into the null space of C_q), the count of Re > 0, the indicator -Re sorted; a count change by a
  complex pair is 'hopf' with 'frequency', 'eigenvalueSlope' (central difference along the branch at +-1e-3 of the
  step), 'firstLyapunovCoefficient', 'cycleAmplitude' 2|q_i| sqrt(|sigma/(l1 omega)|) and 'cycleSide'. Set now zeroes
  the velocities (the equilibrium at rest). SpecialType returns (type, info), with a Nearby(sign) of the corrector.
- `FirstLyapunovCoefficient(mbs, coordinates=None)`: SymbolicSystem(mbs, composeSystem=False).Equations with
  q, q_t = x0 + s0 U0 + s1 U1 + s2 U2 (s named Reals, U named Vectors of a local VariableSet), the third derivative
  by three esym.Jacobian by s, one esym.Function per order with the variables of mbs.symbolicVariables as inputs;
  complex directions by their real and imaginary parts (8 evaluations for C(q, q, conj q)); Kuznetsov's eq. 3.20 with
  |q| = 1, <p, q> = 1. Refused: constraints, ODE1 coordinates, a mass matrix depending on q.
- SymbolicSystem called the recordings of the user functions with mbs = None, so a function reading
  mbs.symbolicVariables raised an AttributeError; `_Caller(format, mbs)` passes the system's mbs. The composed system
  (composeSystem=True) still refuses such variables, as they are no inputs of its esym.Function: #3919.
- hopfBifurcationTest.py: x_tt - (mu + beta x^2 - x^4) x_t + x = 0 over mu: one Hopf point at 1e-7 (the numerical
  damping matrix), frequency 1, slope 0.5, l1 = beta/4 to 1e-15 for beta = -1 and 1, cycleAmplitude 2, the side;
  the cycle at |mu| = 1e-3 by shooting against the prediction to 0.1%. A block on a belt (m = k = 1, c = 1) with
  F(v) = 0.5 + 0.5 exp(-(v/0.1)^2) + 0.1 v: Hopf points at the belt speeds 0.011137 and 0.164462 where c + F' = 0, to
  1e-7; l1 there -81.8 (supercritical) and 66.3 (subcritical), against -F'''/8 to 1e-4 at the points found and to
  1e-15 at the analytic points (the strongly curved friction curve: 1e-7 in the speed changes l1 by 1e-4); the cycles
  1e-5 beyond the points against shooting to 1.3% and 0.5%. 0.8 s.

<a id="rg13-17-5"></a>
### RG13.17.5 — periodic solutions and frequency responses by harmonic balance (2026-12-06, #3918)

- `HarmonicBalance(mbs, frequency, numberOfHarmonics=5, numberOfSamples=None, autonomous=False, phaseCoordinate=0,
  ...)` and `ContinuationOfHarmonicBalance(mbs, SetParameter, ..., frequency, ...)`: the unknowns Y ((2H+1) x
  (nODE2 + nAE), rows a0, a1, b1, ...), the Lagrange multipliers expanded like the coordinates. At N = 4H + 1 samples
  (no aliasing for cubic terms) the state, the time t = theta/omega (SetTime) and the residual of MainSolverStatic
  (-f + C_q^T lambda and the constraints) plus M a; projected by Gamma^T/N. Jacobian sum_j Gamma_j^T (Jq_j Gamma_j +
  omega Jv_j Gamma'_j + omega^2 M_j Gamma''_j) by einsum; Jq the static Newton Jacobian, Jv by
  ComputeJacobianODE2RHS(0, -1, 0) and ComputeJacobianAE(0, 1, 0) (velocity constraints); dM/dq left out; d/domega
  and d/dp by central differences. Checked against finite differences of the residual to 8e-8.
- The static Jacobian lacks d(C_q^T lambda)/dq unless numericalDifferentiation.constraintReactionDerivative: set
  for harmonic balance and now also for ContinuationOfEquilibria (one `_StaticSettings`), whose stability with
  nonlinear constraints missed the geometric stiffness of the multipliers.
- Initial guess: a0 by Newton on the static residual at t = 0, else the initial values; for autonomous a1 the initial
  coordinates minus a0. `_Newton` takes the least-squares step where the Jacobian is singular: the pendulum hanging
  without tension has no stiffness in x, singular for the static Newton and for the a0 of harmonic balance.
- Stability: the multipliers by `_ShootingSystem` from [q(0), q_t(0)] of the series, over one period with
  numberOfSteps; not for constraints (shooting refuses them), then `_ArcLength` finds the limit points by the turn of
  the parameter alone (new: without stability the sign change of dp/ds).
- harmonicBalanceTest.py: the linear oscillator with H = 1 to 1e-15; Duffing (zeta = 0.05, F = 0.1) H = 5, 48 points,
  folds 1.2287354907 and 1.1579517117 against shooting 5e-10, the even harmonics 0, the fifth 1.7e-4, the counts
  0/1/0; x(0) at Omega = 1 with H = 7 against shooting 4e-10. The pendulum (mass point on a distance constraint, damper
  0.1, force 0.2 cos(Omega t)) with H = 9 against shooting on phi_tt + 0.1 phi_t + sin(phi) = 0.2 cos(phi)
  cos(Omega t): the position at t = 0 to 1e-9 at Omega = 0.6, the folds of the softening response 0.877053 and
  0.833887 to 3e-8. van der Pol autonomous: the period error 9.5e-5, 9.5e-9 and 1e-14 with 5, 10, 20 harmonics. 4.7 s.
- Not done: the backbone curve (a conservative family is parametrized by its amplitude, not by a parameter),
  rotating coordinates, the solution file of the design.

<a id="rg13-18-2"></a>
### RG13.18.2 — The design note of exudyn.analysis, decided (2026-12-07, #3920)

- analysisMethods.md written 2026-12-06, checked against 1.14.155 after the kinematic solver, decided by the
  maintainer 2026-12-07 (its section 10): `Compute...` names, results as dicts with fixed keys, frequencies in Hz
  with the unit in the name (`frequenciesHz`, `eigenFrequenciesHz`), inputs and outputs as dicts with a bare number
  as shortcut, `ComputeLinearStateSpace` in `analysis.linear` (not on `mbs`), `ComputeFrequencyResponse` on the state
  space only, the modal tools in `analysis.modal`, `analysis.rotordynamics` and `analysis.comfort`,
  `RoadPSD_ISO8608` not planned, RG13.18.5 in the order of decision 11.
- Also decided: no `mbs.compute` substructure, the `mbs.Compute...` functions stay, and a new function on `mbs` is
  discussed first; methods for larger systems (more than about 100 coordinates) require scipy right away, the
  modules that need it are imported lazily by `exudyn.analysis`; the dense path is the default for small systems
  and the path of the tests, as its results repeat. Open: where the Campbell diagram of a `FEMmodel` lives (proposed:
  `analysis.rotordynamics`, called by the `FEMmodel` method).

<a id="rg13-18-1"></a>
### RG13.18.1 — exudyn.nonlinearDynamics renamed to exudyn.analysis.nonlinear (2026-12-06, #3920)

- `git mv` to python/exudyn/analysis/nonlinear.py; analysis/__init__.py imports the module and re-exports its
  `__all__` (`from exudyn.analysis import HarmonicBalance`), not checked by checkAll.py like the other package
  initializations; `exudyn.analysis` added to the packages of setup.py (find_namespace_packages lists them).
- The diagnostics events of the module are `analysis.continuation` and `analysis.lyapunovCoefficient`.
- The seven test models and frictionBeltChaos.py import from `exudyn.analysis`; their results are unchanged.
- The generated page nonlinearDynamics.md is replaced by analysis.nonlinear.md (removed by hand: the generator does not
  delete pages of files that left its list).
- #3918: title and release notes name exudyn.analysis (`exudev issue modify --force`, unreleased); its description,
  the closed plan steps and the log entries of RG13.17 keep the old name.

<a id="rg13-13-1"></a>
### RG13.13.1 — the kinematic solver: KinematicSolverSettings, CSolverKinematic, MainSolverKinematic (2026-12-06, #1821)

- `simulationSettings.kinematicSolver` (KinematicSolverSettings, after staticSolver): newton, discontinuous, startTime,
  endTime, numberOfSteps, computeAccelerations, differenceTimeStep (1e-3), verboseMode, verboseModeFile,
  stepInformation. The generator needed the class in ClassHasGetSetDictionary and simulationSettingsClasses of
  tools/generators/structureModel.py; parameterConversionReference.txt re-recorded (+14 lines).
- `CSolverKinematic : CSolverStatic`, `exudyn.MainSolverKinematic` (structureDefsSolvers.py, from MainSolverStatic
  without the geometric load steps). SetSettings maps kinematicSolver onto staticSolver of a member copy of the
  settings in every overridden entry point; IsStaticSolver stays true. CSolverBase gets StoresStateDerivatives()
  (default !IsStaticSolver()), which replaces the six `!isStatic` conditions of the solution file export.
- Per time point (FinishStep): the Jacobian at the converged state with constraintReactionDerivative switched on,
  factorized with the scaling of the algebraic equations; velocities J xDot = -d/ds R(x + s xDot, t + s) and
  accelerations J xDDot = -d2/ds2 R(x + s xDot + s^2/2 xDDot, t + s), each from zero with two iterations, by
  differences of fourth order with h = differenceTimeStep; the multipliers by one Newton correction with the
  residual at the velocities plus M qDDot, only on the rows of constraint equations (not the data rows of
  ObjectJointCurve), Delta q discarded. Predictor q += h qDot + h^2/2 qDDot for the next time point. The first
  time point (startTime) is solved as well.
- Decision 2 measured: residualMode 0 leaves 6e-11 in the positions of the pure kinematic model, mode 1 1e-16; mode 1
  is the default by memberDefaults, with adaptInitialResidual False (found in RG13.13.2: beyond a dead point the
  prediction of 1e24 became the reference residual and the Newton accepted a violated constraint).
- Probe 1 (mass point on a rod, x = 0.5 sin t): positions 1e-16, velocities 1e-13, accelerations 5e-10; the rod
  multiplier is the tension, the drive multiplier -F. Flexible probe (driven x1, x2 on a cubic spring with damper):
  v2 9e-13, a2 2e-10, the kineto-static drive force m1 a1 + k1 (x1 - x2) + k1 (m2 a2 + d v2)/Kt to 1.4e-7. Slider-crank
  in 3D (Euler parameters dense, Rxyz sparse): positions 1e-16, 2 Newton iterations per time point. A free coordinate
  makes the Newton Jacobian singular at the first time point.
- The velocity with a numerical Jacobian was 2.7e-8 with one solve: the second iteration along the path gives 9e-13.

<a id="rg13-13-2"></a>
### RG13.13.2 — mbs.SolveKinematic, tests and the section in solver.md (2026-12-06, #1821)

- `mbs.SolveKinematic(simulationSettings, outputs, checkDegreeOfFreedom, updateInitialValues, storeSolver, showHints,
  showCausingItems, autoAssemble) -> dict` in solver.py: the degree of freedom checked first (redundant constraints
  raise ModelError with their number), the user's PostStepUserFunction wrapped and restored, the outputs (sensor
  numbers, or dicts with sensor | marker + variableType, components, name) collected per time point into
  `outputs` with `outputNames` (`.x/.y/.z` for 3 components, else `.k`); a failure gets a note with the degree of
  freedom. GetPostStepUserFunction returns a dict {'function', 'type'}: the wrapper calls its function and restores
  the dict; a non-Python post-step function is refused.
- CSolverKinematic::InitializeSolver refuses constraints with UsesVelocityLevel() (ModelError naming the object).
- Tests kinematicSolverMassPointTest (22 checks), kinematicSolverSliderCrankTest (16), kinematicSolverCompliantTest
  (11), kinematicSolverRefusalsTest (7), all with graphics and the SolutionViewer when run directly; references 0
  (failed checks). The dead point x = 0.5 + t stops after t = 0.5 with "reduction of step size reached minimum step
  size" (the message of the static machinery).
- docs/manual/solver.md: section Kinematic solver (sec-solver-kinematic), with the four parts, the difference step,
  inverse dynamics, flexible components, what it refuses, the outputs; revisions.md entry.

<a id="rg13-14-1"></a>
### RG13.14.1 — inverse dynamics of collocated drives (2026-12-06, #1822)

- No code: the drive forces are the multipliers of step 4 of the kinematic solver. The sign: a sensor of a constraint
  measures the force on its first marker; with the markers [ground, driven] the force on the driven coordinate or
  body is minus the sensor (Force of a CoordinateConstraint, TorqueLocal of a GenericJoint in the frame of the ground
  marker); documented in the section Kinematic solver of solver.md.
- kinematicSolverRobotTest.py (new): the Puma 560 by CreateRedundantCoordinateMBS (PDcontrol 0), six
  CoordinateConstraints on jointCoordinateMarkerList with sine motions; the joint torques (up to 40 Nm) against
  Robot.InverseDynamics to 2.9e-9, the joint coordinates to 1.4e-15.
- kinematicSolverSliderCrankTest.py: the crank torque on 720 time points; applied by linear interpolation as
  LoadTorqueVector to the crank, whose drive leaves the rotation about z free, generalized-alpha with spectral radius
  1 and 720 steps from the state of the kinematic solver at t = 0: the slider follows the closed form to 2.4e-6 over
  one turn. Found: the sensors write at the first time point after each multiple of writePeriod (0.01 s), so with a
  step of 2.9 ms the torque came every fourth point and the error was 6.6e-5 independent of the step of the forward
  simulation; writePeriod 0 writes every point (noted in solver.md).
- Raytraced images of the five test models at the start, a third and the end (scratchpad, by a driver that replaces
  SolutionViewer): the slider on the axis with the crank at 120 deg, the mass point on its rod, the robot, the driven
  and the spring-held mass.

<a id="rg13-13-5"></a>
### RG13.13.5 — two examples of the kinematic solver with scopes and sliders (2026-12-07, #3921)

- #3921 raised as the follow-up of the resolved #1821 for this sub-step.
- kinematicSolverRigidMechanism.py: a planar crank-rocker four-bar (a, b, c, d = 0.15, 0.5, 0.35, 0.45) of
  ObjectRigidBody2D bodies with RevoluteJoint2D and gravity, the crank rotation prescribed by a CoordinateConstraint
  whose angle is integrated piecewise from the speed slider (no jump when the speed changes); sliders crank speed,
  coupler mass, torsional spring at the rocker; scopes rocker omega and alpha, drive torque (a SensorUserFunction of
  minus the drive force), coupler curve y over x, also as position trace. 2 Newton iterations per time point.
- kinematicSolverFlexibleMechanism.py: a planar slider-crank, r = 0.2, the rod 8 ANCFCable2D elements of 0.8 m (EI 2,
  massPerLength 1) under gravity, a spring pushing the slider towards the crank (compressing the rod); sliders crank
  speed, EI of all elements, spring stiffness; scopes slider x against the closed form of a rigid rod, drive torque,
  deflection of the middle node from the chord (-0.06 to -0.11 m). 2.9 Newton iterations per time point.
- Real time with the window: a PostStepUserFunction sleeps until the wall clock reaches t (the static machinery has
  no realtime setting); without a window (the test of the examples) 3 s and the slider functions called by SetState.
- Raytraced images (scratchpad) with the scopes: the four-bar closed at its pins, the coupler point on its trace;
  the rod pinned to crank and slider (positions checked to coincide), sagging, the slider on its guide. A first run of
  the image driver without EXUDYN_SUPPRESS_UI_WINDOW_OPEN opened the render window of the rigid example for a few
  minutes before it was stopped.

<a id="rg13-13-3"></a>
### RG13.13.3 — marker accelerations (2026-12-07, #3922)

- `CMarker::GetAcceleration`: Acceleration and AngularAcceleration of a marker. First design (J qDDot + (dv/dq) qDot
  from GetVelocity_q for all) was 1e-9 to 1.5e-8 off central differences of the velocities on random states, while
  the outputs of the rigid body and its node were 1e-11: GetVelocity_q of rigid body nodes is a forward difference. So
  the body output at the local position (body markers) or the node output (node markers) is taken where it exists, the
  Jacobian form only for the rest (ground, NodeRigid on a rotation-vector node, MarkerKinematicTreeRigid; current
  configuration only).
- Declaring the types statically for all position/orientation markers failed test_itemOutputVariables (declared but
  not readable for markers on super elements and on bodies without the outputs) and the suite: the types now come
  from `CMarker::GetOutputVariableTypes(cSystemData)`, used by Inspect and the SensorMarker check; the static
  GetOutputVariableTypes() is unchanged.
- markerAccelerationTest.py: a free spinning rigid body (EP, Rxyz, rotation vector) with MarkerBodyRigid and
  MarkerNodeRigid against body outputs (exact; the sensor equals GetMarkerOutput); a 2D crank in the kinematic
  solver against a_c + alpha x r - omega^2 r to 2.5e-10; the ground 0; a kinematic tree marker against central
  differences to 1e-9; refused in the visualization configuration. inspectTest.py 49 -> 50 (the marker lists
  Acceleration).
- SensorMarker description and GetMarkerOutput docstring list the accelerations; solver.md names the Acceleration
  of a point as an output of SolveKinematic.

<a id="rg13-14-2"></a>
### RG13.14.2 — actuator loads of non-collocated actuators (2026-12-07, #1822)

- `mbs.ComputeActuatorLoads(actuators, servoConstraints)` and `SolveKinematic(..., actuators, servoConstraints)`
  (solver.py, class `_ActuatorLoads`): M q_tt + C_s,q^T lambda_s = f + B u by lstsq at the current state; f with the
  actuator loads at zero, a column of B the change of ComputeODE2RHS with one load at its vector (n_act + 1 RHS
  evaluations), C_s,q the AE Jacobian without the rows of the servo constraints. Sign probe: with all constraints
  structural, the multipliers equal those of the kinematic solver (10.65268 for a pendulum rod).
- A MainSolverStatic for M, f, C_q: InitializeSolver copies the initial state to the current one, so the current state,
  time and accelerations are saved and restored around it; initialized once per SolveKinematic, before the run. Its
  settings write no files and no sensors: a solver initialized with `storeInternal` clears the stored solution (found
  when the refusal check of the test ran the degree-of-freedom check with the settings of the run; the argument check
  is now before it). The actuator loads are evaluated before the post-step function of the user and before the sensors
  are written, so `mbs.sys['actuatorLoads']` serves SensorUserFunctions and graphics user functions.
- The planned overhead crane is not a case of N1: with the load position prescribed and the trolley force as the only
  actuator, the rope angle follows from the dynamics (flat output), not from the constraints. Replaced by a luffing
  crane: actuatorLoadsCraneTest.py, the boom angle prescribed, the cylinder force along the current axis from the
  bearing (a LoadForceVector whose user function is linear in loadVector[0]): against the moment balance to 3.9e-6 of
  1.4e4 N, the payload joint multipliers against its inertia and weight to 8e-12, residual 1.6e-11; a forward
  SolveDynamic without the servo constraint, driven by the interpolated force, follows the angle to 1.1e-5 rad (400
  steps, linear interpolation of the force).
- python/Examples/parallelMechanismActuatorLoads.py: a planar 3-RPR platform in the vertical plane, the pose
  prescribed by three CoordinateConstraints, the three leg forces as actuators; sliders speed, amplitude, platform
  mass; scopes leg forces and leg lengths; the legs drawn by a ground graphics user function, red in compression, blue
  in tension. Residual 1.6e-12; the top leg carries the platform in tension. Raytraced images of the test (start,
  a third, end) and of the example (start, end) checked: the cylinder ends at the boom, the legs at the corners.
- Found: a MainSolverStatic initialized only for evaluations leaves "nonlinear static solver started" as the message
  of the render window (also exudyn.analysis.nonlinear): #3923.
- solver.md (section Kinematic solver, paragraph Actuators away from the prescribed motion), revisions.md, the design
  note section 9.5 (as implemented) and 7/9.8/10 (the luffing crane and why).

<a id="rg13-13-4"></a>
### RG13.13.4 — transmission ratios of SolveKinematic (2026-12-07, #3924)

- `SolveKinematic(..., drives=[...])`: per time point J_S [qDot_k; lambdaDot_k] = [0; -c_k e_k] with the static
  Jacobian of a separate MainSolverStatic (`_EvaluationSolver`, shared with the actuator loads), then the velocity
  outputs at qDot_k (the velocities of the state set and restored); results `transmissionRatios` (time x channel x
  drive, NaN for non-velocity channels) and `driveNames`; the output channels carry a velocity flag.
- First run: the GenericJoint drive came out -16 times the expected ratio. Two causes: the static Jacobian scales the
  constraint rows by the stiffness (`scalingAE`, CSolverStatic.cpp), so the unit rate is scaled by the ratio of the
  norms of its constraint rows to those of ComputeJacobianAE; and the GenericJoint writes the offset with the sign
  opposite to the CoordinateConstraint, so c_k = dg_k/ds_k is taken by a central difference (h = 1e-6) with the
  offset user function shifted and restored (or the scalar `offset`). Errors then 2e-11 to 6e-11 (the difference).
- kinematicSolverTransmissionTest.py: slider-crank (marker output and sensor against dx/dphi, NaN for the position,
  ratio times the crank speed equals the velocity output), two-link arm with two drives against the Jacobian of the
  tip and the angular velocity of link 2, a GenericJoint drive (component 5) in 3D; a wrong component is refused.
  Raytraced images of the slider-crank checked (start, a third, end).
- solver.md paragraph Transmission ratios, revisions.md, design note 9.4 as implemented.

<a id="fix-3923"></a>
### #3923 — an evaluation solver keeps the message of the render window (2026-12-07, after RG13.14.2)

- Cause: InitializeSolverPreChecks (CSolverBase.cpp) set the solver message ("... started") and the solution message
  (solution.file.information) of the render window, and FinalizeSolver the message "Solver finished ...". A solver
  initialized only to evaluate the system overwrote the message of the last solve: the evaluation solver of
  SolveKinematic and ComputeActuatorLoads, which is not finalized, left "nonlinear static solver started" for the
  rest of the run; ComputeLinearizedSystem, ComputeODE2Eigenvalues, ComputeSystemDegreeOfFreedom and the analyses of
  exudyn.analysis.nonlinear, which finalize, replaced "finished with errors" or "(user function stops)" by "Solver
  finished successfully".
- Fix: both messages are set at the start of SolveSteps, which every solve runs (SolveSystem and the manual
  InitializeSolver/SolveSteps/FinalizeSolver), and FinalizeSolver sets its message only if SolveSteps ran since the
  initialization (CSolverBase::stepsStarted).
- Test: test_rendererState.py, testAnEvaluationKeepsTheSolverMessage - the message is not accessible from Python, so
  the line of the raytraced image that shows it is compared: a solve stopped by its PostStepUserFunction, then
  ComputeLinearizedSystem and an initialization only; the line stays. A first version compared after a regular solve
  and passed with the old code too, as both messages read "Solver finished successfully"; the version with the
  stopped solve fails with the old code and passes with the fix.
- Seen on the way, not changed: ComputeLinearizedSystem leaves the system at its initial state (the image shows time 0
  and the initial position after a solve); its docstring says that the linearization is done at the initial state.

<a id="rg2-closed"></a>
### RG2 closed — the cleanup review of the group (2026-12-07, sub-agent)

- The steps RG2.13 (with .1-.5), RG2.14 and RG2.15 read once more (a review by an agent, the findings checked here).
  Changed:
  - The random start vector of ARPACK, deterministic since RG2.13.3: the comment of SensitiveTests(), the bullet in
    WORKFLOW.md (reproducible vs sensitive tests) and three docstrings of CMS.py (ComputeEigenmodes,
    ComputeEigenModesWithBoundaryNodes, ComputeCampbellDiagram) no longer call the results unrepeatable.
  - WORKFLOW.md: the parallel suite names SerialTests() as the place of the models that differ with one thread per
    worker (it listed objectFFRFreducedOrderTest, deterministic now); SlowTests() above 1.2 s (it said 0.6 s); the
    serial suite in about 100 s (it said a few minutes).
  - runTestSuiteRefSol.py: SerialTests() names the BLAS of numpy and scipy (pip, not MKL) and the block-mesh
    eigenfrequencies of solidFEMMassStiffnessTest; the dated record line at the end of the AVX2 references (carried
    along by recordAVX2References.py and misdated by the re-record of 2026-12-03) is one line in the header; the
    numpy version of interfaceGenericODE2Test without the environment.
  - condaEnvironments.md: no scipy pin in the dev group; venvP311-venvP315 are five environments.
- Raised: #3925 (the release runs do not compile the C++ export; into RG1.12), #3926 (UnresolvedOnLinuxFastModule and
  the macOS entry of objectFFRFreducedOrderTest re-measured; into RG1.12), #3927 (one helper for the thread limits of
  the parallel child processes; into RG1.9).
- Checked and kept: the tolerance factors and their reasons, OptionalPackageTests, SlowTests, the refusal checks
  without the fast module, the reference of objectFFRFreducedOrderTest, the headers of 15 models shortened by RG2.14,
  test_modelsUseCurrentNames.py, the numpy/scipy/NGsolve versions in the five places that name them.

<a id="rg1-12-1"></a>
### RG1.12.1 — The release run compiles the C++ export (2026-12-07, #3925)

- `exudev release` runs `build --complete` with the release checks; `Complete` now passes `--compile-exports` to the
  suites of the default module in every version, so that symbolicSystemExportTest compiles and runs its C++ export.
  The fast-module runs and an ordinary `build --complete` stay without it. RELEASE.md names it.
- Checked: `exudev -n release --dev` shows the flag on the five default-module suites only; symbolicSystemExportTest
  run directly (which compiles) passes in venvExuP313.

<a id="rg15-3-3"></a>
### RG15.3.3 — FEMmodel, and FEMinterface as its deprecated subclass (2026-12-07, #3929)

Sub-step 0 of FEMredesign.md (L0), as decided by the maintainer (B2, the name FEMmodel, four years).

- **FEMmodel** (FEMcore.py) is the class of the package, with one argument list per function:
  `ComputeHurtyCraigBamptonModes(interfaces, nEigenModes, ...)` - an interface is a node list (equal weights, as
  before) or a dict with `nodes` and `weights` (the dict of `GetInterface`); for FlexibleIE/PolynomialIE a dict of
  `GetInterface` brings its fields, `interfaceFields` computes them for every interface; `verbose` in place of
  `verboseMode` and `timerTreshold`. `ComputeEigenmodes(nEigenModes, ...)`, `ComputeEigenmodesNGsolve(..., nEigenModes,
  ...)`, `ComputeHurtyCraigBamptonModesNGsolve(..., interfaces, ...)`, `GetNodesInBox`,
  `ComputeEigenmodesWithBoundaryNodes`; the internal functions private; the errors name `FEMmodel.Function`. The
  algorithm of the HCB modes is unchanged (L1 follows); the file format is unchanged, its type string included.
- **FEMinterface** (FEM/legacy.py, about 100 lines) overrides only the functions whose name or arguments changed and
  converts them; `@Deprecated('1.14.159', 2031, use='FEMmodel (...)')` on the class warns once per session at
  `FEMinterface()` and counts every object. `test_femPublicInterface.py` still checks its signatures against 1.13.6.
- **Deprecated classes**: `exudyn.misc.deprecation.Deprecated` decorates a class (its constructor warns, the class
  stays a class); deprecationModel.py collects decorated classes, so they are in docs/generated/deprecations.md and
  `exudev scripts` reports `FEMinterface()`; a class whose docstring says DEPRECATED must be declared at the class or
  its constructor (this found nothing new: InverseKinematicsNumerical is declared at its constructor).
- **A deprecation is tested until it is removed** (maintainer 2026-12-07): femInterfaceLegacyTest.py uses the old
  names on purpose - ComputeEigenmodes(nModes), HCB with boundaryNodesList/boundaryNodesWeights for RBE2, RBE3,
  FlexibleIE and plain node lists, ComputeEigenModesWithBoundaryNodes, GetNodesInCube, the old internal functions, a
  file of FEMinterface loaded into FEMmodel, `mbs.CreateFFRFReducedOrderObject` with a FEMinterface; all equal to
  FEMmodel to rounding (1e-8 for the modes, 1e-10 for the eigenvalues). The rule is in CODING_STYLE.md section 10.5.
- **Migrated by an AST script** (in the scratchpad, not kept): 32 examples, 66 test models and the mini examples of
  the definitions, 3 mini examples, 2 PerformanceModels, the benchmarks, the pytest files, the two notebooks (tutorialFFRF re-run), the
  item descriptions (and their generated pages), the manual (theoryModal, theorySolids, theoryCurves), internals and
  index.md; `boundaryNodesWeights=W` became `interfaces=[fem.GetInterface(n, w) ...]`. The C++ messages of
  checkPreAssembleConsistenciesObjects.cpp name FEMmodel (and exudyn.FEM.nonlinear.CreateSolidFEM, which they named
  wrongly as a method). `mbs.CreateFFRFReducedOrderObject(femInterface=...)` keeps its argument name.
- No reference value changed: ALL 523 TestModel and 130 MINI EXAMPLE tests successful; the examples all pass, the NGsolve
  ones included, without a deprecation event; pytest ok; docs ok; regeneration idempotent; checkDeprecations ok;
  pydoclint baseline renamed for FEMmodel. Not from this change and left: checkAll (the order of `__all__` of
  solver.py), checkPython (analysis/__init__.py F403, solver.py E731, the stubs of the kinematic solver),
  checkDescriptions (36 fingerprints), pydoclint (analysis, itemHandles, materialHandles, rosInterface).

### RG15.7.1 — The data of the FEMmodel: named sets, the material per element set (2026-12-07, #3930)

FEMredesign.md L5, the first sub-step of the FEM redesign on FEMmodel.

- **Named sets** in FEMcore.py: `AddNodeSet(name, nodeNumbers, weights=None, boundary=False)`, `AddElementSet`,
  `AddSurfaceSet(name, faces)` and `GetNodeSet`, `GetElementSet`, `GetSurfaceSet`; `CombineSets(name, setNames,
  operation, kind)` for union, intersection and difference (the weights of node sets are not combined). The numbers
  are sorted and unique, the weights follow the sorted nodes; element numbers and faces are rows of
  `GetSolidElements()` of all elements, the faces `[element, face]` as `GetSolidElementFaces` and `pressureFaces` of
  `ObjectSolidFEM`. A name is unique per kind; an unknown name, a bad operation, a boundary set without weights raise.
  `surfaceSets` are in `GetDictionary` and the files (optional for older files).
- **Materials**: `SetMaterial(material, elementSet=None)`, `GetMaterial(elementSet=None)`, stored as
  `metaData['materials'] = [{'elementSet': '' or name, 'material': dict}]` - a list, as HDF5 takes no empty or
  non-string keys; the whole mesh replaces the sets and a set the whole mesh. `ComputeMassAndStiffnessMatrices`
  stores what it is given and takes the stored materials without one; `CreateSolidFEM(mbs, fem, elementSet=...)`
  takes the material of its set. `metaData['units'] = 'SI'` by default.
- **The Position check** in `SetWithDictionary` (the place where data from outside enters); the meshing and import
  functions write `nodes['Position']` themselves. The checks `len(self.nodes) != 1` of the single functions stay.
- **CMSObjectComputeNorm** takes an `ObjectSolidFEM`: any output variable of its mesh nodes through
  `GetObjectOutputSuperElement`, 'Mises' also for `Stress`; the norms in `_NodalValuesNorm`.
- **Found and fixed**: `mbs.CreateFFRFReducedOrderObject` named its markers after all node sets but created them for
  the boundary node sets only, so a further node set shifted the names; now both come from the boundary node sets.
- **Found, raised**: #3931 - `ComputeEigenmodesWithBoundaryNodes` prints always, keeps all eigenvalues and refuses
  its default `useSparseSolver=True`; into RG15.7.4.
- femModelSetsTest.py: a block of steel and aluminium halves, the set operations, the errors, the matrices of the
  stored materials equal to those of the explicit ones (1e-12, the regions added in another order), the mass, the
  three file formats, the markers of the boundary sets beside other sets, two ObjectSolidFEM on shared nodes clamped
  by coordinate constraints, `CMSObjectComputeNorm` of the displacement and the von Mises stress. Its dense
  eigenfrequencies differ by 3e-13 in the parallel suite: in SerialTests().
- Gates: build; the suite (serial) all 524 test models and 130 mini examples successful; pytest ok; docs ok;
  checkDeprecations ok; checkPython and checkAll only the earlier findings.

### RG15.7.2 — Node selection and surface weights vectorized (2026-12-07, #3932)

FEMredesign.md L2.

- `_NodePositions` (the one Position check of the selection functions) and `_Candidates`: one numpy expression per
  function finds the nodes within the tolerance plus a margin of rounding (1e-12 of the size of the mesh), and each
  candidate is checked by the expression of the single node as before - so the selected nodes are the same to the
  bit, also at the tolerance. `GetNodesInBox` and `GetNodeAtPoint` (the first node within the tolerance) compare
  exactly and need no second check.
- `GetNodeWeightsFromSurfaceAreas`: the triangles of the interface by one mask; their areas and the sums of the
  weights in the order of before - `np.add.at` was not taken, as its sums could differ in the last bit and move the
  references of the Craig-Bampton tests.
- Found and fixed: `GetNodesOnLine` passed 1e-5 instead of its `tolerance`.
- Measured: a block mesh of 15000 nodes (TET10) 0.24 s → 0.03 s for the set of calls of the comparison; 10^6 random
  nodes: a plane 0.02 s (loop 1.5 s), a box 0.01 s, a cylinder 0.05 s. The comparison of all functions on TET4 and
  TET10 block meshes against the build before gave identical lists and weights.
- Test: femModelSetsTest.py compares the functions with the test of single nodes; the result is unchanged.
- Gates: build; the suite (serial) all 524 test models and 130 mini examples successful, no reference changed;
  pytest ok.

### RG15.7.3 — One code for the reduced body, checked (2026-12-07, #3933)

FEMredesign.md L6.

- Found done: `mbs.CreateFFRFReducedOrderObject` builds the body with `ObjectFFRFreducedOrderInterface.AddObjectFFRFreducedOrder`
  (since it was written) and adds the markers of the boundary node sets; the user-function path calls the same helpers
  `_AddNodes`, `_OutputVariableModeBasis`, `_MatrixContainers` (#3726). No code moved; the two keep their signatures and
  defaults (the color differs: `graphics.color.defaultFFRF` against green of the class).
- femModelSetsTest.py checks that both give the same object (all parameters but the matrix containers, which follow from
  the same mode basis); the docstring of `AddObjectFFRFreducedOrder` no longer lists an argument `exu`.

### RG15.7.4 — Hurty-Craig-Bampton modes on sparse interface constraints, FEM/linearAlgebra.py (2026-12-07, #3934, #3931)

FEMredesign.md L1 and P4; P2 (the type per interface) follows as RG15.7.4.1.

- `FEM/linearAlgebra.py` (private, `__all__ = []`): `_Factorize`, `_SaddlePointSolve`, `_SmallestEigenvalues`.
- RBE2, PolynomialIE, allBoundaryNodes, noStaticModes (`_FixedBoundaryModes`): one SuperLU of Kii serves the static modes
  and, as `OPinv`, the shift-invert of `eigsh`. scipy's `eigsh` factorizes a symmetric CSR matrix as its transpose in
  CSC (`_fast_spmatrix_to_csc`); `_Factorize(symmetric=True)` does the same, so that the eigenmodes are those of before
  to the bit. The static modes, before of `factorized(Kii.tocsc())`, move by 1e-14.
- RBE3, FlexibleIE (`_ConstrainedInterfaceModes`): the constraint rows sparse (triplets). The eigenmodes come from
  `eigsh` with `OPinv` the solve of [[K, C^T], [C, 0]] for [v; 0], an operator into the null space of C, M-symmetric,
  start vector the operator applied to M times the fixed vector - no SVD per interface, no dense V1, no dense projected
  matrices.
  - First try: SuperLU of the whole saddle-point matrix. Eigenvalues 1e-10 off: the constraint rows (weights ~1/n) are
    tiny against K (1e11). Scaled to max|diag K|/max|C|: 1e-12, as the dense reference in the null space; and the static
    modes fulfill C x = unit to 1e-15 - the code of before (unscaled) only to 2.6e-8, so its static modes were the
    inaccurate ones (5e-9 relative difference between before and now).
  - Then: 139 s for an interface of 5041 nodes - the dense rows fill the LU (no SuperLU ordering helped: MMD_AT_PLUS_A
    and SymmetricMode fail or lose accuracy). `_SaddlePointSolve`: LU of K + U U^T, U springs of size max|diag K| on the
    coordinates of three nodes far apart, not on a line (`_AnchorCoordinates`); [C^T, -U] and [C; U^T] by the Schur
    complement of their m + 9 columns; exact for K. 9.4 s for 5041 nodes, accuracy as above.
  - Against the code of before (RBE3, 8 eigenmodes, two interfaces): 441 nodes 6.7 s / 1.04 GB peak → 0.3 s / 0.01 GB;
    1681 nodes out of memory before (the eigsh factorization of the dense projected matrix) → 2.0 s; RBE2 with 5041
    nodes 4.1 s.
- #3931: `ComputeEigenmodesWithBoundaryNodes` on `_SmallestEigenvalues`, sparse and dense, no prints, the eigenvalues of
  its modes, type 'NormalModes'.
- Kept: the dense solver stores all eigenvalues in `ComputeEigenmodes` and the HCB modes - three test models index into
  them; raised as #3935 for RG15.7.6.
- Test: hurtyCraigBamptonModesTest.py (3) RBE3 and FlexibleIE eigenmodes fulfill the constraints, their eigenvalues
  those of the dense problem in the null space, the static modes in equilibrium with constraint forces, the same modes in a
  second call; (4) ComputeEigenmodesWithBoundaryNodes sparse and dense. Its result (failed checks) stays 0.
- Gates: build; the suite (serial) all 524 test models and 130 mini examples successful, no reference changed; pytest ok.

### RG13.18.5.1 — analysis.modal (2026-12-07, #3936)

analysisMethods.md section 4, decision 7 (the modal tools with whichever of L9 and RG13.18.5 comes first).

- `exudyn/analysis/modal.py`: `ComputeMAC` (complex modes, mass-weighted, auto-MAC), `ComputeModalMasses`,
  `CheckMassOrthogonality`, `ComputeModalDampingMatrix` (all dense modes by `scipy.linalg.eigh`, or given modes with
  `eigenFrequenciesHz` or their Rayleigh quotients), `TrackModes` (greedy by the largest remaining MAC; unmatched below
  `minimumMAC`). The argument `eigenFrequencies` of the design is `eigenFrequenciesHz` (decision 3).
- `exudyn/analysis/__init__.py` imports `modal` and `rotordynamics` at the first use of one of their names (a module
  `__getattr__`), so that the package imports without SciPy; the names are listed there and checked against the
  `__all__` of the modules by the pytest.
- Test: pytest `test_analysisModal.py` (6 tests). The test model with `ComputeLinearizedSystem` of 4.6 comes with the
  `FEMmodel` methods in RG15.7.6.

### RG13.18.5.2 — Campbell diagram, critical speeds, stability threshold (2026-12-07, #3936)

analysisMethods.md 7.1-7.3.

- `mbs.ComputeLinearizedMotion(computeEigenvectors=False)`: with True, `scipy.linalg.eig` with right vectors instead
  of `eigvals`, and `data['eigenvectors']`, the ODE2 coordinates dq = T y of the states x = Q z, unit norm, in the order
  of the eigenvalues. Without it the code path is that of before (the bicycle test unchanged).
- `exudyn/analysis/rotordynamics.py`: `ComputeCampbellDiagram` (per speed `SetSpeed` and `ComputeLinearizedMotion`,
  the eigenvalues with Im > 1e-10 |lambda|max, the lowest `numberOfModes`; tracking by `TrackModes` with minimumMAC 0;
  the whirl from the orbit of a marker, its position derivatives by central differences), `ComputeCriticalSpeeds`
  (linear interpolation of the crossings with the order lines, filtered by whirl), `ComputeStabilityThreshold` (scan of
  the largest real part, then the Illinois variant of the secant method in the bracket). The initial state is set back.
- `exudyn.plot.PlotCampbellDiagram`: forward solid, backward dashed, undecided dotted; the order lines; damping panel.
- Test model rotordynamicsTest.py: a Jeffcott rotor, disk on `NodeRigidBodyRxyz`; the internal damping of the shaft by
  the user function of a Cartesian spring-damper (ci (v - Omega e_z x u), so that the model needs no rotating frame);
  the tilt damped by two dampers fixed in space on the axis - a damping of `RigidBodySpringDamper` turns with the disk
  and acts as an internal damping of the tilt (the first try was 2e-3 off the analytic eigenvalues). Against the
  analytic eigenvalues of z = x + i y and theta = phi_x + i phi_y to 1e-6 at 21 speeds; the critical speed 199.987 rad/s
  (sqrt(k/m) = 200); the threshold 300.00000002 against 300 (finite differences of 1e-6 in the linearization). At speed
  0 the modes are double, their eigenvectors any combination: whirl 0 and a MAC 0.5 to the next speed.
- Checked for RG13.18.5.4: a reduced FFRF body with `RotationRxyz` linearizes at speed 0 with
  `leaveOutSteadyMotions=False` (2063 Hz); with True `scipy.linalg.eig` gets a pencil of 17 x 23 (#3937); spinning, the
  undeformed state is no steady motion (residual 9.5).
- Raytraced images: none; the test model simulates no motion and draws no geometry.
- Gates: build; the suite (serial) all 525 test models and 130 mini examples successful; pytest ok.

### RG13.18.5.4, part — ComputeLinearizedMotion of stiff systems and free joint axes (2026-12-07, #3937)

- The cause was not the steady motions: the ranks of both stages were decided relative to the largest singular value,
  which for the reduced FFRF body is that of its stiffness (1e10), so the rows of the constraint Jacobian (1) counted
  as zero, the six constrained rigid body coordinates became "cyclic" and were left out, and the six multipliers were
  left without coordinates: a singular pencil, whose eig gave 2063 Hz with `leaveOutSteadyMotions=False` - wrong; the
  eigenvalues of K and M without the constrained coordinates give 1279 Hz, which the fixed code returns.
- Fix: the ranks are decided on the matrices scaled by blocks (Ruiz by powers of 2 on the block maxima: [K, C^T; Gq, 0]
  by n, m; the pencil by nr, n, m), so that the entries of a block keep their relation and its noise of the
  differentiation is not raised; the directions that neither A nor E sees (Ys^T E = 0, E Xs = 0, the multiplier of a
  free axis of a GenericJoint) are left out of the pencil in both modes; a mismatch of the two raises a ValueError
  pointing to redundant constraints. Per-row Ruiz was tried first and rejected: it lifts a column of K that is noise.
- Test: pytest `test_linearizedMotion.py`, a rigid body on a GenericJoint with free z and a mass point on a spring of
  1e10, against the analytic eigenvalues to 1e-10 (the code before failed with both settings). bicycleLinearizationTest
  moved by 3.7e-10 and rotordynamicsTest by 2.3e-10 (references updated; the latter states the tolerance 1e-8 of the
  bicycle, as its eigenvalues come from central differences).

### RG15.7.4.1 — Interface types mixed in one basis (2026-12-07, #3938)

FEMredesign.md L1, decision P2.

- `_InterfaceTypes`: the `'type'` of each dict (HCBstaticModeSelection or its name), else `computationMode`; one type
  for all takes the code of that type, so the unmixed results are those of before to the bit. allBoundaryNodes and
  noStaticModes are not mixed (ValueError), nor is a node of a rigid interface in another one.
- `_MixedInterfaceModes`: the RBE2 elimination, not constraints with extra unknowns - the coordinates of the
  RBE2/PolynomialIE nodes are prescribed (their rigid motion and fields in their static modes, zero elsewhere), the
  RBE3/FlexibleIE rows act on the other coordinates (`_InterfaceConstraintMatrix`, split out of
  `_ConstrainedInterfaceModes`, as `_UnitConstraintModes`), and one `_SaddlePointSolve` of the other coordinates
  gives the static modes of both kinds (rigid: right-hand side -Kfr uR) and the eigenmodes. With a rigid interface
  Kff is regular; the anchor springs of the solve are removed exactly by its Schur complement either way. Forced on
  one type, it gives the modes of the code of each of the four to 1e-14 (pytest `test_femMixedInterfaces.py`).
- `fem.interfaces` holds all interfaces with `'type'` as a name (it saves to NPZ; checked).
- Test: hurtyCraigBamptonModesTest.py (5), RBE2 + RBE3 in both orders: the RBE2 face follows its rigid motions to
  1e-14 in its static modes and is fixed in all others, the eigenmodes fulfill the RBE3 constraints, the eigenvalues
  those of the dense problem with the RBE2 face fixed in the null space of the RBE3 rows to 1e-10, the static modes in
  equilibrium. A rigid flange with a FlexibleIE cut of degree 2 on a FFRF body simulated (26 modes).

### RG15.7.5 — Stress and strain modes in C++ (2026-12-07, #3939)

FEMredesign.md L3.

- `exudyn.cUtilities.SolidMeshNodalOutputs(positions, elements, displacementFields, material=None,
  outputVariableType=StressLocal, elementMaterials=None, numberOfThreads=0)`, header only
  (`src/Pymodules/PySolidMeshOutputs.h`, no change of the compile list): the elements of each node by a counting sort,
  per field and node the mean of `StrainOrStressAt(linear=true)` at the local node over its elements; the material from
  its dict by `MainMaterial::SetWithDictionary` on a `CMaterial` of its own; a list of materials with the material
  index per element. Fields on `std::thread`s with the GIL released; an exception of a thread is passed on.
- `FEMmodel.ComputePostProcessingModes(material=None, outputVariableType=StressLocal, numberOfThreads=0)`: None (and
  the earlier 0) takes the stored materials - one, or per element set, all elements covered; a KirchhoffMaterial or a
  dict of values becomes MaterialSolidBasic (`_SolidMaterialOf`). `backend` waits for RG15.7.7, which brings the
  second backend.
- Removed: `_Tet4`, `_Tet10NodalStrainModes`, `_ComputePostProcessingMode` and the multiprocessing pool;
  `FEMinterface.InternalComputePostprocessingMode` (deprecated) calls the C++ function for one mode.
- Checked: against the Python code of before to 2e-15 (Tet4 and Tet10 blocks, 8 modes; 0.001 s against 0.078 s on
  Tet4, 0.002 s against 0.008 s on Tet10). interfaceJointFFRFTest.py moved by 4e-13 relative (the sums of the stress modes in another order; reference
  updated); abaqusImportTest.py within its tolerance. The C++ kernel refuses an inverted element; the meshes stored
  from NETGEN before #3528 (NGsolveCMStest's file) have the corners negatively oriented, so ComputePostProcessingModes
  swaps corners 1 and 2 of such an element (`_PositivelyOrientedTets`, mid nodes alike) - the nodal values do not
  depend on the order; the test model checks it on both meshes.
- Test model postProcessingModesTest.py: a uniform stretch exact at every node; the stress and strain modes of 4
  eigenmodes against `ObjectSolidFEM` (linearKinematics) in the state of each mode to 1e-13, Tet4 and Tet10; two
  materials per element set at the inner nodes of each set; the same bits on 1 and on all threads; a KirchhoffMaterial;
  wrong shapes and node numbers refused. Not against NGsolve: NGsolve is not in the environment of the suite.

### RG13.18.5.3 — The unbalance response by harmonic balance (2026-12-07, #3940)

analysisMethods.md 7.4, decision 11.

- `ComputeUnbalanceResponse(mbs, SetSpeed, speeds, unbalances, outputs, rotationAxis=2, numberOfHarmonics=3,
  computeStability=True, maxSteps=1000, coordinateScale=None, simulationSettings=None)` in analysis.rotordynamics:
  per unbalance a `LoadForceVector` with a user function, the force m e Omega^2 turning in the plane normal to the
  axis at the speed of the continuation; `ContinuationOfHarmonicBalance` with frequency = speed, the smallest spacing
  of `speeds` the first step, ten times it the largest; the output channels of `_KinematicOutputChannels` at 64
  samples per harmonic of each point: the amplitude of the first harmonic and the peak. Afterwards the loads are
  deleted (their markers kept: `deleteDependentMarkers=False`), mbs assembled again, the initial state and the speed of
  `speeds[0]` restored.
- Not the design's `method='linear'` and not a body-fixed load: harmonic balance needs coordinates periodic over a
  turn, so the rotor is modelled without its angle (the disk a mass point or a body that does not spin) and the
  unbalance is the rotating force; the linear response at a spinning model needs the state space of RG13.18.3 (not
  planned).
- The arc length: with the largest step equal to the spacing, the automatic coordinate scale (dq/dp at the first
  speed, far below the resonance) made the steps at the peak so small that 1000 points ended at 203 rad/s; ten times
  the spacing as the largest step gives the branch with its folds in about 100 points; `coordinateScale` is passed on.
- Test model rotorUnbalanceTest.py (Jeffcott rotor, m = 10, k = 4e5, c = 40, m e = 1e-3): linear against the
  analytic amplitude to 1e-8 (peaks to 2e-3, the sampling); an isotropic cubic bearing k3 = 4e9 (the whirl 25 rad/s
  faster at the peak, half width 4 rad/s): all points on the analytic circular whirl to 1e-13, two folds at 208.73 and
  230.99 rad/s, the middle branch unstable by the Floquet multipliers, the largest amplitude against `HarmonicBalance`
  at its speed; the loads deleted, the markers kept. 10 s in full, mostly the stability along the branch; the suite
  runs a short version in 0.5 s (2026-12-08: 5 and 7 speeds, the folds only, 2 harmonics, the stability at three
  points by HarmonicBalance).

### RG15.7.6 — The modal tools of the FEMmodel, a tested Campbell diagram (2026-12-08, #3941)

FEMredesign.md L9, analysisMethods.md section 4.

- `GetRigidBodyDirections(center=None)` (translations and small rotations about the center of mass of M),
  `ComputeModalMasses(directions=None)`, `CheckMassOrthogonality(tolerance)`, `ComputeMAC(modes)`: the functions of
  analysis.modal on the mass matrix and `modeBasis`. `CheckStaticResponse(forces, fixedNodes, useSparseSolver)`: the
  full solution of K_ii u_i = f_i (`_Factorize`) against the one in the span of Phi N, N the null space of the rows of
  the fixed coordinates in Phi - the reduced body held by a joint.
- Modal damping: `dampingRatios` of `AddObjectFFRFreducedOrder` and `CreateFFRFReducedOrderObject`, by
  `ComputeModalDampingMatrix` on the reduced M and K (their dense eigenproblem), added to the Rayleigh damping; on the
  interface object, not on the `FEMmodel` as the design had it, since the reduced matrices are made there.
- `ComputeCampbellDiagram`: the sparse branch failed (ArpackNoConvergence) for a free mesh at speed 0 - shift-invert at
  0 on the Jordan blocks of the rigid body motions; shifted to -1e-3 of the largest nodal frequency on the real axis,
  which keeps the order of i omega. The frequencies were the distinct values of |Im| (equal frequencies merged, the
  rows of different length, cut to the shortest in the sparse branch); now one per pair, sorted |Im|[::2]. Dense and
  sparse agree to 1.4e-6 relative. Mode tracking waits for decision 8 (RG13.18.5.4). `GetGyroscopicMatrix` by
  `kron @ M` in CSR (was `np.dot` of sparse matrices), the axis checked.
- Not done: the analytic splitting of a disk rotor - in the formulation G = X M the bending pairs of a coarse square
  Tet4 beam differ by 11 percent already at speed 0 (818 and 912 Hz), so no analytic value fits a mesh of the suite;
  the analytic check is the whirl of the free translations at the speed. #3935 moved to RG15.7.15.
- Test model femModalToolsTest.py (0.4 s): the effective masses of all 270 modes of a clamped beam equal the mass the
  free coordinates move, (M r)_i^T M_ii^-1 (M r)_i, to 1e-10; eigenmodes orthogonal, HCB modes not; MAC sparse against
  dense 1 to 1e-10; the static error of 6 modes 5e-3, exact with the static response as a mode, smaller with HCB modes;
  the damping ratios 0.02 of the clamped reduced body from `ComputeLinearizedMotion` to 1e-6; the Campbell diagram.

### RG13.18.5.4 — The steady motion of flexible rotors, the Campbell diagram of matrices (2026-12-08, #3942)

analysisMethods.md section 7, decision 8; #3937 was the first part (2026-12-07).

- solver.py: the matrices of `ComputeLinearizedMotion` in `_LinearizedMotionMatrices` (data with the vectors
  `'residual'` = F - C^T lambda0 and `'constraintValues'`), `_BlockScaling` and `_CyclicDirections` at module level;
  the eigenvalues unchanged to the bit (bicycleLinearizationTest, rotordynamicsTest).
- `ComputeSteadyMotion(mbs, tolerance, maxIterations)`: Newton [K T, C^T; Gq T, 0] [y; dlambda] = [r; -g] by least
  squares, dq = T y with T the complement of the cyclic directions, so the angle of rotation stays; the initial
  coordinates of mbs set to the result; 'residuals' per step. The spinning radial bar converges in 2 steps (its
  centrifugal load is nearly linear), the residual from 4.6e5 to 9e-10.
- `ComputeCampbellDiagram(steadyMotion=True)`: each speed from the steady motion of the previous one.
- Decision 8: `ComputeCampbellDiagramFromMatrices(M, K, G, speeds, numberOfModes, trackModes, dampingMatrix,
  whirlCoordinates, useSparseSolver)`, the loop of the speeds shared with `ComputeCampbellDiagram` (`_CampbellDiagram`,
  the whirl as (sense, size)). The zeros of the rigid body motions: their Jordan blocks leave them at 2e-7 of the nodal
  frequency (sparse, 0.01 Hz on the beam) - each eigenvalue is refined by the root of the quadratic Rayleigh quotient
  next to it (1e-8), and those below 1e-7 of the nodal frequency are left out. Dense: the standard eigenproblem of
  E^-1 A with the Cholesky factor of M, 0.8 s against 2.7 s of the generalized one for 297 coordinates.
  `FEMmodel.ComputeCampbellDiagram` calls it, takes `trackModes`, and its rows no longer hold the rigid body zeros.
- Test model flexibleRotorSteadyMotionTest.py (0.3 s): a radial bar (Tet4 10x2x2, nu = 0, 12 HCB modes, RotationRxyz)
  on a hinge at 300 rad/s, the tip stretch against the analytic bar to 0.23 percent; the steady residual 1e-12 of the
  undeformed one; a simulation of 50 steps keeps the modal coordinates to 1e-6; the Campbell diagram about the steady
  motion equal at speed 0. The geometric stiffening of the deformed body (R3/R4, RG16) is not in the linear reduced
  body, so its frequencies change little with the speed.

### RG15.7.10.1 — The Abaqus parser: element blocks, sets and surfaces (2026-12-08, #3943)

FEMredesign.md S1, the first two items.

- `_AbaqusKeywords(fileName)`: the file as (keyword, options, data lines, line); comments left out, the options with
  lower-case keys. `ImportFromAbaqusInputFile` selects the block of `*Part`/`*Instance` named `name` (the first if
  none has it, as before), or the whole file if it has neither; adds the `*Nset`, `*Elset` and `*Surface` of the
  assembly with `instance=` the read instance (or an instance of the read part), and the surfaces of the assembly
  without `instance=` whose sets and labels all resolve (Abaqus/CAE writes them so: internal element sets per face
  with `instance=`, the surface by their names).
- The labels mapped by dicts (the reader assumed 1, 2, ...); an element block read as one list of integers, so that
  an element may run over any number of lines; each block one dict of `elements`, named by its `elset` - the element
  numbers of the sets count the blocks in the order of the file.
- Sets by their names case-insensitively, a set repeated is extended; internal sets (`internal`) only through the
  surfaces. S1, S2, ... are the faces 0, 1, ...: for C3D4 those of `GetSolidElementFaces`, for C3D8 those of
  `VolumeToSurfaceElements` - checked on rotorDiscTest.inp: its surface of 104 faces from the internal sets of the
  assembly is the surface of the mesh.
- The elements replace those of the FEMmodel; the importer appended to them while it replaced the nodes.
- Test model abaqusSetsImportTest.py (0.2 s) on testData/abaqus/blockSetsC3D4.inp (129 lines, written by a script
  from CreateTetrahedralBlockMesh [4, 1, 1]): reversed node labels 10, 20, ..., two blocks, an element over two lines,
  the sets of all forms, a mixed part of C3D8 and C3D4; the eigenfrequencies equal those of the block to 1e-10.
  The existing Abaqus test models give their results.

### RG15.7.12.1 — Merge and MergeCoincidentNodes (2026-12-08, #3944)

FEMredesign.md S4, item 1; item 2 (TieSurfaces) became RG15.7.12.2 and waits for a decision (FEMredesign.md S4).

- `MergeCoincidentNodes(tolerance=1e-8)`: the pairs closer than tolerance in each coordinate (`cKDTree.query_pairs`,
  maximum norm), their groups by `connected_components` (chains merge), numbered by their first node, so that the
  nodes of a mesh without coincident nodes keep their numbers; the elements mapped (an element whose nodes merge
  raises - a tolerance too large), node sets unique with their weights summed, M and K by T^T M T (the sum of the
  coincident coordinates), the surface recomputed. Returns the new number of each old node.
- `Merge(otherFem, tolerance=None)`: the nodes and element lists of the other mesh appended, its node sets shifted by
  the nodes, its element and surface sets by the elements of this mesh (all entries of elements, as the Abaqus import
  counts them); sets of the same name raise before anything changes; M and K block-diagonal if both have them, else
  deleted; the materials kept only if equal (an entry for the whole mesh would else cover the other part). Returns
  the numbers of the nodes of both in the merged mesh.
- Both delete modeBasis, eigenValues, postProcessingModes and interfaces.
- Test model femMergeMeshesTest.py (0.3 s): two blocks of 2 cells merged into the block of 4 cells, against it
  meshed at once: the matrices to 1e-12 after the node permutation, the eigenfrequencies to 1e-10, the surface without
  the common face; the sets of both parts; Merge without tolerance then MergeCoincidentNodes, the same matrices, the
  weights of a set with both coincident nodes summed; the errors.

### RG15.7.15 — The eigenvalues of the modes for both solvers (2026-12-08, #3935)

- `_SmallestEigenvalues` returns k values and vectors for the dense solver as well (all of `eigh`, then the first k:
  `subset_by_index` takes another LAPACK driver, whose values differed by 5e-13 and moved three test results).
- `ComputeEigenmodes` stores `eigVals[kept]` for both solvers; the free modes of `ComputeHurtyCraigBamptonModes`
  (no interfaces) store those without the rigid body modes, as their modeBasis. The NGsolve functions stored those of
  the modes already.
- Test models: abaqusSetsImportTest, femMergeMeshesTest, FEMmaterialArgumentsTest and solidFEMMassStiffnessTest take
  `GetEigenFrequenciesHz()` without the offset 6; objectGenericODE2Test (a rotor on two supports, one rigid body mode)
  excludes 1 mode and takes `[0]`. All results unchanged. revisions.md lists the change under what can break a script.

### RG15.7.12.2 — TieSurfaces (2026-12-08, #3945)

Decided by the maintainer: constraint rows in the solves (FEMredesign.md S4, option a); the details are there.

- `_SaddlePointSolve` anchors the rigid body motions of K with springs on three nodes, compensated exactly; tied parts
  are separate components of K, so `_ComponentAnchors` anchors each component (the same anchors as before for one
  component).
- A free tied body is singular at 0 also with the tie rows, so the eigenvalues of the free mesh are computed by
  shift-invert about sigma = -1e-6 max(diag K)/max(diag M) (the shift of the Campbell diagram, squared);
  `_SmallestEigenvalues` passes sigma to eigsh, whose OPinv is then the solve of K - sigma M.
- `ComputeHurtyCraigBamptonModes` with ties takes the path of interfaces of different types for all interface types
  (RBE2 alone included): one saddle-point factorization of the free coordinates with the rows of the averaging
  interfaces and of the ties; allBoundaryNodes and noStaticModes raise.
- `CheckStaticResponse`: the full solution with the ties; its relative error is a norm over all nodes, the slave nodes
  included, so it differs from that of the mesh meshed at once while the displacements agree.
- Test model tieSurfacesTest.py (0.46 s): matching faces (4 slave nodes; Tet4 and Tet10) against the block meshed at
  once - the free eigenvalues, with the left face fixed, HCB with RBE2 and RBE3, the static tip deflection full and
  by the modes, all to 1e-8; non-matching faces (the second block twice as fine, 9 slave nodes): six rigid body modes,
  the first four frequencies between those of the coarse and of the fine block (the Kuhn subdivision of the block mesh
  is nested, the tied space lies between both), C Phi = 0 for the eigenmodes and the HCB modes; save and load; the
  errors.

### RG15.7.10.2 — Abaqus assemblies, *Include, wedges (2026-12-08, #3946)

FEMredesign.md S1; the details are there.

- The reader works on meshes (key prefix, name prefix, keywords, placement) and on the keywords of the assembly
  with the prefix of their `instance=`: one pass for the nodes and elements, one for the sets. The labels and set
  names are keys `prefix + label`; in a single part or instance the prefix of the instances read is stripped from
  `instance.label` of the assembly, as before. The options of the keywords are no longer changed while reading (an
  instance of a part shares its keywords with the other instances of it).
- The placement: translation first, then the rotation about the axis through a and b (Abaqus, *INSTANCE).
- `VolumeToSurfaceElements`: `_OutwardFaces` orients the faces of each type from the volume of its corners (C3D6:
  nodes 0, 1, 2, 3 as a tetrahedron); the faces of all Abaqus types point inward of a positive element.
- Test data written by a script (blockAssembly.inp, blockAssemblyNodes.inp): the cube of 6 Tet4 of
  CreateTetrahedralBlockMesh three times, at x=0, 1 and 2; the third rotated by 120 degrees about its diagonal, which
  maps the six tetrahedra of the cube onto each other, so that the merged assembly is the block of 3 cells meshed at
  once (eigenfrequencies to 1e-10) while every node of the third cube moves; a cube of two C3D6 and of two C3D15,
  whose 12 surface triangles have the area normals summing to 0 and the volume 1 by the divergence theorem.
- Sample files searched (network announced): meshio's tests/meshes/abaqus (MIT; CAX4P, S3, CPS3, B31 - no solids,
  wInclude_main.inp the *Include of a beam), CalculiX-Examples (MIT; solve files that *INCLUDE meshes cgx writes at
  run time). Downloaded to tmp/abaqusSamples (untracked) for the maintainer; none added to the repository.
- Raytraced afterwards (maintainer 2026-12-08), back faces in magenta: the two wedge parts closed and pulled apart
  along their split plane, from eight directions, and the assembly pulled apart and merged: all faces outward (0 to 2
  magenta pixels at silhouettes without the edge lines), the cubes and diagonals as the file places them.

### RG15.7.16.1 — CreateBlockMesh placed by an HT, FEMmodel.Transform (2026-12-08, #3947)

- Maintainer 2026-12-08: the generators in FEM/meshGenerators.py (`_MeshGeneratorMixin`), every transformation an
  HT; `CreateTetrahedralBlockMesh` (new in 1.14.6) removed rather than kept beside the new function.
- `CreateBlockMesh(size, divisions, elementType='Tet4'|'Tet10', transformation=None)`: the code of the earlier function,
  the positions transformed at the end by `A p + t` (exu.HT or a 4x4 matrix); a translation alone gives the same
  floating point numbers as `position + p` did, so the 55 callers (test models, examples, mini examples, the item
  definitions, pytest, benchmarks) moved by a script without a change of results: the serial suite unchanged.
- `FEMmodel.Transform(HT)` (mesh.py): positions, and the mass and stiffness matrices by T M T^T with the block
  diagonal of the rotation; modes and interfaces deleted.
- Test model femMeshGeneratorsTest.py: a block placed by a rotated HT against the block at the origin moved by
  Transform (nodes, matrices to 1e-12, eigenfrequencies), for Tet4 and Tet10; a 4x4 matrix of HTtranslate.

### RG15.7.16.2 — 2D quad meshes of profiles (2026-12-08, #3948)

- One structured grid behind the strip and the two lines: points grid[i, j], i along the lines, j across, numbered
  with i running fastest; 9-node quads take every second grid line as mid line (corners, mid nodes 01, 12, 23, 30,
  centre); each quad is made counterclockwise by its corners, so the direction of the lines does not matter.
- The strip: the normal at a point perpendicular to the line through its neighbours (maintainer 2026-12-08), offsets
  of +-thickness/2; at a corner of 90 degrees the wall is thinner by cos(45 degrees). Edges 'left' and 'right' of
  the direction of the points, 'start', 'end'.
- The axis-aligned polygon: the grid of the corner coordinates, each interval divided into ceil(length/elementSize)
  parts (doubled for 9-node quads), the cells whose centre is inside (crossings of a ray in +x with the vertical
  edges); the edges 'edge0', ... the nodes on the segment from corner k to k+1, in order.
- Test: section (2) of femMeshGeneratorsTest.py (areas, the corner of an L strip, a half ring of 9-node quads, the L
  of 24 quads with its edges, the errors); the 2D cross product written out, as numpy 2 deprecates np.cross of 2D vectors.

### RG15.7.16.3 — The extrusion into Hex8 and Hex20 (2026-12-08, #3949)

- The lattice: the points of the quad mesh in every plane of the extrusion, plane after plane (the mid planes of
  9-node quads included), the point i of plane m at row m*n2D+i; the elements take the lattice nodes they use,
  numbered by their first use, so that Hex20 drops the centre nodes of the quads and of the mid planes.
- Straight: z = (0.5*half)*(height/layers) in units of half a layer, then the transformation; screw: each plane in the
  frame H0.InterpolateSE3(H1, s) (the exponential map of the twist of H0^-1 H1 scaled by s).
- The orientation from the corner tetrahedron 0, 1, 3, 4 of each hexahedron: all negative (extruded against the normal
  of the quads) swaps bottom and top, mixed signs raise (folded layers).
- CreateBlockMesh of Hex8/Hex20: the rectangle in x-y as grid (0.5*half)*h, extruded along z without node sets (two
  blocks stay mergeable); the tetrahedral blocks keep their code until RG15.7.16.4.
- Test: section (3) of femMeshGeneratorsTest.py (closed surfaces and volumes by the divergence theorem, node sets, a
  rectangle bent by 90 degrees with the last layer in the end frame). Raytraced (scratchpad): an L extruded straight, a
  C strip bent by 90 degrees, a half ring of 9-node quads twisted by 270 degrees along z, a Hex20 block: the intended
  shapes, no back faces.

### RG15.7.16.4 — The hexahedra split into tetrahedra, wedges and pyramids (2026-12-08, #3950)

- The rule of the lowest node (Dompierre et al.): each quad into two triangles from its lowest node, each prism of
  two triangles into three tetrahedra from its lowest node; the diagonal of every face passes through its lowest node,
  so that neighbouring elements match for any numbering of the quad mesh, without extra nodes. The lattice numbers
  the planes one after the other, so the lowest node of a prism is at its bottom and the vertical faces decide by the
  2D numbers.
- Where the lowest and the highest node of a quad are opposite corners, the six tetrahedra of the hexahedron about the
  diagonal from the lowest node are those of the two prisms; they are written in the order of the earlier
  CreateTetrahedralBlockMesh, which makes CreateBlockMesh of tetrahedra the extrusion of the rectangle and keeps its
  meshes to the bit (nodes, elements and surface compared for 4 blocks, also rotated and Tet10; the serial suite
  unchanged).
- Tet10: the mid node of an edge is in the middle plane at the 2D node between the two (itself, the mid node of the
  quad edge, or the centre for a diagonal); every edge of the split lies on a face of a prism, so all are in the lattice.
- Wedge15 by the triangles 012 and 023 with the mid nodes 4, 5, 8 and 8, 6, 7 of the turned quad; Pyramid5: the bases
  the inward faces of the hexahedron (oriented first) and its centre, which is added to the lattice; VolumeToSurfaceElements
  and _OutwardFaces know Pyramid5 (the corners 0, 1, 3, 4 for the orientation).
- The tetrahedra are oriented one by one (vertices 1 and 2 swapped, with their mid nodes); the other types as a whole.
- Test: section (4) of femMeshGeneratorsTest.py: an L of Tet4, Wedge6 and Pyramid5, also with its quad mesh numbered
  at random (every face twice or once, the boundary faces counted against the hexahedra, closed surfaces, volume),
  Tet10 and Wedge15 with the mid nodes on the edges, the surface sets and the eigenfrequencies of an L of Tet10 bent
  by 90 degrees (six rigid body modes). Raytraced: exploded cubes of 6 pyramids, 2 wedges and 6 tetrahedra, the L of
  Tet4 numbered at random exploded, the bent L of Tet10, an L of Wedge15 extruded against its normal: the intended
  pieces, no back faces.


### RG15.7.10.3 — Abaqus materials per element set and the matrices of *MATRIX OUTPUT (2026-12-08, #3951)

- The Abaqus reader moved into FEM/importAbaqus.py (`_AbaqusImportMixin`), as decided by the maintainer for a part of
  importers.py that grows; importers.py keeps the Ansys readers.
- Materials: `*Material` with isotropic `*Elastic` (E, nu) and `*Density`, other sub-keywords (`*Damping`, ...)
  skipped, a non-isotropic `*Elastic` a warning and no material; `*Solid Section` of a part assigns them. One material
  over all elements becomes the material of the mesh (the usual file of Abaqus/CAE, also with several sections),
  otherwise one per element set; the internal set of a section is then added as an element set, so that the
  material has a set to refer to.
- Matrices: FORMAT=MATRIX INPUT (node, direction, node, direction, value) mapped by the node labels of the import
  (`metaData['nodeLabels']`, `instance.label` in an assembly; a label with an instance is also found in the mesh of
  one part), only the displacements 1..3; FORMAT=COORDINATE by the equation numbers, with `dofMapping` for files
  whose equations leave out constrained nodes; a matrix of one written triangle is completed. Whether Abaqus leaves
  out the constrained equations in COORDINATE was not checked against Abaqus; MATRIX INPUT avoids the question.
- Test model abaqusMaterialsMatrixTest.py with testData/abaqus/blockMaterialsC3D4.inp (written for it: node labels
  from 101, steel and aluminium, an internal set, `*Damping` between the keywords): the materials, the mass of the
  two cells by ComputeMassAndStiffnessMatrices without a material, the stiffness matrix written in both formats and
  read back exactly.

### RG15.7.10.7 — The Abaqus export (2026-12-08, #3952)

- FEMmodel.ExportToAbaqusInputFile in FEM/meshExport.py (`_MeshExportMixin`, the file of the exports; decision D1 of
  femPackage.md updated): a part with the nodes and one *Element block per block and type, labels from 1 in the order
  of GetSolidElements, rows of more than 16 values continued on the next line (C3D20); the node and element sets;
  a surface set as internal element sets per face and *Surface, type=ELEMENT; a *Solid Section per stored material
  (`_allElements` for the material of the mesh); an assembly of one instance without transformation; optionally
  *Frequency (Lanczos, free-free) and *Matrix Generate with *Matrix Output, format=MATRIX INPUT, which
  ReadMassMatrixFromAbaqus maps by the node labels. The names keep letters, digits, '_' and '-'.
- C3D5 is imported as Pyramid5 too; the face numbering of C3D5 in *Surface (base first) is not checked against Abaqus.
- Test model abaqusExportTest.py: the block of two materials with a node and a surface set exported and read back
  (nodes, elements, sets, materials, the eigenfrequencies to the bit); an L profile extruded into each of the seven
  element types read back (nodes, elements, node and surface sets).
- tmp/abaqusExport (not tracked): beams of all seven types, a bent L of Hex20 and Tet10, steel, 16 eigenfrequencies
  and the matrices requested; README.md with the Exudyn eigenfrequencies of the tetrahedral meshes, for a colleague
  to run in Abaqus.

### RG15.7.10.4 — The gmsh import (2026-12-08, #3953)

- FEMmodel.ImportFromGmsh in FEM/importGmsh.py (`_GmshImportMixin`): version 4 ASCII only (2.2 and binary raise
  with the options to write 4.1); the nodes in the order of the file with their tags in metaData['nodeLabels']; one
  entry of elements per entity block, named volume + tag; gmsh types 4, 11, 5, 17, 6, 18, 7; the mid nodes permuted to
  the order of Abaqus (Tet10 swaps 8 and 9; Hex20 and Wedge15 by their edge tables); the 27-node hexahedra and
  18-node prisms are not read.
- Physical groups: volumes become element sets, surfaces surface sets (the faces of the solid elements found by their
  sorted corners, S-numbering as the Abaqus import) and node sets, points and curves node sets; unnamed groups are
  named physical + dimension + _ + tag.
- The test files were written by gmsh 4.15.2 (pip install gmsh in venvP313test, PyPI announced), with
  testData/gmsh/makeGmshTestMeshes.py: real files of gmsh verify the permutations - the mid nodes are in the middle
  of the edges of the Abaqus tables to 1e-12 for Tet10, Hex20 and Wedge15. Test model gmshImportTest.py also checks
  the volumes, the sets against the node selection, the faces S1 of the bottom of both types and the eigenfrequencies
  against a coarser block of CreateBlockMesh (2 percent; the torsion differs by 1.3 percent). Raytraced: the block of
  Tet10 and the two blocks of Hex20 and Wedge15, closed, no back faces.

### RG15.7.10.6 — Matrix Market matrices (2026-12-08, #3954)

- FEMmodel.ReadMassMatrixFromMatrixMarket and ReadStiffnessMatrixFromMatrixMarket in importers.py: scipy.io.mmread
  (coordinate or array, general or symmetric), an optional dofMapping from the rows of the file to the coordinates
  3 node + direction (e.g. the mapping vector of Ansys), the size checked against the nodes. The Ansys readers keep
  their own MMF parser (ReadMatrixFromAnsysMMF), not changed in this step.
- Test model matrixMarketImportTest.py: the matrices of a block of Tet10 written by scipy.io.mmwrite, the mass
  symmetric (its lower triangle: the computed mass matrix is symmetric to round-off only, 3e-17), the stiffness
  general in the order of a mapping (nodes reversed, directions z, y, x), read back exactly; a wrong mapping raises.
- The three test models of this day wrote to OutputFilePath('solution/testFEM', name), whose second argument is the
  name of the caller: all wrote the file solution/testFEM; they now give one path.

### RG13.18.7 — Rayleigh damping with a modal correction in ComputeModalDampingMatrix (2026-12-08, #3958)

- Done by a sub-agent in a worktree, reviewed and taken over: `ComputeModalDampingMatrix` gets `massProportionalDamping` and
  `stiffnessProportionalDamping` (the names of `AddObjectFFRFreducedOrder`, not alpha and beta):
  D = alpha M + beta K + M Phi diag(2 (zeta_i - zeta_R,i) omega_i / mu_i) Phi^T M, computed as the modal coefficient
  2 zeta_i omega_i - alpha - beta omega_i^2 without a division by omega_i.
- Rigid-body modes (omega below 1e-6 of the largest) are not corrected and keep alpha M; a `None` entry in
  `dampingRatios` keeps the Rayleigh ratio of its mode; `dampingRatios=None` gives Rayleigh damping only.
- `AddObjectFFRFreducedOrder` and `CreateFFRFReducedOrderObject` correct the Rayleigh damping instead of adding the
  modal damping on top (under what can break in revisions.md). Found: no test model combined both kinds of damping,
  so no reference value changed.
- Test model modalDampingTest.py: the damping ratios of the eigenvalues of `ComputeLinearizedMotion` of a free and a
  clamped reduced Tet4 beam (modes 0, 2, 4 corrected, the others Rayleigh) to 1e-6, a free 3-mass chain keeping the
  eigenvalue -alpha of its rigid-body motion; pytest test_RayleighDampingWithModalCorrection.

### RG13.18.3 — exudyn.analysis.linear: state space, frequency response, PSD response (2026-12-08, #3959)

- Done by a sub-agent in a worktree, reviewed and taken over: `ComputeLinearStateSpace` (ComputeLinearizedSystem with
  the null space of the constraints, or at the static equilibrium; B from differences of ComputeODE2RHS per input
  load, the inputs zero at the linearization point and restored afterwards; C of the position and velocity outputs by
  central differences along the rows of the null space; derivative 1 and 2 as C0 A and C0 A^2 with the feedthrough;
  modal states by eigh), `ComputeFrequencyResponse` in the second-order form, `ComputePSDResponse`
  (S_yy = H S_uu H^H, RMS by the trapezoidal rule), `exudyn.plot.PlotFrequencyResponse` (Bode plot);
  `ComputeActuatorLoads` takes {'load': n}.
- Departures from analysisMethods.md, written there: the inputs set to zero while linearizing; 'derivative' taken off
  the outputs inside linear.py; the key 'eigenFrequenciesHz'; a velocity output refuses derivative 2.
- Not built: the slider-crank test with two null-space bases; the linear unbalance response, which needs the second
  version of 5.1 (steady motion, gyroscopic terms).
- Test model linearStateSpaceTest.py (an oscillator against the analytic A, B, C, D, H and the white-noise RMS; two
  masses modal against full to 1e-9; a pendulum on a distance constraint at its static equilibrium), pytest
  test_analysisLinear.py.

### RG13.18.4 — exudyn.analysis.comfort: ride comfort by ISO 2631-1 (2026-12-08, #3960)

- Done by a sub-agent in a worktree, reviewed and taken over: `ISO2631Weighting` (Wk, Wd, Wf, Wc, We, Wj, the product of the
  filters of Annex A) and `ComputeISO2631Comfort` (numpy only): the zero-padded FFT weighted as an analogue filter
  starting at rest; aw per axis and av, VDV, MTVV (running RMS over 1 s, nan for a shorter signal), the crest factor;
  health with Wd (k = 1.4) in x, y and Wk in z, comfort with k = 1, motion sickness with Wf in z.
- Found: the filter overshoots at the start of a sine (crest factor 1.45 instead of 1.41 over 60 s).
- **Not checked against the standard:** the constants of Table A.1 (f1 ... f6, Q4 ... Q6) and the k factors were
  typed from memory, no copy of ISO 2631-1 being available; the test against tabulated weightings of
  analysisMethods.md 6.3 is left out until they are checked.
- Test model iso2631ComfortTest.py: a simulated seat against the weighting of its steady response, sines against the
  analytic aw and VDV, health on three axes, motion sickness, a multisine from the time signal against its PSD;
  raytraced.

### RG13.18.6 — The chapter System, Solvers and Analysis of the manual (2026-12-08, #3961)

- Done by a sub-agent in a worktree, reviewed and taken over: solver.md becomes 'System, Solvers and Analysis'; a
  section 'Analysis of a system' (sec-solver-analysis) takes the degrees of freedom, the linearized system and its
  eigenvalues, the linearization about a steady motion (moved, its label kept) and the modules of exudyn.analysis
  (linear, modal, nonlinear, rotordynamics, comfort), each with links to the function pages, the test models and the
  examples; the label sec-theory-dof in theoryMultibody.md; introduction.md names all modules.
- Found at the takeover: the sub-agent's environment had no pytest, so test_checkPythonMath had not run on the new files:
  comfort.py used **0.25 and linear.py np.linalg.norm, the test models np.sin and np.cos; now np.sqrt twice, max-abs
  checks and exudyn.cMath, the results unchanged.
- Test: the html documentation built strictly; the full suite (542 test models, 130 mini examples), pytest, checkAll.

### RG15.8.2 — The sizes of 20 nodes and 27 points, the checks per type (2026-12-08, #3962)

- Done by a sub-agent in a worktree (venvP315), reviewed and taken over: the kernel sizes come from the table in
  SolidElementTypes.h (`typeMaxNodes = 20`, `typeMaxFaceNodes = 8`): `maxNodes = 20`, `maxCoordinates = 60`,
  `maxPoints = 27`, `maxFaceNodes = 8` and every local fixed array of SolidKernel.h and SolidFaces.h;
  ObjectSolidTetrahedron keeps its stored gradients sized by its own 5 points.
- The table keyed by all types: `SolidElementInfo` gains `abaqusName` and the four corners of the orientation;
  `builtTypes`, `TypeIndex`; `ElementInfo(nNodes)` with fast paths for 4 and 10, a type defined but not built raises
  ExudynNotImplementedError, another count ExudynValueError. `IntegrationRule`, the new `MassRule`, `ShapeFunctions`
  (the tetrahedra in `TetrahedronShapeFunctions`) and `PointShapeFunctions` dispatch on the type; quadrilateral faces
  raise in `FaceShapeFunctions`.
- The checks of Assemble through the table: the allowed point counts per type, the orientation by the corners of the
  table, the face ranges by `numberOfFaces`, the message of det J with the type and its Abaqus name.
- Test: the full suite before and after: all results equal as strings. Timing (a Tet10 ObjectSolidFEM of 3456
  elements and 432 single tetrahedra, full Newton, 1 thread, interleaved A/B): ODE2RHS 0.0732 s before, 0.0710 s
  after, jacobianODE2 0.426 s and 0.417 s; the single elements equal; the larger stack costs nothing measurable
  (noise about 15 percent).

### RG15.8.3 — Hex8 as ObjectSolidElement (2026-12-08, #3963)

- Done by a sub-agent in a worktree (venvP315), reviewed and taken over. By decision 1 of solidElements.md the new
  types are the single element `ObjectSolidElement`, the type from the number of nodes; Hex8 first.
- The kernel: `hex8Info` (Abaqus C3D8 order, the faces S1..S6 as Quad4 outward, the orientation corners 0, 1, 3, 4,
  8 (default) or 27 points, the mass with 27), `HexahedronRule` (the tensor Gauss rules through
  `EXUmath::SetGaussIntegrationRule`), `HexahedronShapeFunctions` (trilinear on [-1, 1]^3).
- One implementation of the single element, `src/Solids/SolidSingleElement.h` (namespace SolidObjects, templates on
  the object): reference data, forces, analytic and numerical Jacobians, mass and its inverse, distributed loads,
  shape functions, interpolation, strain energy, the outputs at the points and at a local position, the drawing of
  the faces of the table. CObjectSolidTetrahedron.cpp delegates to it and keeps the data node of the history,
  PostNewtonStep, the pressure faces and HistoryLocal; CObjectSolidElement.cpp is thin wrappers.
- The item: the parameters of ObjectSolidTetrahedron without the data node and the pressure faces, its outputs
  without HistoryLocal, local positions in natural coordinates. Assemble refuses another node count (4 or 10 point to
  ObjectSolidTetrahedron), a material with history ("available for the tetrahedra only", RG15.8.7 decides) and a
  negative orientation. Pressure and convection on the quad faces are not built (pressure as a load in RG15.10).
- The item is inserted before ObjectSolidFEM, so the generated type numbers of the parameter IDs of the items after it
  move by one (about 140 generated headers); they are not stored anywhere, scripts use the named IDs.
- Test model solidElementHex8Test.py: the patch test on 2x2x2 distorted Hex8 (constant stress to 1.3e-12 relative for
  MaterialSolidBasic, Neo-Hooke and linearKinematics, 8 and 27 points), a rigid rotation without energy, stress or
  residual, the analytic against the numerical Jacobian to 1e-7 for six material cases, the kinetic energy of the
  consistent and lumped mass, a history refused, the first bending eigenfrequency of a clamped block 1 x 0.2 x 0.2
  on 10x2x2 cells: Hex8 +7 percent and the Tet4 split +28 percent against TET10 (Hex8 locks in bending; +2 percent on
  20x4x4); mini example ObjectSolidElement.py; raytraced (the patch, a cantilever under gravity).
- Timing of the tetrahedra through the shared templates, interleaved A/B: no cost. The full suite: all earlier
  results equal as strings; after the takeover the full suite (543 test models, 131 mini examples), pytest, docs
  and checkAll in venvExuP313. Found by pytest after the takeover (the sub-agent's environment had none): the
  parameter conversion record lacked the new item (recorded, 9 rows added) and tools/itemDrawingReport.py did not
  read the drawing helper in src/Solids/SolidSingleElement.h (added to its helper files).

### RG15.7.17 — Measured free-free damping for reduced bodies (2026-12-09, #3964)

- Done by a sub-agent in a worktree, reviewed and taken over: `FEMmodel.ComputeFreeFreeDampingRatios` pairs damping
  ratios measured on the free body with the flexible free-free modes of the reduced body - the eigenmodes of the six
  rigid-body directions together with modeBasis, (R, Psi)^T M (R, Psi) and blockdiag(0, Psi^T K Psi), whose rigid
  modes have no modal part. Pairing by frequency (greedy, relative tolerance) or by the MAC of measured shapes at given
  nodes (`exudyn.analysis.PairModes`, rows with nan left out); returned: dampingRatios (None unpaired), the table of
  computed against measured frequencies, the accurate range (the highest eigenfrequency of the eigenmodes of the
  basis) with a warning for paired modes beyond it.
- `dampingModes='freeFree'` of `AddObjectFFRFreducedOrder` and `CreateFFRFReducedOrderObject`: every free-free mode
  gets its ratio, None the Rayleigh ratio alpha/(2 omega) + beta omega/2; the modal block of ComputeModalDampingMatrix
  on (M̄, K̄), the rigid motion undamped, the modes uncoupled; the rigid block from the stored Mtt, m chiUtilde and
  inertiaLocal.
- Found: with excludeRigidBodyMotion the reduced matrices are those of the body held at interface 0, so the
  `dampingRatios` of RG13.18.7 ('reduced', the default) do not reach the free-free modes - up to 3.9 times the measured
  ratios on the test beam. Rigid RBE2 end faces stiffen the free-free modes 3-4 of a coarse mesh by 1.7-2.4 %,
  independent of the number of eigenmodes.
- Test model freeFreeDampingTest.py: a free ObjectSolidFEM with Rayleigh damping as the measured body against the
  reduced HCB body (ratios to 1e-6, decay within the frequency errors); MAC pairing with permuted shapes and frequency
  errors; the warning beyond the range. Pytest test_PairModes. Taken over with the graphics reference of the mini
  example ObjectSolidElement (written by pytest, missing since the item was added; checked: the cube of 12 triangles).
- Open for the maintainer: 'freeFree' as the default of dampingModes; a basis without eigenmodes gives the accurate
  range 0 Hz, so every paired mode warns.

### RG15.8.4 — Hex20 in ObjectSolidElement (2026-12-09, #3965)

- Done by a sub-agent in a worktree, reviewed and taken over: Hex20 (Abaqus C3D20) in ObjectSolidElement - the
  20-node serendipity hexahedron, the midside nodes 8..19 in the Abaqus order, the faces as Quad8, 27 Gauss points by
  default and 8 as an option (C3D20R), the lumped mass by HRZ. The tables, the shape functions and the rule in the
  kernel; the checks of Assemble accept every built type except the tetrahedra, the error lists the built types.
- Test model solidElementHex20Test.py: Kronecker property, patch test on distorted cells 7e-12, rigid rotation,
  analytic against numerical Jacobians, mass 9e-16, zero-energy modes 6 with 27 points and 12 with 8 points as a single
  element, 6 in a mesh; the cantilever frequency of CreateBlockMesh 0.014 % below TET10 (0.14 % with 8 points).
- The 670 earlier results of the suite equal as strings.

### RG15.8.5 — Wedge6 and Wedge15 in ObjectSolidElement (2026-12-09, #3966)

- Done by a sub-agent in a worktree, reviewed and taken over: Wedge6 and Wedge15 (Abaqus C3D6, C3D15) in
  ObjectSolidElement - the triangle in (L1, L2) times the line in zeta, triangle and quad faces outward in the Abaqus
  order. WedgeRule takes 2, 6, 9 or 18 points (the triangle rule times the Gauss rule, the 6 triangle points Dunavant of
  degree 4); defaults 2 points for Wedge6 and 9 for Wedge15, 6 and 18 for the mass. The point field of 2 points is
  projected onto their line.
- Test model solidElementWedgeTest.py: Kronecker property, patch test 1.5e-12 and 8e-12, rigid rotation, Jacobians,
  mass 1e-15, initial stress field, zero-energy modes - Wedge6 with 2 points has 7 as a single element (one spurious)
  and 6 in a mesh; the cantilever frequency +3.8 % for Wedge6 (+7.1 % with 6 points) and -0.07 % for Wedge15 against
  TET10.
- The 670 earlier results of the suite equal as strings.

### RG15.8.6 — Pyramid5 in ObjectSolidElement (2026-12-09, #3967)

- Done by a sub-agent in a worktree, reviewed and taken over: Pyramid5 (Abaqus C3D5) in ObjectSolidElement - the
  hexahedron collapsed into the apex (base nodes at (+-1, +-1, -1), apex at (0, 0, 1)), integrated with the hexahedron
  rule, 8 points by default, 27 as an option and for the mass; it shares its square face with a Hex8 and conforms to
  it. At the apex the mapping is singular: the strain and the stress there come from the field of the points (points
  with c >= 1-1e-12), the history path unchanged to the bit.
- Test model solidElementPyramidTest.py: Kronecker property, patch test 1.9e-12, also mixed with Hex8 and at the apex,
  rigid rotation, Jacobians, mass 9e-16, 6 zero-energy modes; the cantilever frequency 11 % above TET10, between Hex8
  and Tet4; 8 and 27 points equal to 1e-13.
- Open: the face numbering of the pyramid follows exudyn.FEM, not checked against Abaqus C3D5 (a limitation in the
  description). The 673 results of the suite equal as strings.

### RG13.18.8 — The cleanup review of exudyn.analysis (2026-12-09, #3974)

- The cleanup review of RG13.18 (CODING_STYLE.md, Working principles): no dead private functions, no stale
  remarks in the modules. Found: `_InputChannels` of analysis.linear and `_ActuatorLoads` of solver.py parsed and
  checked the input loads with the same code - now one `_LoadChannels` in solver.py; ComputeActuatorLoads and
  SolveKinematic accept `'name'` in the dict form, as the inputs of the linear analysis. The 678 results of the suite
  equal as strings.
- The design note analysisMethods.md (672 lines, the specification of every function, now in the docstrings) reduced
  to what is open: the second version of the state space (ODE1 coordinates, base excitation, the steady motion and
  with it the linear unbalance response), the check of the ISO 2631 tables, what is not proposed. The scope, the
  files, the conventions, what the package reuses, how the modules work and the decisions moved to
  docs/dev/internals/analysisPackage.md; the links of FEMredesign.md, kinematicsInverseDynamics.md and
  nonlinearDynamicsTools.md point there. RG13.18 closed.

### RG1.9.8 — test_extensionAnnotations on Python 3.14 and later (2026-12-09, #3968)

- Done by a sub-agent in a worktree, reviewed and taken over: test_extensionAnnotations compares the return
  annotations after turning `A | B`, as Python 3.14 and later print a union, into `Union[A, B]`; a unit case checks
  both forms and that the order still counts. Checked in 3.12, 3.14 and 3.15; the full test passes in venvP314.

### RG1.9.7 — definitions/README.md: the lists of a description (2026-12-09, #3969)

- Done by a sub-agent in a worktree, reviewed and taken over: the list rule of definitions/README.md, *Writing a
  description*, still said `\bi ... \item ... \ei`, which checkDefinitions rejects. It now says what the converter
  does: Markdown `- ` and `1. ` lists, flat because the indentation outside code is removed - an indented line
  continues the item, a sub-list joins the list, a display formula or a code block ends it (checked with ConvertText).

### RG15.7.19 — dampingModes='freeFree' as the default; the accurate range of a basis without eigenmodes (2026-12-09, #3972)

- Done by a sub-agent in a worktree, reviewed and taken over: `dampingModes='freeFree'` is the default of
  AddObjectFFRFreducedOrder and CreateFFRFReducedOrderObject; modalDampingTest and femModalToolsTest pass
  `'reduced'`, results unchanged. No result of 1.14.6 changes: dampingRatios came after it.
- ComputeFreeFreeDampingRatios returns `'residuals'`, the residual of each free-free mode in the full matrices in the
  energy norm, r^2 = f^T (K + sigma M)^-1 f / (x^T K x) with f = K x - omega^2 M x (ties as constraints, one sparse
  factorization per call). Found: the Euclidean residual proposed is 0.55 to 1.0 for every mode on the test beam, as
  the rigid RBE2 faces put large forces into K x; r^2/2 estimates the relative frequency error to about 10 % of it
  (HCB: 0.11-2.44 % true against 0.11-2.02 % estimated; static modes only: 1.13, 1.93, 25.5 % against 1.11, 1.90, 25.7 %).
- Without eigenmodes, the accurate range ends at the last of the lowest modes estimated within 5 % (about the
  uncertainty of measured damping ratios), said so in the table and the warning; freeFreeDampingTest case (4), its
  result unchanged.

### RG15.8.11 — reducedIntegration of ObjectSolidElement (2026-12-09, #3973)

- Done by a sub-agent in a worktree, reviewed and taken over: `ObjectSolidElement.reducedIntegration`, with
  `reducedPoints` in the table of the types and the precedence numberOfIntegrationPoints > reducedIntegration >
  default. The full rule is the default of every type (maintainer): Wedge6 now 3x2 points; the reduced rules Hex20
  2x2x2 (C3D20R), Wedge6 1x2, Wedge15 3x2, Wedge15 keeping 3x3 as its full rule. Hex8 and Pyramid5 refuse the flag (no
  hourglass control), the flag together with numberOfIntegrationPoints is refused at Assemble; ObjectSolidTetrahedron
  unchanged.
- Spurious modes of a single element with the reduced rule: Hex20 6, Wedge6 1, Wedge15 3; none in a 2x2x2 block (a
  Hex20 block with one cell over its height keeps them, in the limitations). Hex20 reduced: cantilever frequency
  0.10036 against 0.10048.
- solidElementWedgeTest.py changes from 0.20471892186327295 to 0.20808458612671016 with the default of Wedge6, as
  intended; new test solidElementReducedIntegrationTest.py.

### RG15.8.7 — What stays with the tetrahedra, and the outputs per type (2026-12-09, #3975)

- Done by a sub-agent in a worktree, reviewed and taken over: the history materials (LawPlasticityJ2,
  LawViscoelasticMaxwell, MaterialSolidUser with history variables) stay refused for ObjectSolidElement, as section 4
  of solidElements.md decided; the message at Assemble names the type; `StrainPlasticLocal` at the integration points
  raises for objects without that output, where it returned zeros. Enabling them would need a data node on the object;
  left for an ObjectSolidFEM of several types.
- `exudyn.cUtilities.SolidMeshNodalOutputs` takes meshes of all seven types with their default rules.
- New test solidElementOutputsTest.py: every output at nodes (the pyramid apex included) and points, the energies and
  the initial stress as a field, for each type and rule, to 1e-12; SolidMeshNodalOutputs against the averaged element
  outputs to 1e-13; the refusals. All other results unchanged. The comment of PYRAMID5 in SolidElementTypes.h says
  the faces are those of Abaqus (#3970).

### RG15.10.2 — LoadSurfacePressure on MarkerSuperElementSurface (2026-12-09, #3976)

- Done by a sub-agent in a worktree, reviewed and taken over: LoadSurfacePressure with `exu.PressureMode` (Reference,
  BodyFixed, Follower) and a loadUserFunction that returns the pressure, not scaled by the load factor; `GetLoadValues`
  and SensorLoad give the pressure without the load factor, as LoadCoordinate does.
- New CMarker virtuals `GivesSurfacePressure` (a reason string for the error at Assemble), `ComputeSurfacePressure` and
  `GetSurfaceFacePositions`, implemented in MarkerSuperElementSurface for faces of 3 or 6 nodes through
  `Solids::FacePressureForces`; the forces come from new branches in CSystem, the follower stiffness is added
  analytically as triplets in JacobianODE2Loads, its sign checked against a finite difference and against the
  system-wide numerical Jacobian (3e-8).
- BodyFixed on ObjectFFRF and ObjectFFRFreducedOrder is refused as a ModelError until RG15.10.3.
- `FEMmodel.GetSolidElementFaceNodes` turns `[element, face]` rows into outward faces of 3 or 6 nodes.
  solidFEMPressureTest and solidFEMLinearStiffnessTest moved to the load (5.5e-15 relative, the sum in another order).
- New loadSurfacePressureTest (modes, Jacobian, load factor, refusals) and the mini example LoadSurfacePressure.py;
  symbolicUserFunctionSignaturesTest +1 for the new signature. All other results unchanged.

### RG15.10.4 — MarkerNodesSurface; the pressure parameters of the solids removed (2026-12-09, #3977)

- Done by a sub-agent in a worktree, reviewed and taken over: MarkerNodesSurface, faces of 3 or 6 point nodes (Position
  nodes with 3 ODE2 coordinates) as indices into `nodeNumbers`, so that the FEMmodel node list and the rows of
  `GetSolidElementFaceNodes` are usable as they are; LoadSurfacePressure with Reference and Follower and the analytic
  follower stiffness on it, BodyFixed and faces of 4 or 8 nodes refused.
- No contact surface: `ComputeSurfaceData` and `ClosestSurfacePoint` refuse with a clear message;
  `NumberOfSurfacePatches` gives the face count for the drawing of the load.
- `pressureFaces`, `pressures` and `followerPressure` removed from ObjectSolidTetrahedron and ObjectSolidFEM:
  definitions, C++ (`elementFacesStart`, `AddElementPressures`, `AddPressureTerms`, `Solids::AddFacePressure`, the
  checks) and docs; the convection faces unchanged. revisions.md has the break entry with the migration.
- solidPressureTest moved to the marker, its result unchanged, with a part for the refusals; the single tetrahedron
  under a follower pressure matches the ObjectSolidFEM version. New mini example MarkerNodesSurface.py. The design
  note surfacePressure.md says what is built.
- Found: `mbs.GetMarker` fails for MarkerSuperElementSurface and five other markers without `GetTypeName`.

### RG13.18.9 — The ISO 2631 weighting parameters checked; linearizationCoordinates (2026-12-09, #3978)

- The parameters of the frequency weightings in comfort.py checked against the table of ISO 2631-1 as reproduced in
  the literature (screenshots of the maintainer): all agree; the tables round f6 of Wk (3.35 Hz) and of Wj (5.32 Hz)
  to 3.3 and 5.3 Hz, f5 of Wf (0.0625 Hz) to 0.06 Hz. The factors computed from them agree with the weighting factors
  tabulated at third-octave frequencies to 1e-3 (Wk 0.482 at 1 Hz, 1.054 at 6.3 Hz; Wd 1.011 at 1 Hz, 0.253 at 8 Hz);
  iso2631ComfortTest checks 14 of them, its result unchanged. The open point of analysisMethods.md closed.
- The result key `referenceCoordinates` of ComputeLinearStateSpace is `linearizationCoordinates`; its description says
  that q0 are the ODE2 coordinates as `GetODE2Coordinates` gives them, relative to the reference coordinates of the
  nodes. The function is new in 1.15, so no deprecation.

### RG4.75 — mbs.GetMarker for every marker type (2026-12-09, #3979)

- MarkerRigidCurve, MarkerRigidSurface, MarkerShellSurface, MarkerSuperElementSurface, MarkerBeamCurve and
  MarkerSuperElementCurve had no `GetTypeName` in their definitions, so `mbs.GetMarker` raised an InternalError; the
  function added to the six definitions.
- New pytest `test_everyItemDictionaryCanBeRead` in test_inspectOutputVariables.py: every object, node, marker, load
  and sensor of every mini example gives its dictionary with its type.

### RG4.76 — ObjectMass1D drawn with its referenceRotation (2026-12-09, #3980)

- The drawing of ObjectMass1D used the unit matrix as the rotation of its graphicsData; it uses the referenceRotation,
  in the drawing with and without contour colors; the drawing description says so.
- New test mass1DDrawingTest.py: a brick along the local x-axis, the mass moving along global z, is drawn along z at
  the position of the mass (SC.renderer.GetGraphicsData).

### RG15.7.7 — NGsolve as a backend of the FEMmodel functions (2026-12-09, #3988)

- Done by a sub-agent in a worktree, reviewed and taken over: `ComputeEigenmodes`, `ComputeHurtyCraigBamptonModes` and `ComputePostProcessingModes`
  take `backend='native'` (default) or `'ngsolve'`.

Found:
- `ComputeEigenmodesNGsolve` ran 40 iterations of PINVIT from a random start (`SetRandom`) with the preconditioner of
  `K + 1e6 M`, a shift that depends on the units: on a coarse block (E = 1e6, rho = 1000) the first frequencies were up
  to 8 percent off the converged ones and differed in every run (6.66/7.13 Hz against 6.75/6.86 Hz, converged 6.585 Hz
  twice). Its results were not reproducible, so "unchanged" could not be kept for it.
- The old NGsolve HCB (RBE2 only) was used by no test and no example.
- The NGsolve stress modes (`gfStress.Set` in the nodal space) equal those of the C++ code of #3939: 5.6e-16 (Tet4),
  1.5e-14 (Tet10) relative; the comparison of L3 that had not been made.
- The threads of NGsolve are not bitwise reproducible: two calls differ by 1e-13.
- `TaskManager()` costs 3 ms to enter; per single solve of ARPACK that made a small mesh 15 times slower.

Done:
- `linearAlgebra.py`: `_NGsolveFactorize` (scipy matrix by `CreateFromCOO`, `Inverse(inverse='sparsecholesky')`, the
  solves by `MultiVector`), `backend` on `_Factorize`, `_SaddlePointSolve`, `_SmallestEigenvalues` (without a solve:
  `K - sigma M` with sigma on the negative axis, as K of a free mesh is singular), `_CheckBackend`, `_ImportNGsolve`
  (ImportError naming the function).
- `CMS.py`: `backend` through `_FixedBoundaryModes`, `_ConstrainedInterfaceModes`, `_MixedInterfaceModes`,
  `_TiedEigenmodes`; so all interface types, mixed interfaces and ties work with NGsolve, on any mesh (the NGsolve forms
  are not needed). `ComputeEigenmodes` got `verbose`. `ComputePostProcessingModes(backend='ngsolve')` uses the `fes`
  of `ImportMeshFromNGsolve`.
- `ngsolveInterface.py`: `ImportMeshFromNGsolve` keeps `fes` and the node array in `fem._ngsolve` (checked by identity
  of the node array; Transform, Merge, LoadFromFile give a ValueError) and stores its materials by `SetMaterial`; the
  three `...NGsolve` functions are thin wrappers of the backend (bfM, bfK, maxEigensolveIterations unused); the old
  NGsolve HCB code (150 lines) removed.
- Timing, Tet10 block with 23297 nodes (69891 coordinates), 32 threads: ComputeEigenmodes 25.8 s / 4.9 s,
  HCB RBE2 25.1 s / 4.4 s, RBE3 25.5 s / 5.5 s, FlexibleIE 26.6 s / 5.6 s (native / ngsolve); agreement 1.7e-12
  (HCB eigenvalues), 1e-12 (static modes), 5e-9 (free modes: native factorizes the singular K). Stress modes 0.07 s
  (C++) against 1.6 s (NGsolve). Below about 1000 coordinates ngsolve is slower (0.08 s against 0.02 s).
- Test model NGsolveBackendTest.py (optional package ngsolve): block mesh eigen/HCB (RBE2+RBE3) both backends,
  NGsolve mesh of two materials: stress modes, kernel matrices against NGsolve matrices, the wrappers, refusals.
  Result 3.763503655505989 (sum of 4 free-free frequencies in kHz of the native backend + failed checks).

### RG15.8.12 — enforceFullIntegration instead of reducedIntegration (2026-12-09, #3982)

- Done by a sub-agent in a worktree, reviewed and taken over: `ObjectSolidElement.reducedIntegration` (#3973, never released) removed without
  deprecation, `enforceFullIntegration` (default False) added. `SolidElementInfo` has `defaultPoints` (the rule for
  numberOfIntegrationPoints = 0) and `fullPoints` (the full rule) instead of `defaultPoints`/`reducedPoints`;
  `Solids::NumberOfPoints(nNodes, numberOfIntegrationPoints, enforceFullIntegration)`; the check refuses the flag
  together with numberOfIntegrationPoints (the refusal of the flag for Hex8 and Pyramid5 is gone: their full rule is
  their only one). `ObjectSolidTetrahedron` answers `EnforceFullIntegration() = false`, its default is its full rule.
- The defaults, verified by the zero eigenvalues of the stiffness (six are the rigid body modes) of a single affine
  element and of affine and distorted blocks of `CreateBlockMesh`:

  | rule | one element | one cell | a row of 2, 3, 4 cells | 2x2x1, 3x3x1, 5x1x2, 2x2x2, 10x2x2 cells |
  |---|---|---|---|---|
  | Hex20 8 points | 12 | 12 | 9; 8 to 10; 10 to 11 | 6 |
  | Wedge6 2 points | 7 | 6 (two wedges) | 6 | 6 |
  | Wedge15 6 points | 9 | 7 affine, 6 distorted | 6 | 6 |
  | every full rule | 6 | 6 | 6 | 6 |

  Hex20: default 2x2x2 (C3D20R) as proposed - its spurious modes stay in a single element and in a row of elements
  (one cell in two directions), none with two cells in two directions; documented as a limitation, such a model takes
  enforceFullIntegration. Wedge6: the 1x2 rule has one spurious mode as a single element, so its default stays the
  full 3x2 rule (the brief's criterion; in every mesh of two or more wedges it has none). Wedge15: 3 spurious modes as
  a single element and one in a cell of two affine wedges, so the full 9-point rule. Hex8, Pyramid5: the full rule.
  Effective change of the defaults: Hex20 only (27 -> 8 points); also for `SolidMeshNodalOutputs` of Hex20, which uses
  the default rule of the type.
- Tests: solidElementReducedIntegrationTest.py rewritten (default, full and reduced rule per type, the zero-energy
  modes, Hex20 default = 8 points to the bit, a row of Hex20 with spurious modes and without them by
  enforceFullIntegration, the refusal with numberOfIntegrationPoints); result unchanged (0.10035560482774643, the bending
  eigenfrequency of Hex20 with 8 points, now the default). solidElementHex20Test.py: the bending eigenfrequency with
  enforceFullIntegration=True as its result (unchanged 0.1004801018923741), the default rule checked softer and within
  0.2 percent of Tet10, one Jacobian case with enforceFullIntegration instead of 8 points. solidElementWedgeTest.py:
  reducedIntegration=True -> numberOfIntegrationPoints=2, results to the bit. parameterConversionReference.txt
  re-recorded (the parameter renamed).
- Gates in venvP311: build ok; regenerate clean after the commit; runTestSuite --parallel: 547 of 550 ok, the three
  of SerialTests() (Hex20, Wedge, ReducedIntegration) off by 2e-13 to 4e-12 in parallel as known; the serial run gives the same three
  (the numpy 2.4.6 / OpenBLAS 0.3.31 of venvP311 against 2.5.5 / 0.3.34 of the reference environments, which
  reproduce the references exactly); checkAll: only the known solver.py __all__ order; pytest not installed in venvP311.

### RG15.8.8 — the FEMmodel functions per type and meshes of several types, first part (2026-12-09, #3984)

- Done by a sub-agent in a worktree, reviewed and taken over: the element numbers of a mesh count the elements of all
  blocks of `fem.elements` in their order, in a block the types in their order - the numbering that
  `ImportFromAbaqusInputFile`, `ExportToAbaqusInputFile`, `Merge` and the element and surface sets used already.
  New `FEMmodel.GetSolidElementsByType(elementSet)` -> `{type: (elementNumbers, elements)}`; in an element set the
  numbers are the positions in the set (as the rows of `GetSolidElements(elementSet)` were). `GetSolidElements` takes
  every type for a mesh of one type (before: Tet4 and Tet10 only), raises for several types naming them, and takes
  `elementType`. `GetSolidElementFaces` gives the faces S1, S2, ... of every type, from a Python table
  `_solidElementFaces` in `mesh.py` (the same as `SolidElementTypes.h`; corners then mid nodes, outward of a
  positive element). The tetrahedral results are the same as before (the same faces, rows and order).
- `CreateSolidFEM`: one `ObjectSolidFEM` per tetrahedral type (as before for a tetrahedral mesh, same return value)
  and one `ObjectSolidElement` per element of the other types on the same nodes; for a mesh with other types it
  returns the list of the objects (the ObjectSolidFEM first, then the elements in the order of the element numbers);
  lumpedMass, linearKinematics, meanDilatation, numericalJacobian go to both, enforceFullIntegration and activeElement
  to the elements, numberOfIntegrationPoints to the ObjectSolidFEM; the parameters of the tetrahedra only (history
  nodes, initialTemperature, initialStress, temperature, convection) are refused for a mesh with other types.
- `ComputeMassAndStiffnessMatrices` takes such meshes through CreateSolidFEM, with a new argument
  `enforceFullIntegration`; `ComputePostProcessingModes` calls `SolidMeshNodalOutputs` per type and weights the nodal
  averages of the types by their number of elements at the node (the element materials per type by the element
  numbers). The mesh generators (`CreateExtrudedMesh`) add the surface sets of their node sets for every type (before
  for Tet4 and Tet10 only).
- `GetSolidElementFaceNodes`, `TieSurfaces` and `GetEmbeddedPoint` refuse the other types explicitly (before they
  raised "no Tet4 or Tet10 elements"); GetSolidElementFaceNodes follows in RG15.10.5.
- Test femSolidElementTypesTest.py (0.37 s): a bar of a Hex8, a Wedge6 and a Pyramid5 block merged at their common
  quad faces (71 nodes, 72 elements): the elements per type and their numbers, the faces per type and in an element
  set, the mass of the matrices to 1e-12, 6 zero-energy modes, the patch test of a homogeneous deformation at the 13
  inner nodes (relative force 1.1e-14, also across the faces between the types), the first bending eigenfrequency
  1.147 Hz against Euler-Bernoulli 0.914 Hz (coarse, Hex8 and Wedge6 lock), the postprocessing modes of the
  homogeneous deformation against Hooke's law (2e-13), CreateSolidFEM with 72 ObjectSolidElement: the static tip
  deflection against the matrices to 4e-13; a mesh of Tet4 and Hex8 apart: ObjectSolidFEM + 2 ObjectSolidElement,
  mass, 12 zero modes, the heat equation refused; the surface sets bottom/top (S1/S2) of an extruded Hex20 mesh.
  Result: the tip deflection of the static solver, 0.005060184827540782 (not an eigenfrequency, which moves by 1e-12
  between numpy builds). Raytraced: the deflected bar, deformation x20, looked at.
- Gates in venvP311: build ok; regenerate clean after the commit; runTestSuite --parallel 548 of 551, the three
  numpy-sensitive solidElement tests of SerialTests() off by 2e-13 to 4e-12 as in step RG15.8.12 (numpy 2.4.6 /
  OpenBLAS 0.3.31 of venvP311 against 2.5.5 / 0.3.34 of the reference environments, which reproduce them exactly);
  checkAll only the known solver.py order; pytest not installed in venvP311.
- Open, the steps RG15.8.13 - `GetEmbeddedPoint` for Hex8, Hex20, Wedge6, Wedge15, Pyramid5 (the shape
  functions of `SolidShapeFunctions.h` bound in `exudyn.cUtilities`, a Newton inverse map); RG15.8.14 -
  `TieSurfaces` with quad master faces (Quad4, Quad8 shape functions, Newton inverse map on the face).

### RG15.10.5 — LoadSurfacePressure on the quadrilateral faces (2026-12-09, #3985)

- Done by a sub-agent in a worktree, reviewed and taken over: `Solids::FaceShapeFunctions` has the bilinear (4 nodes) and
  serendipity (8 nodes) quadrilateral on [-1,1]^2, corners counterclockwise from outside, then the mid nodes of the edges
  0-1, 1-2, 2-3, 3-0 (the order of the face table of `SolidElementTypes.h`); `FacePoints(nf, massMatrix)` chooses the
  rule: 1 point (Tri3), 6 Dunavant points (Tri6), 2x2 Gauss (Quad4), 3x3 Gauss (Quad8) - exact for every face of 4, 6
  and 8 nodes, also warped or curved (the integrand of the force is of degree 2 and 5 in each direction for Quad4 and
  Quad8); `FacePressureForces` and `FaceMassMatrix` use it, the follower stiffness is the same formula as for the
  triangles. The ExudynNotImplementedError for quad faces is gone.
- The markers: `MarkerNodesSurface` and `MarkerSuperElementSurface` accept faces of 3, 4, 6 or 8 columns. On
  `MarkerSuperElementSurface` the quadrilaterals are for the pressure only: `ComputeSurfaceData` and
  `ClosestSurfacePoint` refuse them (the contacts), `Assemble` refuses them with patchType = 1. The load draws its
  arrow of a quad at the centre of the corners, normal along the cross product of the diagonals.
- Decision on the face storage (surfacePressure.md section 6): one face size per marker - `faces` stays a rectangular
  MatrixI, `NodesPerFace()` its columns; a surface of triangles and quadrilaterals (wedges, pyramids, mixed meshes) is
  two markers with a load each. Padding with -1 would have needed the size per row in every user of `faces` (drawing,
  contact patches, Jacobians) for a rare case.
- `FEMmodel.GetSolidElementFaceNodes(faces, elementSet=None, nodesPerFace=None)` works for every element type (the
  rows [element, face] with the element numbers of GetSolidElementsByType), reverses the cycle for negatively oriented
  elements (corners and mid nodes), refuses faces of several sizes without `nodesPerFace`, which selects one size.
- Test solidQuadPressureTest.py (0.33 s): (1) blocks 2x2x2 of Hex8, Hex20, Wedge6, Wedge15, Pyramid5 (MarkerNodesSurface
  on ObjectSolidElement, by face size) and Tet10 (MarkerSuperElementSurface on ObjectSolidFEM), pressure on x = L,
  symmetry conditions: the uniaxial-stress displacement field at all nodes to 4e-17; (2) the pressure on all faces of
  a single Hex20 and Wedge15 (tri6 + quad8 markers), undistorted, mirrored (negatively oriented, the reversed faces),
  distorted: resultant and moment below 6e-16, sum x.f = -3 p V to 1e-15 (V = 1, 0.5); (3) the follower stiffness of
  deformed Neo-Hooke blocks of Hex8, Hex20, Wedge15 and of quadrilaterals on the mesh nodes of a Tet4 ObjectSolidFEM
  against doSystemWideDifferentiation: difference 1.6e-6 to 2.8e-6 relative to the follower stiffness, which is 1 to 6
  percent of the Jacobian; (4) refusals (quads with patchType = 1, two face sizes without nodesPerFace). Result: failed
  + u_x of the Hex20 block at x = L, -0.0023999999999999577 (= -p L / E). Raytraced: a Hex20 and a Wedge15 cantilever
  under a follower pressure on their top faces (quad8 and tri6) before and after the static solve, looked at.
- solidPressureTest.py: its refusal of "a face of 4 nodes" is now one of 5 nodes; result unchanged.
- Docs: definitions of MarkerNodesSurface, MarkerSuperElementSurface, LoadSurfacePressure, the limitation of
  ObjectSolidElement (no pressure clause), theorySolids.md, revisions.md (the LoadSurfacePressure entry, #3985),
  surfacePressure.md section 6 (built, the decision), solidElements.md, internals/solidTetrahedra.md.
- Gates in venvP311: build ok; regenerate clean after the commit; runTestSuite --parallel 549 of 552, the three
  numpy-sensitive solidElement tests of SerialTests() as in RG15.8.12; checkAll only the known solver.py order; pytest
  not installed in venvP311.

### RG15.10.3 — BodyFixed pressure on ObjectFFRF and ObjectFFRFreducedOrder (2026-12-09, #3986)

- Done by a sub-agent in a worktree, reviewed and taken over: `MarkerSuperElementSurface` gives the pressure with `pressureMode = BodyFixed` on
  the floating frame bodies, the faces at $\pv_\mathrm{f} + \Am_\mathrm{f} \xv_{k,\mathrm{ref}}$ of the reference
  mesh node positions in the frame, through the Jacobians of the current mesh node positions (frame force, torque and
  modal forces), as the contacts use them. `Reference` and `Follower` are refused there at Assemble with the object and
  the mode named (maintainer 2026-12-09: small deformation), `BodyFixed` stays refused on the bodies without a frame.
- The Jacobian of `BodyFixed` is the numerical path of the loads in `JacobianODE2Loads` (forward differences of
  `numericalDifferentiation`, with the Lie group handling of the rotation nodes), not a central difference inside the
  marker: the branch of the analytic follower stiffness is skipped for `BodyFixed`. At a frame turned by 30 degrees
  it agrees with the system-wide numerical Jacobian to 1.7e-12 (ObjectFFRFreducedOrder) and 4.8e-13 (ObjectFFRF),
  relative; the frame part is 6.5e-3 and 2.2e-4 of the largest entry. No analytic version - the load is one task of
  the load loop and was not measured slow.
- loadSurfacePressureFFRFTest.py: a free block 1 x 0.2 x 0.4 of 48 TET10, E = 1e7, spinning at pi rad/s about z,
  p = 2000 on the face y = h/2, so that the force turns with the block and drives its center of mass on
  $(a/\omega)(t - \sin\omega t/\omega, -(1 - \cos\omega t)/\omega)$. At t = 1 the deviation from this rigid curve is
  9.1e-4 (ObjectFFRFreducedOrder, 8 modes), 8.9e-4 (ObjectFFRF) and 1.4e-3 (ObjectSolidFEM with Follower) of a path of
  3.8 m; with E = 1e8 it is 10 times smaller (9.3e-5, 9.2e-5, 1.4e-4) and with a 4 times smaller step it stays, so it
  is the deformation (the spin of the undeformed block starts a centrifugal vibration and changes its inertia), not
  the time integration. Newton: no difference with and without computeLoadsJacobian in this model (1409 iterations,
  12 Jacobians, the mass dominates). Raytraced at t = 0 and t = 1: after the half turn the arrows sit on the bottom face
  pointing into the block.
- The description of LoadSurfacePressure said that the follower stiffness needs computeLoadsJacobian, with the static
  solver on by default. Checked on the clamped Neo-Hooke cube (Follower, the pressure ramped in 1 s, 2 s): with
  `timeIntegration.computeLoadsJacobian = 0` p = 100 and density 1e-3 needs 1744 Newton iterations and 200 Jacobians
  against 918 and 2; p = 300 to 500 diverges to 6.6e4 to 1.8e8 while the solver does not stop, with 1 it converges in
  930 to 1430 iterations. The description now says that a dynamic Follower or BodyFixed pressure needs
  `timeIntegration.computeLoadsJacobian = 1` (off by default) and why; the warning is RG13.19.

### RG13.19 — The solvers warn about combinations that likely converge badly (2026-12-09, #3981)

- Done by a sub-agent in a worktree, reviewed and taken over: `CSolverBase::CheckConvergenceWarnings`, called in `InitializeSolverPreChecks`
  after `CheckConstraintLevels` (#3861), gives a `PyWarning` of the event `solver.loadsJacobian` (counted in
  `exudyn.diagnostics.warnings`, suppressed by `exudyn.config.suppressWarnings` as every warning) for the
  `LoadSurfacePressure` with `pressureMode` `Follower` or `BodyFixed` that the Newton iteration does not differentiate.
  One warning per run, listing the load numbers; it names the solver, the loads, the setting to change
  (`timeIntegration.computeLoadsJacobian = 1`, or `staticSolver.computeLoadsJacobian = True`) and the switch.
- The switch: `simulationSettings.convergenceWarnings` (True by default), in `simulationSettings` itself as CLAUDE.md
  says for a new setting; no similar setting existed (`checkInitialConstraints` and `checkConstraintDrift` of
  `timeIntegration` are checks of the state, not of the settings). A new virtual `DifferentiatedLoads` of the solvers
  says which loads the Newton iteration differentiates: -1 explicit solvers (no warning), static solver 1 with
  `computeLoadsJacobian` (default) or the system-wide differentiation, else 0; the implicit second order solvers and the
  implicit Runge-Kutta methods 0, 1 or 2 (computeLoadsJacobian 3 and 4: only the loads with a user function), 1 with
  the system-wide differentiation. The kinematic solver sets `computeLoadsJacobian` in its own copy and never warns.
- Why the case is real (RG15.10.3): the clamped Neo-Hooke cube under a ramped Follower pressure needs 1744 instead of
  918 Newton iterations at p = 100 and diverges to 1e5-1e8 at p = 300 to 500 without the follower stiffness, while
  the solver reports success.
- convergenceWarningsTest.py: a clamped TET4 cube with a Follower pressure; the dynamic solver warns once with the text
  checked; none with computeLoadsJacobian = 1, with 3 for a load with a user function, with convergenceWarnings =
  False, with Reference, for the static solver by default and for RK44; one with 3 without a user function and for
  the static solver with computeLoadsJacobian = False. Of the other test models only solidFEMLinearStiffnessTest gave
  it (4 times): it initializes the implicit solver with the default settings and passes computeLoadsJacobian=1 to
  ComputeJacobianODE2RHS itself - a false alarm of that pattern; its settings now set computeLoadsJacobian = 1, result
  unchanged. parameterConversionReference.txt re-recorded for the new setting; diagnosticsBaseline.json not rewritten
  (the suite reports warnings.solver.loadsJacobian 0 -> 3 as a remark).
- The other cases of the same kind, surveyed and not implemented (proposals):
  - `LoadForceVector` / `LoadTorqueVector` with `bodyFixed=True` on rotating bodies, dynamic without
    `computeLoadsJacobian`: the force turns with the body; 18 test models and examples use bodyFixed, mostly drones
    and vehicles whose mass dominates - a warning would be noise; recommended only as a hint in the descriptions.
  - `LoadDistributed` with `Centrifugal` or a field that depends on the position or velocity, and
    `LoadMassProportional` on bodies whose mass load is not constant (ObjectFFRF, ObjectFFRFreducedOrder with a frame
    rotation - `MassProportionalLoadIsConstant` false), without computeLoadsJacobian: the same mechanism; recommended as
    the next case of the same check (Centrifugal clearly, a user function field not).
  - Loads with a user function that reads the state (feedback control): cannot be detected; the descriptions point to
    `AddODE2LoadDependencies` and computeLoadsJacobian 3/4 - no warning.
  - Static solver with `staticSolver.newton.useModifiedNewton` and Follower: covered by the existing Jacobian
    updates; no warning.
  - Connectors with user functions: their Jacobian is numerical anyway (no setting skips it) - no case.
  - Explicit solvers with constraints: already warned (`solver.explicitConstraintsIgnored`).

### RG15.7.20 — accuracyTolerance of ComputeFreeFreeDampingRatios (2026-12-09, #3983)

- Done by a sub-agent in a worktree, reviewed and taken over: `FEMmodel.ComputeFreeFreeDampingRatios(..., accuracyTolerance=0.05)`, the
  largest relative frequency error, estimated as r^2/2 from the energy-norm residual, of a free-free mode within the
  accurate range of a basis without eigenmodes; it replaces the fixed 5 %. The text of the range in the table and in
  the warning names the tolerance; the docstring and theoryModal.md say it, revisions.md extends the entry of #3964.
- Test: freeFreeDampingTest case (4) with accuracyTolerance=0.27: the estimated errors of the lowest modes 1.1, 1.9,
  25.7, 13.4, 29.6 % end the range at the fourth mode (2918 Hz), all four measured modes within, no warning. Result
  unchanged (0.8842136577466476).
- Gates (venvP315): build; suite --parallel all 546 test models and 133 mini examples successful; pytest all pass
  except four models of optional packages missing in venvP315 (ngsolve, h5py); checkAll (solver.py `__all__` order).

### RG15.7.14 — Inertia relief, free-interface modes and the mean-axis conditions (2026-12-09, #3987)

- Done by a sub-agent in a worktree, reviewed and taken over: three methods of the FEMmodel (CMS.py), on the machinery of RG15.7.4:
  - `ComputeInertiaReliefModes(loadVectors, appendToBasis=True)`: K x = P F, P F = F - M R (R^T M R)^-1 R^T F, with the
    six rows R^T M as constraints in one `_SaddlePointSolve` (rows scaled to max|diag K|, as for RBE3), so no support
    is needed - the design's `support` is left out; against the solution with a statically determinate support (3 + 2
    + 1 coordinates of three corners) freed from its rigid part: 1.2e-13. A load balanced by the rigid-body inertia
    alone (gravity, |P F| <= 1e-12 |F|) is refused. The ties of TieSurfaces join the constraints (`_ComponentAnchors`);
    checked by hand on the tied mesh of tieSurfacesTest: the same frequencies as the mesh of one piece, ties fulfilled.
    The modes are scaled to the largest displacement 1, appended to modeBasis or becoming it (type
    'InertiaReliefModes', no eigenvalues).
  - `ComputeFreeInterfaceModes(interfaces, nEigenModes, computationMode=RBE3, useSparseSolver=True,
    interfaceFields=(), verbose=False)`: the free-free eigenmodes of ComputeEigenmodes (6 excluded) and the residual
    modes: the inertia relief of the columns of C^T of `_InterfaceConstraintMatrix` (the RBE3 rows, the field rows of
    FlexibleIE), mass-orthogonalized against the eigenmodes (twice), dependent ones left out (1e-10), and turned into
    the Ritz vectors of their span - all modes mass-orthonormal and stiffness-orthogonal, so the reduced body has the
    free-free frequencies of the eigenmodes exactly; the rigid part removed once more for round-off. Herting and Rubin
    span the same space (S5), one function serves both. `useSparseSolver` instead of the design's `backend`; RBE2 and
    PolynomialIE refused (a rigid interface is not free). The eigenmodes come first, then the residual modes;
    eigenValues are those of the eigenmodes (the accurate range of ComputeFreeFreeDampingRatios).
  - `CheckMeanAxisConditions(modes=None)`: the largest cosine in the M inner product between a mode and the span of
    the rigid-body directions (M-orthonormalized by Cholesky), independent of the origin; `modes` as in ComputeMAC
    instead of the design's `basis`.
- Found: on a block 0.06 x 0.1 x 1 of Tet4 with RBE3 interfaces at both ends, 4 eigenmodes + 12 residual modes give
  the free body exactly for 4 modes (the 5th +8.9 %), and the body clamped at one interface by a GenericJoint on
  MarkerSuperElementRigid to 2e-6; HCB with 4 eigenmodes and the frame at the first interface: 0.9-2.5 % free and
  0.02-1.5 % clamped. The statement of S5 that free-interface bases converge slower for interfaces held by joints does
  not show here; theoryModal.md states the measured numbers only.
- CheckMeanAxisConditions: free-free eigenmodes 8e-16, inertia relief 1e-16, free-interface 3e-16 (FlexibleIE 4e-16),
  HCB with the frame at the first interface 0.998.
- Test model freeInterfaceModesTest.py (0.3 s serial): free-free frequencies of a Tet10 beam 0.02 x 0.02 x 1 against
  Euler-Bernoulli within 0.22 %; inertia relief against the supported solution, K x = P F, gravity refused, appended
  to the basis; the free-interface basis exact in the eigenmodes, as ObjectFFRFreducedOrder free and clamped against
  the full mesh (the clamped full mesh from the fixed-interface eigenvalues of RBE3 HCB); FlexibleIE with fields; RBE2
  refused.
- Docs: theoryModal.md *Reference conditions* rewritten (the frames, inertia relief, free-interface modes, which
  basis); revisions.md; FEMredesign.md S5 says what is built and the deviations.
- Not done, proposed as sub-steps: `frameOrigin='centerOfMass'` of CreateFFRFReducedOrderObject; the momentum check
  of the elastic part in a simulation with the mean-axis frame.
- Gates (venvP315): build; suite --parallel all 547 test models and 133 mini examples successful, no reference
  changed; pytest as before (four models of optional packages missing in venvP315 fail at their import); checkAll
  (solver.py `__all__` order).

### RG15.7.18 — The frame of the Hurty-Craig-Bampton modes as an enum (2026-12-09, #3971)

- Done by a sub-agent in a worktree, reviewed and taken over: `HCBframe(Enum)` in FEM/CMS.py beside HCBstaticModeSelection (exported from
  exudyn.FEM): `firstInterface`, `meanAxis`, `none`; `ComputeHurtyCraigBamptonModes(..., frame=None)`, the last
  argument, takes a member or its name (as the 'type' of the interfaces); None is firstInterface.
  `excludeRigidBodyMotion` (default now None) is the alias: True firstInterface, False none; both given and
  contradicting is a ValueError. The frame none needs no other value than before (all static modes).
- meanAxis: the modes of firstInterface with their rigid-body part removed (`_WithoutRigidBodyMotion` of RG15.7.14,
  x - R (R^T M R)^-1 R^T M x). As the static modes of all interfaces contain the rigid motions, the span of [R, Psi] is
  that of firstInterface, so the reduced body moves in the same space and every linear result is the same - on the
  test block (RBE3, 4 eigenmodes) the free and the clamped frequencies of the reduced body to 1.3e-11 and 3.3e-10;
  CheckMeanAxisConditions 1e-14 (RBE3 and RBE2), against 0.998 for firstInterface. In the mean-axis frame the
  eigenmodes of the reduced matrices alone are the free-free modes, so `dampingModes='reduced'` and 'freeFree' agree
  there (theoryModal.md says so). eigenValues unchanged (the fixed-interface eigenvalues). meanAxis is refused for
  allBoundaryNodes, whose static modes keep the rigid-body motion; without interfaces it projects the free-free
  eigenmodes (no change beyond round-off).
- Test: freeInterfaceModesTest.py part (4): firstInterface not mean-axis, excludeRigidBodyMotion=True equal to the bit;
  meanAxis mean-axis to 1e-12, free and clamped frequencies of the reduced body (ObjectFFRFreducedOrder) equal those
  of firstInterface to 1e-8 and the full mesh within 11 % (6th mode) and 2 %; the free-free frequencies from the
  reduced matrices alone; none with six rigid-body motions in the modes; the contradiction refused. Result unchanged.
- Docs: theoryModal.md *Reference conditions* and the modal damping paragraph, interfaceElements.md, revisions.md.
  Examples with excludeRigidBodyMotion (flexBodyDemoTiedBodies, NGsolve examples - the latter on the NGsolve
  function, which keeps its own argument) unchanged.
- Gates (venvP315): build; regenerate; suite --parallel all 547 test models and 133 mini examples successful, no
  reference changed; pytest (four models of optional packages missing in venvP315); checkAll (solver.py `__all__`).

### RG15.7.13.1 — FEMmodel.CheckMesh (2026-12-09, #3996)

- Done by a sub-agent in a worktree, reviewed and taken over.

Found: the shape functions of all seven solid types (Tet4, Tet10, Hex8, Hex20, Wedge6, Wedge15, Pyramid5) live only in
C++ (src/Solids/SolidShapeFunctions.h); Python had the Tet10 derivatives alone (CMS._Tet10ShapeDerivatives). A Python
check of the corner Jacobians would have been a third implementation of the shape functions of five types.

Done:
- `exudyn.cUtilities.SolidMeshJacobians(positions, elements)` (src/Pymodules/PySolidMeshOutputs.h, bound in
  definitions/pybindCUtilities.py beside SolidMeshNodalOutputs): det J and the scaled Jacobian
  det J/(|J_0||J_1||J_2|) of every element of one type at its corners - without the apex of Pyramid5, where det J = 0
  for every pyramid - and at its centroid (Solids::LocalCentroid), with Solids::ShapeFunctions and the node tables of
  SolidElementTypes.h. The checks of the positions and elements arrays of SolidMeshNodalOutputs moved into a helper
  MeshArrays, which both functions call.
- `FEMmodel.CheckMesh(verbose=False, returnDetails=False, jacobianTolerance=1e-6, duplicateTolerance=1e-6)` (mesh.py):
  per block of one type the smallest scaled Jacobian of each element - inverted below -jacobianTolerance (a node order
  not of Abaqus, a mirrored element, a mid node beyond the opposite edge), degenerate within jacobianTolerance of 0 (a
  repeated node, a flat element) -; unused nodes; duplicate nodes by cKDTree.query_pairs within duplicateTolerance
  times the median element size (the largest edge of the box of the corners), in the infinity norm as
  MergeCoincidentNodes; the connected components of the node graph of the elements (scipy connected_components),
  counted over the elements, the ties of TieSurfaces as edges between slave and master nodes. Returns True/False, or
  with returnDetails the dict (passed, invertedElements, degenerateElements, minScaledJacobian, unusedNodes,
  duplicateNodes, numberOfComponents, elementComponents); verbose prints a seven-line report. A mesh without solid
  elements raises a ValueError.
- Numbers: the smallest scaled Jacobians of the block meshes of CreateBlockMesh are Tet4/Tet10 0.408, Hex8/Hex20 1,
  Wedge6/Wedge15 0.707, Pyramid5 0.577; a Tet10 block of 40^3 cells (531441 nodes, 384000 elements) is checked in 1.1 s.
- Test model femCheckMeshTest.py: the seven block meshes pass; each type with one element mirrored by its node order
  is found inverted (element 1 only); a Tet10 with a mid node beyond the opposite edge; a Hex8 with a repeated node and
  a flat Tet4 are degenerate; an unused node; two blocks merged without tolerance give 4 duplicate pairs and two
  components, MergeCoincidentNodes makes the mesh pass; a coarse and a fine block are one component once tied; a mesh
  of Hex8, Wedge6 and Pyramid5 with one pyramid mirrored reports the element number 30 of the mesh; a mesh without
  elements is refused. Result: failed checks + the sum of the smallest scaled Jacobians, 4.8080604124904465.
- Documentation: the docstring, a paragraph in theoryModal.md (after TieSurfaces), revisions.md, femPackage.md.

Decisions: the orientation convention is that of the kernel (det J > 0 for the corners of Abaqus); a mesh stored with
negatively oriented tetrahedra of NETGEN before the import reoriented them shows all elements inverted, which is what
ObjectSolidFEM would refuse. The tolerance of the degenerate elements is a validity check (near 0), not a quality
threshold; minScaledJacobian gives the quality.

Gates (venvP315): build ok; regeneration clean after the commit; runTestSuite --parallel all 554 test models and 133
mini examples pass (urdfRobotHDF5Test skipped, h5py not installable for 3.15), no reference value changed; pytest in
python/testing: 5 failures, all of a missing optional package (ngsolve: FEMmaterialArgumentsTest, NGsolveBackendTest,
NGsolveTetrahedraImportTest; h5py: robotFromURDFdataTest, urdfRobotHDF5Test); checkAll: only the known solver.py
__all__ order. Commit dba4f266e on rg15-7-13-meshtools.

### RG15.7.13.2 — FEMmodel.ScaleGeometry (2026-12-09, #3997)

- Done by a sub-agent in a worktree, reviewed and taken over.

Found: a geometry factor does not convert the mass and stiffness matrices. Scaling the same material by s scales M by
s^3 and K by s, whereas the change of units mm-t-s to SI multiplies both M (t to kg) and K (N/mm to N/m) by 1e3. Which
of the two a user means cannot be read from the call, so the function does not touch the matrices.

Done:
- `FEMmodel.ScaleGeometry(factor, keepMatrices=False)` in mesh.py, beside `Transform` (the design note names
  FEMcore.py; mesh.py holds the other geometric operations and `_ClearModes`): the node positions times factor (a new
  array, so that `backend='ngsolve'` sees the mesh as changed), the modes, eigenvalues, post processing modes and
  interfaces deleted as in `Transform`; elements, sets, surfaces, node weights and ties kept; materials and
  metaData['units'] not changed. A mesh with mass or stiffness matrices raises a ValueError naming the two ways: scale
  before `ComputeMassAndStiffnessMatrices`, or `keepMatrices=True` and convert by `ScaleMassMatrix`,
  `ScaleStiffnessMatrix`. A factor that is not positive (or not finite) raises a ValueError.
- Test model femScaleGeometryTest.py: a Tet4 block 1200 x 100 x 100 mm scaled by 1e-3 has the nodes of the block in m
  (1e-15) and keeps its node set; its eigenfrequencies with steel in SI equal those of the block in m (938.66 Hz first,
  rtol 1e-10); the block in mm-t-s (rho 7.85e-9 t/mm^3, E 2.1e5 MPa) has the same eigenfrequencies, is refused by
  ScaleGeometry, and with keepMatrices=True, ScaleMassMatrix(1e3), ScaleStiffnessMatrix(1e3) has the nodes and matrices
  of SI to 1e-12; factors 0 and -1e-3 are refused. Result 0.9386566747459575 (failed checks + first frequency in kHz).
- Documentation: the docstring, a paragraph in theoryModal.md, revisions.md, femPackage.md.

Gates (venvP315): build ok; regeneration clean after the commit; runTestSuite --parallel all 554 test models and 133
mini examples pass (urdfRobotHDF5Test skipped, h5py not installable for 3.15), no reference value changed; pytest in
python/testing: 5 failures, all of a missing optional package (ngsolve: FEMmaterialArgumentsTest, NGsolveBackendTest,
NGsolveTetrahedraImportTest; h5py: robotFromURDFdataTest, urdfRobotHDF5Test); checkAll: only the known solver.py
__all__ order. Commit 543287eaf on rg15-7-13-meshtools.

### RG15.8.13 — GetEmbeddedPoint for the hexahedra, wedges and pyramids (2026-12-09, #3989)

- Done by a sub-agent in a worktree, reviewed and taken over: `FEMmodel.GetEmbeddedPoint` takes every element type and meshes of several types
  (`GetSolidElementsByType`), the tetrahedra included on the same path. The shape functions of
  `src/Solids/SolidShapeFunctions.h` are bound as `exudyn.cUtilities.SolidShapeFunctions(numberOfNodes, localPosition)`
  -> (N, dN), the inverse map as `exudyn.cUtilities.SolidLocalPosition(nodePositions, point, tolerance=1e-13,
  maxIterations=30)` (new header `src/Pymodules/PySolidShapeFunctions.h`): Newton from the centroid of the element
  (`LocalCentroid`), in coordinates relative to the first node (rounding of the element size, not of the position),
  converged when |x(xi) - point| <= tolerance times the element size, then one more step to the rounding; -1 for a
  singular Jacobian or no convergence; nodePositions n x 3 (one element, scalars back) or m x n x 3 (the candidates
  at once, arrays back). Returns also the depth of the point, new `Solids::LocalDepth(nNodes, p)`: the smallest
  distance from the faces of the reference element in barycentric coordinates and in [-1,1] halved, of the pyramid
  the side distances scaled by (1 - c)/2 (zero at the apex, where a and b are arbitrary); negative outside.
- GetEmbeddedPoint: candidates by the bounding boxes of all nodes of the elements (curved quadratic elements
  included), per type one call of SolidLocalPosition, the deepest element with depth >= -tolerance; the error names
  the elements where the inverse map did not converge. Returns 'element' (the number of GetSolidElementsByType, the
  row of GetSolidElements for one type, as before), new 'elementType', 'naturalCoordinates' of the type. The Python
  `_Tet10Shape` and the Tet10 Newton of mesh.py are gone (the shape functions live once, in C++).
- Test femEmbeddedPointTypesTest.py (0.60 s in the suite): (1) blocks of all seven types with inner nodes moved by up
  to 8 % of the cell (quadratic ones curved): 12 points per type at random natural coordinates found in their element,
  natural coordinates to 2.3e-15, the weighted nodes to 2.8e-16; a point at an inner node gets the weight 1, also at
  the apex of the pyramids; a point outside raises; (2) Hex8, Wedge6 and Pyramid5 blocks merged: the type found;
  (3) SolidLocalPosition outside (negative depth) and of two elements; (4) a Hex20 cantilever (8x2x2) as
  ObjectGenericODE2 with four embedded MarkerSuperElementPosition sensors: deflection over end deflection against
  the bending line within 0.7 %. Result: 1.6001106031236039 (sum of the four ratios, failed 0).
- femEmbeddedPointTest.py: 1.5974730206665089 against the reference 1.597473020666507 (1.8e-15, the Tet10 weights
  now from the C++ Newton; within the tolerance, reference kept).
- Docs: definitions/pybindCUtilities.py (the two functions), cUtilities.py, the GetEmbeddedPoint docstring,
  theoryModal.md, revisions.md (the ObjectSolidElement/FEMmodel entry, #3989), solidElements.md, internals/solidTetrahedra.md.
- Gates in venvP311: build ok; regenerate clean after the commit; runTestSuite --parallel 543 of 546, the three
  numpy-sensitive solidElement tests of SerialTests() as in RG15.8.8/RG15.8.12 (Hex20 4.3e-12, Wedge 2.3e-12,
  ReducedIntegration 2.3e-13); pytest (now installed in venvP311) 5 failed: the same three solidElement tests, and two failures of Python 3.11 not of this step (test_graphicsRegression.testTheMostUsedSettings: `eval` in a dict comprehension does not see the local SC before Python 3.12; test_exceptions.test_theCauseKeepsTheTracebackIntoTheUserFunction: the cause has no __traceback__) - both fail in isolation as well; checkAll only the known solver.py order. Raytraced: the Hex20 cantilever with the embedded markers at the start and deflected (x40), looked at.

### RG15.8.14 — TieSurfaces with quadrilateral master faces (2026-12-09, #3990)

- Done by a sub-agent in a worktree, reviewed and taken over: `FEMmodel.TieSurfaces` takes the master faces of every element type - triangles
  of 3 and 6 nodes, quadrilaterals of 4 and 8 nodes, also mixed in one surface set - so that a hexahedral, wedge or
  pyramid part is tied to a tetrahedral (or another) part. The master faces come from `GetSolidElementFaceNodes` per
  face size; per size a KD-tree of the face centres (radius: the largest node distance from a centre + tolerance)
  and one call per slave node of the new `exudyn.cUtilities.SolidFaceClosestPoint(nodePositions, point,
  tolerance=1e-13, maxIterations=30)`: Gauss-Newton from the face centre on |x(xi, eta) - point|, the step limited to
  1 and moved into the face ([-1,1]^2, the triangle by the nearest point in (xi, eta)), m x n x 3 candidates at once;
  the closest face over all sizes wins; weights by the new `SolidFaceShapeFunctions(numberOfNodes, localPosition)`, the
  binding of `Solids::FaceShapeFunctions` that RG15.10.5 added for the quad pressure (no second implementation).
- `ties` gets one entry per size of the master faces, so that masterNodes/weights stay rectangular and
  `_TieConstraintMatrix`, SaveToFile/LoadFromFile are unchanged (FEMcore docstring says so). The tetrahedra take the
  same path: before, a planar projection on the corner triangle (also for curved Tet10 faces), now the closest point
  of the curved face; tieSurfacesTest.py unchanged to the bit (2.203009135669261).
- Found: a tie of the nodes (node-to-surface, as before for the tetrahedra) reproduces a linear field but passes the
  patch test of a constant stress only where the slave faces subdivide the master faces; Tet4 2x2 master with a
  Tet4 3x3 slave misses u = sigma x/E by 1.5 %, Hex8 2x2 with Tet4 3x3 by 2 % (the transfer of the slave forces
  sum_s N_m(x_s) F_s is exact only if N_m lies in the slave space). Documented in the docstring and theoryModal.md as
  a limitation; a mortar tie (face integrals) would remove it - a candidate issue if wanted.
- Test tieSurfacesQuadTest.py (0.74 s in the suite --parallel, 0.48 s alone): (1) Tet4 slave (3x3) on masters Hex8, Hex20, Wedge6,
  Wedge15, Pyramid5 and Hex8 beside Tet4 (ties of 3 and 4 nodes): sizes, 16 slave nodes, C u = 0 for a linear field
  to 1e-14; (2) patch test with nu = 0, end forces K u_exact on the end nodes: Hex8 slave (4x4) on Hex8, Wedge6,
  Pyramid5, Hex20 slave on Hex20, Wedge15: relative error 1.1e-14 to 2.6e-13; (3) bar 4x1x1 under its weight M g, the
  deflection at the centre of the end face by GetEmbeddedPoint: Hex20 (4x2x2) 1.43514e-4, Tet10 (6x2x2) 1.42966e-4,
  tied Hex20 (2x2x2) + Tet10 (3x2x2) 1.43430e-4 - between the two (required) and 0.06 % from Hex20 (required < 0.5 %);
  (4) Hex8 coarse / tied to finer Hex8 / fine: the first four elastic frequencies ordered (nested spaces);
  (5) the tied bar as ObjectFFRFreducedOrder of its HCB modes (RBE2 at both ends, which fulfill the ties to 1e-12),
  clamped by GenericJoint, 1 MN at the end: 1.2408595964231717e-3 against CheckStaticResponse in the modes to 1.1e-13
  (full mesh 1.2426e-3). Result: 0.9994152960687486 (the deflection ratio of (3), failed 0).
- Found on the way: Hex20 with one element through the thickness (4x1x1, the reduced rule 2x2x2) makes the reduced
  matrices of ObjectFFRFreducedOrder singular and a static solve of an 8x1x1 cantilever fail - the spurious modes of
  C3D20R in a single row (#3993, the Hex20 warning already planned); the test uses 2x2 elements in the cross section.
- Raytraced: the tied bar (Hex20 left, Tet10 right) as ObjectFFRFreducedOrder before and after the static solve
  (x300), the bending continuous through the tie at x = 2, looked at.
- Docs: definitions/pybindCUtilities.py (the two face functions), cUtilities.py, the TieSurfaces docstring (faces of
  every type, one tie per face size, the patch-test limitation), FEMcore docstring of ties, theoryModal.md,
  revisions.md (the surface-tie entry, #3990), solidElements.md, internals/solidTetrahedra.md.
- Gates in venvP311: build ok; regenerate clean after the commit; runTestSuite --parallel all but the three
  numpy-sensitive solidElement tests of SerialTests() (as in RG15.8.13); pytest: the same 5 failures as in RG15.8.13 (three solidElement models, two of Python 3.11), a deprecated MarkerBodyRigid(localPosition) of the new test found by test_modelsUseCurrentNames and fixed (localHT), rerun passed; checkAll only the known solver.py order (the order of cUtilities.__all__ against its assignments fixed).

### RG13.19.1 — The convergence warnings also for LoadDistributed with a centrifugal field; not for LoadMassProportional on floating-frame bodies (2026-12-09, #3991)

- Done by a sub-agent in a worktree, reviewed and taken over: first measured whether the missing Jacobian hurts, on a small model each
  (scripts expCentrifugal.py, expCentrifugalPoint.py, expFFRF.py in `C:\DATA\cpp\ClaudeTemp_nosync\wt_RG13.19.1_out`).
- `LoadDistributed` with `Centrifugal` - it hurts:
  - a mass point (m = 1) on a spring (k = 100) in the field of a rotation about z (`pointWeight` 1), generalized-alpha,
    10 s: Newton iterations computeLoadsJacobian 0 / 1 for m omega^2 / k = 0.3, 0.6, 0.9 - at h = 0.01 3000 / 1000,
    3000 / 1000, 4000 / 1000; at h = 0.1 700 / 100, 900 / 100, 1100 / 100 (201 Jacobians against 1 at 0.9); at
    h = 1 (above the period 0.63 s) 150 / 10, 810 / 10, 1195 / 10 with 61, 447, 470 Jacobians against 1, and step
    reductions that change the result (0.6: 2.98 against 0.103). The same with full Newton.
  - a cantilever [1 x 0.1 x 0.1] of Tet10 (8 x 1 x 1 cells, E = 1e7, rho = 1000, first bending frequency omega1 =
    10.1 rad/s), clamped at x = 0, field about z at the origin: the static solver (10 load steps) with
    `staticSolver.computeLoadsJacobian` False / True needs 44 / 30, 70 / 34, 100 / 40, 137 / 41 Newton iterations for
    omega / omega1 = 0.3, 0.6, 0.9, 1.2; dynamically (2 s, h = 1e-3 to 0.5) the counts are within a few percent with
    and without - the nonlinear solid needs several iterations per step anyway, and the mass term dominates.
- `LoadMassProportional` on `ObjectFFRFreducedOrder` - it does not hurt: a flexible pendulum [1 x 0.1 x 0.1] of Hex8
  (10 x 2 x 2 cells, rho = 1000, 4 Hurty-Craig-Bampton modes of the interface at x = 0, spherical joint there,
  gravity -9.81 y, started at 0.3 rad), 2 s, with E = 1e7 (1.9 Hz) and E = 1e5 (0.19 Hz): Newton iterations
  computeLoadsJacobian 0 / 1 at h = 1e-3 12664 / 12499 and 13052 / 13063, at h = 0.01 1330 / 1392 and 1524 / 1571,
  at h = 0.05 473 / 574 and 720 / 731, at h = 0.2 351 / 624 and 770 / 781 - without the Jacobian of gravity never
  more, often fewer. The stiffness of gravity, of the order of m g L, is small against the inertia m L^2 / (beta h^2)
  in any reasonable step - as for rigid bodies with gravity, which were never warned about. No warning for this case
  (the static solver differentiates the loads by default; ObjectFFRF has the same mass load and was not measured
  separately).
- `CSolverBase::CheckConvergenceWarnings` lists the loads of both kinds in the one warning of the event
  `solver.loadsJacobian` (one event: the cause and the remedy are the same): "loads 0 (LoadSurfacePressure with
  pressureMode Follower or BodyFixed) and 1 (LoadDistributed with distributedLoadType Centrifugal)"; the text says
  "unless these loads are small ... set ... to add their stiffness". A Centrifugal field with a user function does not
  exist (the field is UserFunction then), so computeLoadsJacobian 3 and 4 warn for it as for a pressure without user
  function. The Acceleration and UserFunction fields are not warned about (constant, resp. not detectable).
- convergenceWarningsTest.py: (4) the cube with a Centrifugal field on its MarkerBodyMass warns once naming the load;
  with the Follower pressure one warning naming both; none with computeLoadsJacobian = 1, the Acceleration field or a
  LoadMassProportional. Result unchanged.
- Descriptions: `simulationSettings.convergenceWarnings` names the centrifugal field; LoadDistributed says that the
  centrifugal field depends on the position and that the solvers warn without the Jacobian; the manual section
  sec-solver-convergencewarnings lists both kinds with the numbers above and why LoadMassProportional on a rotating
  body gives no warning; revisions.md extends the entry of #3981.
- The suite (parallel): all 557 test models and 133 mini examples pass; `warnings.solver.loadsJacobian` 5, all of
  convergenceWarningsTest (3 before, + the two new cases) - no false alarm: the other models with a Centrifugal field
  (loadDistributedTest, MiniExamples/LoadDistributed) solve statically, where the Jacobian is computed by default.

### RG15.8.15 — A warning for Hex20 elements with the reduced rule in a row one element thick in two directions (2026-12-09, #3992)

- Done by a sub-agent in a worktree, reviewed and taken over: `CreateSolidFEM` (exudyn.FEM.nonlinear) checks its Hex20 elements unless
  `enforceFullIntegration=True`: an element with a neighbour across a face in fewer than two of its three local
  directions (the opposite faces S1-S2, S3-S5, S4-S6; the neighbours of the whole mesh, every type with a quadrilateral
  face, also of other element sets) is counted, and one `exudyn.diagnostics.Warn` of the class
  `FEM.hex20SpuriousModes` names the count, the number of Hex20 elements and `enforceFullIntegration=True`.
  `FEMmodel.ComputeMassAndStiffnessMatrices` builds its matrices with `CreateSolidFEM` and warns the same way; no other
  function of the library creates Hex20 elements (`ObjectSolidElement` added by hand is not checked).
- The criterion against the zero eigenvalues of the stiffness (reduced / full rule, CreateBlockMesh with cells of 1 or
  0.5, merged blocks):

  | mesh | elements | warned | zero modes reduced | full |
  |---|---|---|---|---|
  | single element | 1 | 1 | 12 | 6 |
  | row 2, 3, 4 x 1 x 1 | 2, 3, 4 | all | 9, 10, 11 | 6 |
  | row of 3, distorted (y += 0.1 x^2, z += 0.05 x y) | 3 | 3 | 7 | 6 |
  | L-shaped row 3 + 3 (the corner element has neighbours in two directions) | 6 | 5 | 11 | 6 |
  | row of 3 attached to a block 2 x 2 x 2 | 11 | 3 | 9 | 6 |
  | 2 x 2 x 1, 3 x 3 x 1, 4 x 4 x 1 (one-layer plates), 2 x 2 x 2, 2 x 2 x 4, 5 x 1 x 2 | | 0 | 6 | 6 |

  Every mesh with a warned element has spurious modes, none without; the plate of one layer has none, as the design
  note's 2 x 2 x 1 and 3 x 3 x 1.
- The description of `enforceFullIntegration` of ObjectSolidElement says that a single Hex20 element or one row of
  them needs True; the limitations of the element say that CreateSolidFEM warns.
- solidElementReducedIntegrationTest.py: the meshes single element, row of 3, L-shaped row, row on a block (warned
  with the count in the message, spurious modes, no warning and 6 zero modes with enforceFullIntegration), block
  2 x 2 x 3 and plate 4 x 4 x 1 (no warning, 6 zero modes); the warnings are read from
  `exudyn.diagnostics.warnings.counts` and `GetRecords()` with `config.suppressWarnings` set and restored. Result
  unchanged.
- The suite (parallel): all 557 test models and 133 mini examples pass; `warnings.FEM.hex20SpuriousModes` 7: 4 of
  solidElementReducedIntegrationTest, 3 of solidQuadPressureTest, whose part (3) builds a row of 2 x 1 x 1 Hex20 cells
  to compare the follower stiffness with the numerical Jacobian - a correct warning (the row has 9 zero modes), which
  does not matter for that comparison; left unchanged. The docstrings of CreateSolidFEM and of
  ComputeMassAndStiffnessMatrices (enforceFullIntegration) say it as well.

### RG15.7.21 — The ...NGsolve functions of FEMmodel and excludeRigidBodyMotion deprecated (2026-12-09, #3993)

- Done by a sub-agent in a worktree, reviewed and taken over: `ComputeEigenmodesNGsolve`, `ComputeHurtyCraigBamptonModesNGsolve` and
  `ComputePostProcessingModesNGsolve` are decorated `@Deprecated('1.14.225', 2031, use=..., name='FEMmodel....')` in
  `_NGsolveMixin` (ngsolveInterface.py): they stay callable on a `FEMmodel` (P1 as amended by RG15.7.7: the wrappers
  stay in FEMmodel, as all examples called them there) and are removed with `FEMinterface` in 2031. Their docstrings
  start with DEPRECATED and name the backend call; the unused arguments (`bfM`, `bfK`, `maxEigensolveIterations`)
  were already documented as "not used".
- `excludeRigidBodyMotion` of `FEMmodel.ComputeHurtyCraigBamptonModes`: `DeprecatedArgument(..., '1.14.225', 2031,
  use='frame=HCBframe.firstInterface or HCBframe.none', function='FEMmodel.ComputeHurtyCraigBamptonModes')` when it is
  not None; the behaviour (alias, contradiction refused) unchanged.
- `exudyn.misc.deprecation.Deprecated` got `name=`: the name a deprecation is reported under. Without it a method of a
  mixin was reported as `FEM.ngsolveInterface._NGsolveMixin.ComputeEigenmodesNGsolve`; with it as
  `FEMmodel.ComputeEigenmodesNGsolve` (counter key `library.FEMmodel.ComputeEigenmodesNGsolve`), like the
  `function=` of `DeprecatedArgument`. `tools/generators/deprecationModel.py` reads the keyword, so
  `docs/generated/deprecations.md` lists the same name.
- `FEMinterface` (legacy.py) converts without going through the deprecated names: its `ComputeEigenmodesNGsolve` and
  `ComputeHurtyCraigBamptonModesNGsolve` call the backend directly, its `ComputeHurtyCraigBamptonModes` maps
  `excludeRigidBodyMotion` to `frame` - so a FEMinterface script gets only the class warning, as before.
- Callers switched: 13 examples (NGsolveCMStutorial, NGsolveCraigBampton, NGsolveFFRF, NGsolveFFRFSlidingJoint,
  NGsolveModalAnalysis, NGsolveOCCboundaries(2), NGsolvePistonEngine, NGsolvePostProcessingStresses,
  demos/flexibleBoomNGsolve, demos/flexBodyDemoTiedBodies, netgenSTLtest, publications/paperPistonEngine), the
  notebooks tutorialFFRF.ipynb (its .py regenerated) and CMSexampleCourseJupyter.ipynb, the test models
  FEMmaterialArgumentsTest, interfaceElementsTorsionTest, interfaceJointFFRFTest, interfaceSpringDamperFFRFTest,
  freeInterfaceModesTest. `excludeRigidBodyMotion=True` dropped (the default frame), False became `frame=HCBframe.none`.
  robotics/serialRobotFlexible.py calls the native `ComputePostProcessingModes`: it loads every mesh by `LoadFromFile`,
  after which `backend='ngsolve'` refuses (the nodes replaced); the comment "only for linear elements" was outdated.
  The comments "faster with ngsolve" at the stress modes now say that the native backend (C++) is faster (0.07 s
  against 1.6 s in the timing of RG15.7.7).
- Tests: NGsolveBackendTest.py keeps all three old calls (`#uses deprecated names on purpose`), adds
  ComputeHurtyCraigBamptonModesNGsolve against the backend on the two-material NGsolve mesh (1e-11) and checks that each
  use is counted. The excludeRigidBodyMotion checks moved from freeInterfaceModesTest.py (now on `frame` only) to
  femInterfaceLegacyTest.py (already exempt, deleted with the 2031 deprecations): True and False equal to the frames
  bit by bit, the contradiction refused, three uses counted. No reference value changed.
- Docs: revisions.md (a "What can break a script" entry, the entry of #3971 updated), theoryModal.md (reference
  conditions without the alias), internals/femPackage.md, FEMredesign.md L7.
- Gates (venvP314): build; regenerate; suite --parallel all 557 test models and 133 mini examples successful, no
  reference changed; runTestExamples all 236 successful; pytest without test_testModels.py (the suite covers it) all pass after re-running the notebook tutorialFFRF; checkAll (solver.py `__all__` order);
  checkDeprecations --check clean.

### RG15.7.9 — KirchhoffMaterial deprecated (2026-12-09, #3995)

- Done by a sub-agent in a worktree. Checked first (FEMredesign.md L11): every use of `KirchhoffMaterial` in the
  library, the examples (15 files), the notebooks (tutorialFFRF, CMSexampleCourseJupyter) and the test models (4) was
  the material of the stress modes, `ComputePostProcessingModes(...)` (native or `backend='ngsolve'`) or the deprecated
  `ComputePostProcessingModesNGsolve`. Its methods (`Strain2Stress`, `StrainVector2StressVector(2D)`, `LameParameters`,
  `elasticityTensor`, `planeStress`) are used by no example and no test, only inside the NGsolve stress modes. So the
  material items cover all uses: one material is a `MaterialSolidBasic`, the regions of an NGsolve mesh
  (`KirchhoffMaterial(materials=..., fes=fes)`, NGsolveFFRF.py) are `{name: material}` or `material=None`, the
  materials `ImportMeshFromNGsolve` stores per region since RG15.7.7 - both backends; nothing remained to stop for.
- Done: the implementation is the private `_KirchhoffMaterial` (ngsolveInterface.py), used inside the library
  (`_KirchhoffMaterialOf`, the strain modes, `_SolidMaterialOf` of CMS.py) without a warning; `KirchhoffMaterial` is its
  subclass, `@Deprecated('1.14.226', 2031, use='MaterialSolidBasic(...), or {name: material} ..., or the materials
  stored by ImportMeshFromNGsolve (material=None)')`, with the signature of 1.13.6 (test_femPublicInterface passes),
  counted as `library.FEM.ngsolveInterface.KirchhoffMaterial`; it stays in `exudyn.FEM.__all__` until 2031.
- Callers switched: `KirchhoffMaterial(E, nu, rho)` -> `MaterialSolidBasic(youngsModulus=E, poissonsRatio=nu,
  density=rho)` in 15 examples, the two notebooks and NGsolveCMStest.py; NGsolveFFRF.py takes `mat = None`, the stored
  materials of its regions.
- Tests: postProcessingModesTest.py no longer uses it; its check (a KirchhoffMaterial gives the stress modes of the
  MaterialSolidBasic of its values, bit by bit) moved to femInterfaceLegacyTest.py with the count of the use.
  FEMmaterialArgumentsTest.py keeps the comparison of KirchhoffMaterial with the items (`#uses deprecated names on
  purpose`), counts the two uses, and checks `ComputePostProcessingModes(backend='ngsolve')` with the stored materials of
  the two regions against the KirchhoffMaterial of the regions (1e-14). No reference value changed.
- Docs: revisions.md (a "What can break a script" entry), internals/femPackage.md (section 4 and D5), FEMredesign.md
  L11; the generated page of FEM.ngsolveInterface lists only the deprecated class (its methods are those of the private
  class now).
- Gates (venvP314): build; regenerate; suite --parallel all 557 test models and 133 mini examples successful, no
  reference changed; pytest without test_testModels.py (see report); checkAll (solver.py `__all__` order);
  checkDeprecations --check clean; the notebook tutorialFFRF re-run (exudev notebooks).

### RG15.7.8 — the timings of L4 and L8 (2026-12-09, #3994)

- Done by a sub-agent in a worktree, reviewed and taken over: a measurement only, nothing built.
- Tool: `tools/benchmarks/femFactorizationTiming.py`. It sits beside avx2Benchmark.py and the other maintainer timing
  tools. A case runs minutes and needs NGsolve and MKL, so it is not a PerformanceModels item.
  - Mesh: Tet10 blocks 2 x 1 x 1, clamped at x = 0, steel.
  - Each case runs in its own process, stopped above 16 GB or 600 s; the results are written as JSON.
  - SuperLU and NGsolve go through FEM/linearAlgebra `_Factorize`: the factorization, 12 solves (the static modes
    of two interfaces) and the shift-invert `eigsh` (20 modes, 100 solves).
  - EigenSparse and PardisoMKL run a linear static solve of the block as ObjectSolidFEM (linearKinematics, clamped
    by springs). Their numbers are the timers `factorization` and `newtonIncrement`, because Exudyn has no Python
    access to its factorization.
  - Machine: Ryzen 9 9950X, 16 cores, 61 GB; venvP314 with scipy 1.18.1, NGsolve 6.2.2608, the mkl_rt of Anaconda
    (EXUDYN_MKL_LIBRARY).
- Surface extraction (L4), at 54k / 212k / 471k coordinates (12k / 49k / 111k elements):

  | function | 54k | 212k | 471k |
  |---|---|---|---|
  | `VolumeToSurfaceElements` | 0.035 s | 0.23 s | 0.50 s |
  | `_SolidElementsSurface` | 0.13 s | 0.68 s | 1.7 s |
  | the mass and stiffness matrices, for comparison | 1.1 s | 5.4 s | 11.7 s |

- Factorization (L8), in seconds, at 52,920 / 209,088 / 465,948 free coordinates:

  | solver | factorization | 12 solves | eigensolve | peak memory |
  |---|---|---|---|---|
  | SuperLU (native) | 27.7 / >16 GB / >16 GB | 0.52 / - / - | 35.0 / - / - | 2.0 GB / - / - |
  | NGsolve | 2.1 / 20.9 / >16 GB | 0.45 / 2.8 / - | 6.7 / 45.3 / - | 1.2 / 8.0 GB / - |
  | EigenSparse | 20.6 / >16 GB / >16 GB | 0.09 (1 solve) / - / - | - | 3.9 GB / - / - |
  | PardisoMKL (minimum degree) | 6.8 / 151.4 / >16 GB | 0.11 / 0.92 (1 solve) / - | - | 2.2 / 12.9 GB / - |
  | PardisoMKL, METIS (`{1: 2}`) | 2.9 / 36.4 / not run | 0.07 / 0.44 (1 solve) / - | - | 1.8 / 8.7 GB / - |

  - SuperLU with `permc_spec='MMD_AT_PLUS_A'` takes 17.6 s at 53k.
  - At 466k coordinates every case stopped above 16 GB, partly because the mesh and the Python assembly of K and M
    already take 11 GB.
- Recommendation:
  - **L4 needs no C++.** The extraction is linear and takes less than 5 % of the matrices. L4 is the merge onto
    `VolumeToSurfaceElements`, 3-4 times faster than `_SolidElementsSurface`, plus the patches.
  - **L8 is needed.** The factorization dominates: the solves are cheap, and the eigensolve costs 1.3-3 times the
    factorization. Without NGsolve, the native backend (SuperLU) ends between 50k and 200k coordinates.
    `SparseFactorization` (with RG5.9) goes through PARDISO with METIS and the symmetric matrix types (2 or -2).
    Exudyn uses type 11 with minimum degree today, 2-4 times slower. EigenSparse is no candidate; a Cholesky of Eigen
    was not measured.
- Docs: FEMredesign.md L4 and L8 ("Measured 2026-12-09").
- Gates (venvP314): regenerate leaves no diff; checkAll shows only the solver.py `__all__` order. No library code
  changed, so no build or suite run was needed.

### RG15.7.13.3 — Structured meshes of cylinders, tubes and rotors (2026-12-09, #4000)

- Done by a sub-agent in a worktree, reviewed and taken over: `FEMmodel.CreateCylinderMesh(length, radius, innerRadius=0, divisions=(16, 2, 8),
  elementType, transformation, setPrefix)` and `FEMmodel.CreateRotorMesh(contour, circumferentialDivisions=16,
  elementSize=None, radialDivisions=None, elementType, transformation, setPrefix)` in meshGenerators.py; the cylinder is
  the rotor of one segment.
- Design: the whole cross-section of the rotor is ONE 2D quad mesh - rings between all radii of the contour (each
  interval divided by elementSize or radialDivisions), and, if a segment reaches the axis, a square core of
  (circumferentialDivisions/4)^2 quads with layers blended from the square to the first circle (an O-grid; the half
  width of the square 0.35-0.6 of that radius, its cells about as wide as the layers); each segment is the extrusion of
  the quads whose range of radii lies within its inner and outer radius, by the existing `_ExtrusionElements` of
  CreateExtrudedMesh on the planes of the segment. So neighbouring segments share their nodes in the common plane
  without merging, and the split into Tet4/Tet10 is conforming across segments (the rule of the lowest node depends only
  on the 2D numbering). Hex8, Hex20, Tet4, Tet10; the quadratic mid nodes on the circles (Hex20 mass error 5e-5 with 16
  elements around, 8e-4 with 8). `_StoreLatticeMesh` split off `_StoreExtrudedMesh` and used by both. Wedges and
  pyramids not offered (Pyramid5 extends the lattice by centre nodes; not needed for rotors).
- Contour: segments [zStart, zEnd, radius(, innerRadius)] or dicts {'axialRange', 'radius', 'innerRadius',
  'axialDivisions', 'name'}; contiguous along the axis and each with a common range of radii with the next, else a
  ValueError; circumferentialDivisions a multiple of 4 with a core, >= 4 for hollow rotors.
- Sets: an element set per segment (its name, default 'segment0', ...; for several materials), node and surface sets
  'start', 'end' (the end faces), '<segment>.outer' (bearing seats) and '<segment>.inner' (hollow segments); the
  cylinder has 'start', 'end', 'outer', 'inner'. Shoulder faces are left to GetNodesInPlane.
- Checked: CheckMesh passes for all four types, cylinders, tubes and rotors (smallest scaled Jacobian of Hex8 0.707 at
  the corners of the core; of the tetrahedra 0.007-0.04, the slender split of elongated hexahedra). Mass of linear
  elements equals the regular polygon to 1e-12. Free shaft L = 1, D = 0.05 (L/D = 20), Hex20 with 8 elements around and
  elementSize 0.05 (1285 nodes): 229.39 Hz and 625.02 Hz against 229.42 and 624.76 Hz of a Timoshenko beam (Cowper
  shear coefficient, 40 elements; Euler-Bernoulli 230.95 Hz), 1.4e-4 and 4e-4. Shaft with a disk (R 0.12, 50 mm wide)
  and bearing seats: 269.4 Hz against 279.9 Hz of the beam, 4% softer (the shoulders deform; finer meshes give 268.0
  Hz). Hex8 is 6% too stiff in bending (286 Hz), as expected. The bearing seats as RBE3 interfaces (GetInterface of
  'bearing0.outer'): centers on the axis at the middle of the seat (1e-18), the reduced free rotor (frame 'none', 4
  eigenmodes) 270.5 Hz against 269.4 Hz of the full one.
- Raytraced (no window) the rotor of the test of Hex20 and Tet10, its first bending mode, an end view of the O-grid,
  a tube of Tet4 and a rotor with a hollow shaft and bearing seat; the geometry and the core as intended.
- Test model femRotorMeshTest.py (3 s): (1) cylinders and tubes of all four types (mass, sets, faces, axis along x by
  a transformation), (2) the stepped rotor with a hollow shaft for all four types (mass per segment by its element set,
  the sets of the hollow bearing seat), (3) the shaft and the disk rotor against the Timoshenko beam (1e-3 and 0.9 <
  ratio < 1), (4) the RBE3 interfaces of the bearing seats, (5) six errors. Result 0.7692757965593203.
- Documentation: the docstrings, theorySolids.md (where a mesh comes from), revisions.md, femPackage.md.

### RG15.7.23 — one surface extraction of solid meshes, with the connected patches (2026-12-09, #3999)

- Done by a sub-agent in a worktree, reviewed and taken over: the surface code of `VolumeToSurfaceElements`, of `CreateSolidFEM`
  (`_SolidElementsSurface`) and the face count of the Hex20 warning of `CreateSolidFEM` (`_WarnHex20InRows`) became
  one implementation in `FEM/mesh.py`, numpy only, no C++:
  - `_SolidFaceCounts`: the faces of all elements of all types counted by their sorted corners (a triangle padded by
    -1) with one `lexsort` instead of a dict of tuples; `_SolidMeshSurface`: the faces of one element only, outward by
    the face table `_solidElementFaces` of `GetSolidElementFaces` (the Abaqus faces S1, S2, ...) reversed for elements
    that are not positively oriented; `_SurfaceTriangles`: the drawing triangles; `_SurfacePatches`: the patches.
  - The two local face lists of `VolumeToSurfaceElements` are gone; it had the top face of the hexahedra start at node 7
    instead of 4, so `_quadSplitCorner` keeps that diagonal (else the triangles and the node weights of
    `GetNodeWeightsFromSurfaceAreas` on the top faces of hexahedra would change).
- New public methods of `FEMmodel` (names in the style of `GetSolidElementFaces`): `GetSolidSurfaceFaces(elementSet=None)`,
  the faces of the surface as rows `[element, face]`; `GetSolidSurfacePatches(elementSet=None, featureAngle=0.25*np.pi)`,
  the connected patches: faces sharing an edge whose outward normals differ by no more than `featureAngle` (None: plain
  connectivity, the closed surface of each body). Connected components by label propagation with pointer jumping (no
  scipy). Default pi/4: a bore of more than 8 facets is one patch, the 90-degree edges of a block separate.
- Results unchanged, checked bitwise before/after on 25 meshes (blocks, bores, mixed orientation in two element lists,
  five mixed-type meshes, all seven types): the `Trigs` and `Trigs6` of `VolumeToSurfaceElements`, the
  `triangleMesh` of `CreateSolidFEM`, the Hex20 warning, the node weights of the top faces. The only difference: the
  surface of `CreateSolidFEM` now orients negatively oriented tetrahedra outward as well (the old code assumed positive
  ones); `ObjectSolidFEM` refuses such elements anyway. An empty mesh gives `Trigs` of shape (0, 3) instead of (0,).
- Timing (venvP311, best of 3, before / after):

  | mesh | coordinates | `VolumeToSurfaceElements` | `_SolidElementsSurface` | `GetSolidSurfacePatches` |
  |---|---|---|---|---|
  | Tet10 20 x 10 x 10 | 54k | 0.039 / 0.005 s | 0.111 / 0.005 s | 0.007 s |
  | Tet10 32 x 16 x 16 | 212k | 0.214 / 0.023 s | 0.512 / 0.027 s | 0.031 s |
  | Hex20 60 x 30 x 30 | 689k | 0.756 / 0.047 s | - | 0.061 s |
  | Tet4 80 x 40 x 40 (768k elements) | 408k | 5.80 / 0.50 s | 10.0 / 0.41 s | 0.49 s |

- Test model `femSurfacePatchesTest.py` (0.4 s): a 2 x 2 x 1 block with a bore of radius 0.3 (an extruded ring
  between a circle of 16 segments and a square, seam merged) of each of the seven types: faces per type and size, 7
  patches (bore, 4 sides, bottom, top), the bore found by its radius and pointing into the bore, 1 patch without a
  feature angle, the patches together the surface, the triangles of `VolumeToSurfaceElements`; two separate Hex8 blocks
  (12 patches, 2 without angle), an element set, Hex8 joined to Wedge6 (no faces at the joint, 6 patches). Raytraced
  images of the patches of the Tet10, Hex8, Wedge6 and Pyramid5 bores checked by eye.
- `tools/benchmarks/femFactorizationTiming.py` times `_SolidElementsSurface` by its new signature and the patches.
- Left: `importAbaqus.py` with `surfaceTrigsAll=True` draws all faces of all elements by its own lists
  (`_ConvertHexToTrigs`, `_ConvertTetToTrigs`, `_ConvertWedgeToTrigs`; no pyramids) - not a surface extraction, so not
  merged here.

### RG15.7.22 — A sparse factorization of Exudyn for exudyn.FEM: PARDISO with METIS and the symmetric types (2026-12-09, #3998)

- Done by a sub-agent in a worktree, reviewed and taken over: `exudyn.solver.SparseFactorization(A, solverType=PardisoMKL, symmetric,
  positiveDefinite, parameters, numberOfThreads)` with `Solve(B)` (vector or many right-hand sides in one call of
  phase 33), `Factorize(A)` (a new matrix, the analysis kept while the pattern stays within it) and `Info()` (perturbed
  pivots, nonzeros, memory, refinement steps, the inertia for type -2) - the name and place of decision P4. Backed by
  `PardisoSolver` (src/Linalg/PardisoMKL), which got a matrix type (11 default, 2, -2; a symmetric type takes the lower
  triangle in compressed columns = the upper triangle in rows, `iparm[11] = 0`) and a solve for many right-hand sides;
  bound as the private `_PardisoFactorization` (src/Pymodules/PyPardisoFactorization.h, by hand in
  Pybind_manual_classes.cpp), the Python class documents it. The defaults of the solvers of Exudyn for the Jacobians
  (type 11, minimum degree, one-level) are unchanged.
- SparseFactorization sets METIS (`iparm[1] = 2`) and `iparm[7] = 0`: `pardisoinit` sets `iparm[7] = 2`, and MKL then
  refines EVERY solve twice, also without perturbed pivots (`iparm[6]` = 2 after each solve): a single solve takes
  0.045 instead of 0.015 s at 53k coordinates (residual 3e-13 instead of 1e-12). With 0 it refines only after
  perturbed pivots. Finding for the solvers of Exudyn: `PardisoSolver` keeps `iparm[7] = 2` for the Jacobians as
  well, which may be part of "the solve 2-4 times slower than Eigen's" of sparseSolvers.md section 3 - not changed
  here (one step at a time), to be measured in an issue of its own.
- In exudyn.FEM: `linearSolver='scipy'` (default) or `'pardiso'` on `ComputeEigenmodes` and
  `ComputeHurtyCraigBamptonModes` - an argument of its own rather than `backend='pardiso'`, as PARDISO is a
  factorization inside `backend='native'` (maintainer: an option next to scipy) and would mean nothing for
  `ComputePostProcessingModes`, whose backend chooses the space of the stresses; `'pardiso'` with `backend='ngsolve'`
  raises a ValueError, and without MKL a ValueError with the message of `PardisoInfo()` (pip install mkl).
  `_CheckBackend` returns the internal backend `'pardiso'` to the private functions of `FEM/linearAlgebra.py` (P4).
  Type 2 (Cholesky) for `Kii`, `K + U U^T` of the saddle-point solve and `K - sigma M` with the negative shift of the
  free mesh (as for ngsolve); -2 only for a positive shift (none in exudyn.FEM today): measured 2 against -2 on the
  same matrices, the factorization equal, the single solve 20-45 % slower with -2, and all these matrices are
  positive definite.
- The cheap gain of the timing: `_Factorize` of the native path is `splu(..., permc_spec='MMD_AT_PLUS_A')` for the
  symmetric matrices (COLAMD for unsymmetric ones, as before): 21.7 instead of 32.5 s at 53k, and 209k coordinates
  now finish (360 s, 10.4 GB; with COLAMD above 16 GB). `SymmetricMode` with `diag_pivot_thresh=0` gave nothing more
  (20.3 s). The ordering changes the static modes by rounding: four reference values changed, all confirmed by
  running them with COLAMD patched back - jointAxisFeaturesMarkersTest 1.797523939641772 -> 1.7975239395584628
  (5e-11 relative), femModalToolsTest 0.13280689859463846 -> 0.13280689912230556 (4e-9, the first frequency of
  ComputeLinearizedMotion of the reduced body), tieSurfacesQuadTest 0.9994152960687486 -> 0.9994152960690355,
  femInterfaceLegacyTest 58.58775788668843 -> 58.587757886688586.
- Timing (`tools/benchmarks/femFactorizationTiming.py`, new case `pardiso`; Tet10 block 2 x 1 x 1 clamped; seconds for
  52,920 / 209,088 / 465,948 free coordinates): SuperLU (MMD) factorization 21.7 / 360 / -, 12 solves 1.5 / 7.5 / -,
  eigensolve 20 modes 37.5 / 410 / -, 1.6 / 10.4 GB / -; PARDISO type 2 METIS factorization 0.67 / 6.4 / 28.4, 12
  solves 0.035 / 0.36 / 1.8, eigensolve 2.6 / 18.1 / 61.2, 1.4 / 5.3 / 11.1 GB (NGsolve before: 2.1 / 20.9 / above
  16 GB, eigensolve 6.7 / 45.3). The SuperLU case of 209k ran beside a build. End to end at 53k (free mesh, 10
  modes), scipy / PARDISO: ComputeEigenmodes 22.8 / 2.5 s, HCB with two RBE2 interfaces 16.2 / 2.0 s, with two RBE3
  interfaces 50.8 / 3.2 s, frequencies equal to 3e-14 and modes to 3e-10; with PARDISO at 212k 19.9, 15.9, 21.2 s.
  The eigensolve is now the larger part: 100 single solves that ARPACK asks one after the other.
- Test: sparseFactorizationTest.py (types 2, -2, 11 against scipy, the inertia of K - sigma M, Factorize with a new
  shift, the refusals; linearSolver='pardiso' against 'scipy' for the free modes and the HCB modes of RBE2, RBE3 and
  both); the same result with and without MKL (the path without MKL checks the ValueErrors; not run here, as venvP312
  has MKL). Documentation: solver.md (generated), theoryModal.md, performanceErrors.md, revisions.md,
  internals/sparseSolvers.md (section 3, the decisions), internals/femPackage.md, FEMredesign.md L8 "Built".

### RG15.7.11 — NGsolve-free sister examples of the CMS tutorials (2026-12-09, #4001)

- Done by a sub-agent in a worktree, reviewed and taken over: `python/Examples/CMStutorial.py` (sister of `NGsolveCMStutorial.py`, the hinge)
  and `python/Examples/CMSexampleCourseNative.py` (sister of `CMSexampleCourse.py`, the link of the course), both
  without NGsolve: a 2D quad mesh of 9-node quads from `QuadMeshBetweenLines` - at each pin a core (a square of
  n x n quads and four patches up to the circle of the bolt) and a ring up to the outline, the bar between the rings
  -, the 2D pieces joined in the example (`np.unique` of the rounded points, so that the tetrahedra split of
  `CreateExtrudedMesh` is the same in every extrusion), two `CreateExtrudedMesh(..., elementType='Tet10')` (the plate
  and the pins) and `Merge(tolerance=1e-8)`; then `ComputeMassAndStiffnessMatrices`, the modes of the original, the
  same joint, loads, sensors and simulation. No library change; the mesh generators were enough (the structured
  rotor/cylinder generator of the parallel step was not used).
- Hinge: the geometry is exact up to the quadratic arcs (the round end of radius 1.6h, the bolt, the bushing with its
  hole only below the plate, as the CSG of the original). 5335 nodes; mass 5.13708 kg against 5.13722 kg of the
  NGsolve mesh of second order. Free-free eigenfrequencies (Hz) sister 11.356, 20.296, 25.763, 34.187, 56.595,
  66.622, 91.461, 111.172; NGsolve maxh=0.005 Tet10 (32606 nodes) 11.345, 20.279, 25.193, 34.038, 56.349, 66.126,
  90.600, 109.887 (0.1 % to 2.3 %); a finer sister (18379 nodes) 11.347, 20.283, 25.257, 34.062, 56.414, 66.221,
  90.877, 110.132 (within 0.3 %): the remaining difference is discretization. The original as it is (Tet4, maxh=0.01,
  1138 nodes) gives 20.79, 21.83, 40.32, ... - far too stiff. Bushing position at t = 2 s: sister
  [-0.398266, -0.024688, -0.037944], NGsolve Tet10 [-0.398292, -0.024652, -0.037757]; max von Mises 3.07e5 against
  3.23e5 (Tet4 original 3.05e4); the bushing position history differs by 0.03 % (x) and 1 % (y) of its range.
- Course link: the outline (circles ra, fillets f, bar) is exact up to the quadratic arcs; the 2 mm rounding at the
  bolt base and the 2 mm chamfers at the bolt end and the hole are not meshed (no extrusion gives them); the
  interfaces are the cylinders without the 2 mm at each end, which is the cylindrical part they have in the original
  (with the full 20 mm the HCB frequencies were 4 % higher: 107.35, 109.62, ...). Layers of 4 mm put the nodes there;
  14970 nodes, mass 0.121572 kg against 0.121243 kg (+0.27 %, the chamfers and the rounding). HCB frequencies (Hz)
  sister 103.50, 104.45, 271.30, 272.31, 373.45, 487.92, 499.56, 590.86; NGsolve Tet10 (40715 nodes) 102.64, 104.16,
  268.95, 271.34, 371.10, 482.25, 497.35, 586.28 (0.3 % to 0.9 %); original as it is (Tet4, 6143 nodes) 107.25,
  108.16, 280.99, ... With 10 layers the sister gives 101.91, 102.85, ... - the frequencies of the rigid RBE2
  interfaces still move by 1 % to 2 % with the mesh at their edges. Pendulum angle of the frame: within 0.015 rad over
  2 s (-1.5984 / -1.6013 rad at 0.25 s, -1.7104 / -1.7251 rad at 1.25 s); the elastic displacements of the tip
  (0.1 mm to 0.3 mm, at about 100 Hz) differ in phase.
- Found: the original `CMSexampleCourse.py` takes its sensor nodes by `GetNodeAtPoint(p, tolerance=1e-2)`, which
  returns the first node within 1 cm, not the nearest (`nTip` at [0.2635, -0.0086] instead of [0.266, 0]); the sister
  has nodes at both points and uses the default tolerance.
- The originals' headers name their sisters and vice versa; `theoryModal.md` and the description of
  `ObjectFFRFreducedOrder` name `CMStutorial.py`; the examples are found by `runTestExamples.py` by their folder (no
  registration), the docs pages are generated. Raytraced start and end of both sisters looked at (the bolt and the
  bushing tube below the plate of the hinge, the fillets, the bolt and the hole of the link, the swing).
- Times: CMStutorial.py 2 s in all (eigenmodes 0.7 s); CMSexampleCourseNative.py 11 s (HCB modes 7.6 s, from the
  432 interface nodes per interface).

### RG15.9 — The chapter FEM of the user manual (2026-12-09, #4002)

- Done by a sub-agent in a worktree, reviewed and taken over: the user manual has the top-level chapter *Finite elements*
  (`docs/manual/FEM.md`, label `sec-fem`), placed after Robotics in `index.md` and `pdfIndex.md`, with two sub-pages:
  *Modes and model order reduction* (`FEMmodes.md`, `git mv` of `theoryModal.md`) and *Solid finite elements*
  (`FEMsolids.md`, `git mv` of `theorySolids.md`); `theoryFEM.md` (the 1D Gauss/Lobatto rules) is moved as text into
  `FEMsolids.md`, *Integration*, and deleted. The chapter *Theory and formulations* keeps multibody, dynamics,
  rotations, contact, curves and surfaces, and points to the new chapter.
- `FEM.md`: the four bodies of a mesh (ObjectFFRFreducedOrder, ObjectSolidFEM/ObjectSolidElement,
  ObjectGenericODE2, ObjectFFRF) and the modules; the FEMmodel - data, generators, the imports (NGsolve, Abaqus, Ansys,
  gmsh, Matrix Market), sets and materials, CheckMesh, ScaleGeometry, Merge, TieSurfaces, surfaces and patches,
  GetEmbeddedPoint, the export, Save/Load -; the matrices with the backends and linear solvers; the examples. The text
  on meshes, ties, checks and node queries that was in the CMS page moved there, the function details stay in the
  generated pages, which the chapter links.
- `FEMmodes.md`: the import section reduced to what a reduced body needs; the sections reordered (eigenmodes,
  Hurty-Craig-Bampton, reference conditions, the new section *The reduced body* - CreateFFRFReducedOrderObject, its
  markers and sensors, the limit of linearity and the join to ObjectSolidFEM -, interfaces, node weighting, rotation of
  interfaces, modal tools and damping, stresses); the stress modes for all element types.
- `FEMsolids.md`: the page covers ObjectSolidElement too - a table of the types, the rules of the hexahedra, wedges
  and pyramid with `enforceFullIntegration` and the warning of CreateSolidFEM about Hex20 rows, the line rules
  (label `sec-integrationpoints` kept), the limits of ObjectSolidElement (no history, no heat).
- All section labels are kept (`sec-theory-cms*`, `sec-theory-solids*`, `sec-integrationpoints`), so the links of
  the item definitions and the generated pages need no change; new labels `sec-fem`, `sec-fem-femmodel`,
  `sec-fem-matrices`, `sec-theory-cms-reducedbody`, `sec-theory-solids-integration`, `sec-theory-solids-pressure`.
  File links fixed in README.rst (readthedocs URLs), docs/dev/internals/interfaceElements.md,
  docs/dev/design/FEMredesign.md and tools/benchmarks/markerSuperElementRigidInterfaceStudy.py; `Lobatto` added to
  the names of tools/checkHeadings.py. Size: the three pages 1255 lines before, 1403 now (the overview, 188 lines).
- Gates: the html docs (-W) build without warnings; checkTocs, checkHeadings (only the known solver.md finding),
  checkLandingPages, checkEncoding, checkMathMacros OK; regeneration a no-op.

### RG15.7.24 — backend='pardiso' instead of the argument linearSolver; GetSolidSurfacePatches with featureAngle pi/5 (2026-12-10, #4004)

- The maintainer, 2026-12-10, on the questions of RG15.7.22 and RG15.7.23: in `ComputeEigenmodes` and
  `ComputeHurtyCraigBamptonModes` `backend` chooses the factorization ('native' SuperLU, 'ngsolve' the Cholesky of
  NGsolve), so PARDISO is the third backend, `backend='pardiso'`; the argument `linearSolver` (in no release) is removed.
  It had allowed the invalid `backend='ngsolve', linearSolver='pardiso'` and reused the name of the settings structure
  `simulationSettings.linearSolver`. `_CheckBackend` takes the three names; the docstrings, FEM.md, performanceErrors.md,
  revisions.md, femPackage.md, sparseSolvers.md and FEMredesign.md L8 say `backend='pardiso'`; sparseFactorizationTest
  checks `backend='umfpack'` refused (result unchanged). The release notes of #3998 and #3999 changed by
  `exudev issue modify --force`.
- `GetSolidSurfacePatches(featureAngle=0.2*np.pi)`: with pi/4 a tube of 8 facets, whose neighbouring normals differ by
  exactly 45 degrees, split by rounding into strips on one cylinder and not on the other (10 patches instead of 4 or
  18). 36 degrees keeps a coarse rotor of 12 facets round and separates 45-degree chamfers; the docstring says that a
  cylinder of exactly 360/featureAngle facets splits by rounding. femSurfacePatchesTest checks tubes of 12 (4 patches)
  and 8 facets (18 patches): 78.1024 (was 76.1024).

### RG5.9.17 — PardisoMKL of the solvers without the two refinement steps of every solve (2026-12-10, #4003)

Done by a sub-agent in a worktree, reviewed and taken over: measured first, then changed. `PardisoSolver::Factorize` (src/Linalg/PardisoMKL.cpp)
kept `iparm[7] = 2` of `pardisoinit`, with which MKL refines every solve twice (two more solves and a product with the
matrix), perturbed pivots or not.

**Measured** (venvP311, MKL 2025.1, 8 threads of MKL, `pardiso.parameters = {7: 2}` against `{7: 0}`, each run in its
own process, two repetitions; the machine was shared with other agents, so the absolute times scatter by up to 30 %,
the ratios less; script `C:\DATA\cpp\ClaudeTemp_nosync\wt_RG5.9.17_out\benchRefinement.py`):

| model | n | Newton | per solve, iparm[7] = 2 / 0 | per factorization 2 / 0 | wall 2 / 0 |
|---|---:|---|---:|---:|---:|
| revolute chain 100 bodies, 500 steps | 1,300 | modified | 147-159 / 68-73 us | 1.2 / 1.1 ms | 0.62-0.68 / 0.43-0.44 s |
| revolute chain 100 bodies | 1,300 | full | 176-187 / 80-99 us | 0.4 / 0.4 ms | 0.84-0.91 / 0.74-0.82 s |
| revolute chain 1000 bodies | 13,000 | modified | 1.36-1.44 / 0.56-0.57 ms | 3.1-3.3 / 2.9-3.0 ms | 4.7-5.1 / 2.8-2.9 s |
| revolute chain 1000 bodies | 13,000 | full | 1.4-2.8 / 0.64-0.67 ms | 2.6-5.5 / 2.5-2.7 ms | 6.8-23 / 5.7-5.8 s |
| spring chain 1000 mass points | 3,000 | modified | 1.4 / 0.23 ms | - | 4.5 / 1.8 s |
| spring chain 5000 mass points | 15,000 | modified | 4.4 / 1.1 ms | - | 14.0 / 6.1 s |
| spring chain 5000 mass points | 15,000 | full | 2.2 / 0.28 ms | 9.5 / 5.2 ms | 9.1 / 3.8 s |
| Tet10 cantilever (solidFEMCantilever, refinement 2), static, 10 load steps | 19,926 | full | 21-23 / 7.9 ms | 97-100 / 95 ms | 6.1-6.4 / 5.5 s |
| the same, dynamic, h = 2 ms, 20 steps | 19,926 | modified | 16.0-16.4 / 4.9-5.0 ms | 154 / 145 ms | 3.6 / 1.9 s |
| Tet10 cantilever, refinement 3, static | 61,854 | full | 103-133 / 40-49 ms | 0.77-1.0 / 0.75-1.05 s | 42-56 / 38-56 s |
| the same, dynamic, h = 2 ms, 20 steps | 61,854 | modified | 97-131 / 40-53 ms | 0.86-1.05 / 0.86-1.0 s | 23-31 / 15-17 s |
| the same, dynamic, h = 0.5 ms, 20 steps | 61,854 | modified | 131-145 / 32-36 ms | (2 factorizations) | 24-28 / 6.9-7.8 s |

The factorization is the same (its time scatters with the load); a solve takes a quarter to a half of the time. The
results changed by round-off (the chain end positions in the 13th digit, the FEM tips identical to 12 digits), the
residuals of the checks stay 1e-16 ... 6e-10, the Newton iterations and the numbers of factorizations are identical;
none of these Jacobians had perturbed pivots (the 1-2 perturbed pivots of #3538 at 61,347 coordinates and h = 2 ms
did not appear with this mesh and load). For comparison, EigenSparse solves the spring chains in 25 us (1000) and
161 us (5000) - PARDISO stays slower in the back-substitution, as performanceErrors.md says.

**Perturbed pivots.** MKL documents `iparm[7] = 0` as "two steps of refinement when perturbed pivots occur"; MKL 2025.1
does not refine at all with 0 (`iparm[6]` = 0 after the solve, also with 16 and 1283 perturbed pivots, checked with
`_PardisoFactorization` on a permuted diagonally dominant matrix without scaling and matching). Hence the rule of the
step: `iparm[7] = 0` after `pardisoinit`, and after each numerical factorization `iparm[7] = 2` if `iparm[13] > 0`,
else 0 - unless `pardiso.parameters` gives index 7, which is then kept. The revolute chain of 10 bodies without the
scaling and matching (`{10: 0, 12: 0}`) gets 30 perturbed pivots: the rule refines as `{7: 2}` (residual max of the
checks 2.3e-5, 181 refinement steps of Exudyn's check), `{7: 0}` leaves 8.4e-3 (1176 steps of the check; modified
Newton 3129 instead of 3125 iterations) - all still reach the reference.

**SparseFactorization** (exudyn.solver) passed `{7: 0}` explicitly, so it never refined, also not after perturbed
pivots; it now takes the default of PardisoSolver (refinement only after perturbed pivots), `allParameters = {1: 2}`;
its matrices of meshes are factorized without perturbed pivots, so nothing changes there (sparseFactorizationTest
result unchanged).

**Changed**: src/Linalg/PardisoMKL.cpp (the default and the rule), python/exudyn/solver.py (SparseFactorization's
parameters and docstring), definitions/structureDefsSimulationSettings.py (pardiso.parameters says the default of
iparm[7]), docs/dev/internals/sparseSolvers.md section 3 (a bullet on the refinement with the numbers, the
SparseFactorization bullet and the decisions table), docs/manual/revisions.md (What is new to use), test
pardisoSolverTest.py extended (the perturbed pivots without scaling and matching: the default refines as {7: 2},
{7: 0} has residuals > 10 times larger; all three reach the reference); its result is unchanged.

**Gates** (venvP311): build ok; regenerate clean after the commit; runTestSuite --parallel: all pass except
solidElementHex20Test, solidElementWedgeTest, solidElementReducedIntegrationTest, by 2e-13 ... 4e-12 - SerialTests whose
dense eigenvalues come from numpy (venvP311 has numpy 2.4.6/scipy 1.17.1, the references were made with numpy 2.5.5
of venvExuP313); they use neither PARDISO nor SparseFactorization; no reference value changed. pytest: the same three
plus test_issueTracker::testTheGeneratedPagesAreCheckedAgainstTheStore (trackerlog.md stale on v2-dev d790d9ba2, not of
this step); checkAll: only the known solver.py `__all__` order. After the build, the default (no parameters) runs
as `{7: 0}`: revolute chain of 1000 bodies 0.70 ms per solve against 1.49 ms with `{7: 2}`, Tet10 19,926 dynamic
6.7 against 26 ms - and now faster than EigenSparse's 8.6 ms per solve there (wall 2.4 / 5.4 / 3.4 s), against
the comment of python/Examples/solidFEMCantilever.py that PardisoMKL is slower for the dynamic part (a finding, left
for the maintainer). PerformanceModels: none
uses PardisoMKL (perfSolidFEM and perfLargeMassSpringChain take EigenSparse); the models above are their PARDISO
counterparts.

### RG16.16.1 — The linear reduced rotor of CreateRotorMesh on bearings: Campbell diagram and critical speeds against the full mesh (2026-12-10, #4008)

Done by a sub-agent in a worktree, reviewed and taken over: the test model `ffrfRotorCampbellTest.py`, the baseline of R4 (tests 3 and 4).

- **Model.** A shaft (r = 25 mm, 0.8 m) with a thin disk (r = 150 mm, 15 mm thick) at 0.25 m, `CreateRotorMesh` of
  Hex20 (8 around, 1 radial division, 845 nodes), the two bearing seats `bearing0.outer`, `bearing1.outer` as RBE3
  interfaces of HCB modes with `frame='none'` (the modes hold the rigid motions), 8 eigenmodes; the frame node
  (RotationRxyz) held by CoordinateConstraints but for the rotation about z, which is free; the torsion of seat 0 tied
  to the frame by a GenericJoint (rotation z only); CartesianSpringDampers 2e7 N/m to ground at the RBE3 averages of
  the seats (MarkerSuperElementPosition), 1e8 N/m axial at seat 0. Per speed `ComputeSteadyMotion` and
  `ComputeLinearizedMotion(computeEigenvectors=True)`.
- **Found: the frequencies are those of the rotating frame.** The modal coordinates of a body whose frame spins are in
  the rotating frame; a free frame (translations and tilts in the frame, the rest in the modes) makes the linearized
  system time-periodic (the bearing coupling A(theta) Psi), so only the frame held but for the spin gives a constant
  system - and only for isotropic bearings. Each mode is classified by its circumferential harmonic n (Fourier on the
  rings (r, z) of the revolved mesh, radial/tangential/axial) and its whirl s in the rotating frame; the fixed-frame
  frequency is |f + s n Omega/(2 pi)|. `ComputeCampbellDiagram(whirlOutput=marker)` gives rotating-frame whirls and
  cannot know n (an n >= 2 or n = 0 mode has an orbit of round-off at the axis).
- **Full-order reference.** The full mesh in the rotating frame, M q'' + 2 Omega X M q' + (K + Kb - Omega^2 Mp) q = 0,
  Kb the springs on the RBE3 averages (exactly the MarkerSuperElementPosition position), Mp = kron(I, diag(1,1,0)) M the
  spin softening: the linear equations the FFRF body contains. Shift-invert of the first-order pencil by the n x n
  factorization of K + sigma Omega G + sigma^2 M (sigma = -1) and ARPACK with ncv = 2k + 20: 0.1 s per speed for 2535
  coordinates (the library's sparse branch of `ComputeCampbellDiagramFromMatrices` took 2.5 s per speed, the dense one
  36 s; ARPACK with the default ncv took 7 to 22 s at standstill, by the Jordan block of the free torsion).
- **Results (8 eigenmodes, 0 to 1500 rad/s).** Reduced against full: 2e-5 (first bending) and 7e-4 (conical) at
  standstill, at most 1.1e-3 over the speed; the critical speed (forward, order 1) 690.89 against 690.88 rad/s (2e-5);
  orthotropic bearings (ky = 2 kx) at standstill 109.418/115.951/345.854/404.233 Hz against
  109.415/115.949/345.606/403.990. Convergence at 1500 rad/s: 4 eigenmodes 17% (backward conical), 8: 1.1e-3,
  12: 7e-4; the umbrella mode needs 16 (2% stiff with 8 and 12).
- **Found: the linear FFRF misses the centrifugal moment on a tilted section.** Against a Timoshenko beam with rigid
  sections and the gyroscopic matrix: 1.3 and 2.5% softer at standstill (where the shaft enters the disk), but with the
  speed the 3D whirl falls below the beam: at 1500 rad/s forward 1 -3.7%, backward 1 -8.1%, backward conical -26%. The
  same beam with -Omega^2 Gb/2 in the stiffness (the rotary inertia of the axial displacements without the centrifugal
  moment, which the linear kinematics of the rotating frame lack and the stress stiffening supplies) gives the first
  mode to 1.4% and the forward conical to 0.5% over the speed; with a thick disk (60 mm, tried, not in the test) the
  beam without the moment is within 8% on all four branches at 1500 rad/s, the beam with it off by up to 31%. The remaining
  backward conical gap of the thin disk is its veering with the backward whirl of the disk mode of one nodal diameter,
  also unstiffened. So the gyroscopic splitting of a disk is right only to first order in the speed without K_G.
- **Test 4 (no double counting), baseline.** The umbrella mode of the disk: reduced 1005.39 -> 1005.25 Hz, full
  985.75 -> 985.60 Hz from 0 to 1500 rad/s (-1.5e-4 in both): spin softening only. The Rayleigh quotient with the
  plane-stress prestress of the rotating annular disk gives S = 1.0 to 1.1, +3% at 1500 rad/s, which R4 must add.
- **Pitfall seen in the raytraced images:** a CartesianSpringDamper from a ground marker at the origin to a seat at
  z = 0.02 has a preload: the axial spring shifted the rotor by 2 cm; the ground markers are at the seat centers.

### RG15.7.13.4 — Nodal loads from a pressure or a traction on a surface set (2026-12-10, #4006)

- Done by a sub-agent in a worktree, reviewed and taken over: `FEMmodel.GetSurfaceLoadVector(surfaceSet,
  pressure=0, traction=None)` (mesh.py) returns the consistent 3n nodal load vector f_i = int N_i (-p n + t) dA of the
  reference configuration; positive pressure pushes into the body, traction a force per area in mesh coordinates; the
  surface set by name or as rows [element, face].
- Existing API checked: `GetNodeWeightsFromSurfaceAreas` gives weights of a node list (lumped HRZ fractions for Tri6,
  Tri3 only otherwise, a Python loop over triangles), not consistent loads of faces; `LoadSurfacePressure` on
  `MarkerSuperElementSurface` is the follower load of an ObjectSolidFEM, not a vector for modes or ObjectGenericODE2.
  No equivalent existed.
- Implementation: face shape functions from `exudyn.cUtilities.SolidFaceShapeFunctions`, evaluated once per
  integration point, the faces of one size at once (einsum, `np.add.at`); the integration points are those of
  `LoadSurfacePressure` (SolidFaces.h `FacePoints`: 1 point Tri3, 6 Dunavant points Tri6, 2x2 Gauss Quad4, 3x3 Quad8),
  so both loads agree to rounding. A private vectorized `_FaceNodesBySize(faces)` gives the outward face nodes for all
  types (the orientation reversal of `GetSolidElementFaceNodes`, which loops over faces in Python, without its loop).
  The table of points is repeated in Python with a comment pointing to SolidFaces.h.
- The docstring says how to use the vector: `forceVector` of the ObjectGenericODE2 of
  `CreateLinearFEMObjectGenericODE2`, a LoadForceVector per node of `CreateSolidFEM`, loadVectors of
  `ComputeInertiaReliefModes`, forces of `CheckStaticResponse`, a static mode, and Phi^T f as LoadCoordinate on the
  modal coordinates of a reduced body.
- Test femSurfaceLoadTest.py (0.4 s in the suite): (1) blocks of all seven types: constant pressure on the closed
  surface has resultant and moment below 1e-13, pressure plus traction on the top face give force and moment of the
  load at its center; (2) the unit cube: Tri3 corners 1/6 and 1/3 (diagonal), Tri6 corners 0 and mid nodes 1/6 and 1/3,
  Quad4 1/4, Quad8 corners -1/12 and mid nodes 1/3 (pressure 1, area 1) to 1e-14; (3) cylinders of Tet4, Tet10, Hex8,
  Hex20 (the quadratic ones with curved faces): closed surface zero, half of the outer face p 2 R L to 1e-14;
  (4) cantilever 1 x 0.1 x 0.1 of Hex20 (16x2x2, ObjectSolidElement), end traction: tip deflection 1.916096 mm against
  Timoshenko 1.916190 mm (ratio 0.99995); a Tet10 cantilever (ObjectSolidFEM) under top pressure as nodal loads against
  LoadSurfacePressure(Reference): relative difference 3.9e-15. Result 1.9160956880376752.
- Raytraced: the Tet10 cantilever under the top pressure, reference and deformed (scale 10), contour of u_z.
- Gates (venvP312): build OK; regenerate clean after the commit; runTestSuite.py --parallel: all 565 test models and
  133 mini examples successful; pytest: only the trackerlog check fails (stale trackerlog.md on v2-dev, not from this step), test_checkPythonMath passes after np.arctan2 -> cMath.atan2 in the test; checkAll: only the known solver.py __all__ order.

### RG15.7.13.5 — Linear meshes converted to quadratic ones: Tet4 to Tet10, Hex8 to Hex20, wedges and pyramids (2026-12-10, #4007)

- Done by a sub-agent in a worktree, reviewed and taken over: `FEMmodel.ConvertToQuadraticElements()`
  (mesh.py; name as proposed, in the style of VolumeToSurfaceElements/MergeCoincidentNodes) converts Tet4 -> Tet10,
  Hex8 -> Hex20, Wedge6 -> Wedge15 in the node order of Abaqus; returns the edges [node0, node1] of the new nodes.
- The FEMmodel has no quadratic pyramid (`_solidElementNodes`: Pyramid5 only), so a mesh with Pyramid5 is refused
  (ValueError) - converting the other elements would leave a non-conforming mesh. A mesh with ties is refused (the tie
  weights belong to the linear faces), as Merge does; a block with a linear type and its quadratic type in one dict
  is refused (the merged key would change the element numbering).
- Vectorized: the edges of all linear elements sorted per row, `np.unique(axis=0, return_inverse)` gives one mid
  node per edge; edges that are edges of quadratic elements already in the mesh (a mixed Tet4/Tet10 mesh) take their
  existing mid node (one more unique over the known and the new edges); new nodes numbered after the existing ones
  in the lexicographic order of their edges, at the midpoints of the straight edges (a curved surface keeps its
  facets; the generators put the mid nodes on the circles).
- Kept: element numbers, element sets, surface sets [element, face], materials. Node sets get the mid nodes of the
  edges whose two nodes are in the set; a set with weights gets weight 0 for them (docstring: recompute, e.g.
  GetNodeWeightsFromSurfaceAreas). metaData['nodeLabels'] is extended by ''. The surface is recomputed (Trigs6 of
  Tet10); mass and stiffness matrices set to None (they have the wrong size, so no keepMatrices option) and the modes
  cleared by `_ClearModes`.
- Test femQuadraticElementsTest.py (about 1 s): (1) blocks of Tet4, Hex8, Wedge6 converted against CreateBlockMesh
  of Tet10, Hex20, Wedge15: same nodes to 1e-14 up to the numbering, same elements, CheckMesh True, node sets
  extended, surface set unchanged, matrices/modes deleted, eigenfrequencies equal to rtol 1e-9 (seen: 2e-14 Tet,
  2e-12 Hex); (2) rotors of Tet4 and Hex8 converted against CreateRotorMesh of Tet10/Hex20 with the mid nodes moved
  onto the straight edges: same mesh, same node/surface/element sets, same eigenfrequencies; (with the mid nodes on
  the circles the 8-division rotor is about 2.5 % stiffer); (3) Hex8 + Wedge6 merged against Hex20 + Wedge15 merged,
  and Tet4 merged with Tet10 (the converted elements take the existing mid nodes of the common face) against a Tet10
  block; a quadratic mesh stays; (4) Pyramid5 and ties refused. Result 1.6081704054007406, testTolerance 1e-10 (the
  sparse eigensolver).
- Raytraced: the converted rotor (Tet4 -> Tet10, CheckMesh True), reference and first bending mode drawn curved by
  the Trigs6 of the converted surface.
- Gates (venvP312): build OK; regenerate clean after the commit; runTestSuite.py --parallel: all 566 test models and 133 mini examples successful (femQuadraticElementsTest 1.30 s in parallel); pytest: only test_issueTracker::testTheGeneratedPagesAreCheckedAgainstTheStore fails (trackerlog.md stale on v2-dev, not from this step); checkAll: only the known solver.py __all__ order.

### RG15.7.25 — Hex8 and Hex20 meshes drawn with the edges of the mesh only, Hex20 faces curved through their mid nodes (reduced and solid bodies) (2026-12-10, #4014)

- Done by a sub-agent in a worktree, reviewed and taken over.

The rotor of RG16.16.1 (CreateRotorMesh, Hex20, 8 circumferential divisions)
was drawn as an octagon of flat triangles with their diagonals: ObjectFFRFreducedOrderInterface took
`GetSurfaceTriangles6() or GetSurfaceTriangles()`, and `GetSurfaceTriangles6` is empty unless the mesh is pure Tet10,
so a Hex20 mesh fell back to two flat corner triangles per quadrilateral, all edges drawn with `showMeshEdges`;
`ObjectSolidElement` drew its faces as flat fans through the corners, not as mesh faces.

- C++: `GLTriangle` and `GLTriangle6` have `GLhiddenEdges hiddenEdges = 0` (bit k: the edge from point k to k+1 is
  not an edge); the OpenGL edge pass sets `glEdgeFlag` per vertex, the raytracer and `SplitTriangle6Anisotropic/
  Uniform` skip hidden edges, `SplitTriangle6Uniform` (GetGraphicsData flatShapes) hides the edges inside a 6-node
  triangle. The default of every existing triangle is unchanged.
- `EXUvis::AddMeshFace(nFaceNodes, points, colors, graphicsData, itemID, isFiniteElement=true)`: 3 nodes a flat
  triangle as before, 4 two triangles with the diagonal 0-2 hidden, 6 a GLTriangle6 as before, 8 two GLTriangle6 with
  the mid node of the diagonal and its color at the serendipity centre x_c = -1/4 sum(corners) + 1/2 sum(mids) and the
  diagonal hidden (normals of the geometry, hasNormals=false, so the tiling of a shared edge depends only on the edge
  and stays crack-free; for a face of degree <= 2, e.g. the cylinder faces of a rotor, the two 6-node triangles
  reproduce the serendipity face exactly).
- `CObjectSuperElement::UpdateGraphics` (ObjectFFRF, ObjectFFRFreducedOrder, ObjectGenericODE2, ObjectSolidFEM): a row
  of triangleMesh ends at its first -1 and has 3, 4, 6 or 8 nodes, drawn by AddMeshFace. One check
  `CheckTriangleMesh` for the four objects (3 to 8 columns, valid node numbers, -1 only after the last node, 3/4/6/8
  nodes per row); ObjectSolidFEM had no check of its triangleMesh before.
- `SolidObjects::DrawSolidElement` (ObjectSolidElement, ObjectSolidTetrahedron): positions and contour colors at all
  nodes, each face by AddMeshFace, so the faces are finite-element faces (showMeshFaces/showMeshEdges), quadrilaterals
  without diagonal, Hex20/Wedge15 and also Tet10 faces curved. Interior faces between elements are still drawn by each
  element (unchanged).
- Python: `FEMmodel.GetSurfaceFaceNodes()` - for a mesh of solid elements with quadrilateral faces the faces of
  `_SolidMeshSurface` with their mid nodes, padded with -1 (8 columns for Tet10 + Hex20); any other mesh
  `GetSurfaceTriangles6() or GetSurfaceTriangles()` exactly as before (same triangles, same order). Used by
  ObjectFFRFreducedOrderInterface, ObjectFFRFinterface, CreateLinearFEMObjectGenericODE2 and the NGsolve GenericODE2;
  stored interface files (trigList) load as before. `SC.renderer.GetGraphicsData()` gives `hiddenEdges` of
  `triangles` and `triangles6`; `PlotImage(trianglesAsLines=True)` leaves hidden edges out.
- Counts (GetGraphicsData): rotor Hex20 before 272 flat triangles, all edges, after 272 6-node triangles with 272
  hidden diagonals; Hex8 block 3x2x2 reduced 64 triangles, 64 hidden; Tet10 block 64 6-node triangles before and after,
  none hidden. femMeshDrawingTest.py (new, 0.3 s, result 1171): Hex8/Hex20 2x2x2 reduced 48 triangles / 6-node
  triangles with 96 drawn edges (48 mesh edges twice), as solid elements 96 with 192; Tet10 the 6-node triangles of
  the surface with their points; Hex20 + Tet10 in one 8-column matrix; three refused rows.
- Gates (venvP312): build ok; regeneration clean after the commit; runTestSuite --parallel: all 568 test models and
  133 mini examples successful, no reference changed except the new model; pytest -q in python/testing all passed;
  exudev pytest --graphics passed (graphics references unchanged); checkAll: only the known solver.py `__all__` order.
- Images (raytraced, mesh edges on): C:/DATA/cpp/ClaudeTemp_nosync/wt_RG15.7.25_out/rotorHex20_before.png against
  rotorHex20wide_after.png (same view; round disk, no diagonals), rotorHex20_after.png (closer), blockHex8Reduced,
  blockHex8Solid, blockHex20Reduced, blockHex20Solid (_before/_after), blockHex20BentContour_after.png.

### RG15.7.26 — Contour plots on Hex20 faces without the spot of the lowest color at the face centre (2026-12-10, #4021)

- Found by the maintainer in ffrfRotorCampbellTest.py with `fem.ComputePostProcessingModes(material=steel)` and a
  StressLocal contour: a dark spot in the middle of every Hex20 face. Cause (from RG15.7.25, #4014):
  `EXUvis::AddMeshFace` computes the serendipity centre of an 8-node face also for the colors and clamped each channel
  to [0,1]; a contour color still holds the raw value there (normalized later in `VisualizationSystem`), so a stress
  of 1e7 became 1, drawn near the minimum. Displacement contours below 1 m hid it in the images of RG15.7.25. The
  raw contour value is no longer clamped; femMeshDrawingTest.py checks the color at the centre of the faces of
  constant stress of a bent Hex20 block (result unchanged).
- The stresses themselves are right: an imposed pure bending field u = (nu k x y, k/2 (z^2 + nu (y^2 - x^2)),
  -k y z) gives sigma_zz = -E k y to 1e-11 on a Hex20 block and to 2 percent on the curved Hex20 cylinder and rotor
  mesh (Tet10 cylinder 6 percent, Hex8 4-9 percent), the other components below 5 percent on the curved Hex20 mesh;
  the stress modes of `ComputePostProcessingModes` times the modal coordinates equal the stresses of the displacement
  field computed directly.
- What the picture of the rotor shows besides: the reduced rotor of RG16.16.1 (8 Hurty-Craig-Bampton modes, frame
  none) in its steady motion at 1000 rad/s has a largest stress of 2.5e6 in the disk against 1.3e8 of the full mesh
  under the same centrifugal load (Lagrange multipliers for the rigid motions): the basis lacks the static centrifugal
  shape, which R3 of FEMredesign.md adds (inertia-relief modes of the omega^2 loads). The stresses of a reduced rotor
  need it as much as the stiffening.
- Images (raytraced): scratchpad img/blockSzz, cylSzz, cylMises _before/_after (the spots, then the linear field).

### RG2.16.3 — wheels.yml uploads the test suite log from python/logs (2026-12-10, #4025)

- The step "Upload tests" of `.github/workflows/wheels.yml` looked for `python/TestModels/testSuiteLog_V*.txt` with
  `if-no-files-found: ignore`; runTestSuite.py writes `python/logs/testmodels/` and, when that log exists,
  `python/logs/tmp/`. The path takes both; maintainer's approval 2026-12-10. A log written inside the container of a
  Linux build stays there (cibuildwheel copies only the wheels back).

### RG16.16.4 — FEMmodel.ComputeCampbellDiagram in the turning frame with spin softening, mapped to the fixed frame (2026-12-10, #4011)

- Before: `useCorotationalFrame=False` solved M q'' + Omega X M q' + K q = 0, which is not an equation of a 3D solid
  (the free translations normal to the axis whirled at the speed), `True` doubled the gyroscopic term without the spin
  softening. Now both solve the equations of the turning frame, M q'' + 2 Omega X M q' + (K - Omega^2 M_perp) q = 0;
  `False` (the default) maps each mode to the fixed frame by its circumferential harmonic n and turning sense s,
  |f + s n Omega/(2 pi)|, for meshes of revolution, `True` gives the turning frame for any mesh.
- `FEMmodel.GetCircumferentialHarmonics` is the classification of ffrfRotorCampbellTest.py moved into the library
  (the test uses it, its result unchanged to the bit); the range of harmonics is set by the largest ring of nodes, as
  on a ring of 4 nodes harmonic 3 aliases with 1 (the coarse beam of femModalToolsTest.py).
- `ComputeCampbellDiagramFromMatrices` takes `speedSquaredStiffnessMatrix` (K + Omega^2 K2): the spin softening now,
  the geometric stiffening of R3 later; its eigen solution is `_MatrixModes`, shared with the FEMmodel function.
- Found: the free translations of the turning frame are a double, defective eigenvalue i Omega, accurate to 1e-6
  only; the tilts of a free mesh normal to the axis come out at about 1 percent of the speed instead of zero and the
  nutation, the missing centrifugal moment of the linear kinematics (RG16.16.1) - documented in FEMmodes.md.
- femModalToolsTest.py checks both frames, dense and sparse, and the harmonics of translations and of the rotation
  about the axis (result unchanged). Suite: 568 and 133 pass; pytest, docs and checkAll (the known solver.py order) pass.

### RG15.7.27 — A color per material of a mesh (2026-12-10, #4027)

- `SetMaterial(material, elementSet, color=None)` stores a color with the material; `ComputeMassAndStiffnessMatrices`,
  which stores its materials anew, keeps them. `FEMmodel.GetSurfaceFaceColors` gives one RGBA row per face of
  `GetSurfaceFaceNodes`: the element of each face found by its corners in the surface of `_SolidSurface`, its material
  by the element sets of `metaData['materials']` (the whole mesh first); a material without a color takes one of a
  fixed list of seven soft colors by its position; no rows for a mesh of one material without a color, so that such
  bodies look as before.
- New visualization parameter `faceColors` (one RGBA row per row of triangleMesh, or empty) of ObjectGenericODE2,
  ObjectFFRF, ObjectFFRFreducedOrder and ObjectSolidFEM: a getter of `VisualizationObjectSuperElement` with an empty
  default (ObjectKinematicTree has no mesh colors), the face color in `UpdateGraphics` instead of the object color, a
  contour plot replacing it as before; the size checked with triangleMesh before the assembly.
- The reduced interface (ObjectFFRFreducedOrderInterface: stored and saved as `faceColors`, files without it load with
  none), ObjectFFRFinterface, `CreateLinearFEMObjectGenericODE2` and the NGsolve nonlinear body pass them;
  `CreateSolidFEM(color=None)` gives the objects of an element set the color of its material, the former red without
  materials. One ObjectSolidFEM over several materials follows with RG15.8.16 (#4028).
- Raytraced: a block of two materials as a reduced body, red and green as stored (image in the scratchpad).
  femMeshDrawingTest.py checks Hex8 and Tet10 blocks of two materials as reduced, linear and solid bodies, and a wrong
  size refused (result unchanged). Suite: 568 and 133 pass; pytest, docs, checkAll (the known solver.py order) pass.

### RG15.7.27.1 — GetSurfaceFaceColors for faces between the domains of an NGsolve mesh (2026-12-10, #4030)

- The examples set of RG2.16 failed in NGsolveFFRF.py with a KeyError of GetSurfaceFaceColors (since #4027, not
  run by the suite): the surface of the glued OCC geometry has the faces between its two domains, which are no
  boundary faces of the elements. Such a face now takes the color of an element that has all its corners (the
  lowest number); NGsolveFFRF.py gives 1246 and 8845 faces in the two colors. femMeshDrawingTest.py appends a face
  between its two sets to the surface of the TET10 block (result unchanged, 1171).

### RG2.16 — TestModels in 15 subfolders by the feature under test (2026-12-10, #4019, #4023, #4024)

- The 577 test models moved by `git mv` into rigidBodies 43, connectors 31, contact 77, beams 29, ancf 27, solids 28,
  fem 35, ffrf 29, robotics 37, symbolic 63, userFunctions 30, solvers 53, analysis 21, graphics 23, system 51, by the
  assignment of the survey (tmp/RG2.16/assign.py, the two newest FEM tests into fem); `modelLibrary.py` and
  `testData/` stay in the root, `slidercrankRefSolM0.1_tol1e-6.txt` went into testData/.
- The runners: `testRunnerTools.ModelPaths` maps the bare name to its path by os.walk and raises for a name in two
  folders; the keys of runTestSuiteRefSol.py, the logs, the output folders solution/<name> and the pytest ids stay
  bare names. runTestSuite.py and the parallel path run the model by its path, with the working directory
  python/TestModels as before; `CheckTestCoverage` counts the models of the subfolders (578: 569 referenced, 9 not run).
- The models: 33 paths from `__file__` one level up ('..', 'testData'), and the four that read from the working
  directory (sliderCrankFloatingTest, heavyTop, explicitLieGroupIntegratorPythonTest, sliderCrank3Dtest; the
  verification data in docs/verification) from their file, so that each model runs from any directory.
- The generators: the item pages search the subfolders, sorted by name as before, links to the folder path; the
  index of the test models has a section per folder (`testModelFolders` in examplesDocsEmitter.py, the one list of
  the folders); the pages stay flat, with their labels. The rules for a new model (the tie-break order, unique
  names, data from `__file__`) in WORKFLOW.md §5. The paths 'TestModels/x.py' in definitions, manual, dev
  documentation and code by a script (tmp/RG2.16/links.py).
- #4023: the Details of bricardMechanism, relativeRotationTranslationMechanism, rigidBodySpringDamperIntrinsic,
  contactSphereSphereTest, loadUserFunctionTest and PARTS_ATEs_moving say what each model tests.
- #4024: doublePendulum2DControl.py and objectFFRFreducedOrderShowModes.py into Examples/, interfaceTest.py into
  PerformanceModels/ (deliberately not run there, the times printed). doublePendulum2DControl.py had rotted: its user
  functions indexed the float of `GetMarkerOutput` (#3794) and asked a coordinate marker for CoordinatesTotal; fixed,
  it runs headless.
- Suite (parallel) 569 and 133 pass; pytest, docs, checkAll (the known solver.py order) pass; the examples set
  found #4030 (RG15.7.27.1) and passes after it.

<a id="rg2-closed-2"></a>
### RG2 closed again — the cleanup review of RG2.16 (2026-12-10)

- What RG2.16 left behind, read once more: `sys.path.append('../TestModels')` "for modelUnitTest" in two test models
  and five examples, dead since modelUnitTest is gone and wrong for a model in a subfolder: removed. The reason of
  objectFFRFreducedOrderStressModesTest in DeliberatelyNotRun named a path bug that the paths from `__file__` had
  removed: now only the optional pyansys. Nothing else; the group is closed again.

### RG16.16.5 — Geometric stiffening matrices: GetInertiaLoadVectors and ComputeGeometricStiffeningMatrices (2026-12-10, #4029)

- New module `exudyn.FEM.stiffening` (mixin of FEMmodel): `GetInertiaLoadVectors` (mass matrix times the unit body
  force fields: the six omega_i omega_j, the angular and the translational acceleration, about the origin of the
  mesh) and `ComputeGeometricStiffeningMatrices` (R3): the static responses with the support of P14, the derivative
  of the tangent along each response by the central difference of the temporary system with nonlinear kinematics
  (`_TemporarySolidSystem`, `_TangentStiffness`, `_GeometricStiffness`, the prototype of RG16.15.1; all element
  types, exact for SVK), projected and symmetrized; stored in `fem.geometricStiffening` with `outsideBasis` (P13).
  `ComputeMassAndStiffnessMatrices` uses the same temporary system.
- The support needs the frame and the interfaces of the basis, which were not stored: the HCB basis now keeps
  `'frame'` and `'interfaceNodes'` in `modeBasis`, and `ComputeInertiaReliefModes` keeps the keys when it appends. P12
  ("a new basis clears it") by a property `modeBasis` of FEMmodel whose setter clears `geometricStiffening`; saved and
  loaded with the file (NPZ, PKL, HDF5 checked).
- The warning: only when the basis lacks the centrifugal deformation of all three axes (#4021), as a rotor needs that
  of its own axis only. For a clamped support there is no basis function for the static load response yet; the test
  appends it by hand (a candidate for RG16.16.6).
- The derivative is the full dK_T/du . u_k: the geometric stiffness of the stress plus the initial-displacement part,
  as decided (the exact derivative); for a beam the latter is of the relative size (h/L)^2.
- femGeometricStiffeningTest.py: the resultants of the unit loads; a clamped Hex20 blade (20 x 2 x 1, full rule):
  flapwise Southwell coefficient 1.1997 against 1.1927 of an Euler-Bernoulli beam with the centrifugal tension
  (0.6 percent; checked by a Hermite beam in the scratchpad), the reduced blade against the full mesh with its own
  stiffness to 1e-4; the free rotor of RG16.16.1 with frame none and the inertia-relief mode of omega3^2: the stretch
  in the span (the stresses of #4021 no longer missing), the umbrella mode rises 3.1 percent at 1500 rad/s (Southwell
  1.04, the expectation of FEMredesign.md 5.2), constant without stiffening. 2.7 s.
- Suite: 569 and 133 pass; pytest, docs, checkAll (the known solver.py order) pass.

<a id="rg4-77"></a>
### RG4.77 — ROS2MobileManipulator.py: the crash of the glfw window (2026-12-12, #4015)

**Log.** Reproduced in venvROS2 (activated by activate.bat; without activation numpy's BLAS fails to load, exception
0xc06d007f, a matter of the environment) with the render window open: "render window stopped because of error",
"solver stopped by user" after 0.19 s - the first camera image of `ROSInterface.AddCameraPublisher`. Two causes, one
behind the other:
- the camera publisher found out whether its view is enabled by catching the `ModelError` of
  `SC.renderer.GetState(viewID)`; every PyError sets the flag that stops the render loop (StopRendererOnError), also
  when Python catches the exception. Now a flag of the publisher; the general problem is #4082 (a caught Exudyn error
  stops the open render window).
- the render loop zooms every enabled view at its ZoomAll request; `GlfwRenderer::ZoomAll` asked for the window of
  the view also when it does not draw, and a view enabled without a window (`EnableView(viewID, createWindow=False)`,
  for the raytracer) has none: "RenderView::GetWindow: not yet set". ZoomAll now draws only a view with a window.
After both, the example runs 12 s with the render window, the autopilot and the camera. No test model: the case needs
an open render window; the suite runs without one.
Gates (venvExuP313): build, regeneration, suite --parallel 586 and 133 pass, pytest, checkAll.

<a id="rg4-78"></a>
### RG4.78 — interactive.AnimateModes scales the modes of systemEigenVectors by scaleAmplitude (2026-12-10, #4016)

- scaleAmplitude acted only on the modes of a node; the coordinates of a mode are now written by the module-level
  `_SetModeShapeCoordinates(mbs, mode, amplitude)` for both cases, with the slider value times scaleAmplitude.
  test_animateModes.py checks both cases without the dialog. The two callers with systemEigenVectors use the default 1.

<a id="rg16-15-1"></a>
### RG16.15.1 — The tangent and the geometric stiffness of the temporary system tested for all element types (2026-12-10, #4031)

- The private functions came with RG16.16.5. test_femTangentStiffness.py, for Tet4, Tet10, Hex8, Hex20, Wedge6,
  Wedge15 and Pyramid5 of CreateBlockMesh with St. Venant-Kirchhoff: the tangent at a random displacement against
  the central differences of the residual (1e-6 relative) and against the system-wide numerical Jacobian of the
  static solver (1e-5), symmetric; for linear fields u = G X, w = H X the quadratic forms of the tangent and of
  dK_T/du . u against the closed forms of the energy (1e-10 and 1e-8). All 14 cases pass in about 2 s.

<a id="rg16-16-6"></a>
### RG16.16.6 — The stiffening of a reduced body through a forceUserFunction, the R4 prototype (2026-12-10, #4032)

- `FEMmodel.ComputeStaticResponseModes(loadVectors, fixedNodes)`: the static responses with nodes clamped, appended to
  the basis as ComputeInertiaReliefModes does for a free body (the stretch of a blade). The private
  `_FixedStaticResponse` is shared with CheckStaticResponse and the clamped support of ComputeGeometricStiffeningMatrices,
  which now take the ties of TieSurfaces as constraints there too; femGeometricStiffeningTest.py uses it instead of
  its own solve (result unchanged).
- ffrfGeometricStiffeningTest.py (ffrf): the force -(sum_k p_k Kbar_k) q of the modal coordinates in a
  forceUserFunction, p_k from the Tait-Bryan angles and rates of the frame, on a 1 m steel beam of 20 HEX20 (fully
  integrated; the reduced rule leaves spurious modes in a row of single elements), 6 HCB modes plus the stretch.
  (1) Kane, Ryan and Banerjee in their ratios (Omega_s/omega_1 = 1.58, T_s omega_1 = 57; their data E = 7e10,
  rho = 3000, A = 4e-4, I = 2e-7, L = 10): the tip deflection in the rotating frame within 1.3 percent of
  ObjectBeamGeometricallyExact2D (-0.0575 L, as their -0.57 m), the solid 1 percent stiffer; the linear body at
  30 L at 0.7 T_s. (2) Linearized steady motion at lambda = 3 and 6: the flapwise frequency 0.17 and 0.25 percent below
  Hodges and Rutkowski (4.7973, 7.3604), the in-plane one omega_flap^2 - Omega^2 within 6e-4; the matrix model of
  R3 gives the same Southwell value to 1e-4. (3) The rotor of ffrfRotorCampbellTest.py: umbrella +2.8 percent, backward
  conical whirl 235.9 to 274.4 Hz (the beam with rigid sections about 319), forward 1 +2.4 percent. 2 s in all.
- Not done here: the full ObjectSolidFEM in the spin-up, which needs the frame loads of RG16.16.9 (moved to
  RG16.16.7); ANCF was left out, the beam suffices as the reference.

<a id="rg5-9-18"></a>
### RG5.9.18 — solidFEMCantilever.py: PardisoMKL also for the dynamic part (2026-12-10, #4012)

- The comment said PardisoMKL is slower for the dynamic solve; RG5.9.17 measured 6.7 ms against 8.6 ms of EigenSparse
  per solve without the refinement steps. The comment is corrected and the dynamic part keeps the solver chosen for the
  static one (EigenSparse at the default meshRefinement = 1, so the run is unchanged).

<a id="rg15-7-13-6"></a>
### RG15.7.13.6 — GetSolidElementFaceNodes vectorized (2026-12-10, #4013)

- `GetSolidElementFaceNodes` calls `_FaceNodesBySize`, which takes the elementSet and returns the rows in faces of its
  node rows, so that the result keeps the order of faces; groups of a size without faces are skipped (a Pyramid5
  surface of quadrilaterals only had an empty group of triangles). Checked against the loop of before on the shuffled
  surface faces of block meshes of all seven types with every nodesPerFace: identical; 9600 faces of Hex8 in 0.006 s
  instead of 0.17 s.

<a id="rg15-8-9"></a>
### RG15.8.9 — A mesh of hexahedra, wedges and pyramids from Abaqus and gmsh, and the documentation (2026-12-10, #4035)

Done by a sub-agent in a worktree: the mixed mesh of design note solidElements.md section 6 and the documentation of
the solid elements beyond the tetrahedra.

- **Found**: gmsh is not installed in venvP313 (no network used), so the mixed mesh files are written by a script with
  numpy only, independent of the mesh functions of Exudyn: `python/TestModels/testData/abaqus/makeMixedMeshes.py`
  writes `abaqus/blockMixedLevel1.inp`, `abaqus/blockMixedLevel2.inp` (C3D8, C3D6, C3D5 blocks, element sets hexa,
  wedges, pyramids, node sets clamped and tip, a steel with *Solid Section) and `gmsh/blockMixed.msh` (level 1, version
  4.1 ASCII, element types 5, 6, 7 and the physical groups of the same sets, quads of the end faces). The importers of
  Abaqus and gmsh needed no change: both give the same mesh, the sets and the material. The docstring of
  `ImportFromAbaqusInputFile` still said that only Tet4/Tet10 meshes give the matrices - wrong since #3984, corrected;
  it now says that C3D8R is computed as C3D8 and C3D20 as C3D20R (the default rules). The theory page said that a
  mesh of several materials is several objects - outdated since #4028, corrected.
- **The mesh**: a block 1 x 0.2 x 0.2 of cubic cells (10 x 2 x 2 and 20 x 4 x 4), hexahedra, the cells in
  0.4 < x < 0.6 split into two wedges each (extruded in z, the diagonal alternating; the triangles only on the outer
  faces z = 0 and z = 0.2, so that all faces to the hexahedra are quadrilaterals), the cells in 0.6 < x < 0.8 into six
  pyramids about a node at the centre of the cell (all outer faces of the cell are pyramid bases). The all-Hex8
  counterpart is `CreateBlockMesh` on the same cells.
- **Results** (`femMixedMeshImportTest.py`): the mass to 1e-12, six zero-energy modes, the patch test across the types
  7e-15 at the 17 inner nodes. The relative errors of the first five eigenfrequencies of the free block against Hex20
  of 20 x 4 x 4 cells (within 2e-5 of 30 x 6 x 6): Hex8 10 x 2 x 2 0.082, 0.082, 0.093, 0.119, 0.119; mixed 0.091,
  0.181, 0.201, 0.125, 0.144; Hex8 20 x 4 x 4 0.021, 0.021, 0.027, 0.031, 0.031; mixed 0.024, 0.051, 0.062, 0.034,
  0.039. Both converge with h^2 (ratios 3.2 to 3.8); the mixed mesh has up to about twice the error of Hex8 in the
  bending in y and the torsion, which strain the linear triangles of the wedges in their plane. The static tip
  deflection of the clamped block (CreateSolidFEM per element set on shared nodes, the material of the import,
  geometrically nonlinear, 1e5 N): -13.4 / -3.9 percent of Hex20 for the mixed meshes, -13.1 / -3.8 percent for Hex8.
  The test takes 0.5 s with the imports of scipy (Hex20 of 10 x 2 x 2 cells as its reference, within 4e-4 in
  bending and 4e-3 in torsion of the converged values). Raytraced images of the level-2 mesh (types in colors) and of
  its bending stress xx after the static solution looked at: the wedge diagonals alternate, the pyramid cells show
  their bases outside, the stress is linear over the height and continuous across the types.
- **Documentation**: `docs/dev/internals/solidTetrahedra.md` is the internals page of all solid elements: title and
  introduction, the new section 10 (the types, the rules and their zero-energy modes, the pyramid, what stays with
  the tetrahedra, meshes of several types, conformity and the measurements above), the verification table with the
  solidElement*, femSolidElementTypesTest and femMixedMeshImportTest; the file name kept (a rename to
  solidElements.md would move a tracked file and change 9 links - left for the maintainer). The item pages of
  `ObjectSolidElement` (section *A mesh of elements*: CreateSolidFEM, conformity of the faces) and `ObjectSolidFEM`
  (the other types as ObjectSolidElement); FEM.md (imported meshes of several types), FEMsolids.md (the workflow, the
  accuracy of Hex8 and of the mixed mesh), revisions.md, the design note section 6.
- Finding: `bodies.deformationScaleFactor` does not scale the drawn solid elements: #4037, RG15.8.17.

<a id="rg16-16-9"></a>
### RG16.16.9 — Euler and Coriolis loads of a moving frame: LoadDistributed FrameMotion (2026-12-10, #4033)

Done by a sub-agent in a worktree: R2 of FEMredesign.md as a new field of `LoadDistributed`,
`DistributedLoadType.FrameMotion` (value 3), with 12 parameters `[xA, omega, omega_t, aA]` - a point of the frame, the
angular velocity and angular acceleration of the frame and the acceleration of the point, all in the frame, which is the
global frame of the model. Force density `-rho (aA + omega_t x r + omega x (omega x r) + 2 omega x v)`, `r = x - xA`, at
the current position and with the relative velocity; analytic derivatives `b_x = -rho (alpha~ + omega~ omega~)` and
`b_v = -2 rho omega~` (the gyroscopic matrix). The infrastructure of #3600 carried everything else: `ObjectSolidFEM`
(the density of the material of each element, #4028), `ObjectSolidTetrahedron`, `ObjectSolidElement` and position
markers integrate the field and assemble both Jacobians; nothing in the objects changed. The convergence warning of
#3991 lists the field as a third kind; `Assemble` refuses another number of parameters; the drawing is the arrow at xA
along omega (or along aA without rotation).

Interface choice: a field of `LoadDistributed` with constant parameters, not parameters of `ObjectSolidFEM` and not a
node of the frame. It serves R5/R6 (constant speed: static centrifugal state, tangent, complex eigenvalues) directly and
works on every body that integrates a field; a time-varying frame (the spin-up) sets the parameters in a
`preStepUserFunction` with the values at t + h, where the implicit integrator fulfills the equations. A frame given by a
node would be the full-order FFRF, which `ObjectFFRF` already is.

Test `solids/solidFEMFrameMotionTest.py` (5.5 s, in SlowTests):
- the derivatives by q and q_t on a deformed TET10 cube with random velocities against central differences of the
  right-hand side: 2.6e-10 and 2.5e-10; the velocity derivative skew-symmetric; the field against a user function of the
  same formula 1e-16;
- a thin annular disk (a = 1, b = 2, thickness 0.05, a quarter of 12 x 1 x 6 cells TET10) against the plane-stress
  solution: largest error of the nodal radial stress 1.2 %, of the hoop stress 0.43 % of the largest hoop stress
  (24 x 1 x 12 cells: 0.34 % and 0.13 %);
- the Southwell relation of a steel cantilever (1 m, 20 mm square, 10 cells TET10) rotating about z through its root,
  `ComputeODE2Eigenvalues(computeAtStaticEquilibrium=True)` with `linearKinematics=False`: the Southwell coefficient of
  the flapwise mode against Hodges and Rutkowski +0.79 % at 3 base and +0.86 % at 6 base; the in-plane frequency against
  sqrt(omega_flap^2 - Omega^2) 8e-5 and 2.6e-4; with `computeComplexEigenvalues=True` (the Coriolis matrix) the
  eigenvalues purely imaginary (|Re| 5e-9), flapwise unchanged (2e-7), in-plane 0.09 % lower (Coriolis coupling with the
  stretch);
- the spin-up beam of Kane, Ryan and Banerjee, the full mesh in the hub frame with the frame motion at the end of each
  step, against ObjectBeamGeometricallyExact2D: largest tip deflection 0.0557 L against 0.0576 L, error 3.9 % of the
  largest deflection (10 cells, 1000 steps; 20 cells, 2000 steps: 1.8 %, 8 s) - the solid of 10 cells is 1.4 % stiffer
  in bending than the Euler-Bernoulli beam;
- FrameMotion with 6 parameters refused.
Raytraced images of the disk (undeformed, hoop stress on the deformed disk) and the beam (start, at 0.5 T_s bent back
against the rotation) checked.

Findings: two pytests fail on Python 3.11 (#4038, RG1.9.9); in P311 three solid element tests differ by 2e-12 to 4e-12 with numpy 2.4.6 (none in venvExuP313).

<a id="rg16-15-2"></a>
### RG16.15.2 — ComputeMassAndStiffnessMatrices(prestressState=...): the tangent at a prestressed state (2026-12-10, #4036)

- Done by a sub-agent in a worktree: `prestressState` (last parameter, default None) of
  `FEMmodel.ComputeMassAndStiffnessMatrices` is a displacement field of the mesh nodes, a vector of 3n or an n x 3
  array in the order of nodes['Position'], e.g. `np.array([mbs.GetNodeOutput(n, Displacement) for n in nodeNumbers])`
  after a static solve of a CreateSolidFEM system. Decided with section R1 of FEMredesign.md: the displacement field
  only, no load case solved inside - the static solve with its supports and loads is the user's model, and a
  displacement field also covers states not of a solve (a uniform stretch, the u_k of R3). The temporary system
  then has linearKinematics=False, its initial coordinates are set to the field and ComputeLinearizedSystem gives M
  and K_T; the loads holding the state count as dead loads; M is that of the reference (total Lagrangian), identical
  to the linear one. Stored in massMatrix and stiffnessMatrix as before, so modes, HCB modes and reduced bodies use
  it. A wrong size is refused with a ValueError before anything is changed. Only CMS.py changed; stiffening.py untouched.
- femPrestressedStiffnessTest.py (fem): (1) cantilevers 1 x 0.1 x 0.1 of 4 TET10 and 4 HEX20 (full rule), SVK
  E = 1e7, clamped, tip load (200, 0, -30) N, nonlinear static solve (tip -0.0595 / -0.0598 m): the tangent at the
  static displacements against the ODE2 block of the static solver's Jacobian, analytic 1.0e-15 / 5.0e-16 and
  numerical (system-wide) 1.0e-7 / 2.9e-8 relative to the largest entry; it differs from the linear K by 3.9 / 5.0
  percent; M unchanged; zero prestress gives the linear K (1e-12) and M exactly. (2) A square steel plate
  1 x 1 x 0.05 of 8 x 8 x 2 HEX20, the nodes on the mid-plane edges fixed, uniform stretch eps = 2e-3 in x, y with the
  plane-stress transverse strain (N = E eps h/(1-nu)): (1,1) mode 239.41 Hz without, 309.23 Hz with the tension;
  Kirchhoff 246.64 and 315.11 Hz (the solid plate is 3 percent lower, converged in the mesh: 239.28 Hz with 16 x 16,
  239.18 with 4 layers - shear and rotary inertia about 1 percent, the soft support of the mid-plane edges the rest);
  the rise of omega^2 against N k^2/(rho h) is 0.9960. Result 548.6376619260781 (failed checks + f0 + f1), tolerance
  1e-8; 0.48 s in the serial suite.
- Open: a new stiffnessMatrix does not clear modeBasis or geometricStiffening, as before.

<a id="rg4-79"></a>
### RG4.79 — Views 1-3 take the scene size of view 0 at initialization, no clipping of large scenes before ZoomAll (2026-12-10, #4017)

Done by a sub-agent in a worktree:
- Found: `renderer.Start()` initializes the render states of all views (`maxSceneSize` = `openGL.advanced.initialMaxSceneSize`,
  1 by default) and disables views 1-3; the compute-max-scene request of the start is processed only for the views
  enabled at that update, i.e. view 0. A view enabled later by `renderer.EnableView` kept the scene size 1, and its
  near/far planes (`distance -+ zMaxSceneFactor*maxSceneSize`) cut a large scene; only a pending ZoomAll request (with
  `autoFitScene`) or a ZoomAll in the view computed its scene. The same holds without a window: a view enabled after
  `ZoomAll()` of view 0 had the size 1, and the raytracer, which takes the frustum from the render state
  (`ComputePerspectiveFrustum`), showed a 20 m checkerboard in perspective as a thin strip (15248 of 30000 pixels
  differed from view 0 with the same zoom, center and rotation).
- Done: `MainRenderer::EnableView` (src/Main/MainSystemContainer.cpp) gives a view that was not enabled the
  `maxSceneSize` and `boundingBox` of view 0, and with an active renderer sets the compute-max-scene request, so that
  the renderer computes the scene of every enabled view (in its rotation, with its hideMbs) at its next update. A view
  enabled again keeps its own size. Description of `EnableView` in definitions/pybindRenderer.py.
- Test: `testAnEnabledViewTakesTheSceneSizeOfView0` in python/testing/test_rendererState.py: 20 m scene, perspective
  0.5, tilted view; view 1 enabled after ZoomAll of view 0 has its maxSceneSize (28.6) and boundingBox, and with the
  zoom, center and rotation of view 0 (by SetState, without the scene size) the raytraced image of view 1 equals the
  one of view 0 pixel by pixel (before: maxSceneSize 1.0, 15248 pixels differ). Images before/after in
  C:/DATA/cpp/ClaudeTemp_nosync/wt_RG4.79_out (before_view1.png: the clipped strip; after_view1.png: the full scene).
- Not verified (needs a window): the OpenGL path with an active renderer (the compute request processed by the
  renderer thread). Manual check for the release: a scene of 20 m x 20 m, `autoFitScene=False`, `SC.renderer.Start()`,
  `SC.renderer.EnableView(1)`; view 1 shows the whole scene without clipping, without pressing ZoomAll in it.

<a id="rg4-80"></a>
### RG4.80 — The Add and Modify functions refuse a dict key the item does not have (2026-12-12, #4077)

Done by a sub-agent in a worktree: the dicts are read in the generated `SetWithDictionary` of each item, key by key,
so a key no item reads was dropped. The check is not in the generator but in one common function,
`CheckDictionaryKeys` (src/System/ItemParameterIDs.cpp), against the parameter table every generated item has
(`GetParameterIDTable`: all parameters, the visualization parameters `V...`, `name`, the former names). Checked
by script: the keys read by every `SetWithDictionary` and written by every `GetDictionary` are in the table (137 item
types), the type key (`objectType`, ...) is accepted in addition. It is called in `MainObjectFactory::AddMain{Node,
Object,Marker,Load,Sensor}` before `SetWithDictionary` (the item is deleted on the error, nothing is added) and in
`MainSystem::PyModify{Node,Object,Marker,Load,Sensor}` (the same defect). The error is an `ExudynValueError`
"AddObject: ObjectMassPoint has no parameter 'masss'; the closest names of ObjectMassPoint: mass", the closest names
by `difflib.get_close_matches(n=4, cutoff=0.6)` as the settings give them (RG4.53), called from C++ on the error path
only; without a close name the parameters are listed; a key that is not a str is an `ExudynTypeError`. The lookup
reads the key with `PyUnicode_AsUTF8` (no copy) and a binary search; the former names do not warn at the check (the
deprecation still comes from `SetWithDictionary`). Time of 1e4 `AddNode` + 1e4 `AddObject` of mass points (best of 5):
dict 40 ms -> 42 ms, item classes 111 ms -> 114 ms. Materials refused unknown keys already.
New test model system/itemDictionaryKeysTest.py: 8 refused cases (Add of the five kinds, ModifyObject, ModifyNode,
typo and unknown key), nothing added, and the dict of every item class of itemInterface is accepted (137 types).
The descriptions of the Add and Modify functions say it; revisions.md under "What can break a script".
Models that passed keys in vain (found by the suite and an AST scan of python/, docs/, definitions/, tools/ for dict
literals with a type key and for Modify calls): `'bodyFixed': False` on `MarkerBodyPosition` (a parameter of the
loads) in SpringDamperMesh.py, sparseMatrixSpringDamperTest.py, Examples/springsDeactivateConnectors.py,
3SpringsDistance.py, pendulum.py - removed, results unchanged; in 3SpringsDistance.py and pendulum.py also
`drawSize`/`color`/`graphicsData` without the prefix V on connectors and ground - renamed to `VdrawSize`, `Vcolor`,
`VgraphicsData`, which changes only the drawing (the ground frame of 3SpringsDistance is now drawn); `VdrawSize` on a
MassPoint (which has none) in pendulum.py removed. No other model of the suites passes a key in vain:
runTestSuite --parallel 585 test models and 133 mini examples successful, runTestExamples 241 of 242 (ffrfRotorWithDisks
hit the runner's solver timeout under the parallel load and runs through alone), runPerformanceTests 12 of 12, no
result changed.
- Merged 2026-12-12: the Modify functions are checked too (beyond the step, same defect); ffrfRotorTwoDisksTest.py into SerialTests (1.3e-13 in a parallel pytest run, alone exact).
- Findings, not fixed: internal entries of some parameter tables (the temp* values of FFRF/GenericODE2/ODE1/DAE, pContact of ContactConvexRoll, jointHTs of ObjectKinematicTree) are still accepted in a dict and ignored; mbs.ModifyObject(n, mbs.GetObject(n)) fails with "GraphicsData must contain a 'type'" (the placeholder of GetObject without addGraphicsData=True), as before.


<a id="rg6-45"></a>
### RG6.45 — SetModelView before the first image without a window is kept (2026-12-10, #4022)

Done by a sub-agent in a worktree:
- Found: `MainRenderer::SetModelView` called `ZoomAll()` only if the render state was already validly initialized
  (`!IsActive() && validInitialization`), and always for view 0. On a fresh SystemContainer the state is not valid, so
  SetModelView set zoom, center and rotation in the provisional state, and the first
  `RedrawAndGetImage(useRaytracer=True)` called `InitializeRenderState(true, true)`, which overwrote them with
  `initialZoom`, `initialCenterPoint`, `initialModelRotation`.
- Done: without an active renderer SetModelView initializes the render state at the first use
  (`InitializeRenderState(true, true)`) before it sets the view, and after setting it computes the scene size of the
  view given, in its new rotation, for the clipping planes (before: `ZoomAll()` of view 0, i.e. the wrong view for
  viewID 1-3). It no longer calls ZoomAll: a first version with `ZoomAll(true, viewID)` broke
  test_rosInterface.py (testCameraImage, testCameraInsideItsBody - white images), because ComputeZoomAll moves
  `camera.cameraPosition` of a camera-centric perspective view; SetModelView now leaves the camera where it is - for
  view 0 with a camera-centric perspective view this is a change: SetModelView without a renderer moved its camera in
  front of the scene before. Description of `SetModelView` in definitions/pybindRenderer.py.
- Test: `testTheModelViewBeforeTheFirstImageIsKept` in test_rendererState.py: SetModelView on a fresh container, the
  first image and the state keep zoom 6 and center [4,3]; the image equals the one of the old workaround (an image
  before SetModelView) pixel by pixel. Image after_setModelView.png in the out folder.
- Changed test model: python/TestModels/graphics/raytracerBackFaceTest.py called `SetModelView(3., ...)` before its
  first image and was calibrated on the view the bug left, zoom 1 (result 0.7 = fraction of back-face pixels in the
  right half). With the fix, zoom 3 was kept and the result became 0.1 (spheres small in the middle). The model now
  sets zoom 1., the view its reference was computed in; reference 0.7 unchanged (images bf_1.png, bf_3.png in the out
  folder).
- rendererNOGLFWexample.py: the ZoomAll of the workaround removed, the image identical. Findings: #4042 (zoom=0, RG6.45.1), #4043 (ShowImage modelRotation, RG6.45.2).

<a id="rg16-16-7"></a>
### RG16.16.7 — geometricStiffnessMatrices of ObjectFFRFreducedOrder, the analytic Jacobian, CreateFFRFReducedOrderObject(geometricStiffening=True) (2026-12-10, #4034)

- Done by a sub-agent in a worktree: R4 of FEMredesign.md in C++ as decided (P6, P9, P15). `ObjectFFRFreducedOrder` has
  the parameter `geometricStiffnessMatrices`, a numpy matrix of 6m x m: the blocks of omega1^2, omega2^2, omega3^2,
  omega1 omega2, omega2 omega3, omega1 omega3 with omega the angular velocity of the frame in body coordinates;
  `ComputeODE2LHS` adds sum_k p_k Kbar_k zeta to the modal rows (only with `computeFFRFterms`), the analytic Jacobian
  sum_k p_k Kbar_k in the block of zeta and C dOmega/dtheta, C G_local in the blocks of the rotation parameters and
  their velocities, C = [Kbar_k zeta]_k dp/domega, dOmega/dtheta = -G_local(theta_t) for Euler parameters and the
  derivatives of G_local theta_t by the angles 1 and 2 for Tait-Bryan angles. Empty (the default): the code of the
  object is unchanged (the branches test the row count). The consistency check refuses another size than 6m x m.
- Python: `_GeometricStiffnessMatrices` (stiffening.py) stacks the six blocks of 'omegaSquared' of
  `fem.geometricStiffening` and refuses missing matrices or those of another basis (`basisColumns`, P12);
  `ObjectFFRFreducedOrderInterface` keeps `fem.geometricStiffening`, `AddObjectFFRFreducedOrder(...,
  geometricStiffening=False)` and `mbs.CreateFFRFReducedOrderObject(..., geometricStiffening=False)` pass them. The
  interface file (SaveToFile) does not store them; the FEMmodel file does.
- ffrfGeometricStiffeningTest.py uses the object now and keeps the forceUserFunction as the comparison: spin-up beam
  1.2e-13, rotating beam 3.4e-13, rotor 9.4e-13 (the last two through the eigenvalues of ComputeLinearizedMotion);
  zero matrices give the eigenvalues of the linear body bit by bit; the stiffening part of the Newton Jacobian against
  the numerical one 6.8e-7 (Tait-Bryan) and 3.6e-8 (Euler parameters), the frame turning about all three axes; the
  refusals (matrices of a cleared basis, a wrong size). The result is unchanged (3.2008301563978367, 5e-16); the test
  runs 3.6 s and is in SlowTests now.
- Test 5 of R4, the basis independence: the rotor struck sideways at 1500 rad/s, frame none (Tait-Bryan, turning about
  z) against the same span in the mean-axis frame (Euler parameters, free): the disk motion in the fixed frame differs
  by 2.6 percent with the stiffening, 15 percent without it. Over a longer time (0.2 s, FFT, 5 Hz resolution) the
  backward conical whirl is 275 Hz (none) and 280 Hz (mean-axis) with the stiffening, 235 and 255 Hz without.
- Found: the C++ quadratic velocity vector of ObjectFFRFreducedOrder lacks the terms of dG/dt theta_t, which the item
  description lists and the Python user functions (FFRF.py) have; they vanish for Euler parameters and for Tait-Bryan
  angles turning about z only, so all tests passed. A stiff free rotor with Tait-Bryan angles and omega = (20, 0, 100):
  the C++ object 0.25 m off the rigid body and the user-function path after 0.02 s, with Euler parameters 5e-8. The
  test of the mean-axis frame uses Euler parameters for this reason. #4039, RG16.16.11.
- Found: a free rotor with Euler parameters fails with spectralRadius 1 (#4040, RG16.16.12).
- Not done (RG16.16.13, #4041): the comparison with the full ObjectSolidFEM (RG16.16.9); the three examples of Holzinger et al. (see the
  report: they need data not in the repository).
- Suite (parallel, venvP312): 571 and 133 pass; pytest passes after the parameter conversion record was re-recorded
  (the new matrix parameter in the rows of ObjectFFRFreducedOrder); checkAll (the known solver.py order); commit bd85940e1.

<a id="rg16-16-12"></a>
### RG16.16.12 — A free reduced rotor with Euler parameters and spectralRadius 1: expected, closed (2026-12-11, #4040)

- The maintainer: expected - the constraint of Euler parameters is an index 3 constraint, and generalized-alpha needs
  spectralRadius < 1 for index 3; the GGL solvers integrate it without numerical damping.
- Checked on a free rigid body (Euler parameters, omega = (20, 1, 100), 2000 steps over 1 s): generalized-alpha with
  spectralRadius 1 stops at t = 0.36 (minimum step size), 0.95 and TrapezoidalGGL run through.
- solver.md, parameter selection of generalized-alpha, says it; #4040 closed (won't fix).

<a id="rg1-9-9"></a>
### RG1.9.9 — Two pytests on Python 3.11: eval in a comprehension, the traceback of a cause (2026-12-11, #4038)

Done by a sub-agent in a worktree: both failures reproduced in venvP311 (1.14.260.dev1, built in the worktree).

- `test_graphicsRegression.testTheMostUsedSettings`: `NameError: name 'SC' is not defined` from
  `eval('SC.visualizationSettings.' + path)` inside a dict comprehension. Up to Python 3.11 a comprehension is a
  function scope of its own, and `eval` there sees neither the enclosing locals nor a closure (none is created for a
  name only in the string); PEP 709 inlines comprehensions from 3.12. The fault was in the test only: it reads the
  default value of each setting through `GetSetting(visualizationSettings, path)` (getattr along the path, the
  counterpart of `SetSettings`), the same check on all versions; no eval left in python/testing.
- `test_exceptions.test_theCauseKeepsTheTracebackIntoTheUserFunction`: `cause.__traceback__ is None` - a fault of the
  library a user meets: on 3.11 the chained ZeroDivisionError of a failing user function printed without the frame of
  the user function. pybind11 2.12 fetches with `PyErr_Fetch` up to 3.11 and keeps the traceback in
  `error_already_set::trace()`, apart from the value; only from 3.12 does the exception object carry it.
  `UserFunctionExceptionHandling` (src/Utilities/ExceptionsTemplates.h) stored `ex.value()` as the pending cause
  without it. It now sets the traceback on the value (`PyException_SetTraceback`) when the value has none, before
  storing the cause; on 3.12+ nothing changes. The printed chain on 3.11 shows `test_exceptions.py, line 148, in
  DivideByZero` again. The only place that stores a cause is this handler.
- Gates in venvP311: build ok; regenerate clean in content (only line endings of the worktree checkout); runTestSuite
  --parallel 571 of 574, the three known solidElement models through numpy 2.4.6 (Hex20 4.3e-12, Wedge 2.3e-12,
  ReducedIntegration 2.3e-13); pytest only those three fail, both tests of #4038 pass; checkAll only the known
  solver.py order. The check on 3.12+ is left to the main session. Commit 1a96f57fa on rg199.

<a id="rg16-16-11"></a>
### RG16.16.11 — ObjectFFRFreducedOrder: the dG/dt theta_t terms of Tait-Bryan angles (2026-12-11, #4039)

- Done by a sub-agent in a worktree: `CObjectFFRFreducedOrder::ComputeQuadraticVelocityVector` takes
  g = Glocal_t theta_t of the frame and adds, for g != 0, the blocks of the mass matrix at the rotation parameters
  without their Glocal times g: -A (m chi~ + P Z) g, Glocal^T (J + X Z + Z^T X^T + Z^T S Z) g and
  -(mXRefTildePsi^T + R^T Z) g on the left-hand side, the terms the item description and `UFforceFFRFreducedOrder`
  have. `ComputeODE2LHS` computes g only for nodes of `RotationRxyz` (`GetGlocal_t`); for Euler parameters g vanishes
  identically, for `NodeRigidBodyRotVecLG` Glocal is the unit matrix and `GetGlocal_t` zero - no gap there, and its
  Jacobian is the numerical one of the system anyway (`GetAvailableJacobians`: Euler parameters and Tait-Bryan
  angles only). The commented Python of these terms in the C++ is removed.
- The analytic Jacobian: the columns of the rotation parameters and their velocities come from the local differences
  of `ComputeQuadraticVelocityVector`, whose `Frame` now also computes g (`RotXYZ2Glocal_tTemplate`); the columns of the
  modal coordinates get the derivatives of the g terms analytic (-A P_k g, Glocal^T (X_k g + v_k + Z^T S_k g) with
  v = X^T g + S (zeta x g), -R_k^T g). The geometric stiffening needs nothing new: omega = Glocal theta_t, and its
  dOmega/dtheta of Tait-Bryan angles was already in RG16.16.7.
- The reproducer of RG16.16.7 (the rotor in the mean-axis frame, free, omega = (20, 0, 100), 0.02 s): the end of the
  shaft on Tait-Bryan angles 4.06e-5 m from the rigid body (before 0.25 m), as with Euler parameters (4.06e-5, the
  bending of the rotor), the user-function path and the numerical Jacobian the same distance to 1e-12;
  with geometric stiffening on both parametrizations 4.04e-5.
- ffrfGeometricStiffeningTest.py: (5) also compares the quadratic velocity terms of the ODE2 Jacobian, d/dq and d/dq_t,
  the columns of the frame and the frame rows of the modal columns, against numericalJacobian=True, the free beam
  tilting fast (omega = (30, -50, 40)): 1.1e-7 to 4.8e-6 (the largest in the d/dq_t block, also with Euler parameters
  1.8e-6); (6) the tilting rotor (400 steps): Tait-Bryan against the rigid body 4.0e-5, against Euler parameters
  3.5e-7, against the user functions (100 steps) 1.1e-16. The comment of (4) on #4039 updated; (4) keeps Euler
  parameters. Result 3.2008301563978367 unchanged within 5e-13 (the tiny tilt of the spin-up beam in the constraints);
  the test runs 3.8 s.
- Item description: "6 in case of Tait-Bryan angles" without "(not fully available for ObjectFFRFreducedOrder)".
  revisions.md: entry under "What can break a script".
- Suite (parallel, venvP312): 574 and 133 pass; changed against the run of RG16.16.7 only ffrfGeometricStiffeningTest
  (2.5e-13), ffrfRotorCampbellTest (1.3e-14) and flexibleRotorSteadyMotionTest (3e-15) - Tait-Bryan frames turning
  about z, g of the order of round-off; no reference value changed. pytest and checkAll: see the report.
- Found: `ObjectFFRF` (the full mesh) has the same gap - `ComputeFrameTerms` has no Glocal_t theta_t terms;
  `ObjectFFRFinterface.AddObjectFFRF` says "only implemented for Euler parameters", so it matters only for a frame node
  of Tait-Bryan angles added by hand. To be raised as an issue.
- Raised: #4045 (ObjectFFRF, RG16.16.14).

<a id="rg15-8-17"></a>
### RG15.8.17 — bodies.deformationScaleFactor for ObjectSolidElement and ObjectSolidTetrahedron (2026-12-11, #4037)

Done by a sub-agent in a worktree: `bodies.deformationScaleFactor` did not act on the single solid elements.
`ObjectSolidElement` and `ObjectSolidTetrahedron` are drawn by one template, `SolidObjects::DrawSolidElement`
(src/Solids/SolidSingleElement.h), which took the node positions of the Visualization configuration as they are.
`ObjectSolidFEM` was not affected: its visualization derives from `VisualizationObjectSuperElement`, which draws the
`triangleMesh` through `GetMeshNodePositionVisualization(i, deformationScaleFactor)`, reference plus scaled
displacement (#1813); the new test confirms this. DrawSolidElement now draws each node at reference + factor *
(visualization - reference), as the superelements and the beams do (factor 1 unchanged, without the extra lookup);
the contour colors still come from `GetOutputVariableBody(..., Visualization)`, the unscaled deformation, as in the
superelements. The node markers stay at the true positions (as on the beams); `MarkerNodesSurface` already draws its
nodes scaled, so it now follows the drawn faces. Documentation: the description of `bodies.deformationScaleFactor`
names SolidFEM among the superelements and the single solid elements; the drawing texts of ObjectSolidTetrahedron
and ObjectSolidElement say "with the displacements scaled by `bodies.deformationScaleFactor`" and list the setting.
Test solidDeformationScaleTest.py (solids): a HEX20 block (ObjectSolidElement, 288 drawn 6-node triangle points), a
TET10 block (ObjectSolidFEM, 216) and a TET4 ObjectSolidTetrahedron (12) with a prescribed displacement field in the
Visualization configuration, drawn with the scales 0, 1, 10 via GetGraphicsData: the largest drawn displacement with
scale 1 equals the largest nodal one (0.0103125, to float precision), with scale 10 the drawn offsets are ten times
those of scale 1 (atol 1e-5), the StressLocal contour colors equal for all scales; result 0.103125. Raytraced images
with scale 1 and 10 looked at: both blocks bent tenfold, the contour unchanged.

<a id="rg16-16-8"></a>
### RG16.16.8 — The reduced Campbell diagram with geometric stiffening: ComputeCampbellDiagram(reduced=True, geometricStiffening=True) (2026-12-11, #4044)

Done by a sub-agent in a worktree: R5 of FEMredesign.md.
- `FEMmodel.ComputeCampbellDiagram(..., reduced=False, geometricStiffening=False)` (CMS.py, the two arguments last):
  `reduced=True` projects M, K, the gyroscopic matrix 2 X M and the spin softening M_perp of the turning frame on
  `modeBasis` and solves the dense first-order problem of size 2m per speed (`_MatrixModes`, useSparseSolver not
  used); the eigenvectors are returned as the modes of the mesh Psi zeta, so that the circumferential harmonics of
  the mapping to the fixed frame and `TrackModes` work unchanged. `geometricStiffening=True` adds the block of
  omega_axis^2 of `fem.geometricStiffening` (through `_GeometricStiffnessMatrices` of stiffening.py, which refuses
  missing matrices or those of another basis) to the speed-squared stiffness: -M_perp,r + Kbar_axis, the stiffness of
  ObjectFFRFreducedOrder with geometricStiffnessMatrices turning about the axis. `geometricStiffening` without
  `reduced` is refused: no K_G of the full mesh is stored; its prestressed tangent at a speed comes from
  `ComputeMassAndStiffnessMatrices(prestressState=...)` (RG16.15.2). `reduced` without a modeBasis is refused.
- The prestressed full mesh of the check is the tangent of `prestressState` at the linear inertia-relief state
  u = Omega^2 u_z (one sparse saddle-point solve of K with the six rows R^T M in the test), not a nonlinear static
  solve with FrameMotion (R2): for steel they differ by O(Omega^4), and the R3 matrices are the derivative at u = 0.
- femReducedCampbellTest.py (fem, 3.2 s alone, in SlowTests): a coarse free rotor of CreateRotorMesh (HEX20, 8
  around, shaft 1 + 2 axial divisions, 1419 coordinates), 16 free-free eigenmodes with the six rigid motions and the
  inertia-relief mode of the rotation about z, the stiffening with inertia relief.
  (1) Without stiffening against the full mesh (sparse) at 0 and 1500 rad/s: 2e-4 (fixed frame, 6 frequencies:
  21.27, 21.27, 217.09/217.12, 331.85/331.86, 523.85/523.91, 525.31 Hz at 1500 rad/s).
  (2) With stiffening against the full mesh with the tangent at its centrifugal state at 1500 rad/s: the nutation
  27.44 against 27.51 Hz (2.6e-3), the bending modes 242.67/242.67, 347.02/347.01, 542.24/542.23, 590.19/590.23,
  805.05/804.97 Hz (at most 1e-4); the stiffening raises them by 3.5 to 12 percent (217.12 -> 242.67). The prestressed
  mesh has two more low frequencies (0.08 and 4.35 Hz) of its rigid motions, as its tangent lacks the stiffness of
  the centrifugal load that holds the state. Zero matrices give the diagram without stiffening bit by bit; the
  tracked diagram has the frequencies of the sorted one.
  (3) In the turning frame (`useCorotationalFrame=True`) against ComputeLinearizedMotion of ObjectFFRFreducedOrder
  with geometricStiffnessMatrices (CreateFFRFReducedOrderObject(geometricStiffening=True), Tait-Bryan frame turning
  about z at the speed by a velocity-level constraint, held otherwise, after ComputeSteadyMotion): 3.9e-10, the
  defective pair of the free translations at the speed left out.
  (4) The refusals: geometricStiffening without reduced, reduced without modeBasis, the matrices of a cleared basis.
  Result 2.5546085091386814 (failed checks plus the frequencies with stiffening at 1500 rad/s in kHz), tolerance 1e-8.
- The cost: the reduced diagram 0.07 s for 7 speeds; the full mesh with the sparse branch 0.4 s per speed at 1419
  coordinates, 2.5 s per speed at 2535 (the rotor of RG16.16.1).
- Found (not raised): the Hurty-Craig-Bampton basis of RG16.16.1 (RBE3 seats, frame none - in fact the default RBE2, see rg16-16-15) on the coarse rotor (shaft
  1 + 2 divisions) is 3 percent stiff in the free conical mode at standstill (667 against 648.6 Hz), with 8, 12 and
  16 eigenmodes alike; on the finer mesh of RG16.16.1 (3 + 6 divisions) 2.5e-3. The free-free eigenmodes give the
  full mesh on the coarse mesh to the digits printed at standstill and to 2e-4 at 1500 rad/s, so the test uses them. A free rotor is not what the fixed-interface basis is made for, but the
  missing convergence with the number of modes may deserve a look.
- Raytraced: the reduced rotor of the test at the steady motion at 1500 rad/s and after 2 ms (out folder
  wt_RG16.16.8_out, campbell_start.png, campbell_end.png): the disk at z = 0.25 on the shaft of 0.8 m, as meant.
- Gates (venvP315): build ok; regeneration clean after the commit; runTestSuite.py --parallel: all 571 test models and
  133 mini examples successful; pytest: only five test models fail that need ngsolve or h5py, not installed in venvP315
  (the runner of the suite skips them, test_testModels.py does not); checkAll: only the known solver.py `__all__` order.
  Commit dd538465d on branch rg16168.
- Raised: #4046 (pytest and the optional packages, RG1.9.10), #4047 (the HCB basis of the coarse free rotor, RG16.16.15).

<a id="rg16-16-13"></a>
### RG16.16.13 — The spin-up (part) of the reduced body with stiffening against the full mesh (2026-12-11, #4041)

Done by a sub-agent in a worktree: the spin-up part of the step; the three examples of Holzinger et al. are not done
(they wait for the data of the paper), so the step stays open.
- ffrfSpinUpSolidTest.py (ffrf, 3.2 s alone, in SlowTests): the spin-up beam of Kane, Ryan and Banerjee (1987) in
  their ratios (Omega_s/omega_1 = 1.58, T_s omega_1 = 57), a steel beam 1 x 0.02 x 0.02 m of 10 cells of TET10 clamped
  at the hub, the mesh of solidFEMFrameMotionTest.py (RG16.16.9); 1000 steps over 4/3 T_s, generalized-alpha 0.8.
  (1) ObjectFFRFreducedOrder of that mesh: 6 Hurty-Craig-Bampton modes with the root clamped (frame
  firstInterface) and the stretch of ComputeStaticResponseModes, `CreateFFRFReducedOrderObject(geometricStiffening=True)`,
  the frame of Tait-Bryan angles turning about z only by the angle of the hub (CoordinateConstraint with
  offsetUserFunction), held otherwise - the terms of #4039 vanish for this motion. (2) ObjectSolidFEM of the same
  mesh, nonlinear kinematics, in the frame of the hub: LoadDistributed FrameMotion with omega and omega_t of the
  hub at the end of each step (preStepUserFunction), computeLoadsJacobian = 2. (3) ObjectBeamGeometricallyExact2D,
  20 elements, in the fixed frame.
- Results, the tip deflection in the rotating frame: the largest -0.05574 L (reduced), -0.05567 L (full mesh),
  -0.05756 L (beam); the reduced body against the full mesh 0.48 percent of the largest deflection over the whole
  run, against the beam 3.5 percent (the solid of 10 cells is about 1.4 percent stiffer in bending than the
  Euler-Bernoulli beam, RG16.16.9: the full mesh against the beam 3.9 percent); the linear reduced body (no
  stiffening) diverges, 26 L at 0.7 T_s. Result 0.039847367485296895 (failed checks plus the two errors), tolerance
  1e-8.
- The geometrically exact beam is in the test as the third reference (cheap, 20 elements); ANCF left out.
- Raytraced (out folder wt_RG16.16.8_out, spinup_reduced_start/end.png, spinup_solid_start/end.png): the reduced
  body at 0.6 T_s turned by 12.08 rad (5.79 mod 2 pi, as the angle of the hub), the solid in the hub frame along x,
  its tip bent back against the rotation.
- Documentation: FEMmodes.md (the spin-up paragraph), revisions.md, the design note R4 test 1.
- Gates as for RG16.16.8 (the same run). Commit cb5a67b2b on branch rg16168.

<a id="rg6-45-1"></a>
### RG6.45.1 — SetModelView with zoom=0 fits the scene (2026-12-11, #4042)

Done by a sub-agent in a worktree:
- Found: `MainRenderer::SetModelView` stored the zoom as given; nothing ever treated 0 specially (since 1.11.0, the
  description "if zoom=0 then zoom will be computed automatically like in autoFitScene" was never implemented). Neither
  the raytracer nor the OpenGL renderer has a meaning for zoom 0: `SetModelView(zoom=0, ...)` gave an image with only
  the text and the coordinate system (933 non-background pixels of 200x150 in the probe, 7619 after ZoomAll), with and
  without a window.
- Done: with zoom 0, SetModelView sets rotation and center and then calls `ZoomAll(true, viewID)` - without a renderer
  this computes the scene in the new rotation and zoom and center at once (the same path as `renderer.ZoomAll()`), with
  an active renderer it sets the zoomAllRequest of the view, which the render loop executes at its next update with
  the scene size of the rotation set (the window case checked by code reading only: GlfwRenderer, the zoomAllRequest
  in the update loop calls `ZoomAll(viewID, false, !maxSceneComputed, false)` on the same RenderState the
  SetModelView wrote; until that update the previous zoom stays, 0 is never stored). Design choice: zoom=0 means "fit
  as ZoomAll", so the center is computed as well and the centerPoint given is not used (a zoom fitted around a
  foreign center would cut the scene); a camera-centric perspective view gets its camera moved as by ZoomAll.
  Description of `SetModelView` in definitions/pybindRenderer.py says so.
- Test: `testSetModelViewWithZoom0FitsTheScene` in test_rendererState.py: SetModelView(zoom=0, rotation) on a fresh
  container gives zoom, center and image pixel-equal to SetModelView(zoom=1, rotation) + ZoomAll(), and the scene
  covers more than 30 % of the image (39 %). Image zoom0_large.png in the out folder (tilted checkerboard with the red
  sphere, fitted).
- No reference value changed: no test model, example or library function calls SetModelView with zoom 0 (all calls in
  the repository pass a positive zoom; rosInterface computes it from the field of view).

<a id="rg6-45-2"></a>
### RG6.45.2 — ShowImage with modelRotation on an initialized container (2026-12-11, #4043)

Done by a sub-agent in a worktree:
- Verified, real: `exudyn.interactive.ShowImage(SC, modelRotation=R)` wrote R into
  `openGL.advanced.initialModelRotation` for the call and set it back afterwards; the settings set the render state
  only at its first use (`InitializeRenderState(true, true)`). A second call with another rotation gave the image of
  the first rotation pixel by pixel (probe: two rotations on one container, `(a != b).any()` False; the second image
  differed from the one of a fresh container with that rotation); after `SetModelView` the rotation given was ignored
  as well.
- Done: ShowImage puts the rotation into the render state with `renderer.SetState({'modelRotation': R},
  waitForRendererFullStartup=False)` (SetState initializes the render state at the first use, so the fresh container
  works as before; the wait is off because without a started renderer it would wait 2 s for a first frame). The
  settings are no longer touched. The rotation stays the one of the view for the following images (as it did after
  the first call before); `modelRotation=None` keeps the rotation of the view - the docstring said "None takes
  initialModelRotation of the settings", true only for the first image; it says now what happens.
- Test: `testShowImageTakesTheModelRotationOfEachCall` in test_rendererState.py: two calls with two rotations differ,
  the second equals a fresh container with that rotation pixel by pixel, the state holds it, a call with None keeps
  it, the settings are unchanged; after SetModelView(zoom 6, ...) a call with the rotation gives the same image.
  Images show_a.png, show_b.png in the out folder (a box with a sphere in two rotations).
- No reference value changed; the notebook tutorials call ShowImage with one rotation per container.

<a id="rg1-9-10"></a>
### RG1.9.10 — test_testModels.py skips the models whose optional package is missing (2026-12-11, #4046)

- Done by a sub-agent in a worktree (branch rg1910, venvP315 - no ngsolve, no h5py): `runTestSuite.py` does not
  skip by a list but by the error - a model that fails is skipped when `testRunnerTools.MissingTestsExtraPackage()`
  reads a missing package of the `[tests]` extra (`testsExtraPackages`: matplotlib, scipy, h5py, networkx, psutil,
  ngsolve/netgen) from its output (#2832); `OptionalPackageTests()` only drives `--fast` and the pytest marker.
  `test_testModels.py` ran the same model in its own interpreter but asserted `not run['failed']`; it now calls the
  same function on the output of a failed run and skips with "<model> needs <package>, which is not installed". In
  venvP315 the five models FEMmaterialArgumentsTest, NGsolveBackendTest, NGsolveTetrahedraImportTest (ngsolve),
  robotFromURDFdataTest and urdfRobotHDF5Test (h5py) are skipped instead of failing. FEMmaterialArgumentsTest imports
  ngsolve and netgen.occ unconditionally at the top (NGsolve in every part), so it is skipped as a whole, by the
  ImportError, in both runners. `test_urdfRobotData.py` already used `pytest.importorskip`; it failed in venvP313
  because that has roboticstoolbox 1.1.1, while `LoadURDFrobot` needs 1.5 (`roboticstoolbox.models.URDF.URDFRobot`):
  `importorskip('roboticstoolbox', minversion='1.5')`. WORKFLOW.md §5 says how both runners skip a missing package.
- Raised: #4050 (the lower bound 1.5 of roboticstoolbox-python in pyproject.toml, RG1.9.11).

<a id="rg16-16-14"></a>
### RG16.16.14 — ObjectFFRF: the dG/dt theta_t terms of Tait-Bryan angles (2026-12-11, #4045)

- Done by a sub-agent in a worktree: `CObjectFFRF::ComputeFrameTerms` takes g = Glocal_t theta_t of the frame and
  adds the blocks of the mass matrix at the rotation parameters without their Glocal, times g, to the left-hand side:
  -A PHItTM rfTilde g, Glocal^T rfTilde^T M rfTilde g and -M rfTilde g = M (I x gTilde) rF - three short additions
  to the existing omega terms (the g term rides on the products PHItTM rfTilde and rfTilde^T M rfTilde already
  formed, and the mesh rows use omegaTilde^2 + gTilde). These are the terms that the item description lists
  ($\dot{\mathbf{G}}\dot{\boldsymbol{\theta}}$ in the quadratic velocity vector). `ComputeODE2LHS` computes g only
  for nodes of `RotationRxyz` (`GetGlocal_t`), as in RG16.16.11; for Euler parameters g vanishes identically.
- The analytic Jacobian (#3447): the columns of the rotation parameters and their velocities come from the local
  differences of `ComputeFrameTerms`, whose `Frame` now also computes g (`RotXYZ2Glocal_tTemplate`); the columns of
  the mesh coordinates get the derivatives of the g terms analytic: M (I x gTilde) in the mesh rows,
  A PHItTM_i gTilde in the translation rows and -G^T (tilde((M c)_i) + (rfTilde^T M)_i gTilde), c = gTilde rF, in the
  rotation rows. M c uses `tempCoordinates` (free after the positions are copied), no new temporary.
- The decision was to add the terms (not to refuse a Tait-Bryan frame): the object already took a `NodeRigidBodyRxyz`
  frame (consistency check: any rigid body node; analytic Jacobian for Euler parameters and Tait-Bryan angles), and
  the change is small.
- New test objectFFRFtaitBryanTest.py (python/TestModels/ffrf): the rotor of testData/rotorDiscTest (115 nodes, 351
  coordinates) free in a Tisserand frame, omega = (20, 0, 100), 0.02 s, 200 steps; the frame node on Tait-Bryan
  angles added by hand (`GetRigidBodyNode`), as `AddObjectFFRF` does on Euler parameters. The end of the shaft (the
  frame point (0, 0, 0.5)) on Tait-Bryan angles: 1.48e-5 m from the rigid body (before the fix 0.183 m; Euler
  parameters against the rigid body 1.45e-5, the flexibility of the rotor), 2.5e-7 m from Euler parameters (the time
  integration). The ODE2 Jacobian on Tait-Bryan angles, frame RotZ(0.3) RotX(0.2), omega = (30, -50, 40), stiffness
  scaled by 1e-4 (so that K does not hide the frame terms in the mesh rows), at the state after 5 steps, against
  numericalJacobian=True, blocks (frame columns, frame rows of the mesh columns, mesh block): d/dq 1.8e-8, 1.2e-6,
  3.2e-9; d/dq_t 2.9e-9, 3.6e-5, 6.8e-7 - the 3.6e-5 is round-off of the numerical differences of the large frame
  terms (on Euler parameters alike, 6.0e-5; the g terms do not depend on the mesh velocities). With the analytic
  g terms of the mesh columns switched off, the d/dq errors are 0.43 and 2.0e-3: the test sees them. Result
  0.4519951374422514 (the end of the shaft summed, plus failed checks), 1.9 s in parallel: in SlowTests().
  The raytraced images at the start and the end show the shaft with the disk tilted, the bending (x1000) smooth.
- Finding on the way: `MainSolverImplicitSecondOrder.InitializeSolver` starts from the initial state, so a Jacobian
  "after five steps" by `SolveDynamic` and then `InitializeSolver` + `ComputeJacobianODE2RHS` is the Jacobian at the
  initial state; the new test copies the state into the initial configuration first. ffrfGeometricStiffeningTest.py
  (5) of RG16.16.11 (`ODE2Jacobian`, docstring "after five steps") likely compares at the initial state (deformation
  and mesh velocities zero there).
- Item description of ObjectFFRF: "6 coordinates for Tait-Bryan angles and 7 in case of Euler parameters" without
  "currently only the Euler parameter case is implemented"; the test among its examples. `ObjectFFRFinterface.AddObjectFFRF`:
  "the reference frame is a NodeRigidBodyEP (Euler parameters); ObjectFFRF also takes a frame node on Tait-Bryan
  angles (NodeRigidBodyRxyz), added by hand" in place of "only implemented for Euler parameters". revisions.md: entry
  under "What can break a script", after the one of #4039.
- Suite (parallel, venvP312): 578 and 133 pass; no reference value changed (the Euler-parameter frames of all other
  ObjectFFRF models have g = 0).
- Raised: #4048 (the Jacobian check of ffrfGeometricStiffeningTest.py (5) at the initial state, RG16.16.16), #4051 (the ObjectFFRF description for Tait-Bryan angles and the copied docstring in ngsolveInterface.py, RG16.16.18).

<a id="rg16-16-2"></a>
### RG16.16.2 — The Campbell diagram of a reduced rotor spinning with its frame, mapped to the fixed frame: ComputeCampbellDiagram(rotatingFrameBody=...) (2026-12-11, #4009)

Done by a sub-agent in a worktree (wt_RG16.16.2, branch rg16162, venvP314).
- Found: `FEMmodel.ComputeCampbellDiagram` (RG16.16.4, RG16.16.8) already mapped the modes of the turning frame to the
  fixed frame, inline in CMS.py, with the classification `GetCircumferentialHarmonics` as a method of the FEMmodel
  (node positions of the mesh). An mbs has no FEMmodel, but the `ObjectFFRFreducedOrder` holds what the classification
  needs: `referencePositions` and `modeBasis`.
- One place for both: the classification moved from `FEMmodel.GetCircumferentialHarmonics` into
  `_CircumferentialHarmonics(positions, displacements, rotationAxis, maxHarmonic, where)` of
  analysis/rotordynamics.py (the method calls it, its errors unchanged), and the mapping |f + s n Omega/(2 pi)| with
  the drop of the free translations into `_FixedFrameModes(RotatingModes, Harmonics, numberOfModes)`, which
  `FEMmodel.ComputeCampbellDiagram` now uses instead of its own closure (femModalToolsTest and femReducedCampbellTest
  unchanged to the bit). `_FixedFrameModes` also returns per mode the whirl of the fixed frame (s sign(f + s n
  Omega/2pi), 0 for n = 0) and n; `_CampbellDiagram` takes them as an optional third item of Modes, reordered with the
  tracking.
- New: `exudyn.analysis.ComputeCampbellDiagram(..., rotatingFrameBody=None)` (the last argument): the object number of
  an `ObjectFFRFreducedOrder` of a mesh of revolution about `rotationAxis`, its frame turning with the speed and held
  otherwise; each mode of `ComputeLinearizedMotion` (all of them, as the order changes) is classified by the harmonics
  of its mesh displacements Psi zeta (the modal coordinates of the body's second node) and mapped; the whirl is that
  of the fixed frame and the dict gets `'harmonics'` [nS, m] (-1 where no mode). Refused: together with
  `whirlOutput`, an object that is not `ObjectFFRFreducedOrder`, a mesh without rings of 3 nodes about the axis.
  The frame translations and tilts are not part of the mesh displacements; the docstring asks for a frame held but
  for the rotation, the only case of a constant system with bearings.
- ffrfRotorCampbellTest.py: the reduced diagram by `ComputeCampbellDiagram(steadyMotion=True,
  rotatingFrameBody=oBody, numberOfModes=14)` instead of its own loop and classification; a new check against the
  own mapping of the modes of ComputeLinearizedMotion at 1500 rad/s (lowest 8: frequencies 1e-9, n and whirl equal)
  and the two refusals. Result 4.471943137477596 unchanged (reference 4.47194313747759), 1.3 s.
- Documentation: the docstring, solver.md (rotordynamics), FEMmodes.md (the reduced rotor), analysisPackage.md (the
  shared helpers), revisions.md.
- Not changed (finding): ffrfGeometricStiffeningTest.py (line 245) still maps its rotor modes by hand and could use the
  option.
- Gates (venvP314): build ok; regeneration clean after the commit; runTestSuite.py --parallel: all 577 test models and
  133 mini examples successful; pytest exit 0; checkAll: only the known solver.py `__all__` order. Commit 311a7d80f on
  branch rg16162.

<a id="rg16-16-3"></a>
### RG16.16.3 — ComputeCampbellDiagramFromMatrices: the sparse path by the n x n factorization of the quadratic pencil (2026-12-11, #4010)

Done by a sub-agent in a worktree (wt_RG16.16.2, branch rg16162, venvP314).
- Before: `_MatrixModes` (rotordynamics.py, used by `ComputeCampbellDiagramFromMatrices` and
  `FEMmodel.ComputeCampbellDiagram`) called `eigs(A, M=E, sigma=...)` on the 2n first-order system, so SciPy factorized
  A - sigma E of size 2n per speed, with the default ncv = 2k + 1.
- Now: shift-invert by a LinearOperator: (A - sigma E) x = E y gives q = -P^-1 (M y2 + (Dt + sigma M) y1),
  q' = y1 + sigma q with the quadratic pencil P = Ks + sigma Dt + sigma^2 M (Ks = K + Omega^2 K2, Dt = D + Omega G),
  one real sparse LU (`scipy.sparse.linalg.splu`) of size n per speed; eigs on the operator with
  ncv = min(2k + 20, 2n), lambda = sigma + 1/mu. The shift stays -1e-3 times the nodal frequency, so the same
  eigenvalues are selected; the refinement by the quadratic Rayleigh quotient and the rest unchanged. The dense
  branch builds A only where it uses it. scipy is used where the sparse path used it already.
- Timing (the rotor of ffrfRotorCampbellTest.py, full mesh in the rotating frame, 2535 coordinates, 10 modes,
  speeds 0 and 1500 rad/s, venvP314): sparse 1.83 -> 0.096 s per speed, dense 22.8 s; with the bearings the eigenvalues
  equal the dense ones to 2.6e-11 (old sparse) and 1.1e-11 between old and new sparse. Free mesh (Jordan blocks of the
  free motions at standstill): 1.66 -> 0.096 s per speed; old and new agree to 1e-6, the accuracy of the defective
  pair of the free translations at the speed (RG16.16.4), the other frequencies to the digits printed.
  femReducedCampbellTest.py 2.5 -> 1.0 s (its two full-mesh diagrams).
- Found: with stiffness-proportional damping 1e-5 K both sparse paths miss a strongly overdamped high mode
  (-2e5 + 3742i rad/s) that the dense path lists among the lowest by frequency: shift-invert finds the eigenvalues
  next to the real shift, not the smallest imaginary parts. Documented in the docstring of useSparseSolver; the test
  uses milder damping.
- Test: femModalToolsTest.py (4) compares the complex eigenvalues of `ComputeCampbellDiagramFromMatrices` dense and
  sparse for the coarse beam on springs in x and y at both ends (torsion and axial motion free, the Jordan block at
  standstill), in the turning frame with spin softening, at 0, 1000 and 3000 rad/s, without and with damping
  20 M + 1e-7 K: 1.1e-11 at most, checked to 1e-9. Result unchanged 0.13280689912230556; femReducedCampbellTest.py
  and ffrfRotorCampbellTest.py unchanged.
- Not changed (finding): ffrfRotorCampbellTest.py keeps its own FullModes, the same shift-invert, as it needs the
  eigenvectors for the harmonics, which ComputeCampbellDiagramFromMatrices does not return.
- Gates (venvP314): build ok; regeneration clean after the commit; runTestSuite.py --parallel: all 577 test models and
  133 mini examples successful; pytest exit 0; checkAll: only the known solver.py `__all__` order. Commit bcb3c5c22 on
  branch rg16162.

<a id="rg16-16-15"></a>
### RG16.16.15 — The Hurty-Craig-Bampton basis of a coarse free rotor: RBE2 seats, not a defect of the basis (2026-12-11, #4047)

Done by a sub-agent in a worktree: the analysis of the stiff conical mode found in RG16.16.8.
- **Cause.** The probe of RG16.16.8 (wt_RG16.16.8_out/proto1.py) called `ComputeHurtyCraigBamptonModes(interfaces, 8,
  frame='none')` without `computationMode`, so the seats were RBE2 (the default), not RBE3 as the log said. With RBE2
  the seat nodes are prescribed by the rigid motion in the static modes and fixed in the eigenmodes, so no mode of the
  basis deforms the seat ring: the basis converges with the eigenmodes to the mesh with rigid seats, not to the free
  mesh. No bug in the basis.
- **Numbers, coarse rotor** (femReducedCampbellTest.py, 1419 coordinates, the elastic free-free frequencies of the
  projected K, M at standstill; the full mesh 298.49 / 648.58 / 831.10 Hz). RBE3: 8 eigenmodes 298.75 / 649.35 /
  831.76 (1.2e-3), 12 the same (the fixed-interface modes 9 to 12 are the disk modes of 994.9 and 1002.5 Hz and higher,
  which do not enter these modes), 16: 649.04 (7e-4), 32: 648.66 (1.3e-4), 64: 648.58 (3e-6); the M-weighted residual
  of the full conical mode projected on the basis 3.8e-3 (8), 1.9e-3 (16), 3.4e-5 (64). RBE2: 667.14 (8), 666.94 (16),
  666.65 (32), 666.64 Hz (64), the full mesh with the seat nodes constrained to a rigid motion (a transformation of the
  free coordinates and 6 per seat) 666.63 Hz: converged, 2.8 percent above the free mesh. The 12 static modes of RBE3
  alone (no eigenmodes) give 1130 Hz.
- **Finer mesh of RG16.16.1** (shaft 3 + 6 divisions, 2535 coordinates; full 648.16 Hz): RBE2 8 modes 649.80
  (2.5e-3, the number of the issue), 64: 649.10, rigid seats 649.09 (1.4e-3); RBE3 8: 649.22, 64: 648.22 (9e-5). The
  seat is one element of 0.04 m in both meshes; the coarse shaft element next to it (0.21 m in one element) feels the
  rigid seat face much more.
- **Done.** The docstring of `computationMode` in `ComputeHurtyCraigBamptonModes` and FEMmodes.md (section RBE3
  interfaces) say what the basis converges to and what to choose for a free body or seats that are not rigid (RBE3,
  FlexibleIE or free-free eigenmodes), with the numbers above. femReducedCampbellTest.py (5): HCB of the two seats,
  frame none, against the free-free frequencies of the mesh at standstill: RBE3 with 8 eigenmodes 1.18e-3 (< 2e-3),
  with 32 2.8e-4 (< 5e-4), RBE2 with 32 2.7e-2 (> 2.5e-2); the result unchanged, 2.5546085091386814; the test 4.0 s
  in the suite (was about 3.2 s).
- **Found (not raised):** `FEMmodel.ComputeCampbellDiagram(reduced=True)` at standstill sometimes keeps the rigid
  motions as frequencies of about 0.002 Hz: the projected rigid modes have eigenvalues of round-off (about 1e-5 to
  1e-4 for M, K of the coarse rotor, omega about 0.01 rad/s), while the rule that leaves them out keeps omega > 1e-6 of
  the largest of the frequencies computed (about 0.01 rad/s here). Seen with the 16 free-free modes without the
  inertia-relief mode and with HCB of 12 to 32 modes (RBE2 and RBE3), and also with RBE3 12 on the finer mesh; whether
  it shows depends on the round-off of the basis. femReducedCampbellTest.py is not affected (its 17 modes give no
  zero). A threshold relative to the largest eigenvalue of the reduced pencil (or leaving out the six rigid motions by
  their known count when the basis holds them) would fix it.
- Gates (venvP311): build ok; regeneration clean after the commit; runTestSuite.py --parallel: 574 of 577 test
  models and all 133 mini examples successful, the three failing are the known solid element models of numpy 2.4.6
  (solidElementHex20Test, solidElementWedgeTest, solidElementReducedIntegrationTest, 1e-12); pytest: only the three known solid element models fail;
  checkAll: only the known solver.py `__all__` order. Commit cff513da5 on branch rg161615.
- Raised: #4049 (the rigid motions as frequencies of about 0.002 Hz in the reduced Campbell diagram, RG16.16.17). Open question to the maintainer: the default computationMode RBE2.

<a id="rg6-46"></a>
### RG6.46 — Raytracer: dark pixels on a large transparent plane (2026-12-11, #4026)

Done by a sub-agent in a worktree: the dark pixels were NOT reproduced without a window (venvP313, build of v2-dev
3effd5d62, worktree wt_RG6.46, branch rg646 without commits). The plane of 100 m x 100 m in x/y and
SetModelView(zoom=19.61411, rotationVector=[0.4824716,1.020225,-0.3655118], centerPoint=[21.63869,18.05521,0]),
RedrawAndGetImage(useRaytracer=True), every pixel of the plane counted against the median of the plane: 0 dark pixels in
all of these cases:
- plane: graphics.Quad (2 triangles), CheckerBoard with texture (default), CheckerBoard without texture nTiles 10, 50,
  200 (up to 80000 triangles), Brick 100x100x0.1 (only its visible side faces darker);
- zoom 19.6, 40, 50, 60, 80, 100, 160, 300, 1000; window 400x300, 800x600, 1024x768, 1920x1200; multiSampling 1, 2;
- light0.shadow 0 and 0.3/1 with the default soft shadows (lightRadius 0.1, 12 samples, shadow map), lightRadius 0;
  directional lights [2,2,10,0], [2,-3,6,0] and grazing [1,0,0.2,0], [1,0,0.02,0], [0,1,0.05,0]; point lights
  [2,2,10,1], [2,2,2,1], [20,20,3,1], [200,0,5,1];
- materials default, steel, chrome, mirror (reflection rays with the fixed reflRefrOffset 1e-4);
- perspective 0, 0.1, 0.5, 1; all default view settings (texts, coordinate triad).
Estimate: in the orthographic view the hit points are of size ~400 (ray origin at zMaxSceneFactor*maxSceneSize), the
float error ~1e-4, the shadow ray offset 2e-3*R = 0.14 m along the light: self-shadowing would need a light within
~1e-3 rad of the plane. Needed from the maintainer: the script or the settings of the case (lights, materials, other
items in the scene, window size, perspective, Exudyn version), or a screenshot.
- Also seen: with perspective 0.1 the plane disappears at zoom 100 and above (probably behind the far plane, as in OpenGL).
- Then reproduced with the case of the maintainer (tmp/testPlaneRaytracer.py): the plane is a Quad of alpha 0.85, a
  transparent plane, which the cases above did not have. Dark pixels scattered over one of its two triangles: 1136 of
  138767 plane pixels at 1024x768, 22 (edges of the spheres only) with alpha 1. Cause: the refracted ray started at
  hitPoint + 1e-4 along the ray; at the skew angle that is closer to the plane than the round-off of the hit, the ray
  hit the same plane again and saw the plane behind the plane instead of the background.
- Fix (Raytracing.cpp): a reflected or refracted ray starts in addition RTS.secondaryRayOffset = 1e-5 of the scene
  diameter off the surface, on the side it leaves to. 1136 -> 0 dark pixels (the rest are the sphere edges and texts).
  New raytracerTransparentPlaneTest.py (the view of the case at 800x600, a pixel darker than its eight neighbours by
  10 of 255): 384 without the offset, 0 with it. raytracerNOGLFWtest moved by 9e-5 relative (0.28115557230831 ->
  0.28118192946363), the reflections of its chrome floor.

<a id="rg16-16-16"></a>
### RG16.16.16 — ffrfGeometricStiffeningTest.py (5): the Jacobian compared after the steps (2026-12-11, #4048)

- ODE2Jacobian of part (5) copies the state after the five steps into the initial state before InitializeSolver, as
  objectFFRFtaitBryanTest.py does; before, the Jacobian was that of the initial state, where the blocks of the modal
  coordinates in the rows of the frame were exactly 0 in both the analytic and the numerical Jacobian (relative error
  0.0).
- Now all eight blocks are compared at a deformed state: relative errors 4e-9 to 3.5e-6 (limit 1e-5). The result is
  unchanged, 3.2008301563973887 in the direct run, as before.

<a id="rg16-16-17"></a>
### RG16.16.17 — The reduced Campbell diagram without the rigid motions of round-off (2026-12-11, #4049)

- Reproduced on the coarse rotor of femReducedCampbellTest.py at standstill: the 16 free-free modes without the
  inertia-relief mode gave 0.0016 Hz in the fixed frame and 0.0004 Hz in the turning frame, the Hurty-Craig-Bampton
  bases RBE2 with 12 to 32 modes in both frames, RBE3 in the turning frame. The rigid zeros of the reduced pencil
  carry the round-off of the mesh stiffness (omega about 0.003 to 0.01 rad/s), while _MatrixModes left out
  |lambda| < 1e-7 of the nodal frequency of the reduced matrices, which is the largest frequency of the basis
  (1.8e4 rad/s, threshold 0.0018 rad/s), not that of the mesh (1.27e6 rad/s).
- Fix: _MatrixModes(nodalFrequency=...) sets the scale of these zeros; FEMmodel.ComputeCampbellDiagram(reduced=True)
  passes the nodal frequency of the mesh (threshold 0.13 rad/s here, about 10 times above the rigid zeros), so the
  reduced diagram leaves out what the diagram of the mesh leaves out. All the cases above give the elastic frequencies
  only (298.49 Hz first); ComputeCampbellDiagramFromMatrices is unchanged.
- femReducedCampbellTest.py (5): the diagram of the last seat basis (RBE2, 32 modes, which showed 0.0011 Hz) in both
  frames has no frequency below 100 Hz at standstill; the result unchanged, 2.5546085091386814.

<a id="rg16-16-18"></a>
### RG16.16.18 — The ObjectFFRF description for Tait-Bryan angles; the copied docstring (2026-12-11, #4051)

- The ObjectFFRF description gives the rigid body and rotation coordinates for Tait-Bryan angles beside those of
  Euler parameters, and theta in R^3 for Tait-Bryan angles.
- The docstring of the material class in ngsolveInterface.py says what the class is instead of the text copied from
  AddObjectFFRF.

<a id="rg1-9-11"></a>
### RG1.9.11 — pyproject.toml: roboticstoolbox-python>=1.5 (2026-12-11, #4050)

- The [all] extra requires roboticstoolbox-python>=1.5, whose API (the models as classes, URDF_file with xacrodoc)
  exudyn.robotics.urdfImport uses; robotics.md and the docstrings already say 1.5. checkExtras.py reads the
  distribution name before the bound: OK. The local venvP313 (1.1.1) is not upgraded; the URDF tests skip there.

<a id="rg16-15-3"></a>
### RG16.15.3 — MeshEvaluator in C++: the element formulas of a mesh without a system (2026-12-11, #4052)

Done by a sub-agent in a worktree: R0 of FEMredesign.md in C++ for all seven element types of `ObjectSolidFEM` and
`ObjectSolidElement`.

- **Found**: the kernel of `src/Solids/SolidKernel.h` is stateless (`ReferenceData`, `ElementForces` with the analytic
  tangent, `StrainEnergy`, `IntegrationPointValues`) and callable without a system, so all six functions of R0 are one
  medium step; no workaround needed. The geometric part $\sum_g w_g\,\mathbf{g}_i^T\mathbf{S}_g\mathbf{g}_j\,\mathbf{I}_3$
  is three lines of `ElementForces`, written once more with an external stress (the kernel has no separate function
  for it).
- **Done**: `src/Pymodules/PySolidMeshEvaluator.h`, the class `exudyn.cUtilities.SolidMeshEvaluator(positions,
  elements, material, elementMaterials, numberOfIntegrationPoints, enforceFullIntegration, meanDilatation,
  numberOfThreads)` for a mesh of one type: the reference data once in the constructor, then `InternalForces`,
  `TangentStiffness`, `TangentDirectionalDerivative` (central difference of the element tangents, e max|v| = 1e-4 of
  the mesh size), `GeometricStiffness(stress)` (a row of 6 Voigt values per integration point, the layout of
  `initialStress`), `IntegrationPointStresses`, `IntegrationPointPositions`, `ProjectedElementForces(Psi, Q)`
  (nElements x N_s m), `StrainEnergy`; sparse results as CSR arrays (data, indices, indptr) of one pattern, the 3 x 3
  blocks of the node neighbours; the elements greedily colored (no shared node within a color), the colors in order
  and the elements of a color on threads, so the sums are independent of the threads (checked: 1, 3, 32 threads
  bit-identical). Elastic only: materials with a history refused, no damping, no temperature. The material parsing and
  the thread loop of `PySolidMeshOutputs.h` became `MaterialsFromPython` and `ParallelTasks`, shared by
  `SolidMeshNodalOutputs` and the evaluator. Python: `exudyn.FEM.nonlinear.MeshEvaluator(fem, material=None,
  numberOfIntegrationPoints=0, enforceFullIntegration=False, meanDilatation=False, numberOfThreads=0)`, one C++
  evaluator per element type, materials as `ComputeMassAndStiffnessMatrices` (one, `{elementSet: material}`, or the
  stored ones), the integration rules as `CreateSolidFEM` (numberOfIntegrationPoints for the tetrahedra,
  enforceFullIntegration for the others); SciPy CSR matrices; `ProjectedElementForces` returns G of (N_s m) x
  nElements, the columns in the order of `elementNumbers`, `G @ ones` = Psi^T f(Psi q_s) stacked. New names beyond
  R0: `IntegrationPointStresses`, `IntegrationPointPositions`, `NumberOfIntegrationPoints`, `elementNumbers`.
- **Tests** (`fem/femMeshEvaluatorTest.py`, 0.36 s): for Tet4, Tet10, Hex8, Hex20, Wedge6, Wedge15, Pyramid5 (SVK, full
  rule): forces against the energy 1e-10, tangent against the forces 2e-10, directional derivative against the tangent
  1e-12 (differences); the tangent against the temporary system of RG16.15.1 0 to 2e-16, dK_T/du . u against
  `_GeometricStiffness` 3e-13 to 8e-13, K at u = 0 against `ComputeMassAndStiffnessMatrices` 2e-16; for linear fields
  the point stresses 6e-15, w^T K_G(S) w = V S : H^T H and w^T (K_T - K_G(S(u))) w = V dE : C : dE to 3e-15; the
  projected element forces summed against Psi^T f(Psi q) 4e-16. The mixed Abaqus mesh (Hex8, Wedge6, Pyramid5) with
  SVK and Neo-Hooke per element set against the temporary system 2.4e-16. A HEX20 cantilever (tip load, 4 load steps)
  by Newton on `InternalForces`/`TangentStiffness` against `SolveStatic` of `CreateSolidFEM` 9.4e-12, its strain energy
  against the PotentialEnergy of the elements. Probes outside the test: Neo-Hooke, Mooney-Rivlin with meanDilatation,
  Rayleigh damping in the material (ignored), Tet10 with 5 points; refusals (plasticity, MaterialSolidUser, sizes,
  rule). Result 0.05979229538738752. Raytraced images of the cantilever at the start and in the static state checked.
- **Timing** (Ryzen, 32 threads, venvP311; block meshes): tangent of Tet10 70227 coordinates 0.059 s (setup 0.050 s)
  against 1.07 s of the temporary system (setup 0.18 s); Hex20 full rule 37395 coordinates 0.079 s against 1.70 s;
  Hex8 70227 coordinates 0.047 s against 1.28 s; Tet4 70227 coordinates 0.082 s against 1.38 s; on one thread about
  4 times faster than the temporary system. All tangents agree to 8e-16.
- **Docs**: FEM.md (section The matrices: the evaluator and its table), the internals page of the solid elements (the
  header and the test), revisions.md.
- Not done (as asked): tier 3 stays on the temporary system.
- Raised: #4055 (tier 3 on the MeshEvaluator, RG16.15.4), #4056 (_TemporarySolidSystem: meanDilatation, elements in several sets, RG16.15.5), #4057 (the cUtilities reference: free functions under the heading of Surface, RG1.9.12).
- For RG16.17.1, from the agent: ProjectedElementForces may need a subset of candidate elements or a column-wise G (N_s m n_e numbers, about 2.4 GB at 1e5 elements), the linear part subtracted (P8), projected element tangents, unassembled element forces for DEIM, a matrix-free dK(u, v) w for the modal derivatives.

<a id="rg16-16-10"></a>
### RG16.16.10 — Prestressed and parametric reduced models of large prestress: ComputeParametricStiffeningMatrices (2026-12-11, #4053)

Done by a sub-agent in a worktree: R6 of FEMredesign.md in Python, the FEMmodel functions and the Campbell diagram;
the object part prototyped through a forceUserFunction in the test (the parameter of ObjectFFRFreducedOrder is a
design question, see below).
- `FEMmodel.ComputeParametricStiffeningMatrices(speeds, material=None, rotationAxis=2, support=None,
  basisFunction=None, numberOfModes=None, numberOfIntegrationPoints=0, enforceFullIntegration=False,
  tolerance=1e-10, verbose=False)` (stiffening.py): (1) the nonlinear static centrifugal states u0(Omega_s) by Newton's
  method in Python on the temporary system of CreateSolidFEM (its ODE2 residual by a MainSolverStatic, the tangent of
  `_TangentStiffness`), the load Omega^2 M P (X + u) at the deformed position (the field of FrameMotion), the tangent
  K_T - Omega^2 M P, continued in Omega^2 with the step halved on failure; converged on the residual relative to the
  load or on the correction relative to the state (a small prestress has its residual at the round-off of the
  stresses); the support as R3 (`_SupportOfBasis`, now shared with ComputeGeometricStiffeningMatrices): the interface
  clamped, or inertia relief by the six rows R^T M u = 0 with multipliers in a sparse saddle-point LU; (2) the tangents
  K_T(u0) without spin softening; (3) with `basisFunction(fem)` the basis of the linear stiffness and of each tangent
  (stiffnessMatrix set temporarily), the global basis the leading part of the SVD of all modes, each mass-normalized
  and weighted by 1/omega (its Rayleigh quotient in the stiffness of its speed) - equal weights lost the low modes when
  the bases had 12 modes (5 percent instead of 1.7) -, the rigid motions kept exactly if the first basis has them;
  then the static states outside the span (1e-4 of their size), and for a basis with the rigid motions also their
  rotations e_k x u0; (4) Kbar_0 = Psi^T K Psi fixed, Kbar_1 + Omega_s^2 Kbar_2 the least-squares fit of
  (Psi^T (K_T(u0_s) - K_T(0)) Psi)/Omega_s^2; one speed gives the secant of Holzinger et al. exactly, Kbar_2 = 0.
  Stored in `fem.parametricStiffening` {'rotationAxis', 'speeds', 'matrices' (3 x m x m), 'support', 'basisColumns',
  'staticStates', 'fitError', 'addedModes'}, cleared by a new modeBasis (FEMcore setter), saved and loaded with the file
  (optional key) - P12.
- `ComputeCampbellDiagram(..., parametricStiffening=False)` (CMS.py): with reduced=True the stiffness Kbar_0 +
  Omega^2 (Kbar_1 - M_perp,r) + Omega^4 Kbar_2; refuses it without reduced, together with geometricStiffening, for
  another basis or axis. `_MatrixModes` (rotordynamics.py) takes `speedFourthStiffnessMatrix` (internal).
- Found: the rigid motions of the reference are not those of the deformed mesh. With frame 'none' and only u0 added,
  the free steel rotor of femReducedCampbellTest gets spurious frequencies 0.045 and 1.3 Hz at 1500 rad/s; with the
  rotations e_k x u0 in the basis they vanish and the diagram follows the full mesh with the tangent at its nonlinear
  static state within 1.1e-4. That full mesh has no spurious low frequencies either - the 0.08 and 4.35 Hz of
  femReducedCampbellTest come from its linear state, which is no equilibrium of the nonlinear mesh. R3 on the
  enlarged basis has a spurious 0.045 Hz.
- Found: a fixed basis of the linear stiffness is not enough for a large prestress: on the blade of the test 16
  Hurty-Craig-Bampton modes with the static state give the fitted stiffness 18 percent high at the largest speed (the
  first in-plane mode, where K_T and the spin softening nearly cancel), all free coordinates as the basis give the full
  mesh exactly at the speeds of the fit (1e-11), and the global basis of the speeds 3.2e-4.
- femParametricStiffeningTest.py (fem, 6.4 s alone, in SlowTests): a soft blade (E = 1e6, rho = 1000) 1 x 0.1 x 0.02
  of 10 x 2 x 1 HEX20 (full rule), clamped at its root, spinning about z up to rho Omega^2 L^2/E = 0.2 (tip stretch
  0.0638 m, strain 6 percent); global basis of 8 HCB modes of the linear stiffness and the tangents of three speeds,
  24 modes plus 1 static state; fit errors 7.6e-5, 1.3e-4, 5.4e-5. (1) the static state against SolveStatic of the
  solid elements with LoadDistributed FrameMotion 1.7e-15; (2) the Campbell diagram of the turning frame against the
  full mesh with the tangent at its static state (clamped, ComputeCampbellDiagramFromMatrices) at four speeds: fit
  3.9e-4, 2.2e-4, 5.7e-4, 3.2e-4 (the lowest speed outside the fit), the geometric stiffening matrices 0.19, 2.0, 7.2,
  17.6 percent; (3) speeds/100 on the HCB basis with the stretch: Kbar_1 against the R3 matrix of the axis 4.8e-8,
  Omega^2 Kbar_2/Kbar_1 5.2e-6 (scales with the prestress), no static state added; (4) one speed against
  Psi^T (K(prestressState) - K) Psi/Omega^2 1.1e-15; (5) ObjectFFRFreducedOrder of the basis, frame turning about z at
  8.84 rad/s, the fit by a forceUserFunction -(omega_z^2 Kbar_1 + omega_z^4 Kbar_2) q, ComputeSteadyMotion and
  ComputeLinearizedMotion against the diagram 7.4e-12; (6) the refusals and the clearing by a new basis; (7) the free
  steel rotor with inertia relief and frame none at 1500 rad/s against the full mesh at its nonlinear state 1.1e-4,
  R^T M u0 1.7e-20. Result 26.834018666661382 (failed checks + the six frequencies at the largest speed in Hz),
  tolerance 1e-8.
- Raytraced (out folder wt_RG16.16.10_out, blade_start.png, blade_end.png): the full mesh undeformed and at the
  static state of the largest speed, stretched along x from 0 at the root to 0.064 m at the tip, no bending.
- Open, the object (R4: "the speed polynomial of R6 gets a parameter of its own"): not built, the questions in the
  report - the speed of a general angular velocity, the static offset (the tangent times q gives the steady stretch
  4.4 percent low at 8.84 rad/s: 0.02437 against 0.02548 m), the Omega^4 block.
- Gates (venvP312): build ok; regeneration clean after the commit; runTestSuite.py --parallel all 579 test models and
  133 mini examples successful, no reference value changed; pytest -q passes (constraintScalingStiffTest.py failed once
  in a run with -n 16 and passes alone - load-dependent, not looked into); checkAll only the known solver.py `__all__`
  order; checkPythonMath clean (cMath.norm). Commit 135cdb97c on rg161610.
- Raised: #4054 (the speed polynomial in ObjectFFRFreducedOrder, RG16.16.19, a decision of the maintainer), #4058 (constraintScalingStiffTest.py failed once in pytest -n 16, RG1.9.13).

<a id="rg15-7-28"></a>
### RG15.7.28 — ComputeHurtyCraigBamptonModes: computationMode None by default, RBE2 with a warning (2026-12-11, #4059)

Done by a sub-agent in a worktree (wt_RG15.7.28, branch rg15728, venvP315):

- **Found**: `FEMmodel.ComputeHurtyCraigBamptonModes` had `computationMode=HCBstaticModeSelection.RBE2`; RBE2 makes
  every interface rigid and is stiff for a free body (2.8 percent on the coarse free rotor of RG16.16.8, RG16.16.15),
  and nothing told the user that a choice was made. The deprecated wrappers - `FEMinterface.ComputeHurtyCraigBamptonModes`
  (legacy.py, its own default RBE2 passed on) and `ComputeHurtyCraigBamptonModesNGsolve` (FEMmodel and FEMinterface,
  RBE2 passed explicitly) - do not share the default. 28 calls relied on the default: 21 in 13 files of python/TestModels
  (modelLibrary.py and 12 test models), 1 example (NGsolveCreateFFRFreducedOrder.py), 6 in 3 pytest files, besides
  the docstring examples of CMS.py (3), mainSystemExtensions.py (1) and stiffening.py (3, left alone), and 2 snippets
  in FEMmodes.md. All examples of python/Examples, MiniExamples, PerformanceModels and the notebooks except that one
  passed the mode already.
- **Done**: `computationMode=None` is the default. None computes RBE2 exactly as before and warns once per call through
  `exu.diagnostics.Warn('FEM.defaultComputationMode', ...)` - the mechanism of `FEM.hex20SpuriousModes` and
  `FEM.noModes` - if any interface takes the default, i.e. is not a dict with a `'type'` of its own; with typed
  interfaces only, or no interfaces (the free modes), there is no warning. The message: RBE2 makes each interface
  rigid (stiff near it, a free body in particular), RBE3 distributes the motion over the nodes, FlexibleIE and
  PolynomialIE add the deformation of the interface, a dict may carry its own `'type'`, and
  `computationMode=HCBstaticModeSelection.RBE2` keeps the rigid interfaces without the warning. The warning comes after
  the validation of the interface nodes and weights, so a wrong interface raises without warning. The legacy
  `FEMinterface` keeps RBE2 as its own default without a warning (a frozen compatibility layer, removed in 2031); the
  deprecated NGsolve wrappers pass RBE2. All calls that relied on the default pass `computationMode=HCBstaticModeSelection.RBE2`
  (the test models and pytest files, NGsolveCreateFFRFreducedOrder.py, the CreateFFRFReducedOrderObject example);
  the docstring examples of ComputeHurtyCraigBamptonModes and ComputeFreeFreeDampingRatios and the damping snippet of
  FEMmodes.md show RBE3, the free-body case.
- **Test**: hurtyCraigBamptonModesTest.py (6): without computationMode one warning per call (two untyped interfaces),
  its message names `computationMode=HCBstaticModeSelection.RBE2`, the modes bitwise equal to explicit RBE2 without a
  warning; two typed interfaces no warning; one typed RBE3 and one untyped: one warning, the untyped one RBE2.
- **Docs**: docstring of computationMode; FEMmodes.md, a paragraph at the end of *Definition of RBE2 / RBE3
  interfaces* on the choice of the type and the warning; revisions.md, *What can break a script*.
- **Gates**: build OK (venvP315); regeneration a no-op after the commit; runTestSuite.py --parallel: all 575 test models (5 skipped: ngsolve, h5py not in venvP315, among them NGsolveBackendTest.py) and 133 mini examples pass, no reference value changed, warnings.FEM.defaultComputationMode 2 - both the expected ones of hurtyCraigBamptonModesTest.py; pytest in python/testing passes; checkAll: only the known solver.py __all__ order. Commit 5d9b77bf8.
- Left for after RG16.15.4: three docstring examples of stiffening.py call without a mode.

<a id="rg16-16-19"></a>
### RG16.16.19 (part 1) — the degree of the speed polynomial of ComputeParametricStiffeningMatrices, and the static offset (2026-12-11, #4054)

Done by a sub-agent in a worktree: the experiment of degree 3 against degree 2 asked by the maintainer, and the
`degree` argument with the scaled speed variable and the static offset vectors; ObjectFFRFreducedOrder unchanged (part 2).
- `ComputeParametricStiffeningMatrices(..., degree=2)` (stiffening.py): Kbar(p) = Kbar_0 + p Kbar_1 + ... + p^d Kbar_d,
  p = (Omega/Omega_ref)^2, Omega_ref the largest speed given; Kbar_1..Kbar_d the least-squares fit of
  (Kbar_T(p_s) - Kbar_0)/p_s with the Vandermonde matrix of p_s in (0, 1] (the weighting of degree 2 kept), the terms
  above the number of speeds zero (one speed: the secant). The static offset f(p) = p f_1 + ... + p^d f_d fitted the
  same way from f_s = Kbar(p_s) q0_s - Psi^T f_int(u0_s), q0_s the mass-weighted projection of u0_s on the basis,
  f_int the internal forces of the temporary system (new helper `_InternalForces`, the ODE2 RHS of the system without
  loads): the reduced elastic force Kbar(p) q - f(p) is that of the mesh at its static state, the affine form of
  RG16.16.10 in one vector polynomial. New keys of the result / fem.parametricStiffening: 'degree', 'referenceSpeed',
  'offsets' ((d+1) x m, f_0 = 0), 'reducedStaticStates' (m x S), 'offsetFitError'; 'matrices' is (d+1) x m x m of the
  scaled variable (Kbar_k = Kbar_k(Omega) Omega_ref^(2k)).
- ComputeCampbellDiagram(parametricStiffening=True) takes any degree (the polynomial in p as one in Omega^2);
  `_MatrixModes` (rotordynamics.py, internal) takes `speedPowerStiffnessMatrices` [K4, K6, ...] instead of
  `speedFourthStiffnessMatrix`.
- femParametricStiffeningTest.py: the result unchanged (26.834018666661386 against 26.834018666661382, 2e-16); (2) also
  degree 3 through the three speeds: fit error 1e-16, the diagram against the full mesh 1.9e-5, 3.3e-5, 5.8e-5, 8.9e-5
  at the four speeds (degree 2: 3.9e-4, 2.2e-4, 5.7e-4, 3.2e-4); (5) the forceUserFunction with the offset
  p f_1 + p^2 f_2: the steady motion of the object at 8.84 rad/s has the static state of the full mesh within 1.05e-4
  (without the offset 4.4 percent short), the linearized eigenvalues against the diagram 3.5e-12 as before. 8.8 s alone.
- The experiment (C:/DATA/cpp/ClaudeTemp_nosync/wt_RG16.16.19a_out/experiment.py, output experiment.txt): the blade
  of the test, alpha = rho Omega_max^2 L^2/E = 0.02 (stiff, tip stretch 0.66 percent), 0.2 (the test, 6.4 percent)
  and 0.45 (14 percent); the 6 lowest frequencies of the turning frame against the full mesh with the tangent at its
  static state at Omega/Omega_max = 0.1 ... 1.2; fits through 3 speeds (0.5, 0.75, 1.0) or 5 (0.2 ... 1.0); the global
  basis of the test (24 HCB modes + static state) and all free coordinates (only the polynomial error left).
  Free coordinates, the largest relative frequency error:

  | alpha | speeds | degree | cond | at fit | between | at 1.1 | at 1.2 | static state, max |
  |---|---|---|---|---|---|---|---|---|
  | 0.02 | 3 | 1 | 1 | 1.7e-3 | 1.1e-3 | 3.0e-3 | 4.7e-3 | 1.0e-2 |
  | 0.02 | 3 | 2 | 4.5 | 1.0e-6 | 3.0e-6 | 7.3e-6 | 1.9e-5 | 1.9e-5 |
  | 0.02 | 3 | 3 | 33 | 6e-11 | 1.6e-8 | 5.2e-8 | 2.1e-7 | 2.5e-7 |
  | 0.2 | 3 | 1 | 1 | 6.4e-2 | 3.0e-2 | 1.1e-1 | 1.7e-1 | 8.2e-2 |
  | 0.2 | 3 | 2 | 4.5 | 3.2e-4 | 6.5e-4 | 2.1e-3 | 5.1e-3 | 1.1e-3 |
  | 0.2 | 3 | 3 | 33 | 2e-11 | 2.2e-5 | 1.3e-4 | 4.7e-4 | 1.1e-4 |
  | 0.2 | 5 | 2 | 3.5 | 8.9e-4 | 7.7e-4 | 3.1e-3 | 6.8e-3 | 1.4e-3 |
  | 0.2 | 5 | 3 | 18 | 2.4e-5 | 3.6e-5 | 1.9e-4 | 6.3e-4 | 1.6e-4 |
  | 0.2 | 5 | 4 | 115 | 3.7e-7 | 1.8e-6 | 1.9e-5 | 8.5e-5 | 2.9e-5 |
  | 0.45 | 3 | 2 | 4.5 | 1.8e-3 | 3.8e-3 | 1.1e-2 | 2.6e-2 | 3.7e-3 |
  | 0.45 | 3 | 3 | 33 | 2e-11 | 2.6e-4 | 1.3e-3 | 4.8e-3 | 5.0e-4 |
  | 0.45 | 5 | 3 | 18 | 3.0e-4 | 4.2e-4 | 2.1e-3 | 6.8e-3 | 7.3e-4 |
  | 0.45 | 5 | 4 | 115 | 9.3e-6 | 4.0e-5 | 3.8e-4 | 1.7e-3 | 2.6e-4 |

  With the global basis of 25 modes the basis error is the floor: 1.1e-3 at alpha 0.02 (all degrees from 2 on), at
  alpha 0.2 degree 2 3.2e-4/6.4e-4/5.1e-3 (fit/between/1.2), degree 3 8.9e-5/7.8e-5/4.3e-4, degree 4 (5 speeds)
  8.8e-5/7.1e-5/1.5e-4; at alpha 0.45 degree 2 1.8e-3/3.7e-3/2.6e-2, degree 3 2.4e-4/2.8e-4/4.5e-3. "between" holds
  also the speeds below the lowest fit speed. The static state of the reduced body
  (Kbar(p) - Omega^2 Mperp_r) q = Omega^2 Psi^T M P X + f(p) against the full mesh: with the offset as in the table,
  without it 1.3e-2, 1.1e-1, 2.1e-1 at the top speed for alpha 0.02, 0.2, 0.45.
- Found: no over-fitting up to degree 4 - each degree is closer than the one below also between the fit speeds and
  beyond them (up to 1.2 Omega_max); the Vandermonde of p in (0, 1] has the condition 33 for degree 3 through three
  speeds and 115 for degree 4 through five, harmless. Degree 1 is useless for a large prestress (6 percent at alpha
  0.2). The degree d through d speeds interpolates (fit error 1e-16), so 'fitError' says nothing then; more speeds
  than d give the error indicator at the cost of a static solve and a tangent each.
- Found: the offset fit of degree 1 is 140 percent off (f_s is O(p^2): the tangent minus the secant), of degree 2
  2-50 percent, of degree 3 with 3 speeds exact - the offset needs at least degree 2, better 3.
- Recommendation: degree 3 as the default, with three speeds as today (same cost, exact interpolation, 4 to 10 times
  closer than degree 2 everywhere, the static state 10 times closer); degree 4 with five speeds for strains above
  10 percent. The default stays 2 in this part, as asked (the test value unchanged).
- Gates (venvP312): build ok; regeneration clean after the commit (it also brought docs/generated/testModels/
  ffrfRotorCampbellTest.md up to the title change of a426b499c); runTestSuite.py --parallel all 580 test models and
  133 mini examples successful, no reference value changed (femParametricStiffeningTest 3.6e-15); pytest -q all
  dots to 100 percent, exit 0; checkAll only the known solver.py `__all__` order. Not raytraced: no geometry changed
  (the blade of RG16.16.10). Commit ef534df6b on rg161619a.

<a id="rg16-16-19b"></a>
### RG16.16.19 (part 2) — ObjectFFRFreducedOrder with the speed polynomial of ComputeParametricStiffeningMatrices (2026-12-11, #4054)

Done by a sub-agent in a worktree (wt_RG16.16.19b, branch rg161619b, venvP315): the decisions of the maintainer - new
parameters, the speed the spin about the body axis, the static offset added.
- **Parameters of `ObjectFFRFreducedOrder`**, named after `geometricStiffnessMatrices`: `parametricStiffnessMatrices`
  (NumpyMatrix, $nm \times m$: $\bar{K}_1 \ldots \bar{K}_n$ stacked; $\bar{K}_0$ is `stiffnessMatrixReduced`),
  `parametricStiffnessOffsets` (NumpyMatrix, $n \times m$: the rows $f_1 \ldots f_n$; empty: no offset),
  `parametricStiffnessReferenceSpeed` (Real, $\Omega_{ref}$, must be positive with the matrices) and
  `parametricStiffnessAxis` (Vector3D, default [0,0,1], a unit vector in the body frame). The degree n follows from
  the rows. The force added to the left-hand side of the modal coordinates: $\sum_{k=1}^n p^k(\bar{K}_k q - f_k)$,
  $p = (a^T \omega_{local}/\Omega_{ref})^2$ - the spin about the body axis; the angular velocity across the axis does
  not enter. `computeFFRFterms=False` ignores them, as the geometric stiffening. Checks at Assemble
  (checkPreAssembleConsistenciesObjects.cpp): the matrix n m x m, the offsets empty or n x m, offsets without matrices,
  the reference speed positive, the axis of unit length (1e-10).
- **Jacobian** (CObjectFFRFreducedOrder.cpp, `ParametricStiffening`): analytic and exact. By $q$:
  $\sum_k p^k \bar{K}_k$; by the angular velocity through $p$: $C = (\sum_k k p^{k-1}(\bar{K}_k q - f_k))\,
  (2 a^T\omega/\Omega_{ref}^2)\,a^T$ ($m \times 3$), added into the matrix $C$ of the geometric stiffening, which the
  existing code maps to the rotation parameters ($C\,\partial(G\dot\theta)/\partial\theta$) and their velocities
  ($C G$) for Euler parameters and Tait-Bryan angles; the block of the geometric stiffening became one block for both.
  The other nodes and a forceUserFunction take the numerical Jacobian as before. Against the numerical one 1.6e-7
  (Euler parameters) and 2.2e-7 (Tait-Bryan angles), relative to the stiffening part.
- **Python**: `_ParametricStiffnessParameters` (stiffening.py, internal) maps fem.parametricStiffening to the four
  parameters (matrices 1..d, offsets 1..d, 'referenceSpeed', the axis e_rotationAxis) and refuses a fit of another
  basis; `ObjectFFRFreducedOrderInterface` copies `parametricStiffening` from the FEMmodel;
  `AddObjectFFRFreducedOrder(..., parametricStiffening=False)` and `mbs.CreateFFRFReducedOrderObject(...,
  parametricStiffening=False)` pass it, both stiffenings together are refused (they both contain the spin stiffening).
  By argument, as geometricStiffening, not automatically.
- **femParametricStiffeningTest.py (5)** switched to `parametricStiffening=True`; the forceUserFunction kept as the
  reference of the force: the steady motions agree to 3.3e-14, the steady state against the full mesh 1.05e-4 as
  before, the linearized eigenvalues against the diagram 2.3e-12. Result unchanged: 26.834018666673405 in venvP315
  before and after the change (the reference 26.834018666661382 of venvP312, 1.2e-11 apart, the numpy of the
  environment; tolerance 1e-8).
- **ffrfParametricStiffeningRotorTest.py** (new, ffrf, 1.3 s): two unbalanced rotors on isotropic spring bearings,
  free-free modes (10, frame free) plus the static states of ComputeParametricStiffeningMatrices([Omega/2, Omega])
  with inertia relief, the modes started at the static state, an initial nutation of 5 percent of the spin, an
  unbalance mass by AddNodeMass: a steel disk rotor (the rotor of femParametricStiffeningTest (7)) at 1500 rad/s,
  0.008 s, and a soft bladed rotor (a hub of 0.1 x 0.1 x 0.15 with four blades 0.4 x 0.1 x 0.05 merged, E = 1e6,
  rho = 1000, 4 percent strain at the root) at 20 rad/s, 0.6 s, 200 steps each. (1) the frame tilted by R =
  RotX(30 deg) RotY(20 deg) (reference rotation and bearings turned) and (2) the mesh turned by R in the body frame
  (modes T Psi, the same reduced matrices, `parametricStiffnessAxis` = R e_z) against the rotor along z: modal
  coordinates 3.6e-13 / 2.9e-12 (disk), 7.5e-14 / 1.7e-13 (bladed), the unbalance node turned back 1e-14 .. 1e-13 m; a
  wrong axis (e_z for the tilted mesh) gives 2.3 - the test sees the axis. (3) the parameters against the same force
  in a forceUserFunction (Tait-Bryan angles, tilted mesh) 8.7e-14. (4) without stiffening the modal coordinates differ
  by 0.51 (disk) and 9.5 (bladed) of their size. (5) the Jacobian as above. (6) refusals: both stiffenings, the
  reference speed 0, an axis of length 2, offsets without matrices. Result 0.011587894915589314 (failed checks + the
  radial stretch of the blade tip at the end; default tolerance). In SlowTests (1.4 s).
- Found: the frame of free-free modes barely tilts with the unbalance alone (the cross angular velocity 3e-5 rad/s at
  20 rad/s), so the test starts a nutation (5 percent of the spin) to make the angular velocity across the axis count.
- **Docs**: the item (parameters, a section *Parametric stiffening* with the force, the Jacobian paragraph); FEMmodes.md:
  the paragraph of the linear reduced body points to a new section *The stiffening of rotating bodies*
  (sec-theory-cms-stiffening): the three effects (spin softening and Coriolis, stress stiffening with Southwell, the
  umbrella mode and the centrifugal moment of a tilted disk, the nonlinearity of a large prestress), a table of
  geometric against parametric stiffening (functions, storage, CreateFFRFReducedOrderObject argument, object
  parameters, Campbell diagram, stiffness, speed, static state, when to use which), the forceUserFunction remark
  replaced by the parameters and the two tests; revisions.md (What is new to use); FEMredesign.md R6 *built*.
- Raytraced (wt_RG16.16.19b_out: bladed_start.png, bladed_end.png, disk_start.png, disk_end.png): both rotors with
  the frame tilted, at the start and after 0.6 s / 0.008 s; the hub with its four blades and the shaft with the disk
  along the tilted axis, the bearings at the seats, turned about the tilted axis by about two turns.
- Gates (venvP315): build ok; regeneration a no-op after the commit; runTestSuite.py --parallel: all 577 test models (5 skipped, packages not installed) and 133 mini examples successful, no reference value changed (femParametricStiffeningTest 26.834018666673405 against 26.834018666661382, the environment; the new ffrfParametricStiffeningRotorTest 1.1e-16 in parallel); pytest -q: one failure, test_parameterConversion (the four new parameters not in the record), parameterConversionReference.txt re-recorded with --record - the new parameters only join the rows of their types, no new outcome row - then passes; checkAll only the known solver.py `__all__` order. Commit 327b4c9f6 on rg161619b.
- Merged into v2-dev (venvExuP313): build, regeneration clean, suite --parallel 582 and 133 pass; pytest -n 16 only
  the netgen localheap failures under memory load (FEMmaterialArgumentsTest, NGsolveBackendTest pass alone).
- Open findings: combining geometric and parametric stiffening is refused in Python only (the C++ object adds
  both); ObjectFFRFreducedOrderInterface.SaveToFile saves neither stiffening.

<a id="rg15-11-1"></a>
### RG15.11.1 — ObjectSolidFEM of any one element type (2026-12-11, #4068)

Done by a sub-agent in a worktree (wt_RG15.11.1, branch rg15111, venvP311).

- **Found**: the loops of `CObjectSolidFEM.cpp` were already written with the node count and the point count of the
  type (`NodesPerElement()` = the columns of `elementNodes`, strides `e * nPoints * nNodes * 3`, `e * nNodes * nNodes`,
  `e * (3 nNodes)^2`), and the kernel calls take `nNodes` at run time; the "about 25 fixed strides" of the evaluation
  are fixed per object, not per type, so for a single-type object nothing in the loops needed to change (the
  per-element offsets are RG15.11.2). What was tied to the tetrahedra: the check (4 or 10 columns, the C3D4/C3D10
  messages), the rule (no `enforceFullIntegration`), `CreateSolidFEM` and the surface of `_SolidElementsSurface`
  (corner triangles for the other types).
- **Done (C++)**: `enforceFullIntegration` on `ObjectSolidFEM` (`NumberOfPoints(nNodes, n, enforceFullIntegration)` in
  `PreCompute`); the consistency check takes every column count of a type (`Solids::TypeIndex`, message listing the
  seven types), the orientation message by the corners and the Abaqus name of the type, `enforceFullIntegration`
  with a nonzero `numberOfIntegrationPoints` refused (as in `ObjectSolidElement`), the initial-stress rows with the
  rule used, a material with a history refused for a type without `historyAllowed` ("available for a mesh of
  tetrahedra only, not for Wedge6"), `temperatureNodeNumber` refused for the non-tetrahedral types, the
  `convectionFaces` face range from the type.
- **Done (Python)**: `CreateSolidFEM` creates one `ObjectSolidFEM` for a mesh (or element set) of one type, any
  type, and returns its number; all keyword parameters go to it (`enforceFullIntegration`, `numberOfIntegrationPoints`
  of the type; `activeElement` dropped as for the tetrahedra); `initialTemperature` refused for a non-tetrahedral
  mesh; data nodes only for the tetrahedra. A mesh of several types is unchanged (an ObjectSolidFEM per tetrahedral
  type, ObjectSolidElement for the others). The Hex20 warning is skipped also with `numberOfIntegrationPoints=27` of a
  single-type mesh. `_CreateSolidFEMtetrahedra` became `_CreateSolidFEMobject(elementType, ...)`;
  `_SolidElementsSurface` gives for the non-tetrahedral types the face rows of `GetSurfaceFaceNodes` (4 or 8 columns,
  triangles padded with -1), so the mesh draws its surface with the quadratic faces curved and only the mesh edges;
  the tetrahedral rows are unchanged (bit-identical triangleMesh). `CreateSolidTetrahedraFromFEM` refuses an
  ObjectSolidFEM of another type. `ComputeMassAndStiffnessMatrices` passes `numberOfIntegrationPoints` only for a mesh
  with tetrahedra and `enforceFullIntegration` only for a mesh with other types, as documented ("of the tetrahedra",
  "of the other types"), so that a single-type mesh is not refused for an option of the other types.
- **Same results**: the new `solidFEMElementTypesTest.py` (Hex8, Hex20 default and full rule, Wedge6, Wedge15,
  Pyramid5 blocks 4 x 2 x 2, Neo-Hooke, gravity and tip load): one ObjectSolidFEM against one ObjectSolidElement per
  element - mass and stiffness matrices identical (0.0), static displacements within 2.4e-15, dynamic within 4.8e-15
  relative, energies, integration-point stresses and nodal stresses (hexahedra) to round-off; 4 threads with
  elementsPerTask=3 to 1e-12; the Hex20 surface drawn as 80 6-node triangles (40 faces); seven refusals. Tetrahedral
  meshes: the tip displacements of the timing runs identical to all digits before/after.
- **Timing** (venvP311, one thread, cantilever 1 x 0.2 x 0.2 clamped, 10 implicit steps full Newton, EigenSparse,
  minimum of 3-4 runs; the machine shared with other agents, so the factorization timer itself varied by 10-25
  percent between the runs): mesh against single elements, interleaved in one process - Hex8 2560 elements: Jacobian
  1.61 against 1.91 s (0.84), RHS 0.25 against 0.37 s (0.69); Hex20 320 elements: Jacobian 1.10 against 1.07 s (1.03),
  RHS 0.097 against 0.109 s (0.89); with linearKinematics (element matrices once): Hex8 Jacobian 0.125 against 0.49 s
  (0.26), Hex20 0.083 against 0.28 s (0.29). Tet4 15360 / Tet10 1920 elements before/after: Jacobian 0.81/0.95 and
  0.89/0.94 s, RHS 0.30/0.38 and 0.14/0.18 s, but the factorization (untouched) moved alike, 10.6/11.5 and
  5.3/5.5 s; the tetrahedral code path is unchanged in the source (only `PreCompute` passes the extra flag, once per
  precompute), so the 1-percent gate cannot be resolved on the loaded machine and should be re-measured on a quiet one.
- **Test changes**: femMeshDrawingTest - the solid elements of the Hex8 and Hex20 blocks are now one ObjectSolidFEM,
  which draws the 24 surface faces instead of the 6 faces of all 8 elements: 1171 -> 883; femParametricStiffeningTest,
  femMeshEvaluatorTest - the single object of CreateSolidFEM instead of a list (results unchanged within tolerance);
  solidDeformationScaleTest builds its Hex20 ObjectSolidElement by hand, so it keeps testing ObjectSolidElement
  (result unchanged).
- `parameterConversionReference.txt` recorded anew (`parameterConversionRecord.py --record`): the new parameter
  `enforceFullIntegration` of ObjectSolidFEM in the bool and omit rows.
- Gates after the merge of v2-dev 3e6df100c (venvP311): build ok; regenerate.py leaves no diff; runTestSuite
  --parallel 580 of 583, the three failing solidElementHex20Test (4.3e-12), solidElementWedgeTest (2.3e-12),
  solidElementReducedIntegrationTest (-2.3e-13) are ObjectSolidElement models of the numpy-sensitive list (their
  results through `np.linalg.eigvalsh`, venvP311 has numpy 2.4.6), not touched by this change; pytest the same three;
  checkAll only the known `solver.py __all__` order.
- Raytraced images of Hex8, Hex20, Wedge15 and Pyramid5 blocks as ObjectSolidFEM at the start and after a static
  bending (C:/DATA/cpp/ClaudeTemp_nosync/wt_RG15.11.1_out/*_start.png, *_end.png): the surfaces with the mesh edges,
  the quadratic faces curved, the pyramid and wedge triangles where they are on the surface, the stress contour
  averaged at the nodes.
- Merged into v2-dev (venvExuP313): build, regeneration a no-op, suite --parallel 583 and 133 pass (the three
  numpy-sensitive ObjectSolidElement models that differed in venvP311 by 1e-12 pass here), pytest exit 0, checkAll.
- Open: the 1 percent timing gate of Tet4/Tet10 to be measured on a quiet machine (their code path is unchanged).
  Findings: MainObjectSolidFEM::CheckPreAssembleConsistency returns before CheckTriangleMesh without a temperature
  node; activeElement is ignored by ObjectSolidFEM.

<a id="rg15-11-2"></a>
### RG15.11.2 — Per-element node counts and offsets in ObjectSolidFEM (2026-12-12, #4075)

Done by a sub-agent in a worktree (wt_RG15.11.2, branch rg15112, venvP312).

- **Done (C++)**: `CObjectSolidFEM` takes the node count of each element from its row of `elementNodes`, the entries
  before the -1 padding (`RowNodeCount`); `PreCompute` builds per element its nodes, its integration points and the
  starts of its data in `gradients`, `weights` (and so `initialStress` and the outputs at the points), `nodalMass`,
  `elementStiffness`/`elementDamping` and `elementForces0` (`ElementLayout`, `ComputeElementLayout`); every loop of
  the object (forces, Jacobians, mass, lumped mass inverse, distributed load, heat equation, history, energies,
  outputs at the points and at the nodes) uses the layout of its element. A mesh of one type keeps no per-element
  layout but the strides of one element (`uniformLayout`, `Layout(e)` = e times the strides), so its arithmetic and
  its offsets are those of before. The parallel tasks (`ComputeTasks`, at Assemble, kept in `taskStart`) hold
  elements of about equal cost, the cost of an element its points x nodes^2 and the budget of a task
  `elementsPerTask` elements of the mean cost; for a mesh of one type exactly the tasks of `elementsPerTask` elements
  of before.
- **The check**: each row its nodes, then only -1 (a -1 between the nodes refused with a hint at the padding), the
  node count a type, the mesh node numbers in range and the corners positively oriented per element and type; a
  nonzero `numberOfIntegrationPoints` must be a rule of every type of the mesh (the message names the type, also a
  tetrahedron in a mesh of several types); the rows of `initialStress` the sum of the points of the elements; a
  material with a history refused per element for a type without history ("the material of element 7 has a
  history ..., available for the tetrahedra only, not for Hex8"), the data nodes sized by the points of their element;
  the heat equation refused if an element is not a tetrahedron; the faces of `convectionFaces` by the type of their
  element. The restrictions of RG15.11.1 are unchanged (history and heat for the tetrahedra; heat for all types is
  RG15.11.3).
- **Found (timing gate)**: the per-element offsets alone - for every mesh, as decision 5 asked - made the residual of
  the linear meshes (constantStiffness, f0 + K u) 10 to 17 percent slower (Tet4 15360 elements 3.01 against 3.33 ms,
  Tet10 1920 elements 1.19 against 1.39 ms per residual), the nonlinear residual and all Jacobians unchanged within
  1 percent; so the single-type mesh got the stride path that decision 5 left open for this case.
- **Timing** (venvP312, 32 cores, one thread; the residual and the ODE2 Jacobian of one ObjectSolidFEM through
  `MainSolverImplicitSecondOrder.ComputeODE2RHS`/`ComputeJacobianODE2RHS` at a deformed state, the minimum of 4
  interleaved rounds of base and new processes with 5-10 repeats each; base = v2-dev 28d26c9d8 built in the same
  environment; machine load of the other agents 11-51 percent; base against base: within 1 percent):

  | mesh | residual base/new ms | ratio | ODE2 Jacobian base/new ms | ratio |
  |---|---|---|---|---|
  | Tet4 15360, Neo-Hooke | 5.78/5.95 | 1.029 | 21.5/21.2 | 0.989 |
  | Tet10 1920, Neo-Hooke | 2.454/2.472 | 1.007 | 25.2/24.7 | 0.979 |
  | Tet4 15360, linearKinematics | 2.963/3.057 | 1.032 | 8.90/8.61 | 0.968 |
  | Tet10 1920, linearKinematics | 1.156/1.186 | 1.026 | 7.16/7.01 | 0.979 |

  The 1 percent gate is met by the Jacobians and the nonlinear Tet10 residual; the residuals of the linear meshes
  and of nonlinear Tet4 are 2.6 to 3.3 percent slower, reproducibly in this build, although the uniform path computes
  the offsets of before; between two builds that did not touch the nonlinear path its Tet4 residual moved from 1.005
  to 1.029, so part of it is the code placement of the build. In a solve the residual is a few percent of the time
  (10 implicit steps of the Tet4 mesh: 0.29 of 11.3 s), so the difference is below 0.1 percent of a solve. The tip
  displacements of the four meshes are identical to all digits before and after.
- **Test**: `solidFEMMixedMeshTest.py`: one ObjectSolidFEM of a bar of a Hex8, a Wedge6, a Pyramid5 and a Tet4 block
  (120 elements, 8 columns) and of a bar of a Hex20, a Wedge15 and a Tet10 block with an initial stress field at the
  points (72 elements, 20 columns), merged by `FEMmodel.Merge`, against one ObjectSolidElement or
  ObjectSolidTetrahedron per element: mass and stiffness matrices identical (0.0), static displacements within
  1.0e-14, dynamic 2.2e-14 relative, energies, stresses and positions at the integration points; the Tet4 block of a
  J2 plastic material by `elementMaterials` (data nodes of 7 x 1 coordinates for the tetrahedra, empty ones for the
  others): plastic strains 3.4e-5, to 1.7e-12; the stresses at the nodes against one ObjectSolidFEM per type (sharing
  the nodes, the averages weighted by the elements at a node) 8.9e-14; four threads with tasks of 3 elements of the
  mean cost 1e-12; the surface of `GetSurfaceFaceNodes` drawn (160 triangles of 112 faces); five refusals. The
  existing tests unchanged (the single-type meshes bit-identical).
- Raytraced images of both bars at the start and after the static solution
  (C:/DATA/cpp/ClaudeTemp_nosync/wt_RG15.11.2_out/mixedLinear_*.png, mixedQuadratic_*.png): the hexahedra quads at
  the clamp, the wedges with their diagonals on top, the pyramid bases and the tetrahedra at the tip, the quadratic
  faces curved, the Mises stress averaged at the nodes continuous across the types.
- Gates (venvP312): build ok; regenerate.py no diff after the commit; runTestSuite --parallel 584 and 133 pass;
  pytest exit 0; checkAll only the known `solver.py __all__` order.
- Findings: `_SolidPointsPerElement(elementNodes.shape[1], ...)` of `exudyn.FEM.nonlinear` (used by
  `CreateSolidTetrahedraFromFEM` and `InitialStressFromFunction`) takes the columns as the node count, wrong for a
  padded matrix - for RG15.11.3/RG15.11.4.
- Maintainer 2026-12-12: the 3 percent accepted; before RG15.11.3 the alternatives to the -1 padding and its memory are checked.

<a id="rg15-11-3"></a>
### RG15.11.3 — The per-type data of ObjectSolidFEM (2026-12-12, #4080)

**Log.** Done by a sub-agent in a worktree (wt_RG15.11.3, branch rg15113, venvP313).

- **Found**: RG15.11.2 had already put the initial stress, the outputs at the points and at the nodes, the data nodes
  (sized by the points of their element) and the faces of `convectionFaces` (by the type of their element) on the
  per-element layout; the heat equation (`ComputeHeatEquation`: `ConductionMatrix` by the gradients and weights at the
  offsets of the element, `LumpedVolumes`, `FaceNodes`/`FaceMassMatrix` by the node count; `AppendJacobianODE2_ODE1`
  per element) was written for any node count too. What tied the heat equation to the tetrahedra was only the
  refusal in `MainObjectSolidFEM::CheckPreAssembleConsistency` and the refusal of `initialTemperature` for a
  single-type non-tetrahedral mesh in `CreateSolidFEM`.
- **Done (C++)**: the refusal "the heat equation is available for the tetrahedra only" removed; no change of the loops.
- **Done (Python)**: `CreateSolidFEM` takes `initialTemperature` for a mesh of any one type; for a mesh of several
  types with other types than the tetrahedra (still one ObjectSolidElement per element until RG15.11.4) it stays
  refused with the other per-element parameters. Docstring accordingly.
- **Docs**: item pages ObjectSolidFEM (heat equation for every type and across types, the conduction with the rule of
  the forces, convectionFaces faces per type with their ranges, dataNodeNumbers per element and its points, no
  "tetrahedra only" at temperatureNodeNumber) and ObjectSolidElement (the heat equation is that of a mesh);
  FEMsolids.md (the integration of the convection on quadrilaterals, heat for every type, the limitation list);
  internals solidTetrahedra.md (sections 8, 9, 10); revisions.md (new entry, and the clause "the heat equation for a
  mesh of tetrahedra" removed from the #4075 entry).
- **Test** `python/TestModels/fem/solidFEMMixedMeshDataTest.py` (new, result 0.34999999999999903): (1) seven separate
  blocks 0.2 x 0.1 x 0.1 of 2 x 2 x 1 cells, one per type (Tet4, Tet10, Hex8, Hex20, Wedge6, Wedge15, Pyramid5, 20
  columns padded with -1), as one ObjectSolidFEM against one ObjectSolidFEM per type on the same nodes, clamped at one
  end, gravity, tip load, an initial stress field at the points; three cases - the heat equation with thermal
  expansion, heat source and convection on the faces of the free ends (quadrilaterals and triangles), transient with
  linearKinematics (10 steps); the coupled steady state, geometrically nonlinear (SolveStatic,
  constrainODE1Coordinates=False); the tetrahedra of a J2 material with their data nodes (static, 5 load steps,
  plastic strain 8.1e-4): the initial stress, displacements, temperatures, nodal stress and temperature, the
  stress, strain, plastic strain and position at the points, the plastic strain at the nodes - all identical (0.0);
  (2) the steady conduction with convection at both ends through a bar of Hex8+Wedge6+Pyramid5 blocks and one of
  Hex20+Wedge15 blocks (one ObjectSolidFEM each) against the exact linear profile: 1.3e-12 and 4.0e-12 K. The
  tetrahedra of CreateBlockMesh are not in the bars: their triangles meet the quadrilaterals of the other types across
  a cell face, where the fields do not conform (0.85 K off with Hex8+Tet4). About 0.35 s of computing.
- **Existing tests**: solidFEMElementTypesTest.py - the two refusals of the heat equation of a Hex8 mesh replaced by
  the check that `CreateSolidFEM(..., initialTemperature=20.)` adds the temperature node of a Hex8 mesh;
  solidFEMMixedMeshTest.py - the refusal of the heat equation in a mixed mesh removed. Results unchanged.
- **Timing** (venvP313, one thread, residual and ODE2 Jacobian through MainSolverImplicitSecondOrder at a perturbed
  state, the minimum of 8 x 10 / 8 x 3 calls, two runs each, base = the same tree with the C++ check of before, built
  in the same environment; machine shared with other agents): Tet10 1536 elements Neo-Hooke residual base/new
  2.12/2.08 ms, Jacobian 19.2/20.3 ms; Hex8 2560 Neo-Hooke 4.51/4.40 ms, 40.3/41.1 ms; the linear meshes moved by
  up to 50 percent between runs of the same build (load). The loops are unchanged in the source (only the Assemble
  check changed), so the single-type meshes are bit-identical (all reference values unchanged) and not slower.
- Raytraced images at the start and the end of the three cases
  (C:/DATA/cpp/ClaudeTemp_nosync/wt_RG15.11.3_out/transient_*.png, steady_*.png, plastic_*.png): the seven blocks,
  the temperature contour, the steady state hotter to the right with the thermal expansion (scaled 5x), the plastic
  zone in the Tet10 block.
- Gates (venvP313): build ok; regenerate.py a no-op after the commit; runTestSuite.py --parallel 587 test models and
  133 mini examples successful (one new, no reference value changed); pytest in python/testing passed after the test
  model took `cMath.sin` instead of `np.sin` (test_checkPythonMath); checkAll only the known `solver.py __all__`
  order. Commit 32e5ca7d1 on branch rg15113.
- Findings: (a) `PointFieldAt` (SolidKernel.h) fits 6 components (`b[4][6]`, the loops to 6), but the nodal output
  `HistoryLocal` of ObjectSolidFEM calls it with the number of history variables (J2: 7, Maxwell: 6 per branch), so
  component 7 of J2 (and the branches beyond the first) is uninitialized memory (seen as 1e-311 values differing
  between runs); (b) `GetObjectOutputIntegrationPoints(..., ConfigurationType.Reference)` of an ObjectSolidFEM or
  ObjectSolidTetrahedron with data nodes throws ("CODE2Node::GetCoordinateVector: invalid ConfigurationType
  (Reference not possible)") as the history of a data node has no reference configuration - so
  `InitialStressFromFunction` fails on a mesh with a plastic material; (c) a nonlinear SVK block (MaterialSolidBasic)
  with a sudden load diverges in implicit dynamics at steps of 5 ms or more (also without the heat equation), not
  a solver issue but worth knowing for test models.

Merged into v2-dev (venvExuP313) together with RG16.16.23: build, regeneration a no-op, suite --parallel 588 and 133 pass, pytest exit 0, checkAll. The findings (a)-(c) are not yet issues (proposed to the maintainer).

<a id="rg16-16-13b"></a>
### RG16.16.13 (part) — The rotors of Holzinger et al. (2025) as examples (2026-12-11, #4041)

Done by a sub-agent in a worktree: the three examples of the paper without its data and without NGsolve, the meshes
built from the geometry of the paper with Exudyn's own meshing.
- python/Examples/ffrfRotorWithDisks.py: the two-disk rotor (default) and the rotor with a thick disk ('thickDisk'),
  CreateRotorMesh with TET10. python/Examples/ffrfBladedRotor.py: the three-bladed rotor with a damaged bearing,
  CreateRotorMesh for shaft and hub, QuadMeshBetweenLines and CreateExtrudedMesh for the blades, HEX20, 2600 nodes.
- Each compares the reduced body without stiffening (12 free-free modes for the disks, 20 Hurty-Craig-Bampton modes
  with rigid bearing rings for the bladed rotor), the same body with the secant stiffness of the largest speed
  (ComputeParametricStiffeningMatrices with one speed and degree 1, the approach of the paper) and the full mesh with
  nonlinear kinematics in the frame turning with the speed: ObjectSolidFEM with LoadDistributed FrameMotion (TET10);
  for HEX20 (ObjectSolidElement takes no FrameMotion) an ObjectGenericODE2 with the centrifugal and Coriolis matrices
  of the mass matrix. The bearings fixed in space are an ObjectGenericODE2 in the turning frame with the circulatory
  term d Omega of the damping; the matrices of the anisotropic damaged bearing and gravity are turned in a
  preStepUserFunction. With isotropic bearings the steady whirl of the unbalance is the static solution in the turning
  frame (a few seconds per speed): the full-mesh curves of Figs. 5 and 9; the reduced curves by time integration as in
  the paper. 'full' gives the spans, steps and speeds of the paper; the default runs 2 min (two disks), 3.5 min
  (thick disk), 25 s (bladed).
- Two disks (Young's modulus scaled to the first free-free bending 866.9 Hz as in the paper): torsion 2062 Hz (paper
  1841 Hz), 2nd/3rd bending 2343/4234 Hz (2312/4128 Hz), on the bearings 21.0, 34.7, 867.9 Hz (21.6, 35.6, 868.0 Hz);
  critical speed full mesh and proposed 930 Hz (paper 937 Hz for both), conventional 900 Hz (901 Hz); largest steady
  deflection 6.8e-5 m (6.1e-5 m); proposed against full within 8 percent over 50 to 1200 Hz, 13 percent on the flank
  of the resonance.
- Thick disk: free-free 149.4 Hz (136.5 Hz; a converged mesh gives 146.9 Hz, the mesh of the paper is softer), on the
  bearings 30.4, 33.0, 106.4, 259.7 Hz (28.5, 33.2, 102.3, 259.4 Hz); critical speeds full 41/440 Hz, proposed
  45/440 Hz (37/422 Hz); the conventional body twice the full mesh at 200 Hz, diverging from 300 Hz (paper: above
  230 Hz).
- Bladed: mass 0.649 kg (0.788 kg; the shaft length read as 0.0935 m, the 0.935 m of the paper taken as a typo);
  free-free 17.7, 25.9, 105.9, 108.3, 182.6 Hz (18.0, 26.5, 110.0, 112.6, 194.5 Hz); on the bearings 13.9, 17.1, 23.8,
  104.7 Hz (14.1, 17.4, 24.2, 108.7 Hz), which confirms k2 as the stiffness in y of the bearing at the hub; critical
  speeds proposed 9/24 Hz (9.9/24.2 Hz), conventional 8/20 Hz (8.4/19.4 Hz), diverging from 26 Hz; at 20 Hz over
  0.01 s the blade tip in z of the full mesh and the proposed body 2.97e-5 m, conventional 1.22e-4 m.
- Not reproduced: the full mesh of the disk rotors in time (Figs. 3, 4, 7, 8) - in the turning frame its Newton
  iteration fails within a few ms at 500 Hz, at steps down to 1e-5, independent of the bearing damping and of the
  sign of its circulatory term, so the time histories show the reduced bodies. The bladed full mesh in time is slow
  (the Jacobian of the ObjectGenericODE2 with about 7800 coordinates, about 0.3 s per step) and runs in 'full' over
  the first 0.1 s only.
- Test python/TestModels/ffrf/ffrfRotorTwoDisksTest.py: a coarse two-disk mesh, the steady whirl at 933 Hz: full
  6.73e-5 m, stiffened 6.06e-5 m, linear 2.47e-5 m; 9 s; result 0.6058117809942124; in SlowTests and SerialTests (it
  differs by 1.4e-13 in parallel, through the dense eigenmodes).
- Raytraced at the start and the end (out folder wt_RG16.16.13_out): the reduced body and the full mesh of each rotor.
- Docs: FEMmodes.md (a paragraph after the Campbell test), revisions.md.
- Gates (venvP315, 1.14.290.dev1, branch at 3e6df100c): build OK; regenerate.py clean after the commit; runTestSuite.py --parallel 578 test models and 133 mini examples successful (ffrfRotorTwoDisksTest.py new, 0.6058117809942124); pytest in python/testing passed; checkAll.py only the known solver.py __all__ order. Commit 235702e9a on branch rg161613.
- Merged into v2-dev (venvExuP313): regeneration a no-op, suite --parallel 584 and 133 pass, checkAll.
- Raised: #4076 (the full mesh with FrameMotion diverges in time integration), RG16.16.22. Open questions to the
  maintainer: the shaft length of the bladed rotor read as 0.0935 m and k2 as the stiffness in y of the bearing at
  the hub; the default run times of the disk examples, 2 and 3.5 min.

<a id="rg15-11-4"></a>
### RG15.11.4 — One ObjectSolidFEM for a mixed mesh (2026-12-12, #4086, #4063)

Done by a sub-agent in a worktree (wt_RG15.11.4, branch rg15114, venvP313).

- **Found**: after RG15.11.2/.3 the object took every mix; what made a mixed mesh several objects was only
  `CreateSolidFEM` (an `ObjectSolidFEM` per tetrahedral type, one `ObjectSolidElement` per other element, the
  per-element parameters refused), `_SolidElementsSurface` (one type), `_SolidPointsPerElement` (the node count from
  the columns, the points of the tetrahedra only) and `CreateSolidTetrahedraFromFEM` (4 or 10 columns). #4063 was a
  consequence of the per-type objects: each numbered only the nodes of its elements.
- **Done (Python)**: `FEMmodel.GetSolidElements(elementSet, elementType, padded=False)`: with `padded=True` all elements,
  one row per element number (of the mesh or the set), as many columns as the largest type, the smaller rows ending
  with -1; for a mesh of one type the array of before. `CreateSolidFEM` creates always one `ObjectSolidFEM`, its
  `elementNodes` those of `GetSolidElements(elementSet, padded=True)` (the element order as given, decision 3), its
  nodes the mesh nodes of its elements in the order of the mesh (for a whole mesh without orphan nodes the numbering
  of the FEMmodel, #4063), all keyword parameters to the object (initialStress, convectionFaces with the element
  numbers, numberOfIntegrationPoints - a nonzero one must be a rule of every type, checked by the object -,
  enforceFullIntegration), `initialTemperature` for every mix, data nodes for every element with the history size of
  its material times its points (empty for elements without history; a history in a non-tetrahedron is refused by the
  object, RG15.11.6), the surface of all types together as one `triangleMesh` (faces of fewer nodes ending with -1,
  `faceColors` by the element of each face), `activeElement=False` refused for every mesh (pointing to
  `CreateSolidElementsFromFEM`); returns `[objectNumber, nodeList]` for every mesh. `_SolidElementsSurface` takes the
  blocks of the types (a single type gives the same rows as before). `_SolidPointsPerElement(elementNodes,
  numberOfIntegrationPoints, enforceFullIntegration)` gives the points of each row from its count before the -1
  (`_SolidRowNodeCounts`) by a table of the default and full rules mirroring `SolidElementInfo`.
  `CreateSolidTetrahedraFromFEM` renamed `CreateSolidElementsFromFEM` (no alias, decision 9): an
  `ObjectSolidTetrahedron` for a tetrahedron, an `ObjectSolidElement` (with `enforceFullIntegration`) for the other
  types, the initial stress at the point offsets of each element, the element of a point by the old test for the
  tetrahedra (bit-identical natural coordinates) and by `exudyn.cFEM.LocalPosition` (bounding box first) for the other
  types. `ComputeMassAndStiffnessMatrices`: the one object of `CreateSolidFEM`; a nonzero `numberOfIntegrationPoints`
  (documented as "of the tetrahedra") is refused for a mesh of tetrahedra and other types with a ValueError, as no
  rule is common to both - before, the tetrahedra took it and the single elements did not.
- **No C++ change.**
- **Docs**: docstrings of CreateSolidFEM, CreateSolidElementsFromFEM, GetSolidElements, ComputeMassAndStiffnessMatrices;
  item pages ObjectSolidFEM and ObjectSolidElement (definitions: CreateSolidFEM one object of any mix, the views of
  CreateSolidElementsFromFEM); FEMsolids.md (the workflow paragraph, the views), FEM.md (the table of the bodies, the
  module table, the matrices); internals solidTetrahedra.md (section 10, the test table), femPackage.md; the design
  notes FEMredesign.md (table) and materials.md renamed only; revisions.md (new entry #4086/#4063; the clauses "a mesh
  of several types keeps one ObjectSolidElement per element", "CreateSolidFEM still creates one object per type" and
  "initialTemperature for a mesh of any one type" of the entries #4068, #4075, #4080 updated). The full manual of
  mixed meshes stays RG15.11.5.
- **Test** `python/TestModels/fem/solidFEMMixedMeshCreateTest.py` (new, result -0.003400456522417772, 0.41 s): a bar of
  Tet4, Hex8, Wedge6 and Pyramid5 blocks (0.5 x 0.2 x 0.2, 2 x 1 x 1 cells, merged) and one of Tet10, Hex20 and
  Wedge15 blocks (enforceFullIntegration), clamped, the tetrahedra J2 plastic (yield 2e4/3e4, plastic history up to
  1.1e-4/2.3e-4) and the others elastic, stored per element set; gravity, an initial stress field at the points, a tip
  force on `MarkerSuperElementPosition` with the mesh node numbers of the FEMmodel: one ObjectSolidFEM of
  `CreateSolidFEM` against one per type (CreateSolidFEM per element set on shared nodes): displacements 7.3e-14 and
  5.6e-14, stresses at the points 2.5e-12 and 2.7e-12, history 6.3e-13 and 6.4e-13 relative (the assembly order
  differs); the object's `elementNodes` equal `GetSolidElements(padded=True)`, its nodes those of the FEMmodel; data
  nodes 7 x points for the tetrahedra, empty for the others; `CreateSolidElementsFromFEM` at a point in an element of
  each type (natural coordinates off the centre): the type of the view, its position against
  `GetEmbeddedPoint` (1e-12), its stresses at the points against those of its element in the mesh (1e-10); all
  elements as views with the initial stress of their points (Hex20 27 points); the refusals of `activeElement=False`
  and of `ComputeMassAndStiffnessMatrices(numberOfIntegrationPoints=4)` on the mixed mesh.
- **Existing tests**: femSolidElementTypesTest.py - the Hex8+Wedge6+Pyramid5 bar is one ObjectSolidFEM (rows of
  GetSolidElements(padded=True)), the static tip deflection unchanged to the bit (0.005060184827540782); the
  Tet4+Hex8 mesh one ObjectSolidFEM with the heat equation instead of its refusal; activeElement=False refused for all
  three meshes instead of inactive ObjectSolidElement. The tests of CreateSolidTetrahedraFromFEM renamed
  (solidFEMMaterialsTest, solidFEMTest, solidHeatEquationTest, solidInitialStressTest, solidPlasticStrainNodesTest,
  test_femPublicInterface). femMixedMeshImportTest (the mixed mesh now one object): result unchanged within the
  tolerance (1.0472154590206042). No reference value changed.
- Raytraced images of both bars at the start and after the static solution, deformation scaled 50 times
  (C:/DATA/cpp/ClaudeTemp_nosync/wt_RG15.11.4_out/linear_*.png, quadratic_*.png): the tetrahedra at the clamp with
  their diagonals, the hexahedra quads, the wedge diagonals on top, the pyramid bases at the tip; Tet10/Hex20/Wedge15
  curved in one triangleMesh of 6- and 8-node faces; the Mises stress averaged at the nodes continuous across the
  types, the plastic tetrahedra at the clamp capped.
- Gates (venvP313): build ok; regenerate.py a no-op after the commit; runTestSuite.py --parallel 589 test models and
  133 mini examples successful (one new); pytest in python/testing: one failure in the first run, test_modelsUseCurrentNames (the new model used exu.StartRenderer and WaitForUserToContinue in its interactive branch), fixed to SC.renderer.Start/DoIdleTasks/Stop, that test then passed, all others passed; checkAll only the known `solver.py __all__` order.
  Commit f3279fea9 on branch rg15114.
- Findings: (a) `CMarkerSuperElementSurface::GetSurfaceODE2Coordinates` loops over all nodes of the object
  (`GetNumberOfNodes`, with the data nodes) and calls `GetGlobalODE2CoordinateIndex` on a NodeGenericData, so a
  `LoadSurfacePressure` on a `MarkerSuperElementSurface` of an ObjectSolidFEM with data nodes (a plastic or
  viscoelastic mesh, also a single-type Tet4 mesh) throws "InternalError: CNode::GetGlobalODE2CoordinateIndex" at
  the first solve - not an issue yet; the test uses a MarkerSuperElementPosition instead. (b) `MeshEvaluator` keeps
  `numberOfIntegrationPoints` for the tetrahedra and `enforceFullIntegration` for the other types (its own per-type
  evaluators); with one object `CreateSolidFEM` applies both to every type, so the two differ only where
  CreateSolidFEM refuses (a nonzero count not of every type).
- Main session at the merge: the gates on the merged state; the open question of the ValueError in
  ComputeMassAndStiffnessMatrices (a nonzero numberOfIntegrationPoints on tetrahedra and other types) kept as an
  error, asked to the maintainer; finding (a) raised as #4088 (RG15.11.12).

<a id="rg15-11"></a>
### RG15.11 — ObjectSolidFEM of several element types: the evaluation of FEMredesign.md S7 (2026-12-11, #4061, open)

- Evaluation by a sub-agent, no code changed (report kept in C:/DATA/cpp/ClaudeTemp_nosync/RG15.11_evaluation.md).
  S7 (one object, option (b)) is still the right design and smaller than it looks: SolidKernel.h is generic in the
  node count of the element at run time, the element arrays sized for Hex20 (maxNodes 20, maxPoints 27); only
  CObjectSolidFEM is tied to one type (the node count from the columns of elementNodes, fixed strides in about 25
  places, the check of 4 or 10 columns). The Python side (element sets by type, faces, matrices, postprocessing,
  MeshEvaluator, face rows padded with -1 in the visualization) is mostly done since RG15.8.8.
- Measured (venvP314, 1.14.267, a cantilever block, 10 implicit steps): the factorization 85-90 percent of a solve; per
  element and Jacobian Tet4 1.8, Tet10 20, Hex8 22, Hex20 114 microseconds; one object per element adds about 1.3
  microseconds per Jacobian (Tet4 15360 elements one thread: 0.84 s as ObjectSolidFEM, 1.43 s as single elements; Tet10
  or 8 threads about equal); a per-element type dispatch estimated below 0.1 percent of a solve. Single elements draw
  their inner faces (Hex8 block 20x4x4: 3840 triangles against 704). The reason for S7 is one body - markers,
  gravity, nodal outputs, drawing, heat equation, explicit lumped mass across types -, not speed. One ObjectSolidFEM
  per type sharing nodes not recommended: gravity per object, the lumped-mass inverse per body wrong with shared
  nodes, no heat conduction across types, outputs per type.
- Decisions proposed (recommendation): 1 one object, in stages; 2 no elementTypes parameter - the type from the
  number of entries before the -1 padding; 3 the element order as given; 4 parallel tasks by cost (points x nodes^2),
  a single-type mesh keeps its tasks; 5 per-element offsets always, the tetrahedral meshes bit-identical, gate 1
  percent slower at most for Tet4/Tet10; 6 enforceFullIntegration for ObjectSolidFEM, a nonzero
  numberOfIntegrationPoints valid for every type of the mesh or an error; 7 history materials (J2, Maxwell, user law)
  restricted to the tetrahedra for now; 8 the heat equation for all types; 9 CreateSolidFEM no longer adds
  ObjectSolidElement, CreateSolidTetrahedraFromFEM renamed CreateSolidElementsFromFEM (unreleased, no alias).
- Sub-steps proposed: .1 ObjectSolidFEM of any one type, enforceFullIntegration, checks per type, CreateSolidFEM one
  object for a single-type mesh (S); .2 per-element node counts and offsets, tasks by cost, the timing gate (M); .3
  initial stress and point outputs by offsets, data nodes, convection faces per type, heat for all types (S); .4
  CreateSolidFEM one object for the whole mesh, GetSolidElements(padded=True), CreateSolidElementsFromFEM (M); .5 tests
  and documentation of mixed meshes (M); .6 optional, history for the other types (S-M).
- Raised: #4062 (explicit solvers, the lumped-mass inverse per body with shared nodes), #4063 (CreateSolidFEM of a
  mixed mesh: the node numbers of the tetrahedral object differ from the FEMmodel). Also seen: the factorization
  timer up to 1.5x higher for the same matrix from 15000 single objects (one run each, not looked into).

<a id="rg16-15-4"></a>
### RG16.15.4 — The tangent and the geometric stiffness of tier 3 by the MeshEvaluator (2026-12-11, #4055)

Done by a sub-agent in a worktree (wt_RG16.15.4, branch rg16154, venvP311).

- **Callers found**: `_TangentStiffness` and `_GeometricStiffness` of stiffening.py (on a temporary system of
  `CreateSolidFEM` with nonlinear kinematics) served `ComputeGeometricStiffeningMatrices` (dK_T/du . u_k),
  `ComputeParametricStiffeningMatrices` (the tangents K_T(u0), K_T(0) and the Newton tangent of
  `_CentrifugalStaticStates`, whose residual came from a `MainSolverStatic` on the same system) and
  `ComputeMassAndStiffnessMatrices(prestressState=...)` (the system at q0 + u0); `femMeshEvaluatorTest.py` and
  `test_femTangentStiffness.py` called them directly. Nothing else (exudyn, Examples, TestModels, docs).
- **Done**: all of them on `exudyn.FEM.nonlinear.MeshEvaluator`: the tangents by `TangentStiffness`, the residual of the
  centrifugal Newton by `InternalForces` (no MainSolverStatic, no system), the prestress tangent of
  `ComputeMassAndStiffnessMatrices` by the evaluator of the same regions; `_TangentStiffness`, `_GeometricStiffness`
  removed; `_MeshEvaluator` (stiffening.py) creates the evaluator and keeps the Hex20 warning of `CreateSolidFEM` that
  the stiffening functions had through the system; `_TangentDerivative(evaluator, u, size)` is the former central
  difference with the step 1e-3 of the mesh size on two evaluator tangents.
- **Found**: `TangentDirectionalDerivative` (step 1e-4 of the mesh size) has ten times the round-off of the step
  1e-3 in the reduced matrices: on a Hex20 blade (15639 coordinates, HCB basis) against the step 1e-1 (exact for SVK,
  smallest round-off) 7.7e-11 with 1e-3, 3.1e-9 with 1e-4 and 2.1e-9 with `TangentDirectionalDerivative`, and it
  is not faster (0.21 s against 0.16 s for two tangents). So the geometric stiffening keeps the old step; for the modal
  derivatives of RG16.17 the step of the C++ derivative may deserve a look (finding, not changed).
- **Kept the temporary system** only in `ComputeMassAndStiffnessMatrices`: the mass matrix (the evaluator has none),
  and the linear stiffness with it from one `ComputeLinearizedSystem` (unchanged results of every model that uses it).
- **C++**: `Solids::AddGeometricStiffness(nNodes, grad, S, w, K)` in SolidKernel.h, the term w (g_i . S g_j) I_3,
  used by `ElementForces` (the geometric part of the tangent) and `SolidMeshEvaluator::GeometricStiffness`, the same
  loop as before (no result changed).
- **Same results** (blade meshes, steel, HCB 8 + 1 static mode, two speeds; old against new): the mass matrix
  bit-identical, the prestress tangent 2.3e-15, the static states 6.8e-16, the parametric matrices 4.2e-11 (Hex20) and
  5.3e-15 (Tet10), the geometric stiffening matrices 1.9e-10 (Hex20) and 6.6e-10 (Tet10) relative to their largest
  entry: the round-off of the central difference, (2e-15 in the tangents)/(1e-3 strain), the same size as the
  difference of the old values to the step 1e-1.
- **Timing** (Ryzen, 32 threads, venvP311; old/new): Hex20 40 x 6 x 4 (15639 coordinates, full rule) geometric
  stiffening 16.7/1.74 s, parametric of two speeds 28.5/6.2 s, prestressState 2.20/0.98 s; Tet10 30 x 4 x 3 (11529
  coordinates) 3.9/0.66 s, 17.1/12.5 s, 0.25/0.27 s. The rest of the parametric time is the SuperLU factorization of
  the Newton steps (11.2 of 12.1 s for the Tet10 mesh, 11 factorizations) - a finding; prestressState of Tet10 is not
  faster, as the linear system of the mass matrix is still built and the evaluator setup is added.
- **Reference values**: none updated; the old code run in the same environment (venvP311, numpy 2.4.6) against
  the new: femGeometricStiffeningTest 3.1e-12 relative (tol 1e-9), ffrfSpinUpSolidTest 1.5e-9 relative, 5.8e-11
  absolute (tol 1e-8: the spin-up integrates the geometric stiffening matrices, whose round-off of the central
  difference moved at 1e-10), femParametricStiffeningTest 5e-13, femPrestressedStiffnessTest 5.7e-13 (the sparse
  eigensolver on the tangent, which moved by 2e-15), ffrfGeometricStiffeningTest 5e-14, femReducedCampbellTest 2.4e-14,
  femMeshEvaluatorTest unchanged.
- **Gates** (venvP311): build ok; regeneration clean after the commit; runTestSuite.py --parallel: 577 of 580 test
  models and all 133 mini examples successful, the three failing - solidElementHex20Test 4.2e-11,
  solidElementWedgeTest 1.1e-11, solidElementReducedIntegrationTest 2.2e-12 relative - are the dense eigenfrequencies
  "through the linear algebra of numpy" (their SerialTests entries) with linear kinematics, where the changed C++ is
  not reached: venvP311 has numpy 2.4.6, the references numpy 2.5.5; pytest the same three and nothing else;
  checkAll only the known solver.py `__all__` order. Commit 5dfc3282a on rg16154.
- **Tests**: femMeshEvaluatorTest.py compares the evaluator tangent against the Jacobian of a system of
  `CreateSolidFEM` built in the test (`SystemTangent`), the check of dK_T/du . u against the system dropped (the
  directional derivative is checked against the tangent differences there); test_femTangentStiffness.py now checks the
  evaluator tangent against the residual differences and the numerical Jacobian of a `CreateSolidFEM` system and
  `_TangentDerivative` against the closed form of linear fields.
- **Docs**: FEM.md, FEMmodes.md, the internals pages femPackage.md and solidTetrahedra.md, revisions.md.
- Refused now (as the evaluator): materials with a history and MaterialSolidUser in the three functions, which the
  system took (elastic at zero history).

<a id="rg16-15-5"></a>
### RG16.15.5 — The matrices of ComputeMassAndStiffnessMatrices as CreateSolidFEM: meanDilatation, an element in several element sets (2026-12-11, #4056)

Done by a sub-agent in a worktree (wt_RG16.15.4, branch rg16154, venvP311), after RG16.15.4.

- **What was left after RG16.15.4**: the temporary system serves only `ComputeMassAndStiffnessMatrices`, for the mass
  matrix and the linear stiffness; the tangents of a prestress come from `MeshEvaluator`.
- **meanDilatation**: has no effect with linear kinematics (`SolidKernel.h`: `dilatation = meanDilatation && !linear`),
  so the system of the linear matrices needs none; the gap was the tangent of `prestressState`, now
  `ComputeMassAndStiffnessMatrices(..., meanDilatation=False)` (new parameter, last, the name of the elements and of
  `MeshEvaluator`), passed to the evaluator. Not added to `ComputeGeometricStiffeningMatrices` and
  `ComputeParametricStiffeningMatrices` (another agent works on the latter; a question for the maintainer whether the
  stiffening of a Mooney-Rivlin rotor needs it).
- **Several element sets, found**: the temporary system added `CreateSolidFEM` once per region (`elementSet`,
  material), so an element in two sets was counted twice (the mixed Abaqus mesh with 6 Hex8 elements in a second set:
  the mass 15 percent high); `MeshEvaluator`, `CreateSolidFEM(mbs, fem)` with stored materials and `_ElementMaterials`
  give it the material of the last set. Moreover `SetMaterial` of the whole mesh clears the sets, so
  `{'set': A, None: B}` stored B alone while the system took A on the set plus B everywhere.
- **Done**: `ComputeMassAndStiffnessMatrices` stores the materials (as before) and builds one `CreateSolidFEM(mbs,
  self)` of the stored materials, the matrices are exactly those of the full model of `CreateSolidFEM` without a
  material; the prestress tangent by `MeshEvaluator(self)` of the same stored materials. `_TemporarySolidSystem`
  removed (its last caller). An element of no set is now refused (`_ElementMaterials`), as in `CreateSolidFEM`; before,
  it was left out of the matrices (zero rows of its own nodes).
- **Test** (femMeshEvaluatorTest.py, section 2): the mixed mesh with 6 Hex8 elements also in a set of a softer
  material: K against `MeshEvaluator(fem, same dict).TangentStiffness(0)` 2.0e-16 and 1e-2 away from the matrices
  without the set, the mass equal to that without the set (0); a Hex8 block of `MaterialSolidMooneyRivlin`, the tangent
  of `prestressState` with and without `meanDilatation` against the Jacobian of a `CreateSolidFEM` system with the same
  option 0 (bit-identical), and the two differing. Result unchanged.
- **Reference values**: femModelSetsTest.py 3.461471624709381 -> 3.461471624709876 (1.4e-13; the two materials now in
  one ObjectSolidFEM with elementMaterials instead of two objects, the sums in another order; the old code gives the old
  value in the same environment).
- **Gates** (venvP311): build ok; regeneration clean after the commit; runTestSuite.py --parallel as in RG16.15.4
  (577 of 580, the three numpy-dependent solidElement models; 133 mini examples ok); pytest of the FEM and solid tests
  the same three; checkAll the known solver.py order. Commit 7380dada0 on rg16154.
- **Docs**: the docstring of `ComputeMassAndStiffnessMatrices` (material, meanDilatation), FEM.md, femPackage.md,
  revisions.md.
- Merged with the first part of RG16.16.19, which fitted the static offset from the internal forces of the
  temporary system: these come from MeshEvaluator.InternalForces now.

<a id="rg6-cleanup"></a>
### RG6 closed — the cleanup review of the group (2026-12-11)

Done by a sub-agent in a worktree:
- The steps RG6.36 to RG6.46 read once more: the solution viewer and the stored view (SetState, the window geometry),
  drawSimplified, the icon bar, the double click and selectionDoubleClick, contact.color.curves and the cable contacts,
  EnableView/DisableView, the near plane of a raytraced camera, SetModelView and ShowImage without a window, the
  secondary rays of the raytracer; with GUI.md, the key and mouse bindings, the settings descriptions and the tests.
  Changed, no reference value moved:
  - MainRenderer: the update of the graphics data without a window (the visualization states of all systems,
    UpdateGraphicsDataNow, UpdateGraphicsData) was written out five times - RedrawAndGetImage with the raytracer,
    GetGraphicsData, ZoomAll, ZoomToItem and the copy SetModelView got with #4022 - and the scene size after it three
    times; now `UpdateGraphicsDataWithoutWindow` and `ComputeSceneSizeWithoutWindow(viewID)`, private.
  - The double click of the render window (#3804) and that of the scopes had the 0.4 s and the 5 pixels each:
    `GlfwRenderer::IsDoubleClick` with `doubleClickTime` and `doubleClickDistance`.
  - Leftovers removed in the code the steps touched: the commented-out debug lines of MouseSelect, of SetModelView and
    ZoomAll, the commented-out force drawing of ObjectContactCircleCable2D ("test and adapt") and three commented lines
    of ObjectContactFrictionCircleCable2D; in ComputePixelColor the comment of reflRefrOffset ("original: 0.002f ...
    should be proportional to maxSceneSize?") says what it is beside secondaryRayOffset, `// OLD` and a commented
    assignment of alphaUsed gone.
  - Texts: the help of the left mouse button (help H, mouseBindings.md) names selectionDoubleClick, as GUI.md and the
    settings do since #3812; the issue numbers out of the descriptions of contour and loads.drawWithUserFunction and of
    two key bindings (CODING_STYLE.md, references in comments); "Function to adjusts" of SetModelView;
    internals/raytracer.md where a secondary ray starts (secondaryRayOffset, #4026) and raytracerTransparentPlaneTest
    among its tests.
- Checked and kept: GUI.md, GUI_MANUAL_CHECK.md, the tooltips and IconBarState after the icon bar of #3797 (nothing of
  lastView, lastDisplay, lastContour left); drawNodesAsPoint only as the deprecated member; the workaround of
  rosInterface.py (#3908) gone; the docs of SetModelView, ZoomAll and ShowImage agree with the code; no design note
  of the group.
- Raised (proposed, see the report): the commented-out code of GlfwClient.cpp (about 100 lines, mostly
  `verboseRenderer` prints) and rendererPythonInterface.cpp; the unused arguments mouseX, mouseY of
  GlfwRenderer::MouseSelect; the issue numbers in the docstrings of the Python library (about 450, 34 in graphics.py,
  29 in misc/GUI.py), best with a check in checkAll.py.
- Gates (venvP313): build; regenerate clean after the commit; suite --parallel 581 and 133 pass, the raytracer
  results unchanged (raytracerNOGLFWtest 0.28118192946363, raytracerTransparentPlaneTest 0.17, raytracerBackFaceTest
  0.7); pytest; checkAll (the known solver.py order).
- Raised: #4064, #4065, #4066 (RG1.9.14-16).

<a id="rg15-7-29"></a>
### RG15.7.29 — The solid mesh functions in exudyn.cFEM (2026-12-11, #4060)

Done by a sub-agent in a worktree: the seven solid mesh functions of `exudyn.cUtilities` (new in 1.15) moved into a
new compiled submodule `exudyn.cFEM`, without deprecation aliases, with the `Solid` prefix dropped, as the module
says it: `MeshNodalOutputs`, `MeshJacobians`, `ShapeFunctions`, `FaceShapeFunctions`, `LocalPosition`,
`FaceClosestPoint` and the class `MeshEvaluator` (before `SolidMeshNodalOutputs`, `SolidMeshJacobians`,
`SolidShapeFunctions`, `SolidFaceShapeFunctions`, `SolidLocalPosition`, `SolidFaceClosestPoint`,
`SolidMeshEvaluator`).

- `definitions/pybindCFEM.py` declares the module as `pybindCUtilities.py` does its own: `pb` the page, `module` the
  functions, bound into the compiled submodule `exudyn._cFEM`, `python/exudyn/cFEM.py` takes them,
  `python/exudyn/cFEM.pyi` generated. `cSubmodules` of `pybindTypes.py` lists it; the new `cSubmodulePages` makes it a
  page of its own, `docs/generated/cInterface/cFEM.md` (label `sec-exudyn-cfem`), after the page of the module
  functions, where cMath and cUtilities stay sections (pybindEmitter.py inserts the page after `Exudyn`). Sections as in
  cUtilities: the introduction, the functions, the class `MeshEvaluator` (`sec-cfem-meshevaluator`).
- cUtilities keeps `Distance` after its classes; its heading "Functions of shapes and meshes" became "Functions of the
  convex shapes" (`sec-cutilities-convexshapefunctions`; the old label was cited only by the generated page).
- The C++ stays where it is, for the merge with the parallel ObjectSolidFEM work: `PySolidMeshOutputs.h`,
  `PySolidShapeFunctions.h`, `PySolidMeshEvaluator.h` keep the namespace `PyCUtilities` (which holds the array helpers
  `ToArray`, `MeshArrays`, `ParallelTasks` they share) and their C++ names; only the header comments, the error
  prefixes (`MeshJacobians: ...`, `MeshEvaluator.InternalForces: ...`), the `__repr__` (`MeshEvaluator(Hex8, ...)`) and
  the refused constructor (`exudyn.cFEM.MeshEvaluator() needs ...`) name the Python names.
- The stubs of the submodules import `Any` and `OutputVariableType` where they use them (createStubFiles.py); the old
  cUtilities.pyi used both without an import.
- Callers: `exudyn.FEM` (CMS.py, legacy.py, mesh.py, nonlinear.py - there `from exudyn import cFEM` and
  `cFEM.MeshEvaluator`, as the Python class has the same name), four test models, the manual (FEM.md, FEMmodes.md,
  revisions.md: the 1.15 entries name `exudyn.cFEM`, and one entry introduces the module), the internals and design
  notes, the comments of runTestSuiteRefSol.py. test_cMath.py checks cFEM against its `__all__` and its stub, as cMath
  and cUtilities.
- Gates (venvP314): build ok; runTestSuite.py --parallel: ALL 581 TestModel and 133 mini example tests successful, no
  reference value changed; pytest in python/testing: one failure in the full run, test_testModel[solidElementWedgeTest.py], which passes alone (runTestSuite passed it too; not touched by this step); checkAll: only the known solver.py `__all__`
  order; regeneration clean after the commit (4cbb94dee on branch rg15729).
- Merged into v2-dev (venvExuP313): build, regeneration clean, suite --parallel 581 and 133 pass, checkAll.
- Findings: the closed issues of 1.15 name cUtilities.Solid* in their releaseNotes (CHANGELOG); setup.py ships only
  __init__.pyi and symbolic.pyi, not cMath.pyi, cUtilities.pyi, cFEM.pyi; the planned SolidMeshSurface of
  FEMredesign.md would belong to cFEM.

<a id="rg1-9-14"></a>
### RG1.9.14 — The commented-out code of the renderer removed (2026-12-11, #4064)

Done by a sub-agent in a worktree:
- Removed about 320 lines of commented-out code and the blank lines around it: GlfwClient.cpp 210 (3716 -> 3506 lines), GlfwClientExtended.cpp 74,
  rendererPythonInterface.cpp 34. Among them: the old OpenGL view keys (glMatrixMode/glRotated/glGetFloatv before
  each newModelView.SetRotation, 14 blocks), the `if (verboseRenderer) std::cout` traces and `rendererOut` prints of
  MouseSelectOpenGL and the callbacks, the commented semaphore graphicsUpdateAtomicFlag (callbacks and the three
  Python queues), static members and includes no longer used (window, subWindow, state, data, firstRun, gl.h, glu.h,
  the GLFW_INCLUDE defines, the MULTISAMPLING_TEXTURE block), the light 1 of the old fixed light settings, the
  itemTypeName/itemName lines of PySetRendererSelectionDict, the `RendererIsSingleThreadedOrNotRunning` immediate
  queue processing, the old signature of PyQueueKeyPressed, two trailing remnants in key_callback.
- Kept as one sentence where the commented line documented a reason: the output of the renderer thread goes through
  PrintDelayed/ShowMessage (pout not thread safe, std::cout not in Spyder); SetViewOnMouseCursor shows a message, not
  an exception, in the renderer thread; SetVisualizationIsRunning is set by the renderer thread through its backlink;
  the windows are destroyed in the renderer thread (FinishRunLoop); openGL.materialAmbientAndDiffuse is not applied
  as each glColor overrides it; the font lists get no color, which comes with the text. Explaining comments and the
  prose about glBitmap left as they were.
- No change of behaviour: only comment lines and blank lines removed, two trailing comments shortened.
- Gates (venvP312): build without new warnings; regenerate clean; suite --parallel 581 and 133 pass, all results
  identical (raytracerNOGLFWtest 0.28118192946363, raytracerBackFaceTest 0.7, raytracerTransparentPlaneTest 0.17);
  pytest; checkAll.

<a id="rg1-9-15"></a>
### RG1.9.15 — GlfwRenderer::MouseSelect selects at its arguments (2026-12-11, #4065)

Done by a sub-agent in a worktree:
- MouseSelect(viewID, mouseX, mouseY, itemID) has two callers, both in GlfwRenderer::mouse_button_callback (the
  double click of the left button, the click of the right button); both copied state->mouseCoordinates into
  stateMachine.selectionMouseCoordinates and passed its components, and MouseSelect read the copy instead of its
  arguments. It is not exposed to Python (SC.renderer has no selection function).
- MouseSelect passes mouseX, mouseY to MouseSelectOpenGL; the callers pass state->mouseCoordinates directly; the member
  RenderStateMachine::selectionMouseCoordinates, written only to be read there, is removed (GlfwClientBase.h). The
  comments of MouseSelect say what it selects (the pixel from the top left, as state->mouseCoordinates).
- The same values reach the selection as before: no change of behaviour. The selection renders in GL_SELECT mode
  with the window's context; there is no path without a window, so no test model; the build and the suite cover the
  rest. The double click and right click were not tried by hand (no window in the sub-agent).
- Gates (venvP312): build; regenerate clean; suite --parallel 581 and 133 pass, raytracerNOGLFWtest
  0.28118192946363, raytracerBackFaceTest 0.7, raytracerTransparentPlaneTest 0.17 unchanged; pytest; checkAll.
- Findings: GlfwClientExtended.cpp includes Utilities/SlimArray.h twice; "(don't know why!)" comments at the rethrows of PyProcessRendererKeyQueue.

<a id="rg1-9-17"></a>
### RG1.9.17 — Python warnings: the event key out of the header, short messages, keys that name the condition (2026-12-11, #4067)

Done by a sub-agent in a worktree: `PyWarning` (src/Main/Stdoutput.cpp) prints
`Python WARNING [file '...', line N]:` and the message; the event name is only in the note after the last printed
warning of a class ("(further '<event>' warnings are only counted, see exudyn.diagnostics.warnings)") and in
`exudyn.diagnostics.warnings`. diagnosticsWarningsTest.py checks the printed text (no key in the header, the key in the
note). The 134 `diagnostics.Warn` calls of python/exudyn were reviewed: 13 messages of three to seven lines (the
longest 740 characters, FEM.defaultComputationMode) became one or two printed lines, the explanation being already in
the docstrings (computationMode of ComputeHurtyCraigBamptonModes, ComputeGeometricStiffeningMatrices, CreateSolidFEM,
ComputeFreeFreeDampingRatios, ComputeLinearizedSystem/Motion, ComputeODE2Eigenvalues). Of about 75 keys, 41 did not
name the condition and were renamed, e.g. FEM.defaultComputationMode -> FEM.interfacesDefaultRBE2,
FEM.geometricStiffeningBasis -> FEM.basisLacksCentrifugalStretch, FEM.singularValues ->
FEM.interfaceConstraintsDependent, FEM.freeFreeDampingRange -> FEM.measuredModesBeyondAccurateRange, graphics.nTiles
-> graphics.nTilesTooSmall, GUI.windowGeometry -> GUI.windowGeometryFailed; four keys that covered two conditions were
split (utilities.solutionFile -> solutionFileInconsistent, solutionEmpty, rowIncrementTooLarge;
interactive.solutionViewer -> solutionEmpty, rowIncrementTooLarge; robotics.polynomialFit -> polynomialFitInaccurate,
rollNotConvex; solver.notSteadyMotion keeps the steady motion, initialConstraintsViolated the constraints). The keys of
the C++ core already name their condition and were kept. Tests that look up keys (hurtyCraigBamptonModesTest,
freeFreeDampingTest, libraryErrorsTest) and python/testing/diagnosticsBaseline.json follow; docs: solver.md,
FEMmodes.md, docs/dev/internals/diagnostics.md, revisions.md. No result changed (runTestSuite --parallel: 581 test
models and 133 mini examples successful).

Merged into v2-dev with RG16.16.19 part 2 and the cFEM module (conflicts only in generated files, regenerated); venvExuP313: build, regeneration a no-op, suite --parallel 582 and 133 pass, pytest exit 0, checkAll the known solver.py order and the new check OK.

<a id="rg1-9-16"></a>
### RG1.9.16 — No issue numbers in the docstrings of the Python library, and a check in checkAll.py (2026-12-11, #4066)

Done by a sub-agent in a worktree: 435 issue numbers in docstrings of python/exudyn (103 in symbolics/systemModel.py,
the private helpers included, as a docstring is no code comment) and 43 in descriptions of definitions/ that reach the
reference pages, the stubs or itemInterface.py were removed; 403 of the docstring ones were a parenthesis of numbers
only, removed by a script on the docstring lines (ast ranges), keeping the line breaks (a parenthesis at the start of a
line gives its punctuation to the line before); 25 that carried meaning were rephrased (e.g. GUI.py: "the toggle of
#1354" -> "the toggle by a double click", CMS.py: "files written before #2471" -> "files of older versions"). The
descriptions of C++-only functions and parameters in definitions/ (about 300, which become C++ comments) and the code
comments keep their numbers. tools/checkAll.py fails on an issue number in a docstring of python/exudyn (ast, also the
generated itemInterface.py) and in docs/generated/items, structures and cInterface outside code blocks - the pages of
the definitions descriptions; a code comment of an example in a page (Symbolic.md, from the notebook symbolic.ipynb)
may cite an issue. CODING_STYLE.md names the check. No test result changes.

<a id="rg1-9-19"></a>
### RG1.9.19 — The release notes of closed 1.15 issues name exudyn.cFEM (2026-12-11, #4074)

- Done in the main session through the tracker (`exudev issue modify --force`, the issues unreleased): the releaseNotes of
  #3939, #3975, #3989, #3990, #3996 and #4052 and the title of #3939 name `exudyn.cFEM.MeshNodalOutputs`, `ShapeFunctions`,
  `LocalPosition`, `FaceShapeFunctions`, `FaceClosestPoint`, `MeshJacobians` and `MeshEvaluator` instead of
  `exudyn.cUtilities.Solid*`; CHANGELOG.md regenerated, no `cUtilities.Solid` left in it. #3955, #4028, #4057 and #4060
  name the C++ file SolidShapeFunctions.h or the move itself and stay.

<a id="rg1-9-18"></a>
### RG1.9.18 — The stubs cMath.pyi, cUtilities.pyi and cFEM.pyi in the wheel (2026-12-11, #4069)

**Log.** Done by a sub-agent in a worktree: `setup.py` shipped `__init__.pyi`, `symbolic.pyi` and `py.typed` as package
data, by name; the stubs of the compiled submodules, which `createStubFiles.py` writes for every entry of
`cSubmodules` (cMath, cUtilities, cFEM), stayed out of the wheel. The package data is now `'*.pyi'` and `py.typed`, so
a submodule added to `cSubmodules` ships its stub without a change of setup.py. `py.typed` was shipped already; there
are no other `.pyi` in the package (none in the subpackages). The wheel of the build (cp311) holds the six files
`__init__.pyi`, `cFEM.pyi`, `cMath.pyi`, `cUtilities.pyi`, `py.typed`, `symbolic.pyi` (listed with zipfile), and the
install in venvP311 has them. One line in revisions.md.

<a id="rg15-11-7"></a>
### RG15.11.7 — ObjectSolidFEM checks its triangle mesh also without a temperature node (2026-12-11, #4070)

**Log.** Done by a sub-agent in a worktree: in `MainObjectSolidFEM::CheckPreAssembleConsistency`
(`src/System/checkPreAssembleConsistenciesObjects.cpp`, hand-written) the call of `CheckTriangleMesh` stood after the
block of the heat equation, which returns true without a `temperatureNodeNumber` - so `triangleMesh` and `faceColors`
were checked only with the heat equation. The call moved before that block. All test models, mini examples and the
seven examples and performance models with an `ObjectSolidFEM` (contactFlexibleHalfPipe, ballOnRubberMat,
flexBodyDemoPlasticCantilever, flexBodyDemoTiedBodies, solidFEMCantilever, solidFEMPlasticClip, perfSolidFEM, run to
their first `Assemble`) pass the now active check: no model had a wrong surface. `femMeshDrawingTest.py` refuses a
row with an invalid node number and `faceColors` of the wrong size on an `ObjectSolidFEM` of `CreateSolidFEM` without
the heat equation, the messages naming the object and the parameter; result unchanged (883).

<a id="rg16-16-20"></a>
### RG16.16.20 — ObjectFFRFreducedOrder refuses geometric and parametric stiffening together (2026-12-11, #4071)

**Log.** Done by a sub-agent in a worktree: `MainObjectFFRFreducedOrder::CheckPreAssembleConsistency` refuses
`geometricStiffnessMatrices` together with `parametricStiffnessMatrices`, after the size check of the geometric ones:
"geometricStiffnessMatrices and parametricStiffnessMatrices must not be given together: both contain the stiffening
of the spin, which would be added twice; the parametric stiffening replaces the geometric one". The description of
the parametric stiffening says that `Assemble` refuses the combination (one sentence, instead of "is not used
together with it"). `ffrfParametricStiffeningRotorTest.py` sets zero geometric matrices of 6 m x m on the rotor with
the parametric stiffening and checks that `Assemble` refuses it with both names in the message; result unchanged.

<a id="rg15-11-8"></a>
### RG15.11.8 — ObjectSolidFEM refuses activeElement (2026-12-11, #4072)

**Log.** Done by a sub-agent in a worktree: `ObjectSolidFEM` has no parameter `activeElement` - `ObjectSolidFEM(...,
activeElement=False)` is a TypeError of itemInterface already. Where it was silently ignored is `CreateSolidFEM`,
which takes `activeElement` for its `ObjectSolidElement` and dropped it for the `ObjectSolidFEM` (a mesh of one type,
any type since RG15.11.1, and the tetrahedra of a mesh of several types). So the refusal is in `CreateSolidFEM`
(Python, `ValueError` as its other refusals), not at `Assemble`: `activeElement=False` is refused when an
`ObjectSolidFEM` is created; a mesh of several types without tetrahedra still gives inactive `ObjectSolidElement`.
The docstring of `CreateSolidFEM` and the description of `ObjectSolidFEM` (one sentence in the paragraph of
CreateSolidFEM) say so. No model or example passes `activeElement=False` to `CreateSolidFEM`.
`femSolidElementTypesTest.py` checks the refusal for the mixed Tet4/Hex8 mesh and for the Hex8 mesh of one type, and
the inactive elements of the Hex8/Wedge6/Pyramid5 bar; result unchanged.
Found on the way: a dictionary for `mbs.AddObject` with a key the item does not have (`{'objectType': 'SolidFEM', ...,
'activeElement': False}`, also `'fooBar'` on a MassPoint) is accepted silently.

<a id="rg16-16-21"></a>
### RG16.16.21 — ObjectFFRFreducedOrderInterface saves and loads the stiffening (2026-12-11, #4073)

**Log.** Done by a sub-agent in a worktree: `GetDictionary` of `ObjectFFRFreducedOrderInterface` (FEM/CMS.py) adds
`geometricStiffening` and `parametricStiffening` (the dicts of FEMmodel, empty for an interface without them), and
`SetWithDictionary` reads them, empty for a file without them; NPZ stores them as objects, unpacked with `.item()` as
`postProcessingModes`; PKL and HDF5 (nested dicts of SaveDictToHDF5) need nothing more. `femParametricStiffeningTest.py`
saves the interface of the blade with both stiffenings to NPZ, PKL and HDF5 (if h5py is installed), loads each, and
compares the stiffening parameters of the ObjectFFRFreducedOrder of the loaded and of the saved interface
(geometricStiffnessMatrices; the parametric matrices, offsets, reference speed and axis): equal bit by bit; a
dictionary without the two keys loads with empty stiffening. Result unchanged, the model takes 6.5 s as before
(it is in SlowTests).

Merged into v2-dev (venvExuP313) with the five steps above: build, regeneration a no-op, suite --parallel 584 and 133 pass, pytest exit 0, checkAll. Finding of the agent, confirmed: mbs.AddObject accepts a dict with a key the item does not have, e.g. fooBar on a MassPoint, silently (#4077).

<a id="rg16-17-1"></a>
### RG16.17.1 — Tier 4 of FEMredesign.md revised: enriched basis, ECSW of the whole force, SVK tensors as reference, the interface markers (2026-12-12, #4020)

Done by a sub-agent in a worktree: section 6 of `docs/dev/design/FEMredesign.md` rewritten on numerical experiments
with the installed `MeshEvaluator` (venvP314, read-only; scripts and outputs in
`C:\DATA\cpp\ClaudeTemp_nosync\wt_RG16.17.1_out`, not in the repository). No code changed; checkAll passes (the known
`__all__` order of solver.py); build and suite not needed.

- **Experiment**: TET10 cantilever 1 x 0.1 x 0.1, 20 x 2 x 2 (480 elements, 3075 coordinates), SVK, tip load with a
  linear deflection of 0.40 (nonlinear 0.349, shortening 0.076); the full model by Newton on `InternalForces` /
  `TangentStiffness`; training on 5 load cases x 10 load steps (50 snapshots), validation on 6 cases (y at 0.1 to 1 on a training path, and 30 degrees and y with an axial load outside it); the error
  of the tip displacement, maximum over the validation.
- **Basis**: 6 clamped eigenmodes 0.83; with 10 modal derivatives of modes 1-4 (m = 16) 5.5e-3; with 5 nonlinear
  snapshots (m = 11) 2.1e-3; both (m = 21) 3.1e-4 - all with the full projected force (Galerkin).
- **Found: P8 fails.** ECSW of the nonlinear remainder on top of the exact K_r q needs few elements (22 of 480 at
  tolerance 1e-3) but fails on validation (errors 0.2 to 3, an indefinite reduced tangent); training the whole force and
  adding the exact linear part back fails the same way. ECSW of the whole element force: m = 21, 92 elements at 1e-3,
  error 5.4e-4 (Galerkin 3.1e-4); 124 elements at 1e-4, 2.7e-4. With the m^2 entries of the linear reduced stiffness as
  further training rows the linear eigenfrequencies converge with the tolerance (1.1e-3 at 1e-4 against 2.1e-2
  without), 97 / 151 elements at 1e-3 / 1e-4, errors 6.6e-4 / 2.6e-4. Proposed as P19 (revises P8):
  `stiffnessMatrixReduced` zero on a body with the hyper-reduced force.
- **Streamed NNLS** (the elements in 5 random blocks, only the active set kept, the target of the whole mesh): 90
  elements against 92 to the same residual - the way to bound the memory of G (P20).
- **DEIM** (POD of the nonlinear nodal force, greedy indices, the elements around the sampled nodes): 40 to 63 elements,
  validation errors 0.1 to 10, tangent asymmetry 1e-2: ECSW chosen.
- **SVK tensors** from m(m+3)/2 directional derivatives (`TangentDirectionalDerivative(0, psi_k)` and
  `(psi_k, psi_l)`), projected: m = 16 in 2.6 s, the force equal to the Galerkin force to 1e-9.
- **Cost** (32 threads): TET10 10080 / 101400 elements (47385 / 439587 coordinates): internal force 0.025 / 0.074 s,
  tangent 0.037 / 0.19 s; the tensors for m = 10 / 20 / 40: 4 / 17 / 74 s and 27 / 116 / 620 s; G of 100 snapshots for
  all elements 81 / 161 / 323 MB and 0.8 / 1.6 / 3.2 GB, computed in 0.1-0.2 s and 0.8-1.8 s;
  `ProjectedElementForces` 1-2 us per element and snapshot on one thread. Memory, not time, limits the training.
- **Mesh independence**: the same on 40 x 4 x 4 (3840 elements, 19683 coordinates, whole force without the linear
  rows): 93 / 127 elements at 1e-3 / 1e-4 (92 / 124 on 480 elements), errors 2.8e-4 / 3.2e-4 against Galerkin 3.0e-4,
  streamed 90; the sample depends on basis and tolerance, not on the mesh. Lean training (snapshots of the reduced
  Galerkin solve, no full nonlinear solve; 480 elements, with the linear rows): 99 elements, 5.6e-4 at 1e-3 against 97,
  6.6e-4.
- **Interface markers**: the markers keep their types and act on the constant rows of the enriched basis; modal
  derivatives with clamped interfaces have zero interface rows (linear interface motion, the spurious strain of 4.3),
  snapshot columns add the second-order rigid motion; BestFit gives the rotation exactly, Alternative picks up
  1/2 W^-1 (J theta) x theta (about 0.02 rad at 0.2 rad of bending and torsion together on a round interface); BestFit
  proposed as the default with `hyperReduction=True` (P22).
- **Done**: section 6 replaced (the recommended way in four points, the method families with DEIM, 6.2 measurements,
  6.3 cost table, N1-N6 and the tests of RG16.17.2-5); 4.2 cost corrected (the old 2.5e12 operations per
  integration point replaced by the measured m(m+3)/2 directional derivatives); the tier-4 row of section 0, the work
  packages and sub-steps of section 7; P8 marked, the open questions P19-P23 in section 8; four references added in
  section 9 (Chaturantabut-Sorensen, Weeger-Wever-Simeon, Rutzmoser-Rixen 2017, Lawson-Hanson; marked * as not
  checked on a fetched page).
- **New public names proposed** (none built): `MeshEvaluator.ProjectedElementForces(Psi, Q, elementNumbers=None)`;
  `FEMmodel.TrainECSW(material=None, snapshotCoordinates, tolerance=1e-3, linearStiffness=True, memoryLimit=2**28)`
  storing `fem.hyperReduction`; `FEMmodel.ComputeReducedSVKTensors(material=None)`; `hyperReduction=True` of
  `CreateFFRFReducedOrderObject`; `ComputeModalDerivatives(material=None, ...)` and
  `ComputeNonlinearSnapshots(material=None, ...)` gained `material`. `ObjectReducedSolidForces` without
  `subtractLinearPart`.
- Open for the maintainer: P19-P23 of section 8.

<a id="rg16-16-23"></a>
### RG16.16.23 — The rotor examples on the Ansys meshes and data of Holzinger et al. (2026-12-12, #4078)

**Log.** Done by a sub-agent in a worktree:
ffrfRotorWithDisks.py and ffrfBladedRotor.py read the Ansys text meshes of the paper with
`ReadNodalCoordinatesFromAnsys`/`ReadElementsFromAnsys` and use the bearings, unbalances, sensors, reference speeds and
mode numbers of the paper's scripts; the comparison is with the results of the paper's scripts and Ansys data, computed
with the dev Exudyn on the original files (`wt_RG16.16.23_out/paper/rerunPaper.py`; a fix there: `Rotor1FFR` adds the
unbalance to the fem it receives, so the scripts' speed loop accumulated it - deep copy per speed).
- Meshes: the two-disk (ASME) mesh in `python/TestModels/testData/ansys/asmeTwoDiskRotor{Nodes,Elements}.txt`
  (58,630 B + 43,262 B), the thick-disk and bladed meshes in `CommonData_git/data/Exudyn/FEM/rotors/`
  (`midSpanRotor` 75,696 + 55,361 B, `threeBladedRotor` 81,100 + 73,979 B; not committed there). Without CommonData the
  examples fall back to the built `CreateRotorMesh` contour with the same geometry (runTestExamples skips only for
  humanRobotInteraction; a fallback keeps the examples in the suite); checked by running all three cases without data.
- Exudyn's Hex8 lock in bending in the thick-disk and bladed meshes (148.6 Hz against 136.6 Hz; the blades, one element
  thick, 107 Hz against 18 Hz); both are converted to Hex20 (`ConvertToQuadraticElements`) and then match Ansys. The
  two-disk mesh stays Hex8.
- Material: two disks - the paper's E already gives the Ansys bending mode (866.9 against 866.93 Hz); E scaled by
  1.0007 to it, not by 1.038 (that matches torsion, 1841.7 Hz, but puts bending 1.9 percent high); said in the model.
  Bladed - blade E fitted to the Ansys first free-free mode 18.05 Hz (factor 1.1213, the hub keeps its E).
- Mass and length from the meshes: two disks 0.10767 kg aluminium (= Ansys), thick disk 22.744 kg, bladed 0.622 kg.
- New test `python/TestModels/fem/ansysTextMeshRotorTest.py` (0.21-0.32 s): reads the ASME mesh, checks size, bounding
  box, the mass of the disks and the first bending and torsion modes.
- The examples start the renderer right after the first model and run with verboseMode=1; raytraced start and end
  images of all four models (two disks reduced and full, thick disk, bladed) looked at, geometry correct (a load arrow
  in the full mesh switched off).

Comparison (steady deflection maximum = critical speed; transients: maximum and largest difference to Ansys):

| quantity | Ansys | scripts (dev Exudyn) | proposed (ours) | conventional / full (ours) |
|---|---|---|---|---|
| two disks f free-free (Hz) | 866.9, 1841.7, 2312.0, 4127.4 | - | 866.9, 1807.7, 2318.6, 4173.2 | - |
| two disks crit. speed | 937 Hz, 6.10e-5 m | 937 Hz, 6.03e-5 (1FFR 900 Hz) | 940 Hz | conv. 900 Hz; full 935 Hz, 5.79e-5 |
| two disks 900 Hz left bearing | 9.86e-5 | 9.81e-5 (diff 7.3e-6); 1FFR 1.175e-4 | 9.47e-5 (diff 4.3e-6) | conv. 1.178e-4 (diff 7.6e-5) |
| two disks 500 Hz left bearing | 3.836e-5 | 3.835e-5 (diff 1.3e-7) | 3.82e-5 (diff 3.2e-7) | - |
| thick disk f free-free (Hz) | 136.6, 618.0, 659.3, 1508.1, 1672.1 | - | 137.2, 618.4, 656.3, 1524.5, 1662.9 (Hex20) | Hex8: 148.6 |
| thick disk crit. speeds | 416 Hz 1.39e-3, 420 Hz 1.89e-3 (only) | 38 Hz 5.84e-4; 420 Hz 1.71e-3 | 38 Hz 5.61e-4; 425 Hz 3.34e-3 | full 38 Hz 5.85e-4, 415 Hz 1.82e-3; conv. diverges from 300 Hz (scripts 1FFR from 380 Hz) |
| thick disk 166.7 Hz left / middle | 4.04e-5 / 3.53e-4 | 3.96e-5 / 3.53e-4 (diff 2.3e-6 / 3.7e-5) | 3.96e-5 / 3.51e-4 (diff 2.8e-6 / 2.0e-5) | conv. 4.77e-5 / 4.15e-4 (scripts 4.80e-5 / 4.13e-4) |
| thick disk 30 Hz left / middle | 3.58e-5 / 1.99e-4 | 3.54e-5 / 1.96e-4 | 3.44e-5 / 1.87e-4 | conv. 3.55e-5 |
| bladed f free-free (Hz) | 18.05, 26.58, 109.96, 112.66, 194.47 | - | 18.0, 26.6, 110.1, 112.3, 192.4 | Hex8: 107 |
| bladed crit. speeds | 9.6 Hz 3.47e-4; 24.0 Hz 2.39e-3 | 9.6 Hz 3.41e-4; 24.0 Hz 2.41e-3 | 9.6 Hz 3.52e-4; 23.5 Hz 2.38e-3 | conv. 9.6 / 19 Hz, diverges at 26 Hz (scripts 1FFR the same) |
| bladed 5 Hz hub / tip | 3.31e-5 / 1.256e-4 | 3.49e-5 / 1.249e-4 | 3.43e-5 / 1.248e-4 | - |
| bladed 20 Hz hub / tip | 1.178e-3 / 2.373e-3 | 1.159e-3 / 2.354e-3 (diff 3.6e-5 / 6.5e-5) | 1.248e-3 / 2.361e-3 (diff 9.9e-5 / 3.1e-4) | conv. 1.774e-3 / 1.080e-3 (scripts 1.829e-3 / 1.147e-3) |

Bladed with 20 modes (6 static + 14 eigen, the scripts' HCB) against nEigenModes = 20 (26 modes; argument
`eigenModes20`): hub at 20 Hz 1.2476e-3 / 1.2481e-3, tip 2.3612e-3 / 2.3589e-3 (within 0.1 percent); the scripts' HCB
with 14 / 20 eigenmodes 1.1586e-3 / 1.1591e-3 and 2.3536e-3 / 2.3513e-3.

Mode signs (for RG16.16.23.1, #4079): with the fixed ARPACK start vector of the dev Exudyn the scripts are reproducible
(three runs identical). Flipping the signs of the body's modes at random, as a random start vector does, moves the
results: two disks at 900 Hz down to -1.1 percent; thick disk middle -1.8, left bearing +4.4 to +5.0 percent
(difference to Ansys 6.3-9.7e-6 instead of 2.3e-6); bladed at 20 Hz hub +1.4 to +3.1, tip +4.1 to +5.7 percent. The
sign presumably enters through the parametric stiffening matrices, built from the modes (a linear reduction alone is
invariant to it; not traced further); a fixed sign (#4079) makes the reduced body reproducible.

Findings: `ffrfRotorTwoDisksTest.py` appears twice in `SerialTests()` of runTestSuiteRefSol.py (duplicate key); the
ASME disks in the mesh sit at z 0.072-0.076 and -0.064 to -0.060, not centred on the paper's positions; the Ansys
shafts are polygonal; the proposed approach overestimates the second resonance of the thick disk (425 Hz, 2.5 times the
reference speed of the secant) by 1.8 against the full mesh.

Merged into v2-dev with RG15.11.3 (gates above). The numbers were computed before the fixed mode signs of RG16.16.23.1 (merged before); the duplicate key of SerialTests removed at the merge (it was added by the main session in RG4.80, the entry existed). Open for the maintainer: the E factor of the two-disk rotor (1.0007 to the bending mode instead of 1.038 to torsion), the blade material of the Ansys model (E factor 1.1213 to its first mode), and that random mode signs moved the paper scripts' results by up to 5.7 percent, which a reduced body with stiffening should not do (#4083).

<a id="rg16-16-23-1"></a>
### RG16.16.23.1 — ComputeEigenmodes returns the modes with a deterministic sign (2026-12-12, #4079)

**Log.** The sign of an eigenvector came from the eigensolver (LAPACK eigh dense, ARPACK sparse from a fixed start
vector), so it could differ between the dense and the sparse solver, the backends, versions and platforms; reduced data
computed in another basis than the body (the K_omega of the rotor paper of Holzinger et al.) then moved by 1-2 percent.
`_SmallestEigenvalues` of FEM/linearAlgebra.py, through which ComputeEigenmodes, ComputeEigenmodesWithBoundaryNodes,
the eigenmodes of ComputeHurtyCraigBamptonModes and the tied eigenmodes go, now turns each mode by `_ModeSigns`: the
first entry (in coordinate order) of at least half the largest magnitude is positive - the first and not the largest,
so that two entries of equal magnitude (antisymmetric modes of symmetric meshes) do not decide by round-off. Not fixed:
the orientation of the modes of a repeated eigenvalue within their space (the bending pairs of a round rotor), and the
modes of mbs.ComputeODE2Eigenvalues (exudyn.analysis), which are not used to build reduced bodies.
femModalToolsTest.py checks that the dense and the sparse modes are equal with their sign and the convention itself
(with the old code the convention check fails). Changed reference values: ffrfRotorTwoDisksTest 1.2e-13 (round-off),
femModalToolsTest 7.8e-10 (the damping of the clamped reduced body by ComputeLinearizedMotion, whose joint constrains
coordinates the modes fix already, ill-conditioned; 6e-9 relative).

Gates (venvExuP313): build, regeneration, suite --parallel 586 and 133 pass, pytest, checkAll (the known order of solver.py).

<a id="rg1-9-12"></a>
### RG1.9.12 — The reference of exudyn.cUtilities: a heading for the functions after the classes (2026-12-11, #4057)

- The generator writes the documentation in the order of the declarations of definitions/pybindCUtilities.py; the free
  functions Distance and the solid mesh functions follow the class Surface and stood under its heading as if they were
  its functions. A section "Functions of shapes and meshes" (sec-cutilities-shapemeshfunctions) before them, by
  `module.AddDocu`; the C++ bindings and the stubs unchanged. RG15.7.29 moves the solid mesh functions to exudyn.cFEM
  and adapts the heading.

<a id="rg1-9-13"></a>
### RG1.9.13 — constraintScalingStiffTest.py under pytest with 16 workers: not reproduced (2026-12-11, #4058)

- The failure of RG16.16.10 (venvP312, pytest -n 16, beside other builds) left no message: the log of that run was
  overwritten by the passing rerun. The model runs in its own interpreter (testRunnerTools.RunModelInProcess, timeout
  1800 s), has no timing or random input, EigenSparse and EXUdense single-threaded.
- Not reproduced (venvExuP313, 1.14.278.dev1, while three sub-agents built and tested): 128 runs 16 at a time and 24 at
  a time all give -0.01320236354810185 bit for bit with no failed check; pytest -n 16 of test_testModels.py, 713
  passed. Closed as not reproducible; a new failure gets a new issue with the message of pytest.

<a id="rg15-8-16"></a>
### RG15.8.16 — ObjectSolidFEM of several materials (2026-12-10, #4028)

- `materialNumbers` (a new array type ArrayMaterialIndex of the generators, handles as the node lists) and
  `elementMaterials` replace `materialNumber`; the C++ takes the material of the element in every loop: forces, mass
  and density, distributed loads, history (a data node per element sized by its material, zero coordinates without
  history), heat conduction and the lumped capacities per node, the energy, the constant stiffness (all materials
  linear). The consistency check covers the indices, the history and the heat groups per element;
  `mbs.DeleteMaterial` renumbers `materialNumbers` as it does `materialNumber`.
- The nodal outputs (stresses, strains, temperature, history) average at a node over the elements of one material,
  the first of the node's elements in `materialNumbers`, the same in `SolidMeshNodalOutputs` and the type weights of
  `ComputePostProcessingModes`. NGsolve's backend averages over all elements at an interface:
  NGsolveBackendTest.py compares the two backends away from it.
- `CreateSolidFEM(mbs, fem)` with the materials stored per element set gives one object per type of tetrahedra, the
  faces in the colors of the materials (`faceColors`); the shared helper `FEMmodel._ElementMaterials`. The single
  elements of other types and `CreateSolidTetrahedraFromFEM` take the material of each element.
- solidFEMMaterialsTest.py: one object of two materials (one plastic) against one per element set on the same nodes:
  motion and history to 3e-16, nodal stresses per material to round-off; linear stresses against SolidMeshNodalOutputs
  8e-12; steady conduction through two conductivities 5e-12; DeleteMaterial; the refusals. The raytraced bar shows
  the two colors split at the interface. Three test models use `materialNumbers[0]`; the parameter conversion record
  re-recorded.

### RG15.7.10.5 — Ansys: ImportFromAnsysArchive reads .cdb files (2026-12-08, #3957)

- `FEM/importAnsys.py` (new): `_AnsysImportMixin.ImportFromAnsysArchive` and the readers of the Ansys text exports,
  moved from importers.py unchanged (the maintainer's rule of RG15.7.10: a format whose reader grows gets a file of
  its own); importers.py keeps the Matrix Market methods and the deprecated `ReadNodesFromAbaqusInp`.
- The parser reads the widths of the fields from the Fortran format line of each block (`(3i9,6e21.13e3)`,
  `(19i9)`, `(8i10)`): a negative coordinate fills its field of 21 characters without a blank, and Ansys leaves out
  the trailing zero coordinates. ET and ETBLOCK give the element of each type number; EBLOCK of the format SOLID
  (the other formats raise) with the node lines continued after 8 nodes; SOLID185/45 and SOLID186/95 with repeated
  corners become Wedge6, Pyramid5, Tet4 and Wedge15, Tet10 (prism K=L, O=P; pyramid M=N=O=P; tetrahedron both) in
  the node order of Abaqus; the 13-node pyramid and the elements of other types (surface, contact, mass, beams) are
  left out with a message. CMBLOCK with its ranges (a negative number ends a run) as node and element sets; MP and
  MPDATA (both layouts, the first temperature) EX, PRXY or NUXY, DENS as MaterialSolidBasic, one for the mesh or one
  per material with the element sets 'material' + number. One entry of elements per element type.
- Not checked with a file written by Ansys: the test files are written by testData/ansys/makeAnsysTestFiles.py in
  the layout of CDWRITE (from the documentation of the format, 2024 R1); a file of Ansys from the maintainer or a
  colleague would close this gap.
- Test model ansysArchiveImportTest.py: a Tet10 block of SOLID187 equal to its CreateBlockMesh in nodes, elements,
  components and material, the eigenfrequencies equal to 1e-12; the seven types side by side as SOLID186/185 and
  their degenerate forms equal to the meshes they came from, a MASS21 element left out, two materials as sets.
  Full suite, pytest (test_femPublicInterface: the names unchanged), checkAll.

### RG15.9.1 — The pages of exudyn.FEM per module (2026-12-08, #3956)

- The maintainer found the modules of exudyn.FEM missing in the generated documentation, where exudyn.robotics and
  exudyn.analysis show theirs: `'FEM/'` was parsed into one page of all its files.
- `utilityDocsModel.PackagePages` gives one page per module of `__init__.py`: `FEM.md` with the header of the
  package, a list of the module pages (the first sentence of each header) and `FEMmodel` with the methods of
  `FEMcore.py`; `FEM.mesh.md`, `FEM.importAbaqus.md`, ... with the functions and classes of the module and a section
  "CLASS FEMmodel (methods in module ...)" of the methods its mixin gives. The labels are those of the package, so the
  references `sec-fem-...` of the item descriptions and the manual stay. `utilityDocsEmitter.py`: the page body is a
  function `ModuleMarkdown`, called per file or per page of a package.
- Found on the way: the source links of the mixin methods lacked their file (`python/exudyn/FEM/#L105`); the
  mixin functions now carry `sourceFile`. linearAlgebra.py has no public names and no page.
- Test: regeneration; the html documentation built strictly (`exudev docs`, -W).

### RG15.8.1 — The kernel of the solid elements in src/Solids/ (2026-12-08, #3955)

- Done by a sub-agent, reviewed: SolidTetrahedronKernel.h and SolidObjects.h moved by git mv to src/Solids/
  (SolidKernel.h, SolidObjects.h), the kernel split into SolidElementTypes.h (`SolidElementType`, `SolidElementInfo`
  with the natural node coordinates, the faces S1..S4, the default point counts, the flags of plasticity and history;
  filled for Tet4 and Tet10), SolidShapeFunctions.h, SolidIntegrationRules.h (`IntegrationRule(nNodes, nPoints)`;
  the rules of the tetrahedra copied unchanged as `TetrahedronRule`) and SolidFaces.h (the face nodes from the
  table, the face shape functions and rules, the face mass and pressure). Namespace `Solids` with the alias
  `SolidTetrahedron`; `PointFieldAt` and `PlasticStrainAt` take the number of nodes for their rule.
- No arithmetic changed: the values now read from the table are integers and the natural coordinates 0, 0.5, 1
  (checked against the earlier computation). The sizes (10 nodes, 5 points, 6 face nodes), the table's point counts
  and flags and the consistency checks are left to RG15.8.2.
- The includes of the generated headers through addIncludesC, the Visual Studio project and its filter "Solids";
  sources.json unchanged (headers only). ARCHITECTURE.md, solidTetrahedra.md, materials.md, FEMredesign.md and
  solidElements.md name the new files.
- Test: the full suite against the log of 1.14.182: all 668 results (538 test models, 130 mini examples) equal as
  strings; pytest, checkAll.

<a id="rg16-16-24"></a>
### RG16.16.24 — The stiffened reduced rotor independent of the signs of its modes; the rotor examples rerun with fixed signs (2026-12-12, #4083)

**Log.** Done by a sub-agent in a worktree: the sign enters only in the paper's scripts, not in Exudyn.
- Exudyn (probe `wt_RG16.16.24_out/probeSigns.py`, `probeSigns2.py`; disk rotor of Hex20, 10 free-free modes, 0.008 s
  with an unbalance and spring bearings): the signs of random modes flipped (a) before the stiffening data are computed
  (`ComputeParametricStiffeningMatrices` with one speed and degree 1 as the proposed approach, with two speeds,
  `ComputeGeometricStiffeningMatrices` with the inertia-relief mode; HCB modes with the first seat clamped; `basisFunction`
  with random signs in every basis it returns) and (b) after, with all derived data flipped (S K S, S f, S q0): the
  motion changes by 4e-15 to 2.5e-13. (c) Flipped in the body only, the stiffening of the unflipped basis kept: 4 to 11
  percent. A reduced body with all its data computed in its basis is invariant; nothing to fix in exudyn.FEM or
  ObjectFFRFreducedOrder.
- The scripts (tmp/HolzingerRotorPaper, not edited): the body comes from `helper.GetFemObject` -> `GenerateFEMObjects`
  (its own `ComputeEigenmodes`, or HCB for the bladed rotor), and `K_omega` from `helper.ComputeSTSOMatrix` (lines
  309-364), which calls `GenerateFEMObjects` again on the STSO data and reduces with that second basis,
  `K_omega = (modeBasis1^T K2 modeBasis1 - K1Red)/w2^2`; `asmeRotor_V0.py` line 415 (likewise the other two rotors)
  adds `omegaInit^2 K_omega` to `cms.stiffnessMatrixReduced` of the body. Two eigensolutions of the same matrices (for
  the bladed rotor even of two Ansys exports, `bladedRotor_W1` and `bladedRotor_W1_STSO`, equal to 1e-15) agree only up
  to the signs of the modes and, for the pairs of a rotor, their orientation within the pair; with a random start
  vector of the eigensolver K_omega is in another basis than the body. With `computeStiffeningMatrix=False` K_omega
  comes from the file of an earlier run, the same problem. The flip experiment of RG16.16.23 flipped the body only,
  which is case (c). Rerun (`wt_RG16.16.24_out/paper`, the scripts' transients, proposed approach, signs of seed 1):
  body flipped alone moves the maximum by -0.9 percent (two disks 900 Hz, 0.05 s), -1.8 / +4.4 percent (thick disk),
  0 / +0.1 percent (bladed 5 Hz, 0.1 s); body and K_omega flipped together (S K_omega S) give the unflipped result to
  10 digits. A consistent script computes K_omega with the basis of the body (`fem.modeBasis['matrix']` of the object
  it simulates), as the `consistent` option of rerunPaper.py of RG16.16.23 does.
- Test: ffrfParametricStiffeningRotorTest.py (7) - the disk rotor with three modes flipped before the fit gives the
  same modal coordinates (with the signs) and node position to 3e-14; +0.22 s, the result unchanged.
- Examples: Young's modulus of the two-disk rotor is that of the paper (maintainer: the factor 1.0007 is below 1e-3).
  ffrfRotorWithDisks.py (both rotors) and ffrfBladedRotor.py rerun with the fixed signs, also the comparisons with
  Ansys at the steps of the paper and the fine critical-speed scans of RG16.16.23: thick disk and bladed rotor
  unchanged to 1e-10 (bitwise for the bladed transients), the old two-disk file with the fixed signs reproduces its
  old numbers to 1e-13 - the results of the examples never depended on the signs. Two disks without the scaling:
  free-free 866.6, 1807.1, 2317.8, 4171.8 Hz (were 866.9, 1807.7, 2318.6, 4173.2), on the bearings 867.7 Hz (868.0);
  critical speeds 935 / 940 / 900 Hz and the largest steady deflection 5.8e-5 m unchanged; 900 Hz proposed 9.50e-5 m,
  4.0e-6 m from Ansys (were 9.47e-5 m, 4.3e-6 m); 500 Hz 3.817e-5 m, 3.2e-7 m (unchanged); conventional 1.178e-4 m.
- Manual: FEMmodes.md, the stiffening matrices belong to the basis they are computed for, a body does not depend on
  the signs of its modes, stiffening of another basis (also of a second eigensolution) changes the motion by percents.

<a id="rg16-17-2"></a>
### RG16.17.2 — The enriched basis: modal derivatives, nonlinear snapshots and EnrichBasis (2026-12-12, #4087)

Done by a sub-agent in a worktree: N1 of FEMredesign.md in Python, the new topic file `python/exudyn/FEM/reducedNonlinear.py`
(mixin `_ReducedNonlinearMixin` of `FEMmodel`, beside `stiffening.py`; RG16.17.3 adds `TrainECSW` and the SVK tensors
there). No C++, no hyper-reduction (as asked).

- `FEMmodel.ComputeModalDerivatives(material=None, modeIndices=None, amplitudes=None, support=None, tolerance=1e-3,
  numberOfIntegrationPoints=0, enforceFullIntegration=False, backend='native', verbose=False)` -> Theta (n x k):
  K_0 theta_ij = -(dK_T/du . psi_j) psi_i for the pairs i <= j of modeIndices, the derivative of the tangent by
  `_TangentDerivative` of stiffening.py (central difference of two `MeshEvaluator` tangents, exact for SVK), K_0 of the
  evaluator. The supports of the basis: None clamps the nodes of ALL interfaces of the HCB basis (consistent with the
  fixed-interface modes; the derivatives vanish there) and takes inertia relief (`_InertiaRelief`) for a basis without
  interfaces; also `'inertiaRelief'` or interface indices. The dominant pairs: modeIndices=None takes the vibration modes
  (the columns that vanish at all interface nodes, no rigid-body columns); the pairs are weighted by a_i a_j |theta_ij|_M,
  amplitudes given or by default of equal strain energy (a_i ~ 1/(omega_i sqrt(m_i)), the weighting of Tiso's maximum
  modal interaction), and those below tolerance x largest are dropped; the returned derivatives are those of the
  columns as they are (not scaled), the order (0,0), (0,1), ..., (1,1), ... One factorization of K_0 (`_Factorize`,
  backend native/pardiso/ngsolve) for all pairs.
- `FEMmodel.ComputeNonlinearSnapshots(material=None, interfaces=None, amplitudes=None, pairs=True, loadVectors=None,
  support=None, loadSteps=2, tolerance=1e-8, numberOfIntegrationPoints=0, enforceFullIntegration=False,
  backend='native', verbose=False)` -> U (n x N_s), the full displacements of each load step (also the snapshots of the
  ECSW training of RG16.17.3): the interfaces of the basis (or given), the first (support) clamped, the others moved
  as rigid surfaces by t + (R(theta) - I)(X_i - X_c) in the six directions with both signs (12 paths) and with pairs
  the 60 paths of two directions with the four sign combinations; amplitudes default [0.05 x the mesh size, 0.2 rad];
  load vectors as further paths (with the interfaces at rest; for a free body `support='inertiaRelief'`, the loads
  balanced and R^T M u = 0 by multipliers). Newton's method on the `MeshEvaluator` per path, step halving on failure.
  Found: prescribing the interface nodes and iterating from the old free state distorts the elements at the interface
  and takes 5 to 16 iterations; carrying the prescribed increment into the free coordinates with the first tangent (the
  linearized predictor) gives 4 to 5 iterations for every path.
- `FEMmodel.EnrichBasis(shapes, tolerance=1e-3, normalize=True)` -> the appended columns: the part in the span of the
  basis removed (twice, round-off), for a basis in the mean-axis frame (all columns mass-orthogonal to the rigid-body
  motions, `CheckMeanAxisConditions` < 1e-8) also the rigid-body part, so that the frame stays; shapes inside the span
  (remainder < 1e-8) dropped; with normalize each remainder scaled to the mass norm 1 (the 1/a^2 of the design for any
  shape); the mass-weighted SVD (eigh of X^T M X), the directions above tolerance x the largest singular value, projected
  once more and mass-orthonormalized, `_ModeSigns` for a fixed sign; appended by the modeBasis setter, which clears the
  stiffening data; nothing appended leaves the basis (and its stiffening) as it is.
- Test `fem/femEnrichedBasisTest.py` (0.45 s): the cantilever of FEMredesign.md 6.2 on TET10 10 x 1 x 1 (60 elements,
  567 coordinates; 6.2 used 20 x 2 x 2), E = 1e7, SVK, tip load 100 (nonlinear deflection 0.345, shortening 0.075),
  HCB with the root clamped (RBE2, firstInterface), 6 modes; validation outside the training (tip load at 30 degrees in
  y-z, and along z with an axial load of 50), the full mesh by Newton against the reduced Galerkin solve with the full
  projected force: tip error linear basis 0.843 (6.2: 0.83), + 10 modal derivatives of modes 1-4 (m = 16) 5.54e-3
  (6.2: 5.5e-3), + 6 snapshots of tip loads y, z, 45 degrees in 2 steps (m = 22) 5.43e-4 (6.2, m = 21: 3.1e-4); snapshots
  alone (m = 12) 1.4e-3 (prototype; 6.2: 2.1e-3). Checks: the existing columns bit-identical, the new ones
  mass-orthonormal (6e-14) and mass-orthogonal to the basis; theta_01 = theta_10 (1.5e-8 of theta_01, 1e-9 of theta_00:
  the round-off of the tangent difference); theta_00 against (u(e) + u(-e))/e^2 of the nonlinear static responses
  to +-e K_0 psi_0 (2.7e-4 at e max|psi| = 0.01, O(e^2)); zero at the clamped root; shapes in the span not appended;
  the tip interface turned by -0.3 rad about z: the tip nodes exactly at (R - I) r, equilibrium of the inner nodes; a
  free body (free-free modes): the derivatives by inertia relief with R^T M theta = 0, the enriched basis keeps the
  mean-axis conditions (2e-13). Result 0.8495726710101492 (failed checks plus the three errors). Raytraced images
  (full mesh, enriched, linear at rest and at the 30-degree load) checked: the enriched body lies on the full mesh, the
  linear one barely bends (the nonlinear force on the linear basis locks).
- Probes outside the test: the default modeIndices of the 6-mode basis (21 pairs, 19 kept at 1e-3; the pair (0, 5)
  with the axial-torsion mode the largest), amplitudes dropping pairs; the HCB basis of root and tip with frame none,
  72 interface paths with pairs in 0.87 s (567 coordinates), 42 of 72 directions kept at 1e-3; Neo-Hooke derivatives
  1.9 % from SVK (the central difference is of order e^2 there); inertia-relief snapshots of a free body R^T M u = 4e-18;
  the refusals (modeIndices, support, sizes, amplitudes, loadSteps). PARDISO not tested: venvP314 has no MKL.
- Gates (venvP314): build OK; regenerate.py clean after the commit (new pages FEM.reducedNonlinear.md and the test
  model page); runTestSuite.py --parallel: all 589 test models and 133 mini examples successful, no reference value
  changed, the new test 0.45 s serial (1.36 s in the parallel run); pytest: all pass after the test model took
  exudyn.cMath.norm/cos/sin (test_checkPythonMath); checkAll: only the known __all__ order of solver.py. Commit 230f69610
  on branch rg16172.
- Found: the generated reference cuts a docstring argument line that starts with "Word:" into a new argument, and joins
  "numberOfIntegrationPoints, enforceFullIntegration: as in ..." to the argument before - in stiffening.py
  (ComputeGeometricStiffeningMatrices: "bases: rotors, free bodies); ..." shows as an argument `bases`) and in other
  FEM docstrings; the new module avoids both. Candidate for an issue.
- Docs: FEMmodes.md (section The enriched basis of a geometrically nonlinear body), FEM.md (module table),
  internals/femPackage.md (the module, the mixins of FEMmodel - `_StiffeningMixin` was missing from the class line),
  revisions.md.
- Deviations from the design note: `loadVectors` instead of `loadCases` (the name of ComputeStaticResponseModes and
  ComputeInertiaReliefModes; `loadCases` names the inertia cases of GetInertiaLoadVectors); `normalize` instead of
  `massWeighted` in EnrichBasis (the SVD is always mass-weighted, as the new columns must be mass-orthonormal); new
  arguments `amplitudes`, `support`, `backend`, `verbose` of ComputeModalDerivatives and `support`, `loadSteps`,
  `tolerance`, `backend`, ... of ComputeNonlinearSnapshots; the linear part is removed in EnrichBasis, not in
  ComputeNonlinearSnapshots, so that the snapshots stay the full states for the ECSW training; every moved interface is
  prescribed as a rigid surface (RBE2), also an RBE3 interface (the joint on a BestFit marker of the design needs a
  system - left to RG16.17.4/5); the inertial unit loads and the POD of an ObjectSolidFEM run are load vectors of the
  user (GetInertiaLoadVectors scaled), no own option.

<a id="rg4-81"></a>
### RG4.81 — mbs.ModifyObject(n, mbs.GetObject(n)) leaves the object as it is (2026-12-12, #4081)

Done by a sub-agent in a worktree (wt_RG4.81, branch rg481, venvP311):
- Found by a scan: every item of every test model and mini example (python/TestModels, python/MiniExamples, run with a
  patched `Assemble` that first writes each node, object, marker, load and sensor back with its own dictionary and
  compares it, and for the objects also with `addGraphicsData=True`). Before: 15 383 refused calls (counted at each Assemble), all of them objects with
  `VgraphicsData` (Ground, MassPoint, MassPoint2D, Mass1D, RotationalMass1D, RigidBody, RigidBody2D, UserBody):
  "GraphicsData must contain a 'type'" on the placeholder `[{'graphicsData': '<not requested>'}]` of `GetObject`
  without `addGraphicsData`. Nodes, markers, loads and sensors have no placeholder and passed; the user functions
  (`...UserFunction`, `VgraphicsDataUserFunction`, Python and symbolic) are returned as `{'function': ..., 'type': ...}`
  or 0 and are taken back as they are. A second defect: `PyGetBodyGraphicsDataListOfLists` (`VgraphicsDataList` of
  `ObjectKinematicTree`) never appended the lists of the links and returned `[]` also with `addGraphicsData=True`, so
  that writing back the dictionary removed the graphics of the links silently.
- Done (src/Graphics/VisualizationSystemContainer.cpp): the placeholder is made in one function
  `GraphicsDataPlaceholder()` and recognized by `IsGraphicsDataPlaceholder()` (a list of one dict with the single key
  `graphicsData` and the string `<not requested>`); the four write functions (dict and object forms, body and list of
  lists) leave the graphics data unchanged when they get it - ModifyObject, SetObjectParameter and AddObject (where it
  means no graphics). `PyGetBodyGraphicsDataListOfLists` returns the lists of the links, without `addGraphicsData` the
  same placeholder as a body. Nothing in the generator changed.
- After: the scan has no refusal; the only item that differs after the round trip is `ObjectFFRFreducedOrder`
  (9 objects of interfaceJointFFRFTest.py) in `objectIsInitialized`, an internal flag that the Modify resets and
  Assemble sets again - left as it is, as the other internal entries (maintainer).
- The description of `GetObject` (definitions/pybindMainSystem.py) says what the placeholder does; revisions.md under
  "What is new to use".
- New test model system/itemDictionaryRoundTripTest.py (0.01 s): a pendulum of a rigid body with graphics, a mass point,
  a ground with graphics and a graphics user function, a spring-damper with a Python user function, a load with a user
  function, a kinematic tree of two links with graphics, sensors; all 21 items written back with the placeholder, then
  with `addGraphicsData=True`, compared before and after (42), `SetObjectParameter` with the placeholder, the 660
  triangles drawn before and after, and the simulation after the round trip equal to the bit to one without it.
  Raytraced images of both identical.
- Commit 5a9c41704. Gates in venvP311: build ok; regenerate: content diff only of the change (MainSystem.md, the stubs,
  pybind_manual_classes.h, the testModels index, the link in ObjectKinematicTree.md), clean after the commit;
  runTestSuite --parallel and serial 586 of 589 and 133 of 133 mini examples, the three numpy-sensitive solidElement
  tests of SerialTests() (solidElementHex20Test, solidElementWedgeTest, solidElementReducedIntegrationTest) fail in
  venvP311 as in RG15.8.12 and RG15.11.1; no reference value changed; pytest in python/testing: all pass except the same three models, after updating
  python/testing/parameterConversionReference.txt (`--record`): the read-back of `ObjectKinematicTree.VgraphicsDataList`
  is now `list2:list` (the two links) instead of `list0=[]`, and replacing `np.cos` in the new test (test_checkPythonMath); checkAll: only the known
  solver.py `__all__` order.
- Finding, not fixed: the description of `GetObjectParameter` says "BodyGraphicsData cannot be get or set, use
  dictionary access instead", but `GetObjectParameter(n, 'VgraphicsData')` returns the graphics data and
  `SetObjectParameter` sets it.

<a id="rg15-11-10"></a>
### RG15.11.10 — HistoryLocal of the solids gives every history variable (2026-12-12, #4084)

Done by a sub-agent in a worktree (wt_RG4.81, branch rg481, venvP311, after RG4.81):
- Found as the issue says: `Solids::PointFieldAt` (src/Solids/SolidKernel.h) fitted 6 components, with buffers of 6, and
  the two callers of `HistoryLocal` - the node output of `CObjectSolidFEM` (a `Real field[maxHistory]`) and the local
  position of `CObjectSolidTetrahedron` (the output vector of size nHistory) - passed the history with its stride
  nHistory; the components from the seventh on stayed uninitialized (FEM: the stack buffer, so arbitrary values; the
  tetrahedron: the vector as resized). Affected: the equivalent plastic strain alpha of LawPlasticityJ2 (component 6),
  the Maxwell branches after the first, MaterialSolidUser with more than 6 history variables. Shown with the build before
  the change: the new check of materialSolidUserHistoryTest.py failed with a relative difference 0.774 for the user law
  and for LawPlasticityJ2.
- Done: `PointFieldAt` is a template on `maxComponents` (sizes the buffers b and coefficients) and takes `nComponents`
  (CHECKandTHROW `nComponents <= maxComponents` and `<= stride`, an internal invariant, compiled out in the fast
  module); `voigtComponents = 6` is a new constant of the kernel. The Voigt calls (PlasticStrainAt, the stresses at the
  points, the initial stress) are `PointFieldAt<voigtComponents>(..., voigtComponents, ...)`, the history calls
  `PointFieldAt<maxHistory>(..., nHistory, nHistory, ...)`. Each component is computed alone in the same order of
  operations, so the Voigt results are bit-identical: the full suite gives the same printed results to the last digit
  as before the change (715 results compared).
- Tests: materialSolidUserHistoryTest.py (TET4, one point: a node gets the mean of the history of its elements, read
  from the data nodes): all 7 variables of HistoryLocal of the user law and of LawPlasticityJ2 against the history of
  the elements, 1e-16; solidPlasticStrainNodesTest.py (TET10, four points, the least-squares path): the 7 variables at
  every node against the linear field through the 4 points computed in Python from the data nodes, 1e-17, the
  largest alpha 0.0132; the view (ObjectSolidTetrahedron) at its 4 points equal to the history of the point (4e-18).
  Results and references unchanged (dated notes added); +0.0 s.
- revisions.md under "What is new to use".
- Commit c40040498. Gates in venvP311: build ok; regenerate clean after the commit; runTestSuite --parallel 586 of 589 and 133 of 133 mini
  examples, the three numpy-sensitive solidElement tests as in RG4.81; no result changed; pytest in python/testing: all pass except the same three models; checkAll
  only the known solver.py order.
- Not covered by a test: a Maxwell law of two branches (12 history variables) - the same code path as J2 beyond 6.

<a id="rg4-82"></a>
### RG4.82 — An Exudyn error that the script catches leaves the render window open (2026-12-12, #4082)

Done by a sub-agent in a worktree (wt_RG4.82, branch rg482, venvP311):
- Found: `PyError` and `SysError` (src/Main/Stdoutput.cpp) called `StopRendererOnError()`, so every error raised by
  them set `globalPyRuntimeErrorFlag`, which ends the render loop ('render window stopped because of error') and with
  it the simulation ('solver stopped by user') - also when the script catches the exception and goes on, e.g.
  `try: SC.renderer.GetState(viewID=1) except exudyn.ModelError` in a pre-step user function (the case of
  `ROSInterface.AddCameraPublisher`, RG4.77). The macro throws (`CHECKandTHROW`) never set the flag, so whether an
  error stopped the window depended on the helper it was raised with.
- Done: the flag is set where an error ends a run, not where it is raised. `PyError` and `SysError` no longer set it.
  `SolverExceptionHandling` (src/Utilities/ExceptionsTemplates.h, the solver boundary in `CSolverBase::SolveSystem`)
  sets it in all its catches (before: only in the two pass-through catches, #2531; the others got it through
  `PyError`/`SysError`); `UserFunctionExceptionHandling` sets it in its three catches, as a user function is called by
  the solver or the renderer (the drawing user functions in `DoIdleTasks`), so an error in a user function ends that
  run as before; CTRL-C (KeyboardInterrupt) passes as before without the flag. The start of the multi-threaded renderer
  that times out sets it explicitly (the window that the render thread opens later closes at once), as `SysError` did.
  The flag is reset by `SC.renderer.Start()`, unchanged; `deactivateGlobalPyRuntimeErrorFlag` (calls the renderer makes
  into Python) unchanged.
- An uncaught Exudyn error at the top of a script no longer closes an open render window by the flag; it behaves as any
  uncaught Python error or a script without `SC.renderer.Stop()`: run by python.exe, the process ends within 1 s and
  the window with it (checked, below); in an IDE that keeps the interpreter (Spyder), the window stays open until closed.
  A Python-level hook (sys.excepthook) was not added: IPython/Spyder do not call it, and an uncaught non-Exudyn error
  never closed the window either.
- New `exu.special.exceptions.stopRendererFlag` (read and write, a property on `globalPyRuntimeErrorFlag`, also in the
  print of `exu.special.exceptions`): the only way to observe the flag without a window; definitions/pybindModule.py,
  src/Pymodules/Pybind_manual_classes.cpp, src/Main/Experimental.h.
- `ROSInterface.AddCameraPublisher` keeps its flag of the first image (simpler than a try/except), the comment that
  justified it by this bug removed. Comments at the flag (GlfwClient.cpp, Stdoutput.cpp/.h, LinearSolverUnitTests.h)
  say where it is set now. revisions.md under "What is new to use", after #4015.
- New test model graphics/caughtErrorRendererTest.py (0.00 s): GetState(viewID=1) of a view not enabled and
  `mbs.GetObject(99)` raised and caught in the script and in a pre-step user function over 10 steps (22 caught errors,
  the result); the flag stays False and the simulation reaches its end time; then a user function that raises ends the
  solver with ModelError and sets the flag; the flag restored. Run alone, it opens the render window (1 s real time),
  which stays open through the first simulation and closes with the second.
- Checked with the render window in venvP311 (closes itself, no human): a pre-step user function catching
  GetState(viewID=1) in each of 500 real-time steps: the simulation reaches t = 0.5, `SC.renderer.IsActive()` True
  after it, flag False (before: the window and the simulation stopped at the first step); a user function raising at
  t = 0.2: ModelError, the window closed ('render window stopped because of error'), IsActive False, flag True; the test
  model run alone as described. A script with the window open that ends by an uncaught `mbs.GetObject(99)` and one that
  ends without `SC.renderer.Stop()` both end within 1 s, both with exit code 127.
- Commit 9343827a5. Gates in venvP311: build ok; regenerate: content diff only of the change (Exudyn.md, the stubs,
  the testModels index and page, the line links of robotics.rosInterface.md), clean after the commit; runTestSuite
  --parallel 589 of 592 and 133 of 133 mini examples, the three numpy-sensitive solidElement tests of SerialTests()
  (solidElementHex20Test, solidElementWedgeTest, solidElementReducedIntegrationTest) fail in venvP311 as before; no
  reference value changed, one new; pytest in python/testing: all pass except the same three models; checkAll: only the known solver.py `__all__` order.
- Finding, not fixed: a script run by python.exe that ends while the render window is open (no `SC.renderer.Stop()`)
  exits with code 127 instead of 0 - probably the joinable static `std::thread GlfwRenderer::rendererThread` at
  process exit; independent of this step.

<a id="rg15-11-11"></a>
### RG15.11.11 — The point outputs of ObjectSolidFEM in the reference configuration with data nodes (2026-12-12, #4085)

Done by a sub-agent in a worktree (wt_RG15.11.12, branch rg151112, venvP313, after RG15.11.12).

- **Found**: `ElementHistory` of `CObjectSolidFEM` and `CObjectSolidTetrahedron::History` read the data node with
  `GetCoordinateVector(configuration)`, which a `CNodeData` refuses for `ConfigurationType.Reference` ("CODE2Node::
  GetCoordinateVector: invalid ConfigurationType (Reference not possible)"). `GetOutputVariableIntegrationPoints`
  evaluates the history (and the UserLawContext) for every variable, so even `Position` at the points in the reference
  configuration threw on a mesh with data nodes - and with it `InitialStressFromFunction` on a mesh of a history
  material. Shown on a TET4 mesh of J2: Position, StressLocal at the points in Reference and InitialStressFromFunction
  failed; the mesh of the heat equation (temperature node) was not affected (`NodeTemperature` handles Reference).
- **Checked**: `ObjectSolidElement` has no history (`History` returns nullptr), not affected. `HistoryLocal`,
  `StressLocal`, `StrainPlasticLocal` at the nodes of `ObjectSolidFEM` (`GetObjectOutputSuperElement`) and at a local
  position of `ObjectSolidTetrahedron` (`GetObjectOutputBody`) in the reference configuration are refused before the
  object by the generic check of the output ("called with ConfigurationType.Reference is only possible with an
  OutputVariableType suitable for reference configuration"), for every mesh, with or without data nodes - a clear
  error, left as it is.
- **Done (C++)**: both take in the reference configuration the history of the initial configuration (the
  initialCoordinates of the data nodes, or the state a user set as initial) - the reference configuration has no
  history of its own; a nullptr is no option, as the laws with a history refuse it.
- **Docs**: the description of `mbs.GetObjectOutputIntegrationPoints` (definitions/pybindMainSystem.py: "in the
  reference configuration with the history of the initial configuration, for a material with a history"),
  regenerated; revisions.md under "What is new to use".
- **Test** `python/TestModels/solids/solidInitialStressTest.py`, part (4) (the J2 cube with a residual stress): the
  residual stress now from `InitialStressFromFunction` on the J2 mesh (before `np.tile`) and on a single element of
  `CreateSolidElementsFromFEM` (ObjectSolidTetrahedron with its own data node): both exactly S0 (0.0); the StressLocal
  at the points in the reference configuration of mesh and element S0 (0.0). Result unchanged (1.10932655); +0.0 s.
- Gates (venvP313): build ok; regenerate.py a no-op after the commit; it changed the description in MainSystem.md, pybind_manual_classes.h, the stubs and
  the page of the test model, committed with it; runTestSuite.py --parallel: 591 test models and 133 mini examples successful, no reference value changed;
  pytest in python/testing: all pass (exit 0); checkAll only the known solver.py __all__ order. Commit 970349f9b on branch
  rg151112.

<a id="rg15-11-12"></a>
### RG15.11.12 — LoadSurfacePressure on an ObjectSolidFEM with data nodes (2026-12-12, #4088)

Done by a sub-agent in a worktree (wt_RG15.11.12, branch rg151112, venvP313).

- **Found**: as the issue says. `CMarkerSuperElementSurface::GetSurfaceODE2Coordinates` gives for a patch without a
  coordinate subset - always for the pressure, which asks for the patch -1 - the coordinates of all nodes of the object
  and called `GetGlobalODE2CoordinateIndex` also on the nodes without ODE2 coordinates: the `NodeGenericData` of
  `dataNodeNumbers` (plasticity, viscoelasticity, MaterialSolidUser with history) and the `NodeGenericODE1` of
  `temperatureNodeNumber` (heat equation), so the pressure on such a mesh threw "InternalError:
  CNode::GetGlobalODE2CoordinateIndex" at the first solve - also for the heat equation, not only for the data nodes.
  Reproduced with the installed build of v2-dev (1.14.309) on the new test.
- **Same pattern elsewhere** (`GetGlobalODE2CoordinateIndex` in a loop over all nodes of an object):
  `CMarkerSuperElementCurve::GetCurveODE2Coordinates` - the same mechanism on the same objects (a curve on an
  ObjectSolidFEM): fixed alike. Not the same bug: `CMarkerShellSurface::GetSurfaceODE2Coordinates` (plates without data
  nodes), `CMarkerBeamCurve::GetCurveODE2Coordinates` (beam nodes); `CSystemAssemble` (ltg lists) and
  `CSystemJacobians::MassProportionalLoadIsConstant` already skip the nodes without ODE2 coordinates;
  `CObjectBody::GetODE2LocalToGlobalCoordinates` calls it only in the loop over the coordinates of the node;
  `CObjectSuperElement::InitializeMarkerCoordinates` refuses the subset with ODE2 coordinates after the mesh nodes and
  adds only frame and mesh nodes. `CObjectBody::GatherCoordinates` casts every node to `CNodeODE2` and reads its
  coordinates also for nc = 0 - reached only from MarkerBodyUser (refused on superelements) and ObjectUserBody, not with
  data nodes; not changed (finding).
- **Done (C++)**: both markers skip the nodes without ODE2 coordinates (the data nodes and the temperature node come
  after the mesh nodes, so the order of the coordinates is that of the object, `GetODE2Size`).
- **Test** `python/TestModels/solids/solidFEMPressureTest.py` extended by (5): the cube of (1) (TET4, 2 x 2 x 2 cells,
  linearKinematics, symmetry conditions, pressure on z = 1 in the reference configuration) of LawPlasticityJ2 (yield
  stress 1, hardening 100, 48 data nodes) and of the heat equation (initialTemperature, temperature node): at p = 0.5
  below the yield stress the displacements equal those of the elastic cube exactly (0.0 both); at p = 3 the corner
  against the uniaxial strain of linear isotropic hardening, eps_z = -p/E - alpha, eps_x = eps_y = nu p/E + alpha/2,
  alpha = (p - yieldStress)/H: below 1e-12. Result unchanged (0.0038124301514771146), +0.03 s (0.47 s in the parallel
  suite).
- **Docs**: revisions.md under "What is new to use".
- Gates (venvP313): build ok; regenerate.py: only the generated page of the test model changed, committed with it; a no-op after the commits;
  runTestSuite.py --parallel: 591 test models and 133 mini examples successful, no reference value changed; pytest in
  python/testing: passed except solidInitialStressTest.py, whose extension of RG15.11.11 was already in the working tree without its C++ fix; all pass (exit 0) after RG15.11.11; checkAll: only the known solver.py __all__ order. Commit b6faf4b02 on branch rg151112.
- No raytraced images: no new geometry (the cube of (1)).

<a id="rg16-17-3"></a>
### RG16.17.3 — ECSW training and a Python prototype of the hyper-reduced force (2026-12-12, #4089)

Done by a sub-agent in a worktree (wt_RG16.17.3, branch rg16173, venvP314): N2 and N5 of FEMredesign.md section 6 in
`python/exudyn/FEM/reducedNonlinear.py`, beside the enriched basis of RG16.17.2; no C++ item (RG16.17.4).

- `MeshEvaluator.ProjectedElementForces(Psi, Q, elementNumbers=None)`: the projected forces of a subset of the elements
  (P20), in C++ (`PySolidMeshEvaluator::ProjectedElementForces`, a list of element indices, parallel over the list) and
  in `exudyn.FEM.nonlinear.MeshEvaluator` (mesh element numbers, mapped to the evaluators of the types, any order);
  bit-identical to the columns of all elements.
- `FEMmodel.TrainECSW(material=None, snapshotCoordinates, tolerance=1e-3, linearStiffness=True, memoryLimit=2**28,
  numberOfIntegrationPoints=0, enforceFullIntegration=False, verbose=False)`: the whole elastic force (P19); the
  snapshots as coordinates (m x N_s) or as mesh displacements (n x N_s, projected in the mass metric, so that the
  states of ComputeNonlinearSnapshots go in directly); the targets of the whole mesh by `InternalForces`, each snapshot
  block scaled by the norm of its target; the linear rows by central differences of the projected forces at
  +-e psi_j (e max|psi_j| = 1e-4 of the mesh size); an own Lawson-Hanson NNLS (`_NNLS`, numpy only, stopped at the
  tolerance, warm-started with the weights of the former blocks; scipy.optimize.nnls has no early stop); streamed
  (P20): the elements in a fixed random order, blocks of memoryLimit/(8 (N_s + 2m) m) elements, each block trained
  with the elements kept so far, only positive weights kept, up to three sweeps while the residual is above the
  tolerance; a warning `FEM.trainingTolerance` if the tolerance is not reached. Stored in `fem.hyperReduction`
  {'elementNumbers' (sorted), 'weights', 'tolerance', 'error', 'basisColumns', 'material' (dict, or None for the stored
  materials), 'numberOfIntegrationPoints', 'enforceFullIntegration', 'linearStiffness', 'numberOfSnapshots',
  'numberOfBlocks'}; FEMcore: in GetDictionary/SetWithDictionary (saved with the file, optional for old files) and
  cleared by the modeBasis setter, as the stiffening data (P12).
- Found: the linear rows scaled as one block by ||K_r|| (the design) hardly help the low frequencies: K_r is dominated
  by the stiff modal-derivative (membrane) coordinates, the bending entries are 1e-4 of it. Scaled entry-wise by
  sqrt(K_ii K_jj) (then the block to norm 1) the soft modes count as the stiff ones: on the 6.2 cantilever (480 TET10,
  m = 22, 40 snapshots) the largest error of the six lowest frequencies at 1e-3 is 8.5e-4 (100 elements), against
  5.6e-3 with the ||K_r|| scaling (102) and 7.8e-3 without linear rows (97); at 1e-4 3.0e-4 (158) / 4.1e-4 (147) /
  2.0e-4 (135). In the test (60 elements, m = 7) 3.1e-4 against 4.7e-2 with the ||K_r|| scaling. Taken as the scaling.
- Found: one sweep of the streamed training loses elements dropped in early blocks: 1e-4 with 5 blocks ended at 2.3e-4
  (warning); with the further sweeps it reaches the tolerance (166 elements against 158 in one block).
- `FEMmodel.ComputeReducedSVKTensors(material=None, numberOfIntegrationPoints=0, enforceFullIntegration=False)` ->
  {'K1', 'K2', 'K3'}, f_i = K1_ij q_j + K2_ijk q_j q_k + K3_ijkl q_j q_k q_l (the notation of FEMredesign 4.2), K2 and K3
  symmetrized in the indices of q, tangent K1 + 2 K2.q + 3 K3.q.q; B_k by `_TangentDerivative`, C_kl from
  `TangentDirectionalDerivative(a psi_k, psi_l)` - B_l, divided by 2a: m(m+3)/2 derivatives. Found: the round-off of C
  falls with a (exact for SVK at any a): a max|psi_k| = 1e-2 of the size gave 3.7e-7 against the Galerkin force on the
  test, 0.3 gives 2.9e-9; on the 6.2 cantilever 4.5e-11 (m = 16) and 1.8e-9 (m = 22).
- Test `fem/femHyperReducedForceTest.py` (0.5 s serial, 0.84 s in the parallel suite): TET10 10 x 1 x 1 (60 elements,
  567 coordinates), SVK, the basis of 4 clamped modes + 3 modal derivatives of modes 0, 1 (m = 7); training on 4 tip
  loads (y, z, 45 and 135 degrees in y-z) in 2 steps (8 snapshots) with the linear rows; validation apart (30 degrees,
  z with an axial load of -50). Sampled elements 13 / 23 / 31 of 60 at 1e-2 / 1e-3 / 1e-4; streamed in 3 blocks 21
  elements, residual 8.0e-4; static tip error against the full mesh: Galerkin 2.46e-2 (the basis), sampled 2.94e-2;
  the sampled force against the Galerkin force at the validation states 9.2e-2; SVK tensors against Galerkin 2.9e-9
  (force), 7.6e-14 (tangent); linear frequencies 3.1e-4; hyperReduction through GetDictionary/SetWithDictionary and
  cleared by a new basis; ProjectedElementForces of a subset bit-identical. Free vibration released from the static
  deflection at 30 degrees (tip 0.35), 0.3 s (half the lowest period) in 30 steps of generalized-alpha (rho 0.8):
  ObjectSolidFEM against ObjectFFRFreducedOrder (frame held, `stiffnessMatrixReduced` zero, the sampled force in a
  forceUserFunction, its tangent by the numerical Jacobian of the system), tip error 2.5e-2 of the amplitude, tip at
  the end (-0.068, -0.290, -0.167) against (-0.070, -0.294, -0.169). Result 0.07761053471575599 (failed checks + tip
  error + vibration error + elements/1000). Raytraced images of both bodies at start and end checked: the same bent
  shape at both ends of the swing, with the shortening.
- The 6.2 case (20 x 2 x 2, 480 elements, 3075 coordinates; basis 6 modes + 10 derivatives (m = 16) or + 6 snapshots
  (m = 22); 4 tip-load paths of 10 steps = 40 snapshots): m = 22, tolerance 1e-2 / 1e-3 / 1e-4: 65 / 100 / 158
  elements, tip error 3.0e-3 / 9.1e-4 / 5.9e-4 (Galerkin 5.5e-4; 6.2: 62/97/151, 2.2e-3/6.6e-4/2.6e-4); streamed in
  5 blocks 73 / 113-115 / 166. m = 16: 53 elements at 1e-3.
- Timings for P21 (6.2 case, 32 threads): the 40 full nonlinear static states 3.0 s; training at 1e-3 0.13 s (m = 16)
  and 0.59 s (m = 22) in one block, 0.18 s and 2.1 s streamed in 5 blocks; at 1e-4 (m = 22) 1.6 s / 5.8 s - the NNLS
  (a least-squares solve per added element) dominates. One reduced force: full mesh (InternalForces + projection)
  0.68 / 0.74 ms; ECSW (ProjectedElementForces of the sample, Python call) 0.17 / 0.38 ms with all threads, 0.067 /
  0.134 ms on one thread (the thread start of each call costs more than the 50-100 elements); SVK tensors as K3
  reshaped m x m^3 times (q x q x q) 0.014 / 0.033 ms (einsum 0.12 / 0.66 ms); computing the tensors 1.7 s (m = 16,
  152 derivatives) / 3.1 s (m = 22, 275); the projected full tangent 6 ms. So for m <= 22 the tensors are 4-5 times
  faster online than ECSW on one thread, and K3 has m^4 = 234k doubles (1.9 MB) at m = 22.
- Gates (venvP314): build OK; regenerate.py clean after the commit; runTestSuite.py --parallel: all 592 test models
  and 133 mini examples successful, no reference value changed; pytest in python/testing: no failure (dots and
  skips); checkAll: only the known __all__ order of solver.py. Commit e1fd7c977 on branch rg16173.
- Docs: FEMmodes.md (section The hyper-reduced elastic force, `sec-theory-cms-hyperreduction`), FEM.md (module table),
  internals/femPackage.md, revisions.md; the C++ binding description in definitions/pybindCFEM.py.
- Deviations from the design note: the linear rows scaled entry-wise by sqrt(K_ii K_jj) instead of ||K_r|| (above);
  the streamed training sweeps the blocks up to three times; `snapshotCoordinates` also takes mesh displacements;
  `fem.hyperReduction` has further keys (integration rule, linearStiffness, numberOfSnapshots, numberOfBlocks); new
  arguments numberOfIntegrationPoints, enforceFullIntegration, verbose of TrainECSW and ComputeReducedSVKTensors;
  ComputeReducedSVKTensors returns K1, K2, K3 of 4.2 (symmetrized) rather than B and C of N5; the prototype lives in
  the test (no public helper), the tangent of the sampled force there by central differences in one
  ProjectedElementForces call; ProjectedElementForces of a subset needed a small C++ change of the evaluator (an
  optional argument), not of an item.

<a id="rg4-82-1"></a>
### RG4.82.1 — An uncaught Exudyn error closes the render window again, a caught one does not (2026-12-12, #4096)

Done by a sub-agent in a worktree (wt_RG4.83, branch rg483, venvP311):
- Found: since RG4.82 the flag that ends the render loop is set where an error ends a run (solver, user function),
  not by PyError/SysError, so an Exudyn error reaching the top level of a script left the window open; in python.exe
  the process ends anyway, in Spyder and Jupyter the window stayed. IPython does not call `sys.excepthook` for a cell;
  Spyder's `%runfile` (spyder-kernels 3.1) catches the error of the script itself in `_exec_code` and calls
  `shell.showtraceback(tb_offset=1)`, so IPython's `set_custom_exc` (suggested) would miss Spyder: the custom handler
  is only reached in `run_code`. The one place that sees every uncaught error of IPython, Jupyter and Spyder is the
  shell's `showtraceback`.
- Done: `import exudyn` (python/exudyn/__init__.py, `_InstallUncaughtErrorHooks`) chains a hook into `sys.excepthook`
  and, if IPython is already loaded and a shell is running, into `shell.showtraceback` (an instance attribute over the
  method of the shell class; it calls the previous bound method with the same arguments). For an exception type
  derived from `exudyn.ExudynError` the hook (`_StopRendererOnUncaughtError`) stops the renderer of
  `exu.special.currentRendererSystemContainer` with `renderer.Stop()` if it is active - closes the window in single-
  and multi-threaded rendering and keeps the view in `exu.sys['renderState']` - and sets
  `exu.special.exceptions.stopRendererFlag`; then the previous hook shows the traceback. Other errors pass untouched.
  The hooks never raise; marked `_exudynHook`, so a second import (Spyder's module reloader) does not chain twice;
  IPython is never imported by exudyn. A user hook set before the import is called after ours; one set after the
  import replaces it (the user's choice).
- Test: caughtErrorRendererTest.py extended (result 22 unchanged; a failed check adds 1000): the hook function with a
  ValueError leaves the flag False (and run alone the window open); `sys.excepthook` with a ModelError, if it is
  exudyn's, shows the traceback (stderr captured) and sets the flag; otherwise the hook function directly. Run alone
  with the window: all checks pass, the window opens again and is closed by the hook.
- Checked with real windows (close themselves, no human), venvP311: python.exe script with the window open ending by
  `mbs.GetObject(99)`: traceback shown, at exit `IsActive()` False, flag True, renderState stored; ending by
  `ValueError`: `IsActive()` True at exit (unchanged); with a user `sys.excepthook` set before the import: chained,
  called. A Jupyter kernel (ipykernel 6.29.5, IPython 8.30) and a Spyder kernel (spyder-kernels 3.1.2, `%runfile`):
  caught ModelError leaves the window open, the uncaught one shows its error (4 traceback lines, as before) and closes
  the window (next cell: IsActive False, flag True); an uncaught ValueError leaves it open.
- Docs: new section "The render window after an error" in docs/manual/performanceErrors.md
  (`sec-overview-basics-errors-renderer`); the revisions.md entry of #4082 extended by #4096; the description of
  `special.exceptions.stopRendererFlag` (definitions/pybindModule.py) names the uncaught Exudyn error.

<a id="rg4-83"></a>
### RG4.83 — ObjectContactCylinderCylinder with a hollow cylinder: the contact direction at a small clearance (2026-12-12, #4090)

Done by a sub-agent in a worktree (wt_RG4.83, branch rg483, venvP311):
- Found: `HollowPoints` (src/ImplObjects/CObjectContactCylinderCylinder.cpp; also used by `isHollowCone1` of
  ObjectContactConeCone) blended the eccentricity of a rim, divided by the radius of the hollow shape, with
  `standingBlend^2/(standingBlend + e/R)` times the local x axis of marker 0 (standingBlend = 1e-3). At a clearance
  of 1e-3 of the radius, e/R is of the order of the blend, the deepest point was turned towards the x axis of the
  journal. Reproduced the table of the suggestions exactly (R = 25 mm, c = 22 um, e = 20 um, expected smallest gap
  2 um): 2.00, 7.04, 5.57, 7.51 um for (0 deg, 0), (0 deg, 2 rad), (-90 deg, 0), (45 deg, 3 rad); over 13 x 13
  directions and rotations the largest error 0.25 of the clearance.
- Done: the eccentricity is divided by the clearance of the rim, |R(t) - r| (R(t) the radius of the hollow shape at
  the axial position of the rim, r the radius of the rim), plus `clearanceFloor` = 1e-9 times the radius of the hollow
  shape, which keeps it defined at zero clearance (a shaft that fits exactly, a cone seated in its seat). The blend
  with the x axis of marker 0 at a centered rim stays (the points at rest with a standing shaft, the data coordinates
  of each point). The error of the smallest gap is then below about 1.4e-4 of the clearance for every eccentricity:
  e/c = 0.5: 4e-12, 0.01: 4e-7, 1e-3: 1.3e-4, 1e-4: 5e-5, 1e-6: 5e-7, 0: 2e-13 (9 directions x 7 rotations each);
  the table: 2.000000000 um in all four cases. Description of isHollowCylinder1 / isHollowCone1 (definitions):
  "for a rim centered to within about 1e-3 of its clearance - the difference of the radii there - the direction goes
  over into the local x axis of marker 0".
- Test: hollowContactTest.py extended by a journal in a bore of clearance 22 um at R = 25 mm: Distance against c - e
  for e = 20 um, 1e-3 c, 0, four directions, three rotations; check: error < 1e-3 c (largest 1.3e-4 c; old code
  0.25 c). Result 4.0186324058130305 -> 5.0186324058130305 (one more check), the heights unchanged to all digits.
  createPrimitiveContactsTest.py 11.238989678562266 -> 11.238989678570016 (7.8e-12): its shaft in a ring
  (r = 0.05, R = 0.06) starts at e = c, where the blend term changed from 1e-6/(1e-3 + 0.167) to 1e-6/(1e-3 + 1).
- No raytraced check: no geometry or drawing changed (the drawing of the points follows their computation).
- revisions.md, "What can break a script": "A shaft in a bore of a small clearance touches where it is closest".

<a id="rg15-11-5"></a>
### RG15.11.5 — Tests and documentation of mixed meshes (2026-12-12, #4062)

Done by a sub-agent in a worktree (wt_RG15.11.5, branch rg15115, venvP313).

- **Found (#4062)**: `timeIntegration.explicit.computeMassMatrixInversePerBody` adds the inverse mass matrices of the
  bodies (`CSystem::ComputeMassMatrix` with `computeInverse`), which is the inverse of the system mass matrix only if
  no ODE2 coordinate belongs to two bodies. Nothing checked it: bodies sharing a node gave a wrong motion without a
  message - a bar of Hex8, Wedge6 and Pyramid5 blocks (2 x 1 x 1 cells each) as one `ObjectSolidFEM` per type on
  shared nodes, RK44 with the lumped mass, 200 steps: 63 percent off the system inverse; the same bar as one
  `ObjectSolidFEM` of `CreateSolidFEM`: 4.4e-16. The settings description said "may lead to WRONG RESULTS".
- **Done (C++)**: `CSolverExplicitTimeInt::CheckBodiesShareNoCoordinates` at the start of the explicit solvers (with
  `computeMassMatrixInversePerBody` only): one pass over the local-to-global ODE2 coordinates of the active bodies,
  the first coordinate of two bodies refused with a ValueError naming the coordinate, its node and the two objects and
  pointing to one ObjectSolidFEM. Inactive bodies (views of `CreateSolidElementsFromFEM`) are skipped, as
  `ComputeMassMatrix` skips them. The suite passes unchanged (no model used the inverse per body on shared nodes).
- **Test** `python/TestModels/fem/solidFEMMixedMeshSolversTest.py` (new, result -0.4317479919836306, 2.3 s): a bar of
  Hex8, Wedge6, Pyramid5 and Tet4 blocks and one of Hex20, Wedge15 and Tet10 blocks (enforceFullIntegration), each
  block 0.5 x 0.2 x 0.2 of 2 x 1 x 1 cells, merged, Neo-Hooke E = 1e6, clamped, gravity and a tip force (large
  deflection, 0.43 m on 2 m): one ObjectSolidFEM of `CreateSolidFEM` against one per type (`CreateSolidFEM` per element
  set on shared nodes) - static 9.0e-16 / 8.4e-16, generalized-alpha (consistent mass) 1.1e-14 / 3.3e-14; RK44 with
  the lumped mass, the inverse per body against the system inverse 5.9e-16 / 4.5e-15 and against the objects per type
  4.0e-16 / 4.5e-15; the inverse per body of the objects per type refused; DOPRI5 (inverse per body) against the
  trapezoidal rule at 400 steps 3.8e-6 / 3.1e-5; the lumped mass diagonal and summing to density x volume (1e-16); the
  static tip deflection against the same cells of one type, Hex8 -0.4404 against -0.4317 (2 percent), Hex20 -0.26449
  against -0.26433 (0.06 percent).
- **Docs**: FEMsolids.md new section *A mesh of several element types* (what works with every solver, the markers and
  loads, what is refused: history outside the tetrahedra, a nonzero `numberOfIntegrationPoints` not of every type,
  the inverse per body with several objects on the mesh nodes; the non-conforming faces between tetrahedra and
  quadrilaterals of merged blocks); solver.md (explicit solvers: the inverse per body and its refusal); the
  description of `computeMassMatrixInversePerBody` (simulation settings) and the item page ObjectSolidFEM; the
  docstring of `CreateSolidFEM`; internals solidTetrahedra.md test table; design notes FEMredesign.md S7 marked built
  with its differences to the sketch, solidElements.md state table; revisions.md (new entry under the errors).
- Raytraced images of both bars at the start and after 0.4 s of RK44 with the inverse per body
  (C:/DATA/cpp/ClaudeTemp_nosync/wt_RG15.11.5_out/linear_*.png, quadratic_*.png): hexahedra at the clamp, the wedge
  diagonals, the pyramids, the tetrahedra at the tip; the bar swung down under gravity, the Mises stress continuous
  across the types, highest at the clamp.
- Gates (venvP313): build ok; regenerate.py a no-op after the commit; runTestSuite.py --parallel 594 test models and 133
  mini examples successful (one new, no reference value changed); pytest in python/testing exit 0; checkAll only the known
  `solver.py __all__` order. Commit 557e62792 on branch rg15115.
- Findings: (a) `MarkerSuperElementSurface` takes one face size, so a pressure on a mixed surface of triangles and
  quadrilaterals needs two markers (documented, not changed); (b) a shared ODE2 coordinate that is eliminated by a
  `CoordinateConstraint` to the ground would give correct results with the inverse per body, but is refused as well
  (kept simple: one rule).

<a id="rg16-17-4"></a>
### RG16.17.4 — ObjectReducedSolidForces: the hyper-reduced force in C++, in part (2026-12-12, #4104)

Done by a sub-agent in a worktree (wt_RG16.17.4, branch rg16174, venvP314):
- **The item** `ObjectReducedSolidForces` (definitions/itemDefsObjects.py, src/ImplObjects/CObjectReducedSolidForces.cpp,
  the consistency check in checkPreAssembleConsistenciesObjects.cpp): on the `NodeGenericODE2` of the reduced body
  (shared with `ObjectFFRFreducedOrder`), the parameters `referencePositions`, `modeBasis` (the rows of the used nodes),
  `elementNodes` (padded rows of mixed types, as `ObjectSolidFEM`), `elementWeights`, `materialNumbers` with
  `elementMaterials`, `numberOfIntegrationPoints`, `enforceFullIntegration`. `PreCompute` takes the gradients and weights
  of the kernel (`Solids::ReferenceData`) and the rows of the basis per element; the force loops serially over the
  sampled elements with `Solids::ElementForces` at $\boldsymbol{\Psi}_e\mathbf{q}$, the Jacobian is
  $\sum\xi_e\boldsymbol{\Psi}_e^\mathrm{T}\mathbf{K}_e\boldsymbol{\Psi}_e$, `PotentialEnergy` the sampled
  `Solids::StrainEnergy`. Type Body+SingleNoded with an empty mass matrix (the system assembles it as a body); no
  history materials, no user laws.
- **The creation**: `FEMmodel._ReducedSolidForcesData` (reducedNonlinear.py) turns `fem.hyperReduction` into the
  parameters (materials of the training, tetrahedra positively oriented); `AddObjectFFRFreducedOrder(hyperReduction=True)`
  and `CreateFFRFReducedOrderObject(hyperReduction=True)` set `stiffnessMatrixReduced` zero, add the item
  (`oReducedSolidForces` in the dict), refuse geometric and parametric stiffening, and give the interface markers
  `MarkerRotationMode.BestFit` (P22). The damping is computed with the linear stiffness.
- **Tests**: femReducedSolidForcesTest.py (new): the cantilever of RG16.17.3 (m = 7, 23 of 60 elements), the force of
  the item against `ProjectedElementForces` 9.4e-16, the Jacobian against the numerical 1.3e-10, symmetric to 1.7e-16;
  the free vibration against ObjectSolidFEM 2.5 % (as the prototype), against the prototype in a forceUserFunction
  1.4e-13; the energy of the undamped vibration (trapezoidal) within 4.8e-4 over 1.8 s; Neo-Hooke static against the
  full mesh 2.0 %. ffrfSpinUpSolidTest.py: the hyper-reduced body (6 HCB modes, the stretch, the modal derivatives of
  two modes, the snapshots of six centrifugal and tip load paths, m = 18, 55 of 60 elements at 1e-4) against the full
  mesh 0.48 %, against R4 0.12 % (the reference value changed 0.039847367485296895 -> 0.04468632246224804). Mini example
  ObjectReducedSolidForces.py (one TET4, 0.16770118109800644).
- **Timing** (P21, 20 x 2 x 2 TET10, one thread): the force 0.084 ms (m = 16, 53 elements) and 0.137 ms (m = 23, 102),
  as the prototype of RG16.17.3; the Jacobian 1.35 and 2.88 ms (25-28 µs per element); the SVK tensors 0.050 and
  0.077 ms. P21 stays. The cantilever vibration: 0.016 s against 0.14 s of ObjectSolidFEM.
- **Found**: the stiff coordinates of modal derivatives and snapshots leave the Newton residual above the default
  `absoluteTolerance` 1e-10: the spin-up took 27 s (6398 steps, 13289 Jacobians) against 0.73 s with 1e-6, the same
  result; the tests set 1e-6. `ComputeNonlinearSnapshots(interfaces=[])` (inertia relief) puts rigid motion of a clamped
  body into the basis (a mode of 7 rad/s, twice the deflection). FEMredesign.md N2 (the diagonal scaling, the three
  sweeps) and N3 (the parameters, the timing, Newton) updated.
- **Remaining**: the two-interface link of the step (needed by RG16.17.5), RG16.17.4.1 (#4105); the findings raised as #4106 and #4107.

<a id="rg4-84"></a>
### RG4.84 — Raytracer: lines shorter than a pixel are drawn, polylines without gaps (2026-12-12, #4091)

Done by a sub-agent in a worktree (wt_RG4.84, branch rg484, venvP312).

- **Found**: as the issue says. `Raytracer::RasterizeLine` took `steps = int(length*1.001f)`, 0 for a line shorter
  than a pixel; the single point then had `t = 0/0 = NaN` and was rounded outside the image - nothing drawn. Reproduced
  with the installed build (1.14.315) on the new test: a circle of 4000 segments of about 0.1 pixel gave 0 pixels.
  Besides: for longer lines the steps were up to 1.27 pixels long (a line of 3.8 pixels in 3 steps), so the rounded
  points of a diagonal did not touch - the circle of 100 segments of 3.8 pixels fell into 40 separate groups of pixels.
- **Done (C++)**: `steps = max(1, ceil(length))`: steps of at most one pixel, so the pixels of a line and of a polyline
  touch (also across a corner), and a line shorter than a pixel draws its two end points. A line of length < 1e-6
  pixel still draws nothing, as before. The workaround of the scopes (`DrawScopes`: a plotted line shorter than a pixel
  lengthened to 1.01 pixels) is removed, it is no longer needed; the scope images differ in 18-39 of 172800 pixels,
  the same curves by eye.
- **Visible consequence**: small items drawn by short lines appear now in raytraced images as in OpenGL - e.g. the
  crosses of the markers (0.001 m) in scopeTest.py, whose "image without scopes is uniform" check failed with 2 green
  pixels; the test switches markers off as it does with the other items (`v.markers.show = False`, on again when run
  alone).
- **Test** `python/TestModels/graphics/raytracerShortLinesTest.py` (new): circles of 4000 (0.1 pixel) and 100 (3.8
  pixel) segments, raytraced without a window in 200 x 200; groups of touching pixels 1 and 1, sectors of 4 degrees
  hit 90 and 90; result 182 (before the fix: fine circle 0 pixels, coarse one 40 groups). Images looked at: both
  circles closed.
- **Reference value changed**: raytracerNOGLFWtest.py 0.28118192946363 -> 0.28116347876044 (180 of 108000 pixels, on
  the black edges of the bricks, slightly more continuous). A probe build with only `max(1, ...)` gave the old
  checksum unchanged, so the change is entirely from the finer steps of the longer lines.
- **Docs**: revisions.md ("What can break a script", raytraced images change), docs/dev/internals/raytracer.md (the
  overlays, the tests).
- Gates (venvP312): build ok; regenerate.py a no-op after the commit; it changed only the pages of the test models (scopeTest.md, the new page,
  testModelsIndex.md), committed with it; runTestSuite.py --parallel: all successful except raytracerNOGLFWtest.py before
  its reference was updated (explained above); pytest in python/testing: all pass after replacing np.cos/np.sin/np.arctan2 of the new test by exudyn.cMath (test_checkPythonMath); checkAll: only the known solver.py __all__ order.
  Commit c18b83fc0 on branch rg484.

<a id="rg4-85"></a>
### RG4.85 — An error in a graphicsDataUserFunction reaches RedrawAndGetImage with the raytracer, no hang (2026-12-12, #4092)

Done by a sub-agent in a worktree (wt_RG4.84, branch rg484, venvP312, after RG4.84).

- **Reproduced** with the installed build of v2-dev (1.14.315), under `timeout 60`: an `ObjectGround` whose
  `graphicsDataUserFunction` raises a ValueError; the first `SC.renderer.RedrawAndGetImage(useRaytracer=True)` returned
  an image without these graphics and raised nothing, the second did not return (killed after 60 s). The same for
  `SC.renderer.GetGraphicsData()`.
- **Cause**, two parts: (1) `PostProcessData::ProcessUserFunctionDrawing` locks the semaphore
  `requestUserFunctionDrawingAtomicFlag` and sets `inUserFunctionDrawing`; the error of the user function
  (`UserFunctionExceptionHandling` turns it into a ModelError) left the function with the semaphore locked, so the next
  `ProcessUserFunctionDrawing`, of any thread, spun forever in `WaitAndLockSemaphore` - the hang. (2) Without a window
  the user functions are called inside `VisualizationSystem::UpdateGraphicsData` (the single-threaded branch), whose
  catch writes any error to `outputBuffer.WriteVisualization` and returns - the error never reached the script.
- **Done (C++)**: (1) `ProcessUserFunctionDrawing` resets both flags and releases the semaphore on an error and
  rethrows it. (2) A thread-local `VisualizationSystem::rethrowUpdateErrors`, set by `MainRenderer::
  UpdateGraphicsDataWithoutWindow` for its scope (RAII): `UpdateGraphicsData` clears its lock (and flushes as before
  for unknown errors) and rethrows instead of writing to the render window output. So `RedrawAndGetImage(True)`,
  `GetGraphicsData`, `ZoomAll` and `SetModelView` where they build the graphics without a window raise the
  `exudyn.ModelError` "Error in Python USER FUNCTION 'VisualizationObjectGround::CallUserFunction'" with the ValueError
  as `__cause__`, at every call. The render thread (thread-local flag false) keeps writing errors to its output.
- **Test** `python/TestModels/graphics/raytracerUserFunctionErrorTest.py` (new): 3 calls each of
  `RedrawAndGetImage(useRaytracer=True)` and `GetGraphicsData` raise `exu.ModelError` with the ValueError as cause; then
  the user function returns a red brick and the image shows it (1457 red pixels of 80 x 60 in the raytraced image,
  looked at); `faulthandler.dump_traceback_later(60, exit=True)` ends the process if a call hangs; restores
  `exu.special.exceptions.stopRendererFlag`, which the error sets. Result 7.
- **Not changed, findings**: with a running multi-threaded render window the same leaked semaphore would also stop the
  render thread at its next request for user function drawing (`VisualizationSystem.cpp` line 309) after an error of a
  graphics user function in the main thread - the fix (1) covers it, not tested with a window. `VisualizationExceptionHandling`
  (the items drawn in the main thread, #3003: user bodies, NodeUser, loads with user functions) swallows every error
  silently, also without a window. `RedrawAndGetImage(True)` with an active multi-threaded renderer waits from the
  main thread for the main thread to draw the user functions (timeout warning) - not examined further.
- **Docs**: revisions.md ("What can break a script").
- Gates (venvP312): build ok; regenerate.py a no-op after the commit; it changed only the page of the new test model and testModelsIndex.md, committed with
  it; runTestSuite.py --parallel: all 595 test models and 133 mini examples successful, no reference value changed; pytest in python/testing: all pass (exit 0);
  checkAll: only the known solver.py __all__ order. Commit 1e165be7e on branch rg484.

<a id="rg4-90"></a>
### RG4.90 — gearBacklash.py: the play of the teeth seen in the motion and in the drawing, the tooth geometry checked (2026-12-12, #4098)

Done by a sub-agent in a worktree (wt_RG4.90, branch rg490, venvP311): the example showed no difference between the stages with and without play for
three reasons, and the gear geometry had three faults.

Found:
- **InvoluteGear made every tooth too thick.** `anglePitchIntersect`, the polar angle of the involute at the pitch
  circle, was taken from the first sampled profile point beyond the pitch circle instead of $\mathrm{inv}\,\alpha =
  \tan\alpha - \alpha$; with the default `maxSteps=100` it was 0.002 rad too large, so each tooth was thicker by
  $0.002\,z\,m$ on the pitch circle: 0.72 mm at 30 teeth and m = 12 mm (19.57 mm instead of 18.85 mm). Two drawn
  gears without backlash interpenetrated by about 1 mm; the 5 mm of play of the old example were partly eaten by it.
  The backlash convention itself is right: each gear thinned by backlash/2 of arc, so two gears with `backlash=j`
  mesh with the play j (the old example passed 0.5*j to each gear, so the drawn play was half the connector's play).
- **Internal gears were broken**: `angleTooth = angularBacklash` for `isInternalGear` dropped the half pitch (the
  original py_gear_gen has $\pi/z \pm$ the backlash), so the gaps of the ring were pointed at the pitch circle; and
  `graphics.InvoluteGear` only reversed the order of the segment list (`segments.reverse()`), not their direction,
  so the ring was drawn with an inverted component and 64 open edges. Nobody used internal gears.
- **Gears with many teeth raised an error** (from 100 teeth on with the old code, about 105 with the fixed angle):
  the base circle lies below the root circle and the involute-shaped parts touch at the root, the root arc is empty
  and `GenerateRoots` failed in a matmul.
- **The example**: (1) the play was 0.005 m on the pitch circle, 1.6 degrees of the wheel, and the teeth
  were drawn with half of it; (2) the servo of the pinion, 200 Nm/rad and 8 Nms/rad, is 1800 Nm/rad and 72 Nms/rad
  at the wheel, a damping ratio of about 1.5: overdamped, and in the swing from -60 to +60 degrees the arm leans on
  one flank nearly all the time, so both stages moved alike; (3) `relativeAngleOffset=np.pi/nTeeth0` = 0.31 of a
  pitch instead of 0.5, so the pinion tooth sat off the middle of the wheel gap; (4) with 10 pinion teeth and no
  undercut the tips of the wheel interfere with the pinion root at the standard center distance: 0.85 mm
  penetration over a pitch (measured by polygon tests); 14 teeth have none.

Done:
- `machines.InvoluteGear`: `anglePitchIntersect = Involute(pressureAngle)` and `angleFullTooth` computed in the
  constructor; internal gears $\pi/z + j/2$; the half tooth starts in the middle of the gap on the root circle when
  the involute-shaped parts touch there, `GenerateHalfRoot` returns an empty array then. Tooth thickness now
  18.833 mm against 18.850 (the rest is the linear interpolation on the chords, 1e-6 at maxSteps 300).
- `graphics.InvoluteGear`: the ring of an internal gear as a closed solid (teeth segments reversed, the circle the
  outer boundary).
- New `machines.InvoluteGearMesh(gear0, gear1, centerDistance=None)`: the operating pressure angle
  ($a'\cos\alpha' = a\cos\alpha$), the circumferential play on the pitch circles
  $b_1 r_1$ with $b_1 = 2\pi/z_1 - \vartheta_1 - \vartheta_0 z_0/z_1 + 2(1+z_0/z_1)(\mathrm{inv}\,\alpha' -
  \mathrm{inv}\,\alpha)$ from the actual tooth angles, and the contact ratio; refuses internal gears, different
  modules, a distance out of range and interpenetrating teeth.
- `Examples/gearBacklash.py`: 14/42 teeth, m = 9 mm (no interference); the play from the geometry by
  InvoluteGearMesh: center distance +4 mm (3.08 mm of play, contact ratio 1.59 -> 1.18) and both gears with
  backlash 6 mm, together 9.08 mm = 2.75 degrees of the wheel, 8.26 degrees of the pinion; this is the backlash of the
  connector, the drawing has the same play. Pinion 30 mm wide, wheel 20 mm. The servo now swings the arm from -60
  degrees to the bottom in 0.5 s and holds it; arm 0.45 m. With play: at the start the arm falls through half the play
  onto the flank, crosses the play to the other flank while the servo accelerates faster than gravity (25 against
  15 rad/s^2) and back when it slows down, and at the bottom swings as a pendulum inside the play, +-1.38 degrees
  (+-11 mm at the ball) at about 0.7 Hz, undamped as the joints have no friction; without play the arm overshoots
  0.4 degrees and stops. Swing in the last 1.5 s: 2.759 deg with play (play 2.752 deg), 0.0 without.
- Raytraced images at t = 0, 0.1 (on the front flank), 0.34 (on the rear flank after the crossing), 1.52, 2.2 and 4,
  zoomed on both meshes: the teeth touch on either flank without visible penetration, the stage without play fills
  the gap; a ring with internal teeth and a pinion inside drawn and checked.
- Test `TestModels/graphics/involuteGearMeshTest.py`: tooth thickness and internal gap on the pitch circle for 10, 30,
  150 teeth with and without backlash (1e-5 m), the outline of 150 teeth monotonic in the angle, the ring drawn
  closed (CheckTriangleOrientation); the play of the drawn teeth (wheel turned against the fixed pinion until the
  outlines touch, both sides, polygon tests) against InvoluteGearMesh for +4 mm / 0, 0 / 4 mm, +4 mm / 6 mm: 3.0795
  against 3.0773 mm, 4.0020 against 4.0000, 9.0801 against 9.0773 (0.03 to 0.07 %, the chords at maxSteps 250),
  symmetric; the approximation 2*da*tan(alpha); the refusals. Result 5.779880890315486, 0.74 s in the suite.
- Graphics regression reference of InvoluteGear re-recorded (points mean -6.13e-5 -> -3.95e-5, only this object).

<a id="rg6-49"></a>
### RG6.49 — WindowControls.Label: a text updated by a function (2026-12-12, #4101)
Done by a sub-agent in a worktree (wt_RG6.49, branch rg649, venvP315).

- **Found**: the C++ controls (`src/Graphics/RendererControls.h`) knew only Button and Slider, and no element could
  change its text after it was added. The raytracer does not draw the controls at all (only the OpenGL `DrawControls`,
  into saved images with `general.iconBarAndControlsInImages`), so a label is drawn there only.
- **Done (C++)**: a third type `Label` - drawn as a push button (background, frame, centered text), no state, skipped
  by `ControlIndexAt`, so the mouse passes through to the model. `SC.renderer.AddLabel(text, location, fontSize, color,
  backgroundColor, view)` and `SC.renderer.SetControlText(controlID, text)` (any element; a redraw only if the text
  changed). The update: `DrawControls` (render thread) sets `ControlList.labelsDrawn` when it draws a label; the main
  thread, in `PyProcessRendererControlQueue` (called by the solver's idle operations and by `DoIdleTasks`), takes the
  flag and calls the one control user function with the ID of each label and data = [0, 0, 0]. No Python function is
  stored in C++ (a copy of a `py::function` in the render thread would touch reference counts without the GIL). The
  loop redraw -> label function -> SetControlText -> redraw stops by itself, because SetControlText redraws only on a
  changed text. `GetControls`/`SetDictionary`: a label has the keys id, type, view, location, text, fontSize, color,
  backgroundColor (no 'state'); `SetControlState` on a label is refused with a ValueError naming SetControlText.
- **Done (Python)**: `WindowControls.Label(function, location=None, period=0., **kwargs)` - function() returns the text
  (str() of any value; a str gives a fixed text), called at creation, after each frame that shows the label, at most
  once per `period` seconds; `WindowControls.UpdateLabels()` sets all texts now regardless of the period. Delete and
  Clear remove the label functions.
- **New public names** (not given in the task): `SC.renderer.AddLabel`, `SC.renderer.SetControlText`, the argument
  `period` and the method `WindowControls.UpdateLabels`.
- **Check with a real window** (window check script in the out folder, 1024x768, realtime 0.5 s of the spring-mass,
  graphicsUpdateInterval 0.02): the label function was called 62 times (35 at 1600x1000), the final text equals the
  text of the final state; image of the controls with iconBarAndControlsInImages.
- **Test**: rendererControlsTest.py extended (AddLabel, SetControlText, the dict of a label, refused SetControlState and
  unknown ID, WindowControls.Label with a function and with a str, the column position, TypeError for a non-function,
  UpdateLabels after a changed state); result unchanged (-0.5). Example renderWindowControls.py shows the height in a
  label. Docs: GUI.md section *Buttons, sliders and labels*, the pybind descriptions, revisions.md.
- Gates (venvP315): build ok; runTestSuite.py --parallel: 588 test models and 133 mini examples successful, no
  reference changed; pytest and checkAll: see the report.

<a id="rg6-50"></a>
### RG6.50 — WindowControls: larger default elements (2026-12-12, #4102)
Done by a sub-agent in a worktree (wt_RG6.49, branch rg649, venvP315).

- **Found**: the defaults were columnWidth 0.22, rowHeight 0.055 (42 px at 1024x768, 55 px at 1600x1000) and the
  C++ default fontSize 12; all four examples that use WindowControls had already chosen columnWidth 0.3 and rowHeight
  0.07 (serialRobotInteractiveLimits 0.25/0.05). OpenGL screenshots (window check script with
  `general.iconBarAndControlsInImages`, a slider, two buttons and a label, window closes by itself; images
  before_1024.png, before_1600.png, after_1024.png, after_1600.png in C:/DATA/cpp/ClaudeTemp_nosync/wt_RG6.49_out):
  before, the slider text "stiffness = 400 N/m" ran out of the 0.22 column on both sides at 1024x768 and the elements
  were narrow strips.
- **Done**: `WindowControls(SC, columnWidth=0.3, rowHeight=0.07, top=0.25, fontSize=14)`; the new argument `fontSize`
  is the default of every element that is not given its own. Rows are 54 px at 1024x768 and 70 px at 1600x1000; the
  text fits a 0.3 column up to about 18 characters at 1024 px width on the maintainer's display (the slider label above
  touches the left edge at 1024, fits easily at 1600). The C++ defaults of `AddButton`/`AddSlider`/`AddLabel`
  (fontSize 12, location [[0,0],[0.1,0.05]]) are unchanged. top stays 0.25 (the renderer texts end at about 0.13 with
  three lines; the room is for the further lines of the renderer).
- **Not done (finding)**: the text in the elements sits in the upper half of a button (baseline at center + 0.35 font
  size); a text wider than its element is not clipped and runs over the left edge of the window.
- renderWindowControls.py uses the defaults now (was 0.3/0.07/top 0.3). rendererControlsTest.py checks the column
  (0.07 rows, 0.3 width, fontSize 14); result unchanged (-0.5). GUI.md names the defaults; revisions.md says how to get
  the former layout.
- Gates (venvP315): see the report.

<a id="rg6-51"></a>
### RG6.51 — WindowControls.Slider with a logarithmic scale (2026-12-12, #4103)
Done by a sub-agent in a worktree (wt_RG6.49, branch rg649, venvP315).

- **Found**: the mapping between the track and the value is in C++ (`RendererControls::Control::SliderValue` and
  `SliderPosition`), used by the drag, the mouse wheel and the drawing of the knob; a Python-only log slider (a linear
  C++ slider over log10 of the value) would have shown the logarithm in the label, so the scale went into C++.
- **Done (C++)**: `Control::log`; with log the position is (log10 v - log10 min)/(log10 max - log10 min) and the value
  10^(...), clamped to minMax against the round-off of pow (std::pow/std::log10: src/Graphics may use the library
  functions). `state` stays the value itself, so the label, `GetControlState`, `SetControlState` (range check in
  minMax), the user function and the dict are the value. `AddSlider(..., log=False)` - the argument appended after
  `view`, so that positional calls keep working; dict key `'log'` of a slider (GetControls, SetDictionary); log with
  minMax[0] <= 0 raises `ExudynValueError` (a ValueError). The mouse wheel moves the slider by 1/100 (CTRL 1/1000) of
  its track - for a linear slider the same as before (1/100 of the range); the code computed it through the range and
  back to the position, now directly; the texts (pybind description, GUI.md, keyBindings.py) say "of its track".
- **Done (Python)**: `WindowControls.Slider(..., log=False)` passes it on.
- **Checks**: rendererControlsTest.py - AddSlider with log, value 10 in [0.1, 1000] kept as 10, the low end 0.1 set
  exactly, minMax from 0 refused, WindowControls.Slider('damping', [0.1, 20], log=True) with its function; result
  unchanged (-0.5). The position mapping itself is only reachable through the window: window check with
  `Slider('n', [0.1, 30000], value=1500, log=True, format='= {:.4g} rpm')`, OpenGL screenshot log_1024.png: the label
  reads "n = 1500 rpm" and the knob is at 0.76 of the track (expected log10(15000)/log10(300000) = 0.762).
- Example renderWindowControls.py: the damping slider is logarithmic from 0.1 to 20 Ns/m (was linear 0 to 20).
  Docs: GUI.md, pybind description of AddSlider and GetControls, revisions.md.
- Gates (venvP315): see the report.

<a id="rg6-47"></a>
### RG6.47 — Logarithmic axes of the scopes (logX, logY) in OpenGL and the raytracer (2026-12-12, #4099)

Done by a sub-agent in a worktree (wt_RG6.47, branch rg647, venvP312).

- **Found**: both renderers draw the primitives of `ScopePlot::BuildScopes` (pixels of the window), so the whole
  feature lives in `src/Graphics/ScopePlot.cpp`; `GlfwRenderer::RenderScopes` and `Raytracer::DrawScopes` are
  untouched (no conflict with RG4.84 in Raytracing.cpp). The zoom and drag of #3401 map the mouse linearly onto
  `RenderState::ScopeView::range`/`drawnRange`; if these hold the coordinates of the axes (the logarithm on a log axis),
  the mouse code works in log space without a change.
- **Done (settings)**: `VSettingsScope.logX`, `logY` (bool, default False), after `minMaxY`.
- **Done (C++, ScopePlot.cpp)**: `AxisCoordinate` (value, or log10, NaN for <= 0); the ranges (`HorizontalRange`,
  `AddScope`), the bins of a line over time (`CollectCurve`), the drawn range and the zoom override are in axis
  coordinates; the curves and the static items stay in values and are mapped when drawn. `minMaxX`/`minMaxY` are
  values; on a log axis a range with a value <= 0 is fitted to the positive values, margin 5 % in the logarithm,
  a constant signal +-1 %. Over time with `logX` the values from the first positive time. A value <= 0 breaks the
  polyline (`AddBrokenPolyline`, no NaN line), for the sensor lines and the static lines; a static point or text
  with such a value is left out. The ticks are now a list (`Tick`: position, major, label) from `LinearTicks` (the
  former loop, same output for linear axes) or `LogarithmicTicks`: decades, every 1/2/5/10... -th labeled so that
  labels keep 1.2 character heights (vertical) or 1.5 characters between them (horizontal), else the first and the
  last decade; sub-ticks at 2..9 times the decades where 9 and 10 are >= 2.5 px apart, labeled (5, 2, 3, ...) as far as
  they fit when fewer than two decades are labeled; with fewer than two labels, or fewer than three over less than a
  decade, the linear ticks of the values placed at their logarithms. Labels by `TickLabel` as on a linear axis
  (0.001, 100, 1e+05, 1e-05). `ScopeViewSettings` has 10 entries (logX, logY added), so switching resets the zoom.
- **Test** `python/TestModels/graphics/scopeLogAxesTest.py` (new, result 0, 0.05 s; markers switched off): user function sensors y = x^2
  and x - 1 over x = 0.01..100, one scope over the window 480 x 360, raytraced without a window: on log-log axes the
  red line deviates at most 1.8 px from its fitted straight line, slope 2.00 decades/decade (on a linear y axis the
  deviation is > 10 times larger); the grid lines of 0.1, 1, 10 at columns 160, 261, 362 for 159.25, 260.5, 361.75
  expected; x - 1 starts at the grid line of x = 1; a static point at (1, 1) in the center of the plot area, one at
  x = -1 not drawn; the fitted range keeps x^2 straight. Images looked at (out folder): log-log with given and fitted
  ranges, narrow ranges (0.5..3: labels 0.5 0.6 0.7 0.8 1 2 3; 2..2.5: linear ticks), 1e-10..1e10 (every 5th decade),
  a small scope (first and last decade), semilog-y, over time with logX and with timeHistory 1 (3..4 s linear ticks),
  useGrid 2 (sub-grid at 2..9).
- **Not tested without a window**: the zoom and drag with the mouse in log space (GLFW events); the code of the mouse
  is unchanged and acts on the axis coordinates.
- **Docs**: GUI.md (scopes: logarithmic axes, static graphics on a log axis, the zoom reset by logX/logY),
  docs/dev/internals/scope.md (axis coordinates, ticks, static graphics, test), revisions.md (What is new to use).
- Gates (venvP312): build ok; regenerate.py: only the new test page and testModelsIndex.md, VisualizationSettings.md
  and the generated C++/stubs of the two settings, committed with it; runTestSuite.py --parallel: all 596 test models
  and 134 mini examples successful, no reference changed; pytest -n 8 in python/testing: all pass except test_parameterConversion (the record lacked the two new settings; reference rewritten with `parameterConversionRecord.py --record`, only logX/logY of the three scopes added) and solidElementHex20Test.py (4.3e-12 off its reference under -n 8 only; passes alone and in runTestSuite --parallel; unrelated to the scopes); checkAll: only the known solver.py __all__ order.
  Commit b1ff25102 on branch rg647.

<a id="rg4-89"></a>
### RG4.89 — realtime.factor changed during a simulation: the paced time accumulated step by step (2026-12-12, #4097)

Done by a sub-agent in a worktree (wt_RG6.48, branch rg648, venvP313):
- Found: `CSolverBase::FinishStep` (src/Solver/CSolverBase.cpp) waited until `factor * (wall time since the start -
  pauses) >= t - startTime`, so a new factor scaled the whole elapsed wall time at once. The solver reads
  `simulationSettings.timeIntegration.realtime.factor` from the user's settings object at every step (a reference, no
  copy - confirmed by the old build: a pre-step user function changing 4 -> 1 at T/2 made the run stall). Measured
  with the old build, T = 0.8 s, change at T/2: 4 -> 1 took 0.804 s (expected 0.5 s: it stalled until the wall time
  caught up with the scaled one), 1 -> 4 took 0.409 s (jumped ahead, the rest without waiting).
- Done: two members of CSolverBase, `realtimePacedTime` and `realtimeLastWallTime`, reset with `pausedSeconds` at
  the start of SolveSystem; at each step and in the waiting loop the paced time grows by factor times the wall time
  since the last update (pauses excluded as before, #2905), and the solver waits while it is below the simulated
  time. A factor changed by a slider or a user function acts from then on. Being behind the paced time is still made
  up later, as before. Description of `realtime.factor` (definitions/structureDefsSimulationSettings.py): a change
  during the simulation acts from then on.
- Test: new python/TestModels/solvers/realtimeFactorChangeTest.py (result 0, about 1.1 s): an untimed warm-up solve
  (a slow first run would be behind and catch up), then two real-time runs of T = 0.8 s with 100 steps and the factor
  changed by a pre-step user function at T/2, 4 -> 1 and 1 -> 4, both expected 0.5 s of wall time; measured
  0.475-0.521 s and 0.502-0.516 s in 7 runs; bounds 0.44 to 0.68 s (old: 0.804 and 0.409 s). On Windows a sleep of
  the waiting loop overshoots by some ms, at factor 4 this puts the paced time up to 4 times that ahead, which the
  next phase credits (the 0.475 s).
- Gates (venvP313): build ok; regenerate.py a no-op after the commit; `runTestSuite.py --parallel` all 596 test
  models and 133 mini examples pass (realtimeFactorChangeTest 0.495 / 0.504 s under the parallel load), no reference
  value changed; pytest in python/testing without failures; checkAll.py only the known solver.py `__all__` order.
  Commit 81d09173d on rg648.
- Docs: revisions.md "What is new to use", the description of realtime.factor.
- Note: the test takes about 1.1 s in the suite, above the 0.5 s of WORKFLOW §5 (the task asked for < 2 s); it is not
  in SlowTests() (limit 1.2 s). It is a timing test: a heavily loaded machine could push 4 -> 1 above 0.68 s.

<a id="rg6-48"></a>
### RG6.48 — componentNames of sensors in the legends of the scopes and of PlotSensor (2026-12-12, #4100)

Done by a sub-agent in a worktree (wt_RG6.48, branch rg648, venvP313):
- Found: the legend names of the scopes come from `LineName` in src/Graphics/ScopePlot.cpp (sensor name, and for
  more than one component X/Y/Z, XX..XY or `[i]`); PlotSensor builds `name, <OutputVariable><component>` in
  python/exudyn/plot.py (`bearing, UserFunction0` for a user function sensor). The item generator had no type for a
  list of strings.
- Done: a new definition type `TStringList` ('StringList': `std::vector<STDstring>` in C++, typedef in
  src/Utilities/BasicDefinitions.h; a list of str in Python, `List[str]` in the stubs; exchanged as
  `std::vector<std::string>`), written through a new `EPyUtils::FromPython(value, StringList&, context)` in
  src/Pymodules/PyConversion.h: a list or tuple of str, everything else (a single str, None, numbers) an
  `ExudynTypeError` naming `Sensor....componentNames`. `componentNames` (default `[]`) is a parameter of all 8 sensor
  types (definitions/itemDefsSensors.py, DestComp+DestParam next to storeInternal) with `GetComponentNames()`
  (definitions/itemFunctions.py, a virtual of CSensor). Scope legend: with names of the right number,
  `<sensor name>-<component name>` for every component, also for a sensor of one value (`bearing-mu`); otherwise
  as before (`bearing[0]`, `m0.Pos-X`); the over-X part of a line uses the same rule. PlotSensor: `<sensor name>,
  <component name>` instead of `<sensor name>, <variable><component>`; the norm component and data from files or
  numpy arrays unchanged. Length check: in `CSolverBase::WriteSensorsToFile` at the start time (the first evaluation
  of every sensor in a simulation, where the number of values of a user function is known) a different number of
  names raises a ModelError "sensor i: componentNames has n names, but the sensor has m values; give one name per
  value or none"; PlotSensor raises a ValueError for a mismatch between the names and the stored columns; the scope
  falls back to the generated names. The default (no names) is unchanged in both legends - checked in the images and
  in the PlotSensor labels.
- Test: new python/TestModels/graphics/sensorComponentNamesTest.py (result 0, 0.34 s in the suite): default `[]`,
  names stored, a str refused, two names for three values refused at SolveDynamic, PlotSensor labels
  `['bearing, mu', 'bearing, h0', 'bearing, eps', 'mass, PositionY']` (matplotlib), the PlotSensor mismatch error,
  and the scope legend in the raytracer image (960x720, without window): the left edge of the legend at column 207
  for the generated names and for names of the same length, at 115 for long names, 207 again for a wrong number of
  names. Images of the scope looked at (generated `bearing[0..2]`, named `bearing-frictionCoeff..`, `bearing-filmThickness`,
  `bearing-eccentricity`).
- python/testing/parameterConversionReference.txt re-recorded (`--record`): the 8 componentNames parameters added,
  all 15 probes ExudynTypeError (the first build without the FromPython overload gave RuntimeError, as jointTypes
  still does).
- Docs: GUI.md (scope legend), the PlotSensor docstring of `labels`, the parameter description, revisions.md "What is
  new to use".
- Gates (venvP313, 1.14.317.dev1): build ok; regenerate.py a no-op after the commit; `runTestSuite.py --parallel`
  all 595 test models and 133 mini examples pass, no reference value changed; pytest in python/testing: only
  realtimeFactorChangeTest.py failed (the test of RG4.89, registered in the working tree but not yet built; it passes
  in RG4.89); checkAll.py only the known solver.py `__all__` order. Commit 91f1dfa7e on rg648.
- Note: the parameter IDs of `Vshow` of the sensors move by one (componentNames is numbered before the visualization
  parameters).

<a id="rg15-11-5-1"></a>
### RG15.11.5.1 — computeMassMatrixInversePerBody with bodies sharing only fixed coordinates (2026-12-12, #4111)

Done by a sub-agent in a worktree (wt_RG15.11.x, branch rg1511x, venvP315).

- **Found**: the explicit solvers support constraints only as `CoordinateConstraint` to a ground node, eliminated with
  `timeIntegration.explicit.eliminateConstraints = True` (`PrecomputeConstraintElimination` fills
  `eliminatedCoordinates`; any other constraint raises, and with `eliminateConstraints = False` the constraints are
  ignored). With `computeMassMatrixInversePerBody` the mass matrix is not changed for them; instead
  `FixEliminatedCoordinates` overwrites the value, the velocity and the acceleration of each eliminated coordinate in
  every stage and at the end of the step. So the wrong entry of the summed inverse at a shared eliminated coordinate
  never reaches the motion: with lumped masses the free coordinates do not see it at all, and with coupled body masses
  the per-body inverse is already approximate for any eliminated coordinate, shared or not.
- **Criterion chosen**: a coordinate is skipped in `CheckBodiesShareNoCoordinates` if it is in `eliminatedCoordinates`
  and its `CoordinateConstraint` is active at the start of the solver. This is the set the solver itself prescribes, so
  it needs no second recognition of "fixed" (offset 0, factor, marker order); a nonzero offset or an offset user
  function (a prescribed motion) is skipped as well, as it is set by the same code. Not skipped: a constraint inactive
  at the start (`FixEliminatedCoordinates` leaves its coordinate free), and every constraint with
  `eliminateConstraints = False`. A constraint switched off later during the run is not checked again (the check runs
  once at the start).
- **Done (C++)**: `src/Solver/CSolverExplicit.cpp`, `CheckBodiesShareNoCoordinates` marks these coordinates before the
  pass over the bodies and skips them; the ValueError says that only coordinates fixed by a CoordinateConstraint to the
  ground (with eliminateConstraints) may be shared.
- **Docs**: `solver.md` (explicit solvers, the inverse per body), `FEMsolids.md` (what a mesh of several types does not
  take), the description of `timeIntegration.explicit.computeMassMatrixInversePerBody`, `revisions.md` (the #4062 entry
  extended).
- **Test** `python/TestModels/fem/solidFEMMixedMeshSolversTest.py` extended (result unchanged, -0.4317479919836306):
  two Hex8 blocks (0.5 x 0.2 x 0.2, 2 x 1 x 1 cells each) on either side of x = 0, one `ObjectSolidFEM` each with the
  lumped mass, sharing the 4 nodes at x = 0; clamped there, RK44 400 steps, the inverse per body against the system
  inverse: difference 0.0, largest displacement 5.0e-3 (refused before); clamped at x = -0.5 instead, so the shared
  nodes are free: refused, the message names the criterion.
- **Gates (venvP315)**: build OK; regenerate clean after commit; `runTestSuite.py --parallel` all 593 TestModels and
  134 MiniExamples pass; pytest in python/testing passes (serial, no xdist in venvP315; run after the second step); checkAll: only the known solver.py `__all__` order. Commit 07209432d.

<a id="rg15-11-11-1"></a>
### RG15.11.11.1 — The reference configuration of solids with data nodes has zero history (2026-12-12, #4110)

Done by a sub-agent in a worktree (wt_RG15.11.x, branch rg1511x, venvP315).

- **Found**: `ElementHistory` (`CObjectSolidFEM.cpp`) and `CObjectSolidTetrahedron::History` returned for
  `ConfigurationType.Reference` the initial coordinates of the data node (#4085), so the outputs at the points of the
  reference configuration - and `InitialStressFromFunction`, which evaluates there - depended on the initial history:
  the new check below (initial values 1e-3 in the data nodes of a J2 cube) failed with the build before the change.
- **Done (C++)**: `Solids::ReferenceHistory()` in `src/Solids/SolidKernel.h`, a static zero array of
  `maxPoints * maxHistory` values (27 x 48, enough for every element and material); both functions return it for the
  reference configuration and the data node otherwise. No flag; the initial coordinates of the data nodes are
  unchanged and still used by the initial configuration and the solvers. The comments cite #4110. Contacts and
  connectors are not affected (only the two history accessors of the solids are changed).
- **Docs**: the description of `mbs.GetObjectOutputIntegrationPoints` (`definitions/pybindMainSystem.py`: "in the
  reference configuration, the undeformed state, with zero history"), the #4085 entry of `revisions.md` (says what is,
  cites #4110).
- **Test** `python/TestModels/solids/solidInitialStressTest.py`, part (4) extended (result unchanged, 1.10932655): the
  data nodes of the J2 mesh and of its single element set to 1e-3, assembled - `StrainPlasticLocal` of the reference
  configuration 0.0 for both, of the initial configuration 1e-3, the reference stress S0 to 0.0; the data nodes reset
  to 0 before the pulling path. With the build of the previous commit this check failed (1 failed check), with this
  one it passes.
- **Gates (venvP315)**: build OK; regenerate clean after commit; `runTestSuite.py --parallel` all 593 TestModels and
  134 MiniExamples pass; pytest in python/testing passes (serial); checkAll: only the known solver.py `__all__` order.
  Commit db6ba4081.

<a id="rg6-cleanup2"></a>
### RG6 — cleanup review after RG6.47 to RG6.51 (2026-12-12)

Done by a sub-agent in a worktree:
- The changes of the steps reopened after the closing of 2026-12-11 read once more: the logarithmic axes of the scopes
  (RG6.47, ScopePlot.cpp), componentNames of the sensors and the type StringList (RG6.48, the definitions, the
  generators, CSolverBase, plot.py), WindowControls.Label with AddLabel and SetControlText (RG6.49), the larger
  defaults of WindowControls (RG6.50) and the logarithmic slider (RG6.51, RendererControls.h); with GUI.md,
  internals/scope.md, revisions.md, the docstrings, the generated descriptions and the three test models.
  Changed, no reference value moved:
  - ScopePlot.cpp: the label of a decade, `TickLabel(10^u, 10^u)`, was written out four times in LogarithmicTicks:
    `DecadeLabel(u)`; the test "2 times a power of 10" of SubTicks was repeated in the step of the labeled decades:
    `IsTwoTimesPowerOfTen`.
  - RendererControls.h: SliderValue and SliderPosition each chose between the value and its logarithm per term:
    `Control::TrackCoordinate`. The function that gives the text drawn on an element was `RendererControls::Label`,
    since RG6.49 the name of an element type as well: now `DisplayedText`; the comments of `text` and `format` say
    "text" instead of "label".
  - Naming: "label" now means the element; the text of a slider was still its "label" in the descriptions of
    AddSlider, WindowControls.Button/Slider (text, format), GUI.md and revisions.md (RG6.51): now its text.
  - pybindRenderer.py: the description of location, text, fontSize, colors and view, identical in AddButton,
    AddSlider and AddLabel, is one string `controlLookDescription` (the generated text is the same).
  - Texts: internals/scope.md names componentNames in the legend (LineName); GUI.md re-wrapped where the steps left
    lines of up to 190 characters (logarithmic axes, the zoom of the scopes, the user function and WindowControls);
    the header of rendererControlsTest.py re-wrapped and its comment on the labels moved from the slider back to the
    labels.
- Checked and kept: no dead code or leftovers in the changed code; GUI.md, internals/scope.md, revisions.md and the
  docstrings agree on logX/logY, componentNames, labels, the defaults 0.25/0.3/0.07/14 and the log slider; the
  separators of the legends differ by design (scope `bearing-mu`, PlotSensor `bearing, mu`, as the generated names
  before); the issue numbers in internals/scope.md and in C++ comments follow the style of those files; the entry of
  the larger WindowControls defaults stays under *What is new to use* (it changes only the look).
- Proposed (see the report): the vertical place of the text of the elements, the clipping of long texts, the repeated
  warning of a label function that raises, one place for the common sensor parameters in itemDefsSensors.py.
- Gates (venvP314): build; regenerate clean after the commit; suite --parallel 601 and 134 pass, no reference changed
  (scopeLogAxesTest, scopeTest, sensorComponentNamesTest, rendererControlsTest on the raytracer image); pytest
  passes (serial: venvP314 has no pytest-xdist); checkAll (the known solver.py order). Commit 1e55af096 on
  rg6cleanup2.
- Raised: #4123, #4124, #4125, #4126.

<a id="rg4-86"></a>
### RG4.86 — The summary of a module ends at the end of its first sentence, not at an abbreviation (2026-12-12, #4093)

Done by a sub-agent in a worktree: two generators cut a text at its first ". ": `FirstSentence` of
tools/generators/utilityDocsModel.py (the one-line summary of a module in the lists of modules) and
`SplitSummaryDescription` of tools/generators/docstringText.py (the summary line of a docstring in the stubs and in
itemInterface.py; it skipped 'e.g.' only). Both now use the new `FirstSentenceEnd(text)` of docstringText.py: a period
followed by a space ends the sentence unless it follows an abbreviation of a fixed list (e.g., i.e., cf., vs., etc.,
approx., resp., incl., w.r.t., ca., St., Dr., Prof., Mr., Ms., No., Nr., Fig., Eq., Eqs., Sec., Ref., Refs., Chap.,
Vol., pp., al.), a single capital letter (an initial), an ellipsis ('...'), stands alone (the dot product
'(r - point) . r_u') or is followed by a digit. A rule "a lower-case letter after the period does not end the sentence"
was tried and dropped: it joined sentences that start with a parameter name ('... is replaced. scope None is ...').
No page of docs/generated changes (the only module header that hit it, FEM, was reworded in RG16.17.3); the stubs
change in 16 docstrings, all for the better: 'nr. of rows' (MatrixContainer.GetPythonObject), 'GetCoordinates... or
by a node' (HT.SetCoordinatesEP/Rxyz/RotationVector), 'MassMatrix, etc. vectors' (AssembleLTGLists), 'e.g. with
SaveDictToHDF5' (Renderer.GetTexture), 'St. Venant-Kirchhoff' (MeshEvaluator.TangentDirectionalDerivative), the
ellipses of FaceShapeFunctions, RotationMatrix2RotXYZ, GetFlatProgram and the dot products of Curve/Surface
ClosestPoint, ArmConfiguration and MeshEvaluator.GeometricStiffness; in itemInterface.py ObjectJointPrismaticX ('w.r.t. the joint'). Test:
python/testing/test_firstSentence.py (3 tests). Docs: revisions.md, tools/generators/README.md.

<a id="rg4-87"></a>
### RG4.87 — A script that ends with the render window open exits with the exit code of Python, not 127 (2026-12-12, #4094)

Done by a sub-agent in a worktree (wt_render4x, branch render4x, venvP312):
- **Found**: 127 is how a Git bash shows an aborted Windows process: `python -c "import os; os.abort()"` gives 127 in
  the bash and 0xC0000409 (`__fastfail` of the MSVC `abort`) to `subprocess`. The abort comes from the static
  `std::thread GlfwRenderer::rendererThread`: a script that ends without `SC.renderer.Stop()` leaves it joinable (also
  after the user closed the window: only Stop/Start join it), and at the exit of the process the destructor of a
  joinable `std::thread` - in the DLL detach of exudynCPP.pyd, after ExitProcess has ended the thread - calls
  `std::terminate`. Confirmed without a window by a DLL of a few lines (cl /MD) with a static joinable `std::thread`,
  loaded by ctypes: exit 0xC0000409 / 127; with the guard below 0, and 1 for an uncaught ValueError.
- **Done (C++)**: `struct RendererThread : std::thread` (src/Graphics/GlfwClient.h), whose destructor detaches a
  joinable thread; `GlfwRenderer::rendererThread` is one. Start and Stop join as before. The window itself ends with the
  process, as before.
- **Test**: `python/testing/test_rendererExitCode.py` (pytest, a subprocess each): a script that starts the renderer
  and ends without Stop - 0, by `mbs.GetObject(99)` uncaught - 1, by `sys.exit(3)` - 3. Under pytest the window is
  suppressed, so this checks the exit codes but not the render thread; run directly
  (`python python/testing/test_rendererExitCode.py`) it runs the same three scripts with a render window (0.3 s each)
  and prints the codes - **not run with a window** (not allowed for the sub-agent). The maintainer: run it once; before
  the fix the first line would read 0xc0000409.
- **Docs**: revisions.md ("What is new to use"), performanceErrors.md (section "The render window after an error", one
  sentence).
- Commit 26d1aa2d7 on branch render4x. Gates: see RG4.91.

<a id="rg4-88"></a>
### RG4.88 — GetObjectParameter and SetObjectParameter: the note that graphics data cannot be got or set removed (2026-12-12, #4095)

Done by a sub-agent in a worktree: the descriptions of `GetObjectParameter` and `SetObjectParameter`
(definitions/pybindMainSystem.py) said "NOTE that BodyGraphicsData cannot be get or set, use dictionary access
instead"; they now say "for visualization parameters, use a 'V' as a prefix, e.g. 'VgraphicsData' for the graphics data
of a body, a list of graphics dicts" (and the ';;' of SetObjectParameter became ';'). The node, marker, load and sensor
functions carried no such note. Coverage before: GetObjectParameter(..., 'VgraphicsData') in textureTest.py and
itemDictionaryRoundTripTest.py (count only), SetObjectParameter in rendererItemChangesTest.py (no read back).
itemDictionaryRoundTripTest.py now gets the graphics of the ground, sets one `graphics.Sphere`, gets it back (one dict of
type 'Spheres' - graphics.Sphere gives a 'Spheres' dict, not a TriangleList), sets the original list back and compares
it with `Same`; its result (42 items, 0 errors) is unchanged. Docs: MainSystem.md, stubs and pybind_manual_classes.h
regenerated, revisions.md.

<a id="rg4-91"></a>
### RG4.91 — Errors in the drawing of user items in the main thread shown, not dropped (2026-12-12, #4108)

Done by a sub-agent in a worktree (wt_render4x, branch render4x, venvP312):
- **Found**: as the issue says. `VisualizationExceptionHandling` (src/Utilities/ExceptionsTemplates.h) is used for
  the items drawn in the main thread (#3003) - `UpdateMainThreadGraphics` for nodes, objects, markers, loads, sensors,
  and the three loads in CLoad.cpp that evaluate their user function for the drawing - and swallowed every error. It
  also left the cause of the swallowed exception (`SetPendingExceptionCause`) in the thread-local store, where the next
  unrelated exception would have taken it.
- **Done (C++)**: `VisualizationExceptionHandling(f, itemKind, itemNumber)` reports through
  `ReportVisualizationError` (VisualizationSystem.cpp): where the graphics are built without a window
  (`VisualizationSystem::rethrowUpdateErrors`, RG4.85) an error of the model is rethrown, so `GetGraphicsData` and
  `RedrawAndGetImage(useRaytracer=True)` raise it at every call (the user's Python error as it is, e.g. ValueError for a
  load user function, or the ModelError of `UserFunctionExceptionHandling`); otherwise the item is not drawn, the stored
  cause is cleared and the message "<kind> <n> is not drawn, because its drawing raised an error:\n<what>" is shown
  once per distinct message (at most 100) as the warning `renderer.drawingError` (PyWarning in the main thread, so
  counted in `exudyn.diagnostics.warnings` and limited to its maxPrintedEvents; outside the main thread
  `outputBuffer.WriteVisualization` as the render thread does). CTRL-C passes.
- **Found by the gates**: `test_graphicsMiniExamples[MarkerNodeUser.py]` failed with `InternalError: Invalid call to
  CMarker::GetPosition` from `GetGraphicsData`: the `CoordinateConstraint` on a `MarkerNodeUser` is drawn in the main
  thread, and `VisualizationObjectConnectorCoordinate::UpdateGraphics` calls `GetPosition` of every marker, which
  MarkerNodeUser (several nodes) does not have - silently not drawn until now. An `ExudynInternalError` or
  `ExudynNotImplementedError` of a drawing is therefore never rethrown, only shown once (also without a window): an
  item that Exudyn cannot draw must not stop the image. Now: "object 3 is not drawn, because its drawing raised an
  error: Invalid call to CMarker::GetPosition", once over two calls. The drawing of the connector itself not changed
  (finding below).
- **Test** `python/TestModels/graphics/drawingErrorMainThreadTest.py` (new, 0.00 s): a mass point with a
  `LoadForceVector` whose user function raises; 3 calls each of `GetGraphicsData` and `RedrawAndGetImage(True)` raise
  it (before: no error, the load drawn with loadVector); then the user function works and the load has 5 lines in
  `GetGraphicsData`. Result 7. Run alone with a window: the render window open for 1 s with the failing load, the count
  of `renderer.drawingError` printed (1 expected) - **not run with a window**.
- **Docs**: revisions.md ("What is new to use"), performanceErrors.md (section "The render window after an error").
- Commit 91dbc6b67 on branch render4x (RG4.92 d6a79fe92, RG4.87 26d1aa2d7 after it).
- Gates (venvP312, after the three commits): build ok; regenerate.py a no-op after the commits (it added the page of
  the new test model and the index, committed with it); runTestSuite.py --parallel: all 602 test models and 134 mini
  examples successful, one new reference value (drawingErrorMainThreadTest.py 7), none changed; pytest -n 8 in
  python/testing: all pass (exit 0, dots and skips; before the internal-error exception above, MarkerNodeUser.py of
  test_graphicsMiniExamples failed); checkAll: only the known solver.py `__all__` order.
- **Finding, not fixed**: `ObjectConnectorCoordinate` (and probably the other coordinate connectors) draws a circle at
  `GetPosition` of each marker; a marker without a position (MarkerNodeUser) raises InternalError there - now shown as
  a warning. A check of the marker type, or skipping such a marker, would draw the constraint.

<a id="rg4-92"></a>
### RG4.92 — RedrawAndGetImage with the raytracer while a multi-threaded render window runs: no wait for itself (2026-12-12, #4109)

Done by a sub-agent in a worktree (wt_render4x, branch render4x, venvP312), from the code; not reproduced with a window
(not allowed for the sub-agent):
- **Found (code path)**: `RedrawAndGetImage(useRaytracer=True)` -> `MainRenderer::UpdateGraphicsDataWithoutWindow` ->
  `VisualizationSystem::UpdateGraphicsData` in the main thread. With a running multi-threaded renderer
  `RendererIsSingleThreadedOrNotRunning()` is false, so the main thread took the branch of the render thread: set
  `requestUserFunctionDrawing`, then waited 100 x 2 ms for it to be served by `ProcessUserFunctionDrawing` - which only
  the main thread calls, the thread waiting. After 0.2 s: the timeout warning ("timeout for user function drawing ...",
  once), the request reset, the graphics of the user functions (graphicsDataUserFunction, the items of #3003) missing
  from the image. Second, smaller wait: `UpdateGraphicsData` locks the system with `SystemAccessGuard(..., false)`;
  if the render thread holds that lock while it waits for the main thread to draw, the main thread spun without
  serving it, until the render thread's 0.2 s timeout (again the warning, the frame without user graphics). The
  semaphore `requestUserFunctionDrawingAtomicFlag` was not leaked (RG4.85 releases it on an error); the thread-local
  `rethrowUpdateErrors` of RG4.85 is not involved, it only routes errors.
- **Done (C++)**, VisualizationSystem.cpp: the branch that waits is taken only outside the main thread
  (`&& !IsExudynMainThread()`); the main thread calls `ProcessUserFunctionDrawing` directly, as without a running
  renderer. The system lock is taken with `serveDrawing = IsExudynMainThread()`, so the main thread serves the requests
  of the render thread while it waits for the lock, as the MainSystem functions do. Affects every main-thread caller of
  `UpdateGraphicsDataWithoutWindow` while a window runs: `RedrawAndGetImage(True)`, `GetGraphicsData`, `ZoomToItem`,
  the scene size. Without a running renderer nothing changes (that branch was taken already).
- **Test**: no new automated test - the case needs a running multi-threaded window. `raytracerUserFunctionErrorTest.py`
  gets a run-alone part: with the render window open, `RedrawAndGetImage(useRaytracer=True)` again, timed, the red
  pixels of the brick of the user function printed (result unchanged, 7). The suite runs without window: unchanged.
- **To try by hand (maintainer)**: run `python/TestModels/graphics/raytracerUserFunctionErrorTest.py` directly (render
  window of 80 x 60 opens for about 0.5 s, multi-threaded is the default on Windows). Expected: the line
  "with the render window: red pixels ~1457, time ~0.0x s", and no "timeout for user function drawing" line. Before the
  fix: time >= 0.2 s, red pixels 0 (the brick missing), the timeout line once. Also worth a look: the same with a
  solver running in real time and `RedrawAndGetImage(True)` in a pre-step user function (the render thread then holds
  the lock more often, which exercises the serving while waiting).
- **Docs**: revisions.md ("What is new to use").
- Commit d6a79fe92 on branch render4x. Gates: see RG4.91.

<a id="rg4-93"></a>
### RG4.93 — solidElementHex20Test.py differs by 4e-12 from its reference under parallel load (2026-12-12, #4112)

Done by a sub-agent in a worktree (wt_jb26, branch jb26, venvP311):
- Found: the result of solidElementHex20Test.py, solidElementWedgeTest.py and solidElementReducedIntegrationTest.py
  is (failed checks plus) the lowest bending eigenfrequency of a block mesh of 10 x 2 x 2 cells, computed densely
  through numpy (`cholesky`, `inv`, `eigvalsh` of $L^{-1} K L^{-T}$, n = 900 for HEX20). The problem is
  ill-conditioned for the lowest eigenvalue: $\lambda_{max}/\lambda_{min}$ = 2.6e5, cond(K) = 2.5e5, cond(M) = 501;
  the backward error of eigvalsh alone gives a relative error of eps times 2.6e5 / 2 = 2.9e-11 in f (2.9e-12 at
  f = 0.1), and round-off perturbations of the entries of K and M move f by up to 1.5e-11. Measured in venvP311
  (numpy 2.4.6, scipy-openblas 0.3.31, `OPENBLAS_NUM_THREADS` 1, 2, 4, all): Hex20 0.10048010189568 /
  0.10048010189928 / 0.10048010188836 / 0.10048010189664 (reference 0.1004801018923741, up to 4.3e-12 off), Wedge
  up to 1.2e-11 off (0.20808458612901 ... 0.20808458613893 against 0.20808458612671), ReducedIntegration up to 6.3e-13.
  In venvP311 they fail also in the serial part of the suite, so `SerialTests()` (where all three were already) does
  not help: the difference is that of the BLAS route and the environment, not of the parallel load.
- Done: a tolerance that fits the conditioning, factor 2000 of `TestExamplesToleranceFactors()` (1e-10 with the base
  5e-14 of Windows), with the reason; a failed check still changes the result by 1. The three removed from
  `SerialTests()`, which the tolerance makes unnecessary (they run in parallel now). solidElementHex8Test.py and
  solidElementPyramidTest.py stay in `SerialTests()`; they pass in venvP311.
- Gates (venvP311): `runTestSuite.py --parallel` all pass after the three commits (Hex20 3.3e-12, Wedge 1.2e-11,
  ReducedIntegration 6.3e-13 against the tolerance 1e-10); pytest -k solidElement 8 passed; regenerate.py a no-op;
  checkAll.py only the known solver.py `__all__` order. No revisions.md entry: a test tolerance, nothing a user
  meets. Commit 1f3abfd48 on jb26.

<a id="rg26-1"></a>
### RG26.1 — The wedge velocity of a turning bearing, and the description of ObjectJournalBearing (2026-12-12, #4113)

Done by a sub-agent in a worktree (wt_jb26, branch jb26, venvP311):
- Found: `CObjectJournalBearing::ComputeBearingForce` (src/ImplObjects/CObjectJournalBearing.cpp) took the eccentricity
  rate relative to the turning bearing, $v_J - (v_B + \omega_B \times d)$, so $\dot\gamma$ was relative to the bearing,
  but the angular velocity as the global sum $(\omega_J + \omega_B)\cdot a$. Confirmed with the old build (journal at
  the offset [0.5c, 0.3c], Omega = 100 rad/s, short bearing of journalBearingTest.py): fixed bearing, journal at Omega
  F = [-8.870, 2.646, 0] N; journal and bearing turning together at Omega F = [-17.740, 5.293, 0] N (2 Omega instead
  of no force; long bearing [-335.4, 230.3, 0] N); bearing at Omega about a journal at rest [-26.61, 7.94, 0] N (3 Omega
  instead of the force of the fixed bearing).
- Done: the angular velocity is $(\omega_J - \omega_B)\cdot a$, relative to the bearing as the rate already was; the
  wedge velocity $\omega - 2\dot\gamma$ then equals $\omega_J + \omega_B - 2\dot\gamma_0$ of a fixed frame. After the
  fix: turning together 0 (short and long), the bearing turning about the journal at rest gives the force of the fixed
  bearing to 1.8e-15. The `forceUserFunction` gets the same: `angularVelocity` $= \omega_J - \omega_B$ and
  `eccentricity_t` seen from the bearing (convention: everything seen from the bearing, in global coordinates); for a
  fixed bearing nothing changes.
- Description (definitions/itemDefsObjects.py): a connector without constraints, not a revolute joint - only the force
  normal to the axis, the axial motion and the tilting free, to be supplied by other joints or connectors (example
  `ObjectJointGeneric` with `constrainedAxes=[0,0,1,1,1,0]`); the table gives the eccentricity rate as the formula
  relative to the bearing, the attitude rate relative to the bearing and $\omega = (\omega_{m0} - \omega_{m1})\cdot a$;
  a paragraph on the equivalence with the fixed-frame form of Pinkus and Sternlicht; the user function arguments and
  the output Velocity say "seen from the bearing". The user function example takes `abs(w)` in $F_r$, as the built-in
  short bearing. Also docs/manual/theoryContact.md (Journal bearing), docs/dev/design/journalBearing.md section 1,
  revisions.md (What can break a script).
- Test: journalBearingTest.py extended (separate systems, the initial state): turning together, short, long and user
  function, force exactly 0; the bearing turning about the journal at rest against the journal in the fixed bearing;
  the user function gets 75 rad/s for 100 and 25 rad/s. Result 8.7890033780527 -> 11.7890033780527 (+3 checks, the
  existing part unchanged to the bit); the mini example ObjectJournalBearing.py and scopeLogAxesTest.py unchanged.
- Gates (venvP311): build ok; regenerate.py a no-op after the commit; `runTestSuite.py --parallel` all pass except the
  three known solid element models of #4112 (fixed by RG4.93 in the next commit); pytest in python/testing (serially -
  pytest-xdist is not installed in venvP311, so no `-n 8`): only the same three failed; checkAll.py only the known
  solver.py `__all__` order. Commit 9a0fdd9e7 on jb26.

<a id="rg1-9-20"></a>
### RG1.9.20 — The TOC of the type definitions and of the items reference manual sorted alphabetically (2026-12-12, #4121)

Done by a sub-agent in a worktree: the type definitions are one page (docs/generated/cInterface/TypeDefinitions.md),
its TOC entries are the sections of the 22 enumeration types, written in the order of the calls of
definitions/pybindEnums.py (OutputVariableType, then the order of definitions/enumTypes.py). pybindEnums.py now wraps
the two blocks in `DefOutputVariableType()` and `DefEnum(enum)` and calls them sorted by name (case-insensitive), so the
page, the pybind registration in pybind_manual_classes.h and the stubs (stubEnums.pyi, __init__.pyi) follow the
alphabet: AccessFunctionType ... OutputVariableType ... TextureInterpretation. enumTypes.py and the C++ EnumTypes.h keep
their order. The pages of the item kinds (docs/generated/items/*Index.md) took the order of the definition files;
itemDocsEmitter.WriteMarkdownPages sorts the items of a kind by name after the general page (nodeGeneral, ...), which
stays first; materialEmitter.WriteMaterialPages sorts the material types and then the laws (the deliberate grouping
of the page: the materials, then the laws of their groups), each by name. The chapter index itemsIndex.md (the kinds:
Node, Object (Body), ... in the order of the reference) and the chapter index of the Python-C++ interface are kept.
13 index pages change in order only. Build needed (pybind_manual_classes.h). Docs: revisions.md.

<a id="rg4-90-1"></a>
### RG4.90.1 — gearBacklash.py with damped limits of the play (2026-12-12, #4122)

Done by a sub-agent in a worktree (wt_jb26, branch jb26, venvP311):
- Found: the flank contact of the stage with play already had the damping dMesh = 20 Nms/rad (backlashDamping, damping
  ratio about 0.14 of the contact). It cannot stop the swing at the bottom: the servo holds the pinion so that the
  arm hangs in the middle of the play, and the pendulum swings freely between the flanks, its amplitude settling at
  half the play; every flank impact only trims it back to that. Measured: the swing of the arm in the last 1.5 s is
  2.76 deg (play 2.75 deg) with backlashDamping 20 and 2.755 deg with 200 - unchanged. Only a damping that acts inside
  the play settles it.
- Done: a parameter `dPlay` at the top of python/Examples/gearBacklash.py, "damping inside the play (oil, bearings),
  Nms/rad at the wheel", given as `damping` of the ObjectConnectorCoordinateSpringDamperExt of the stage with play
  (it acts always, backlashDamping is added in flank contact); dMesh is described as the damping of the flank contact.
  Default dPlay = 1: the crossings of the play at the start are the same as without it (q/play between -0.54 and
  +0.57 in the first 0.7 s for 0, 1 and 2), the swing decays: in the last 1.5 s 0.47 deg (q within -0.12..+0.06 of
  the play) against 2.76 deg with dPlay = 0; dPlay = 2 gives 0.07 deg. The run is stable (modified Newton, discontinuous
  step control as before). The Details header describes it.
- Raytraced images at t = 0 and t = 4 (no window): both arms 60 deg left at the start, both hanging at the bottom at
  the end, the gears meshing.
- involuteGearMeshTest.py does not run the example (it only cites it); its result is unchanged. revisions.md: the
  entry of #4098 (What can break a script) names dPlay. Gates as RG4.93 (suite --parallel all pass, regenerate.py
  a no-op, checkAll.py). Commit 3ad3341a2 on jb26.

<a id="rg4-94"></a>
### RG4.94 — The text of buttons and labels centered vertically in the element (2026-12-12, #4123)

Done by a sub-agent in a worktree (wt_ctl494, branch ctl494, venvP312):
- **Found**: `DrawControls` put the point of the bitmap text, which is the bottom of the font cell, at the middle of the
  element plus 0.35 of the font size. The cell of the bitmap font (charBitmap64: 47 x 100 pixels for the font size 64)
  is measured from its bottom: the descenders reach down to row 9 ('g', 'j'), the baseline is row 27 (the bottom of
  'H', 'E', 'T'), the capitals reach up to row 81 (the top of 'H'), the highest glyphs to 96 ('|'). So the capitals
  were centered 0.49 of the font size above the middle of the element. The raytracer does not draw the controls, so
  the check needs the OpenGL window: a check script with `general.iconBarAndControlsInImages`, a window that closes
  by itself after one saved image (WindowControls defaults: a slider, two buttons, two labels, a slider with a long
  text), the rows of the dark text pixels measured against the frame of each element. Before: the capitals of 'PUSH'
  and 'HEIGHT' 12.5 to 12.8 px above the middle (1024x768 and 1600x1000, elements 54 and 70 px high), 3.6 px below
  the upper edge at 1024x768; the text of the slider crossed its upper edge by 5 px at 1024x768.
- **Done**: `BitmapFont::GlyphRows(iChar, rowBottom, rowTop)` gives the rows of a glyph; `DrawControls` measures 'H'
  once (static, `capMiddle` = 54 rows of the cell) and places the cell so that the middle of the capitals is at the
  middle of a button or label; the text of a slider at y0 + 0.3 h, the middle between its upper edge and its knob
  (0.6 h; was the cell at 0.36 h). Texts with descenders are centered on their capitals as well, as buttons usually
  do. After: 'PUSH' and 'HEIGHT' -0.3 to -0.7 px from the middle at both sizes (15.6/16.2 px above/below at
  1024x768, 24/25 px at 1600x1000); 'gravity' with its 'g' +2 px (the descender 9.6 px above the lower edge at
  1024x768); the slider text 4 px below the upper edge at 1024x768, 9 px at 1600x1000, its bottom 3.3 / 8 px above
  the top of the knob. Images before_1024/1600.png and after94_1024/1600.png in
  C:/DATA/cpp/ClaudeTemp_nosync/wt_ctl494_out (windowCheck.py, measure.py there).
- No test model: the position is only drawn in the OpenGL window. Docs: GUI.md (the capitals in the middle, of a
  slider above its track), revisions.md.

<a id="rg4-95"></a>
### RG4.95 — Long text of an element drawn in full, not cut off (2026-12-12, #4124)

Done by a sub-agent in a worktree (wt_ctl494, branch ctl494, venvP312):
- **Found**: `DrawControls` centered the text on the element whatever its width, so a text wider than the element
  ran over both edges onto the scene, and in the column of `WindowControls` at the left side of the window it was cut
  off by the window: at 1024x768 the label 'y = -0.5000 m (a label with a long text)' started outside the window (the
  'y = -0.500' missing), the slider text 'stiffness = 400 N/m' lost its 's'. The width of the text counted the bytes
  of the UTF-8 string, not its characters.
- **Done** (the reading of the maintainer's "long text should not be cut off", to be confirmed): the whole text is
  drawn; when it is wider than the element less a margin of 0.25 of the font size on each side, the background and
  the frame of the element grow to the text width plus the margins, centered on the element and shifted into the
  window (at its left edge if the text is wider than the window). The text is centered on the grown background. The
  track and the knob of a slider stay in the location of the element, and the mouse acts on the location only
  (`ControlIndexAt` unchanged). The growth is horizontal only, so it never overlaps the neighbours of a column of
  `WindowControls` (one element per row); an element of another location may be covered, as any later element covers
  an earlier one. The width counts characters (the bytes that start a UTF-8 character, as the icon bar does).
- **Check** (OpenGL window closing by itself, images after95_1024.png and after95_1600.png in
  C:/DATA/cpp/ClaudeTemp_nosync/wt_ctl494_out): the long label is drawn from x = 8 px on a background from 0 to 731 px
  at 1024x768 and at 1600x1000; 'stiffness = 400 N/m' at 1024x768 on a background slightly wider than its column, in
  full; the short texts and the vertical positions of RG4.94 unchanged.
- Docs: GUI.md (a bullet: a text wider than its element), the description of AddButton/AddSlider/AddLabel
  (`controlLookDescription` of pybindRenderer.py), revisions.md. No test model: drawn only in the OpenGL window.

<a id="rg4-96"></a>
### RG4.96 — A label function that raises warns once (2026-12-12, #4125)

Done by a sub-agent in a worktree (wt_ctl494, branch ctl494, venvP312):
- **Found**: after each frame that shows a label, the main thread calls the user function of the controls, and
  `WindowControls._UpdateLabel` calls the function of the label; an exception passed out of it to
  `PyProcessRendererControlQueue`, which made it a `renderer.callbackFailed` warning after every frame.
- **Done**: `WindowControls` keeps per label a dict (function, period, time and text of the last call, failed; was a
  list of three). After a frame an exception of the function is caught: the first one gives one
  `exudyn.diagnostics.Warn('renderer.callbackFailed', ...)` with the ID and the text of the label, the type and message
  of the error ("WindowControls: the function of the label 0 with the text 'ok' raised ValueError: no contact; the
  label keeps its text, and the error is reported again after the function has succeeded"); further errors are
  silent until the function has succeeded once. The label keeps its last text. `UpdateLabels()` raises the error as
  before (it also resets the flag on success). The function is still called after each frame.
- **Test**: rendererControlsTest.py - a label whose function raises: three calls as after three frames give one
  warning (counted in `exudyn.diagnostics.warnings.counts`, printing switched off by `exu.config.suppressWarnings`,
  restored) and keep the text; `UpdateLabels` raises the ValueError; after a success the next error is counted again.
  Result unchanged (-0.5). Docs: GUI.md, the docstrings of Label and UpdateLabels, revisions.md.

<a id="rg4-97"></a>
### RG4.97 — The common parameters of the sensors defined once in itemDefsSensors.py (2026-12-12, #4126)

Done by a sub-agent in a worktree (wt_ctl494, branch ctl494, venvP312):
- **Found**: the 8 sensors (Node, Object, Body, SuperElement, KinematicTree, Marker, Load, UserFunction) each wrote out
  writeToFile, fileName, storeInternal, componentNames and the four access functions GetWriteToFileFlag,
  GetStoreInternalFlag, GetComponentNames, GetFileName - all 8 copies identical (type, destination, default,
  description, implementation). Their places differ: writeToFile and fileName follow the item-specific parameters,
  then outputVariableType (6 sensors), sensorUserFunction (SensorUserFunction) or nothing (SensorLoad), then
  storeInternal and componentNames, and after them forceSources or jointReaction in two sensors. One list appended at
  the end would have changed the parameter order (and with it the constructors, the dicts and the pages).
- **Done**: three functions at the top of definitions/itemDefsSensors.py, `SensorFileParameters()` (writeToFile,
  fileName), `SensorStorageParameters()` (storeInternal, componentNames) and `SensorAccessFunctions()` (the four
  functions), each returning new item objects; each definition unpacks them at the place where the copies stood
  (`*SensorFileParameters(),`). 192 lines become 66. Functions rather than a shared list, so that no item object is
  shared between two definitions.
- **Check**: `tools/regenerate.py`: "regeneration is a no-op"; `git status`/`git diff` after it shows only
  itemDefsSensors.py, so every generated file (C++, pybind, stubs, pages) is byte-identical. No revisions.md entry (no
  change for a user).

<a id="rg26-7"></a>
### RG26.7 — The forceUserFunction of ObjectJournalBearing returns the force and the torque (2026-12-12, #4119)

Done by a sub-agent in a worktree (wt_jb26b, branch jb26b, venvP313):
- Found: the user function got only the eccentricity normal to the axis, its rate, the scalar angular velocity
  $(\omega_J - \omega_B)\cdot a$ and the bearing axis, and returned 3 values; a finite-length or misaligned model needs
  the axial offset, the tilt of the journal and the full angular velocities, and gives a moment.
- Done (decision J8): `forceUserFunction(mbs, t, itemNumber, relativePosition, relativeVelocity,
  angularVelocityJournal, angularVelocityBearing, axisBearing, axisJournal)` returns 6 values, force and torque on the
  journal at its center. `relativePosition` $d = p_{m0} - p_{m1}$ (full 3D), `relativeVelocity`
  $v_{m0} - v_{m1} - \omega_{m1}\times d$ (seen from the bearing, the convention of RG26.1, not projected), the angular
  velocities as global vectors, `axisBearing` the local z axis of marker 1, `axisJournal` the local z axis of marker 0.
  The bearing gets the negative force and the torque $-T - d\times F$ (connector interface: `torques[0] = -T`,
  `torques[1] = T + d x F` in the sign of the left-hand side). `ComputeBearingForce` computes the torque as well (zero
  for the built-in models); the output Force is unchanged; no Torque output (RG26.3). The symbolic user function support
  is generated from the signature (PySymbolicUserFunctionSet.h) and follows it; nothing hand-written for this item.
- Documentation: the user function description and its example (computes eccentricity, rate and angular velocity from
  the new arguments, returns `list(F) + [0,0,0]`; checked against the built-in short bearing at an off-center state,
  equal), the overall and detailed description, docs/manual/theoryContact.md, revisions.md (What can break a script,
  with the conversion of an old user function), docs/dev/internals/contactPrimitives.md, design note section 1.
- Test: journalBearingTest.py: UFshortBearing on the new signature with zero torque reproduces the built-in short bearing
  (9e-18, before the same check); +3 checks: the arguments for a tilted journal (0.01 rad) off the center, also along
  the axis, both bodies moving and turning about three axes, against the marker kinematics, 4.4e-16; a constant force and
  torque on two free bodies of isotropic inertia from rest over 0.1 s: the journal turns at $T t/J$ to 8.7e-7 (the
  integration), the total momentum 0 and angular momentum 6.9e-10 (a missing torque or offset moment on the bearing
  would give 4e-3 or 7e-4). Result 11.7890033780527 -> 14.7890033780527, the rest unchanged.
- Gates (venvP313): build ok; regenerate.py a no-op after the commit; `runTestSuite.py --parallel`: ALL 603 test models and 134 mini examples successful, only journalBearingTest.py changed; pytest
  (serially, no xdist): about 2494 passed, 25 skipped, none failed; checkAll: only the known solver.py `__all__` order.

<a id="rg26-8"></a>
### RG26.8 — GetObjectOutput of connectors in ConfigurationType.Visualization (2026-12-12, #4120)

Done by a sub-agent in a worktree (wt_jb26b, branch jb26b, venvP313):
- Found: `MainSystem::PyGetObjectOutputVariable` refused every connector outside `Current`, because the outputs are
  computed from a `MarkerDataStructure` filled by `ComputeMarkerDataStructure` of the current state. The marker data
  alone are not enough for all connectors: the joints read their Lagrange multipliers by `GetCurrentAEcoordinate`
  (not by the multipliers that the marker data structure already carries), the contacts with a data node read the
  current data coordinates (`ContactPrimitivePoints::OutputVariable`, the sphere and curve contacts), coordinate markers
  fill `vectorValue`, which `VisualizationMarkerData` does not, the torsional spring reads the continuous angle of its
  node, the hydraulic actuator its ODE1 pressures, and `ConstraintEquation` of a constraint on the connector interface
  (`ComputeAlgebraicEquationsConnector`) reads the current system state (found by the test: differences of 1e-15 to
  7e-10 between the lagging visualization state and the current one).
- Done: a connector opts in by `OutputVariablesInVisualization()` (new `ItemFunctionLib` in definitions/itemFunctions.py,
  default false in `CObjectConnector`); for `Visualization` the marker data come from `VisualizationMarkerData` (the
  drawing of the contact forces), the Lagrange multipliers linked to the AE coordinates of the visualization state
  (size checked), the time of the visualization state. `MarkerDataStructure` carries its `configuration` (Current from
  `ComputeMarkerDataStructure`, Visualization from `VisualizationMarkerData`), which the contacts of convex primitives
  use to read their data coordinates. The joints read the multipliers from the marker data in
  `GetOutputVariableConnector` (identical for Current: the same linked vector), `JointGeneric` the time of the offset
  user function from the marker data.
- Available in Visualization (20 items): ConnectorSpringDamper, ConnectorCartesianSpringDamper,
  ConnectorRigidBodySpringDamper, ConnectorLinearSpringDamper, ConnectorGravity, ConnectorDistance, JointRevoluteZ,
  JointPrismaticX, JointSpherical, JointGeneric, JointHelicalZ, JointRevolute2D, JointPrismatic2D, JournalBearing,
  ContactConvexConvex, ContactCylinderCylinder, ContactCylinderTriangle, ContactConeCone, ContactConeTriangle,
  ContactPrimitiveConvex. Refused with a `NotImplementedFeatureError` naming the item: all others - ConnectorCoordinate,
  ConnectorCoordinateVector, ConnectorCoordinateSpringDamper(Ext), ContactCoordinate, ConnectorInterfaceSpringDamper,
  JointInterface, ConnectorReevingSystemSprings (coordinate markers); ConnectorTorsionalSpringDamper,
  ConnectorHydraulicActuatorSimple, ConnectorRollingDiscPenalty, ContactConvexRoll, the sphere, circle, curve and surface
  contacts, ContactCircleCable2D, ContactFrictionCircleCable2D, ContactCurveCircles (node or data coordinates);
  JointCurve, JointCurve2D, JointSliding2D, JointALEMoving2D (node coordinates); JointUser, JointRollingDisc,
  ObjectConnectorUser and the remaining ones not checked. `OutputVariableType.ConstraintEquation` is refused in
  Visualization for all. `Initial` and `Reference` stay refused for connectors.
- Test: connectorOutputsVisualizationTest.py (new, python/TestModels/connectors): 16 connectors of 13 kinds in one
  dynamic simulation; a postStepUserFunction at about every 50th step sets the visualization state to the state of its
  previous call and compares all outputs in Visualization with the Current outputs of that call: 112 pairs of item and
  output, differences exactly 0; ConstraintEquation of the 8 constraints and the three refused connectors
  (ConnectorCoordinate, TorsionalSpringDamper, ContactSphereSphere) raise, Initial raises. Result 124.
- Documentation: the GetObjectOutput description (definitions/pybindMainSystem.py), revisions.md (What is new to use).
- Gates (venvP313): build ok; regenerate.py a no-op after the commit; `runTestSuite.py --parallel` ALL 603 test models
  and 134 mini examples successful, no reference value changed except the new test; pytest (serially, no xdist):
  about 2481 passed, 19 skipped, none failed; checkAll: only the known solver.py `__all__` order.

<a id="rg4-98"></a>
### RG4.98 — The raytracer draws the buttons, sliders and labels, built once for both renderers (2026-12-12, #4127)

Done by a sub-agent in a worktree (wt_rt498, branch rt498, venvP312):
- **Found**: `GlfwRenderer::DrawControls` computed and drew the elements in one OpenGL function (quads, a line loop as
  frame, a GL line as track, the text with `DrawStringWithTextures`); the raytracer had nothing of it, so
  `RedrawAndGetImage(useRaytracer=True)` had the scopes but not the elements, although the description of
  `iconBarAndControlsInImages` said so. The raytracer's `DrawScopes` already drew any `ScopePlot::Graphics` (rectangles
  blended with their alpha, lines, texts in pixels from the bottom left).
- **Done**: `RendererControls::BuildControls` (new `src/Graphics/RendererControls.cpp`, in the vcxproj and
  sources.json) builds the elements of a view as one `ScopePlot::Graphics` - the layout of RG4.94/RG4.95 moved there
  unchanged: background (pressed or toggled on 0.75), the frame as four non-overlapping one-pixel rectangles, a
  slider's track (max(1, 0.04 h) high, alpha 0.5) and knob as rectangles, the text placed by the capital middle of 'H'
  and grown backgrounds for long texts; it sets `labelsDrawn` under the lock as before. `ControlRectangle` and
  `SliderTrack` moved into RendererControls.h (also used by the mouse code). `DrawControls` now only draws the list
  (glOrtho y up, no flip of the font). The raytracer's `DrawScopes` is `DrawPixelGraphics`, called for the scopes and,
  with `iconBarAndControlsInImages` and `isCalledFromMainThread`, for the elements after the scopes: in the window
  OpenGL keeps drawing them over the raytraced frame (sharp at any `imageSizeFactor`, no double blending), so only the
  images made without it get them from the raytracer.
- **Icon bar**: not in raytraced images. It is shown only for the mouse (fold animation, hover, tooltips, second
  layer) and uses GL textures; without a window it would never be shown. In the window it stays in the saved frames
  with the flag, also over a raytraced frame. Documented in GUI.md and the setting descriptions.
- **Check** (raytraced, no window; images controls_on.png, controls_off.png, wc_start.png, wc_end.png in
  C:/DATA/cpp/ClaudeTemp_nosync/wt_rt498_out, probe.py, probe2.py, measure.py): at 640x480 the frame of a button at
  [[0.05, 0.05], [0.35, 0.15]] is exactly rows 24 and 71, columns 32 and 223 in (97, 99, 103) = 0.45 of the
  background, inside (224, 228, 234) = alpha 0.8 over white; 'PUSH' rows 41-53 (middle 47.5, element 48), 'HEIGHT'
  185-197 (191.5 vs 192); the knob at 2.5 of [0, 10] centered at 99.5 px (expected 99.36). WindowControls with a
  scope at the start and the end of a simulation: column, log slider, label text updated, scope drawn under them.
- **Not checked** (no window may be opened): the OpenGL drawing after the change. To check by hand: a window with
  `renderWindowControls.py` and `general.iconBarAndControlsInImages`, the elements as before RG4.98 (the frame now
  one pixel of quads instead of a line loop at +0.5, the track a quad instead of a GL line), the text upright and
  centered; a saved frame with and without the flag; a view with `useRaytracer` shows the elements once (not doubled).
- **Test**: rendererControlsTest.py - a second SystemContainer, 640x480, nothing but a button, a slider and a label:
  the image without the flag is uniform; with it the frame pixels of the button, its blended background, the capitals
  of 'PUSH' and 'HEIGHT' centered within 1 px, the knob of a linear slider at 2.5 of [0, 10] and of a logarithmic one
  at 10 of [0.1, 1000] (the middle of its track, 160 px) within 1 px; with the flag False again equal to the plain
  image. Result unchanged (-0.5).
- Docs: the descriptions of `iconBarAndControlsInImages` and `iconBarStartTime`, of AddButton/AddSlider/AddLabel; GUI.md
  (icon bar, scopes, *Buttons, sliders and labels*, *Software rendering*), internals/scope.md (the shared list, tests),
  internals/raytracer.md, revisions.md.
- Gates (venvP312): build ok (no warnings); regenerate clean after the commit; runTestSuite.py --parallel 602 test
  models and 134 mini examples successful, no reference changed; pytest (xdist) passed, 0 failed; checkAll: only the
  known solver.py `__all__` order. Commit 420229db5 on rt498.
- **Findings**: the 'minimal' list of sources.json lacks ScopePlot.cpp (and now RendererControls.cpp) while
  Raytracing.cpp and GlfwClientExtended.cpp, which are in it, call them - `setup.py --minimal` would not link (not
  tried). A slider without a space in `format` shows 'stiffness2.5' with the default format '{:.3g}'. The raytraced
  renderer text 'Solver finished successfully' ends in '@' (a character the bitmap font of the raytracer lacks?).

<a id="rg4-99"></a>
### RG4.99 — The raytraced text: the mean of the font pixels each pixel covers (2026-12-13, #4129)

Done by a sub-agent in a worktree (wt_fix499, branch fix499, venvP312):
- **Found**: no wrong character and no mapping error. The message is `u8"Solver finished successfully \U0001F642"`
  (CSolverBase.cpp); `GetUnicodeCharacterFromUTF8` maps U+1F642 to glyph 190, the smiley of charBitmap64, the same
  in OpenGL and in the raytracer. `Raytracer::RasterizeCharacter` sampled the 64-pixel font with one source pixel
  per image pixel (nearest neighbour); at the usual 8 to 20 pixels (factor about 0.16 at 1024x768) the thin strokes of
  the smiley (eyes and mouth about 3 font pixels, letters about 6) were hit or missed by chance, so that the face
  turned into an '@'. OpenGL uses GL_LINEAR without mipmaps, which also samples only 2x2 font pixels; not compared in
  a window (none may be opened).
- **Done**: `RasterizeCharacter` takes the mean of all font pixels that an image pixel covers (a box filter over
  `[dx/f, (dx+1)/f) x [dy/f, (dy+1)/f)`, at least one pixel), for RGBA; for a font larger than 64 pixels it is the
  former nearest sample. About 16 to 40 reads per text pixel, not seen in the timings of the suite.
- **Check** (raytraced, no window; C:/DATA/cpp/ClaudeTemp_nosync/wt_fix499_out, probe.py, ink.py; old image
  wt_rt498_out/wc_end.png): the smiley shows its eyes and mouth at multiSampling 1 and 2 (smiley_old_new.png,
  final_crop.png); the letters are anti-aliased, slightly lighter. Ink (the darkening summed over a label 'HEIGHT')
  relative to the area of the font size, 7/10/14 against 28 points: before 0.907/1.013/0.967, now 1.040/1.044/1.019
  (before measured with the minimal build of RG4.101, which has the old Raytracing.cpp).
- **Test**: rendererControlsTest.py checks the ink of 'HEIGHT' at 7 against 28 points within 6 % of the area ratio
  (0.91 before, 1.04 now). Result unchanged (-0.5).
- **Changed result**: raytracerNOGLFWtest.py 0.28116347876044 -> 0.28115402115529 (its 3D text), dated comment in
  runTestSuiteRefSol.py.
- Docs: revisions.md.
- Gates (venvP312, with RG4.100 and RG4.101): build ok; regenerate clean after the commits; runTestSuite.py --parallel
  603 test models and 134 mini examples successful after the one reference above; pytest -n 8 passed (exit 0);
  checkAll: only the known solver.py `__all__` order. Commit f9c026eea on fix499.

<a id="rg4-100"></a>
### RG4.100 — A space between the text and the value of a slider (2026-12-13, #4130)

Done by a sub-agent in a worktree (wt_fix499, branch fix499, venvP312):
- **Found**: `WindowControls.Slider` already had the default `'= {:.3g}'`; the default `"{:.3g}"` was that of
  `SC.renderer.AddSlider` (definitions/pybindRenderer.py and `Control::format` in RendererControls.h).
  `RendererControls::DisplayedText` added a space only when the format had a text before `{}`, so `'{:.3g}'` gave
  'stiffness2.5'.
- **Done**: the default of AddSlider and of `Control::format` is `'= {:.3g}'`, as WindowControls and the examples
  ('= {:.2f} rad'); `DisplayedText` puts a space between the text and the formatted value whenever neither has one,
  so `'{:.3g} Ns/m'` shows 'damping 2.5 Ns/m'. Descriptions of AddSlider, WindowControls.Slider and GUI.md say "after
  the text and a space" and name the default; the example 'q1 = {:.2f}' of AddSlider (which repeated the text) is
  now '= {:.2f} rad'.
- **Check** (raytraced, no window; C:/DATA/cpp/ClaudeTemp_nosync/wt_fix499_out/final_crop.png): 'stiffness = 2.5' with
  the default, 'damping 2.5 Ns/m' with '{:.3g} Ns/m'.
- **Test**: rendererControlsTest.py - GetControls gives the default format '= {:.3g}'; the raytraced image of a
  slider with '{:.3g} m' equals that with ' {:.3g} m'. Result unchanged (-0.5).
- Docs: AddSlider description (Renderer.md, stubs regenerated), WindowControls.Slider docstring, GUI.md,
  revisions.md.
- Gates: see RG4.99 (run together). Commit 99255cb82 on fix499.

<a id="rg4-101"></a>
### RG4.101 — The minimal build links again (2026-12-13, #4131)

Done by a sub-agent in a worktree (wt_fix499, branch fix499, venvP312):
- **Found**: the 'minimal' list of sources.json is not derived: tools/gen_sources.py carries it over from the
  existing file and only checks that it is a subset of 'all' (WORKFLOW.md §2 says so). `setup.py --minimal`
  (`exudev build --minimal --no-install`, in a copy of HEAD in C:/DATA/cpp/ClaudeTemp_nosync/wt_fix499_min, its own
  build/ and dist/) failed to link with 23 unresolved symbols - not only ScopePlot and RendererControls, also IconBar,
  CSolverImplicitRungeKutta, CObjectGenericDAE, CObjectContactSurfaceSurface, CObjectContactCurveSurface,
  CObjectKinematicTree, CMarkerBeamCurve, CNodeUser, CMarkerNodeUser, CMarkerBodyUser, and in a second round
  CObjectANCFCable::ComputeShapeFunctions. The minimal build had not been linked for a while.
- **Done**: the 13 files added to 'minimal' (64 -> 77): src/Graphics/ScopePlot.cpp, RendererControls.cpp, IconBar.cpp,
  src/Solver/CSolverImplicitRungeKutta.cpp, src/ImplObjects/CObjectGenericDAE.cpp, CObjectContactSurfaceSurface.cpp,
  CObjectContactCurveSurface.cpp, CObjectKinematicTree.cpp, CObjectANCFCable.cpp, src/ImplMarkers/CMarkerBeamCurve.cpp,
  CMarkerNodeUser.cpp, CMarkerBodyUser.cpp, src/ImplNodes/CNodeUser.cpp. No #ifdef changed.
  `gen_sources.py --check`: OK (183 sources, 77 minimal).
- **Check**: the minimal wheel links (third round, exit 0); installed with `pip install --no-deps --no-index --target`
  into a scratch folder (venvP312 itself untouched), imported via PYTHONPATH: a mass point on a spring-damper solved
  (y = -0.5) and a raytraced image 1024x768 made. Not checked: the minimal build on Linux; the item list of the
  minimal module.
- Gates: see RG4.99 (run together). Commit f19669be1 on fix499.
- **Finding**: nothing checks that the minimal build links, so it breaks silently whenever a file of the list calls a
  new file; a link of `--minimal` in the release checks (or in `gen_sources.py --check`) would catch it.

<a id="rg26-2"></a>
### RG26.2 — The film boundary of ObjectJournalBearing: the positive pressure over the moving boundaries (2026-12-13, #4114)

Done by a sub-agent in a worktree (wt_jb2623, branch jb2623, venvP313):
- Found: the film forces of Flores et al. integrate the pressure over the fixed half $[0, \pi]$ from the largest gap,
  whatever the squeeze rate. A journal pushed onto the film of a bearing without rotation (pure squeeze) moves
  sideways by 0.116 c in 0.2 s (journalBearingFilmTest.py), from the tangential force $4K\varepsilon\dot\varepsilon/(1-\varepsilon^2)^2$
  of the fixed half. The pressure of both models has the factor $a\sin\theta - b\cos\theta$, the rest positive.
- Done (decision J1): `filmBoundary` of the new enum `exu.JournalBearingFilm`, `FixedPiFilm` (the former formulas,
  unchanged) and `ZeroPressure` (default): the positive pressure over $[\theta_1, \theta_1+\pi]$,
  $\theta_1 = \mathrm{atan2}(b, a)$, short bearing $a = w\varepsilon$, $b = 2\dot\varepsilon$, long bearing (the constants
  of Alshaer and Lankarani 2023: periodic Sommerfeld solution, $p = 0$ at $\cos\theta = 0$ for the squeeze part)
  $a = w\varepsilon/(2+\varepsilon^2)$, $b = \dot\varepsilon$. Re-derived, not copied: the forces in closed form with
  Sommerfeld's substitution $\tan(\delta/2) = \sqrt{(1-\varepsilon)/(1+\varepsilon)}\tan(\theta/2)$, written continuous
  in $\theta$ ($\delta = \theta + 2\arctan((k-1)\sin\theta/((1+k) - (k-1)\cos\theta))$, $k-1$ without cancellation);
  the sin-cos parts by $-\cos^2/(2v^2)$ (short) and $-\cos^2/v$ (long), as differences $-2\varepsilon c_1^3/(1-\varepsilon^2 c_1^2)^{(2)}$.
  The long bearing's antiderivatives of $\cos^2$, $\sin^2$ carry $1/\varepsilon^2$ that cancels (1.8 relative error at
  $\varepsilon = 10^{-8}$, 1e-8 at 1e-4, 2.5e-14 at 0.1, measured against mpmath): below $\varepsilon = 0.15$ a 16-point
  Gauss rule of the smooth integrand (1.3e-15 at 0.15, 1.4e-14 at 0.2); the short bearing needs no switch (polynomial
  in $\cos\delta$). The force is continuous in the state (the integrals are periodic in $\theta_1$ and vanish with
  $(a,b)$), the $|w|$ of #3345 is not needed. New header src/Utilities/JournalBearingFilm.h (`ExuJournalBearing::Film`,
  `Motion`, `SommerfeldAngle`, `ShortBearingIntegrals`, `LongBearingIntegrals`, `FilmForce`), used by
  CObjectJournalBearing.cpp; the Jacobian stays numerical ($p = 0$ at the boundaries).
- Verification (journalBearingFilmTest.py, new): the item's force against a quadrature of the positive pressure of the
  test's own pressure formulas (sign changes found on a grid and by bisection, 100 panels of 20 Gauss points),
  $\varepsilon \in$ {0, 1e-6, 1e-3, 0.1, 0.149, 0.151, 0.4, 0.8, 0.95, 0.99}, 12 motions (both signs of $\omega$, pure
  squeeze of both signs, $\dot\varepsilon/(\varepsilon w)$ up to $\pm 100$, a turning attitude $\dot\gamma$, $\omega = 10^{-3}$):
  largest relative error 1.6e-12 (short, at 0.99; 7.8e-14 at 0.8, 2e-14 below 0.4), long 9.0e-13 at 0.99; pure squeeze
  $|F_t|/|F_r|$ = 1.3e-16; the steady state of ZeroPressure against FixedPiFilm 1.2e-15; the FixedPiFilm squeeze
  tangential force against its closed form 3.2e-14. A journal pushed down onto the film without rotation: ZeroPressure
  stays on the line of the load (1.6e-51 c sideways), FixedPiFilm moves 0.116 c sideways. Result 8.927225565821438.
- References: journalBearingTest.py runs with the new default (the journals reach the same steady states):
  14.7890033780527 -> 15.789003378137934 (dated comment): the eccentricities differ by 8.5e-11 after the transient;
  the user function (the fixed pi-film) is now compared with a new journal with `filmBoundary=FixedPiFilm` (+1 check:
  FixedPiFilm and ZeroPressure float at the same eccentricity, 4e-17 c), and the mirrored journals turning the other
  way agree to 1.5e-17 instead of 1e-4 c (tolerance tightened to 1e-12 c). Mini example ObjectJournalBearing.py
  -7.819684920461297e-05 -> -7.819684920039933e-05 (dated comment). parameterConversionReference.txt recorded
  (filmBoundary).
- Documentation: the item page (the pressures of both models, the moving boundary, FixedPiFilm with the old closed
  forms), the enum page (generated), docs/manual/theoryContact.md, revisions.md (What can break a script),
  docs/dev/internals/contactPrimitives.md section 6, design note section 1.
- Gates (venvP313): build ok; regenerate.py a no-op after the commit; `runTestSuite.py --parallel` ALL 604 test models
  and 134 mini examples successful, changed: journalBearingTest.py and ObjectJournalBearing.py as above, new
  journalBearingFilmTest.py; pytest (serially, no xdist): all passed except test_checkPythonMath, which found
  np.sin, np.cos and np.linalg.norm in the new test - it uses exudyn.cMath now (the same result) and passes; checkAll:
  only the known solver.py `__all__` order. Commit 71a9c673d on jb2623.
  Not done: the two examples of Alshaer and Lankarani (Table 1, the crank-slider), which the design note lists as
  qualitative test cases.

<a id="rg26-3"></a>
### RG26.3 — The friction torque and the outputs of ObjectJournalBearing, OutputVariableType.Info (2026-12-13, #4115)

Done by a sub-agent in a worktree (wt_jb2623, branch jb2623, venvP313):
- Found: the film acted on the journal with its force only; a journal turning in a fixed bearing kept its speed, and
  power loss, friction coefficient or Sommerfeld number had to be computed by the user from the displacement.
- Done (J2): the friction torque on the journal (`ExuJournalBearing::FilmTorque`)
  $M_J = -\frac{\mu\omega R^3L}{c}\left(I_f + \kappa\left(\frac{2\pi}{\sqrt{1-\varepsilon^2}} - I_f\right)\right) - \frac{e}{2}F_t$,
  the Couette shear over the film $[\theta_1, \theta_1+\pi]$ ($I_f = \int R/h\,d\theta = (\delta(\theta_1+\pi) - \delta(\theta_1))/\sqrt{1-\varepsilon^2}$,
  the same Sommerfeld substitution) and, weighted by the new parameter `cavitatedShear` $\kappa$ (default 1, cheap: one
  more term), the cavitated rest, and the moment of the film force; $\omega$ relative to the bearing, $\varepsilon$
  limited by maximumEccentricityRatio. It acts as $M_J$ times the axis on the journal and negative on the bearing with
  the moment of the offset (the connector interface), so the angular momentum is conserved. The pressure $p(\theta)$ in
  one function `ExuJournalBearing::MidplanePressure` (for RG26.5), `MaximumPressure` (72 samples over the film, golden
  section), exposed as `exudyn.cUtilities.JournalBearingPressure`. Outputs DisplacementLocal (in the frame of marker 1),
  ForceLocal $[F_r, F_t, 0]$, Torque, and Info.
- Done (J4): `OutputVariableType.Info`, bit 38 (after ForceCoordinates, before UserType; the comment of the free bits
  updated): the values special to an item, a vector with names. Mechanism of the default names: the definition gives
  `ItemOutputVariable(OVInfo, ..., components=[(name, description), ...])` (required for Info); the generator writes
  `GetOutputVariableComponentNames(OutputVariableType)` into the C object (virtual in CObject, empty by default), the
  component list into the table of the item page, and `outputVariableComponentNames` into `exudyn.types.items`. The
  scope legend takes them by `CSensor::ComponentNamesOrDefault(cSystemData)` (object and body sensors), PlotSensor from
  `exudyn.types` - both only if the sensor has no `componentNames` (RG6.48), which still replace them. Info of
  ObjectJournalBearing: [eps, eps_t, omega, omegaWedge, beta, So, h0, pMax, thetaPMax, powerLoss] - $e/c$ (not limited),
  $\dot\varepsilon$, $\omega$, $w = \omega - 2\dot\gamma$, the attitude angle atan2($F_t$, $-F_r$) of the total force, the
  Sommerfeld number $|F|/(2RL)\,\psi^2/(\mu|w|)$ (0 for $\mu|w| = 0$), $c - e$, the largest midplane pressure and its angle
  in $(-\pi, \pi]$ (0 with a user function), $P = -M_J\omega$.
- Done: `exudyn.machines.SommerfeldNumber` (short: $(L/D)^2\pi\varepsilon/(2s^2)\sqrt{s + (4\varepsilon/\pi)^2}$ as in
  gleitlagerModell.py; long: $6\varepsilon\sqrt{\varepsilon^2 + \pi^2 s/4}/((2+\varepsilon^2)s)$, derived from the steady
  force), `EccentricityFromSommerfeld` (bisection), `AttitudeAngle` (Short, Long, Guembel), `JournalBearingState(mbs,
  objectNumber, configuration)` (parameters, outputs, the Info values by name, friction coefficient, Petroff's
  coefficient, the pressure over the circumference, the steady closed forms). Pre-assembly checks of filmBoundary and
  cavitatedShear <= 1.
- Verification (journalBearingTorqueTest.py, new): the centered journal against Petroff $-2\pi\mu R^3L\omega/c$ (and
  half of it for $\kappa = 0$), both models: 6.0e-15; the torque off the center against a 40-point Gauss quadrature of
  $1/(1+\varepsilon\cos\theta)$ over the film, $\varepsilon$ 0.1/0.6/0.95, five motions (both signs, squeeze, pure
  squeeze), $\kappa$ 1/0.4/0: 6.2e-14; Info of the steady state against the closed forms (attitude angle, Sommerfeld
  number, $h_0$, pMax against a grid of 200001 points, power loss, DisplacementLocal, ForceLocal): 2.7e-10, thetaPMax
  1.3e-5 (the grid); JournalBearingState against Info and its steady forms: 1.5e-13; JournalBearingPressure against
  the pressure of the models (ZeroPressure both models, FixedPiFilm short): 7.0e-16; two free bodies of isotropic
  inertia (journal at 200 rad/s, bearing at rest): after 0.05 s 134.6 and 65.4 rad/s, the total angular momentum
  changes by 7.9e-7 relative, the error of the time integration (2.0e-7 at half the step); PlotSensor labels
  'bearing, eps', 'bearing, powerLoss' from the default names; the scope legend (raytracer image, no window) equally
  wide with the default names and with the same names given. Result 12.999994161657172.
- References (dated comments): journalBearingTest.py 15.789003378137934 -> 15.789005005353138 (polar inertia 100 so
  that the speed changes by 1e-5 in 2 s; the user function of the fixed pi-film returns the friction torque, closed
  form $-2\pi\mu\omega R^3L/(c\sqrt{s}) - e F_t/2$, and still agrees with FixedPiFilm to 2e-14 m);
  journalBearingFilmTest.py 8.927225565821438 -> 8.927348714648161 (the torque turns the dropped journal of
  FixedPiFilm, sideways 0.114 c instead of 0.116 c); connectorOutputsVisualizationTest.py 124 -> 128 (four new
  outputs); mini example ObjectJournalBearing.py -7.819684920039933e-05 -> -8.02141824739392e-05 (the journal slows
  down, its comment says so). parameterConversionReference.txt recorded (cavitatedShear).
- Documentation: the item page (friction torque, Info sections, the outputs), theoryContact.md, revisions.md (What can
  break a script: the torque; What is new to use: Info, the outputs, the machines functions), contactPrimitives.md
  section 6 (the torque, Info and the name mechanism; the stale "sum of the angular velocities" corrected to the
  angular velocity relative to the bearing).
- Gates (venvP313): build ok; regenerate.py clean after the commit; `runTestSuite.py --parallel` ALL 605 test models
  and 134 mini examples successful; pytest (serially, no xdist): all passed; checkAll: only the known solver.py `__all__` order.
  Commit 9de631038 on jb2623 (after 71a9c673d of RG26.2).
- Not done / open: demos/contactPrimitivesShowcase.py (not in the suite) now has journals that slow down by the
  friction torque - to be looked at; the suite reports the event `warnings.renderer.callbackFailed` 0 -> 2 against its baseline
  (a remark, not a failure); the journal bearing tests have no controls, the origin was not traced.

<a id="rg26-5"></a>
### RG26.5 — The drawing of the journal bearing in 3D: the magnified gap, the film and the pressure (2026-12-13, #4117)

Done by a sub-agent in a worktree (wt_jb265, branch jb265, venvP312):
- Found: the real clearance (R/1000) is invisible; the item drew the tube, the journal at its real size and the force
  arrow only (`contact.show.cylinders`, `contact.show.forces`). The color bar of the renderers is drawn only for a
  `contour.outputVariable`, and there is no OutputVariableType of a pressure; `SetModelView(zoom=...)` gives half the
  visible height, not the visible height as its description says (measured: 600 px for 2 zoom).
- Done (decision J5): the new group `visualizationSettings.connectors.journalBearings` (`VSettingsJournalBearings`):
  `gapMagnification` (float > 0, drawn as at least 1, default 1), `showFilm`, `showPressure` (False), `pressureScale`
  (0: the largest pressure as 0.5 R_B), `pressureTiling` ([72, 8]), `pressureRange` ([0, 0]: automatic per frame and
  bearing, [min(0, pmin), pmax]); the item keeps `show` and `color`; the dialog builds the group from the structure.
  `VisualizationObjectJournalBearing::UpdateGraphics`: the journal at the bearing center + k e with the radius
  R_B - k c, k limited to 0.7 R_B/c (at k = 1 the former values bit for bit); the force arrow at the surface of the
  drawn journal; the film as the ring between the drawn journal and the bore (both end faces and the bore, 6
  triangles per facet), colored by `ExuJournalBearing::MidplanePressure` over the region of the film
  [theta1, theta1 + pi] (`FilmStart`), white in the cavitated half; the hill over the film region and the length at
  1.2 R_B + s p(theta, z) - the outer radius of the drawn tube, not 1.1 R_B of the design note, which lies inside the
  tube wall - parabolic over z (short) or constant with end faces (long), flat facets with outward normals. No pressure
  with the forceUserFunction or an inactive connector: the film white, no hill. The force code and the parameters of
  the item are unchanged.
- Colors: `EXUvis::EncodeContourColor` with the range of the bearing, so the renderers take the colors of the color bar
  of `contour` (its colors and alphaTransparency) independently of `contour.outputVariable`. The color bar: new
  `GraphicsData::SetItemColorBar(title, min, max)` (a string literal, reset by FlushData, ranges of several bearings
  joined) and `ItemColorBarData`, used by `GetGraphicsDataStatic` (OpenGL and raytracer) and the overlay condition of
  GlfwClient: if no `contour.outputVariable` is selected, the color bar shows "contour plot: pressure / journal
  bearings, Pa" with the range.
- Checked on raytraced images (no window) of a journal of 10 kg under gravity at 100 rad/s, k = 50, short (L = 10 mm)
  and long (L = 40 mm) bearing, at t = 0.002 s and 0.5 s, axial and oblique views
  (C:\DATA\cpp\ClaudeTemp_nosync\wt_jb265_out\jb_short_*.png, jb_long_*.png): at the start the pure squeeze film
  symmetric to the line of centers below the journal; at the end the journal low right of the center (rotation
  counterclockwise), the film colored from the largest gap in the direction of rotation, white in the other half, the
  hill peaked before the smallest gap; the long bearing's hill constant over the length with its end faces.
- Test journalBearingDrawingTest.py (new, connectors/, 0.2 s): with the defaults 384 triangles and 12 lines, and the sums
  of the triangle points and colors equal to those of the build before the change (34.05486297607422,
  2951.999755859375 short; 111.18193054199219 long) - the defaults draw as before; scale, tiling and range alone
  draw nothing; film 432 and hill 576 triangles (short), 432 and 720 (long), 60 and 30 with tiling [10, 3], 432 and 0
  with a user function; the cavitated half 216 white triangles; the hill from contourColor0 to contourColor4, with
  pressureRange [0, 2 pMax] its largest value at contourColor2; the hill normals outward. Raytraced, orthographic
  along the axis, 600 px: the tube outer radius 0.024 m, the drawn journal at k e = 2.5 mm with radius 15 mm (k 50)
  and at 7 mm with 6 mm (k 1000, limited to 140), all to the pixel; the farthest point of the hill at 0.029980 m
  against 1.2 R_B + s pMax = 0.030 m, its direction 0.73 deg from thetaPMax of Info; the color bar present with the
  pressure and gone with showColorBar False. Result 27.2682 (27 checks and the counts / 1e4).
- Documentation: the settings (generated VisualizationSettings page), the item page (`drawing`, `drawingSettings`,
  the `show` parameter), revisions.md (What is new to use), design note sections 1 and 8 (what is, the deviations);
  GUI.md lists no setting groups, unchanged. Fixed on the way: a TAB in "$p(\theta)$" of design note section 1.
- Also: tools/itemDrawingReport.py reads a setting through a reference to a structure of two levels
  (`settings = visualizationSettings.connectors.journalBearings`), which test_itemDrawing.py needs;
  parameterConversionReference.txt recorded (the six settings).
- Gates (venvP312): build ok; regenerate.py a no-op after the commit; `runTestSuite.py --parallel` ALL 606 test models
  and 134 mini examples successful, no result changed, new journalBearingDrawingTest.py; pytest -n 8: 2476 passed, 25
  skipped; checkAll: only the known solver.py `__all__` order. Commit 749e6d65d on jb265.

<a id="rg26-4"></a>
### RG26.4 — Mixed friction of ObjectJournalBearing: the asperity contact from a transition gap, with friction (2026-12-13, #4116)

Done by a sub-agent in a worktree (wt_jb2646, branch jb2646, venvP313):
- Found: the contact started at $h_0 < 0$ (beyond the clearance) with a linear penalty and had no friction; the
  maintainer's example 3 (gleitlager03_stribeck.py) needed a second bearing object with a bore smaller by the asperity
  height and the friction as a Python load.
- Names: the brief said `frictionCoefficient`, "the same names as the other contacts"; the contact primitives
  (ObjectContactConvexRoll, ObjectContactCylinderCylinder, ... - 20 items) all use `dynamicFriction`,
  `frictionProportionalZone` and `contactStiffnessExponent`; `frictionCoefficient` is only the name of
  ObjectContactFrictionCircleCable2D. Taken: `dynamicFriction` (to be confirmed by the maintainer; a rename is one line
  in the definition).
- Done (decision J3): new parameters `contactStiffnessExponent` (default 1), `transitionGap` $h_{tr}$ (default 0),
  `dynamicFriction` (default 0), `frictionProportionalZone` (default 0.001), after `contactDamping`. Where
  $h_0 = c - e < h_{tr}$ the asperity contact is `ContactPrimitiveForce` of ContactPrimitiveForce.h - the law of the
  contact primitives, one place - with the gap $h_0 - h_{tr}$, the normal $\mathbf u_r$ and a parameter struct of the
  item (`JournalBearingContactLaw`, `ContactImpactModel::Linear`, no data node): $f_N = k_c\delta^{n} + d_c\dot e$ and the
  regularized Coulomb friction of the pressing normal force at the sliding velocity
  $v_s = R_J\omega + \dot{\mathbf e}\cdot\mathbf u_t$ seen from the bearing (RG26.1), tangential at the contact point
  $R_J\mathbf u_r$: the friction force is part of the force on the journal, its moment $R_J F_f$ is added to the torque,
  so the connector interface gives the bearing the negative force and torque with the moment of the offset. No static
  friction. `ComputeBearingForce` gets an optional `ExuJournalBearing::Contact*` (normal force, sliding velocity,
  friction force, power loss; its signature otherwise unchanged for the drawing of RG26.5). Info: `powerLoss` is film +
  asperities, new components `contactForce` and `contactPowerLoss` (12 values). The Torque output includes the asperity
  friction. `exudyn.machines.JournalBearingState`: `frictionTorque` now from the Torque output about the axis of marker 1
  (was $-P/\omega$, nan for a user function at rest), keys `contactForce`, `contactPowerLoss`.
- The default reproduces the former results exactly: with $h_{tr} = 0$, $n = 1$ the law computes
  $-(k_c(e-c) + d_c\dot e)\mathbf u_r$ in the same floating point operations; journalBearingTest.py
  (15.789005005353138), journalBearingFilmTest.py, the mini example and all other models unchanged to the bit.
- Verification (journalBearingMixedFrictionTest.py, new): six states (both directions, squeeze, $n$ = 1.5, inside the
  proportional zone, pure tangential motion of the center): normal force, friction force, its moment, Info against the
  law 7.2e-13; full sliding $|F_f| = \mu_d F_N$ and JournalBearingState 4.1e-13; a journal turning with a bearing body
  in contact: friction, torque and power loss exactly 0; $h_{tr} = 0$ against the former formula 7.5e-13 of F; two free
  bodies without film, a spinning journal bouncing in the clearance: linear momentum 1e-14, angular momentum 6.2e-7
  (time integration, falls with the step; a missing offset moment would be 3e-4), the bearing body spun up to 3.0 rad/s
  by friction alone. Run-up 0.1 -> 3000 1/min in 2 s (parameters of example 3: D = 50 mm, B = 25 mm, psi = 1e-3,
  0.02 Pa s, 5 kN, h_tr = 3 µm, 5e9 N/m, mu_d = 0.1): at 1 1/min mu = 0.0987 = mu_d F_N/F (F_N/F = 0.987), smallest
  mu = 0.00117 at 287 1/min with h0 = 3.01 µm (short bearing theory: h0 = h_tr at 231 1/min), at 3000 1/min mu =
  0.006414, the steady film 0.006414 (2.8e-9). The run-up of 10 s at 1e-4 as example 3: 0.00102 at 246 1/min and
  0.00639 at 3000 1/min - example 3 reports 0.0010 at 241 1/min and 0.0064. Result 10.761723669189694.
- References: journalBearingTorqueTest.py checks the 12 default names of Info (the names given to the sensor
  extended to 12), result unchanged 12.999994161657172.
- Documentation: the item page (overall description, Mixed friction section, Info, parameters), theoryContact.md
  (Journal bearing), revisions.md (What is new to use), contactPrimitives.md section 6 and its test table, design note
  sections 1 and 5 (what is, the names, the numbers against example 3).
- Gates (venvP313): build ok; regenerate.py a no-op after the commit; `runTestSuite.py --parallel` ALL 606 test models
  and 134 mini examples successful; pytest (serially, no xdist): all passed (parameterConversionReference.txt re-recorded for the new parameters); checkAll: only the known solver.py `__all__`
  order. Commit d6b6ab0cd on jb2646.
- Finding: a sensor with fewer `componentNames` than the components of its output gives a different scope legend than
  the default names (found when Info grew to 12 values while journalBearingTorqueTest.py gave 10 names); not
  investigated.

<a id="rg26-6"></a>
### RG26.6 — Temperature of ObjectJournalBearing: Vogel's viscosity and a lumped thermal node (2026-12-13, #4118)

Done by a sub-agent in a worktree (wt_jb2646, branch jb2646, venvP313), after RG26.4:
- Level 2: `viscosityTemperature` [A, B, C] (default zero: constant `viscosity`) gives $\mu = A\exp(B/(T - C))$ with
  $T$ in K, the parameter `temperature` (default 313.15 K). `ExuJournalBearing::VogelViscosity` in JournalBearingFilm.h;
  `GetFilm(configuration)` takes `GetViscosity(configuration)`, so the force, the torque, Info and the drawing use it.
  Throws ExudynValueError if $T \le C$; the preassemble check requires $A \ge 0$ and `temperature` > C without a node.
- Helpers in `exudyn.machines`: `WaltherViscosity(temperature, kinematicViscosity40, kinematicViscosity100)`
  (Ubbelohde-Walther, ASTM D341, ν in mm²/s inside the formula, SI at the interface), `VogelParameters(
  kinematicViscosity40, kinematicViscosity100, density)` -> [A, B, C] fitted exactly at 40, 70, 100 °C,
  `VogelViscosity(temperature, viscosityTemperature)`. Not done: an ISO VG + viscosity index convenience - the
  viscosity at 100 °C of a VI needs the tables of ASTM D2270, not simple; the user gives ν40 and ν100 of the data sheet.
- Level 3: optional `temperatureNode` (NodeGenericODE1, 1 coordinate, reference 0; the pattern of
  ObjectConnectorHydraulicActuatorSimple: GetNumberOfNodes, GetNodeNumber, GetODE1Size, ComputeODE1RHS; the ODE1
  Jacobians numerical through GetAvailableJacobians) with
  $C_{th}\dot T = P_{film} + P_{asp} - (\alpha A)(T - T_{amb}) - \rho c_p Q_s (T - T_{in})$, parameters `heatCapacity`,
  `heatTransfer`, `ambientTemperature` (293.15), `oilInletTemperature` (313.15), `oilDensity`, `oilHeatCapacity`.
  The marker data carry their configuration, so the temperature is read in the configuration being evaluated.
- Q_s verified: the axial flow $h^3/(12\mu)|\partial p/\partial z|$ of the short bearing at both ends over the region
  of positive pressure is $Q_s = R c L\sqrt{(w\varepsilon)^2 + (2\dot\varepsilon)^2}$ (ZeroPressure), $R c L|w|\varepsilon$
  (FixedPiFilm), $\varepsilon\omega R c L$ steady - the brief's formula; the long bearing has no axial flow, $Q_s = 0$.
  `ExuJournalBearing::SideFlow`.
- Found and changed: the film power loss of Info was $-M_J\omega$, which goes negative in a squeeze transient and then
  cooled the node; now the dissipation $-M_J\omega - \mathbf F\cdot\dot{\mathbf e}$ (the film stores no energy),
  unchanged in the steady state. Info has 14 components (+ `viscosity`, `sideFlow`), the new output Temperature;
  `JournalBearingState` keys 'viscosity', 'sideFlow', 'temperature', Petroff with the viscosity in use.
- Verification (journalBearingTemperatureTest.py, new, result 18.67046581832661): ISO VG 46 (ν40 46e-6, ν100 6.8e-6
  m²/s, ρ 870): A = 8.304e-5 Pa s, B = 827.2 K, C = 179.3 K; the data reproduced 5.7e-15, against Walther over
  40-100 °C 9.9e-4; the viscosity in the film exact; the film force at 80 °C / 40 °C = 0.2415; Q_s against the
  quadrature of the axial flow 5.7e-16, the steady form 3.8e-16, long bearing 0; the thermal ODE at fixed load
  (P = 57.05 W, T_ss = 45.34 °C, τ = 15.67 s) against the exponential solution 7.7e-7; a heated bearing at 3000 N
  started at its steady state: T 30 -> 54.6 °C, μ 0.0659 -> 0.0218 Pa s, h0 5.40 -> 3.19 µm, ε 0.730 -> 0.840, the
  heat balance at the end 0.0079 (relative).
- References: connectorOutputsVisualizationTest.py 128 -> 129 (the new OutputVariableType Temperature in the list);
  journalBearingTorqueTest.py: the names given to the sensor extended to 14, result unchanged; all other models and
  the mini examples unchanged.
- Documentation: the item page (overall description, Temperature section, Info, parameters), theoryContact.md,
  revisions.md (What is new to use), contactPrimitives.md section 6 and its test table, design note sections 1 and 7.
- Gates (venvP313): build ok; regenerate.py a no-op after the commit; `runTestSuite.py --parallel` ALL 607 test models
  and 134 mini examples successful; pytest (serially): all pass after two fixes - parameterConversionReference.txt re-recorded for the new
  parameters, np.exp in the test replaced by cMath.exp (checkPythonMath; result unchanged); checkAll: only the known
  solver.py `__all__` order (machines.py `__all__` put into the order of the file). Commit 6192663a5 on jb2646.
- Open: the throw at $T \le C$ ends a simulation if Newton drives the node below C (seen when a heated bearing was
  started from the center with large steps); a clamp would be more robust, not done.

<a id="rg4-102"></a>
### RG4.102 — SetModelView(zoom): half the visible height, the description corrected (2026-12-13, #4132)

Done by a sub-agent in a worktree (wt_fix4102, branch fix4102, venvP312):
- Found: `zoom` is half the visible height everywhere - the OpenGL projection `glOrtho(-ratio*zoom, ratio*zoom, -zoom,
  zoom, ...)` (GlfwClient::SetProjection, the 2D overlay), the raytracer (`Raytracing.cpp`: screen y =
  (y/zoom + 1)/2 * imageHeight, and the inverse), `PixelsToModelViewCoordinates`, the mouse move factor 2 zoom/height,
  the perspective frustum (tan of half the angle = zoom/distance in the model-centric view) and `ZoomForBox` of
  ZoomAll and ZoomToItem. Only the description of `SetModelView` said "the visible scene height"; GUI.md called zoom a
  factor "for the size of the view".
- Decision: the description is wrong, not the code - changing the meaning would move every saved view
  (`SetModelView(zoom=...)` printed by CTRL+F3 and "store model view", stored render states) and every test that sets
  zoom.
- Done: the descriptions of `renderer.SetModelView` and `openGL.initialZoom` and the `zoom` entry in GUI.md say half
  the visible height (in a model-centric perspective view in the plane of the center point; the camera view is
  explained in the table of GUI.md); revisions.md.
- Verified on raytraced images (300x200, a brick of height 1 and width 0.2 at the center, SetModelView(zoom, [0,0,0],
  [0,0,0])): height fraction 1.0 / 0.5 / 0.25 and width fraction 0.1333 / 0.0667 / 0.0333 for zoom 0.5 / 1 / 2,
  exactly 1/(2 zoom) and 0.2/(2 zoom ratio).
- Gates (together with RG4.103, venvP312): build ok, regenerate no-op after the commit, runTestSuite.py --parallel 606
  test models and 134 mini examples ok, pytest -n 8 ok, checkAll ok (known: solver.py `__all__` order). No reference
  value changed by this step.

<a id="rg4-103"></a>
### RG4.103 — The Visualization configuration after a solve without a window is the end state (2026-12-13, #4133)

Done by a sub-agent in a worktree (wt_fix4102, branch fix4102, venvP312):
- Found: the solver writes its state into `PostProcessData::visualizationStateUpdate` only while a renderer runs
  (`CSolverBase::FinishStep` -> `CSystem::UpdatePostProcessData`), and `CData::visualizationState` is copied from it
  only in `VisualizationSystem::UpdateGraphicsData` (render thread, RedrawAndGetImage, GetGraphicsData). Without a
  window the visualization state stayed the one of `Assemble` (initial state), of the last image, or of a user's
  `SetSystemState(..., Visualization)`.
- Done: `CSolverBase::FinalizeSolver`, when `VisualizationIsRunning()` is false, sets under the `accessState`
  semaphore `visualizationState = currentState`, clears `visualizationStateFromUser` (as a solver step with a renderer
  does) and drops a pending older update. One copy of the system state per solve; with a running renderer nothing
  changes (the render thread owns the state). Covers SolveDynamic, SolveStatic and the scripted
  InitializeSolver/SolveSteps/FinalizeSolver; a failed solve, which does not reach FinalizeSolver, is unchanged.
  Descriptions: `ConfigurationType.Visualization` (enumTypes.py) and `GetObjectOutput` (pybindMainSystem.py);
  revisions.md.
- Test: connectorOutputsVisualizationTest.py compares after the solve every compared output in Visualization with
  Current (116 pairs, max. difference 0; before the change the last postStep left the state of t = 0.15 in the
  visualization state). Reference 128 -> 244 (+116, dated comment).
- Gates (venvP312): build ok, regenerate no-op after the commit, runTestSuite.py --parallel 606 test models and 134
  mini examples ok (97 s), pytest -n 8 ok, checkAll ok (known: solver.py `__all__` order).

<a id="rg26-9"></a>
### RG26.9 — A demo of the journal bearing, from the three teaching examples (2026-12-13, #4128)

Done by a sub-agent in a worktree (wt_demo269, branch demo269, venvP313):
- **Demo** python/Examples/demos/journalBearingDemo.py (new): the bearing of the maintainer's teaching examples
  (D = 50 mm, L = 25 mm, c = 25 um, 0.02 Pa s, 5 kN, 20 kg; ObjectRigidBody2D with a prescribed angular velocity) in
  one ObjectJournalBearing - Short, `filmBoundary` ZeroPressure, the friction torque, the asperity contact below
  `transitionGap` 3 um with `dynamicFriction` 0.1 (no second bearing, no Python loads). Drawn by the item
  (`connectors.journalBearings`: gapMagnification 500, showFilm, showPressure, pressureRange [0, 6 p_mean]; the contact
  cylinders transparent, alpha 0.6, and the contour alpha 0.7 so that the force arrows at the smallest gap are seen);
  the theory lines (Guembel, short) as ground graphics. Controls (WindowControls): sliders n (logarithmic, 1 to
  30000 1/min) and F (0.2 to 15 kN); buttons run-up 1..30000 1/min (exponential, 3 s simulated), extra damping
  (toggle), pressure (toggle), clear path, Stribeck scopes (toggle); three labels (n and So, eps and beta, h0 and mu).
  Scopes: the locus e/c (a SensorUserFunction of DisplacementLocal) against the clearance and the lines of Guembel,
  short and long bearing; eps over So (logX) and beta over eps from a SensorObject of OutputVariableType.Info with its
  default component names ('bearing-eps over bearing-So'); with 'Stribeck scopes' mu over n (logX, logY, with
  Petroff) and h0 over n (with the transition gap). 'clear path' sets the timeHistory of the scopes to the time since
  the click and empties the path.
- **Speed**: the ramp is 40000 1/min/s of simulated time at the realtime factor 0.2, i.e. 8000 1/min per second of
  wall time - 8 times the 1000 1/min per wall second of gleitlager02 (5000 1/min/s at 0.2). 0 -> 3000 1/min takes
  0.075 s simulated (0.38 s wall), the journal settles at eps = 0.600 by 0.1 s (0.5 s wall); a step to 1000 1/min
  makes a visible small loop off the quasi-static locus. The run-up follows the short-bearing locus within 0.014 rad
  of beta for 0.05 < eps < 0.85. Computing time 0.5 s per simulated second, so the realtime factor 0.2 needs about
  10 percent of a core.
- **Found**: the sensor traces draw only sensors of OutputVariableType Position; a SensorUserFunction has the output
  type _None, so the magnified path of the journal center cannot be a sensor trace (the premise of decision C6). The
  demo draws the path with a small graphicsDataUserFunction of a ground object (points every 0.5 % of the clearance,
  at most 5000).
- **Found**: the oil whirl at 0.5 kN, 30000 1/min without the extra damper sets in later with ZeroPressure than with
  FixedPiFilm (the orbit eps 0.88 reached after about 1.5 s from rest instead of 1 s); frequency 0.50 of the rotation.
- **contactPrimitivesShowcase.py**: since RG26.3 the friction torque slowed the free rotor from 50 to 30 rad/s in the
  3 s (eps 0.90 -> 0.92). It is now driven by a LoadTorqueVector equal to the friction torque of the film at the
  design state, $(\mu R^3 L\omega/c)\,2\pi/\sqrt{1-\varepsilon^2} + (e/2) W\sin\beta$: at the end 49.97 rad/s,
  eps = 0.900; described in the Details header.
- **Test**: the demos are run by runTestExamples.py (all subfolders of Examples); with
  EXUDYN_SUPPRESS_UI_WINDOW_OPEN the demo sets the slider to 3000 1/min, switches the damper off and runs 0.2 s.
  Raytraced images (no window): start (journal on the asperities, h0 = 2 um), after the run-up (30000 1/min,
  eps = 0.153, beta = 78.8 deg), Stribeck scopes after the run-up (mu_min at about 250 1/min), oil whirl.
- Docs: revisions.md (What is new to use); the generated pages list the demo (ObjectJournalBearing, machines).
- **Teaching examples** (tmp/journalBearing, not tracked; backup in backup_2026-12-12): gleitlagerModell.py uses the
  item's friction torque and mixed friction (the second bearing, the Python force and torque loads and
  FrictionTorqueFilmShort removed), JournalBearingState for the state (configuration Visualization in the drawing,
  no state stored in PreStep), the formulas of exudyn.machines and cUtilities.JournalBearingPressure, and the 3D
  drawing of the item (the 120-line 2D drawing replaced by about 30 lines: spokes, load arrow, path, theory, text).
  No static friction any more (J3). gleitlager02: nRampRate 40000 (was 5000). The results of the texts reproduced:
  example 1 eps = 0.70729, beta = 38.13 deg at 1500 1/min, pressure integral 4999.98 N; the asperity force now peaks at
  1.6 kN (was 1.4: the pure squeeze now drops vertically); example 2 the table (0.920, 0.911, 0.758/34.1 deg,
  0.153/78.8 deg), oil whirl 0.86-0.88 at 0.50 of the rotation; example 3 n_ue = 241 1/min, mu_min = 0.0010,
  mu(3000) = 0.0064, n_ue 103/241/471 and 474/241/103 1/min; mu at 0.1 1/min 0.087 (was 0.15 with static friction).
- Gates (venvP313): build ok; regenerate.py a no-op after the commits; `runTestSuite.py --parallel` ALL 608 test
  models and 134 mini examples successful, no reference value changed; pytest in python/testing (serially, no
  xdist) 2486 passed, 19 skipped, none failed; checkAll only the known solver.py `__all__` order; runTestExamples.py:
  the demo and contactPrimitivesShowcase.py pass, 2 unrelated failures (ffrfRotorWithDisks.py: an empty array after
  the 1 s solver timeout; demos/flexibleBoomNGsolve.py: ARPACK error -9999). Commits bbb57fda3, 931f11e5b on demo269.

<a id="rg4-104"></a>
### RG4.104 — The rotor examples evaluate the steady window before the last stored time (2026-12-13, #4134)

- Found: the examples run on v2-dev failed only on ffrfRotorWithDisks.py. runTestExamples.py stops every solve after
  1 s; the steady run of the reduced body then ended at t = 0.21 s, the window before the planned end time
  steadyTime was empty and `np.max` raised "zero-size array". ffrfBladedRotor.py has the same evaluation and passed
  only because its process timeout came first. demos/flexibleBoomNGsolve.py, which failed in a merge run, passes.
- Done: both examples take the window before the last stored time, `data[-1, 0] - steadyWindow`. For a complete run
  this is the same: the output tables of ffrfRotorWithDisks.py before and after the change are identical (direct run,
  91 s).
- Test: runTestExamples.py, no example failed.

<a id="rg26-cleanup"></a>
### RG26 — cleanup review (2026-12-13)

Done by a sub-agent in a worktree (wt_jb26cleanup, branch jb26cleanup, venvP313):
- The steps RG26.1 to RG26.9 read once more: CObjectJournalBearing.cpp, Utilities/JournalBearingFilm.h
  (`ExuJournalBearing`), the definition of ObjectJournalBearing and of `connectors.journalBearings`,
  `OutputVariableType.Info` with `GetOutputVariableComponentNames` and `CSensor::ComponentNamesOrDefault`, the connector
  outputs in `ConfigurationType.Visualization` (MainSystem.cpp, `OutputVariablesInVisualization`), exudyn/machines.py,
  `cUtilities.JournalBearingPressure`, the six journalBearing*Test.py and connectorOutputsVisualizationTest.py, the demo,
  theoryContact.md, internals/contactPrimitives.md, revisions.md and the design note. Changed, no reference value moved:
  - The drawing took the viscosity of the current state (`GetFilm()` with its default `Current`) for the pressure, while
    the force came from the visualization state: with a `temperatureNode` the film and the hill could be drawn at
    another viscosity than the force arrow. Now `GetFilm(markerData.GetConfiguration())`.
  - "Active and without forceUserFunction" decided in three places whether there is a pressure (Info, the side flow
    of the thermal model, the drawing): `HasFilmModel()`, an item function of the definition.
  - `JournalBearingState` listed the keys of the 14 values of Info in their order a second time, matched by `zip` (a
    value added to Info would have shifted the keys silently): it now takes the order from the component names of the
    definition (`exudyn.types`) with a map name -> key, `zip(strict=True)`. It computed the pressure of an inactive
    connector, which the item does not have (its drawing is white): now zeros, as with the user function. The
    viscosity of the parameters was put into the dict and overwritten by that of Info: removed.
  - The error of a temperature not above C of Vogel names the unit K.
  - The description of `pressureRange`: automatic for any range with pmax not above pmin, as the code does, not only
    for [0, 0].
  - Texts: the header of CObjectJournalBearing.cpp ("a penalty contact beyond the clearance") names the asperity
    contact, the temperature and the drawing; theoryContact.md: the bearing gives the force and the friction torque
    (it said "only the force"), a paragraph on the drawing and the demo, two over-long lines re-wrapped;
    internals/contactPrimitives.md: a bullet on the drawing (`FilmStart`, `MidplanePressure`, `SetItemColorBar`,
    `HasFilmModel`), the tests of the film, the torque and the drawing in the table of tests; the demo said "300 times
    magnified" for its 500.
  - revisions.md: the nine entries of RG26 written as two - *What can break a script* one entry with the film boundary,
    the friction torque, the turning bearing and the user function (the entry of #4113 still said that the user
    function gets `angularVelocity`, which #4119 replaced), *What is new to use* one entry with the mixed friction, the
    temperature, Info, the drawing, the Python functions and the demo (the notes of intermediate development states -
    "JournalBearingState takes frictionTorque from the output Torque", "the power loss of Info includes ..., in the
    steady state it is unchanged" - removed); prose Gümbel, the Python key 'Guembel'.
  - The design note journalBearing.md describes the built bearing and the not-planned advanced bearing: the state
    table, section 1 the simple bearing (no longer "nothing of it is built yet"), section 2 the fixed bugs, 3.1 the
    reason for the moving boundary, 3.2 with what was checked (the two examples of the paper are no test cases: curves
    only), 3.3 the parameters as built, section 6 the outputs and Info as built (no longer "decision J4 for the
    module", "`ComputeItemType.Pressure`?"), section 7 the refused temperature below C, section 8 the path of the
    journal center, section 9 the user function as built, sections 10 and 11 one table each of question, decision and
    step instead of the proposal and the decision tables; the section numbers kept, as the plan, the issues and
    JournalBearingFilm.h cite them.
- Checked and kept:
  - No duplicated formula between C++ and Python beyond the one-line Vogel law (`VogelViscosity` in both, the Python one
    for arrays of temperatures); the Sommerfeld number of Info (from the force and the wedge velocity of the state) and
    `machines.SommerfeldNumber` (the steady closed form) are different quantities by design; the pressure is computed
    in one place, `MidplanePressure`, for Info, the drawing and `cUtilities.JournalBearingPressure`.
  - No dead code or commented-out blocks in the code of the steps; the issue numbers in the C++ comments and in the
    headers of the test models follow the style of those files; the item description follows definitions/README.md
    (raw strings, `$...$`, `ABRV:ODE1`, `####` headings).
  - Names: the Info component names (`eps`, `So`, `omegaWedge`, short for the legends) and the keys of
    `JournalBearingState` (`epsilon`, `sommerfeldNumber`, `wedgeVelocity`) differ by design; the map between them is now
    one place.
  - `GetViscosity` throws for a temperature not above C rather than clamping: C of an oil is near -95 °C, so the case
    is a temperature in °C instead of K, which a clamp would hide; the parameter `temperature` is refused at Assemble.
  - A sensor with fewer `componentNames` than values is refused at the start of the solver (CSolverBase, #4100) and
    by PlotSensor; a scope falls back to the generated names. Nothing to do.
  - The ISO VG / viscosity-index helper stays not built (design note section 7): `VogelParameters` takes the
    viscosities at 40 °C and 100 °C, which the data sheets give; the viscosity index needs the tables of ASTM D2270.
  - The sensor traces draw sensors of `OutputVariableType.Position` only (`GetSensorsPositionsVectorsLists`); a
    `SensorUserFunction` has the type `_None`, so decision C6 ("a sensor user function can magnify the trace") does not
    hold - the demo draws the path by a `graphicsDataUserFunction`. Recorded in the design note, proposed as an issue.
- Probed: an inactive bearing gives `JournalBearingState` a zero pressure; a bearing with a `temperatureNode` draws the
  film and the hill without a window (`GetGraphicsData`); the error at 100 K names K.
- Gates (venvP313): build; regenerate clean after the commit; suite --parallel 608 and 134 pass, no reference changed
  (the six journalBearing tests and connectorOutputsVisualizationTest at their references); pytest passes (serial:
  venvP313 has no pytest-xdist); checkAll (the known solver.py order). Commit 5bbaaa81f on jb26cleanup.
- Raised: #4135 the sensor traces of a user sensor (RG4.105), #4136 the planar bearing as the mini example (RG4.106),
  #4137 the size of Info checked against its component names (RG4.107).

<a id="rg4-106"></a>
### RG4.106 — The planar journal bearing as the mini example of ObjectJournalBearing (2026-12-13, #4136)

- Decided by the maintainer (2026-12-13, "do the next 3 suggested steps"): suggestion D1 of journalBearing.md
  section 11.
- Done: the mini example is the planar journal, `NodeRigidBody2D` and `ObjectRigidBody2D` with `MarkerBodyRigid`, the
  same load, start and bearing as the 3D body before; the overall description says that a planar journal has no axial
  motion or tilting to be supplied. The design note records D1 as decided.
- Test: the mini example ObjectJournalBearing.py, -8.02141824739392e-05 -> -8.021494411272222e-05 (1e-5 relative: the
  3D body with Euler parameters is integrated with other coordinates).

<a id="rg4-108"></a>
### RG4.108 — The force arrows of ObjectJournalBearing on the line through the journal axis (2026-12-13, #4138)

- Found (maintainer: "the forces seem to be at the wrong place - too much off the axis"): the arrows of
  `contact.show.forces` met at the surface of the drawn journal in the direction of the smallest gap, while the force is
  turned from it by the attitude angle; at eps = 0.5 (short bearing, force (-7.1, 9.6) N for the eccentricity along x) the line of the arrows passed
  the axis at a distance of 0.8 R. The
  pressure is normal to the journal, so its resultant passes through the axis.
- Done: the arrows lie on the line of the force through the axis of the drawn journal and meet at its surface on the
  side of the pressure, `positionJournal - radiusJournal*force/|force|`; nothing drawn for a zero force (as
  `DrawContactForce` does). The item description and the design note (section 8) say so. Checked on raytraced images
  along the axis before and after (gapMagnification 50): the red arrow ends at the journal surface near the smallest
  gap and points to the axis.
- Test: journalBearingDrawingTest.py, the point sums of the defaults (which draw the forces) recorded again, and a check
  of the arrows alone for both models: every point within the arrow radius of the line through the axis, the arrows
  meeting at R - c; 27.2682 -> 29.2682.

<a id="rg4-105"></a>
### RG4.105 — Sensor traces of user sensors and other sensors of three values (2026-12-13, #4135)

Done by a sub-agent in a worktree:

- Found: `GetSensorsPositionsVectorsLists` (VisualizationSystemContainer.cpp) accepted a trace sensor only if its
  `OutputVariableType` contains Position; a `SensorUserFunction` has `_None` and was never drawn, also when listed.
  The vector and triad sensors are read only inside that branch, paired by the index of the list, so a sensor
  accepted as position gets them as well. The stored rows were already checked for 4 columns (time, x, y, z).
- Done: a sensor listed in `listOfPositionSensors` is accepted whatever its type, if its rows have 4 columns; without
  a list the Position sensors only, as before. The descriptions of `listOfPositionSensors` and `showPositionTrace`,
  introductionBasics.md (traces paragraph), revisions.md (*What is new to use*), the design note journalBearing.md
  (section 8 and C6 in section 11).
- Demo: journalBearingDemo.py draws the path of the magnified journal center as the trace of a user sensor
  `[500 e_x, 500 e_y, zFront]` instead of the `graphicsDataUserFunction` and the path list in PreStep; 'clear path'
  sets `traces.timeSpan` with the scopes' `timeHistory`. Raytraced images of the old and the new demo at t = 0.05 s
  and t = 1 s (3000 1/min, damping off) are the same picture: 46 and 55 of 810000 pixels differ, along the path,
  which the trace draws with every stored row (writePeriod 5e-4) where the old path took points 0.5 % of the
  clearance apart.
- Test: sensorTraceUserFunctionTest.py (graphics): a mass point on a circle of 10 mm, a user sensor of the position
  magnified 20 times; on the raytracer image the listed user sensor is a circle of 160 px (expected 160), without a
  list only the Position sensor (8 px) and no user trace, both listed 8 px and 160 px, a listed user sensor of 2 values
  is not drawn, and a velocity vector sensor paired with the user sensor is drawn at the magnified position. The trace
  lines are not part of `SC.renderer.GetGraphicsData()` (they are added in the raytracer and in OpenGL only), so the
  test counts pixels instead of lines.

<a id="rg4-107"></a>
### RG4.107 — The size of Info from the number of its component names in the definition (2026-12-13, #4137)

Done by a sub-agent in a worktree:

- Found: only ObjectJournalBearing has `components` in an `ItemOutputVariable` (Info, 14 names). Its C++ wrote
  `value.SetNumberOfItems(14)` and `value[0]` ... `value[13]` by hand; a name added to the definition without its value
  would have given a scope falling back to `Info[i]` and PlotSensor raising, nothing checked it.
- Done: the generator (itemHeaderEmitter.py) writes, for every output variable with component names,
  `static constexpr Index numberOfComponents<Variable>` into the computational class, next to the generated
  `GetOutputVariableComponentNames` (CObjectJournalBearing.h: `numberOfComponentsInfo = 14`). The bearing collects its
  values in one array `info[]`, `static_assert`s its length against that constant and sizes the output by it - a name
  forgotten in C++ or a value too many is a compile error, with no cost at run time. The docstring of
  `ItemOutputVariable` names the constant. A run-time check in the sensor or in `GetObjectOutput` was not needed.
- Test: test_inspectOutputVariables.py reads every output variable of every MiniExample and now also compares its
  length with the component names of `exudyn.types` (a 15th name appended there gives "14 values, 15 component
  names"); a new test asserts that every item with component names has a MiniExample, so the check reaches it.
- Gates (venvP313): build OK; regenerate.py changes only CObjectJournalBearing.h; runTestSuite.py --parallel: 608 test
  models and 134 mini examples successful, no reference value changed; pytest all passed; checkAll only the known order of `__all__` in solver.py.

<a id="rg4-109"></a>
### RG4.109 — A text wider than its element drawn beyond the frame, the frame keeping its size (2026-12-13, #4139)

Done by a sub-agent in a worktree (wt_rg4109, branch rg4109, venvP314):
- **Found**: since RG4.95 `RendererControls::BuildControls` grew the background and the frame of an element to a text
  wider than it (text width plus 0.25 of the font size on each side), centered on the element and shifted into the
  window. The maintainer decided on 2026-12-13 that the frame keeps the size given by the user.
- **Done**: the background and the frame are drawn at the location of the element only. The text is still drawn in
  full, centered on the element and shifted into the window if it would leave it (the long label at the left edge
  starts at x = 0); it runs beyond the frame onto the scene. Vertical position unchanged (centered; of a slider between
  the top and the knob), the track, the knob and the mouse area are the location as before. **Readability**: a text
  that runs beyond the frame gets a halo - the text drawn 8 times in the background color of the element (with its
  alpha), offset by d = max(1, round(fontPixels/16)) pixels in the 8 directions, under the text in its color. Inside the
  frame the halo is almost invisible (background color on background), outside it is a thin light outline: black text
  stays readable on the default light scene, on the blue model and on a dark background (looked at on raytraced
  images, longSliderDark3.png: the slider text over the dark scene background readable). A text that fits gets no halo,
  so all earlier images are unchanged.
- **Test**: rendererControlsTest.py, raytraced 640x480: a label 'HEIGHT OF THE MASS IN METERS' at x 192 to 384: the
  top and bottom rows of the frame are frame color from 192 to 384 and the plain image outside (the grown frame of
  RG4.95 would fail it); the dark text pixels reach from column 145 to 429, centered on 288 within 2 px. Result
  unchanged, -0.5.
- **Check** (raytraced, no window; images in C:/DATA/cpp/ClaudeTemp_nosync/wt_rg4109_out): longLabel.png (a label at
  the left edge and a button at the right edge with long texts, both kept in the window), longSlider.png (a long slider
  text and a short one), longSliderDark.png, longSliderDark2.png, longSliderDark3.png (dark scene background).
- Docs: GUI.md (the bullet on a text wider than its element), `controlLookDescription` of pybindRenderer.py (AddButton,
  AddSlider, AddLabel), the revisions.md entry of #4124 now describing the text beyond the frame (#4124, #4139).
- Gates (venvP314): build ok; regenerate clean (only line-ending churn, which git normalizes); runTestSuite --parallel:
  ALL 608 TestModel and 134 MINI EXAMPLE tests successful; pytest and checkAll see the report.

<a id="rg6-52"></a>
### RG6.52 — The icon bar settings in visualizationSettings.iconBar, the icon bar not in images by default (2026-12-13, #4143)

Done by a sub-agent in a worktree (wt_rg652, branch rg652, venvP312), 2026-12-13:

- **Found**: the icon bar had four settings in `visualizationSettings.general` (`iconBarScaling` 0.7,
  `iconBarFoldDistance` 20 px, `iconBarTimeout` 300 ms, `iconBarStartTime` 5000 ms), and one flag,
  `general.iconBarAndControlsInImages` (default False), put both the icon bar and the buttons, sliders and labels into
  the saved images of the window (OpenGL: drawn before `SaveImage`) and the controls into the images the raytracer
  makes without a window (`Raytracer`, `RTS.isCalledFromMainThread`). The scopes were in every image anyway.
- **Deprecation mechanism**: a deprecated member (`cFlags=SFDeprecated`, `deprecated=Deprecated(since, expires)`,
  description = new path from the top structure) forwards to ONE target, also into another group (C++ getter/setter
  through `backlink`, the dictionary list of `DictionariesGetSet.h` for `SetDictionary`, the deprecation page, the
  stubs, `exudev scripts`). The generator drops a member at the first regeneration in its expiry year
  (`expDate <= yearStr` in `structureHeaderEmitter.py`), so `Deprecated('1.14.363', 2028)` keeps the names through
  2027 - one year; with 2027 they would be gone in January 2027.
- **Done**: new group `visualizationSettings.iconBar` (`VSettingsIconBar`): `scaling`, `foldDistance`, `timeout`,
  `startTime`, `showInImages` (default False); and `visualizationSettings.controls` (`VSettingsControls`) with
  `showInImages` (default True). `general.iconBarScaling`, `iconBarFoldDistance`, `iconBarTimeout`,
  `iconBarStartTime` forward to `iconBar.*`; `general.iconBarAndControlsInImages` forwards to `iconBar.showInImages`
  only - the mechanism has one target; the controls are in the images by default now, so `True` gives the images as
  before, and `False` (the former default) now has the controls in the images, which is the intended new default.
  `view0..3.window.showIconBar` stays per view; its description says the look and timing are those of `iconBar`.
  `GlfwRenderer::Render` draws the controls and the icon bar each before or after `SaveImage` by its own flag; the
  raytracer draws the controls with `controls.showInImages`.
- Uses updated: `GlfwClientExtended.cpp`, `GlfwClient.h` (comment), `Raytracing.cpp`, the descriptions of
  `AddButton/AddSlider/AddLabel`, `docs/manual/GUI.md` (icon bar, scopes, controls, software rendering),
  `docs/dev/internals/scope.md`, `journalBearingDemo.py` (its `iconBarAndControlsInImages = True` removed: the
  controls are in the images by default, the icon bar is no longer wanted there), `revisions.md` (What can break).
- Test: `rendererControlsTest.py` switches `controls.showInImages` (defaults checked; the plain raytraced image now
  with `controls.showInImages = False`); `test_iconBar.py` +2 tests: the defaults of `iconBar`/`controls`, each former
  name forwards both ways, warns once per session (after `exu.special.deprecations.Reset()`), is counted twice in
  `exu.diagnostics.deprecation.counts`, and `SetDictionary({'general': {'iconBarTimeout': 777}})` reaches
  `iconBar.timeout`. The icon bar itself is drawn by OpenGL into a window only, so "icon bar in the image" is not
  testable without a window. `parameterConversionReference.txt` re-recorded (the members moved from
  `VisualizationSettings.general` to `.iconBar`/`.controls`, 9+/4-).
- Gates (venvP312): build OK; regenerate clean after commit; `runTestSuite.py --parallel` ALL 609 TestModel and 134
  mini example tests successful, no reference value changed; pytest -q in python/testing 2486 passed, 20 skipped, 0 failed; `checkAll.py` only the known
  solver.py `__all__` order.

<a id="rg6-53"></a>
### RG6.53 — visualizationSettings.controls: the look of WindowControls, the controls and scopes in images (2026-12-13, #4144)

Done by a sub-agent in a worktree (wt_rg652, branch rg652, venvP312), 2026-12-13:

- **Found**: `WindowControls.__init__(columnWidth=0.3, rowHeight=0.07, top=0.25, fontSize=14)` and in `_Location` a
  hard-coded left edge 0.01 and gap 0.01; `SC.renderer.AddButton/AddSlider/AddLabel` had `fontSize=12.` and colors
  None -> `RendererControls::Control` defaults `[0,0,0,1]` and `[0.85,0.87,0.9,0.8]`. `RendererControls` hard-codes
  the frame (0.45 of the background), the pressed shade (0.75), track and knob proportions - internal geometry, not
  offered as settings. The scopes were in every image (OpenGL `RenderScopes` before `SaveImage`, the raytracer always).
- **Done**: `visualizationSettings.controls` (`VSettingsControls`, beside `showInImages` of RG6.52): `fontSize` (14),
  `textColor` ([0,0,0,1]), `backgroundColor` ([0.85,0.87,0.9,0.8]), `left` (0.01), `top` (0.25), `columnWidth` (0.3),
  `rowHeight` (0.07), `rowGap` (0.01). The five lengths are `TReal` (double), so that the positions of
  `WindowControls` stay the former ones to the bit (float32 0.07 would shift every row by 3e-10 and break the exact
  check of rendererControlsTest). `MainRenderer::AddControl` fills a missing `fontSize`, `color`, `backgroundColor`
  from `controls` when the element is added (the arguments of AddButton/AddSlider/AddLabel `fontSize` now `float |
  None`, default None); `WindowControls(columnWidth=None, rowHeight=None, top=None, fontSize=None, left=None,
  rowGap=None)` reads the settings when an element is added (`_Setting`); a given argument wins.
  `controls.showInImages` now also covers the scopes: OpenGL draws `RenderScopes` after `SaveImage` with False (the
  overlay projection is still set there), the raytracer leaves them out of the images made without the window; a
  window with the raytracer keeps them in its frames (OpenGL does not draw over the raytraced frame), as documented.
- **Look**: all examples use WindowControls with font 14 and the former geometry -> unchanged (raytraced images of a
  default and a changed `controls` checked). The only change: a direct `AddButton/AddSlider/AddLabel` without
  fontSize has 14 instead of 12 points (no example does this; revisions.md says so).
- Docs: GUI.md (scopes, look of the elements, WindowControls column), internals/scope.md, the descriptions of
  AddButton/AddSlider/AddLabel and the docstring of WindowControls; revisions.md (What is new).
- Test: rendererControlsTest.py - the scopes (a ground node with a stored position sensor, scope0) are in the
  raytraced image with `controls.showInImages` and not without; an element added without look takes `controls`
  (14/black/grey before, 20/red/blue after changing the settings), a given look wins; a WindowControls column from
  `controls` (left 0.05, top 0.1, rowGap 0.03, columnWidth 0.2) with its `rowHeight` argument 0.1 and fontSize 20 from
  the settings. Result unchanged (-0.5). `parameterConversionReference.txt` re-recorded (+3 rows for the new members).
- Gates (venvP312): build OK; regenerate clean after commit; `runTestSuite.py --parallel` ALL 609 TestModel and 134
  mini example tests successful, no reference value changed; pytest -q in python/testing 2486 passed, 20 skipped, 0 failed; `checkAll.py` only solver.py
  `__all__` order.

<a id="rg10-38"></a>
### RG10.38 — Authorship and AI use in the file headers (2026-12-13, #4018)

Done by a sub-agent in a worktree (wt_ai1038, branch ai1038b from v2-dev c50fdafb4, venvP315); the wording decided by
the maintainer on 2026-12-10, the roles and the special cases on 2026-12-13. A first run on an older v2-dev (branch
ai1038) was not merged; its script was taken over and extended. The list of files for the review:
`C:\DATA\cpp\ClaudeTemp_nosync\RG10.38_fileList.md`.
- **The commits**: since 2026-09-09 all commits of Claude Code carry the trailer `Co-Authored-By: Claude` (one,
  9874f8a60, only inside its subject line by a quoting slip); without it are 4 of the maintainer and 11 of Sebastian
  Weyrer (proposals and fixes, 2026-10-29 to 12-02); two of his commits carry the trailer (Claude Code used by him).
  No commit before 2026-09-09 has it.
- **The criteria** (`tools/aiUseHeaders.py`, one `git log -M --name-status` since 2026-09-09, merges excluded):
  created = the commit adding the file has the trailer, unless the header has an older date or says "split from
  x.cpp" / "moved from x.h" (then modified: the package exudyn.FEM, the pybind definitions, CSystemAssemble.cpp, old
  test models, ...); modified = a commit with the trailer changed the content (36 files only moved are none). Only
  hand-written .h, .cpp, .py under src/, python/, tools/, definitions/; generated files are left out.
- **The roles**: created - `Johannes Gerstmayr (Maintainer / Prompting)`, `AI-use: Implemented by Anthropic Claude
  Code`; modified - every mention of the maintainer in the author line gets `(Original implementation / Maintainer /
  Prompting)`, and his co-authors `(Original implementation)`, one for names in a row (`M. Pieber, K. Ntarladima,
  R. Winkler (Original implementation) and J. Gerstmayr (Original implementation / Maintainer / Prompting)`), or
  `(Original co-implementation of the X)` where the line said what they did (`Stefan Holzinger (Original
  co-implementation of the Ansys import utilities)`, Joachim Schöberl for NGsolve);
  other authors' lines are kept, `AI-use: Modified by Anthropic Claude Code`; C++ writes `Gerstmayr Johannes`. A
  table `exceptions` in the script (25 entries) holds the rest: NGsolveLinearFEM.py (Joachim Schöberl (Original
  co-implementation)), mainSystemExtensions.py ("and others (see functions)"), the MSD2024Gerstmayr scripts and the 11 definition files (derived from older files: modified), the ROS 2 examples and
  rosInterface.py (`Martin Sereinig, Peter Manzl (Original implementation for ROS 1), Johannes Gerstmayr (Maintainer /
  Prompting)`), the 7 ANCFThinPlate test models (`Michael Pieber (Design / Prompting)`, Implemented by),
  createFFRFReducedOrderObjectTest.py (Sebastian Weyrer, `Assisted by`), PortableMath.cpp (the port said in its
  details), and 4 lines kept that name the maintainer only as helper, source or editor.
- **Counts**: 1505 files - created 879 (C++ 120; Python: test models 489, testing 100, tools and definitions 77,
  examples 45, library 41, performance models 7), modified 625 (C++ 215; Python: examples 183, test models 131,
  library 46, tools and definitions 39, performance models 7, testing 4), assisted 1. 30 headers without an author
  line got one in their style; two more had one the first run did not recognize (`// Author:` in
  symmetricBasisBenchmark.cpp, `@author:` in the docstring of autoGenerateHelper.py). Left out: 585 generated
  .h/.cpp/.py, 1257 Markdown and 2915 other files touched by Claude Code.
- The script writes the author and AI-use lines in the syntax and alignment of the file (`# AI-use:   ` in Python,
  `* @AI-use\t\t` in C++), keeps line endings, encoding and dates, and is idempotent also over the wording of the first
  run (a second `--write` writes nothing); `--cases` shows every author line that changes other than by the plain
  rule. The AI-use field is recognized only as a field (`AI-use:` or `@AI-use`), not in a text about it.
- **Rule and check**: CODING_STYLE.md section 7 states the three AI-use values and the four roles (`Maintainer /
  Prompting`, `Original implementation`, `Design / Prompting` - the form recommended for a contributor who designs and
  prompts, `Original co-implementation`); CLAUDE.md one line under "The common way"; tools/checkAll.py fails on a C++
  or Python file changed by a commit with the trailer without an AI-use line of the three values (about 2.5 s; skipped
  without history or in a shallow clone). The documentation of the Python library shows the AI-use field of the module
  headers (`AI-use` in the header tags of utilityDocsModel.py).
- Gates (venvP315): build OK (comments only); regenerate.py: 889 generated files changed (the header lines in the
  pages of examples, test models and library modules, and the line numbers of the source links of shifted library
  functions), committed, then a no-op; runTestSuite.py --parallel: all 604 test models and 134 mini examples pass, no
  reference changed; pytest (serial) exit 0; checkAll: the new check OK, the known solver.py `__all__` order only.
- Commits on ai1038b: 548891a12 (script, rule, check), 5a2187158 (the headers), 92c107a1c (the regenerated pages); after the
  maintainer's decision on the co-authors: 6d9c66be7 (rule), 24fb3b244 (39 headers), 7a72297df (25 regenerated pages).

<a id="rg26-10"></a>
### RG26.10 — The film transparent like the pressure, a gap against depth fighting (2026-12-13, #4145)

Done by a sub-agent in a worktree (wt_rg2610, branch rg2610, venvP314):
- **Found**: the cavitated half of the film was drawn with `EXUvis::white` (alpha 1), the colored parts with
  `contour.alphaTransparency` (default 1; the demo set 0.7) - so in the demo the white half was opaque, the colored
  half transparent. The depth fighting came from two pairs of coinciding surfaces with the bearing tube of
  `contact.show.cylinders`: the bore of the film (radius R_B) on the bore of the tube (R_B), and the foot of the
  pressure hill (radius 1.2 R_B where p -> 0: at both ends of the film region and, for the short bearing, at the two
  ends of the length) on the outer surface of the tube (1.2 R_B). Raytraced images with surfaceGap 0 show the jagged
  boundary of the hill on the tube; with 0.01 it is gone.
- **Done**: two settings in `connectors.journalBearings`: `alphaTransparency` (float, default 1: the look of the
  colored parts with the default contour.alphaTransparency 1 stays; the film, its white part included, and the hill
  use it in place of `contour.alphaTransparency`, which the bearings no longer read) and `surfaceGap` g (float, default
  0.01, relative to R_B): with `showFilm` the bore of the tube is drawn at (1+g) R_B (the film keeps R_B, as the drawn
  clearance k c can be smaller than g R_B: with k = 1 it is R_B/1000), and the hill starts at (1.2+g) R_B. The defaults
  (no film, no hill) draw as before: the reference sums of the defaults unchanged. Description of the item drawing,
  `drawingSettings` (contour.alphaTransparency replaced by the two new ones), journalBearing.md section 8 and
  revisions.md updated; the demo sets `jb.alphaTransparency = 0.7` instead of `contour.alphaTransparency`.
- **Test** journalBearingDrawingTest.py: four checks more (the foot of the hill at (1.2+g) R_B; all colors of film and
  hill with alpha 0.4; with film and tube no tube point at R_B and the tube bore at (1+g) R_B; with surfaceGap 0 the tube
  bore at R_B again), the defaults of the two new settings in the defaults check, the image check of the farthest hill
  point at (1.2+g) R_B + s pMax: 29.2682 -> 33.2682.
- **Images** (raytraced, C:\DATA\cpp\ClaudeTemp_nosync\wt_rg2610_out): before_*.png, after2610_*.png (alpha 0.7: the
  white part now transparent, the tube seen through), opaqueGap0_*.png against opaqueGap_*.png and
  crop_angle_gap0_vs_gap.png (alpha 1: the jagged hill boundary of the coinciding surfaces, and without it).
- **Checked**: the degree sign in the demo label 'beta=...°' is drawn by the bitmap font (UTF-8 C2 B0 -> glyph 174, a
  superscript 0), seen on a raytraced image with iconBarAndControlsInImages (label.png).

<a id="rg26-11"></a>
### RG26.11 — The pressure colors from the range of contour, pressureRange removed (2026-12-13, #4146)

Done by a sub-agent in a worktree (wt_rg2610, branch rg2610, venvP314):
- **Checked**: `connectors.journalBearings.pressureRange` is not in v1.14.6 (`git show v1.14.6:definitions/structureDefsVisualizationSettings.py`
  has no journal bearing settings at all): removed without deprecation, its entry in revisions.md edited.
- **Done**: the colors of the film and the hill follow the range of the contour plot: `contour.automaticRange` (default
  True) - automatic per frame and bearing, [min(0, pmin), pmax] of the sampled midplane pressure, as before; False -
  `contour.minValue` to `contour.maxValue` [Pa], beyond it `contourColorMin`/`contourColorMax` (EncodeContourColor as
  for any contour value). The color bar shows the range used (SetItemColorBar, the ranges of several bearings joined).
  `contour.reduceRange` is not used: the automatic range is that of the frame, which is what reduceRange=True (its
  default) gives; growing the range over the frames would need a range stored per bearing across FlushData (the
  generated V-class has no place for it) - not cheap, said in the descriptions. `contour.minimumRelativeRange` is not
  applied either (the automatic range starts at 0, so a nearly constant field does not occur).
  The class description of VSettingsJournalBearings, the item drawing text and `drawingSettings` (pressureRange out,
  contour.automaticRange, minValue, maxValue in), journalBearing.md section 8 (row removed, a paragraph on the range),
  revisions.md (the drawing entry, citing #4146). The demo: `contour.automaticRange = False`, `minValue = 0`,
  `maxValue = 6 p_mean` in place of `pressureRange = [0, 6 p_mean]`.
- **Test** journalBearingDrawingTest.py: the pressureRange checks with contour.minValue/maxValue, one check more
  (maxValue = 0.5 pMax: contourColorMax on the hill, contourColor0 still at the boundary): 33.2682 -> 34.2682.
  parameterConversionReference.txt re-recorded (pressureRange out; alphaTransparency, surfaceGap in with RG26.10).
- **Image**: after2611range_angle.png (contour range 0 .. 1.2e5 Pa fixed: the color bar shows 0 .. 1.2e5).
- **Teaching files** of the maintainer in tmp/journalBearing (untracked; backup in backup_2026-12-13): gleitlagerModell.py
  contour range instead of pressureRange, `jb.alphaTransparency = 0.7` instead of contour.alphaTransparency, the node
  basis drawn (nodes.show, drawSimplified=False, showBasis, basisSize 0.8 R); 1/min -> rpm in all texts; the speed
  sliders from 10 rpm (gleitlager01 linear 10..3000, gleitlager02 logarithmic 10..30000 as the demo; gleitlager03,
  Stribeck, keeps 0..1000 for the mixed friction at low speed); Gleitlager_Exudyn.md likewise, with a sentence on the
  transparency, the fixed color range and the turning basis. All three run without window.

<a id="rg6-53-1"></a>
### RG6.53.1 — The icon bar settings in general.iconBar, the controls settings in interactive.controls (2026-12-13, #4147)

Done by a sub-agent in a worktree (wt_rg6531, branch rg6531 from v2-dev 877d8d4c3, venvP312), 2026-12-13:

- **Found**: a deprecated member can forward into a sub-structure of its own group: its description is the path
  from the top structure (`general.iconBar.scaling`), and the generator writes `backlink->general.iconBar.scaling`
  as for any path with a dot (`DeprecatedForwardsInStructure` is False). A sub-structure must be defined before the
  structure that holds it (C++ member by value); `VSettingsGeneral` was the first definition of the file, with the
  forward declaration of `VisualizationSettings` and the section text of the page.
- **Done**: `VSettingsIconBar` is now the first definition of `structureDefsVisualizationSettings.py` (it takes over
  `appendToFile=False`, the forward declaration and the section text; on the generated page its section comes before
  `VSettingsGeneral`, as `ContourAdvanced` before `Contour`), member `general.iconBar`; `VSettingsControls` moved
  before `VSettingsInteractiveAdvanced`, member `interactive.controls` (after `advanced`). The top-level members
  `iconBar` and `controls` are gone without deprecation (never released). `general.iconBarScaling`,
  `iconBarFoldDistance`, `iconBarTimeout`, `iconBarStartTime`, `iconBarAndControlsInImages` forward to
  `general.iconBar.*` with `Deprecated('1.14.363', 2027)`: dropped at the first regeneration in 2027, so not in the
  release 1.15. Defaults unchanged (controls.fontSize 12, rowGap 0.005 of the maintainer). The description of
  `controls.top` and the `WindowControls` docstring say that with the contour color bar `top` must be about 0.5,
  depending on the aspect ratio and the font sizes.
- Uses updated: C++ `GlfwClient.cpp`, `GlfwClientExtended.cpp`, `Raytracing.cpp`, `MainSystemContainer.cpp/.h`,
  `GlfwClient.h` (comments); `interactive.py`; the descriptions of AddButton/AddSlider/AddLabel
  (`pybindRenderer.py`); `GUI.md` (also the stale defaults 14 points / gap 0.01 there corrected to 12 / 0.005),
  `internals/scope.md`; `revisions.md` 1.15 entries of #4143/#4144 rewritten (the sentence "the defaults are the
  former values, so that the examples look as before" was no longer true after the maintainer's defaults: the text of
  WindowControls is 12 instead of 14 points, the gap 0.005 instead of 0.01). The settings dialog shows both
  sub-structures (`GetDictionaryWithTypeInfo` has `general.iconBar` and `interactive.controls`, none at the top).
- Test: `rendererControlsTest.py` with the new paths (result unchanged, -0.5); `test_iconBar.py`: no top-level
  `iconBar`/`controls` attribute or dictionary key, `GetDictionary`/`SetDictionary` through `general.iconBar` and
  `interactive.controls`, the former names forward to `general.iconBar.*` and warn with the new name.
  `parameterConversionReference.txt` re-recorded (8 rows renamed to `VisualizationSettings.general.iconBar` /
  `.interactive.controls`).
- **Investigated** (the maintainer: "the controls settings have no effect, top had none at all"), measured with
  raytraced images and `GetControls()` without a window: set before the elements are added, all eight settings act;
  set after, none (image identical to the bit, locations and look unchanged), and so none while the window runs or
  from the settings dialog: `WindowControls` computes the absolute location and `AddControl` copies the look into each
  element when it is added. `journalBearingDemo.py` passes `top=0.4`, which wins over the setting - hence "top had no
  effect at all". Proposal (not implemented) in `proposal_controlsPosition.md`: `interactive.controls.offset`
  applied by `ControlRectangle` at every frame (draw, raytracer, mouse) and dragging the panel with the right mouse
  button over an element (free today), the offset written back into the setting; optionally later the column laid
  out by the C++ and the look read at draw time.
- Gates (venvP312): build OK; regenerate clean after commit; `runTestSuite.py --parallel` ALL 609 TestModel and 134 mini
  example tests successful, no reference value changed; pytest -q in python/testing 2486 passed, 20 skipped, 0
  failed; `checkAll.py` only the known solver.py `__all__` order. Commit 3b9b3b6b6 on branch rg6531.

<a id="rg4-110"></a>
### RG4.110 — A link check of the minimal build (2026-12-13, #4140)

Done by a sub-agent in a worktree (wt_rg4112, branch rg4112, venvP314):

- Found: no static check is reliable. The full build's object files reference every item (the minimal build
  differs by `EXUDYN_MINIMAL_COMPILATION`), so their undefined symbols say nothing about the minimal set, and the
  C++ symbols cannot be resolved from the sources without the compiler. Only a link proves it. `exudev build
  --minimal` existed but builds in the repository's build/ and dist/ and installs.
- Done: `exudev minimal [--env]` copies what setup.py builds from (the files of an sdist: setup.py, pyproject.toml,
  sources.json, version.txt, README.rst, LICENSE.txt, MANIFEST.in, src, include, libs, python/exudyn,
  tools/generators) to `tmp/minimalBuild`, builds the wheel there with `EXUDYN_MINIMAL_CPP_FILES=1` and without the
  fast module, installs nothing, and removes the copy after success (a failed one stays for inspection).
  `exudev release` runs it after its readiness check. Not in the commit gates: it takes 93 s (copy 1 s, 77 files
  compiled and linked 90 s). Documented in tools/exudev/README.md, the parser help and WORKFLOW.md §2 (the paragraph
  on the minimal list: run it by hand after adding a source that a file of the minimal list calls).
- Check: the minimal build links now (wheel built, 93 s). With src/Graphics/IconBar.cpp removed from the minimal list
  it fails after 34 s with LNK2001 for `IconBar::DrawIcon`, `Name`, `Tooltip`, `AddIconTextures` and LNK1120, which
  the quiet output shows; sources.json restored afterwards.
- Test: test_exudev.py `testMinimalBuildsInAScratchCopyAndReleaseRunsIt` pins the plan (scratch cwd, the minimal
  and no-fast variables, the copied paths exist, nothing installed, Release calls Minimal).
- Finding: when the output of exudev is redirected to a file on Windows, a linker message with a non-cp1252
  character (the German "aufgelöst" of MSVC arrives as U+FFFD) makes the driver's print raise UnicodeEncodeError;
  with PYTHONIOENCODING=utf-8 or in the console it is fine. The same holds for `exudev build`.
- Gates (venvP314): build OK; regenerate.py clean; test_exudev.py 25 passed; checkAll as known; the full suite of
  RG4.112 unaffected (driver change only).

<a id="rg4-112"></a>
### RG4.112 — The sensor traces in GetGraphicsData (2026-12-13, #4142)

Done by a sub-agent in a worktree (wt_rg4112, branch rg4112, venvP314):

- Found: the trace lines are already built in one place, `Raytracer::SensorTraceLines` (Raytracing.cpp), which
  OpenGL (`GlfwRenderer::RenderSensorTraces`) and the raytracer call; `MainRenderer::GetGraphicsData` read only the
  graphics data list of the systems. The lines carried `itemID = -1`.
- Done: `GetGraphicsData` calls `SensorTraceLines` for the main view and appends its lines to `lines`; each trace line
  now carries the item ID of the sensor that drew it (position sensor for the trace, vector and triad sensor for
  their lines), so the item is `[mbs, ItemType.Sensor, sensor]` instead of `[-1, 0, -1]`. The ID is not used for
  drawing by OpenGL (traces are drawn outside the selection pass) nor by the raytracer (it compares only with the
  static-object IDs), so the images do not change. No duplicated trace construction. Description of
  `GetGraphicsData` (definitions/pybindRenderer.py) and revisions.md (*What is new to use*).
- Test: sensorTraceUserFunctionTest.py counts the lines of each sensor in `GetGraphicsData()` besides the pixels: a
  trace has stored rows - 1 = 63 lines (listed user sensor; Position sensor without a list; both listed 63 + 63; a
  listed sensor of 2 values 0), the current velocity vector 1 line of the velocity sensor. Reference value unchanged
  (0).
- Gates (venvP314): build OK; regenerate.py clean after commit; runTestSuite.py --parallel 609 + 134 passed, no
  result changed; pytest in python/testing all passed; checkAll as known.

<a id="rg4-111"></a>
### RG4.111 — The labels in an image without a window show the current values (2026-12-13, #4141)

Done by a sub-agent in a worktree (wt_rg4111, branch rg4111, venvP311):
- Found: of what the issue lists, only the labels were stale. The journal, the film, the force arrows and the path
  trace of journalBearingDemo.py at t = 0.3 s are the end state: an image at t = 0.0005 s (eps 0.917, journal straight
  down, contact force from below) and one at t = 0.3 s (eps 0.600, beta 46 deg, the journal down to the right, the film
  force vertical against the load, the dark blue path trace from the bottom to the journal center) differ as the
  states do; a bisection over the PreStep (SetObjectParameter, the settings of the scopes and traces), the sensor user
  functions and the controls changed nothing but the state. The image at 0.3 s was read as the start because the
  labels said n = 0, eps = 0.920 and the path trace is thin and partly over the theory lines. The labels: the texts of
  `WindowControls.Label` are set by the control user function, which `PyProcessRendererControlQueue` calls only for an
  active GLFW renderer after a frame that drew a label (#4101); `RedrawAndGetImage(useRaytracer=True)` without a window
  draws the labels (#4127) but no one asked for their texts, so they kept those of their creation.
- Done: `MainRenderer::UpdateLabelsWithoutWindow(viewID)`, called by `RedrawAndGetImage(useRaytracer=True)` when no
  renderer is active and `controls.showInImages` is True, after the graphics update and before the raytracer: it calls
  the control user function with [0, 0, 0] for each label of the view, as a frame of the window does. The loop with the
  error handling (a warning, `renderer.callbackFailed`) is `PyCallControlUserFunction` in rendererPythonInterface.cpp,
  shared with `PyProcessRendererControlQueue`. With a window nothing changes (its frames update the labels).
  Descriptions: `AddLabel` and `SetControlUserFunction` (pybindRenderer.py), `WindowControls` and its `Label`
  (interactive.py), GUI.md section of the controls; revisions.md.
- Test: rendererControlsTest.py, after the simulation: with `controls.showInImages` False an image leaves the label
  'y = -0.500 m', with True it shows 'y = -0.700 m' for the coordinate -0.2 set in Current; before the change the label
  stayed at -0.500 (1 error, result 0.5). Reference unchanged (-0.5).
- Images: journalBearingDemo.py to 0.3 s without a window, raytraced: labels 'n=3000rpm, So=0.637',
  'eps=0.600, beta=46.3°', 'h0=10.00um, mu=0.0064' with the end state of journal, film, arrows and path trace.
- Gates (venvP311): build ok, regenerate no-op after the commit, runTestSuite.py --parallel 609 test models and 134 mini examples ok (97 s), pytest ok,
  checkAll ok (known: solver.py `__all__` order).

<a id="rg16-17-4-1"></a>
### RG16.17.4.1 — A reduced link between two interfaces in a joint chain at large deflection against ObjectSolidFEM (2026-12-13, #4105)

Done by a sub-agent in a worktree (wt_rg1617, branch rg1617, venvP313); test and documentation, no library change.

- **The model** (`python/TestModels/ffrf/ffrfHyperReducedLinkTest.py`, new): a TET10 bar 1 x 0.1 x 0.1 (10 x 1 x 1 cells,
  60 elements, 567 coordinates), St. Venant-Kirchhoff E = 1e7, in a chain hub - link - guide: the hub (rigid body,
  all coordinates prescribed) turns by 90 degrees about z and is fixed to the first interface (GenericJoint, all axes),
  the guide (rigid body) is fixed to the second interface, its position free and its rotation prescribed, so that the
  link is bent by 1 rad and twisted by 0.5 rad relative to the hub - the strains of a bar bent to a radius of its
  length -, a smooth ramp over 2 s (a third of the lowest bending period), 100 steps of generalized-alpha. The joints
  are the same for ObjectSolidFEM and the reduced link; `MarkerSuperElementRigid` on the interface nodes and weights
  (`CreateBlockMesh` has no named boundaries, so the markers are added by the model, in BestFit as
  `CreateFFRFReducedOrderObject(hyperReduction=True)` sets them).
- **The basis**: Hurty-Craig-Bampton modes of both interfaces (RBE2, frame at the first: the 6 static modes of the
  second interface and 4 eigenmodes, 10 columns), the modal derivatives of these modes (tolerance 1e-2: 10), the nonlinear snapshots of the second
  interface moved in the 6 directions and the 60 paths of pairs, amplitudes 0.05 L and 1 rad, 2 steps (144 states);
  `EnrichBasis` (1e-3) gives m = 67; `TrainECSW` (1e-2) samples 53 of 60 elements. Preprocessing 2.5 s.
- **Result**: the end of the link (the guide) within 0.66 % of L of ObjectSolidFEM over the motion, the joint torque
  within 6.1 % of its largest value (end: (-16.8, 43.3, 83.6) against (-16.1, 39.3, 79.7)); the force of all elements
  (the Galerkin force, all weights 1) gives 0.73 % and 6.5 %: the error is that of the basis, not of the sampling. The
  markers in `MarkerRotationMode.Alternative` give 14 % and three times the torque (checked: more than five times the
  error of BestFit). Result 0.0672166414519975 (failed checks + the two errors), 3.6 s serially; in SlowTests (4.0 s).
- **Found while building it** (measurements in `C:/DATA/cpp/ClaudeTemp_nosync/wt_rg1617_out/linkProto.py`): without the
  pairs (single directions, 36 states, m = 39) the error is 9 % and 13 times the torque with the torsion, 3.7 % without
  it - a bent end both translates and turns, which single-direction paths do not combine; the application's tip
  moments as load paths (`loadVectors`, 8 paths) instead of the pairs give 0.9-1.5 % and 20 % of the torque; 8 instead
  of 4 eigenmodes do not help (1.1-1.3 %). On 20 x 1 x 1 cells (120 elements) 58 elements are sampled at 1e-2.
- **Raytraced images** (`C:/DATA/cpp/ClaudeTemp_nosync/wt_rg1617_out/link_*_start.png`, `link_*_end.png`, solid, reduced,
  alternative): at the start the straight bar between the plates of the hub and the guide; at the end the hub turned
  by 90 degrees, the bar bent to an arc of about a radian and twisted, its end face in the guide; the reduced link as
  the full mesh; with Alternative markers the arc is flatter and the end face leaves the guide.
- Docs: FEMmodes.md (the hyper-reduced force: the link), revisions.md (the entry of `ObjectReducedSolidForces`),
  FEMredesign.md (tests of tier 4). Registered in runTestSuiteRefSol.py (reference and SlowTests).
- Gates (venvP313): see the report (build not needed: no library change; regenerate.py a no-op after the commit;
  runTestSuite.py --parallel 610 test models and 134 mini examples successful; pytest exit 0; checkAll only the known
  solver.py `__all__` order).

<a id="rg16-17-4-3"></a>
### RG16.17.4.3 — ComputeNonlinearSnapshots: a warning for the rigid motion in the snapshots of a clamped body (2026-12-13, #4107)

Done by a sub-agent in a worktree (wt_rg1617, branch rg1617, venvP313):
- Found: the pitfall of RG16.17.4 is not only `interfaces=[]` (inertia relief): any support other than the interface at
  which the basis is clamped - e.g. `interfaces=[tip]`, which clamps the tip - moves the clamped interface of a basis of
  `frame='firstInterface'`, and the snapshots then carry the rigid-body motion relative to it into `EnrichBasis`. So the
  check measures the condition instead of the arguments.
- Done: `FEMmodel.ComputeNonlinearSnapshots` (reducedNonlinear.py) warns with the key `FEM.snapshotsMoveClampedInterface`
  when the basis has `frame='firstInterface'` and interfaces, and the largest displacement of the nodes of its first
  interface in the snapshots exceeds 1e-3 of the largest displacement of the snapshots; the message gives the ratio and
  the remedy (`interfaces=None, support=None`). The docstring of `support` says that the support must be that of the
  body in its model. No refusal: a user may want such shapes on purpose, and the snapshots of a free basis (frame
  `none`, `meanAxis`) are not affected.
- Test: femEnrichedBasisTest.py extended (result unchanged 0.8495726710101492): the snapshots of the three tip loads with
  the default support give no warning, the tip load with `interfaces=[]` gives one (the root moved by 0.74 of the
  largest displacement); the warning is printed when the model runs alone and suppressed in the suite
  (`exu.config.suppressWarnings` saved and restored). The other users of `ComputeNonlinearSnapshots` in the suite
  (femHyperReducedForceTest, femReducedSolidForcesTest, ffrfSpinUpSolidTest) give no warning.
- Docs: FEMmodes.md (the support of the snapshots), revisions.md (*Errors that say more*), FEMredesign.md N3.
- Gates (venvP313): build ok; regenerate.py a no-op after the commit; runTestSuite.py --parallel: all 609 test models and
  134 mini examples successful, no reference value changed; pytest in python/testing: exit 0; checkAll: only the known
  solver.py `__all__` order. Commit 5274790cb on branch rg1617.

<a id="rg16-17-5"></a>
### RG16.17.5 — The range of BestFit on the link, the SVK tensors against ECSW: P21 (2026-12-13, #4148)

Done by a sub-agent in a worktree (wt_rg1617, branch rg1617, venvP313); measurements and documentation, no library
change. Scripts and results in `C:/DATA/cpp/ClaudeTemp_nosync/wt_rg1617_out/` (`measureBestFit.py`,
`bestfit_*.txt`, `measureTensors.py`, `tensors.txt`).

- **BestFit range** on the link of ffrfHyperReducedLinkTest.py (m = 67, 53 of 60 elements, snapshots trained at 1 rad
  with pairs; the guide bent by theta and twisted by theta/2; error of the end in % of L / of the joint torque in % of
  its largest value):

  | theta [rad] | BestFit | all elements | Alternative |
  |---|---|---|---|
  | 0.25 | 0.50 / 6.9 | — | 0.65 / 10 |
  | 0.5 | 0.44 / 4.9 | — | 1.8 / 25 |
  | 1 | 0.66 / 6.1 | 0.73 / 6.5 | 14 / 3x |
  | 1.5 | 1.2 / 9.4 | — | 48 / 17x |
  | 2 | 1.2 / 12 | — | 64 / 49x |
  | 2.5 | 0.60 / 13 | 0.57 / 13 | 120 / 114x |
  | 3 | 2.2 / 15 | 2.3 / 15 | 108 / 234x |
  | 3.5 | 4.7 / 23 | 4.9 / 23 | 99 / 384x |

  BestFit does not break down in the range: the error grows smoothly and is that of the basis (all elements give the
  same). Alternative is usable only to about 0.25 rad. Training the snapshots at 1.5 rad is worse (4.8 % / 36 % at
  1 rad, m = 77); at 2 rad the snapshots do not converge. Pure bending without torsion: 0.37 % at 1 rad, 0.70 % at
  2 rad, 1.9 % at 3 rad; Alternative diverges at 3 rad.
- **SVK tensors against ECSW** (`ComputeReducedSVKTensors` against `ObjectReducedSolidForces`, per evaluation):

  | case | m | sampled | tensors: build, size | ECSW force error | tensors: force / tangent | item: force / Jacobian |
  |---|---|---|---|---|---|---|
  | cantilever, HCB and derivatives | 7 | 23/60 | 0.05 s, 35 derivatives | 8.3e-4 | 0.007 / 0.005 ms | 0.018 / 0.28 ms |
  | spin-up, enriched | 18 | 55/60 | 0.26 s, 189 derivatives, 0.8 MB | 1.3e-4 | 0.018 / 0.012 ms | 0.055 / 1.0 ms |
  | link, enriched | 67 | 53/60 | 6.8 s, 2345 derivatives, 154 MB | 2.1e-2 | 4.5 / 3.8 ms | 0.20 / 7.8 ms |

  The tensors reproduce the projected force of the mesh to 5e-11, 3e-8 (round-off of the stiff modes, cf. #4106) and
  4e-11; the item reproduces the evaluator's ECSW to 1e-15.
- **Recommendation for P21**: no evaluation of the item by tensors. They are faster only up to m of about 20, and there
  the Jacobian of the item (about 1 ms) dominates, not its force; at m = 67, the basis a link needs, they are twenty
  times slower and take 154 MB, and they hold only for SVK. The ECSW error is small against the basis error. The
  tensors stay the Python reference. The online cost of the item is its Jacobian, 12 to 150 µs per sampled element:
  a cheaper tangent is the measure that would pay (proposed as a new issue).
- Docs: FEMredesign.md (N4 measured, N5 measured with the recommendation, the P21 row), FEMmodes.md (the range of the
  link), revisions.md (the entry of `ObjectReducedSolidForces`).
- Gates (venvP313): no build needed (docs only); regenerate.py a no-op before and after the commit; checkAll only the
  known solver.py `__all__` order; suite and pytest not rerun (no code change; they passed on the previous commit).

<a id="rg16-17-4-2"></a>
### RG16.17.4.2 — Newton's absolute tolerance and the stiff coordinates of an enriched reduced basis: analysis (2026-12-13, #4106)

Done by a sub-agent in a worktree (wt_rg1617, branch rg1617, venvP313); analysis only, no change committed: the cause
lies in the element kernel of all solids, not in the reduced body or the Newton settings.

- **Reproduced** on the hyper-reduced spin-up beam of ffrfSpinUpSolidTest.py (m = 18, 55 of 60 TET10, steel; scripts in
  `C:/DATA/cpp/ClaudeTemp_nosync/wt_rg1617_out/probe*.py`): `newton.absoluteTolerance` 1e-10 (default): 21.4 s, 6607
  steps instead of 1000, 39965 Newton iterations, 13832 Jacobians, 723 rejected modified-Newton steps, 985 events
  `newtonRoundOff`; 1e-8: 1.8 s, 1340 steps, 1004 Jacobians; 1e-6: 0.48 s, 1001 steps, 4780 iterations, 37 Jacobians.
  The motion is the same (smallest tip deflection -1.00033472 in all three).
- **The residual has a floor independent of the deformation**: already in the first step at t = 0, with the beam
  undeformed (q of the order 1e-10), Newton stagnates at a residual of 1-3e-8 with a contraction of 0.5-2 per
  iteration. Rows: the stiff modal rows (modal derivatives and snapshots, psi^T K psi up to 6.2e11) carry 1e-8, the
  bending rows 1e-10, the rigid-body rows 1e-18. The linear body with the same enriched basis (stiffnessMatrixReduced =
  K_r instead of the item) converges with the default in one Jacobian (226 steps, 840 iterations to 0.3 T_s, 0.012 s
  against 28 s with the item).
- **Its source is the Green-Lagrange strain of the kernel**: `MaterialSolid::Stress` (src/System/CMaterialSolid.h)
  computes E = 1/2 (F^T F - I) from F = I + H; at small strain the subtraction leaves an absolute error of eps in E
  whatever the strain, a stress noise of E_Young eps (2e-5 Pa for steel) and nodal force noise of about sigma l^2.
  Measured: the item force at q and q + d differs from J d by 1.3e-8 for every d from 1e-14 to 1e-10 (|J d| from 3e-3
  to 20); the force of the whole mesh projected, at q of 1e-12, differs from Psi^T K_0 Psi q by 1.4e-9 in the stiff rows
  and 9e-11 in the bending rows. The high-frequency columns (thickness and membrane shapes) collect the noise of the
  nodes, the smooth bending modes average it out. So the floor grows with Young's modulus, the element size and the
  stiffness of the columns: femReducedSolidForcesTest (E = 1e7) needs 1e-8, the steel spin-up 1e-6.
- **Why the solver's round-off acceptance comes late**: `newton.roundOffFactor` (#3643) accepts a stagnating iteration
  when the increment is below 100 eps times the largest coordinate, reference included; the modal coordinates have the
  reference 0 and the frame angle is about 0 at the start, so it does not apply there, and later only after two
  stagnating full-Newton iterations with their own Jacobian (the 985 events). ObjectSolidFEM, with the same noise in
  its nodal forces, is accepted at once, as its coordinates have the reference positions.
- **Scaling the coordinates instead**: the enriched columns scaled so that psi^T K psi <= 1e6 (no longer
  mass-normalized, the weights of the hyper-reduction kept): the default tolerance takes 0.71 s (1006 steps, 64
  Jacobians), the same motion (end values 7e-6 apart); <= 1e8: 22.8 s. The floor of a row scales with its column, but
  the threshold depends on the material, the mesh and the tolerance.

Options (none implemented; the tests keep 1e-6 and 1e-8):
- **A (recommended)**: the Green-Lagrange strain from the displacement gradient, E = 1/2 (H + H^T + H^T H), in
  `MaterialSolid::Stress` and the strain energy, the kernel passing H, which it has; for Neo-Hooke and Mooney-Rivlin
  C^-1 - I = -C^-1 (C - I) and ln J = log1p(tr H + ...) from H. The floor then scales with the strain and the relative
  tolerance takes over; for all solids (ObjectSolidFEM, ObjectSolidElement, MeshEvaluator, the item), the results of
  the solid tests change at the round-off level. Its own issue, C++ kernel, S-M.
- B: the enriched columns of `EnrichBasis` scaled to a limited stiffness: works below a problem-dependent threshold,
  gives up the mass-orthonormal columns; not recommended.
- C: the solver: a scale for coordinates of zero reference in the round-off acceptance, or a residual weighted per row
  by the Jacobian diagonal; the general Newton, for all models; not recommended now.
- D: the item reporting its own round-off (eps sum_e w_e |Psi_e^T| |f_e|) as a floor to Newton: a new interface between
  items and the solver; not recommended.

<a id="rg16-16-22"></a>
### RG16.16.22 — The full mesh in the turning frame in time: the angle held by two nodes, not by one (2026-12-13, #4076)

Done by a sub-agent in a worktree (branch rg161622, venvP315):
- Reproduced: the two-disk rotor of ffrfRotorWithDisks.py (1620 nodes, Hex8) at 500 Hz, h = 1e-5, generalized-alpha
  0.8: with `computeLoadsJacobian` 0 or 2 the Newton iterations per step rise from 4 to 6 within 2 ms; the deflection of
  the middle grows from 2e-5 m to 4e-3 m in 9 ms, almost only in y of the turning frame, with a rate of about 1600/s.
- Cause: neither FrameMotion nor its Jacobian nor the integrator, but the model. The angle about the axis was held
  by one rim node of the shaft end, its y displacement fixed in the turning frame (CoordinateConstraint to ground).
  That ties the lateral motion in y to the angle, u_y = t_y + r theta = 0: the polar inertia J/r^2 (12 times the mass
  for a rigid disk of radius R = 5r) acts in y only, an anisotropic rotor, which is unstable above the rigid-body
  critical speeds (2 DOF: m(m+mu) s^4 + (kappa(2m+mu) + 4 m^2 Omega^2) s^2 + kappa^2 = 0, kappa = k - m Omega^2, has a
  positive real root for mu > 2m at large Omega; growth of the order of Omega). The static solution is the same, the
  torque on the constraint vanishes there - so the steady whirl was right and only the time integration failed.
- The fix in the models: the tangential displacements of two opposite rim nodes equal (CoordinateConstraint between
  them), which holds the angle and leaves the lateral motion free; or no constraint in time. The two-disk rotor at
  500 Hz then stays at 3.8e-5 m over 10 ms (both variants).
- Checked against the fixed frame (a small rotor, shaft r = 0.01, disk r = 0.06, 0.4 m, Hex8, bearings 1e5 N/m, 20 Ns/m,
  unbalance 1e-3 kg, Omega = 400 rad/s above the rigid-body criticals): the full mesh in the turning frame against the
  same mesh turning in the fixed frame (free spin, CartesianSpringDamper), the middle node turned into the frame, over
  0.15 s: difference 6.9 / 1.7 / 0.44 percent of the largest deflection (1.04e-4 m) with h = 2e-4 / 1e-4 / 5e-5, i.e.
  O(h^2), the time integration error of the fixed frame (Omega h = 0.08); the turning frame costs about half per step
  (12.6 s against 20.8 s). With the single node the deflection grows to 1.2e-2 m; the complex eigenvalues at the static
  equilibrium give Re = +39.7/s with the single node (measured growth 37.5/s) and 0 (1e-9) with the pair or none.
  Linearized at the undeformed state the pair gives a spurious Re = +3.2/s, the missing stress stiffening of the
  centrifugal prestress - the eigenvalues need computeAtStaticEquilibrium=True.
- Analytic: a mass point on an isotropic spring fixed in space, seen from a frame turning with 3 omega0 (negative
  stiffness k - m Omega^2, gyroscopically stable): the time integration with FrameMotion against the closed form,
  0.25 percent over 3 periods with 1000 steps per period. FrameMotion, its Jacobians (checked in RG16.16.9 against
  differences) and generalized-alpha are fine for gyroscopic systems in this range; no case (c) found.
- Test solidFEMRotorTurningFrameTest.py (solids, 1.5 s, in SlowTests): (1) the mass point, (2) the rotor in the
  turning frame with the pair against the fixed frame (suite: 0.01 s, 0.62 percent; full: 0.15 s, 1.7 percent),
  (3) the largest real parts of the eigenvalues at the static equilibrium, pair 5e-10, single node 43.5/s. Result
  0.44339355580204287 (failed checks + errors + Re/100), tolerance default. Run alone: the plot of the three
  deflections over 0.15 s and the solution viewer of the growing rotor. Raytraced start and end (rotor_start.png,
  rotor_pair_end.png, rotor_single_end.png in wt_rg161622_out) checked.
- Examples: ffrfRotorWithDisks.py and ffrfBladedRotor.py hold the angle by two opposite nodes. ffrfRotorWithDisks.py
  adds the full mesh to the time histories (0.02 s, 'full' 0.1 s, turned into the fixed frame): two disks at 500 Hz
  3.83e-5 m on the curve of the proposed approach (3.82e-5 m), at 900 Hz 9.8e-5 m (Ansys 9.9e-5 m), 30 s per speed;
  thick disk (6133 nodes Hex20) at 30 Hz and 10000 rpm on the reduced bodies up to 0.01 s, then at 10000 rpm 4.04e-5 m
  at 0.016 s against about 3e-5 m of the reduced bodies, 150 to 200 s per speed. The steady states are unchanged
  (critical speeds 935 Hz, 37 and 420 Hz). The short version now runs about 3 and 12 minutes.
- Documentation: FEMmodes.md (the rotors of Holzinger et al.: the transient of the full mesh, how to hold the angle),
  revisions.md.
- ffrfBladedRotor.py (its full mesh is an ObjectGenericODE2 of the inertia forces, not FrameMotion; mesh of
  CreateRotorMesh, 20 Hz, 0.05 s, h = 1e-4): the single node and the pair give the same 3.30e-3 m at the end of the
  shaft, and the full mesh follows the proposed reduced body within 8e-6 m (0.25 percent) - no growth there in that
  span (stiff bearing 5e7 N/m in x); the pair is taken for consistency. 19 minutes per run.
- Gates (venvP315): build OK; regenerate.py clean after the commit; runTestSuite.py --parallel: 605 models OK (5
  skipped for ngsolve/h5py), 134 mini examples OK; pytest -q in python/testing all pass (test_checkPythonMath found
  np.cos/np.sin in the new model at first - cMath now); checkAll.py only the known solver.py __all__ order.
  Commit 362e8b02d on branch rg161622.

<a id="rg4-113"></a>
### RG4.113 — exudev and the characters a redirected output cannot encode (2026-12-13, #4149)

- Found in RG4.110: with the output redirected to a file on Windows (code page cp1252), a linker message of MSVC with
  U+FFFD (the German "aufgelöst") raised UnicodeEncodeError in the print of the driver.
- Done: `Main` of tools/exudev/__main__.py reconfigures stdout and stderr with `errors='replace'`; such a character is
  printed as "?". The output of the tools was already read with `errors='replace'`.
- Test: test_exudev.py `testTheDriverReplacesWhatTheCodePageCannotEncode` (a cp1252 stdout; fails without the change).

<a id="rg4-114"></a>
### RG4.114 — exudev generate --no-conda names the running environment (2026-12-13, #4150)

- `Generate` labelled its step with `runner.generatorEnvironment` (venvExuP313) also with --no-conda, where it runs in
  the current interpreter; now it takes `RunningTarget(options)` as `Minimal` and `Build` do (#3911).
- Test: test_exudev.py `testGenerateWithNoCondaNamesTheRunningEnvironment`.

<a id="rg16-16-25"></a>
### RG16.16.25 — ffrfRotorWithDisks.py: the full-mesh transients only with 'full'; ffrfRotorTwoDisksTest.py with the pair of rim nodes (2026-12-13, #4155)

- ffrfRotorWithDisks.py: the time histories of the full mesh in the turning frame (RG16.16.22) doubled the short
  version (2 to 3 min two disks, 6 to 12 min thick disk, 150-200 s per speed of the thick-disk mesh); they run only
  with the argument 'full' (0.1 s), the header says so and names the results of the first 0.02 s as those of 'full'.
  The short version of the two-disk rotor rerun: unchanged (steady state of the full mesh at 18 speeds 7.3 s; the
  left bearing point at 900 Hz 9.487e-5 m proposed, 1.177e-4 m conventional).
- ffrfRotorTwoDisksTest.py held the angle of the full mesh by a single rim node fixed in y, the pattern unstable in
  time integration (#4076); it uses the pair of opposite rim nodes of the examples, so it is not copied. Only the
  static solution is used: the result unchanged (0.6058117809940925).

<a id="rg15-7-closed"></a>
### RG15.7 closed — the cleanup review (2026-12-13, sub-agent)

Done by a sub-agent in a worktree (branch `review157`, venvP315):
- Read once more: the code of the steps RG15.7.1 to RG15.7.29 in `exudyn.FEM` (CMS.py, FEMcore.py, mesh.py,
  linearAlgebra.py, legacy.py, misc.py, the importers of Abaqus, Ansys, gmsh and Matrix Market, meshExport.py,
  meshGenerators.py, ngsolveInterface.py) and `exudyn.analysis.modal`; the manual (FEM.md, FEMmodes.md, FEMsolids.md),
  internals/femPackage.md and the design note FEMredesign.md; the CMS examples and the test models only for stale
  comments. Left to the parallel review of RG16.15/RG16.16: FFRF.py, stiffening.py, reducedNonlinear.py and the
  stiffening, hyperReduction and MeshEvaluator parts of CMS.py and FEMcore.py.
  Changed, no reference value moved:
  - Dead code removed: `CMS._Tet10ShapeDerivatives` with `_tet10Edges` (unused since CheckMesh took the Jacobians
    from C++, RG15.7.13.1) and `misc._CyclicCompareReversed`; the dead locals of `GetNodeWeightsFromSurfaceAreas`
    (a debug print behind `verboseMode=False`) and of `ReadNodalCoordinatesFromAnsysTxt` (four lists filled and never
    read), the flag `errorOccured` of the deprecated `ReadNodesFromAbaqusInp` (never set; its file now closed by
    `with`, the `finally` raised a NameError when the file did not open).
  - Duplicates merged: `ReadMassMatrixFromAnsys` and `ReadStiffnessMatrixFromAnsys` were the same code for two
    attributes, now `importAnsys._ReadAnsysMatrix` (its size check `<=`, it let one index past the mapping through
    to an IndexError); the face table `_solidFaceCorners` of importGmsh.py repeated the corners of
    `mesh._solidElementFaces`, which it now takes (the faces are matched by their sorted corners, so the sets are
    the same); one import of `ComputeModalDampingMatrix` in `AddObjectFFRFreducedOrder` instead of one per branch.
  - Commented-out code and leftovers removed: about 60 lines in CMS.py (`CMSObjectComputeNorm`, the constructor of
    `ObjectFFRFreducedOrderInterface`, the mass matrix container), FEMcore.py (the reduced matrices, the surface
    conversion of `SetWithDictionary`, `AddElasticSupportAtNode`, `CreateLinearFEMObjectGenericODE2`), importAnsys.py,
    importers.py and ngsolveInterface.py (the index loops, the 2D strain, the boundary loop, the nonlinear NGsolve
    object).
  - Texts: `LoadFromFile` of both classes "existing values are not overwritten" and "returns file version" (they
    replace the data and return None); `SaveToFile(fileVersion)` "the default value will change in future";
    `AddObjectFFRFreducedOrderWithUserFunctions` named an argument `userfunctions` that does not exist and
    `UFmassMatrix` had the description of `UFforce`; the HCB docstring cited the label `sec:theory:CMS` (now
    `sec-theory-cms`), "50.000 nodes ... 1-2 minutes" (now the backends), `excludeRigidBodyMotion` without its
    deprecation; the `femInterface` argument named a member `surfaceTriangles` that does not exist; the shift of
    `_SmallestEigenvalues` "about 0" (it is sigma); `planeStress` "currently not used" (it is used); "NGsolve needs
    Python 3.7"; the example of `ImportMeshFromNGsolve` passed `self`; error prefixes that named no existing function
    (`GetNodeWeightsFromSurfaces`, `GetNodesMeanPositions`, `ResortIndicesOfNGvector` in the inverse function); the
    "inward, as in VolumeToSurfaceElements" of the pyramid split (that function is outward); typos. abaqusImportTest.py
    gave "sparse solver gives non-repeatable results" as its reason for the dense solver, which is no longer so
    (fixed start vector, L1).
  - FEMmodes.md: `linearSolver` (replaced by `backend='pardiso'`, RG15.7.24) and `nModes` (`nEigenModes`).
    internals/femPackage.md: the row of CMS.py lists the inertia-relief, free-interface and modal tools, the ties and
    `HCBframe`; D8 says that the Campbell diagram is computed by `exudyn.analysis.rotordynamics` (it was "until then").
  - FEMredesign.md: sections 0 to 3 say what is built, briefly, per work package, with the deviations and the issues;
    the descriptions of the state before (1.1 "Today", the "Today:"/"Missing:" paragraphs of L1, L3, S1, S4, S5, the
    method sketches) are gone - the log and the internals pages hold them; 1.4 gives the convention and the old form
    in `FEMinterface`; section 7 keeps the work packages of tiers 3 and 4 and S6, section 8 P1 and P4 say how they
    were built. 1666 to 1242 lines. Section S7 (RG15.11) and sections 4-6 not touched.
- Checked and kept: no unused imports and no issue numbers or plan steps in the docstrings of these files; every
  `Args` entry of the public methods of `_CMSMixin` matches its signature except `tolerance` of
  `CheckMassOrthogonality`; the deprecations (`FEMinterface`, the `...NGsolve` wrappers, `excludeRigidBodyMotion`,
  `KirchhoffMaterial`) each with its test; the manual pages without stale text; the Ansys text readers and the
  deprecated Abaqus reader are not duplicates of `ImportFromAnsysArchive`/`ImportFromAbaqusInputFile` (other formats
  or other results).
- Left of RG15.7 (FEMredesign.md, end of section 3): `frameOrigin='centerOfMass'` of `CreateFFRFReducedOrderObject`
  and the momentum check of the mean-axis frame in a simulation, proposed by RG15.7.14 but never raised; the open
  tools of S6.
- Raised: #4156 (the duplicated helpers of CMS.py, RG1.9.25), #4157 (the signed maximum of the mode scaling, RG1.9.26),
  #4158 (ngsolveInterface.py: the material code, **kwargs of ImportMeshFromNGsolve, GetNodesOfNGsolveBoundary,
  SecondOrder twice, RG1.9.27), #4159 (the Args of the older readers, RG1.9.28), #4160 (ReadMatrixFromAnsysMMF and
  the header, RG1.9.29), #4161 (ffrfHyperReducedLinkTest.py 4 percent apart between venvP315 and venvExuP313, the
  same source, RG16.17.6). Not raised, listed in FEMredesign.md section 3: `frameOrigin` and the momentum check.
- Proposed in the report: the duplicated helpers of CMS.py; the stale and missing docstrings of the older readers
  and of `ObjectFFRFreducedOrderInterface`; `**kwargs` of `ImportMeshFromNGsolve`; the unused public
  `GetNodesOfNGsolveBoundary`; the signed maximum of the mode scaling; `frameOrigin` and the momentum check.
- Gates (venvP315): build; regenerate (generated pages of exudyn.FEM follow the docstrings); suite --parallel: 610 of
  611 test models and all 134 mini examples successful - `ffrfHyperReducedLinkTest.py` fails with 0.0647331423451
  against 0.0672166414520, with the Python files of v2-dev as well (not of this change, RG16.17.4.1); pytest;
  checkAll.

<a id="rg16-17-4-2-done"></a>
### RG16.17.4.2 — the Green-Lagrange strain of the solids from the displacement gradient (2026-12-13, #4151)

Done by a sub-agent in a worktree (wt_rg161742, branch rg161742, venvP313): option A of the analysis
([above](#rg16-17-4-2)).

- **One strain, one place**: `MaterialSolid::GreenLagrangeStrain(H)` (src/System/CMaterialSolid.h) forms
  E = 1/2 (H + H^T + H^T H); `MaterialSolid::Stress` and `StrainEnergyDensity` take the displacement gradient H instead
  of F, and every place of the kernel that formed 1/2 (F^T F - I) uses the helper: the history strain of plasticity and
  the Maxwell branches, the initial stress, the user law, the outputs `StrainLocal`/`StressLocal` (`StrainOrStress`
  now builds H directly, `DisplacementGradient` instead of `DeformationGradient`, and the Euler-Almansi strain as
  F^-T E F^-1 instead of (I - F^-T F^-1)/2). The thermal elastic part is He = (H - (theta - 1) I)/theta. All solids
  go through it: ObjectSolidTetrahedron, ObjectSolidElement, ObjectSolidFEM, ObjectReducedSolidForces (the
  hyper-reduced item) and MeshEvaluator; the Python library forms no such strain.
- **The laws**: St. Venant-Kirchhoff directly in E. Neo-Hooke S = C^-1 (2 mu E + lambda ln J I) (= mu (I - C^-1) +
  lambda ln J C^-1 without the cancellation), ln J = log1p(J - 1), J - 1 = tr H + I2(H) + det H
  (`DeterminantMinusOne`). Mooney-Rivlin S = C^-1 (4 c10 J^-2/3 dev E + 2 c01 J^-4/3 dev(2E + 4 tr(E) E - 4 E^2) +
  K J (J - 1) I), the terms of order 0 of I - I1/3 C^-1 and I1 I - C - 2/3 I2 C^-1 cancelled analytically; the
  energy with expm1. log1p and expm1 are not among the 14 EM functions: `MaterialSolid::Log1p` and `Expm1` use the
  forms of Goldberg and Kahan with EM::Log and EM::Exp, portable. The tangents stay those of `InvariantLaw` (no
  cancellation that matters there). An inverted element keeps J = |det F| as before. The mean dilatation sums v - V
  from det F - 1 of H.
- **The floor is gone**: forces of a steel mesh at random displacements of 1e-12 m against K u (all 4 types, 3 laws):
  relative 3e-7 to 1.5e-6 before, 1.4e-11 to 2.2e-10 after (the nonlinear term). The spin-up probe at q of 1e-12:
  force minus Psi^T K Psi q 1.4e-9 -> 1.9e-11 in the stiff rows, 9e-11 -> 3e-13 in the bending rows. The steel
  spin-up of the hyper-reduced body with the default `newton.absoluteTolerance` 1e-10: 28.1 s, 6607 steps, 39965
  iterations, 13832 Jacobians, 985 `newtonRoundOff` before; 0.87 s, 1001 steps, 4821 iterations, 37 Jacobians, no
  event after (1e-6: 1001 steps, 4782 iterations, 37 Jacobians). Smallest tip deflection -1.0003347243945475 (default)
  against -1.0003347243945375 (1e-6). ComputeParametricStiffeningMatrices now converges to 1e-13 on the rotor of
  ffrfRotorTwoDisksTest, which failed before (no static state found).
- **Energies**: the strain energy of Neo-Hooke and Mooney-Rivlin at a strain of 1e-11 was off by 1e2 to 1e4
  (relative); now 2e-8 to 2e-7: tr E - ln J (and its kin) still cancel at the level eps/strain; only the output of the
  energy is concerned, not the forces.
- **Tests**: femMeshEvaluatorTest (4): the forces of a steel bar at 1e-12 m against K u for the three laws, < 1e-8
  (1.2e-10 .. 2.2e-10; the old kernel fails it with 5e-7). The raised tolerances: femReducedSolidForcesTest (1e-8) and
  ffrfHyperReducedLinkTest (1e-8) go back to the default, the same bits with and without; ffrfSpinUpSolidTest keeps
  its 1e-6, as the default changes its result by 3.6e-10 relative (0.04468632236960296 -> 0.04468632238591847 with the
  new kernel; the same time).
- **Changed references** (the suite tolerance 5e-14): solidFEMFrameMotionTest 1.4e-9 abs (2e-8 rel): the Southwell
  coefficient of the static state of the rotating steel beam, which itself moves by 1.4e-9 between the static Newton
  tolerances 1e-8/1e-12/1e-14 (0.0079019314, 0.0079019325, 0.0079019339), old value 0.0079019329 inside that spread;
  the spin-up part moved 6e-12. ffrfRotorTwoDisksTest 2e-10 rel: the stiffening matrices of the old and the new
  kernel agree to 3.7e-14, their offsets to 3.3e-11, which the whirl near the critical speed amplifies; the full mesh
  agrees to 4e-12. solidFEMRotorTurningFrameTest 1e-12, femModelSetsTest 9e-13, markerSuperElementRigidSolidTest
  6e-14 rel: round-off. Within their own tolerances: femReducedSolidForcesTest 3.8e-10 rel (the static tip of the
  reduced Neo-Hooke body, at the Newton tolerance), ffrfSpinUpSolidTest 2e-9, femGeometricStiffeningTest,
  femPrestressedStiffnessTest, solidElementHex20/Wedge 1e-11 .. 1e-10.
- **Performance**: perfSolidFEM-like runs (TET4 20x6x6, TET10 10x3x3, 40 steps, 1 thread) and MeshEvaluator forces
  and tangents, Neo-Hooke, St. Venant-Kirchhoff and Mooney-Rivlin, old and new module alternating, 3 rounds x 5
  repeats: no systematic difference; the minima differ by -24 % to +5 % in both directions, the machine shared with
  other agents (noise about 20 %).

<a id="rg6-54"></a>
### RG6.54 — interactive.controls.offset moves the controls live, CTRL+left drag moves them (2026-12-13, #4154)

Done by a sub-agent in a worktree (wt_rg654, branch rg654 from v2-dev 39f17d46d, venvP312), 2026-12-13:

- **Found** (proposal of RG6.53.1, confirmed): all eight settings `left`, `top`, `columnWidth`, `rowHeight`, `rowGap`
  (read by `WindowControls._Location`) and `fontSize`, `textColor`, `backgroundColor` (read by
  `MainRenderer::AddControl`) are read only when an element is added; nothing in the draw or mouse path read
  `interactive.controls` except `showInImages`.
- **Done**: new setting `interactive.controls.offset` (Float2, default [0, 0], relative to the window, dy downwards).
  `RendererControls::ControlRectangle` takes the offset and adds it to the location; its callers pass
  `visSettings->interactive.controls.offset` at every call: `BuildControls` (one more argument; OpenGL `DrawControls`
  and the raytracer in `Raytracing.cpp`), `GlfwRenderer::ControlIndexAt` (mouse hit-test, also for the wheel) and
  `SliderValueAt` (press and drag of a slider). The stored locations and `GetControls()` are unchanged.
- **CTRL + left drag**: in `ControlsMouseButton` a left press with `GLFW_MOD_CONTROL` over any element of the view
  (`ControlIndexAt(..., withLabels=true)`, so labels too) starts a drag (`ControlsDragState` in the anonymous
  namespace of GlfwClientExtended.cpp: view, mouse and offset at the press, and the range of the offset); the element
  does not act (no press state, no slider value, no queue). `ControlsCursor` writes
  `offset = offset0 + (mouse - mouse0)/[width, height]` into the setting, clamped so that at least 0.02 of the window
  of the bounding box of the view's elements stays inside; the release ends the drag. The right mouse button is
  unchanged. A CTRL+left press beside the elements acts as before.
- The descriptions of the eight add-time settings end with a short NOTE ("only for elements added afterwards ...";
  `left` and `top` name `offset` for moving); the class description names the shift. New row in the mouse table
  (`misc/keyBindings.py`: "CTRL + left mouse button - move buttons and sliders"), a paragraph "Moving the elements" in
  GUI.md (sec-gui-controls), an entry in revisions.md.
- **Test**: rendererControlsTest.py: the raytraced 640 x 480 image with `offset = [0.125, 0.0625]` equals the image
  without, shifted by 80 and 30 pixels to the bit (button, slider, label), the strips uncovered are those of the
  plain image, `GetControls()` locations unchanged, the image after setting the offset back equals the first. The
  hit-test (`ControlIndexAt`) is not reachable without a window; it uses the same `ControlRectangle` as the drawing.
  The mouse drag can only be checked by hand. Raytraced images of a `WindowControls` column at offset [0, 0] and
  [0.4, 0.3] looked at: the column moves as a whole. Reference value unchanged (-0.5).
- Gates (venvP312): build OK, regeneration clean after commit, `runTestSuite.py --parallel` 611 test models and 134
  mini examples OK, pytest and checkAll: see the report.

<a id="rg1-9-34"></a>
### RG1.9.34 — The ROS 2 design notes into the internals (2026-12-13, #4166)

- The maintainer ran the level C test of the ROS 2 interface (the three examples with their nodes in several terminals,
  RoboStack venvROS2): works as expected. The design notes ROS2transition.md and ROS2tests.md of RG11.15 have served.
- Done: docs/dev/internals/ros2.md: the decisions (ROS 2 only, standard topics, the cases A, B, C, running, no C++
  node), the interface inside (the node, SpinOnce, the cases, the commanded robot), the examples, the three levels of
  tests with the rclpy emulation, rosbags and the RoboStack setup and the manual test, what is not done. The two design
  notes removed; the references in condaEnvironments.md, rclpyEmulation.py, test_rosInterface.py and
  internals/robotics.md point to it; a row in internals/README.md.

<a id="rg16-16-closed"></a>
### RG16.16 and RG16.15 closed — the cleanup review (2026-12-13, sub-agent)

Done by a sub-agent in a worktree:
- The steps RG16.15.1-5 and RG16.16.1-24 read once more: exudyn.FEM.stiffening (GetInertiaLoadVectors,
  ComputeGeometricStiffeningMatrices, ComputeParametricStiffeningMatrices and their helpers), ComputeMassAndStiffnessMatrices
  with prestressState and meanDilatation, the MeshEvaluator of nonlinear.py, ComputeCampbellDiagram of FEMmodel and of
  exudyn.analysis.rotordynamics, ObjectFFRFreducedOrderInterface, the C++ of ObjectFFRFreducedOrder (the geometric and the
  parametric stiffening, the terms of Tait-Bryan angles, the Jacobian) and ObjectFFRF, the Assemble checks; with
  FEMmodes.md (the stiffening of rotating bodies, the rotors of Holzinger et al.), FEM.md, internals/femPackage.md,
  solidTetrahedra.md, analysisPackage.md, FEMredesign.md sections 5 and 7, ffrfBladedRotor.py and the test models of the
  steps. Changed, no reference value moved:
  - FEMredesign.md sections 5 and 7 said what is built as built and no longer described the temporary system as the
    kernel of tier 3: R0 to R6 with their issues, the tangents from the MeshEvaluator (RG16.15.4), R2 as
    `LoadDistributed` FrameMotion instead of its proposal, R6 with the polynomial in p of any degree and the static
    offsets instead of $\Omega^2$, $\Omega^4$ and the 3 x m x m matrices, the stored keys of both dicts complete; the
    work packages depend on R0, not on the temporary system; the table of the sub-steps of tier 3 completed
    (RG16.15.3-5, RG16.16.10, RG16.16.19, RG16.16.11-24); P16 notes that the C++ evaluator serves R1 and R3 since
    #4055; the tier table of section 0 alike.
  - stiffening.py: the column of 'omegaSquared' in the load cases was computed twice the same way - now
    `_OmegaSquaredColumn`; `_MaterialRegions`, used only by ComputeMassAndStiffnessMatrices, moved from the stiffening
    mixin to the CMS mixin; three docstring paragraphs rewrapped (the pages unchanged).
  - CMS.py: a second local import of `_GeometricStiffnessMatrices` in ComputeCampbellDiagram (imported at the top);
    in ObjectFFRFreducedOrderInterface the commented-out code (the femInterface member, the CSR lines, the nODE2
    comments, the factMass block, emptyMC) and the unused `fileVersion = None` of LoadFromFile; the reference of the
    nodal-based FFRF with modal reduction cites Acta Mechanica 2021 instead of "2020, submitted".
  - CObjectFFRFreducedOrder.cpp: ComputeODE2LHS computed the object coordinates and velocities twice; the commented
    "SLOW" variants of Q_rr and Q_ff, the commented Python gravity block (gravity is LoadMassProportional), the
    commented debug output of the mass matrix and of ComputeODE2LHS and the commented user function call removed
    (82 lines).
- Checked and kept: the manual pages describe the current state (the two forms of the stiffening, the degree 3, the
  offsets, the rotors with the turning frame held by two nodes); the forceUserFunction in ffrfGeometricStiffeningTest,
  femParametricStiffeningTest and ffrfParametricStiffeningRotorTest is the cross-check of the object, not a leftover
  prototype; the refusal of geometric with parametric stiffening in AddObjectFFRFreducedOrder repeats that of Assemble
  on purpose (the earlier and clearer error); the reference comments of runTestSuiteRefSol.py that name the temporary
  system are dated history; no issue numbers in docstrings and item descriptions (checkAll).
- Raised: #4162 (one check of the parametric stiffening data, RG1.9.30), #4163 (prestressState without the discarded
  linear stiffness, RG1.9.31), #4164 (the leftovers of the FFRF texts: commented code of CObjectFFRFreducedOrder.cpp,
  solver.md, the year of Holzinger et al., the header date of FEMredesign.md, RG1.9.32), #4165 (an internals page of
  the stiffening, RG1.9.33).
- Proposed in the report: the axis check of the parametric stiffening shared between FEMmodel.ComputeCampbellDiagram
  and AddObjectFFRFreducedOrder; ComputeMassAndStiffnessMatrices(prestressState) without the linear stiffness it
  discards; the remaining commented-out code of CObjectFFRFreducedOrder.cpp outside the steps; an internals page of
  the stiffening, with section 5 of FEMredesign.md reduced to the open points; the year of Holzinger et al.
- Gates (venvP314): build; regenerate clean after the commit (only the line numbers of FEM.CMS.md and
  FEM.stiffening.md changed); suite --parallel 611 and 134 pass, no reference value changed (the first run found
  `return fileVersion` of LoadFromFile, whose `fileVersion = None` the cleanup had removed - the return of None
  removed as well); pytest exit 0; checkAll (the known solver.py order).
- Merged into v2-dev after the cleanup review of RG15.7: the conflicts in FEMredesign.md (the tier table, the work
  packages, the sequence) resolved with the text of both reviews, CMS.py with the doi of the Zwoelfer reference.

<a id="rg6-closed-3"></a>
### RG6 closed again — after RG6.54 (2026-12-13)

- The diff of RG6.54 (interactive.controls.offset, the CTRL+left drag) read once more: no commented-out code, no debug
  output, the offset added in one place (`RendererControls::ControlRectangle`) for the drawing, the raytracer and the
  mouse; the eight add-time settings say so in their NOTE; GUI.md, the mouse table and revisions.md agree. Nothing to
  remove, nothing raised. The drag by the mouse is checked by hand only (GUI_MANUAL_CHECK.md at the release).

<a id="rg26-12"></a>
### RG26.12 The friction below the transition gap: the journal moves less to the side than expected (#4152)

Done by a sub-agent in a worktree: the maintainer's observation reproduced and found to be the expected physics; the
friction terms are right. Reproduced with the journal of journalBearingDemo.py (R = 25 mm, L = 25 mm, c = 25 um,
0.02 Pa s, 5 kN, transition gap 3 um, damper 3e5 N s/m) at a constant 5 1/min, mu_d = 0.08, contact stiffness 5e10,
until steady. Checked in the code: the friction force of the asperities is part of the force on the journal center
(fVec of ContactPrimitiveForce includes fFriction) and its moment R f_t is added to the torque, with the sign of
(R u_r) x (f_t u_t) = R f_t a; the sliding velocity is R omega + e_t.u_t with omega relative to the bearing; the normal
force for mu N is the pressing contact force; frictionProportionalZone only acts below |v_s| = v_reg, and v_s = R omega
= 0.013 m/s at 5 1/min is 65 times the demo's v_reg = 2e-4 m/s - so it cannot change anything, as observed.

Measured (steady state, beta the attitude angle of Info, positive about the axis, omega > 0):

| case | eps | contact f_N | film share | beta | friction torque | torque/(F R) |
|---|---|---|---|---|---|---|
| dry (viscosity 0), mu 0.08 | 0.884 | 4984 N | 0 | -4.574° | -9.968 N m | 0.0797 |
| film + contact, mu 0.08, h_tr 3 um | 0.884 | 4881 N | 2 % | -3.97° | -9.765 N m | 0.0781 |
| film + contact, mu 0 | 0.884 | 4893 N | 2 % | +0.51° | ~0 | 2e-5 |
| dry, mu 0.3 | 0.884 | 4789 N | 0 | -16.70° | -35.9 N m | 0.287 |
| film + contact, mu 0.08, h_tr 0.5 um | 0.981 | 876 N | 82 % | +6.58° | -1.76 N m | 0.014 |
| film only (mu 0), h_tr 0.5 um | 0.981 | 785 N | 84 % | +7.54° | ~0 | 1e-4 |

The dry journal climbs the bore against the direction of rotation exactly to -arctan(mu_d) (4.574° for 0.08, 16.70°
for 0.3, to 1e-15), the lateral offset of the center e sin(arctan mu) = 0.07 c - 1.75 um, 0.9 mm in the drawing at
the magnification 500: the "much more to the left" is not what statics gives. Two effects make it smaller in the demo:
the film pushes the journal the other way, in the direction of rotation (Gümbel), so that the net angle is
-3.97° at eps 0.88; and at eps 0.98 (a transition gap of 0.5 um) the short-bearing film carries 82 % of the load even
at 5 1/min (F = mu omega R L^3/(4 c^2) eps sqrt(16 eps^2 + pi^2 (1-eps^2))/(1-eps^2)^2 = 4060 N at eps 0.98), so the
contact friction is only mu f_N = 70 N and the film's attitude dominates: the journal sits 6.6° on the side of the
rotation. Found on the way: sliding friction gives no damping of the swinging of the journal in the bore (the
friction force is mu f_N, independent of the tangential speed of the center when |v_s| >> v_reg) - without a damper
the dry journal swings about the angle -arctan(mu) with little decay; the demo's extra damper settles it.

Done: one sentence in the description of ObjectJournalBearing, *Mixed friction* (the climb to -arctan(mu_d) against
the direction of rotation, independent of v_reg and of the speed, the film moving the journal the other way); a check
in journalBearingMixedFrictionTest.py: a loaded journal sliding on the asperities without film at 5 1/min with a
damper, its center at the attitude angle -arctan(mu_d) after 0.05 s, relative error 6e-15 (result 10.7617 -> 11.7617,
+1 check); a sentence in revisions.md (1.15, the journal bearing for teaching and machines).

<a id="rg26-13"></a>
### RG26.13 The bases of the journal and of the bearing at their drawn positions (#4153)

Done by a sub-agent in a worktree: `visualizationSettings.connectors.journalBearings` has `showBasisJournal`,
`showBasisBearing` (bool, default False) and `basisSize` (float, default 0.2, as nodes.basisSize). The drawing of
ObjectJournalBearing draws with them the basis of the journal - the axes of the orientation of marker 0 - at the
center of the drawn journal, the journal center plus (k-1) times the eccentricity with the gapMagnification k, and the
basis of the bearing - the axes of marker 1 - at the center of the bearing cylinder; the drawing is the one of the
nodes, EXUvis::DrawOrthonormalBasis with the radius 0.025 basisSize and general.axesTiling, as lines with
nodes.drawSimplified, else as arrows - the bases look like the node bases. The node basis of the journal stays at the
real position. journalBearingDrawingTest.py: four checks - the defaults; with a journal turned by 0.3 rad at eps 0.5
and k = 50, three lines from k e along the turned axes of length basisSize (error 2e-10 of R, float32 graphics data);
three lines from the bearing center along x, y, z; no lines but triangles without nodes.drawSimplified (result
34.2682 -> 38.2682). Raytraced images of journalBearingDemo.py at the start (journal on the asperities) and after
0.2 s at 3000 1/min (eps 0.6, beta 46°): the journal basis at the center of the drawn journal, turned with it, the
bearing basis at the bearing center along x and y. In journalBearingDemo.py the node basis, which sat at the bearing
center off the drawn journal, is replaced by `showBasisJournal` with basisSize 0.02; the nodes stay drawn. The
section Drawing of the item (`drawing`, `drawingSettings`) names the new settings and nodes.drawSimplified,
general.axesTiling (test_itemDrawing.py); parameterConversionReference.txt recorded with the three new settings.

<a id="rg26-closed-2"></a>
### RG26 closed again — after RG26.12 and RG26.13 (2026-12-13)

- The diffs of RG26.12 (the description of the mixed friction, the test of the climb to -arctan(mu_d)) and RG26.13
  (showBasisJournal, showBasisBearing, basisSize; the drawing in CObjectJournalBearing.cpp by
  EXUvis::DrawOrthonormalBasis as the nodes) read once more: no leftovers, one drawing function shared with the nodes,
  the demo uses the new option instead of the node basis. Nothing raised. Not raised, for the maintainer: a friction
  law with mu rising at low speed, if a lateral motion beyond arctan(mu) is wanted; the sliding friction does not damp
  the swinging of a dry journal (constant mu f_N for |v_s| >> v_reg).

<a id="rg4-85-1"></a>
### RG4.85.1 — Two models of user function errors not judged under the fast module; the fast-module run for closing RG16.16, RG16.15, RG15.7, RG6 and RG26 (2026-12-13, #4167)

- The run for closing the groups (WORKFLOW.md section 8, venvExuP313): `exudev build --fast`, `runTestSuite.py
  --fast-module --parallel`: 10 of 609 test models failed, all 134 mini examples passed;
  `runPerformanceTests.py --fast-module` 41.5 s, `runPerformanceTests.py` 44.8 s (references 39.5 and 48-51 s).
- Eight of the failures were AVX2 drift of models new or changed since the last record (femSurfaceLoadTest,
  solidFEMFrameMotionTest, solidFEMRotorTurningFrameTest, journalBearingTorqueTest, journalBearingMixedFrictionTest,
  femEmbeddedPointTypesTest, markerSuperElementRigidSolidTest after #4151, jointAxisFeaturesMarkersTest), at most
  6e-11 relative: recorded again with `tools/recordAVX2References.py --write` (interfaceGenericODE2Test removed from
  the list as it agrees now).
- raytracerUserFunctionErrorTest (RG4.85) and caughtErrorRendererTest count the errors of user functions that arrive
  as `exudyn.ModelError`; exudynCPPfast compiles out `__PYTHON_USERFUNCTION_CATCH__`, so the ValueError arrives as it
  is and the models stop. They go into `NotJudgedOutsideRegularModule()`, as exceptionTypesTest, with the reason.

<a id="rg1-9-26"></a>
### RG1.9.26 — CMS.py scales modes by the signed maximum (2026-12-13, #4157)

Done by a sub-agent in a worktree: `_UnitConstraintModes` (CMS.py), which gives the static modes of an
averaging interface (RBE3, FlexibleIE; also in a mixed basis by `_MixedInterfaceModes`), divided all static modes of
one interface by `np.amax(modes)`, the largest positive displacement; the scale is one factor per interface, over all
its modes, as the docstring says ("scaled to the largest displacement 1"), and stays so. It is now
`np.max(np.abs(modes))`, the largest magnitude, which keeps the signs of the modes; before, a mode block whose largest
magnitude was negative had a largest displacement above 1, a block without positive entries had its signs turned, and
an all-zero maximum left it unscaled. No reference value of the suite moved: the unit translations of an interface
give displacements of 1 in the positive direction, and the unit rotations move nodes by their lever arms, below 1 in
models in m and symmetric about the center for even meshes - the signed and the absolute maximum coincide in all test
models (checked with a probe on a block in m, RBE3 and FlexibleIE: max 1.0, min -0.14). They differ for an interface of
nodes uneven about its center in mm: a block 1000 x 100 x 100 mm, Hex8 10 x 2 x 2, an RBE3 face of the nodes with z = 0
plus those with y = 0 and z < 60: the largest positive displacement was 0.57 of the largest magnitude, so the old
static modes reached 1.75. `hurtyCraigBamptonModesTest.py` checks this case as (7) (largest magnitude 1 to 1e-14, and
negative); its result stays 0. The motion of a reduced body does not depend on the scale of its modes (the modal
coordinates scale with it). One entry in revisions.md (*What can break a script*). The regeneration also brought
`docs/generated/testModels/ffrfSpinUpSolidTest.md` up to the model of e83b31128 (two removed lines).

<a id="rg1-9-28"></a>
### RG1.9.28 — the missing Args of the older FEM readers (2026-12-13, #4159)

Done by a sub-agent in a worktree: the docstrings of the issue in the Google style of their neighbours, each
argument with what it is and its unit or form, the Returns where the function returns something:
`ReadMatrixDOFmappingVectorFromAnsysTxt` (a summary of what the file holds, Args, Returns), `ReadNodalCoordinatesFromAnsysTxt`
and `ReadElementsFromAnsysTxt` (the file format in fileName, verbose; the elements reader said it read nodal
coordinates and returned an array - it returns a dict per element type), `FEMmodel.ReadNodalCoordinatesFromAnsys` and
`ReadElementsFromAnsys` (summary, Args), `GetNodeAtPoint` (the tolerance per coordinate, raiseException, the return
-1), `GetNodesInPlane`, `GetNodesOnLine` (the text copied from the cylinder function replaced: the segment from p1 to p2,
the tolerance also beyond its ends), `CreateLinearFEMObjectGenericODE2` (color), `CreateNGsolveBoundaryNodeSets`
(warnNodeSets), `CheckMassOrthogonality` (tolerance), `ObjectFFRFreducedOrderInterface` (rigidBodyNodeType: Euler
parameters, rotation vector or Rxyz, as exu.NodeType or string). `ReadMatrixFromAnsysMMF` got its Args with RG1.9.29.
No code changed; the pages FEM.importAnsys, FEM.mesh, FEM.CMS, FEM.ngsolveInterface and FEM regenerated. No entry in
revisions.md (documentation only).

<a id="rg1-9-29"></a>
### RG1.9.29 — ReadMatrixFromAnsysMMF reads the Matrix Market header (2026-12-13, #4160)

Done by a sub-agent in a worktree: `ReadMatrixFromAnsysMMF` (importAnsys.py) skipped the comment lines and
added the transposed entry of every off-diagonal entry, whatever the file said, so a `general` file got the sum of
each entry and its transposed one. It now reads the header line `%%MatrixMarket matrix coordinate <field>
<symmetry>`: `general` gives the entries as they are, `symmetric` (what Ansys writes) one triangle plus the mirrored
off-diagonal entries, `skew-symmetric` those with the opposite sign; a file without header line is read as symmetric,
as before. The array (dense) format, `complex` and `pattern` fields and an unknown symmetry are refused with a
ValueError naming the file and, for the array format, `FEMmodel.ReadMassMatrixFromMatrixMarket`, which reads it by
scipy. The entries are read by `np.loadtxt` instead of a loop over lists; blank lines and comments after the header are
skipped; the return value is unchanged (triplets row, column, value, 0-based, nEntries x 3; the mirrored entries now
follow the read ones instead of being interleaved, which the CSR conversion does not see). The new test model
`fem/ansysMatrixMarketTest.py` writes four 3x3 files into the output folder - general, symmetric (lower triangle),
skew-symmetric, symmetric without header line - compares the read matrices with the dense ones exactly and, if scipy is
installed, with `scipy.io.mmread`, and checks the refusal of an array file; result 84.0 (the sum of the absolute values
of the four matrices, 28 + 22 + 12 + 22, plus the failed checks). The Ansys rotor models (compareAbaqusAnsysRotor-
Eigenfrequencies, objectFFRFreducedOrderStressModesTest), whose files are symmetric, are unchanged. One entry in
revisions.md (*What can break a script*).

<a id="rg16-17-6-done"></a>
### RG16.17.6 — ffrfHyperReducedLinkTest.py differs by 4 percent between environments (2026-12-13, #4161)

Done by a sub-agent in a worktree (wt_RG16.17.6, branch rg16176, venvP315; runs also in venvExuP313 and, with the
source before #4151 built into it, venvP312).

- **Still there, hidden**: after #4151 both environments gave the reference 0.0672166414519975 (venvP315 numpy 2.5.3:
  0.06721664145113437, venvExuP313 numpy 2.5.5: 0.06721664145114498), and so did the source before #4151 in venvP312.
  But a relative perturbation of 1e-13 of the snapshots `U` gave 0.06473314229914268 with one random seed - the
  value of the issue - and 0.0672166414 with others, in the old and in the new source alike: the result was decided
  by round-off, and the agreement after #4151 was luck. #4151 did not cause or fix it.
- **The choice**: the greedy step of the Lawson-Hanson NNLS of `TrainECSW` (`_NNLS`, the column of the largest
  `G^T r`). The bar 1 x 0.1 x 0.1 of 10 x 6 Tet10 and its training states (the snapshots of all directions with both
  signs) are symmetric, and the mirror elements tie: in the first choice columns 50 and 20 differed by 3.0e-11
  relative, later ties by 2.2e-11 to 1.6e-10 (choices 2, 4, 6, 10), while all other gaps between the best and the
  second column were 6.7e-3 to 0.6. The first tie decided by round-off led to another set of 53 elements (7 of them
  exchanged, 12, 22, 23, 25, 33, 34, 38 against 17, 18, 19, 28, 31, 32, 39) with the same training residual
  (0.0087355518 both) but a reduced link 4 percent different in its error against the full mesh.
- **Done**: `_NNLS` takes the first of the columns whose `w` is within 1e-6 (relative) of the largest - four orders
  above the ties and below the real gaps. The docstrings of `_NNLS` and `TrainECSW` and the ECSW paragraph of
  FEMmodes.md say that elements of equal benefit (mirror images) are taken in a fixed order; revisions.md under *What
  can break a script*. The column order is that of the fixed random permutation of the elements of `TrainECSW`.
- **Agreement**: the same 53 elements under perturbations of the snapshots of 1e-13, 1e-12 and 1e-11 (five seeds);
  unperturbed 0.06473314234540073 in venvP315, 0.06473314234541987 in venvExuP313 (patched `_NNLS`) and in venvP312
  with the C++ before #4151: 3e-13 relative. The remaining sensitivity to perturbed snapshots (1.6e-9 at 1e-13,
  3.4e-7 at 1e-11) comes from `EnrichBasis`, whose columns of nearly equal singular values are fixed only to
  eps/gap within their span (the basis moved by 6.5e-9 for a 1e-13 perturbation); the span and the sampled elements
  stay, the environments do not reach it (their snapshots agree bit for bit).
- **Correction (2026-12-14, main session)**: the sensitivity is not an orientation within the span. Measured on the
  basis of ffrfHyperReducedLinkTest.py (57 added columns, the smallest gap between singular values 5.7e-4 relative,
  no ties): perturbed shapes of 1e-16, 1e-13, 1e-11 move the added columns by 1.7e-11, 2.1e-9, 3.0e-7 and their span
  by 1.7e-11, 1.7e-9, 9.8e-8 (the columns of the smallest singular values, near the cut at the tolerance); a
  canonical orientation (Ritz vectors of the stiffness in the added span) leaves it at 7e-11, 8e-9, 7e-7. It is the
  conditioning of the truncated decomposition near the cut, not fixed by an orientation; no issue raised.
- **Reference**: ffrfHyperReducedLinkTest.py 0.0672166414519975 -> 0.06473314234541987 (the position error of the
  link 0.63 instead of 0.66 percent of its length, the torque error 5.8 instead of 6.1 percent; the checks unchanged).
  femHyperReducedForceTest.py, femReducedSolidForcesTest.py and ffrfSpinUpSolidTest.py, the other users of
  `TrainECSW`, unchanged.
- Gates (venvP315): build; regenerate.py (FEM.reducedNonlinear.md, and the drift of ffrfSpinUpSolidTest.md left from
  e83b31128); runTestSuite.py --parallel: all 606 test models and 134 mini examples; pytest; checkAll.

<a id="rg1-9-32"></a>
### RG1.9.32 — Leftovers of the FFRF texts (2026-12-13, #4164)

Done by a sub-agent in a worktree (`wt_RG1.9.32`, branch `rg1932`, venvP312):

- **CObjectFFRFreducedOrder.cpp**: the commented-out code around the access-function Jacobians (GetPositionJacobian,
  GetRotationJacobian, GetMassWeightedPositionJacobian, which replaced GetAccessFunctionBody) removed: three `//pout`
  dimension prints, the commented `GetRotationParameters` and `MultMatrixTransposedMatrix` lines, the trailing
  `// RigidBodyMath::EP2Glocal(rot)` remarks and the Python formulas of the former FEM.py (`self.mPhitTPsi.T @ ...`,
  `g.T @ (self.totalMass*np.eye(3))`); the comments that remain name the blocks of the matrices they fill,
  `[I, -A tilde(u) Glocal]` and `[m I, -m A tilde(chi) Glocal, A mPhitTPsi]`. No code changed.
- **solver.md, explicit Lie group integrators**: 'FFRFreducedOrder will be extended to such nodes in the near future'
  was stale - `ObjectFFRFreducedOrder` on `NodeRigidBodyRotVecLG` (`ObjectFFRFreducedOrderInterface(...,
  rigidBodyNodeType=exu.NodeType.RotationRotationVector)`) already runs with the explicit Lie group integration. A probe
  (free beam spinning and tilting, RK44) gave the rotation matrix 5e-13 and the modal coordinates 4e-15 from Euler
  parameters, without `useLieGroupIntegration` 0.87 off. The text says so; the section has the label
  `sec-explicitsolver-liegroup`. Tested in ffrfGeometricStiffeningTest.py, new part (7): the tilting rotor of (6) on
  NodeRigidBodyRotVecLG with RK44 and the Lie group integration against Euler parameters with RK44, 0.005 s in 1000
  steps (the 400 steps of 0.02 s of (6) are unstable for the explicit solver): 8.5e-16; checked < 1e-9, the result
  unchanged, +0.3 s.
- **The citation of Holzinger, Zwoelfer, Trainotti, Gerstmayr**: FEMredesign.md gives Multibody System Dynamics 68
  (2026) 223-247, doi:10.1007/s11044-025-10126-5, not marked as unverified; the 2025 elsewhere is the year of the
  online publication in the DOI. Now 'Multibody System Dynamics 68 (2026)' in FEMmodes.md and the headers of
  ffrfRotorWithDisks.py and ffrfBladedRotor.py, 'Holzinger et al. (2026)' in ansysTextMeshRotorTest.py,
  ffrfRotorTwoDisksTest.py and two comments of runTestSuiteRefSol.py. Left: the releaseNotes of the closed #4041
  ('(2025)', thus CHANGELOG.md) and the log, both history.
- **FEMredesign.md header 'Checked against the code on 2026-12-07'**: no longer there - removed in fba43e382 (RG15.7);
  nothing to do.
- The regeneration also brought docs/generated/testModels/ffrfSpinUpSolidTest.md up to e83b31128 (the Newton tolerance
  of the hyper-reduced body removed there).
- Gates: build OK; regenerate.py clean after the commit; runTestSuite.py --parallel 611 test models and 134 mini
  examples passed, no reference changed (ffrfGeometricStiffeningTest 3.200830156486574 against 3.2008301563978367,
  8.9e-11 within its tolerance 1e-8; the parts before (7) are not touched by this step, the shift is that of the
  strain of the solids of #4151 in the spin-up); pytest exit 0; checkAll OK (only the known solver.py __all__ order).
  Commit 6d3f69e12 on rg1932.

<a id="rg15-11-13"></a>
### RG15.11.13 — a mesh of hexahedra, wedges and pyramids converted into tetrahedra (2026-12-13, #4168)

- Done by a sub-agent in a worktree (branch rg151113, venvP311): `FEMmodel.ConvertToTetrahedra()` (exudyn.FEM.mesh,
  next to `ConvertToQuadraticElements`) splits Hex8, Wedge6 and Pyramid5 into Tet4 and Hex20 and Wedge15 into Tet10;
  Tet4 and Tet10 stay. Returns the element number of the original mesh of each tetrahedron. Hex27 and Pyramid13 do
  not exist in exudyn.FEM, so nothing had to be refused for the type.
- The split: each element as the cones from its corner of the smallest node number to the triangles of the faces that
  do not contain it - 6 tetrahedra per hexahedron, 3 per wedge, 2 per pyramid -, a quadrilateral split by its
  diagonal from its corner of the smallest node number (Dompierre et al. 1999). The faces at the first corner have
  that corner as their smallest one, so the cones split them by the same rule: the split conforms with every
  neighbour without knowing it. For a convex element the cones from a corner over the faces away from it are always
  a tetrahedralization (the pulling triangulation), whatever the diagonals of the far faces: the configurations of
  Dompierre that need an interior point are those with the diagonals in a cycle, which the rule of the smallest node
  number never gives.
- The centroid as interior point is the fallback for strongly distorted elements only: one cone tetrahedron not
  oriented as the element -> 12, 8 or 6 tetrahedra about a new node at the centroid (mean of the corners; for Hex20
  and Wedge15 the shape functions at the natural centroid). An element turned inside out by both splits raises a
  ValueError. Measured on 10000 random hexahedra per amplitude (unit cube, corners moved by N(0, sigma), random node
  numbers, det J > 0 at corners and centroid): sigma 0.05 and 0.1 all by the cones; sigma 0.15 0.6 percent centroid,
  0.2 percent refused; sigma 0.2 3 and 2 percent; refused ones occur also with a smallest scaled Jacobian above 0.4,
  as a strongly warped bilinear face has no tetrahedralization with the given diagonals.
- Tet10 mid nodes: the edges of the element take its mid nodes; a new edge (a face diagonal, the diagonal 0-6 of a
  hexahedron, an edge to the centroid) gets a node keyed by its two end nodes, shared by all elements (also by a Tet10
  of the mesh with that edge), placed by `exudyn.cFEM.ShapeFunctions` of the element at the natural midpoint: the
  face centre of Hex20 and of the quadrilaterals of Wedge15 depends on the 8 face nodes only, so both neighbours give
  the same point; a warped face gives the face centre, not the midpoint of the straight diagonal.
- Orientation by `_PositivelyOrientedTets` of CMS.py, imported (not moved: CMS.py is edited by another agent).
- Sets: element sets get the tetrahedra of their elements; surface sets the tet faces on their faces (the face's
  triangles by the same diagonal rule, looked up by sorted corners); node sets the new mid nodes between two of their
  nodes, weight 0; materials per element set stay; surface recomputed; matrices, modes, interfaces deleted; ties refused.
- Test model fem/femConvertToTetrahedraTest.py (0.8 s): sheared blocks of the five types - 6, 3, 2 per element,
  volume and consistent mass to 1e-13, every tet face shared by at most two tets and the area of the faces of one tet
  equal to the surface area (conformity), CheckMesh, sets; bars of Hex8+Wedge6+Pyramid5 and of Hex20+Wedge15 blocks
  (4 x 2 x 2 cells each, two materials by element set), static deflection under gravity and a tip load: Hex20+Wedge15
  converted 0.35 percent from the original mesh, the linear bar converted within 1.4 percent of the bar of Tet4
  blocks (Tet4 is 42 percent stiffer than Hex8 here and couples y and z bending through the diagonals of the
  structured split - a property of Tet4, the Tet4 blocks of CreateBlockMesh do the same), the traction force on the
  converted surface set; J2 plasticity on converted cubes of Hex8 and Hex20 against the analytic uniaxial path to
  1e-14; a distorted hexahedron split about its centroid; refusals (ties, a folded hexahedron). Reference
  -0.6735576582883812 (the tip deflection of the converted quadratic bar). Raytraced images of both bars before and
  after the conversion, at the start and the end of the static solution, checked.

<a id="rg15-closed"></a>
### RG15 closed — the cleanup review of the group (2026-12-13, sub-agent)

Done by a sub-agent in a worktree (branch `review15`, venvP313):
- Read once more: the steps RG15.2 to RG15.6 and RG15.8 to RG15.11 (RG15.7 had its own review, anchor
  `rg15-7-closed`): the C++ of `ObjectSolidFEM`, `ObjectSolidElement`, `ObjectSolidTetrahedron` (src/ImplObjects),
  the kernel in src/Solids/ and src/System/CMaterialSolid.h, the bindings PySolid*.h; the item definitions of the
  three objects and of the materials; `CreateSolidFEM`, `CreateSolidElementsFromFEM` and `InitialStressFromFunction`
  (FEM/nonlinear.py); the manual pages FEMsolids.md and FEM.md; internals/solidTetrahedra.md and materials.md; the
  design notes FEMredesign.md section S7, materials.md, solidElements.md and surfacePressure.md; the headers of the
  test models in TestModels/solids and TestModels/fem of these steps.
  Changed, no reference value moved:
  - FEMredesign.md S7: the sketch of 2026-12-08 with its column "today" (4 or 10 columns, an `elementTypes`
    parameter, `pointStart[e]`, "Open, for the build") replaced by what is built, briefly: the padding (kept by
    RG15.11.9), `ElementLayout` and `uniformLayout`, the rule check, the FEMmodel functions, the history for the
    tetrahedra only (#4168); 48 to 25 lines.
  - internals/solidTetrahedra.md: `ObjectSolidFEM` was "a mesh of one element type" in the introduction, and section 10
    said it "takes the elements of any one type, the type from the number of columns" with the strides of one type -
    now the per-element layout and the strides of a mesh of one type; the tasks of a mixed mesh by their cost; the
    refusal of the history names where it is checked instead of pointing to FEMredesign.md.
  - design/materials.md: "today each mesh has its own node, so meshes of several materials conduct no heat across
    their interface" - a mesh of several materials is one object since #4028 and conducts across them; what is open
    is a temperature node shared by separate objects, and the single elements of both kinds with a temperature node.
  - `InitialStressFromFunction` named `ObjectSolidFEM` and `ObjectSolidTetrahedron` only and returned a numpy array
    for an `ObjectSolidElement`; now the three objects, a list for both single elements as their `initialStress` is.
  - `ElementInitialStress` of CObjectSolidFEM.cpp: the unused argument of the element dropped (7 calls).
  - Texts: the item page of `ObjectSolidFEM` said "for a material with a history ..., if a material has a history"
    twice; the comma missing in the overall description of `ObjectSolidElement`; the comment of `Layout` "as fast as a
    mesh of one type was before the types could be mixed"; the comment of `_WarnHex20InRows` pointed to the design note
    solidElements.md, now to internals/solidTetrahedra.md section 10, where the zero-energy modes are counted; the
    header of loadSurfacePressureTest.py named the refused `ObjectFFRFreducedOrder` without saying that only `Follower`
    is refused there (`BodyFixed` works since #3986).
- Checked and kept: no commented-out code, debug output or unused functions in src/Solids/, the three objects and
  CMaterialSolid.h (each function of these headers is called); FEMsolids.md and FEM.md describe the current state
  (seven types, mixed meshes, the heat equation of every type, the limits); the item pages of the materials; the
  CMS-side duplicates are those of #4156 (RG1.9.25). The Python table `_solidElementPoints` (nonlinear.py) mirrors
  `SolidElementInfo` and says so. solidDeformationScaleTest.py builds its Hex20 block of `ObjectSolidElement` on
  purpose (the single elements against the mesh).
- Generated: docs/generated/testModels/ffrfSpinUpSolidTest.md was not regenerated by the last commit (e83b31128) and
  comes with this one.
- Proposed (see the report): the design notes solidElements.md and surfacePressure.md have served - their decisions
  into the internals, the notes removed, internals/solidTetrahedra.md renamed for the seven types; the overlap of
  loadSurfacePressureTest.py with solidFEMPressureTest.py and the names femSolidElementTypesTest.py /
  solidFEMElementTypesTest.py; the element-type table of `SolidElementTypes.h` for Python through `exudyn.cFEM`
  instead of the mirror in nonlinear.py, with `builtTypes` named for what it is now.
- Gates (venvP313): build; regenerate clean after the commit; suite --parallel 611 and 134 pass, no result changed;
  pytest; checkAll (the known solver.py order).
- In the main session after the merge: the texts of the review on the history limitation name `ConvertToTetrahedra` (RG15.11.13, merged at the same time); the proposals raised as #4174-#4176 (RG1.9.37-39), the Hex20 count with #4173 (RG1.9.36). RG15.11.6 was closed as a known gap by the maintainer (2026-12-13). Gates on the merged v2-dev (venvExuP313): build, regenerate, suite --parallel 613 and 134, pytest, checkAll. Closing the group with the fast module (V1.14.392): suite --fast-module --parallel 608 of 609 and 134 (exceptionTypesTest.py not judged outside the regular module), the new femConvertToTetrahedraTest.py differs by 1.8e-12 and got its AVX2 reference (recordAVX2References.py --write); performance tests 37.4 s fast, 49.1 s regular (reference 39.5 s and 48-51 s).

<a id="rg4-85-closed"></a>
### RG4.85 and RG4.90 closed; the new groups RG27 and RG28 (2026-12-14, main session)

- RG4.90: gearBacklash.py checked by the maintainer. RG4.85: run by the maintainer in Spyder,
  raytracerUserFunctionErrorTest.py stopped at `faulthandler.dump_traceback_later` with `io.UnsupportedOperation:
  fileno` - the stderr of ipykernel has no file descriptor. The watchdog of this model and of
  drawingErrorMainThreadTest.py is skipped there now (`io.UnsupportedOperation`, `AttributeError`); the test suite
  keeps it. Checked with a stderr without file descriptor and with the render window open: errors caught 6, the brick
  drawn (2500 red pixels), the image with the running window in 0.002 s - the check by hand of RG4.92.
- The renderer: the maintainer agreed on 2026-12-14 to the design notes rendererRefactoring.md and modernRenderer.md
  (sokol on GL first, the renderer chosen per process by `exudyn.special.renderer.useModern`, no new settings group, the
  exact clipping plane, `shared_ptr<const GraphicsMesh>`, the hidden-window image test, the automatic fallback below GL
  4.1), and moved the decision on removing the legacy renderer after M7. New groups RG27 (refactoring, 10 steps,
  #4177-#4186, with #4169-#4171 in RG27.1) and RG28 (modern renderer, M0-M10 as RG28.1-RG28.11, #4187-#4197). The
  design notes have a section on where the renderer can fail during the transition and its safeguards.
- RG16.17.4 closed: #4104 resolved earlier, its remaining parts were RG16.17.4.1-3.

<a id="rg1-9-37"></a>
### RG1.9.37 — The design notes solidElements.md and surfacePressure.md into the internals (2026-12-14, #4174)

Done by a sub-agent in a worktree: the two design notes of RG15.8 (`docs/dev/design/solidElements.md`, 171 lines) and
RG15.10 (`docs/dev/design/surfacePressure.md`, 177 lines) were read statement by statement against the sources
(`src/Solids/`, `CMarkerNodesSurface.cpp`, `CMarkerSuperElementSurface.cpp`, `CMarker.h`, `CLoad.cpp`,
`CSystem.cpp`, `CSystemJacobians.cpp`, `checkPreAssembleConsistenciesMarkers.cpp`, `mesh.py`, `nonlinear.py`), the item
pages (`ObjectSolidElement`, `LoadSurfacePressure`, `MarkerNodesSurface`) and the manual (`FEMsolids.md`, `FEM.md`).
Most of them was already said: the rule table per type is on the item page of `ObjectSolidElement`, the zero-energy
counts, the pyramid, the mixed meshes and the conformity measurements in section 10 of the internals, the FEMmodel
functions (`GetSolidElementsByType`, `GetEmbeddedPoint`, `TieSurfaces` with its patch-test limit) in their docstrings
and `FEM.md`, the modes, forces and Jacobians of the pressure on the item page of `LoadSurfacePressure` and in the
manual section *Surface pressure*.

- Taken over into `docs/dev/internals/solidElements.md` (renamed from `solidTetrahedra.md` by `git mv`; it covers all
  seven types): section 5 rewritten as *The faces and the pressure on them* - the face table of the types and its
  Python copy `_solidElementFaces`, what `SolidFaces.h` computes on faces of 3/4/6/8 nodes (`FaceShapeFunctions`,
  `FaceMassMatrix`, `FacePressureForces` with the exactness of its rules), that the objects have no pressure parameters
  and both surface markers call the one face integration; the load itself moved to `surfaces.md`. Section 10 gained
  the decision *two single elements and one mesh object* (why `ObjectSolidElement` exists beside the mesh object, why
  one `ObjectSolidFEM` of all types rather than one per type on shared nodes), that a history of `ObjectSolidElement`
  is not built (it would need a data node and `dataNodeNumber`), and Hex8 locking with C3D8I and B-bar not built.
  Section 1 no longer claims pressure faces of `ObjectSolidTetrahedron` (removed in RG15.10.4).
- Taken over into `docs/dev/internals/surfaces.md`, new section 7 *The pressure on a surface*: the marker interface
  (`GivesSurfacePressure`, `ComputeSurfacePressure`, the default refusing `MarkerRigidSurface` and
  `MarkerShellSurface` at `Assemble`), `MarkerSuperElementSurface` through the access functions of its mesh nodes,
  `MarkerNodesSurface` with indices into `nodeNumbers` (why) and no contact surface, the modes per body with the
  reasons (BodyFixed refused where it would silently equal Reference), the branches of `ComputeODE2SingleLoad` and
  `JacobianODE2Loads` (Reference skipped, Follower analytic $J_i^T K_{ij} J_j$, BodyFixed numerical), a table of the
  decisions (load not object parameter; one pressure per load, no `patches`, the hydrostatic user function not built;
  one face size per marker and why not -1 padding; quadrilaterals for the pressure only); the plates-and-beams follower
  sentence moved here from the solid page; the pressure tests in section 9. Two rows in the file table. Sections 7-9
  became 8-10 (`design/curveMarkers.md` cited section 9, updated).
- Dropped: the state tables and the history of the sub-steps, section 1 of both notes (the code before the change),
  the migration section, the build-list remark, the size estimate (already in section 10), the statement that
  `GetLoadValues` gives the pressure times the load factor (the code and the test give the pressure itself), the
  `exu.PressureMode` decision (on the item page), the old decision text "one `ObjectSolidFEM` per tetrahedral type and
  an `ObjectSolidElement` per other element" (superseded by option (b), built in RG15.11).
- Links: `solidTetrahedra` replaced by `solidElements` in 15 tracked files (ARCHITECTURE.md, internals/README.md
  twice incl. the toctree, femPackage.md, materials.md, design/FEMredesign.md, design/materials.md, manual
  FEMsolids.md, nonlinear.py comment, six `src/Solids/*.h` headers and `CMaterialSolid.h`); the README rows of both
  internals pages updated. docs/revision, CHANGELOG.md, docs/generated and tools/issueTracker keep the old names.

Gates (venvP311): build OK (88.6 s); `regenerate.py` a no-op after the commit; `runTestSuite.py --parallel` 612 of 613
test models and 134 of 134 mini examples pass, `ffrfRotorTwoDisksTest.py` differs by -4.3e-13 (tolerance 5e-14) also
when run alone - it is in the list of models whose results depend on the BLAS of numpy (numpy 2.4.6 in venvP311, the
reference from venvExuP313), unrelated to this commit, which changes comments and documentation only; pytest about 2490 passed, 24 skipped, 1 failed: the same `ffrfRotorTwoDisksTest.py`, same value; `checkAll.py` only the known `solver.py __all__` order; a link check of the changed Markdown files found
no broken relative link or `{doc}` target.
- In the main session after the merge: the header of CMarkerNodesSurface.cpp said faces of 3 or 6 nodes, now 3, 4, 6 or 8 (found by the sub-agent). The failure of ffrfRotorTwoDisksTest.py in venvP311 is that of the numpy BLAS (the model is listed for it); it passes in venvExuP313.

<a id="rg1-9-33"></a>
### RG1.9.33 — An internals page for the stiffening of reduced bodies, FEMredesign.md section 5 reduced to what is open (2026-12-14, #4165)

Done by a sub-agent in a worktree:
- New page docs/dev/internals/reducedStiffening.md, every statement read against stiffening.py, CMS.py
  (ComputeMassAndStiffnessMatrices with prestressState, ComputeCampbellDiagram, ObjectFFRFreducedOrderInterface,
  _InertiaRelief, _FixedStaticResponse, _MatrixContainers), FEMcore.py (the modeBasis setter), nonlinear.py
  (MeshEvaluator), analysis/rotordynamics.py (_MatrixModes), CObjectFFRFreducedOrder.cpp (ComputeODE2LHS,
  ComputeJacobianODE2_ODE2, GetAvailableJacobians), checkPreAssembleConsistenciesObjects.cpp and the item definition:
  the files; what the FFRF body has from the kinetic energy and what the stiffening adds; the geometric stiffening
  matrices (the unit loads per load case, the support of the basis, the static responses, the central difference of
  the MeshEvaluator tangents with its step, the projection, outsideBasis and its warning, the stored dict and the 6m x m
  parameter); the parametric stiffening (Newton's method of the static states with continuation in Omega^2, the
  global basis of basisFunction, the static states and their rotations added, the fit with Kbar_0 fixed, the
  offsets); the force and the Jacobian chain of ObjectFFRFreducedOrder (C = df/domega, the blocks of q, of the rotation
  parameters and their velocities, Euler parameters and Tait-Bryan angles), the Assemble checks; the reduced Campbell
  diagram (the matrices of Omega^2 and Omega^2k); the decisions P6, P9, P12-P16, P18 with their reasons; the tests of
  each part. Listed in internals/README.md (table and toctree); femPackage.md got the missing row of stiffening.py.
- FEMredesign.md section 5 (from 285 to about 60 lines): R0-R6 kept as one line each (sections 6 to 8 cite them), the
  physics of 5.1, the baseline of 5.2, the methods, interfaces and measurements of R0-R6 left (they are in the new page,
  the manual FEMmodes.md and the log, anchors rg16-15-... and rg16-16-...); the open points: the accelerations (P9;
  the matrices of angularAcceleration and acceleration are computed and stored but not passed to the object), the
  variants of the R4 tests not built as planned (test 1 against ANCF left out; test 2 the reduced blade and the full
  mesh with FrameMotion both against Hodges and Rutkowski, not against each other; test 5 as a time response, not as
  two Campbell diagrams), a new stiffness matrix does not clear modeBasis nor the stiffening (open since RG16.15.2),
  orthotropic bearings only at standstill (P17), beyond R6 the force of tier 4 (P18). The header says tier 3 is built,
  the list of internals pages names the new page. No link into section 5 by anchor existed (git grep); section 6 not
  touched.
- Manual: nothing wrong found in FEMmodes.md (the stiffening section) and the item description; no change.
- Gates (venvP314): build (the installed wheel was 1.14.386); regenerate clean after the commit - it also regenerated
  the pages of drawingErrorMainThreadTest.py and raytracerUserFunctionErrorTest.py, whose watchdog change of 6563945b6
  had not been regenerated; suite --parallel 613 and 134 pass; pytest exit 0; checkAll (the known solver.py order).
- In the main session: the finding "a new stiffnessMatrix does not clear modeBasis and the stiffening" raised as #4198 (RG1.9.40).

<a id="rg1-9-30"></a>
### RG1.9.30 — One check of the parametric stiffening data for the Campbell diagram and AddObjectFFRFreducedOrder (2026-12-14, #4162)

Done by a sub-agent in a worktree:
- Found: `FEMmodel.ComputeCampbellDiagram(reduced=True, parametricStiffening=True)` checked `fem.parametricStiffening`
  in one condition of its own (empty, `basisColumns`, `rotationAxis` equal to its argument) with one message for all
  three; `_ParametricStiffnessParameters` of `AddObjectFFRFreducedOrder` checked empty and `basisColumns` and took the
  axis as `np.eye(3)[rotationAxis]` - a stored axis -1 (an edited or loaded dict) became z without a message, 3 an
  `IndexError`.
- Done: `stiffening._CheckParametricStiffening(parametricStiffening, numberOfModes, where, rotationAxis=None)` -
  missing, another basis, an axis not 0, 1 or 2, and with `rotationAxis` given another axis, each with its own message
  (the axis message names both axes); `_ParametricStiffnessParameters` and the Campbell diagram call it, so
  `AddObjectFFRFreducedOrder` (and `mbs.CreateFFRFReducedOrderObject`) refuses what the diagram refuses.
- Test: femParametricStiffeningTest.py (6) - `Refused` checks the message; the diagram of the matrices of another
  axis names "belong to the rotationAxis 2, not to the rotationAxis 0"; with the stored axis -1 both
  `AddObjectFFRFreducedOrder` and the diagram refuse with "have the rotationAxis -1, which is not 0, 1 or 2". Result
  unchanged (26.83401866665956).
- revisions.md 1.15, *Errors that say more*. The regeneration also brought the generated pages of
  drawingErrorMainThreadTest.py and raytracerUserFunctionErrorTest.py up to their sources (left from the commit
  6563945b6).

<a id="rg1-9-31"></a>
### RG1.9.31 — ComputeMassAndStiffnessMatrices(prestressState) without the linear stiffness it discards (2026-12-14, #4163)

Done by a sub-agent in a worktree:
- Found: with `prestressState`, `FEMmodel.ComputeMassAndStiffnessMatrices` assembled the mesh in a system of
  `CreateSolidFEM`, called `ComputeLinearizedSystem` for M, K and D, and replaced K by the tangent of the
  `MeshEvaluator`; the linear stiffness and the damping Jacobian were computed and thrown away.
- Done: in that path only the mass matrix of the system, by `MainSolverStatic` (`InitializeSolver`,
  `ComputeMassMatrix`, `GetSystemMassMatrix(sparse=True)`, with `DeactivateWritingOfSolvers` and the sparse solver
  type, as `ComputeLinearizedSystem` does it); the path without `prestressState` unchanged.
- Results identical: M and K bitwise equal to before (scipy CSR, same nnz, max difference 0.0) for a block of Hex8 and
  of Tet10 with 3075, 19683 and 139587 coordinates at a non-zero prestress state. The test models with
  `prestressState` (femMeshEvaluatorTest, femPrestressedStiffnessTest, femReducedCampbellTest,
  femParametricStiffeningTest, ffrfRotorTwoDisksTest) pass with unchanged references.
- Time (venvP312, the best of three calls): Tet10 block 80 x 8 x 8, 139587 coordinates, 3.12 s -> 1.21 s; Tet10
  19683 coordinates 0.315 -> 0.165 s; Hex8 19683 coordinates 0.327 -> 0.191 s; the linear path (without
  `prestressState`) took 3.1 s and 2.2 s for the large Tet10 mesh in the two runs (the machine was not idle), so the
  numbers carry about 30 percent of noise, but the prestressed path is now faster than the linear one.
- No entry in revisions.md (same results, only faster).

<a id="rg16-closed"></a>
### RG16.17 and RG16 closed — the cleanup review (2026-12-14, sub-agent)

Done by a sub-agent in a worktree (branch `review1617`, venvP315):
- Read once more: the steps RG16.17.1 to RG16.17.6 and their log entries; `exudyn.FEM.reducedNonlinear`
  (`ComputeModalDerivatives`, `ComputeNonlinearSnapshots` with `_StaticPath`, `EnrichBasis`, `TrainECSW` with `_NNLS`,
  `ComputeReducedSVKTensors`, `_ReducedSolidForcesData`), the parts of CMS.py, FEMcore.py, stiffening.py, nonlinear.py
  (`MeshEvaluator.ProjectedElementForces`, Python and `PySolidMeshEvaluator.h`) and mainSystemExtensions.py they touch
  (`hyperReduction` of `AddObjectFFRFreducedOrder` and `CreateFFRFReducedOrderObject`, the BestFit markers); the C++ of
  `ObjectReducedSolidForces`, its definition and its checks at `Assemble`; FEMmodes.md (the enriched basis, the
  hyper-reduced force), FEM.md, revisions.md, internals/femPackage.md and reducedStiffening.md, FEMredesign.md sections
  4, 6, 7 and 8; the test models femEnrichedBasisTest, femHyperReducedForceTest, femReducedSolidForcesTest,
  ffrfHyperReducedLinkTest and the hyper-reduced part of ffrfSpinUpSolidTest.
  Changed, no reference value moved:
  - **What is built out of the design note**: the new internals page `docs/dev/internals/reducedNonlinear.md` (the
    files, what stays exact, the enriched basis, the hyper-reduced force with the NNLS and the streaming, the SVK
    tensors, the item and the interface markers, the measurements behind the decisions - the tables of the former
    sections 6.2, 6.3, N4 and N5 condensed -, the decisions P10, P11, P18-P23 with their reasons, the tests), listed in
    internals/README.md. FEMredesign.md: section 4 (the background of tiers 3 and 4, 89 lines) and section 6 (320
    lines) reduced to what is built in a paragraph, the names N1-N6 and what is open (a cheaper tangent of the item,
    the snapshots of averaging interfaces, dynamic snapshots, the file of `ObjectFFRFreducedOrderInterface`, a fixed
    base, nonlinear stresses, damping); the "Beyond R6" point of section 5 is built and left the open list; the
    introduction and the tier table say tier 4 is built; the sub-steps RG16.17.2-6 with their issues; P8, P19 and P21
    without the removed section numbers, P21 to its decision; 993 to 635 lines.
  - **One place for the materials of the evaluator**: `MeshEvaluator.__init__` and `FEMmodel._ReducedSolidForcesData`
    resolved the material argument (None: the stored materials, `{elementSet: material}`, one material) with the same
    20 lines; now `nonlinear._MaterialsOfElements`, used by both. A hyper-reduction of the stored materials on a model
    whose materials were removed now raises the clear "no material given and none stored" instead of a TypeError.
  - **FEMmodes.md**: the sentence that the default `newton.absoluteTolerance` lies at the round-off of the residual of
    the stiff coordinates and $10^{-6}$ is needed was no longer true since #4151 (the tests run with the default);
    removed. "The damping is still computed from the linear stiffness" and the remark that a cheaper tangent would make
    the item faster (an open point, now in the design note) rewritten to what is; four overlong lines rewrapped.
  - **Texts**: the module header of reducedNonlinear.py "Saint Venant-Kirchhoff" as everywhere else "St.
    Venant-Kirchhoff"; an overlong docstring line of `TrainECSW` rewrapped. internals/femPackage.md: the row of
    reducedNonlinear.py shortened to the functions with the link to the new page, the row of nonlinear.py names
    `MeshEvaluator`.
  - **Test headers**: femEnrichedBasisTest.py said 85 percent for the linear basis (0.843 measured, 84 in the manual)
    and 0.5 for the modal derivatives (0.55); ffrfHyperReducedLinkTest.py said the Alternative markers give "errors
    ten times larger" - measured 14 percent of the length against 0.63 and three times the torque against 5.8 percent;
    the header now gives the numbers of the manual.
- Checked and kept: no commented-out code, debug output or unused functions in reducedNonlinear.py and
  CObjectReducedSolidForces.cpp (each helper called; `GetMaterial` checks again at run time what `Assemble` checked,
  as the material numbers can change); no issue numbers in docstrings and the item description (checkAll); the
  docstrings have Args and Returns; the item page and FEMmodes.md agree with the code (the parameters, the checks at
  `Assemble`, the refusals, the BestFit markers, the numbers of the tests); revisions.md describes the state. The
  comment citing #4161 at the tie rule of `_NNLS` and #4107 at the warning of the snapshots give the reason, as rule
  7 allows. The size of the mesh, `np.max(np.ptp(positions, axis=0))`, is computed in four functions as an expression,
  not a helper. The forceUserFunction prototype of femHyperReducedForceTest and femReducedSolidForcesTest are the
  cross-checks of the item (see the proposal on their overlap). The helpers `TipLoad`, `StaticFull`, `StaticReduced`
  repeated in the test models keep each model self-contained.
- Proposed (see the report): the free vibration of femHyperReducedForceTest (the prototype against
  `ObjectSolidFEM`) duplicates femReducedSolidForcesTest, which runs `ObjectSolidFEM`, the prototype and the item -
  removing it moves the reference of femHyperReducedForceTest; `ObjectFFRFreducedOrderInterface` to save and load the
  parameters of the item as it does the stiffening; `_SolidMaterialOf` out of CMS.py, as nonlinear.py imports it
  against the dependency rule of internals/femPackage.md ("CMS.py calls nonlinear.py, never the other way round");
  the cheaper tangent of the item (a parallel loop or the projection without the dense element tangent) as an issue,
  if RG16.17.5's proposal was not raised.
- Gates (venvP315): build; regenerate clean after the commit (the line numbers of FEM.nonlinear.md, the module line
  of FEM.md and FEM.reducedNonlinear.md, the two test-model pages); suite --parallel 608 test models (5 skipped, ngsolve/h5py) and 134 mini examples pass, no reference value
  changed; pytest exit 0; checkAll (the known solver.py `__all__` order). Commit cc0ea73bb on branch `review1617`.
- In the main session after the merge: the proposals raised as #4199-#4202 (RG1.9.41-44); the statement in the log of RG16.17.4.2 that ffrfSpinUpSolidTest keeps its absolute tolerance of 1e-6 is outdated - the model runs with the default since the maintainer dropped it (2026-12-13, e83b31128).
- Gates on the merged v2-dev (venvExuP313): build, regenerate, suite --parallel 613 and 134, pytest, checkAll. Closing the group with the fast module: suite --fast-module --parallel 609 and 134, no AVX2 reference to record; performance tests 36.1 s fast, 42.4 s regular (reference 39.5 s and 48-51 s).
