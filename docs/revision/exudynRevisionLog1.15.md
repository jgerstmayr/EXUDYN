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
