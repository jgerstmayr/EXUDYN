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
