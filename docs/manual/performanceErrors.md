(sec-performance-errors)=
# Performance, errors and solver failures

What Exudyn says when something goes wrong, what to do about it, and how to make a
model run faster. None of this is needed to write a first model, and all of it is
needed sooner or later.

(sec-overview-basics-errors)=
## Errors: what Exudyn raises, and what to do about it

Every error that Exudyn reports from its C++ core arrives in Python as an exception with a
**type**. The type answers the first question a user has -- **whose mistake was it** --
before the message is even read.

All of them derive from `exudyn.ExudynError`, and each of them **also** derives from
the built-in exception that fits, so that `except ValueError` catches it as
well:

- `exudyn.ExudynTypeError` (also a `TypeError`): the object cannot be that parameter at all -- a list where a number belongs, a string where a function belongs.
- `exudyn.ExudynValueError` (also a `ValueError`): the kind of value is right and the value is not -- a vector of the wrong length, an unknown parameter name, `numberOfSteps=-1`, an output variable this item does not have.
- `exudyn.ExudynIndexError` (also an `IndexError`): an index outside its range -- `mbs.GetObject(99)` in a system with three objects.
- `exudyn.ModelError` (also a `ValueError`): the model **as built** does not hold together -- a load on a marker that does not exist, a node used by an object but never added, a function called before `mbs.Assemble()`. Most of these are raised by `Assemble()`, which checks the whole system.
- `exudyn.SolverError` (also a `RuntimeError`): the solver cannot continue -- a singular system matrix, no convergence, divergence. See {ref}`sec-overview-basics-convergenceproblems` for what to do.
- `exudyn.NotImplementedFeatureError` (also a `NotImplementedError`): the feature or the combination does not exist -- a jacobian that is not implemented for this element, a solver that cannot handle this constraint. **Neither your mistake nor a bug**; the message usually names a way around it.
- `exudyn.ExudynArithmeticError` (also an `ArithmeticError`): division by zero, root of a negative number.
- `exudyn.InternalError` (also a `RuntimeError`): an Exudyn invariant broke. **This one is a bug in Exudyn, not in your model** -- please report it with the message and, if possible, a model that shows it.

 So `except exudyn.ExudynError` catches everything Exudyn raises, while
`except IndexError` or `except ValueError` still do what they always did.

(sec-overview-basics-errors-solver)=
### Catching a solver failure

The case with a concrete action behind it: a solve that fails is a normal event in a parameter
study, and it should not end the study.

```{include} /docs/generated/notebooks/snippets/solving-solverError.md
```

 In a parameter variation, score the failed run instead of letting it stop the sweep:

```{include} /docs/generated/notebooks/snippets/solving-parameterFunction.md
```

 Note that `except exudyn.ExudynError` does **not** catch
`KeyboardInterrupt`. CTRL-C stops the current simulation, which then returns normally, so a sweep goes on with the next
run; pressing CTRL-C twice raises `KeyboardInterrupt` at once and ends the sweep, and with
`exu.special.solver.throwErrorWithCtrlC = True` the first CTRL-C already raises it.

### An error inside your own user function

If a Python user function -- `springForceUserFunction` and its kin -- raises, Exudyn
reports it as a `ModelError`, because a user function is part of the model. The original
exception is **not** lost: it is attached as `__cause__`, with its own traceback,
so Spyder and VS Code show the chain and jump to the line inside your function.

```{include} /docs/generated/notebooks/snippets/solving-userFunctionError.md
```

(sec-overview-basics-errors-where)=
### Where the message is written

The exception carries the message and the location, so the **console shows it once** -- as
the Python traceback, and not a second time as a printed block. A caught exception therefore
prints nothing at all, which is what makes a parameter variation readable.

 The log files are the other way round: an error is written to **every open log
file**, whatever raised it.

- the `exudyn` output file, if one was opened with `exu.SetWriteToFile(...)`;
- the solver information file, if `solution.solverInformationFileName` is set.

 On a long unattended run those files are the only record that anything happened.

(sec-overview-basics-errors-renderer)=
### The render window after an error

An Exudyn error that **ends the script** closes the render window, also in Spyder or Jupyter, where the interpreter
and with it the window stay; the view is kept in `exu.sys['renderState']`, as by `SC.renderer.Stop()`, and the
traceback is shown as usual. An error that ends a simulation -- an exception of the solver, an error in a user
function -- closes it as well. An error that the script **catches** leaves the window open, and so does an uncaught
error that is not an Exudyn error. For this, `import exudyn` chains a hook into `sys.excepthook` and, in an IPython
shell (Spyder, Jupyter), into its `showtraceback`; the hook that was there before is called after it.
`exu.special.exceptions.stopRendererFlag` tells whether an error closed the window. A script run by `python` ends
with the exit code of Python also with the window open: 0 at its end, 1 for an uncaught error.

An error in the **drawing** of an item that calls a user function for it -- a load drawn with its user function, a
user body, a `NodeUser` -- leaves this item out of the drawing and is shown once as the warning
`renderer.drawingError`, not in every frame. Where the graphics are built without a window --
`SC.renderer.RedrawAndGetImage(useRaytracer=True)`, `SC.renderer.GetGraphicsData()` -- the error is raised, unless it
is an `exudyn.InternalError` of the drawing itself, which is shown once there as well.

(sec-overview-basics-errors-deprecation)=
### Deprecation warnings

A name that is on its way out raises a real Python `DeprecationWarning` -- once per place
in your code, not once per call. To find every use before a release removes the old name, run
your script with

```
  python -W error::DeprecationWarning yourModel.py
```

 which turns each of them into an error at the line that caused it.

A setting name that a settings structure does not have raises an `AttributeError` that names the setting meant: a
former name under the group it moved to - `simulationSettings.solution.writeSolutionToFile` - gives its current name,
`simulationSettings.solution.file.write`; a name of another group gives that group; a misspelled one the closest names
of the structure.

### Behaviour that is not in your script

A script that behaves differently than it reads — a different output directory, a renderer that
looks unfamiliar, a dialog in a place you did not put it — may be reading something that was stored
on this machine. Exudyn keeps such settings in one folder, `~/.exudyn`, and
**deleting that folder returns everything to the defaults**; nothing in it is needed to run a model.
To find out whether it is the cause without deleting anything, run the script with
`EXUDYN_NO_USER_SETTINGS=1`: the difference is either gone (a stored setting caused it) or still
there (it did not). What was read is listed by `exudyn.misc.overrideSettings.Print()`, and the whole
mechanism is [](#sec-usersettings).

(sec-overview-basics-errors-switches)=
### Switches

- `exudyn.config.suppressWarnings = True`: no warnings, on the console or in a file; `exudyn.diagnostics` still counts
  them, see [](#sec-solver-diagnostics).
- `exudyn.special.exceptions.parameterRangeChecks = False`: do not check parameter ranges; faster, and a wrong value then reaches the computation instead of being reported.
- `exudyn.special.exceptions.dictionaryVersionMismatch`, `.dictionaryNonCopyable`: turn those two specific errors off.

(sec-overview-basics-convergenceproblems)=
## Removing convergence problems and solver failures

Nonlinear formulations (such as most multibody systems, especially nonlinear finite elements) cause problems and there is no general nonlinear solver which may reliably and accurately solve such problems.
Tuning solver parameters is at hand of the user.
In general, the Newton solver tries to reduce the error by the factor given in

- `simulationSettings.staticSolver.newton.relativeTolerance` (for static solver),

which is not possible for very small (or zero) initial residuals. The absolute tolerance is helping out as a lower bound for the error, given in

- `simulationSettings.staticSolver.newton.absoluteTolerance` (for static solver),

which is by default rather low (1e-10) -- in order to achieve accurate results for small systems or small motion (in mm or $\mu$m regime). Increasing this value helps to solve such problems. Nevertheless, you should usually set tolerances as low as possible because otherwise, your solution may become inaccurate.

 The following hints / rules for described problems shall be followed.

- **static solver**: **load steps get very small** even if the solution seems to be smooth (or linear) and less steps are expected:
  - this may happen for **system without loads**; larger number of steps may happen for finer discretization;
  - you may adjust (increase) `.newton.relativeTolerance` / `.newton.absoluteTolerance` in static solver or in time integration to resolve such problems, but check if solution achieves according accuracy

- **static solver**:  load steps are reduced significantly for **highly nonlinear problems**:
  - solver repeatedly writes that steps are reduced $\ra$ try to use `loadStepGeometric` and use a large `loadStepGeometricRange`: this allows to start with very small loads in which the system is nearly linear (e.g. for thin strings or belts under gravity).

- **static solver**: system is (nearly) **kinematic**:
  - a static solution can be achieved using `stabilizerODE2term`, which adds mass-proportional stiffness terms during load steps $< 1$; see also hints for singular Jacobians below

- very small loads or even **zero loads** do not converge: `SolveDynamic` or `SolveStatic` **terminated**
  - the reason is the nonlinearity of formulations (nonlinear kinematics, nonlinear beam, etc.) and round off errors, which restrict Newton to achieve desired tolerances
  - adjust (increase) `.newton.relativeTolerance` / `.newton.absoluteTolerance` in static solver or in time integration
  - in many cases, especially for static problems, the `.newton.residualMode = 1` evaluates the increments; the nonlinear problems is assumed to be converged, if increments are within given absolute/relative tolerances; this also works usually better for kinematic solutions

- for **discontinuous problems**:
  - try to adjust solver parameters; especially the `discontinuous.iterationTolerance` and `discontinuous.maxIterations`; try to make smaller load or time steps in order to resolve switching points of contact or friction; generalized alpha solvers may cause troubles when reducing step sizes $\ra$ use TrapezoidalIndex2 solver
  - in case of **user functions**, make sure that there is no switching inside the user function (if or `sign` function); switching must be done in the PostNewtonStep, otherwise convergence severely suffers

- **singular Jacobians** or **redundant constraints**:
  - in case of systems that lead to a singular Jacobian due to redundant constraints or kinematic DOF in static solutions, you may switch to Eigen's FullPivotLU solver using:
  - `simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenDense` and
  - `simulationSettings.linearSolver.ignoreSingularJacobian=True` ;
  - however, check your results as they may be erroneous, because the solver tries to find an optimal solution / compromise which may not be what you intend to get!

- **bodies without mass**: see {ref}`sec-performanceerrors-massless`.

- if you see further problems, please post them (including relevant example) at the Exudyn github page!

(sec-performanceerrors-massless)=
### Bodies without mass

The mass and the inertia of a mass point or a rigid body may be 0, the default of `ObjectMassPoint` and
`ObjectRigidBody`; a beam with `crossSectionInertia = 0` has rotations without mass. Whether a model with such
coordinates runs depends on the solver:

- **implicit and static solvers** need every coordinate without mass to be fixed by constraints, as a massless link
  between two joints, or held by a stiffness: then the system matrix is regular, and the link moves with the bodies
  it connects. A massless point between two springs runs as well; its initial accelerations cannot be computed, which
  the warning `solver.singularInitialJacobian` names with the coordinate and its node, and they are set to zero. A
  coordinate with neither mass nor constraint nor stiffness, e.g. a free rotation of a massless body, makes the
  Jacobian singular, and the solver stops with the item;
- **explicit solvers** invert the mass matrix: they stop with an error that names the coordinate and its node, and
  with `timeIntegration.explicit.computeMassMatrixInversePerBody = True` with the error of the body ("mass may not
  be 0"); constraints are no remedy, as the explicit solvers do not solve constraints;
- **`ComputeODE2Eigenvalues`** needs a positive definite mass matrix and names the coordinates without mass.

A massless frame on a body, e.g. for a joint or a sensor, needs no body: a `MarkerBodyRigid` with `localPosition` and
`localHT` on the parent body, or the local positions and rotations of the joint.

(sec-overview-basics-speedup)=
## Performance and ways to speed up computations

Multibody dynamics simulation should be accurate and reliable on the one hand side. Most solver settings are such that they lead to comparatively reliable results.
However, in some cases there is a significant possibility for speeding up computations, which are described in the following list. Not all recommendations may apply to your models.

The following examples refer to `simulationSettings = exu.SimulationSettings()`.
In general, to see where CPU time is lost, use the option turn on `simulationSettings.show.computationTime = True` to see which parts of the solver need most of the time (deactivated in exudynFast versions!).
In addition to Exudyn's internal time measurements, in Spyder (or IPython) you can use magic commands such as `%timeit -n10 mbs.SolveDynamic()` to evaluate the time spent for a specific command with number of repetitions given after `-n`. This may be particularly interesting in Python user functions to see where time is lost.

To activate the Exudyn C++ versions without range checks, which may be approx. 30 percent faster in some situations, use the following code snippet before first import of `exudyn`:

```python
  import sys
  sys.exudynFast = True #this variable is used to signal to load the fast exudyn module
  import exudyn as exu
```

The fast module `exudynCPPfast` is built with AVX2 for Windows and Linux on x86-64: in the release versions for every Python version, in the `.dev1` development versions for Python 3.13 only; there is none on Linux ARM. On macOS it is not in the wheels, but it is built from the sources with `EXUDYN_COMPILE_EXUDYN_FAST=1` for `pip wheel .` (or `python setup.py bdist_wheel --fast`); there it has no vector extensions and only drops the range checks, about 1.25 times faster with the same results. Without the module, or on a CPU without AVX2, Exudyn loads the regular module `exudynCPP`; `import exudyn.exudynCPPfast` tells whether it is installed.

A third module, `exudynCPPfastmath`, is not in the wheels: it is built on request from the sources, with `EXUDYN_COMPILE_EXUDYN_FASTMATH=1` for `pip wheel .` (or `python setup.py bdist_wheel --fastmath`), for any Python version and platform. It is the fast module plus fast floating point: the compiler may reorder sums, replace a division by a multiplication with the reciprocal and fuse `a*b+c` into one instruction (`/fp:fast` with MSVC; `-fno-math-errno -fno-trapping-math -fno-signed-zeros -fassociative-math -freciprocal-math -ffp-contract=fast` with gcc and clang; AVX2 on x86-64), and `sin`, `cos`, `exp`, ... are those of the C++ library of the platform instead of the portable functions which give the same bits on every platform. It is loaded with the environment variable `EXUDYN_MODULE=fastmath` set before importing Exudyn; `exu.config.Version(True)` then reports `FASTMATH`. **Its results differ from those of the other modules**, in the last digits for a smooth problem and up to a different trajectory for contact, friction and other sensitive problems, and they may differ between platforms and compilers: compare them with the regular module on your model before relying on them. With gcc and clang the compiler is not allowed to assume finite numbers. With MSVC (Windows), `/fp:fast` does not keep the comparisons with NaN; the solvers test for NaN and infinity by the bits of the numbers instead, so that they stop at NaN as in the other modules, but a comparison inside an item, such as a contact switching on its gap, may take a NaN for a number.

 However, there are many **ways to speed up Exudyn in general**:

- for models with more than 50 coordinates, switching to sparse solvers might greatly improve speed: `simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse`
- when preferring dense direct solvers, switching to Eigen's PartialPivLU solver might greatly improve speed: `simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenDense`; however, the flag `simulationSettings.linearSolver.ignoreSingularJacobian=True` will switch to the much slower (but more robust) Eigen's FullPivLU
- for large systems with many factorizations (full Newton, contact) and with MKL installed (`pip install mkl` or `conda install mkl`, x86-64 only), `simulationSettings.linearSolver.solverType = exu.LinearSolverType.PardisoMKL` factorizes in parallel with Intel MKL PARDISO; it is experimental, faster only for some models and slower in the back-substitution, so compare it with `EigenSparse` on your model; `exu.special.solver.PardisoInfo()` tells whether MKL is found; its settings are in `simulationSettings.linearSolver` and `simulationSettings.linearSolver.pardiso`
- for the modes of large finite element meshes, `backend='pardiso'` of `FEMmodel.ComputeEigenmodes` and `FEMmodel.ComputeHurtyCraigBamptonModes` factorizes with Intel MKL PARDISO (MKL installed), ordered by METIS and in parallel, many times faster than scipy; `exudyn.solver.SparseFactorization` gives this factorization for any sparse matrix and many right-hand sides
- with `simulationSettings.parallel.numberOfThreads > 1` and a sparse solver, `simulationSettings.parallel.suspendWorkersDuringFactorization = True` lets the worker threads sleep while a factorization runs instead of spinning; this frees the cores and reduces the CPU time; it speeds up full Newton with many factorizations, and it is off by default because waking the threads costs a little in every following parallel task
- for many runs of small or short simulations with `simulationSettings.parallel.numberOfThreads > 1`, `exu.special.solver.multithreading.StartPersistentThreads(n)` starts `n` threads once; they sleep between the runs, and every solver with `parallel.numberOfThreads = n` uses them instead of starting and stopping threads of its own, which saves 0.2-0.8 ms per run; a solver with another `parallel.numberOfThreads` uses its own number for that run and warns
- with `simulationSettings.parallel.numberOfThreads > 1`, the main thread and the worker threads run each on a physical core of their own while the solver computes, the cores sharing the L3 cache of the main thread first (`exu.special.solver.multithreading.pinThreadsToCores`, True by default, Windows and Linux); a worker on the second logical processor of the main thread's core would slow the main thread by up to 50 %; a worker without a task for `exu.special.solver.multithreading.workersIdleSpinTime` (1 ms by default) sleeps until the next task, so that waiting threads do not slow the serial parts; if several processes compute with threads at the same time, set `pinThreadsToCores = False`, as their threads would be placed on the same cores
- with modified Newton, few factorizations and many solves of a large sparse system, `simulationSettings.linearSolver.eigenSparse.parallelSubstitution = True` (experimental) factorizes with a nested-dissection ordering and solves forward and backward by its subtrees on the threads; the solves are 2-4 times faster than with `EigenSparse`, the factorization is slower on several threads, and the whole simulation was 9-13 % faster for chains of 1000 and more bodies and slower for small systems and full Newton, so measure it on your model
- try to avoid Python functions or try to speed up Python functions; if this is not possible, see solutions below
- instead of user functions in objects or loads (computed in every iteration), some problems would also work if these parameters are only updated in `mbs.SetPreStepUserFunction(...)`
- Python user functions can be sped up by converting conventional Python functions into Exudyn (internal) symbolic user functions, which have similar performance as C++ functions with the ability to parallelize; see {ref}`sec-cinterface-symbolic`
- Alternatively, Python user functions can be speed up using the Python numba package, using `@jit` in front of functions (for more options, see [https://numba.pydata.org/numba-doc/dev/user/index.html](https://numba.pydata.org/numba-doc/dev/user/index.html)); Example given in `Examples/springDamperUserFunctionNumbaJIT.py` showing speedups of factor 4; more complicated Python functions may see speedups of 10 - 50
- for **discontinuous problems**, try to adjust solver parameters; especially the discontinuous.iterationTolerance which may be too tight and cause many iterations; iterations may be limited by discontinuous.maxIterations, which at larger values solely multiplies the computation time with a factor if all iterations are performed
- For multiple computations / multiple runs of Exudyn (parameter variation, optimization, compute sensitivities), you can use the processing sub module of Exudyn to parallelize computations and achieve speedups proporional to the number of cores/threads of your computer; specifically using the `multiThreading` option or even using a cluster (using `dispy`, see `ParameterVariation(...)` function)
- In case of multiprocessing and cluster computing, you may see a very high CPU usage of "Antimalware Service Executable", which is the Microsoft Defender Antivirus; you can turn off such problems by excluding `python.exe` from the defender (on your own risk!) in your settings: Settings $\ra$ Update & Security $\ra$ Windows Security $\ra$ Virus & threat protection settings $\ra$ Manage settings $\ra$ Exclusions $\ra$ Add or remove exclusions

**Possible speed ups for dynamic simulations**:

- for implicit integration, turn on **modified Newton**, which updates jacobians only if needed: `simulationSettings.timeIntegration.newton.useModifiedNewton = True`
- use **multi-threading**: `simulationSettings.parallel.numberOfThreads = 4` (or up to the number of cores of one processor die, e.g. 8); the objects, loads, constraints and the product of mass matrix and accelerations of a residual run in one parallel region; already 5 rigid bodies with 5 connectors run about 25 % faster on 4 threads, chains of 50 rigid bodies 1.6-2.4 times and 60 geometrically exact beams 4 times faster on 8 threads; a model with fewer items than `parallel.multithreadedLowerLimitResiduals` (10) in every list runs serially, whatever `numberOfThreads` is; more threads than the cores of one die can be slower, as every parallel task then pays the communication between the dies
- decrease number of steps (`simulationSettings.timeIntegration.numberOfSteps = int(tEnd/h)`) by increasing the step size $h$ if not needed for accuracy reasons; not that in general, the solver will reduce steps in case of divergence, but not for accuracy reasons, which may still lead to divergence if step sizes are too large
- switch off measuring computation time, if not needed: `simulationSettings.show.computationTime = False`
- try to switch to **explicit solvers**, if problem has no constraints and if problem is not stiff
- try to have **constant mass matrices** (see according objects, which have constant mass matrices; e.g. rigid bodies using RotationVector Lie group node have constant mass matrix)
- for explicit integration, set `computeEndOfStepAccelerations = False`, if you do not need accurate evaluation of accelerations at end of time step (will then be taken from beginning)
- for explicit integration of large systems, use a **sparse solver** (`simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse`): with the dense default every step multiplies with a dense mass matrix and costs $O(n^2)$ - 400 times slower than sparse for 2000 point masses; then set `timeIntegration.explicit.computeMassMatrixInversePerBody=True`, which avoids factorization and back substitution, which may speed up computations with many bodies / particles further (it has no effect with the dense solver)
- if you are sure that your mass matrix is constant, set:
- `simulationSettings.timeIntegration.reuseConstantMassMatrix = True`; check results!
- check that `simulationSettings.timeIntegration.realtime.active = False`; if set True, it breaks down simulation to real time
- do not record images, if not needed: `simulationSettings.solution.recordImagesInterval = -1`
- in case of bad convergence, decreasing the step size might also help; check also other flags for adaptive step size and for Newton
- use `simulationSettings.timeIntegration.verboseMode = 1`; larger values create lots of output which drastically slows down
- use `simulationSettings.timeIntegration.verboseModeFile = 0`, otherwise output written to file
- adjust `simulationSettings.solution.sensors.writePeriod` to avoid time spent on writing sensor files
- use `simulationSettings.solution.file.write = False`, otherwise much output may be written to file;
- if solution file is needed, adjust `simulationSettings.solution.file.writePeriod` to larger values and also adjust `simulationSettings.solution.precision`, e.g., to 6, in order to avoid larger files; also adjust `simulationSettings.solution.file.export.velocities = False` and `simulationSettings.solution.file.export.accelerations = False` to avoid large output files

(sec-overview-basics-performancepaper)=
### Multithreading: the performance tests of the Exudyn paper

The performance section of the Exudyn paper (J. Gerstmayr, Multibody System Dynamics 60, 533-561, 2024,
[https://doi.org/10.1007/s11044-023-09937-1](https://doi.org/10.1007/s11044-023-09937-1)) was run again with Exudyn 1.15.
- **The paper**: Exudyn 1.6.0, Windows 10, an Intel i9-7940X (14 cores, one ring), and for the particles a LEO5
  node (2 x Xeon 8358).
- **Now**: Exudyn 1.15, Python 3.13, Windows 11, an AMD Ryzen 9 9950X (16 cores in two groups of 8, 32 logical
  processors).
- **The times** are the solver's `timer.total`, the minimum of 2-3 runs.
- **The module** is the fast module (`sys.exudynFast = True`, no range checks, AVX2) for every model; the paper used
  it for the mass-spring-dampers and the robots, and the regular module for the others.

The full tables of this run, and those of other processors and platforms, are in the reports of
{ref}`sec-overview-basics-performancereports`.

| model | 1 thread, paper (s) | 1 thread, 1.15 (s) | faster by | best speedup, paper | best speedup, 1.15 |
|---|---|---|---|---|---|
| 2000 mass-spring-dampers, 100000 steps | 68.1 | 27.0 | 2.5 | 4.19 (12 threads) | 2.86 (8) |
| 10000 mass-spring-dampers, 10000 steps | 34.4 | 14.0 | 2.5 | 4.67 (12) | 3.16 (16) |
| 500 Puma560 robots, redundant coordinates | 121.2 | 29.6 | 4.1 | 2.58 (12) | 2.83 (16) |
| 500 Puma560 robots, ObjectKinematicTree | 13.3 | 2.63 | 5.1 | 6.28 (12) | 5.09 (16) |
| PARTS, 576 bodies | 8.19 | 3.39 | 2.4 | 3.87 (12) | 4.30 (16) |
| belt drive, 480 ANCF cable elements with contact | 97.8 | 31.6 | 3.1 | 3.03 (12) | 2.66 (16) |
| 18-piston engine, 37 ObjectFFRFreducedOrder | 76.7 | 3.17 | 24 | 4.30 (12) | 2.68 (16) |
| 100000 particles, GeneralContact, 1000 steps | 194.7 (LEO5) | 144 | 1.4 | 8.59 (32) | 8.21 (32) |

```{figure} /docs/figures/performancePaperSpeedups.png
:width: 100%

Speedup over the number of threads: Exudyn 1.15 on the Ryzen 9 9950X against the paper.
```

**What changed since the paper:**

- **On one thread**, every model runs 2.4 to 5.1 times faster - the newer processor and the code. The particles
  gain only 1.4, against the LEO5 server processor.
- **The engine is 24 times faster**: ObjectFFRFreducedOrder precomputes the modes of its superelement markers
  (`precomputeMarkerModes`, default True), on which the engine's joints sit with large interfaces. Without this, the
  engine was 3.1 times faster than in the paper (measured with Exudyn 1.13), with the same Newton iterations.
- **The cost of the threads fell**: 4 threads add 1.0 µs per step to a serial step of 0.46 µs (one mass), against
  about 3.5 µs in the paper. Because the serial step became faster as well, 4 threads pay off from 50 masses.
- **Higher speedups** where the parallel part dominates (redundant robots, PARTS), **lower ones** where the serial
  work fell more than the parallel work (the mass-spring-dampers, the kinematic tree, the belt drive, the engine):
  what stays serial (the linear solver, the synchronisation) now weighs more.
- **Against Exudyn 1.13**, the implicit models with modified Newton are slower, most of all on several threads: the
  2000 mass-spring-dampers take 9.4 s on 8 threads against 6.8 s. The modified Newton in the local frame
  (`newton.modifiedNewtonInLocalFrame`, default True) sets up its frames in every step, also for models without
  rotations; to make this cheap where it changes nothing is open (#4354).
- **The fast module** was 1.1 to 2.4 times faster than the regular module on these models (measured with Exudyn
  1.13).

```{figure} /docs/figures/performancePaperMassSpringDampers.png
:width: 75%

Speedup of the mass-spring-damper chains over the number of threads, by the number of masses.
```

**How many threads**, as these measurements show:

- **Up to about 10000 unknowns: about 8 threads** - the mass-spring-damper chains up to 2000 masses, up to 50
  redundant robots and up to 200 robots as kinematic tree. 12 threads are often slower than 8: the Ryzen 9 9950X
  splits its 16 cores into two groups of 8, and threads in both groups wait for each other longer than they
  compute. Set `numberOfThreads` to at most the number of cores of one group (one die), as recommended above.
- **Only the large models gain up to 16 threads**: 10000 masses, from 100 redundant robots on, 500 robots as
  kinematic tree, PARTS, the belt drive and the engine (little from 8 to 16), the particles.
- **24 and 32 threads**, two on each core, give nothing or less, as in the paper.
- **Small models** (below about 50 masses) run fastest on one thread.
- **Load balancing** (`parallel.useLoadBalancing = False`): the mass-spring-dampers ran 6-10 % faster on 8
  threads without it; from 100 robots on, the two settings differed by less than 3 % (measured with Exudyn 1.13).

(sec-overview-basics-performancereports)=
#### Running the tests: a report per processor and platform

The scripts are in `python/Examples/publications/MSD2024Gerstmayr` of the repository (they are not part of the pip
package), one per model: `paperMassSpringDampers.py`, `paperRobots.py` (`--kinematicTree` for the robots as
KinematicTree), `paperPARTS.py`, `paperBeltDrive.py`, `paperPistonEngine.py` and `paperParticlesSilo.py`; the engine
needs `ngsolve` for its mesh. Run them on a quiet machine - no other programs running, a notebook on mains power -
from that folder:

```
python runAll.py --dryRun              # the commands and the estimated time
python runAll.py                       # the primary series: about 45 minutes on 16 cores
python runAll.py --series secondary    # optional: the other module, no load balancing; about 25 minutes
python runAll.py --quick               # a smoke run of every model on 1 thread, under a minute
```

- `--module fast` (or `regular`) runs every model with that C++ module instead of the paper's choice; `--threads`
  sets the numbers of threads (default 1,2,4,8,12,16,24,32). With `psutil` installed, `runAll.py` warns when the
  machine is busy before a job.
- At its end `runAll.py` prints the command that writes the report of the run:

  ```
  python paperReport.py solution/paperPerformance/results/allResults_<label>.json [allResults_<label2>.json]
  ```

  Several results files (the primary and the secondary series) give one report. The report is a brief page with
  the machine (processor, cores, platform, Python, Exudyn version, the module of each model), the models (steps, end
  time, bodies, ODE2 and AE coordinates, solver), per model the time on 1 thread, the best time, its number of threads and the speedup, the speedup on every number of threads and by
  the size of the model, and the paper's numbers beside them.
- The report goes to `docs/manual/performanceReports/<processor>_<platform>.md` (`AMD-Ryzen-9-9950X_Windows_fast.md`;
  the platform is `Windows`, `Linux`, `WSL` or `macOS`), with `_fast` or `_regular` added if every model used the
  same module; `--out` writes it elsewhere. A smoke run is reported into `solution/paperPerformance/reports`.
- `plotPerformance.py` draws the two figures above from `measuredResults.json`, the summary of the 1.15 run, or
  from the results files of a new run.
- **A report of another machine** is welcome: add the file to `docs/manual/performanceReports` in a pull request,
  it appears below without further changes.

**WSL and Windows** on the same Ryzen 9 9950X with Exudyn 1.15 and the fast module for every model, the reports
`AMD-Ryzen-9-9950X_WSL_fast` and `AMD-Ryzen-9-9950X_Windows_fast`:

- On 1 thread the Linux module in WSL needs up to 47 % less time than the Windows module (the particles; the
  mass-spring-dampers 33-37 %, PARTS, the belt drive and the engine 20-23 %, the robots 0-4 %).
- The best times differ less, WSL needs 1-12 % less time, as the speedups in WSL are lower.
- The best number of threads is 8-12 in WSL (16 for the kinematic tree and the particles, 4 for the engine), against
  16 on Windows (8 for 2000 masses, 32 for the particles).
- 24 and 32 threads are slower in WSL: on 32 threads the speedup of 2000 mass-spring-dampers is 1.37 against 2.25
  on Windows, that of the belt drive 1.72 against 2.32.

**macOS on an Apple M5 Ultra** (30 cores, Exudyn 1.15 before the release), the report `Apple-M5-Ultra_macOS`, each
model with the module of the paper, against the Windows report `AMD-Ryzen-9-9950X_Windows_fast` of the Ryzen 9 9950X:

- On 1 thread the M5 Ultra is 1.2-1.9 times as fast, for the particles 2.1 times, although five of its models ran
  with the regular module.
- The speedups are lower, 1.5-2.9 against 2.7-5.1 on Windows, so that the best times are about equal: from 23 %
  faster (the robots with redundant coordinates) to 22 % slower (the engine); the 2000 mass-spring-dampers are best
  on 4 threads.
- The particles scale on the M5 Ultra better than on Windows (9.5 against 8.2 on 32 threads) and take 7.4 s against
  17.5 s.

```{toctree}
:glob:
:maxdepth: 1

performanceReports/*
```

(sec-overview-basics-performancereleases)=
### Performance of the releases

The performance models of `python/PerformanceModels` are run for every release with `runPerformanceTests.py`. The
tables give **the wall-clock time in seconds of each model file - lower is better** -, several simulations each, with
Python and the setup of the model included, measured on the maintainer's computer. The column marked with `*` holds the
expected values of the next release: the newest development version measured, given in parentheses. A model added
later has empty cells, and a model changed between two versions - more bodies, other solver settings - is not
comparable across that change; the last row sums only the models that have a time in every column.

```{include} /docs/generated/performanceReleases.md
```

The history with the development versions, the single runs and the solver timers is
`python/logs/performance/performanceHistory.md` in the repository.
