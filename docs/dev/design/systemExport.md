# The export of the equations of motion: design (revision2026c step RG14.5, #3520)

The equations of a `SymbolicSystem` written as code that runs without Exudyn: C++ first, Python (numpy) from the same
structure. There are three uses:

- **The CPU reference of the GPU work** (cudaRoadmap.md, stage 11).
- **Model-based control and embedded code.** An example is the dynamics of a robot in an MPC or on a controller.
- **Fast evaluation from Python.** The solvers of `exudyn.symbolics` run on the compiled code.

This note collects what exists, a measurement, the proposed interface and the decisions it needs. It lives while RG14
is open (WORKFLOW.md §8.4).

## 1. What exists

- **`exudyn.symbolics.codeExport`** (#3087, #3088) writes one flat program in the formats `Python`, `symbolic`,
  `numpy` and `sympy`. Sympy can then write C, C++, Fortran and other languages, but it is slow for large programs, and
  its common subexpressions are not those of the flat program.
- **`SymbolicSystem.Equations()` and `GetFlatProgram(format='numpy', results=[...])`** compose the system and give
  one function `Equations(q, q_t, t, [z, y, x, x0], *parameters)`. Its results are `ODE2RHS`, `massMatrix`,
  `algebraicEquations`, `ODE2ReactionForcesLHS`, `ODE1RHS`, `ODE1ReactionTermsLHS` and `postNewton`. The named
  parameters of `ParameterBindings` are arguments (#3152, #3159), so **the numpy export of the system already exists**.
  It writes vectors and matrices as numpy arrays and is slower than `SymbolicSystem`: 205 us against 41 us for
  ANYmal.
- **`esym.Jacobian(expression, variable)`** (#3163) differentiates into new expressions (symbolicSystem.md §5,
  option D).
- **`Scalarize` and `WriteScalarProgram` of `codeExport`** (#3523, RG14.5.1; first in uniformEvaluationExperiment.py,
  RG14.2.1) write the vector and matrix operations as scalars into a graph that removes duplicates, its sums in the
  order of the C++ code, and write it as C++ (a function template and a function of `double`, a matrix as the values
  of its pattern) or as scalar Python for Numba.
- The kinds of `SymbolicSystem` are objects of one type with the same pattern of markers. Each kind has its LTG table
  and its parameter table, which together form the per-kind structure of section 3, form B.

- **`SymbolicSystem.Export` and `exudyn.symbolics.systemExport`** (#3520, RG14.5.2): the composed form as files
  (section 4) in C++ or numpy, the pattern of the mass matrix, the parameters as the input `p`, the RK4 driver;
  `CompileExport` on setuptools' compiler, `CompiledSystem` by ctypes or the numpy file, with the Euler parameter
  constraint of a node in Python. Measured: the export of the rigid body test model compiles in 2 s (MSVC, library
  and driver); the TX2-90L and ANYmal agree with the SymbolicSystem in SolveExplicit to 1e-12, ANYmal in
  SolveGeneralizedAlpha with SolveDynamic to 1e-8 relative. Different from the proposal of section 4: the module
  `systemExport` holds the export, CompileExport and CompiledSystem (not `codeExport`, which keeps the flat programs);
  the pattern in the header is in the order of the values, row by row (a COO list), not sorted for CSC.

**Missing:**

- the per-kind form for many objects (RG14.7);
- the conversion of `SensorNode` and of the other sensors (D5); the implicit step for algebraic equations other than
  those of the Euler parameters; `Equations()` raises for the algebraic equations of Euler parameters (#3238), which the export
  therefore treats as the solvers of `exudyn.symbolics` do.

**The explicit steps** (RG14.5.3, D7): `Model_Accelerations` solves [M C^T; C 0] [a; z] = [f; -2 p_t^T p_t] with the
Euler parameter rows by Gauss elimination, `Model_Project` normalizes them after a step, `Model_StepExplicitEuler`,
`Model_StepRK4` and `Model_Simulate` run the steps; `CompiledSystem.Simulate` calls `Model_Simulate`. Measured
(2026-11-16, MSVC /O2, 1000 steps of RK44, h = 1e-4):

| | TX2-90L | ANYmal (EP) |
|---|---|---|
| `SolveExplicit` on the SymbolicSystem | 190 ms | 393 ms |
| `SolveExplicit` on the CompiledSystem | 130 ms | 249 ms |
| `CompiledSystem.Simulate` | 2.2 ms (2.2 us per step) | 12.8 ms (12.8 us per step) |
| native ObjectKinematicTree, RK44 (section 2.1) | 5.8 us per step | 25 us per step |
| difference of Simulate to `SolveExplicit` | 9e-16 | 3e-15 |

The step in the compiled code is 30 to 90 times faster than the Python solver on the same equations and 2 to 3 times
faster than Exudyn's native item in its C++ solver; the dense elimination of [M C^T; C 0] per stage costs most of
ANYmal's step.

**The Jacobians and the implicit step** (RG14.5.4, D4): `jacobians=[('ODE2RHS', 'q'), ('ODE2RHS', 'q_t')]` writes
$\partial\fv/\partial\qv$ and $\partial\fv/\partial\dot\qv$ by `esym.Jacobian` as a second function, each as the values of its
pattern, so that the explicit steps do not compute them; `CompiledSystem.ODE2ResidualLHSJacobian` (and through it
`SystemJacobian`) takes them, $\Mm$ times the factor of $\ddot\qv$ minus the two Jacobians, the derivative of
$\Mm(\qv)\ddot\qv$ by $\qv$ left out. With them, the C++ export has `Model_StepGeneralizedAlpha` and
`Model_SimulateGeneralizedAlpha`: the predictor, Newton's method with the residual and the scaling of
`SolveGeneralizedAlpha`, the Euler parameters by their constraint $\mathbf{p}\tp\mathbf{p} - 1 = 0$ with multipliers,
Gauss elimination of the dense Jacobian; `CompiledSystem.Simulate(settings, GeneralizedAlpha)` calls it. The automatic
differentiation of D4 is the template on the number type every exported function has. Measured (2026-11-16, MSVC
/O2, 1000 steps, h = 1 ms, a Jacobian per step):

| | TX2-90L | ANYmal (EP) |
|---|---|---|
| operations of f and M, of the two Jacobians | 1317, 7274 | 5071, 40773 |
| `SolveGeneralizedAlpha` on the SymbolicSystem | 265 ms | 556 ms |
| `CompiledSystem.Simulate`, generalized-alpha | 2.4 ms | 32.7 ms |
| native ObjectKinematicTree, GeneralizedAlpha (section 2.1) | 9 ms | 49 ms |
| difference to `SolveGeneralizedAlpha` | 7e-16 | 3e-14 |

The compiled implicit step is 17 to 110 times faster than the Python solver and 1.5 to 4 times faster than the native
item; for ANYmal the large symbolic Jacobian costs most of the step, as section 2 predicted.

**The outputs** (RG14.5.5, D5): `outputs={'tip': sensorNumber, 'length': expression}` with `variables=` the
`SystemVariables` the expressions are written in; a `SensorMarker` of Position, Velocity, RotationMatrix or
AngularVelocity is converted to the expression of its marker, other sensors are refused with their number. The outputs
are a third function `name_outputs` of the same arguments, each output dense (a matrix row by row);
`CompiledSystem.Outputs(q, q_t, t)` and `OutputsOfSolution(solution)` evaluate them, equal to the sensors of mbs to
round-off. The equations are taken in the same `SystemVariables`, so that the three functions have the same inputs.

## 2. A prototype, measured (2026-11-15)

A scratch script does the following:

1. scalarizes `Equations()` of the user kinematic trees of #3519 by `Scalarize`;
2. writes one C++ function of statements `const double tK = ...;`, where only the nonzero entries of the matrices are
   written;
3. compiles it with MSVC 19.44 `/O2` and times 1e5 calls.

| | TX2-90L, fixed base | ANYmal, floating base (EP) |
|---|---|---|
| ODE2 coordinates | 6 | 19 |
| scalar operations, f and M | 1305 | 5071 |
| nonzeros of M | 36 of 36 | 253 of 361 |
| C++ file, compile time | 57 kB, 1.2 s | 227 kB, 1.9 s |
| **f and M, compiled** | **0.105 us** | **0.71 us** |
| f and M, `SymbolicSystem` (C++ flat program) | 15 us | 40 us |
| f and M, `GetFlatProgram(format='numpy')` | 52 us | 205 us |
| difference to `SymbolicSystem` | f 0, M 0 | f 0, M 1.5e-17 |
| with $\partial\fv/\partial\qv$ and $\partial\fv/\partial\dot\qv$ by `esym.Jacobian`: operations | 7669 | 43312 |
| f, M and both Jacobians, compiled | 0.92 us | 28.7 us |
| nonzeros of $\partial\fv/\partial\qv$ | 31 of 36 | 196 of 361 |
| Jacobian against central differences | 5.7e-12 | 2.0e-10 |

What it shows:

- **The export pays off: 60 to 140 times faster than `SymbolicSystem`.** The values are those of Exudyn: the same
  operations in the same order. Only the scalarized matrix products sum in another order, which accounts for 1.5e-17.
- **The symbolic Jacobian of a recursive tree is large.** For ANYmal it has 8 times the operations of f and M, and per
  operation it is 5 times slower: 0.66 ns against 0.14 ns, because 2 MB of code no longer fit the instruction cache.
  `/fp:fast /arch:AVX2` gains nothing here. For larger trees a Jacobian by forward differentiation at run time (option
  C) or analytic derivatives of the recursion are the better way, decision D4.
- Compiling is fast: an export can be compiled at the start of a run.

### 2.1 Against the native C++ item (2026-11-15)

The same robots as Exudyn's own `ObjectKinematicTree` (`Robot.CreateKinematicTree(mbs)`, the floating base of ANYmal
on a Lie group node, 18 coordinates) and as the user kinematic tree solved by Exudyn (`userItemCreator`, recorded
symbolic user items in `mbs`, Euler parameters, 19 coordinates). Times per call through
`MainSolverImplicitSecondOrder.ComputeODE2RHS`/`ComputeMassMatrix`, the Python call (0.37 us) subtracted; the
simulations 1 s, `SolveSystem` from Python, dense solver, full Newton:

| | TX2-90L native | TX2-90L user items | ANYmal native | ANYmal user items |
|---|---|---|---|---|
| f | 0.48 us | 4.8 us | 1.37 us | 13.0 us |
| M | 0.72 us | 4.0 us | 2.33 us | 14.3 us |
| f and M, **compiled export** (section 2) | 0.105 us | 0.105 us | - | 0.71 us |
| Jacobian $\partial\fv/\partial\qv$ (numerical) | 3.3 us (7 f) | 33 us (7 f) | 19 us (14 f) | 234 us (18 f) |
| GeneralizedAlpha, $h$ = 1 ms, 1000 steps | 9 ms | 87 ms | 49 ms | 548 ms |
| Newton iterations, Jacobians per step | 1, 1 | 1, 1 | 1, 1 | 1, 1 |
| RK44, $h$ = 0.1 ms, 10000 steps (40000 f and M) | 58 ms | 405 ms | 251 ms | 1397 ms |

What it shows:

- **The compiled export is 5 to 11 times faster than the native C++ item** for f and M: the unrolled code has no
  loops over links, no virtual calls, no temporary vectors, and the constants of the model are folded in. The user
  items in Exudyn are 7 to 10 times slower than the native item.
- **In a simulation the item is not all.** Per implicit step the native TX2 costs 9 us, of which f, M and the numerical
  Jacobian (6 extra evaluations of f) are about 5 us; the rest is the solver - the Newton update, the factorization,
  the step bookkeeping. Per RK44 stage the native TX2 costs 1.45 us against 1.2 us of f and M. The export gains its
  factor only if the step is exported with it (decision D7): a driver of the exported functions, or the integrator
  exported as one function.
- In the implicit solvers the Jacobian dominates: 6 to 18 evaluations of f per Jacobian. A Jacobian of the export
  (D4) removes them.

## 3. The two forms

**A. Composed.** One function of all results, unrolled over all objects, as the prototype does. It is the right form for
systems of few, different objects - robots, vehicles, mechanisms - where the composition removes the duplicates. Its
size grows with the number of objects, so it does not suit $10^4$ particles.

**B. Per kind.** One function per kind, of the coordinates and the parameters of one object, plus the LTG table, the
parameter table and a loop that scatters into the global vectors and matrices. This loop is the scatter of the plan
title, and it is what a GPU kernel does (uniformEvaluation.md §1). The size grows with the number of kinds, not of
objects. A connector kind contains the marker kinematics of the body kinds it connects, as in `SymbolicSystem`.

For a robot as user kinematic tree both forms are the same, since a kind there has one object.
**Recommendation:** A first, because it is the measured one and it serves control and the robots. Then B, as the CPU
reference of the GPU stages, with the same writer of one function.

## 4. The interface (proposal)

```python
files = system.Export(directory, name='Model', language='C++',          #'C++' or 'numpy'
                      results=['ODE2RHS', 'massMatrix'],                 #the names of Equations()
                      jacobians=[('ODE2RHS', 'q'), ('ODE2RHS', 'q_t')],  #by esym.Jacobian, optional
                      outputs={'tcp': system.variables.MarkerPosition(mTCP)},  #user outputs h(q, q_t, t)
                      parameters='inputs',                               #'inputs' or 'numbers'
                      form='composed',                                   #or 'kinds' (form B)
                      driver=True)                                       #a main() with RK4
```

**The written files**, without any Exudyn header and only `<cmath>`:

- `Model.h` with the following:
  - the sizes (`nODE2`, `nODE1`, `nAE`, `nData`, `nParameters`);
  - the reference and initial state;
  - the parameter names and default values;
  - per matrix its pattern: `static const int MassMatrixRows[], MassMatrixColumns[]`, sorted by columns for CSC, with
    the number of nonzeros;
  - the declarations.
- `Model.cpp` with one function per result group. A group shares its intermediate values, so `ODE2RHS` and
  `massMatrix` together cost less than apart:

  ```cpp
  template<typename Real> void Model_ODE2RHS_massMatrix(const Real* q, const Real* q_t, Real t, const Real* p,
                                                        Real* ODE2RHS, Real* massMatrixValues);
  extern "C" void Model_ODE2RHS_massMatrix_double(...);   //for ctypes, C and other languages
  ```

  A matrix is written as the values of its pattern. Dense output is a loop in the driver, not in the program.
- `ModelDriver.cpp` (optional), with the following:
  - RK4 or explicit Euler with a dense LU of M, or the inverse per body of `computeMassMatrixInversePerBody`;
  - the solution written as `time q q_t` lines, which the test reads against `SolveExplicit`.
- `Model.json` with what Python needs to load the files: the names, sizes, patterns and parameter order.

**The inputs:** `q`, `q_t` and `t`, and `z`, `y` and `x` when the results need them. The named parameters become `p`
(D3), and everything else is numbers.

**The outputs:**
- the requested results;
- the Jacobians as sparse values;
- the user outputs.

**Sensors (D5).** Outputs given as expressions of `system.variables` - marker position, velocity, rotation, angular
velocity (#3515) - are the general way. Exudyn's sensors of the system (`SensorMarker`, `SensorNode`, a `SensorBody` of
a user body) can be converted automatically where `SystemVariables` expresses them. Any other sensor is refused with its
name.

**Python:** `CompiledSystem(files, library)` loads the compiled library by ctypes as a `SymbolicSystemBase`, so
`SolveExplicit`, `SolveGeneralizedAlpha` and the ensembles run on it, the same way `NumpySystem` does today. Compiling
stays the user's step, and `exudyn` calls no compiler (D6).

## 5. Decisions (maintainer 2026-11-15)

| # | decision |
|---|---|
| D1 | The composed form (A) now; the per-kind form (B) with the GPU stages (RG14.3, RG14.7), with the same writer. |
| D2 | A method `SymbolicSystem.Export(...)`; the writer of one program goes into `codeExport` as format `'C++'`, also for single recordings and expressions. |
| D3 | The named parameters are inputs `p` of the functions; `parameters='numbers'` for a fixed model. |
| D4 | Both: templated code that an AD type of the user differentiates, and `jacobians=` writing symbolic Jacobians where they are small. |
| D5 | Explicit outputs first; `SensorMarker` and `SensorNode` converted later. |
| D6 | Compiling is the user's; the test compiles only where a compiler is found. A small helper is welcome if a Python library makes it simple (below). |
| D7 | The Euler parameters are not constrained in `Equations()`: their normalization is a projection after a step, which belongs to the integrator. The integrator is exported as well, so that whole steps run in the compiled code (below). |
| D8 | The numpy export keeps the present vector code of `GetFlatProgram`. |
| D9 | `Scalarize` moves into `exudyn.symbolics.codeExport`, with its own test. |

**D6, a compile helper.** Options found in Python:

- `setuptools` (`setuptools._distutils.ccompiler.new_compiler()` with `customize_compiler`): finds MSVC on Windows by
  its own search of the Visual Studio installation, gcc or clang elsewhere, and links a shared library. It is installed
  wherever pip is, so it adds no dependency, but the module is setuptools' internal copy of `distutils`, which may
  change.
- `cffi` (`FFI().set_source(..., source_extension='.cpp')`, `compile()`): builds through setuptools as well and loads
  the library with its declarations from `Model.h`; a small optional dependency.
- `cppyy`: compiles C++ at run time with Cling, without any compiler installed; large (about 100 MB) and with its own
  LLVM.

*Recommended:* `exudyn.symbolics.codeExport.CompileExport(files)` on setuptools' compiler, refused with a clear message
where no compiler is found, the library loaded by ctypes as planned; `cffi` and `cppyy` are not needed for that.

**D7, the step exported.** Without the norm constraint, an explicit step of a floating base on Euler parameters lets
their norm drift; the integrators of Exudyn and of `exudyn.symbolics` normalize after a step. The export writes:

- `Model_Project(q, q_t)`: per Euler parameter node the normalization $\mathbf{p} \leftarrow \mathbf{p}/|\mathbf{p}|$
  and the velocity projection $\dot{\mathbf{p}} \leftarrow \dot{\mathbf{p}} - (\mathbf{p}\tp\dot{\mathbf{p}})\mathbf{p}$,
  generated from the node types; nothing for other nodes;
- `Model_StepRK4(q, q_t, t, h, p)` and `Model_StepExplicitEuler(...)`: the explicit step with the LU of M (or the
  inverse per body), the projection at its end - one call per step, no Python and no Exudyn in the loop. The driver
  of section 4 calls it; `CompiledSystem.SolveExplicit(..., compiledStep=True)` loops in Python over it, or a
  `Model_Simulate(nSteps, ...)` loops in C++ and writes the states at a period.
- Implicit integrators (generalized-alpha with the exported Jacobian) follow the explicit ones; the constraints of
  joints between items (algebraic equations) come with them.

**D8, numpy and JIT.** The vector code of `GetFlatProgram(format='numpy')` creates small arrays and calls numpy per
operation; Numba compiles much of it (`np.array` of lists, `@`, `np.sin`, slicing), but small temporary arrays stay
slow under Numba as without it. The scalar code - the statements of the C++ writer written as Python - is what Numba
compiles to the speed of C. *Recommended:* the Python writer gets the scalar form as an option (`scalar=True`), the same
statements as the C++, for Numba; that is RG14.4, and RG14.5 provides the writer.

## 6. Sub-steps of RG14.5

| step | content |
|---|---|
| RG14.5.1 | `Scalarize` into `codeExport` (D9); the format `'C++'` of `codeExport.Write()`: one program as a templated function plus a `double` wrapper; the scalar Python form (D8); a test model compares the scalar Python with `GetFlatProgram`, a pytest compiles the C++ where a compiler exists |
| RG14.5.2 | `SymbolicSystem.Export(form='composed')`: the files of section 4, the patterns, the parameters as inputs, the driver; `CompiledSystem` by ctypes; `CompileExport` on setuptools (D6); the TX2-90L and ANYmal against `SolveExplicit` and `SolveDynamic` |
| RG14.5.3 | the projection of the Euler parameters and the explicit step exported (`Model_Project`, `Model_StepRK4`, `Model_Simulate`) (D7) |
| RG14.5.4 | the Jacobians: `jacobians=`, and `CompiledSystem.SystemJacobian` for `SolveGeneralizedAlpha`; the implicit step exported |
| RG14.5.5 | the outputs and the sensors (D5) |
| RG14.7 | `form='kinds'` (form B), together with RG14.3; moved out of RG14.5 as RG14.7 (#3524) |
| RG14.5.7 | the user documentation: a section in the manual page of the symbolic system, an example `python/Examples/symbolicSystemExportRobot.py` |

## 7. The directory, the memory of the steps and the mass matrix solve (proposal, 2026-11-16)

This section reviews `python/Examples/symbolicSystemExportRobot.py` and the `TX2.cpp` it generates (#3520). The
measurements use the export of that example (TX2-90L, 6 ODE2 coordinates, M dense with 36 of 36 entries), venvExuP313,
and MSVC 14.44 with `/O2`, as `CompileExport` sets it. The decisions it needs are E1-E5 in section 7.6.

### 7.1 The directory of the export

**What is.**
- The example writes to `tempfile.mkdtemp()` (`symbolicSystemExportRobot.py:48`), and so does the test model
  (`symbolicSystemExportTest.py:76`). No reason for this is recorded.
- The real constraint is in the docstring of `CompileExport` (`systemExport.py:782-783`): a library that is loaded
  cannot be written again.
- Checked: in one Python process, `CompiledSystem(files)` followed by another `CompileExport(files)` fails on Windows
  with `link.exe ... exit code 1104`, because the DLL is locked. After `_ctypes.FreeLibrary(handle)` the link works.
- A fresh `mkdtemp` per run avoids the lock, but it leaves a new directory in the user's temp folder on every run, and
  nothing removes it.

**What a fixed directory under `solution/` meets.**
- **Two runs in one Spyder session**, the usual way of using Exudyn: the second `CompileExport` fails to link, because
  the first run's `TX2.dll` is still loaded. This is the only real conflict.
- **The runners:** `RunExamplesInParallel` gives every example its own `exudyn.config.outputDirectory`
  (`testRunnerTools.py:988`), and pytest gives one to each worker (`conftest.py:35`). `OutputFilePath('solution/...')`
  follows that setting, so parallel runs and the two modules (regular, fast) never share the directory.
- **Cleanup:** `python/Examples/solution/` is already ignored by git. The compiled files (`.obj`, `.lib`, `.exp`,
  `.dll`, 1.6 MB for TX2) stay there like the other solution files.

**Proposal.**
1. The example writes to `OutputFilePath('solution/exportTX2')`, the convention of all examples. It follows
   `EXUDYN_OUTPUTDIRECTORY` as well.
2. `CompileExport` skips the compilation when the library exists and was compiled from the same `name.cpp`. It knows
   this from a hash of the source, stored in `name.json` at compile time. A second run of an unchanged example then needs
   no link, so the locked DLL is no obstacle; this is the common case in Spyder, and it also saves the 2 s of the
   compiler.
3. **A changed source while the old library is loaded:** `CompiledSystem.Close()` drops its function pointers and calls
   `FreeLibrary`/`dlclose`. In this case `CompileExport` gives a message ("the library is loaded by this process:
   Close() the CompiledSystem or restart Python") instead of the bare linker exit code 1104.
4. **The test model** exports several systems under fixed names and must not depend on the files of a previous run. It
   keeps `mkdtemp`, or uses `OutputFilePath('solution/symbolicSystemExportTest')` once point 2 exists.

### 7.2 The allocations of the generated steps

**What is.** The table lists the heap blocks of `TX2.cpp` as generated. The generator lines are in
`python/exudyn/symbolics/systemExport.py`.

| function | heap blocks per call | generator line |
|---|---|---|
| `TX2_Accelerations` | 4: `f(n), values(nnzM), A(m*m), b(m)` | 382 |
| `TX2_StepExplicitEuler` | 1: `a(n)`, plus 4 of Accelerations = **5** | 445 |
| `TX2_StepRK4` | 8: `k1..k4, g, v2..v4`, plus 4 x 4 of Accelerations = **24 per step** | 456 |
| `TX2_SolveDense` | 0: it takes the vectors of the caller | 555 |
| `TX2_Residual` (static) | 2: `f(n), values(nnzM)` | 588 |
| `TX2_StepGeneralizedAlpha` | **about 12 per step** at 1 iteration:<br>5 at entry (`r, f, values, Jq, Jqt`), plus `J.assign`, `A = J` and `b = r` in the first iteration, plus 2 per residual (iterations + 1) | 639 |
| `TX2_SimulateGeneralizedAlpha` | 3 once (`q_tt, aAlgorithmic, z`), plus 4 of the initial Accelerations | 695 |
| `TX2_ODE2RHS_massMatrix<Real>`, the Jacobians, the outputs | 0: scalar code writing into the arrays of the caller | codeExport |

**Measured.** The same `TX2.cpp`, with every per-step `std::vector` replaced by a local array of the size the header
gives (the sizes are compile-time constants). 20 000 steps, best of 7:

| | `std::vector` (as generated) | local arrays | |
|---|---|---|---|
| `TX2_Simulate`, RK44 | 1.44 us/step | 0.95 us/step | -34 % |
| `TX2_SimulateGeneralizedAlpha` | 2.46 us/step | 1.61 us/step | -35 % |

The results are bitwise equal: the same q after 20 000 steps, and the same Newton iterations and Jacobians. So for a
6-coordinate robot a third of the step time is spent in the allocator.

**Modified Newton.** `TX2_StepGeneralizedAlpha` with `useModifiedNewton` keeps the Jacobian only within one step: the
local vector `J` ends with the call, so 20 000 steps compute 20 000 Jacobians. It also copies and factorizes `A = J` in
every iteration. So the modified method saves the evaluation of the Jacobian within a step, but never its
factorization. Exudyn's own modified Newton method keeps the Jacobian over steps until convergence gets slow. Both
behaviours need memory that outlives a call, which is the workspace of section 7.3.

### 7.3 The workspace: one memory carrier per model

Every size the steps need is known at export time: n, nAE, m, the nonzeros of M and of the Jacobians, and, with section
7.4, the nonzeros of the factors and the blocks. So the workspace can always be a struct of plain fixed-size arrays,
with no `std::vector`. A size limit (64 KB proposed, about n ≤ 60 with a dense J and its LU) decides only whether the
`Simulate` functions put the workspace on the stack or allocate it once. It does not affect correctness.

```cpp
//the workspace of TX2: all memory of the steps - the scratch of the accelerations, of RK44 and of Newton's method, and
//the Jacobian with its factorization, which the modified Newton method keeps between steps; plain arrays, so that C,
//C++ and ctypes see the same layout; one workspace per thread, initialized by TX2_InitWorkspace
static const int TX2_m = TX2_nODE2 + TX2_nAE;
typedef struct TX2_Workspace
{
    double f[TX2_nODE2];
    double massValues[TX2_massMatrix_nonzeros];
    double A[TX2_m*TX2_m];                     //dense; with 7.4: the factors of the blocks or the tree
    double b[TX2_m];
    double k[4][TX2_nODE2], g[TX2_nODE2], v[3][TX2_nODE2];          //RK44
    double r[TX2_m];                                                 //Newton's method of generalized-alpha
    double Jq[TX2_ODE2RHS_q_nonzeros], Jqt[TX2_ODE2RHS_q_t_nonzeros];
    double LU[TX2_m*TX2_m];                    //the factorized Jacobian, kept between steps
    int pivots[TX2_m];
    int jacobianValid;                         //0: compute and factorize at the next iteration
    double jacobianH;                          //the step size of the factorized Jacobian; another h invalidates it
} TX2_Workspace;

extern "C" int  TX2_WorkspaceSize();                    //sizeof(TX2_Workspace), for callers allocating it (ctypes)
extern "C" void TX2_InitWorkspace(TX2_Workspace* w);    //zeroes it, jacobianValid = 0
extern "C" int TX2_Accelerations(TX2_Workspace* w, const double* q, const double* q_t, double t, const double* p, double* a);
extern "C" int TX2_StepRK4(TX2_Workspace* w, double* q, double* q_t, double t, double h, const double* p);
extern "C" int TX2_StepGeneralizedAlpha(TX2_Workspace* w, double* q, double* q_t, double* q_tt, double* aAlgorithmic,
                                        double* z, double t, double h, const double* p, const double* settings, int* statistics);
//w == nullptr: a workspace of their own, on the stack if it is small, else one block per simulation - never per step
extern "C" int TX2_Simulate(TX2_Workspace* w, int method, double* q, double* q_t, double t0, double h, int steps,
                            const double* p, int writeEvery, double* output);
```

**Its rules.**
- **State and scratch apart.** The state of the method (q, q_t, q_tt, aAlgorithmic, z) stays in the arguments, owned by
  the caller. The workspace holds only scratch and cached factorizations. Re-initializing it at any time changes
  nothing in the solution except the reuse of the Jacobian.
- **A struct in the header, not an opaque handle.** The layout is visible: a C or C++ caller declares
  `TX2_Workspace w;`, or an array of them for threads, and ctypes allocates `TX2_WorkspaceSize()` bytes. An opaque
  handle with Create/Destroy would hide the memory, and it forces a heap allocation even for small models.
- **No hidden state.** No `static` and no `thread_local` buffers. A static buffer is not reentrant. A `thread_local`
  one costs a lookup on every access and lives as long as the DLL.
- **Threads.** The pure functions (`TX2_ODE2RHS_massMatrix<Real>`, the Jacobians, the outputs) take no workspace and are
  reentrant. A step function is reentrant for distinct workspaces, so an ensemble of 64 trajectories on 8 threads takes
  `TX2_Workspace w[8]`.
- **The template functions are unchanged**, also for an AD number type. The workspace belongs to the double-only step
  code.
- **Python.** `CompiledSystem` allocates one workspace as a numpy array and calls `InitWorkspace`. `Simulate`, and any
  loop over the steps in Python, pass it to the steps. So a `CompiledSystem` is not thread-safe by itself, which is
  documented, as for other solver objects.
- **Tests.**
  - The existing comparisons of `Simulate` with `SolveExplicit` and `SolveGeneralizedAlpha` stay bitwise equal, as the
    measurement of 7.2 shows.
  - A new check calls the steps in a Python loop with one workspace.

### 7.4 The mass matrix solved per body and along the kinematic tree

**What is, in the C++ core.**
- **The option and its assembly.** `timeIntegration.explicitIntegration.computeMassMatrixInversePerBody`
  (`structureDefsSimulationSettings.py:674`) is read by the explicit solver (`CSolverExplicit.cpp:98`). With it,
  `CSystem::ComputeMassMatrix(..., computeInverse=true)` (`CSystem.cpp:53-130`) asks every active body for its local
  mass matrix, already inverted. It adds that inverse into the system matrix at the body's LTG indices, and the
  accelerations are then a product with the matrix, not a solve (`CSolverExplicit.cpp:752-759`). With a constant mass
  matrix this is done once (`:113-117`), else at every evaluation (`:672`).
- **Which bodies qualify** is decided by each body itself, not by a check of the system:
  - The mass points and `ObjectRigidBody2D` invert their diagonal (`CObjectMassPoint.cpp:39`,
    `CObjectRigidBody2D.cpp:74`).
  - `ObjectRigidBody` inverts its block of at most 7 x 7 (`InvertWithMaxSize`, `CObjectRigidBody.cpp:228`).
  - `ObjectSolidFEM` takes the inverse of its lumped nodal masses (`itemDefsObjects.py:7530`).
  - The ANCF elements, the geometrically exact beams, the FFRF objects, `ObjectGenericODE2` and `ObjectGenericDAE`
    refuse the option (`CHECKandTHROW(!computeInverse, ...)`).
- **The system has no check of shared coordinates**: two bodies on one node give a wrong result, as the description of
  the setting says (`structureDefsSimulationSettings.py:676`).
- **Euler parameter nodes are refused** with the option (`CSolverExplicit.cpp:101-110`, #3507), because their constraint
  enters the mass matrix of the system.
- **The dense default** stores the inverse as an n x n matrix, so every step costs $O(n^2)$ (the warning at
  `CSolverBase.cpp:330`, #2400). With `EigenSparse` the product is block-diagonal and sparse.
- **`ObjectKinematicTree`** builds its mass matrix by composite rigid bodies and its forces by recursive Newton-Euler
  (`CObjectKinematicTree.cpp:231`, `:552`). With the option it inverts that matrix densely (`InvertSpecial`,
  `CObjectKinematicTree.cpp:46-57`), so a tree is one block of $O(n^3)$ for the per-body inverse.
- **There is no articulated-body algorithm** in the core. `exudyn.kinematicTree` has `ForwardDynamicsCRB`
  (`kinematicTree.py:241`), also by composite rigid bodies and a dense solve.

**What is, in `exudyn.symbolics`.**
- `_MassMatrixSolver` with `perBody` (`symbolics/solvers.py:52-90`) takes `MassMatrixBlocks()`, inverts each block with
  `np.linalg.inv` and multiplies with `einsum`. It refuses blocks that share a coordinate (`:64-68`).
- **The blocks.** `MassMatrixBlocks` (`systemModel.py:1671`) gives one block per body, per kind (the LTG table and the
  n x n matrices). `Equations(massMatrixBlocks=True)` (`systemModel.py:1971`) records them, so they can be part of the
  composed program.
- **The user kinematic tree** of `UserItemCreator` builds its mass matrix by composite rigid bodies, from the leaves to
  the base (`userItems.py:373-420`). Its floating base has its 7 coordinates **after** the joints.
- **The export** knows neither path. `TX2_Accelerations` (`systemExport.py:379`) assembles the dense
  $[\Mm\ \Cm\tp; \Cm\ \mathbf{0}]$, with the Euler parameter rows, and solves it by Gauss elimination with partial
  pivoting. The inverse per body that section 4 names for the driver does not exist.

**How the export can do the same.** M splits into blocks of the bodies, and inside a tree into the pattern of its
branches. Both are known at export time:
- the pattern of M (the export writes it to the header);
- the LTG of each body (`MassMatrixBlocks`);
- the Euler parameter nodes;
- whether the mass matrix is constant (`IsMassMatrixConstant`).

The proposal is one mechanism for both cases, found from the pattern, with nothing special per item:

1. **The blocks.** The connected components of the graph of the pattern of M are the independent blocks. For bodies on
   their own nodes these are the bodies. For the user kinematic tree the tree is one block.
   - The Euler parameter row of a node lies within the block of its body, so each block is solved with its own
     bordered system, of size 7 + 1 for a rigid body on Euler parameters.
   - Unlike Exudyn's option, there is no restriction and no wrong result: a shared node simply joins two bodies into one
     block.
2. **Within a block, the elimination order with the least fill**, computed at export time, where n is small and this is
   cheap: natural order, reversed order, or a minimum-degree order of the graph.
   - For a tree with its coordinates ordered parent before child, eliminating from the leaves to the root gives **no
     fill-in**. This is the branch-induced sparsity, and it needs nothing but the pattern.
   - For the user tree, whose base comes after the joints, the minimum-degree order finds it as well.
   - ANYmal confirms the pattern: 253 nonzeros of 361 = the 7 x 7 base block (49) + 4 legs x 3 joints coupled to the
     7 base coordinates (4 x 3 x 7 x 2 = 168) + 4 leg blocks of 3 x 3 (36).
3. **The code.** `name_FactorMass(values, L, D)` and `name_SolveMass(L, D, b)` are emitted as unrolled scalar code:
   LDLᵀ without pivoting, since M is symmetric positive definite, over the nonzeros of L only, with no loops and no
   memory but the workspace.
   - A block of a constant mass matrix is factorized once per simulation and kept in the workspace.
   - With `parameters='numbers'` and a constant block, the factor can be written as constants at export time.
4. **The Euler parameters by the Schur complement** instead of the indefinite bordered matrix:
   - solve $\Mm\av_0 = \fv$ and $\Mm\mathbf{Y} = \Cm\tp$;
   - form $\mathbf{S} = \Cm\mathbf{Y}$, one row per node;
   - solve $\mathbf{S}\zv = \Cm\av_0 + 2|\dot{\mathbf{p}}|^2$;
   - set $\av = \av_0 - \mathbf{Y}\zv$.

   The factorization of M is reused. With blocks, $\mathbf{S}$ couples only the nodes of one block.
5. **Joints between bodies** (nAE > 0, implicit step):
   - The Jacobian of the step, $\beta'\Mm - \fv_{\qv} - \gamma'\fv_{\dot\qv}$, is not block-diagonal: springs and
     controllers couple the bodies, so the per-body blocks hold for M and the explicit step only.
   - For the reduced system of an explicit step with joints, the Schur complement of point 4 holds with $\Cm$ of the
     joints: $\mathbf{S} = \Cm\Mm^{-1}\Cm\tp$ of size nAE, cheap when $\Mm^{-1}$ is cheap.
   - The export's explicit step handles only the constraint of the Euler parameters today.
6. **An articulated-body algorithm** is not possible from M and f. After `Scalarize` the recursion is gone, and the
   algorithm needs the joint axes and the link inertias.
   - It would come from the item: the user kinematic tree would record a function `accelerations(q, q_t, t)`, an ABA
     in the recordable style of its other user functions, and the export would take it instead of `ODE2RHS` and
     `massMatrix`.
   - For a floating base on Euler parameters, the ABA works on the twist, not on the derivatives of the parameters.
     That is another formulation, still to be decided.

**Estimated cost of solving for the accelerations, per call.**
- *Dense* is the elimination with partial pivoting as it is now, $\frac{2}{3}m^3$ plus the solves.
- *Blocks / tree* is the proposal of points 1-4.
- The operations of f and M are given for comparison; all values are flops and estimates, not measurements.

| system | m | dense, now | blocks / tree | f and M |
|---|---|---|---|---|
| TX2-90L, 6 joints (a chain: M is dense) | 6 | about 220 | about 110 (LDLᵀ instead of pivoted LU) | 1 305 |
| ANYmal, 12 joints + floating base on Euler parameters | 19 + 1 | about 5 700 | about 1 100 (factor about 600, the solves with the Schur row about 500) | 5 071 |
| a chain of 10 rigid bodies on Euler parameters, springs | 70 + 10 | about 340 000 | about 4 000 (10 blocks 7 + 1) | about 10 000 |
| 100 mass points with springs | 300 | about 1.8e7 | 300 divisions; with a constant M, 300 multiplications | about 3 000 |
| a mesh of solid elements, consistent mass | large | - | no gain: one block, the fill of a sparse factorization; with a lumped mass, diagonal | - |

What it shows:
- For TX2 there is nothing to gain beyond LDLᵀ, a few percent of the step.
- For a floating-base tree, the solve drops from about the cost of f and M to a fifth of it.
- For decoupled bodies, the dense solve of today dominates by orders of magnitude, and so does its memory: the dense
  $m^2$ arrays of `TX2_Accelerations` are 0.7 MB for 300 coordinates, on the heap at every call.
- The composed form A is not meant for meshes. The per-kind form B (RG14.7, #3524) gets the same block logic per object.

### 7.5 The order

The workspace (7.3) comes first: it pays for every model, and the cached factors of 7.4 need it. The blocks and the
tree factorization (7.4, points 1-4) come second; they pay for floating bases, for decoupled bodies, and for n beyond
about 15. Joints in the explicit step (point 5) and the ABA (point 6) follow only if a measurement asks for them.

### 7.6 Decisions for the maintainer

| # | question | recommendation |
|---|---|---|
| E1 | The directory: `OutputFilePath('solution/exportTX2')` with the skip of an unchanged compile and `CompiledSystem.Close()` (7.1, points 1-3)? The test model on `mkdtemp` or on `solution/`? | Yes to 1-3. The test model stays on `mkdtemp`. |
| E2 | The workspace as a struct in the header, not an opaque handle? The stack limit of the `Simulate` functions? | A struct in the header. The stack up to 64 KB, else one allocation per simulation. |
| E3 | Keeping the Jacobian over steps in the modified Newton method: an option with today's behaviour as the default, or `SolveGeneralizedAlpha` in Python changed to the rule of Exudyn's C++ solver? | An option, with today's behaviour as the default, so that the comparison with the Python solver stays exact. |
| E4 | $\Mm^{-1}\fv$ by the blocks and the tree factorization found from the pattern of M (7.4, points 1-4), as a step after the workspace, measured on ANYmal, a chain of rigid bodies and mass points? | Yes. One mechanism from the pattern for blocks and trees; no option like `computeMassMatrixInversePerBody` is needed, since it is exact and never worse than dense. |
| E5 | The ABA, recorded by the user kinematic tree (7.4, point 6), and the joints in the explicit step (point 5)? | Neither now. Only if the measurement of E4 shows the solve still dominating for large trees. |

**Proposed sub-steps** (in RG14.5, numbered when agreed):

| content | depends on |
|---|---|
| the directory, the skip of an unchanged compile, `CompiledSystem.Close()` and its message (E1) | - |
| the workspace: the struct, `WorkspaceSize`/`InitWorkspace`, the steps taking it, `CompiledSystem` holding one, no `std::vector` left in the generated code (E2) | - |
| the modified Newton method over steps as an option (E3) | the workspace |
| the blocks and the tree factorization of M from its pattern, the Euler parameters by the Schur complement, the factors of constant blocks cached (E4), with measurements on TX2, ANYmal, a chain and mass points | the workspace |
