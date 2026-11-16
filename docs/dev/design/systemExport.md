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
