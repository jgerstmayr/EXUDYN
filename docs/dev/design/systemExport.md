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
- **`Scalarize` of uniformEvaluationExperiment.py** (RG14.2.1) writes the vector and matrix operations as scalars into
  a graph that removes duplicates. Its sums run in the order of the C++ code.
- The kinds of `SymbolicSystem` are objects of one type with the same pattern of markers. Each kind has its LTG table
  and its parameter table, which together form the per-kind structure of section 3, form B.

**Missing:**

- a C/C++ writer;
- the sparsity pattern of the matrices;
- the system as files with a fixed interface;
- a driver;
- the per-kind form for many objects;
- the algebraic equations of nodes with Euler parameters in `Equations()`. Today it raises for them (#3238), so a
  floating base on Euler parameters exports without its norm constraint.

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

## 5. Decisions

| # | question | recommendation |
|---|---|---|
| D1 | the form: composed (A), per kind (B), both | A now, B with the GPU stages (RG14.3), the same writer |
| D2 | the interface: `SymbolicSystem.Export(...)` as in §4, or a function `codeExport.WriteSystem(system, ...)` | the method; the writer of one program goes into `codeExport` as format `'C++'`, also for single recordings and expressions (`ToString(format='C++')`) |
| D3 | the named parameters: inputs `p` of the functions, or numbers | inputs, as `GetFlatProgram` has them already; `parameters='numbers'` for a fixed model |
| D4 | the Jacobians: by `esym.Jacobian` (measured: cheap for 6 joints, large for 19), or templated code (`template<typename Real>`) that an AD type (dual numbers, CppAD, ...) of the user differentiates, or both | both: the code is templated anyway, `jacobians=` writes the symbolic ones where they are small; analytic derivatives of the recursion are not part of RG14.5 |
| D5 | the sensors: explicit `outputs` only, or Exudyn's sensors converted where possible | explicit outputs first; `SensorMarker` and `SensorNode` converted in a later sub-step |
| D6 | compiling: the user's, or a helper that calls the compiler (MSVC, gcc, clang) | the user's; the test compiles only where a compiler is found (pytest, skipped otherwise), the test model checks the written code through the numpy format of the same structure |
| D7 | Euler parameters: the norm constraint into `Equations()` before the export, or a floating base exported without it (explicit integration with a normalization in the driver) | into `Equations()` first, its own sub-step and issue, since `AlgebraicEquations` has it already (#3238) |
| D8 | the numpy export: scalar code like the C++ (fast with Numba, slow without), or the present vector code of `GetFlatProgram` | the present code, in the same files and with the same JSON; scalar numpy belongs to RG14.2.2 and RG14.4 |
| D9 | `Scalarize`: moved from the experiment into the library, shared with RG14.2.2 | yes, into `exudyn.symbolics.codeExport`, with its own test |

## 6. Steps (proposed sub-steps of RG14.5)

| step | content |
|---|---|
| RG14.5.1 | the format `'C++'` of `codeExport.Write()` with `Scalarize` (D9): one program as a templated function plus a `double` wrapper; a test model compares it with `GetFlatProgram` through the numpy writer, and a pytest compiles it where a compiler exists |
| RG14.5.2 | `SymbolicSystem.Export(form='composed')`: the files of §4, the patterns, the parameters as inputs, the driver; `CompiledSystem` by ctypes; the TX2-90L and ANYmal against `SolveExplicit` and `SolveDynamic` |
| RG14.5.3 | the Euler parameter constraints in `Equations()` (D7) |
| RG14.5.4 | the Jacobians: `jacobians=`, and `CompiledSystem.SystemJacobian` for `SolveGeneralizedAlpha` |
| RG14.5.5 | the outputs and the sensors (D5) |
| RG14.5.6 | `form='kinds'` (form B), together with RG14.3 |
| RG14.5.7 | the user documentation: a section in the manual page of the symbolic system, an example `python/Examples/symbolicSystemExportRobot.py` |
