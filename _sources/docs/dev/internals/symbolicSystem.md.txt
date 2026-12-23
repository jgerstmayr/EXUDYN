# The symbolic system: how it works inside

`exudyn/symbolics/systemModel.py` - `SymbolicSystemBase`, `SymbolicSystem`, `NumpySystem`, `SystemVariables` -, the
solvers of `exudyn/symbolics/solvers.py` and the export of `exudyn/symbolics/systemExport.py`. The user side is in the
manual, *Symbolic system and user functions*; the recordings themselves are in [symbolic.md](symbolic.md), the user
items in [userItems.md](userItems.md).

## 1. The representation

The equations of a system are **per kind a flat program and per system the maps from the local to the global
coordinates**, as Exudyn's own assembly has them; the global system is never one big expression. The objects whose
user functions are the same recording form one kind, with a table of their parameters and of their LTG indices. The
terms are the residual of the ODE2 equations per object, $\rv_e = \Mm_e(\qv_e)\ddot\qv_e - \fv_e(\qv_e, \dot\qv_e,
t)$, the mass matrix as local triplets, the constraints of the joints with $\Cm_{\qv}\tp\zv$, the ODE1 equations and
the loads through the Jacobians of their markers; the global matrices exist as triplets, their pattern known from the
LTG maps. The goals behind it: the export of the equations (C, C++, Python, sympy), the evaluation on a GPU
(#3137), and a check of both by solvers written in Python.

`SymbolicSystem(mbs)`, after `mbs.Assemble()`:

- **is extracted from mbs**, and only if every item is compatible; an item that is not - a built-in body, a Python
  user function, a recording that reads mbs (an item output), coordinates of other items than those of section 2 - is
  refused with the list of these items, never approximated or skipped;
- **reuses the data of mbs**: the LTG maps, the reference and initial coordinates, the parameters of the items;
- **adds only the solve**: a computed state goes back into mbs by `SetSystemState(q, q_t, q_tt, t, configuration)`.
  A solver of the module writes its output through an Exudyn solver object that does nothing else -
  `InitializeSolver`, `WriteSolutionFileHeader`, and per written step the state and `FinishStep` -, so that the
  solution file, the sensors and the renderer work as after `SolveDynamic`;
- **is evaluated by exudyn.symbolic only**; numpy, C and other formats are an export of the flat programs.

`q` are the ODE2 coordinates of Exudyn's solvers, relative to the reference configuration, `qRef` the reference
values read from mbs once; a user body gets `qRef` and `qTotal = qRef + q`, ObjectGenericODE2 gets `q`. The names
follow Exudyn's (`notation.md`): `ODE2RHS` is $\fv$, `ODE2ReactionForcesLHS` $\Cm_{\qv}\tp\zv$,
`ODE2ResidualLHS` $\Mm\ddot\qv - \fv$; `SystemResidual` has the ODE2 rows as LHS minus RHS and the ODE1 rows as
$\gv - \dot\yv - \Cm_{\yv}\tp\zv$, as `CSolverImplicitSecondOrder` computes them (#3155, #3156).

## 2. What is assembled

| item | how |
|---|---|
| ObjectGenericODE2 with constant matrices and symbolic mass and force functions | directly (#3110) |
| ObjectUserBody | its mass matrix and force recordings in its coordinates; the points by its position recording (#3110) |
| ObjectConnectorUser with a symbolic forceUserFunction of its marker states | on position markers of point nodes and of the ground (#3121), on MarkerBodyPosition and MarkerBodyRigid of user bodies and of the ground, with the rotations if it requests Orientation (#3129), and on MarkerBodyUser with symbolic user functions (#3515): the marker states by the recorded position, rotation and Jacobian functions of the body or of the MarkerBodyUser - whose functions get no local position (`_MarkerArguments`, `_ArgumentPosition`) and whose parameters have no bindings -, the forces by $\Jm_{pos}\tp\fv + \Jm_{rot}\tp\mv$ |
| ObjectJointUser | the constraint recording with the marker states, $\Cm_{\qv}\tp\zv$ by the Jacobian recording and the marker Jacobians (#3141); in the exact Jacobian the columns of the multipliers are this matrix (`_JointReactionMatrix`), not the transposed derivative of the constraint equations, from which it differs along the Euler parameters, where the marker Jacobians are G-projected (#3516) |
| ObjectGenericODE1 with a symbolic rhsUserFunction, LoadCoordinate on it | `ODE1RHS` $\Am\yv + \fv + \fv_{user}(\yv, t)$, `ODE1Jacobian` exact (#3144) |
| ObjectGenericDAE | its own kind: the forces in `ODE2RHS`, which then needs $\yv$, the ODE1 rows, the constraints and the reaction terms $\Cm_{\qv}\tp\zv$, $\Cm_{\yv}\tp\zv$ (#3190) |
| data coordinates of ObjectConnectorUser and ObjectGenericDAE | their post-Newton recordings, `PostNewton` (#3196) |
| LoadForceVector, LoadTorqueVector, LoadCoordinate, LoadMassProportional | constant or by a symbolic user function of the time, on node markers at their LTG indices, on body markers of a user body by $\Jm\tp\vv$ of its recordings, `bodyFixed` rotated by its rotation recording (#3118); the force and torque also on a MarkerBodyUser by its recorded Jacobians (#3515) |

## 3. The composed system and the equations

`Equations(format)` composes the system: the code of each recording in the format 'symbolic' of codeExport, called
with exudyn.symbolic arguments, records the graph again with the arguments replaced (#3130) - in the format 'sympy'
with sympy symbols. The connectors are composed with the marker kinematics of their bodies (`_MarkerData`,
`_MarkerState`), the loads added. `SystemVariables(system)` is a `VariableSet` of `q`, `q_t`, `y`, `y_t`, `z` and `t`,
with the marker states as expressions of them (`MarkerPosition`, `MarkerVelocity`, ...) and `Function(result)`
(#3151). `GetFlatProgram(format, results)` writes what is asked for (#3132, #3146).

With `composeSystem=True`, the default, the forces of `Equations()` and the nonzero entries of its mass matrix are
recorded once each as functions of the signature of ObjectGenericODE2 and evaluated by one flat program each (#3131).
Measured on a chain of 3 rigid bodies with 18 connectors and 4 loads: object by object about 120 calls of `Evaluate`,
0.59 ms per force evaluation, as each call costs about 3 us; composed, the forces 14 us (1591 operations), the mass
matrix 4.5 us; Exudyn's `ComputeODE2RHS` with the same user items 88 us. The mass matrix of up to 200 coordinates is
decomposed dense, as forming the sparse matrix cost more than the evaluation.

**The parameters** (#3152, #3159): the parameters of the user items may be expressions of named variables of
`mbs.symbolicVariables` (#3208), kept per item in the `ParameterBindings` of `UserItemCreator`. `Equations()` passes
for each item its list of expressions and numbers as `parameters` instead of the numbers, so that the equations carry
the variables, and its `'parameters'` lists them. The recordings of the evaluation - the composed system and the
functions of the connectors, joints and ObjectGenericDAE constraints for their Jacobians - take the values of the
parameters as their last input `p` (`_ParameterBackend`): the bound expressions are written in the components of `p`
by one `esym.Function` of the bindings in the named variables, called with `p[k]` as arguments. So `SetParameterValues`
sets the variables, writes the numbers into the items (`ParameterBindings.Apply`) and into the tables the system keeps
for the evaluation item by item, and records nothing - 0.04 ms against 6 ms of building the system for
symbolicParameterJacobianTest.py -; `ODE2RHSParameterJacobian` and `MassMatrixParameterJacobian` are one
`EvaluateJacobian('p', ...)` of the composed recordings. The algebraic equations have no derivative by `p`. The recording of a kind stays one recording with `parameters` as its argument, so one serves all items
of the kind in C++. `RigidBodyInertia` keeps symbolic values as numpy arrays of `esym.Real` components (`_InertiaArray`),
and forms its products component by component (`_Scaled`, `_ParallelAxis`), as an operation of a number array with an
`esym.Real` would give an `esym.Matrix`; its checks and its drawing use the present values (`_Numbers`).

## 4. The Jacobians

`ODE2ResidualLHSJacobian` takes the one-pass derivative of the recordings (`EvaluateJacobian`, symbolic.md): of the two
composed recordings up to 200 coordinates, else object by object, $\partial(\Mm\ddot\qv)/\partial\qv$ from the derivative
of the mass matrix - a term Exudyn's solvers leave out, so the Newton iterates differ, not the solution (#3228).
`SystemJacobian` is exact: the connectors and joints by one `esym.Function` each of their generalized forces, or of
their constraints and reaction forces, in the coordinates of the bodies of their markers (`_ItemFunction`,
`_ConnectorJacobian`, `_JointJacobian`, #3166, #3169) - 0.49 ms per evaluation on symbolicSystemItemJacobiansTest.py
(4 rigid bodies, 2 mass points, 5 joints, 4 connectors) instead of 2.8 ms of the chain rule written by hand it
replaced, after 14.5 ms for building the functions -; the ODE1 block by `ODE1Jacobian`. `SymbolicSystemBase` has
central differences, for a system without derivatives of its own, never for a constraint (#3101).
`esym.Jacobian` gives the derivative as new expressions (#3163), for an exported Jacobian.

## 5. One interface for every solver

The solvers work on the equations, not on mbs and not on the recordings, so that the same solver runs a
SymbolicSystem, an exported system or one written by hand (`NumpySystem`):

| member | what | in the base class |
|---|---|---|
| `nODE2`, `nODE1`, `nAE` | the numbers of coordinates | set by the derived class |
| `InitialState()`, `InitialStateODE1()` | `(q0, q_t0)`, `y0` | zeros |
| `ODE2RHS(q, q_t, t, y)`, `ODE1RHS(q, q_t, y, t)` | $\fv$, $\gv$ | the derived class |
| `MassMatrixTriplets`, `MassMatrix(..., sparse)` | $\Mm$ | from the triplets |
| `MassMatrixBlocks(q, q_t, t)` | the mass matrices of the bodies with their LTG tables, for the inverse per body | one block of all coordinates |
| `IsMassMatrixConstant()` | True: factored once | False |
| `AlgebraicEquations`, `ODE2ReactionForcesLHS`, `ODE1ReactionTermsLHS` | $\cv$, $\Cm_{\qv}\tp\zv$, $\Cm_{\yv}\tp\zv$ | zero |
| `ODE2ResidualLHS`, `ODE2ResidualLHSJacobian` | $\rv$ and its combined Jacobian | from the above, central differences |
| `SystemResidual`, `SystemJacobian` | all rows, by the columns of the Newton unknowns | the ODE2 block as above, the rest by differences |
| `InitialStateData`, `PostNewton` | the data coordinates and their post-Newton step | none |

A solver returns a dict with `'time'`, `'q'`, `'q_t'`, `'q_tt'` (and `'y'`, `'y_t'`, `'z'`) at the steps of
`solution.file.writePeriod` and the statistics.

## 6. The solvers

- **SolveExplicit** (#3112): explicit Euler, RK44 and velocity Verlet as `CSolverExplicit` computes them, on
  $[\qv, \dot\qv]$; the ODE1 coordinates in the stages of Euler and RK44; algebraic equations refused. The
  accelerations by the inverse per body with `explicit.computeMassMatrixInversePerBody` - one batched inversion per
  kind of the stacks of `MassMatrixBlocks`, checked that no two blocks share a coordinate -, otherwise by
  `scipy.sparse.linalg.splu`, once for a constant mass matrix. The inverse per body is the form a GPU takes.
- **SolveGeneralizedAlpha** (#3126, #3134): the generalized-alpha method of Arnold and Bruls and Newmark's method as
  `CSolverImplicitSecondOrder`: the predictor, Newton with $\Jm = \beta'\Mm + \gamma'\Dm + \Km$, the ODE1 coordinates by
  the trapezoidal rule, index-3 constraints with the scaling of Exudyn (ODE2 rows times $\beta h^2$, the algebraic
  columns divided by it), the initial accelerations of $[\Mm\;\Cm_{\qv}\tp; \Cm_{\qv}\;\Null]$, the convergence as
  `CSolverBase::Newton`; a Newton iteration that does not converge raises. `useIndex2Constraints` is refused.
- Both read `SimulationSettings`, and with `adaptiveStep` a step rejected by the post-Newton step is repeated with a
  smaller step, which grows again as in `CSolverBase::SolveSteps` (#3220).

Measured: the explicit solvers on a net of 4 x 4 mass points equal `SolveDynamic` to 2.6e-14 relative (the same
formulas), 200 steps of RK44 0.29 s on the symbolic system, 0.12 s as `NumpySystem`, 0.02 s in `SolveDynamic`;
generalized-alpha equal to `SolveDynamic` to the Newton tolerance; with joints (symbolicSystemJointsTest.py, 33
unknowns) 0.44 s against 0.059 s of SolveDynamic.

## 7. The export

`SymbolicSystem.Export` calls `ExportSystem` of `exudyn/symbolics/systemExport.py` (#3520), which writes the equations
in the **composed form**: one function of all requested results of `Equations()`, unrolled over all objects, so that
the results share their intermediate values. What a user writes and runs is in the manual, *Export of the equations*.

- **The program.** `Equations()` in the variables `q`, `q_t`, `t` (and `z`, `y` where the results need them) and the
  parameters `p`; `codeExport.Scalarize` turns its flat program into scalar operations, each computed once, with the
  zeros of the matrices found, and `codeExport.WriteScalarProgram` writes them (#3523): in C++ a function template on
  the number type - so that an automatic differentiation type of the user differentiates it - and
  `name_<results>_double` with C linkage, of the standard library only; in numpy the vector code of
  `GetFlatProgram(format='numpy')` instead. A matrix is written as the values of its pattern; the header lists the
  pattern as entries row by row (a list of coordinates).
- **The Jacobians** `jacobians=[('ODE2RHS', 'q'), ('ODE2RHS', 'q_t')]`: `esym.Jacobian` of the force recordings, a
  second function of the same arguments; **the outputs**: a third function, expressions of the `SystemVariables` the
  equations are taken in, a `SensorMarker` of Position, Velocity, RotationMatrix or AngularVelocity converted to the
  expression of its marker, other sensors refused with their number.
- **The files**: `name.cpp`, `name.h` (sizes, initial state, reference coordinates, the parameter names and values,
  the patterns, the declarations), `name.json` (the description `CompiledSystem` reads: sizes, patterns, the order of
  arguments and parameters, the Euler parameter nodes), optionally `nameDriver.cpp`; or `name.py` and `name.json`.
- **The steps in the generated C++**, for a system of ODE2 coordinates whose only algebraic equations are those of
  nodes with Euler parameters and the results `ODE2RHS` and `massMatrix`: `name_Accelerations` solves
  $[\Mm\; \Cm\tp; \Cm\; \Null][\av; \zv] = [\fv; -2\dot{\mathbf{p}}\tp\dot{\mathbf{p}}]$, $\Cm = 2\mathbf{p}\tp$, by
  Gauss elimination with partial pivoting of the dense matrix; `name_Project` normalizes the Euler parameters and
  projects their velocities after a step; `name_StepExplicitEuler`, `name_StepRK4`, `name_Simulate`; with both
  Jacobians `name_StepGeneralizedAlpha` and `name_SimulateGeneralizedAlpha`: the predictor, Newton's method with the
  residual and the scaling of `SolveGeneralizedAlpha`, the derivative of $\Mm(\qv)\ddot\qv$ by $\qv$ left out, the
  Euler parameters by their constraint with multipliers. `Equations()` has no constraint of the Euler parameters:
  their normalization belongs to the integrator, which is exported with them. A system with data coordinates is
  refused.
- **`CompileExport`** uses the compiler setuptools finds (`setuptools._distutils.ccompiler.new_compiler` with
  `customize_compiler`: MSVC with `/O2 /EHsc`, gcc and clang with `-O2 -fPIC` and the C++ runtime named), so `exudyn`
  adds no dependency; where no compiler is found, the message of setuptools. A library loaded by the process cannot be
  linked again (on Windows the linker exit code 1104): a changed export is compiled under another name or directory.
- **`CompiledSystem(files)`** is a `SymbolicSystemBase`: the C++ export through ctypes, the numpy export by its file;
  one call computes all results, kept for the next call at the same state; the algebraic equation
  $\mathbf{p}\tp\mathbf{p} - 1 = 0$ of a node with Euler parameters and its reaction $2\mathbf{p}z$ are added in Python,
  as in `SymbolicSystem`; `Simulate` calls `name_Simulate` or `name_SimulateGeneralizedAlpha`.

**Measured** (MSVC `/O2`; the Staubli TX2-90L, 6 coordinates, and ANYmal, 19 coordinates with a floating base on Euler
parameters):

| | TX2-90L | ANYmal |
|---|---|---|
| scalar operations of f and M; of f, M and both Jacobians | 1305; 7669 | 5071; 43312 |
| f and M, compiled | 0.105 us | 0.71 us |
| f and M, `SymbolicSystem` (the C++ flat program); `GetFlatProgram(format='numpy')` | 15 us; 52 us | 40 us; 205 us |
| f and M of the native `ObjectKinematicTree` | 1.2 us | 3.7 us |
| RK44 per step: `compiled.Simulate`; native `ObjectKinematicTree` | 2.2 us; 5.8 us | 12.8 us; 25 us |
| generalized-alpha, 1000 steps: `compiled.Simulate`; native | 2.4 ms; 9 ms | 32.7 ms; 49 ms |
| difference to the Python solvers on the `SymbolicSystem` | below 1e-15 | below 3e-14 |

The compiled f and M are 60 to 140 times faster than the `SymbolicSystem` and 5 to 11 times faster than the native
item: no loops over links, no virtual calls, no temporary vectors, the constants of the model folded in. The values are
those of Exudyn to round-off, as the same operations run in the same order, only the scalarized matrix products sum in
another. The symbolic Jacobian of a recursive tree is large - for ANYmal 8 times the operations of f and M, and slower
per operation, as 2 MB of code leave the instruction cache -, which is why the compiled implicit step of ANYmal gains
less than its explicit step; the dense elimination of $[\Mm\; \Cm\tp; \Cm\; \Null]$ per stage costs most of ANYmal's
explicit step. An export compiles in about 2 s.

**Open, and possible but not planned.**
- **The form per kind** (#3524): one function per kind, of the coordinates and parameters of one object, with the LTG
  table, the parameter table and a loop that scatters into the global vectors and matrices - the loop a GPU kernel
  does, its size growing with the number of kinds, not of objects; a connector kind contains the marker kinematics of
  the body kinds it connects. `SymbolicSystem.Export(form='kinds')` with the same scalar writer, the CPU reference of
  the GPU stages of the uniform evaluation. For a robot as user kinematic tree both forms are the same.
- **Missing in the composed form**: the conversion of `SensorNode` and of the other sensors; the implicit step with
  algebraic equations other than those of the Euler parameters, and the explicit step with joints.
- **The directory**: a fixed `OutputFilePath('solution/<name>')` instead of `tempfile.mkdtemp()` (which leaves a
  directory per run) needs `CompileExport` to skip an unchanged source (a hash in `name.json`), so that a second run in
  one Python session does not meet its own loaded library, and `CompiledSystem.Close()` (`FreeLibrary`/`dlclose`) with a
  message instead of the linker's exit code 1104 for a changed source.
- **A workspace instead of the allocations of the steps**: the generated steps allocate `std::vector`s per call (RK44
  24 blocks per step, generalized-alpha about 12); local arrays of the sizes of the header made the TX2-90L steps 34 %
  faster (RK44 1.44 to 0.95 us, generalized-alpha 2.46 to 1.61 us), bitwise equal. Every size is known at export
  time, so a struct `name_Workspace` of plain arrays in the header (scratch and the kept factorization; the state stays
  in the arguments; no static or `thread_local` buffers; one workspace per thread), with `name_WorkspaceSize` and
  `name_InitWorkspace`, on the stack in `Simulate` up to about 64 KB. It also allows the modified Newton method to keep
  the Jacobian over steps (now only within a step), as an option so that the comparison with `SolveGeneralizedAlpha`
  stays exact.
- **The mass matrix by blocks and along the tree**: the connected components of the pattern of $\Mm$ are independent
  blocks (a shared node simply joins two bodies, unlike `computeMassMatrixInversePerBody` of the explicit solver);
  within a block an elimination order of least fill found at export time - from the leaves to the root of a tree gives
  no fill-in; an unrolled LDLᵀ over the nonzeros, factorized once for a constant block; the Euler parameters by the
  Schur complement $\mathbf{S} = \Cm\Mm^{-1}\Cm\tp$, one row per node. Estimated: ANYmal from about 5700 to 1100
  flops, a chain of 10 rigid bodies from 340 000 to 4000, 100 mass points from 1.8e7 to 300 divisions; nothing beyond
  LDLᵀ for a 6-joint chain. An articulated-body algorithm cannot come from $\Mm$ and $\fv$ after `Scalarize`: it would
  be recorded by the user kinematic tree as a function of the accelerations.

## 8. Decisions

- The residual for the implicit solvers and the sparse mass matrix, both available; exudyn.symbolic first, other
  formats by the export, Numba and CUDA for the GPU (#3137) (maintainer 2026-10-26).
- The system is extracted from mbs and reuses its data; a state goes back into mbs, only the solve is new.
- What exudyn.symbolic lacks is added there, not worked around in `SymbolicSystem`.
- One base class for every system, on which the solvers work without distinguishing the kinds of systems.
- Model and solvers in `exudyn.symbolics`, not in systemUtilities.py: they work on a `SymbolicSystemBase`, not on mbs.
- Items that couple the coordinates of several nodes inside mbs are ObjectGenericDAE, whose node lists give the LTG
  map, so that the Jacobian sees the coupling; system coordinates read from mbs inside an item (hidden from the LTG
  map) are not offered.
- The parameters are bound in the symbolic layer, where the user items are created; MainSystem and the C++ items stay
  numeric, while the named variables belong to the model, `mbs.symbolicVariables` (#3159, #3208). Bindings stored by
  the Add and Modify functions of MainSystem, or symbolic values held by the C++ items, are not done: MainSystem does
  not know the symbolic layer, and the C++ evaluation needs the numbers anyway.
- What else is to be symbolic - loads, markers, the matrices of the generic objects, the frames of joints and
  connectors - becomes a user item when it is needed, its values its parameters; no other ways for them (maintainer
  2026-11-02, 2026-11-03).
- No forward sensitivities of the solution in the Python solvers: beside adjoint methods, central differences of whole
  simulations are simpler and not much slower; the derivatives of the equations by the parameters are there for them
  (maintainer 2026-11-03).
- The export in the composed form first, one function of all results unrolled over the objects, for systems of few,
  different objects (robots, vehicles, mechanisms); the form per kind - a function per kind, the LTG and parameter
  tables and the scatter, the CPU reference of the GPU stages - with the same writer (#3524).
- The named parameters are inputs `p` of the exported functions, `parameters='numbers'` for a fixed model; both the
  template for a user's automatic differentiation and `jacobians=` for symbolic Jacobians where they are small;
  `SensorMarker` converted, other sensors refused; the numpy export keeps the vector code of `GetFlatProgram`, the
  scalar Python form is the one for Numba; compiling is the user's step, with `CompileExport` on the compiler of
  setuptools as a helper (maintainer 2026-11-15).
