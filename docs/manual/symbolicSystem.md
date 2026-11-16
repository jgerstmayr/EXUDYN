(sec-symbolicsystem)=
# Symbolic system

`SymbolicSystem(mbs)` of `exudyn.symbolics.systemModel` collects the equations of motion of a system whose items are
user items with symbolic user functions,

$$
  \Mm(\qv, t)\,\ddot\qv = \fv(\qv, \dot\qv, \yv, t) - \Cm_{\qv}\tp\zv , \qquad
  \dot\yv = \gv(\qv, \dot\qv, \yv, t) , \qquad
  \cv(\qv, \dot\qv, \yv, \zv, t) = \Null ,
$$
with ODE2, ODE1 and algebraic coordinates and the data coordinates of the post-Newton steps. The symbolic system is a
replicate of `mbs`: it evaluates the same equations, and a state it computes is written back into `mbs`, where the
renderer, the sensors, the solution file and the output functions read it.

**What works**: mass points and rigid bodies (on Tait-Bryan angles) as user bodies; the kinematic tree of
`CreateKinematicTree`, with a fixed or a floating base, with the markers of `AddKinematicTreeMarker` - a
`MarkerBodyUser` with symbolic user functions - and the connectors, distance constraints and loads on them (#3515); spring-dampers, torsional,
Cartesian and rigid-body spring-dampers and the sphere-sphere contact with friction as user connectors; revolute,
prismatic and spherical joints and distance constraints as user joints; coordinate constraints, ObjectGenericODE2,
ObjectGenericODE1 and ObjectGenericDAE; the force, torque, mass-proportional and coordinate loads. This is a small part
of the features of the C++ items. It is extended continuously and meant for experimentation, teaching and the export of
simpler models; a missing feature is easily added or patched in the Python implementation, also with an AI agent. What
a function takes and refuses is in its docstring.

**How**: the system is built with `UserItemCreator(mbs)` of `exudyn.symbolics.userItems`, whose Create functions take
the arguments of those of `mbs` (see {ref}`sec-useritemcreator`), recorded and assembled:

```python
creator = UserItemCreator(mbs)  #creator = mbs builds the same system of built-in items
...                             #creator.CreateMassPoint(...), creator.CreateSpringDamper(...), ...
creator.Record()
mbs.Assemble()
system = SymbolicSystem(mbs)
```

**What it gives**:

- `Equations()`: the mass matrix, the forces, the algebraic equations and the ODE1 equations as `exudyn.symbolic`
  expressions in the variables $\qv$, $\dot\qv$, $t$, or as sympy expressions;
- `MassMatrix`, `ODE2RHS`, `SystemResidual` and the exact `SystemJacobian`, evaluated at any state;
- `GetFlatProgram`: the equations as a flat program of scalar and vector operations in Python or C++, for an
  evaluation outside Exudyn;
- `SetSystemState`: a state written into `mbs`;
- the parameters of the user items given as expressions of named variables of the model,
  `esym.Real(name, value, scope=mbs)`, stay expressions of these variables in the equations,
  `SymbolicSystem(mbs, parameters=creator.parameterBindings)`, for derivatives by them. The evaluation takes the values
  of the parameters as an input: `SetParameterValues({'k': 650.})` sets new values without recording anything again,
  and `ODE2RHSParameterJacobian` and `MassMatrixParameterJacobian` give the derivatives of the forces and of the mass
  matrix by the parameters, in the order of `parameterNames` (#3159, #3208). Every parameter of a user item may be such
  an expression - the stiffness of a spring-damper, the radii of a contact, the matrices of a rigid-body spring-damper,
  a distance -, and the inertia of a rigid body: `RigidBodyInertia` and its shapes take symbolic values,
  `InertiaCuboid(density=rho, sideLengths=[L, 0.1, 0.1])`. `creator.parameterBindings[item]` gives the parameters of
  an item - the expression where one is given, the number otherwise -, `creator.parameterBindings.Parameters()` the
  named variables; a user item added without the creator keeps its parameters by
  `creator.parameterBindings.Keep(item, parameters)`. The items keep the numbers, the values of the expressions. A
  value that changes the structure of the computation - a formulation, a flag, a number of points - is a constant of
  the recording, not a parameter. The frames of joints and connectors, the loads, the markers and the built-in items
  hold numbers.

The system is kept as one flat program per kind of item - the items whose user functions are the same recording -,
with the tables of their parameters and of their local-to-global indices, as Exudyn assembles its items; the global
matrices are sparse, their pattern known before any evaluation. For the evaluation, the forces and the mass matrix of
the whole system are composed into two recordings, which is several times faster than calling the recordings item by
item. How it is built is described in `docs/dev/internals/symbolicSystem.md` (on GitHub).

The solvers of {ref}`sec-symbolicsolvers` integrate the system. `NumpySystem` takes equations written by hand with the
same interface. The functions are described in {ref}`sec-module-symbolics.systemmodel`.

The following notebook builds two mass points on spring-dampers, shows their equations, integrates them with
`SolveGeneralizedAlpha` and shows the solution in `mbs`:

```{toctree}
:maxdepth: 1

/docs/generated/notebooks/tutorialSymbolicSystem
```

(sec-symbolicsystem-export)=
## Export of the equations

`system.Export(directory, name='Model')` writes the equations of the system as files that run without Exudyn, and
`exudyn.symbolics.systemExport` compiles and loads them (#3520). The use cases are fast simulations of a fixed model -
parameter studies, control, many runs - and the equations of a robot or vehicle in another program.

**The files.** `language='C++'` (the default) writes, of the standard library only:

- `Model.cpp`: the forces and the mass matrix in one function, `Model_ODE2RHS_massMatrix`, as scalar statements - each
  operation computed once, the mass matrix as the values of its nonzero entries -, a function template on the number
  type, so that a type of automatic differentiation can be used, and a function of `double` for C and ctypes;
- `Model.h`: the sizes, the initial state, the named parameters, the patterns of the matrices and the declarations;
- `Model.json`: a description, which `CompiledSystem` reads;
- with `driver=True`, `ModelDriver.cpp`: a program integrating the system by RK44, writing `t q q_t` per step.

`language='numpy'` writes the same functions as numpy code, which needs no compiler.

**Compiling and loading.** `CompileExport(files)` compiles the C++ with the compiler that setuptools finds (MSVC on
Windows, gcc or clang elsewhere) into a shared library, and `CompiledSystem(files)` loads an export as a system: the
solvers of {ref}`sec-symbolicsolvers` run on it as on the `SymbolicSystem`, with the same results to round-off, and
`SetParameterValues` sets the named parameters.

```python
from exudyn.symbolics.systemExport import CompileExport, CompiledSystem
files = CompileExport(system.Export('export', name='Robot', jacobians=[('ODE2RHS', 'q'), ('ODE2RHS', 'q_t')],
                                    outputs={'tool': sensorTool}))
compiled = CompiledSystem(files)
result = SolveExplicit(compiled, simulationSettings)  #the solver of exudyn.symbolics on the compiled equations
result = compiled.Simulate(simulationSettings)          #all steps in the compiled code
tool = compiled.OutputsOfSolution(result)['tool']      #the output at the rows of the solution
```

**Whole simulations in the compiled code.** For a system of ODE2 coordinates - nodes with Euler parameters included -,
the C++ export has the steps as well: `Model_StepExplicitEuler`, `Model_StepRK4` and `Model_Simulate`, the Euler
parameters by their constraint on acceleration level and projected after each step, as `SolveExplicit` treats them.
`compiled.Simulate(simulationSettings, solverType)` runs all steps of explicit Euler or RK44 without Python in the loop,
with constant step size.

**Jacobians and the implicit step.** `jacobians=[('ODE2RHS', 'q'), ('ODE2RHS', 'q_t')]` exports the derivatives of the
forces, by `esym.Jacobian`, as a second function. The implicit solvers of `exudyn.symbolics` then take them instead of
differences, and the C++ export has the generalized-alpha method, `Model_StepGeneralizedAlpha` and
`Model_SimulateGeneralizedAlpha`: `Simulate` with `exu.DynamicSolverType.GeneralizedAlpha` runs Newton's method in the
compiled code, as `SolveGeneralizedAlpha` computes it, the Euler parameters by their constraint.

**Outputs.** `outputs={'tool': sensorNumber, 'length': expression}` exports user outputs as a third function: a
`SensorMarker` of Position, Velocity, RotationMatrix or AngularVelocity is converted to the expression of its marker,
and any expression of the system variables can be given, with `variables=SystemVariables(system)` in which it is
written. `compiled.Outputs(q, q_t, t)` and `compiled.OutputsOfSolution(result)` evaluate them.

**What it gains.** For the Staubli TX2-90L (6 coordinates) and the quadruped ANYmal (19 coordinates, a floating base on
Euler parameters), 1000 steps:

| | TX2-90L | ANYmal |
|---|---|---|
| RK44, `SolveExplicit` on the `SymbolicSystem` | 190 ms | 393 ms |
| RK44, `compiled.Simulate` | 2.2 ms | 12.8 ms |
| generalized-alpha, `SolveGeneralizedAlpha` | 265 ms | 556 ms |
| generalized-alpha, `compiled.Simulate` | 2.4 ms | 32.7 ms |

The compiled steps are 1.5 to 4 times faster than Exudyn's own `ObjectKinematicTree` in its C++ solver. A symbolic
Jacobian of a recursive tree is large - for the quadruped 8 times the operations of the forces -, so for large trees the
compiled implicit step gains less than the explicit one.

The example `python/Examples/symbolicSystemExportRobot.py` exports the TX2-90L with its tool point as an output,
compiles it, and compares `SolveExplicit` with both kinds of `Simulate`.
