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

**Export.** `system.Export(directory, name='Model', language='C++')` writes the equations as files that run without
Exudyn: `Model.cpp` with the scalar form of the forces and the mass matrix in one function - each operation computed
once, the mass matrix as the values of its nonzero entries, of the standard library only -, `Model.h` with the sizes,
the initial state, the named parameters and the pattern of the mass matrix, and `Model.json`, a description;
`driver=True` adds `ModelDriver.cpp`, a program integrating the system by RK4. `language='numpy'` writes the vector
code of `GetFlatProgram` instead. `CompileExport(files)` of `exudyn.symbolics.systemExport` compiles the C++ with the
compiler that setuptools finds, and `CompiledSystem(files)` loads an export as a system on which the same solvers run,
with `SetParameterValues` for the named parameters. For a system of ODE2 coordinates - nodes with Euler parameters
included, their constraint as `SolveExplicit` treats it - the export has the explicit steps as well (`Model_StepRK4`,
`Model_StepExplicitEuler`, `Model_Simulate`), and `compiled.Simulate(simulationSettings, solverType)` runs all steps
of explicit Euler or RK44 in the compiled code, without Python in the loop.
`jacobians=[('ODE2RHS', 'q'), ('ODE2RHS', 'q_t')]` exports the derivatives of the forces as a second function, by
`esym.Jacobian`; the implicit solvers then take them instead of differences, and the C++ export has the
generalized-alpha method (`Model_StepGeneralizedAlpha`, `Model_SimulateGeneralizedAlpha`): `Simulate` with
`exu.DynamicSolverType.GeneralizedAlpha` runs Newton's method in the compiled code, as `SolveGeneralizedAlpha` computes
it, the Euler parameters by their constraint. The function templates take any number type, also one of automatic
differentiation. `outputs={'tip': sensorNumber, 'length': expression}` with `variables=SystemVariables(system)`, in
which the expressions are written, adds the user outputs as a function of their own - a `SensorMarker` of Position,
Velocity, RotationMatrix or AngularVelocity is converted -, and `compiled.Outputs(q, q_t, t)` or
`compiled.OutputsOfSolution(result)` evaluates them (#3520):

```python
from exudyn.symbolics.systemExport import CompileExport, CompiledSystem
files = CompileExport(system.Export('export', name='Robot', jacobians=[('ODE2RHS', 'q'), ('ODE2RHS', 'q_t')]))
compiled = CompiledSystem(files)
result = SolveExplicit(compiled, simulationSettings)   #the solver of exudyn.symbolics on the compiled equations
result = compiled.Simulate(simulationSettings)           #all steps in the compiled code
result = compiled.Simulate(simulationSettings, exu.DynamicSolverType.GeneralizedAlpha)
```

A symbolic Jacobian of a recursive tree is large - for a quadruped 8 times the operations of the forces -, so for large
trees the compiled implicit step gains less than the explicit one.

The following notebook builds two mass points on spring-dampers, shows their equations, integrates them with
`SolveGeneralizedAlpha` and shows the solution in `mbs`:

```{toctree}
:maxdepth: 1

/docs/generated/notebooks/tutorialSymbolicSystem
```
