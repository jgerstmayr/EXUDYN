(sec-solvers)=
# System, solvers and analysis

This chapter describes the equations of motion that the system assembles from its items, their Jacobian, the
solvers that integrate them - the explicit and implicit dynamic solvers, the static and the kinematic solver -, the
analysis of a system - its degrees of freedom, linearization and eigenvalues, frequency response, modal tools,
nonlinear dynamics, rotordynamics and ride comfort - and the optimizers.

## Solvers in Exudyn

The user has a couple of basic solvers available in Exudyn , see {numref}`fig-available-solvers`:

- `mbs.SolveStatic(...)`: compute static solution for given problem
- `mbs.SolveKinematic(...)`: the motion prescribed by drives, with positions, velocities, accelerations and the forces
  of the constraints at each time point, see {ref}`sec-solver-kinematic`
- `mbs.SolveDynamic(...)`: time integration of equations of motion, by one of the solvers of {ref}`sec-solver-overview`
- `mbs.ComputeLinearizedSystem(...)`: computes the linearized system of equations at the initial state, or with `computeAtStaticEquilibrium=True` at the static equilibrium of the loads, and returns mass, stiffness, damping matrices
- `mbs.ComputeODE2Eigenvalues(...)`: computes the eigenvalues of the linearized system of equations, at the same states; constraints by the projection into their nullspace; uses scipy to compute eigenvalues
- `mbs.ComputeLinearizedMotion(...)`: computes the eigenvalues of the equations linearized about a steady motion, e.g. a
  vehicle at constant speed, also with constraints on velocity level, see {ref}`sec-solver-linearizedmotion`
- `mbs.ComputeSystemDegreeOfFreedom(...)` and the procedures of `exudyn.analysis` (state space and frequency response,
  modal tools, nonlinear dynamics, rotordynamics, ride comfort), see {ref}`sec-solver-analysis`

(fig-available-solvers)=
```{figure} /docs/figures/solversAvailableSolvers.*
:width: 650

Basic and advanced solvers in Exudyn ; advanced solvers build upon any basic solver to perform more sophisticated operations
```

There are advanced solvers, like in `exudyn.processing`:

- **Optimization**:
  - `GeneticOptimization(...)`: find optimum for given set of parameter ranges using genetic optimization; works in parallel
  - `Minimize(...)`: find optimum with `scipy.optimize.minimize(...)`

- `ParameterVariation(...)`: compute a series of simulations for given set(s) of parameters; works in parallel
- `ComputeSensitivities(...)`: compute sensitivities for certain parameters; works in parallel

The advanced methods are build upon the basic solvers and essentially run single simulations in the background, see the according examples.

The basic solvers need a `MainSystem`, usually denoted as `mbs`, to be solved. Furthermore, a couple of options are usually to be given, which are explained shortly:

- `simulationSettings`: This is a big structure, containing all solver options; note that only the according options for `staticSolver` or `timeIntegration` are used. Look at the detailed description of these options in {ref}`sec-simulationsettingsmain`. These settings influence the output rate and output quantity of the solution, solver reporting, accuracy, solver type, etc. Specifically, the `verboseMode` may be increased (2-4) to see the behavior of the solver and intermediate quantities.
- `solverType`: Only for `mbs.SolveDynamic(...)`: This is a simpler access to the solverType given in the internal structure of
  - `timeIntegration.generalizedAlpha` and
  - `simulationSettings.timeIntegration.solverType`.

The function `mbs.SolveDynamic(...)` sets the according variables internally. For available solver types, see the description of `exudyn.DynamicSolverType` in {ref}`sec-dynamicsolvertype`.

- `storeSolver`: if `True`, the solver is stored in `mbs.sys['staticSolver']` or `mbs.sys['dynamicSolver']` and also solver settings are stored in `mbs.sys['simulationSettings']`. After the solver has finished, `mbs.sys['staticSolver']` can be used to retrieve additional information on convergence, system matrices, etc. (see the solver structure).
- `showHints`: This shows a lot of possible solutions in case of no convergence
- `showCausingItems`: This shows a potential causing item if the linear solver failed; the item number is computed from the coordinate number that caused problems (e.g., a row that became zero during factorization); note that this item may not be the real cause in your problem

(sec-solver-overview)=
### Overview of the dynamic solvers

`mbs.SolveDynamic(..., solverType=exu.DynamicSolverType.<name>)` selects the solver. The orders are those of the
global error with a constant step size, for the ODE2 coordinates $\qv$ and velocities $\dot \qv$ and for the
accelerations and Lagrange multipliers $\tlambda$ of a constrained system; {ref}`sec-solver-convergence` shows them
measured.

| solver | kind | order $\qv$, $\dot \qv$ / $\tlambda$ | constraints | numerical damping | step size |
|---|---|---|---|---|---|
| `GeneralizedAlpha` | implicit, Newmark-type | 2 / 2 | index 3 | by `spectralRadius` | constant (reduced on failure) |
| `TrapezoidalIndex2` | implicit, Newmark-type | 2 / 2 | index 2, the positions drift | none | constant |
| `TrapezoidalGGL` | implicit Runge-Kutta | 2 / 2 | index 3 with GGL stabilization | none | constant or automatic |
| `LobattoIIIA4` | implicit Runge-Kutta | 4 / 2 | positions and velocities at the end of the step | none | constant or automatic |
| `LobattoIIIC4GGL` | implicit Runge-Kutta | 4 / 2 | positions and velocities at each stage (GGL) | L-stable | constant or automatic |
| `Radau3` | implicit Runge-Kutta | 3 / 2 | positions and velocities at the end of the step | L-stable | constant or automatic |
| `Radau5` | implicit Runge-Kutta | 5 / 3 | positions and velocities at the end, velocities at the middle stage | L-stable | constant or automatic |
| `ExplicitEuler`, `ExplicitMidpoint`, `RK33`, `RK44`, `RK67` | explicit Runge-Kutta | 1, 2, 3, 4, 6 | `CoordinateConstraint` to the ground and the constraint of Euler parameters only | none | constant |
| `ODE23`, `DOPRI5` | explicit, embedded | 3, 5 | as above | none | automatic |
| `VelocityVerlet` | explicit | 2 (1) | as above | none | constant |

`VelocityVerlet` has order 2 for conservative systems, and only order 1 if the forces depend on the velocities, as for
damping or the gyroscopic terms of rotating rigid bodies.

The implicit solvers need the Jacobian of the system and solve a nonlinear system per step; they take steps far
above the stability limit of the explicit solvers and handle constraints. The ODE1 coordinates are integrated by
the trapezoidal rule in the Newmark-type solvers and by the Runge-Kutta method itself in the implicit Runge-Kutta
solvers.

(sec-systemequations)=
## The system equations

(sec-systemequationsofmotion)=
### System equations of motion

The system equations of motion in Exudyn follow the notations of {ref}`sec-nomenclatureeom` and are represented as

$$
\begin{aligned}
  \Mm \ddot \qv + \frac{\partial \gv}{\partial \qv^\mathrm{T}} \tlambda_q +
                  \frac{\partial \gv}{\partial \dot \qv^\mathrm{T}} \tlambda_{\dot q}
                  & = &\fv_\SO(\qv, \dot \qv, \yv, t) \\
  \dot \yv + \frac{\partial \gv}{\partial \yv^\mathrm{T}} \tlambda & = &\fv_\FO(\qv, \dot \qv, \yv, t) \\
  \gv(\qv, \dot \qv, \yv, \tlambda, t) &= 0 \, .
\end{aligned}
$$ (eq-system-eom)

Here, we introduce different Lagrange multipliers $\tlambda_q$ and $\tlambda_{\dot q}$ which have equal sizes as $\tlambda$, while those $\lambda_i$ which belong to holonomic constraints, are included in $\tlambda_q$ and $\tlambda_i$ belonging to non-holonomic constraints, are included in $\tlambda_{\dot q}$, whereas other components in $\tlambda_q$ or $\tlambda_{\dot q}$ are zero.

It may help to know that for linear mechanical the term $\fv_\SO$ becomes

$$
  \fv^{lin}_\SO = \fv_a - \Km \qv - \Dm \dot \qv
$$
in which $\fv^a$ represents applied forces and stiffness matrix $\Km$ and damping matrix $\Dm$ become part of the system Jacobian for time integration.

The system assembles these equations from its items:

- **bodies and finite elements** add their mass matrices to $\Mm$ and their forces to $\fv_\SO$; ObjectGenericODE1 and
  ObjectGenericDAE add ODE1 equations to $\fv_\FO$;
- **connectors** add their forces to $\fv_\SO$, through the Jacobians of their markers; a connector with ODE1
  coordinates, such as ConnectorHydraulicActuatorSimple, adds its equations to $\fv_\FO$;
- **constraints** (joints) and the Euler parameter nodes add their algebraic equations to $\gv$; the reaction forces
  $\Cm_{\qv}\tp\tlambda$ and, for objects with ODE1 coordinates in their constraints such as ObjectGenericDAE,
  $\Cm_{\yv}\tp\tlambda$ follow from the Jacobian of $\gv$;
- **loads** act on $\fv_\SO$, a LoadCoordinate on a MarkerNodeODE1Coordinate on $\fv_\FO$.

The residuals and the mass matrix are assembled in parallel with `parallel.numberOfThreads` threads; the items with
Python user functions are computed serially after the others.

(sec-systemjacobian)=
### The system Jacobian

The implicit solvers and the static solver need the Jacobian of the equations {eq}`eq-system-eom` by all coordinates,

$$
  \Jm = \mr{\Jm_{\SO\SO}}{\Jm_{\SO\FO}}{\Jm_{\SO\AE}}
           {\Jm_{\FO\SO}}{\Jm_{\FO\FO}}{\Jm_{\FO\AE}}
           {\Jm_{\AE\SO}}{\Jm_{\AE\FO}}{\Jm_{\AE\AE}} ,
  \qquad
  \Jm_{\SO\SO} = a\,\frac{\partial \fv_\SO}{\partial \qv} + b\,\frac{\partial \fv_\SO}{\partial \dot\qv} ,
$$
with the factors $a$, $b$ of the integrator. $\Jm_{\SO\AE} = \Cm_{\qv}\tp$ (or $\Cm_{\dot\qv}\tp$ of a constraint at
velocity level), $\Jm_{\AE\SO}$ the derivative of $\gv$ by $\qv$ and $\dot\qv$, $\Jm_{\FO\AE} = -\Cm_{\yv}\tp$ and
$\Jm_{\AE\FO} = \Cm_{\yv}$.

**Each item provides its own local Jacobian**, by its local coordinates, and the system adds it at the coordinates of
the item:

- most bodies and finite elements compute it analytically or by automatic differentiation; ObjectKinematicTree by
  differences of its inverse dynamics, with the derivative of $\Mm(\qv)\ddot\qv$; ObjectGenericODE2,
  ObjectGenericODE1 and ObjectGenericDAE by their matrices, and by the jacobianUserFunction or the derivative of their
  symbolic user functions;
- **connectors** differentiate their force by the kinematics of their markers - by automatic differentiation, or by a
  numerical differentiation of the force by the marker positions, rotations and velocities, as the contacts and the
  rolling disc do -, chained with the Jacobians of the markers. The contacts with friction and the rolling disc also
  take the derivative of the marker velocities by the coordinates. Differentiating by the marker kinematics instead
  of the system coordinates leaves the system state untouched, so that connectors are computed in parallel;
- **constraints** differentiate their equations by the kinematics of their markers, see
  {ref}`sec-constraintjacobian`; the pressure equations of ConnectorHydraulicActuatorSimple have their Jacobian
  analytically;
- the other items are **differentiated numerically by the system**, by their own coordinates - the rotation
  coordinates of the Lie group nodes by the composition of the rotation -: ObjectFFRF, ObjectFFRFreducedOrder with a
  forceUserFunction, on Lie group nodes or with `numericalJacobian`, ObjectKinematicTree with a floating base or a
  forceUserFunction,
  ObjectALEANCFCable2D, ObjectUserBody, the connectors with Python user functions (ObjectConnectorUser and the
  spring-dampers with a user function), ConnectorReevingSystemSprings, the contacts on cables and curves, and
  connectors on markers that lack the derivatives the connector needs (MarkerSuperElementRigid, user markers,
  MarkerKinematicTreeRigid on a tree with a floating base).

**Parallel and serial**: with `parallel.numberOfThreads` > 1 and at least `parallel.multithreadedLowerLimitJacobians`
items, the analytic and automatic Jacobians of the ODE2 rows and of the constraints of the items without Python user
functions are computed in parallel; the numerical ones, those of items with Python user functions and the couplings
with ODE1 coordinates are computed serially. GeneralContact computes its own Jacobian in parallel.

**Options** of `newton.numericalDifferentiation` (see {ref}`sec-numericaldifferentiationsettings`):

- `doSystemWideDifferentiation`: the whole Jacobian by numerical differentiation of the system residual by every
  coordinate, serially. It includes all couplings, also those outside the coordinates of an item - a user function
  that reads a sensor, another item or the state of the system -, which the local Jacobians miss (a spring-damper
  whose user function reads the position of another body needs two instead of one Newton iteration per step without
  it); and it serves to check the local Jacobians;
- `jacobianConnectorDerivative`: the derivative of the marker Jacobians in the Jacobians of the connectors, on by
  default; without it, models with flexible bodies may need more Newton iterations;
- `relativeEpsilon` and `minimumCoordinateSize`: the step of the numerical differentiation.

**Loads** are in the Jacobian with `computeLoadsJacobian` of `timeIntegration` or `staticSolver`: 1 for the
derivatives by the coordinates, 2 also by the ODE2 velocities. A load is differentiated numerically by the coordinates
of its marker and by those declared with `mbs.systemData.AddODE2LoadDependencies` and `AddODE1LoadDependencies`, as
for a load whose user function reads other coordinates, e.g. a controller.

**Not in the Jacobian**: the derivative of $\Mm(\qv)\ddot\qv$ by $\qv$, also not in the system-wide numerical one,
except for `ObjectKinematicTree` (`jacobianMassMatrixDerivative`); it is zero for bodies with a constant mass matrix and
changes the Newton iterations, not the solution - three rigid bodies on Tait-Bryan angles spinning fast take 614
instead of 417 Newton iterations in 200 steps with full Newton (test model `symbolicMassMatrixDerivativeTest.py`). The
derivative
of the reaction forces $\Cm_{\qv}\tp\tlambda$ by $\qv$ and $\dot\qv$ is added with
`newton.numericalDifferentiation.constraintReactionDerivative = True`, by a numerical differentiation of the reaction
forces of each constraint by its own coordinates, serially; it is off by default, as it seldom saves iterations and
costs one evaluation of the constraint Jacobian per coordinate.

A **mechanism** - a pendulum, a linkage without springs - has no stiffness across its motion except that of the
reaction forces, so its static Jacobian is singular without this derivative, and also with it while the Lagrange
multipliers are 0. With `constraintReactionDerivative`, the static solver therefore starts the Newton iteration of a
load step with the multipliers of the end of the previous one (or of the initial state), not with 0: load steps with
`staticSolver.stabilizerODE2term`, whose mass-proportional term carries the first steps and vanishes at the full load,
reach the equilibrium of a mechanism. `computeAtStaticEquilibrium` of the linearization (below) sets this derivative
and starts with the multipliers that balance the forces of the initial state best, by least squares, so that a
mechanism that starts close to its equilibrium needs no load steps.

For rigid bodies on Euler parameters, the Jacobians of the connectors and joints contain the derivative along the
Euler parameters on which the unnormalized rotation matrix depends, as the predictor of a time step leaves the unit
sphere of the parameters.

The Python interface of the solvers gives the Jacobian and its parts, e.g. `ComputeJacobianODE2RHS`,
`ComputeJacobianODE1RHS` and `ComputeJacobianAE` of a solver (see {ref}`sec-mainsolverimplicitsecondorder`).

(sec-constraintjacobian)=
#### The Jacobian of a constraint

A constraint on two markers writes its equations $\gv$ as a function of the kinematics of the markers: the positions
$\pv_0$, $\pv_1$ and, for rigid markers, the rotation matrices $\Am_0$, $\Am_1$. Its Jacobian is the derivative of
$\gv$ by this kinematics, chained with the Jacobians of the markers,

$$
  \Cm_{\qv} = \sum_{k=0}^{1} \left( \frac{\partial \gv}{\partial \pv_k}\,\Jm_{pos,k}
    + \frac{\partial \gv}{\partial \ttheta_k}\,\Jm_{rot,k} \right) ,
$$
in which $\ttheta_k$ are the global rotation increments of marker $k$, $\delta\Am_k = \tilde{\ttheta}_k \Am_k$, and
$\Jm_{pos,k}$, $\Jm_{rot,k}$ the position and rotation Jacobians of the marker by the coordinates it acts on. The
reaction forces $\Cm_{\qv}\tp\tlambda$ are formed per marker as a force $(\partial\gv/\partial\pv_k)\tp\tlambda$ and a
torque $(\partial\gv/\partial\ttheta_k)\tp\tlambda$, which the marker projects as a load, without forming
$\Cm_{\qv}$. On Euler parameters, the derivative along the parameters is added to the rows of the equations.

**The 3D joints** `ObjectJointGeneric`, `ObjectJointRevoluteZ` and `ObjectJointPrismaticX` constrain components of the
relative frame of their joint frames J1 in J0, and their derivatives are analytic. With the axes
$\tv_{i0}$ of J0 (the columns of $\Am_0$), $\tv_{j1}$ of J1, and $\dv = \pv_1 - \pv_0$:

- a translation constrained in J0, $g = \tv_{i0}\tp \dv$: $\delta g = \tv_{i0}\tp(\delta\pv_1 - \delta\pv_0) +
  (\tv_{i0}\times\dv)\tp \delta\ttheta_0$; if all three translations are constrained, $\gv = \dv$ in global
  coordinates;
- a rotation, $g = \tv_{i0}\tp \tv_{j1}$, an entry of $\Am_0\tp\Am_1$: $\delta g = (\tv_{i0}\times\tv_{j1})\tp
  (\delta\ttheta_0 - \delta\ttheta_1)$;
- the alternative constraints of ObjectJointGeneric, $g = \tv_{a0}\tp(\tv_{b1}\times\tv_{c0}) - 1$:
  $\delta g = \left(\tv_{b1}\times(\tv_{c0}\times\tv_{a0})\right)\tp(\delta\ttheta_1 - \delta\ttheta_0)$.

The equations at velocity level, for the index 2 solvers, are the same rows times the velocities $\vv_k$ and the global
angular velocities $\tomega_k$ of the markers,

$$
  \dot g = \sum_{k=0}^{1} \left( \frac{\partial g}{\partial\pv_k}\,\vv_k + \frac{\partial g}{\partial\ttheta_k}\,\tomega_k \right) .
$$

**The other constraints** on the connector interface - `ObjectJointSpherical`, `ObjectConnectorDistance`,
`ObjectJointRevolute2D`, `ObjectJointPrismatic2D`, `ObjectConnectorCoordinate` - write their equations once, as a
template, and their derivatives come from automatic differentiation of it; `ObjectJointUser` takes them from its
`jacobianUserFunction`. `ObjectJointSliding2D`, `ObjectJointALEMoving2D`,
`ObjectJointRollingDisc`, `ObjectConnectorCoordinateVector` and `ObjectGenericDAE` compute their Jacobians themselves,
from the data of their markers. `mbs.ComputeItem(object, exu.ComputeItemType.ConstraintJacobian)` gives the Jacobian
of a constraint, and `exudyn.systemUtilities.NumericalJacobian` its numerical derivative to compare with.

(sec-constraintreactionforces)=
#### The reaction forces of a constraint

In {eq}`eq-system-eom` the constraints act on the coordinates with $-\Cm_{\qv}\tp\tlambda$ on the right-hand side, and per
marker $k$ with the force and the torque

$$
  \fv_k = -\left(\frac{\partial \gv}{\partial \pv_k}\right)\tp \tlambda , \quad
  \ttau_k = -\left(\frac{\partial \gv}{\partial \ttheta_k}\right)\tp \tlambda .
$$

The constraints write their equations as marker 1 minus marker 0, e.g. $\gv = \pv_1 - \pv_0$ of the spherical joint;
then $\partial\gv/\partial\pv_0 = -\Im$, and $\fv_0 = \tlambda$: the multipliers are the force on marker 0, and marker 1
gets $-\tlambda$. The reaction outputs of the constraints follow this: `Force` and `ForceLocal` are the force on marker 0,
global or in the joint frame $J0$. A constraint whose equations are not a difference of positions - the rotations of the
3D joints, which are scalar products of axes - gives the torque on marker 0, about its point and in $J0$, from the rows of
all its equations,

$$
  \LU{J0}{\ttau}_0 = -\Am_{J0}\tp \sum_i \left(\frac{\partial g_i}{\partial \ttheta_0}\right)\tp \lambda_i ,
$$

which is exact at any state and includes, for `ObjectJointHelicalZ`, the torque of its thread. The static solver solves
{eq}`eq-system-eom` with zero accelerations and gives the multipliers and reaction forces with the same meaning and
sign as the dynamic solvers; the explicit solvers compute none.
What each constraint gives is listed in [](#sec-constraint-reactionforces).

## General solver structure

The description of solvers in this section follows the nomenclature given in {ref}`sec-generalnotation`.
Both in the static as well as in the dynamic case, the solvers run in a loop to solve a nonlinear system of (differential and/or algebraic) equations over a given time or load interval. Explicit solvers only perform a factorization of the mass matrix, but the `Newton` loop, see {numref}`fig-solver-newton-iteration`, is replaced by an explicit computation of the time step according to a given Runge-Kutta tableau.

In case of an implicit time integration, {numref}`fig-solver-time-integration` shows the basic loops for the solution process. The inner loops are shown in {numref}`fig-solver-solve-steps` and {numref}`fig-solver-discontinuous-iteration`.
The static solver behaves very similar, while no velocities or accelerations need to be solved and time is replaced by load steps; its multipliers are those of {ref}`sec-constraintreactionforces`.

Settings for the solver substructures, like timer, output, iterations, etc., are described in Sections {ref}`sec-csolvertimer` -- {ref}`sec-solveroutputdata`.
The description of interfaces for solvers starts in {ref}`sec-mainsolverstatic`.

(fig-solver-time-integration)=
```{figure} /docs/figures/solverTimeIntegration.*
:width: 350

Basic solver flow chart for SolveSystem(). This flow chart is the same for static solver and for time integration.
```

(fig-solver-initialize-solver)=
```{figure} /docs/figures/solverInitializeSolver.*
:width: 400

Basic solver flow chart for function InitializeSolver().
```

(fig-solver-solve-steps)=
```{figure} /docs/figures/solverSolveSteps.*
:width: 550

Flow chart for SolveSteps(), which is the inner loop of the solver.
```

(fig-solver-discontinuous-iteration)=
```{figure} /docs/figures/solverDiscontinuousIteration.*
:width: 550

Solver flow chart for DiscontinuousIteration(), which is run for every solved step inside the static/dynamic solvers. If the DiscontinuousIteration() returns False, SolveSteps() will try to reduce the step size.
```

(fig-solver-newton-iteration)=
```{figure} /docs/figures/solverNewton.*
:height: 880

Solver flow chart for Newton(), which is run inside the DiscontinuousIteration(), for residualMode = 0; the steps are described in {ref}`sec-solver-newton-iteration`.
```

(sec-solver-newton-convergence)=
### Convergence of the Newton iteration

The Newton iteration of a step (`newton` of `staticSolver` or `timeIntegration`) has converged when one of these holds
for the residual $r_k$ of iteration $k$, the norm of {eq}`eq-generalizedalphares` (divided by the square root of the
number of equations with `weightTolerancePerCoordinate`):

- $r_k \leq$ `relativeTolerance` $\cdot\, r_0$, the residual reduced relative to the residual at the start of the step
  $r_0$ (with `adaptInitialResidual`, $r_0$ is raised to the residual of the first iteration if that is larger);
- $r_k \leq$ `absoluteTolerance`, for a step that starts close to the solution;
- the iteration **stagnates at the round-off level**: the Jacobian was computed in this iteration, the residual is
  reduced by no more than `stagnationContraction` (0.5) against the smallest residual before, in this and in the
  previous iteration, $r_k \geq 0.5 \min_{j<k} r_j$, and the largest Newton increment of the coordinates is below the resolution of the coordinates,

  $$
  \max_i |\Delta q_i| \leq c_{ro}\, \varepsilon \max_i |q_{ref,i} + q_i|
  $$

  with $c_{ro}$ = `roundOffFactor` (100), $\varepsilon$ the machine precision and the maximum over the ODE2 and ODE1
  coordinates. Then the correction cannot change the coordinates any more and the residual is the round-off of its
  evaluation: a contact of stiffness $10^6$ at positions of 0.5 m evaluates its force to about
  $10^6 \cdot 0.5 \varepsilon \approx 10^{-10}$, so that a body at rest on stiff contacts does not reach `absoluteTolerance` $=10^{-10}$
  and its steps would be reduced to the minimum; a fine mesh of stiff beams has a round-off level of its elastic
  forces of $10^{-7}$ and more, which the iteration reaches after one or two iterations. The increments of such a
  residual are the round-off mapped through the inverse of the Jacobian, larger in the soft directions: some ten times
  $\varepsilon$ of the coordinates, hence the factor 100. The implicit Runge-Kutta solvers apply the same criterion,
  with the factorization they keep over the step, to the changes of their stage coordinates, $h^2$ times the increments
  of the stage accelerations. With a small step size the increment is small as well, but then the
  update of the accelerations still reduces the residual, so the iteration does not stagnate. With
  `automaticStepSize` such an iteration is also accepted when the changes of the ODE2 positions and velocities are below
  a tenth of the tolerances of the step size control, as the round-off of stiff forces moves the coordinates of a small
  mass by more than the round-off of the coordinates. Each such step is
  counted as the event `newtonRoundOff` of `exudyn.diagnostics.solver`, see {ref}`sec-solver-diagnostics`;
  `roundOffFactor = 0` switches the criterion off.

With `active = False` the step is taken as linear and accepted after one iteration. With `residualMode = 1` the
measure $r_k$ is the norm of the Newton increment of the ODE2 and ODE1 coordinates instead of the residual, for systems
whose residual is zero, as in a kinematic analysis; the relative tolerance then refers to $r_0 = 2\,$`relativeTolerance`
and the round-off criterion is not applied.

(sec-solver-newton-iteration)=
### The Newton iteration of a step

{numref}`fig-solver-newton-iteration` shows the iteration as a chart; it runs for the static
solver and for the implicit time integration, with the settings `newton` of `staticSolver` or `timeIntegration`:

1. **Start.** The coordinates of the step are predicted from the start of the step (the accelerations of the start of
   the step for the dynamic solvers), the Lagrange multipliers are set to 0 - in the static solver with
   `constraintReactionDerivative` they keep the values of the start of the step, see below -, and the residual $r_0$
   is computed. If
   $r_0 \leq$ `absoluteTolerance`, it is set to $2\,$`absoluteTolerance`, so that at least one iteration is made.
2. **Jacobian.** If one is requested (see below), the Jacobian is computed and factorized. A singular Jacobian stops
   the iteration: with `adaptiveStep` the step is reduced, otherwise the solver stops with an error that names the
   equation. The static solver and the implicit time integrators, with every linear solver, scale the rows of the
   algebraic equations and the columns of the Lagrange multipliers by $s = 2^{\lfloor \log_2 \max_i |J_{ii}| \rfloor}$,
   the power of 2 next below the largest diagonal entry of the ODE2 rows - the stiffness, in the time integration
   about $\mathbf{M} + \beta h^2 \mathbf{K}$ -, on top of the scaling of the time integrators by the step size; it is
   undone exactly in the solve of 3., and the Jacobian of the solver object contains these factors. The linear solvers
   order and pivot by magnitude, and would otherwise fulfill constraints with entries of 1 next to a stiffness of
   $10^{10}$ only to the round-off of the stiffness rows, $10^{-5}$ of the displacements of a clamped solid.
   `linearSolver.scaleConstraints = False` switches the scaling off; it is not applied with a system Jacobian user
   function. A Jacobian that is singular with the scaling - redundant constraints give exactly zero pivots there, while
   the unscaled factorization may still pass on the round-off of the stiffness rows - is computed again without it,
   and the run continues without the scaling.
3. **Update.** The Newton increment is solved with the factorized Jacobian, the coordinates are updated and the residual
   $r_k$ is computed. With `adaptInitialResidual`, the residual of the first iteration replaces $r_0$ if it is larger:
   a step that starts at a residual close to zero, as at rest, then reaches the relative tolerance.
4. **Convergence**, as in {ref}`sec-solver-newton-convergence`. After a restart (6.), one more iteration is made when the
   first iteration after it converges.
5. **Divergence.** If $\|\qv\|^2$ or $\|\dot \qv\|^2$ reaches `maximumSolutionNorm`, or $\qv$, $\dot \qv$ or the
   Lagrange multipliers are not a number, the iteration stops with full Newton, and is restarted with the modified
   Newton method.
6. **Modified Newton.** With `useModifiedNewton` (the default of `timeIntegration`, not of `staticSolver`), the
   Jacobian is kept over the iterations and over the steps; it is computed
   - in the first iteration of a solve, and of every step with `modifiedNewtonJacUpdatePerStep`;
   - when the user sets `mbs.solverSignalJacobianUpdate`, and after a switch of a state in the discontinuous iteration
     with `discontinuous.updateJacobianAfterSwitch`;
   - in every iteration after `maxModifiedNewtonIterations` (8) iterations of the step;
   - when the contraction $r_k / r_{k-1}$ exceeds `modifiedNewtonContractivity` (0.5) from the third iteration on,
     or the solution diverged (5.). If the contraction exceeds 2 or the solution diverged, the step is also
     **restarted**: the coordinates, velocities and accelerations of the start of the step, the Lagrange multipliers
     as in 1. and the residual $r_0$. When this happens again after a restart, the rest of the step uses full Newton.

   After `maxModifiedNewtonIterations` + `maxModifiedNewtonRestartIterations` (8 + 7) iterations, or
   `maxModifiedNewtonIterations` with `modifiedNewtonJacUpdatePerStep`, the step continues with full Newton, a
   Jacobian in every iteration; each switch is counted in `rejectedModifiedNewtonSteps` of the solver iteration data,
   {ref}`sec-solveriterationdata`.
   A step size changed by the solver does not request a Jacobian; the contraction does when the Jacobian no longer
   fits.

   With `modifiedNewtonInLocalFrame` (True by default), the kept Jacobian $\Jm_0$ of modified Newton is turned with
   the structure; it acts only where modified Newton is used (`useModifiedNewton`, True for `timeIntegration` and
   False for `staticSolver` by default) and has no effect with full Newton; `modifiedNewtonInLocalFrame = False`
   keeps the Jacobian in the global frame. Each node gives a transformation $\Tm$ of its coordinates, the rotation of its
   position and of its slopes, the left multiplication $\Lm(\pv)$ of its Euler parameters or $\Gm_{local}^{-1}$ of its
   Tait-Bryan angles, and a joint whose equations form a vector in the global frame the rotation of its markers on
   moving bodies (their average for two); the table below lists the items. With $\Tm$ at the start of the step and $\Tm_0$ at the last Jacobian update, the increment is
   $$
   \Delta \qv = \Delta\Rm\, \Jm_0^{-1} \Delta\Rm\tp \rv , \quad \Delta\Rm = \Tm \Tm_0^{-1} ,
   $$
   exact for a rigid rotation of the whole system, so that the Jacobian is computed only for the deformation and
   the change of the forces. The implicit Runge-Kutta solvers use it as well, see {ref}`sec-solver-irk-newton`.
   A smaller `maxModifiedNewtonIterations`, such as 6, may lower the number of iterations at the cost of a few more
   Jacobians, which pays where the iterations are costly. The models of `modifiedNewtonInLocalFrameTest.py` (run
   directly), 1000 steps of 1 ms, `maxModifiedNewtonIterations` = 6, iterations / Jacobians / computation time on a
   desktop PC:

   | model | full Newton | modified Newton | local frame |
   |---|---|---|---|
   | chain of 40 rigid bodies with springs, spinning | 2000 / 2000 / 0.44 s | 5514 / 27 / 0.15 s | 5177 / 8 / 0.15 s |
   | robot, 7 links with revolute joints, 2 rev/s, gravity | 2992 / 2992 / 0.13 s | 6745 / 250 / 0.048 s | 5806 / 41 / 0.039 s |
   | ANCF cable, 64 elements, hinged, spinning, gravity | 2011 / 2011 / 1.71 s | 6242 / 311 / 0.47 s | 6009 / 2 / 0.23 s |
   | ANCF cable, 64 elements, clamped, large deformation | 2633 / 2633 / 2.24 s | 7226 / 867 / 0.96 s | 6441 / 535 / 0.68 s |
   | bar of 32 Hex8 elements (`ObjectSolidFEM`, 243 unknowns), free, 50 rad/s | 2000 / 2000 / 1.81 s | 7811 / 816 / 1.31 s | 3997 / 1 / 0.40 s |

   The time is saved where the Jacobian is expensive: in the small chain the residuals dominate. A reduced flexible
   body (`ObjectFFRFreducedOrder`) turning with its reference node needs a single Jacobian, as its flexible
   coordinates are in the body frame. Where the kept Jacobian fits anyway, the transformation costs a little per
   iteration (about 20 percent for 1000 bodies at one iteration per step).

   **The items it acts on**:

   | item | what turns with the local frame |
   |---|---|
   | `NodeRigidBodyEP`, `NodeRigidBody2D` (rigid bodies, `ObjectBeamGeometricallyExact2D`) | position and rotation coordinates |
   | `NodeRigidBodyRxyz` | position and angles; none near the singular angle, abs(cos theta_1) < 0.05 |
   | `NodeRigidBodyRotVecLG` (rigid bodies, `ObjectBeamGeometricallyExact`) | position; the rotation increments are in the body frame already |
   | `NodePoint2DSlope1`, `NodePointSlope1`, `NodePointSlope23`, `NodePointSlope12` (`ObjectANCFCable2D`, `ObjectANCFCable`, `ObjectANCFBeam`, `ObjectANCFThinPlate`) | position and slopes; `NodePointSlope1` none for a slope turned by more than about 154 degrees |
   | `NodePoint` of `ObjectSolidFEM` | the rotation of the elements at the node (the polar factor of their deformation gradients); a node of several meshes that of the first; none with `linearKinematics`, whose Jacobian does not turn |
   | `ObjectFFRFreducedOrder` | its reference node; the modal coordinates are in the body frame and need nothing |
   | other nodes: point nodes of mass points (except on a curve joint, below) and of `ObjectSolidTetrahedron`, `NodeGenericODE2`, ODE1 and data nodes | none |
   | a node with a coordinate held by `CoordinateConstraint` (or another constraint on a `MarkerNodeCoordinate`) | none for the block of that coordinate |
   | the nodes of the bodies of `ObjectJointRollingDisc`, `ObjectConnectorRollingDiscPenalty`, `ObjectContactConvexRoll` and `ObjectJournalBearing` | none; a joint on such a body takes the rotation of its other marker |
   | `ObjectJointRevoluteZ`, `ObjectJointSpherical` and `ObjectJointGeneric` with all translations constrained, `ObjectJointRevolute2D` | the position equations and their multipliers, by the rotation of the markers on moving bodies; on an `ObjectSolidFEM` a node marker that of its node, a superelement marker the mean of its nodes |
   | `ObjectJointCurve`, `ObjectJointCurve2D` | the position equations and their multipliers: on a body with a frame as the joints above; on a mass point the frame of the curve at the joint point (in 2D the rotation of the tangent), which the point node takes as well |
   | other joints and constraints (`ObjectJointPrismaticX`, distance and coordinate constraints) | nothing needed: scalar equations, or written in the frame of a marker |
   | `SpringDamper`; `RigidBodySpringDamper`, `TorsionalSpringDamper` between bodies | turn by their own geometry |
   | `CartesianSpringDamper` with a stiffness per global axis, `RigidBodySpringDamper` to the ground, `CoordinateSpringDamper` on a global coordinate, contact | their part of the Jacobian is fixed in space and does not turn |

   A constraint on single coordinates does not turn with the node, so the block of such a coordinate keeps the
   fixed frame. A rolling disc and a journal act in a frame fixed in space (the plane, the bearing) against which their
   body spins: in the frame of the body their Jacobian would turn by the angle of the spin, so their bodies keep the
   fixed frame - the journal bearing of `journalBearingTemperatureTest.py` needs 5 Jacobians in 40400 steps, in the
   frame of the journal it would need one per step. A joint between two moving bodies takes the average of the
   rotations of its markers, of the two averages half a turn apart the one nearer to the kept Jacobian, so that its
   frame does not jump where the joint passes half a turn. A mass point on a curve turns with the frame of the curve
   at the joint point, so that the point, the tangent and the joint force keep their coupling in the kept Jacobian
   while the point runs along the bent curve; its mass matrix is the same in every frame (a point sliding down a helix,
   `jointCurveTest.py`: 7 Jacobians in 2000 steps, 1723 in the fixed frame). A part of the Jacobian fixed in space still fits the kept Jacobian while it is small against the mass
   term, of the order $m/h^2$; where it is comparable, the local frame needs about
   as many Jacobians as modified Newton (a rotor of 10 kg on bearings of 1e7 and 2e7 N/m at 5 ms steps: 199 against
   164). Without a mass term, the static solver (`staticSolver.newton.modifiedNewtonInLocalFrame` together with
   `staticSolver.newton.useModifiedNewton`) gains where a
   structure turns more than it deforms, such as a beam on a soft hinge; a slender beam bent over the load steps needs
   a Jacobian in most iterations in either frame, as the change of its geometry acts on its axial stiffness, which is
   large against its bending stiffness. 1000 steps of 1 ms, iterations / Jacobians / computation time; the rows of
   the beam of `ObjectBeamGeometricallyExact`, the rigid rotor and the static beam are models of
   `modifiedNewtonInLocalFrameTest.py` (`maxModifiedNewtonIterations` = 6), the others take the default of 8:

   | model | full Newton | modified Newton | local frame |
   |---|---|---|---|
   | rotor blade, 16 `ObjectBeamGeometricallyExact` on a free hub, 2 rev/s, gravity | 2138 / 2138 / 0.44 s | 6839 / 452 / 0.41 s | 5582 / 3 / 0.29 s |
   | rotor blade, 16 `ObjectANCFBeam` | 2000 / 2000 / 1.39 s | 7815 / 504 / 0.95 s | 5642 / 1 / 0.47 s |
   | rotor blade, 8 x 2 `ObjectANCFThinPlate` | 2405 / 2405 / 6.2 s | 7987 / 258 / 4.3 s | 7029 / 60 / 3.3 s |
   | rigid rotor, 50 rad/s, two `CartesianSpringDamper` of 1e5, 2e5, 1e6 N/m | 2000 / 2000 / 0.015 s | 6918 / 337 / 0.010 s | 3848 / 1 / 0.006 s |
   | beam on a hinge with a rotational spring, static, 50 load steps | 177 / 177 / 0.006 s | 391 / 52 / 0.003 s | 339 / 30 / 0.002 s |

7. **Failure.** After `maxIterations` (25, including those after restarts), or when the iteration was stopped, the
   step has failed: with `adaptiveStep` the solver repeats it with a smaller step size, down to `minimumStepSize`,
   otherwise it stops.

Full Newton (`useModifiedNewton = False`) computes the Jacobian in every iteration and needs fewer iterations; the
modified method saves the factorizations, which are the main cost of large systems. The counts of a run,
`newtonStepsCount` and `newtonJacobiCount`, are in the same data, e.g. `mbs.sys['dynamicSolver'].it` after
`mbs.SolveDynamic`, and in the last line of the solver output.

(sec-solver-output)=
### Output of the solution and the sensors

The dynamic solvers write the solution file and the sensors at the multiples of their write periods,
`solution.file.writePeriod` and `solution.sensors.writePeriod`, and at the end time, independently of the step
size. A write time that falls within a step $[t_0, t_0 + h]$ takes the state interpolated between the start and
the end of the step, with $\tau = (t - t_0)/h$:

- the ODE2 coordinates by the cubic Hermite polynomial of the coordinates and velocities at both ends,
  
  $$
  \qv(\tau) = (2\tau^3 - 3\tau^2 + 1)\, \qv_0 + (\tau^3 - 2\tau^2 + \tau)\, h \dot \qv_0
            + (-2\tau^3 + 3\tau^2)\, \qv_1 + (\tau^3 - \tau^2)\, h \dot \qv_1 ,
  $$
  
  and the velocities by its derivative; the interpolation is of order 4 in the coordinates, so it does not reduce the
  accuracy of the methods of order up to 4;
- in the solvers below, by their own interpolation: `DOPRI5` by its dense output of order 4 [Shampine1986]; `RK67`, `Radau3`, `Radau5`, `LobattoIIIA4`
  and `LobattoIIIC4GGL` by the quintic Hermite polynomial of the coordinates, velocities and accelerations at both ends, with the velocities and accelerations by
  its derivatives, and in the collocation solvers `Radau3`, `Radau5` and `LobattoIIIA4` the ODE1 coordinates by the collocation polynomial. The interpolated
  output then has the order of the method, also for `Radau5`, where the collocation polynomial would only reach order 4; a measurement of this is in
  `python/TestModels/solvers/outputInterpolationOrderTest.py`;
- else the accelerations, the ODE1 coordinates and their derivatives; and in all solvers the algebraic coordinates linearly;
- the rotation of Lie group nodes (rotation vectors updated by composition, whose angular velocities are not the derivatives of their
  coordinates) as $\Rot_0 \exp(\tilde{\tpsi})$, with $\tpsi$ the cubic Hermite polynomial of the rotation relative to the start of the step,
  by the angular velocities at both ends; their displacements as all other ODE2 coordinates;
- the data coordinates (contact states, friction, plasticity) as at the end of the step.

The sensors and the solution file are evaluated in the interpolated state, so a sensor of a position, a force or an
output variable of an item gives its value at the write time. After writing, the state of the end of the step is
restored; the interpolation does not change the solution.

A write period that is a multiple of the step gives the steps as rows, as without interpolation. A period smaller
than the step gives a row per period rather than per step, and with automatic step size (ODE23, DOPRI5, the implicit
Runge-Kutta solvers) the rows are at the multiples of the period, not at the varying steps. A period of 0 writes every
step. The static solver writes at its load steps, without interpolation. The solvers of `exudyn.symbolics` follow the
same rule, see {ref}`sec-symbolicsolvers`.

{numref}`fig-solveroutputinterpolation` shows the interpolated output of a double pendulum in a regular motion of two
frequencies, computed by the example `python/Examples/solverOutputInterpolation.py`: the sensors are written every
0.005 s, `LobattoIIIA4` takes steps of 0.08 s (the markers) and follows the reference also between them, while
`GeneralizedAlpha` deviates visibly at a step of 0.02 s and needs about 0.01 s for the error of `LobattoIIIA4`.

The interpolation is exact for the solution of the method, but between the steps that solution can be less accurate
than at the steps. `LobattoIIIA4` is superconvergent at its steps; where joints constrain the bodies its inner stages
are less accurate, and the output between the steps carries their error: in the example the error of the angular
velocity is 0.2 rad/s between the steps and 0.08 rad/s at them, and the joints are violated by about 2 mm between the
steps while they are met at the steps. Without constraints (a flexible body, an elastic pendulum) the error between the
steps is that at the steps; `Radau5` has 1.0 to 1.2 times the error at the steps also with joints. Where the output
between the steps of a constrained model matters,

- compare with a run at half the step size: the error between the steps of `LobattoIIIA4` falls by about ten
  (0.019 rad/s at 0.04 s in the example, which prints the errors at and between the steps of each run), or
- take `Radau5`, at about twice the cost per step (0.015 rad/s at 0.04 s).

(fig-solveroutputinterpolation)=
```{figure} /docs/figures/solverOutputInterpolation.*
:width: 700

Double pendulum, x-position of the tip and angular velocity of the second link, sensors written every 0.005 s; right:
zoom into the end of the run. `LobattoIIIA4` at h = 0.08 s, interpolated between its steps (markers);
`GeneralizedAlpha` at h = 0.02 s and 0.01 s; reference `LobattoIIIA4` at h = 0.001 s.
```

(sec-solver-storeinternal)=
#### The solution in memory

With `solution.storeInternal = True` the rows of the solution file - the time and the coordinates of `solution.file.export`
at the times of `solution.file.writePeriod` - are kept in memory as well, or instead of the file with
`solution.file.write = False`. `mbs.GetSolutionData()` returns them in the form of `LoadSolutionFile`, and `mbs.SolutionViewer()`
shows them without a file:

```python
simulationSettings.solution.storeInternal = True
simulationSettings.solution.file.write = False   #no file
mbs.SolveDynamic(simulationSettings)
solution = mbs.GetSolutionData()   #'data', 'columnsExported', 'nColumns', 'nRows', 'source'
mbs.SolutionViewer()               #from memory
```

- A solver that writes the solution, to the file or into the memory, clears the rows in memory when it starts, unless
  `solution.file.append` is set; a run that continues from a restart file drops the rows from the restart on. The static
  solver stores its load steps. `mbs.ResetSolutionData()` frees the memory, `mbs.Reset()` too.
- `solution.internalSizeLimit` (50 MB; 0: no limit) bounds the memory: at the limit the rows stored are kept, further
  ones are not stored, and a warning is printed once. A model of 1000 coordinates with velocities and accelerations
  keeps about 2000 rows in 50 MB.
- `GetSolutionData(source)`: `'internal'` the rows in memory, `'file'` the solution file of the last simulation, and
  `'auto'` (the default) the rows in memory unless they stopped at the limit, then the file, then the rows up to the
  limit, with a warning.
- Rows of different sizes, from appended runs with other export settings, come as a list of rows in `'data'` with a
  list of their sizes in `'columnsExported'`; `SetSolutionState` and the SolutionViewer read both forms.

The sensors keep their values in memory in the same way with their own `storeInternal`, read by
`mbs.GetSensorStoredData`.

(sec-solver-diagnostics)=
### Diagnostics: what happened in a run

Some events do not stop a simulation but explain its result: a local iteration of an item that did not converge, an
item outside its valid range, a fallback of the linear solver, the use of a deprecated name, a warning.
`exudyn.diagnostics` counts them, by category and event name, from the import of exudyn on:

| category | what it counts | default |
|---|---|---|
| `localIterations` | iterations that an item runs inside its own evaluation and that did not converge - the contact point on the hull of `ObjectContactConvexRoll` (`maximumIterations`), the closest point of the curve of `ObjectContactSphereCurve` (`closestPoint`), the closest points of the two curves of `ObjectContactCurveCurve` (`closestPoints`); the solver continues, the force of the item is wrong in that evaluation | count only |
| `itemWarnings` | an item outside its valid range: a sliding joint before the start or beyond the end of its chain (`startOfChain`, `endOfChain`), more contact regions of `ObjectContactCurveCircles` than `maximumContactRegions` (`tooManyContactRegions`), a curve parameter of `ObjectJointCurve` that passed more than one segment in a step (`segmentJump`) | printed once per event name |
| `solver` | `initialConstraintsViolations`, the time integrations that start from inconsistent initial conditions ({ref}`sec-solver-initialconstraints`), and `pardisoFallback`, a matrix that PARDISO failed to solve | printed once per event name |
| `deprecation` | the uses of deprecated names as `source.name`, also when the warning is not shown | count only |
| `warnings` | the warnings of the C++ core and of the Python library without a category of their own, by their class `<area>.<name>`, e.g. `solver.minimumStepSize`, `system.deleteNodeUsed`; a warning from Python by `exu.diagnostics.Warn(event, message)` | printed, the first 10 per event name |

Each category has the same fields:

- `counts`: a dict of the event name to its count, always kept;
- `reportLevel`: 0 counts only, 1 also stores a record per event, 2 also prints the first `maxPrintedEvents` events of
  each name, one line each, after the step in which they happened;
- `maxReportedRecords` (100000, for `warnings` 1000) and `maxPrintedEvents` (10, for `itemWarnings` and `solver` 1); `droppedRecords`
  counts the events beyond `maxReportedRecords`;
- `GetRecords()`: a list of dicts with `event`, `item` (the type of the item, the source of a deprecated name, or the
  place `file:line` of a warning in the script),
  `itemNumber`, `systemNumber` and `time` of the step that was solved (-1 and nan before the first step and outside a
  solver), the values of the category (`iterations` and `residual` for `localIterations`, `value` for
  `itemWarnings`) and the `message`;
- `Reset()` clears the counts and records; the settings stay.

`exu.diagnostics.Summary()` gives the non-zero counts of all categories as a dict, `Summary(asText=True)` as text,
`HasEvents()` whether there is any, and `Reset()` clears all. With `verboseMode` >= 1, a solver prints the summary at
its end when the run added an event. An item evaluated by a worker thread counts and stores its event at once; its
line is printed by the main thread after the step.

A warning is printed at once, as `Python WARNING [file '...', line n]: message`, with the line of the script
that caused it - for a warning of a function of the Python library, the line of the script that called the library;
the tenth warning of a class says, with the name of the class, that further ones are only counted. `exudyn.config.suppressWarnings = True` stops
the printing of all categories and of the deprecation warnings; they are still counted and stored.

```python
exu.diagnostics.Reset()
exu.diagnostics.localIterations.reportLevel = 1 #store the records
mbs.SolveDynamic(simulationSettings)
if exu.diagnostics.HasEvents():
    print(exu.diagnostics.Summary(asText=True))
    for record in exu.diagnostics.localIterations.GetRecords()[:5]:
        print(record['item'], record['itemNumber'], record['time'], record['iterations'], record['residual'])
```

**Solver statistics.** `exu.diagnostics.solverStatistics` is a category of the same kind that holds statistics, not
events: the counts of the static and dynamic solvers, summed over every solve since the import or the last `Reset()`:
`solves`, `steps` (accomplished), `rejectedSteps` (repeated with a smaller step size, by `adaptiveStep` or the
automatic step size), `newtonIterations`, `jacobians` (computed and factorized) and `discontinuousIterations`; the
explicit solvers count no Newton iterations and Jacobians. They are always counted, without records and without printing, and are
not part of `Summary()` and `HasEvents()`; `exu.diagnostics.Reset()` clears them. The iteration data of a solver,
`solver.it` ({ref}`sec-solveriterationdata`), holds the counts of its last run only.

```python
exu.diagnostics.Reset()
mbs.SolveDynamic(simulationSettings)
mbs.SolveStatic(simulationSettings)
counts = exu.diagnostics.solverStatistics.counts #e.g. {'solves': 2, 'steps': 1010, 'jacobians': 54, ...}
print(counts['newtonIterations'], '/', counts['jacobians'])
```

(sec-explicitsolver)=
## Explicit solvers

Explicit solvers are in general only applicable for systems without constraints (i.e., no joints!). However, they accept simple `CoordinateConstraint`, e.g., fixing coordinates to the ground, and the constraint of the Euler parameters of `NodeRigidBodyEP`, see {ref}`sec-explicitsolver-eulerparameters`.
Nevertheless, for constraint-free systems, e.g., with penalty constraints, can be solved for very high order and with great efficiency.
A list of explicit solvers is available, see {ref}`sec-dynamicsolvertype`, for an overview of all implicit and explicit solvers.

The solution vector $\txi$ (denoted as $y$ in the literature [Hairer1987]), which is defined as

$$
  \txi = [\qv\tp \;\; \dot \qv\tp \;\; \yv\tp ]\tp
$$
and which includes {ref}`ODE2 <ODE2>` coordinates and velocities and {ref}`ODE1 <ODE1>` coordinates. All coordinates are computed without reference values.

The {ref}`ODE1 <ODE1>` and {ref}`ODE2 <ODE2>` equations of {eq}`eq-systemeom`, with $\tlambda=0$, are written in explicit form and converted to first order equations,

$$
\begin{aligned}
  \dot \qv &= \vel \\
  \dot \vel & = &\Mm^{-1} \fv_\SO(\qv, \vel, t) \\
  \dot \yv & = &\fv_\FO(\yv, t) \\
\end{aligned}
$$ (eq-systemeom)

The system first order differential equations for explicit solvers thus read

$$
  \dot \txi = \fv_e (\txi, t)
$$

The solver factorizes the system mass matrix $\Mm$ - once, if it is constant -, or, with
`timeIntegration.explicit.computeMassMatrixInversePerBody = True`, adds the inverses of the mass matrices of the bodies,
which is $\Mm^{-1}$ only if no two bodies share a node: bodies sharing an {ref}`ODE2 <ODE2>` coordinate - two mass
points on one node, a mass point at the node of a beam, the single elements of a finite element mesh or several mesh
objects on its nodes - are refused when the solver starts, naming the coordinate, its node and the two objects. A shared
coordinate that an active `CoordinateConstraint` to the ground fixes or prescribes, eliminated as in
*Constraints with explicit solvers* below, is allowed, as the solver sets its value, velocity and acceleration itself. A mesh
of solid elements is one `ObjectSolidFEM` with `lumpedMass = True` for it, see {ref}`sec-theory-solids-mixedmesh`.

(sec-rungekuttamethod)=
### Explicit Runge-Kutta method

Explicit time integration methods seek the solution $\txi_{t+h}$ at time $t+h$ for given initial value $\txi_{t}$ (at the beginning of one step $t$ or at the beginning of the simulation, $t=0$),

$$
  \txi_{t+h} = \txi_{t} + \Delta \txi\, .
$$
For any given Runge-Kutta method, the integration of one step with step size $h$ is performed by an approximation

$$
  \Delta \txi = \int _{t}^{t+h}\fv_e(\tau ,\txi(\tau ))d\tau \approx h\left[b_{1} \fv_e(t,\txi(t))+b_{2} \fv_e(t+c_{2} h,\txi(t+c_{2} h))+ \ldots +b_{s} \fv_e(t+\txi_{s} h,u(t+\txi_{s} h))\right]
$$ (s-stage-quadrature)

in which $t + c_{i}h$ is the time for stage $i$ and $b_i$ the according weight given in the integration formula.
Stages are within one step (therefor called one-step-methods), where $c_i=0$ represents the beginning of the step and $c_i=1$ the end.
Note that $c_{1}= 0$ for explicit integration formulas.

The unknown solution vectors $\txi$ at the stages are abbreviated by

$$
  \gv_{i} \approx \txi(t+c_{i} h)
$$
and computed by explicit integration (quadrature) formulas of lower order ($g_i$ not to be mixed up with algebraic equations!),

$$
  \begin{array}{l}
  {\gv_{1} =\txi_t} \\
  {\gv_{2} =\txi_t+ha_{21} \fv_e(t,\gv_{1} )} \\
  {\gv_{3} =\txi_t+h\left[a_{31} \fv_e(t,\gv_{1} )+a_{32} \fv_e(t+c_{2} h,\gv_{2} )\right]} \\
  {{\rm \; \; \; \; \; \; }\vdots } \\
  {\gv_{s} =\txi_t+h\left[a_{s1} \fv_e(t,\gv_{1} )+a_{s2} \fv_e(t+c_{2} h,\gv_{2} )+ \ldots +a_{s,s-1} \fv_e(t+c_{s-1} h,\gv_{s-1} )\right]} \end{array}
$$ (eq-expl-rk-stages)

After all vectors $\gv_i$ have been consecutively evaluated, the step is updated by {eq}`s-stage-quadrature`.

For exemplary tableaus of explicit and implicit Runge-Kutta methods, see the references of the
method in `exudyn.utilities` and the standard literature on Runge-Kutta schemes.

### Automatic step size control

Advanced solvers, such as `ODE23` and `DOPRI5`, include automatic step size control (activated with
`timeIntegration.automaticStepSize = True` in simulationSettings).

We estimate the error of a time step with current step size $h$ by
using an embedded Runge-Kutta formula, which includes two approximations {eq}`s-stage-quadrature` of order $p$ and $\hat p = p-1$, which is obtained by using two different integration formulas with common coefficients $c_i$, but two sets of weights $b_i$ and $\hat b_i$, leading to two approximations $\txi$ and $\hat \txi$. These so-called embedded Runge-Kutta formulas are widely used, for details see Hairer et al. [Hairer1987].

The according apporximations $\txi$ and $\hat \txi$ are used to estimate an error

$$
  e_j=|\xi_j- \hat \xi_j|
$$
for every component $j$ of the solution vector $\txi$.
A scaling is used for every component of the solution vector, evaluating at the beginning ($0$) and end ($1$) of the time step:

$$
  s_j = a_{tol} + r_{tol} \cdot \mathrm{max}(|\xi_{0j}|, |\xi_{1j}|)
$$
Then the relative, scaled, scalar error for the step, which needs to fulfill $err \le 1$, is computed as

$$
  err = \sqrt{\frac 1 n \sum_{j=1}^n \left( \frac{\xi_{1j} - \hat \xi_{1j}}{s_j} \right)^2}
$$
A step with $err \le 1$ is accepted, otherwise it is repeated at once with a smaller step size. The step sizes come
from the PI controller of Gustafsson, which also serves the implicit Runge-Kutta solvers: after an accepted step, the
next one reads

$$
  h_{new} = \mathrm{min}\left(h_{max}, h \cdot f_{maxInc}, \mathrm{max}\left(h_{min}, f_{sfty} \cdot h \cdot
  \left(\frac{1}{err} \right)^{0.7/(q+1)} err_{prev}^{0.4/(q+1)} \right) \right)
$$
with $err_{prev}$ the error of the previous accepted step. The first accepted step and a rejected step use the
elementary rule $f_{sfty} \cdot h_{opt}$ with

$$
  h_{opt} = h \cdot \left(\frac{1}{err} \right)^{(1/(q+1))} ,
$$
and after a rejection the step size does not grow. The maximum step size is $h_{max} = \frac{t_{end} - t_{start}}{n_{steps}}$,
the minimum step size $h_{min}$ is given in the `timeIntegration` `simulationSettings`; a step at $h_{min}$ is accepted
with a warning. The factor $f_{maxInc}$ (`timeIntegration.stepSizeMaxIncrease`) limits the increase of the current
step size $h$, the factor $f_{sfty}$ (`timeIntegration.stepSizeSafety`) is a safety factor for limiting the chosen step
size relative to the optimal one in order to avoid frequent step rejections; $a_{tol}$ and $r_{tol}$ are
`timeIntegration.absoluteTolerance` and `relativeTolerance`, and $h_{min}$ is `timeIntegration.minimumStepSize`.

A step can also fail outside of the error control: the post-Newton step of contact or friction does not converge, or
the Newton iteration of an implicit solver fails. The step is then repeated with the step size the items recommend,
at most $0.75 h$, or else with $h$ times `timeIntegration.adaptiveStepDecrease`; the next step does not grow either.
A step at $h_{min}$ is not reduced for a recommendation below it - a contact that switches closer to the start of the
step than that: no smaller step reaches the switch, and the post-Newton iterations switch the state in this step.
This controller - the PI rule, the rejection, the limits and the reduction - is one implementation
(`src/Solver/StepSizeController.h`) for `ODE23`, `DOPRI5`, `TrapezoidalGGL` and the implicit Runge-Kutta solvers
; `exudyn.symbolics.advancedSolvers` uses the same rule in Python.
For more details, see Hairer et al. [Hairer1987].

### Stability limit

Note that there are hard limitations for every explicit integration method regarding the step size. Especially for stiff systems (basically with high stiffness parameters and small masses, but also with restrictions to damping), the **step size** $h$ **has an upper limit**: $h < h_{lim}$. Above that limit the method is inherently unstable, which needs to be considered both for constant and automatic step size selection.

(sec-explicitsolver-liegroup)=
### Explicit Lie group integrators

All explicit solvers including the automatic step size solvers (DOPRI5, ODE23) have been equiped with Lie group integration functionality, see Holzinger et al. [HolzingerArnoldGerst2023].

Basically, the integration formulas, see {ref}`sec-rungekuttamethod` are extended for special rotation parameters.
Lie group integration is available for `NodeRigidBodyRotVecLG`, e.g. in `ObjectRigidBody` (3D rigid body) and in
`ObjectFFRFreducedOrder` (`ObjectFFRFreducedOrderInterface(..., rigidBodyNodeType=exu.NodeType.RotationRotationVector)`,
[ffrfGeometricStiffeningTest.py](../../python/TestModels/ffrf/ffrfGeometricStiffeningTest.py)).
To get Lie group integrators running with rigid body models, all 3D node types need to be set to `NodeRigidBodyRotVecLG` and
set `explicit.useLieGroupIntegration = True`.

### Constraints with explicit solvers

Explicit solvers generally do not solve for algebraic constraints, except for very simple `CoordinateConstraint`.
All connectors having the additional `type=Constraint`, see the according object in {ref}`sec-item-objectconnectorspringdamper`ff.,
are in general not solvable by explicit solvers.
Currently, only `CoordinateConstraint` with one coordinate fixed to ground can be accounted for,
if `explicit.eliminateConstraints == True`.
However, this offers the great flexibility to compute finite elements (imported meshes or ANCF beams) to be (partially) fixed to ground.
A `CoordinateConstraint` that fixes a coordinate with index $j$ to ground leads to the simple algebraic {ref}`ODE2 <ODE2>` equation

$$
  g_j(\qv) = 0 \quad \Leftrightarrow \quad  q_j = \bar q_j(t)
$$
with $\bar q_j$ the value its equation `factor1*value1 - value0 - offset = 0` gives - 0 without an offset -, which the
explicit solvers set in every stage and at the end of every step, its time derivative, by `offsetUserFunction_t`, as
$\dot q_j$, and its second time derivative, by a central difference of `offsetUserFunction_t` in time, as $\ddot q_j$
($\dot q_j = \ddot q_j = 0$ for a constant offset; an `offsetUserFunction` needs `offsetUserFunction_t`, see
{ref}`sec-solver-constraintlevels`). So the Runge-Kutta methods keep their order with
eliminated coordinates. The row and the column of $q_j$ in the mass matrix are replaced by those of the unit matrix, so
that the accelerations of the free coordinates follow from their own mass matrix; where the mass matrix couples them
with $q_j$, as the consistent mass matrix of a beam or a finite element does, the inertia $M_{kj} \ddot q_j$ of the
prescribed motion goes into their right-hand side. The reaction force of the constraint, its output `Force`, follows
from the row of $q_j$, $\lambda = (f_j - \sum_k M_{jk} \ddot q_k) / (\partial g_j / \partial q_j)$, at each evaluation
of the accelerations - at the end of the step with `explicit.computeEndOfStepAccelerations`, the default; with
`explicit.computeMassMatrixInversePerBody` it is not computed and stays 0. A `CoordinateConstraint` with
`velocityLevel=True` is not eliminated and raises.

NOTE that, if `explicit.eliminateConstraints == False`, constraints are ignored by the explicit solver (and all algebraic variables are set to zero). This may be wanted (e.g. to investigate the free motion of bodies), but in general leads to wrong and meaningless solution.
The constraint of the Euler parameters is not affected by this setting.

(sec-explicitsolver-poststep)=
### Items with a state with explicit solvers

Contacts, friction, plasticity and the other items with data coordinates update their state in their post-Newton
step. The explicit solvers run the same discontinuous iteration as the implicit ones, see
{numref}`fig-solver-discontinuous-iteration`, with one explicit step in place of the Newton iteration: after each step
the post-Newton step of every item updates its state - the contact gap, the stick or slip regime, the bristle, the
plastic strain -; if the error it returns is above `discontinuous.iterationTolerance`, the step is repeated from its
start with the new state, at most `discontinuous.maxIterations` times. With automatic step size (`DOPRI5`, `ODE23`) the
step size that an item recommends - the time to the switch of a contact - reduces the step, as with the implicit
solvers. The stages of a step evaluate the items with the state of the last post-Newton step.

- `GeneralContact` decides contact from the positions in every stage with the explicit solvers and does nothing in its
  post-Newton step.
- A state that the post-Newton step integrates over the step - the bristle of the contact primitives, the stick
  position of a friction contact - is updated once per step with the velocity at its end, which is of first order in
  the step size, whatever the order of the solver.
- Stiff contacts and friction in the proportional zone limit the explicit step: a contact of damping $d$ on a mass $m$
  has the eigenvalue $d/m$, the friction of the proportional zone acts as a damper $\mu F_N / v_{zone}$ at the contact
  point, and an impact makes $F_N$ large. A step beyond the stability limit gives nan within a few steps; `DOPRI5`
  rejects such a step and repeats it with a tenth of the step size.
- Constraints other than `CoordinateConstraint` to the ground - sliding joints, ALE joints, the joints of the rigid
  bodies - cannot be eliminated and are refused, see {ref}`sec-explicitsolver` (*Constraints with explicit solvers*).

(sec-explicitsolver-eulerparameters)=
### Euler parameters with explicit solvers

The explicit solvers integrate rigid bodies on `NodeRigidBodyEP` - `ObjectRigidBody`, the floating base of
`ObjectKinematicTree`, the FFRF objects - with the constraint of the node, `addConstraintEquation = True`
(the default), without a Lie group method. The constraint $\ttheta\tp\ttheta - 1 = 0$ of the Euler parameters
$\ttheta$ is used on the acceleration level,

$$
  \ttheta\tp \ddot \ttheta = - \dot \ttheta\tp \dot \ttheta ,
$$

which enters the mass matrix $\Mm$ and the right-hand side $\fv$ of the {ref}`ODE2 <ODE2>` equations as a term of rank one
in the rows and columns of the Euler parameters,

$$
  \left(\Mm + s\, \ttheta \ttheta\tp \right) \ddot \qv = \fv - s\, \ttheta \left(\dot \ttheta\tp \dot \ttheta\right) .
$$

The equations are not changed by it: the rows of the Euler parameters in the mass matrix and in the forces are
multiplied by $\Gm\tp$, and $\Gm \ttheta = \Null$, so $\ttheta$ is in their null space; the row $\ttheta\tp$ of the equations
gives the constraint, the others the equations of motion. The mass matrix of a rigid body, $\Gm\tp \Jm \Gm$ in the
Euler parameters, is singular without the term and regular with it. The solver sets $s$ for each node to a third of
the trace of its $4 \times 4$ block of the mass matrix at the start, $\frac43 \mathrm{tr}(\Jm)$ for a rigid body; any
$s>0$ gives the same accelerations. The Lagrange multiplier of the node stays zero.

After each step, the Euler parameters are projected onto the unit norm and their velocities onto its tangent,
$\dot \ttheta\tp \ttheta = 0$, so that the norm holds to rounding. The Runge-Kutta methods keep their order;
`SolveExplicit` of `exudyn.symbolics` integrates such nodes in the same way, with a Lagrange multiplier in place of
$s$, and gives the same results to rounding. `computeMassMatrixInversePerBody` cannot be used with such nodes, as the
term is added to the mass matrix of the system. The test model `explicitEulerParametersTest.py` compares the explicit
solvers with generalized-alpha, for a rigid body and a kinematic tree with a floating base.

(sec-implicittrapezoidalsolver)=
## Implicit trapezoidal rule-based, Newmark and Generalized-alpha solver

This solver represents a class of solvers, which are -- in the undamped case -- based on the implicit trapezoidal rule (in the view of Runge-Kutta methods). The interpolation of the quantities for one step includes the start and the end value of the time step, thus being called trapezoidal integration rule. In some special cases in Newmark's method [Newmark1959], the interpolation might only depend on the start value or the end value.

All implemented solvers can be viewed as a generalization of Newmark's method, but they are called differently in the solver interfaces

- **Implicit trapezoidal rule** (Newmark with $\beta = \frac 1 4$ and $\gamma = \frac 1 2$)
- **Newmark's method** [Newmark1959]
- **Generalized**-$\alpha$ **method** ($=$ generalized Newmark method with additional parameters), see Chung and Hulbert [Chung1993] for the original method and Arnold and Brüls [Arnold2007] for the application to multibody system dynamics.

### Newmark and Generalized-alpha method

Newmark's method has two parameters $\beta$ and $\gamma$.
The main ideas are given in the following.
First, displacements and velocities are linearly interpolated using the accelerations $\ddot \qv$ of the beginning of the time step (subindex '0') and the end of the time step (subindex 'T').
The $2^\mathrm{nd}$ order differential equations displacements and velocities and for $1^\mathrm{st}$ order differential equations coordinates are given by (definition of $\aalg$ will become clear later):

$$
\begin{aligned}
  \qv_T & = &      \qv_0 + h \dot \qv_0 + h^2 (\frac 1 2 -\beta) \aalg_0 + h^2 \beta \aalg_T\\
  \dot \qv_T & = & \dot \qv_0 + h (1-\gamma) \aalg_0 + h\gamma \aalg_T\\
  \yv_T & = & \yv_0 + h (1-\gamma_\FO) \vel^0_\FO + h\gamma_\FO \vel^T_\FO
\end{aligned}
$$ (eq-newmark-interpolation)

Hereafter, the system equations are solved at the end of the time step ($T$) for the unknown accelerations as well as for $1^\mathrm{st}$ order differential equations and algebraic equations coordinates.

 Remarks:

- The system of equations may be solved for accelerations $\ddot \qv$, but also for displacements $\qv$ or even velocities as unknowns while the remaining quantities are reconstructed from {eq}`eq-newmark-interpolation`. In case of displacements as unknowns, a scaling of the Jacobian is necessary, see later.
- For consistency reasons, one may set $\gamma_\FO = \gamma$, but **currently we use** $\gamma_T = \frac 1 2$, leading to no numerical damping for {ref}`ODE1 <ODE1>` variables $\yv$.
- In the extension to the so-called generalized-$\alpha$ method [Chung1993], algorithmic accelerations $\aalg$ are used in {eq}`eq-newmark-interpolation`.
- Algorithmic accelerations are no longer equivalent to the time derivatives of displacements, $\aalg \neq \ddot \qv$; thus, both sets of variables are used independently. In case of Newmark or the implicit trapezoidal rule just use $\aalg = \ddot \qv$.
- Implicit solvers are also available with Lie groups, if according rigid body nodes (`NodeRigidBodyRotVecLG`) are used, for theory see Holzinger et al. [HolzingerArnoldGerst2023]. The implicit Runge-Kutta solvers (`TrapezoidalGGL`, `LobattoIIIA4`, `LobattoIIIC4GGL`, `Radau3`) compose the rotation of stage $i$ with the increment $\Delta_i = h \sum_j a_{ij} \Tm^{-1}(\Delta_j) \tomega_j$ of Runge-Kutta-Munthe-Kaas, $\tomega_j$ the angular velocities of stage $j$ and $\Tm$ the tangent operator, by a fixed-point iteration; with $\Tm = \Im$ the order would be 2.

For generalized-$\alpha$, the algorithmic accelerations $\aalg$ are computed from the recurrence relation

$$
   (1-\alpha_m)\av_T + \alpha_m \av_0 = (1-\alpha_f) \ddot \uv_T + \alpha_f \ddot \uv_0
$$
which can be resolved for the unknown $\av_T$,

$$
  \av_T = \frac{(1-\alpha_f) \ddot \uv_T + \alpha_f \ddot \uv_0 - \alpha_m \av_0}{(1-\alpha_m)}
$$
For the first step, one can simply use $\aalg_0 = \ddot \qv_0$.

(sec-parametersgeneralizedalpha)=
### Parameter selection for Generalized-alpha

Compared to alternative implicit integration methods (including the Newmark method), the generalized-$\alpha$ integrator's parameters break down to one single parameter $\rho_\infty$, which allows to chose numerical damping in a practical way.

Based on a simple single DOF mass-spring-damper model [Bauchau2011], having the eigen frequency $\omega = 2\pi f$ with frequency $f$ and period $T=1/f$, the spectral radius $\rho$ for the integrator defines the amount of damping for a given step size $h$ related to $T$, thus using the dimensionless step size $\bar h=h/T$.

In {numref}`fig-spectralradius` the spectral radius is shown versus $\bar h$ for various spectral radii at infinity $\rho_\infty$.
Here, $\rho_\infty$ specifies the numerical damping of very time step for large step sizes (or very high frequencies). An amount of $\rho_\infty=0.9$ means that high frequency parts of the system (($\bar h \gg 1$); high compared to the step rate) are damped to $90\%$ in every step, reducing an initial value $1$ to $2.66e-5$ after 100 steps, which is already much larger than usual physical damping in many cases.

Furthermore, low frequency parts of the system ($\bar h \ll 1$) receive almost no numerical damping, see again {numref}`fig-spectralradius`.
Exemplarily, consider $\rho$ a low frequency situation with different $\rho_\infty$:

- $\rho(\bar h=0.01, \rho_\infty=0.9) = 1 - 1.13\cdot 10^{-9}$
- $\rho(\bar h=0.01, \rho_\infty=0.6) = 1 - 1.22\cdot 10^{-7}$

which shows that numerical damping is very low for moderately small step sizes (100 steps for one oscillation).

Obviously, $\rho_\infty$ does not have a large influence for very high or low frequencies in the system as long as it is $\neq 1$ and we could even use $\rho_\infty=0$.
Regarding differential algebraic equations (DAEs), $\rho_\infty<1$ allows to integrate index 3 DAEs. Typically a value of $\rho_\infty=0.7$ leads to a stable integration, but values depend on the structure of the multibody system.
The constraint of Euler parameters is such an index 3 constraint: a model with Euler parameter nodes needs $\rho_\infty<1$, or the GGL solvers (`TrapezoidalGGL` integrates without numerical damping).

Once having chosen $\rho_\infty$, all other parameters follow automatically [Chung1993], regarding the $\alpha$s

$$
  \alpha_m = \frac{2 \rho_\infty - 1}{\rho_\infty + 1}, \quad
  \alpha_f = \frac{\rho_\infty}{\rho_\infty + 1}
$$
and Newmarks's parameters,

$$
  \gamma = \frac{1}{2} - \alpha_m + \alpha_f, \quad
  \beta = \frac{1}{4}(1- \alpha_m + \alpha_f)^2
$$
(fig-spectralradius)=
```{figure} /docs/figures/spectralRadiusZeta0.*
:width: 400

Spectral radius for generalized-$\alpha$ method depending on dimensionless step size $\bar h=h/T$, in which $T$ is the period of an equivalent single DOF mass-spring-damper system.
```

### Newton iteration

Thus, the residuals at the end of the time step ($T$) read (put all terms to {ref}`LHS <LHS>`):

$$
\begin{aligned}
  \rv^\GA_\SO &= \Mm \ddot \qv_T + \frac{\partial \gv}{\partial \qv^\mathrm{T}} \tlambda_T - \fv_\SO(\qv_T, \dot \qv_T, t) = 0\\
  \rv^\GA_\FO &= \dot \yv_T + \frac{\partial \gv}{\partial \yv^\mathrm{T}} \tlambda_T - \fv_\FO(\yv_T, t) = 0\\
  \rv^\GA_\AE &= \gv(\qv_T, \dot \qv_T, \yv_T, \tlambda_T, t) = 0
\end{aligned}
$$ (eq-generalizedalphares)

We consider two options for $2^\mathrm{nd}$ order differential equations: (A) solve for unknown accelerations $\acc_T$,  or (B) for unknown displacements $\qv_T$.

#### (A) Solve for unknown accelerations

The unknowns for the Newton method then are

$$
  \txi^\GA_{k+1} = \vr{\acc_T}{\yv_T}{\tlambda_T}
$$ (eq-newton-unknowns1)

and at the beginning of the step, we have

$$
  \txi^\GA_{k} = \vr{\acc_0}{\yv_0}{\tlambda_0}
$$ (eq-newton-unknowns2)

For the Newton method, we need to compute an update for the unknowns of {eq}`eq-newton-unknowns1`, using the previous residual $\rv_{k}$ and the inverse of the Jacobian $\Jm_{k}$ of Newton iteration $k$,

$$
  \txi^\GA_{k+1} = \txi^\GA_{k} - \Jm^{-1} \left( \txi^\GA_{k} \right) \cdot \rv^\GA \left( \txi^\GA_{k} \right)
$$
The Jacobian has the following $3 \times 3$ structure,

$$
  \Jm = \mr{\Jm_{\SO\SO}}{\Jm_{\SO\FO}}{\Jm_{\SO\AE}}
           {\Jm_{\FO\SO}}{\Jm_{\FO\FO}}{\Jm_{\FO\AE}}
           {\Jm_{\AE\SO}}{\Jm_{\AE\FO}}{\Jm_{\AE\AE}}
$$
whose blocks the items provide as described in {ref}`sec-systemjacobian`; the couplings $\Jm_{\SO\FO}$ and
$\Jm_{\FO\SO}$ of {ref}`ODE2 <ODE2>` and {ref}`ODE1 <ODE1>` coordinates come from the objects and loads that couple them.

With respect to the unknowns of the Newton method, the terms read:

$$
\begin{aligned}
  \Jm_{\SO\SO}&=\frac{\partial \rv^\GA_\SO}{\partial \acc}
               = \frac{\partial \rv^\GA_\SO}{\partial \qv} \frac{\partial \qv}{\partial \acc}
                 + \frac{\partial \rv^\GA_\SO}{\partial \dot \qv} \frac{\partial \dot \qv}{\partial \acc}
               = h^2 \beta \Km + h \gamma \Dm
 \\
  \Jm_{\SO\AE}&=\frac{\partial \rv^\GA_\SO}{\partial \tlambda}
               = \frac{\partial \gv}{\partial \qv} \quad (\mbox{or } \frac{\partial \gv}{\partial \dot \qv} \mbox{ for constraints at velocity level)} \\
  \Jm_{\FO\FO}&=\frac{\partial \rv^\GA_\FO}{\partial \yv} \\
  \Jm_{\AE\SO}&=\frac{\partial \rv^\GA_\AE}{\partial \acc}
               = \frac{\partial \gv}{\partial \acc}
               = \frac{\partial \gv}{\partial \qv} \frac{\partial \qv}{\partial \acc} +
                 \frac{\partial \gv}{\partial \dot \qv} \frac{\partial \dot \qv}{\partial \acc}
               = h^2 \beta \frac{\partial \gv}{\partial \qv}
                 + h \gamma \frac{\partial \gv}{\partial \dot \qv}
 \\
  \Jm_{\AE\FO}&=\frac{\partial \rv^\GA_\AE}{\partial \yv} \\
  \Jm_{\AE\AE}&=\frac{\partial \rv^\GA_\AE}{\partial \tlambda}
               = \frac{\partial \gv}{\partial \tlambda}
\end{aligned}
$$
What $\Jm_{\SO\SO}$ leaves out - the derivative of the mass matrix term and, by default, that of the reaction forces - and how loads enter it is described in {ref}`sec-systemjacobian`.

Once an update $\qv^\mathrm{Newton}_{k+1}$ has been computed, the interpolation formulas {eq}`eq-newmark-interpolation` need to be evaluated before the next residual and Jacobian can be computed.

#### (B) Solve for unknown displacements

This approach is similar to the previous approach and follows exactly the algorithm given by Arnold and Brüls [Arnold2007], however, extended for {ref}`ODE1 <ODE1>` variables, which are integrated by the (undamped) trapezoidal rule. The trapezoidal rule starts from the derivatives
of the ODE1 coordinates at the initial state, their right-hand side minus the reaction terms of the initial algebraic
coordinates, which keeps the ODE1 coordinates at order 2.

**The linear solver** of the Newton iteration is `simulationSettings.linearSolver.solverType`, `EXUdense` by default;
which one fits which model is in {ref}`sec-overview-basics-speedup`.

### Initial accelerations

For the solvers based on the implicit trapezoidal rule, initial accelerations are necessary in order to significantly increase the accuracy
of the first time step.
For this reason, the constraints $\gv(\qv_0, \dot \qv_0, \yv_0, \tlambda_0, t) = 0$ in {eq}`eq-system-eom` are differentiated w.r.t. time,

$$
  \dot \gv(\qv_0, \dot \qv_0, \yv_0, \tlambda_0, t) =
  \frac{\partial \gv}{\partial \qv} \dot \qv_0 +
  \frac{\partial \gv}{\partial \dot \qv}\ddot \qv_0 +
  \frac{\partial \gv}{\partial \yv} \dot \yv_0 +
  \frac{\partial \gv}{\partial \tlambda} \dot \tlambda +
  \frac{\partial \gv}{\partial t} = 0 \, .
$$ (eq-initialaccelerationsvel)

It is assumed that $\frac{\partial \gv}{\partial \tlambda} = 0$ for all further derivations on initial accelerations.
For velocity level constraints, {eq}`eq-initialaccelerationsvel` is used to extract initial accelerations $\ddot \qv_0$,

$$
  \frac{\partial \gv}{\partial \dot \qv}\ddot \qv_0 =
    -\frac{\partial \gv}{\partial \qv} \dot \qv_0
    -\frac{\partial \gv}{\partial \yv} \dot \yv_0
    -  \frac{\partial \gv}{\partial t} \, .
$$
Finally, the equations for the computation of the initial accelerations read for velocity level constraints,
note that $\yv_{init}$ are the nodal initial values for $\yv$,

$$
  \mr{\Mm}{\Null}{\frac{\partial \gv}{\partial \dot \qv^\mathrm{T}}}
     {\Null}{\Im}{\Null}
     {\frac{\partial \gv}{\partial \dot \qv}}{\Null}{\Null}
     \vr{\ddot \qv_0}{\yv_0}{\tlambda_0}
   = \vr{\fv_\SO(\qv_T, \dot \qv_T, t)}{\yv_{init}}
        {-\frac{\partial \gv}{\partial \qv} \dot \qv_0-\frac{\partial \gv}{\partial \yv} \dot \yv_0 - \frac{\partial \gv}{\partial t}}  \, ,
$$ (eq-initialaccelerationsvelb)

The {ref}`ODE1 <ODE1>` term $\frac{\partial \gv}{\partial \yv}$ is not used in constraints.

For position level constraints, we assume $\frac{\partial \gv}{\partial \dot \qv} = 0$ and $\frac{\partial \gv}{\partial \yv} = 0$ in {eq}`eq-initialaccelerationsvel` and perform a second derivation w.r.t. time,

$$
  \ddot \gv(\qv_0, \dot \qv_0, \yv_0, \tlambda_0, t) =
  \frac{\partial^2 \gv}{\partial \qv^2} \dot \qv_0^2 +
  2 \frac{\partial^2 \gv}{\partial \qv \partial t} \dot \qv_0 +
  \frac{\partial \gv}{\partial \qv} \ddot \qv_0 +
  \frac{\partial^2 \gv}{\partial t^2} = 0 \, .
$$ (eq-initialaccelerationspos)

For position level constraints, {eq}`eq-initialaccelerationspos` is used to extract initial accelerations $\ddot \qv_0$,

$$
  \frac{\partial \gv}{\partial \qv} \ddot \qv_0 =
  - 2 \frac{\partial^2 \gv}{\partial \qv \partial t} \dot \qv_0
  - \frac{\partial^2 \gv}{\partial \qv^2} \dot \qv_0^2
  - \frac{\partial^2 \gv}{\partial t^2} \, .
$$
Finally, the equations for the computation of the initial accelerations for position level constraints read

$$
  \mr{\Mm}{\Null}{\frac{\partial \gv}{\partial \qv^\mathrm{T}}}
     {\Null}{\Im}{\Null}
     {\frac{\partial \gv}{\partial \qv} }{\Null}{\Null}
     \vr{\ddot \qv_0}{\yv_0}{\tlambda_0}
   = \vr{\fv_\SO(\qv_T, \dot \qv_T, t)}{\yv_{init}}
        {- 2 \frac{\partial^2 \gv}{\partial \qv \partial t} \dot \qv_0 - \frac{\partial^2 \gv}{\partial \qv^2} \dot \qv_0^2  - \frac{\partial^2 \gv}{\partial t^2}}  \, ,
$$ (eq-initialaccelerationsposb)

The linear system of equations, either {eq}`eq-initialaccelerationsvelb` or {eq}`eq-initialaccelerationsposb`, is solved prior to an implicit time integration if

- `simulationSettings.timeIntegration.generalizedAlpha.computeInitialAccelerations = True`,

which is the default value.

The term $\frac{\partial^2 \gv}{\partial \qv^2} \dot \qv_0^2$ is the second derivative of the constraints along the
motion with constant velocities: a central difference of fourth order of $\frac{\partial \gv}{\partial \qv} \dot \qv_0$
at the positions moved by $\pm \varepsilon \dot \qv_0$ and $\pm 2 \varepsilon \dot \qv_0$. The rotation of a Lie group
node is moved by the composition with its angular velocity, and the constraint Jacobian of Euler parameters includes
its part along the parameters.

The other terms come from the residuals of the constraints along the motion and in time,
$\mathbf{G}(\sigma, \tau) = \gv(\qv_0 + \sigma \dot \qv_0, \dot \qv_0, t_0 + \tau)$, by central differences of fourth order:
at velocity level $\frac{\partial \gv}{\partial \qv} \dot \qv_0 + \frac{\partial \gv}{\partial t} = \mathbf{G}_\sigma + \mathbf{G}_\tau$,
at position level $2 \frac{\partial^2 \gv}{\partial \qv \partial t} \dot \qv_0 + \frac{\partial^2 \gv}{\partial t^2} =
2 \mathbf{G}_{\sigma\tau} + \mathbf{G}_{\tau\tau}$. The step in $\tau$ is $10^{-3}$ of the simulated time, at most $10^{-3}$;
the user functions of the constraints, such as an `offsetUserFunction`, are therefore also evaluated up to two such steps
before the start time. A constraint that does not depend on the time gives the same residuals at every $\tau$, and its
terms by the time are zero.

(sec-solver-initialconstraints)=
### Consistent initial conditions

The initial positions $\qv_0$ and velocities $\dot \qv_0$ shall fulfill the constraints: $\gv(\qv_0) = \Null$ for
position-level constraints, and the velocity-level form $\gv_v(\qv_0, \dot \qv_0) = \Null$ - the time derivative
$\frac{\partial \gv}{\partial \qv} \dot \qv_0 + \frac{\partial \gv}{\partial t}$ of a position-level constraint, or
the equation of a velocity-level constraint such as a rolling disc or a prescribed velocity. If they do not, the first steps of an implicit time
integration enforce them by a jump: the constraint forces become large and oscillate, and the Newton method may need
smaller steps. A typical cause is an initial velocity given to one body of a mechanism but not to the bodies connected
to it, or a constraint that prescribes a velocity different from the initial one.

At the start of the time integration, the implicit solver evaluates both levels and warns if the largest residual
exceeds the tolerance, naming the item:

- `simulationSettings.timeIntegration.generalizedAlpha.checkInitialConstraints = True` (default) checks and warns;
  `False` switches the check and the warning off;
- `simulationSettings.timeIntegration.generalizedAlpha.initialConstraintsTolerance = 1e-8` (default) is the tolerance,
  relative to 1 plus the largest initial coordinate, respectively velocity coordinate.

The residuals are in the output of the solver, `initialConstraintsResidualPosition` and
`initialConstraintsResidualVelocity` (-1 if not computed), see `mbs.sys['dynamicSolver'].output` after
`mbs.SolveDynamic(..., storeSolver=True)`; `exudyn.diagnostics.solver.counts['initialConstraintsViolations']` counts the
time integrations that started from inconsistent initial conditions, see {ref}`sec-solver-diagnostics`. For a
position-level constraint, $\frac{\partial \gv}{\partial \qv} \dot \qv_0$ comes from its velocity-level equations and
$\frac{\partial \gv}{\partial t}$ from its residual, by central differences in time as for the initial accelerations:
a time-dependent offset, such as `offsetUserFunction` of a coordinate constraint or a generic joint, needs no
derivative given by the user. A velocity-level constraint is
evaluated by its velocity equation; if it cannot be evaluated, the check says so and the simulation continues.

With

- `simulationSettings.timeIntegration.generalizedAlpha.projectInitialVelocities = True`

the solver projects the initial velocities onto the constraints: it adds the change $\Delta \dot \qv$ with the least
kinetic energy that makes the velocity-level residual zero,

$$
  \mp{\Mm}{\frac{\partial \gv}{\partial \qv^\mathrm{T}}}{\frac{\partial \gv}{\partial \qv}}{\Null}
  \vp{\Delta \dot \qv}{\tmu} = \vp{\Null}{-\gv_v(\qv_0, \dot \qv_0)} \, , \quad
  \dot \qv_0 \leftarrow \dot \qv_0 + \Delta \dot \qv \, ,
$$ (eq-projectinitialvelocities)

with the matrix of the initial accelerations, for which $\frac{\partial \gv}{\partial \dot \qv}$ takes the place of
$\frac{\partial \gv}{\partial \qv}$ for velocity-level constraints. The initial positions are not corrected; they must
fulfill the position-level constraints, which the check reports.

(sec-solver-constraintlevels)=
### Position and velocity level of the constraints

The solvers evaluate the constraint equations at position level (index 3: the static solver and the default
generalized-alpha method), at velocity level (index 2: `generalizedAlpha.useIndex2Constraints = True`, the solver
`TrapezoidalIndex2`) or at both (the implicit Runge-Kutta solvers, and the explicit solvers with
`timeIntegration.explicit.eliminateConstraints`, which set the coordinate and its velocity). A time-dependent offset
needs the user function of the level: `offsetUserFunction` at position level, its time derivative
`offsetUserFunction_t` at velocity level, both for a solver that takes both levels (`ObjectJointGeneric`,
`ObjectConnectorCoordinate`, which takes `offsetUserFunction_t` alone with `velocityLevel = True`). At its start, the
solver checks every active constraint and raises `exudyn.ModelError` for a user function that it would not evaluate,
naming the object and the function to add. `ObjectJointCurve` and `ObjectJointCurve2D`, whose equations at velocity level
serve only the check of the initial velocities, raise `exudyn.NotImplementedFeatureError` at index 2. The check of the
initial velocities, the initial accelerations and `projectInitialVelocities` of the index 3 solver take the derivative of
the offset by the time from `offsetUserFunction`, by differences, and need no `offsetUserFunction_t`.

(sec-solver-convergencewarnings)=
### Warnings about the convergence

Some combinations of the model and the settings run, but the Newton iterations of the static solver and of the implicit
time integrators converge slowly or diverge with them. At its start, the solver gives one warning (event
`solver.loadsJacobian` of `exudyn.diagnostics.warnings`) listing the loads whose forces depend on the coordinates while
the solver does not compute the Jacobian of the loads - `timeIntegration.computeLoadsJacobian` is 0 by default (or 3 and
4 for a load without user function), `staticSolver.computeLoadsJacobian` is True by default -, and says what to set:

- a `LoadSurfacePressure` with `pressureMode` `Follower` or `BodyFixed`: without the follower stiffness, the iterations
  need many more Jacobians or diverge once the pressure is not small against the stiffness of the body, in a slow,
  nearly static loading;
- a `LoadDistributed` with the `Centrifugal` field, which acts at the current position: without its stiffness (spin
  softening) a mass point on a spring with $m \omega^2 = 0.3 k$ to $0.9 k$ needs three to four times the Newton
  iterations in small steps, and fifteen to a hundred times, with many Jacobians, in steps of the order of its period;
  the static solver of a cantilever of solid elements 1.5 to 3.3 times;
- a `LoadDistributed` with the `FrameMotion` field, which has the centrifugal and the Euler force at the current
  position; its Coriolis force, which depends on the velocity, enters the Jacobian of a time integrator with
  `timeIntegration.computeLoadsJacobian = 2`.

A `LoadMassProportional` on a body with a rotation - a rigid body, `ObjectFFRF`, `ObjectFFRFreducedOrder` - depends on
the orientation as well, but its stiffness, of the order of the weight times the distance of the center of mass, is
small against the inertia in the time integration and gives no warning.

`simulationSettings.convergenceWarnings = False` switches these warnings off, `exudyn.config.suppressWarnings` all
warnings. The explicit solvers have no Newton iteration and give none of them.

(sec-solver-constraintdrift)=
### Drift of the constraints

The solver fulfills the constraints at the level it is given: the default generalized-alpha method the position-level
constraints $\gv(\qv) = \Null$ in every step, to the Newton tolerance; with velocity-level (index 2) constraints -
`generalizedAlpha.useIndex2Constraints = True`, or the solver `TrapezoidalIndex2` - their time derivative only, so that
the positions drift away from $\gv(\qv) = \Null$, typically growing with time and with the step size. The drift of the
Euler parameter norm of a rigid body node belongs to it.

With `simulationSettings.timeIntegration.generalizedAlpha.checkConstraintDrift = True` (default False), the solver
evaluates the position-level constraints every `constraintDriftCheckPeriod` steps (default 20); the equations of
velocity-level constraints - a rolling disc, a `CoordinateConstraint` with `velocityLevel = True` - do not drift and are
left out:

- above 0.001 `constraintDriftTolerance` it warns once, naming the item, and reports the largest drift at the end of the
  run;
- above `constraintDriftTolerance` (default $10^{-5}$, in the units of the constraint equations) it stops with an
  exception: reduce the step size, use the index 3 formulation, or raise the tolerance;
- the largest drift, its item and its time are in the output of the solver, `constraintDriftMaximum`,
  `constraintDriftItem`, `constraintDriftTime`.

`mbs.SolveDynamic(..., solverType = exu.DynamicSolverType.TrapezoidalIndex2)` switches the check on for its run, unless
`index2CheckConstraints = False` is given. `TrapezoidalIndex2` is the generalized-alpha solver with `useNewmark` and
`useIndex2Constraints`, so its settings - and the settings its messages name - are those of
`timeIntegration.generalizedAlpha`.

The drift in the current state, e.g., in a user function: `mbs.ComputeConstraintResiduals()` returns the residuals of
all algebraic equations of the system and the item of each, `velocityLevel = True` those at velocity level;
`mbs.ComputeItem(item, exu.ComputeItemType.ConstraintDrift)` those of one constraint or node; every constraint has the
output variable `ConstraintEquation`; and `SystemConstraintDrift` of `exudyn.systemUtilities` gives the largest drift
and the largest residual at velocity level and records them with a sensor, see {ref}`sec-systemquantities`:

```python
sDrift = SystemConstraintDrift(mbs).AddSensor()     #after mbs.Assemble()
mbs.Assemble()
```

(sec-solver-implicitrungekutta)=
## Implicit Runge-Kutta solvers

The solvers `TrapezoidalGGL`, `LobattoIIIA4`, `LobattoIIIC4GGL`, `Radau3` and `Radau5` are implicit Runge-Kutta methods for
the constrained equations of motion {eq}`eq-system-eom`, in one solver class with the method given by its tableau
. They share the Newton iteration over all stages, the error estimates and the step size controller of
{ref}`sec-explicitsolver`.

### Stage equations

A method of $s$ stages with the coefficients $a_{ij}$, $c_i$ - stiffly accurate, the last stage being the end of the
step - has the stage accelerations $\mathbf{A}_i$ as unknowns, from which the stage velocities and positions follow,

$$
\begin{aligned}
  \mathbf{V}_i &= \dot \qv_0 + h \sum_j a_{ij} \mathbf{A}_j , \\
  \mathbf{Q}_i &= \qv_0 + h c_i \dot \qv_0 + h^2 \sum_j (\Am^2)_{ij} \mathbf{A}_j ,
\end{aligned}
$$
and at each implicit stage the equations of motion hold,
$\Mm(\mathbf{Q}_i) \mathbf{A}_i = \fv_\SO(\mathbf{Q}_i, \mathbf{V}_i, t_0 + c_i h) - \Cm_{q}(\mathbf{Q}_i)\tp \tlambda_i$. The end of the step is
$\qv_1 = \mathbf{Q}_s$, $\dot \qv_1 = \mathbf{V}_s$. The ODE1 coordinates have stage derivatives of their own, the data coordinates
are updated by the post-Newton step as in the other solvers. The tableaus:

- `LobattoIIIA4`: Lobatto IIIA with $c = (0, \frac 1 2, 1)$; the first stage is the start of the step, so two stages
  are implicit; $\qv_1 = \qv_0 + \frac h 6 (\mathbf{V}_1 + 4 \mathbf{V}_2 + \mathbf{V}_3)$ is Simpson's rule. Order 4, no numerical damping.
- `LobattoIIIC4GGL`: Lobatto IIIC with the same $c$, all three stages implicit; L-stable, it damps fast modes.
- `Radau3`: Radau IIA with $c = (\frac 1 3, 1)$, two implicit stages; order 3, L-stable, it also damps the slow motion
  slightly.
- `Radau5`: Radau IIA with $c = (\frac{4 - \sqrt 6}{10}, \frac{4 + \sqrt 6}{10}, 1)$, three implicit stages; order 5,
  L-stable.
- `TrapezoidalGGL`: the trapezoidal rule, $\dot \qv_1 = \dot \qv_0 + \frac h 2 (\ddot \qv_0 + \ddot \qv_1)$ and
  $\qv_1 = \qv_0 + \frac h 2 (\dot \qv_0 + \dot \qv_1) - \Cm_q\tp \tmu$; order 2 in all quantities, no damping.

### Constraints

An index 3 solver must fix the positions and the velocities on the constraints; where it does so decides the order
of the velocities and multipliers:

- `LobattoIIIA4` and `Radau3` impose $\gv(\qv_1, t_1) = \Null$ and the velocity constraint
  $\Cm_q \dot \qv_1 + \gv_t = \Null$ at the end of the step, with a multiplier $\tlambda_i$ per implicit stage. Both
  hold to the Newton tolerance, nothing drifts, and the velocities keep the order of the positions; the
  multipliers and accelerations converge with order 2.
- `Radau5` has a third multiplier, and imposes besides the constraints of the end the velocity constraint at its
  middle stage; positions and velocities converge with order 5, multipliers and accelerations with order 3 (with the
  position constraints at all three stages instead, the velocities converge with order 3 only).
- `TrapezoidalGGL` and `LobattoIIIC4GGL` use the stabilization of Gear, Gupta and Leimkuhler (GGL): both constraint
  levels at each implicit stage, the positions moved onto $\gv = \Null$ by a second multiplier $\tmu_i$ along
  $\Cm_q\tp$.

The velocity constraint needs nothing from the items beyond the Jacobian $\Cm_q$ of the reaction forces: it is
$\Cm_q \dot \qv + \gv_t$, with $\gv_t$ the derivative of a constraint by the time. A constraint at velocity level - a
rolling disc, a `CoordinateConstraint` with `velocityLevel = True` - enters with its own equation at the implicit
stages. The unknowns per step are $2 n + 2 m$ for `LobattoIIIA4` and `Radau3`, $3 n + 3 m$ for `Radau5`, $3 n + 6 m$ for `LobattoIIIC4GGL`,
$n$ coordinates and $m$ constraints. Lie group nodes are treated as in {ref}`sec-implicittrapezoidalsolver`, the
rotations of the stages by Runge-Kutta-Munthe-Kaas.

The unknowns are the stage accelerations, and a position constraint changes with $h^2$ times them; its equation is
therefore divided by $h^2$ in the Newton iteration. A position constraint is evaluated only to the rounding of the
coordinates, which this turns into increments of the accelerations of about $\varepsilon |\qv| / h^2$ in every
iteration; with the Jacobian of the end of the step at all stages they leave a residual of the equations of motion
that grows as the step shrinks. A residual of a position constraint below $16 \varepsilon \max_j |q_{\mathrm{ref},j} +
q_j|$, $\varepsilon$ the machine precision, therefore counts as zero, and the Newton iteration reaches tolerances of
$10^{-12}$ also with steps of $10^{-5}$.

(sec-solver-irk-newton)=
### The Newton iteration

The Newton iteration solves for the unknowns of all implicit stages at once, with the stage Jacobian of the system at
the end of the step for all stages. With modified Newton (`useModifiedNewton`, the default) it is computed once per
step and again when the residual grows within the step; it contracts slower than the Jacobian of generalized-alpha, as
it is the same at all stages. Full Newton computes it in every iteration. With modified Newton and `modifiedNewtonInLocalFrame` (the
default; False: once per step as above) the factorization is kept over the steps and turned with the nodes, as in
{ref}`sec-solver-newton-iteration` (6.): the residual and the increment of each stage with $\Delta\Rm$ of the node at
the predicted end of the step; it is computed again when the contraction exceeds `modifiedNewtonContractivity`, after
`maxModifiedNewtonIterations`, after a rejected step, or when the step size differs by more than a factor of 2 from
that of the factorization - the automatic step size changes it in every step. A rotating model then needs a few
Jacobians instead of one per step, the solution being the same to the Newton tolerance; for 1000 steps of 1 ms with
`Radau5`, the models of `implicitRungeKuttaLocalFrameTest.py`: the robot 1000 / 15 Jacobians, the hinged cable 1000 / 2
(2 ms steps: 0.27 s against 1.02 s). With `automaticStepSize` the steps are the same as without the local frame; 1 s
of the chain of 20 links with `Radau5` takes 47 Jacobians instead of 1009 (0.50 s against 0.79 s), with
`TrapezoidalGGL` 21 instead of 67385 (5.0 s against 18 s).

The methods without numerical damping (`TrapezoidalGGL`, the Lobatto IIIA methods) keep the vibrations of a stiff
structure without damping, which the error estimate of `automaticStepSize` then resolves with very small steps; a
small damping proportional to the stiffness, as real structures have, removes them. The ANCF cable of 16 elements of
`implicitRungeKuttaLocalFrameTest.py`, 1 s, damped with 2e-5 s (`axialDamping` 2, `bendingDamping` 4e-5): 776 steps
with `LobattoIIIA4` instead of 16853 undamped, 592 with `Radau5` instead of 2636.

(sec-solver-stagetimes)=
### Prescribed values and the stage times

The implicit Runge-Kutta solvers, like the explicit Runge-Kutta solvers of {ref}`sec-explicitsolver`, evaluate the
system at the stage times $t_0 + c_i h$. A value prescribed by a time user function of an item - `offsetUserFunction`
together with `offsetUserFunction_t` of a constraint, `loadUserFunction`, a symbolic user function, a lookup table over
$t$ - is evaluated at each stage time, and the solver keeps its order. A value set in `PreStepUserFunction` stays
constant during the step:

- a load, or the target of a controller such as the joint angles of a serial robot, set there reduces the solvers
  with stages inside the step - `Radau3`, `Radau5`, the Lobatto solvers and the explicit Runge-Kutta solvers - to
  about order 1; on a model of two masses on a spring, `Radau5` drops from order 5 to 0.9;
- the offset of a constraint set there is the same at all stages, and its time derivative, which the velocity
  constraint needs, is zero: `LobattoIIIC4GGL` and the explicit Runge-Kutta solvers do not converge with the step
  size, `TrapezoidalGGL`, `Radau3` and `Radau5` converge with an order below 1, `LobattoIIIA4` with order 2.

Generalized-alpha and `TrapezoidalIndex2` evaluate the system at the end of the step, the time passed to
`PreStepUserFunction`; a load or a target set there keeps their order 2. The state that `PreStepUserFunction` sees -
the coordinates, the velocities, the sensors and the outputs of the items - is the state at the start of the step, the
end of the previous one, while its argument $t$ and `mbs.systemData.GetTime()` are already the end of the step: a
controller that measures the state there acts with a delay of one step, for every solver.

A load that jumps, e.g. a piecewise constant control, gives an error of order $h$ with every integrator, also if the
jump lies on a step time. Generalized-alpha and the trapezoidal rule carry the acceleration of the previous step into
the update, $\dot \qv_{n+1} = \dot \qv_n + h \left[ (1 - \gamma) \ddot \qv_n + \gamma \ddot \qv_{n+1} \right]$ for
the trapezoidal rule, and $\ddot \qv_n$ still holds the load before the jump: the velocity is off by about
$\frac h 2 \Delta \fv / m$ for a jump $\Delta \fv$ of the load on a mass $m$, also if the load is set in
`PreStepUserFunction`; the explicit Runge-Kutta solver `RK44` is off by $\frac h 6 \Delta \fv / m$. Remedies are a
ramp of the load over a few steps, smaller steps near the jump, or two simulations split at the jump, the second with
`timeIntegration.generalizedAlpha.computeInitialAccelerations = True`, which computes the accelerations of the new
load. `PreNewtonResidualUserFunction` is called
by the implicit Runge-Kutta solvers before each residual of all stages, with the time of the end of the step.

`mbs.SetPreStageUserFunction(function)`, `function(mbs, t)`, is called with the time of each stage before the system
is evaluated there: at each stage of the explicit and the implicit Runge-Kutta solvers, before each residual of
generalized-alpha, the trapezoidal and the static solvers, and at the end of each step. A load or a target set there
follows the stage times, and the solvers keep their order. It is called several times per step and per Newton
iteration, so it should only compute the values from $t$. A constraint offset set there has still no time
derivative; a prescribed constraint keeps `offsetUserFunction` with `offsetUserFunction_t`.

### Error estimates and automatic step size

With `timeIntegration.automaticStepSize = True` the step size follows the controller of {ref}`sec-explicitsolver`,
with the tolerances `absoluteTolerance` and `relativeTolerance` and the error norm of the explicit solvers. The
error of a step comes from the converged stages, without a further solve; `timeIntegration.errorEstimate` selects it
:

- `'oneStep'`: the trapezoidal rule of the first and the last stage against the solution of the method,
  $\ev_q = \qv_1 - (\qv_0 + \frac h 2 (\mathbf{V}_1 + \mathbf{V}_s))$, and the same for the velocities with the stage
  accelerations. It estimates the local error of the trapezoidal rule, order 3. For `TrapezoidalGGL`, which is the
  trapezoidal rule, the estimate is $\ev_q = \frac{h^2}{12} (\ddot \qv_1 - \ddot \qv_0)$ for the positions, and for
  the velocities the second difference of the mean accelerations $(\dot \qv_1 - \dot \qv_0)/h$ of the last three
  steps (the end accelerations alternate from step to step with constraints, their means do not).
- `'twoSteps'`: the quadrature of the method against the integral of the polynomial through the stage velocities of
  the previous and of this step - for the Lobatto methods five values, for `Radau3` four, for `Radau5` six. It estimates the local
  error of the method itself, of the order of the method plus one (for Lobatto with equal steps
  $\ev_q = \frac h {180} (\mathbf{V}_{-2} - 4 \mathbf{V}_{-1} + 6 \mathbf{V}_0 - 4 \mathbf{V}_1 + \mathbf{V}_2)$, Simpson's error); the first step, without a
  previous one, uses the one-step estimate. The stage accelerations of a constrained system are of order 2 only, so
  the velocities enter the error only without constraints.
- `'default'`: `twoSteps` for the Runge-Kutta methods, `oneStep` for `TrapezoidalGGL`.

The stages of one step alone cannot estimate an error of order 4: three stage values determine a quadratic, which
Simpson's rule integrates exactly. With `'oneStep'` the Lobatto methods therefore take about the steps of the
trapezoidal rule and end with errors far below the tolerance; `'twoSteps'` takes 4 to 23 times fewer steps for the
same tolerance.

```python
simulationSettings.timeIntegration.automaticStepSize = True
simulationSettings.timeIntegration.absoluteTolerance = 1e-6
simulationSettings.timeIntegration.relativeTolerance = 1e-6
mbs.SolveDynamic(simulationSettings, solverType=exu.DynamicSolverType.LobattoIIIA4)
```

(sec-solver-convergence)=
## Convergence and efficiency of the dynamic solvers

The figures of this section are computed by `python/testing/solverConvergenceFigures.py` on the small models of
`python/TestModels/modelLibrary.py`. To repeat the study, run this script in a checkout of the repository; the
option `--replot` draws the figures again from the stored results `solverStudy.json`. Each solver runs with the steps $2 h_0, h_0, \ldots, h_0/16$, where
$h_0$ is the step of the model's fast run; the spatial slider-crank, whose errors reach the floor early, also with
$4 h_0, \ldots, 32 h_0$ in its own figure (option `--coarse`). The error is taken at the end time per group of coordinates - the ODE2
coordinates, their velocities, the ODE1 coordinates and the algebraic coordinates (the Lagrange multipliers) - as the L2 norm of the
difference to a reference solution, divided by the L2 norm of the group in the reference. The reference is
`LobattoIIIC4GGL` (`RK67` without constraints) at $h_0/128$, extrapolated by Richardson. Its Lagrange multipliers are
computed from the positions and velocities at the end, by the equations at acceleration level
$\Mm \ddot \qv + \Cm_q\tp \tlambda = \fv$, $\Cm_q \ddot \qv = -(\Cm_q \dot \qv)_q \dot \qv - \ldots$, with
$(\Cm_q \dot \qv)_q$ by numerical differentiation, the solve of the initial accelerations; these multipliers agree to
about $10^{-12}$ whichever solver gave the end state. The Newton tolerances are
`relativeTolerance` $10^{-10}$ and `absoluteTolerance` $10^{-10}$, which set the floor of about $10^{-12}$ that the
methods of order 4 reach. The CPU time is that of `SolveDynamic` on one core, the smallest of three runs; for models
this small it includes a share of fixed costs.

(fig-solver-convergence-mean)=
```{figure} /docs/figures/solverStudy/convergence_mean.*
:width: 100%

The mean convergence of the implicit solvers over the models of the following figures: at each relative step
$h/h_0$ the geometric mean of the relative errors of all models that have the group; a mean is left out where a
solver failed on one of the models (`TrapezoidalIndex2` at the larger steps)
```

{numref}`fig-solver-convergence-mean` shows the orders of {ref}`sec-solver-overview`: 2 for the Newmark-type
solvers and `TrapezoidalGGL`, 3 for `Radau3`, 4 for the Lobatto solvers and 5 for `Radau5` in the ODE2 coordinates,
their velocities and the ODE1 coordinates; the
Lagrange multipliers converge with order 2, with `Radau5` with order 3, with errors 10 to 100 times smaller in the Lobatto and
Radau solvers than in generalized-alpha. The orders measured between $h_0$ and $h_0/4$ on the single models are 1.95 to
2.0 for generalized-alpha, 3.99 to 4.0 for `LobattoIIIA4`, 2.87 to 3.0 for `Radau3` and 4.97 to 4.98 for `Radau5`, the same within 0.1 for the
velocities, on the models where the errors of these solvers stay above the floor.

```{warning}
**The error of the algebraic coordinates grows again at very small steps.** The Lagrange multipliers a solver computes
in the step contain the rounding of the position constraints, about $\varepsilon |\qv|$, divided by $h^2$. Their error
therefore falls with the step down to a minimum and then rises, a "V" over the step size in
{numref}`fig-solver-convergence-algebraic`: down to $h \approx 10^{-4}$ on these models, at errors of $10^{-9}$ to $10^{-5}$.
This holds for all solvers with the position constraints in the step, `Radau5` and `LobattoIIIA4` included.
`LobattoIIIC4GGL` and, mostly, `TrapezoidalGGL`, which fix the velocity constraints at each stage, do not show it.
Positions and velocities are not affected. Do not take reference values of the algebraic coordinates, or forces of
constraints, from a study that refines the step further than this minimum.
```

(fig-solver-convergence-algebraic)=
```{figure} /docs/figures/solverStudy/convergence_algebraic.*
:width: 100%

The relative error of the algebraic coordinates down to the step $h_0/128$, against the multipliers at acceleration
level: all solvers reach a minimum and rise again at small steps, except `LobattoIIIC4GGL`
```

(fig-solver-efficiency-mean)=
```{figure} /docs/figures/solverStudy/efficiency_mean.*
:width: 70%

Mean efficiency of the implicit solvers: the geometric mean over the models of the relative error of the ODE2
coordinates against that of the CPU time, relative to generalized-alpha with the step $h_0$; the points are the
steps $2 h_0 \ldots h_0/16$
```

A step costs about 1.3 to 3.4 (`TrapezoidalGGL`), 2 to 3.5 (`LobattoIIIA4`, `Radau3`), 3.4 to 9 (`Radau5`) and 3.5 to 22 (`LobattoIIIC4GGL`) times a step of
generalized-alpha. The higher order pays off nevertheless, {numref}`fig-solver-efficiency-mean`: at 1.6 times the
CPU time of generalized-alpha with $h_0$, `LobattoIIIA4` with $2 h_0$ has a 590 times smaller error, and `Radau5` with $2 h_0$, at 3.1 times, a 15000 times smaller one; below a
relative error of about $10^{-4}$ it is the most efficient of these solvers on these models. Generalized-alpha remains the choice where the accuracy of
the order 2 suffices, where its numerical damping is wanted, and for models with contact, friction or other
discontinuities, whose errors do not follow the order of a method anyway.

(fig-solver-efficiency-models)=
```{figure} /docs/figures/solverStudy/efficiency_models.*
:width: 100%

Error against CPU time on four models with constant steps $2 h_0 \ldots h_0/16$; the explicit solvers only on the
kinematic tree, which has no constraints
```

(fig-solver-efficiency-adaptive)=
```{figure} /docs/figures/solverStudy/efficiency_adaptive.*
:width: 100%

Error against CPU time on the same models with automatic step size, for the tolerances
$10^{-2} \ldots 10^{-10}$ (`absoluteTolerance` = `relativeTolerance`), the error estimate `'default'`
```

With automatic step size, {numref}`fig-solver-efficiency-adaptive` against {numref}`fig-solver-efficiency-models`,
the Runge-Kutta solvers with the estimate `twoSteps` reach the accuracy of their constant steps for about the same
CPU time, or less where the motion allows larger steps. Their errors decrease with the tolerance; the tolerance
bounds the error of a step, so the relative error at the end lies 10 to 200 times above it. At the largest tolerances the step is limited by its maximum, a tenth of the simulated time,
and the error no longer grows. `TrapezoidalGGL`, with the estimate `oneStep`, lies on its own curve.
Without constraints, the explicit `DOPRI5` is the most efficient solver as long as the step is not limited by
stability, as on the kinematic tree.

(fig-solver-convergence-explicit)=
```{figure} /docs/figures/solverStudy/convergence_explicit.*
:width: 80%

The explicit solvers with constant steps on the models without constraints, against generalized-alpha and `LobattoIIIA4`:
`ExplicitEuler` order 1, `ExplicitMidpoint` order 2, `RK44` and `RK67` orders 4 and 6 down to the floor of the reference;
`VelocityVerlet` has order 1 on these models, whose forces depend on the velocities (a damper, PD control), and has
order 2 only for conservative systems
```

The errors of the single models, the groups of coordinates in subplots:

```{figure} /docs/figures/solverStudy/convergence_nPendulum.*
:width: 80%

A pendulum of four mass points on distance constraints
```

```{figure} /docs/figures/solverStudy/convergence_rigidBodyJoints.*
:width: 80%

A chain of three rigid bodies (Euler parameters) on revolute joints
```

```{figure} /docs/figures/solverStudy/convergence_rigidBodySpringDampers.*
:width: 80%

The same chain on rigid body spring-dampers; its algebraic coordinates, the multipliers of the Euler parameter
constraints, are zero in the exact solution - neither the mass matrix nor the forces act along the Euler parameters -
so they have no relative error and are not shown (#3311)
```

```{figure} /docs/figures/solverStudy/convergence_sliderCrank3D.*
:width: 80%

The spatial slider-crank of the IFToMM benchmark with Lie group nodes, with steps up to $32 h_0$; the errors of the
Runge-Kutta solvers reach the floor of $10^{-12}$ below $h = 10^{-3}$
```

```{figure} /docs/figures/solverStudy/convergence_kinematicTree.*
:width: 60%

A kinematic tree of three links with PD control, without constraints
```

```{figure} /docs/figures/solverStudy/convergence_FFRFreducedOrder.*
:width: 80%

A flexible pendulum, ObjectFFRFreducedOrder with four modes, on a revolute joint
```

```{figure} /docs/figures/solverStudy/convergence_genericDAE.*
:width: 100%

ObjectGenericDAE: a pendulum in Cartesian coordinates with a first order lag on an ODE1 coordinate; the ODE1
coordinate converges with the order of the solver
```

(sec-solver-recommendations)=
## Recommendations for the dynamic solvers

Which solver to take, from the study above:

- **`GeneralizedAlpha`**, the default: the general and robust method, although it usually has the lowest accuracy of these solvers. Use it for a first run if nothing is known about the
  problem, and for hard problems with possible switching behavior, where its numerical damping helps (`spectralRadius`).
- **`RK44`** with a fixed step for smooth problems without constraints, and **`VelocityVerlet`** with a fixed step for
  contact and discontinuous problems without constraints. `VelocityVerlet` is particularly interesting for conservative
  systems, like the parabolic motion of particles, which it integrates exactly. The explicit solvers are in general not
  compatible with constraints.
- **`TrapezoidalGGL`** with automatic step size for nonlinear or discontinuous problems: `timeIntegration.automaticStepSize = True`,
  and only the local error tolerance `absoluteTolerance` and `relativeTolerance` is to be adjusted.
- **`LobattoIIIA4`** and **`Radau5`** for high accuracy on mostly smooth problems, **`LobattoIIIC4GGL`** if the algebraic
  coordinates (constraint forces) have to be accurate at small steps as well. They suit convergence studies and cases where
  the influence of the numerical errors of the dynamic solver is to be reduced. See the warning on the algebraic
  coordinates in {ref}`sec-solver-convergence`.

(sec-solver-kinematic)=
## Kinematic solver

A mechanism whose motion is prescribed - a slider-crank driven at the crank, a parallel robot whose platform follows a
path - is computed by `mbs.SolveKinematic(...)` without time integration: at each time point of
`simulationSettings.kinematicSolver` (`startTime`, `endTime`, `numberOfSteps`) it computes the positions, the
velocities, the accelerations and the forces of the constraints. The motion is prescribed by **drives**, constraints
with a time function: `CoordinateConstraint` and `GenericJoint` with `offsetUserFunction`. The solver is
`exudyn.MainSolverKinematic`; its settings are `simulationSettings.kinematicSolver`
({ref}`sec-kinematicsolversettings`).

With $\xv = [\qv;\ \tlambda]$ and the residual $\mathbf{R}(\xv, t)$ of the static solver - the forces of all items and
loads, and the constraints - each time point is solved in four parts:

1. **Positions**: the Newton iteration of the static solver on $\mathbf{R}(\xv, t) = \Null$, at rest (velocities zero),
   from the positions of the previous time point extrapolated with its velocities and accelerations. The first time
   point `startTime` is solved as well, which assembles the initial configuration.
2. **Velocities**: $\mathbf{R}$ stays zero along the motion, so its time derivative vanishes,
   $\mathbf{J}\, \dot \xv = -\mathbf{R}_t$ with the Jacobian $\mathbf{J}$ of $\mathbf{R}$ at the solution.
3. **Accelerations** (`computeAccelerations`): the second time derivative of $\mathbf{R}$ along the motion vanishes as
   well, which gives $\mathbf{J}\, \ddot \xv$.
4. **Forces of the constraints** (`computeAccelerations`): the Lagrange multipliers with the inertia loads, from one
   Newton correction of the equations of motion $\Mm \ddot \qv - \fv(\qv, \dot \qv) + \Cm_q\tp \tlambda = \Null$ at the
   positions of step 1.

The derivatives of $\mathbf{R}$ by time and along the motion are central differences of fourth order with the step
`differenceTimeStep` (default $10^{-3}$ s): the error is about $(\omega h)^4/90$ for a drive of angular frequency
$\omega$, and the round-off about $10^{-16}/h^2$ relative to the forces. For drives faster than about $10$ rad/s, set
`differenceTimeStep` to about $10^{-2}/\omega$. The velocities are corrected once by the derivative along the motion,
so that a Jacobian computed by numerical differentiation does not limit them.

**Inverse dynamics.** With degree of freedom 0, the multipliers of step 4 are those of the equations of motion: the
force of a drive is the force that produces the prescribed motion. A sensor of the drive measures it as for any
constraint, as the force on its first marker; the force that the drive applies to the driven coordinate or body is
the negative:
- a `CoordinateConstraint` with the markers `[ground, joint coordinate]`: the joint torque or force is minus the
  sensor `Force`, e.g. the joint torques of a robot by `Robot.CreateRedundantCoordinateMBS`, with the joint
  coordinates prescribed on its `jointCoordinateMarkerList`, are those of `Robot.InverseDynamics`
  ([kinematicSolverRobotTest.py](../../python/TestModels/solvers/kinematicSolverRobotTest.py));
- a `GenericJoint` with the markers `[ground, crank]` and a prescribed rotation: the torque on the crank is minus
  the sensor `TorqueLocal` (in the frame of the ground marker); applied as a load to the freely rotating crank, it
  reproduces the motion ([kinematicSolverSliderCrankTest.py](../../python/TestModels/solvers/kinematicSolverSliderCrankTest.py)).

The joints measure their reaction forces in the same way.

**Actuators away from the prescribed motion.** The motion may be prescribed where no actuator acts - the angle of a
crane boom moved by a hydraulic cylinder, the pose of the platform of a parallel robot moved by its legs. Such
constraints are **servo constraints**: they determine the motion, but their multipliers are no forces of the model.
The actuators are loads whose load vector gives the direction and the unit, and whose magnitudes $\uv$ are unknown;
with the structural constraints $\Cm_s$ (all others) the equations of motion

$$
  \Mm \ddot \qv - \fv + \Cm_{s,q}\tp \tlambda_s = \Bm \uv
$$

are solved by least squares for $\tlambda_s$ and $\uv$, at the state of each time point. A column of $\Bm$ is the
change of the forces when the load vector of an actuator goes from zero to its value, so a load user function must be
linear in the load vector it receives, e.g. its first component times the current direction of the cylinder.
`SolveKinematic(..., actuators=[loads], servoConstraints=[constraints])` returns `'actuatorLoads'` (one row per time
point) and `'actuatorResidual'`, zero when the actuators produce the motion; during the run, `mbs.sys['actuatorLoads']`
holds the result of the current time point for sensors and graphics. `mbs.ComputeActuatorLoads(actuators,
servoConstraints)` does the same for the current state. The kinematic run applies the actuator loads with their load
vectors as given, which matters only for flexible components; dense matrices.
Test: [actuatorLoadsCraneTest.py](../../python/TestModels/solvers/actuatorLoadsCraneTest.py), the cylinder force of a luffing
crane against the moment balance and a forward simulation; example:
[parallelMechanismActuatorLoads.py](../../python/Examples/parallelMechanismActuatorLoads.py), a planar parallel robot
with three legs, with sliders and scopes.

**Flexible components.** A coordinate that no drive prescribes and that is held by a stiffness - a spring, a flexible
body - follows the static equilibrium of the forces (quasi-static); its velocities and accelerations are the time
derivatives of this equilibrium. The forces of step 4 are then kineto-static: they contain the inertia loads, and the
deflection of the flexible coordinates under them to first order, which is not added to the positions.
Velocity-dependent forces (dampers) act in step 4, not on the positions.

**What it refuses.**
- A coordinate held by neither a constraint nor a stiffness (a degree of freedom without a drive) makes $\mathbf{J}$
  singular: the solver stops at the first time point with the coordinate; `SolveKinematic` names the degree of freedom.
- Redundant constraints: `SolveKinematic` raises `exudyn.ModelError` with their number (`checkDegreeOfFreedom`, by
  `mbs.ComputeSystemDegreeOfFreedom`, dense).
- Constraints at velocity level (a rolling disc) do not determine positions; the solver raises at its start.
- A dead point of the mechanism, or a drive beyond the reach of the mechanism: the solver stops with its time; the
  solution file and the sensors hold the time points before. The time points form a fixed grid, without step reduction.

**Outputs.** The state of each time point - coordinates, velocities, accelerations and the multipliers - goes to the
sensors, the solution file (with `solution.file.exportSettings.velocities`, `accelerations`, `algebraicCoordinates`)
and the renderer; the sensors and the solution file write at the first time point after each multiple of their write
period (`solution.sensors.writePeriod`, `solution.file.writePeriod`, default 0.01 s); the period 0 writes every time
point. `SolveKinematic(mbs, simulationSettings, outputs=[...])` returns every time point and, for the
`outputs` - sensor numbers, or dicts with `'marker'` and `'variableType'` of `mbs.GetMarkerOutput`, e.g. the
`Acceleration` of a point of a link - an array with one column per component:

```python
settings = exu.SimulationSettings()
settings.kinematicSolver.endTime = 2
settings.kinematicSolver.numberOfSteps = 100
result = mbs.SolveKinematic(settings, outputs=[{'marker': mSlider, 'variableType': exu.OutputVariableType.Position},
                                               sDriveForce])
#result['time'], result['outputs'], result['outputNames']
```

**Transmission ratios.** With `drives=[...]` - constraint numbers with an `offsetUserFunction` or a scalar `offset`,
or dicts `{'constraint': n, 'component': k}` for the row $k$ of a constraint with several equations, e.g. the
rotation about $z$ of a `GenericJoint` with $k = 5$ - `SolveKinematic` returns `'transmissionRatios'`, the velocity of
each output channel per unit rate of the offset of each drive (time points $\times$ channels $\times$ drives), and
`'driveNames'`. They follow from the Jacobian of the positions with a unit rate of one drive and the others at rest,
also with flexible components; channels that are no velocity (`Velocity`, `AngularVelocity`, `AngularVelocityLocal`,
`Coordinates_t` of markers or sensors) get NaN. For a slider-crank, the ratio of the slider velocity to the crank
speed is $\mathrm{d}x/\mathrm{d}\varphi$; for a serial arm with its joint angles as drives, the ratios of the tip
velocity are the columns of its Jacobian ([kinematicSolverTransmissionTest.py](../../python/TestModels/solvers/kinematicSolverTransmissionTest.py)).

Examples: [kinematicSolverRigidMechanism.py](../../python/Examples/kinematicSolverRigidMechanism.py), a four-bar
linkage, and [kinematicSolverFlexibleMechanism.py](../../python/Examples/kinematicSolverFlexibleMechanism.py), a
slider-crank with a flexible rod, both with sliders and scopes in the render window; the test models
[kinematicSolverMassPointTest.py](../../python/TestModels/solvers/kinematicSolverMassPointTest.py),
[kinematicSolverSliderCrankTest.py](../../python/TestModels/solvers/kinematicSolverSliderCrankTest.py) and
[kinematicSolverCompliantTest.py](../../python/TestModels/solvers/kinematicSolverCompliantTest.py).

(sec-solver-analysis)=
## Analysis of a system

Besides its motion, Exudyn computes what a model does in general: its degrees of freedom, its linearized equations
and eigenvalues, transfer functions and the response to random excitation, modal measures, nonlinear dynamics,
rotordynamics and ride comfort. The matrices and numbers of one system at one state are the `mbs.Compute...`
functions of `exudyn.solver`; the procedures built on them are in the package `exudyn.analysis`, one module per kind
of analysis - {ref}`nonlinear <sec-module-analysis.nonlinear>`, {ref}`modal <sec-module-analysis.modal>`,
{ref}`linear <sec-module-analysis.linear>`, {ref}`comfort <sec-module-analysis.comfort>` and
{ref}`rotordynamics <sec-module-analysis.rotordynamics>` -, whose functions are also imported from the package,
`from exudyn.analysis import ComputeLinearStateSpace`. The modules modal, linear and rotordynamics need SciPy. Their
results are dicts with fixed keys; frequencies are in Hz with the unit in the name (`frequenciesHz`), the speed of a
rotor and the frequency $\omega$ of the nonlinear methods in rad/s. Repeated runs of a model over parameters and
optimization are in `exudyn.processing`, see {ref}`sec-parametervariation`.

(sec-solver-dof)=
### Degrees of freedom of a system

`mbs.ComputeSystemDegreeOfFreedom(verbose=True)` gives the number of ODE2 coordinates, of the constraints, of the
redundant constraints and of the constraints that act on algebraic variables only, and from them the degree of
freedom by the extended Grübler-Kutzbach criterion of {ref}`sec-theory-dof`, from the rank of the constraint
Jacobian at the initial state. Redundant constraints make the multipliers not unique; the kinematic solver
({ref}`sec-solver-kinematic`) needs a degree of freedom of zero. Test models
[bricardMechanism.py](../../python/TestModels/rigidBodies/bricardMechanism.py) and
[mainSystemExtensionsTests.py](../../python/TestModels/system/mainSystemExtensionsTests.py), example
[fourBarMechanism3D.py](../../python/Examples/fourBarMechanism3D.py).

(sec-solver-linearizedsystem)=
### Linearized system and eigenvalues

`mbs.ComputeLinearizedSystem(...)` gives the matrices of the ODE2 equations linearized at the initial state,
```{math}
  \Mm \Delta \ddot \qv + \Dm \Delta \dot \qv + \Km \Delta \qv = \Null,
```
from the Jacobians the solvers compute, or with `computeAtStaticEquilibrium=True` at the static equilibrium of the
loads, which `SolveStatic` computes first, with the stiffness of all loads and of the reaction forces (e.g. of a
pendulum under gravity). At the initial state the loads are not applied, so constant loads give no stiffness; loads
with a user function and the couplings they add are included. With `projectIntoConstraintNullspace=True` the
constraints are eliminated by the null space $\mathbf{N}$ of their Jacobian, $\qv = \qv_0 + \mathbf{N}\tp \mathbf{z}$,
and the matrices are those of the coordinates $\mathbf{z}$, e.g. $\mathbf{N} \Mm \mathbf{N}\tp$; the basis
$\mathbf{N}$ is not unique. `useSparseMatrices=True` gives sparse matrices for large systems without constraints.

`mbs.ComputeODE2Eigenvalues(...)` computes the eigenvalues and eigenvectors of these matrices: undamped, or with the
damping and gyroscopic terms complex (`computeComplexEigenvalues=True`), dense, or sparse for the lowest ones of a
large system, as frequencies in Hz with `convert2Frequencies=True`. Test models
[computeODE2EigenvaluesTest.py](../../python/TestModels/analysis/computeODE2EigenvaluesTest.py),
[computeODE2AEeigenvaluesTest.py](../../python/TestModels/analysis/computeODE2AEeigenvaluesTest.py),
[complexEigenvaluesTest.py](../../python/TestModels/analysis/complexEigenvaluesTest.py) and
[linearizedSystemLoadsTest.py](../../python/TestModels/analysis/linearizedSystemLoadsTest.py), examples
[nMassOscillatorEigenmodes.py](../../python/Examples/nMassOscillatorEigenmodes.py) and
[solverFunctionsTestEigenvalues.py](../../python/Examples/solverFunctionsTestEigenvalues.py).

(sec-solver-linearizedmotion)=
### Linearization about a steady motion

`mbs.ComputeLinearizedSystem` and `mbs.ComputeODE2Eigenvalues` linearize about a state at rest, a static equilibrium
or the initial state. A vehicle, a bicycle or a rolling disc at constant speed is in a **steady motion**: its
coordinates change, but its coordinate velocities are constant, and its stability follows from the equations
linearized about that motion. `mbs.ComputeLinearizedMotion(...)` computes their eigenvalues for the motion given by the
initial state, also with constraints on velocity level (nonholonomic, e.g. `ObjectJointRollingDisc`). The rotations
are given by Tait-Bryan angles (`NodeType.RotationRxyz`) or rotation vectors, whose velocities are constant in a
steady rotation; Euler parameters are not.

With the right-hand side $\fv(\qv, \dot \qv)$ of the ODE2 equations, the constraints $\gv(\qv, \dot \qv)=\Null$ at the
level of each constraint and the reaction forces $\tlambda_0$ of the motion, by least squares from
$\fv = \Cm\tp \tlambda_0$ with the transposed constraint Jacobian $\Cm\tp$, the variations $\Delta\qv$, $\Delta\dot\qv$,
$\Delta\tlambda$ fulfill
```{math}
  \Mm \Delta \ddot \qv + \Dm \Delta \dot \qv + \Km \Delta \qv + \Cm\tp \Delta \tlambda = \Null, \quad
  \Gm_q \Delta \qv + \Gm_v \Delta \dot \qv = \Null,
```
with
```{math}
  \Km = -\frac{\partial \fv}{\partial \qv} + \frac{\partial (\Cm\tp \tlambda_0)}{\partial \qv}, \quad
  \Dm = -\frac{\partial \fv}{\partial \dot \qv}, \quad
  \Gm_q = \frac{\partial \gv}{\partial \qv}, \quad \Gm_v = \frac{\partial \gv}{\partial \dot \qv},
```
all by central differences of the residuals the solver evaluates. $\Km$ contains the stiffness of the reaction forces,
$\Dm$ the gyroscopic terms. The descriptor system in $(\Delta\qv, \Delta\dot\qv, \Delta\tlambda)$ is reduced in two
stages:

- **the cyclic coordinates** are left out: the position directions $\sv$ without stiffness,
  $\Km \sv + \Cm\tp \tmu = \Null$, that fulfill $\Gm_q \sv = \Null$ - e.g. the translation of the vehicle, the rotation
  of its wheels, and at rest also its heading;
- **the neighbouring steady motions** are left out: the zero eigenvalues of the reduced system, e.g. a slightly
  different speed or heading.

The multipliers that act on no coordinate, e.g. that of a free axis of a `GenericJoint`, are left out as well. The
ranks of both stages are decided on the matrices scaled by blocks - stiffness, mass and constraints, which differ by
many orders of magnitude in a stiff system such as a reduced flexible body.

The eigenvalues left decide the stability of the motion; the infinite eigenvalues of the constraints are left out. A
warning is given if the initial state is not a steady motion (its accelerations do not vanish) or does not fulfill the
constraints. The matrices are dense, which suits small systems. The test model `bicycleLinearizationTest.py` computes
the eigenvalues of the benchmark bicycle of Meijaard et al. 2007 over its speed and agrees with the benchmark to
$10^{-10}$.

(sec-solver-linearanalysis)=
### Linear analysis: state space, frequency response and random response

`exudyn.analysis.ComputeLinearStateSpace(mbs, inputs, outputs, ...)` gives the linear model of a system from loads to
measured quantities, linearized as `ComputeLinearizedSystem` at the initial state or at the static equilibrium, the
constraints eliminated by their null space:
```{math}
  \Mm_z \ddot{\mathbf{z}} + \Dm_z \dot{\mathbf{z}} + \Km_z \mathbf{z} = \mathbf{B}_z \mathbf{u}, \quad
  \mathbf{y} = \mathbf{C}_p \mathbf{z} + \mathbf{C}_v \dot{\mathbf{z}},
```
and the state space $\dot{\mathbf{x}} = \mathbf{A}\mathbf{x} + \mathbf{B}\mathbf{u}$,
$\mathbf{y} = \mathbf{C}\mathbf{x} + \mathbf{D}\mathbf{u}$ with $\mathbf{x} = [\mathbf{z}, \dot{\mathbf{z}}]$, or
with `numberOfModes` in the lowest undamped modes, mass-normalized, optionally with modal damping ratios.

- An **input** is a load; its load vector gives the direction and the unit of the input $u_i$, and it is zero at the
  linearization point. The column of $\mathbf{B}_z$ is the change of the generalized forces by the load.
- An **output** is a sensor or a marker with an output variable type, with selected components, as the outputs of
  `mbs.SolveKinematic`; $\mathbf{C}_p$ and $\mathbf{C}_v$ are central differences by the coordinates and the
  velocities. With `'derivative'` 1 or 2 an output is its velocity or acceleration in the linear model, e.g. the
  acceleration of a position, with the feedthrough $\mathbf{D}$ of the inputs.
- The basis of the null space is not unique, but the transfer functions are.

`ComputeFrequencyResponse(stateSpace, frequenciesHz)` gives the transfer functions
$\mathbf{H}(f) = \mathbf{C}(\mathrm{j}\omega\mathbf{I} - \mathbf{A})^{-1}\mathbf{B} + \mathbf{D}$, $\omega = 2\pi f$,
with magnitude and phase; `exudyn.plot.PlotFrequencyResponse` draws them as a Bode plot.
`ComputePSDResponse(frequencyResponse, inputPSD)` gives the response to stationary random inputs, the power
spectral densities $\mathbf{S}_{yy}(f) = \mathbf{H}(f)\,\mathbf{S}_{uu}(f)\,\mathbf{H}(f)^H$ of the outputs for
uncorrelated or correlated inputs and their RMS values $\sqrt{\int S_{yy,ii}\,df}$, all PSDs one-sided. Test model
[linearStateSpaceTest.py](../../python/TestModels/analysis/linearStateSpaceTest.py): an oscillator against the analytic
transfer function and the RMS value under white noise, two masses in the coordinates and in the modes, a pendulum
at its static equilibrium.

(sec-solver-modaltools)=
### Modal tools

`exudyn.analysis.modal` works on matrices and modes, dense or sparse, from `ComputeLinearizedSystem`, from a
`FEMmodel` or from elsewhere:

- `ComputeMAC`: the modal assurance criterion between two sets of modes, mass-weighted on request;
- `ComputeModalMasses`: participation factors and effective modal masses for rigid-body directions;
- `CheckMassOrthogonality`: the largest off-diagonal entry of the modal mass matrix;
- `ComputeModalDampingMatrix`: the Rayleigh damping $\alpha \Mm + \beta \Km$, corrected in the given modes so that
  each has its damping ratio $\zeta_i$ exactly, while the other modes keep
  $\zeta_{\mathrm{R},i} = \alpha/(2\omega_i) + \beta\omega_i/2$;
- `TrackModes`: the order of modes that continues those of a neighbouring parameter value, by the largest MAC;
- `PairModes`: the pairs of computed and measured modes, by the MAC of measured mode shapes or by the frequency.

The `FEMmodel` has methods of the same names on its mesh and modes, and the reduced bodies take damping ratios, see
{ref}`sec-theory-cms-modaltools`. Test models
[femModalToolsTest.py](../../python/TestModels/fem/femModalToolsTest.py) and
[modalDampingTest.py](../../python/TestModels/ffrf/modalDampingTest.py).

(sec-solver-nonlineardynamics)=
### Nonlinear dynamics

`exudyn.analysis.nonlinear` analyses nonlinear dynamics, by simulation and by continuation, with a parameter set by
a function `SetParameter(mbs, value)`:

- `BifurcationDiagram`: the Poincaré section values of a sensor over a parameter, by simulation;
- `LargestLyapunovExponent`: whether a motion is chaotic;
- `ContinuationOfEquilibria`: a branch of static equilibria with its stability, folds and Hopf points, and
  `FirstLyapunovCoefficient`, whether a Hopf point is super- or subcritical;
- `PeriodicSolution` (shooting) and `HarmonicBalance`: periodic solutions with their Floquet multipliers, and
  `ContinuationOfPeriodicSolutions`, `ContinuationOfHarmonicBalance`: their branches over a parameter or the
  frequency, also the unstable ones, e.g. the frequency response of a nonlinear oscillator.

Test models [bifurcationDiagramTest.py](../../python/TestModels/analysis/bifurcationDiagramTest.py),
[lyapunovExponentTest.py](../../python/TestModels/analysis/lyapunovExponentTest.py),
[continuationEquilibriaTest.py](../../python/TestModels/analysis/continuationEquilibriaTest.py),
[hopfBifurcationTest.py](../../python/TestModels/analysis/hopfBifurcationTest.py),
[periodicSolutionsTest.py](../../python/TestModels/analysis/periodicSolutionsTest.py) and
[harmonicBalanceTest.py](../../python/TestModels/analysis/harmonicBalanceTest.py), example
[frictionBeltChaos.py](../../python/Examples/frictionBeltChaos.py).

(sec-solver-rotordynamics)=
### Rotordynamics

`exudyn.analysis.rotordynamics` analyses a rotor modelled in an `mbs` - rigid bodies, beams or reduced flexible
bodies on joints, bearings or spring-dampers - over its speed, set by a function `SetSpeed(mbs, speed)`. Each speed
is linearized about the steady rotation by `mbs.ComputeLinearizedMotion` ({ref}`sec-solver-linearizedmotion`), so the
rotations of the rotor are given by Tait-Bryan angles or rotation vectors:

- `ComputeCampbellDiagram`: the eigenfrequencies, damping ratios and whirl directions over the speed, the modes
  tracked across crossings; `exudyn.plot.PlotCampbellDiagram` draws it with the order lines; a reduced flexible
  body whose frame turns with the rotor has the frequencies of the turning frame, which `rotatingFrameBody` maps to
  the fixed frame by the circumferential harmonic of each mode;
  `ComputeCampbellDiagramFromMatrices` does the same for given mass, stiffness and gyroscopic matrices, e.g. of a
  `FEMmodel`;
- `ComputeCriticalSpeeds`: the speeds at which an eigenfrequency crosses an order line;
- `ComputeStabilityThreshold`: the lowest speed at which the steady rotation becomes unstable, e.g. by internal
  damping;
- `ComputeSteadyMotion`: the state of a spinning flexible rotor deformed by its centrifugal loads, about which
  `ComputeCampbellDiagram(steadyMotion=True)` linearizes;
- `ComputeUnbalanceResponse`: the response to unbalances over the speed by harmonic balance, also of nonlinear
  bearings, through the folds of the branch.

Test models [rotordynamicsTest.py](../../python/TestModels/analysis/rotordynamicsTest.py),
[rotorUnbalanceTest.py](../../python/TestModels/analysis/rotorUnbalanceTest.py),
[flexibleRotorSteadyMotionTest.py](../../python/TestModels/analysis/flexibleRotorSteadyMotionTest.py) and
[ffrfRotorCampbellTest.py](../../python/TestModels/analysis/ffrfRotorCampbellTest.py), a reduced rotor whose frequencies are
those of its rotating frame, mapped to the fixed frame ({ref}`sec-theory-cms`); rotors simulated in the
examples [lavalRotor2Dtest.py](../../python/Examples/lavalRotor2Dtest.py),
[rigidRotor3DFWBW.py](../../python/Examples/rigidRotor3DFWBW.py) and
[flexibleRotor3Dtest.py](../../python/Examples/flexibleRotor3Dtest.py).

(sec-solver-comfort)=
### Ride comfort by ISO 2631-1

`exudyn.analysis.ComputeISO2631Comfort(acceleration, ...)` evaluates the whole-body vibration of a seated person by
ISO 2631-1 from the accelerations at the seat over time, e.g. the stored data of a sensor, for the health, the
comfort or motion sickness. Each axis is weighted in the frequency domain by the weighting $W(f)$ of the standard -
Wk for the vertical, Wd for the horizontal axes, Wf for motion sickness -, the product of the band-limiting high-pass
and low-pass filters, the acceleration-velocity transition and the upward step of its Annex A. From the weighted
signal $a_w(t)$ follow the weighted RMS value $a_w$ per axis, the total value
$a_v = \sqrt{\sum_i (k_i a_{w,i})^2}$ with the factors $k_i$ of the evaluation, the vibration dose value
$\mathrm{VDV} = (\int a_w^4\,dt)^{1/4}$, the maximum transient vibration value (the largest running RMS value over
1 s) and the crest factor. `ISO2631Weighting(frequenciesHz, weighting)` gives $W(f)$, also for the PSD of an
acceleration from `ComputePSDResponse`, $a_w = \sqrt{\int |W(f)|^2 S_{aa}(f)\,df}$. Test model
[iso2631ComfortTest.py](../../python/TestModels/analysis/iso2631ComfortTest.py): a simulated seat, sines against the analytic
values, and a random signal from the time signal and from its PSD.

## Optimization and parameter variation

The real benefit of powerful multi-body simulation emerges only if combined with modern but also simple analysis and evaluation methods.
Therefore, Exudyn has been integrated into the Python language, which offers a virtually unlimited number of methods of post-processing, evaluation and optimization.
In this section, two methods that are directly integrated into Exudyn are revisited.

Both write their results to the file given as `resultsFile` while they run, and such a run is
usually long. `python -m exudyn monitor --last` shows that file as it grows, see
{ref}`sec-resultsmonitor`.

(sec-parametervariation)=
### Parameter variation

Parameter variation is one of the simplest tools to evaluate the dependency of the solution of a problem on certain parameters. This usually requires the computation of an objective (goal, result) value for a single computation (e.g, some error norm, maximum vibration amplitude, maximum stress, maximum deflection, etc.) for every computation. Furthermore, it needs to be run for a set of parameters, e.g., using a `for` loop.
While this could be done manually in Exudyn , it is recommended to use built-in functions, which simplify evaluation and postprocessing and directly enable parallelization.
The according function `ParameterVariation(...)`, see {ref}`sec-processing-parametervariation`, performs a set of multi-dimensional parameter variations using a dictionary that describes the variation of parameters. See also `parameterVariationExample.py` in the `Examples` folder for a simple example showing a 2D parameter variation. The function `ParameterVariation(...)` requires the `multiprocessing` Python module which enables simple multi-threaded parallelism and has been tested for up to 80 cores on the LEO4 supercomputer at the University of Innsbruck, achieving a speedup of 50 as compared to a serial computation.

(sec-optimization)=
### Genetic optimization

In engineering, we often need to find a set of unknown, independent parameters $\xv \in \Rcal^n$, $\xv$ being denoted as design variables and $\Rcal^n$ as design space. Sometimes, the design space is further subjected to constraints $\gv(\xv)=0$ as well as inequalities $\hv(x) \le 0$, which are not considered here. For simple solutions for constrained optimization problems using penalty methods, see the introductory literature [Kiusalaas2013].

Optimization problems are written in general in the form

$$
  \min\limits_{\xv} f(\xv), \quad \xv \in \Rcal^n \, ,
$$
where $f(\xv)$ denotes the *objective function* (=*fitness function*). If we would like to maximize a function $\bar f(\xv)$, simply set $f(\xv)=-\bar f(\xv)$.

In engineering, the optimization problem could seek model parameters, e.g., the geometric dimensions and inertia parameters of a slider crank mechanism, in order to achieve smallest possible forces at the supports.
Another example is the identification of unknown physical parameters, such as stiffness, damping of friction. This can be achieved by comparing measurement and simulation data (e.g., accelerations measured at relevant parts of a machine). Lets assume that $\epsilon(t)$ is an error computed in every time step of a computation, then we can set the objective (=fitness) function, e.g., as

$$
  f(x) = \frac 1 T \sqrt{\int_{t=0}^T \epsilon(t)^2 dt}
$$
as the integral over the error $\epsilon$ between measurement and simulation data.
In general, a parameter variation would be sufficient to compute sufficient computations for all combinations within the design space, however, a 3D design space with 100 variations into every direction (e.g., varying the unknown damping coefficient between 1 and 100, etc.) would already require 1000.000 computations, which in an ideal case of 1 second/computation leads to almost 2 weeks of computation time.

As an alternative stochastic methods can be use to compute only the objective function for a smaller set of randomly generated design variables, which usually show regions with better parameters (lower $f$) in scatter plots.

**Genetic algorithms**[Goldberg1989; Whitley1994] can significantly reduce the necessary amount of objective function evaluations in order to perform the optimization. Genetic identification algorithms have been already successfully applied to multibody system dynamics[Eder2014].

The general structure of a (canonical) genetic algorithm is depicted in {numref}`fig-geneticoptimization`.

(fig-geneticoptimization)=
```{figure} /docs/figures/geneticOptimization.*
:width: 300

Basic solver flow chart genetic algorithm / optimization.
```

For details, see the cited literature. Here, we focus on the implementation of the function
`GeneticOptimization(...)`, see {ref}`sec-processing-geneticoptimization`.
The initial population (step 1) is created with `initialPopulationSize` individuals with uniformly distributed random design variables $[\xv_0, \ldots, \xv_{n_{pi}-1}]$  ($\xv_i=[x_{i0}, x_{i1}, \ldots]$ being a set of genes, with single genes $x_{i0}$, $x_{i1}$, ...) in the search space, which is given in the dictionary `parameters`. Herafter (steps 2-6), we iteratively process a population for a certain `numberOfGenerations` generations.

In step 3, the surviving individuals $S_s$ with best fitness (smallest value from evaluation of `objectiveFunction`) are selected and considered further in the optimization. If the `distanceFactor` is used, the surviving individuals must be located within a certain distance (measured relative to the range of the search space) to all other surviving individuals. This option guarantees the search within several local minima, while a conventional search often converges to one single minimum.
Crossover (step 4)  is performed using a crossover of all available parameters of two randomly selected parents when generating children from the surviving individuals. The crossover of genes is performed only for a part of the new population, defined by `crossoverAmount`.

Finally, in step 5, we apply mutation to all genes, which extends the search to the surrounding design space of the individuals created by crossover. The mutation could be performed by means of certain distribution functions in order to focus on the currently best search regions. However, in the current implementation of `GeneticOptimization(...)` we simply use a uniform random variable to distribute the genes over a certain percentage of the design space, which is reduced in every generation defined by the `rangeReductionFactor` $r_r$. This allows us to restrict further search to a smaller subregion of the design space and in general allows a reduction of search space by means of $r_r^{n_g}$. In the ideal case, using sufficiently large population sizes and being lucky with the found random values, a range reduction factor $r_r=0.7$ reduces the search space by a factor of $100$ after every 13 generations, allowing to obtain 4 digits of accuracy for design variables after 26 generations for suitable optimization problems.

It should be noted that still this optimization method is based on random values and thus may fail occasionally for any problem case. In order to get reproducible results, set `randomizerInitialization` to any integer value (simply: 0) in order to get identical results for repeated runs. Setting the latter variable guarantees that the Python (numpy) randomizer creates the same series of random values for initial population, mutation, etc.
