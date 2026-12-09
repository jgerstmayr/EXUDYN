# Kinematic analysis and inverse dynamics of constrained systems

A design note, proposed 2026-12-06, revised the same day after the first review of the maintainer: the evaluation and
the concept of steps RG13.13 (a kinematic solver for constrained systems, #1821) and RG13.14 (the inverse dynamics of
constrained systems, #1822) of the plan 1.15. Every topic lists its options with their consequences and what each
changes in the C++ code; the recommendation comes last. Section 8 collects the decisions, section 9 specifies the
interface that follows from them (decided 2026-12-06); where it differs from a recommendation of sections 3 to 5,
section 9 holds.

## 1. The questions

A mechanism whose motion is prescribed - a slider-crank driven at the crank, a parallel robot driven by a trajectory
of its platform, a crane whose load follows a path - raises two questions:

1. **Kinematics**: the positions, velocities and accelerations of the bodies and points over time, from the constraints
   and the drives alone; the transmission between drives and outputs. No masses, no forces, no time integration.
2. **Inverse dynamics**: the forces and torques of the actuators that produce this motion, and the reaction forces of
   the joints - for the design of drives and the feed-forward of a controller.

Both are algebraic as long as the constraints and the drives determine the motion (degree of freedom 0): per time
point one nonlinear solve for the positions and two linear solves.

## 2. What exists - evaluated with probes

**Probe 1**, a mass point (mass 1) on a distance constraint of length 1 to the origin under gravity 1, its coordinate x
driven by a `CoordinateConstraint` with `offsetUserFunction` $x = 0.5 \sin t$; `mbs.ComputeSystemDegreeOfFreedom()`
gives 0. Compared with the analytic $y(t)$, its derivatives and the drive force at eight time points in $[0.1, 3]$:

| level | how, in Python around existing calls | error |
|---|---|---|
| positions | `SolveStatic`, one load step, `useLoadFactor = False`, `loadStepDuration = t` (the static solver's time is `loadStepStart` plus the load factor times `loadStepDuration`; `timeIntegration.endTime` does not act) | 1e-16 |
| velocities | `MainSolverImplicitSecondOrder().InitializeSolver` with `generalizedAlpha.projectInitialVelocities` from zero velocities: the change with the least kinetic energy that fulfills $\Cm_q \dot \qv = -\gv_t$ is the velocity when the degree of freedom is 0 | 1e-11 |
| accelerations, multipliers | the same call with `computeInitialAccelerations` and `storeInitialAlgebraicCoordinates`: $[\Mm\ \Cm_q\tp;\ \Cm_q\ \Null][\ddot \qv; \tlambda] = [\fv;\ -(\Cm_q \dot \qv)_q \dot \qv - \gv_{tt} - \ldots]$ | 9e-11 |
| drive force | $-\lambda$ of the drive constraint (the force on the coordinate) | 9e-11 |

**Probe 2**, the same mechanism without mass and without load (a pure kinematic model): the static solver with the
default `newton.residualMode = 0` stops at position errors up to 3e-11 - the residual is only the violation of the
constraints, and the relative tolerance refers to its first value; with `residualMode = 1` (the norm of the Newton
increment of the coordinates, documented in solver.md for "a kinematic analysis") the positions are exact to 1e-16. The
accelerations without mass are found as well: with degree of freedom 0, $[\Mm\ \Cm_q\tp;\ \Cm_q\ \Null]$ is regular
also for $\Mm = \Null$.

What follows from the probes: with degree of freedom 0, $\Cm_q$ is square and regular, the second row alone gives
$\ddot \qv$ and the first row then gives $\tlambda$ - this **is** the inverse dynamics of drives that act where the
motion is prescribed. The time derivatives of the offsets are taken by central differences with
`InitialDifferenceTimeStep` $= 10^{-3} \min(1, t_\mathrm{end} - t_\mathrm{start})$
(src/Solver/CSolverImplicitSecondOrder.cpp); with an interval of $10^{-3}$ the step is $10^{-6}$ and the error of the
accelerations grows to 7e-5 (rounding divided by $h^2$).

**The pieces of the code**:

| piece | where | for |
|---|---|---|
| static solver: Newton on $[\fv - \Cm_q\tp \tlambda;\ \gv]$, the time from the load steps, `residualMode` | src/Solver/CSolverStatic.cpp, CSolverBase.cpp `Newton` | positions |
| projection of the velocities, `CheckInitialConstraints` | CSolverImplicitSecondOrder.cpp | velocities |
| initial accelerations, `InitializeSolverInitialConditions`; the rows of non-constraint AE coordinates set to zero (`IsConstraintEquation`, the sliding coordinate of `JointCurve`) | CSolverImplicitSecondOrder.cpp | accelerations, multipliers |
| `ComputeConstraintVelocityTerm` ($(\Cm_q \dot \qv)_q \dot \qv$ and the time derivatives by differences) | src/Main/CSystem.h | velocities, accelerations |
| `ComputeSystemDegreeOfFreedom`: degree of freedom, redundant constraints | python/exudyn/solver.py | the check |
| `MainSolver`: `ComputeMassMatrix`, `ComputeODE2RHS`, `ComputeJacobianAE`, `GetSystemJacobian` | Python bindings | inverse dynamics in Python |
| markers: position, velocity, rotation, angular velocity, their Jacobians, `GetVelocity_q` (the main markers) | src/System/CMarker.h | outputs |
| `mbs.GetMarkerOutput`: Displacement, Position, Velocity, Rotation(Matrix), AngularVelocity(Local), Coordinates, Coordinates_t | MainSystem | outputs |
| constraints with a time function: `CoordinateConstraint`, `ConnectorCoordinateVector` (`constraintUserFunction`), `JointGeneric` (rigid markers, six axes), `JointCurve` | items | inputs |
| robotics `InverseDynamics`, `InverseKinematicsNumerical`, `InverseKinematicsAnalytic`; `CreateRedundantCoordinateMBS` | python/exudyn/robotics | trees in joint coordinates; reference for tests |
| `MultipliersFromAccelerationLevel` (the pattern of probe 1, in use) | python/testing/solverConvergenceFigures.py | - |

## 3. Kinematic solver (RG13.13): the solver

### 3.1 Which levels

- **L1 positions only**: what `SolveStatic` with load steps gives today; velocities by differences of the positions
  over the steps in post-processing (error $O(h^2)$, noisy for small steps).
- **L2 positions and velocities**: adds one linear solve per step with the Jacobian of the positions; transmission
  ratios and velocity outputs become exact.
- **L3 positions, velocities, accelerations and multipliers**: adds a second linear solve with
  $[\Mm\ \Cm_q\tp;\ \Cm_q\ \Null]$; the multipliers are the inverse dynamics of section 5.1 at no further cost; needs
  the mass matrix only for the multipliers.

Recommended: **L3, with the accelerations switchable** (a model without masses gets accelerations and zero
multipliers; the cost of the second solve is that of one Newton iteration).

### 3.2 The positions: which residual

- **P1 the static solver as it is**, with `residualMode = 1`: Newton on the forces and the constraints together,
  $[\Km\ \Cm_q\tp;\ \Cm_q\ \Null]$. With degree of freedom 0 the force rows only determine the (static) multipliers.
  Every force of the model is evaluated (springs, contact, user functions) though it does not act on the positions;
  `residualMode = 1` checks only the increments of the ODE2 and ODE1 coordinates, so the static multipliers are not
  checked for convergence (they are replaced at level L3). No C++ change.
- **P2 a Newton on the constraints only**: $\Cm_q \Delta \qv = -\gv$ with $\Cm_q$ square; no forces, no multipliers
  in the iteration. Needs a new residual and Jacobian in C++ (a solver class or a mode of the static solver that
  leaves out the ODE2 rows and the AE unknowns), about 150 lines with the system sizes changed from
  $n_{ODE2} + n_{AE}$ to a square $n_{AE} = n_{ODE2}$ system. Euler parameter nodes and the sliding coordinates of
  `JointCurve` are AE coordinates that are not multipliers: they would need special rows.

Recommended: **P1**. It is what the user remembers as the kinematic mode, it works for every item and it has the
same assembly branch logic (the positions of the previous step as start). P2 is a later optimization if a large model
needs it.

### 3.3 Velocities and accelerations: where they are computed

- **V1 in Python**, one `InitializeSolver` of the implicit solver per time point (probe 1). No C++ change. The
  initialization of the solver per point costs the setup of all solver data; the velocities and accelerations are not
  in the solver's output (solution file, sensors), only in the arrays the Python function collects; the difference
  step must be steered through the start and end time (section 3.6).
- **V2 in C++, in the static solver**: after the Newton of each step, with a new option, the projection and the
  initial-acceleration solve. The two functions move from `CSolverImplicitSecondOrderTimeInt` to `CSolverBase`
  (one place for the code that both solvers use, `CheckInitialConstraints`, the acceleration part of
  `InitializeSolverInitialConditions`), and the static solver calls them in its step before `FinishStep`.
  The state then holds $\qv, \dot \qv, \ddot \qv, \tlambda$ when the step writes: **the solution file, all sensors and
  the renderer see the full kinematics** without further code. About 100 lines moved, 40 new, one option.
- **V3 a new solver class** `CSolverKinematic` (with P2): the cleanest separation, but a new solver with its bindings,
  `MainSolverKinematic`, settings structure, documentation; about 500 lines.

Recommended: **V2**. V1 is the prototype only: its results would not reach sensors and files, which is where users look.

### 3.4 The interface

- **A1 options of the static solver only**: `staticSolver.kinematics` (or similar) switches V2 on; the user sets
  `useLoadFactor = False`, `residualMode = 1`, `loadStepStart`, `loadStepDuration`, `numberOfLoadSteps` for the time
  grid.
- **A2 a function `mbs.SolveKinematic(simulationSettings, ...)`** in python/exudyn/solver.py, bound to `MainSystem`
  like `SolveStatic`: it checks the degree of freedom, sets the options of A1 from `timeIntegration.startTime`,
  `endTime` and `numberOfSteps` (a kinematic analysis thinks in time, not in load steps), calls the static solver and
  restores the settings it changed.
- **A3 a solver type of its own** (with V3).

Recommended: **A2 on top of A1**: one place for the computation (the static solver), one name that users search for.
The option of A1 goes into `simulationSettings.staticSolver` (CLAUDE.md, *Settings*).

### 3.5 Degree of freedom > 0, redundant constraints, velocity-level constraints

- **Degree of freedom > 0** - options: (a) refuse with `exudyn.ModelError` naming the number of missing drives;
  (b) quasi-static: the free coordinates follow the static equilibrium of the forces, which P1 does by itself when
  springs hold them - a compliant mechanism; but the velocity projection then gives the velocity with the least kinetic
  energy, not the time derivative of the quasi-static positions; (c) the least-norm motion of the free coordinates,
  which is no physical motion. Recommended: **(a)**, and the quasi-static case stays `SolveStatic` as today.
- **Redundant constraints**: the static Jacobian is singular; options: (a) refuse, naming them by
  `ComputeSystemDegreeOfFreedom`; (b) least squares, which the sparse linear solvers do not offer (C++). Recommended:
  **(a)**.
- **Velocity-level constraints** (rolling without slip): they do not determine the positions; refused by the existing
  check of the constraint levels at the solver start (`ConstraintLevelError`, #3861) with the kinematic mode declaring
  the position level only. No new code beyond the declaration.
- **A singular $\Cm_q$ during the run** (a dead point, a change of the assembly branch): the Newton fails; the static
  solver reduces the step today, which hides a dead point. In kinematic mode: stop with the time and the coordinate the
  factorization names (the message of the initial accelerations does this already).

### 3.6 Accuracy of the time derivatives

$\gv_t$ and $\gv_{tt}$ (with $(\Cm_q \dot \qv)_q \dot \qv$) are taken by central differences in time and in the
coordinates. Truncation $(\omega h)^2/12$ relative for a drive of the angular frequency $\omega$; rounding
$\varepsilon / h^2$ for $\gv_{tt}$. Options:

- **D1 a fixed step** $h = 10^{-3}$ times a time scale, the time scale a setting with default 1 (error about 1e-7 at
  $\omega = 1$, 1e-3 at $\omega = 100$, where the user sets the time scale to 0.01);
- **D2 the step tied to the step size of the analysis** - wrong for fine grids ($h$ small, rounding $\varepsilon/h^2$
  large);
- **D3 exact derivatives** from user functions `offsetUserFunction_t` (exists for `CoordinateConstraint` and
  `JointGeneric`) and a new `offsetUserFunction_tt` - an item change in several items, and a burden for the user.
- **D4 symbolic user functions** (`exudyn.symbolic`): the derivatives of a recorded offset function exactly - possible
  later through the symbolic system, independent of this step.

Recommended: **D1**, the setting next to the option of 3.4.

## 4. Kinematic solver (RG13.13): inputs and outputs

### 4.1 Inputs: what is prescribed

- **I1 constraints with a time function** - `CoordinateConstraint` and `JointGeneric` with `offsetUserFunction`,
  `ConnectorCoordinateVector` with `constraintUserFunction`, `JointCurve` with its curve coordinate: exists, works with every
  option above. The drive is an item of the model and also serves the time integration.
- **I2 markers with a prescribed motion, given to the solver**: `drives=[(marker, function), ...]`; the Python function
  creates the constraint of I1 for the marker type (coordinate marker: `CoordinateConstraint`; rigid marker:
  `JointGeneric` to the ground with the constrained axes the function gives) and removes it after the run. For a
  **position marker without rotation** (a point of a flexible body, `MarkerBodyPosition` of a mass point) no
  constraint with a time function exists: that needs an offset function in `SphericalJoint` or
  `ConnectorCoordinateVector` on positions - an item change (C++), with the user items of the colleagues (RG14).

Recommended: **I1 now**; I2 as a convenience later, when an example shows the need.

### 4.2 Outputs: what is measured

- **O1 the state per step in the solution file**, with `solution.file.exportVelocities`, `exportAccelerations`,
  `exportAlgebraicCoordinates` - the solution viewer animates the mechanism. Needs V2.
- **O2 sensors**: every sensor measures an output variable of the current state - node and body sensors
  `Position`, `Velocity`, `Acceleration`, `Rotation`, `AngularVelocity`, `AngularAcceleration`, the `Force` of a joint
  (its multipliers); with V2 they all work, with V1 only the position outputs.
- **O3 markers as the measured quantities**: `outputs=[(marker, outputVariableType), ...]` given to `SolveKinematic`,
  evaluated by `mbs.GetMarkerOutput` at each step and returned as arrays - positions, rotations, coordinates and
  their velocities. Exists for all main markers; no new item needed, and it reads at the place where the drives
  are defined (markers). `SensorMarker` measures the same with the sensor machinery.
- **O4 marker accelerations** - a gap: `GetMarkerOutput` and `SensorMarker` give no acceleration. In C++
  `CMarker::GetOutputVariable` could add `Acceleration` and `AngularAcceleration` as $\Jm \ddot \qv + (\Jm \dot
  \qv)_q \dot \qv$ from `GetVelocity_q`, which the main markers implement (for `ComputeLinearizedMotion`); about 60
  lines in the markers with $\ddot \qv$ in the state. Without it: body sensors `Acceleration` at the local position of
  the marker (rigid bodies, mass points).
- **O5 transmission ratios**: the Jacobian of an output velocity by the drive speeds, $\Jm_m \Cm_q^{-1} \Em$ ($\Em$
  the columns of the drive constraints in $\gv_t$) - "how joint velocities affect velocities of a body"
  (theoryMultibody.md); from the factorization of V2 in C++, or in Python by `GetSystemJacobian`, one column per drive.

A sensor gives only output variables, no derivatives of a sensor signal over time; that is a gap of the sensors in
general, noted here, no step or issue for now.

Recommended: **O1, O2 and O3** with V2 (no item change); **O4 as a separate small C++ sub-step** if accelerations of
points other than body points are wanted; O5 later.

## 5. Inverse dynamics (RG13.14)

### 5.1 Drives that act where the motion is prescribed (collocated)

A motor at the crank prescribes the crank angle: the drive is a constraint, and its multiplier is the actuator force
or torque (sign as in probe 1). With L3 and V2 this is in the state: the sensor `Force` of the drive constraint
measures it, the joint sensors measure the reactions. Nothing more to build than the documentation of the sign and a
test. The rows of non-constraint AE coordinates (`IsConstraintEquation` false) carry no force; the acceleration solve
already sets them to zero.

### 5.2 Actuators that act elsewhere (non-collocated)

The motion is prescribed for an output that the actuator does not act on directly (the boom of a crane moved by a
cylinder, the platform of a parallel robot driven by forces in its legs). The outputs are constraints for the kinematics, but their
multipliers are no forces of the model; the actuators are loads $\Bm \uv$ with unknown magnitudes $\uv$:

$$
  \Mm \ddot \qv - \fv + \Cm_{s,q}\tp \tlambda_s = \Bm \uv \, , \quad
  [\Cm_{s,q}\tp \ \ -\Bm] \vp{\tlambda_s}{\uv} = \fv - \Mm \ddot \qv \, ,
$$

$\Cm_s$ the structural constraints (all except the prescribed outputs), $\ddot \qv$ from the kinematics; square when
there are as many actuators as outputs, regular when the actuators can produce the motion. Options:

- **N1 in Python after the kinematic run**: per step $\Mm$, $\fv$, $\Cm_{s,q}$ from the `MainSolver` functions; a
  column of $\Bm$ is the change of `ComputeODE2RHS` when the load of the actuator goes from 0 to its vector (loads are
  linear in their vector), so any load is an actuator; `actuators=[load, ...]`, `outputs=[constraint, ...]`. No C++
  change; works when the outputs and the structural constraints determine all coordinates.
- **N2 an item "servo constraint"**: an object whose algebraic equation acts on output markers and whose multiplier
  acts as a force on actuator markers. Then the solver itself finds $\uv$, also in the time integration. An item in
  C++ (with the colleagues, RG14), and the forward simulation is a DAE of index up to 5 when the outputs leave internal
  dynamics (a flexible arm whose tip follows a path), which the integrators are not made for.
- **N3 the system-level change of #1822**: a local-to-global list for the multipliers apart from the AE equations
  (`objectLTGAE`, `GetAlgebraicEquationsSize`, `ComputeMarkerDataStructure`). The same capability as N2 for every
  constraint, deep in the assembly of all solvers; the index problem of N2 stays.

Recommended: **N1**. N2 and N3 serve only the forward simulation with servo constraints (decision 10).

### 5.3 Output of the inverse dynamics

Collocated: the multipliers in the state (sensors, solution file). Non-collocated (N1): the arrays $\uv(t)$ and
$\tlambda_s(t)$ returned by the function; for sensors they would need a place in the state - options: (a) arrays only
(recommended), (b) the actuator values written as the load values of a `LoadCoordinate` user function for a check by a
forward run (a test, not a feature).

## 6. What is not proposed

- Inverse kinematics of trees (robotics has it); the inverse kinematics of a closed mechanism is the kinematic solver
  with the drives on the outputs.
- Optimization of trajectories, redundant actuation with a choice of the force distribution (least norm is a
  remark in the result of N1 when the matrix is not square).

## 7. Tests

- **Mass point on a distance constraint** (probes 1 and 2): positions, velocities, accelerations and the drive force
  against analytic expressions, also without mass and load.
- **Slider-crank**, rigid bodies with revolute and prismatic joints, the crank angle prescribed: the slider position,
  velocity and acceleration (sensor and marker output) and the crank torque against the closed-form solution; the
  torque applied in a forward `SolveDynamic` reproduces the crank angle.
- **Serial robot** of three links built by `CreateRedundantCoordinateMBS`, the joint angles prescribed: the joint
  torques against robotics `InverseDynamics` (Newton-Euler).
- **Luffing crane** (N1), the boom angle prescribed, the force of the hydraulic cylinder as actuator: against the
  moment balance; forward simulation with it. An overhead crane whose load position is prescribed is not a case of N1:
  with the trolley force as the only actuator, the angle of the rope is not determined by the kinematics (it follows
  from the dynamics, the load position being a flat output), so the outputs and the structural constraints do not
  determine all coordinates.
- **Refusals**: degree of freedom 1, a redundant constraint, a rolling disc; a dead point stops with its time.

## 8. Decisions for the maintainer

| # | topic | options | recommended |
|---|---|---|---|
| 1 | levels (3.1) | L1 positions; L2 + velocities; L3 + accelerations and multipliers | L3, accelerations switchable |
| 2 | position solve (3.2) | P1 static solver with `residualMode = 1`; P2 Newton on the constraints only (C++) | P1 |
| 3 | velocities, accelerations (3.3) | V1 Python per point; V2 C++ in the static solver, code moved to `CSolverBase`; V3 new solver class | V2 |
| 4 | interface (3.4) | A1 static solver option; A2 `mbs.SolveKinematic` on top of A1; A3 own solver type | A2 on A1 |
| 5 | degree of freedom > 0, redundancy (3.5) | refuse; quasi-static; least norm | refuse both |
| 6 | difference step (3.6) | D1 fixed with a time-scale setting; D2 tied to the step; D3 `offsetUserFunction_tt` in items | D1 |
| 7 | inputs (4.1) | I1 constraints with time functions; I2 markers with functions given to the solver | I1, I2 later |
| 8 | outputs (4.2) | O1 solution file, O2 sensors, O3 marker list, O4 marker accelerations (C++), O5 transmission ratios | O1-O3; O4 own sub-step if wanted; O5 later |
| 9 | non-collocated actuators (5.2) | N1 Python with $\Bm$ from loads; N2 servo-constraint item; N3 #1822 system change | N1 |
| 10 | #1822 | closed as superseded, the servo-constraint simulation a new idea issue without a plan step; or kept open narrowed to servo constraints | closed, new idea issue |

### 8.1 Decided by the maintainer (2026-12-06)

| # | decision | consequence, and what is still open |
|---|---|---|
| 1 | **L3**, the accelerations switchable | why accelerations matter: 8.2 |
| 2 | **P1** | whether `residualMode = 1` is the best convergence check is measured in the sub-step of the solver |
| 3 | **V3**, a solver class of its own | its own settings structure, independent of `staticSolver`; the Newton of P1 reused from the static solver (a class derived from `CSolverStatic`); velocities, accelerations and multipliers by back-substitutions with the factorized static Jacobian (9.2), so no code of the implicit solver moves |
| 4 | **A2 on A3** (confirmed) | `mbs.SolveKinematic` on the new solver `MainSolverKinematic` and its settings `simulationSettings.kinematicSolver` |
| 5 | **flexible components allowed**: a free coordinate held by springs follows the quasi-static equilibrium (option (b) of 3.5); a free motion without stiffness (a rigid-body degree of freedom) is refused, as are redundant constraints | the velocities of the quasi-static path need the tangent of the equilibrium, not the least-kinetic-energy projection: 8.2 |
| 6 | **D1** | a fixed difference step, the setting `differenceTimeStep` (9.1); it acts on the accelerations and the multipliers only (8.2) |
| 7 | **I1** only (`CoordinateConstraint`, `JointGeneric` with time functions) | no change of `ConnectorCoordinateVector` (it prescribes linear combinations of coordinates; no application that I1 does not cover) |
| 8 | **O1-O5**; O4 (marker accelerations, C++) a sub-step of its own, refused with an error by markers where it would be a large implementation; O5 planned, low priority | O5 needs the output Jacobian - the marker Jacobians - so markers are the natural outputs; returned as arrays by `SolveKinematic` (recommended) rather than through a `NodeGenericData` and a sensor |
| 9 | **N1** | - |
| 10 | **#1822 closed** when RG13.14 is done; no new idea issue | - |

### 8.2 Explanations asked for

**Why the acceleration level.**
- The inverse dynamics needs it: the drive forces and joint reactions are $\Mm \ddot \qv$ minus the applied forces,
  so without $\ddot \qv$ there are no multipliers (5.1) and no actuator loads (5.2).
- It gives the inertia loads for the design of a mechanism: the bearing and joint forces of a fast cam or crank drive.
- It gives acceleration outputs (comfort, the acceleration and jerk limits of a motion profile, the acceleration
  sensors of a later forward run) without differentiating positions twice.
- A model without masses gets accelerations and zero multipliers; switching it off saves one solve per step.

**The difference step (3.6).**
- At the **velocity level** the derivatives are exact or nearly so. $\Cm_q$ is the analytic Jacobian, and
  $\gv_t$ comes from `offsetUserFunction_t` where the item has one. Otherwise it comes from a central difference
  of fourth order in time, with an error of about $(\omega h)^4$, i.e. 1e-12 for $\omega h = 10^{-3}$.
- At the **acceleration level** there are two difference terms, so the choice matters there:
  - the quadratic velocity term $(\Cm_q \dot \qv)_q \dot \qv$, by central differences in the coordinates;
  - $\gv_{tt}$, by central differences of second order in time.

  Their error is a truncation $(\omega h)^2/12$ plus a rounding $\varepsilon/h^2$. Probe 1 gives 9e-11 with
  $h = 10^{-3}$ and 7e-5 with $h = 10^{-6}$.
- D1 fixes $h$ (the setting `differenceTimeStep`, 9.1). That keeps both errors small for drives slower than
  $1/h$, and a fast drive needs a smaller step. So the decision concerns the accelerations and the multipliers, not the
  velocities.

**Velocities with flexible components (decision 5).**
- In the quasi-static equilibrium the residual $\mathbf{r}(\qv, \tlambda, t) = \mathbf{0}$ holds along the path. Its
  time derivative gives the velocities with the Jacobian of the static Newton:
  $[\Km_T\ \Cm_q\tp;\ \Cm_q\ \Null]\,[\dot \qv;\ \dot{\tlambda}] = -[\mathbf{r}_t;\ \gv_t]$.
- The factorization exists at convergence, so this is one more solve per step. For degree of freedom 0 it gives the
  same velocities as the projection.
- The accelerations of the quasi-static path need the derivative of $\Km_T$ along the path, by a difference of the
  velocities in time.
- The multipliers from $\Mm \ddot \qv$ are then kineto-static: the inertia of the flexible coordinates is not in the
  positions.

## 9. Interface (decided 2026-12-06)

The decisions of 8.1 down to the names, arguments, results and tests. Notation: $\mathbf{x} = [\qv;\ \tlambda]$ the ODE2
coordinates and the AE coordinates, $\mathbf{R}(\mathbf{x}, t) = [\mathbf{r};\ \gv]$ the residual of the static solver
(forces and constraints, all loads at full value), $\mathbf{J}_S = \partial \mathbf{R} / \partial \mathbf{x} =
[\Km_T\ \Cm_q\tp;\ \Cm_q\ \Null]$ its Jacobian (signs as in the static solver). ODE1 coordinates are held at their
initial values, as with `staticSolver.constrainODE1Coordinates = True`.

### 9.1 Settings `simulationSettings.kinematicSolver`

A structure `KinematicSolverSettings` in definitions/structureDefsSimulationSettings.py, beside `staticSolver` and
`timeIntegration`; the kinematic solver reads only this structure, `linearSolver`, `parallel`, `solution` and the
general members of `SimulationSettings`.

| member | type | default | unit | meaning |
|---|---|---|---|---|
| `newton` | `NewtonSettings` | | | tolerances and iterations of the position Newton; defaults `residualMode = 1` (the increment of the coordinates; decision 2, measured in RG13.13.1: mode 0 leaves 6e-11 in the positions of a model without forces) and `adaptInitialResidual = False` (otherwise a poor prediction beyond a dead point sets a huge reference residual and the Newton "converges" to a violated constraint) |
| `discontinuous` | `DiscontinuousSettings` | | | as in the static solver (contact, friction of flexible components) |
| `startTime` | float | 0 | s | the first time point; the solver solves the state at `startTime` first (the assembly of the initial configuration) |
| `endTime` | float > `startTime` | 1 | s | the last time point |
| `numberOfSteps` | int > 0 | 100 | - | the time points are $t_i = t_\mathrm{start} + i\,(t_\mathrm{end} - t_\mathrm{start}) / n$, $i = 0 \ldots n$; a fixed grid, no step reduction (a failing step stops the solver, 3.5) |
| `computeAccelerations` | bool | True | - | True: accelerations, and multipliers with the inertia loads (9.2, steps 3 and 4); False: velocities only, the multipliers those of the static equilibrium |
| `differenceTimeStep` | float > 0 | 1e-3 | s | the step $h$ of the differences in time and along the path (D1, 3.6); a drive of angular frequency $\omega$ gives a relative error of about $(\omega h)^4/90$ in the accelerations (differences of fourth order), the round-off about $10^{-16}/h^2$: for $\omega > 10$ rad/s set it to about $10^{-2}/\omega$ |
| `verboseMode` | int ≥ 0 | 1 | - | as `staticSolver.verboseMode` |
| `verboseModeFile` | int ≥ 0 | 0 | - | as `staticSolver.verboseModeFile` |
| `stepInformation` | int ≥ 0 | 67 | - | as `staticSolver.stepInformation` |

D1 with the step itself as the setting, rather than a time scale times $10^{-3}$: one number with a unit.

### 9.2 The solver `CSolverKinematic`, `exudyn.MainSolverKinematic`

`CSolverKinematic : public CSolverStatic` in src/Solver/CSolverKinematic.h/.cpp; `MainSolverKinematic` in
definitions/structureDefsSolvers.py with the members and functions of `MainSolverStatic` (`timer`, `it`, `conv`,
`output`, `newton`, `SolveSystem`, `InitializeSolver`, `SolveSteps`, `FinalizeSolver`, `GetSystemJacobian`, ...)
except `loadStepGeometricFactor`. `GetSolverName()` returns `"kinematic solver"`, `GetSimulationEndTime` returns
`kinematicSolver.endTime`. `SetSettings` maps `kinematicSolver` onto `staticSolver` of a copy of the settings
(`useLoadFactor = False`, so that the load factor is only the progress of the time points, `adaptiveStep = False`,
`computeLoadsJacobian = True`, `constrainODE1Coordinates = True`, no geometric steps, no stabilizer); the copy is
made in each overridden entry point (`SolveSystem`, `InitializeSolver`, `SolveSteps`, `FinalizeSolver`).
`IsStaticSolver()` stays true, so the static machinery (time = load step) is reused; `StoresStateDerivatives()`
(new in `CSolverBase`, default `!IsStaticSolver()`) is true, so the solution file exports velocities and
accelerations. `InitializeSolver` refuses constraints with `UsesVelocityLevel()` (`ModelError`, 3.5).

**Per time point $t_i$**, all with one factorization of $\mathbf{J}_S$:

1. **Positions** (P1): the Newton of the static solver on $\mathbf{R}(\mathbf{x}, t_i) = \mathbf{0}$, from the state of the
   previous time point, with the velocities of the state set to zero while it iterates (the quasi-static path is the
   equilibrium of the forces at rest, as in `SolveStatic`). $\mathbf{J}_S$ is computed and factorized once more at the
   converged state, including the Jacobian of the loads. A singular $\mathbf{J}_S$ stops the solver with the time and the
   coordinate the factorization names (a dead point, a free coordinate without stiffness).
2. **Velocities**: the tangent of the equilibrium, $\mathbf{J}_S \dot \mathbf{x} = -\mathbf{R}_t$. The constraint rows
   $\gv_t$ come from the velocity level of the constraints at zero velocities (exact where the item has
   `offsetUserFunction_t`); the force rows $\mathbf{r}_t$ by the central difference of fourth order with step $h$.
   For degree of freedom 0 this is the projection $\Cm_q \dot \qv = -\gv_t$ (8.2).
   As implemented: $\mathbf{J}_S \dot \mathbf{x} = -\frac{d}{ds}\mathbf{R}(\mathbf{x} + s \dot \mathbf{x}, t + s)$
   from $\dot \mathbf{x} = \Null$ with two iterations, the derivative by the central difference of fourth order (points
   $s = \pm h, \pm 2h$, weights $[1, -8, 8, -1]/12h$); the second iteration corrects a numerical $\mathbf{J}_S$ (the
   velocity error of a numerical Jacobian went from 2.7e-8 to 9e-13).
3. **Accelerations** (with `computeAccelerations`): the second derivative along the path,
   $\mathbf{J}_S \ddot \mathbf{x} = -\frac{d^2}{ds^2}\mathbf{R}(\mathbf{x} + s \dot \mathbf{x} + \tfrac{s^2}{2} \ddot \mathbf{x}, t + s)$,
   from $\ddot \mathbf{x} = \Null$ with two iterations, fourth order (weights $[-1, 16, 16, -1]/12h^2$ against the
   residual at the center); this contains $(\Cm_q \dot \qv)_q \dot \qv$, $\gv_{tt}$ and their mixed terms,
   and for flexible components the change of $\Km_T$ along the path.
4. **Multipliers with inertia** (with `computeAccelerations`): one Newton correction of the static equations with the
   inertia loads, from the converged state:
   $\mathbf{J}_S [\Delta \qv;\ \Delta \tlambda] = -[\mathbf{r}_\mathrm{dyn};\ \Null]$, $\mathbf{r}_\mathrm{dyn}$ the
   force residual with the velocities $\dot \qv$ and the inertia loads $-\Mm \ddot \qv$ (and the quadratic velocity
   terms of the bodies); $\tlambda \leftarrow \tlambda + \Delta \tlambda$, $\Delta \qv$ discarded. For degree of freedom
   0, $\Cm_q \Delta \qv = \Null$ gives $\Delta \qv = \Null$ and the multipliers are exactly those of
   $\Mm \ddot \qv - \fv + \Cm_q\tp \tlambda = \Null$, the inverse dynamics of 5.1; with flexible components they are
   kineto-static, with the deflection under the inertia loads to first order.
5. The state $\qv, \dot \qv, \ddot \qv, \tlambda$ is stored, then the `PostStepUserFunction` is called, then the
   solution file, the sensors and the renderer are written (O1, O2).

Cost per time point: the Newton iterations, one Jacobian, two (four with the force rows of $\mathbf{r}_t$) residual
evaluations, the mass matrix with `computeAccelerations`, three back-substitutions.

### 9.3 `mbs.SolveKinematic` (solver.py)

```python
def SolveKinematic(mbs, simulationSettings=None,
                   outputs=None, drives=None,
                   actuators=None, servoConstraints=None,
                   checkDegreeOfFreedom=True,
                   updateInitialValues=False, storeSolver=True,
                   showHints=False, showCausingItems=True,
                   autoAssemble=True) -> dict:
    """the motion of mbs prescribed by its constraints with time functions, with the kinematic solver: positions,
    velocities, accelerations and the forces of the constraints at the time points of simulationSettings.kinematicSolver"""
```

| argument | type | default | meaning |
|---|---|---|---|
| `simulationSettings` | SimulationSettings | `exu.SimulationSettings()` | its `kinematicSolver` sets the time points (9.1) |
| `outputs` | list or None | None | the measured quantities (O3): sensor numbers or dicts with the keys of [internals/analysisPackage.md](../internals/analysisPackage.md) section 3 - `'sensor'`, or `'marker'` and `'variableType'`, and `'components'`, `'name'`; `'derivative'` is not accepted (use the variable type `Velocity`, `Acceleration`, ...) |
| `drives` | list or None | None | O5: constraint numbers, or dicts `{'constraint': n, 'component': k}` (`k` the row among the AE coordinates of the constraint, default 0); with drives, the transmission ratios of the outputs are computed (9.4) |
| `actuators` | list or None | None | RG13.14.2, N1: load numbers whose magnitudes are the unknown actuator loads; the load vector at the call gives direction and unit (as the inputs of internals/analysisPackage.md section 3) |
| `servoConstraints` | list or None | None | RG13.14.2, N1: the constraint numbers whose motion is prescribed but whose multipliers are no forces of the model; needed with `actuators` |
| `checkDegreeOfFreedom` | bool | True | `ComputeSystemDegreeOfFreedom` before the run (dense: set False for large models); redundant constraints raise `exudyn.ModelError` with their number; a degree of freedom > 0 is accepted (flexible components) and named in the error if the solver later stops at a singular Jacobian |
| `updateInitialValues` | bool | False | as in `SolveStatic`: the state of the last time point becomes the initial state |
| `storeSolver` | bool | True | `mbs.sys['kinematicSolver']` and `mbs.sys['simulationSettings']` |
| `showHints`, `showCausingItems`, `autoAssemble` | bool | | as in `SolveStatic` |

**What it does:** checks the arguments (`ValueError('SolveKinematic: ...')`), the degree of freedom, then runs
`MainSolverKinematic().SolveSystem`. The outputs, transmission ratios and actuator loads are evaluated at each time
point by a `PostStepUserFunction` that calls the user's own one first (keeping its return value) and is restored at the
end, also after an error. A failing solve raises (`exudyn.SolverError` with the time), as in `SolveStatic`; the
solution file and the sensors hold the time points up to the failure. No load vectors or settings remain changed.

**Returns** dict:

| key | shape | content |
|---|---|---|
| `'time'` | $(n+1,)$ | the time points |
| `'outputs'` | $(n+1, n_\mathrm{out})$ | one column per output channel; absent without `outputs` |
| `'outputNames'` | list of $n_\mathrm{out}$ | `'sensorTip.y'`, as in internals/analysisPackage.md section 3 |
| `'transmissionRatios'` | $(n+1, n_\mathrm{out}, n_\mathrm{drives})$ | with `drives` (9.4); NaN for channels without a velocity variable type |
| `'driveNames'` | list | with `drives` |
| `'actuatorLoads'` | $(n+1, n_\mathrm{act})$ | with `actuators` (9.5) |
| `'actuatorResidual'` | $(n+1,)$ | with `actuators`: the norm of the residual of the least-squares solve, 0 when the actuators produce the motion |

The full state at each time point is in the solution file and the sensors; the result holds only what the arguments ask for.

### 9.4 Transmission ratios (O5, RG13.13.4)

The ratio of an output velocity to the rate $\dot s_k$ of the offset of drive $k$:
$\partial \mathbf{v}_\mathrm{out} / \partial \dot s_k = \Jm_\mathrm{out}\, \dot \qv_k$ with
$\mathbf{J}_S [\dot \qv_k;\ \dot \tlambda_k] = [\Null;\ \mathbf{e}_k]$, $\mathbf{e}_k$ the unit vector at the AE row of the
drive (`mbs.systemData.GetObjectLTGAE`). In Python from the solver's `GetSystemJacobian` (dense: small and medium
models). $\Jm_\mathrm{out}\, \dot \qv_k$ needs no marker Jacobian: the velocities of the state are set to $\dot \qv_k$, the
output (marker or sensor) is evaluated, the velocities are restored - every velocity output is linear in the velocities.
Velocity variable types: `Velocity`, `AngularVelocity`, `AngularVelocityLocal`, `Coordinates_t`, and sensors of these.

As implemented (RG13.13.4, #3924): `_TransmissionRatios` in solver.py, evaluated in the post-step function of
`SolveKinematic` with its own `MainSolverStatic`. Two findings: the static Jacobian has the constraint rows scaled by
the stiffness (`scalingAE`, one factor), which the unit rates get too (the factor is the ratio of the norms of its
constraint rows and those of `ComputeJacobianAE`); and the constraints write the offset with either sign
(`CoordinateConstraint` g = q1 - q0 - s, the rotation of `GenericJoint` the opposite), so the right-hand side is
-dg_k/ds_k, by a central difference of the algebraic equation with the offset user function (or the scalar `offset`)
shifted by 1e-6 and restored. A drive needs an `offsetUserFunction` (Python) or a scalar `offset`.

### 9.5 Actuator loads (N1, RG13.14.2): `mbs.ComputeActuatorLoads` (solver.py)

```python
def ComputeActuatorLoads(mbs, actuators, servoConstraints,
                         simulationSettings=None, autoAssemble=True) -> dict:
    """the magnitudes of the actuator loads and the multipliers of the other constraints that produce the
    accelerations of the current state, for servo constraints whose multipliers are no forces of the model"""
```

At the current state ($\qv, \dot \qv, \ddot \qv$ of the `Current` configuration, e.g. a time point of the kinematic
solver; `SolveKinematic` calls it per time point):

$$
  [\Cm_{s,q}\tp\ \ -\Bm] \vp{\tlambda_s}{\uv} = \fv - \Mm \ddot \qv
$$

- $\Mm$, $\fv$ (with the actuator loads set to zero, restored afterwards), $\Cm_{s,q}$ (the rows of all constraints
  except `servoConstraints`) from `ComputeMassMatrix`, `ComputeODE2RHS`, `ComputeJacobianAE` of a `MainSolverStatic`;
- a column of $\Bm$: the change of `ComputeODE2RHS` when the load vector of the actuator goes from 0 to its value;
- solved by `numpy.linalg.lstsq`: square and regular is the normal case, the residual and the rank tell whether the
  actuators can produce the motion (redundant actuation gives the least-norm loads).

| argument | type | meaning |
|---|---|---|
| `actuators` | list of load numbers | as in 9.3 |
| `servoConstraints` | list of object numbers | as in 9.3 |
| `simulationSettings` | SimulationSettings | for the solver functions |

**Returns** dict: `'actuatorLoads'` $(n_\mathrm{act},)$, `'multipliers'` (the AE vector with $\tlambda_s$ in the rows of
the structural constraints, zero in those of the servo constraints), `'residual'`, `'rank'`.

**Limits:** dense; AE coordinates that are no multipliers (the sliding coordinates of `JointSliding2D`,
`JointALEMoving2D`) raise `ValueError`.

As implemented (RG13.14.2, #1822): `ComputeActuatorLoads(mbs, actuators, servoConstraints=None,
simulationSettings=None, autoAssemble=True)`; `SolveKinematic` gets `actuators` and `servoConstraints` (both or none)
and evaluates them in its post-step function before the one of the user, so that `mbs.sys['actuatorLoads']` holds the
dict of the current time point for sensors and graphics (the sensors are written after the post-step function). The
`MainSolverStatic` is initialized once, before the run: its initialization copies the initial state to the current
one, so the current state (with time and accelerations) is saved and restored around it; its settings write no files
and no sensors (a solver with `storeInternal` would clear the stored solution). The load vector is `'loadVector'`, or
`'load'` of a `LoadCoordinate`; a zero vector is refused. The kinematic run applies the actuator loads with their load
vectors as given - without effect on a fully prescribed motion, but flexible coordinates see them.

### 9.6 Marker accelerations (O4, RG13.13.3)

`OutputVariableType.Acceleration` and `AngularAcceleration` in `CMarker::GetOutputVariable` and thus in
`mbs.GetMarkerOutput` and `SensorMarker`: $\Jm \ddot \qv + (\Jm \dot \qv)_q \dot \qv$, the second term from
`GetVelocity_q` (exists for the main markers) as $(\partial \mathbf{v} / \partial \qv)\, \dot \qv$. Implemented for
the markers with `GetVelocity_q`: `MarkerBodyPosition`, `MarkerBodyRigid`, `MarkerNodePosition`, `MarkerNodeRigid`
(the rigid-body and point nodes and bodies; the list fixed in the sub-step by what `GetVelocity_q` covers). Other
markers keep their output variable types; asking them for an acceleration raises the existing error of an output
variable type that the marker does not provide. Works in every solver whose state holds $\ddot \qv$ (kinematic and
implicit solvers; the explicit solvers hold the accelerations of the last stage).

As implemented (RG13.13.3, #3922): a body marker with a local position takes the output of its body at that position
and a node marker that of its node, where they give it (exact, any configuration); otherwise $\Jm \ddot \qv + (\partial
\mathbf{v}/\partial \qv)\, \dot \qv$ in the current configuration - ground, rigid body nodes without
`AngularAcceleration` (rotation vector), `MarkerKinematicTreeRigid` - where `GetVelocity_q` is a forward difference
(about $10^{-9}$ relative). The declared types depend on the body or node: `CMarker::GetOutputVariableTypes(cSystemData)`
for `mbs.Inspect` and the check of `SensorMarker`.

### 9.7 Documentation

- docs/manual/solver.md: a section *Kinematic solver* - what it solves (9.2, steps 1-4 in prose), the degree of freedom,
  flexible components (quasi-static, kineto-static multipliers), dead points, the difference step, an example; the
  inverse dynamics of collocated drives: the drive force is $-\lambda$ of the drive constraint (as in probe 1),
  measured by the sensor `Force` of the drive; non-collocated actuators with `ComputeActuatorLoads`.
- `KinematicSolverSettings` and `MainSolverKinematic`: generated from the definitions.
- docs/manual/revisions.md: the new solver and functions.

### 9.8 Tests (python/TestModels/)

| test model | sub-step | checks |
|---|---|---|
| `kinematicSolverMassPointTest.py` | RG13.13.2 | probes 1 and 2: positions, velocities, accelerations, the drive force against the analytic solution, with and without mass; `computeAccelerations=False`; `differenceTimeStep` 1e-3 and 1e-2 against the error estimate of 3.6 |
| `kinematicSolverSliderCrankTest.py` | RG13.13.2, RG13.14.1 | slider position, velocity, acceleration (body sensors and marker outputs) and the crank torque against the closed form; the torque applied as a load in a forward `SolveDynamic` reproduces the crank angle |
| `kinematicSolverCompliantTest.py` | RG13.13.2 | a crank driving a mass on a spring (degree of freedom 1, held by the spring): the quasi-static path and its velocity against the analytic equilibrium; a free mass without spring stops at the first time point with the named coordinate |
| `kinematicSolverRefusalsTest.py` | RG13.13.2 | a redundant constraint (`ModelError`), a rolling disc (`ConstraintLevelError`), a dead point of a slider-crank (`SolverError` with the time) |
| `kinematicSolverRobotTest.py` | RG13.14.1 | a three-link robot by `CreateRedundantCoordinateMBS`, joint angles prescribed: the joint torques against robotics `InverseDynamics` |
| `markerAccelerationTest.py` | RG13.13.3 | the marker accelerations of a rotating rigid body and a mass point against the body sensors and the analytic values, in the kinematic and the implicit solver |
| `kinematicSolverTransmissionTest.py` | RG13.13.4 | slider-crank: the ratio slider velocity / crank speed against the closed form |
| `actuatorLoadsCraneTest.py` | RG13.14.2 | luffing crane, the boom angle prescribed (servo constraint), the cylinder force along the current cylinder axis as actuator: against the moment balance, the payload joint against its inertia; a forward `SolveDynamic` with it follows the angle |

The test models get graphics where possible (bodies, joints, the prescribed path), so that they can be validated in
the renderer; the run of the suite does not show them.

**Examples** (python/Examples/, RG13.13.5), for users to try the solver, each with renderer scopes of the positions,
velocities, accelerations and drive forces over time and `WindowControls` sliders:

- `kinematicSolverRigidMechanism.py`: a rigid-body mechanism (four-bar or slider-crank) driven at the crank; sliders
  for the drive speed and a link length.
- `kinematicSolverFlexibleMechanism.py`: a mechanism with flexible components (a spring-held member or a compliant
  link) on the quasi-static path; sliders for the drive speed and the stiffness.
- RG13.14.2: an example of a parallel mechanism with actuators away from the prescribed motion.

## 10. Steps (sub-steps of RG13.13 and RG13.14)

| step | content | C++ | effort |
|---|---|---|---|
| RG13.13.1 | the solver: `KinematicSolverSettings`, `CSolverKinematic`, `MainSolverKinematic` (9.1, 9.2); the convergence check measured (decision 2) | yes, about 300 lines, a settings structure | one to two days |
| RG13.13.2 | `mbs.SolveKinematic` with outputs (9.3), tests mass point, slider-crank, compliant, refusals; the section in solver.md | no | a day |
| RG13.13.3 | marker accelerations (O4, 9.6) | yes, about 60 lines | half a day |
| RG13.13.4 | transmission ratios (O5, 9.4), low priority | no | half a day |
| RG13.14.1 | inverse dynamics of collocated drives: the sign documented, tests slider-crank torque with forward check, robot against Newton-Euler | no | half a day |
| RG13.13.5 | two examples with scopes and sliders (9.8) | no | a day |
| RG13.14.2 | actuator loads (N1, 9.5) in `ComputeActuatorLoads` and `SolveKinematic`; test luffing crane; an example of a parallel mechanism; #1822 closed | no | a day |

Order: RG13.13.1, RG13.13.2, RG13.14.1, RG13.13.5; then RG13.13.3, RG13.14.2; RG13.13.4 last.
