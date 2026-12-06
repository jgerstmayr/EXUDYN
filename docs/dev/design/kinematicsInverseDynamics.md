# Kinematic analysis and inverse dynamics of constrained systems

A design note, proposed 2026-12-06: the evaluation and the concept of steps RG13.13 (a kinematic solver for constrained
systems, #1821) and RG13.14 (the inverse dynamics of constrained systems, #1822) of the plan 1.15. Section 6 lists the
decisions for the maintainer.

## 1. The questions

A mechanism whose motion is prescribed - a slider-crank driven at the crank, a parallel robot driven by a trajectory
of its platform, a crane whose load follows a path - raises two questions:

1. **Kinematics**: the positions, velocities and accelerations of all coordinates over time, from the constraints
   and the drives alone; no masses, no forces, no time integration.
2. **Inverse dynamics**: the forces and torques of the actuators that produce this motion, and the reaction forces
   of the joints - for the design of drives and the feed-forward of a controller.

Both are algebraic as long as the constraints and the drives determine the motion (degree of freedom 0): at each time
point one nonlinear solve for the positions and two linear solves.

## 2. What exists - evaluated with a probe

The probe: a mass point (mass 1) on a distance constraint of length 1 to the origin under gravity 1, its coordinate x
driven by a `CoordinateConstraint` with `offsetUserFunction` $x = 0.5 \sin t$; `mbs.ComputeSystemDegreeOfFreedom()`
gives 0. Compared with the analytic $y(t)$, its derivatives and the drive force at eight time points in $[0.1, 3]$:

| level | how | error |
|---|---|---|
| positions | `SolveStatic`, one load step, `staticSolver.loadStepDuration = t` (the static solver's time is the load factor times `loadStepDuration`, not `timeIntegration.endTime`) | 1e-16 |
| velocities | `MainSolverImplicitSecondOrder().InitializeSolver` with `generalizedAlpha.projectInitialVelocities` from zero velocities: the change with the least kinetic energy that fulfills $\Cm_q \dot \qv = -\gv_t$ is the velocity when the degree of freedom is 0 | 1e-11 |
| accelerations, multipliers | the same call with `computeInitialAccelerations` and `storeInitialAlgebraicCoordinates`: $[\Mm\ \Cm_q\tp;\ \Cm_q\ \Null][\ddot \qv; \tlambda] = [\fv;\ -(\Cm_q \dot \qv)_q \dot \qv - \ldots]$ | 9e-11 |
| drive force | $-\lambda$ of the drive constraint (the force on the coordinate) | 9e-11 |

With degree of freedom 0, $\Cm_q$ is square and regular: the second row alone gives $\ddot \qv$, the first row then
gives $\tlambda$ - this **is** the inverse dynamics, and the multipliers of the drive constraints are the actuator
forces. The time derivatives of the offsets are taken by central differences with the step
`InitialDifferenceTimeStep` = $10^{-3} \min(1, t_\mathrm{end} - t_\mathrm{start})$
(src/Solver/CSolverImplicitSecondOrder.cpp); with $t_\mathrm{end} - t_\mathrm{start} = 10^{-3}$ the step is $10^{-6}$
and the error of the accelerations grows to 7e-5 (rounding divided by $h^2$). A kinematic solver sets the interval so
that the step is $10^{-3}$.

The other pieces:

- `mbs.ComputeSystemDegreeOfFreedom` (python/exudyn/solver.py): the degree of freedom, the redundant constraints and
  the pure algebraic equations, numerically from the constraint Jacobian - the check before the analysis and its
  message.
- `MultipliersFromAccelerationLevel` of python/testing/solverConvergenceFigures.py does the call of the table for the
  reference multipliers of the convergence study: the pattern is in use.
- `MainSolver` functions `ComputeMassMatrix`, `ComputeODE2RHS`, `ComputeJacobianAE`, `ComputeAlgebraicEquations`
  (also at velocity level): the matrices for what the initial-acceleration solve does not give (section 4).
- `exudyn.robotics`: `InverseDynamics` (recursive Newton-Euler, also as C++ `KinematicChain.InverseDynamics`),
  `InverseKinematicsNumerical`, `InverseKinematicsAnalytic` - for kinematic trees in joint coordinates; closed loops
  and redundant coordinates are outside. `CreateRedundantCoordinateMBS` builds the same robot in redundant coordinates
  with joints: the reference for a test.
- The constraint levels: a drive at position level needs `offsetUserFunction` only; the velocity and acceleration
  terms of the offset come from it by differences (docs/manual/solver.md, *Position and velocity level of the
  constraints*).

What is missing: the loop over the time points with its output (sensors, coordinates), the check of the degree of
freedom with a clear refusal, the choice of the difference step, and the actuators that are not the drive
constraints themselves (section 4).

## 3. Kinematic solver (RG13.13)

```python
result = mbs.SolveKinematic(times, simulationSettings=None, sensorNumbers=[], accelerations=True)
#result: 'time', 'ODE2', 'ODE2_t', 'ODE2_tt', 'AE' (n x size), 'sensorValues' (one array per sensor)
```

At each time point $t_k$:

1. **Positions**: Newton on $\gv(\qv, t_k) = \Null$ by `SolveStatic` with one load step of `loadStepDuration`
   $= t_k$, `useLoadFactor = False`, from the positions of $t_{k-1}$ (the continuation that keeps a mechanism on its
   assembly branch; the first from the initial coordinates). At degree of freedom 0 the force equations do not move
   the positions; they give the static multipliers, which step 3 replaces.
2. **Velocities**: $\Cm_q \dot \qv = -\gv_t$ by the projection.
3. **Accelerations and multipliers**: the solve of the initial accelerations.

Steps 2 and 3 are one `InitializeSolver` call per time point, with `startTime` $= t_k$ and `endTime` $= t_k + 1$ for the
difference step $10^{-3}$. Sensors are evaluated with the state set as current (`mbs.GetSensorValues`); the result is
arrays, not a solution file (decision 3).

**The checks.** Before the loop: `ComputeSystemDegreeOfFreedom`; degree of freedom > 0 raises `exudyn.ModelError`
naming the number of missing drives - the motion is not determined (decision 2); redundant constraints are allowed for
positions and velocities, and the multipliers are then a least-squares choice, which the result says. Velocity-level
constraints (rolling without slip) do not determine the positions; the kinematic solver refuses them. A singular
$\Cm_q$ during the run (a dead point of the mechanism, a change of the assembly) stops with the time point and the
smallest singular value.

**Cost.** One static Newton and one solver initialization per time point; for a few thousand points of a mechanism of
tens of bodies, seconds. A C++ solver class is not proposed until a model needs it (decision 4).

**Accuracy.** $\gv_t$ and $\gv_{tt}$ by central differences with $h = 10^{-3}$: the error is of the order
$(\omega h)^2/12$ relative for a drive of the angular frequency $\omega$, 1e-7 at $\omega = 1$, 1e-3 at $\omega = 100$.
The step is an argument for fast drives; exact derivatives of the offsets (`offsetUserFunction_t` exists, no
`_tt`) are not proposed.

## 4. Inverse dynamics (RG13.14)

```python
result = mbs.ComputeInverseDynamics(times, drives=[...], actuators=[...], simulationSettings=None, sensorNumbers=[])
#result as SolveKinematic, plus 'actuatorForces' (n x number of actuators) and 'reactions' (the multipliers)
```

**Collocated actuators** - the drive acts where the motion is prescribed (a motor at the crank prescribes the crank
angle): the drive is a constraint, a `CoordinateConstraint` or a generic joint with an offset, and its multiplier is
the actuator force with the sign of section 2. This is `SolveKinematic` with the multipliers sorted: `drives` names the
drive objects, `actuatorForces` are their multipliers. No new mathematics.

**Non-collocated actuators** - the motion is prescribed for an output that the actuator does not act on directly (the
load of a crane, the platform of a parallel robot driven by forces in its legs): the prescribed outputs are
constraints for the kinematics (steps 1 to 3 of section 3), but their multipliers are not forces of the model. The
actuators are loads $\Bm \uv$ with unknown magnitudes $\uv$, and the force balance reads

$$
  \Mm \ddot \qv - \fv + \Cm_{s,q}\tp \tlambda_s = \Bm \uv \, , \quad
  [\Cm_{s,q}\tp \ \ -\Bm] \vp{\tlambda_s}{\uv} = \fv - \Mm \ddot \qv \, ,
$$

with $\Cm_s$ the structural constraints (all constraints except the prescribed outputs) and $\ddot \qv$ from the
kinematics. The matrix is square when the number of actuators equals the number of outputs, and regular when the
actuators can produce the motion; otherwise least squares with the residual in the result. $\Mm$, $\fv$ and
$\Cm_{s,q}$ come from the `MainSolver` functions of section 2; a column of $\Bm$ is the change of the right-hand side
`ComputeODE2RHS` when the load of the actuator is set from 0 to 1 (the loads are linear in their vector), so any load
type is an actuator - `LoadCoordinate`, `Force`, `Torque` on any marker. `actuators` names these loads, `drives` the
output constraints.

**What #1822 proposed** - a separate local-to-global list for the multipliers, apart from the AE coordinates - is not
needed for either case: in Exudyn every algebraic equation of a constraint has its multiplier as its AE coordinate
(`ComputeMarkerDataStructure` links them, src/Main/CSystemData.h), and both cases above are algebraic. The separation
belongs to the forward simulation with servo constraints, where outputs that do not determine all coordinates (a
flexible arm whose tip follows a path) are enforced by actuators $\Bm \uv$ in place of $\Cm_q\tp \tlambda$: a DAE of
index up to 5 with its internal dynamics, which needs its own integrator. Not proposed (decision 6).

## 5. Tests

- **Mass point on a distance constraint**, the probe of section 2: positions, velocities, accelerations and the drive
  force against analytic expressions, 1e-9; collocated.
- **Slider-crank**, rigid bodies with revolute and prismatic joints, the crank angle prescribed: the slider position,
  velocity and acceleration and the crank torque against the closed-form solution; the torque applied in a forward
  `SolveDynamic` reproduces the crank angle (consistency of the sign and the units).
- **Serial robot** of three links built by `CreateRedundantCoordinateMBS`, the joint angles prescribed: the joint
  torques against `robotics InverseDynamics` (recursive Newton-Euler), 1e-10.
- **Overhead crane**, a trolley with a pendulum load whose position is prescribed, the trolley force as actuator
  (non-collocated): the force against the analytic expression; forward simulation with it.
- **Refusals**: degree of freedom 1 (a drive removed) raises with the count; a dead point stops with its time.

## 6. Decisions for the maintainer

1. **Place and names**: `mbs.SolveKinematic` and `mbs.ComputeInverseDynamics` in python/exudyn/solver.py, bound to
   `MainSystem` as `SolveStatic` and `ComputeSystemDegreeOfFreedom` (proposed) - or a module `exudyn.kinematics`.
2. **Degree of freedom > 0**: refuse with the count of missing drives (proposed) - or the motion with the least
   kinetic energy, which the projection gives but which is not a physical motion.
3. **Output**: arrays and sensor values in the returned dict (proposed); a solution file for the solution viewer in
   addition, if the animation of a mechanism is wanted.
4. **Implementation**: Python on the existing solver calls, one `InitializeSolver` per time point (proposed) - or a
   C++ solver class now; the Python version gives the reference for one later.
5. **Actuators**: collocated drives and non-collocated actuator loads, both in RG13.14 (proposed) - or the collocated
   drives only, which are nearly free after RG13.13.
6. **#1822**: closed as superseded by this concept, with the forward simulation of servo constraints as a new idea
   issue without a plan step (proposed) - or kept open with its description narrowed to servo constraints.

## 7. Steps, proposed as sub-steps once decided

| step | content | effort |
|---|---|---|
| RG13.13.1 | `SolveKinematic` for degree of freedom 0 with its checks; tests mass point, slider-crank, refusals; manual section in solver.md | about a day |
| RG13.14.1 | `ComputeInverseDynamics`, collocated drives; tests slider-crank torque with forward check, serial robot against Newton-Euler | half a day |
| RG13.14.2 | non-collocated actuator loads, $\Bm$ from the right-hand side; test overhead crane; an example of a parallel mechanism | about a day |
