# The reaction forces of the constraints and joints: meaning, sign and frame

A design note for #3553 to #3558 (revision2026c step RG4.41) and #3552 (RG4.40). It records, for each constraint and
joint object, what its output variables `Force`, `Torque`, `ForceLocal` and `TorqueLocal` give: which quantity (the
Lagrange multiplier, the force on marker $m0$ or on marker $m1$), in which frame, with which sign, and whether the
static and the dynamic solvers agree. After the evaluation the results go into the item descriptions (#3558); this
note keeps only what is internal.

## 1. The questions per object

1. **Quantity**: the multiplier $\lambda$ itself, or a force or torque derived from it; the factors (scaling of the
   constraint equation, the index 2 / velocity level form, `factorValue1`, ...).
2. **Acting on**: marker $m0$ or marker $m1$ (the force on the other is the negative, for a torque only without a lever
   arm).
3. **Frame**: global, the joint frame $J0$ of marker $m0$, the joint frame $J1$ of marker $m1$, or mixed - for a
   torque given by multipliers of constraints written in different frames (GenericJoint with free rotations).
4. **Sign**: the force a user expects, e.g. a body hanging on the joint against gravity $g$ in $-y$: the force on the
   body is $+m g$ in $y$.
5. **Solvers**: the same value after `SolveStatic`, after `SolveDynamic` (generalized-alpha, the explicit solvers with
   constraints), and with `offsetUserFunction` or `activeConnector=False`.

## 2. The output variables today

From the generated reference pages (2026-11-17):

| object | force output | torque output | described as |
|---|---|---|---|
| CoordinateConstraint | Force $\lambda_0$ | - | the scalar multiplier |
| CoordinateVectorConstraint | Force $\tlambda$ | - | the vector of multipliers |
| DistanceConstraint | Force $\lambda_0$ | - | the scalar multiplier |
| SphericalJoint | Force, global | - | the joint force |
| RevoluteJoint2D | Force $[\lambda_0,\lambda_1,0]$, global | - | the force on marker $m0$ |
| GenericJoint | ForceLocal, $J0$ | TorqueLocal, $J0$ | "depending on the configuration, may not be the torque vector" |
| RevoluteJointZ | ForceLocal, $J0$ | TorqueLocal, $J0$ | torque about $z$ is zero |
| PrismaticJointX | ForceLocal, $J0$ | TorqueLocal, $J0$ | as GenericJoint |
| HelicalJointZ | ForceLocal, $J0$ | TorqueLocal, $J0$ | the axial force and its thread torque |
| JointUser | Force $\tlambda$ | - | the multipliers |
| PrismaticJoint2D | ForceLocal, $J0$ | - | the force on marker $m0$ normal to the axis; the torque $\lambda_1$ not included |
| JointSliding2D, JointSliding, JointALEMoving2D | Force (3D) | - | not specified |
| JointRollingDisc | ForceLocal, $J1$ | - | the contact forces on the disc |

## 3. Findings

### 3.0 The solvers (RG4.40, #3552)

All implicit solvers solve $\Mm\ddot\qv + \Cm_\qv\tp\tlambda = \fv$ (solver.md, eq-system-eom): the generalized force of
the constraints on the coordinates is $-\Cm_\qv\tp\tlambda$. The static solver had the residual
$\fv - \Km\qv + \Cm_\qv\tp\tlambda$, the negative of the dynamic one but with the same sign of the reaction term, so its
multipliers had the opposite sign: a NodePoint held at 0.1 against a spring of 100 gave $+10$ after `SolveStatic`
and $-10$ after `SolveDynamic`. Since #3552 and #3562 the ODE2 rows of the static residual are those of the time
integration with zero accelerations, $\Km\qv - \fv + \Cm_\qv\tp\tlambda$ (and $-\Cm_\yv\tp\tlambda$ in the ODE1 rows, as
there), the Jacobian $\left[\begin{smallmatrix}\Km & \Cm_\qv\tp\\ \Cm_\qv & 0\end{smallmatrix}\right]$ - symmetric for a
symmetric $\Km$, the layout of the dynamic solvers and of the linearization in `exudyn.solver`; the derivative of the
reaction forces by $\qv$, which `JacobianODE2RHS` adds, has the sign of the residual - before #3552 it had the opposite
sign in the static solver; the static solutions changed only within the tolerance of Newton (rightAngleFrame.py to
1e-15 after the sign, ANCFslidingAndALEjointTest.py 7e-10). Negating the ODE2 rows in residual and Jacobian (#3562)
does not change the Newton iterates.

The explicit solvers (RK44, DOPRI5, ExplicitEuler, ...) do not compute multipliers: a CoordinateConstraint to the
ground is eliminated as a fixed coordinate, its `Force` stays 0; constraints between bodies are refused.

### 3.1 CoordinateConstraint, CoordinateVectorConstraint (RG4.41.1, #3553)

Checked with coordinateConstraintForceTest.py (static, generalized-alpha index 3 and 2, TrapezoidalIndex2, Radau5;
TrapezoidalGGL and LobattoIIIA4 give the same).

- **Quantity**: `Force` is the multiplier $\lambda$ of $c = k_{m1} q_{m1} - q_{m0} - l_{off}$ (`factor1` $= k_{m1}$),
  unscaled.
- **Acting on**: $-\partial c/\partial q\,\lambda$ is the generalized force: $+\lambda$ on the coordinate of marker 0,
  $-k_{m1}\lambda$ on that of marker 1. With the ground as marker 0 - the usual order - `Force` is the force on the
  ground, the negative of the force that holds the node: a node held at 0.1 against a spring of 100 needs $+10$,
  `Force` is $-10$; with `factor1` = 2 it is $-5$; with the markers swapped $+10$.
- **Frame**: none - a generalized force of the coordinate; for a rotation coordinate a torque (a 2D rigid body held
  against a torsional spring: $-10$ for the torque $+10$ on the body).
- **CoordinateVectorConstraint**: `Force` is $\tlambda$ of $\cv = \Xm_{m1}\qv_{m1} + \ldots - \Xm_{m0}\qv_{m0} - \ldots$;
  the generalized forces are $\Xm_{m0}\tp\tlambda$ on marker 0 and $-\Xm_{m1}\tp\tlambda$ on marker 1 (with the
  quadratic terms $\pm 2\,\mathrm{diag}(\qv)\Ym\tp\tlambda$); $\Xm_{m1} = \mathrm{diag}(2, 1)$ holding $(0.1, 0.2)$ against
  springs of 100 gives $\tlambda = (-5, -20)$.
- **Solvers**: the same value in all implicit solvers and the static solver (#3552); 0 in the explicit solvers.
- **For the description** (#3558): "`Force`: the Lagrange multiplier $\lambda$, the generalized force on marker 0;
  the force on marker 1 is $-k_{m1}\lambda$. With the ground as marker 0, the force holding the node is $-\lambda$."
  Whether the output should rather give the force on marker 1 (what a user holding a node expects) is a decision of
  the maintainer for RG4.41.6; it would change the sign for every script.

### 3.2 DistanceConstraint, SphericalJoint, RevoluteJoint2D (RG4.41.2, #3554)

Checked with jointForceBasicTest.py (static, generalized-alpha index 3 and 2, TrapezoidalIndex2): a body of mass 2
under gravity 10 in $-y$, at rest in the equilibrium, held by the constraint.

- **DistanceConstraint**: `Force` is $\lambda$ of $c = |\pv_{m1} - \pv_{m0}| - d$, unscaled. With $\ev$ the unit vector
  from marker 0 to marker 1, $-\partial c/\partial\pv_{m0}\,\lambda = +\lambda\ev$ acts on marker 0 and $-\lambda\ev$ on
  marker 1: $\lambda > 0$ pulls the markers together - **positive in tension**, $+20$ for the hanging body, independent
  of the order of the markers. The velocity level form $\ev\tp(\vv_{m1} - \vv_{m0})$ has the same Jacobian and gives the
  same $\lambda$. No frame: a scalar.
- **SphericalJoint**: `Force` is $\tlambda$ of $\cv = \pv_{m1} - \pv_{m0}$ in global coordinates, the force on marker 0;
  marker 1 gets $-\tlambda$. With the ground as marker 0, $(0, -20, 0)$ - the force on the ground, the negative of the
  force that holds the body; with the markers swapped $(0, +20, 0)$. An axis with `constrainedAxes` 0 has the equation
  $\lambda_i = 0$, so its component is 0.
- **RevoluteJoint2D**: `Force` is $[\lambda_0, \lambda_1, 0]$ of $\cv = (\pv_{m1} - \pv_{m0})_{xy}$, global, the force on
  marker 0, the same signs as SphericalJoint; a 2D body rotated by 0.7 does not change it (the marker positions only).
- **Solvers**: the same values in the static and all implicit solvers.
- **The common rule** of the three and of the coordinate constraints (3.1): $\cv$ is a function of marker 1 minus
  marker 0, and `Force` is $\tlambda$, the force on marker 0 - for the distance a positive tension. The maintainer
  (2026-11-17) prefers this one interpretation for all, positive on marker 0, although a user holding a body by a joint
  to the ground expects the opposite sign.
- **For the description** (#3558): DistanceConstraint "`Force`: the tension $\lambda$; the force on marker 0 is
  $\lambda\ev$, on marker 1 $-\lambda\ev$, $\ev$ the unit vector from marker 0 to marker 1"; SphericalJoint and
  RevoluteJoint2D "`Force`: the force of the joint on marker 0, in global coordinates; marker 1 gets the negative".

### 3.3 GenericJoint, RevoluteJointZ, PrismaticJointX, HelicalJointZ, JointUser (RG4.41.3, #3555)

Checked with a rigid body held by the joint to the ground, the joint frame J0 rotated by $\Rot$ = RotXYZ(0.3, -0.5,
0.7), loaded at the joint point by a force and a torque with the J0 components $\fv = (1, 2, 3)$, $\ttau = (0.4, -0.5,
0.6)$ - only in the constrained directions; static solver, and generalized-alpha where a free axis makes the static
problem singular. In equilibrium the joint acts on the ground (marker 0) with $+\fv$, $+\ttau$. The rule of 3.2 asks
for `ForceLocal` = $\fv$ and `TorqueLocal` = $\ttau$, in J0; with the markers swapped $-\fv$, $-\ttau$.

| joint | ForceLocal | TorqueLocal | expected (on marker 0, in J0) |
|---|---|---|---|
| GenericJoint, all 6 axes | (1, 2, 3) | (0.4, **0.5, -0.6**) | (1, 2, 3), (0.4, -0.5, 0.6) |
| GenericJoint, x, y and the rotations | (1, 2, 0) | (0.4, **0.5, -0.6**) | (1, 2, 0), (0.4, -0.5, 0.6) |
| GenericJoint, revolute about z | (1, 2, 3) | (**0.5, 0.4**, 0) | (1, 2, 3), (0.4, -0.5, 0) |
| RevoluteJointZ | (1, 2, 3) | (**0.5, 0.4**, 0) | (1, 2, 3), (0.4, -0.5, 0) |
| PrismaticJointX | (0, 2, 3) | (0.4, **0.5, -0.6**) | (0, 2, 3), (0.4, -0.5, 0.6) |
| HelicalJointZ (pitch 0.1, $\tau_z = -0.1 f_z$) | (1, 2, 3) | (0.4, **0.5**, -0.3) | (1, 2, 3), (0.4, -0.5, -0.3) |
| GenericJoint, alternativeConstraints | (1, 2, 3) | (-4, -44, -36) | - |

- **ForceLocal is right for all**: the force on marker 0 in J0. With all three translations constrained the
  equations are global, $\cv = \pv_{m1} - \pv_{m0}$, and the output is $\Rot_{J0}\tp\tlambda$; with a free translation
  they are $c_i = \av_i\tp(\pv_{m1} - \pv_{m0})$ with the axes $\av_i$ of J0, and $\lambda_i$ is the J0 component
  already. Both are the same quantity; the frame of $\tlambda$ itself differs, which only matters for the residual.
  Swapped markers: the negative. Static and dynamic agree; a rotated body changes nothing.
- **TorqueLocal is not one rule.** It is $\lambda_{3..5}$ unchanged, while the rotation equations are scalar products
  of the axes (JointRelativeFrame.h): $c_3 = \zv_0\tp\yv_1$, $c_4 = \zv_0\tp\xv_1$, $c_5 = \xv_0\tp\yv_1$ with the
  rows $(\zv_0\times\yv_1)$, $(\zv_0\times\xv_1)$, $(\xv_0\times\yv_1)$ = $-\xv$, $\yv$, $\zv$ at the aligned frames. The
  torque on marker 0 is $-\sum_k (\partial c_k/\partial\ttheta_0)\lambda_k$ = $(\lambda_3, -\lambda_4, -\lambda_5)$:
  **the components about y and z have the wrong sign** (GenericJoint, PrismaticJointX, the rotations of HelicalJointZ).
  For a revolute joint about z the equations are $c_3 = \zv_0\tp\xv_1$ (the rotation about y) and $c_4 =
  \zv_0\tp\yv_1$ (about x): **TorqueLocal holds $(-\tau_y, \tau_x, 0)$** - exchanged, and one sign wrong
  (GenericJoint with a free rotation, RevoluteJointZ). This is the mix the maintainer suspected (2026-11-17), though not
  of two body frames: of the order and the sign of the equations.
- HelicalJointZ: the third component $-p\lambda_2$ is the torque about z on marker 0, right.
- **alternativeConstraints** (experimental, three rotations): $c_3 = \xv_0\tp(\yv_1\times\zv_0) - 1 = \yv_0\tp\yv_1 - 1$,
  and likewise for the others - quadratic at the aligned frames, their rows vanish there. The Jacobian of the
  rotations is singular at the solution, the multipliers meaningless (TorqueLocal (-4, -44, -36), with the markers
  swapped even ForceLocal wrong). Not a matter of the output; the equations themselves.
- **JointUser**: `Force` is $\tlambda$ of the user's equations; the generalized forces on the markers are
  $-\Cm_{m0}\tp\tlambda$ and $-\Cm_{m1}\tp\tlambda$ with the columns of `jacobianUserFunction` - the same rule, for
  $\cv$ of marker 1 minus marker 0 the force on marker 0.
- **Proposal for RG4.41.6** (for the maintainer): TorqueLocal the torque on marker 0 in J0 for all 3D joints,
  computed from the rows instead of copied, $\LU{J0}{\ttau} = -\Rot_{J0}\tp \sum_{k} (\partial c_k/\partial\ttheta_0)\lambda_k$
  over the rotation equations - exact at any state, the same code for the three, two and one constrained
  rotations; it changes the sign of two components (and the order for the revolute joints) of an output that users
  read, so a line in revisions.md. alternativeConstraints: raise an issue (remove, or other equations).

### 3.4 PrismaticJoint2D, JointSliding2D, JointSliding, JointALEMoving2D (RG4.41.4, #3556)

- **PrismaticJoint2D**: $c_0 = (\pv_{m1} - \pv_{m0})\tp\nv_1$ with the normal $\nv_1$ of marker 1, $c_1 = \tv_0\tp\nv_1$ for
  the rotation. `ForceLocal` = $\Rot_{m0}\tp(\lambda_0\nv_1)$, the force on marker 0 in the frame of marker 0 - checked:
  a rigid body 2D of mass 2 under gravity 10 held by the joint, $(0, +20, 0)$ with the body as marker 0, $(0, -20, 0)$
  with the ground as marker 0. Follows the rule. There is no torque output; $\lambda_1$ is the negative of the torque on
  marker 0 ($c_1 = \sin(\varphi_0 - \varphi_1)$), only visible in the AE coordinates.
- **JointSliding2D**: with the classical formulation $\cv = \pv_\mathrm{cable}(s) - \pv_{m0}$, marker 1 the cable;
  `Force` = $(\lambda_0, \lambda_1, 0)$, global, the force on marker 0 - checked: a mass point of 2 hanging on a clamped
  cable, the mean Force over 0.2 s $(0, +19.5, 0)$ (the cable vibrates; the static problem is singular in the sliding
  coordinate). Follows the rule. `axialForce` $f_\mathrm{ax}$ enters as $\sv\tp\tlambda = |\sv|\, f_\mathrm{ax}$, the force on
  marker 0 along the slope $\sv$ of the cable.
- **JointSliding**, **JointALEMoving2D**: the same form, $\cv = \pv_\mathrm{beam}(s) - \pv_{m0}$, `Force` the
  global $\tlambda$ - the force on marker 0, by the code (not run); JointALEMoving2D with `usePenaltyFormulation` the
  same with the penalty term.

### 3.5 JointRollingDisc (RG4.41.5, #3557)

- The equations are at velocity level, $\cv = \vv_{C,m1} - \vv_{C,m0}$ of the contact point, in the local frame
  (lateral, forward, normal) of the joint; by the rule $\tlambda$ is the force on marker 0, the ground.
- **`ForceLocal` = $-\tlambda$, the force on marker 1, the disc** - deliberately (code comment "lambda should be force
  acting on disc"), in (lateral, forward, normal). Checked: a disc of mass 2 rolling under gravity 10 with a forward
  pull of 3 N: ForceLocal $(0, 1.0, 20)$ - the normal force $+mg$ on the disc, the friction $-F J/(J + m r^2) = -1$
  along $-\yv$ = +1 along the forward direction $\wv_1\times\nv_0 = -\yv$.
- **The exception to the rule.** For the maintainer: either ForceLocal the force on marker 0 like all others (the
  normal force then negative for a disc on the ground), or keep the force on the disc as the documented exception -
  for a rolling disc the force on the disc is what a user reads (wheel loads), and the ground is always marker 0 here.

### 3.5 JointRollingDisc (RG4.41.5, #3557)

Open.

## 4. For the item descriptions (#3558)

A general section on the constraints (the multipliers, the reaction forces, the sign convention, the solvers) in the
kind definitions of the objects, and per object one paragraph *Reaction forces* in its detailed description.
