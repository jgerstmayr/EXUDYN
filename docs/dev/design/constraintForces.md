# The reaction forces of the constraints and joints: meaning, sign and frame

A design note for #3553 to #3558 (revision2026c step RG4.41) and #3552 (RG4.40). It says, for each constraint and joint
object, what a user gets from its output variables `Force`, `Torque`, `ForceLocal` and `TorqueLocal`: which quantity,
acting on which marker, in which frame, with which sign, and whether the static and the dynamic solvers agree. The
evaluation of RG4.41.1 to RG4.41.5 is complete; the maintainer decided the questions of section 5 (2026-11-18), and
RG4.41.6 changed the code and wrote the results into the descriptions - the output texts of the items and the general
sections of the constraints and joints (#3558, #3581-#3583). The formulas are plain LaTeX, so that the note renders in
any Markdown preview; the descriptions use the macros of the documentation.

## 1. What a user gets

The convention, confirmed by the maintainer (2026-11-17/18): **the constraint equations are written as marker 1 minus
marker 0, and the reaction output is the force (torque) that the constraint applies to marker 0**; marker 1 gets the
negative (for a torque, without the lever arm). With the ground as marker 0 - the usual order - the output is thus the
force on the ground, the negative of the force that holds the body.

The state of the code after RG4.41.6 (section 3 holds the measurements from before; jointForce3DTest.py checks the
new state):

| object | output | what it is | frame |
|---|---|---|---|
| CoordinateConstraint | Force | $\lambda$, the generalized force on the coordinate of marker 0; marker 1 gets $-k_{m1}\lambda$ | none (a force, or a torque for a rotation coordinate) |
| CoordinateVectorConstraint | Force | $\boldsymbol{\lambda}$; marker 0 gets $\mathbf{X}_{m0}^\mathrm{T}\boldsymbol{\lambda}$, marker 1 $-\mathbf{X}_{m1}^\mathrm{T}\boldsymbol{\lambda}$ | none |
| DistanceConstraint | Force | $\lambda$, the tension: $+\lambda\mathbf{e}$ on marker 0, $-\lambda\mathbf{e}$ on marker 1, $\mathbf{e}$ from marker 0 to marker 1; independent of the marker order | scalar |
| SphericalJoint | Force | the force on marker 0 | global |
| RevoluteJoint2D | Force | the force on marker 0, $[\lambda_0, \lambda_1, 0]$ | global |
| GenericJoint, RevoluteJointZ, PrismaticJointX, HelicalJointZ | ForceLocal | the force on marker 0 | J0 |
| GenericJoint, RevoluteJointZ, PrismaticJointX, HelicalJointZ | TorqueLocal | the torque on marker 0 about its point, from the rows of the equations (#3581); before: the multipliers copied, $(\tau_x, -\tau_y, -\tau_z)$, and $(-\tau_y, \tau_x, 0)$ for the revolute joints | J0 |
| GenericJoint, alternativeConstraints | - | refused (#3582) | - |
| JointUser | Force | $\boldsymbol{\lambda}$ of the user's equations; the force on marker 0 if they are written as marker 1 minus marker 0 | as the equations |
| PrismaticJoint2D | ForceLocal, Torque | the force on marker 0, normal to the axis; the torque on marker 0, global (#3583) | marker 0 |
| JointSliding2D, JointSliding, JointALEMoving2D | Force | the force on marker 0 (the sliding point; the cable or beam is marker 1) | global |
| JointRollingDisc | ForceLocal | the force on marker 1, the disc, (lateral, forward, normal) - the documented exception, as ObjectConnectorRollingDiscPenalty | joint frame of the contact |

$\tau$ is the torque on marker 0 in J0. Static and implicit dynamic solvers give the same values (3.0); the explicit
solvers give 0.

## 2. The solvers (RG4.40, #3552)

All implicit solvers solve $\mathbf{M}\ddot{\mathbf{q}} + \mathbf{C}_\mathbf{q}^\mathrm{T}\boldsymbol{\lambda} = \mathbf{f}$
(solver.md, eq-system-eom): the generalized force of the constraints is
$-\mathbf{C}_\mathbf{q}^\mathrm{T}\boldsymbol{\lambda}$. The static solver had the residual
$\mathbf{f} - \mathbf{K}\mathbf{q} + \mathbf{C}_\mathbf{q}^\mathrm{T}\boldsymbol{\lambda}$ and thus multipliers of the
opposite sign: a NodePoint held at 0.1 against a spring of 100 gave $+10$ after `SolveStatic` and $-10$ after
`SolveDynamic`. Since #3552 and #3562 the ODE2 rows of the static residual are those of the time integration with zero
accelerations, $\mathbf{K}\mathbf{q} - \mathbf{f} + \mathbf{C}_\mathbf{q}^\mathrm{T}\boldsymbol{\lambda}$, with the
Jacobian $\begin{bmatrix}\mathbf{K} & \mathbf{C}_\mathbf{q}^\mathrm{T}\\ \mathbf{C}_\mathbf{q} & \mathbf{0}\end{bmatrix}$, the
layout of the dynamic solvers; the static solutions changed only within the tolerance of Newton.

The explicit solvers (RK44, DOPRI5, ExplicitEuler, ...) compute no multipliers: a CoordinateConstraint to the ground is
eliminated as a fixed coordinate and its `Force` stays 0; constraints between bodies are refused.

## 3. The evidence per class of objects

### 3.1 CoordinateConstraint, CoordinateVectorConstraint (RG4.41.1, #3553)

coordinateConstraintForceTest.py: static, generalized-alpha index 3 and 2, TrapezoidalIndex2, Radau5 (TrapezoidalGGL
and LobattoIIIA4 the same).

- $c = k_{m1} q_{m1} - q_{m0} - l_{off}$ (`factor1` $= k_{m1}$); $-\partial c/\partial q\,\lambda$ gives $+\lambda$ on the
  coordinate of marker 0 and $-k_{m1}\lambda$ on that of marker 1. A node held at 0.1 against a spring of 100, the ground
  as marker 0: `Force` $= -10$; with `factor1` = 2: $-5$; with the markers swapped: $+10$. For a rotation coordinate the
  same as a torque.
- CoordinateVectorConstraint: $\mathbf{c} = \mathbf{X}_{m1}\mathbf{q}_{m1} + \ldots - \mathbf{X}_{m0}\mathbf{q}_{m0} - \ldots$,
  with the quadratic terms $\pm 2\,\mathrm{diag}(\mathbf{q})\mathbf{Y}^\mathrm{T}\boldsymbol{\lambda}$;
  $\mathbf{X}_{m1} = \mathrm{diag}(2, 1)$ holding $(0.1, 0.2)$ against springs of 100 gives $\boldsymbol{\lambda} = (-5, -20)$.

### 3.2 DistanceConstraint, SphericalJoint, RevoluteJoint2D (RG4.41.2, #3554)

jointForceBasicTest.py: a body of mass 2 under gravity 10 in $-y$, at rest, held by the constraint; static,
generalized-alpha index 3 and 2, TrapezoidalIndex2.

- DistanceConstraint: $c = |\mathbf{p}_{m1} - \mathbf{p}_{m0}| - d$; $\lambda = +20$ for the hanging body, in either marker
  order. The velocity level form has the same Jacobian and the same $\lambda$.
- SphericalJoint: $\mathbf{c} = \mathbf{p}_{m1} - \mathbf{p}_{m0}$, global; the ground as marker 0 gives $(0, -20, 0)$, swapped
  $(0, +20, 0)$. A free axis (`constrainedAxes` 0) has the equation $\lambda_i = 0$.
- RevoluteJoint2D: the same, in the plane; a rotated body does not change it.

### 3.3 GenericJoint, RevoluteJointZ, PrismaticJointX, HelicalJointZ, JointUser (RG4.41.3, #3555)

A rigid body held by the joint to the ground, J0 rotated by RotXYZ(0.3, -0.5, 0.7), loaded at the joint point with the
J0 components $\mathbf{f} = (1, 2, 3)$, $\boldsymbol{\tau} = (0.4, -0.5, 0.6)$ in the constrained directions; in equilibrium the
joint acts on the ground with $+\mathbf{f}$, $+\boldsymbol{\tau}$, both in J0 - which is what ForceLocal and TorqueLocal
must give. TorqueLocal measured before #3581 (RG4.41.3) and now (RG4.41.6, jointForce3DTest.py); **bold** the
components that were wrong:

| joint | ForceLocal (J0) | TorqueLocal (J0) before | TorqueLocal (J0) now | expected (on marker 0, in J0) |
|---|---|---|---|---|
| GenericJoint, all 6 axes | (1, 2, 3) | (0.4, **0.5, -0.6**) | (0.4, -0.5, 0.6) | (1, 2, 3), (0.4, -0.5, 0.6) |
| GenericJoint, x, y and the rotations | (1, 2, 0) | (0.4, **0.5, -0.6**) | (0.4, -0.5, 0.6) | (1, 2, 0), (0.4, -0.5, 0.6) |
| GenericJoint, revolute about z | (1, 2, 3) | (**0.5, 0.4**, 0) | (0.4, -0.5, 0) | (1, 2, 3), (0.4, -0.5, 0) |
| RevoluteJointZ | (1, 2, 3) | (**0.5, 0.4**, 0) | (0.4, -0.5, 0) | (1, 2, 3), (0.4, -0.5, 0) |
| PrismaticJointX | (0, 2, 3) | (0.4, **0.5, -0.6**) | (0.4, -0.5, 0.6) | (0, 2, 3), (0.4, -0.5, 0.6) |
| HelicalJointZ (pitch 0.1, $\tau_z = -0.1 f_z$) | (1, 2, 3) | (0.4, **0.5**, -0.3) | (0.4, -0.5, -0.3) | (1, 2, 3), (0.4, -0.5, -0.3) |
| GenericJoint, alternativeConstraints | (1, 2, 3) | (-4, -44, -36) | refused (#3582) | - |

With the markers swapped, ForceLocal and TorqueLocal are now $-\mathbf{f}$ and $-\boldsymbol{\tau}$ for all; a rotated body
and the static or dynamic solver change nothing. ForceLocal was right before and is unchanged.

- ForceLocal: with all translations constrained the equations are global and the output is
  $\mathbf{A}_{J0}^\mathrm{T}\boldsymbol{\lambda}$; with a free translation they are $c_i = \mathbf{a}_i^\mathrm{T}(\mathbf{p}_{m1} - \mathbf{p}_{m0})$
  with the axes of J0. Both give the force on marker 0 in J0.
- TorqueLocal now (#3581): $\boldsymbol{\tau}_{J0} = -\mathbf{A}_{J0}^\mathrm{T}\sum_k \mathbf{D}_{k,\theta_0}\lambda_k$ over all
  rows $\mathbf{D}_k$ of the equations, $\mathbf{D}_{k,\theta_0}$ their columns of the rotation of marker 0
  (JointTorqueOnMarker0 in JointRelativeFrame.h) - the torque on marker 0 about its point, exact at any state, for
  HelicalJointZ including the thread torque of the coupling row.
- TorqueLocal before copied $\lambda_{3..5}$, while the rotation equations are scalar products of the axes
  (JointRelativeFrame.h): $c_3 = \mathbf{z}_0^\mathrm{T}\mathbf{y}_1$, $c_4 = \mathbf{z}_0^\mathrm{T}\mathbf{x}_1$,
  $c_5 = \mathbf{x}_0^\mathrm{T}\mathbf{y}_1$, whose rows are $-\mathbf{x}$, $\mathbf{y}$, $\mathbf{z}$ at aligned frames; the
  torque on marker 0 is $(\lambda_3, -\lambda_4, -\lambda_5)$. For a revolute joint about z the equations are
  $c_3 = \mathbf{z}_0^\mathrm{T}\mathbf{x}_1$ (about y) and $c_4 = \mathbf{z}_0^\mathrm{T}\mathbf{y}_1$ (about x), hence the
  exchange. At a deflected state the rows are no longer the axes, so a copy is wrong beyond the sign.
- alternativeConstraints (experimental): $c_3 = \mathbf{y}_0^\mathrm{T}\mathbf{y}_1 - 1$ and alike - quadratic at aligned
  frames, their rows vanish there. Used by no example or test.
- JointUser: the generalized forces are $-\mathbf{C}_{m0}^\mathrm{T}\boldsymbol{\lambda}$ and
  $-\mathbf{C}_{m1}^\mathrm{T}\boldsymbol{\lambda}$ with the columns of `jacobianUserFunction`.

### 3.4 PrismaticJoint2D, JointSliding2D, JointSliding, JointALEMoving2D (RG4.41.4, #3556)

- PrismaticJoint2D: $c_0 = (\mathbf{p}_{m1} - \mathbf{p}_{m0})^\mathrm{T}\mathbf{n}_1$, $c_1 = \mathbf{t}_0^\mathrm{T}\mathbf{n}_1$;
  ForceLocal $= \mathbf{A}_{m0}^\mathrm{T}(\lambda_0\mathbf{n}_1)$: $(0, +20, 0)$ with the body as marker 0, $(0, -20, 0)$ with
  the ground. $\lambda_1$ is the negative torque on marker 0.
- JointSliding2D: $\mathbf{c} = \mathbf{p}_\mathrm{cable}(s) - \mathbf{p}_{m0}$; a mass point of 2 on a clamped cable gives
  the mean Force $(0, +19.5, 0)$ over 0.2 s (the cable vibrates). `axialForce` enters as $|\mathbf{s}|\,f_\mathrm{ax}$
  along the slope.
- JointSliding, JointALEMoving2D: the same form, by the code (not run).

### 3.5 JointRollingDisc (RG4.41.5, #3557)

The equations are at velocity level, $\mathbf{c} = \mathbf{v}_{C,m1} - \mathbf{v}_{C,m0}$ of the contact point, in (lateral,
forward, normal). ForceLocal $= -\boldsymbol{\lambda}$, the force on the disc (a code comment says so). A disc of mass 2
rolling under gravity 10 with a forward pull of 3 N: ForceLocal $(0, 1.0, 20)$ - the normal force $+mg$ on the disc and
the friction. ObjectConnectorRollingDiscPenalty gives the force on the disc as well.

## 4. For the item descriptions (RG4.41.6, #3558)

- A general section *Constraints and reaction forces* in the kind definitions of the objects
  (`definitions/itemKindDefinitions.py`, the Constraint/Joint entries): the multipliers, the convention of section 1,
  the solvers of section 2, and how to get the force on marker 1 or the force holding a body.
- In each object's detailed description a paragraph *Reaction forces*: its line of the table of section 1, with the
  equation it comes from.
- The output variable texts (`ItemOutputVariable`) say the marker and the frame in one clause.

## 5. The questions and the decisions

Each question with the options, what would change, and a recommendation. Decided by the maintainer 2026-11-18: Q1
marker 0; Q2-Q7 as recommended - TorqueLocal computed (#3581), JointRollingDisc the documented exception,
alternativeConstraints refused (#3582), the output Torque of PrismaticJoint2D (#3583), Q6 and Q7 in the descriptions
only.

**Q1 (decided): which marker the output refers to.** Marker 0 for all, as in section 1. No code changes for the
objects that follow it; the descriptions say it.

**Q2: TorqueLocal of GenericJoint, RevoluteJointZ, PrismaticJointX, HelicalJointZ.**
- (a) Compute TorqueLocal as the torque on marker 0 in J0 from the rows of the rotation equations,
  $\boldsymbol{\tau}_{J0} = -\mathbf{A}_{J0}^\mathrm{T}\sum_k (\partial c_k/\partial\boldsymbol{\theta}_0)\lambda_k$ - one code for
  three, two and one constrained rotations, exact at any state. *Changes*: the sign of the y and z components for the
  joints with three locked rotations, the order and one sign for the revolute ones; every script and sensor that reads
  TorqueLocal of these joints gets other values (in the repository: pistonEngine.py, ROSMobileManipulator.py; no test
  reference, as far as checked); a line in revisions.md.
- (b) Keep the copy and document "the multipliers of the rotation equations $(\tau_x, -\tau_y, -\tau_z)$" per joint.
  *Changes*: nothing in the code; users must convert, and the copy is wrong anyway at a deflected state (compliant
  joints, constraint drift).
- (c) As (a), and keep the old values under a new name for a deprecation period. *Changes*: a second output type
  for an output nobody should want.
- **Recommendation: (a)**; the old values are not a quantity a user can interpret.

**Q3: JointRollingDisc ForceLocal.**
- (a) The force on marker 0, the ground, like all joints. *Changes*: the sign of all three components; the normal
  force of a disc on the ground becomes negative; every script reading wheel loads changes, and
  ObjectConnectorRollingDiscPenalty, which gives the force on the disc, would then differ from the joint it replaces.
- (b) Keep the force on the disc and document it as the one exception, with the reason: the ground is always marker 0
  of a rolling disc, and the wheel load is the quantity read; the same as the penalty connector.
  *Changes*: the description only.
- **Recommendation: (b)**, because both rolling disc items must give the same quantity and the penalty connector is a
  connector, whose forces act on the disc by the convention of the connectors.

**Q4: GenericJoint `alternativeConstraints`.**
- (a) Remove the parameter. *Changes*: a script setting it fails at the dict check; no example or test uses it; allowed
  without deprecation before 1.13 only if it was introduced after 1.11.0 - it is older, so it needs a deprecation
  period (a warning and no effect).
- (b) Replace its equations by a regular set (e.g. the skew-symmetric part of $\mathbf{A}_0^\mathrm{T}\mathbf{A}_1$).
  *Changes*: new code and tests for a feature without users.
- (c) Keep it, refuse it with an error in the consistency check. *Changes*: scripts using it fail with a clear message.
- **Recommendation: (c) now, (a) after the deprecation period**; raise an issue.

**Q5: a torque output of PrismaticJoint2D.**
- (a) Add `Torque`, the torque about z on marker 0, $-\lambda_1$. *Changes*: a new output; nothing existing moves.
- (b) Document that $\lambda_1$ is the negative torque, readable from the coordinates of the multipliers.
- **Recommendation: (a)**, small, and RevoluteJoint2D/PrismaticJoint2D then give all reaction quantities.

**Q6: the reaction of a CoordinateConstraint eliminated by the explicit solvers.**
- (a) Compute it after the step from the residual of the eliminated coordinate ($\mathbf{M}\ddot{\mathbf{q}} - \mathbf{f}$
  in that row). *Changes*: `Force` no longer 0 in explicit runs; one evaluation per output.
- (b) Document that it is 0 there.
- **Recommendation: (b)** now; (a) only if a user asks - the explicit solvers are used for models without constraints.

**Q7: where the force on marker 1 or the holding force is given.**
- (a) Only the descriptions: "the force on marker 1 is the negative".
- (b) New output types, e.g. `ForceMarker1`. *Changes*: a new output type for every constraint.
- **Recommendation: (a)**; a sensor with a factor -1 is enough.
