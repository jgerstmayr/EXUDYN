# The reaction forces of the constraints inside

How the constraints and joints turn their Lagrange multipliers into the outputs `Force`, `ForceLocal`, `Torque` and
`TorqueLocal`, why the static and the dynamic solvers give the same values, the decisions behind the convention and the
tests that check it (#3552-#3558, #3581-#3583). What a user gets, item by item, is the table in the general section of
the constraints, *Reaction forces: the convention* ({ref}`sec-constraint-reactionforces`), and the derivation for users
is *The reaction forces of a constraint* in the solver page ({ref}`sec-constraintreactionforces`); neither is repeated
here.

## 1. Copy or compute

By the derivation in the solver page, the multipliers of equations that are a difference of positions, marker 1 minus
marker 0, *are* the force on marker 0; such an output is a copy of the algebraic coordinates, at no cost and exact.
Only where the equations are not such a difference does an item compute its output from the rows (section 3).

## 2. The static solver

`CSolverStatic` (`src/Solver/CSolverStatic.cpp`) writes its ODE2 rows as those of the time integration with zero
accelerations, left-hand side minus right-hand side,

$$
\mathbf{r} = \mathbf{K}\mathbf{q} - \mathbf{f} + \mathbf{C}_\mathbf{q}^\mathrm{T}\boldsymbol{\lambda}, \qquad
\mathbf{J} = \begin{bmatrix}\mathbf{K} & \mathbf{C}_\mathbf{q}^\mathrm{T}\\ \mathbf{C}_\mathbf{q} & \mathbf{0}\end{bmatrix}
$$

(`ode2Residual *= -1`, `JacobianODE2RHS` with the factor $-1$, `JacobianAE` with $\mathbf{C}_\mathbf{q}^\mathrm{T}$
as in the time integration; #3552, #3562). The multipliers have thus the meaning and the sign of those of the implicit
integrators, and so have all outputs derived from them. The ODE1 rows get $-\mathbf{C}_\mathbf{y}^\mathrm{T}\boldsymbol{\lambda}$,
as the ODE2 rows, unless `staticSolver.constrainODE1Coordinates` (#3143). The stabilizer term of the mass matrix
enters with the same sign as the residual. The choice fixes the sign of $\boldsymbol{\lambda}$ only; the solution
$\mathbf{q}$ does not depend on it.

The explicit integrators (`CSolverExplicit.cpp`) set the algebraic coordinates to 0 and compute no multipliers. With
`explicit.eliminateConstraints` they eliminate an `ObjectConnectorCoordinate` to the ground as a prescribed coordinate,
whose `Force` stays 0; any other constraint is refused. The reaction could be recovered from the residual
$\mathbf{M}\ddot{\mathbf{q}} - \mathbf{f}$ of the eliminated row, but it is not, since the explicit integrators are used
for models without constraints.

## 3. Per class of items

**Copies of the multipliers** (`src/ImplObjects/`):

| item | equations | output |
|---|---|---|
| `CObjectConnectorCoordinate` | $g = k_{m1} q_{m1} - q_{m0} - l_\mathrm{off}$ | $\lambda$; marker 1 gets $-k_{m1}\lambda$ |
| `CObjectConnectorCoordinateVector` | $\mathbf{g} = \mathbf{X}_{m1}\mathbf{q}_{m1} - \mathbf{X}_{m0}\mathbf{q}_{m0} + \ldots$ | $\boldsymbol{\lambda}$; the quadratic terms add $\pm 2\,\mathrm{diag}(\mathbf{q})\mathbf{Y}^\mathrm{T}\boldsymbol{\lambda}$ |
| `CObjectConnectorDistance` | $g = \lvert\mathbf{p}_{m1} - \mathbf{p}_{m0}\rvert - d$ | $\lambda$: $\partial g/\partial\mathbf{p}_0 = -\mathbf{e}$, so $\lambda\mathbf{e}$ on marker 0, the tension, independent of the order; the velocity level has the same rows |
| `CObjectJointSpherical`, `CObjectJointRevolute2D` | $\mathbf{g} = \mathbf{p}_{m1} - \mathbf{p}_{m0}$, global | $[\lambda_0, \lambda_1, \lambda_2]$, $[\lambda_0, \lambda_1, 0]$; a free axis has $\lambda_i = 0$ |
| `CObjectJointSliding`, `CObjectJointSliding2D` (`useClassicalFormulation`), `CObjectJointALEMoving2D` | $\mathbf{g} = \mathbf{r}(s) - \mathbf{p}_{m0}$, the beam or cable is marker 1 | the multipliers of the position rows, global |
| `CObjectJointUser` | the user's $\mathbf{g}$ and `jacobianUserFunction` | $\boldsymbol{\lambda}$; the force on marker 0 only if the user writes marker 1 minus marker 0 |

`ObjectJointSliding2D` with `useClassicalFormulation=False` has the equations $\lambda_0 = 0$,
$\Delta\mathbf{p}^\mathrm{T}\mathbf{n} = 0$ with the unnormalized normal $\mathbf{n}$ of the slope, and
$\Delta\mathbf{p}^\mathrm{T}\mathbf{r}' = 0$ for $s$; its `Force` is $\lambda_1\mathbf{n}$, the global force on marker
0, as $-\partial g_1/\partial\mathbf{p}_0 = \mathbf{n}$ (#3603). In both formulations the algebraic coordinate 2 is the
increment of the sliding coordinate $s$ in the step and no multiplier: the row of its equation in $\mathbf{C}_\mathbf{q}$
is zero, so that $\mathbf{C}_\mathbf{q}^\mathrm{T}$ times the algebraic coordinates has no term of $s$, which acted as a
force proportional to the step size; the equation of $s$ keeps only its derivative by $s$ and the multipliers
(`slidingJoint2DReactionTest.py`). The sliding joints of #3556 were checked by the code and by one run: a mass point of 2 on a clamped cable under gravity 10 gives the mean `Force` $(0, 19.5, 0)$ over 0.2 s, the
cable vibrating.

**The 3D joints with a joint frame** - `CObjectJointGeneric`, `CObjectJointRevoluteZ`, `CObjectJointPrismaticX`,
`CObjectJointHelicalZ` - build their equations and rows in `src/System/JointRelativeFrame.h` (systemJacobians.md, and
helicalJoint.md for the screw). `ForceLocal`: with all three translations constrained the equations are
$\mathbf{p}_{m1} - \mathbf{p}_{m0}$ in global coordinates and the output is $\mathbf{A}_{J0}^\mathrm{T}\boldsymbol{\lambda}_{0..2}$;
otherwise they are $\mathbf{a}_i^\mathrm{T}(\mathbf{p}_{m1} - \mathbf{p}_{m0})$ with the axes of J0 and the output is
$\boldsymbol{\lambda}_{0..2}$ itself (PrismaticJointX, HelicalJointZ, a GenericJoint with a free translation). Either way
the force on marker 0 in J0.

`TorqueLocal` is computed by the formula of the solver page, in `JointTorqueOnMarker0` (#3581): the sum over all rows
$\mathbf{D}_k$ of the equations of their columns $\mathbf{D}_{k,\theta_0}$ of the rotation increment of marker 0, times
$-\lambda_k$, rotated into J0 - the rotational part of $-\mathbf{C}^\mathrm{T}\boldsymbol{\lambda}$ on marker 0, about its
point. The rows
are recomputed at the output by the same function that the solver uses (`JointGenericEquations`,
`JointFixedAxesEquations`, `HelicalJointEquations`), with the offset user function of GenericJoint. The rotation
equations are scalar products of axes, $c_3 = \mathbf{z}_0^\mathrm{T}\mathbf{y}_1$, $c_4 = \mathbf{z}_0^\mathrm{T}\mathbf{x}_1$,
$c_5 = \mathbf{x}_0^\mathrm{T}\mathbf{y}_1$, whose rows at aligned frames are $-\mathbf{x}$, $\mathbf{y}$, $\mathbf{z}$
(for the revolute joints about z, $c_3$ and $c_4$ in the other order); their multipliers are therefore not the torque
components, and at a deflected state the rows are no longer the axes. The sum is exact at any state, needs one code for
three, two or one constrained rotations, and contains for HelicalJointZ the thread torque $-h\lambda_2$ of the coupling
row and the moments of the translation rows.

**The items with own outputs**:

- `CObjectJointPrismatic2D`: $g_0 = (\mathbf{p}_{m1} - \mathbf{p}_{m0})^\mathrm{T}\mathbf{n}_1$, $g_1 = \mathbf{t}_0^\mathrm{T}\mathbf{n}_1$.
  `ForceLocal` $= \mathbf{A}_{m0}^\mathrm{T}(\lambda_0\mathbf{n}_1)$; `Torque` $= -\lambda_1\,(\mathbf{t}_0\times\mathbf{n}_1)$,
  global, from $\delta(\mathbf{t}_0^\mathrm{T}\mathbf{n}_1) = (\mathbf{t}_0\times\mathbf{n}_1)^\mathrm{T}\delta\boldsymbol{\theta}_0 + \ldots$ (#3583).
- `CObjectJointRollingDisc`: the equations are on the velocity level, $\mathbf{v}_{C,m1} - \mathbf{v}_{C,m0}$ of the
  contact point, projected on (lateral, forward, normal) (`COBJECTJOINTROLLINGDISC_LOCALCONSTRAINTS`); `ForceLocal`
  $= -\boldsymbol{\lambda}$, the force on marker 1, the disc. One run: a disc of mass 2 rolling under gravity 10, pulled
  forward with 3 N, gives $(0, 1.0, 20)$, the normal force $+mg$ on the disc and the friction.

## 4. The decisions

- **Marker 0** for all outputs: it is what the multipliers are when the equations are written as marker 1 minus
  marker 0, so most items output a copy, without a sign. The force on marker 1, or the force holding a
  body hung on the ground, is a sensor with the factor $-1$; there is no output type per marker.
- **TorqueLocal computed from the rows** and not documented as the multipliers: a copy of the multipliers is no
  quantity a user can interpret, and wrong beyond the sign at a deflected joint (compliant joints, drift). The
  conversion of recorded values is in the revisions page.
- **JointRollingDisc the exception** (the force on the disc): the ground is always its marker 0 and the wheel load is
  the quantity read; `ObjectConnectorRollingDiscPenalty`, a connector whose forces act on the disc, gives the same
  quantity, and the two items replace each other.
- **`alternativeConstraints` of GenericJoint refused** by `CheckPreAssembleConsistency`
  (`src/System/checkPreAssembleConsistenciesObjects.cpp`, #3582): its equations, $\mathbf{y}_0^\mathrm{T}\mathbf{y}_1 - 1$
  and alike, are quadratic at aligned frames, their rows vanish there, the Jacobian is singular at the solution and the
  multipliers meaningless. No example or test uses it.
- **A `Torque` for PrismaticJoint2D**, so that the 2D joints give all their reaction quantities, as RevoluteJoint2D.
- **No reaction in explicit runs**: section 2.

## 5. Tests

| test model | what |
|---|---|
| `coordinateConstraintForceTest.py` | #3552, #3553: a NodePoint held at 0.1 against a spring of 100, the ground as marker 0: `Force` $-10$; `factor1` 2: $-5$; markers swapped: $+10$; a rotation coordinate; CoordinateVectorConstraint with $\mathbf{X}_{m1} = \mathrm{diag}(2,1)$: $(-5, -20)$. Static, generalized-alpha index 3 and 2, TrapezoidalIndex2, Radau5 |
| `jointForceBasicTest.py` | #3554: mass 2 under gravity 10 in $-y$: DistanceConstraint $\lambda = +20$ in either order; SphericalJoint and RevoluteJoint2D $(0, -20, 0)$, swapped $(0, +20, 0)$, a rotated 2D body unchanged; the same solvers |
| `jointForce3DTest.py` | #3555, #3581-#3583, #3588: a rigid body on the joint to the ground, J0 rotated by RotXYZ(0.3, -0.5, 0.7), loaded in J0 by $\mathbf{f} = (1, 2, 3)$, $\boldsymbol{\tau} = (0.4, -0.5, 0.6)$ in the constrained directions: ForceLocal $\mathbf{f}$, TorqueLocal $\boldsymbol{\tau}$, swapped $-\mathbf{f}$, $-\boldsymbol{\tau}$, static and generalized-alpha, rotated body; HelicalJointZ with $\tau_z = -h f_z$; the Torque of PrismaticJoint2D; alternativeConstraints refused; the spring-dampers against the constraints |
| `helicalJointTest.py` | $\lambda_2 = F - m h\ddot\varphi$ of the screw |
