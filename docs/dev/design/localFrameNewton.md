# Modified Newton in the local frame (revision1.15 group RG29, #2110)

A design note of the implicit solvers' modified Newton with the Jacobian kept in a local, co-rotated frame. The
evaluation of RG13.15 (in scripts, 2026-12-17, three rounds) showed that rotating structures need far fewer Jacobian
updates. The maintainer decided on 2026-12-17 to follow this way. This note gives the design and the questions of the
design with the maintainer's decisions (section 4). Stages 1-3 of section 6 are the steps RG29.1-RG29.3 of the plan,
followed by RG29.4 (the test models into the regular tests) and RG29.5 (the performance models); stages 4-6 are decided
after RG29.3.

The evaluation scripts and their outputs are in `tmp/RG13.15` (untracked, Q12): `lfHelper.py` is a Python Newton for
the C++ generalized-alpha solver (through `SetUserFunctionNewton`), with the counts of the C++ modified Newton
reproduced exactly; `RG13.15_evaluation.md` has the full tables.

## 1. The method

Generalized-alpha solves `r(q) = 0` per step with Newton, `J dq = r`. Here
`J = beta' M + gamma' D + K (+ C_q^T, C_q)`, and the increments of velocity and acceleration are
`gamma' dq` and `beta' dq`. Modified Newton keeps the factorized `J0` over iterations and steps and updates it when
the contraction is poor.

Each node k gives an invertible transformation `T_k` of its coordinates (block diagonal `T`, the identity where a
node has none). Substitute `dq = T dx` and multiply the equations by `T^T` (virtual work):

```
(T^T J T) dx = T^T r
```

The **local Jacobian** `A = T^T J T` stays nearly constant while the structure rotates. It is what modified Newton
keeps: `A0 = T0^T J0 T0` at the update. Because `A0^-1 = T0^-1 J0^-1 T0^-T`, its factorization is that of the
assembled `J0`:

```
dq = T A0^-1 T^T r = dR J0^-1 dR^T r,        dR = T T0^-1   (per node block; = T T0^T for an orthogonal T)
```

Per iteration this costs two small block products per node, on the residual and on the increment. Assembly,
factorization and the integration formulas stay unchanged.

**Why it is exact for a rigid rotation.** Let a global rotation `Q` act on all coordinates. For absolute-coordinate
formulations (solid FE, ANCF, geometrically exact beams) and for rigid bodies with Euler parameters, the equations
are equivariant: `J(Qq) = T(Q) J(q) T(Q)^T`. The evaluation checked this to 1e-15. The velocities and accelerations
take the same `T`, since the relations `dv = gamma' dq` and `da = beta' dq` are the same scalars for every coordinate.
So the rotation is removed from the drift of the kept Jacobian, and only the drift by deformation remains.

## 2. What the evaluation showed

Newton iterations per step, Jacobian updates per step and CPU time, each as C++ modified Newton -> local frame (T at
the start of the step). The CPU time is that of the C++ solver for the counts of the run: the counts times the costs per
Jacobian (computation and factorization) and per Newton iteration (residual and back substitution), measured by the
solver timer of the C++ runs; the Python Newton of the evaluation is slower by its overhead and is not timed here.
The solution changes only within the Newton tolerance.

| model | h | it./step | Jac./step | CPU time [s] | remark |
|---|---|---|---|---|---|
| Hex8 rotor (ObjectSolidFEM, 243 unknowns), 50 rad/s | 1e-3 | 8.82 -> 5.96 | 0.499 -> 0.002 | 0.917 -> 0.399 | one best-fit rotation for the whole mesh |
| Hex8 rotor, 50 rad/s | 5e-3 | 11.6 -> 7.37 | 5.47 -> 0.530 | 0.749 -> 0.142 | |
| Hex8 rotor, 200 rad/s, 25 % strain | 1e-3 | 8.97 -> 8.91 | 1.76 -> 1.52 | 1.24 -> 1.12 | deformation dominates: neutral |
| ANCF cable 2D pendulum over the top | 2e-3 | 7.19 -> 5.42 | 0.674 -> 0.005 | 0.107 -> 0.045 | node frame from the slope |
| ANCF cable 2D pendulum over the top | 5e-3 | 7.58 -> 7.06 | 1.12 -> 0.068 | 0.085 -> 0.037 | |
| robot, 7 rigid bodies (Euler parameters) + 7 revolute joints, 2 rev/s | 1e-3 | 7.81 -> 6.90 | 0.125 -> 0.023 | 0.045 -> 0.037 | joint equations rotated (without: 0.131) |
| the same robot | 4e-3 | 9.20 -> 7.20 | 0.745 -> 0.080 | 0.032 -> 0.017 | |
| the same robot, 5 rev/s, no gravity | 1e-3 | 8.47 -> 5.00 | 0.250 -> 0.006 | 0.029 -> 0.015 | |
| the robot with Tait-Bryan nodes | 1e-3 | 6.71 -> 6.82 | 0.341 -> 0.017 | 0.067 -> 0.045 | angles with `GLocal^-1`; untransformed: 0.201 Jac./step |
| the robot with Tait-Bryan nodes | 4e-3 | 6.80 -> 7.10 | 1.06 -> 0.068 | 0.030 -> 0.013 | untransformed: 0.972 Jac./step |
| hinged L-shaped GE beam 2D | 2e-3 | 7.64 -> 7.97 | 0.580 -> 0.216 | 0.051 -> 0.039 | Newton matrix dominated by the mass |
| falling chain, 10 rigid bodies + SpringDamper | 2e-3 | 7.72 -> 7.86 | 0.178 -> 0.167 | 0.062 -> 0.062 | the spring tension changes the Jacobian |
| falling chain, 10 rigid bodies + SpringDamper | 1e-3 | 7.09 -> 6.63 | 0.042 -> 0.014 | 0.142 -> 0.132 | |
| the same chain spinning (lasso), no gravity | 1e-3 | 6.70 -> 5.72 | 0.025 -> 0.001 | 0.057 -> 0.048 | |
| falling chain, 10 rigid bodies + RigidBodySpringDamper | 2e-3 | 7.26 -> 7.31 | 0.108 -> 0.052 | 0.071 -> 0.064 | |
| falling chain, 10 rigid bodies + RigidBodySpringDamper | 1e-3 | 6.93 -> 6.78 | 0.051 -> 0.003 | 0.125 -> 0.108 | |
| the same chain spinning, no gravity | 1e-3 | 6.92 -> 5.29 | 0.058 -> 0.001 | 0.055 -> 0.037 | |

The Newton iterations drop by up to 40 % where the Jacobian updates drop most, because the kept Jacobian is the
better one; where few updates remain anyway, they stay about the same. The CPU time falls by 0 % to 80 % against the
standard modified Newton, and the gain grows with the size of the system, as the cost of a Jacobian grows faster than
that of an iteration (cost ratio 12.5 for 243 and 16 for 816 unknowns of the rotor, 6-25 for the small models). Against
full Newton the local frame is faster by 1.5 to 6.5 times in every case.

The iterations per step stay at 5 to 8, as modified Newton converges linearly. With the more accurate Jacobian, the
limits of the update rules (`maxModifiedNewtonIterations`, `modifiedNewtonContractivity`) could be tightened, trading
a few more Jacobian updates for fewer iterations; this is evaluated with stage 5.

The falling chains are chaotic at h = 2e-3. The modified and the full Newton differ there by 0.6 mm at the tip, and
the local frame by 1.4 mm. At h = 1e-3 the differences are 5e-5 and 3e-5 m.

## 3. Design

### 3.1 The solver

Everything goes into `CSolverBase::Newton` (src/Solver/CSolverBase.cpp), around the two calls of
`data.systemJacobian->Solve`:

```
at a Jacobian update (after FactorizeNew):  store T0_k per block (and T0_k^-1 for a non-orthogonal block)
before Solve:                                 z = copy of the residual; z_k <- dR_k^T z_k,  dR_k = T_k T0_k^-1
Solve(z, newtonSolution)
after Solve:                                  dq_k <- dR_k dq_k
```

- `T_k` is taken from the state at the start of the step, once per step.
- The residual is rotated in a copy, because the error measures use the true residual. A converged solution is
  always right: the transformation changes only the iteration matrix.
- The update and restart rules stay as they are.
- `scaleConstraints` scales all algebraic rows by one scalar, so it commutes with the blocks.
- The static solver uses the same `Newton` and gets the method through its own Newton settings (Q10).

### 3.2 The node: its transformation

A virtual function of `CNode` (src/System/CNode.h), with the default "none" (Q4 on name and shape):

```
virtual bool GetLocalNewtonFrame(ConfigurationType configuration, LocalNewtonFrame& t) const { return false; }
```

`LocalNewtonFrame` holds up to three blocks. Each block is a range of the node's ODE2 coordinates and a
square matrix of at most 4x4, with a flag saying whether it is orthogonal.

| node | blocks | stage |
|---|---|---|
| NodeRigidBodyEP | positions `R(p)`; Euler parameters `L(p)` (4x4, orthogonal: the left multiplication of the unit quaternions) | 1 |
| NodeRigidBody2D | positions `R(phi)` (2x2) | 1 |
| NodeRigidBodyRotVecLG | positions `R`; the rotation increments are already local: none | 1 |
| NodeRigidBodyRxyz | positions `R`; angles `GLocal(theta)^-1` (not orthogonal); none near the singularity | 3 |
| NodePoint2DSlope1 | position and slope `R(psi)`, psi the angle of the slope | 3 |
| NodePointSlope1 | position and slope: the minimal rotation from the reference slope to the current one | 3 |
| NodePointSlope12, NodePointSlope23 | position and slopes: the frame of the two slopes (Gram-Schmidt) | 3 |
| NodePoint, NodePoint2D | none of its own; a frame assigned by an object (3.5) | 4 |
| NodeGenericODE2, NodeGenericData, NodeGenericAE | none | - |

### 3.3 Markers and connectors: the algebraic equations

Three position equations of a joint form a vector. If they are written in the global frame, they rotate with the
structure, and their rows and multipliers need the transformation as well. Without it the robot loses the gain
(0.131 instead of 0.023), and so does most of the ANCF pendulum.

- **Marker**: a virtual function returning the rotation of its body or node at the marker, and none for a marker on
  the ground (a ground object or ground node). Rigid-body markers have it already (`MarkerData.frame`). For a
  position marker on a rigid body it is the body's rotation. For a marker on a point node it is the node's assigned
  frame, if there is one.
- **Connector**: a virtual function giving, per block of three rows that form a vector, the transformation
  `A_e^T R_m`. Here `A_e` is the frame the equations are written in: the identity for global equations, or marker 0's
  frame for `ObjectJointGeneric`. `R_m` is the average frame of the markers on moving bodies: one of them alone, or
  for two the normalized sum of their quaternions. If no marker moves, the rows get none. Equations written in a
  moving frame therefore get nearly the identity, without a special case.
- Default none. That is right for scalar equations (distance constraint, CoordinateConstraint, the Euler parameter
  constraint).
- The second round measured the rule for joints to the ground. Counting the ground in the average as the identity
  loses most of the gain: robot 0.064 and ANCF 0.055, against 0.023 and 0.005.

### 3.4 Connectors without algebraic equations, and loads

They need nothing. SpringDamper and RigidBodySpringDamper write their stiffness and damping along the current
geometry, so their Jacobian rotates with the bodies (the chains in section 2). A force or torque in a fixed global
direction, such as gravity, adds nothing to the Jacobian of these formulations.

### 3.5 Objects that assign frames to point nodes (later stage)

A point node of a solid has no frame. An object may assign one to its point nodes:

- `ObjectSolidFEM`: one best-fit (Kabsch) rotation per body, as in the rotor evaluation. Later, per node, the polar
  factor of the summed deformation gradients of the elements at the node. Rotation matrices cannot be averaged
  entry by entry, but this polar factor is their proper average (the chordal mean).
- A node of several objects takes the frame of the first object that assigns one.
- `ObjectFFRFreducedOrder` needs nothing: its modal coordinates are already in the body frame.

### 3.6 The setting

`NewtonSettings.modifiedNewtonLocalFrame = False` (Q9). True switches the solver to modified Newton in the local frame,
independently of `useModifiedNewton`. The existing `newtonJacobiCount` shows the effect.

### 3.7 Tests

- Test models with the count of Jacobians as part of the checked result:
  - the falling chain with springs (stage 1: needs no algebraic equations);
  - the robot (stage 2);
  - the ANCF pendulum and the Tait-Bryan robot (stage 3);
  - the Hex8 rotor (stage 4).
- A pytest per node type: the equivariance `J(Qq) = T J(q) T^T` of the transformation.

## 4. Questions, with recommendations and the decisions

Decided by the maintainer on 2026-12-17: Q4 and Q9 as written under *Decision*, all others as recommended.

**Q1. Is the transformation always a rotation, or could it be a Lie-group operator?** In general it is the tangent
map of the global rotation acting on the node's coordinates: `T(q')` = `(dq'/dq) T(q)` for `q' = Q q`.
- For positions and slopes it is a rotation matrix.
- For Euler parameters it is `L(p)`, the left multiplication in the group of unit quaternions. That is a Lie-group
  operator, and orthogonal.
- For Tait-Bryan angles it is `GLocal(theta)^-1`, which is not orthogonal. It was measured: 0.341 -> 0.017 Jacobians
  per step, against 0.201 with the angles untransformed.
- For Lie-group nodes the rotation increments are already in the body frame, so they need nothing; their positions
  take `R`.

Translations do not change these Jacobians, so the group acting is the rotation group SO(3), not SE(3).
**Recommendation**: allow a general invertible block per coordinate range. Mark the orthogonal ones (inverse =
transpose) and store `T0^-1` for the others. This is one 3x3 inverse per node and Jacobian update.

**Q2. Which matrix is kept: the local Jacobian, or the original one?** The two are the same matrix. Factorizing
`A0 = T0^T J0 T0` itself, or factorizing `J0` and applying `dR`, gave the same iterations and Jacobian updates in all
eight cases (second round). **Recommendation**: keep the factorization of the assembled `J0`, with `T0`. It needs no
sparse triple product, the sparsity stays the same, and it works with every linear solver.

**Q3. When is `T` evaluated?** At the start of the step or at every iterate: no significant difference.
**Recommendation**: at the start of the step. It is one evaluation per step, and it stays consistent within the
step's iterations.

**Q4. The node function: name and shape.** **Recommendation**:
`CNode::GetCoordinateTransformation(configuration, ...)`, returning false for none.
`LocalNewtonFrame` holds at most three blocks, each a coordinate range, a matrix of at most 4x4 and an
orthogonal flag. **Decision**: the function is `CNode::GetLocalNewtonFrame(configuration, LocalNewtonFrame&)`.

**Q5. Joints: which rows, which frame?** **Recommendation**:
- the marker returns its body's rotation, and none on the ground;
- the connector returns `A_e^T R_m` per 3-row vector block, with `R_m` the average of its moving markers (3.3);
- stage 2 covers ObjectJointRevoluteZ, ObjectJointPrismaticX, ObjectJointSpherical, ObjectJointGeneric and
  ObjectJointRevolute2D;
- no transformation for CoordinateConstraint. Two of them on x and y of one node form a vector only together, which
  neither knows. Such hinges keep part of their gain if modelled with a joint.

**Q6. Connectors and springs to the ground with a direction fixed in space** (CartesianSpringDamper with different
stiffness per axis, a RigidBodySpringDamper with rotational stiffness to the ground, contact with a fixed plane).
Their part of the Jacobian is constant in the fixed frame, so it drifts in the local frame. The update rules catch
it, at the cost of Jacobian updates. **Recommendation**: no special treatment; one such model in the evaluation of
stage 5.

**Q7. Velocity-dependent terms.** Analysis:
- The increments of velocity and acceleration take the same `T` as `dq` (section 1).
- The gyroscopic and centrifugal terms of rigid bodies (written in the body frame) and of absolute-coordinate
  elements are equivariant. The invariance check rotated the velocities as well.
- The damping of SpringDamper and RigidBodySpringDamper rotates with the connector.
- Not equivariant: damping fixed in space, such as a CoordinateSpringDamper on a global coordinate or a damper with
  different values per global axis.
- Their part enters the Jacobian with `gamma' ~ 1/h`, the mass with `beta' ~ 1/h^2`, so their drift weighs less.

**Recommendation**: no special treatment; a model with a global anisotropic damper in stage 5.

**Q8. Objects that give frames (tetrahedra, hexahedra).** **Recommendation**: a later stage (stage 4), with the rule
of 3.5: one best-fit rotation per body first, the polar factor per node patch second, the first object wins.

**Q9. The setting.** A new parameter of `simulationSettings`. Evaluation:
- `NewtonSettings` is the place. It holds `useModifiedNewton`, `modifiedNewtonContractivity` and
  `modifiedNewtonJacUpdatePerStep`, and it is used by both `timeIntegration.newton` and `staticSolver.newton`.
- The name follows that family.

**Recommendation**: `newton.modifiedNewtonLocalFrame` (bool, default False), acting together with `useModifiedNewton`.
Decide the default True after stage 5. **Decision**: `newton.modifiedNewtonLocalFrame`; True switches the solver to
modified Newton in the local frame by itself, independently of `useModifiedNewton`.

**Q10. The static solver.** It shares `CSolverBase::Newton`, and a static solve with large rotations over load steps
gains in the same way. **Recommendation**: enable it through `staticSolver.newton` as well. Test it in stage 5 with a
beam rolled up into a circle.

**Q11. The Lie-group nodes.** With modified Newton they needed more Jacobians than the Euler-parameter bodies (robot:
0.395 against 0.125). **Recommendation**: stage 1 with their positions only, and measure the robot with them in
stage 2.

**Q12. The evaluation scripts.** They are the reference for the counts the C++ has to reproduce. **Recommendation**:
keep them untracked in `tmp/RG13.15` until the test models of RG29.4 reproduce the counts, then delete them. Do not
commit them, because the test models take their place.

## 5. Risks

- **Deformation-dominated motion** gains nothing (the rotor at 25 % strain, the falling SpringDamper chain at
  h = 2e-3). That is harmless: it is neutral, never clearly worse in the evaluation.
- **Node rotations containing the deformation** (beams): the coupling blocks of nodes that rotate differently are
  rotated as well. That was still better than the fixed frame in every case tested.
- **Singular parameterizations** (Tait-Bryan near 90 degrees): the node returns none there.
- **Not yet tested**: index-2 constraints, ODE1 and data coordinates, adaptive steps, contact, 3D beams and plates,
  the static solver. These go into stage 5.

## 6. The stages

Stages 1-3 are RG29.1-RG29.3; after them RG29.4 moves their test models into the regular tests and RG29.5 checks which
performance models gain and switches the flag on there. Stages 4-6 are decided after RG29.3.


1. **The solver and the rigid bodies**: the setting (Q9) and the transformation in `CSolverBase::Newton`, the node
   function (Q4) with NodeRigidBodyEP, NodeRigidBody2D and the positions of the Lie-group nodes. Test model: the falling
   and the spinning chain with springs. M.
2. **The joints**: the marker frame and the connectors' vector rows (Q5). Test model: the robot. M.
3. **The other nodes with a frame**: ANCF slope nodes (2D, 3D, plates), Tait-Bryan nodes (not orthogonal). Test models: the ANCF pendulum, the Tait-Bryan robot. M.
4. **Frames assigned by objects**: ObjectSolidFEM, a best-fit rotation per body, then per node. Test model: the Hex8
   rotor. M.
5. **The open cases**: fixed global springs, dampers and contact (Q6, Q7), the static solver (Q10), index-2
   constraints, adaptive steps, the limits of the update rules (section 2); then the decision on the default. M.
6. **Documentation and cleanup**: the manual (solver.md, the theory), the cleanup review. S.
