# Modified Newton in the local frame (revision1.15 group RG29, #2110)

A design note of the implicit solvers' modified Newton with the Jacobian kept in a local, co-rotated frame. The
evaluation of RG13.15 (in scripts, 2026-12-17, three rounds) showed that rotating structures need far fewer Jacobian
updates. The maintainer decided on 2026-12-17 to follow this way. This note gives the design and the questions of the
design with the maintainer's decisions (section 4). Stages 1-3 of section 6 are the steps RG29.1-RG29.3 of the plan,
implemented on 2026-12-17 (section 2.1); RG29.4 (the test models into the regular tests) and RG29.5 (the performance
models) follow, and stages 4-6 are decided after the evaluation of RG29.3.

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

### 2.1 The C++ implementation (RG29.1-RG29.3)

The four models of the test model `python/TestModels/solvers/modifiedNewtonLocalFrameTest.py` (RG29.4), with the
computation times and maxModifiedNewtonIterations = 6, are in solver.md, item 6 of the Newton iteration; the
variation of maxModifiedNewtonIterations (4, 6, 8) is in `tmp/RG13.15/benchRG294.py`: 6 lowers the iterations
against 8, the Jacobians stay few; 4 lowers them further, but the robot then needs a Jacobian in many steps with
modified Newton.

`newton.modifiedNewtonLocalFrame = True` against the C++ modified Newton, Newton iterations / Jacobians of the run
(scripts `cppChainCheck.py`, `cppRobotCheck.py`, `cppRG293Check.py`, `cpp3DSlopeCheck.py` in `tmp/RG13.15`). The
counts of the evaluation (T at the start of the step, joints with the average of the moving markers) are reproduced
exactly where the model is the same:

| model | h | modified | local frame | evaluation |
|---|---|---|---|---|
| falling chain, SpringDamper | 2e-3 | 7727 / 178 | 7855 / 167 | 7855 / 167 |
| falling chain, SpringDamper | 1e-3 | 14190 / 84 | 13260 / 28 | 13260 / 28 |
| spinning chain, SpringDamper | 1e-3 | 6711 / 25 | 5717 / 1 | 5717 / 1 |
| falling chain, RigidBodySpringDamper | 2e-3 | 7268 / 108 | 7313 / 52 | 7313 / 52 |
| falling chain, RigidBodySpringDamper | 1e-3 | 13863 / 103 | 13557 / 5 | 13557 / 5 |
| spinning chain, RigidBodySpringDamper | 1e-3 | 6931 / 58 | 5286 / 1 | 5286 / 1 |
| robot, Euler parameters, 2 rev/s | 1e-3 | 7822 / 125 | 6904 / 23 | 6904 / 23 |
| the same | 4e-3 | 2309 / 187 | 1776 / 22 | 1776 / 22 |
| the same, 5 rev/s, no gravity | 1e-3 | 4244 / 125 | 2502 / 3 | 2502 / 3 |
| robot, Lie group nodes, 2 rev/s | 1e-3 | 5380 / 395 | 6466 / 20 | - |
| the same | 4e-3 | 1275 / 244 | 1702 / 21 | - |
| the same, 5 rev/s, no gravity | 1e-3 | 2506 / 494 | 2000 / 1 | - |
| robot, Tait-Bryan nodes, 2 rev/s | 1e-3 | 6717 / 341 | 6698 / 19 | 6815 / 17 (joints: marker 1) |
| the same | 4e-3 | 1706 / 266 | 1801 / 16 | 1775 / 17 (joints: marker 1) |
| ANCF pendulum 2D, hinge ObjectJointRevolute2D | 2e-3 | 7195 / 675 | 5425 / 5 | 5423 / 5 |
| the same | 5e-3 | 3040 / 447 | 2823 / 27 | 2823 / 27 |
| ANCF pendulum 2D, hinge by two CoordinateConstraints | 2e-3 | 7195 / 675 | 7496 / 105 | - |
| ANCF cable 3D (NodePointSlope1), spherical joint, gravity | 1e-3 | 7264 / 181 | 4492 / 1 | - |
| ANCF beam 3D (NodePointSlope23), spherical joint, gravity | 1e-3 | 7142 / 254 | 4903 / 1 | - |

The scaling of the algebraic equations (`linearSolver.scaleConstraints`) does not change the counts. The Lie group
nodes, with their positions transformed only (Q11), gain the most: their modified Newton needs many Jacobians in the
fixed frame. The hinge by two CoordinateConstraints keeps a part of the gain (Q5).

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
- Implemented as `CSolverBase::LocalFrameStartOfStep` (the blocks of the nodes and the joints, `dR`),
  `LocalFrameJacobianUpdated` (`T0^-1`) and `LocalFrameTransform`. If the blocks differ from those of the last Jacobian
  update - a node near a singularity returns fewer blocks - a Jacobian update is requested.
- The implicit Runge-Kutta solvers have a Newton of their own and do not use it.

### 3.2 The node: its transformation

A virtual function of `CNode` (src/System/CNode.h), with the default "none" (Q4 on name and shape):

```
virtual bool GetLocalNewtonFrame(ConfigurationType configuration, LocalNewtonFrame& t) const { return false; }
```

`LocalNewtonFrame` holds up to three blocks. Each block is a range of the node's ODE2 coordinates and a
square matrix of at most 4x4, with a flag saying whether it is orthogonal. A node with a position gives the block of its
position first; the frame of a marker on the node (3.3) is taken from it.

| node | blocks | stage |
|---|---|---|
| NodeRigidBodyEP | positions `R(p)`; Euler parameters `L(p)` (4x4, orthogonal: the left multiplication of the unit quaternions) | 1 |
| NodeRigidBody2D | positions `R(phi)` (2x2) | 1 |
| NodeRigidBodyRotVecLG | positions `R`; the rotation increments are already local: none | 1 |
| NodeRigidBodyRxyz | positions `R`; angles `GLocal(theta)^-1` (not orthogonal); the angles none for abs(cos theta_1) < 0.05 | 3 |
| NodePoint2DSlope1 | position and slope `R(psi)`, psi the angle of the slope | 3 |
| NodePointSlope1 | position and slope: the minimal rotation from the reference slope to the current one; none for a slope turned by more than about 154 degrees | 3 |
| NodePointSlope12, NodePointSlope23 | position and slopes: the frame of the two slopes (the node's rotation matrix, the symmetric frame of the slopes) | 3 |
| NodePoint, NodePoint2D | none of its own; a frame assigned by an object (3.5) | 4 |
| NodeGenericODE2, NodeGenericData, NodeGenericAE | none | - |

### 3.3 Markers and connectors: the algebraic equations

Three position equations of a joint form a vector. If they are written in the global frame, they rotate with the
structure, and their rows and multipliers need the transformation as well. Without it the robot loses the gain
(0.131 instead of 0.023), and so does most of the ANCF pendulum.

- **Marker**: the solver takes the rotation of a marker from the marker's node, or from the single node of its body,
  as the block of the node's position (3.2); none for a marker on the ground (a ground object or ground node), on a
  body with several nodes, or on a node without a frame.
- **Connector**: `CObjectConnector::GetLocalNewtonFrameEquations(firstRow, numberOfRows)` gives the rows of the
  equations that form a vector in the global frame, 2 or 3 rows. They and their Lagrange multipliers take `R_m`, the
  average frame of the markers on moving bodies: one of them alone, or for two the normalized sum of their Euler
  parameters. If no marker moves, the rows get none. The joints write their translations in the global frame when all
  three are constrained (`JointRelativeFrameEquations`), else per axis of the frame of marker 0; those are scalars and
  need nothing, as do the rotation equations, scalar products of the axes. So the frame of the equations is always the
  identity here:
  - ObjectJointRevoluteZ: rows 0-2;
  - ObjectJointSpherical and ObjectJointGeneric: rows 0-2, if all translations are constrained;
  - ObjectJointRevolute2D: rows 0-1;
  - ObjectJointPrismaticX: none, its two translations are in the frame of marker 0.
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

Implemented (RG29.8, 2026-12-20): `CObject::GetLocalNewtonFrameNodes`, called in `LocalFrameStartOfStep`; the per-node
polar factor gains over the best-fit rotation (kept as the body rotation), and a marker on mesh nodes takes the mean of
their rotations - the counts are in the log of RG29.8.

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
stage 5. **Result (RG29.9)**: no special treatment needed while the fixed part is small against `beta' M`: a rigid
rotor at 50 rad/s on two CartesianSpringDampers of 1e5/2e5/1e6 N/m (or a RigidBodySpringDamper to the ground) keeps
1 Jacobian against 207 (h = 1e-3); with bearings of 1e7/2e7/1e8 N/m 105 against 190, at h = 5e-3 199 against 164
(slightly worse). A CartesianSpringDamper of 1e4/2e4/1e4 between the links of a spinning chain: 11 against 73
Jacobians, but 3 % more iterations. It is the nature of these items; documented in solver.md.

**Q7. Velocity-dependent terms.** Analysis:
- The increments of velocity and acceleration take the same `T` as `dq` (section 1).
- The gyroscopic and centrifugal terms of rigid bodies (written in the body frame) and of absolute-coordinate
  elements are equivariant. The invariance check rotated the velocities as well.
- The damping of SpringDamper and RigidBodySpringDamper rotates with the connector.
- Not equivariant: damping fixed in space, such as a CoordinateSpringDamper on a global coordinate or a damper with
  different values per global axis.
- Their part enters the Jacobian with `gamma' ~ 1/h`, the mass with `beta' ~ 1/h^2`, so their drift weighs less.

**Recommendation**: no special treatment; a model with a global anisotropic damper in stage 5. **Result (RG29.9)**:
confirmed; a damper in global x at every node of the spinning ANCF cable 3D (d = 0.1 and 5 per node) and a
CoordinateSpringDamper on the global x coordinate (k = 1 and 100) keep 1 Jacobian against 81-201 (h = 1e-3), at
h = 5e-3 13 and 44 against 150 and 190. A large damper in x on a spinning rigid chain (d = 50): 39 against 49.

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
beam rolled up into a circle. **Result (RG29.9)**: it works, but the roll-up gains nothing: modified Newton needs
about one Jacobian per 1.3 iterations in both frames (GE 2D, ANCF 2D, ANCF beam 3D, plate; 10-50 load steps), as
without the mass term the change of the geometry acts on the axial stiffness (EA/EI = 5e4). A beam on a hinge with
a rotational spring, turned by 60 degrees: EA = 1e5 205 -> 179 Jacobians, EA = 1e3 52 -> 30, EA = 1e2 27 -> 12
(50 load steps). The GE beam 3D with Lie group nodes is not supported by the static solver.

**Q11. The Lie-group nodes.** With modified Newton they needed more Jacobians than the Euler-parameter bodies (robot:
0.395 against 0.125). **Recommendation**: stage 1 with their positions only, and measure the robot with them in
stage 2.

**Q12. The evaluation scripts.** They are the reference for the counts the C++ has to reproduce. **Recommendation**:
keep them untracked in `tmp/RG13.15` until the test models of RG29.4 reproduce the counts, then delete them. Do not
commit them, because the test models take their place.

## 4a. The implicit Runge-Kutta solvers: the pre-evaluation (RG29.7.1, constant step size)

`CSolverImplicitRungeKutta` has a Newton of its own over all implicit stages: it computes and factorizes the stage
Jacobian once per step, at the predicted state of the last stage, and never again within the step; a step whose Newton
does not converge in `newton.maxIterations` fails (or halves with `automaticStepSize`). An experiment, switched by the
environment variable `EXUDYN_IRK_KEEP` in an uncommitted build, tried two options on the models of
`modifiedNewtonLocalFrameTest.py` (chain of 20 links, robot, spinning cable and clamped cable of 32 elements), all five
methods, h = 1e-3 ... 1e-2, end time 1 s, `maxModifiedNewtonIterations` = 8, `automaticStepSize = False`:

- **keep**: the factorization kept over the steps of the same h; a new one when the residual does not contract by
  `modifiedNewtonContractivity` or after `maxModifiedNewtonIterations`, also within a step;
- **keep + turn**: in addition the blocks of `LocalFrameStartOfStep` at the predicted end of the step and at the state
  of each Jacobian, the residual of each implicit stage turned by dR^T and the increment by dR, block by block for the
  ODE2 unknowns, the algebraic unknowns and the GGL multipliers.

The tips agree with those of the method as it is to 1e-8 or better. Jacobians and time (s), 1000 or 500 steps:

| model, method, h | as it is | keep | keep + turn |
|---|---|---|---|
| chain, Radau5, 2e-3 | 500 / 0.46 | 42 / 0.50 | 13 / 0.29 |
| chain, LobattoIIIA4, 2e-3 | 500 / 0.25 | 46 / 0.20 | 18 / 0.19 |
| robot, Radau5, 1e-3 | 1000 / 0.80 | 336 / 0.41 | 15 / 0.28 |
| robot, LobattoIIIC4GGL, 1e-3 | 1000 / 2.02 | 382 / 1.16 | 175 / 0.95 |
| cable, Radau5, 2e-3 | 500 / 1.07 | 168 / 1.00 | 2 / 0.41 |
| cable, RadauIIA3, 1e-3 | 1000 / 1.86 | 180 / 1.00 | 8 / 0.45 |
| clamped, Radau5, 1e-3 | 1000 / 3.13 | 532 / 2.78 | 286 / 1.84 |

- **Keep + turn** gains a factor of 1.5 to 3 in time on the rotating models, the Jacobians drop to a few; the
  factorization is cheap at these sizes (up to about 1000 unknowns), so the time gains less than the count.
- **Keep alone** gains little: the frame of a rotating model turns away from the Jacobian within a few steps.
- **Worse** in a few cases near the largest step: robot with LobattoIIIC4GGL or Radau5 at h = 1e-2 (560 and 145
  Jacobians against 100), cable with LobattoIIIA4 at 2e-3 (411 against 500, 1.05 s against 0.80 s).
- **The largest step is set by the Newton, not by the stability**: the cables fail at h >= 5e-3 in the second step with
  every method and option, the chain at 1e-2, the clamped cable at 2e-3 - the stage predictor is too far from the
  solution. A new Jacobian when the residual grows extends the range in some cases (the chain with TrapezoidalGGL and
  LobattoIIIC4GGL, the cable with Radau5 at 5e-3), which the method as it is lacks.
- With `automaticStepSize` (the default) the cable with TrapezoidalGGL took 4087 s for 1 s of simulation and 3.4
  million Jacobians. The Newton converges there in two or three iterations; the error estimate holds the step at about
  2e-7, as the undamped vibrations of the cable count as error (LobattoIIIA4 likewise about 38000 steps, the
  L-stable Radau5 1650). This is the step size control, not the Newton (RG29.7.2). A small damping proportional to
  the stiffness, as a real structure has, removes most of it: the cable of 16 elements of
  `implicitRungeKuttaLocalFrameTest.py` with 2e-5 s (`axialDamping` 2, `bendingDamping` 4e-5; the bending damping
  matters) takes 592 steps instead of 2636 with Radau5, 776 instead of 16853 with LobattoIIIA4, and 24512 steps
  (14 s) with TrapezoidalGGL, which did not end within 280 s undamped; at the constant step of 2e-3 LobattoIIIA4 in the
  local frame needs 10 Jacobians instead of 275.

### The implementation (RG29.7.1, RG29.7.3)

- `newton.modifiedNewtonLocalFrame` switches keep + turn on, as in the other solvers; there is no setting of its own.
  The factorization is kept over the steps of the same h, unless `jacobianUpdateRequested` is set (the start, a
  rejected step, a switch of the discontinuous iteration, `modifiedNewtonJacUpdatePerStep`) or the blocks changed. A
  kept Jacobian is computed again when the contraction exceeds `modifiedNewtonContractivity` or after
  `maxModifiedNewtonIterations`.
- Without the local frame (the default) the Jacobian of the step is computed again only when the residual grows
  (#4271). The contraction criterion of generalized-alpha does not fit here: the stage Jacobian takes the end of the
  step for all stages and leaves out (C_q v)_q, so its iteration contracts slowly with a fresh Jacobian as well; with
  it the robot with LobattoIIIC4GGL at h = 1e-2 took 467 Jacobians against 100. With the residual growing, the results
  of all converging cases are those of before to 4e-9; the chain with LobattoIIIC4GGL at 5e-3 now converges.
- Measured as above, the same machine, serial: keep + turn in no case slower than the default; 1.3 to 3 times faster
  on the rotating models (cable with Radau5 at 2e-3: 500 / 1.02 s against 2 / 0.27 s; robot with LobattoIIIC4GGL at
  1e-2: 218 / 0.33 s against 127 / 0.24 s). Lost against the experiment: the cable with Radau5 and the chain with
  TrapezoidalGGL at 5e-3, where the experiment kept the contraction measured over a fresh Jacobian.

### Variable step size (RG29.7.2)

With `automaticStepSize` the controller changes h in every step, so the factorization of the same h was never kept.
Two options, switched by environment variables in an uncommitted build, on the chain of 20 links, the robot and the
damped cables of 16 and 32 elements of `implicitRungeKuttaLocalFrameTest.py`, all five methods, 1 s:

- **dead band**, as RADAU5 of Hairer and Wanner: a proposed step between 1 and 1.2 times h is not taken, h stays, and
  the factorization fits. Fewer Jacobians, but 20 to 45 percent more steps; faster on the cable of 16 elements, slower
  on that of 32 and on the robot.
- **mismatch**: the factorization of h_J kept for a step h with h/h_J within a factor r; the stage matrix scaled by the
  rows depends on h only through the stiffness and damping terms, so the iteration matrix is close. The steps are
  those of before, the tips equal to 1e-6. r = 1.1, 1.25, 1.5, 2: the Jacobians drop up to r = 1.5, little after;
  both options together gain nothing over the mismatch alone.

Implemented: the mismatch with r = 2, the factor by which the controller changes h at most by default, h_J being the
step size of the factorization (not of the last step, which would let it drift). Jacobians and time (s), the local
frame before (same h only) and now; the steps unchanged:

| model, method | before | now |
|---|---|---|
| chain, Radau5 | 1009 / 0.79 | 47 / 0.50 |
| chain, RadauIIA3 | 2981 / 1.30 | 11 / 0.67 |
| chain, LobattoIIIC4GGL | 2342 / 2.19 | 12 / 0.87 |
| chain, TrapezoidalGGL | 67384 / 18.2 | 21 / 5.0 |
| robot, LobattoIIIC4GGL | 530 / 0.70 | 319 / 0.50 |
| robot, TrapezoidalGGL | 4486 / 0.90 | 82 / 0.55 |
| cable 16, Radau5 | 600 / 0.75 | 165 / 0.41 |
| cable 16, LobattoIIIA4 | 788 / 0.66 | 123 / 0.28 |
| cable 16, TrapezoidalGGL | 25133 / 13.9 | 2374 / 2.9 |
| cable 32, Radau5 | 717 / 1.74 | 202 / 0.81 |
| cable 32, TrapezoidalGGL | 25284 / 28.3 | 12535 / 15.9 |

The robot with Radau5 (153 / 120) gains little: the error estimate lets the step grow and shrink by large factors.

### The Newton iteration at the round-off of stiff forces (RG29.7.5)

RadauIIA3 and LobattoIIIC4GGL on the cable of 32 elements took 4 to 5 Jacobians and 14 iterations per step, with and
without the local frame, and 8 to 15 times the steps of Radau5 (36 s and 99 s for 1 s, #4277). The cause is not the
local frame and not the method: the residual stagnates at about 3e-9, the round-off of the axial forces (axial
stiffness 1e5, element length 1/32), while the relative tolerance 1e-8 asks for 1e-8 times the initial residual, which
falls with the step size. The round-off acceptance of the Newton iteration requires the changes of the coordinates,
h^2 times the increments of the accelerations, below 100 times the machine epsilon; the slopes of the cable, of a
small mass, move by 3e-14 to 7e-14 in a stagnating iteration, above the bound of 2.2e-14. The step fails, the step
size is halved, and the bound by h^2 is reached only at a step of about 6e-5: after 0.3 s the step size collapses
from 7e-4 to 6e-5, with 1900 failed steps in 1 s. Radau5 and LobattoIIIA4 take larger steps, whose initial residual
leaves the round-off below the tolerance.

With `automaticStepSize` a stagnating iteration is now also accepted when the changes of the ODE2 positions and
velocities are below a tenth of the tolerances of the error estimate (measured: 2e-6 of them for the positions,
0.02 to 0.09 for the velocities). The steps of the other models of the table above are unchanged. Cable of 32
elements, 1 s:

| method | before (steps / Jacobians / s) | now (steps / Jacobians / s) |
|---|---|---|
| RadauIIA3, local frame | 5031 / 20778 / 33.4 | 1336 / 239 / 0.85 |
| RadauIIA3, full Newton | 4354 / 57094 / 81.7 | 1336 / 4436 / 6.7 |
| LobattoIIIC4GGL, local frame | 8938 / - / 99 | 1102 / 149 / 0.99 |
| Radau5, local frame | 567 / 202 / 0.83 | 562 / 181 / 0.77 |

The tips agree to 1e-6.

## 5. Risks

- **Deformation-dominated motion** gains nothing (the rotor at 25 % strain, the falling SpringDamper chain at
  h = 2e-3). That is harmless: it is neutral, never clearly worse in the evaluation.
- **Node rotations containing the deformation** (beams): the coupling blocks of nodes that rotate differently are
  rotated as well. That was still better than the fixed frame in every case tested.
- **Singular parameterizations** (Tait-Bryan near 90 degrees): the node returns none there.
- **Not yet tested**: index-2 constraints, ODE1 and data coordinates, adaptive steps, contact, 3D beams and plates,
  the static solver. These go into stage 5.

## 6. The stages

Stages 1-3 are RG29.1-RG29.3, implemented on 2026-12-17; after them RG29.4 moves their test models into the regular
tests and RG29.5 checks which performance models gain and switches the flag on there. Stages 4-6 are decided after
RG29.3. The pytest `python/testing/test_localFrameNewton.py` covers each node type and joint of stages 1-3 until the
test models of RG29.4.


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
