# The kinematic tree as a user item: concept (revision2026c step RG7.19, #3504)

A design note for the maintainer's evaluation: a kinematic tree written as a **symbolic user item** - its kinematics
and dynamics recorded by `exudyn.symbolic`, created by `UserItemCreator`, with the arguments of the built-in
ObjectKinematicTree. It covers what the item is, how a floating base on Euler parameters works with explicit and
implicit solvers, what is hard, and a staged proposal. It builds on [userItems2.md](userItems2.md) §4.7 (the tree as
ObjectUserBody and the marker extension E3), [uniformEvaluation.md](uniformEvaluation.md) and
[cudaRoadmap.md](cudaRoadmap.md) stage 6; those are not repeated. It leaves the repository when the steps it proposes
close; what is decided goes into docs/dev/internals/userItems.md.

**Decided (maintainer 2026-11-14):**
- The item is **not primarily for reinforcement learning**. It is first of all a kinematic tree as a symbolic item.
  Performance on ensembles is one later use.
- **Euler parameters** carry the floating base, also with explicit integration, so no Lie group node is needed (§4).

## 1. What exists

**ObjectKinematicTree** (definitions/itemDefsObjects.py; src/ImplObjects/CObjectKinematicTree.cpp).
- **Coordinates:** one NodeGenericODE2 of the $n$ joint coordinates. With `baseNodeNumber`, a rigid-body node is the
  floating base (#1549).
- **Per link:** `jointTypes` (revolute or prismatic about the local X, Y or Z axis), `linkParents`,
  `jointTransformations`, `jointOffsets`, `linkMasses`, `linkCOMs`, `linkInertiasCOM`.
- **Algorithms:** Featherstone's, written on placements $(\mathbf R,\mathbf p)$ of a link in its parent and on pairs
  of 3-vectors instead of 6x6 Plücker matrices (#2829):
  - `RelativePlacement`, `JointMotion`, `JointForce`, `MotionToLink`, `AddForceToParent`, and `Inertia` with
    `AddChild`: the per-link building blocks, a `switch` on the joint type;
  - `ComputeMassMatrixAndODE2LHS`: from the base to the leaves the placements, velocities and bias accelerations
    (gravity as an acceleration of the base); from the leaves to the base the joint forces (recursive Newton-Euler);
    the mass matrix by composite rigid bodies; with a floating base, the base rows by `BaseMotionColumn` and
    `BaseForce`;
  - `AddJointForces`: `jointForceVector`, P and D control towards `jointPositionOffsetVector` and
    `jointVelocityOffsetVector`, `forceUserFunction(mbs, t, itemNumber, q, q_t)` (recordable), and `linkForces`,
    `linkTorques`;
  - `ComputeJacobianODE2_ODE2` (#3211): forward differences of the inverse dynamics.
- **Markers and sensors:** MarkerKinematicTreeRigid (`ComputeRigidBodyMarkerDataKT`, `ComputeJacobian`,
  `GetLinkChain`) and SensorKinematicTree.

**Python:**
- `Robot.CreateKinematicTree(mbs, forceUserFunction, floatingBase)` (python/exudyn/robotics/roboticsCore.py); a
  floating base is a rigid body on a node of the user's choice (the examples take the rotation-vector Lie group node
  for explicit solvers).
- python/exudyn/kinematicTree.py: `KinematicTree33`, `KinematicTree66`, Featherstone's algorithms in numpy.

**User items** (userItems2.md §3):
- **ObjectUserBody:** mass matrix, forces, position, rotation and their Jacobians, as user functions of `qRef`,
  `qTotal`, `q_t`, `parameters`; one recording per kind, the parameters per body.
- **MarkerBodyUser:** a point of several bodies (#3065); not recorded yet (E3).
- **`UserItemCreator`** (python/exudyn/symbolics/userItems.py): creates items with the arguments of the built-in
  Create functions, and `Record()` replaces the Python functions by symbolic recordings. The functions are written once
  for numbers and for `exudyn.symbolic`. `CreateRigidBody` takes NodeRigidBodyEP (with its constraint) or
  NodeRigidBodyRxyz and refuses the Lie group node.
- **`SymbolicSystem`** composes the recordings, and `SolveExplicit` integrates them.

## 2. What the symbolic tree gives

The built-in tree is compiled C++ and fast, but it is closed. The symbolic tree is the same model as an open program.

| property | built-in ObjectKinematicTree | symbolic tree (user item) |
|---|---|---|
| speed of one evaluation | compiled, fastest | recording interpreted by C++ (slower), Python (much slower) |
| joints | six types, fixed | the six types; a new joint type (e.g. a helical joint, a coupled pair) is a Python function |
| forces | joint forces, PD, one user function | any recordable expression of $\mathbf q$, $\dot{\mathbf q}$, $t$, the parameters, inside the item |
| floating base | rigid-body node; explicit only on the Lie group node | Euler parameters, explicit and implicit (§4) |
| in `SymbolicSystem` | no | yes: composed with other recorded items, exported as code |
| derivatives | numerical (forward differences) | one-pass derivative of the recording; Jacobians, sensitivities by parameters |
| as numbers in numpy | `KinematicTree33/66` (separate code) | the same function with `functions=numpy` |
| validation | - | compared with the built-in tree on the same arguments |
| ensembles, GPU | no | the recording as one program over many states (§6, later) |

What the symbolic tree is for:
- **Modelling:** trees with joints, forces or controllers beyond the built-in item, without writing C++.
- **Symbolic systems:** the tree inside `SymbolicSystem`, exported, differentiated.
- **A second implementation:** checks the built-in tree.
- **One source for later uses:** the numpy and compiled versions.

Fast reinforcement learning (§6) is one of those later uses, not the reason for the item.

## 3. The item

`UserItemCreator.CreateKinematicTree(...)` takes the arguments of `mbs.CreateKinematicTree` (and of
`Robot.CreateKinematicTree`):
- an ObjectUserBody on the NodeGenericODE2 of the joints, plus the base node if there is a floating base;
- **its mass matrix:** the composite-rigid-body recording;
- **its forces:** the Newton-Euler recording with $\ddot{\mathbf q} = 0$, minus the joint forces (userItems2.md §4.7);
- **the topology** (`linkParents`, `jointTypes`): Python constants of the recording, one variant per topology (R1 of
  userItems2.md);
- **the link data, gains and offsets:** `parameters`, changed by `SetObjectParameter` without a new recording.

The recursions are Python loops, run once at the recording. Unrolled for one topology, they give a flat program whose
inputs are $\mathbf q$, $\dot{\mathbf q}$ and the parameters, and whose outputs are $\mathbf M$, $\mathbf f$ and the
frames of the links.

**Algorithm:** the recording follows `CObjectKinematicTree` in the same order: placements, velocities, bias
accelerations, Newton-Euler, composite inertias. The two then agree to rounding and can be compared directly.

**Size:**
- the mass matrix walks to the root once per joint, $O(n\,d)$ ($d$ the depth);
- Spot (18 coordinates, depth 3): about $5\cdot10^3$ to $10^4$ operations before `Optimize`;
- a humanoid of 30 joints: maybe $3\cdot10^4$;
- the recordings of #3085 handle such sizes (the 10-bar chain of uniformEvaluation.md has 7700).

## 4. The floating base on Euler parameters

### 4.1 The problem

A rigid body on Euler parameters $\boldsymbol\theta$ (4 coordinates for 3 rotations) has the rotational mass matrix
$\mathbf G\tp\mathbf J\mathbf G$, with $\boldsymbol\omega = \mathbf G\dot{\boldsymbol\theta}$ in body coordinates and
$\mathbf G = 2\,[\,-\theta_1, \theta_0, \theta_3, -\theta_2;\ \dots]$ (`EulerParameters2GLocal`). Because
$\mathbf G\boldsymbol\theta = \mathbf 0$, this $4\times4$ matrix is singular. The constraint
$\boldsymbol\theta\tp\boldsymbol\theta = 1$ supplies the missing equation. Built-in, it is an algebraic equation of the
node (`addConstraintEquation`), so only the implicit solvers can use it.

Measured with 1.13.649 (a free top on NodeRigidBodyEP):
- RK44 with the constraint refuses the node: "contains algebraic variables";
- RK44 and ExplicitEuler without it fail: "mass matrix seems to be singular".

### 4.2 The constraint in the mass matrix

The constraint on the acceleration level is
$\boldsymbol\theta\tp\ddot{\boldsymbol\theta} = -\dot{\boldsymbol\theta}\tp\dot{\boldsymbol\theta}$. It enters as a
rank-1 term in the direction in which the mass matrix is singular:

$$
\left(\mathbf G\tp\mathbf J\mathbf G + s\,\boldsymbol\theta\boldsymbol\theta\tp\right)\ddot{\boldsymbol\theta}
= \mathbf f_\theta - s\,\boldsymbol\theta\,(\dot{\boldsymbol\theta}\tp\dot{\boldsymbol\theta}),
\qquad s > 0 .
$$

Why this is exact:
- **The two parts are independent.** All rotational forces of a rigid body enter as $\mathbf G\tp(\cdot)$: torques,
  $\boldsymbol\omega\times\mathbf J\boldsymbol\omega$, and the tree's base forces. So $\boldsymbol\theta\tp\mathbf
  f_\theta = 0$. The bias term $\dot{\mathbf G}\dot{\boldsymbol\theta}$ vanishes for Euler parameters.
- **The component along $\boldsymbol\theta$:** multiplied by $\boldsymbol\theta\tp$, the equation gives exactly
  $\boldsymbol\theta\tp\ddot{\boldsymbol\theta} = -\dot{\boldsymbol\theta}\tp\dot{\boldsymbol\theta}$ (for
  $|\boldsymbol\theta| = 1$).
- **The components orthogonal to $\boldsymbol\theta$** are the unchanged equations of motion, because $\mathbf G$ has
  the null space $\boldsymbol\theta$.

As a result, the matrix is regular (positive definite), the equations are ODE2, and there is no algebraic variable and
no Lie group. The value of $s$ only scales that one row. $s = \tfrac43\,\mathrm{tr}\,\mathbf J$ matches the eigenvalues
$4J_i$ of $\mathbf G\tp\mathbf J\mathbf G$ and keeps the matrix well conditioned.

**The whole tree:** the base rotation couples to the joints only through $\boldsymbol\omega_b = \mathbf G\dot{\boldsymbol
\theta}$. The full mass matrix therefore has the same single null vector $(\mathbf 0, \boldsymbol\theta, \mathbf 0)$, and
the same term on the $\boldsymbol\theta$ block regularizes it.

### 4.3 Measured (numpy prototype, 2026-11-14)

The test: a free asymmetric top ($0.4 \times 0.2 \times 0.1$ m, 8 kg, $\boldsymbol\omega_0 = [2, 10, 0.5]$ rad/s
near the unstable middle axis), integrated over 2 s against Euler's equations with $4\cdot10^5$ RK4 steps and
normalized quaternions.

| integrator | steps | $\lvert\boldsymbol\theta\rvert - 1$ | error of $\mathbf A$ | error of $\boldsymbol\omega$ | energy (rel.) |
|---|---|---|---|---|---|
| RK4 | 2000 | 9.5e-10 | 1.2e-8 | 1.8e-8 | -3.8e-9 |
| RK4 | 10000 | 1.5e-12 | 1.9e-11 | 3.0e-11 | -6.1e-12 |
| explicit Euler | 10000 | 6.4e-3 | 0.12 | 1.05 | -2.2e-3 |
| explicit Euler + Baumgarte $a = 200$ 1/s | 10000 | 2.7e-5 | 0.13 | 1.09 | 2.4e-2 |
| symplectic Euler | 10000 | -4.6e-3 | 0.11 | 0.12 | 2.4e-2 |

What the table shows:
- **RK4** converges with order 4. The norm stays 1 to the integration error, with no correction.
- **First-order methods** at Spot's step ($h = 2\cdot10^{-4}$ s) let the norm drift at the level of their own error.
  - A Baumgarte term on the acceleration level, $\boldsymbol\theta\tp\ddot{\boldsymbol\theta} =
    -\dot{\boldsymbol\theta}\tp\dot{\boldsymbol\theta} - 2a\,\boldsymbol\theta\tp\dot{\boldsymbol\theta} -
    \tfrac{a^2}{2}(\boldsymbol\theta\tp\boldsymbol\theta - 1)$, holds the norm.
  - The accuracy of the motion is the method's own and does not change.

### 4.4 Consequences for the item

- **The base node** is a NodeRigidBodyEP with `addConstraintEquation = False`. The item's mass matrix and forces
  contain the term of §4.2; the Baumgarte constant $a$ is an optional parameter (0 by default).
- **The same item works in every solver:**
  - explicit (RK44, DOPRI5, ExplicitEuler);
  - implicit (generalized-alpha, the Runge-Kutta solvers) without an algebraic equation;
  - also with the node's constraint switched on, which then fixes the norm on the position level.
- **The kinematics use normalized parameters:** the rotation matrix $\mathbf A(\boldsymbol\theta/|\boldsymbol\theta|)$
  and $\boldsymbol\omega = \mathbf G\dot{\boldsymbol\theta}/|\boldsymbol\theta|^2$, so a small drift does not distort
  the frames.
- **Euler parameters have no singularity:** the Rxyz base of the explicit solvers is singular at $\pm 90°$ pitch.
- **`UserItemCreator.CreateRigidBody`** on NodeRigidBodyEP gets the same option, so a single user rigid body also runs
  explicitly.
- **Built-in items, not part of this step:** the built-in ObjectRigidBody and the base of ObjectKinematicTree could
  take the same term, and Euler parameters would then work explicitly there too (Q3).

## 5. The hard parts

### 5.1 Joint types

The six types of `RelativePlacement` are a Python `if` at the recording. A revolute joint about Z gives
$\mathbf R = \mathbf A\,\mathbf R_z(q)$; a prismatic one gives a translation along a column of $\mathbf A$. A new joint
type is a further function returning a placement and a motion subspace, which the built-in tree cannot offer.
Spherical joints inside the tree remain three revolute joints, or Euler parameters by §4 if wanted.

### 5.2 Markers and sensors on links

A marker on a link is the missing interface (userItems2.md §4.7, extension **E3**): a recorded MarkerBodyUser, with
the link a Python constant of its variant.
- **Connections:** joints, connectors, loads and contacts on the tree all need it.
- **Sensors:** SensorKinematicTree becomes a SensorMarker on such a marker.
- **Jacobians:** a position Jacobian of a link point is the recorded column walk of `ComputeJacobian`, or the one-pass
  derivative of the marker's position program.

### 5.3 Contact

GeneralContact is not recordable, but its spheres sit on markers (`AddSphereWithMarker`), so with E3 the symbolic
tree could use the existing contacts like the built-in tree. Whether GeneralContact accepts a user marker is to be
checked in step 5. A recorded contact, e.g. a sphere on a plane (about 100 operations per foot; the user contacts
of userItems2.md §4.5), is needed only for the program over many states (§6).

### 5.4 Derivatives for implicit solvers

The user body's Jacobian is numerical (ObjectUserBody), or the one-pass derivative of the recordings in
`SymbolicSystem` (symbolicSystem.md §5, option C). The derivative of $\mathbf M\ddot{\mathbf q}$ by $\mathbf q$ comes
from differentiating the recorded inverse dynamics with a named `q_tt` (option D, `esym.Jacobian`), the analogue of
`jacobianMassMatrixDerivative` (#3211). The term $s\,\boldsymbol\theta\boldsymbol\theta\tp$ differentiates like any
other term.

### 5.5 Loops

A tree has none. Loops (a parallel leg, a four-bar) are joints between links, i.e. markers (5.2) and ObjectJointUser or
the built-in joints, solved by the implicit solvers. Not in the first stages.

## 6. Later: the recording over many states

The recording is one flat program per topology, so it can run for many states at once:
- with the states as the parallel dimension (SIMD on the CPU, threads on the GPU);
- compiled by Numba (RG14.4) or exported as C++ (RG14.5).

This is how large ensembles become fast: parameter studies, optimization, sampling, and reinforcement learning with
many environments.

**Measured in RG19.14.4 (Spot):**
- one SpotEnv takes 1.17 ms per RL step, 95 % of it the C++ solver;
- SAC's learner limits that training, not the simulator;
- a gain needs many environments with a learner that uses them (PPO, batched policies).

**Estimate:** about the speed of the built-in tree for one state on the CPU, a factor of 2 to 5 with SIMD over states,
and 30 to 100 on a GPU with thousands of states.

The Euler-parameter base of §4 serves this use directly: one explicit step per state, no Lie group update, and the
quaternion as observation. It is a stage after the item (§7 step 7), justified by its own measurement.

## 7. Proposed sub-steps (proposals, not plan steps)

1. **This concept**, decided by the maintainer.
2. **The tree recording, fixed base**:
   - `exudyn.symbolics.kinematicTree`: placements, Newton-Euler forces, composite-rigid-body mass matrix and P/D joint
     forces of a topology, with a `functions` argument (numbers or `exudyn.symbolic`);
   - checked against `ComputeMassMatrixAndODE2LHS` at random states, for a 3-link chain and Spot's topology;
   - the number of operations after `Optimize` reported.
3. **`UserItemCreator.CreateKinematicTree`, fixed base**: an ObjectUserBody on the NodeGenericODE2, with a test model
   comparing `SolveDynamic` of both creators (`creator = mbs` and `creator = UserItemCreator(mbs)`).
4. **The floating base on Euler parameters** (§4):
   - the regularized mass matrix and forces, with optional Baumgarte;
   - test models with RK44 and generalized-alpha against the built-in tree (on the Lie group node, explicit; on Euler
     parameters, implicit);
   - a free top and a floating chain;
   - `CreateRigidBody` of the creator with the same option.
5. **Markers on links (E3)** and SensorMarker on them: joints, connectors, loads and GeneralContact on a symbolic tree.
6. **In `SymbolicSystem`**: the tree composed with other recorded items, the one-pass Jacobian, export as code.
7. **Later, by its own measurement**: the program over many states (§6), first on the CPU (Numba), then on the GPU;
   a vectorized environment only if a training needs it.

Steps 2 to 5 give the item. Step 6 makes it part of symbolic systems. Step 7 is optional.

## 8. Open questions

**Q1 - the API: `UserItemCreator.CreateKinematicTree` with the arguments of `mbs.CreateKinematicTree`, or also from a
`Robot` (`Robot.CreateKinematicTree(creator=...)`)?** *Recommendation*: both. The first is the item; the second passes
the creator through, so the robotics models get the symbolic tree without new code.

**Q2 - new joint types in the symbolic tree**: as Python functions passed to the creator (placement and motion
subspace), or only the six built-in types first? *Recommendation*: the six types first, so that it compares with the
built-in tree; the extension point is designed in, and used in a later step.

**Q3 - the regularized Euler parameters also in the built-in items?** The term of §4.2 in ObjectRigidBody and in the
base of ObjectKinematicTree would let NodeRigidBodyEP run with explicit solvers (today they refuse it).
*Recommendation*: a separate issue after step 4 has shown it in the user item, with `addConstraintEquation = False`
as the switch.

**Q4 - $s$ and the Baumgarte constant**: $s = \tfrac43\,\mathrm{tr}\,\mathbf J$ of the base (of the composite inertia
for the tree), and $a = 0$ by default? *Recommendation*: yes. The user sets $a$ for long runs with first-order methods.

**Q5 - the mass matrix solve**: dense, or along the tree ($\mathbf L\tp\mathbf D\mathbf L$)? *Recommendation*: dense
in the item, as the solvers factorize the system matrix anyway; the factorization along the tree only for §6.

**Q6 - where the code lives**: the recording and the creator function in exudyn.symbolics, the program over many
states in docs/dev/design until it serves every user (cudaRoadmap.md). *Recommendation*: as stated.
